"""Ground station: fleet registry, mission intent, operational picture.

It sends *intent* (a Mission), not waypoints. The swarm allocates sectors among
itself and keeps working if the ground link drops; the station shows how stale
each drone's information is instead of assuming it is current.

Operators act through ``command`` (role-checked and written to an audit log
whether allowed or refused) and through ``approve``/``reject`` of task requests
raised by extensions. Commands are re-sent a few times because the mesh is
lossy; drones execute each command id once.

The ground is the key authority of a secure mesh: declaring a drone lost also
revokes its keys and rotates the group key (a lost drone may be in hostile
hands), and scheduled rotations run from ``tick``. With a plain transport these
steps are skipped.
"""

from __future__ import annotations

from dataclasses import dataclass, field

from swarmnet.backbone.comms import CommsBridge, Transport
from swarmnet.backbone.platform import Bus, Clock, ExtensionRuntime
from swarmnet.contracts import (
    ASSIGNMENTS,
    COMMANDS,
    EXT_ALERTS,
    EXT_DETECTIONS,
    MISSION,
    NAV_INTEGRITY,
    NAV_POSE,
    SWARM_HEARTBEAT,
    TASK_REQUESTS,
    UPDATE_CHUNK,
    UPDATE_OFFER,
    UPDATE_STATUS,
    Alert,
    Assignment,
    Command,
    Detection,
    Heartbeat,
    Mission,
    NavIntegrityEvent,
    PoseEstimate,
    TaskRequest,
    Vec3,
)

from .fleet import FleetManager

GROUND_ID = 0
GROUND_DOWNLINK = {MISSION: 0.0, COMMANDS: 0.0, UPDATE_OFFER: 0.0, UPDATE_CHUNK: 0.0}
COMMAND_ROLES = ("operator", "commander")
COMMANDS_KNOWN = (
    "rtb",
    "resume",
    "investigate",
    "goto",
    "hold",
    "set_flight",
    "declare_lost",
    "update_activate",
)
COMMAND_ARGS = ("alt_m", "speed_mps", "radius_m", "duration_s")  # the parameters an operator may set
COMMANDER_ONLY = ("update_activate",)


@dataclass
class AuditEntry:
    t: float
    operator: str
    role: str
    action: str
    target: int
    allowed: bool
    detail: str = ""


@dataclass
class PendingTask:
    task_id: int
    request: TaskRequest
    status: str = "pending"  # pending | approved | rejected
    decided_by: str = ""
    assigned_to: int | None = None


@dataclass
class FleetEntry:
    node_id: int
    first_seen: float
    last_seen: float
    battery: float = 1.0
    capabilities: tuple[str, ...] = ()
    pose: PoseEstimate | None = None
    sectors: tuple[int, ...] = ()
    software: str = ""
    flight_time_s: float = 0.0

    def staleness(self, now: float) -> float:
        return now - self.last_seen


@dataclass
class Picture:
    """Everything the operator sees, built only from what arrived over the mesh."""

    alerts: list[Alert] = field(default_factory=list)
    integrity: list[NavIntegrityEvent] = field(default_factory=list)
    detections: list[Detection] = field(default_factory=list)  # from drones
    estimates: dict[str, Detection] = field(default_factory=dict)  # latest fused product per key


class GroundStation:
    def __init__(
        self,
        clock: Clock,
        transport: Transport,
        mission: Mission | None = None,
        extensions: tuple[tuple, ...] = (),
        mission_interval_s: float = 5.0,
        command_resends: int = 5,
        command_resend_interval_s: float = 4.0,
    ) -> None:
        self.node_id = GROUND_ID
        self.clock = clock
        self.bus = Bus()
        self.transport = transport
        self.bridge = CommsBridge(self.bus, clock, GROUND_ID, transport, GROUND_DOWNLINK)
        self.fleet: dict[int, FleetEntry] = {}
        self.picture = Picture()
        self.assignments: dict[int, int] = {}
        self.mission = mission
        self.mission_interval_s = mission_interval_s
        self._last_mission = -1e9
        self.audit: list[AuditEntry] = []
        self.commands: list[Command] = []
        self.tasks: list[PendingTask] = []
        self.declared_lost: set[int] = set()
        self._next_command = 1
        self._resend: list[list] = []  # [command, resends_left, last_sent]
        self.command_resends = command_resends
        self.command_resend_interval_s = command_resend_interval_s
        self.bus.subscribe(SWARM_HEARTBEAT, self._on_heartbeat)
        self.bus.subscribe(TASK_REQUESTS, self._on_task_request)
        self.bus.subscribe(NAV_POSE, self._on_pose)
        self.bus.subscribe(NAV_INTEGRITY, self.picture.integrity.append)
        self.bus.subscribe(EXT_ALERTS, self.picture.alerts.append)
        self.bus.subscribe(EXT_DETECTIONS, self._on_detection)
        self.bus.subscribe(ASSIGNMENTS, self._on_assignment)
        self.fleet_manager = FleetManager(self)
        self.bus.subscribe(UPDATE_STATUS, self.fleet_manager.on_status)
        self.runtime = ExtensionRuntime(self.bus, clock, GROUND_ID)
        for spec, cfg, *opts in extensions:  # opts: load options, e.g. {"isolated": True}
            self.runtime.load(spec, cfg, **(opts[0] if opts else {}))
        self.runtime.activate_all()

    # ------------------------------------------------------------------ inputs
    def _entry(self, node_id: int) -> FleetEntry:
        now = self.clock.now()
        e = self.fleet.get(node_id)
        if e is None:
            e = self.fleet[node_id] = FleetEntry(node_id, now, now)
        e.last_seen = now
        return e

    def _on_heartbeat(self, hb: Heartbeat) -> None:
        e = self._entry(hb.node_id)
        e.battery, e.capabilities = hb.battery, hb.capabilities
        e.software, e.flight_time_s = hb.software, hb.flight_time_s
        self.fleet_manager.on_heartbeat(hb)

    def _on_pose(self, p: PoseEstimate) -> None:
        self._entry(p.node_id).pose = p

    def _on_detection(self, d: Detection) -> None:
        if d.node_id == GROUND_ID:  # a fused product from a ground-side extension
            key = f"{d.kind}:{int(d.attributes.get('cluster', 0))}"
            self.picture.estimates[key] = d
        else:
            self.picture.detections.append(d)

    def _on_assignment(self, a: Assignment) -> None:
        self.assignments[a.sector_id] = a.assignee
        for e in self.fleet.values():
            e.sectors = tuple(sorted(s for s, n in self.assignments.items() if n == e.node_id))

    def _on_task_request(self, r: TaskRequest) -> None:
        for t in self.tasks:  # one open request per requester/capability/place/subject
            if t.request.details.get("suspect") != r.details.get("suspect"):
                continue
            same_place = (
                r.position is None
                or t.request.position is None
                or (t.request.position - r.position).norm_h() < 200
            )
            if (
                t.status == "pending"
                and t.request.requester == r.requester
                and t.request.capability == r.capability
                and same_place
            ):
                t.request = r
                return
        self.tasks.append(PendingTask(len(self.tasks) + 1, r))

    # ------------------------------------------------------------------ operator actions
    def command(
        self,
        command: str,
        target: int = 0,
        position: Vec3 | None = None,
        *,
        operator: str,
        role: str,
        args: dict[str, float] | None = None,
    ) -> Command | None:
        """Issue an operator command. Refused (and audited) unless ``role`` may command."""
        now = self.clock.now()
        allowed = (
            role in COMMAND_ROLES
            and command in COMMANDS_KNOWN
            and (command not in COMMANDER_ONLY or role == "commander")
        )
        detail = ""
        if not allowed:
            detail = (
                "unknown command"
                if command not in COMMANDS_KNOWN
                else "commander only"
                if command in COMMANDER_ONLY and role in COMMAND_ROLES
                else "role may not command"
            )
        revoke = getattr(self.transport, "revoke", None)
        if allowed and command == "declare_lost" and revoke is not None and target != GROUND_ID:
            detail = f"keys revoked, group key rotated to epoch {revoke(target)}"
        self.audit.append(AuditEntry(now, operator, role, command, target, allowed, detail))
        if not allowed:
            return None
        c = Command(now, GROUND_ID, self._next_command, command, target, position, operator, dict(args or {}))
        self._next_command += 1
        self.commands.append(c)
        if command == "declare_lost":
            self.declared_lost.add(target)
        self.bus.publish(COMMANDS, c)
        self._resend.append([c, self.command_resends, now])
        return c

    def approve(
        self, task_id: int, *, operator: str, role: str, duration_s: float = 120.0, radius_m: float = 300.0
    ) -> Command | None:
        """Approve an extension's task request: the nearest fresh, live drone investigates; a
        quarantine request declares the suspect lost."""
        task = next((t for t in self.tasks if t.task_id == task_id and t.status == "pending"), None)
        if task is None:
            return None
        if task.request.capability == "swarm.quarantine":  # a convicted liar: declare it lost (revokes keys)
            suspect = int(task.request.details["suspect"])
            c = self.command("declare_lost", suspect, operator=operator, role=role)
            if c is not None:
                task.status, task.decided_by, task.assigned_to = "approved", operator, suspect
            return c
        if task.request.position is None:
            return None
        now, pos = self.clock.now(), task.request.position
        candidates = [
            e
            for e in self.fleet.values()
            if e.pose is not None
            and e.node_id not in self.declared_lost
            and e.staleness(now) < 30
            and self.fleet_manager.fit_for_tasking(e.node_id)
        ]
        if not candidates:
            return None
        drone = min(candidates, key=lambda e: (e.pose.position - pos).norm_h())
        c = self.command(
            "investigate",
            drone.node_id,
            pos,
            operator=operator,
            role=role,
            args={"duration_s": duration_s, "radius_m": radius_m},
        )
        if c is not None:
            task.status, task.decided_by, task.assigned_to = "approved", operator, drone.node_id
        return c

    def reject(self, task_id: int, *, operator: str, role: str) -> bool:
        task = next((t for t in self.tasks if t.task_id == task_id and t.status == "pending"), None)
        allowed = task is not None and role in COMMAND_ROLES
        self.audit.append(
            AuditEntry(self.clock.now(), operator, role, "reject_task", 0, allowed, f"task {task_id}")
        )
        if allowed:
            task.status, task.decided_by = "rejected", operator
        return allowed

    def current_estimates(self, now: float) -> list[Detection]:
        """Fused products still within their time-to-live (``attributes['ttl_s']``)."""
        return [
            d for d in self.picture.estimates.values() if now - d.stamp <= d.attributes.get("ttl_s", 30.0)
        ]

    # ------------------------------------------------------------------ periodic
    def tick(self, now: float) -> None:
        self.runtime.tick(now)
        self.fleet_manager.tick(now)
        transport_tick = getattr(self.transport, "tick", None)
        if transport_tick is not None:
            transport_tick(now)  # key authority: scheduled rotation, rekey re-sends
        for item in self._resend:
            if item[1] > 0 and now - item[2] >= self.command_resend_interval_s:
                item[1] -= 1
                item[2] = now
                self.bus.publish(COMMANDS, item[0])
        self._resend = [i for i in self._resend if i[1] > 0]
        if self.mission and now - self._last_mission >= self.mission_interval_s:
            self._last_mission = now
            # re-sent periodically: drones that were out of range or lost a packet still get it
            m = self.mission
            self.bus.publish(
                MISSION, Mission(now, GROUND_ID, m.mission_id, m.sectors, m.altitude, m.lane_spacing_m)
            )

    def shutdown(self) -> None:
        self.runtime.shutdown_all()
