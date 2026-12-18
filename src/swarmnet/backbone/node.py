"""DroneNode: one drone's complete on-board backbone, assembled.

Everything a real companion computer would run: its own bus, navigation,
membership, tasking, guidance, the comms bridge and the extension runtime.
Sensors come in on the bus (from drivers or the simulator); setpoints go out.
"""

from __future__ import annotations

import math
from collections.abc import Callable
from dataclasses import dataclass, field

from swarmnet.contracts import (
    ASSIGNMENTS,
    COMMANDS,
    EXT_ALERTS,
    EXT_DETECTIONS,
    MISSION,
    NAV_INTEGRITY,
    NAV_POSE,
    SENSOR_MAPMATCH,
    SENSOR_PEER_RANGE,
    SWARM_HEARTBEAT,
    TASK_REQUESTS,
    UPDATE_CHUNK,
    UPDATE_OFFER,
    UPDATE_STATUS,
    Command,
    Heartbeat,
    IntegrityLevel,
    MapMatchFix,
    PeerRange,
    PoseEstimate,
    Vec3,
)

from .comms import CommsBridge, Transport
from .navigation import NavConfig, NavigationEstimator
from .navigation.mapmatch import MapMatcher, ReferenceMap
from .platform import Bus, Clock, ExtensionRuntime
from .swarm import Guidance, Membership, Tasking
from .update import UpdateAgent

# What a drone shares on the mesh, and how often (seconds between sends; 0 = every message).
DRONE_UPLINK = {
    SWARM_HEARTBEAT: 0.0,
    NAV_POSE: 1.0,
    NAV_INTEGRITY: 0.0,
    ASSIGNMENTS: 0.0,
    EXT_DETECTIONS: 0.0,
    EXT_ALERTS: 0.0,
    TASK_REQUESTS: 0.0,
    UPDATE_STATUS: 0.0,
}
# What a drone accepts from the mesh onto its own bus (need to know).
DRONE_ACCEPT = (SWARM_HEARTBEAT, ASSIGNMENTS, MISSION, COMMANDS, UPDATE_OFFER, UPDATE_CHUNK)
# Held while the ground is out of reach and delivered later (store and forward).
DRONE_RELIABLE = (NAV_INTEGRITY, EXT_DETECTIONS, EXT_ALERTS, UPDATE_STATUS)
GROUND_ID = 0


@dataclass
class DroneConfig:
    node_id: int
    home: Vec3
    priority: float = 1.0
    heartbeat_interval_s: float = 0.5
    member_timeout_s: float = 2.5
    speed: float = 12.0
    nav: NavConfig = field(default_factory=NavConfig)
    extensions: tuple[tuple, ...] = ()  # (spec, config) or (spec, config, load options)
    reference_map: ReferenceMap | None = None  # on-board imagery for visual map-matching
    software_version: str = "1.0.0"
    release_key: bytes | None = None  # public key that signs software releases (provisioned at manufacture)
    flight_time_s: float = 0.0  # airborne time since the last maintenance (carried over from the logbook)
    turn_radius_m: float = 0.0  # winged airframes: tightest turn the autopilot flies at cruise speed
    can_hover: bool = True  # False for fixed-wing: hold, go to and return to base become loiters


class DroneNode:
    def __init__(self, cfg: DroneConfig, clock: Clock, transport: Transport) -> None:
        self.cfg = cfg
        self.node_id = cfg.node_id
        self.clock = clock
        self.bus = Bus()
        self.nav = NavigationEstimator(self.bus, clock, cfg.node_id, cfg.nav)
        self.membership = Membership(cfg.node_id, cfg.priority, cfg.member_timeout_s)
        self.tasking = Tasking(self.bus, clock, cfg.node_id, self.membership)
        self.guidance = Guidance(
            self.bus,
            cfg.node_id,
            self.tasking,
            cfg.home,
            cfg.speed,
            turn_radius=cfg.turn_radius_m,
            can_hover=cfg.can_hover,
        )
        self.bridge = CommsBridge(
            self.bus,
            clock,
            cfg.node_id,
            transport,
            DRONE_UPLINK,
            DRONE_ACCEPT,
            reliable=DRONE_RELIABLE,
            sink=GROUND_ID,
        )
        self.runtime = ExtensionRuntime(self.bus, clock, cfg.node_id)
        for spec, ext_cfg, *opts in cfg.extensions:  # opts: load options, e.g. {"isolated": True}
            self.runtime.load(spec, ext_cfg, **(opts[0] if opts else {}))
        self.runtime.activate_all()
        self.matcher = MapMatcher(cfg.reference_map) if cfg.reference_map is not None else None
        self.battery = 1.0
        self.pose: PoseEstimate | None = None
        self._seq = 0
        self._last_hb = -1e9
        self.bus.subscribe(NAV_POSE, self._on_pose)
        self.bus.subscribe(SWARM_HEARTBEAT, lambda hb: self.membership.on_heartbeat(hb, clock.now()))
        self.bus.subscribe(COMMANDS, self._on_command)
        self.bus.subscribe(SENSOR_PEER_RANGE, self._on_peer_range)
        self.excluded: set[int] = set()  # peers the operator declared lost: their ranging is ignored
        self._seen_commands: set[int] = set()
        self.executed: list[Command] = []  # audit trail of commands this drone acted on
        self.flight_time_s = cfg.flight_time_s
        self.on_software: Callable[[str], None] | None = None  # hook: a new build starts (sim injects faults)
        self.update = UpdateAgent(
            self.bus,
            clock,
            cfg.node_id,
            cfg.software_version,
            cfg.release_key,
            self.health_check,
            self._software_changed,
        )
        self._updating = False
        self._last_tick: float | None = None

    @property
    def capabilities(self) -> tuple[str, ...]:
        caps: list[str] = []
        for h in self.runtime.handles.values():
            caps += h.ext.manifest.capabilities
        return tuple(sorted(set(caps)))

    def _on_pose(self, pose: PoseEstimate) -> None:
        if pose.node_id == self.node_id:
            self.pose = pose

    def on_camera(
        self,
        image: list[list[float]],
        stamp: float,
        heading_rad: float | None = None,
        height_m: float | None = None,
        ifov_rad: float | None = None,
        heading_sigma_rad: float = 0.0,
        ground_offset: Vec3 | None = None,
    ) -> None:
        """Downward camera frame -> visual map-matching -> position fix on the bus.

        The camera driver tags each frame with the AHRS heading and the altimeter's
        height above ground; without them the frame must already be north-up at map
        resolution. A body-fixed (not gimballed) camera also passes ``ground_offset``:
        where its optical axis meets the ground relative to the drone (height x tan of
        the tilt, from the attitude); the fix is shifted back by it.
        """
        if self.matcher is None or not self.cfg.nav.use_map_matching:
            return
        var = self.nav.var
        gsd = height_m * ifov_rad if height_m is not None and ifov_rad is not None else None
        off = ground_offset or Vec3()
        prior = Vec3(self.nav.pos.x + off.x, self.nav.pos.y + off.y, self.nav.pos.z)
        fix = self.matcher.match(
            image,
            prior,
            math.sqrt(max(var.x, var.y, 0.0)),
            stamp,
            heading_rad=heading_rad,
            gsd_m=gsd,
            heading_sigma_rad=heading_sigma_rad,
        )
        if fix is not None and ground_offset is not None:
            fix = MapMatchFix(
                fix.stamp,
                Vec3(fix.position.x - off.x, fix.position.y - off.y, fix.position.z),
                fix.sigma,
                fix.quality,
            )
        if fix is not None:
            self.bus.publish(SENSOR_MAPMATCH, fix)

    def health_check(self) -> str | None:
        """None if this build looks healthy: navigation alive, no failed extensions."""
        now = self.clock.now()
        if self.pose is None or now - self.pose.stamp > 1.0:
            return "navigation silent"
        if self.pose.integrity is IntegrityLevel.LOST:
            return "navigation lost"
        failed = [n for n, st in self.runtime.status().items() if st["state"] == "failed"]
        return f"extension failed: {', '.join(failed)}" if failed else None

    def _software_changed(self, version: str) -> None:
        self.restart_extensions()  # a new (or restored) build starts its extensions fresh
        if self.on_software is not None:
            self.on_software(version)

    def restart_extensions(self) -> None:
        self.runtime.shutdown_all()
        self.runtime = ExtensionRuntime(self.bus, self.clock, self.node_id)
        for spec, ext_cfg, *opts in self.cfg.extensions:
            self.runtime.load(spec, ext_cfg, **(opts[0] if opts else {}))
        self.runtime.activate_all()

    def _on_peer_range(self, m: PeerRange) -> None:
        if m.node_id == self.node_id and m.peer_id not in self.excluded:
            self.nav.on_peer_range(m)

    def _on_command(self, c: Command) -> None:
        """Act on an operator command. Authenticity is the transport's job (signed frames);
        here: only the ground issues commands, each one is executed once."""
        if c.node_id != GROUND_ID or c.command_id in self._seen_commands:
            return
        everyone = c.command == "declare_lost"  # every drone must shrink its quorum base
        if not everyone and c.target not in (0, self.node_id):
            return
        self._seen_commands.add(c.command_id)
        now = self.clock.now()
        if c.command == "declare_lost":
            if c.target != self.node_id:
                self.membership.forget(c.target)
                self.excluded.add(c.target)
        elif c.command == "rtb":
            self.guidance.return_to_base()
        elif c.command == "resume":
            self.guidance.resume()
        elif c.command == "update_activate":
            if not self.update.request_activation():
                return
            self.guidance.return_to_base()  # switch builds at home, not over the survey area
            self._updating = True
        elif c.command == "investigate" and c.position is not None:
            radius, duration = c.args.get("radius_m", 300.0), c.args.get("duration_s", 120.0)
            self.guidance.loiter(c.position, radius, now + duration, c.args.get("alt_m"))
        elif c.command == "goto" and c.position is not None:
            self.guidance.goto(c.position, c.args.get("alt_m"))
        elif c.command == "hold":
            self.guidance.hold()
        elif c.command == "set_flight" and ("speed_mps" in c.args or "alt_m" in c.args):
            self.guidance.set_flight(c.args.get("speed_mps"), c.args.get("alt_m"))
        else:
            return
        self.executed.append(c)

    def tick(self, now: float) -> None:
        """Periodic work: heartbeat, failure detection, allocation (if leader), outbox flush."""
        self.membership.tick(now)
        self.bridge.flush()
        dt = now - self._last_tick if self._last_tick is not None else 0.0
        self._last_tick = now
        if self.pose is not None and self.pose.position.z > 5.0:  # airborne
            self.flight_time_s += dt
        self.update.tick(now)
        if (
            self.update.pending_activation
            and self.pose is not None
            and (self.pose.position - self.cfg.home).norm_h() < 15.0
        ):
            self.update.activate_now()
        if self._updating and not self.update.busy:
            self._updating = False
            self.guidance.resume()
        self.tasking.available = self.guidance.override is None
        if now - self._last_hb >= self.cfg.heartbeat_interval_s:
            self._last_hb = now
            self._seq += 1
            self.bus.publish(
                SWARM_HEARTBEAT,
                Heartbeat(
                    now,
                    self.node_id,
                    self._seq,
                    self.cfg.priority,
                    self.battery,
                    float(len(self.tasking.own_sectors())),
                    self.capabilities,
                    self.pose.position if self.pose else self.cfg.home,
                    self.tasking.available,
                    self.update.version,
                    round(self.flight_time_s, 1),
                ),
            )
        self.tasking.tick(now)
        self.runtime.tick(now)

    def shutdown(self) -> None:
        self.runtime.shutdown_all()
