"""DroneNode: one drone's complete on-board backbone, assembled.

Everything a real companion computer would run: its own bus, navigation,
membership, tasking, guidance, the comms bridge and the extension runtime.
Sensors come in on the bus (from drivers or the simulator); setpoints go out.
"""

from __future__ import annotations

import math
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
    SWARM_HEARTBEAT,
    TASK_REQUESTS,
    Command,
    Heartbeat,
    PoseEstimate,
    Vec3,
)

from .comms import CommsBridge, Transport
from .navigation import NavConfig, NavigationEstimator
from .navigation.mapmatch import MapMatcher, ReferenceMap
from .platform import Bus, Clock, ExtensionRuntime
from .swarm import Guidance, Membership, Tasking

# What a drone shares on the mesh, and how often (seconds between sends; 0 = every message).
DRONE_UPLINK = {
    SWARM_HEARTBEAT: 0.0,
    NAV_POSE: 1.0,
    NAV_INTEGRITY: 0.0,
    ASSIGNMENTS: 0.0,
    EXT_DETECTIONS: 0.0,
    EXT_ALERTS: 0.0,
    TASK_REQUESTS: 0.0,
}
# What a drone accepts from the mesh onto its own bus (need to know).
DRONE_ACCEPT = (SWARM_HEARTBEAT, ASSIGNMENTS, MISSION, COMMANDS)
# Held while the ground is out of reach and delivered later (store and forward).
DRONE_RELIABLE = (NAV_INTEGRITY, EXT_DETECTIONS, EXT_ALERTS)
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


class DroneNode:
    def __init__(self, cfg: DroneConfig, clock: Clock, transport: Transport) -> None:
        self.cfg = cfg
        self.node_id = cfg.node_id
        self.clock = clock
        self.bus = Bus()
        self.nav = NavigationEstimator(self.bus, clock, cfg.node_id, cfg.nav)
        self.membership = Membership(cfg.node_id, cfg.priority, cfg.member_timeout_s)
        self.tasking = Tasking(self.bus, clock, cfg.node_id, self.membership)
        self.guidance = Guidance(self.bus, cfg.node_id, self.tasking, cfg.home, cfg.speed)
        self.bridge = CommsBridge(self.bus, clock, cfg.node_id, transport, DRONE_UPLINK, DRONE_ACCEPT,
                                  reliable=DRONE_RELIABLE, sink=GROUND_ID)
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
        self._seen_commands: set[int] = set()
        self.executed: list[Command] = []  # audit trail of commands this drone acted on

    @property
    def capabilities(self) -> tuple[str, ...]:
        caps: list[str] = []
        for h in self.runtime.handles.values():
            caps += h.ext.manifest.capabilities
        return tuple(sorted(set(caps)))

    def _on_pose(self, pose: PoseEstimate) -> None:
        if pose.node_id == self.node_id:
            self.pose = pose

    def on_camera(self, image: list[list[float]], stamp: float, heading_rad: float | None = None,
                  height_m: float | None = None, ifov_rad: float | None = None,
                  heading_sigma_rad: float = 0.0) -> None:
        """Downward camera frame -> visual map-matching -> position fix on the bus.

        The camera driver tags each frame with the AHRS heading and the altimeter's
        height above ground; without them the frame must already be north-up at map
        resolution.
        """
        if self.matcher is None or not self.cfg.nav.use_map_matching:
            return
        var = self.nav.var
        gsd = height_m * ifov_rad if height_m is not None and ifov_rad is not None else None
        fix = self.matcher.match(image, self.nav.pos, math.sqrt(max(var.x, var.y, 0.0)), stamp,
                                 heading_rad=heading_rad, gsd_m=gsd, heading_sigma_rad=heading_sigma_rad)
        if fix is not None:
            self.bus.publish(SENSOR_MAPMATCH, fix)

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
        elif c.command == "rtb":
            self.guidance.return_to_base()
        elif c.command == "resume":
            self.guidance.resume()
        elif c.command == "investigate" and c.position is not None:
            radius, duration = c.args.get("radius_m", 300.0), c.args.get("duration_s", 120.0)
            self.guidance.loiter(c.position, radius, now + duration)
        else:
            return
        self.executed.append(c)

    def tick(self, now: float) -> None:
        """Periodic work: heartbeat, failure detection, allocation (if leader), outbox flush."""
        self.membership.tick(now)
        self.bridge.flush()
        self.tasking.available = self.guidance.override is None
        if now - self._last_hb >= self.cfg.heartbeat_interval_s:
            self._last_hb = now
            self._seq += 1
            self.bus.publish(SWARM_HEARTBEAT, Heartbeat(
                now, self.node_id, self._seq, self.cfg.priority, self.battery,
                float(len(self.tasking.own_sectors())), self.capabilities,
                self.pose.position if self.pose else self.cfg.home, self.tasking.available))
        self.tasking.tick(now)
        self.runtime.tick(now)

    def shutdown(self) -> None:
        self.runtime.shutdown_all()
