"""DroneNode: one drone's complete on-board backbone, assembled.

Everything a real companion computer would run: its own bus, navigation,
membership, tasking, guidance, the comms bridge and the extension runtime.
Sensors come in on the bus (from drivers or the simulator); setpoints go out.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Any

from swarmnet.contracts import (
    ASSIGNMENTS,
    EXT_ALERTS,
    EXT_DETECTIONS,
    MISSION,
    NAV_INTEGRITY,
    NAV_POSE,
    SWARM_HEARTBEAT,
    TASK_REQUESTS,
    Heartbeat,
    PoseEstimate,
    Vec3,
)

from .comms import CommsBridge, Transport
from .navigation import NavConfig, NavigationEstimator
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
DRONE_ACCEPT = (SWARM_HEARTBEAT, ASSIGNMENTS, MISSION)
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
    extensions: tuple[tuple[str, dict[str, Any]], ...] = ()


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
        for spec, ext_cfg in cfg.extensions:
            self.runtime.load(spec, ext_cfg)
        self.runtime.activate_all()
        self.battery = 1.0
        self.pose: PoseEstimate | None = None
        self._seq = 0
        self._last_hb = -1e9
        self.bus.subscribe(NAV_POSE, self._on_pose)
        self.bus.subscribe(SWARM_HEARTBEAT, lambda hb: self.membership.on_heartbeat(hb, clock.now()))

    @property
    def capabilities(self) -> tuple[str, ...]:
        caps: list[str] = []
        for h in self.runtime.handles.values():
            caps += h.ext.manifest.capabilities
        return tuple(sorted(set(caps)))

    def _on_pose(self, pose: PoseEstimate) -> None:
        if pose.node_id == self.node_id:
            self.pose = pose

    def tick(self, now: float) -> None:
        """Periodic work: heartbeat, failure detection, allocation (if leader), outbox flush."""
        self.membership.tick(now)
        self.bridge.flush()
        if now - self._last_hb >= self.cfg.heartbeat_interval_s:
            self._last_hb = now
            self._seq += 1
            self.bus.publish(SWARM_HEARTBEAT, Heartbeat(
                now, self.node_id, self._seq, self.cfg.priority, self.battery,
                float(len(self.tasking.own_sectors())), self.capabilities,
                self.pose.position if self.pose else self.cfg.home))
        self.tasking.tick(now)

    def shutdown(self) -> None:
        self.runtime.shutdown_all()
