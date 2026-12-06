"""Ground station: fleet registry, mission intent, operational picture.

It sends *intent* (a Mission), not waypoints. The swarm allocates sectors among
itself and keeps working if the ground link drops; the station shows how stale
each drone's information is instead of assuming it is current.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Any

from swarmnet.backbone.comms import CommsBridge, Transport
from swarmnet.backbone.platform import Bus, Clock, ExtensionRuntime
from swarmnet.contracts import (
    ASSIGNMENTS,
    EXT_ALERTS,
    EXT_DETECTIONS,
    MISSION,
    NAV_INTEGRITY,
    NAV_POSE,
    SWARM_HEARTBEAT,
    Alert,
    Assignment,
    Detection,
    Heartbeat,
    Mission,
    NavIntegrityEvent,
    PoseEstimate,
)

GROUND_ID = 0
GROUND_DOWNLINK = {MISSION: 0.0}


@dataclass
class FleetEntry:
    node_id: int
    first_seen: float
    last_seen: float
    battery: float = 1.0
    capabilities: tuple[str, ...] = ()
    pose: PoseEstimate | None = None
    sectors: tuple[int, ...] = ()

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
    def __init__(self, clock: Clock, transport: Transport, mission: Mission | None = None,
                 extensions: tuple[tuple[str, dict[str, Any]], ...] = (),
                 mission_interval_s: float = 5.0) -> None:
        self.node_id = GROUND_ID
        self.clock = clock
        self.bus = Bus()
        self.bridge = CommsBridge(self.bus, clock, GROUND_ID, transport, GROUND_DOWNLINK)
        self.fleet: dict[int, FleetEntry] = {}
        self.picture = Picture()
        self.assignments: dict[int, int] = {}
        self.mission = mission
        self.mission_interval_s = mission_interval_s
        self._last_mission = -1e9
        self.bus.subscribe(SWARM_HEARTBEAT, self._on_heartbeat)
        self.bus.subscribe(NAV_POSE, self._on_pose)
        self.bus.subscribe(NAV_INTEGRITY, self.picture.integrity.append)
        self.bus.subscribe(EXT_ALERTS, self.picture.alerts.append)
        self.bus.subscribe(EXT_DETECTIONS, self._on_detection)
        self.bus.subscribe(ASSIGNMENTS, self._on_assignment)
        self.runtime = ExtensionRuntime(self.bus, clock, GROUND_ID)
        for spec, cfg in extensions:
            self.runtime.load(spec, cfg)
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

    def current_estimates(self, now: float) -> list[Detection]:
        """Fused products still within their time-to-live (``attributes['ttl_s']``)."""
        return [d for d in self.picture.estimates.values()
                if now - d.stamp <= d.attributes.get("ttl_s", 30.0)]

    # ------------------------------------------------------------------ periodic
    def tick(self, now: float) -> None:
        if self.mission and now - self._last_mission >= self.mission_interval_s:
            self._last_mission = now
            # re-sent periodically: drones that were out of range or lost a packet still get it
            m = self.mission
            self.bus.publish(MISSION, Mission(now, GROUND_ID, m.mission_id, m.sectors, m.altitude,
                                              m.lane_spacing_m))

    def shutdown(self) -> None:
        self.runtime.shutdown_all()
