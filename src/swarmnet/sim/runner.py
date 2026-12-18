"""Run a scenario against the real backbone and score it."""

from __future__ import annotations

import math
from dataclasses import dataclass, field, replace

from swarmnet.backbone.navigation import IntegrityConfig, NavConfig, NavigationEstimator
from swarmnet.backbone.platform import Bus, ExtensionRuntime, SimClock
from swarmnet.contracts import (
    EXT_ALERTS,
    EXT_DETECTIONS,
    NAV_INTEGRITY,
    NAV_POSE,
    SENSOR_GNSS,
    SENSOR_VIO,
    Alert,
    Detection,
    NavIntegrityEvent,
    PoseEstimate,
)

from .scenario import Scenario
from .world import Sensors, WaypointDrone

NODE_ID = 1


@dataclass
class RunResult:
    scenario: str
    integrity_monitor: bool
    errors: list[tuple[float, float]] = field(default_factory=list)  # (t, horizontal error m)
    events: list[NavIntegrityEvent] = field(default_factory=list)
    alerts: list[Alert] = field(default_factory=list)
    detections: list[Detection] = field(default_factory=list)
    extensions: dict = field(default_factory=dict)
    first_fault_t: float | None = None

    @property
    def max_error(self) -> float:
        return max((e for _, e in self.errors), default=0.0)

    @property
    def final_error(self) -> float:
        return self.errors[-1][1] if self.errors else 0.0

    @property
    def rms_error(self) -> float:
        return math.sqrt(sum(e * e for _, e in self.errors) / len(self.errors)) if self.errors else 0.0

    @property
    def false_alarms(self) -> int:
        t0 = self.first_fault_t if self.first_fault_t is not None else math.inf
        return sum(1 for e in self.events if e.stamp < t0)

    @property
    def detection_latency(self) -> float | None:
        if self.first_fault_t is None:
            return None
        after = [e.stamp for e in self.events if e.stamp >= self.first_fault_t]
        return after[0] - self.first_fault_t if after else None


def run(scn: Scenario, *, integrity_monitor: bool = True) -> RunResult:
    bus, clock = Bus(), SimClock()
    drone = WaypointDrone(scn.waypoints, scn.speed_mps)
    sensors = Sensors(scn)
    nav_cfg = NavConfig(
        initial_position=scn.waypoints[0],
        use_integrity_monitor=integrity_monitor,
        integrity=replace(IntegrityConfig(), **scn.nav),
    )
    NavigationEstimator(bus, clock, NODE_ID, nav_cfg)

    res = RunResult(
        scn.name, integrity_monitor, first_fault_t=min((f.start for f in scn.faults), default=None)
    )

    def on_pose(p: PoseEstimate) -> None:
        res.errors.append((p.stamp, (p.position - drone.pos).norm_h()))

    bus.subscribe(NAV_POSE, on_pose)
    bus.subscribe(NAV_INTEGRITY, res.events.append)
    bus.subscribe(EXT_ALERTS, res.alerts.append)
    bus.subscribe(EXT_DETECTIONS, res.detections.append)

    runtime = ExtensionRuntime(bus, clock, NODE_ID)
    for spec, cfg in scn.extensions:
        runtime.load(spec, cfg)
    runtime.activate_all()

    steps = round(scn.duration / scn.dt)
    for _ in range(steps):
        clock.advance(scn.dt)
        t = clock.now()
        delta = drone.step(scn.dt)
        # Odometry for (t-dt, t] before any fix stamped t (see swarm/runner.py for why).
        bus.publish(SENSOR_VIO, sensors.vio(t, scn.dt, delta))
        fix = sensors.gnss(t, drone.pos)
        if fix is not None:
            bus.publish(SENSOR_GNSS, fix)

    res.extensions = runtime.status()
    runtime.shutdown_all()
    return res


def evaluate(scn: Scenario, res: RunResult) -> list[tuple[str, bool, str]]:
    c, out = scn.checks, []
    if c.max_error_m is not None:
        out.append(("max_error_m", res.max_error <= c.max_error_m, f"{res.max_error:.1f} <= {c.max_error_m}"))
    if c.max_final_error_m is not None:
        out.append(
            (
                "max_final_error_m",
                res.final_error <= c.max_final_error_m,
                f"{res.final_error:.1f} <= {c.max_final_error_m}",
            )
        )
    if c.detect_within_s is not None:
        lat = res.detection_latency
        out.append(
            (
                "detect_within_s",
                lat is not None and lat <= c.detect_within_s,
                f"{'none' if lat is None else f'{lat:.1f}'} <= {c.detect_within_s}",
            )
        )
    if c.max_false_alarms is not None:
        out.append(
            (
                "max_false_alarms",
                res.false_alarms <= c.max_false_alarms,
                f"{res.false_alarms} <= {c.max_false_alarms}",
            )
        )
    failed_ext = [n for n, s in res.extensions.items() if s["state"] == "failed"]
    out.append(("extensions_healthy", not failed_ext, ", ".join(failed_ext) or "all ok"))
    return out
