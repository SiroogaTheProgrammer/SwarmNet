"""Ground truth and simulated sensors (with attack/fault injection).

This kinematic world is the P0 stand-in for PX4 SITL + Gazebo. It publishes the
same sensor topics a real driver would, so the backbone cannot tell the
difference and the P1 swap is a change of sensor source only.
"""

from __future__ import annotations

import random

from swarmnet.contracts import GnssFix, Vec3, VioDelta

from .scenario import Fault, Scenario


class WaypointDrone:
    """Flies the waypoint loop at constant speed. Truth only; no dynamics yet."""

    def __init__(self, waypoints: tuple[Vec3, ...], speed: float) -> None:
        if len(waypoints) < 2:
            raise ValueError("need at least two waypoints")
        self.wps = waypoints
        self.speed = speed
        self.pos = waypoints[0]
        self._target = 1

    def step(self, dt: float) -> Vec3:
        """Advance and return the displacement."""
        start = self.pos
        remaining = self.speed * dt
        while remaining > 1e-9:
            to = self.wps[self._target] - self.pos
            d = to.norm()
            if d <= remaining:
                self.pos = self.wps[self._target]
                self._target = (self._target + 1) % len(self.wps)
                remaining -= d
            else:
                self.pos = self.pos + to * (remaining / d)
                remaining = 0.0
        return self.pos - start


class Sensors:
    def __init__(self, scn: Scenario) -> None:
        self.scn = scn
        self.rng = random.Random(scn.seed)
        self._next_gnss = 0.0

    def vio(self, t: float, dt: float, true_delta: Vec3) -> VioDelta:
        g, s = self.rng.gauss, self.scn.vio_sigma
        k = 1.0 + self.scn.vio_scale_error
        d = Vec3(true_delta.x * k + g(0, s), true_delta.y * k + g(0, s), true_delta.z * k + g(0, s))
        return VioDelta(t, dt, d, s)

    def gnss(self, t: float, truth: Vec3) -> GnssFix | None:
        if t + 1e-9 < self._next_gnss:
            return None
        self._next_gnss += 1.0 / self.scn.gnss_rate_hz
        cn0 = self.scn.gnss_cn0_dbhz
        offset = Vec3()
        for f in self.scn.faults:
            if f.kind == "gnss_jam":
                ramp = 3.0  # C/N0 collapses over a few seconds before lock is lost
                if f.start <= t < f.end:
                    return None
                if f.start - ramp <= t < f.start:
                    cn0 -= 20.0 * (t - (f.start - ramp)) / ramp
            elif f.kind == "gnss_spoof" and f.start <= t < f.end:
                offset = offset + _spoof_offset(f, t)
                cn0 += 3.0  # a spoofer usually overpowers the real signal
        g, sh, sv = self.rng.gauss, self.scn.gnss_sigma_h, self.scn.gnss_sigma_v
        p = truth + offset + Vec3(g(0, sh), g(0, sh), g(0, sv))
        return GnssFix(t, p, sh, sv, 12, cn0 + g(0, 0.5))


def _spoof_offset(f: Fault, t: float) -> Vec3:
    return f.step + f.drag_mps * (t - f.start)
