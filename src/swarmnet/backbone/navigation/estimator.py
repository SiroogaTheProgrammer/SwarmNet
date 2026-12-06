"""Navigation estimator: fuse VIO and (when trusted) GNSS into a PoseEstimate.

P0 is a per-axis linear Kalman filter: VIO deltas propagate position and grow
variance; trusted GNSS fixes correct it. That is deliberately simple so the
integrity logic around it can be tested first. P1 replaces the filter internals
(error-state EKF or factor graph, visual map-matching as a second absolute
source) behind the same topics, so nothing downstream changes.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field

from swarmnet.contracts import (
    NAV_INTEGRITY,
    NAV_POSE,
    SENSOR_GNSS,
    SENSOR_MAPMATCH,
    SENSOR_VIO,
    Anomaly,
    GnssFix,
    IntegrityLevel,
    MapMatchFix,
    NavIntegrityEvent,
    PoseEstimate,
    Vec3,
    VioDelta,
)

from ..platform import Bus, Clock
from .integrity import GnssIntegrityMonitor, IntegrityConfig


@dataclass(frozen=True)
class NavConfig:
    initial_position: Vec3 = Vec3()
    initial_sigma: float = 1.0
    gnss_timeout_s: float = 2.0
    jamming_cn0_dbhz: float = 30.0  # below this before an outage -> jamming rather than plain loss
    lost_sigma_m: float = 50.0  # horizontal 1-sigma above which integrity is LOST
    use_integrity_monitor: bool = True  # False = naive fusion, for A/B comparison only
    use_map_matching: bool = True  # fuse visual map-matching fixes when the sensor provides them
    crosscheck_max_age_s: float = 0.5  # GNSS fix must be this fresh to cross-check against map-matching
    integrity: IntegrityConfig = field(default_factory=IntegrityConfig)


class NavigationEstimator:
    def __init__(self, bus: Bus, clock: Clock, node_id: int, cfg: NavConfig | None = None) -> None:
        self.bus, self.clock, self.node_id = bus, clock, node_id
        self.cfg = cfg or NavConfig()
        self.monitor = GnssIntegrityMonitor(self.cfg.integrity)
        s2 = self.cfg.initial_sigma ** 2
        self.pos = self.cfg.initial_position
        self.var = Vec3(s2, s2, s2)
        self.vel = Vec3()
        self.vio_pos = self.cfg.initial_position  # pure VIO track, the monitor's independent reference
        self._last_gnss_t: float | None = None
        self._last_cn0 = math.inf
        self._gnss_available = False
        self._last_fix: GnssFix | None = None
        self._last_mm_t: float | None = None
        bus.subscribe(SENSOR_VIO, self._on_vio)
        bus.subscribe(SENSOR_GNSS, self._on_gnss)
        if self.cfg.use_map_matching:
            bus.subscribe(SENSOR_MAPMATCH, self._on_mapmatch)

    @property
    def gnss_in_use(self) -> bool:
        return self._gnss_available and (self.monitor.trusted or not self.cfg.use_integrity_monitor)

    # ------------------------------------------------------------------ inputs
    def _on_vio(self, m: VioDelta) -> None:
        self.pos = self.pos + m.delta
        self.vio_pos = self.vio_pos + m.delta
        self.monitor.add_vio(m.delta)
        q = m.sigma ** 2
        self.var = Vec3(self.var.x + q, self.var.y + q, self.var.z + q)
        if m.dt > 0:
            self.vel = m.delta * (1.0 / m.dt)
        self._check_timeout(m.stamp)
        self.bus.publish(NAV_POSE, self.pose(m.stamp))

    def _on_gnss(self, fix: GnssFix) -> None:
        self._last_gnss_t = fix.stamp
        self._last_cn0 = fix.cn0_dbhz
        self._last_fix = fix
        self._gnss_available = True
        if self.cfg.use_integrity_monitor:
            self._report(fix.stamp, self.monitor.update(fix.stamp, fix.position, fix.sigma_h, self.vio_pos))
        if self.gnss_in_use:
            self._correct(fix.position, fix.sigma_h, fix.sigma_v)

    def _on_mapmatch(self, m: MapMatchFix) -> None:
        self._last_mm_t = m.stamp
        fix = self._last_fix
        if (self.cfg.use_integrity_monitor and fix is not None and self._gnss_available
                and m.stamp - fix.stamp <= self.cfg.crosscheck_max_age_s):
            v = self.monitor.crosscheck(m.stamp, fix.position, fix.sigma_h, m.position, m.sigma)
            self._report(m.stamp, v)
        # Horizontal only: map-matching says nothing reliable about altitude.
        self._correct(Vec3(m.position.x, m.position.y, self.pos.z), m.sigma, math.inf)

    def _report(self, t: float, v) -> None:
        if v.anomaly is None:
            return
        confidence = 1.0 if v.anomaly is Anomaly.SOURCE_RESTORED else min(
            1.0, 0.5 * v.statistic / self.cfg.integrity.drift_threshold)
        self._event(t, v.anomaly, confidence, v.statistic)

    # ------------------------------------------------------------------ filter
    def _correct(self, z_pos: Vec3, sigma_h: float, sigma_v: float) -> None:
        rh, rv = sigma_h ** 2, sigma_v ** 2

        def upd(x: float, p: float, z: float, r: float) -> tuple[float, float]:
            if math.isinf(r):
                return x, p
            k = p / (p + r)
            return x + k * (z - x), (1 - k) * p

        x, px = upd(self.pos.x, self.var.x, z_pos.x, rh)
        y, py = upd(self.pos.y, self.var.y, z_pos.y, rh)
        z, pz = upd(self.pos.z, self.var.z, z_pos.z, rv)
        self.pos, self.var = Vec3(x, y, z), Vec3(px, py, pz)

    def _check_timeout(self, t: float) -> None:
        if not self._gnss_available or self._last_gnss_t is None:
            return
        if t - self._last_gnss_t > self.cfg.gnss_timeout_s:
            self._gnss_available = False
            was_trusted = self.monitor.trusted
            self.monitor.mark_lost(t)
            if was_trusted or not self.cfg.use_integrity_monitor:
                jam = self._last_cn0 < self.cfg.jamming_cn0_dbhz
                self._event(t, Anomaly.JAMMING_SUSPECTED if jam else Anomaly.SOURCE_LOST,
                            0.7 if jam else 0.5, t - self._last_gnss_t)

    # ------------------------------------------------------------------ outputs
    def pose(self, t: float) -> PoseEstimate:
        sigma = Vec3(math.sqrt(self.var.x), math.sqrt(self.var.y), math.sqrt(self.var.z))
        if self.gnss_in_use:
            level = IntegrityLevel.NOMINAL
        elif max(sigma.x, sigma.y) < self.cfg.lost_sigma_m:
            level = IntegrityLevel.DEGRADED
        else:
            level = IntegrityLevel.LOST
        sources = ["vio"]
        if self.gnss_in_use:
            sources.append("gnss")
        if self._last_mm_t is not None and t - self._last_mm_t < 2.0:
            sources.append("mapmatch")
        return PoseEstimate(t, self.node_id, self.pos, self.vel, sigma, level, tuple(sources))

    def _event(self, t: float, anomaly: Anomaly, confidence: float, stat: float) -> None:
        self.bus.publish(NAV_INTEGRITY, NavIntegrityEvent(
            t, self.node_id, "gnss", anomaly, confidence, stat, self.pos))
