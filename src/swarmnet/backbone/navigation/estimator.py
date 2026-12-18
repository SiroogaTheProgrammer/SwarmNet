"""Navigation estimator: a Kalman filter fusing IMU, VIO, map-matching and (when trusted) GNSS.

State, per axis (east, north, up): position and velocity, with a 2x2 covariance.
The axes are independent because every sensor here measures each axis separately
(no attitude in the state yet - that arrives with the PX4 bridge, where an
error-state EKF over attitude and IMU biases replaces this filter behind the same
topics).

  * **IMU** (accelerometer, ENU, gravity removed) drives the prediction:
    ``p += v dt + a dt^2 / 2``, ``v += a dt``, with process noise from the
    accelerometer noise.
  * **VIO** gives a velocity measurement (``delta / dt``).
  * **GNSS** (if the integrity monitor trusts it) and **map-matching** give
    position measurements.
  * **Peer ranging** (``on_peer_range``) gives a distance to a better-localised
    peer: a line-of-sight update, used only while this drone is lost (no GNSS,
    no map-matching, e.g. over jammed water).

Without an IMU (the single-drone P0 runner) the filter falls back to odometry
mode: VIO deltas propagate position directly, as in P0, so those results stay
comparable.

The integrity monitor never sees this filter's output: it compares GNSS with a
separate, pure VIO track, so a fooled filter cannot hide its own spoofing.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field

from swarmnet.contracts import (
    NAV_INTEGRITY,
    NAV_POSE,
    SENSOR_GNSS,
    SENSOR_IMU,
    SENSOR_MAPMATCH,
    SENSOR_VIO,
    Anomaly,
    GnssFix,
    ImuSample,
    IntegrityLevel,
    MapMatchFix,
    NavIntegrityEvent,
    PeerRange,
    PoseEstimate,
    Vec3,
    VioDelta,
)

from ..platform import Bus, Clock
from .integrity import GnssIntegrityMonitor, IntegrityConfig, Verdict


@dataclass(frozen=True)
class NavConfig:
    initial_position: Vec3 = Vec3()
    initial_sigma: float = 1.0
    initial_velocity_sigma: float = 0.5
    gnss_timeout_s: float = 2.0
    jamming_cn0_dbhz: float = 30.0  # below this before an outage -> jamming rather than plain loss
    lost_sigma_m: float = 50.0  # horizontal 1-sigma above which integrity is LOST
    use_integrity_monitor: bool = True  # False = naive fusion, for A/B comparison only
    use_map_matching: bool = True  # fuse visual map-matching fixes when the sensor provides them
    crosscheck_max_age_s: float = 0.5
    # Innovation gate on map-matching fixes: refuse a fix further than this many sigma
    # (fix + filter) from the prediction - typically a wrong peak on repetitive terrain.
    # After this many consecutive refusals the filter accepts one anyway, so an
    # overconfident filter cannot lock itself out of its only absolute reference.
    mapmatch_gate: float = 4.0  # 2-D: an honest fix lands beyond 4 sigma 0.03 % of the time
    mapmatch_recover_after: int = 5
    # Peer ranging: radio distance to a peer plus the peer's claimed position. Used only
    # while this drone is poorly localised (sigma above ``peer_min_sigma_m``) and only
    # from peers at least ``1 / peer_sigma_ratio`` times better localised, so position
    # information flows from well-placed drones to lost ones and never round in circles
    # (which would make the swarm confident about a shared error).
    use_peer_ranging: bool = True
    peer_min_sigma_m: float = 2.0
    peer_sigma_ratio: float = 0.5
    peer_gate: float = 4.0  # GNSS fix must be this fresh to cross-check against map-matching
    accel_noise: float = 0.3  # process noise: accelerometer noise + unmodelled bias [m/s^2]
    imu_timeout_s: float = 0.5  # no IMU for this long -> odometry mode
    # VIO's scale error is systematic, so repeated velocity readings do NOT average it away.
    # Model it as a noise floor proportional to speed, inflated by how many consecutive
    # readings share the same error (correlation time / sample interval).
    vio_scale_sigma: float = 0.005
    vio_correlation_s: float = 10.0
    integrity: IntegrityConfig = field(default_factory=IntegrityConfig)


class Axis:
    """One axis of a constant-acceleration-input Kalman filter: x = [p, v]."""

    __slots__ = ("p", "v", "pp", "pv", "vv")

    def __init__(self, p: float, sigma_p: float, sigma_v: float) -> None:
        self.p, self.v = p, 0.0
        self.pp, self.pv, self.vv = sigma_p**2, 0.0, sigma_v**2

    def predict(self, a: float, dt: float, q: float) -> None:
        self.p += self.v * dt + 0.5 * a * dt * dt
        self.v += a * dt
        # P = F P F' + Q, F = [[1, dt], [0, 1]], Q = q [[dt^4/4, dt^3/2], [dt^3/2, dt^2]]
        pp = self.pp + 2 * dt * self.pv + dt * dt * self.vv + q * dt**4 / 4
        pv = self.pv + dt * self.vv + q * dt**3 / 2
        vv = self.vv + q * dt * dt
        self.pp, self.pv, self.vv = pp, pv, vv

    def odometry(self, delta: float, dt: float, var: float) -> None:
        """Fallback without IMU: propagate position by a measured displacement."""
        self.p += delta
        self.pp += var
        if dt > 0:
            self.v = delta / dt

    def update_p(self, z: float, r: float) -> None:
        s = self.pp + r
        k0, k1 = self.pp / s, self.pv / s
        y = z - self.p
        self.p += k0 * y
        self.v += k1 * y
        self.pp, self.pv, self.vv = (1 - k0) * self.pp, (1 - k0) * self.pv, self.vv - k1 * self.pv

    def update_v(self, z: float, r: float) -> None:
        s = self.vv + r
        k0, k1 = self.pv / s, self.vv / s
        y = z - self.v
        self.p += k0 * y
        self.v += k1 * y
        self.pp, self.pv, self.vv = self.pp - k0 * self.pv, (1 - k1) * self.pv, (1 - k1) * self.vv


class NavigationEstimator:
    def __init__(self, bus: Bus, clock: Clock, node_id: int, cfg: NavConfig | None = None) -> None:
        self.bus, self.clock, self.node_id = bus, clock, node_id
        self.cfg = cfg or NavConfig()
        self.monitor = GnssIntegrityMonitor(self.cfg.integrity)
        p0, sp, sv = self.cfg.initial_position, self.cfg.initial_sigma, self.cfg.initial_velocity_sigma
        self.axes = (Axis(p0.x, sp, sv), Axis(p0.y, sp, sv), Axis(p0.z, sp, sv))
        self.vio_pos = p0  # pure VIO track, the monitor's independent reference
        self._last_imu_t: float | None = None
        self._last_gnss_t: float | None = None
        self._last_cn0 = math.inf
        self._gnss_available = False
        self._last_fix: GnssFix | None = None
        self._last_mm_t: float | None = None
        self._mm_refused_run = 0
        self.mapmatch_refused = 0
        self.peer_ranges_used = 0
        self.peer_ranges_refused = 0
        self._last_peer_t: float | None = None
        bus.subscribe(SENSOR_IMU, self._on_imu)
        bus.subscribe(SENSOR_VIO, self._on_vio)
        bus.subscribe(SENSOR_GNSS, self._on_gnss)
        if self.cfg.use_map_matching:
            bus.subscribe(SENSOR_MAPMATCH, self._on_mapmatch)

    # ------------------------------------------------------------------ state views
    @property
    def pos(self) -> Vec3:
        return Vec3(self.axes[0].p, self.axes[1].p, self.axes[2].p)

    @property
    def vel(self) -> Vec3:
        return Vec3(self.axes[0].v, self.axes[1].v, self.axes[2].v)

    @property
    def var(self) -> Vec3:
        return Vec3(self.axes[0].pp, self.axes[1].pp, self.axes[2].pp)

    @property
    def gnss_in_use(self) -> bool:
        return self._gnss_available and (self.monitor.trusted or not self.cfg.use_integrity_monitor)

    def _imu_mode(self, t: float) -> bool:
        return self._last_imu_t is not None and t - self._last_imu_t <= self.cfg.imu_timeout_s

    # ------------------------------------------------------------------ inputs
    def _on_imu(self, m: ImuSample) -> None:
        if self._last_imu_t is not None:
            dt = m.stamp - self._last_imu_t
            if 0 < dt < 1.0:
                q = self.cfg.accel_noise**2 + m.sigma**2
                for axis, a in zip(self.axes, (m.accel.x, m.accel.y, m.accel.z), strict=True):
                    axis.predict(a, dt, q)
        self._last_imu_t = m.stamp

    def _on_vio(self, m: VioDelta) -> None:
        self.vio_pos = self.vio_pos + m.delta
        self.monitor.add_vio(m.delta)
        deltas = (m.delta.x, m.delta.y, m.delta.z)
        if self._imu_mode(m.stamp) and m.dt > 0:
            white = (m.sigma / m.dt) ** 2
            corr = self.cfg.vio_correlation_s / m.dt
            for axis, d in zip(self.axes, deltas, strict=True):
                v = d / m.dt
                axis.update_v(v, white + corr * (self.cfg.vio_scale_sigma * v) ** 2)
        else:
            for axis, d in zip(self.axes, deltas, strict=True):
                axis.odometry(d, m.dt, m.sigma**2)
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
        if (
            self.cfg.use_integrity_monitor
            and fix is not None
            and self._gnss_available
            and m.stamp - fix.stamp <= self.cfg.crosscheck_max_age_s
        ):
            v = self.monitor.crosscheck(m.stamp, fix.position, fix.sigma_h, m.position, m.sigma)
            self._report(m.stamp, v)
        var = self.var
        innov = math.hypot(m.position.x - self.pos.x, m.position.y - self.pos.y)
        if innov > self.cfg.mapmatch_gate * math.sqrt(m.sigma**2 + max(var.x, var.y, 0.0)):
            self._mm_refused_run += 1
            self.mapmatch_refused += 1
            if self._mm_refused_run < self.cfg.mapmatch_recover_after:
                return
        self._mm_refused_run = 0
        # Horizontal only: map-matching says nothing reliable about altitude.
        self._correct(Vec3(m.position.x, m.position.y, self.pos.z), m.sigma, math.inf)

    def on_peer_range(self, m: PeerRange) -> None:
        """Range to a peer -> one scalar update along the line of sight (horizontal axes)."""
        cfg = self.cfg
        var = self.var
        own_sigma = math.sqrt(max(var.x, var.y, 0.0))
        if (
            not cfg.use_peer_ranging
            or own_sigma < cfg.peer_min_sigma_m
            or m.peer_sigma > cfg.peer_sigma_ratio * own_sigma
        ):
            return
        pos = self.pos
        d = Vec3(pos.x - m.peer_position.x, pos.y - m.peer_position.y, pos.z - m.peer_position.z)
        pred = d.norm()
        if pred < 1.0:
            return
        u = (d.x / pred, d.y / pred)
        s = u[0] ** 2 * var.x + u[1] ** 2 * var.y + m.sigma**2 + m.peer_sigma**2
        y = m.range_m - pred
        if abs(y) > cfg.peer_gate * math.sqrt(s):
            self.peer_ranges_refused += 1  # inconsistent: a lying or spoofed peer, or a bad estimate
            return
        # A range pins position along the line of sight, not across it. The per-axis filter
        # cannot hold the resulting x-y correlation, so add it back as variance on both axes:
        # diag(a + |c|, b + |c|) is the smallest diagonal bound on [[a, c], [c, b]]. Without
        # this, repeated ranges from one neighbour made the filter 6x overconfident.
        c = abs(var.x * u[0] * u[1] * var.y / s)
        for axis, uk in zip(self.axes[:2], u, strict=True):
            kp, kv = axis.pp * uk / s, axis.pv * uk / s
            axis.p += kp * y
            axis.v += kv * y
            axis.pp, axis.pv, axis.vv = (
                axis.pp - kp * uk * axis.pp + c,
                axis.pv - kp * uk * axis.pv,
                axis.vv - kv * uk * axis.pv,
            )
        self.peer_ranges_used += 1
        self._last_peer_t = m.stamp

    def _report(self, t: float, v: Verdict) -> None:
        if v.anomaly is None:
            return
        confidence = (
            1.0
            if v.anomaly is Anomaly.SOURCE_RESTORED
            else min(1.0, 0.5 * v.statistic / self.cfg.integrity.drift_threshold)
        )
        self._event(t, v.anomaly, confidence, v.statistic)

    # ------------------------------------------------------------------ filter
    def _correct(self, z_pos: Vec3, sigma_h: float, sigma_v: float) -> None:
        zs, sigmas = (z_pos.x, z_pos.y, z_pos.z), (sigma_h, sigma_h, sigma_v)
        for axis, z, s in zip(self.axes, zs, sigmas, strict=True):
            if not math.isinf(s):
                axis.update_p(z, s * s)

    def _check_timeout(self, t: float) -> None:
        if not self._gnss_available or self._last_gnss_t is None:
            return
        if t - self._last_gnss_t > self.cfg.gnss_timeout_s:
            self._gnss_available = False
            was_trusted = self.monitor.trusted
            self.monitor.mark_lost(t)
            if was_trusted or not self.cfg.use_integrity_monitor:
                jam = self._last_cn0 < self.cfg.jamming_cn0_dbhz
                self._event(
                    t,
                    Anomaly.JAMMING_SUSPECTED if jam else Anomaly.SOURCE_LOST,
                    0.7 if jam else 0.5,
                    t - self._last_gnss_t,
                )

    # ------------------------------------------------------------------ outputs
    def pose(self, t: float) -> PoseEstimate:
        var = self.var
        sigma = Vec3(math.sqrt(max(var.x, 0.0)), math.sqrt(max(var.y, 0.0)), math.sqrt(max(var.z, 0.0)))
        if self.gnss_in_use:
            level = IntegrityLevel.NOMINAL
        elif max(sigma.x, sigma.y) < self.cfg.lost_sigma_m:
            level = IntegrityLevel.DEGRADED
        else:
            level = IntegrityLevel.LOST
        sources = ["imu"] if self._imu_mode(t) else []
        sources.append("vio")
        if self.gnss_in_use:
            sources.append("gnss")
        if self._last_mm_t is not None and t - self._last_mm_t < 2.0:
            sources.append("mapmatch")
        if self._last_peer_t is not None and t - self._last_peer_t < 2.0:
            sources.append("peers")
        return PoseEstimate(t, self.node_id, self.pos, self.vel, sigma, level, tuple(sources))

    def _event(self, t: float, anomaly: Anomaly, confidence: float, stat: float) -> None:
        self.bus.publish(
            NAV_INTEGRITY, NavIntegrityEvent(t, self.node_id, "gnss", anomaly, confidence, stat, self.pos)
        )
