"""GNSS integrity monitor: decide whether GNSS can be trusted right now.

Idea: visual-inertial odometry (VIO) cannot be spoofed by radio and drifts only
slowly. So the offset ``gnss - vio`` should stay almost constant over a short
window. A spoofer that drags the position away, or jumps it, changes that offset
faster than VIO can drift, and two tests catch it:

* **jump test**: one fix far from the recent mean offset (step spoof, glitch);
* **drift test**: mean offset over the second half of a window differs from the
  first half by more than noise plus worst-case VIO drift (slow drag-off spoof).

Once GNSS is rejected it is re-admitted only after it agrees, for ``readmit_s``,
with the offset recorded *before* the anomaly, allowing for VIO drift since.
That prevents the classic trap of a spoofer stopping its drag and holding a
constant false offset, which passes both tests above.

VIO drift model: a scale error proportional to distance flown plus a random walk
in time. If the drift allowance since the reference exceeds
``max_readmit_sigma_m``, VIO can no longer vouch for GNSS and the monitor fails
closed (GNSS stays rejected) until another absolute source vouches for it.

Known limits (honest): from VIO alone, a spoofer dragging slower than the VIO
drift bound is not detectable, and after a long outage GNSS cannot be re-verified.
``crosscheck`` against visual map-matching closes both gaps, but only over
terrain where map-matching works; over water/forest the VIO limits apply.

All statistics are horizontal (east/north) and in units of sigma.
"""

from __future__ import annotations

import math
from collections import deque
from dataclasses import dataclass

from swarmnet.contracts import Anomaly, Vec3


@dataclass(frozen=True)
class IntegrityConfig:
    window_s: float = 6.0
    jump_threshold: float = 6.0  # sigma; Rayleigh false-alarm p ~ 1.5e-8 per fix
    drift_threshold: float = 5.0  # sigma; p ~ 3.7e-6 per test
    vio_scale_sigma: float = 0.005  # 1-sigma VIO drift as a fraction of distance flown
    vio_random_walk: float = 0.05  # 1-sigma VIO random-walk drift per axis [m / sqrt(s)]
    readmit_s: float = 10.0
    readmit_threshold: float = 3.0  # sigma
    max_readmit_sigma_m: float = 8.0  # beyond this VIO drift, GNSS cannot be re-verified
    min_samples: int = 10
    # GNSS vs visual map-matching cross-check (an absolute, radio-independent reference)
    cross_window_s: float = 20.0
    cross_threshold: float = 5.0  # sigma of the mean residual -> spoofing
    cross_agree: float = 2.0  # sigma of the mean residual below which map-matching vouches for GNSS
    cross_min_samples: int = 8
    # Map-matching errors are correlated along the track (neighbouring frames share terrain),
    # so part of them never averages away. Measured in simulation: 20-frame mean error ~0.35 m
    # median, 0.9 m worst, vs 0.16 m if independent.
    cross_bias_floor_m: float = 0.7


@dataclass(frozen=True)
class Verdict:
    anomaly: Anomaly | None  # set only on a state change
    statistic: float
    trusted: bool


@dataclass(frozen=True, slots=True)
class _Sample:
    t: float
    offset: Vec3  # gnss - vio, horizontal
    path: float  # VIO distance flown so far [m]


class GnssIntegrityMonitor:
    def __init__(self, cfg: IntegrityConfig | None = None) -> None:
        self.cfg = cfg or IntegrityConfig()
        self.trusted = True
        self._samples: deque[_Sample] = deque()
        self._path = 0.0  # VIO horizontal path length, fed on every VIO step (also during outages)
        self._reference: Vec3 | None = None  # trusted offset before the anomaly
        self._reference_t = 0.0
        self._reference_path = 0.0
        self._cross: deque[tuple[float, Vec3, float]] = deque()  # (t, gnss - mapmatch, sigma)

    # ------------------------------------------------------------------ public
    def crosscheck(self, t: float, gnss: Vec3, gnss_sigma: float, mm: Vec3, mm_sigma: float) -> Verdict:
        """Compare a GNSS fix with a near-simultaneous map-matching fix.

        Map-matching is absolute, so unlike VIO its error does not grow with time:
        a slow drag the VIO tests cannot see eventually shows up here, and after a
        long outage map-matching can vouch for GNSS again. A constant false offset
        never passes, because the residual mean stays away from zero.
        """
        c = self.cfg
        self._cross.append((t, Vec3(gnss.x - mm.x, gnss.y - mm.y, 0.0), math.hypot(gnss_sigma, mm_sigma)))
        while self._cross and t - self._cross[0][0] > c.cross_window_s:
            self._cross.popleft()
        n = len(self._cross)
        if n < c.cross_min_samples:
            return Verdict(None, 0.0, self.trusted)
        mean = Vec3.mean([r for _, r, _ in self._cross])
        white = math.sqrt(sum(s * s for _, _, s in self._cross) / n) / math.sqrt(n)
        sigma = math.hypot(white, c.cross_bias_floor_m)
        stat = mean.norm_h() / sigma
        if self.trusted and stat > c.cross_threshold:
            self._reject(t, reference=self._recent_mean())
            self._cross.clear()
            return Verdict(Anomaly.SPOOFING_SUSPECTED, stat, False)
        if not self.trusted and stat < c.cross_agree:
            self._readmit()
            return Verdict(Anomaly.SOURCE_RESTORED, stat, True)
        return Verdict(None, stat, self.trusted)

    def add_vio(self, delta: Vec3) -> None:
        """Call on every VIO step so drift allowance tracks real distance flown."""
        self._path += delta.norm_h()

    def update(self, t: float, gnss: Vec3, sigma_h: float, vio: Vec3) -> Verdict:
        """``vio`` is the pure-VIO position (never corrected by GNSS)."""
        s = _Sample(t, Vec3(gnss.x - vio.x, gnss.y - vio.y, 0.0), self._path)
        if self.trusted:
            return self._check_trusted(s, sigma_h)
        return self._check_readmit(s, sigma_h)

    def mark_lost(self, t: float) -> None:
        """GNSS stopped (jamming/outage). When it returns it must pass re-admission,
        because jam-then-spoof is the standard way to capture a receiver."""
        if self.trusted:
            self._reject(t, reference=self._recent_mean())

    def drift_sigma(self, distance_m: float, elapsed_s: float) -> float:
        c = self.cfg
        return math.sqrt((c.vio_scale_sigma * distance_m) ** 2 + c.vio_random_walk ** 2 * max(0.0, elapsed_s))

    # ------------------------------------------------------------------ tests
    def _check_trusted(self, s: _Sample, sigma: float) -> Verdict:
        c = self.cfg
        self._trim(s.t, c.window_s)
        n = len(self._samples)
        if n >= c.min_samples:
            ref = self._recent_mean()
            first = self._samples[0]
            total = math.sqrt(sigma * sigma * (1 + 1 / n)
                              + self.drift_sigma(s.path - first.path, s.t - first.t) ** 2)
            jump = (s.offset - ref).norm_h() / total
            if jump > c.jump_threshold:
                self._reject(s.t, reference=ref)
                return Verdict(Anomaly.SPOOFING_SUSPECTED, jump, False)

        self._samples.append(s)
        first = self._samples[0]
        span = s.t - first.t
        if len(self._samples) >= 2 * c.min_samples and span >= 0.9 * c.window_s:
            mid = first.t + span / 2
            a = [x for x in self._samples if x.t < mid]
            b = [x for x in self._samples if x.t >= mid]
            if a and b:
                m1, m2 = Vec3.mean([x.offset for x in a]), Vec3.mean([x.offset for x in b])
                drift = self.drift_sigma((s.path - first.path) / 2, span / 2)
                total = math.sqrt(sigma * sigma * (1 / len(a) + 1 / len(b)) + drift ** 2)
                stat = (m2 - m1).norm_h() / total
                if stat > c.drift_threshold:
                    self._reject(s.t, reference=m1)
                    return Verdict(Anomaly.SPOOFING_SUSPECTED, stat, False)
                return Verdict(None, stat, True)
        return Verdict(None, 0.0, True)

    def _check_readmit(self, s: _Sample, sigma: float) -> Verdict:
        c = self.cfg
        assert self._reference is not None
        self._samples.append(s)
        self._trim(s.t, c.readmit_s)
        n = len(self._samples)
        if s.t - self._samples[0].t < 0.9 * c.readmit_s or n < c.min_samples:
            return Verdict(None, math.inf, False)
        drift = self.drift_sigma(s.path - self._reference_path, s.t - self._reference_t)
        if drift > c.max_readmit_sigma_m:
            return Verdict(None, math.inf, False)  # fail closed: VIO too uncertain to vouch
        total = math.sqrt(sigma * sigma / n + drift ** 2)
        dev = (self._recent_mean() - self._reference).norm_h() / total
        if dev < c.readmit_threshold:
            self._readmit()
            return Verdict(Anomaly.SOURCE_RESTORED, dev, True)
        return Verdict(None, dev, False)

    # ------------------------------------------------------------------ helpers
    def _readmit(self) -> None:
        self.trusted = True
        self._samples.clear()
        self._cross.clear()
        self._reference = None

    def _reject(self, t: float, reference: Vec3) -> None:
        self.trusted = False
        self._reference = reference
        self._reference_t = t
        self._reference_path = self._path
        self._samples.clear()
        self._cross.clear()

    def _trim(self, t: float, window: float) -> None:
        while self._samples and t - self._samples[0].t > window:
            self._samples.popleft()

    def _recent_mean(self) -> Vec3:
        return Vec3.mean([x.offset for x in self._samples]) if self._samples else Vec3()
