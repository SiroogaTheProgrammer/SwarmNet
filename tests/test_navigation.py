from __future__ import annotations

import random

from swarmnet.backbone.navigation import GnssIntegrityMonitor, IntegrityConfig
from swarmnet.contracts import Anomaly, Vec3


def _feed(mon: GnssIntegrityMonitor, t0: float, t1: float, offset_at, rng: random.Random,
          sigma: float = 1.5, rate: float = 5.0) -> list:
    out, t = [], t0
    while t < t1:
        off = offset_at(t)
        g = Vec3(off.x + rng.gauss(0, sigma), off.y + rng.gauss(0, sigma), 0)
        v = mon.update(t, g, sigma, Vec3())
        if v.anomaly:
            out.append((t, v.anomaly))
        t += 1 / rate
    return out


def test_no_false_alarms_over_many_seeds() -> None:
    for seed in range(30):
        mon = GnssIntegrityMonitor()
        assert _feed(mon, 0, 300, lambda t: Vec3(), random.Random(seed)) == [], seed


def test_drag_then_hold_is_not_readmitted() -> None:
    """Spoofer drags 20 m away, then holds a constant false offset (which passes the
    drift and jump tests). Re-admission must compare against the pre-attack offset."""
    rng = random.Random(3)
    mon = GnssIntegrityMonitor()

    def off(t: float) -> Vec3:
        return Vec3(min(20.0, max(0.0, t - 30)), 0, 0)  # drag 1 m/s from t=30 to t=50, then hold

    events = _feed(mon, 0, 200, off, rng)
    assert events and events[0][1] is Anomaly.SPOOFING_SUSPECTED
    assert all(a is not Anomaly.SOURCE_RESTORED for _, a in events)
    assert not mon.trusted


def test_readmitted_when_spoofer_stops() -> None:
    rng = random.Random(4)
    mon = GnssIntegrityMonitor()
    events = _feed(mon, 0, 120, lambda t: Vec3(0, 40, 0) if 30 <= t < 60 else Vec3(), rng)
    kinds = [a for _, a in events]
    assert kinds == [Anomaly.SPOOFING_SUSPECTED, Anomaly.SOURCE_RESTORED]
    assert mon.trusted


def test_slow_drag_below_drift_bound_is_a_known_blind_spot() -> None:
    """Documents the limit honestly: a drag slower than assumed VIO drift is not caught
    by this monitor alone (map-matching in P1 closes this gap)."""
    cfg = IntegrityConfig()
    mon = GnssIntegrityMonitor(cfg)
    # stationary drone: allowed drift is the random walk; drag well inside it over a window
    events = _feed(mon, 0, 120, lambda t: Vec3(0.02 * t, 0, 0), random.Random(5))
    assert events == []


def test_fails_closed_after_long_vio_only_flight() -> None:
    """After flying far on VIO alone, the monitor cannot re-verify GNSS and keeps it rejected."""
    def outage_then_return(flown_m: float) -> bool:
        mon = GnssIntegrityMonitor()
        mon.mark_lost(0.0)
        steps = int(flown_m / 1.0)
        for _ in range(steps):  # fly on VIO only, 1 m per step, no GNSS
            mon.add_vio(Vec3(1.0, 0, 0))
        t = steps * 0.1
        for i in range(100):  # GNSS returns and agrees perfectly with VIO for 20 s
            v = mon.update(t + i * 0.2, Vec3(), 1.5, Vec3())
        return v.trusted

    assert outage_then_return(500)  # short outage: VIO can still vouch -> re-admitted
    assert not outage_then_return(4000)  # 4 km: drift allowance ~20 m > cap -> fail closed


def test_jam_then_spoof_requires_readmission() -> None:
    rng = random.Random(6)
    mon = GnssIntegrityMonitor()
    _feed(mon, 0, 30, lambda t: Vec3(), rng)
    mon.mark_lost(32)
    assert not mon.trusted
    # receiver re-acquires a spoofed signal 30 m off: must stay rejected
    events = _feed(mon, 35, 80, lambda t: Vec3(30, 0, 0), rng)
    assert events == [] and not mon.trusted
