"""E1: RF fingerprinting - tell transmitters apart by their hardware quirks, and locate them.

**Drone side - ``RfFingerprinter``** (numpy). For every received burst
(``sensors/iq``):

  1. find the preamble with a lag-16 autocorrelation (its 16-symbol pattern
     repeats 8 times), which also gives a coarse frequency offset;
  2. remove it, refine with a lag-64 autocorrelation (ambiguity resolved by the
     coarse estimate);
  3. least-squares fit ``r = a s + b conj(s) + c`` on the known preamble. The
     ratios ``b/a`` (IQ imbalance) and ``c/a`` (DC leakage) do not depend on the
     unknown channel gain and phase; with the frequency offset (in ppm) they
     form a 5-number fingerprint, each with a noise estimate from the fit
     residual.

Bursts with matching fingerprints are averaged over ``report_interval_s`` and
reported (``rf.fingerprint``) with mean RSSI and the drone's pose. The measured
frequency offset includes the drone's own oscillator error: small while GNSS
disciplines it, growing while the drone is jammed, and the report says so
(``lo_sigma_ppm``), so the ground weighs it correctly.

**Ground side - ``RfRegistry``.** An open-set registry of emitter identities.
A report joins the identity whose fingerprint it matches (chi-square gate on
all five numbers, with both uncertainties); otherwise it starts a tentative
identity, confirmed after reports from ``confirm_reports`` windows. A report
that matches two identities is dropped: mixing two transmitters' signal
strengths would bias both locations. Each
identity is located from RSSI at the reporting drones (free-space fit with
unknown transmit power, honest sigma from the cost-surface region).

Honest limits: in simulation the impairment model is the one the fingerprint
measures - real hardware adds temperature drift, power-dependent PA
nonlinearity and receiver IQ imbalance, so real separation will be worse and
needs calibration. A transmitter that deliberately randomises its impairments
(or a software-defined one) defeats this. RSSI geolocation assumes free space;
terrain and buildings bias it. Even in simulation 1-3 % of published locations
briefly sit beyond 3 sigma (the cost surface has long flat valleys, so the
reported sigma is the larger of the 1-sigma blob and the 2-sigma reach).
"""

from __future__ import annotations

import dataclasses
import math
import random

from swarmnet.contracts import (
    EXT_ALERTS,
    EXT_DETECTIONS,
    NAV_POSE,
    SENSOR_IQ,
    Alert,
    Detection,
    Extension,
    Health,
    IqBurst,
    Manifest,
    PoseEstimate,
    Severity,
    Vec3,
)

KIND_FINGERPRINT = "rf.fingerprint"
# How far a transmitter's fingerprint wanders on its own (temperature, supply voltage): an
# identity is never more certain than this, or tiny drifts would split it into duplicates.
FEATURE_FLOOR = (0.05, 0.003, 0.003, 0.004, 0.004)
KIND_EMITTER = "rf.emitter"
FEATURES = ("cfo_ppm", "iq_re", "iq_im", "dc_re", "dc_im")

# The protocol's public preamble (as any receiver of this protocol knows it).
_r = random.Random(1234)
PATTERN = [complex(_r.choice((-1, 1)), _r.choice((-1, 1))) / math.sqrt(2) for _ in range(16)]
PREAMBLE = PATTERN * 8


def fingerprint(burst: IqBurst) -> tuple[list[float], list[float]] | None:
    """(features, 1-sigma per feature) of one burst, or None if no preamble is found."""
    import numpy as np

    raw = np.frombuffer(burst.samples, dtype=np.int8).astype(np.float64) * burst.scale
    r = raw[0::2] + 1j * raw[1::2]
    n_pre, lag, fs = len(PREAMBLE), 16, burst.sample_rate_hz
    if len(r) < n_pre + 32:
        return None
    # 1. timing + coarse CFO: lag-16 autocorrelation over 96 samples peaks at the preamble start
    prod = r[lag:] * np.conj(r[:-lag])
    win = n_pre - 2 * lag
    csum = np.concatenate([[0], np.cumsum(prod)])
    psum = np.concatenate([[0], np.cumsum(np.abs(r) ** 2)])
    starts = np.arange(0, min(40, len(prod) - win))
    p = csum[starts + win] - csum[starts]
    energy = psum[starts + win + lag] - psum[starts]
    metric = np.abs(p) / np.maximum(energy, 1e-12)
    k = int(starts[np.argmax(metric)])
    if metric.max() < 0.25:
        return None
    w_coarse = np.angle(p[k - starts[0]]) / lag  # rad per sample
    # 2. timing: the lag-16 metric plateaus over a whole pattern period, so pick the start by
    # coherent correlation with the full known preamble (a start off by one period overlaps
    # only 7 of 8 repeats and pulls payload into the fit)
    pre = np.array(PREAMBLE)
    ramp = np.exp(-1j * w_coarse * np.arange(n_pre))
    best_k, best_c = k, -1.0
    for kk in range(0, min(len(r) - n_pre, k + lag) + 1):
        c = abs(np.vdot(pre, r[kk : kk + n_pre] * ramp))
        if c > best_c:
            best_k, best_c = kk, c
    # fine CFO with lag 64 on the aligned, coarsely derotated preamble
    seg = r[best_k : best_k + n_pre] * ramp
    w = w_coarse + np.angle(np.sum(seg[64:] * np.conj(seg[:-64]))) / 64
    seg = r[best_k : best_k + n_pre] * np.exp(-1j * w * np.arange(n_pre))
    # 3. least squares: seg = a * s + b * conj(s) + c
    x = np.stack([pre, np.conj(pre), np.ones(n_pre)], axis=1)
    coef, *_ = np.linalg.lstsq(x, seg, rcond=None)
    a, b, c = coef
    resid = seg - x @ coef
    noise = float(np.sum(np.abs(resid) ** 2) / max(1, n_pre - 3))
    if abs(a) < 1e-9:
        return None
    rel = math.sqrt(noise / n_pre) / abs(a)  # 1-sigma of b/a and c/a per component
    cfo_ppm = w * fs / (2 * math.pi) / burst.center_hz * 1e6
    snr = abs(a) ** 2 / max(noise, 1e-12)
    cfo_sigma = (fs / (2 * math.pi * 64)) / math.sqrt(snr * (n_pre - 64)) / burst.center_hz * 1e6
    ra, rc = b / a, c / a
    iq_s = rel / math.sqrt(2)
    dc_s = 1.3 * iq_s  # measured: quantisation and AGC make DC ~25 % noisier than the fit alone says
    return [cfo_ppm, ra.real, ra.imag, rc.real, rc.imag], [cfo_sigma, iq_s, iq_s, dc_s, dc_s]


def _floored(sig: list[float]) -> list[float]:
    return [max(a, b) for a, b in zip(sig, FEATURE_FLOOR, strict=True)]


def _d2(m1, s1, m2, s2) -> float:
    return sum((a - b) ** 2 / (sa**2 + sb**2) for a, sa, b, sb in zip(m1, s1, m2, s2, strict=True))


class _Acc:
    """Inverse-variance running mean of fingerprints."""

    __slots__ = ("wsum", "msum", "n", "rssi", "last", "where")

    def __init__(self) -> None:
        self.wsum, self.msum, self.n, self.rssi, self.last = [0.0] * 5, [0.0] * 5, 0, [], 0.0
        self.where: list = []  # receiver position at each burst

    def add(self, m, s, rssi: float, t: float, where=None) -> None:
        if where is not None:
            self.where.append(where)
        for k in range(5):
            w = 1.0 / s[k] ** 2
            self.wsum[k] += w
            self.msum[k] += w * m[k]
        self.n += 1
        self.rssi.append(rssi)
        self.last = t

    @property
    def mean(self) -> list[float]:
        return [ms / w for ms, w in zip(self.msum, self.wsum, strict=True)]

    @property
    def sigma(self) -> list[float]:
        return [1 / math.sqrt(w) for w in self.wsum]


class RfFingerprinter(Extension):
    manifest = Manifest(
        name="rf_fingerprinter",
        version="0.1.0",
        contract="0.5",
        description="E1 drone side: fingerprint transmitters from SDR bursts (CFO, IQ imbalance, DC).",
        consumes=(SENSOR_IQ, NAV_POSE),
        produces=(EXT_DETECTIONS,),
        requires_sensors=("sdr",),
        capabilities=("rf.fingerprint",),
        config_schema={
            "report_interval_s": 4.0,
            "min_bursts": 3,
            "gate": 20.5,
            "lo_sigma_gnss_ppm": 0.03,
            "lo_drift_ppm_per_sqrt_min": 0.05,
        },
    )

    def configure(self, ctx) -> None:
        super().configure(ctx)
        self._pose: PoseEstimate | None = None
        self._last_gnss_t: float | None = None
        self._groups: list[_Acc] = []
        self._no_numpy = False
        self.bursts = self.unsynced = 0
        ctx.subscribe(NAV_POSE, self._on_pose)
        ctx.subscribe(SENSOR_IQ, self._on_burst)
        ctx.every(ctx.config["report_interval_s"], self._report)

    def health(self) -> Health:
        return Health.DEGRADED if self._no_numpy else Health.OK

    def _on_pose(self, p: PoseEstimate) -> None:
        if p.node_id == self.ctx.node_id:
            self._pose = p
            if "gnss" in p.active_sources:
                self._last_gnss_t = p.stamp

    def lo_sigma_ppm(self) -> float:
        """Uncertainty this receiver adds to a frequency offset: its own oscillator (tight while
        GNSS disciplines it, drifting while jammed) plus Doppler from its own speed (the direction
        to the transmitter is unknown, so the full speed counts)."""
        cfg = self.ctx.config
        if self._last_gnss_t is None:
            return 1.0  # never disciplined: the oscillator is only as good as its factory spec
        minutes = max(0.0, self.ctx.now() - self._last_gnss_t) / 60.0
        free_run = cfg["lo_drift_ppm_per_sqrt_min"] * math.sqrt(minutes) * 3
        drift = math.hypot(cfg["lo_sigma_gnss_ppm"], free_run)
        speed = self._pose.velocity.norm_h() if self._pose is not None else 0.0
        return math.hypot(drift, speed / 299_792_458.0 * 1e6)

    def _on_burst(self, b: IqBurst) -> None:
        if self._no_numpy:
            return
        try:
            fp = fingerprint(b)
        except ImportError:
            self._no_numpy = True
            self.ctx.log.warning("numpy missing: RF fingerprinting disabled (pip install -e '.[vision]')")
            return
        self.bursts += 1
        if fp is None:
            self.unsynced += 1
            return
        m, s = fp
        best = min(self._groups, key=lambda g: _d2(g.mean, g.sigma, m, s), default=None)
        if best is None or _d2(best.mean, best.sigma, m, s) > self.ctx.config["gate"]:
            best = _Acc()
            self._groups.append(best)
        best.add(m, s, b.rssi_dbm, b.stamp, self._pose.position if self._pose is not None else None)

    def _report(self) -> None:
        cfg, ctx = self.ctx.config, self.ctx
        if self._pose is not None:
            lo = self.lo_sigma_ppm()
            for g in self._groups:
                if g.n < cfg["min_bursts"]:
                    continue
                rssi = sum(g.rssi) / len(g.rssi)  # mean in dB: matches the log-distance model
                mean, sigma = g.mean, g.sigma
                # where the bursts were heard, not where the drone is now (it flew up to ~50 m since)
                pose = self._pose
                if g.where:
                    w = g.where
                    pose = dataclasses.replace(
                        pose,
                        position=Vec3(
                            sum(p.x for p in w) / len(w),
                            sum(p.y for p in w) / len(w),
                            sum(p.z for p in w) / len(w),
                        ),
                    )
                ctx.publish(
                    EXT_DETECTIONS,
                    Detection(
                        ctx.now(),
                        ctx.node_id,
                        self.manifest.name,
                        KIND_FINGERPRINT,
                        1.0,
                        sensor_pose=pose,
                        attributes={
                            **{f: round(v, 6) for f, v in zip(FEATURES, mean, strict=True)},
                            **{f"{f}_sigma": round(v, 6) for f, v in zip(FEATURES, sigma, strict=True)},
                            "lo_sigma_ppm": round(lo, 4),
                            "bursts": g.n,
                            "rssi_dbm": round(rssi, 2),
                        },
                    ),
                )
        self._groups = []


class _Identity:
    def __init__(self, iid: int, now: float) -> None:
        self.iid, self.first, self.acc = iid, now, _Acc()
        self.reports: list[tuple[Vec3, float, float]] = []  # (drone position, rssi, time)
        self.windows = 0
        self.confirmed = False
        self.position: Vec3 | None = None
        self.sigma_m = math.inf
        self.located_n = -1
        self.reporters: set[int] = set()


class RfRegistry(Extension):
    manifest = Manifest(
        name="rf_registry",
        version="0.1.0",
        contract="0.5",
        description="E1 ground side: open-set registry of emitter fingerprints; RSSI geolocation.",
        consumes=(EXT_DETECTIONS,),
        produces=(EXT_DETECTIONS, EXT_ALERTS),
        capabilities=("rf.identify", "rf.geolocate"),
        config_schema={
            "gate": 25.0,
            "confirm_reports": 3,
            "rssi_sigma_db": 2.0,
            "grid_m": 20.0,
            "search_m": 1500.0,
            "update_interval_s": 4.0,
            "report_ttl_s": 120.0,
            "tentative_ttl_s": 60.0,
            "min_drones": 2,
        },
    )

    def configure(self, ctx) -> None:
        super().configure(ctx)
        self.identities: list[_Identity] = []
        self._next = 1
        self.ambiguous = 0
        ctx.subscribe(EXT_DETECTIONS, self._on_detection)
        ctx.every(ctx.config["update_interval_s"], self._update)

    def _on_detection(self, d: Detection) -> None:
        if d.kind != KIND_FINGERPRINT or d.sensor_pose is None or d.node_id == self.ctx.node_id:
            return
        a, now = d.attributes, self.ctx.now()
        m = [float(a[f]) for f in FEATURES]
        s = [float(a[f"{f}_sigma"]) for f in FEATURES]
        s[0] = math.hypot(s[0], float(a.get("lo_sigma_ppm", 0.0)))  # receiver oscillator uncertainty
        gate = self.ctx.config["gate"]
        matches = sorted(
            (_d2(i.acc.mean, _floored(i.acc.sigma), m, s), k) for k, i in enumerate(self.identities)
        )
        matches = [(d2, k) for d2, k in matches if d2 <= gate]
        if len(matches) > 1:
            # fits two identities (e.g. a jammed drone's drifting oscillator blurs two units of one
            # model): using it would mix their signal strengths, so it updates neither
            self.ambiguous += 1
            return
        if matches:
            best = self.identities[matches[0][1]]
        else:
            best = _Identity(0, now)
            self.identities.append(best)
        for k in range(5):  # one report = one weighted sample of the identity's fingerprint
            w = 1.0 / s[k] ** 2
            best.acc.wsum[k] += w
            best.acc.msum[k] += w * m[k]
        best.acc.n += 1
        best.windows += 1
        best.reports.append((d.sensor_pose.position, float(a["rssi_dbm"]), d.stamp))
        best.reporters.add(d.node_id)
        if not best.confirmed and best.windows >= self.ctx.config["confirm_reports"]:
            best.confirmed = True
            best.iid, self._next = self._next, self._next + 1

    def _locate(self, ident: _Identity) -> None:
        """Free-space RSSI fit with unknown transmit power: coarse grid, then fine around the best cell.
        Sigma comes from the region within 2.3 of the minimum cost (1 sigma, 2 dof)."""
        cfg = self.ctx.config
        pts = ident.reports[-40:]
        if len(pts) < 3 or max((p - pts[0][0]).norm_h() for p, _, _ in pts) < 50:
            return
        sig2 = cfg["rssi_sigma_db"] ** 2

        def grid(cx: float, cy: float, half: float, step: float) -> list[tuple[float, float, float]]:
            out, n = [], int(2 * half / step) + 1
            for i in range(n):
                x = cx - half + i * step
                for j in range(n):
                    y = cy - half + j * step
                    pl = [
                        rssi + 20 * math.log10(max(1.0, math.hypot(p.x - x, p.y - y))) for p, rssi, _ in pts
                    ]
                    p_hat = sum(pl) / len(pl)  # best transmit power for this cell
                    out.append((sum((v - p_hat) ** 2 for v in pl) / sig2, x, y))
            return out

        def region_sigma(cells, best) -> float:
            """1-sigma radius from the cost surface. RMS radius of the 1-sigma region (2 dof), but
            never less than the reach of the 2-sigma region / 2.49: RSSI cost surfaces have long flat
            valleys, where the 1-sigma blob alone understated errors by up to 8x in testing."""
            d1 = [math.hypot(x - best[1], y - best[2]) for c, x, y in cells if c <= best[0] + 2.3]
            d2 = [math.hypot(x - best[1], y - best[2]) for c, x, y in cells if c <= best[0] + 6.18]
            rms = math.sqrt(sum(d * d for d in d1) / len(d1))
            return max(rms, max(d2) / 2.49)

        cx = sum(p.x for p, _, _ in pts) / len(pts)
        cy = sum(p.y for p, _, _ in pts) / len(pts)
        coarse = grid(cx, cy, cfg["search_m"], 4 * cfg["grid_m"])
        best_c = min(coarse)
        fine_half = 8 * cfg["grid_m"]
        fine = grid(best_c[1], best_c[2], fine_half, cfg["grid_m"] / 2)
        best = min(fine)
        sigma = region_sigma(fine, best)
        if sigma > 0.5 * fine_half:  # the 1-sigma region spills out of the fine window: use the coarse one
            sigma = max(sigma, region_sigma(coarse, best_c))
        ident.position = Vec3(best[1], best[2], 0.0)
        ident.sigma_m = max(cfg["grid_m"] / 2, sigma)
        ident.located_n = len(ident.reports)

    def _update(self) -> None:
        cfg, ctx, now = self.ctx.config, self.ctx, self.ctx.now()
        self.identities = [
            i for i in self.identities if i.confirmed or now - i.first <= cfg["tentative_ttl_s"]
        ]
        for ident in self.identities:
            ident.reports = [r for r in ident.reports if now - r[2] <= cfg["report_ttl_s"]]
            if not ident.confirmed or not ident.reports or len(ident.reporters) < cfg["min_drones"]:
                continue
            was_located = ident.position is not None
            if ident.located_n != len(ident.reports):
                self._locate(ident)
            if ident.position is None:
                continue
            fp = ident.acc.mean
            if not was_located:
                where = f"({ident.position.x:.0f}, {ident.position.y:.0f}) ±{ident.sigma_m:.0f} m"
                ctx.publish(
                    EXT_ALERTS,
                    Alert(
                        now,
                        ctx.node_id,
                        self.manifest.name,
                        Severity.WARNING,
                        f"Emitter E{ident.iid} identified near {where}: CFO "
                        f"{fp[0]:+.2f} ppm, IQ |{math.hypot(fp[1], fp[2]):.3f}|",
                    ),
                )
            ctx.publish(
                EXT_DETECTIONS,
                Detection(
                    now,
                    ctx.node_id,
                    self.manifest.name,
                    KIND_EMITTER,
                    min(1.0, ident.windows / 10),
                    position=ident.position,
                    sigma=Vec3(ident.sigma_m, ident.sigma_m, 0.0),
                    attributes={
                        "cluster": ident.iid,
                        "ttl_s": 30.0,
                        "reports": ident.windows,
                        **{f: round(v, 5) for f, v in zip(FEATURES, fp, strict=True)},
                    },
                ),
            )
