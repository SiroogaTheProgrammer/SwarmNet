"""E2: GNSS interference mapping.

Two halves of one mission, each a normal extension:

* ``GnssObserver`` runs on every drone. It reports where it sees GNSS signal
  quality depressed (C/N0 samples), where it lost GNSS, and where its backbone
  flagged spoofing. It reuses the backbone's own integrity signals: the drone
  protects itself first, then shares what it learned.
* ``GnssMapper`` runs on the ground. It fuses reports from all drones:
  - **jammers** are located by fitting a free-space model to C/N0 depression:
    ``J/N(d) = P - 20 log10(d)``, solved by grid search for position and power;
  - **spoofing zones** are estimated from where drones *first* flagged spoofing
    (those points lie near the zone boundary).

Honest limits: the jammer fit assumes free-space propagation and a calibrated
nominal C/N0 (a real receiver must learn its baseline per satellite geometry);
terrain shadowing and multipath bias it. The spoofer estimate needs drones to
enter the zone from several sides, and is crude with fewer than ~3 onsets.
"""

from __future__ import annotations

import math

from swarmnet.contracts import (
    EXT_ALERTS,
    EXT_DETECTIONS,
    NAV_INTEGRITY,
    NAV_POSE,
    SENSOR_GNSS,
    TASK_REQUESTS,
    Alert,
    Anomaly,
    Detection,
    Extension,
    GnssFix,
    Manifest,
    NavIntegrityEvent,
    PoseEstimate,
    Severity,
    TaskRequest,
    Vec3,
)

KIND_SAMPLE = "gnss.cn0_sample"
KIND_LOSS = "gnss.loss"
KIND_SPOOF_ONSET = "gnss.spoof_onset"
KIND_JAMMER = "gnss.jammer"
KIND_SPOOF_ZONE = "gnss.spoof_zone"


class GnssObserver(Extension):
    manifest = Manifest(
        name="gnss_observer",
        version="0.1.0",
        contract="0.2",
        description="Drone side of E2: report C/N0 depression, GNSS loss and spoofing onsets.",
        consumes=(SENSOR_GNSS, NAV_POSE, NAV_INTEGRITY),
        produces=(EXT_DETECTIONS,),
        requires_sensors=("gnss",),
        capabilities=("gnss.observe",),
        config_schema={"nominal_cn0_dbhz": 42.0, "min_depression_db": 3.0, "sample_interval_s": 2.0},
    )

    def configure(self, ctx) -> None:
        super().configure(ctx)
        self._pose: PoseEstimate | None = None
        self._fix: GnssFix | None = None
        self._last_sample = -1e9
        ctx.subscribe(NAV_POSE, self._on_pose)
        ctx.subscribe(SENSOR_GNSS, self._on_fix)
        ctx.subscribe(NAV_INTEGRITY, self._on_integrity)

    def _on_fix(self, fix: GnssFix) -> None:
        self._fix = fix

    def _on_pose(self, pose: PoseEstimate) -> None:
        if pose.node_id != self.ctx.node_id:
            return
        self._pose = pose
        ctx, fix = self.ctx, self._fix
        if fix is None or pose.stamp - fix.stamp > 1.0:
            return
        if pose.stamp - self._last_sample < ctx.config["sample_interval_s"]:
            return
        depression = ctx.config["nominal_cn0_dbhz"] - fix.cn0_dbhz
        if depression < ctx.config["min_depression_db"]:
            return
        self._last_sample = pose.stamp
        ctx.publish(
            EXT_DETECTIONS,
            Detection(
                pose.stamp,
                ctx.node_id,
                self.manifest.name,
                KIND_SAMPLE,
                0.5,
                position=pose.position,
                sensor_pose=pose,
                attributes={
                    "cn0": fix.cn0_dbhz,
                    "depression_db": depression,
                    "pos_sigma_m": max(pose.sigma.x, pose.sigma.y),
                },
            ),
        )

    def _on_integrity(self, ev: NavIntegrityEvent) -> None:
        kind = {
            Anomaly.SPOOFING_SUSPECTED: KIND_SPOOF_ONSET,
            Anomaly.JAMMING_SUSPECTED: KIND_LOSS,
            Anomaly.SOURCE_LOST: KIND_LOSS,
        }.get(ev.anomaly)
        if kind is None or ev.source != "gnss" or ev.node_id != self.ctx.node_id:
            return
        self.ctx.publish(
            EXT_DETECTIONS,
            Detection(
                ev.stamp,
                self.ctx.node_id,
                self.manifest.name,
                kind,
                ev.confidence,
                position=ev.pose_at_event,
                sensor_pose=self._pose,
            ),
        )


# ------------------------------------------------------------------------------ ground side


def cluster(points: list[Vec3], link_m: float) -> list[list[int]]:
    """Single-linkage clustering; returns lists of indices."""
    n, seen, out = len(points), set(), []
    for i in range(n):
        if i in seen:
            continue
        group, stack = [], [i]
        seen.add(i)
        while stack:
            j = stack.pop()
            group.append(j)
            for k in range(n):
                if k not in seen and (points[j] - points[k]).norm_h() <= link_m:
                    seen.add(k)
                    stack.append(k)
        out.append(sorted(group))
    return out


def fit_jammer(
    samples: list[tuple[Vec3, float]], margin_m: float = 800.0
) -> tuple[Vec3, float, float, float]:
    """Fit ``J/N_i = P - 20 log10(d_i)`` to (position, J/N dB) samples.

    Returns (position, power_db, rms_residual_db, sigma_m). For a candidate position
    the best P is the mean of ``J/N_i + 20 log10 d_i``; the cost is their spread.
    ``sigma_m`` comes from the shape of the cost surface: the RMS distance of all grid
    points whose cost is within the 68 % confidence region (delta-chi2 = 2.3 for two
    unknowns, noise estimated from the residual). With samples from only one side
    the region is a long valley and sigma is large - which is the honest answer.
    """
    xs = [p.x for p, _ in samples]
    ys = [p.y for p, _ in samples]

    def cost(x: float, y: float) -> tuple[float, float]:
        vals = [jn + 20 * math.log10(max(10.0, math.hypot(p.x - x, p.y - y))) for p, jn in samples]
        mean = sum(vals) / len(vals)
        return sum((v - mean) ** 2 for v in vals), mean

    grid: list[tuple[float, float, float, float]] = []  # (cost, P, x, y)
    step = 50.0
    x0, x1, y0, y1 = min(xs) - margin_m, max(xs) + margin_m, min(ys) - margin_m, max(ys) + margin_m
    y = y0
    while y <= y1:
        x = x0
        while x <= x1:
            c, p = cost(x, y)
            grid.append((c, p, x, y))
            x += step
        y += step
    best = min(grid)
    for fine in (10.0, 2.5):  # local refinement
        cx, cy = best[2], best[3]
        for i in range(-5, 6):
            for j in range(-5, 6):
                c, p = cost(cx + i * fine, cy + j * fine)
                if c < best[0]:
                    best = (c, p, cx + i * fine, cy + j * fine)
    n = len(samples)
    noise2 = max(best[0] / max(1, n - 3), 0.25)  # residual variance, floored at (0.5 dB)^2
    limit = best[0] + 2.3 * noise2
    region = [(x, y) for c, _, x, y in grid if c <= limit]
    sigma = (
        math.sqrt(sum((x - best[2]) ** 2 + (y - best[3]) ** 2 for x, y in region) / len(region))
        if region
        else 0.0
    )
    sigma = max(sigma, step / 2)
    on_edge = best[2] <= x0 + step or best[2] >= x1 - step or best[3] <= y0 + step or best[3] >= y1 - step
    if on_edge:
        sigma = max(sigma, margin_m)  # optimum at the search boundary: essentially unconstrained
    return Vec3(best[2], best[3], 0.0), best[1], math.sqrt(best[0] / n), sigma


class GnssMapper(Extension):
    manifest = Manifest(
        name="gnss_mapper",
        version="0.1.0",
        contract="0.3",
        description="Ground side of E2: locate jammers and spoofing zones from all drones' reports.",
        consumes=(EXT_DETECTIONS,),
        produces=(EXT_DETECTIONS, EXT_ALERTS, TASK_REQUESTS),
        capabilities=("gnss.interference_map",),
        config_schema={
            "fit_interval_s": 10.0,
            "min_samples": 6,
            "cluster_link_m": 1200.0,
            "max_samples": 120,
            "max_rms_db": 3.0,
            "loss_threshold_db": 14.0,
            "nominal_cn0_dbhz": 42.0,
            "min_onset_spread_m": 150.0,
            "prior_zone_radius_m": 300.0,
            "survey_request_sigma_m": 60.0,
            "survey_request_interval_s": 120.0,
        },
    )

    def configure(self, ctx) -> None:
        super().configure(ctx)
        self._samples: list[tuple[float, Vec3, float]] = []  # (t, pos, J/N dB)
        self._onsets: list[Vec3] = []
        self._seen: set[tuple[int, str, float]] = set()
        self._last_fit = -1e9
        self._dirty = False
        self._ids: dict[str, list[tuple[int, Vec3]]] = {KIND_JAMMER: [], KIND_SPOOF_ZONE: []}
        self._last_request: dict[int, float] = {}
        ctx.subscribe(EXT_DETECTIONS, self._on_detection)
        ctx.every(ctx.config["fit_interval_s"], self._on_timer)

    def _on_timer(self) -> None:
        if self._dirty:
            self._fit(self.ctx.now())

    def _on_detection(self, d: Detection) -> None:
        if d.node_id == self.ctx.node_id or d.position is None:
            return
        key = (d.node_id, d.kind, d.stamp)
        if key in self._seen:
            return  # duplicate (e.g. retransmitted after a link outage)
        self._seen.add(key)
        if d.kind == KIND_SAMPLE:
            dep = d.attributes["depression_db"]
            if dep > 0.5:
                jn = 10 * math.log10(10 ** (dep / 10) - 1)  # undo C/N0 saturation: J/N from depression
                self._samples.append((d.stamp, d.position, jn))
                self._dirty = True
        elif d.kind == KIND_SPOOF_ONSET:
            self._onsets.append(d.position)
            self._dirty = True

    def _stable_id(self, kind: str, pos: Vec3) -> tuple[int, bool]:
        known = self._ids[kind]
        for i, (cid, p) in enumerate(known):
            if (p - pos).norm_h() < 400:
                known[i] = (cid, pos)
                return cid, False
        cid = len(known) + 1
        known.append((cid, pos))
        return cid, True

    def _fit(self, now: float) -> None:
        cfg, ctx = self.ctx.config, self.ctx
        self._last_fit, self._dirty = now, False
        pts = [p for _, p, _ in self._samples]
        for group in cluster(pts, cfg["cluster_link_m"]):
            if len(group) < cfg["min_samples"]:
                continue
            chosen = sorted(group, key=lambda i: -self._samples[i][2])[: cfg["max_samples"]]
            samples = [(self._samples[i][1], self._samples[i][2]) for i in chosen]
            pos, power, rms, sigma = fit_jammer(samples)
            if rms > cfg["max_rms_db"]:
                continue  # samples do not fit one free-space emitter: do not publish a guess
            radius = 10 ** ((power - cfg["loss_threshold_db"]) / 20)
            cid, new = self._stable_id(KIND_JAMMER, pos)
            ctx.publish(
                EXT_DETECTIONS,
                Detection(
                    now,
                    ctx.node_id,
                    self.manifest.name,
                    KIND_JAMMER,
                    min(1.0, len(samples) / 30),
                    position=pos,
                    sigma=Vec3(sigma, sigma, 0.0),
                    attributes={
                        "cluster": cid,
                        "power_db": power,
                        "denial_radius_m": radius,
                        "samples": len(samples),
                        "rms_db": rms,
                        "ttl_s": 300.0,
                    },
                ),
            )
            if (
                sigma > cfg["survey_request_sigma_m"]
                and now - self._last_request.get(cid, -1e9) >= cfg["survey_request_interval_s"]
            ):
                # Poor geometry: ask for a drone to circle the estimate and collect samples
                # from all sides. A human approves it at the ground station.
                self._last_request[cid] = now
                ctx.publish(
                    TASK_REQUESTS,
                    TaskRequest(
                        now,
                        ctx.node_id,
                        self.manifest.name,
                        "gnss.observe",
                        priority=1,
                        position=pos,
                        ttl_s=cfg["survey_request_interval_s"],
                        details={
                            "reason": f"jammer J{cid} only known to ±{sigma:.0f} m",
                            "radius_m": radius + 150,
                        },
                    ),
                )
            if new:
                ctx.publish(
                    EXT_ALERTS,
                    Alert(
                        now,
                        ctx.node_id,
                        self.manifest.name,
                        Severity.WARNING,
                        f"GNSS jammer located near ({pos.x:.0f}, {pos.y:.0f}) "
                        f"±{sigma:.0f} m, denial radius ~{radius:.0f} m",
                    ),
                )
        for group in cluster(self._onsets, cfg["cluster_link_m"]):
            ps = [self._onsets[i] for i in group]
            c = Vec3.mean(ps)
            r = sum((p - c).norm_h() for p in ps) / len(ps)
            # Onsets lie inside the zone, near where drones entered it. Only if they come from
            # several sides does their centroid say where the centre is; otherwise all we know
            # is "the zone starts around here", so fall back to a typical spoofer radius.
            surrounded = r >= cfg["min_onset_spread_m"]
            sigma = max(30.0, r / math.sqrt(len(ps))) if surrounded else cfg["prior_zone_radius_m"]
            cid, new = self._stable_id(KIND_SPOOF_ZONE, c)
            ctx.publish(
                EXT_DETECTIONS,
                Detection(
                    now,
                    ctx.node_id,
                    self.manifest.name,
                    KIND_SPOOF_ZONE,
                    min(1.0, len(ps) / 5),
                    position=c,
                    sigma=Vec3(sigma, sigma, 0.0),
                    attributes={"cluster": cid, "radius_m": r, "onsets": len(ps), "ttl_s": 300.0},
                ),
            )
            if new:
                extent = f"radius ~{r:.0f} m" if surrounded else "extent unknown"
                ctx.publish(
                    EXT_ALERTS,
                    Alert(
                        now,
                        ctx.node_id,
                        self.manifest.name,
                        Severity.CRITICAL,
                        f"GNSS spoofing near ({c.x:.0f}, {c.y:.0f}) ±{sigma:.0f} m, "
                        f"{extent} ({len(ps)} detection{'s' if len(ps) > 1 else ''})",
                    ),
                )
