"""E3: small-drone detection from pixels, and multi-drone triangulation with ghost rejection.

**Drone side - ``SmallUavDetector``.** Two inputs:

  * ``sensors/eo_frames``: full 360-degree frames from the sky camera ring.
    ``find_candidates`` keeps a per-pixel running background (the ring is
    world-aligned, so clouds stay put), flags pixels darker than the background
    by more than ``detect_sigma`` x the robust noise, groups them into blobs and
    cuts a 15x15 chip around each;
  * ``sensors/eo_chips``: such chips handed over directly (the simulator's fast
    path).

From each chip it measures contrast-to-noise, blob area, aspect ratio and the
integrated signal. Chips are tracked by bearing (with a bearing-rate
prediction). Once a track has 4 frames, a **learned classifier** - a small
neural network over 8 track features (contrast, size, shape and its variation,
flicker of the integrated signal, and how erratically the bearing moves) - decides
"drone" or "bird". Weights live in ``model.json``, trained offline on simulated
drone and bird tracks (``tools/train_uav_classifier.py``); validation numbers
are stored with them. The old hand-written rule stays available
(``classifier = "rule"``) for comparison. Confirmed tracks are reported as
*bearings* from the drone's estimated pose.

**Ground side - ``BearingTriangulator``.** Intersects bearings from different
drones, clusters the intersections, and feeds them to **tracks** with a
constant-velocity (alpha-beta) filter. A candidate only becomes a reported track
after several consistent updates at a plausible speed. Ghosts - intersections of
bearings that belong to *different* targets - jump around as the geometry
changes, so they fail the consistency test and are never confirmed. Tracks
coast briefly through missed updates, so one target keeps one id.

Why this depends on the backbone: a bearing ray starts at the drone's *estimated*
position. A spoofed drone draws its rays from the wrong place.

Honest limits: the classifier is trained on *simulated* drones and birds, so its
numbers say how well it separates this simulator's physics, not real footage;
it would need retraining on real imagery. Faint, sub-pixel objects are the hard
case (about a third of distant drones are not confirmed at a 3 % bird pass rate).
Background subtraction absorbs anything that does not move, so a **hovering**
drone fades out of the frame detector (tested as a known blind spot). The sky
ring covers a horizon band (-1 to +5 degrees); targets well above or below the
drone are outside it. With two targets on one bearing line ghosts can persist.
Frames need numpy (``vision`` extra); without it the detector reports DEGRADED and
still handles chips.
"""

from __future__ import annotations

import json
import math
import statistics
from pathlib import Path

from swarmnet.contracts import (
    EXT_ALERTS,
    EXT_DETECTIONS,
    NAV_POSE,
    SENSOR_EO,
    SENSOR_EO_CHIPS,
    SENSOR_EO_FRAMES,
    Alert,
    Detection,
    EoChip,
    EoContact,
    EoFrame,
    Extension,
    Health,
    Manifest,
    PoseEstimate,
    Severity,
    Vec3,
)

KIND_BEARING = "uav.small"
KIND_TRACK = "uav.track"


def _angdiff(a: float, b: float) -> float:
    return abs((a - b + math.pi) % (2 * math.pi) - math.pi)


def chip_measure(pixels) -> tuple[float, float, float, float]:
    """(contrast-to-noise ratio, blob area [px], aspect ratio, integrated signal / noise)."""
    n_r, n_c = len(pixels), len(pixels[0])
    border = [*pixels[0], *pixels[-1], *(row[0] for row in pixels[1:-1]), *(row[-1] for row in pixels[1:-1])]
    bg = sum(border) / len(border)
    noise = max(math.sqrt(sum((v - bg) ** 2 for v in border) / len(border)), 1e-3)
    dev = [[abs(v - bg) for v in row] for row in pixels]
    peak = max(max(row) for row in dev)
    cnr = peak / noise
    thr = max(3 * noise, 0.5 * peak)
    pts = [(r, c, dev[r][c]) for r in range(n_r) for c in range(n_c) if dev[r][c] >= thr]
    if len(pts) < 1:
        return cnr, 0.0, 1.0, 0.0
    w = sum(p[2] for p in pts)
    mr = sum(p[0] * p[2] for p in pts) / w
    mc = sum(p[1] * p[2] for p in pts) / w
    srr = sum((p[0] - mr) ** 2 * p[2] for p in pts) / w + 1 / 12  # +1/12: a single pixel has extent
    scc = sum((p[1] - mc) ** 2 * p[2] for p in pts) / w + 1 / 12
    src = sum((p[0] - mr) * (p[1] - mc) * p[2] for p in pts) / w
    tr, det = srr + scc, srr * scc - src * src
    disc = math.sqrt(max(tr * tr / 4 - det, 0.0))
    l1, l2 = tr / 2 + disc, max(tr / 2 - disc, 1e-6)
    # integrated signal over a fixed 5x5 core around the centroid: flickers when a bird flaps,
    # even when it is smaller than a pixel and has no measurable shape
    r0, c0 = round(mr), round(mc)
    flux = (
        sum(
            dev[r][c]
            for r in range(max(0, r0 - 2), min(n_r, r0 + 3))
            for c in range(max(0, c0 - 2), min(n_c, c0 + 3))
        )
        / noise
    )
    return cnr, float(len(pts)), math.sqrt(l1 / l2), flux


def chip_features(pixels) -> tuple[float, float, float]:
    """(contrast-to-noise ratio, blob area in px, aspect ratio) from an image chip."""
    return chip_measure(pixels)[:3]


FEATURES = (
    "log_cnr",
    "log_area",
    "aspect_median",
    "aspect_std",
    "aspect_max",
    "flux_cv",
    "flux_range",
    "bearing_resid_deg",
)


def _quadratic_residual_rms(ts: list[float], ys: list[float]) -> float:
    """RMS residual of a least-squares quadratic fit (own motion bends a straight track slightly)."""
    n = len(ts)
    if n < 4:
        return 0.0
    x = [t - ts[0] for t in ts]
    # normal equations [sum x^(i+j)] c = [sum y x^i], solved by Gaussian elimination
    a = [
        [sum(v ** (i + j) for v in x) for j in range(3)] + [sum(y * v**i for v, y in zip(x, ys, strict=True))]
        for i in range(3)
    ]
    for col in range(3):
        piv = max(range(col, 3), key=lambda r: abs(a[r][col]))
        if abs(a[piv][col]) < 1e-12:
            return 0.0
        a[col], a[piv] = a[piv], a[col]
        for r in range(3):
            if r != col:
                f = a[r][col] / a[col][col]
                a[r] = [u - f * w for u, w in zip(a[r], a[col], strict=True)]
    c = [a[i][3] / a[i][i] for i in range(3)]
    res = [y - (c[0] + c[1] * v + c[2] * v * v) for v, y in zip(x, ys, strict=True)]
    return math.sqrt(sum(r * r for r in res) / (n - 3))


def track_features(hist: list[tuple[float, float, float, float, float, float]]) -> list[float]:
    """Features of one bearing track. ``hist``: (t, bearing, cnr, area, aspect, flux) per frame."""
    cnrs = [h[2] for h in hist]
    areas = [h[3] for h in hist]
    aspects = [h[4] for h in hist]
    fluxes = [h[5] for h in hist]
    b0 = hist[0][1]
    bearings = [b0 + ((h[1] - b0 + math.pi) % (2 * math.pi) - math.pi) for h in hist]  # unwrapped
    mean_flux = max(statistics.fmean(fluxes), 1e-6)
    return [
        math.log(max(statistics.median(cnrs), 1e-3)),
        math.log1p(statistics.median(areas)),
        statistics.median(aspects),
        statistics.pstdev(aspects),
        max(aspects),
        statistics.pstdev(fluxes) / mean_flux,
        math.log((max(fluxes) + 1.0) / (min(fluxes) + 1.0)),
        math.degrees(_quadratic_residual_rms([h[0] for h in hist], bearings)),
    ]


class Model:
    """Small neural network over ``FEATURES`` (one tanh hidden layer, sigmoid output).

    Trained offline on simulated drone and bird tracks (tools/train_uav_classifier.py);
    inference is plain Python, about a hundred multiply-adds per decision.
    """

    def __init__(self, data: dict) -> None:
        if tuple(data["features"]) != FEATURES:
            raise ValueError(f"model features {data['features']} do not match {FEATURES}")
        self.mean, self.std = data["mean"], data["std"]
        self.w1, self.b1 = data["w1"], data["b1"]  # hidden x features, hidden
        self.w2, self.b2 = data["w2"], data["b2"]  # hidden, scalar
        self.threshold = data.get("threshold", 0.5)
        self.metrics = data.get("metrics", {})

    @classmethod
    def load(cls, path: Path | None = None) -> Model:
        return cls(json.loads((path or MODEL_PATH).read_text(encoding="utf-8")))

    def probability(self, features: list[float]) -> float:
        x = [(f - m) / s for f, m, s in zip(features, self.mean, self.std, strict=True)]
        hidden = [
            math.tanh(b + sum(w * v for w, v in zip(row, x, strict=True)))
            for row, b in zip(self.w1, self.b1, strict=True)
        ]
        z = self.b2 + sum(w * h for w, h in zip(self.w2, hidden, strict=True))
        return 1.0 / (1.0 + math.exp(-max(-30.0, min(30.0, z))))


MODEL_PATH = Path(__file__).with_name("model.json")


def find_candidates(
    frame: EoFrame, state: dict, k_sigma: float = 4.5, alpha: float = 0.1, max_pixels: int = 3000
) -> list[tuple[float, float, tuple[tuple[float, ...], ...]]]:
    """Dark point targets in a full sky frame: (azimuth, elevation, 15x15 chip) per candidate.

    Background: a per-pixel running average (the ring is world-aligned, so clouds
    stay put). Residual below ``-k_sigma`` x robust noise -> candidate pixels ->
    blobs -> chips cut from the frame. Anything that does not move is absorbed into
    the background: a hovering drone fades out (documented blind spot).
    """
    import numpy as np

    img = np.frombuffer(frame.pixels, dtype=np.uint8).reshape(frame.height, frame.width).astype(np.float32)
    img *= 1.0 / 255.0
    bg = state.get("bg")
    if bg is None or bg.shape != img.shape:
        state["bg"] = img.copy()
        return []
    resid = img - bg
    bg += alpha * resid  # in place: update the running background
    sample = resid[::5, ::7]
    noise = max(1.4826 * float(np.median(np.abs(sample - np.median(sample)))), 1e-3)
    rows, cols = np.nonzero(resid < -k_sigma * noise)
    if len(rows) == 0 or len(rows) > max_pixels:
        return []  # nothing, or a scene change (light, sensor) - skip rather than flood the tracker
    strength = -resid[rows, cols]
    blobs: list[list[int]] = []
    for i in np.argsort(-strength):  # strongest first: each blob is seeded by its peak
        r, c = int(rows[i]), int(cols[i])
        for b in blobs:
            if abs(b[0] - r) <= 3 and min(abs(b[1] - c), frame.width - abs(b[1] - c)) <= 3:
                break
        else:
            blobs.append([r, c])
    out = []
    for r, c in blobs[:50]:
        if not 7 <= r < frame.height - 7:
            continue
        cc = np.arange(c - 7, c + 8) % frame.width
        chip = img[r - 7 : r + 8][:, cc]
        out.append(
            (
                frame.azimuth_rad + c * frame.ifov_rad,
                frame.elevation_rad + r * frame.ifov_rad,
                tuple(tuple(float(v) for v in row) for row in chip),
            )
        )
    return out


class SmallUavDetector(Extension):
    manifest = Manifest(
        name="small_uav_detector",
        version="0.3.0",
        contract="0.4",
        description="E3 drone side: find small UAVs in EO frames or chips, classify tracks (learned); "
        "report bearings.",
        consumes=(SENSOR_EO_FRAMES, SENSOR_EO_CHIPS, SENSOR_EO, NAV_POSE),
        produces=(EXT_DETECTIONS,),
        requires_sensors=("camera.eo",),
        capabilities=("uav.detect",),
        config_schema={
            "classifier": "learned",
            "min_probability": None,
            "min_cnr": 4.5,
            "max_aspect_std": 0.35,
            "max_aspect": 2.2,
            "min_frames": 4,
            "min_shape_area_px": 8.0,
            "detect_sigma": 4.5,
            "gate_deg": 4.0,
            "track_timeout_s": 2.5,
            "report_interval_s": 1.0,
            "min_confidence": 0.5,
            "history": 8,
        },
    )

    def configure(self, ctx) -> None:
        super().configure(ctx)
        self._pose: PoseEstimate | None = None
        self._tracks: list[dict] = []
        self._frame_state: dict = {}
        self._no_numpy = False
        self.classified = {"uav": 0, "rejected": 0}
        self.model = Model.load() if ctx.config["classifier"] == "learned" else None
        ctx.subscribe(NAV_POSE, self._on_pose)
        ctx.subscribe(SENSOR_EO_FRAMES, self._on_frame)
        ctx.subscribe(SENSOR_EO_CHIPS, self._on_chip)
        ctx.subscribe(SENSOR_EO, self._on_contact)

    def _on_pose(self, pose: PoseEstimate) -> None:
        if pose.node_id == self.ctx.node_id:
            self._pose = pose

    def _track_for(self, stamp: float, bearing: float) -> dict:
        """Associate a bearing with a track, predicting each track by its bearing rate."""
        cfg = self.ctx.config
        self._tracks = [t for t in self._tracks if stamp - t["last"] <= cfg["track_timeout_s"]]
        gate = math.radians(cfg["gate_deg"])

        def miss(t: dict) -> float:
            return _angdiff(t["bearing"] + t["rate"] * (stamp - t["last"]), bearing)

        track = min((t for t in self._tracks if t["last"] < stamp and miss(t) < gate), key=miss, default=None)
        if track is None:
            track = {"bearing": bearing, "rate": 0.0, "last": stamp, "hist": [], "hits": 0, "reported": -1e9}
            self._tracks.append(track)
        else:
            dt = stamp - track["last"]
            step = (bearing - track["bearing"] + math.pi) % (2 * math.pi) - math.pi
            track["rate"] = 0.5 * track["rate"] + 0.5 * step / dt  # smoothed bearing rate
        track["bearing"], track["last"] = bearing, stamp
        return track

    def health(self) -> Health:
        return Health.DEGRADED if self._no_numpy else Health.OK

    def _on_frame(self, frame: EoFrame) -> None:
        if self._no_numpy:
            return
        try:
            cands = find_candidates(frame, self._frame_state, self.ctx.config["detect_sigma"])
        except ImportError:  # frames need numpy ("vision" extra); chips and contacts still work
            self._no_numpy = True
            self.ctx.log.warning("numpy missing: full EO frames ignored (pip install -e '.[vision]')")
            return
        for az, el, chip in cands:
            self._on_chip(EoChip(frame.stamp, az, el, chip, frame.ifov_rad))

    def _on_chip(self, chip: EoChip) -> None:
        cfg = self.ctx.config
        cnr, area, aspect, flux = chip_measure(chip.pixels)
        if cnr < 0.5 * cfg["min_cnr"]:
            return  # nothing in this window
        track = self._track_for(chip.stamp, chip.bearing_rad)
        obs = (chip.stamp, chip.bearing_rad, cnr, area, aspect, flux)
        track["hist"] = (track["hist"] + [obs])[-cfg["history"] :]
        hist = track["hist"]
        if len(hist) < cfg["min_frames"]:
            return
        if self.model is not None:
            p = self.model.probability(track_features(hist))
            threshold = cfg["min_probability"] if cfg["min_probability"] is not None else self.model.threshold
            is_uav, conf = p >= threshold, p
        else:
            is_uav, conf = self._rule(hist)
        if not is_uav:
            self.classified["rejected"] += 1
            return
        self.classified["uav"] += 1
        self._report(
            track,
            chip.stamp,
            chip.bearing_rad,
            chip.elevation_rad,
            conf,
            {"cnr": statistics.median(h[2] for h in hist), "aspect": statistics.median(h[4] for h in hist)},
        )

    def _rule(self, hist: list) -> tuple[bool, float]:
        """The original hand-written rule, kept for comparison (``classifier = "rule"``)."""
        cfg = self.ctx.config
        cnrs, aspects = [h[2] for h in hist], [h[4] for h in hist]
        bright = statistics.median(cnrs) >= cfg["min_cnr"]
        if statistics.median(h[3] for h in hist) >= cfg["min_shape_area_px"]:
            steady = statistics.pstdev(aspects) <= cfg["max_aspect_std"]
            compact = statistics.median(aspects) <= cfg["max_aspect"]
        else:
            steady = compact = True  # too few pixels for shape to mean anything: contrast only
        margin = min(1.0, statistics.median(cnrs) / (2 * cfg["min_cnr"]))
        return steady and compact and bright, 0.5 + 0.5 * margin

    def _on_contact(self, c: EoContact) -> None:
        """Legacy input: pre-classified contacts (confidence + persistence only)."""
        if c.confidence < self.ctx.config["min_confidence"]:
            return
        track = self._track_for(c.stamp, c.bearing_rad)
        track["hits"] += 1
        if track["hits"] >= 3:
            self._report(track, c.stamp, c.bearing_rad, c.elevation_rad, c.confidence, {})

    def _report(
        self,
        track: dict,
        stamp: float,
        bearing: float,
        elevation: float,
        conf: float,
        attrs: dict[str, float],
    ) -> None:
        # small tolerance: frames exactly one interval apart must not be skipped by float rounding
        if self._pose is None or stamp - track["reported"] < 0.95 * self.ctx.config["report_interval_s"]:
            return
        track["reported"] = stamp
        self.ctx.publish(
            EXT_DETECTIONS,
            Detection(
                stamp,
                self.ctx.node_id,
                self.manifest.name,
                KIND_BEARING,
                conf,
                bearing_rad=bearing,
                sensor_pose=self._pose,
                attributes={"elevation_rad": elevation, **attrs},
            ),
        )


def intersect(
    p1: Vec3, b1: float, p2: Vec3, b2: float, min_angle_rad: float, max_range_m: float
) -> Vec3 | None:
    """Intersection of two bearing rays in the horizontal plane, or None if they
    are too parallel, cross behind a sensor, or cross too far away."""
    u1 = (math.cos(b1), math.sin(b1))
    u2 = (math.cos(b2), math.sin(b2))
    denom = u1[0] * u2[1] - u1[1] * u2[0]
    if abs(denom) < math.sin(min_angle_rad):
        return None
    dx, dy = p2.x - p1.x, p2.y - p1.y
    t1 = (dx * u2[1] - dy * u2[0]) / denom
    t2 = (dx * u1[1] - dy * u1[0]) / denom
    if t1 <= 0 or t2 <= 0 or t1 > max_range_m or t2 > max_range_m:
        return None
    return Vec3(p1.x + t1 * u1[0], p1.y + t1 * u1[1], 0.0)


class _Track:
    __slots__ = ("tid", "pos", "vel", "last", "hits", "misses", "confirmed", "spread", "sensors")

    def __init__(self, tid: int, pos: Vec3, t: float, spread: float, sensors: int) -> None:
        self.tid, self.pos, self.vel, self.last = tid, pos, Vec3(), t
        self.hits, self.misses, self.confirmed, self.spread, self.sensors = 1, 0, False, spread, sensors

    def predict(self, t: float) -> Vec3:
        return self.pos + self.vel * (t - self.last)


class BearingTriangulator(Extension):
    manifest = Manifest(
        name="bearing_triangulator",
        version="0.2.0",
        contract="0.3",
        description="E3 ground side: bearings from several drones -> confirmed tracks (ghost rejection).",
        consumes=(EXT_DETECTIONS,),
        produces=(EXT_DETECTIONS, EXT_ALERTS),
        capabilities=("uav.track",),
        config_schema={
            "window_s": 2.0,
            "min_angle_deg": 15.0,
            "max_range_m": 900.0,
            "cluster_m": 80.0,
            "update_interval_s": 1.0,
            "gate_m": 90.0,
            "max_speed_mps": 40.0,
            "confirm_hits": 5,
            "max_misses": 10,
            "alpha": 0.5,
            "beta": 0.2,
            "witness_range_m": 800.0,
            "witness_gate_deg": 4.0,
        },
    )

    def configure(self, ctx) -> None:
        super().configure(ctx)
        self._bearings: list[Detection] = []
        self._tracks: list[_Track] = []
        self._next_id = 1
        ctx.subscribe(EXT_DETECTIONS, self._on_detection)
        ctx.every(ctx.config["update_interval_s"], lambda: self._update(self.ctx.now()))

    def _on_detection(self, d: Detection) -> None:
        if d.kind != KIND_BEARING or d.sensor_pose is None or d.bearing_rad is None:
            return
        if self.ctx.now() - d.stamp > self.ctx.config["window_s"]:
            return  # arrived late (store-and-forward): too old to intersect with live bearings
        self._bearings.append(d)

    def _candidates(self, now: float) -> list[tuple[Vec3, float, int]]:
        """Clustered bearing intersections: (centre, spread, number of distinct drones)."""
        cfg = self.ctx.config
        self._bearings = [b for b in self._bearings if now - b.stamp <= cfg["window_s"]]
        latest: dict[int, list[Detection]] = {}
        for b in self._bearings:
            latest.setdefault(b.node_id, []).append(b)
        bs = [b for group in latest.values() for b in group]
        pts: list[tuple[Vec3, int, int]] = []
        for i in range(len(bs)):
            for j in range(i + 1, len(bs)):
                if bs[i].node_id == bs[j].node_id:
                    continue
                p = intersect(
                    bs[i].sensor_pose.position,
                    bs[i].bearing_rad,
                    bs[j].sensor_pose.position,
                    bs[j].bearing_rad,
                    math.radians(cfg["min_angle_deg"]),
                    cfg["max_range_m"],
                )
                if p is not None:
                    pts.append((p, bs[i].node_id, bs[j].node_id))
        groups: list[list[tuple[Vec3, int, int]]] = []
        for item in pts:
            for g in groups:
                if (Vec3.mean([q[0] for q in g]) - item[0]).norm_h() <= cfg["cluster_m"]:
                    g.append(item)
                    break
            else:
                groups.append([item])
        out = []
        self.contradicted = getattr(self, "contradicted", 0)
        for g in groups:
            c = Vec3.mean([q[0] for q in g])
            nodes = {n for q in g for n in q[1:]}
            if self._contradicted(c, nodes, latest):
                self.contradicted += 1
                continue
            spread = max(10.0, math.sqrt(sum((q[0] - c).norm_h() ** 2 for q in g) / len(g)))
            out.append((c, spread, len(nodes)))
        return out

    def _contradicted(self, p: Vec3, nodes: set[int], latest: dict[int, list[Detection]]) -> bool:
        """Negative evidence against a ghost: another drone close enough to see ``p`` is
        actively reporting targets, yet none of its bearings points at ``p``."""
        cfg = self.ctx.config
        gate = math.radians(cfg["witness_gate_deg"])
        for node, bearings in latest.items():
            if node in nodes:
                continue
            origin = bearings[-1].sensor_pose.position
            if (p - origin).norm_h() > cfg["witness_range_m"]:
                continue
            to_p = math.atan2(p.y - origin.y, p.x - origin.x)
            if all(_angdiff(b.bearing_rad, to_p) > gate for b in bearings):
                return True
        return False

    def _update(self, now: float) -> None:
        cfg, ctx = self.ctx.config, self.ctx
        cands = self._candidates(now)
        used: set[int] = set()
        for tr in sorted(self._tracks, key=lambda t: (not t.confirmed, -t.hits)):
            pred = tr.predict(now)
            best = min(
                ((i, (c[0] - pred).norm_h()) for i, c in enumerate(cands) if i not in used),
                key=lambda x: x[1],
                default=None,
            )
            dt = max(now - tr.last, 1e-3)
            if best is None or best[1] > max(cfg["gate_m"], 2 * tr.spread):
                tr.misses += 1
                continue
            i, _ = best
            c, spread, sensors = cands[i]
            implied_speed = (c - tr.pos).norm_h() / dt
            if tr.hits >= 2 and implied_speed > cfg["max_speed_mps"] * 1.5:
                tr.misses += 1  # jumpy association: typical of a ghost
                continue
            used.add(i)
            resid = c - pred
            tr.pos = pred + resid * cfg["alpha"]
            tr.vel = tr.vel + resid * (cfg["beta"] / dt)
            if tr.vel.norm_h() > cfg["max_speed_mps"]:
                tr.vel = tr.vel * (cfg["max_speed_mps"] / tr.vel.norm_h())
            tr.last, tr.spread, tr.sensors = now, spread, sensors
            tr.hits, tr.misses = tr.hits + 1, 0
            if not tr.confirmed and tr.hits >= cfg["confirm_hits"]:
                tr.confirmed = True
                tr.tid, self._next_id = self._next_id, self._next_id + 1
                ctx.publish(
                    EXT_ALERTS,
                    Alert(
                        now,
                        ctx.node_id,
                        self.manifest.name,
                        Severity.WARNING,
                        f"Small UAV track T{tr.tid} confirmed at ({tr.pos.x:.0f}, "
                        f"{tr.pos.y:.0f}) from {sensors} drones",
                    ),
                )
        for i, (c, spread, sensors) in enumerate(cands):
            if i not in used:
                self._tracks.append(_Track(0, c, now, spread, sensors))
        self._tracks = [t for t in self._tracks if t.misses <= (cfg["max_misses"] if t.confirmed else 1)]
        for tr in self._tracks:
            if tr.confirmed and tr.misses == 0:
                ctx.publish(
                    EXT_DETECTIONS,
                    Detection(
                        now,
                        ctx.node_id,
                        self.manifest.name,
                        KIND_TRACK,
                        min(1.0, tr.hits / 6),
                        position=tr.pos,
                        sigma=Vec3(tr.spread, tr.spread, 0.0),
                        attributes={
                            "cluster": tr.tid,
                            "drones": tr.sensors,
                            "speed_mps": tr.vel.norm_h(),
                            "ttl_s": 3.0,
                        },
                    ),
                )
