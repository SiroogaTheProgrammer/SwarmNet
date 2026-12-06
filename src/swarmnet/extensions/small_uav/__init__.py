"""E3: small-drone detection from pixels, and multi-drone triangulation with ghost rejection.

**Drone side - ``SmallUavDetector``.** Works on small EO image chips around
candidate objects (``sensors/eo_chips``). For each chip it measures, from the
pixels alone:

  * contrast-to-noise ratio (peak deviation from the chip border / border noise),
  * blob area and **aspect ratio** (from second moments of the thresholded blob).

Candidates are tracked by bearing across frames. A small drone is a compact blob
whose shape stays steady; a bird flaps, so its aspect ratio swings from frame to
frame; an empty window has no contrast. A track is reported (as a *bearing* from
the drone's estimated pose) only once it has enough frames, enough contrast and a
steady shape. Older ``sensors/eo_contacts`` input is still accepted.

**Ground side - ``BearingTriangulator``.** Intersects bearings from different
drones, clusters the intersections, and feeds them to **tracks** with a
constant-velocity (alpha-beta) filter. A candidate only becomes a reported track
after several consistent updates at a plausible speed. Ghosts - intersections of
bearings that belong to *different* targets - jump around as the geometry
changes, so they fail the consistency test and are never confirmed. Tracks
coast briefly through missed updates, so one target keeps one id.

Why this depends on the backbone: a bearing ray starts at the drone's *estimated*
position. A spoofed drone draws its rays from the wrong place.

Honest limits: the chips are rendered by the simulator around objects (a real
system must first find candidates in full frames); the classifier is a two-feature
rule, not a learned model. Below ~8 blob pixels there is no usable shape, so a
distant bird is judged on contrast alone and can pass as a drone. Slow-gliding
birds and hovering drones are the hard cases, and with two targets on one
bearing line ghosts can persist.
"""

from __future__ import annotations

import math
import statistics

from swarmnet.contracts import (
    EXT_ALERTS,
    EXT_DETECTIONS,
    NAV_POSE,
    SENSOR_EO,
    SENSOR_EO_CHIPS,
    Alert,
    Detection,
    EoChip,
    EoContact,
    Extension,
    Manifest,
    PoseEstimate,
    Severity,
    Vec3,
)

KIND_BEARING = "uav.small"
KIND_TRACK = "uav.track"


def _angdiff(a: float, b: float) -> float:
    return abs((a - b + math.pi) % (2 * math.pi) - math.pi)


def chip_features(pixels: tuple[tuple[float, ...], ...]) -> tuple[float, float, float]:
    """(contrast-to-noise ratio, blob area in px, aspect ratio) from an image chip."""
    n_r, n_c = len(pixels), len(pixels[0])
    border = [pixels[r][c] for r in range(n_r) for c in range(n_c) if r in (0, n_r - 1) or c in (0, n_c - 1)]
    bg = statistics.fmean(border)
    noise = max(statistics.pstdev(border), 1e-3)
    dev = [[abs(pixels[r][c] - bg) for c in range(n_c)] for r in range(n_r)]
    peak = max(max(row) for row in dev)
    cnr = peak / noise
    thr = max(3 * noise, 0.5 * peak)
    pts = [(r, c, dev[r][c]) for r in range(n_r) for c in range(n_c) if dev[r][c] >= thr]
    if len(pts) < 1:
        return cnr, 0.0, 1.0
    w = sum(p[2] for p in pts)
    mr = sum(p[0] * p[2] for p in pts) / w
    mc = sum(p[1] * p[2] for p in pts) / w
    srr = sum((p[0] - mr) ** 2 * p[2] for p in pts) / w + 1 / 12  # +1/12: a single pixel has extent
    scc = sum((p[1] - mc) ** 2 * p[2] for p in pts) / w + 1 / 12
    src = sum((p[0] - mr) * (p[1] - mc) * p[2] for p in pts) / w
    tr, det = srr + scc, srr * scc - src * src
    disc = math.sqrt(max(tr * tr / 4 - det, 0.0))
    l1, l2 = tr / 2 + disc, max(tr / 2 - disc, 1e-6)
    return cnr, float(len(pts)), math.sqrt(l1 / l2)


class SmallUavDetector(Extension):
    manifest = Manifest(
        name="small_uav_detector",
        version="0.2.0",
        contract="0.3",
        description="E3 drone side: detect small UAVs in EO chips (contrast, steady shape); report bearings.",
        consumes=(SENSOR_EO_CHIPS, SENSOR_EO, NAV_POSE),
        produces=(EXT_DETECTIONS,),
        requires_sensors=("camera.eo",),
        capabilities=("uav.detect",),
        config_schema={"min_cnr": 4.5, "max_aspect_std": 0.35, "max_aspect": 2.2, "min_frames": 4,
                       "min_shape_area_px": 8.0,
                       "gate_deg": 4.0, "track_timeout_s": 1.5, "report_interval_s": 1.0,
                       "min_confidence": 0.5, "history": 8},
    )

    def configure(self, ctx) -> None:
        super().configure(ctx)
        self._pose: PoseEstimate | None = None
        self._tracks: list[dict] = []
        self.classified = {"uav": 0, "rejected": 0}
        ctx.subscribe(NAV_POSE, self._on_pose)
        ctx.subscribe(SENSOR_EO_CHIPS, self._on_chip)
        ctx.subscribe(SENSOR_EO, self._on_contact)

    def _on_pose(self, pose: PoseEstimate) -> None:
        if pose.node_id == self.ctx.node_id:
            self._pose = pose

    def _track_for(self, stamp: float, bearing: float) -> dict:
        cfg = self.ctx.config
        self._tracks = [t for t in self._tracks if stamp - t["last"] <= cfg["track_timeout_s"]]
        gate = math.radians(cfg["gate_deg"])
        track = min((t for t in self._tracks if _angdiff(t["bearing"], bearing) < gate and t["last"] < stamp),
                    key=lambda t: _angdiff(t["bearing"], bearing), default=None)
        if track is None:
            track = {"bearing": bearing, "last": stamp, "feats": [], "hits": 0, "reported": -1e9}
            self._tracks.append(track)
        track["bearing"], track["last"] = bearing, stamp
        return track

    def _on_chip(self, chip: EoChip) -> None:
        cfg = self.ctx.config
        cnr, area, aspect = chip_features(chip.pixels)
        if cnr < 0.5 * cfg["min_cnr"]:
            return  # nothing in this window
        track = self._track_for(chip.stamp, chip.bearing_rad)
        track["feats"] = (track["feats"] + [(cnr, area, aspect)])[-cfg["history"]:]
        feats = track["feats"]
        if len(feats) < cfg["min_frames"]:
            return
        cnrs = [f[0] for f in feats]
        aspects = [f[2] for f in feats]
        bright = statistics.median(cnrs) >= cfg["min_cnr"]
        if statistics.median(f[1] for f in feats) >= cfg["min_shape_area_px"]:
            steady = statistics.pstdev(aspects) <= cfg["max_aspect_std"]
            compact = statistics.median(aspects) <= cfg["max_aspect"]
        else:
            steady = compact = True  # too few pixels for shape to mean anything: contrast only
        if not (steady and compact and bright):
            self.classified["rejected"] += 1
            return
        self.classified["uav"] += 1
        margin = min(1.0, statistics.median(cnrs) / (2 * cfg["min_cnr"]))
        self._report(track, chip.stamp, chip.bearing_rad, chip.elevation_rad, 0.5 + 0.5 * margin,
                     {"cnr": statistics.median(cnrs), "aspect": statistics.median(aspects)})

    def _on_contact(self, c: EoContact) -> None:
        """Legacy input: pre-classified contacts (confidence + persistence only)."""
        if c.confidence < self.ctx.config["min_confidence"]:
            return
        track = self._track_for(c.stamp, c.bearing_rad)
        track["hits"] += 1
        if track["hits"] >= 3:
            self._report(track, c.stamp, c.bearing_rad, c.elevation_rad, c.confidence, {})

    def _report(self, track: dict, stamp: float, bearing: float, elevation: float, conf: float,
                attrs: dict[str, float]) -> None:
        if self._pose is None or stamp - track["reported"] < self.ctx.config["report_interval_s"]:
            return
        track["reported"] = stamp
        self.ctx.publish(EXT_DETECTIONS, Detection(
            stamp, self.ctx.node_id, self.manifest.name, KIND_BEARING, conf,
            bearing_rad=bearing, sensor_pose=self._pose, attributes={"elevation_rad": elevation, **attrs}))


def intersect(p1: Vec3, b1: float, p2: Vec3, b2: float, min_angle_rad: float,
              max_range_m: float) -> Vec3 | None:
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
        config_schema={"window_s": 2.0, "min_angle_deg": 15.0, "max_range_m": 900.0,
                       "cluster_m": 80.0, "update_interval_s": 1.0, "gate_m": 90.0,
                       "max_speed_mps": 40.0, "confirm_hits": 5, "max_misses": 10,
                       "alpha": 0.5, "beta": 0.2, "witness_range_m": 800.0, "witness_gate_deg": 4.0},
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
                p = intersect(bs[i].sensor_pose.position, bs[i].bearing_rad,
                              bs[j].sensor_pose.position, bs[j].bearing_rad,
                              math.radians(cfg["min_angle_deg"]), cfg["max_range_m"])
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
            best = min(((i, (c[0] - pred).norm_h()) for i, c in enumerate(cands) if i not in used),
                       key=lambda x: x[1], default=None)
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
                ctx.publish(EXT_ALERTS, Alert(now, ctx.node_id, self.manifest.name, Severity.WARNING,
                                              f"Small UAV track T{tr.tid} confirmed at ({tr.pos.x:.0f}, "
                                              f"{tr.pos.y:.0f}) from {sensors} drones"))
        for i, (c, spread, sensors) in enumerate(cands):
            if i not in used:
                self._tracks.append(_Track(0, c, now, spread, sensors))
        self._tracks = [t for t in self._tracks if t.misses <= (cfg["max_misses"] if t.confirmed else 1)]
        for tr in self._tracks:
            if tr.confirmed and tr.misses == 0:
                ctx.publish(EXT_DETECTIONS, Detection(
                    now, ctx.node_id, self.manifest.name, KIND_TRACK, min(1.0, tr.hits / 6),
                    position=tr.pos, sigma=Vec3(tr.spread, tr.spread, 0.0),
                    attributes={"cluster": tr.tid, "drones": tr.sensors, "speed_mps": tr.vel.norm_h(),
                                "ttl_s": 3.0}))
