"""E3: small-drone detection and multi-drone triangulation.

* ``SmallUavDetector`` (drone): filters raw electro-optical contacts (which
  include clutter such as birds) by confidence and persistence across frames,
  and reports confirmed targets as *bearings* from the drone's estimated pose.
* ``BearingTriangulator`` (ground): intersects bearings from different drones
  to place targets on the map.

Why this depends on the backbone: a bearing ray starts at the drone's
*estimated* position. A drone whose navigation is spoofed draws its rays from
the wrong place and pulls the triangulated target with it.

Honest limits: with two targets seen by two drones, bearing intersection can
produce "ghost" targets (classic data association problem); this version
clusters intersections and does not resolve ghosts. Real small-target
detection from pixels is the open research problem; here the detector output
is modelled by the simulator.
"""

from __future__ import annotations

import math

from swarmnet.contracts import (
    EXT_ALERTS,
    EXT_DETECTIONS,
    NAV_POSE,
    SENSOR_EO,
    Alert,
    Detection,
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


class SmallUavDetector(Extension):
    manifest = Manifest(
        name="small_uav_detector",
        version="0.1.0",
        contract="0.2",
        description="Drone side of E3: confirm small-UAV contacts and report bearings.",
        consumes=(SENSOR_EO, NAV_POSE),
        produces=(EXT_DETECTIONS,),
        requires_sensors=("camera.eo",),
        capabilities=("uav.detect",),
        config_schema={"min_confidence": 0.5, "confirm_hits": 3, "gate_deg": 4.0,
                       "track_timeout_s": 1.5, "report_interval_s": 1.0},
    )

    def configure(self, ctx) -> None:
        super().configure(ctx)
        self._pose: PoseEstimate | None = None
        self._tracks: list[dict] = []
        ctx.subscribe(NAV_POSE, self._on_pose)
        ctx.subscribe(SENSOR_EO, self._on_contact)

    def _on_pose(self, pose: PoseEstimate) -> None:
        if pose.node_id == self.ctx.node_id:
            self._pose = pose

    def _on_contact(self, c: EoContact) -> None:
        cfg = self.ctx.config
        self._tracks = [t for t in self._tracks if c.stamp - t["last"] <= cfg["track_timeout_s"]]
        if c.confidence < cfg["min_confidence"]:
            return
        gate = math.radians(cfg["gate_deg"])
        track = min((t for t in self._tracks if _angdiff(t["bearing"], c.bearing_rad) < gate),
                    key=lambda t: _angdiff(t["bearing"], c.bearing_rad), default=None)
        if track is None:
            track = {"bearing": c.bearing_rad, "last": c.stamp, "hits": 0, "reported": -1e9}
            self._tracks.append(track)
        track.update(bearing=c.bearing_rad, last=c.stamp, hits=track["hits"] + 1)
        if (track["hits"] >= cfg["confirm_hits"] and self._pose is not None
                and c.stamp - track["reported"] >= cfg["report_interval_s"]):
            track["reported"] = c.stamp
            self.ctx.publish(EXT_DETECTIONS, Detection(
                c.stamp, self.ctx.node_id, self.manifest.name, KIND_BEARING, c.confidence,
                bearing_rad=c.bearing_rad, sensor_pose=self._pose,
                attributes={"elevation_rad": c.elevation_rad, "hits": float(track["hits"])}))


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


class BearingTriangulator(Extension):
    manifest = Manifest(
        name="bearing_triangulator",
        version="0.1.0",
        contract="0.2",
        description="Ground side of E3: intersect bearings from several drones into target tracks.",
        consumes=(EXT_DETECTIONS,),
        produces=(EXT_DETECTIONS, EXT_ALERTS),
        capabilities=("uav.track",),
        config_schema={"window_s": 2.0, "min_angle_deg": 15.0, "max_range_m": 1200.0,
                       "cluster_m": 80.0, "update_interval_s": 1.0},
    )

    def configure(self, ctx) -> None:
        super().configure(ctx)
        self._bearings: list[Detection] = []
        self._last = -1e9
        self._known: list[tuple[int, Vec3, float]] = []  # (id, pos, last seen)
        self._next_id = 1
        ctx.subscribe(EXT_DETECTIONS, self._on_detection)

    def _on_detection(self, d: Detection) -> None:
        if d.kind != KIND_BEARING or d.sensor_pose is None or d.bearing_rad is None:
            return
        cfg = self.ctx.config
        now = self.ctx.now()
        if now - d.stamp > cfg["window_s"]:
            return  # arrived late (store-and-forward): too old to intersect with live bearings
        self._bearings.append(d)
        self._bearings = [b for b in self._bearings if now - b.stamp <= cfg["window_s"]]
        if now - self._last >= cfg["update_interval_s"]:
            self._last = now
            self._update(now)

    def _update(self, now: float) -> None:
        cfg, ctx = self.ctx.config, self.ctx
        pts: list[Vec3] = []
        bs = self._bearings
        for i in range(len(bs)):
            for j in range(i + 1, len(bs)):
                if bs[i].node_id == bs[j].node_id:
                    continue
                p = intersect(bs[i].sensor_pose.position, bs[i].bearing_rad,
                              bs[j].sensor_pose.position, bs[j].bearing_rad,
                              math.radians(cfg["min_angle_deg"]), cfg["max_range_m"])
                if p is not None:
                    pts.append(p)
        groups: list[list[Vec3]] = []
        for p in pts:  # greedy clustering of intersection points
            for g in groups:
                if (Vec3.mean(g) - p).norm_h() <= cfg["cluster_m"]:
                    g.append(p)
                    break
            else:
                groups.append([p])
        self._known = [k for k in self._known if now - k[2] < 30.0]
        for g in groups:
            c = Vec3.mean(g)
            spread = max(10.0, math.sqrt(sum((p - c).norm_h() ** 2 for p in g) / len(g)))
            match = next((k for k in self._known if (k[1] - c).norm_h() < 200.0), None)
            if match is None:
                tid, self._next_id = self._next_id, self._next_id + 1
                ctx.publish(EXT_ALERTS, Alert(now, ctx.node_id, self.manifest.name, Severity.WARNING,
                                              f"Small UAV track T{tid} at ({c.x:.0f}, {c.y:.0f})"))
            else:
                tid = match[0]
                self._known.remove(match)
            self._known.append((tid, c, now))
            ctx.publish(EXT_DETECTIONS, Detection(
                now, ctx.node_id, self.manifest.name, KIND_TRACK, min(1.0, len(g) / 3),
                position=c, sigma=Vec3(spread, spread, 0.0),
                attributes={"cluster": tid, "intersections": len(g), "ttl_s": 3.0}))
