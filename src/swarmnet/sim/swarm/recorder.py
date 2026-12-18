"""Record a swarm run as compact JSON for the web viewer.

Two kinds of data are recorded side by side:
  * **truth** (simulation only): where drones, threats and intruders really are;
  * **ground picture**: what the ground station actually knows, with staleness.
The viewer can show either, which is the point: a real operator only has the second.
"""

from __future__ import annotations

import json
import math
from pathlib import Path
from typing import TYPE_CHECKING, Any

from swarmnet.contracts import CONTRACT_VERSION, Detection, IntegrityLevel

if TYPE_CHECKING:
    from .runner import SwarmSim

_LEVEL = {IntegrityLevel.NOMINAL: 0, IntegrityLevel.DEGRADED: 1, IntegrityLevel.LOST: 2}


def _r(x: float) -> float:
    return round(x, 1)


class Recorder:
    def __init__(self, record_dt: float = 0.5) -> None:
        self.record_dt = record_dt
        self.frames: list[dict[str, Any]] = []
        self.events: list[dict[str, Any]] = []
        self.meta: dict[str, Any] = {}
        self.static: dict[str, Any] = {}
        self._next = 0.0
        self._bearings: list[tuple[float, int, float, float, float]] = []
        self._leader: int | None = None
        self._seen_alerts = 0
        self._seen_integrity = 0
        self._seen_members: dict[int, set[int]] = {}

    # ------------------------------------------------------------------ hooks
    def event(self, t: float, kind: str, node: int | None, text: str, severity: str = "info") -> None:
        self.events.append({"t": _r(t), "type": kind, "node": node, "text": text, "sev": severity})

    def on_ground_detection(self, d: Detection) -> None:
        if d.kind == "uav.small" and d.sensor_pose is not None and d.bearing_rad is not None:
            p = d.sensor_pose.position
            self._bearings.append((d.stamp, d.node_id, p.x, p.y, d.bearing_rad))

    # ------------------------------------------------------------------ capture
    def _static(self, sim: SwarmSim) -> None:
        scn = sim.scn
        self.meta = {
            "name": scn.name,
            "description": scn.description,
            "duration": scn.duration,
            "record_dt": self.record_dt,
            "contract": CONTRACT_VERSION,
            "area": [scn.area_min.x, scn.area_min.y, scn.area_max.x, scn.area_max.y],
            "ground": [scn.ground_station.x, scn.ground_station.y],
            "radio_range": scn.radio.range_m,
        }
        self.static = {
            "sectors": [
                {"id": s.sector_id, "box": [s.min.x, s.min.y, s.max.x, s.max.y]} for s in scn.sectors()
            ],
            "terrain": [
                {"kind": z.kind, "label": z.label, "box": [z.min.x, z.min.y, z.max.x, z.max.y]}
                for z in scn.terrain
            ],
            "jammers": [
                {
                    "x": j.position.x,
                    "y": j.position.y,
                    "power_db": j.power_db,
                    "radius": 10 ** ((j.power_db - (scn.gnss_cn0_dbhz - scn.gnss_loss_cn0_dbhz)) / 20),
                    "start": j.start,
                    "end": None if math.isinf(j.end) else j.end,
                }
                for j in scn.jammers
            ],
            "spoofers": [
                {
                    "x": s.position.x,
                    "y": s.position.y,
                    "radius": s.radius_m,
                    "start": s.start,
                    "end": None if math.isinf(s.end) else s.end,
                }
                for s in scn.spoofers
            ],
            "drones": [
                {
                    "id": d.id,
                    "naive": d.naive,
                    "unit": d.unit,
                    "airframe": sim.truth[d.id].airframe_kind,  # multirotor | wing | quadplane
                    "model": sim.result.airframes.get(d.id, "multirotor"),
                }
                for d in scn.drones
            ],
            "failures": [{"node": f.node, "at": f.at} for f in scn.failures],
            "emitters": [
                {"x": e.position.x, "y": e.position.y, "model": e.model, "start": e.start}
                for e in scn.emitters
            ],
        }

    def capture(self, t: float, sim: SwarmSim) -> None:
        if not self.meta:
            self._static(sim)
        self._log_changes(t, sim)
        if t + 1e-9 < self._next:
            return
        self._next += self.record_dt
        ground = sim.ground
        drones = []
        for nid, node in sim.nodes.items():
            truth = sim.truth[nid]
            pose = node.pose
            entry = ground.fleet.get(nid)
            gp = entry.pose.position if entry and entry.pose else None
            sp = node.guidance.target
            drones.append(
                {
                    "id": nid,
                    "alive": int(truth.alive),
                    "tx": _r(truth.pos.x),
                    "ty": _r(truth.pos.y),
                    "ex": _r(node.nav.pos.x),
                    "ey": _r(node.nav.pos.y),
                    "sig": _r(max(pose.sigma.x, pose.sigma.y)) if pose else 0.0,
                    "lvl": _LEVEL[pose.integrity] if pose else 0,
                    "src": list(pose.active_sources) if pose else [],
                    "lead": int(truth.alive and node.membership.is_leader()),  # leads its own partition
                    "quorum": int(truth.alive and node.membership.has_quorum()),
                    "bat": round(node.battery, 3),
                    "sw": node.update.version,
                    "maint": nid in ground.fleet_manager.maintenance_due,
                    "liar": nid in ground.declared_lost and any(x.node == nid for x in sim.scn.liars),
                    "hops": sim.radio.hops(nid, 0) if truth.alive else None,
                    "queued": len(node.bridge.outbox),
                    "sec": list(node.tasking.own_sectors()),
                    "prog": round(node.guidance.progress, 2),
                    "mode": node.guidance.mode,
                    "hdg": round(truth.yaw, 2),
                    "air": getattr(truth, "mode", None),  # quadplane: hover | transition | cruise
                    "sx": _r(sp.x),
                    "sy": _r(sp.y),
                    "cn0": _r(sim.sensors[nid].last_cn0),
                    "spoof": _r(sim.sensors[nid].spoof_offset.norm_h()),
                    "gx": _r(gp.x) if gp else None,
                    "gy": _r(gp.y) if gp else None,
                    "stale": _r(entry.staleness(t)) if entry else None,
                    "gsec": list(entry.sectors) if entry else [],
                }
            )
        self._bearings = [b for b in self._bearings if t - b[0] <= 1.5]
        est = []
        for d in ground.current_estimates(t):
            if d.position is None:
                continue
            e = {
                "kind": d.kind,
                "id": int(d.attributes.get("cluster", 0)),
                "x": _r(d.position.x),
                "y": _r(d.position.y),
                "s": _r(d.sigma.x) if d.sigma else 0.0,
            }
            for k in ("denial_radius_m", "radius_m"):
                if k in d.attributes:
                    e["r"] = _r(d.attributes[k])
            est.append(e)
        self.frames.append(
            {
                "t": _r(t),
                "d": drones,
                "i": [[_r(it.pos.x), _r(it.pos.y)] for it in sim.intruders if it.active(t)],
                "e": [list(e) for e in sim.radio.edges],
                "est": est,
                "b": [[n, _r(x), _r(y), round(b, 4)] for _, n, x, y, b in self._bearings],
            }
        )

    def _log_changes(self, t: float, sim: SwarmSim) -> None:
        r = sim.result
        for a in r.alerts[self._seen_alerts :]:
            self.event(a.stamp, "alert", a.node_id, a.message, a.severity.value)
        self._seen_alerts = len(r.alerts)
        for ev in r.integrity[self._seen_integrity :]:
            sev = "info" if ev.anomaly.value == "source_restored" else "warning"
            if ev.anomaly.value == "spoofing_suspected":
                sev = "critical"
            self.event(
                ev.stamp,
                "integrity",
                ev.node_id,
                f"drone {ev.node_id}: {ev.source} {ev.anomaly.value.replace('_', ' ')}",
                sev,
            )
        self._seen_integrity = len(r.integrity)
        leader = sim.quorum_leader()
        if leader is not None and leader != self._leader:
            if self._leader is not None:
                self.event(t, "leader", leader, f"drone {leader} is now swarm leader (quorum)", "info")
            self._leader = leader

    # ------------------------------------------------------------------ output
    def to_json(self, result=None) -> dict[str, Any]:
        out = {
            "meta": self.meta,
            "static": self.static,
            "frames": self.frames,
            "events": sorted(self.events, key=lambda e: e["t"]),
        }
        if result is not None:
            out["tasks"] = [
                {
                    "id": t.task_id,
                    "status": t.status,
                    "requester": t.request.requester,
                    "capability": t.request.capability,
                    "reason": str(t.request.details.get("reason", "")),
                    "by": t.decided_by,
                    "drone": t.assigned_to,
                    "t": _r(t.request.stamp),
                }
                for t in result.tasks
            ]
            out["audit"] = [
                {
                    "t": _r(a.t),
                    "operator": a.operator,
                    "role": a.role,
                    "action": a.action,
                    "target": a.target,
                    "allowed": a.allowed,
                    "detail": a.detail,
                }
                for a in result.audit
            ]
            out["summary"] = {
                "max_error": {str(k): _r(v) for k, v in result.max_error.items()},
                "naive": sorted(result.naive),
                "radio": {"delivered": result.radio_delivered, "dropped": result.radio_dropped},
                "reassign_latency": {str(k): v for k, v in result.reassign_latency.items()},
                "attack_frames": result.attack_frames,
                "security_rejected": result.security_rejected,
                "forged_obeyed": [list(x) for x in result.forged_obeyed],
            }
        return out

    def save(self, path: str | Path, result=None) -> Path:
        path = Path(path)
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(json.dumps(self.to_json(result), separators=(",", ":")), encoding="utf-8")
        return path
