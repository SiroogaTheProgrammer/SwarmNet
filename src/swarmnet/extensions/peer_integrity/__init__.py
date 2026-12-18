"""E4: catch a lying swarm member from physics it cannot fake.

Every drone ranges its neighbours by radio time of flight, and each ranging
exchange carries the peer's *claimed* position. A drone can lie about where it
is, but not about how long its radio signal takes to arrive.

**Drone side - ``PeerIntegrityObserver``.** For each peer it keeps the normalised
residual ``z = (|own - claimed| - range) / sigma`` over a sliding window, with
sigma combining ranging noise and both drones' reported uncertainty. A peer
whose mean ``|z|`` stays high is reported as a suspect (``swarm.peer_suspect``).

**Ground side - ``PeerJudge``.** One accusation proves nothing: the accuser may be
the liar, or just lost. The judge convicts a node only when at least
``min_reporters`` *credible* drones accuse it within the window. A reporter
that accuses several different peers at once is not credible (one drone with a
bad position estimate disagrees with everyone, and a liar may accuse at random).
A conviction raises a critical alert, a ``swarm.liar`` detection and a
``swarm.quarantine`` task request; an operator's approval declares the node lost,
which revokes its keys and removes it from everyone's ranging and quorum.

Honest limits: a lie smaller than the ranging noise plus the reported sigmas is
invisible; an offset along the line of sight to a single neighbour is caught,
one across it is not (two or more neighbours at different angles are needed);
with fewer than ``min_reporters`` honest neighbours in range nobody can convict;
and two colluding liars who accuse the same honest drone could convict it.
"""

from __future__ import annotations

import math
from collections import deque

from swarmnet.contracts import (
    EXT_ALERTS,
    EXT_DETECTIONS,
    NAV_POSE,
    SENSOR_PEER_RANGE,
    TASK_REQUESTS,
    Alert,
    Detection,
    Extension,
    Manifest,
    PeerRange,
    PoseEstimate,
    Severity,
    TaskRequest,
)

KIND_SUSPECT = "swarm.peer_suspect"
KIND_LIAR = "swarm.liar"


class PeerIntegrityObserver(Extension):
    manifest = Manifest(
        name="peer_integrity_observer",
        version="0.1.0",
        contract="0.5",
        description="E4 drone side: compare peers' claimed positions with measured radio ranges.",
        consumes=(SENSOR_PEER_RANGE, NAV_POSE),
        produces=(EXT_DETECTIONS,),
        requires_sensors=("radio.ranging",),
        capabilities=("swarm.peer_check",),
        config_schema={"window_s": 15.0, "min_samples": 5, "threshold": 4.0, "report_interval_s": 5.0},
    )

    def configure(self, ctx) -> None:
        super().configure(ctx)
        self._pose: PoseEstimate | None = None
        self._z: dict[int, deque[tuple[float, float, float]]] = {}
        self._reported: dict[int, float] = {}
        ctx.subscribe(NAV_POSE, self._on_pose)
        ctx.subscribe(SENSOR_PEER_RANGE, self._on_range)

    def _on_pose(self, p: PoseEstimate) -> None:
        if p.node_id == self.ctx.node_id:
            self._pose = p

    def _on_range(self, m: PeerRange) -> None:
        if m.node_id != self.ctx.node_id or self._pose is None:
            return
        cfg = self.ctx.config
        own = self._pose
        pred = (own.position - m.peer_position).norm()
        own_sigma = max(own.sigma.x, own.sigma.y)
        sigma = math.sqrt(m.sigma**2 + own_sigma**2 + m.peer_sigma**2)
        resid = pred - m.range_m
        w = self._z.setdefault(m.peer_id, deque())
        w.append((m.stamp, resid / sigma, resid))
        while w and m.stamp - w[0][0] > cfg["window_s"]:
            w.popleft()
        if len(w) < cfg["min_samples"]:
            return
        mean_abs = sum(abs(z) for _, z, _ in w) / len(w)
        recently = m.stamp - self._reported.get(m.peer_id, -1e9) < cfg["report_interval_s"]
        if mean_abs < cfg["threshold"] or recently:
            return
        self._reported[m.peer_id] = m.stamp
        mean_resid = sum(r for _, _, r in w) / len(w)
        self.ctx.publish(
            EXT_DETECTIONS,
            Detection(
                m.stamp,
                self.ctx.node_id,
                self.manifest.name,
                KIND_SUSPECT,
                min(1.0, mean_abs / (2 * cfg["threshold"])),
                sensor_pose=own,
                attributes={
                    "suspect": m.peer_id,
                    "z": round(mean_abs, 2),
                    "residual_m": round(mean_resid, 1),
                    "samples": len(w),
                },
            ),
        )


class PeerJudge(Extension):
    manifest = Manifest(
        name="peer_judge",
        version="0.1.0",
        contract="0.5",
        description="E4 ground side: convict a member only on credible, independent accusations.",
        consumes=(EXT_DETECTIONS,),
        produces=(EXT_DETECTIONS, EXT_ALERTS, TASK_REQUESTS),
        capabilities=("swarm.peer_judge",),
        config_schema={"window_s": 30.0, "min_reporters": 2, "max_accused_per_reporter": 1},
    )

    def configure(self, ctx) -> None:
        super().configure(ctx)
        self._acc: deque[tuple[float, int, int]] = deque()  # (time, reporter, suspect)
        self.convicted: dict[int, float] = {}
        ctx.subscribe(EXT_DETECTIONS, self._on_detection)

    def _on_detection(self, d: Detection) -> None:
        if d.kind != KIND_SUSPECT or d.node_id == self.ctx.node_id:
            return
        cfg, now = self.ctx.config, self.ctx.now()
        self._acc.append((d.stamp, d.node_id, int(d.attributes["suspect"])))
        while self._acc and now - self._acc[0][0] > cfg["window_s"]:
            self._acc.popleft()
        accused_by: dict[int, set[int]] = {}
        for _, rep, sus in self._acc:
            accused_by.setdefault(rep, set()).add(sus)
        credible = {r for r, s in accused_by.items() if len(s) <= cfg["max_accused_per_reporter"]}
        for suspect in {s for _, _, s in self._acc}:
            if suspect in self.convicted:
                continue
            reporters = {r for _, r, s in self._acc if s == suspect and r in credible and r != suspect}
            if len(reporters) >= cfg["min_reporters"]:
                self._convict(suspect, sorted(reporters), now)

    def _convict(self, suspect: int, reporters: list[int], now: float) -> None:
        ctx = self.ctx
        self.convicted[suspect] = now
        why = f"D{suspect} reports positions inconsistent with radio ranges measured by " + ", ".join(
            f"D{r}" for r in reporters
        )
        ctx.publish(
            EXT_ALERTS,
            Alert(
                now,
                ctx.node_id,
                self.manifest.name,
                Severity.CRITICAL,
                f"Lying swarm member: {why}. Quarantine requested.",
            ),
        )
        ctx.publish(
            EXT_DETECTIONS,
            Detection(
                now,
                ctx.node_id,
                self.manifest.name,
                KIND_LIAR,
                1.0,
                attributes={
                    "cluster": suspect,
                    "suspect": suspect,
                    "reporters": len(reporters),
                    "ttl_s": 600.0,
                },
            ),
        )
        ctx.publish(
            TASK_REQUESTS,
            TaskRequest(
                now,
                ctx.node_id,
                self.manifest.name,
                "swarm.quarantine",
                priority=10,
                details={"suspect": suspect, "reason": why},
            ),
        )
