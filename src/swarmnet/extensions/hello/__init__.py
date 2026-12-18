"""Reference extension proving the contract end to end.

It turns backbone navigation-integrity events into operator alerts and, for a
suspected spoof, records a Detection at the drone's position. That is the seed
of E2 (GNSS interference mapping): the backbone protects itself, an extension
turns the same signal into intelligence. Copy this package to start a new one.
"""

from __future__ import annotations

from swarmnet.contracts import (
    EXT_ALERTS,
    EXT_DETECTIONS,
    NAV_INTEGRITY,
    NAV_POSE,
    Alert,
    Anomaly,
    Detection,
    Extension,
    Manifest,
    NavIntegrityEvent,
    PoseEstimate,
    Severity,
)

_SEVERITY = {
    Anomaly.SPOOFING_SUSPECTED: Severity.CRITICAL,
    Anomaly.JAMMING_SUSPECTED: Severity.WARNING,
    Anomaly.SOURCE_LOST: Severity.WARNING,
    Anomaly.SOURCE_RESTORED: Severity.INFO,
}


class HelloExtension(Extension):
    manifest = Manifest(
        name="hello",
        version="0.1.0",
        contract="0.1",
        description="Reference extension: integrity events -> alerts and interference detections.",
        consumes=(NAV_POSE, NAV_INTEGRITY),
        produces=(EXT_ALERTS, EXT_DETECTIONS),
        config_schema={"min_confidence": 0.0},
    )

    def configure(self, ctx) -> None:
        super().configure(ctx)
        self._last_pose: PoseEstimate | None = None
        ctx.subscribe(NAV_POSE, self._on_pose)
        ctx.subscribe(NAV_INTEGRITY, self._on_integrity)

    def _on_pose(self, pose: PoseEstimate) -> None:
        if pose.node_id == self.ctx.node_id:
            self._last_pose = pose

    def _on_integrity(self, ev: NavIntegrityEvent) -> None:
        ctx = self.ctx
        assert ctx is not None
        if ev.node_id != ctx.node_id or ev.confidence < ctx.config["min_confidence"]:
            return
        ctx.publish(
            EXT_ALERTS,
            Alert(
                ev.stamp,
                ctx.node_id,
                self.manifest.name,
                _SEVERITY[ev.anomaly],
                f"{ev.source}: {ev.anomaly.value} (stat {ev.test_statistic:.1f}, conf {ev.confidence:.2f})",
            ),
        )
        if ev.anomaly in (Anomaly.SPOOFING_SUSPECTED, Anomaly.JAMMING_SUSPECTED):
            ctx.publish(
                EXT_DETECTIONS,
                Detection(
                    ev.stamp,
                    ctx.node_id,
                    self.manifest.name,
                    "gnss.interference",
                    ev.confidence,
                    position=ev.pose_at_event,
                    sensor_pose=self._last_pose,
                ),
            )
