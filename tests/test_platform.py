from __future__ import annotations

import pytest

from swarmnet.backbone.platform import Bus, ContractError, ExtensionRuntime, SimClock, State
from swarmnet.contracts import (
    EXT_ALERTS,
    NAV_INTEGRITY,
    NAV_POSE,
    Alert,
    Anomaly,
    Extension,
    IntegrityLevel,
    Manifest,
    NavIntegrityEvent,
    PoseEstimate,
    Severity,
    Vec3,
)


def _pose(t: float = 0.0) -> PoseEstimate:
    return PoseEstimate(t, 1, Vec3(), Vec3(), Vec3(1, 1, 1), IntegrityLevel.NOMINAL, ("vio",))


# ---------------------------------------------------------------- bus

def test_bus_rejects_wrong_type() -> None:
    with pytest.raises(TypeError):
        Bus().publish(NAV_POSE, "not a pose")  # type: ignore[arg-type]


def test_bus_fifo_for_nested_publish() -> None:
    bus, order = Bus(), []

    def on_pose(p: PoseEstimate) -> None:
        order.append(("pose", p.stamp))
        if p.stamp == 0:
            bus.publish(NAV_POSE, _pose(2))

    bus.subscribe(NAV_POSE, on_pose)
    bus.subscribe(NAV_POSE, lambda p: order.append(("second", p.stamp)))
    bus.publish(NAV_POSE, _pose(0))
    # the nested publish is delivered after *all* subscribers saw the first message
    assert order == [("pose", 0), ("second", 0), ("pose", 2), ("second", 2)]


def test_subscription_cancel() -> None:
    bus, got = Bus(), []
    sub = bus.subscribe(NAV_POSE, got.append)
    bus.publish(NAV_POSE, _pose())
    sub.cancel()
    bus.publish(NAV_POSE, _pose())
    assert len(got) == 1


# ---------------------------------------------------------------- runtime

class Good(Extension):
    manifest = Manifest("good", "0.1.0", "0.1", consumes=(NAV_POSE,), produces=(EXT_ALERTS,))

    def configure(self, ctx) -> None:
        super().configure(ctx)
        ctx.subscribe(NAV_POSE, self.on_pose)

    def on_pose(self, p: PoseEstimate) -> None:
        self.ctx.publish(EXT_ALERTS, Alert(p.stamp, self.ctx.node_id, "good", Severity.INFO, "pose"))


class Crashy(Extension):
    manifest = Manifest("crashy", "0.1.0", "0.1", consumes=(NAV_POSE,))

    def configure(self, ctx) -> None:
        super().configure(ctx)
        ctx.subscribe(NAV_POSE, self.on_pose)

    def on_pose(self, p: PoseEstimate) -> None:
        raise RuntimeError("boom")


class Sneaky(Extension):
    """Subscribes to a topic it never declared."""

    manifest = Manifest("sneaky", "0.1.0", "0.1", consumes=(NAV_POSE,))

    def configure(self, ctx) -> None:
        super().configure(ctx)
        ctx.subscribe(NAV_INTEGRITY, lambda e: None)


class Future(Extension):
    manifest = Manifest("future", "0.1.0", "9.0")


def _rt() -> tuple[Bus, ExtensionRuntime]:
    bus = Bus()
    return bus, ExtensionRuntime(bus, SimClock(), node_id=1)


def test_crashing_extension_is_isolated() -> None:
    bus, rt = _rt()
    alerts = []
    bus.subscribe(EXT_ALERTS, alerts.append)
    rt.load(Crashy)
    rt.load(Good)
    rt.activate_all()
    bus.publish(NAV_POSE, _pose(1))
    bus.publish(NAV_POSE, _pose(2))
    st = rt.status()
    assert st["crashy"]["state"] == "failed" and "boom" in st["crashy"]["error"]
    assert st["good"]["state"] == "active"
    assert [a.stamp for a in alerts] == [1, 2]  # the healthy extension kept working


def test_undeclared_topic_fails_extension() -> None:
    _, rt = _rt()
    h = rt.load(Sneaky)
    assert h.state is State.FAILED and "undeclared" in (h.error or "")


def test_incompatible_contract_refused() -> None:
    _, rt = _rt()
    with pytest.raises(ContractError):
        rt.load(Future)


def test_inactive_extension_gets_nothing() -> None:
    bus, rt = _rt()
    alerts = []
    bus.subscribe(EXT_ALERTS, alerts.append)
    rt.load(Good)
    bus.publish(NAV_POSE, _pose())  # configured but not active
    rt.activate("good")
    rt.deactivate("good")
    bus.publish(NAV_POSE, _pose())
    assert alerts == []


def test_load_by_entry_point_and_config_validation() -> None:
    bus, rt = _rt()
    with pytest.raises(ContractError):
        rt.load("hello", {"no_such_key": 1})
    rt2 = ExtensionRuntime(bus, SimClock(), 1)
    rt2.load("swarmnet.extensions.hello:HelloExtension", {"min_confidence": 0.5})
    rt2.activate_all()
    alerts = []
    bus.subscribe(EXT_ALERTS, alerts.append)
    bus.publish(NAV_INTEGRITY, NavIntegrityEvent(1, 1, "gnss", Anomaly.SPOOFING_SUSPECTED, 0.9, 7, Vec3()))
    bus.publish(NAV_INTEGRITY, NavIntegrityEvent(2, 1, "gnss", Anomaly.SOURCE_LOST, 0.2, 1, Vec3()))
    assert [a.severity for a in alerts] == [Severity.CRITICAL]  # low-confidence event filtered by config
