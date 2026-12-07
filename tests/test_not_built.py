"""Tests for peer cross-checks and liar detection, RF fingerprinting, and fleet maintenance/updates."""

from __future__ import annotations

import hashlib
import math
import random
import statistics
from types import SimpleNamespace as NS

import pytest

from swarmnet.backbone.navigation import NavConfig, NavigationEstimator
from swarmnet.backbone.platform import Bus, ExtensionRuntime, SimClock
from swarmnet.backbone.update import UpdateAgent
from swarmnet.contracts import (
    EXT_ALERTS,
    EXT_DETECTIONS,
    NAV_POSE,
    SENSOR_IQ,
    SENSOR_PEER_RANGE,
    TASK_REQUESTS,
    UPDATE_CHUNK,
    UPDATE_OFFER,
    UPDATE_STATUS,
    Detection,
    IntegrityLevel,
    PeerRange,
    PoseEstimate,
    UpdateChunk,
    UpdateOffer,
    Vec3,
    release_manifest,
)
from swarmnet.extensions.peer_integrity import PeerIntegrityObserver, PeerJudge
from swarmnet.extensions.rf_fingerprint import FEATURES, RfFingerprinter, RfRegistry, fingerprint

crypto = pytest.importorskip("cryptography")
np = pytest.importorskip("numpy")


# ------------------------------------------------------------------------------------ peer ranging
def _lost_filter(sigma: float = 20.0) -> NavigationEstimator:
    cfg = NavConfig(initial_position=Vec3(0, 0, 60), initial_sigma=sigma)
    return NavigationEstimator(Bus(), SimClock(), 1, cfg)


def test_ranges_from_two_directions_pull_a_lost_drone_back_and_stay_honest() -> None:
    nav, truth, rng = _lost_filter(), Vec3(15, -12, 60), random.Random(1)
    peers = [Vec3(300, 0, 60), Vec3(0, 300, 60), Vec3(-250, -250, 60)]
    for k in range(30):
        p = peers[k % 3]
        rng_m = (truth - p).norm() + rng.gauss(0, 0.5)
        nav.on_peer_range(PeerRange(float(k), 1, 2 + k % 3, rng_m, 0.5, p, 0.5))
    err = (nav.pos - truth).norm_h()
    sigma = math.sqrt(max(nav.var.x, nav.var.y))
    assert err < 3.0 and err < 3 * sigma
    # once localised (sigma below 2 m) it stops leaning on peers: information only flows to the lost
    assert 2 <= nav.peer_ranges_used < 30 and sigma < 2.0


def test_one_direction_only_does_not_make_the_filter_overconfident() -> None:
    """A range pins position along the line of sight only; the perpendicular stays uncertain."""
    nav, truth, p = _lost_filter(), Vec3(0, 18, 60), Vec3(400, 0, 60)
    for k in range(50):
        nav.on_peer_range(PeerRange(float(k), 1, 2, (truth - p).norm(), 0.5, p, 0.5))
    sigma_y = math.sqrt(nav.var.y)
    assert abs(nav.pos.y - truth.y) <= 2.5 * sigma_y  # 18 m off across the line, and it knows it


def test_ranges_ignored_when_well_localised_or_peer_no_better() -> None:
    good = _lost_filter(sigma=1.0)
    good.on_peer_range(PeerRange(0.0, 1, 2, 300.0, 0.5, Vec3(300, 0, 60), 0.3))
    lost = _lost_filter(sigma=20.0)
    lost.on_peer_range(PeerRange(0.0, 1, 2, 300.0, 0.5, Vec3(300, 0, 60), 15.0))  # peer just as lost
    assert good.peer_ranges_used == 0 and lost.peer_ranges_used == 0


def _pose(node: int, p: Vec3, sigma: float = 1.0, t: float = 0.0) -> PoseEstimate:
    return PoseEstimate(t, node, p, Vec3(), Vec3(sigma, sigma, sigma), IntegrityLevel.NOMINAL, ("gnss",))


def _observer(node: int, own: Vec3) -> tuple[Bus, list[Detection], SimClock]:
    bus, clock = Bus(), SimClock()
    rt = ExtensionRuntime(bus, clock, node)
    rt.load(PeerIntegrityObserver)
    rt.activate_all()
    out: list[Detection] = []
    bus.subscribe(EXT_DETECTIONS, out.append)
    bus.publish(NAV_POSE, _pose(node, own))
    return bus, out, clock


def test_observer_accuses_a_peer_whose_claim_contradicts_the_range() -> None:
    bus, out, _ = _observer(1, Vec3(0, 0, 60))
    peer_true, lie = Vec3(300, 0, 60), Vec3(120, 60, 0)
    for k in range(8):
        bus.publish(SENSOR_PEER_RANGE, PeerRange(float(k), 1, 5, 300.0, 0.5, peer_true + lie, 1.0))
    assert out and out[-1].attributes["suspect"] == 5


def test_small_lie_below_noise_is_a_known_blind_spot() -> None:
    """A lie of 2 m with 1 m sigmas each side is indistinguishable from noise: nobody accuses."""
    bus, out, _ = _observer(1, Vec3(0, 0, 60))
    for k in range(20):
        bus.publish(SENSOR_PEER_RANGE, PeerRange(float(k), 1, 5, 300.0, 0.5, Vec3(302, 0, 60), 1.0))
    assert not out


def test_lie_across_the_line_of_sight_is_invisible_to_one_neighbour() -> None:
    bus, out, _ = _observer(1, Vec3(0, 0, 60))
    for k in range(20):  # 40 m sideways at 300 m changes the range by only 2.7 m
        bus.publish(SENSOR_PEER_RANGE, PeerRange(float(k), 1, 5, 300.0, 0.5, Vec3(300, 40, 60), 1.0))
    assert not out


def _judge() -> tuple[Bus, SimClock, list, list]:
    bus, clock = Bus(), SimClock(10.0)
    rt = ExtensionRuntime(bus, clock, 0)
    rt.load(PeerJudge)
    rt.activate_all()
    alerts: list = []
    tasks: list = []
    bus.subscribe(EXT_ALERTS, alerts.append)
    bus.subscribe(TASK_REQUESTS, tasks.append)
    return bus, clock, alerts, tasks


def _accuse(bus: Bus, reporter: int, suspect: int, t: float = 10.0) -> None:
    bus.publish(EXT_DETECTIONS, Detection(t, reporter, "peer_integrity_observer", "swarm.peer_suspect", 1.0,
                                          attributes={"suspect": suspect}))


def test_judge_convicts_on_two_credible_accusers_only() -> None:
    bus, clock, alerts, tasks = _judge()
    _accuse(bus, 5, 2)  # the liar accuses an honest drone
    _accuse(bus, 1, 5)
    assert not tasks
    _accuse(bus, 4, 5)
    assert [t.details["suspect"] for t in tasks] == [5] and tasks[0].capability == "swarm.quarantine"


def test_judge_discounts_a_reporter_who_accuses_everyone() -> None:
    bus, clock, alerts, tasks = _judge()
    for s in (2, 3, 4):  # one confused (or hostile) drone disagrees with everyone
        _accuse(bus, 1, s)
    _accuse(bus, 5, 3)
    assert not tasks


# ------------------------------------------------------------------------------------ RF fingerprinting
def _emitters(n: int, model: str = "ctrl-A", dist: float = 600.0):
    from swarmnet.sim.swarm.rf import Emitter
    specs = [NS(model=model, position=Vec3(dist, 50 * i, 0), power_dbm=20.0, interval_s=0.5, start=0.0,
                end=math.inf) for i in range(n)]
    return [Emitter.build(i + 1, s, 11) for i, s in enumerate(specs)]


def test_fingerprint_matches_the_hardware_and_its_stated_noise() -> None:
    from swarmnet.sim.swarm.rf import Receiver
    (e,) = _emitters(1)
    rx = Receiver(11, 1)
    fps = [fingerprint(rx.receive(e, 0.0, Vec3(), Vec3())) for _ in range(60)]
    m = [statistics.fmean(f[0][k] for f in fps) for k in range(5)]
    sd = [statistics.pstdev(f[0][k] for f in fps) for k in range(5)]
    claimed = [statistics.fmean(f[1][k] for f in fps) for k in range(5)]
    mu = math.sqrt(1 - abs(e.nu) ** 2)
    truth = [e.cfo_ppm - rx.lo_ppm, (e.nu / mu).real, (e.nu / mu).imag, (e.dc / mu).real, (e.dc / mu).imag]
    for k in range(5):
        assert abs(m[k] - truth[k]) < 4 * sd[k] / math.sqrt(60) + 1e-3, FEATURES[k]
        assert 0.6 < sd[k] / claimed[k] < 1.6, FEATURES[k]  # honest per-burst sigma


def test_registry_separates_units_of_the_same_model() -> None:
    from swarmnet.sim.swarm.rf import Receiver
    ems = _emitters(3)  # same model, units differ only by manufacturing spread
    bus, clock = Bus(), SimClock()
    rt = ExtensionRuntime(bus, clock, 1)
    rt.load(RfFingerprinter)
    rt.activate_all()
    reg_bus = Bus()
    reg_rt = ExtensionRuntime(reg_bus, clock, 0)
    h = reg_rt.load(RfRegistry)
    reg_rt.activate_all()
    bus.subscribe(EXT_DETECTIONS, lambda d: reg_bus.publish(EXT_DETECTIONS, d))
    rxs = [Receiver(11, n) for n in (1, 2, 3)]
    pos = [Vec3(0, 0, 60), Vec3(0, 900, 60), Vec3(900, 900, 60)]
    for _step in range(80):
        clock.advance(0.5)
        for i, rx in enumerate(rxs):  # three drones' worth of reports through one detector each step
            bus.publish(NAV_POSE, PoseEstimate(clock.now(), 1, pos[i], Vec3(), Vec3(1, 1, 1),
                                               IntegrityLevel.NOMINAL, ("gnss",)))
            for e in ems:
                b = rx.receive(e, clock.now(), pos[i], Vec3())
                if b is not None:
                    bus.publish(SENSOR_IQ, b)
            rt.tick(clock.now())
        reg_rt.tick(clock.now())
    confirmed = [i for i in h.ext.identities if i.confirmed]
    assert len(confirmed) == 3
    cfos = sorted(round(i.acc.mean[0], 1) for i in confirmed)
    assert cfos == sorted(round(e.cfo_ppm, 1) for e in ems) or max(
        abs(a - b) for a, b in zip(cfos, sorted(e.cfo_ppm for e in ems), strict=True)) < 0.2


def test_receiver_oscillator_uncertainty_grows_while_jammed() -> None:
    bus, clock = Bus(), SimClock()
    rt = ExtensionRuntime(bus, clock, 1)
    h = rt.load(RfFingerprinter)
    rt.activate_all()
    bus.publish(NAV_POSE, PoseEstimate(0.0, 1, Vec3(), Vec3(), Vec3(1, 1, 1), IntegrityLevel.NOMINAL,
                                       ("gnss",)))
    disciplined = h.ext.lo_sigma_ppm()
    clock.advance(600.0)  # ten minutes without GNSS
    bus.publish(NAV_POSE, PoseEstimate(600.0, 1, Vec3(), Vec3(), Vec3(9, 9, 9), IntegrityLevel.DEGRADED,
                                       ("vio",)))
    assert h.ext.lo_sigma_ppm() > 10 * disciplined


# ------------------------------------------------------------------------------------ software updates
@pytest.fixture
def release():
    from swarmnet.backbone.comms.security import release_keypair, sign_release
    priv, pub = release_keypair(5)
    image = bytes(range(256)) * 80

    def offer(version="1.1.0", cid=1, img=image, key=priv, chunk=4096):
        sha = hashlib.sha256(img).hexdigest()
        sig = sign_release(key, release_manifest(cid, version, len(img), sha))
        return UpdateOffer(0.0, 0, cid, version, len(img), sha, sig, chunk), img
    return pub, offer


def _agent(pub, health=lambda: None):
    bus, clock = Bus(), SimClock()
    status: list = []
    bus.subscribe(UPDATE_STATUS, status.append)
    switched: list = []
    a = UpdateAgent(bus, clock, 2, "1.0.0", pub, health, switched.append, health_window_s=5.0)
    return a, bus, clock, status, switched


def _send(bus, offer, img, corrupt: int | None = None):
    bus.publish(UPDATE_OFFER, offer)
    for i in range(math.ceil(len(img) / offer.chunk_size)):
        data = img[i * offer.chunk_size:(i + 1) * offer.chunk_size]
        if i == corrupt:
            data = bytes(len(data))
        bus.publish(UPDATE_CHUNK, UpdateChunk(0.0, 0, offer.campaign_id, i, data))


def test_good_release_stages_activates_and_passes_health(release) -> None:
    pub, offer = release
    a, bus, clock, status, switched = _agent(pub)
    _send(bus, *offer())
    assert status[-1].state == "staged" and a.version == "1.0.0" and a.slots["inactive"] == "1.1.0"
    assert a.request_activation()
    a.activate_now()
    for _ in range(60):
        clock.advance(0.1)
        a.tick(clock.now())
    assert a.version == "1.1.0" and switched == ["1.1.0"] and "healthy" in [s.state for s in status]


@pytest.mark.parametrize("case, detail", [("wrong_key", "bad release signature"),
                                          ("old", "rollback refused"),
                                          ("corrupt", "hash does not match")])
def test_bad_releases_are_rejected(release, case, detail) -> None:
    from swarmnet.backbone.comms.security import release_keypair
    pub, offer = release
    a, bus, clock, status, switched = _agent(pub)
    if case == "wrong_key":
        _send(bus, *offer(key=release_keypair(None)[0]))
    elif case == "old":
        a.version = "2.0.0"
        _send(bus, *offer())
    else:
        _send(bus, *offer(), corrupt=1)
    assert status[-1].state == "rejected" and detail in status[-1].detail
    assert a.staged is None and not switched


def test_unhealthy_build_rolls_back(release) -> None:
    pub, offer = release
    healthy = [True]
    a, bus, clock, status, switched = _agent(pub, health=lambda: None if healthy[0] else "extension failed")
    _send(bus, *offer())
    a.request_activation()
    a.activate_now()
    healthy[0] = False
    clock.advance(0.1)
    a.tick(clock.now())
    assert a.version == "1.0.0" and switched == ["1.1.0", "1.0.0"]
    assert status[-1].state == "rolled_back" and "extension failed" in status[-1].detail


def test_only_a_commander_may_push_software_or_activate_it() -> None:
    from swarmnet.ground import GroundStation

    class _Null:
        def bind(self, *_a): ...
        def send(self, _e): ...
        def reachable(self, *_a): return True

    g = GroundStation(SimClock(), _Null())
    fm = g.fleet_manager
    assert fm.start_campaign(b"x" * 100, "9.9.9", b"sig", operator="ops", role="operator") is None
    assert g.command("update_activate", 1, operator="ops", role="operator") is None
    assert g.command("update_activate", 1, operator="boss", role="commander") is not None
    refused = [e for e in g.audit if not e.allowed]
    assert [e.detail for e in refused] == ["only a commander may push software", "commander only"]
