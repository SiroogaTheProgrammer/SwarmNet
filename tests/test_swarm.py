"""Swarm-level behaviour: comms bridge, radio, tasking, fusion extensions, full scenarios."""

from __future__ import annotations

import dataclasses
import json
import math
import random
from pathlib import Path

import pytest

from swarmnet.backbone.comms import CommsBridge, Envelope
from swarmnet.backbone.navigation import GnssIntegrityMonitor
from swarmnet.backbone.platform import Bus, SimClock
from swarmnet.backbone.swarm import Membership, Tasking, lawnmower
from swarmnet.contracts import (
    ASSIGNMENTS,
    MISSION,
    NAV_INTEGRITY,
    NAV_POSE,
    Anomaly,
    Assignment,
    Heartbeat,
    IntegrityLevel,
    Mission,
    NavIntegrityEvent,
    PoseEstimate,
    Sector,
    Vec3,
)
from swarmnet.extensions.gnss_mapping import fit_jammer
from swarmnet.extensions.small_uav import intersect
from swarmnet.sim.swarm import Recorder, evaluate_swarm, load_swarm, run_swarm
from swarmnet.sim.swarm.scenario import Radio
from swarmnet.sim.swarm.world import SimRadio

ROOT = Path(__file__).resolve().parents[1]
CONTESTED = ROOT / "scenarios" / "swarm_contested.toml"


def _pose(node: int, t: float = 0.0) -> PoseEstimate:
    return PoseEstimate(t, node, Vec3(), Vec3(), Vec3(1, 1, 1), IntegrityLevel.NOMINAL, ("vio",))


class FakeTransport:
    def __init__(self, reachable: bool = True) -> None:
        self.sent: list[Envelope] = []
        self.up = reachable
        self.receiver = None

    def send(self, env: Envelope) -> None:
        self.sent.append(env)

    def bind(self, node_id, receiver) -> None:
        self.receiver = receiver

    def reachable(self, src: int, dst: int) -> bool:
        return self.up


# ---------------------------------------------------------------- comms

def test_bridge_forwards_only_own_messages_rate_limited() -> None:
    bus, clock, tr = Bus(), SimClock(), FakeTransport()
    CommsBridge(bus, clock, 1, tr, {NAV_POSE: 1.0})
    for i in range(10):  # 10 own poses within 0.9 s -> one sent
        clock.advance(0.1) if i else None
        bus.publish(NAV_POSE, _pose(1, clock.now()))
    bus.publish(NAV_POSE, _pose(2))  # someone else's pose: never forwarded
    assert len(tr.sent) == 1 and tr.sent[0].msg.node_id == 1


def test_bridge_accept_list_keeps_peer_poses_off_the_drone_bus() -> None:
    bus, clock, tr = Bus(), SimClock(), FakeTransport()
    CommsBridge(bus, clock, 1, tr, {}, accept=(MISSION,))
    got = []
    bus.subscribe(NAV_POSE, got.append)
    tr.receiver(Envelope(2, NAV_POSE, _pose(2), 0.0))
    assert got == []


def test_store_and_forward_holds_until_sink_reachable() -> None:
    bus, clock, tr = Bus(), SimClock(), FakeTransport(reachable=False)
    bridge = CommsBridge(bus, clock, 1, tr, {NAV_INTEGRITY: 0.0}, reliable=(NAV_INTEGRITY,), sink=0)
    ev = NavIntegrityEvent(5.0, 1, "gnss", Anomaly.SPOOFING_SUSPECTED, 0.9, 7.0, Vec3())
    bus.publish(NAV_INTEGRITY, ev)
    assert tr.sent == [] and len(bridge.outbox) == 1
    tr.up = True
    bridge.flush()
    assert [e.msg for e in tr.sent] == [ev] and not bridge.outbox


def test_radio_multi_hop_and_range() -> None:
    radio = SimRadio(Radio(range_m=500, loss=0.0, latency_s=0.1), seed=1)
    got: dict[int, list] = {0: [], 1: [], 2: []}
    for n in got:
        radio.bind(n, got[n].append)
    radio.set_positions(0.0, {0: Vec3(0, 0, 0), 1: Vec3(400, 0, 0), 2: Vec3(800, 0, 0)})
    assert radio.hops(0, 2) == 2 and radio.reachable(2, 0)
    radio.send(Envelope(2, NAV_POSE, _pose(2), 0.0))
    radio.deliver(0.15)
    assert len(got[1]) == 1 and got[0] == []  # 2 hops = 0.2 s latency to ground
    radio.deliver(0.25)
    assert len(got[0]) == 1
    radio.set_positions(1.0, {0: Vec3(0, 0, 0), 2: Vec3(800, 0, 0)})  # relay gone
    assert not radio.reachable(2, 0)


# ---------------------------------------------------------------- tasking

def _mission(n: int) -> Mission:
    sectors = tuple(Sector(i + 1, Vec3(i * 100, 0, 0), Vec3(i * 100 + 100, 100, 0)) for i in range(n))
    return Mission(0.0, 0, "m", sectors)


def _leader_tasking(peers: list[int], n_sectors: int):
    clock, bus = SimClock(), Bus()
    m = Membership(1, 1.0, timeout_s=1.5)
    for p in peers:
        m.on_heartbeat(Heartbeat(0.0, p, 1, 1.0, position=Vec3(p * 100, 0, 0)), 0.0)
    t = Tasking(bus, clock, 1, m, settle_s=0.0)
    bus.publish(MISSION, _mission(n_sectors))
    return clock, bus, m, t


def test_allocation_is_balanced_and_sticky() -> None:
    clock, bus, m, t = _leader_tasking([2, 3], 6)
    t.tick(1.0)
    loads = sorted([list(t.table.values()).count(n) for n in (1, 2, 3)])
    assert loads == [2, 2, 2]
    before = dict(t.table)
    t.tick(5.0)
    assert t.table == before  # nothing changed -> no reshuffle


def test_failover_reassigns_dead_members_sectors() -> None:
    clock, bus, m, t = _leader_tasking([2, 3, 4], 4)
    t.tick(1.0)
    held = [s for s, a in t.table.items() if a == 4]
    for now in (1.0, 2.0, 3.0):  # 2 and 3 keep beating, 4 is silent
        for p in (2, 3):
            m.on_heartbeat(Heartbeat(now, p, 2, 1.0, position=Vec3(p * 100, 0, 0)), now)
    m.tick(3.0)
    t.tick(3.0)
    assert held and all(t.table[s] != 4 for s in held)


def test_minority_partition_does_not_reallocate() -> None:
    clock, bus, m, t = _leader_tasking([2, 3, 4, 5], 5)
    t.tick(1.0)
    before = dict(t.table)
    m.tick(10.0)  # everyone else silent: we are 1 of 5 -> no quorum
    assert not m.has_quorum()
    t.tick(10.0)
    assert t.table == before


def test_newer_epoch_table_wins_after_partition_heals() -> None:
    clock, bus = SimClock(), Bus()
    m = Membership(3, 1.0)
    t = Tasking(bus, clock, 3, m)
    bus.publish(MISSION, _mission(2))
    bus.publish(ASSIGNMENTS, Assignment(1.0, 1, "m", 1, 3, epoch=5))
    bus.publish(ASSIGNMENTS, Assignment(2.0, 2, "m", 1, 2, epoch=4))  # stale table from an old leader
    assert t.table[1] == 3 and t.epoch == 5


def test_lawnmower_covers_sector() -> None:
    pts = lawnmower(Sector(1, Vec3(0, 0, 0), Vec3(600, 400, 0)), 100, 50)
    assert len(pts) == 8 and {p.y for p in pts} == {50, 150, 250, 350}


# ---------------------------------------------------------------- navigation cross-check

def test_mapmatch_crosscheck_catches_slow_drag_vio_cannot() -> None:
    """Closes (over textured terrain) the blind spot documented in test_navigation."""
    rng, mon = random.Random(8), GnssIntegrityMonitor()
    alarm = None
    for i in range(3000):  # 600 s at 5 Hz; drag 0.05 m/s - below the VIO drift bound
        t = i * 0.2
        drag = 0.05 * t
        g = Vec3(drag + rng.gauss(0, 1.5), rng.gauss(0, 1.5), 0)
        mon.update(t, g, 1.5, Vec3())
        if i % 5 == 0:
            v = mon.crosscheck(t, g, 1.5, Vec3(rng.gauss(0, 4), rng.gauss(0, 4), 0), 4.0)
            if v.anomaly is Anomaly.SPOOFING_SUSPECTED:
                alarm = (t, drag)
                break
    assert alarm is not None and alarm[1] < 15  # caught, with bounded error


def test_mapmatch_never_vouches_for_a_constant_false_offset() -> None:
    rng, mon = random.Random(9), GnssIntegrityMonitor()
    mon.mark_lost(0.0)
    for i in range(500):
        t = i * 1.0
        g = Vec3(25 + rng.gauss(0, 1.5), rng.gauss(0, 1.5), 0)  # spoofer holds a 25 m offset
        v = mon.crosscheck(t, g, 1.5, Vec3(rng.gauss(0, 4), rng.gauss(0, 4), 0), 4.0)
        assert v.anomaly is not Anomaly.SOURCE_RESTORED


# ---------------------------------------------------------------- fusion extensions

def test_fit_jammer_locates_emitter_and_reports_honest_sigma() -> None:
    rng, truth, power = random.Random(3), Vec3(1200, 900, 0), 63.5
    around = []
    for _ in range(60):
        a, r = rng.uniform(0, 2 * math.pi), rng.uniform(350, 1100)
        p = Vec3(truth.x + r * math.cos(a), truth.y + r * math.sin(a), 0)
        around.append((p, power - 20 * math.log10(r) + rng.gauss(0, 0.7)))
    pos, p_hat, rms, sigma = fit_jammer(around)
    assert (pos - truth).norm_h() < 40 and abs(p_hat - power) < 2 and sigma < 60
    one_side = [(p, jn) for p, jn in around if p.x < truth.x - 300][:12]  # poor geometry
    pos2, _, _, sigma2 = fit_jammer(one_side)
    assert sigma2 > 2 * sigma  # less information -> admits more uncertainty
    assert (pos2 - truth).norm_h() < 3 * sigma2


def test_bearing_intersection() -> None:
    p = intersect(Vec3(0, 0, 0), math.radians(45), Vec3(200, 0, 0), math.radians(135), math.radians(15), 2000)
    assert p is not None and abs(p.x - 100) < 1e-6 and abs(p.y - 100) < 1e-6
    assert intersect(Vec3(0, 0, 0), 0.0, Vec3(0, 10, 0), 0.01, math.radians(15), 2000) is None  # parallel
    assert intersect(Vec3(0, 0, 0), math.radians(-45), Vec3(200, 0, 0), math.radians(-135),
                     math.radians(15), 2000) is not None
    assert intersect(Vec3(0, 0, 0), math.radians(225), Vec3(200, 0, 0), math.radians(315),
                     math.radians(15), 2000) is None  # rays cross behind both sensors


# ---------------------------------------------------------------- full scenario

@pytest.fixture(scope="module")
def contested():
    scn = load_swarm(CONTESTED)
    rec = Recorder(scn.record_dt)
    return scn, run_swarm(scn, rec), rec


def test_contested_scenario_checks_pass(contested) -> None:
    scn, res, _ = contested
    failed = [(n, d) for n, ok, d in evaluate_swarm(scn, res) if not ok]
    assert not failed


@pytest.mark.parametrize("seed", [3, 7, 9])  # 3 and 9 once exposed correlated map-matching bias
def test_no_false_spoof_alarms_without_threats(seed: int) -> None:
    scn = dataclasses.replace(load_swarm(CONTESTED), seed=seed, spoofers=(), jammers=(), intruders=(),
                              duration=300)
    res = run_swarm(scn)
    assert [e for e in res.integrity if e.anomaly is Anomaly.SPOOFING_SUSPECTED] == []


def test_recording_is_valid_json_for_the_viewer(contested, tmp_path) -> None:
    scn, res, rec = contested
    out = rec.save(tmp_path / "run.json", res)
    data = json.loads(out.read_text(encoding="utf-8"))
    assert {"meta", "static", "frames", "events", "summary"} <= set(data)
    assert data["frames"] and {"t", "d", "i", "e", "est", "b"} <= set(data["frames"][0])
    assert {"tx", "ex", "gx", "lvl", "src", "hops", "queued", "sec"} <= set(data["frames"][-1]["d"][0])


def test_swarm_runs_are_deterministic() -> None:
    scn = dataclasses.replace(load_swarm(CONTESTED), duration=120)
    a, b = run_swarm(scn), run_swarm(scn)
    assert a.max_error == b.max_error and len(a.alerts) == len(b.alerts)
