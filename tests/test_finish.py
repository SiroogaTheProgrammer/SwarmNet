"""Kalman filter, extension timers/budgets, wire codec, secure transport, image map-matching,
pixel classifier, ghost rejection, operator auth/commands, live server."""

from __future__ import annotations

import dataclasses
import json
import math
import random
import threading
import time
import urllib.error
import urllib.request
from functools import partial
from http.server import ThreadingHTTPServer
from pathlib import Path

import pytest

from swarmnet.backbone.comms import Envelope, codec
from swarmnet.backbone.navigation import NavConfig, NavigationEstimator
from swarmnet.backbone.navigation.estimator import Axis
from swarmnet.backbone.platform import Bus, ExtensionRuntime, SimClock
from swarmnet.backbone.swarm import Membership, Tasking
from swarmnet.contracts import (
    COMMANDS,
    EXT_DETECTIONS,
    MISSION,
    NAV_POSE,
    SENSOR_IMU,
    SENSOR_VIO,
    Command,
    Detection,
    Extension,
    Health,
    Heartbeat,
    ImuSample,
    IntegrityLevel,
    Manifest,
    Mission,
    PoseEstimate,
    Sector,
    Vec3,
    VioDelta,
)
from swarmnet.extensions.small_uav import BearingTriangulator, chip_features
from swarmnet.ground.auth import Authenticator, totp
from swarmnet.sim.swarm import evaluate_swarm, load_swarm, run_swarm

ROOT = Path(__file__).resolve().parents[1]
CYBER = ROOT / "scenarios" / "swarm_cyber.toml"
CONTESTED = ROOT / "scenarios" / "swarm_contested.toml"
crypto = pytest.importorskip("cryptography")


def _pose(node: int, x: float = 0.0, y: float = 0.0, t: float = 0.0) -> PoseEstimate:
    return PoseEstimate(t, node, Vec3(x, y, 0), Vec3(), Vec3(1, 1, 1), IntegrityLevel.NOMINAL, ("vio",))


# ---------------------------------------------------------------- Kalman filter

def test_axis_tracks_accelerating_motion_and_shrinks_uncertainty() -> None:
    rng, ax = random.Random(1), Axis(0.0, 5.0, 2.0)
    p = v = 0.0
    for _ in range(600):  # 60 s, 0.1 s steps, constant 0.5 m/s^2 then cruise
        a = 0.5 if v < 10 else 0.0
        p, v = p + v * 0.1 + 0.5 * a * 0.01, v + a * 0.1
        ax.predict(a + rng.gauss(0, 0.05), 0.1, 0.3 ** 2)
        ax.update_v(v + rng.gauss(0, 0.2), 0.2 ** 2)
        if _ % 10 == 0:
            ax.update_p(p + rng.gauss(0, 1.5), 1.5 ** 2)
    assert abs(ax.p - p) < 3 * math.sqrt(ax.pp) and abs(ax.v - v) < 0.3 and ax.pp < 4.0


def test_estimator_uses_imu_mode_when_imu_present() -> None:
    bus, clock = Bus(), SimClock()
    nav = NavigationEstimator(bus, clock, 1, NavConfig())
    poses = []
    bus.subscribe(NAV_POSE, poses.append)
    for k in range(1, 30):
        bus.publish(SENSOR_IMU, ImuSample(k * 0.1, Vec3(1.0, 0, 0), 0.05))
        bus.publish(SENSOR_VIO, VioDelta(k * 0.1, 0.1, Vec3(0.1 * k * 0.1, 0, 0), 0.02))
    assert "imu" in poses[-1].active_sources and nav.vel.x > 1.5


def test_filter_uncertainty_is_honest_in_the_swarm() -> None:
    """Share of true errors inside the reported 2-sigma circle (ideal ~86 % for 2-D)."""
    from swarmnet.sim.swarm import SwarmSim
    scn = dataclasses.replace(load_swarm(CONTESTED), duration=150)
    sim = SwarmSim(scn)
    inside = total = 0
    for _ in range(round(scn.duration / scn.dt)):
        sim.step()
        for nid in sim.alive_ids():
            n = sim.nodes[nid]
            if nid in sim.result.naive or n.pose is None:
                continue
            err = (n.nav.pos - sim.truth[nid].pos).norm_h()
            inside += err <= 2 * max(n.pose.sigma.x, n.pose.sigma.y)
            total += 1
    assert 0.75 <= inside / total <= 0.99


# ---------------------------------------------------------------- runtime timers & budgets

class Ticker(Extension):
    manifest = Manifest("ticker", "0.1.0", "0.3", max_cpu_fraction=0.1)

    def configure(self, ctx) -> None:
        super().configure(ctx)
        self.fired = []
        ctx.every(1.0, lambda: self.fired.append(ctx.now()))


def test_timers_fire_on_node_clock() -> None:
    clock = SimClock()
    rt = ExtensionRuntime(Bus(), clock, 1)
    h = rt.load(Ticker)
    rt.activate_all()
    for _ in range(35):
        clock.advance(0.1)
        rt.tick(clock.now())
    assert len(h.ext.fired) == 3


def test_cpu_budget_degrades_and_optionally_sheds() -> None:
    fake = [0.0]

    class Hog(Ticker):
        manifest = Manifest("hog", "0.1.0", "0.3", max_cpu_fraction=0.1)

        def configure(self, ctx) -> None:
            Extension.configure(self, ctx)
            self.fired = []

            def burn() -> None:
                fake[0] += 0.5  # pretend each call costs 0.5 s of CPU
                self.fired.append(ctx.now())

            ctx.every(1.0, burn)

    clock = SimClock()
    rt = ExtensionRuntime(Bus(), clock, 1, budget_window_s=5.0, enforce_budgets=True,
                          cpu_clock=lambda: fake[0])
    rt.load(Hog)
    rt.activate_all()
    for _ in range(120):
        clock.advance(0.1)
        rt.tick(clock.now())
    st = rt.status()["hog"]
    assert st["over_budget"] and st["health"] == Health.DEGRADED.value and st["shed"] > 0


# ---------------------------------------------------------------- codec & secure transport

def test_codec_round_trips_nested_messages_and_rejects_unknown_types() -> None:
    d = Detection(1.0, 2, "x", "uav.small", 0.8, bearing_rad=0.3, sensor_pose=_pose(2, 5, 6),
                  attributes={"cnr": 7.0})
    topic, back = codec.decode(codec.encode(EXT_DETECTIONS, d))
    assert topic is EXT_DETECTIONS and back == d
    bad = json.dumps({"v": 1, "topic": "ext/detections", "msg": {"_t": "os.system", "f": {}}}).encode()
    with pytest.raises(codec.CodecError):
        codec.decode(bad)


class _Null:
    def send(self, env): ...
    def bind(self, node_id, receiver): ...
    def reachable(self, a, b): return True


def _pair():
    from swarmnet.backbone.comms.security import Keyring, SecureTransport
    ring, privs = Keyring.provision([0, 1, 2], seed=5)
    clock = SimClock(100.0)
    return {n: SecureTransport(_Null(), n, privs[n], ring, clock) for n in (0, 1, 2)}, clock


def test_secure_frames_round_trip_and_reject_tampering_replay_and_impersonation() -> None:
    from swarmnet.backbone.comms.security import Keyring, SecureTransport
    t, clock = _pair()
    cmd = Command(100.0, 0, 1, "rtb", 2)
    frame = t[0].seal(Envelope(0, COMMANDS, cmd, 100.0))
    assert t[2].open(frame).msg == cmd
    assert t[2].open(frame) is None and t[2].stats.rejected_replay == 1  # same frame again
    tampered = bytearray(t[0].seal(Envelope(0, COMMANDS, cmd, 100.0)))
    tampered[40] ^= 1
    assert t[2].open(bytes(tampered)) is None and t[2].stats.rejected_signature == 1
    liar = t[1].seal(Envelope(1, COMMANDS, cmd, 100.0))  # drone 1 tries to speak as the ground
    assert t[2].open(liar) is None and t[2].stats.rejected_impersonation == 1
    ring2, privs2 = Keyring.provision([0], seed=None)  # attacker's own key claiming id 0
    forged = SecureTransport(_Null(), 0, privs2[0], ring2, clock).seal(Envelope(0, COMMANDS, cmd, 100.0))
    assert t[2].open(forged) is None
    old = t[0].seal(Envelope(0, COMMANDS, cmd, 100.0))
    t[2].clock = SimClock(400.0)  # receiver's clock is far ahead: the frame is stale
    assert t[2].open(old) is None and t[2].stats.rejected_stale == 1


@pytest.mark.parametrize("secure", [True, False])
def test_cyber_attack_contained_only_with_secure_comms(secure: bool) -> None:
    scn = dataclasses.replace(load_swarm(CYBER), secure_comms=secure)
    r = run_swarm(scn)
    if secure:
        assert not [(n, d) for n, ok, d in evaluate_swarm(scn, r) if not ok]
    else:
        assert any("rtb" in what for _, what in r.forged_obeyed)  # the threat is real without it


# ---------------------------------------------------------------- perception

def test_image_map_matching_is_accurate_and_refuses_featureless_water() -> None:
    from swarmnet.backbone.navigation.mapmatch import MapMatcher
    from swarmnet.sim.swarm.terrain import Terrain
    scn = load_swarm(CONTESTED)
    ter, rng = Terrain(scn), random.Random(4)
    m = MapMatcher(ter.reference)
    errs = []
    for _ in range(40):
        truth = Vec3(rng.uniform(100, 1000), rng.uniform(800, 1900), 60)
        fix = m.match(ter.camera(truth, rng), truth + Vec3(rng.gauss(0, 8), rng.gauss(0, 8), 0), 8.0, 0.0)
        if fix:
            errs.append((fix.position - truth).norm_h())
    assert len(errs) >= 35 and max(errs) < 6
    lake = [m.match(ter.camera(Vec3(1300, 450, 60), rng), Vec3(1305, 455, 60), 8.0, 0.0) for _ in range(20)]
    assert all(f is None for f in lake)


def test_pixel_features_separate_drones_from_birds() -> None:
    from swarmnet.sim.swarm.eo import Appearance, render_chip
    rng, ifov = random.Random(1), 0.0005
    drone = [chip_features(render_chip(rng, Appearance(0, 0, 200, 0.6 / (200 * ifov), 1.1, 0.5, 0.25)))
             for _ in range(10)]
    bird = [chip_features(render_chip(rng, Appearance(0, 0, 150, 0.6 / (150 * ifov), 1 + 2 * abs(math.sin(k)),
                                                      0.2, 0.2))) for k in range(10)]
    empty = [chip_features(render_chip(rng, None)) for _ in range(10)]
    import statistics as st
    assert st.median(f[0] for f in drone) > 4.5 > st.median(f[0] for f in empty)
    assert st.pstdev([f[2] for f in bird]) > 0.35 > st.pstdev([f[2] for f in drone])


def test_triangulator_rejects_ghost_contradicted_by_a_witness() -> None:
    clock, bus = SimClock(10.0), Bus()
    rt = ExtensionRuntime(bus, clock, 0)
    h = rt.load(BearingTriangulator)
    rt.activate_all()
    targets = [Vec3(300, 400, 0), Vec3(700, 400, 0)]
    sensors = {1: Vec3(300, 0, 0), 2: Vec3(700, 0, 0), 3: Vec3(500, 800, 0)}
    for node, p in sensors.items():
        for tgt in targets:
            b = math.atan2(tgt.y - p.y, tgt.x - p.x)
            bus.publish(EXT_DETECTIONS, Detection(10.0, node, "d", "uav.small", 0.9, bearing_rad=b,
                                                  sensor_pose=_pose(node, p.x, p.y, 10.0)))
    cands = h.ext._candidates(10.0)
    assert len(cands) == 2 and all(min((c - t).norm_h() for t in targets) < 5 for c, _, _ in cands)
    assert h.ext.contradicted >= 1  # the ghost intersections were refused


# ---------------------------------------------------------------- swarm + ground operations

def test_declare_lost_restores_quorum() -> None:
    m = Membership(1, 1.0, timeout_s=1.0)
    for p in (2, 3, 4):
        m.on_heartbeat(Heartbeat(0.0, p, 1, 1.0), 0.0)
    m.tick(5.0)  # 2, 3, 4 all silent: 1 of 4
    assert not m.has_quorum()
    for p in (2, 3, 4):
        m.forget(p)
    assert m.has_quorum()


def test_busy_drone_gives_sectors_away() -> None:
    clock, bus = SimClock(), Bus()
    m = Membership(1, 1.0)
    m.on_heartbeat(Heartbeat(0.0, 2, 1, 1.0, position=Vec3(100, 0, 0), available=False), 0.0)
    t = Tasking(bus, clock, 1, m, settle_s=0.0)
    sectors = tuple(Sector(i, Vec3(i * 100, 0, 0), Vec3(i * 100 + 100, 100, 0)) for i in (1, 2))
    bus.publish(MISSION, Mission(0.0, 0, "m", sectors))
    t.tick(1.0)
    assert set(t.table.values()) == {1}


def test_auth_hashes_locks_out_and_expires() -> None:
    now = [1000.0]
    a = Authenticator(clock=lambda: now[0], require_2fa=())  # password-only here; TOTP: test_simplified
    a.add_user("alice", "correct horse battery", "operator", iterations=1000)
    assert "correct" not in json.dumps(a.users)
    assert a.login("alice", "wrong") is None
    s = a.login("alice", "correct horse battery")
    assert s and a.session(s.token).role == "operator"
    for _ in range(5):
        a.login("alice", "wrong")
    assert a.login("alice", "correct horse battery") is None  # locked out
    now[0] += 9 * 3600
    assert a.session(s.token) is None  # expired


def test_ground_refuses_and_audits_commands_from_viewers() -> None:
    from swarmnet.ground import GroundStation
    g = GroundStation(SimClock(), _Null())
    assert g.command("rtb", 2, operator="guest", role="viewer") is None
    assert g.command("rtb", 2, operator="ops", role="operator") is not None
    assert [(e.operator, e.allowed) for e in g.audit] == [("guest", False), ("ops", True)]


def test_live_server_requires_login_and_enforces_roles() -> None:
    from swarmnet.sim.swarm.live import Handler, LiveRun
    scn = dataclasses.replace(load_swarm(CYBER), duration=60, attackers=())
    live = LiveRun(scn, speed=50)
    auth = Authenticator()
    auth.add_user("op", "operator-pass-123", "operator", iterations=1000)
    secret = auth.enroll_totp("op")
    auth.add_user("vw", "viewer-pass-123", "viewer", iterations=1000)
    srv = ThreadingHTTPServer(("127.0.0.1", 0), partial(Handler, live=live, auth=auth))
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    base = f"http://127.0.0.1:{srv.server_address[1]}"
    live.start()

    def call(path, body=None, token=None):
        req = urllib.request.Request(base + path, data=None if body is None else json.dumps(body).encode(),
                                     headers={"Content-Type": "application/json",
                                              **({"Authorization": f"Bearer {token}"} if token else {})})
        try:
            with urllib.request.urlopen(req, timeout=5) as r:
                return r.status, json.loads(r.read())
        except urllib.error.HTTPError as e:
            return e.code, json.loads(e.read())

    try:
        assert call("/api/state")[0] == 401
        assert call("/api/login", {"user": "op", "password": "nope"})[0] == 401
        vw = call("/api/login", {"user": "vw", "password": "viewer-pass-123"})[1]["token"]
        code, body = call("/api/login", {"user": "op", "password": "operator-pass-123"})
        assert code == 401 and body["reason"] == "code_required"  # operators need two factors
        op = call("/api/login", {"user": "op", "password": "operator-pass-123",
                                 "code": totp(secret, time.time())})[1]["token"]
        time.sleep(0.5)
        code, st = call("/api/state?since=0", token=vw)
        assert code == 200 and st["frames"] and "meta" in st
        assert call("/api/command", {"command": "rtb", "target": 1}, vw)[0] == 403
        assert call("/api/command", {"command": "rtb", "target": 1}, op)[0] == 200
        goto = {"command": "goto", "target": 1, "x": 500, "y": 500,
                "args": {"alt_m": 90, "bogus": 1, "speed_mps": "x"}}
        assert call("/api/command", goto, op)[0] == 200
        with live.lock:
            # unknown and non-numeric args are dropped
            # (the scenario may issue commands of its own meanwhile, so find the operator's goto)
            sent = [c for c in live.sim.ground.commands if c.command == "goto" and c.operator == "op"]
            assert sent and sent[-1].args == {"alt_m": 90.0}
        code, terrain = call("/api/terrain", token=vw)
        import base64
        assert code == 200 and base64.b64decode(terrain["png_b64"])[:4] == b"\x89PNG" and terrain["res_m"] > 0
        assert call("/api/terrain")[0] == 401
        audit = call("/api/state?since=0", token=op)[1]["audit"]
        # the sim may auto-approve its own tasks meanwhile (more of them on a slow machine)
        people = [(a["operator"], a["allowed"]) for a in audit if a["operator"] != "auto-approve"]
        assert people[-3:] == [("vw", False), ("op", True), ("op", True)]
    finally:
        srv.shutdown()


# ---------------------------------------------------------------- finer operator control (contract 0.6)

def _guidance():
    from swarmnet.backbone.swarm.guidance import Guidance
    from swarmnet.contracts import NAV_SETPOINT
    bus, clock = Bus(), SimClock()
    tasking = Tasking(bus, clock, 1, Membership(1, 1.0), settle_s=0.0)
    g = Guidance(bus, 1, tasking, home=Vec3(0, 0, 0))
    out = []
    bus.subscribe(NAV_SETPOINT, out.append)

    def pose(x, y, z, t=1.0):
        bus.publish(NAV_POSE, PoseEstimate(t, 1, Vec3(x, y, z), Vec3(), Vec3(1, 1, 1),
                                           IntegrityLevel.NOMINAL, ("vio",)))
        return out[-1]
    return g, pose


def test_goto_hold_and_set_flight_steer_guidance_and_clamp_limits() -> None:
    g, pose = _guidance()
    pose(100, 100, 50)
    g.goto(Vec3(500, 300, 0), alt=80)
    sp = pose(100, 100, 50)
    assert g.mode == "goto" and (sp.position.x, sp.position.y, sp.position.z) == (500, 300, 80)
    g.hold()
    sp = pose(120, 90, 60)
    # hovers where it was when told, not where it drifted to
    assert g.mode == "hold" and (sp.position.x, sp.position.y, sp.position.z) == (100, 100, 50)
    g.set_flight(speed=99, alt=5)  # out of limits: clamped, not refused
    assert (g.speed, g.altitude) == (20.0, 20.0)
    g.goto(Vec3(0, 0, 0))  # no altitude given: the operator's flight altitude
    assert pose(0, 0, 20).position.z == 20.0
    g.loiter(Vec3(0, 0, 0), radius=1, until=1e9)
    assert g.override[2] == 20.0  # orbit radius has a floor
    g.resume()
    assert g.mode == "idle"


def test_ground_accepts_new_commands_and_a_drone_flies_goto_then_holds() -> None:
    from swarmnet.sim.swarm.recorder import Recorder
    from swarmnet.sim.swarm.runner import SwarmSim
    scn = dataclasses.replace(load_swarm(CONTESTED), duration=200)
    sim = SwarmSim(scn, Recorder(scn.record_dt))
    while sim.clock.now() < 20:
        sim.step()
    target = Vec3(1000, 1000, 0)
    c = sim.ground.command("goto", 2, target, operator="ops", role="operator", args={"alt_m": 70})
    assert c is not None and c.args == {"alt_m": 70}
    while sim.clock.now() < 150:
        sim.step()
    truth = sim.truth[2].pos
    assert math.hypot(truth.x - target.x, truth.y - target.y) < 60, truth  # arrived (nav error included)
    assert abs(truth.z - 70) < 10
    assert sim.nodes[2].guidance.mode == "goto"
    assert sim.ground.command("hold", 2, operator="ops", role="operator") is not None
    assert sim.ground.command("set_flight", 2, operator="ops", role="viewer", args={"speed_mps": 5}) is None
