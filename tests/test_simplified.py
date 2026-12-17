"""Tests for the parts that used to be simplified: flight physics, map-matching geometry,
key rotation/revocation, HTTPS + two-factor login, process isolation, full-frame detection
with a learned classifier."""

from __future__ import annotations

import base64
import dataclasses
import json
import math
import random
import ssl
import statistics
import sys
import threading
import time
import urllib.request
from functools import partial
from http.server import ThreadingHTTPServer
from pathlib import Path

import pytest

from swarmnet.backbone.comms import Envelope, codec
from swarmnet.backbone.navigation import NavConfig, NavigationEstimator
from swarmnet.backbone.navigation.mapmatch import MapMatcher
from swarmnet.backbone.platform import Bus, ExtensionRuntime, SimClock
from swarmnet.backbone.platform.runtime import State
from swarmnet.contracts import (
    EXT_DETECTIONS,
    SENSOR_EO_FRAMES,
    SENSOR_GNSS,
    SENSOR_MAPMATCH,
    SWARM_HEARTBEAT,
    EoFrame,
    GnssFix,
    Heartbeat,
    MapMatchFix,
    Setpoint,
    Vec3,
)
from swarmnet.extensions.small_uav import Model, chip_measure, find_candidates, track_features
from swarmnet.ground.auth import Authenticator, totp
from swarmnet.ground.tls import CSP, HardenedHandler, check_bind
from swarmnet.sim.swarm import load_swarm
from swarmnet.sim.swarm.flight import FlightParams, Multirotor
from swarmnet.sim.swarm.scenario import Zone
from swarmnet.sim.swarm.terrain import Terrain

ROOT = Path(__file__).resolve().parents[1]
CONTESTED = ROOT / "scenarios" / "swarm_contested.toml"
crypto = pytest.importorskip("cryptography")


# ------------------------------------------------------------------------------------ flight
def _fly(drone: Multirotor, seconds: float) -> None:
    for _ in range(round(seconds / 0.1)):
        drone.step(0.1, drone.pos, drone.vel)


def test_hover_in_wind_leans_into_it_and_holds_position() -> None:
    d = Multirotor(1, Vec3(0, 0, 60), wind=Vec3(5, 0, 0))
    d.on_setpoint(Setpoint(0, 1, Vec3(0, 0, 60), 12))
    _fly(d, 60)
    p = d.p
    drag = p.drag_lin * 5 + p.drag_quad * 25  # specific drag force at 5 m/s airspeed
    assert (d.pos - Vec3(0, 0, 60)).norm() < 0.1
    assert d.tilt_x < 0 and d.tilt_deg == pytest.approx(math.degrees(math.atan(drag / 9.81)), abs=0.3)


def test_sideways_acceleration_needs_tilt_first() -> None:
    d = Multirotor(1, Vec3(0, 0, 60))
    d.on_setpoint(Setpoint(0, 1, Vec3(500, 0, 60), 12))
    d.step(0.1, d.pos, d.vel)
    assert d.vel.x < 0.5 * d.p.max_accel * 0.1  # attitude and motor lags: far below the commanded rate
    tilts = []
    for _ in range(100):
        d.step(0.1, d.pos, d.vel)
        tilts.append(d.tilt_deg)
    assert max(tilts) <= d.p.max_tilt_deg + 0.5
    assert d.vel.x == pytest.approx(12, abs=0.5)  # reaches cruise


def test_fast_flight_into_wind_costs_more_power_than_hovering() -> None:
    hover = Multirotor(1, Vec3(0, 0, 60))
    hover.on_setpoint(Setpoint(0, 1, Vec3(0, 0, 60), 12))
    cruise = Multirotor(2, Vec3(0, 0, 60), wind=Vec3(-6, 0, 0))
    cruise.on_setpoint(Setpoint(0, 2, Vec3(5000, 0, 60), 15))
    _fly(hover, 20)
    _fly(cruise, 20)
    assert hover.power_ratio == pytest.approx(1.0, abs=0.01)
    assert cruise.power_ratio > 1.05


def test_autopilot_flies_by_the_estimate_not_the_truth() -> None:
    d = Multirotor(1, Vec3(0, 0, 60))
    d.on_setpoint(Setpoint(0, 1, Vec3(0, 0, 60), 12))
    for _ in range(300):  # navigation believes it is 20 m east of where it is
        d.step(0.1, d.pos + Vec3(20, 0, 0), d.vel)
    assert d.pos.x == pytest.approx(-20, abs=0.5)


def test_unknown_flight_parameter_is_rejected() -> None:
    with pytest.raises(ValueError):
        FlightParams.from_dict({"thrust_to_weigth": 2.0})


# ------------------------------------------------------------------------------------ map-matching
@pytest.fixture(scope="module")
def terrain():
    scn = load_swarm(CONTESTED)
    scn = dataclasses.replace(scn, terrain=scn.terrain + (Zone(Vec3(200, 1300, 0), Vec3(500, 1700, 0),
                                                               "repetitive"),))
    return Terrain(scn)


def _match(ter, m, rng, x, y, prior_sigma=2.0, prior_err=2.0):
    h, yaw = rng.uniform(45, 90), rng.uniform(-math.pi, math.pi)
    ifov = ter.res / 60
    truth = Vec3(x, y, h)
    img = ter.camera(truth, rng, yaw, h * ifov)
    prior = Vec3(x + rng.gauss(0, prior_err), y + rng.gauss(0, prior_err), h)
    fix = m.match(img, prior, prior_sigma, 0.0, heading_rad=yaw + rng.gauss(0, math.radians(1.5)),
                  gsd_m=(h + rng.gauss(0, 0.5)) * ifov, heading_sigma_rad=math.radians(1.2))
    return fix, truth


def test_mapmatch_any_heading_and_height_with_honest_sigma(terrain) -> None:
    m, rng, z, n = MapMatcher(terrain.reference), random.Random(21), [], 120
    for _ in range(n):
        fix, truth = _match(terrain, m, rng, rng.uniform(600, 1900), rng.uniform(800, 1100))
        if fix:
            z += [(fix.position.x - truth.x) / fix.sigma, (fix.position.y - truth.y) / fix.sigma]
    assert len(z) / 2 >= 0.8 * n
    assert 0.6 < math.sqrt(statistics.fmean(v * v for v in z)) < 1.4
    assert max(abs(v) for v in z) < 5


def test_mapmatch_refuses_repetitive_terrain_instead_of_guessing(terrain) -> None:
    m, rng, bad, accepted = MapMatcher(terrain.reference), random.Random(22), 0, 0
    for _ in range(80):
        fix, truth = _match(terrain, m, rng, rng.uniform(260, 440), rng.uniform(1360, 1640), 12.0, 12.0)
        if fix:
            accepted += 1
            bad += (fix.position - truth).norm_h() > 2 * terrain.res
    assert bad == 0 and accepted <= 8


def test_mapmatch_shoreline_frames_are_refused_or_accurate(terrain) -> None:
    m, rng, errs = MapMatcher(terrain.reference), random.Random(23), []
    for _ in range(120):
        fix, truth = _match(terrain, m, rng, rng.uniform(1000, 1200), rng.uniform(260, 690))
        if fix:
            errs.append((fix.position - truth).norm_h())
    assert errs and max(errs) < 6.0  # a strip of shore alone used to give 10-30 m errors


def test_filter_gates_a_far_mapmatch_fix_but_cannot_lock_itself_out() -> None:
    bus, clock = Bus(), SimClock()
    nav = NavigationEstimator(bus, clock, 1, NavConfig(initial_position=Vec3(0, 0, 60)))
    for i in range(4):
        bus.publish(SENSOR_MAPMATCH, MapMatchFix(float(i), Vec3(80, 0, 60), 1.0, 0.9))
    assert nav.pos.x < 1.0 and nav.mapmatch_refused == 4
    bus.publish(SENSOR_MAPMATCH, MapMatchFix(5.0, Vec3(80, 0, 60), 1.0, 0.9))  # 5th in a row: accepted
    assert nav.pos.x >= 39  # fused (equal weights): the filter moves halfway to the fix


# ------------------------------------------------------------------------------------ comms
class _Radio:
    """Loss-free broadcast medium for SecureTransports, with an optional deaf list."""

    def __init__(self) -> None:
        self.rx: dict[int, object] = {}
        self.deaf: set[int] = set()

    def bind(self, node_id, receiver) -> None:
        self.rx[node_id] = receiver

    def send(self, env) -> None:
        for n, cb in list(self.rx.items()):
            if n != env.src and n not in self.deaf:
                cb(env)

    def reachable(self, *_a) -> bool:
        return True


def _mesh(ids=(0, 1, 2, 3)):
    from swarmnet.backbone.comms.security import Keyring, SecureTransport
    radio, clock = _Radio(), SimClock(100.0)
    ring, privs = Keyring.provision(list(ids), seed=9)
    ts = {n: SecureTransport(radio, n, privs[n], ring.for_node(n), clock) for n in ids}
    inbox: dict[int, list] = {n: [] for n in ids}
    for n, t in ts.items():
        t.bind(n, inbox[n].append)
    return radio, clock, ts, inbox


def _hb(n: int, t: float) -> Envelope:
    return Envelope(n, SWARM_HEARTBEAT, Heartbeat(t, n, 1, 1.0, 1.0, 0.0, (), Vec3(), True), t)


def test_rotation_moves_everyone_to_a_new_key_with_a_grace_period() -> None:
    radio, clock, ts, inbox = _mesh()
    old_frame = ts[1].seal(_hb(1, clock.now()))
    assert ts[0].rotate() == 1
    assert all(t.epoch == 1 for t in ts.values())
    ts[1].send(_hb(1, clock.now()))
    assert inbox[2] and inbox[2][-1].msg.node_id == 1
    assert ts[2].open(old_frame) is not None  # epoch 0 still accepted during the grace period
    clock.advance(11.0)
    assert ts[2].open(ts[3].seal(_hb(3, clock.now()))) is not None
    stale = ts[1]._frame(0, 0, codec.encode(SWARM_HEARTBEAT, _hb(1, clock.now()).msg))
    assert ts[2].open(stale) is None and ts[2].stats.rejected_retired_epoch == 1


def test_revoked_node_is_refused_and_cannot_read_new_traffic() -> None:
    radio, clock, ts, inbox = _mesh()
    captured = ts[3]
    ts[0].revoke(3)
    assert captured.evicted and captured.epoch == 0
    assert all(ts[n].epoch == 1 and 3 in ts[n].revoked for n in (0, 1, 2))
    before = len(inbox[1])
    captured.send(_hb(3, clock.now()))  # valid signature, revoked identity
    assert len(inbox[1]) == before and ts[1].stats.rejected_revoked >= 1
    frame = ts[1].seal(_hb(1, clock.now()))
    assert captured.open(frame) is None and captured.stats.rejected_unknown_epoch == 1


def test_only_the_authority_can_rotate_keys() -> None:
    radio, clock, ts, inbox = _mesh()
    with pytest.raises(PermissionError):
        ts[1].rotate()
    from swarmnet.backbone.comms.security import FRAME_TOPIC, KIND_REKEY
    forged = ts[1]._frame(KIND_REKEY, 5, json.dumps({"epoch": 5, "revoked": [2], "keys": {}}).encode())
    ts[1].inner.send(Envelope(1, FRAME_TOPIC, forged, clock.now()))
    assert ts[2].epoch == 0 and 2 not in ts[2].revoked and ts[2].stats.rejected_impersonation == 1


def test_member_that_missed_a_rekey_catches_up_from_a_resend() -> None:
    radio, clock, ts, inbox = _mesh()
    radio.deaf.add(2)
    ts[0].rotate()
    assert ts[2].epoch == 0
    radio.deaf.clear()
    for _ in range(12):
        clock.advance(1.0)
        ts[0].tick(clock.now())
    assert ts[2].epoch == 1


def test_declare_lost_revokes_keys_from_the_ground_station() -> None:
    from swarmnet.ground import GroundStation
    radio, clock, ts, inbox = _mesh()
    g = GroundStation(clock, ts[0])
    g.command("declare_lost", 3, operator="ops", role="operator")
    assert 3 in ts[0].revoked and ts[1].epoch == 1 and ts[3].evicted
    assert "keys revoked" in g.audit[-1].detail


# ------------------------------------------------------------------------------------ ground: 2FA, TLS
def test_totp_matches_rfc6238_vectors() -> None:
    secret = base64.b32encode(b"12345678901234567890").decode()
    assert [totp(secret, t) for t in (59, 1111111109, 1234567890)] == ["287082", "081804", "005924"]


def test_two_factor_login_rules() -> None:
    now = [1_000_000.0]
    a = Authenticator(clock=lambda: now[0])
    a.add_user("op", "operator-pass-1", "operator", iterations=1000)
    a.add_user("vw", "viewer-pass-12", "viewer", iterations=1000)
    assert a.attempt("op", "operator-pass-1") == (None, "enroll_required")
    assert a.attempt("vw", "viewer-pass-12")[1] == "ok"  # viewers may log in with a password only
    secret = a.enroll_totp("op")
    assert a.attempt("op", "operator-pass-1")[1] == "code_required"
    assert a.attempt("op", "wrong-password", totp(secret, now[0]))[1] == "invalid"
    code = totp(secret, now[0])
    assert a.attempt("op", "operator-pass-1", code)[1] == "ok"
    assert a.attempt("op", "operator-pass-1", code)[1] == "invalid"  # a code works once
    now[0] += 30
    assert a.attempt("op", "operator-pass-1", totp(secret, now[0] - 30))[1] == "invalid"  # older step: reused
    assert a.attempt("op", "operator-pass-1", totp(secret, now[0]))[1] == "ok"


def test_plain_http_only_on_loopback() -> None:
    assert check_bind("127.0.0.1", tls=False) is None
    assert check_bind("localhost", tls=False) is None
    assert check_bind("0.0.0.0", tls=False) is not None
    assert check_bind("0.0.0.0", tls=True) is None
    assert check_bind("192.168.1.5", tls=False, allow_insecure=True) is None


def test_live_server_over_https_sends_security_headers(tmp_path) -> None:
    from swarmnet.ground.tls import server_context
    from swarmnet.sim.swarm.live import make_self_signed
    cert, key = make_self_signed(tmp_path)
    if sys.platform != "win32":  # Windows has no mode bits: the key relies on the user profile's ACL
        assert oct(key.stat().st_mode & 0o777) == "0o600"
    static = str(ROOT / "src/swarmnet/ground/viewer/static")

    class Tls(HardenedHandler):
        tls = True

        def log_message(self, *a) -> None:
            pass

    srv = ThreadingHTTPServer(("127.0.0.1", 0), partial(Tls, directory=static))
    srv.socket = server_context(cert, key).wrap_socket(srv.socket, server_side=True)
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    try:
        ctx = ssl.create_default_context(cafile=str(cert))
        with urllib.request.urlopen(f"https://127.0.0.1:{srv.server_address[1]}/index.html", context=ctx,
                                    timeout=5) as r:
            assert r.status == 200
            assert r.headers["Content-Security-Policy"] == CSP
            assert r.headers["X-Frame-Options"] == "DENY"
            assert "max-age" in r.headers["Strict-Transport-Security"]
    finally:
        srv.shutdown()


# ------------------------------------------------------------------------------------ process isolation
@pytest.fixture
def sandbox_path(monkeypatch):
    monkeypatch.setenv("PYTHONPATH", str(Path(__file__).resolve().parent))
    sys.path.insert(0, str(Path(__file__).resolve().parent))
    yield
    sys.path.remove(str(Path(__file__).resolve().parent))


def _fixes(bus, clock, rt, n=3):
    for _ in range(n):
        clock.advance(1.0)
        bus.publish(SENSOR_GNSS, GnssFix(clock.now(), Vec3(1, 2, 3), 1.5, 3.0, 9, 42.0))
        rt.tick(clock.now())


def test_isolated_extension_behaves_like_an_in_process_one(sandbox_path) -> None:
    bus, clock = Bus(), SimClock()
    rt = ExtensionRuntime(bus, clock, 7)
    out: list = []
    bus.subscribe(EXT_DETECTIONS, out.append)
    h = rt.load("sandbox_exts:Echo", isolated=True)
    rt.activate_all()
    _fixes(bus, clock, rt)
    assert [d.position for d in out] == [Vec3(1, 2, 3)] * 3
    assert out[-1].node_id == 7 and out[-1].stamp == 3.0  # node id and node clock reach the child
    assert out[-1].attributes["ticks"] == 2  # timers fire in the child on the node clock
    rt.shutdown_all()
    assert h.state is State.SHUT_DOWN and h.ext._proc.returncode == 0


@pytest.mark.parametrize("name, why", [("HardExit", "died"), ("Hang", "no answer"), ("Hog", "MemoryError"),
                                       ("Sneaky", "undeclared")])
def test_isolated_failures_cost_only_that_extension(sandbox_path, name, why) -> None:
    bus, clock = Bus(), SimClock()
    rt = ExtensionRuntime(bus, clock, 1)
    out: list = []
    bus.subscribe(EXT_DETECTIONS, out.append)
    rt.load("sandbox_exts:Echo", isolated=True)
    bad = rt.load(f"sandbox_exts:{name}", isolated=True, call_timeout_s=1.0, memory_mb=300)
    rt.activate_all()
    t0 = time.monotonic()
    _fixes(bus, clock, rt)
    assert time.monotonic() - t0 < 10
    assert bad.state is State.FAILED and why in bad.error
    assert bad.ext._proc.poll() is not None  # the child is gone
    assert len(out) == 3  # the healthy neighbour kept working
    rt.shutdown_all()


def test_codec_carries_frames_with_a_larger_limit_only() -> None:
    from swarmnet.backbone.comms.codec import CodecError
    f = EoFrame(1.0, 0.0, 0.0, 300, 300, 0.001, bytes(range(256)) * 352)
    with pytest.raises(CodecError):
        codec.encode(SENSOR_EO_FRAMES, f)  # far over the mesh frame limit: frames stay on board
    topic, back = codec.decode(codec.encode(SENSOR_EO_FRAMES, f, max_bytes=1 << 20), max_bytes=1 << 20)
    assert back == f


# ------------------------------------------------------------------------------------ detection
def _frame_of(ring, rng, objects, t):
    return EoFrame(t, 0.0, ring.el_min, ring.width, ring.height, ring.ifov, ring.render(rng, objects, 0.0))


def test_full_frame_detector_finds_a_drone_at_800_m() -> None:
    pytest.importorskip("numpy")
    from swarmnet.sim.swarm.eo import SkyRing, drone_appearance
    ring, rng, state, hits = SkyRing(3), random.Random(4), {}, 0
    for k in range(12):
        tgt = Vec3(800 * math.cos(1 + 0.02 * k), 800 * math.sin(1 + 0.02 * k), 75)
        a = drone_appearance(tgt, Vec3(0, 0, 60), ring.ifov)
        cands = find_candidates(_frame_of(ring, rng, [a], float(k)), state)
        hits += any(abs((az - a.bearing + math.pi) % (2 * math.pi) - math.pi) < math.radians(0.2)
                    for az, _el, _chip in cands)
        assert len(cands) < 30  # noise candidates stay few
    assert hits >= 10  # first frame only initialises the background


def test_hovering_drone_fades_into_the_background_known_blind_spot() -> None:
    """Background subtraction absorbs anything that does not move: a hovering intruder is
    found at first, then lost. Documented limit; a second, static-object detector would fix it."""
    pytest.importorskip("numpy")
    from swarmnet.sim.swarm.eo import SkyRing, drone_appearance
    ring, rng, state = SkyRing(3), random.Random(5), {}
    a = drone_appearance(Vec3(300, 300, 75), Vec3(0, 0, 60), ring.ifov)
    seen = []
    for k in range(40):
        cands = find_candidates(_frame_of(ring, rng, [a] if k else [], float(k)), state)
        seen.append(any(abs(az - a.bearing) < math.radians(0.2) for az, _e, _c in cands))
    assert seen[1] and not any(seen[-10:])


def test_learned_classifier_beats_the_rule_on_fresh_data() -> None:
    from swarmnet.sim.swarm.uav_dataset import dataset
    sys.path.insert(0, str(ROOT / "tools"))
    try:
        from train_uav_classifier import rule
    finally:
        sys.path.remove(str(ROOT / "tools"))
    model = Model.load()
    res = {"model": [[], []], "rule": [[], []]}
    for mode, seed in (("pixels", 77), ("frames", 78)):
        for label, seq in dataset(60, seed, mode):
            hist = [(t, b, *chip_measure(px)) for t, b, px in seq]
            if len(hist) < 4:
                continue
            res["model"][label].append(model.probability(track_features(hist)) >= model.threshold)
            res["rule"][label].append(rule(hist))
    recall = statistics.fmean(res["model"][1])
    bird_pass = statistics.fmean(res["model"][0])
    assert recall >= 0.7 and bird_pass <= 0.08
    assert bird_pass < 0.5 * statistics.fmean(res["rule"][0])


def test_rendered_sky_has_the_specified_sensor_noise() -> None:
    """Guards the renderer itself: a classifier trained on noise-free chips looks great and is useless."""
    from swarmnet.sim.swarm.eo import SKY_NOISE, render_chip
    rng = random.Random(6)
    chips = [render_chip(rng, None) for _ in range(40)]
    resid = [v - statistics.fmean(row) for chip in chips for row in chip for v in row]
    assert statistics.pstdev(resid) == pytest.approx(SKY_NOISE, rel=0.15)
    assert len({chip[0][0] for chip in chips}) == 40
