"""Backend side of the C++ ground-control app (gcs/): the release endpoint, release packaging,
self-update publishing, and the signed fixtures the C++ tests verify."""

from __future__ import annotations

import base64
import dataclasses
import hashlib
import json
import sys
import threading
import time
import urllib.error
import urllib.request
from functools import partial
from http.server import ThreadingHTTPServer
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
FIXTURES = ROOT / "gcs" / "tests" / "fixtures.json"
crypto = pytest.importorskip("cryptography")


def make_fixtures() -> dict:
    """Deterministic (Ed25519 signatures are): regenerating must reproduce the committed file."""
    from swarmnet.backbone.comms.security import release_keypair, sign_release
    priv, pub = release_keypair(424242)
    other, _ = release_keypair(1)
    binary = "pretend this is swarmnet-gcs 0.2.0"
    sha = hashlib.sha256(binary.encode()).hexdigest()

    def manifest(key: bytes, version: str) -> dict:
        sig = sign_release(key, f"swarmnet-gcs|{version}|{sha}".encode())
        return {"version": version, "file": f"swarmnet-gcs-{version}", "sha256": sha,
                "signature": base64.b64encode(sig).decode()}

    return {"public_hex": pub.hex(), "binary": binary, "good": manifest(priv, "0.2.0"),
            "wrong_key": manifest(other, "0.2.0")}


def test_cpp_fixtures_are_current() -> None:
    fx = make_fixtures()
    if not FIXTURES.exists():
        FIXTURES.write_text(json.dumps(fx, indent=2) + "\n", encoding="utf-8")
    hint = "regenerate: rm gcs/tests/fixtures.json && pytest tests/test_gcs.py"
    assert json.loads(FIXTURES.read_text(encoding="utf-8")) == fx, hint


def test_publish_writes_a_manifest_the_app_can_verify(tmp_path) -> None:
    sys.path.insert(0, str(ROOT / "tools"))
    try:
        import gcs_publish
    finally:
        sys.path.remove(str(ROOT / "tools"))
    from swarmnet.backbone.comms.security import release_keypair, verify_release
    priv, pub = release_keypair(7)
    (tmp_path / "release.key").write_bytes(priv)
    binary = tmp_path / "swarmnet-gcs"
    binary.write_bytes(b"\x7fELF fake build")
    m = gcs_publish.publish(binary, "0.3.0", tmp_path / "dist", tmp_path / "release.key")
    assert (tmp_path / "dist" / m["file"]).read_bytes() == binary.read_bytes()
    msg = f"swarmnet-gcs|0.3.0|{hashlib.sha256(binary.read_bytes()).hexdigest()}".encode()
    assert verify_release(pub, base64.b64decode(m["signature"]), msg)


def test_release_image_is_reproducible(tmp_path) -> None:
    sys.path.insert(0, str(ROOT / "tools"))
    try:
        import build_release
    finally:
        sys.path.remove(str(ROOT / "tools"))
    a, b = tmp_path / "a.tar.gz", tmp_path / "b.tar.gz"
    build_release.build(a, "1.4.0")
    build_release.build(b, "1.4.0")
    assert a.read_bytes() == b.read_bytes()  # same code, same bytes: the signature means something


def test_live_api_accepts_signed_releases_only_from_commanders() -> None:
    from swarmnet.backbone.comms.security import release_keypair, sign_release
    from swarmnet.contracts import release_manifest
    from swarmnet.ground.auth import Authenticator, totp
    from swarmnet.sim.swarm import load_swarm
    from swarmnet.sim.swarm.live import Handler, LiveRun
    priv, pub = release_keypair(99)
    scn = dataclasses.replace(load_swarm(ROOT / "scenarios" / "swarm_cyber.toml"), duration=120, attackers=())
    live = LiveRun(scn, speed=40, release_public=pub)
    auth = Authenticator()
    for user, role in (("boss", "commander"), ("ops", "operator")):
        auth.add_user(user, f"{user}-password-1", role, iterations=1000)
    secrets = {u: auth.enroll_totp(u) for u in ("boss", "ops")}
    srv = ThreadingHTTPServer(("127.0.0.1", 0), partial(Handler, live=live, auth=auth))
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    base = f"http://127.0.0.1:{srv.server_address[1]}"
    live.start()

    def call(path, body=None, token=None):
        req = urllib.request.Request(base + path, data=None if body is None else json.dumps(body).encode(),
                                     headers={"Content-Type": "application/json",
                                              **({"Authorization": f"Bearer {token}"} if token else {})})
        try:
            with urllib.request.urlopen(req, timeout=10) as r:
                return r.status, json.loads(r.read())
        except urllib.error.HTTPError as e:
            return e.code, json.loads(e.read())

    try:
        tokens = {u: call("/api/login", {"user": u, "password": f"{u}-password-1",
                                         "code": totp(secrets[u], time.time())})[1]["token"] for u in secrets}
        time.sleep(1.0)  # let the drones join the fleet
        image = b"release image 1.1.0" * 100
        sig = sign_release(priv, release_manifest(1, "1.1.0", len(image), hashlib.sha256(image).hexdigest()))
        body = {"version": "1.1.0", "image_b64": base64.b64encode(image).decode(),
                "signature_b64": base64.b64encode(sig).decode()}
        assert call("/api/update", body, tokens["ops"])[0] == 403  # operators may not push software
        code, r = call("/api/update", body, tokens["boss"])
        assert code == 200 and r["campaign"] == 1 and r["targets"]
        deadline = time.time() + 20
        while time.time() < deadline:
            st = call("/api/state?since=0", token=tokens["boss"])[1]
            camp = st["campaigns"][0]
            if any(s in ("staged", "activating", "healthy") for s in camp["states"].values()):
                break
            time.sleep(0.5)
        assert any(s in ("staged", "activating", "healthy") for s in camp["states"].values()), camp
        assert {f["node"] for f in st["fleet"]} >= {1, 2, 3}
        refused = [a for a in st["audit"] if not a["allowed"]]
        assert any("update_campaign" in a["action"] and a["operator"] == "ops" for a in refused)
    finally:
        srv.shutdown()
