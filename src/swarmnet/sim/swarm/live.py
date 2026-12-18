"""Live mode: run a swarm scenario in (scaled) real time and command it from the browser.

    python -m swarmnet.sim.swarm.live scenarios/swarm_contested.toml --speed 5 --demo-users
    python -m swarmnet.sim.swarm.live scenarios/swarm_contested.toml --users ops.users.json

Every API call except login needs a session token. Viewers can watch; operators
can command drones and approve or reject task requests. Operators and commanders
log in with a password **and** a 6-digit authenticator code (TOTP). Every attempt,
allowed or refused, lands in the ground station's audit log.

HTTPS: ``--tls-cert cert.pem --tls-key key.pem``, or ``--self-signed`` for a
throw-away localhost certificate. Plain HTTP is only served on loopback
(127.0.0.1, the default) unless you pass ``--insecure-http``.
"""

from __future__ import annotations

import argparse
import contextlib
import functools
import http.server
import json
import math
import os
import secrets
import sys
import threading
import time
import webbrowser
from pathlib import Path
from typing import Any

from swarmnet.contracts import Vec3
from swarmnet.ground.auth import Authenticator, totp_uri
from swarmnet.ground.station import COMMAND_ARGS
from swarmnet.ground.tls import HardenedHandler, check_bind, server_context
from swarmnet.ground.viewer.__main__ import STATIC

from .recorder import Recorder
from .runner import SwarmSim
from .scenario import load_swarm

MAX_BODY = 4096
MAX_RELEASE_BODY = 16 * 1024 * 1024  # POST /api/update carries a whole software image


class LiveRun:
    def __init__(self, scn, speed: float, release_public: bytes | None = None) -> None:
        self.scn, self.speed = scn, speed
        self.rec = Recorder(scn.record_dt)
        self.sim = SwarmSim(scn, self.rec, release_public=release_public)
        self.lock = threading.Lock()
        self.paused = False
        self.done = False
        self._terrain: dict[str, Any] | None = None
        self._thread = threading.Thread(target=self._loop, daemon=True)

    def start(self) -> None:
        self._thread.start()

    def _loop(self) -> None:
        sim_t, last = 0.0, time.monotonic()
        while sim_t < self.scn.duration:
            now = time.monotonic()
            if not self.paused:
                sim_t = min(self.scn.duration, sim_t + (now - last) * self.speed)
            last = now
            with self.lock:
                while self.sim.clock.now() + self.scn.dt <= sim_t + 1e-9:
                    self.sim.step()
            time.sleep(0.02)
        self.done = True

    def state(self, since: int) -> dict[str, Any]:
        with self.lock:
            g = self.sim.ground
            out: dict[str, Any] = {
                "live": True,
                "done": self.done,
                "paused": self.paused,
                "t": round(self.sim.clock.now(), 1),
                "frames": self.rec.frames[since:],
                "next": len(self.rec.frames),
                "events": sorted(self.rec.events, key=lambda e: e["t"]),
                "tasks": [
                    {
                        "id": t.task_id,
                        "status": t.status,
                        "requester": t.request.requester,
                        "capability": t.request.capability,
                        "reason": str(t.request.details.get("reason", "")),
                        "x": t.request.position.x if t.request.position else None,
                        "y": t.request.position.y if t.request.position else None,
                        "by": t.decided_by,
                        "drone": t.assigned_to,
                    }
                    for t in g.tasks
                ],
                "audit": [
                    {
                        "t": round(a.t, 1),
                        "operator": a.operator,
                        "role": a.role,
                        "action": a.action,
                        "target": a.target,
                        "allowed": a.allowed,
                        "detail": a.detail,
                    }
                    for a in g.audit[-30:]
                ],
                "campaigns": [
                    {
                        "id": c.campaign_id,
                        "version": c.version,
                        "stage": c.stage,
                        "detail": c.detail,
                        "operator": c.operator,
                        "states": {str(n): st.state for n, st in c.states.items()},
                    }
                    for c in g.fleet_manager.campaigns
                ],
                "fleet": [
                    {
                        "node": n,
                        "software": e.software,
                        "flight_h": round(e.flight_time_s / 3600, 2),
                        "battery": round(e.battery, 3),
                        "stale": round(e.staleness(self.sim.clock.now()), 1),
                        "maintenance_due": n in g.fleet_manager.maintenance_due,
                        "battery_low": n in g.fleet_manager.low_battery,
                        "lost": n in g.declared_lost,
                    }
                    for n, e in sorted(g.fleet.items())
                ],
            }
            if since == 0:
                out["meta"], out["static"] = self.rec.meta, self.rec.static
            return out

    def terrain(self) -> dict[str, Any]:
        """The simulator's own overhead terrain (the texture drone cameras match against), as a
        greyscale PNG with its placement: the map's "sim terrain" imagery layer."""
        if self._terrain is None:
            import base64

            from ..gz_world import png_bytes
            from .terrain import Terrain

            t = self.sim.terrain or Terrain(self.scn)
            self._terrain = {
                "png_b64": base64.b64encode(png_bytes(t.world)).decode(),
                "origin": [t.origin.x, t.origin.y],
                "res_m": t.res,
                "cols": t.cols,
                "rows": t.rows,
            }
        return self._terrain

    def command(
        self,
        command: str,
        target: int,
        position: Vec3 | None,
        user: str,
        role: str,
        args: dict[str, float] | None = None,
    ) -> bool:
        with self.lock:
            c = self.sim.ground.command(command, target, position, operator=user, role=role, args=args)
            if c:
                self.rec.event(
                    self.sim.clock.now(), "operator", target, f"{user}: {command} D{target}", "info"
                )
            return c is not None

    def release(self, image: bytes, version: str, signature: bytes, user: str, role: str) -> dict:
        with self.lock:
            fm = self.sim.ground.fleet_manager
            c = fm.start_campaign(image, version, signature, operator=user, role=role)
            if c is None:
                return {"ok": False, "error": "only a commander may push software"}
            self.rec.event(
                self.sim.clock.now(),
                "fleet",
                0,
                f"{user}: update campaign #{c.campaign_id} ({version}) started",
                "info",
            )
            return {"ok": True, "campaign": c.campaign_id, "targets": list(c.targets)}

    def decide(self, task_id: int, approve: bool, user: str, role: str) -> bool:
        with self.lock:
            g = self.sim.ground
            if approve:
                c = g.approve(task_id, operator=user, role=role)
                if c:
                    self.rec.event(
                        self.sim.clock.now(),
                        "operator",
                        c.target,
                        f"{user} approved task #{task_id}: D{c.target} investigates",
                        "info",
                    )
                return c is not None
            return g.reject(task_id, operator=user, role=role)


LOGIN_MESSAGES = {
    "invalid": "invalid credentials or code (or locked out)",
    "code_required": "enter the 6-digit code from your authenticator app",
    "enroll_required": "this role needs two-factor login: enroll an authenticator (swarmnet-auth add --totp)",
}


def make_self_signed(directory: Path) -> tuple[Path, Path]:
    """Throw-away ECDSA certificate for localhost / 127.0.0.1 (30 days). Needs ``cryptography``."""
    import datetime
    import ipaddress

    from cryptography import x509
    from cryptography.hazmat.primitives import hashes, serialization
    from cryptography.hazmat.primitives.asymmetric import ec
    from cryptography.x509.oid import NameOID

    directory.mkdir(parents=True, exist_ok=True)
    key = ec.generate_private_key(ec.SECP256R1())
    name = x509.Name([x509.NameAttribute(NameOID.COMMON_NAME, "SwarmNet localhost")])
    now = datetime.datetime.now(datetime.UTC)
    cert = (
        x509.CertificateBuilder()
        .subject_name(name)
        .issuer_name(name)
        .public_key(key.public_key())
        .serial_number(x509.random_serial_number())
        .not_valid_before(now - datetime.timedelta(minutes=5))
        .not_valid_after(now + datetime.timedelta(days=30))
        .add_extension(
            x509.SubjectAlternativeName(
                [x509.DNSName("localhost"), x509.IPAddress(ipaddress.ip_address("127.0.0.1"))]
            ),
            critical=False,
        )
        .sign(key, hashes.SHA256())
    )
    cert_path, key_path = directory / "live-cert.pem", directory / "live-key.pem"
    cert_path.write_bytes(cert.public_bytes(serialization.Encoding.PEM))
    key_path.touch(mode=0o600)
    key_path.write_bytes(
        key.private_bytes(
            serialization.Encoding.PEM, serialization.PrivateFormat.PKCS8, serialization.NoEncryption()
        )
    )
    return cert_path, key_path


class Handler(HardenedHandler):
    def __init__(self, *args, live: LiveRun, auth: Authenticator, tls: bool = False, **kwargs) -> None:
        self.live, self.auth, self.tls = live, auth, tls
        super().__init__(*args, directory=str(STATIC), **kwargs)

    def log_message(self, fmt: str, *args) -> None:
        pass

    def _json(self, code: int, obj: Any) -> None:
        data = json.dumps(obj, separators=(",", ":")).encode()
        self.send_response(code)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(data)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(data)

    def _session(self):
        h = self.headers.get("Authorization", "")
        return self.auth.session(h[7:] if h.startswith("Bearer ") else None)

    def _body(self) -> dict | None:
        n = int(self.headers.get("Content-Length", "0") or 0)
        limit = MAX_RELEASE_BODY if self.path == "/api/update" else MAX_BODY
        if n <= 0 or n > limit:
            return None
        try:
            obj = json.loads(self.rfile.read(n))
        except (json.JSONDecodeError, UnicodeDecodeError):
            return None
        return obj if isinstance(obj, dict) else None

    def do_GET(self) -> None:  # noqa: N802 - http.server API
        path, _, query = self.path.partition("?")
        if path == "/run.json":
            self._json(404, {"error": "live mode"})
            return
        if path == "/api/state":
            s = self._session()
            if s is None:
                self._json(401, {"error": "login required", "live": True})
                return
            since = 0
            for kv in query.split("&"):
                if kv.startswith("since="):
                    with contextlib.suppress(ValueError):
                        since = max(0, int(kv[6:]))
            st = self.live.state(since)
            st["user"], st["role"] = s.user, s.role
            self._json(200, st)
            return
        if path == "/api/terrain":
            if self._session() is None:
                self._json(401, {"error": "login required"})
                return
            self._json(200, self.live.terrain())
            return
        super().do_GET()

    def do_POST(self) -> None:  # noqa: N802 - http.server API
        body = self._body()
        if body is None:
            self._json(400, {"error": "bad request"})
            return
        if self.path == "/api/login":
            code = body.get("code")
            s, why = self.auth.attempt(
                str(body.get("user", "")), str(body.get("password", "")), str(code) if code else None
            )
            if s is None:
                self._json(401, {"error": LOGIN_MESSAGES.get(why, "login failed"), "reason": why})
            else:
                self._json(200, {"token": s.token, "user": s.user, "role": s.role})
            return
        s = self._session()
        if s is None:
            self._json(401, {"error": "login required"})
            return
        if self.path == "/api/logout":
            self.auth.logout(self.headers.get("Authorization", "")[7:])
            self._json(200, {"ok": True})
        elif self.path == "/api/command":
            pos = None
            if body.get("x") is not None and body.get("y") is not None:
                pos = Vec3(float(body["x"]), float(body["y"]), 0.0)
            cmd, target = str(body.get("command", "")), int(body.get("target", 0))
            args = {}
            raw = body.get("args") if isinstance(body.get("args"), dict) else {}
            for k in COMMAND_ARGS:  # only known parameters, only finite numbers
                v = raw.get(k)
                if isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v):
                    args[k] = float(v)
            ok = self.live.command(cmd, target, pos, s.user, s.role, args)
            self._json(200 if ok else 403, {"ok": ok, "role": s.role})
        elif self.path == "/api/task":
            ok = self.live.decide(int(body.get("task_id", 0)), bool(body.get("approve")), s.user, s.role)
            self._json(200 if ok else 403, {"ok": ok})
        elif self.path == "/api/update":
            import base64
            import binascii

            try:
                image = base64.b64decode(str(body.get("image_b64", "")), validate=True)
                sig = base64.b64decode(str(body.get("signature_b64", "")), validate=True)
            except (binascii.Error, ValueError):
                self._json(400, {"error": "image_b64 / signature_b64 must be base64"})
                return
            version = str(body.get("version", ""))
            if not image or not version:
                self._json(400, {"error": "version and image required"})
                return
            out = self.live.release(image, version, sig, s.user, s.role)
            self._json(200 if out["ok"] else 403, out)
        elif self.path == "/api/pause":
            if s.role == "viewer":
                self._json(403, {"ok": False})
                return
            self.live.paused = bool(body.get("paused"))
            self._json(200, {"ok": True, "paused": self.live.paused})
        else:
            self._json(404, {"error": "unknown endpoint"})


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(
        prog="swarmnet-live", description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    ap.add_argument("scenario", type=Path)
    ap.add_argument("--speed", type=float, default=5.0, help="simulated seconds per real second")
    ap.add_argument("--users", type=Path, help="users file from `python -m swarmnet.ground.auth add`")
    ap.add_argument(
        "--demo-users",
        action="store_true",
        help="throw-away 'operator' (with authenticator secret) and 'viewer' accounts, printed",
    )
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=8766)
    ap.add_argument("--tls-cert", type=Path)
    ap.add_argument("--tls-key", type=Path)
    ap.add_argument("--self-signed", action="store_true", help="generate a localhost certificate in out/tls/")
    ap.add_argument("--insecure-http", action="store_true", help="allow plain HTTP on a non-loopback address")
    ap.add_argument("--no-browser", action="store_true")
    ap.add_argument(
        "--release-pub", type=Path, help="release public key (tools/sign_release.py keygen) the drones trust"
    )
    ap.add_argument(
        "--demo-users-file",
        type=Path,
        help="with --demo-users: also write the throw-away credentials here (0600), for a GUI to read",
    )
    args = ap.parse_args(argv)
    if args.self_signed:
        args.tls_cert, args.tls_key = make_self_signed(Path("out/tls"))
    tls = args.tls_cert is not None and args.tls_key is not None
    problem = check_bind(args.host, tls, args.insecure_http)
    if problem:
        print(problem, file=sys.stderr)
        return 2
    if args.users:
        auth = Authenticator.from_file(args.users)
    elif args.demo_users:
        auth = Authenticator()
        demo: dict[str, dict] = {}
        for user, role in (("commander", "commander"), ("operator", "operator"), ("viewer", "viewer")):
            pw = secrets.token_urlsafe(9)
            auth.add_user(user, pw, role, iterations=100_000)
            line = f"demo account  {user:9s} password: {pw}   ({role})"
            demo[user] = {"password": pw, "role": role}
            if role in auth.require_2fa:
                secret = auth.enroll_totp(user)
                demo[user]["totp"] = secret
                pad = "\n" + " " * 14
                line += (
                    f"{pad}authenticator secret: {secret}{pad}{totp_uri(secret, user)}"
                    f"{pad}current code: python -m swarmnet.ground.auth code {secret}"
                )
            print(line, flush=True)
        if args.demo_users_file:
            fd = os.open(args.demo_users_file, os.O_WRONLY | os.O_CREAT | os.O_TRUNC, 0o600)
            with os.fdopen(fd, "w") as f:
                json.dump(demo, f)
    else:
        print("give --users FILE or --demo-users", file=sys.stderr)
        return 2
    release_public = args.release_pub.read_bytes() if args.release_pub else None
    live = LiveRun(load_swarm(args.scenario), args.speed, release_public)
    live.start()
    server = http.server.ThreadingHTTPServer(
        (args.host, args.port), functools.partial(Handler, live=live, auth=auth, tls=tls)
    )
    if tls:
        ctx = server_context(args.tls_cert, args.tls_key)
        server.socket = ctx.wrap_socket(server.socket, server_side=True)
    url = f"{'https' if tls else 'http'}://{args.host}:{args.port}/"
    print(f"SwarmNet live on {url}  ({args.speed}x real time, Ctrl+C to stop)", flush=True)
    if not args.no_browser:
        webbrowser.open(url)
    with contextlib.suppress(KeyboardInterrupt):
        server.serve_forever()
    return 0


if __name__ == "__main__":
    sys.exit(main())
