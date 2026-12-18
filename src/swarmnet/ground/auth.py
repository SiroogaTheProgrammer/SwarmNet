"""Operator accounts for the ground station.

* passwords are stored as salted PBKDF2-HMAC-SHA256 (600 000 iterations), never in clear;
* roles: ``viewer`` (watch only), ``operator`` (commands, approvals), ``commander``
  (same as operator today; reserved for future high-impact actions);
* sessions are random tokens with an expiry; comparison is constant-time;
* failed logins are counted per user and locked out after repeated failures;
* **two-factor login** (TOTP, RFC 6238: the 6-digit codes of any authenticator
  app). Roles in ``require_2fa`` (operator and commander by default) cannot log
  in without an enrolled authenticator; a code is accepted once (no reuse within
  its window) and +/- one 30 s step of clock drift is tolerated.

Users live in a JSON file (keep it out of git: ``*.users.json`` is ignored).
Create one with::

    python -m swarmnet.ground.auth add alice --role operator --totp --file ops.users.json

Honest limits: TOTP secrets sit in the users file next to the password hashes
(protect the file; a hardware key / WebAuthn would be stronger), sessions are
in memory only, and there is no password policy beyond a length check.
"""

from __future__ import annotations

import argparse
import base64
import getpass
import hashlib
import hmac
import json
import secrets
import struct
import sys
import time
import urllib.parse
from dataclasses import dataclass
from pathlib import Path

ROLES = ("viewer", "operator", "commander")
ITERATIONS = 600_000
SESSION_S = 8 * 3600
MAX_FAILURES = 5
LOCKOUT_S = 300


def hash_password(password: str, salt: bytes | None = None, iterations: int = ITERATIONS) -> dict:
    salt = salt or secrets.token_bytes(16)
    digest = hashlib.pbkdf2_hmac("sha256", password.encode(), salt, iterations)
    return {"salt": salt.hex(), "hash": digest.hex(), "iterations": iterations}


def check_password(password: str, record: dict) -> bool:
    digest = hashlib.pbkdf2_hmac(
        "sha256", password.encode(), bytes.fromhex(record["salt"]), int(record["iterations"])
    )
    return hmac.compare_digest(digest.hex(), record["hash"])


TOTP_STEP_S = 30
TOTP_DIGITS = 6


def new_totp_secret() -> str:
    return base64.b32encode(secrets.token_bytes(20)).decode().rstrip("=")


def totp(secret: str, t: float, step_offset: int = 0) -> str:
    """RFC 6238 code (HMAC-SHA1, 30 s, 6 digits) for time ``t``."""
    key = base64.b32decode(secret + "=" * (-len(secret) % 8), casefold=True)
    counter = int(t // TOTP_STEP_S) + step_offset
    mac = hmac.new(key, struct.pack("!Q", counter), hashlib.sha1).digest()
    off = mac[-1] & 0x0F
    value = (struct.unpack("!I", mac[off : off + 4])[0] & 0x7FFFFFFF) % 10**TOTP_DIGITS
    return f"{value:0{TOTP_DIGITS}d}"


def totp_uri(secret: str, user: str, issuer: str = "SwarmNet") -> str:
    """otpauth:// URI for enrolling an authenticator app (paste or render as a QR code)."""
    label = urllib.parse.quote(f"{issuer}:{user}")
    return f"otpauth://totp/{label}?secret={secret}&issuer={urllib.parse.quote(issuer)}&digits=6&period=30"


@dataclass
class Session:
    token: str
    user: str
    role: str
    expires: float


class Authenticator:
    def __init__(
        self,
        users: dict[str, dict] | None = None,
        clock=time.time,
        require_2fa: tuple[str, ...] = ("operator", "commander"),
    ) -> None:
        self.users = users or {}
        self.sessions: dict[str, Session] = {}
        self.require_2fa = require_2fa
        self._failures: dict[str, tuple[int, float]] = {}
        self._last_step: dict[str, int] = {}  # last TOTP step used per user (no code reuse)
        self._clock = clock

    @classmethod
    def from_file(cls, path: str | Path, **kwargs) -> Authenticator:
        return cls(json.loads(Path(path).read_text(encoding="utf-8")), **kwargs)

    def add_user(
        self,
        user: str,
        password: str,
        role: str,
        iterations: int = ITERATIONS,
        totp_secret: str | None = None,
    ) -> None:
        if role not in ROLES:
            raise ValueError(f"role must be one of {ROLES}")
        if len(password) < 10:
            raise ValueError("password must be at least 10 characters")
        self.users[user] = {"role": role, **hash_password(password, iterations=iterations)}
        if totp_secret:
            self.users[user]["totp"] = totp_secret

    def enroll_totp(self, user: str) -> str:
        """Give ``user`` a new authenticator secret (returned once; show it as a QR code)."""
        secret = new_totp_secret()
        self.users[user]["totp"] = secret
        return secret

    def save(self, path: str | Path) -> None:
        p = Path(path)
        p.write_text(json.dumps(self.users, indent=2), encoding="utf-8")
        p.chmod(0o600)

    def login(self, user: str, password: str, code: str | None = None) -> Session | None:
        return self.attempt(user, password, code)[0]

    def attempt(self, user: str, password: str, code: str | None = None) -> tuple[Session | None, str]:
        """Log in. The reason is ``ok``, ``invalid`` (wrong user/password/code, or locked
        out: indistinguishable on purpose), ``code_required`` or ``enroll_required``. The
        last two are only revealed after a correct password."""
        now = self._clock()
        fails, since = self._failures.get(user, (0, 0.0))
        if fails >= MAX_FAILURES and now - since < LOCKOUT_S:
            return None, "invalid"
        record = self.users.get(user)
        # always run the hash so timing does not reveal whether the user exists
        ok = check_password(password, record) if record else (check_password(password, _DUMMY) and False)
        if not ok:
            self._failures[user] = (fails + 1, now)
            return None, "invalid"
        secret = record.get("totp")
        if secret is None and record["role"] in self.require_2fa:
            return None, "enroll_required"
        if secret is not None:
            if not code:
                return None, "code_required"
            step = self._check_code(user, secret, code.strip(), now)
            if step is None:
                self._failures[user] = (fails + 1, now)
                return None, "invalid"
            self._last_step[user] = step
        self._failures.pop(user, None)
        s = Session(secrets.token_urlsafe(32), user, record["role"], now + SESSION_S)
        self.sessions[s.token] = s
        return s, "ok"

    def _check_code(self, user: str, secret: str, code: str, now: float) -> int | None:
        base = int(now // TOTP_STEP_S)
        for off in (0, -1, 1):
            if hmac.compare_digest(totp(secret, now, off), code):
                step = base + off
                return step if step > self._last_step.get(user, -1) else None  # each code works once
        return None

    def session(self, token: str | None) -> Session | None:
        if not token:
            return None
        for known, s in list(self.sessions.items()):
            if hmac.compare_digest(known, token):
                if s.expires < self._clock():
                    del self.sessions[known]
                    return None
                return s
        return None

    def logout(self, token: str) -> None:
        self.sessions.pop(token, None)


_DUMMY = hash_password("not-a-real-password", salt=b"\0" * 16)


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(prog="swarmnet-auth", description="Manage ground-station operator accounts.")
    sub = ap.add_subparsers(dest="cmd", required=True)
    add = sub.add_parser("add", help="add or replace a user (password is prompted)")
    add.add_argument("user")
    add.add_argument("--role", choices=ROLES, default="viewer")
    add.add_argument("--totp", action="store_true", help="enroll an authenticator app (always for operators)")
    add.add_argument("--file", default="ops.users.json")
    code = sub.add_parser("code", help="print the current 6-digit code for a TOTP secret (demos, testing)")
    code.add_argument("secret")
    args = ap.parse_args(argv)
    if args.cmd == "code":
        print(totp(args.secret, time.time()))
        return 0
    path = Path(args.file)
    auth = Authenticator.from_file(path) if path.exists() else Authenticator()
    pw = getpass.getpass(f"password for {args.user}: ")
    if pw != getpass.getpass("again: "):
        print("passwords differ", file=sys.stderr)
        return 1
    try:
        auth.add_user(args.user, pw, args.role)
    except ValueError as exc:
        print(exc, file=sys.stderr)
        return 1
    if args.totp or args.role in auth.require_2fa:
        secret = auth.enroll_totp(args.user)
        print("add this to an authenticator app (shown once):")
        print(f"  secret: {secret}")
        print(f"  uri:    {totp_uri(secret, args.user)}")
    auth.save(path)
    print(f"saved {args.user} ({args.role}) to {path}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
