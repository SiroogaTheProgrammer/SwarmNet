"""Operator accounts for the ground station.

* passwords are stored as salted PBKDF2-HMAC-SHA256 (600 000 iterations), never in clear;
* roles: ``viewer`` (watch only), ``operator`` (commands, approvals), ``commander``
  (same as operator today; reserved for future high-impact actions);
* sessions are random tokens with an expiry; comparison is constant-time;
* failed logins are counted per user and locked out after repeated failures.

Users live in a JSON file (keep it out of git: ``*.users.json`` is ignored).
Create one with::

    python -m swarmnet.ground.auth add alice --role operator --file ops.users.json

Honest limits: no TLS in front of the live server (bind it to localhost, or put a
reverse proxy with TLS in front), no MFA, no password policy beyond a length check.
"""

from __future__ import annotations

import argparse
import getpass
import hashlib
import hmac
import json
import secrets
import sys
import time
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
    digest = hashlib.pbkdf2_hmac("sha256", password.encode(), bytes.fromhex(record["salt"]),
                                 int(record["iterations"]))
    return hmac.compare_digest(digest.hex(), record["hash"])


@dataclass
class Session:
    token: str
    user: str
    role: str
    expires: float


class Authenticator:
    def __init__(self, users: dict[str, dict] | None = None, clock=time.time) -> None:
        self.users = users or {}
        self.sessions: dict[str, Session] = {}
        self._failures: dict[str, tuple[int, float]] = {}
        self._clock = clock

    @classmethod
    def from_file(cls, path: str | Path) -> Authenticator:
        return cls(json.loads(Path(path).read_text()))

    def add_user(self, user: str, password: str, role: str, iterations: int = ITERATIONS) -> None:
        if role not in ROLES:
            raise ValueError(f"role must be one of {ROLES}")
        if len(password) < 10:
            raise ValueError("password must be at least 10 characters")
        self.users[user] = {"role": role, **hash_password(password, iterations=iterations)}

    def save(self, path: str | Path) -> None:
        p = Path(path)
        p.write_text(json.dumps(self.users, indent=2))
        p.chmod(0o600)

    def login(self, user: str, password: str) -> Session | None:
        now = self._clock()
        fails, since = self._failures.get(user, (0, 0.0))
        if fails >= MAX_FAILURES and now - since < LOCKOUT_S:
            return None
        record = self.users.get(user)
        # always run the hash so timing does not reveal whether the user exists
        ok = check_password(password, record) if record else (check_password(password, _DUMMY) and False)
        if not ok:
            self._failures[user] = (fails + 1, now)
            return None
        self._failures.pop(user, None)
        s = Session(secrets.token_urlsafe(32), user, record["role"], now + SESSION_S)
        self.sessions[s.token] = s
        return s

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
    add.add_argument("--file", default="ops.users.json")
    args = ap.parse_args(argv)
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
    auth.save(path)
    print(f"saved {args.user} ({args.role}) to {path}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
