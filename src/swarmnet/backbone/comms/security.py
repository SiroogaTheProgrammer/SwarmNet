"""Secure transport: signed, encrypted, replay-protected frames over any Transport,
with group-key rotation and revocation.

Frame layout (all integers big-endian):

    version(1) | kind(1) | src(2) | key_epoch(4) | counter(8) | timestamp(8, float) | nonce(12)
    | body | signature(64)

* **Authenticity**: every frame is signed with the sender's Ed25519 key over
  everything before the signature. Receivers verify against the public key
  provisioned for that node id. A frame cannot claim to come from a node whose
  private key the sender does not hold.
* **Confidentiality**: data payloads are encrypted with ChaCha20-Poly1305 under
  the group key of ``key_epoch``; the header is authenticated as associated data.
* **Replay protection**: per-sender monotonically increasing counter with a
  64-frame sliding window (multi-hop paths can reorder), plus a timestamp window
  against the receiver's clock.
* **Consistency**: the decoded message's ``node_id`` must equal the verified
  sender - a legitimate drone cannot speak for another node.

**Key rotation and revocation.** The ground station (``authority``) owns the
group key. Every node is provisioned with its own key-encryption key (KEK),
which only it and the authority know. ``rotate()`` draws a fresh group key,
wraps it separately under each *non-revoked* member's KEK and broadcasts the
wrapped keys in a signed ``REKEY`` frame (re-sent a few times, then
periodically, for members that were out of range). Members install the new
epoch and switch to it; frames under the previous epoch are still accepted for
``grace_s`` so traffic in flight is not lost. ``revoke(node)`` adds the node to
the signed revocation list and rotates at once: from then on its frames are
refused (even though its signatures are valid) and it cannot read new traffic,
because no wrapped key was made for it.

Key provisioning is out of band (the legacy branch's deploy/identities code did
this over USB); here the simulator provisions a ``Keyring`` at start-up.

Limits (honest): between capture and revocation a captured drone can read
traffic and speak as itself - revocation is only as fast as the operator (or an
automatic rule) declares the drone lost. A revoked node that kept a copy of an
old group key can still read frames that were sent under that epoch. Members
that miss every rekey frame (long out of range) cannot talk to the swarm until a
periodic resend reaches them.

Uses the ``cryptography`` package: the one third-party dependency allowed in the
backbone (approved: docs/adr/0004-crypto-dependency.md).
"""

from __future__ import annotations

import json
import math
import os
import struct
from collections.abc import Callable
from dataclasses import dataclass, field

from ..platform import Clock
from . import codec
from .bridge import Envelope, Transport

try:
    from cryptography.exceptions import InvalidSignature, InvalidTag
    from cryptography.hazmat.primitives.asymmetric.ed25519 import Ed25519PrivateKey, Ed25519PublicKey
    from cryptography.hazmat.primitives.ciphers.aead import ChaCha20Poly1305
except ImportError:  # pragma: no cover - exercised only on installs without the extra
    Ed25519PrivateKey = None  # type: ignore[assignment,misc]

HEADER = struct.Struct("!BBHIQd12s")
VERSION = 2
KIND_DATA, KIND_REKEY = 0, 1
SIG_LEN = 64
FRAME_TOPIC = "comms/frame"
AUTHORITY = 0  # the ground station issues group keys and revocations


def _require_crypto() -> None:
    if Ed25519PrivateKey is None:
        raise RuntimeError("secure comms need the 'cryptography' package: pip install -e '.[secure]'")


@dataclass
class Keyring:
    """Public keys of every node, the initial group key, and the KEKs this holder may know.

    The authority holds every member's KEK; a drone holds only its own (``for_node``).
    """

    public: dict[int, Ed25519PublicKey] = field(default_factory=dict)
    group_key: bytes = b""
    kek: dict[int, bytes] = field(default_factory=dict)
    authority: int = AUTHORITY

    @staticmethod
    def provision(
        node_ids: list[int], seed: int | None = None
    ) -> tuple[Keyring, dict[int, Ed25519PrivateKey]]:
        """Create identities for ``node_ids``. ``seed`` makes keys reproducible (simulation only)."""
        _require_crypto()
        if seed is None:
            privs = {n: Ed25519PrivateKey.generate() for n in node_ids}
            group = ChaCha20Poly1305.generate_key()
            kek = {n: ChaCha20Poly1305.generate_key() for n in node_ids}
        else:
            import hashlib

            privs = {
                n: Ed25519PrivateKey.from_private_bytes(
                    hashlib.sha256(f"swarmnet-sim-{seed}-{n}".encode()).digest()
                )
                for n in node_ids
            }
            group = hashlib.sha256(f"swarmnet-sim-group-{seed}".encode()).digest()
            kek = {n: hashlib.sha256(f"swarmnet-sim-kek-{seed}-{n}".encode()).digest() for n in node_ids}
        return Keyring({n: k.public_key() for n, k in privs.items()}, group, kek), privs

    def for_node(self, node_id: int) -> Keyring:
        """What gets loaded onto ``node_id``: all public keys, its own KEK only (all, for the authority)."""
        kek = dict(self.kek) if node_id == self.authority else {node_id: self.kek[node_id]}
        return Keyring(dict(self.public), self.group_key, kek, self.authority)


@dataclass
class SecurityStats:
    sent: int = 0
    accepted: int = 0
    rejected_signature: int = 0
    rejected_unknown_sender: int = 0
    rejected_replay: int = 0
    rejected_stale: int = 0
    rejected_malformed: int = 0
    rejected_impersonation: int = 0
    rejected_revoked: int = 0
    rejected_unknown_epoch: int = 0  # a newer key this node has not received yet
    rejected_retired_epoch: int = 0  # an old key past its grace period
    rekeys_installed: int = 0
    bytes_sent: int = 0
    last_accepted: dict[int, float] = field(default_factory=dict)  # sender -> receiver time
    accepted_from: dict[int, int] = field(default_factory=dict)  # sender -> frames accepted

    @property
    def rejected(self) -> int:
        return sum(v for k, v in vars(self).items() if k.startswith("rejected_"))


class _ReplayWindow:
    def __init__(self, size: int = 64) -> None:
        self.size, self.top, self.mask = size, 0, 0

    def accept(self, counter: int) -> bool:
        if counter > self.top:
            shift = counter - self.top
            self.mask = ((self.mask << shift) | 1) & ((1 << self.size) - 1) if shift < self.size else 1
            self.top = counter
            return True
        offset = self.top - counter
        if offset >= self.size or self.mask & (1 << offset):
            return False
        self.mask |= 1 << offset
        return True


class SecureTransport:
    """Wraps a raw ``Transport`` (which carries opaque frames) for one node."""

    def __init__(
        self,
        inner: Transport,
        node_id: int,
        private_key: Ed25519PrivateKey,
        keyring: Keyring,
        clock: Clock,
        max_skew_s: float = 30.0,
        grace_s: float = 10.0,
        rekey_resends: tuple[float, ...] = (1.0, 2.0, 4.0),
        rekey_resend_every_s: float = 10.0,
        rotate_every_s: float | None = None,
    ) -> None:
        _require_crypto()
        self.inner, self.node_id, self.key = inner, node_id, private_key
        self.keyring, self.clock = keyring, clock
        self.max_skew_s, self.grace_s = max_skew_s, grace_s
        self.epoch = 0
        self._aead: dict[int, ChaCha20Poly1305] = {0: ChaCha20Poly1305(keyring.group_key)}
        self._retire_at: dict[int, float] = {}  # old epoch -> time after which it is refused
        self.revoked: set[int] = set()
        self.revoked_at: dict[int, float] = {}
        self.evicted = False  # this node was left out of a rekey (revoked)
        self._counter = 0
        self._windows: dict[int, _ReplayWindow] = {}
        self._receiver: Callable[[Envelope], None] | None = None
        self.stats = SecurityStats()
        # authority side
        self.is_authority = node_id == keyring.authority
        self.rekey_resends, self.rekey_resend_every_s = rekey_resends, rekey_resend_every_s
        self.rotate_every_s = rotate_every_s
        self._rekey_payload: bytes | None = None
        self._rekey_t = clock.now()
        self._rekey_sent: set[float] = set()
        self._last_resend = -1e9
        self.rotations: list[tuple[float, int, tuple[int, ...]]] = []  # (time, epoch, revoked)

    # ------------------------------------------------------------------ Transport port
    def bind(self, node_id: int, receiver: Callable[[Envelope], None]) -> None:
        self._receiver = receiver
        self.inner.bind(node_id, self._on_frame)

    def reachable(self, src: int, dst: int) -> bool:
        return self.inner.reachable(src, dst)

    def send(self, env: Envelope) -> None:
        frame = self.seal(env)
        self._emit(env.topic, frame, env.sent)

    def _emit(self, topic, frame: bytes, sent: float) -> None:
        self.stats.sent += 1
        self.stats.bytes_sent += len(frame)
        self.inner.send(Envelope(self.node_id, topic, frame, sent))

    # ------------------------------------------------------------------ authority: rotation, revocation
    def rotate(self, revoke: tuple[int, ...] = ()) -> int:
        """Authority only: new group key for every non-revoked member. Returns the new epoch."""
        if not self.is_authority:
            raise PermissionError("only the key authority rotates the group key")
        now = self.clock.now()
        for n in revoke:
            if n not in self.revoked:
                self.revoked.add(n)
                self.revoked_at[n] = now
        new_key = ChaCha20Poly1305.generate_key()
        epoch = self.epoch + 1
        wrapped = {}
        for n, kek in sorted(self.keyring.kek.items()):
            if n in self.revoked or n == self.node_id:
                continue
            nonce = os.urandom(12)
            ct = ChaCha20Poly1305(kek).encrypt(nonce, new_key, _wrap_aad(epoch, n))
            wrapped[str(n)] = (nonce + ct).hex()
        self._rekey_payload = json.dumps(
            {"epoch": epoch, "revoked": sorted(self.revoked), "keys": wrapped}, separators=(",", ":")
        ).encode()
        self._install(epoch, new_key, now)
        self._rekey_t, self._rekey_sent, self._last_resend = now, set(), now
        self.rotations.append((now, epoch, tuple(sorted(self.revoked))))
        self._send_rekey()
        return epoch

    def revoke(self, node_id: int) -> int:
        """Authority only: refuse ``node_id`` from now on and rotate it out of the group key."""
        return self.rotate(revoke=(node_id,))

    def tick(self, now: float) -> None:
        """Authority: scheduled rotation and rekey re-sends. Members: nothing to do."""
        if not self.is_authority:
            return
        if self.rotate_every_s and now - self._rekey_t >= self.rotate_every_s:
            self.rotate()
            return
        if self._rekey_payload is None:
            return
        age = now - self._rekey_t
        for d in self.rekey_resends:
            if age >= d and d not in self._rekey_sent:
                self._rekey_sent.add(d)
                self._send_rekey()
                self._last_resend = now
                return
        if now - self._last_resend >= self.rekey_resend_every_s:
            self._last_resend = now
            self._send_rekey()

    def _send_rekey(self) -> None:
        assert self._rekey_payload is not None
        frame = self._frame(KIND_REKEY, self.epoch, self._rekey_payload)
        self._emit(FRAME_TOPIC, frame, self.clock.now())

    def _install(self, epoch: int, key: bytes, now: float) -> None:
        self._aead[epoch] = ChaCha20Poly1305(key)
        if epoch > self.epoch:
            self._retire_at[self.epoch] = now + self.grace_s
            self.epoch = epoch
        self.stats.rekeys_installed += 1

    # ------------------------------------------------------------------ framing
    def _frame(self, kind: int, epoch: int, body: bytes) -> bytes:
        self._counter += 1
        nonce = os.urandom(12)
        header = HEADER.pack(VERSION, kind, self.node_id, epoch, self._counter, self.clock.now(), nonce)
        if kind == KIND_DATA:
            body = self._aead[epoch].encrypt(nonce, body, header)
        signed = header + body
        return signed + self.key.sign(signed)

    def seal(self, env: Envelope) -> bytes:
        return self._frame(KIND_DATA, self.epoch, codec.encode(env.topic, env.msg))

    def open(self, frame: bytes) -> Envelope | None:
        """Verify and decrypt a frame; returns None (and counts why) if it is rejected.
        Rekey frames are consumed here and also return None."""
        st = self.stats
        if not isinstance(frame, (bytes, bytearray)) or len(frame) < HEADER.size + SIG_LEN + 16:
            st.rejected_malformed += 1
            return None
        body, sig = bytes(frame[:-SIG_LEN]), bytes(frame[-SIG_LEN:])
        version, kind, src, epoch, counter, stamp, nonce = HEADER.unpack(body[: HEADER.size])
        if version != VERSION or kind not in (KIND_DATA, KIND_REKEY):
            st.rejected_malformed += 1
            return None
        pub = self.keyring.public.get(src)
        if pub is None:
            st.rejected_unknown_sender += 1
            return None
        try:
            pub.verify(sig, body)
        except InvalidSignature:
            st.rejected_signature += 1
            return None
        if src in self.revoked:
            st.rejected_revoked += 1
            return None
        now = self.clock.now()
        if abs(now - stamp) > self.max_skew_s:
            st.rejected_stale += 1
            return None
        if not self._windows.setdefault(src, _ReplayWindow()).accept(counter):
            st.rejected_replay += 1
            return None
        if kind == KIND_REKEY:
            if src != self.keyring.authority:
                st.rejected_impersonation += 1
            else:
                self._on_rekey(body[HEADER.size :], now)
            return None
        aead = self._aead.get(epoch)
        if aead is None:
            st.rejected_unknown_epoch += 1
            return None
        if epoch < self.epoch and now > self._retire_at.get(epoch, math.inf):
            st.rejected_retired_epoch += 1
            return None
        try:
            plain = aead.decrypt(nonce, body[HEADER.size :], body[: HEADER.size])
            topic, msg = codec.decode(plain)
        except (InvalidTag, codec.CodecError):
            st.rejected_malformed += 1
            return None
        if getattr(msg, "node_id", src) != src:
            st.rejected_impersonation += 1
            return None
        st.accepted += 1
        st.last_accepted[src] = now
        st.accepted_from[src] = st.accepted_from.get(src, 0) + 1
        return Envelope(src, topic, msg, stamp)

    def _on_rekey(self, payload: bytes, now: float) -> None:
        try:
            data = json.loads(payload.decode())
            epoch = int(data["epoch"])
            revoked = {int(n) for n in data["revoked"]}
            wrapped = data["keys"].get(str(self.node_id))
        except (ValueError, KeyError, TypeError, AttributeError):
            self.stats.rejected_malformed += 1
            return
        for n in revoked - self.revoked:
            self.revoked_at[n] = now
        self.revoked |= revoked
        if epoch <= self.epoch:
            return  # a re-send of a key this node already has
        kek = self.keyring.kek.get(self.node_id)
        if wrapped is None or kek is None:
            self.evicted = True  # left out: this node has been revoked
            return
        raw = bytes.fromhex(wrapped)
        try:
            key = ChaCha20Poly1305(kek).decrypt(raw[:12], raw[12:], _wrap_aad(epoch, self.node_id))
        except InvalidTag:
            self.stats.rejected_malformed += 1
            return
        self._install(epoch, key, now)

    def _on_frame(self, env: Envelope) -> None:
        opened = self.open(env.msg)
        if opened is not None and self._receiver is not None:
            self._receiver(opened)


def _wrap_aad(epoch: int, node_id: int) -> bytes:
    return b"swarmnet-rekey" + struct.pack("!IH", epoch, node_id)


# ---------------------------------------------------------------------------------- release signing
# Software releases are signed with a separate *release* key held offline by the
# project, never with a swarm key: a captured drone must not be able to push firmware.


def release_keypair(seed: int | None = None) -> tuple[bytes, bytes]:
    """(private, public) raw Ed25519 bytes. ``seed`` makes them reproducible (simulation only)."""
    _require_crypto()
    from cryptography.hazmat.primitives import serialization

    if seed is None:
        key = Ed25519PrivateKey.generate()
    else:
        import hashlib

        digest = hashlib.sha256(f"swarmnet-release-{seed}".encode()).digest()
        key = Ed25519PrivateKey.from_private_bytes(digest)
    raw = serialization.Encoding.Raw
    priv = key.private_bytes(raw, serialization.PrivateFormat.Raw, serialization.NoEncryption())
    return priv, key.public_key().public_bytes(raw, serialization.PublicFormat.Raw)


def sign_release(private_key: bytes, data: bytes) -> bytes:
    _require_crypto()
    return Ed25519PrivateKey.from_private_bytes(private_key).sign(data)


def verify_release(public_key: bytes, signature: bytes, data: bytes) -> bool:
    _require_crypto()
    try:
        Ed25519PublicKey.from_public_bytes(public_key).verify(signature, data)
        return True
    except (InvalidSignature, ValueError):
        return False
