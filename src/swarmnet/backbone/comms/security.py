"""Secure transport: signed, encrypted, replay-protected frames over any Transport.

Frame layout (all integers big-endian):

    version(1) | src(2) | counter(8) | timestamp(8, float) | nonce(12) | ciphertext | signature(64)

* **Authenticity**: every frame is signed with the sender's Ed25519 key
  (encrypt-then-sign over everything before the signature). Receivers verify
  against the public key provisioned for that node id. A frame cannot claim to
  come from a node whose private key the sender does not hold.
* **Confidentiality**: payloads are encrypted with ChaCha20-Poly1305 under the
  swarm group key; the header is authenticated as associated data.
* **Replay protection**: per-sender monotonically increasing counter with a
  64-frame sliding window (multi-hop paths can reorder), plus a timestamp window
  against the receiver's clock.
* **Consistency**: the decoded message's ``node_id`` must equal the verified
  sender - a legitimate drone cannot speak for another node.

Key provisioning is out of band (the legacy branch's deploy/identities code did
this over USB); here the simulator provisions a ``Keyring`` at start-up.

Limits (honest): one group key for the whole swarm - a captured drone can read
traffic until the key is rotated (signatures still stop it impersonating
others). No key rotation or revocation yet.

Uses the ``cryptography`` package: the one third-party dependency allowed in the
backbone (approved: docs/adr/0004-crypto-dependency.md).
"""

from __future__ import annotations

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

HEADER = struct.Struct("!BHQd12s")
VERSION = 1
SIG_LEN = 64
FRAME_TOPIC = "comms/frame"


def _require_crypto() -> None:
    if Ed25519PrivateKey is None:
        raise RuntimeError("secure comms need the 'cryptography' package: pip install -e '.[secure]'")


@dataclass
class Keyring:
    """Public keys of every node in the swarm plus the shared group key."""

    public: dict[int, Ed25519PublicKey] = field(default_factory=dict)
    group_key: bytes = b""

    @staticmethod
    def provision(node_ids: list[int],
                  seed: int | None = None) -> tuple[Keyring, dict[int, Ed25519PrivateKey]]:
        """Create identities for ``node_ids``. ``seed`` makes keys reproducible (simulation only)."""
        _require_crypto()
        if seed is None:
            privs = {n: Ed25519PrivateKey.generate() for n in node_ids}
            group = ChaCha20Poly1305.generate_key()
        else:
            import hashlib
            privs = {n: Ed25519PrivateKey.from_private_bytes(
                hashlib.sha256(f"swarmnet-sim-{seed}-{n}".encode()).digest()) for n in node_ids}
            group = hashlib.sha256(f"swarmnet-sim-group-{seed}".encode()).digest()
        return Keyring({n: k.public_key() for n, k in privs.items()}, group), privs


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
    bytes_sent: int = 0

    @property
    def rejected(self) -> int:
        return (self.rejected_signature + self.rejected_unknown_sender + self.rejected_replay
                + self.rejected_stale + self.rejected_malformed + self.rejected_impersonation)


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

    def __init__(self, inner: Transport, node_id: int, private_key: Ed25519PrivateKey, keyring: Keyring,
                 clock: Clock, max_skew_s: float = 30.0) -> None:
        _require_crypto()
        self.inner, self.node_id, self.key = inner, node_id, private_key
        self.keyring, self.clock = keyring, clock
        self.aead = ChaCha20Poly1305(keyring.group_key)
        self.max_skew_s = max_skew_s
        self._counter = 0
        self._windows: dict[int, _ReplayWindow] = {}
        self._receiver: Callable[[Envelope], None] | None = None
        self.stats = SecurityStats()

    # ------------------------------------------------------------------ Transport port
    def bind(self, node_id: int, receiver: Callable[[Envelope], None]) -> None:
        self._receiver = receiver
        self.inner.bind(node_id, self._on_frame)

    def reachable(self, src: int, dst: int) -> bool:
        return self.inner.reachable(src, dst)

    def send(self, env: Envelope) -> None:
        frame = self.seal(env)
        self.stats.sent += 1
        self.stats.bytes_sent += len(frame)
        self.inner.send(Envelope(self.node_id, env.topic, frame, env.sent))

    # ------------------------------------------------------------------ framing
    def seal(self, env: Envelope) -> bytes:
        self._counter += 1
        nonce = os.urandom(12)
        header = HEADER.pack(VERSION, self.node_id, self._counter, self.clock.now(), nonce)
        ct = self.aead.encrypt(nonce, codec.encode(env.topic, env.msg), header)
        body = header + ct
        return body + self.key.sign(body)

    def open(self, frame: bytes) -> Envelope | None:
        """Verify and decrypt a frame; returns None (and counts why) if it is rejected."""
        st = self.stats
        if not isinstance(frame, (bytes, bytearray)) or len(frame) < HEADER.size + SIG_LEN + 16:
            st.rejected_malformed += 1
            return None
        body, sig = bytes(frame[:-SIG_LEN]), bytes(frame[-SIG_LEN:])
        version, src, counter, stamp, nonce = HEADER.unpack(body[:HEADER.size])
        if version != VERSION:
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
        if abs(self.clock.now() - stamp) > self.max_skew_s:
            st.rejected_stale += 1
            return None
        if not self._windows.setdefault(src, _ReplayWindow()).accept(counter):
            st.rejected_replay += 1
            return None
        try:
            plain = self.aead.decrypt(nonce, body[HEADER.size:], body[:HEADER.size])
            topic, msg = codec.decode(plain)
        except (InvalidTag, codec.CodecError):
            st.rejected_malformed += 1
            return None
        if getattr(msg, "node_id", src) != src:
            st.rejected_impersonation += 1
            return None
        st.accepted += 1
        return Envelope(src, topic, msg, stamp)

    def _on_frame(self, env: Envelope) -> None:
        opened = self.open(env.msg)
        if opened is not None and self._receiver is not None:
            self._receiver(opened)
