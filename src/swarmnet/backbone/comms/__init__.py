"""Communications (B3): bridges a node's local bus onto the swarm mesh.

  * ``bridge``: bus <-> mesh (no relay loops, need-to-know, store-and-forward);
  * ``codec``: contract messages <-> versioned bytes (no pickle, size-limited);
  * ``security``: Ed25519-signed, ChaCha20-Poly1305-encrypted, replay-protected
    frames over any transport.

Still to come: key rotation/revocation, priority classes, a real radio driver.

Reuse from the legacy branch (legacy/swarm-balancer):
  * python/swarm/runtime/protocol.py - TLS 1.3 mutual auth with pinned peers and
    bounded, length-checked binary records;
  * python/swarm/deploy/identities.py, bundle.py - per-device identities and
    signed, encrypted update bundles.
"""

from .bridge import CommsBridge, Envelope, Transport

__all__ = ["CommsBridge", "Envelope", "Transport"]
# ``security`` is imported explicitly (it needs the optional 'cryptography' package).
