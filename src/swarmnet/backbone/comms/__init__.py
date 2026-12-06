"""Communications (B3): bridges a node's local bus onto the swarm mesh.

P2-sim state: the bridge and the ``Transport`` port exist; the simulator provides
a lossy multi-hop radio. Still to come for real links: serialisation, mutual
authentication and encryption, replay protection, priority classes.

Reuse from the legacy branch (legacy/swarm-balancer):
  * python/swarm/runtime/protocol.py - TLS 1.3 mutual auth with pinned peers and
    bounded, length-checked binary records;
  * python/swarm/deploy/identities.py, bundle.py - per-device identities and
    signed, encrypted update bundles.
"""

from .bridge import CommsBridge, Envelope, Transport

__all__ = ["CommsBridge", "Envelope", "Transport"]
