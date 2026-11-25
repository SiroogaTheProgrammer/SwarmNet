"""Communications & security (B3). Lands in P2.

Planned: a transport-agnostic mesh port (simulated link, Wi-Fi mesh, LoRa) that
bridges node buses, with mutually authenticated encrypted links, per-node
identities, replay protection and message priority classes.

Reuse from the legacy branch (legacy/swarm-balancer):
  * python/swarm/runtime/protocol.py - TLS 1.3 mutual auth with pinned peers and
    bounded, length-checked binary records;
  * python/swarm/deploy/identities.py, bundle.py - per-device identities and
    signed, encrypted update bundles.
"""
