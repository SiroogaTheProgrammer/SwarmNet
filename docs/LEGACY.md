# Legacy code (swarmBalancer)

The previous project lives on branch `legacy/swarm-balancer` (tag `legacy-swarm-balancer-v0`). It was solid, but it targeted a different problem (sharing inference work across a swarm) and was built around Windows-on-ARM tooling. So it was archived rather than refactored in place.

Browse it with:

```bash
git switch legacy/swarm-balancer        # or: git show legacy/swarm-balancer:path/to/file
```

## What gets reused, and when

| Legacy piece | Path on legacy branch | Reuse in | How |
|---|---|---|---|
| Heartbeat membership + deterministic leader election | `python/swarm/sim/membership.py` | **P0, done** | Design ported to `backbone/swarm/membership.py` as pure logic |
| TLS 1.3 mutual auth, pinned peers, bounded records | `python/swarm/runtime/protocol.py`, `node.py` | **P2** comms | Port as the authenticated link under the mesh transport |
| Device identities, signed and encrypted update bundles | `python/swarm/deploy/identities.py`, `bundle.py`, `installer.py` | **P2/P7** | Node identity provisioning; signed software/config updates |
| C++ int8 inference engine with a hard RAM cap (`.swm`) | `cpp/`, `python/swarm/brain/` | **P5** E3 | On-board small-target detector for MCU/companion-class hardware |
| Lossy channel and QoS model | `python/swarm/sim/channel.py` | **P2** sim | Degraded-comms simulation for the mesh |
| Scenario battery and report idea | `python/swarm/bench/` | P0 (idea) | Replaced by TOML scenarios with checks |
| 3-D arena, evolved swarm tactics, studio UI | `python/swarm/arena/`, `studio/` | maybe P3 | Visual ideas for the C2 dashboard; tactics engine not carried over |
| Robot adapters / motor guard | `python/swarm/robotics/` | not planned | PX4 owns actuation in this project |
