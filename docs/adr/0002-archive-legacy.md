# ADR 0002: Archive swarmBalancer, start a clean tree

**Status:** accepted · 2026-11-25

## Context
The repository held ~18k lines of swarmBalancer: inference load-sharing, an arena tactics simulator, a C++ int8 engine, a TLS runtime, deploy tooling, and Windows-on-ARM build scripts. It was good quality but had a different goal and no navigation or flight-stack integration.

## Decision
Archive it on branch `legacy/swarm-balancer` and tag `legacy-swarm-balancer-v0`. Start SwarmNet as a clean tree, and port specific pieces when the phase that needs them begins (see `docs/LEGACY.md`). Membership and leader election were ported in P0.

## Consequences
Clean boundaries from day one. Nothing is lost, because everything stays in git. Porting cost is paid only for pieces that are actually used.
