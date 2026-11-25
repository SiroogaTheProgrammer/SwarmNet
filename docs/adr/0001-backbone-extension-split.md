# ADR 0001: Backbone / extension split

**Status:** accepted · 2026-11-25

## Context
The project combines GNSS-free navigation, swarm coordination, and several sensing missions (RF fingerprinting, GNSS interference mapping, small-drone detection), with more to come. Without hard boundaries, missions start reaching into navigation internals and each other, and the codebase becomes impossible to change.

## Decision
- Two tiers. The **backbone** (navigation, swarm, comms, platform, sim harness) and **extensions** (missions).
- Extensions depend only on `swarmnet.contracts`. They never import each other or backbone internals. They cooperate through topics and `TaskRequest`s.
- The backbone solves the *self-protection* version of each problem (detect when its own GNSS is spoofed). Extensions build *intelligence* on the same signals (map spoofers area-wide).
- CI enforces the rule with an AST-based test (`tests/test_architecture.py`).

## Consequences
- An extension can be added, removed or replaced without touching the backbone.
- Some duplication between extensions is accepted. Shared logic moves *down* into contracts or backbone services only when two or more extensions need it.
