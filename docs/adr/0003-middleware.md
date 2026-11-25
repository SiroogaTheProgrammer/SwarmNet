# ADR 0003: Middleware: in-process bus now, ROS 2 adapter in P1

**Status:** accepted · 2026-11-25

## Context
The standard defence-robotics stack is PX4 + ROS 2 + Gazebo. Installing it is heavy, and the dev machine runs Ubuntu 26.04 / Python 3.14, where packaging for that stack has to be checked. P0 needs contracts and the integrity logic tested first.

## Decision
- The bus is a **port**: typed `publish`/`subscribe` on `Topic` objects from `contracts`.
- P0 implements it in-process, synchronously and deterministically (FIFO, simulated clock).
- P1 adds a ROS 2 adapter (PX4 through uXRCE-DDS) that maps the same topics to ROS 2 messages. Backbone and extension code do not change.
- Zenoh stays the fallback if ROS 2 packaging on the target OS is a problem, or for low-bandwidth mesh links.

## Consequences
Fast, deterministic tests now, and a single seam for the real middleware. The risk is drifting from ROS 2 semantics (QoS, latching). That gets mitigated when the adapter lands, by modelling QoS on `Topic`.
