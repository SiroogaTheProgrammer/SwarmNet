# ADR 0005: numpy for full EO frames (simulator and the small-UAV extension)

**Status:** accepted · 2026-12-06

## Context
Small-drone detection used to receive 15×15 image chips cut around each object by the simulator, so it never had to *find* anything. A real sky camera ring gives full frames: 12566 × 209 pixels per frame at 0.5 mrad. Rendering and scanning that in pure Python takes seconds per frame; with numpy it takes a few milliseconds.

## Decision
- `numpy` is an optional extra (`pip install -e ".[vision]"`, also in `dev`), used **only** by the simulator (`sim/swarm/eo.py`, `sim/swarm/rf.py`), `extensions/small_uav` (`find_candidates`) and `extensions/rf_fingerprint` (burst fingerprinting, same lazy import and DEGRADED fallback).
- `contracts`, `backbone` and `ground` stay standard-library only; the architecture test is unchanged (it never allowed third-party imports there, and this ADR does not add any).
- Frames cross the contract as 8-bit `bytes` (`EoFrame`), not numpy arrays, so the contract stays stdlib and any detector can read them.
- The extension imports numpy lazily. Without it, frames are ignored and the extension reports DEGRADED; chip input keeps working. The training tool (`tools/`) also uses numpy.

## Alternatives
- Pure-Python frame scanning: correct but about 1000× too slow for the scenario battery.
- Keep chips only: leaves the detection stage (finding candidates, false alarms from noise) untested.

## Consequences
Real detection stage in simulation (`scenarios/swarm_frames.toml`). One more dependency on drones that run the full-frame detector; numpy has wheels for ARM companion computers.
