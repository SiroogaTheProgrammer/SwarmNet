# SwarmNet

A drone swarm that can **navigate without trusting GPS** and **coordinate without trusting the radio link**, and that serves as a **platform for plug-in sensing missions**: RF fingerprinting, mapping GNSS interference, and detecting small drones. New missions can be added later without touching the core.

The project has two layers. The **backbone** keeps each drone alive and accurate. **Extensions** turn what the drones sense into intelligence. The backbone has to solve the self-protection version of each problem first. For example, a drone must notice when its *own* GPS is being spoofed before any extension can map spoofers for the whole area.

> Status: **P0 done; P1–P5 running in simulation** (multirotor flight dynamics, rendered camera imagery, simulated radio; no real flight stack or hardware yet). See [docs/ROADMAP.md](docs/ROADMAP.md).

## Quick start

```bash
python3 -m venv .venv && . .venv/bin/activate
pip install -e ".[dev]"                         # dev includes cryptography (secure comms) and numpy (EO frames)
pytest                                          # unit, architecture and scenario tests
python -m swarmnet.sim scenarios --compare -v   # run every scenario, with and without the integrity monitor
```

What `--compare` shows for one drone: a spoofer drags the GPS position east at 1 m/s. Fusing GPS naively ends **109 m** off. The integrity monitor rejects the spoofed GPS after ~8 s and stays within **~3 m** using visual odometry alone.

## Swarm simulation and viewer

```bash
python -m swarmnet.sim scenarios/swarm_contested.toml --record out/swarm_contested.json
python -m swarmnet.ground.viewer out/swarm_contested.json    # opens http://127.0.0.1:8765
```

`swarm_contested` flies six drones and a ground station over a 2 km area with a GNSS jammer, a spoofer, two intruder drones, shared birds, a lake where map-matching fails, a lossy multi-hop radio, and one drone failure. Drone 6 runs a "naive" legacy autopilot that trusts GPS. The drones are simulated multirotors (they tilt to accelerate, fight the wind, and drain the battery faster when they do), flown by an autopilot that only knows the navigation estimate. Typical results (all checked; seeds 1–6 pass):

| | |
|---|---|
| Protected drones' worst navigation error | ~1–2 m |
| Naive drone's worst error (dragged by the spoofer) | ~65 m |
| Jammer located by fusing all drones' C/N0 reports | within ~5–25 m (honest ±25 m) |
| Intruder drones triangulated from bearings | ~20 m median error, ~87–95 % of updates within 60 m |
| Failed drone's sectors re-assigned | ~2 s |

`swarm_frames` does small-drone detection the hard way: the detector searches full 360° sky-camera frames for candidates itself, and a learned classifier (a small neural network trained on simulated drones and birds, `tools/train_uav_classifier.py`) rejects birds.

### Live mode: command the swarm

```bash
python -m swarmnet.sim.swarm.live scenarios/swarm_contested.toml --speed 5 --demo-users
```

`--demo-users` prints throw-away `operator` and `viewer` passwords. The operator also gets an authenticator secret: operators log in with a password **and** a 6-digit code (add the secret to any authenticator app, or run `python -m swarmnet.ground.auth code SECRET`). For real accounts use `python -m swarmnet.ground.auth add alice --role operator` (it enrolls the authenticator) and `--users ops.users.json`. Log in, pick a drone in the fleet table, and send *return to base*, *resume* or *declare lost*, or approve the task requests extensions raise. Viewers can watch but every command is refused, and all attempts land in the audit log. Add `--self-signed` (or `--tls-cert/--tls-key`) for HTTPS. Plain HTTP is only served on localhost.

### Cyber scenario

`scenarios/swarm_cyber.toml` puts a hostile radio over the swarm. It forges an "everyone return to base" command and a sector table, and replays captured frames. With signed and encrypted comms (`secure_comms = true`) nothing is obeyed. The test suite runs the same attack with security off and checks that it works, so the protection is shown to matter. Then a lost drone's keys are extracted and used to rejoin the swarm. That works until the operator declares the drone lost, which revokes its keys and rotates the group key; after that it reads nothing and nobody accepts its frames. The ground's jammer mapper runs in its own process (`isolated = true`).

The viewer replays the run with a **Truth** view (what really happened) and a **Ground picture** view (only what reached the operator, with staleness). In the ground picture the naive drone looks perfectly healthy while it is being dragged away. Space plays and pauses, `g` switches views, the mouse wheel zooms, a double-click refits the map.

## Layout

```
src/swarmnet/
  contracts/      versioned messages, typed topics, the extension contract   <- the stable interface
  backbone/
    platform/     bus, clocks, extension runtime (contract enforcement, budgets, process isolation)
    navigation/   estimator, GNSS integrity monitor, map-matching cross-check
    swarm/        membership, quorum-guarded sector tasking, lawnmower guidance
    comms/        mesh bridge (need-to-know, store-and-forward), wire codec, secure frames + key rotation
    node.py       DroneNode: one drone's whole backbone, assembled
  extensions/
    hello/        reference extension: integrity events -> alerts and detections
    gnss_mapping/ E2: drone observer + ground mapper (locate jammers, spoof zones)
    small_uav/    E3: drone detector + ground bearing triangulator
  ground/         ground station (fleet, mission intent, picture), logins with 2FA, HTTPS helpers, viewer
  sim/            single-drone runner (P0) and swarm/ (flight model, terrain, EO world, radio, threats, recorder)
tools/            offline tools (training the small-UAV classifier)
scenarios/        reproducible TOML test scenarios with pass/fail checks
docs/             architecture, extension contract, roadmap, ADRs, legacy notes
tests/            includes test_architecture.py, which fails if a layer imports what it shouldn't
```

## Rules that keep it modular

- Dependencies point downward only: `extensions -> contracts <- backbone <- ground`. An extension never imports another extension or anything inside the backbone. CI enforces this.
- `contracts`, `backbone` and `ground` use the Python standard library only, so they run on a bare companion computer. One approved exception: secure comms use `cryptography` (`pip install -e ".[secure]"`, [ADR 0004](docs/adr/0004-crypto-dependency.md)). The simulator and the full-frame detector use `numpy` (`.[vision]`, [ADR 0005](docs/adr/0005-numpy-for-eo-frames.md)).
- Extensions talk to the backbone only through an `ExtensionContext`. The runtime refuses topics the extension's manifest doesn't declare, and isolates crashes so one failing extension can't take others down. With `isolated = true` an extension runs in its own process, so even a segfault, a hang or a memory leak stays contained.

Read [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md), then [docs/EXTENSION_CONTRACT.md](docs/EXTENSION_CONTRACT.md) to write an extension.

## Legal and ethical scope

All sensing is passive and receive-only. Jamming, spoofing and other attack behaviour exist **only in simulation**. Follow local aviation rules for any real flight.

## History

This repository previously held *swarmBalancer* (inference load-sharing, an arena simulator, a C++ edge engine, a TLS runtime). It is preserved on the `legacy/swarm-balancer` branch and the `legacy-swarm-balancer-v0` tag. [docs/LEGACY.md](docs/LEGACY.md) lists what gets reused and when.
