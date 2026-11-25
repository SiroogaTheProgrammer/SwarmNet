# SwarmNet

A drone swarm that can **navigate without trusting GPS** and **coordinate without trusting the radio link**, and that serves as a **platform for plug-in sensing missions**: RF fingerprinting, mapping GNSS interference, and detecting small drones. New missions can be added later without touching the core.

The project has two layers. The **backbone** keeps each drone alive and accurate. **Extensions** turn what the drones sense into intelligence. The backbone has to solve the self-protection version of each problem first. For example, a drone must notice when its *own* GPS is being spoofed before any extension can map spoofers for the whole area.

> Status: **P0**, a simulation-only skeleton. See [docs/ROADMAP.md](docs/ROADMAP.md).

## Quick start

```bash
python3 -m venv .venv && . .venv/bin/activate
pip install -e ".[dev]"
pytest                                          # unit, architecture and scenario tests
python -m swarmnet.sim scenarios --compare -v   # run every scenario, with and without the integrity monitor
```

What `--compare` shows today: a spoofer drags the GPS position east at 1 m/s. Fusing GPS naively ends **109 m** off. The integrity monitor rejects the spoofed GPS within ~4 s and stays within **~3 m** using visual odometry alone.

## Layout

```
src/swarmnet/
  contracts/      versioned messages, typed topics, the extension contract   <- the stable interface
  backbone/
    platform/     bus, clocks, extension runtime (isolation, contract enforcement)
    navigation/   estimator + GNSS integrity monitor (spoof / jam detection)
    swarm/        membership and leader election
    comms/        secure mesh (P2)
  extensions/
    hello/        reference extension: integrity events -> alerts and detections
  sim/            kinematic world, sensors, fault/attack injection, scenario runner
scenarios/        reproducible TOML test scenarios with pass/fail checks
docs/             architecture, extension contract, roadmap, ADRs, legacy notes
tests/            includes test_architecture.py, which fails if a layer imports what it shouldn't
```

## Rules that keep it modular

- Dependencies point downward only: `extensions -> contracts <- backbone`. An extension never imports another extension or anything inside the backbone. CI enforces this.
- `contracts` and `backbone` use the Python standard library only, so they run on a bare companion computer.
- Extensions talk to the backbone only through an `ExtensionContext`. The runtime refuses topics the extension's manifest doesn't declare, and isolates crashes so one failing extension can't take others down.

Read [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md), then [docs/EXTENSION_CONTRACT.md](docs/EXTENSION_CONTRACT.md) to write an extension.

## Legal and ethical scope

All sensing is passive and receive-only. Jamming, spoofing and other attack behaviour exist **only in simulation**. Follow local aviation rules for any real flight.

## History

This repository previously held *swarmBalancer* (inference load-sharing, an arena simulator, a C++ edge engine, a TLS runtime). It is preserved on the `legacy/swarm-balancer` branch and the `legacy-swarm-balancer-v0` tag. [docs/LEGACY.md](docs/LEGACY.md) lists what gets reused and when.
