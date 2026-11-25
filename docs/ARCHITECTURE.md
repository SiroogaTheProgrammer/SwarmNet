# Architecture

## Tiers and the dependency rule

```mermaid
flowchart TB
  subgraph EXT[Extensions: missions]
    E1[rf_fingerprint]:::planned
    E2[gnss_mapping]:::planned
    E3[small_drone_detect]:::planned
    H[hello]
  end
  C[[contracts<br/>messages · topics · extension contract]]
  subgraph BB[Backbone]
    P[platform<br/>bus · clock · runtime]
    N[navigation<br/>estimator · integrity]
    S[swarm<br/>membership · tasks]
    CM[comms<br/>secure mesh]:::planned
  end
  SIM[sim<br/>world · sensors · faults · scenarios]
  EXT --> C
  BB --> C
  SIM --> BB
  SIM --> C
  classDef planned stroke-dasharray: 4 4
```

| Layer | May import | Notes |
|---|---|---|
| `contracts` | itself, stdlib | Changes here are versioned (`CONTRACT_VERSION`). |
| `backbone` | `contracts`, itself, stdlib | Never imports an extension. |
| `extensions.<x>` | `contracts`, itself | Never another extension, never backbone internals. |
| `sim` | `contracts`, `backbone` | Loads extensions *by name* through the runtime, just like a real drone. |

`tests/test_architecture.py` enforces this table.

## Data flow (P0, one drone)

```mermaid
sequenceDiagram
  participant W as sim world
  participant B as bus
  participant N as navigation
  participant X as hello (extension)
  W->>B: sensors/vio (10 Hz), sensors/gnss (5 Hz)
  B->>N: VioDelta / GnssFix
  N->>N: integrity monitor: gnss - vio offset tests
  N->>B: nav/pose (integrity NOMINAL / DEGRADED / LOST)
  N-->>B: nav/integrity (spoofing_suspected, ...)
  B->>X: NavIntegrityEvent
  X->>B: ext/alerts, ext/detections (gnss.interference)
```

The target end-to-end scenario for later phases: drone A detects spoofing, switches to visual navigation, and publishes an integrity event. E2 fuses events from several drones and geolocates the spoofer. E2 then publishes a `TaskRequest("rf.geolocate")`, and swarm task allocation sends drone B to improve the geometry.

## Key design decisions

- **Ports and adapters.** The bus, the clock and the sensor sources are interfaces. P0 runs everything in one process with a simulated clock. P1 adds a ROS 2 / PX4 adapter behind the same topics. See [ADR 0003](adr/0003-middleware.md).
- **Self-protection lives in the backbone; intelligence lives in extensions.** See [ADR 0001](adr/0001-backbone-extension-split.md).
- **Determinism.** Backbone code reads time only from an injected `Clock`. Simulation randomness comes from the scenario seed. The same scenario always gives the same result.
- **Fail closed.** If the integrity monitor can't verify GNSS, it keeps rejecting it. The estimator then reports `DEGRADED`/`LOST` instead of pretending.

## Navigation integrity (B1), current state

`backbone/navigation/integrity.py` compares GNSS against pure visual-inertial odometry (VIO), which radio can't spoof:

- a **jump test** catches step spoofs and glitches;
- a **windowed drift test** catches drag-off spoofs faster than the VIO drift bound;
- **re-admission** requires agreement with the *pre-attack* offset, which defeats drag-then-hold;
- **jam-then-spoof**: after any outage, GNSS must pass re-admission before it is used again;
- **fail-closed**: once the VIO drift allowance exceeds `max_readmit_sigma_m`, GNSS stays rejected.

Known gaps, which are the research targets for P1 and P2:
- A spoof slower than the VIO drift bound goes undetected. P1 visual map-matching addresses this.
- GNSS can't be re-verified after a long outage. Map-matching and peer cross-checks address this.
