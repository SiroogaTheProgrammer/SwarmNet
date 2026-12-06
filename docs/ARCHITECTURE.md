# Architecture

## Tiers and the dependency rule

```mermaid
flowchart TB
  subgraph EXT[Extensions: missions]
    E2[gnss_mapping<br/>observer · mapper]
    E3[small_uav<br/>detector · triangulator]
    E1[rf_fingerprint]:::planned
    H[hello]
  end
  C[[contracts v0.2<br/>messages · topics · extension contract]]
  subgraph BB[Backbone: on every drone]
    P[platform<br/>bus · clock · runtime]
    N[navigation<br/>estimator · integrity · map-match]
    S[swarm<br/>membership · tasking · guidance]
    CM[comms<br/>bridge · store-and-forward]
    NODE[node.py<br/>DroneNode]
  end
  G[ground<br/>station · viewer]
  SIM[sim<br/>world · radio · threats · scenarios · recorder]
  EXT --> C
  BB --> C
  G --> BB
  G --> C
  SIM --> G
  SIM --> BB
  SIM --> C
  classDef planned stroke-dasharray: 4 4
```

| Layer | May import | Notes |
|---|---|---|
| `contracts` | itself, stdlib | Changes here are versioned (`CONTRACT_VERSION`). |
| `backbone` | `contracts`, itself, stdlib | Never imports an extension. |
| `extensions.<x>` | `contracts`, itself | Never another extension, never backbone internals. |
| `ground` | `contracts`, `backbone`, itself, stdlib | A mesh node like a drone; loads ground-side extensions by name. |
| `sim` | `contracts`, `backbone`, `ground` | Loads extensions *by name* through the runtime, just like a real drone. |

`tests/test_architecture.py` enforces this table.

## One node

Every drone runs the same `DroneNode`: its own bus, navigation, membership, tasking, guidance, comms bridge and extension runtime. Sensors come in on the bus (from drivers or the simulator), and setpoints go out to the autopilot. The ground station is a node too (id 0), with a bridge, a runtime for ground-side extensions, and the fleet registry.

```mermaid
sequenceDiagram
  participant W as world (sim) / drivers
  participant N as navigation
  participant S as tasking + guidance
  participant X as drone extensions
  participant B as comms bridge
  participant G as ground station
  W->>N: VIO 10 Hz, GNSS 5 Hz, map-match 1 Hz
  N->>N: integrity: gnss-vio tests, gnss-mapmatch cross-check
  N->>S: nav/pose (NOMINAL / DEGRADED / LOST)
  S->>W: nav/setpoint (lawnmower over assigned sectors)
  N->>X: pose, integrity events
  W->>X: GNSS fixes, EO contacts
  X->>B: detections (C/N0 samples, spoof onsets, bearings)
  B->>G: over the mesh (held in an outbox while the ground is unreachable)
  G->>G: ground extensions fuse: jammer fit, spoof zone, triangulated tracks
  G->>B: ground/mission (intent, re-sent every 5 s)
```

## How the swarm coordinates

- **Intent, not waypoints.** The ground sends a `Mission`: sectors, altitude, lane spacing. The swarm decides who flies what and keeps flying if the ground link drops.
- **Leader without voting.** Every drone runs the same rule on its own heartbeat view (highest priority, then lowest id), so the views converge.
- **Quorum.** Only a leader whose partition holds a strict majority of all drones ever seen may change the sector table. A cut-off minority keeps flying its last assignment. This prevents split brain.
- **Epochs.** Each table version has an epoch. When a partition heals, everyone adopts the newest table, even an old leader that takes over again.
- **Failover.** Sectors of a suspected drone go to the least-loaded nearest drone (about 2 s in the demo scenario).

## Comms rules (`backbone/comms/bridge.py`)

- **No relay loops:** a node forwards only messages it originated. Multi-hop relaying is the transport's job.
- **Need to know:** a drone accepts only peers' heartbeats, assignments and the mission onto its bus. This rule exists because of a real bug found while building the simulation: peers' poses leaked onto drone buses, and guidance briefly steered by another drone's position.
- **Store and forward:** integrity events, detections and alerts are held while the ground is unreachable and flushed when a route returns. A report dies only if its drone dies first.

## Key design decisions

- **Ports and adapters.** The bus, clock, transport and sensor sources are interfaces. The simulator plugs in today; PX4/ROS 2 and a real radio plug in later behind the same topics. See [ADR 0003](adr/0003-middleware.md).
- **Self-protection in the backbone, intelligence in extensions.** See [ADR 0001](adr/0001-backbone-extension-split.md).
- **Determinism.** Backbone code reads time only from an injected `Clock`, and simulation randomness comes from the scenario seed.
- **Fail closed and honest uncertainty.** Navigation reports `DEGRADED`/`LOST` instead of pretending. Fused estimates report a sigma derived from the evidence (a jammer fit from one side honestly says ±800 m), and the checks test "truth within k·σ".
- **Two pictures.** The recorder keeps simulation truth and the ground station's picture side by side. The viewer shows either, because an operator only ever has the second.

## Navigation integrity (B1), current state

`backbone/navigation/integrity.py`:

- **jump test** and **windowed drift test** of `gnss - vio`, against a VIO drift model that grows with distance flown;
- **re-admission** against the *pre-attack* offset (defeats drag-then-hold); **jam-then-spoof** forces re-admission after any outage;
- **map-matching cross-check:** GNSS against an absolute, radio-independent fix. It catches slow drags the VIO tests cannot, and it can vouch for GNSS after long outages. It never accepts a constant false offset;
- **fail-closed:** without map-matching, once VIO drift exceeds `max_readmit_sigma_m`, GNSS stays rejected.

Known gaps: over featureless terrain (water, forest) there is no map-matching, so the VIO-only limits apply. Peer cross-checks between drones are not implemented yet.

## Simulation timing note

Sensors for one instant are published as odometry for (t-dt, t] first, then fixes stamped t. Publishing a fix before the motion that led to it biases `gnss - vio` by one step along the velocity. That bias flips sign on every turn and looks exactly like a spoof: it caused 10 false alarms in 400 s before it was found. A real driver layer must time-align sensors the same way.
