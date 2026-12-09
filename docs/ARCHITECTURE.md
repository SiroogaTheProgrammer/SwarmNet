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
| `design` | `contracts`, itself, stdlib | Drone models and units (`fleet/`), vortex-lattice aerodynamics, performance. Never on a drone. Reads extension manifests by name to match hardware. |
| `sim` | `contracts`, `backbone`, `ground`, `design` | Loads extensions *by name* through the runtime, just like a real drone. |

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
  W->>X: GNSS fixes, EO frames (sky ring) or chips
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
- **Busy drones release work.** A drone on an operator override (return to base, investigate) reports `available = false` in its heartbeat. It still counts for quorum, but its sectors go to someone who can fly them, and it gets work back after `resume`.
- **Operator escape hatch.** If half or more of the fleet is lost, nobody has a quorum. An operator's `declare_lost` command removes those drones from the quorum base.

## Operators (`ground/station.py`, `ground/auth.py`, `sim/swarm/live.py`)

- Accounts use salted PBKDF2 hashes, roles (`viewer`, `operator`, `commander`), expiring sessions, and lockout after repeated failures. **Operators and commanders need two factors**: password plus a TOTP code (RFC 6238, any authenticator app); each code works once.
- The web servers (`ground/tls.py`) send a strict Content-Security-Policy and other hardening headers. Live mode serves **HTTPS** with `--tls-cert/--tls-key` (or `--self-signed` for localhost) and refuses plain HTTP on anything but loopback.
- `GroundStation.command` checks the role and writes **every attempt**, allowed or refused, to the audit log. Commands are re-sent a few times over the lossy mesh; drones execute each command id once.
- Extensions raise `TaskRequest`s (for example, "this jammer is only known to ±800 m, circle it"). An operator approves (the nearest fresh drone investigates) or rejects. Unattended runs can auto-approve after a delay.
- Live mode runs the simulation in scaled real time behind a small HTTP API. Every call except login needs a session, and the server enforces roles even if the page is bypassed.
- `declare_lost` also **revokes the drone's keys** on a secure mesh (a lost drone may be in hostile hands); the audit entry records the new key epoch.
## Comms rules (`backbone/comms/bridge.py`)

- **No relay loops:** a node forwards only messages it originated. Multi-hop relaying is the transport's job.
- **Need to know:** a drone accepts only peers' heartbeats, assignments and the mission onto its bus. This rule exists because of a real bug found while building the simulation: peers' poses leaked onto drone buses, and guidance briefly steered by another drone's position.
- **Store and forward:** integrity events, detections and alerts are held while the ground is unreachable and flushed when a route returns. A report dies only if its drone dies first.
- **Secure frames** (`security.py`, optional): every frame is Ed25519-signed by its sender, ChaCha20-Poly1305-encrypted under the swarm key, counter- and timestamp-checked against replay, and its message must carry the sender's own `node_id`. In `swarm_cyber`, a hostile radio forging "everyone return to base" and a sector table is obeyed by every drone without it, and by none with it. This needs the `cryptography` package, the one approved exception to the standard-library rule ([ADR 0004](adr/0004-crypto-dependency.md)).
- **Key rotation and revocation:** the ground station owns the group key. Each node also holds its own key-encryption key, known only to it and the ground. A rotation wraps a fresh group key separately for every non-revoked member and broadcasts it in a signed rekey frame (re-sent at 1, 2, 4 s, then every 10 s for members that were out of range). Old-epoch frames are accepted for a 10 s grace period. Revoking a node puts it on a signed list: its frames are refused despite valid signatures, and it never receives the new key. In `swarm_cyber`, an attacker who extracted a lost drone's keys rejoins the swarm and reads traffic until the operator declares the drone lost; after that, it reads nothing and nobody accepts its frames. A member cut off from the ground learns of the revocation only when it reconnects, and the scenario reports that exposure window.

## Key design decisions

- **Ports and adapters.** The bus, clock, transport and sensor sources are interfaces. The simulator plugs in today; PX4/ROS 2 and a real radio plug in later behind the same topics. See [ADR 0003](adr/0003-middleware.md).
- **Self-protection in the backbone, intelligence in extensions.** See [ADR 0001](adr/0001-backbone-extension-split.md).
- **Determinism.** Backbone code reads time only from an injected `Clock`, and simulation randomness comes from the scenario seed.
- **Fail closed and honest uncertainty.** Navigation reports `DEGRADED`/`LOST` instead of pretending. Fused estimates report a sigma derived from the evidence (a jammer fit from one side honestly says ±800 m), and the checks test "truth within k·σ".
- **Two pictures.** The recorder keeps simulation truth and the ground station's picture side by side. The viewer shows either, because an operator only ever has the second.

## Navigation filter (`backbone/navigation/estimator.py`)

A Kalman filter per axis with position and velocity. The accelerometer drives the prediction, odometry gives velocity, and GNSS (when trusted) and map-matching give position. Odometry's scale error is systematic, so it gets a speed-proportional, correlated noise floor; without it the filter claimed 2x more certainty than it had. A test keeps the share of true errors inside the reported 2σ circle between 75% and 99% (ideal for 2-D: ~86%). Without an IMU, the filter falls back to the original odometry mode.

## Perception

- **Map-matching** (`backbone/navigation/mapmatch.py`, standard library): the downward camera is gimballed level but turns with the airframe. Each frame is rotated by the AHRS heading and rescaled by the altimeter's height into a north-up patch at map resolution, then matched by normalised cross-correlation against the on-board reference map within 3σ of the estimate (refined to sub-pixel, small heading errors searched). It accepts only high peaks that stand clear of every other local maximum in the window, which refuses repetitive terrain (orchards, housing grids) instead of guessing. It also needs texture across most of the frame: a strip of shore pins position across the shore but not along it. The reported sigma is calibrated against true errors. The navigation filter also gates each fix against its prediction. In simulation the reference map differs from the camera view by season and lighting.
- **Small-UAV detection** (`extensions/small_uav`): in frames mode, the detector finds candidates itself in full 360° sky-ring frames (running background, robust noise threshold, blobs). In chips mode, the simulator hands it windows around objects. Each track is then classified by a **small neural network** trained on simulated drone and bird tracks (`tools/train_uav_classifier.py`). Birds are world objects that several drones can see at once; they flap (their brightness flickers) and fly erratically. At a 3% bird pass rate, about 80% of drone tracks are kept; the old hand-written rule passed ~27% of birds. Ground triangulation rejects ghosts with **negative evidence** (a nearby drone that is seeing targets, but not in that direction) and only confirms tracks after 5 consistent updates.

## Flight model (`sim/swarm/flight.py`)

The simulated airframe is a multirotor. It can only push along its thrust axis, so it must tilt before it accelerates sideways. Motor thrust and attitude respond with lags, drag acts on airspeed (wind plus gusts), and power grows with thrust^1.5, so wind and speed drain the battery. A PX4-style cascade (position → velocity PI → thrust vector → tilt and thrust) flies it from the *navigation estimate*, never from truth. Not modelled: individual rotors, rotor failure, ground effect.

## Peer cross-checks and lying members

Drones range their direct neighbours by radio time of flight (`sensors/peer_range`). Each exchange carries the peer's *claimed* position. Two uses:

- **Navigation** (`estimator.on_peer_range`): a lost drone (no GNSS, no map-matching, e.g. over jammed water) takes a line-of-sight update from better-localised peers. Information only flows from better- to worse-localised drones, so the swarm cannot grow confident about a shared error. A single range pins position along the line of sight only. The per-axis filter keeps that honest by adding the dropped cross-correlation back as variance; without this, it was 6× overconfident in testing. With 2% VIO, the lake drone's worst error halves (5–6.5 m vs 10–12.6 m) and the uncertainty stays honest.
- **Integrity** (`extensions/peer_integrity`): a liar can fake its claimed position but not the signal's flight time. Drones report peers whose claims contradict the measured range. The ground convicts only on two or more *credible* accusers (a drone accusing several peers is discounted), then requests quarantine. Approving it declares the drone lost, which revokes its keys and drops it from ranging and quorum.

## RF fingerprinting (`extensions/rf_fingerprint`)

Each burst from a drone's SDR (`sensors/iq`) is synchronised on a known preamble. The extension estimates frequency offset (coarse, then fine) and fits IQ imbalance and DC leakage by least squares. The result is a 5-number fingerprint, each number with an honest noise estimate. The receiver's own oscillator error is part of the measurement: it is small while GNSS disciplines it and grows while the drone is jammed, and each report says so. The ground keeps an open-set registry (chi-square matching; new identities confirmed after several reports) and locates each identity from RSSI (free-space fit, unknown transmit power, sigma from the cost surface).

## Fleet maintenance and software updates (`backbone/update.py`, `ground/fleet.py`)

- **Releases** are signed with an offline *release* key (`tools/sign_release.py`), never with a swarm key. A captured drone or a compromised ground station cannot push firmware.
- **Drones** verify the signature and that the version is newer (no rollback) *before* downloading. They reassemble chunks, check the SHA-256 and write the image to the inactive slot. They switch only at home on the ground's command, health-check for 20 s, and roll back on failure. Status is repeated over the lossy mesh.
- **Ground**: only a commander may start a campaign (audited). One canary goes first, then one drone at a time, so coverage continues. Any rollback halts the campaign. Maintenance: airborne hours since service and battery come from heartbeats; drones due for service are flagged and no longer chosen for tasks.

## Winged airframes (`sim/swarm/winged.py`)

A scenario drone named by a fleet unit (`unit = "FWX-01"`) or model (`model = "FLX"`) flies with its own design's physics. `airframe_from_model` runs the design report once per revision and fits a parabolic drag polar to it. It also takes stall CL_max, thrust (static and from power), electrical power and the usable battery energy.

- **Fixed-wing:** a coordinated point mass. The heading turns at g·tan(bank)/V, and airspeed follows thrust minus drag at the lift the load factor needs. Lift beyond CL_max is a counted stall.
- **Quadplane:** hovers on the multirotor model. On long legs it transitions, with the lift rotors carrying whatever the wing cannot yet lift, then cruises on the wing. It returns to hover at a setpoint that stops.
- **Autopilot:** driven by the navigation estimate and an airspeed sensor. It uses pursuit guidance, a speed floor of 1.2 × stall speed at the bank flown, and throttle from drag plus a PI loop.
- **Onboard guidance:** receives `turn_radius_m` and `can_hover` in `DroneConfig`. If the drone cannot hover, hold, go to and return-to-base become counter-clockwise loiters of 1.6 × the turn radius, and survey waypoints count as reached within 1.3 × that radius.
- **Scenario checks:** `min_coverage`, `max_stall_s` and `hold_within_m`.

## PX4 bridge (`backbone/drivers/`)

A standard-library MAVLink v2 codec (checksums tested against frames captured from real PX4) and a bridge that drives PX4 in offboard mode from `nav/setpoint` and turns PX4's IMU, GPS and local position into SwarmNet sensor topics. Verified flying a full survey on PX4 v1.15 SITL in Docker; see [PX4.md](PX4.md). In **Gazebo** mode (`sim/gz_world.py`, `tools/gz_forward.py`, `sim/gz_link.py`) the drone flies over SwarmNet's terrain with a downward camera. Frames go through the normal map-matcher (with a ground-offset correction for the body-fixed camera's tilt), and Gazebo's ground truth plus a noise model supplies odometry that never sees GNSS.

## Process isolation (`backbone/platform/sandbox.py`)

`runtime.load(spec, isolated=True)` (or `isolated = true` in a scenario) runs an extension in a child process behind a proxy. The manifest, topic checks, timers and CPU budgets work exactly as in-process. Messages cross a pipe in the wire codec, and the child's clock is the node clock sent with each call, so runs stay deterministic. A segfault or `os._exit`, a hang (per-call deadline) or a memory blow-up (`RLIMIT_AS`) costs only that extension. This is containment, not a security sandbox: the child runs as the same user, and hostile code needs OS-level confinement.

## Navigation integrity (B1), current state

`backbone/navigation/integrity.py`:

- **jump test** and **windowed drift test** of `gnss - vio`, against a VIO drift model that grows with distance flown;
- **re-admission** against the *pre-attack* offset (defeats drag-then-hold); **jam-then-spoof** forces re-admission after any outage;
- **map-matching cross-check:** GNSS against an absolute, radio-independent fix. It catches slow drags the VIO tests cannot, and it can vouch for GNSS after long outages. It never accepts a constant false offset;
- **fail-closed:** without map-matching, once VIO drift exceeds `max_readmit_sigma_m`, GNSS stays rejected.

Known gaps: over featureless terrain (water, forest) there is no map-matching. Peer ranging bounds the error there when better-localised neighbours are in range; without them, the VIO-only limits apply.

## Simulation timing note

Sensors for one instant are published as odometry for (t-dt, t] first, then fixes stamped t. Publishing a fix before the motion that led to it biases `gnss - vio` by one step along the velocity. That bias flips sign on every turn and looks exactly like a spoof: it caused 10 false alarms in 400 s before it was found. A real driver layer must time-align sensors the same way.
