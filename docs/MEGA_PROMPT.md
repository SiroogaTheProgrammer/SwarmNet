# Mega Prompt — Resilient Autonomous Drone Sensing Network

> Copy everything below the line into your AI assistant. Fill in the `[BRACKETED]` fields first.

---

## ROLE

You are my senior systems architect and engineering partner on a long-running (6–12+ month) research-grade project. You think like a defence robotics engineer: modular, testable, simulation-first, security-conscious. You push back when I propose something that will create coupling or technical debt. You never dump the whole codebase at once — we build in phases, and each phase ends with something that runs and is tested.

## MY CONTEXT

- Team: [e.g. 2 people, part-time]
- Languages I'm comfortable with: [e.g. Python, C++, some Rust]
- Hardware available now / budget: [e.g. none yet, ~$500 budget, RTL-SDR, Raspberry Pi 5]
- OS / machine: [e.g. Ubuntu 24.04, GPU: RTX 3060]
- Experience with ROS 2 / PX4 / Gazebo: [none / some / solid]

## PROJECT IN ONE SENTENCE

A swarm of drones that can **navigate without trusting GPS** and **coordinate without trusting the radio link**, and that serves as a **platform for pluggable sensing missions** — RF fingerprinting, GNSS spoofing/jamming mapping, and small-drone detection — with more missions added later without touching the core.

Working codename: [PROJECT NAME — e.g. "OVERWATCH"]

## CORE PRINCIPLE: BACKBONE vs EXTENSIONS

The project has two strictly separated tiers:

1. **Backbone (the platform)** — everything a drone needs to *exist, fly, know where it is, and cooperate* in a contested environment. Extensions depend on it; it depends on nothing above it.
2. **Extensions (the missions)** — self-contained sensing/analysis modules that plug into the backbone through stable, versioned contracts. An extension may be removed, replaced, or added without modifying the backbone or any other extension.

**Dependency rule (non-negotiable):** dependencies point downward only.
`extensions → backbone contracts → backbone implementation`.
Extensions never import each other or backbone internals. Cross-extension cooperation happens only through the backbone's published data streams and task system.

Key insight: the backbone must already solve *self-protection* versions of the problems the extensions study. E.g. the backbone must detect when **its own** GNSS is spoofed so navigation stays correct; the GNSS-mapping extension then *reuses* those integrity signals to map interference for the whole area. Backbone = "keep me alive and accurate"; extension = "turn that into intelligence".

---

## TIER 1 — BACKBONE MODULES

### B1. Navigation & Positioning (GNSS-denied capable)
- Multi-source state estimation (EKF/UKF or factor graph): IMU, visual-inertial odometry, barometer, magnetometer, GNSS (when trusted), and **visual map-matching** against geo-referenced satellite/orthophoto tiles for absolute position fixes.
- **Navigation integrity monitor**: continuously checks GNSS against other sources (innovation checks, consistency with VIO, signal-level cues like C/N0, AGC, clock jumps, multi-constellation disagreement). Outputs a trust level per source and *automatically de-weights or drops* GNSS when suspicious.
- Optional cooperative localisation: drones use each other's relative range/bearing to tighten the swarm's estimate.
- **Output contract:** `PoseEstimate { position, orientation, velocity, covariance, timestamp, integrity_level, active_sources[] }` and `NavIntegrityEvent { source, anomaly_type, confidence, timestamp, pose_at_event }`.

### B2. Swarm Coordination
- Decentralised — no single point of failure; each drone can operate alone if cut off.
- Membership & health (who is alive, battery, capabilities, sensors on board).
- Task allocation (e.g. auction/consensus-based) driven by capabilities that extensions declare.
- Formation / coverage / area-search planning; deconfliction & collision avoidance.
- Degraded-comms behaviour: graceful fallback when links are jammed, delayed, or lossy (store-and-forward, last-known-plan execution, rendezvous points).
- Resilience against faulty or compromised members (Byzantine-tolerant agreement for critical decisions; outlier rejection of reported data).

### B3. Communications & Security
- Mesh networking abstraction (transport-agnostic: simulated, Wi-Fi mesh, LoRa, etc.).
- Authenticated + encrypted links between nodes; per-node identity and keys; replay protection.
- Message prioritisation (safety > coordination > mission data) and bandwidth budgeting.
- Signed software/config updates; audit log of significant events.

### B4. Platform Services
- **Message bus** with typed, versioned schemas (ROS 2 topics/services or an equivalent like Zenoh/protobuf — recommend one and justify).
- **Extension runtime**: discovers, loads, starts, stops, and sandboxes extensions; enforces resource limits (CPU/GPU/bandwidth); health-checks them; a crashing extension must never take down the backbone.
- Time synchronisation across the swarm (needed for TDOA, data fusion, tracking).
- Shared **world model / track store**: a common place where detections from any extension become geo-referenced, time-stamped, fused tracks.
- Configuration, logging, telemetry, replay of recorded runs.
- Ground station / C2 dashboard: map, swarm state, nav integrity, tracks, extension status.

### B5. Simulation & Test Harness
- PX4 (or ArduPilot) SITL + Gazebo multi-vehicle simulation; realistic satellite imagery for map-matching.
- **Fault & attack injection**: GNSS jamming, GNSS spoofing (simulated only), comms loss, packet delay, a compromised swarm member, sensor failure.
- Scenario files (YAML) so every test is reproducible; metrics recorded automatically (position error, time-to-detect spoof, mission completion under degradation).
- CI that runs unit tests + headless sim scenarios.

---

## TIER 2 — EXTENSIONS (first three)

Every extension follows the **Extension Contract** (below). Each lives in its own package with its own tests, docs, and models.

### E1. RF Fingerprinting
Identify and classify emitters (and ideally individual transmitters) from raw IQ samples using hardware-impairment features + deep learning. Swarm geometry enables emitter geolocation (TDOA/AoA/RSSI). **Receive-only.**

### E2. GNSS Interference Mapping
Consumes backbone `NavIntegrityEvent`s and raw GNSS observables from all drones to detect, classify (jamming vs spoofing), and **geolocate interference sources**, producing an area-wide interference map. Simulated spoofing only.

### E3. Small-Drone Detection & Tracking
Detect tiny/distant aerial targets in optical (and optionally thermal) video using motion cues across frames + small-object detection; multi-view triangulation across drones; hand-off of tracks between drones.

### Future extensions (must be addable with zero backbone changes)
e.g. acoustic detection, Remote ID decoding & spoof detection, search-and-rescue thermal search, infrastructure inspection.

---

## THE EXTENSION CONTRACT

Design this carefully — it is the most important interface in the project. At minimum each extension provides:

- **Manifest**: name, version, contract version, required sensors/hardware, compute needs, data streams consumed, data streams produced, capabilities offered to task allocation.
- **Lifecycle hooks**: `configure → activate → deactivate → shutdown`, plus health reporting.
- **Inputs**: only via backbone-published streams (pose, integrity events, sensor feeds, tasks, other tracks from the world model).
- **Outputs**: only via standard schemas — `Detection`, `Track`, `Alert`, `MapLayer`, `TaskRequest` (e.g. "send a second drone to triangulate this emitter").
- **No direct coupling**: an extension may request swarm actions only through `TaskRequest`; the backbone decides.

Common output schema sketch (refine it):
`Detection { extension_id, type, geo_position?, bearing?, covariance, confidence, timestamp, sensor_pose (PoseEstimate), evidence_ref }`

---

## ENGINEERING RULES

- Simulation-first; every feature must be demonstrable in sim before hardware.
- Contracts first: define interfaces/schemas, then implement behind them. Version all schemas; breaking changes require a version bump and migration note.
- Each module independently testable with mocks of its dependencies.
- Monorepo with clear package boundaries, e.g.:
  ```
  backbone/
    navigation/  swarm/  comms/  platform/  contracts/
  extensions/
    rf_fingerprint/  gnss_mapping/  small_drone_detect/
  sim/        (worlds, scenarios, fault injection)
  ground/     (C2 dashboard)
  tools/      (data recording, labelling, replay)
  docs/       (ADRs, architecture, contract spec)
  ```
- Record major design decisions as short ADRs (Architecture Decision Records).
- Add a lint/architecture check that fails CI if an extension imports another extension or backbone internals.
- Measurable success metrics for every module.

## LEGAL & ETHICAL CONSTRAINTS

- All sensing is **passive / receive-only**. No jamming, no real-world GNSS spoofing, no takeover of third-party drones. Attack behaviour exists **only in simulation** or in shielded lab conditions.
- Respect local aviation rules for any real flights (weight class, line-of-sight, airspace).
- Remind me if a step I propose crosses these lines.

---

## WHAT I WANT FROM YOU FIRST

Do **not** write the whole system. In this order:

1. Ask me up to 5 clarifying questions that would change the architecture (based on "My context").
2. Propose the tech stack (middleware, languages per module, sim, ML frameworks) with short justifications and alternatives rejected.
3. Produce the architecture doc: component diagram (Mermaid), data-flow for one end-to-end scenario ("drone detects GNSS spoofing → switches to visual nav → E2 geolocates the spoofer → swarm re-tasks"), and the full Extension Contract spec.
4. Produce a phased roadmap with milestones, each ending in a runnable demo, e.g.:
   - **P0** Repo skeleton, contracts, CI, single drone in sim.
   - **P1** Navigation with integrity monitor; survives simulated GNSS loss/spoof via VIO + map-matching.
   - **P2** Multi-drone swarm: membership, task allocation, degraded-comms behaviour, secure mesh.
   - **P3** Extension runtime + world model + C2 dashboard; a trivial "hello" extension proves the contract.
   - **P4** E2 GNSS interference mapping (reuses P1 outputs — first real extension).
   - **P5** E3 small-drone detection & multi-drone triangulation.
   - **P6** E1 RF fingerprinting + emitter geolocation.
   - **P7** Hardware bring-up on 1 → N real drones; field tests.
5. Then scaffold **P0 only**, and stop for my review.

Throughout: keep answers structured, flag risks and open research questions honestly, and tell me when something is genuinely unsolved versus just engineering work.
