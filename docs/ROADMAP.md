# Roadmap

Each phase ends in a demo you can run, and in scenario checks that keep it from regressing.

**"Sim" status** means the phase's logic exists and runs in the swarm simulator (`scenarios/swarm_*.toml`, replayable in the viewer): multirotor flight dynamics, rendered imagery, simulated radio. "Done" for real means it also works against PX4/Gazebo or hardware.

| Phase | Goal | Demo / exit criteria | Status |
|---|---|---|---|
| **P0** | Skeleton: contracts, bus, runtime, CI, single drone in a kinematic sim, GNSS integrity monitor | `python -m swarmnet.sim scenarios --compare`: spoof detected, no false alarms, a crashing extension is isolated | ✅ done |
| **P1** | Real flight stack + visual navigation: PX4 SITL + Gazebo through a ROS 2 adapter; satellite-tile map-matching as a second absolute source; error-state EKF | The drone flies a mission in Gazebo with GNSS spoofed, holding position error < 10 m via map-matching | 🟡 sim: Kalman filter (position + velocity, IMU-driven, consistency-checked); **multirotor flight model** (tilt, motor/attitude lags, drag on airspeed, energy) under a PX4-style cascaded autopilot; **image-based** map-matching at any heading and height (compass + altimeter, rotation/scale resampling, calibrated sigma; refuses water, shorelines and repetitive terrain); filter innovation gate; GNSS cross-check; **PX4 bridge** (MAVLink offboard) flying on real **PX4 SITL** (SIH) in Docker. Missing: Gazebo (3D world, camera), attitude in the filter, real imagery |
| **P2** | Swarm + secure comms: N drones, mesh transport port, mutual-auth encrypted links (port legacy TLS), task allocation (auction), degraded-comms behaviour, a Byzantine member scenario | 5 drones complete area coverage with 30 % packet loss and one lying member | 🟡 sim: multi-hop lossy radio; bridge (need-to-know, store-and-forward); **signed + encrypted + replay-protected frames** (Ed25519, ChaCha20-Poly1305); quorum-guarded allocation with epochs; failover; busy drones release sectors; forged-command/replay attacker scenario; **group-key rotation and revocation** (per-node KEKs, signed rekey + revocation list; captured-drone scenario); **peer ranging** (navigation over jammed water) and **lying-member detection** (range vs claimed position, credible-accuser conviction, quarantine). Missing: colluding liars, real radio, hardware key storage |
| **P3** | Ground segment + platform hardening: fleet registry, mission intent, operational picture, C2 viewer; extension isolation and budgets | Viewer shows truth vs ground picture; an extension exceeding its CPU budget is throttled | 🟡 sim: ground station (fleet, staleness, fused picture); **operator commands** (RTB, resume, investigate, declare lost) with role checks and audit log; **task approvals**; **logins** (PBKDF2, sessions, lockout); **live mode** + replay viewer; extension **timers and CPU budgets**; **two-factor login** (TOTP) for operators; **HTTPS** + security headers; **process isolation** for extensions (crash, hang, memory containment); **fleet maintenance** (service hours, battery) and **signed software updates** (A/B slots, canary rollout, health check, rollback, anti-rollback, commander-only). Missing: OS-level sandboxing, hardware security keys, a real bootloader |
| **P4** | **E2 GNSS interference mapping**: fuse integrity events from many drones and geolocate jammers/spoofers | Simulated jammer located within 50 m | 🟡 sim: jammer located within tens of metres (C/N0 model fit, honest sigma); spoof zone from detection points |
| **P5** | **E3 small-drone detection**: optical small-target detection plus multi-drone triangulation; reuse the legacy C++ int8 engine for on-board inference | Detect a target drone at ≥ 300 m in sim imagery; triangulated track | 🟡 sim: **full-frame detection** in 360° sky-ring frames (`swarm_frames`) and a fast chip path; shared, flapping, erratic birds; **learned classifier** (small neural network on track features; 80 % drone recall at 3 % bird pass); triangulation with **ghost rejection**: ~87–97 % of track updates within 60 m across seeds. Missing: real imagery (the model is trained on simulated physics), hovering targets (background subtraction blind spot) |
| **P6** | **E1 RF fingerprinting**: IQ-sample classifier and emitter geolocation (TDOA/AoA) | Distinguish N emitters of the same model; locate within tens of metres | 🟡 sim: IQ bursts with hardware impairments; fingerprint (CFO, IQ imbalance, DC) with calibrated noise; open-set registry separates same-model units; RSSI geolocation within tens of metres; receiver oscillator drift under jamming accounted for. Missing: real SDR captures, temperature drift, TDOA/AoA |
| **P7** | Hardware: 1 → N real drones (companion Pi/Jetson), field tests within legal limits | Real flight with replayable logs | |

## Open research questions (be honest about these)

- Map-matching over low-texture terrain (forest, water, snow) and across seasons.
- Detecting a spoof slower than the VIO drift bound without map-matching. Can peer cross-checks alone do it?
- Byzantine-tolerant task allocation under heavy packet loss.
- Quorum vs availability: with half the fleet lost, nobody may re-assign until an operator declares drones lost. Is there a safe automatic rule?
- Ghost targets in bearing-only triangulation with several intruders.
- Hovering intruders vanish into a background-subtraction detector; how to add a static-object detector without flooding the tracker with clutter.
- How far a classifier trained on simulated birds transfers to real footage.
- Jammer localisation with terrain shadowing and unknown receiver baseline C/N0.
- RF fingerprint stability across temperature, distance and different receivers.
- Colluding liars: two compromised members can convict an honest drone. How much honest redundancy is needed?
- How much of the RF separation survives real front ends (PA nonlinearity, receiver IQ imbalance, temperature)?
