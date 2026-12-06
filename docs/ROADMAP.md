# Roadmap

Each phase ends in a demo you can run, and in scenario checks that keep it from regressing.

**"Sim" status** means the phase's logic exists and runs in the kinematic swarm simulator (`scenarios/swarm_contested.toml`, replayable in the viewer), with simplified physics. "Done" for real means it also works against PX4/Gazebo or hardware.

| Phase | Goal | Demo / exit criteria | Status |
|---|---|---|---|
| **P0** | Skeleton: contracts, bus, runtime, CI, single drone in a kinematic sim, GNSS integrity monitor | `python -m swarmnet.sim scenarios --compare`: spoof detected, no false alarms, a crashing extension is isolated | ✅ done |
| **P1** | Real flight stack + visual navigation: PX4 SITL + Gazebo through a ROS 2 adapter; satellite-tile map-matching as a second absolute source; error-state EKF | The drone flies a mission in Gazebo with GNSS spoofed, holding position error < 10 m via map-matching | 🟡 sim: Kalman filter (position + velocity, IMU-driven, consistency-checked); point-mass flight with wind; **image-based** map-matching (NCC against an on-board reference map with seasonal differences; refuses featureless water); GNSS cross-check. Missing: PX4/Gazebo, attitude in the filter, real imagery |
| **P2** | Swarm + secure comms: N drones, mesh transport port, mutual-auth encrypted links (port legacy TLS), task allocation (auction), degraded-comms behaviour, a Byzantine member scenario | 5 drones complete area coverage with 30 % packet loss and one lying member | 🟡 sim: multi-hop lossy radio; bridge (need-to-know, store-and-forward); **signed + encrypted + replay-protected frames** (Ed25519, ChaCha20-Poly1305); quorum-guarded allocation with epochs; failover; busy drones release sectors; forged-command/replay attacker scenario. Missing: key rotation/revocation, Byzantine members, real radio |
| **P3** | Ground segment + platform hardening: fleet registry, mission intent, operational picture, C2 viewer; extension isolation and budgets | Viewer shows truth vs ground picture; an extension exceeding its CPU budget is throttled | 🟡 sim: ground station (fleet, staleness, fused picture); **operator commands** (RTB, resume, investigate, declare lost) with role checks and audit log; **task approvals**; **logins** (PBKDF2, sessions, lockout); **live mode** + replay viewer; extension **timers and CPU budgets**. Missing: TLS for the web UI, MFA, process isolation |
| **P4** | **E2 GNSS interference mapping**: fuse integrity events from many drones and geolocate jammers/spoofers | Simulated jammer located within 50 m | 🟡 sim: jammer located within tens of metres (C/N0 model fit, honest sigma); spoof zone from detection points |
| **P5** | **E3 small-drone detection**: optical small-target detection plus multi-drone triangulation; reuse the legacy C++ int8 engine for on-board inference | Detect a target drone at ≥ 300 m in sim imagery; triangulated track | 🟡 sim: **pixel-based** detection on rendered EO chips (contrast + shape steadiness; birds rejected); triangulation with **ghost rejection** (negative evidence + track confirmation): ~93 % of track updates within 60 m. Missing: full-frame candidate search, learned classifier, real imagery |
| **P6** | **E1 RF fingerprinting**: IQ-sample classifier and emitter geolocation (TDOA/AoA) | Distinguish N emitters of the same model; locate within tens of metres | |
| **P7** | Hardware: 1 → N real drones (companion Pi/Jetson), field tests within legal limits | Real flight with replayable logs | |

## Open research questions (be honest about these)

- Map-matching over low-texture terrain (forest, water, snow) and across seasons.
- Detecting a spoof slower than the VIO drift bound without map-matching. Can peer cross-checks alone do it?
- Byzantine-tolerant task allocation under heavy packet loss.
- Quorum vs availability: with half the fleet lost, nobody may re-assign until an operator declares drones lost. Is there a safe automatic rule?
- Ghost targets in bearing-only triangulation with several intruders.
- Jammer localisation with terrain shadowing and unknown receiver baseline C/N0.
- RF fingerprint stability across temperature, distance and different receivers.
