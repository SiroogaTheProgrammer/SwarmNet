# Roadmap

Each phase ends in a demo you can run, and in scenario checks that keep it from regressing.

**"Sim" status** means the phase's logic exists and runs in the kinematic swarm simulator (`scenarios/swarm_contested.toml`, replayable in the viewer), with simplified physics. "Done" for real means it also works against PX4/Gazebo or hardware.

| Phase | Goal | Demo / exit criteria | Status |
|---|---|---|---|
| **P0** | Skeleton: contracts, bus, runtime, CI, single drone in a kinematic sim, GNSS integrity monitor | `python -m swarmnet.sim scenarios --compare`: spoof detected, no false alarms, a crashing extension is isolated | ✅ done |
| **P1** | Real flight stack + visual navigation: PX4 SITL + Gazebo through a ROS 2 adapter; satellite-tile map-matching as a second absolute source; error-state EKF | The drone flies a mission in Gazebo with GNSS spoofed, holding position error < 10 m via map-matching | 🟡 sim: map-matching modelled as a sensor (unavailable over featureless terrain), fused, and cross-checked against GNSS. Next: real imagery matching + PX4/Gazebo |
| **P2** | Swarm + secure comms: N drones, mesh transport port, mutual-auth encrypted links (port legacy TLS), task allocation (auction), degraded-comms behaviour, a Byzantine member scenario | 5 drones complete area coverage with 30 % packet loss and one lying member | 🟡 sim: multi-hop lossy radio, bridge with need-to-know + store-and-forward, membership, quorum-guarded sector allocation with epochs, failover. Missing: encryption/auth (legacy TLS port), Byzantine members |
| **P3** | Ground segment + platform hardening: fleet registry, mission intent, operational picture, C2 viewer; extension isolation and budgets | Viewer shows truth vs ground picture; an extension exceeding its CPU budget is throttled | 🟡 sim: `ground/` station (fleet, staleness, fused estimates) + replay viewer. Missing: live (not replay) view, operator commands/approvals, auth, isolation, timers for extensions |
| **P4** | **E2 GNSS interference mapping**: fuse integrity events from many drones and geolocate jammers/spoofers | Simulated jammer located within 50 m | 🟡 sim: jammer located within tens of metres (C/N0 model fit, honest sigma); spoof zone from detection points |
| **P5** | **E3 small-drone detection**: optical small-target detection plus multi-drone triangulation; reuse the legacy C++ int8 engine for on-board inference | Detect a target drone at ≥ 300 m in sim imagery; triangulated track | 🟡 sim: detector output modelled (with clutter), persistence filter, bearing triangulation (~20 m median). Missing: detection from real pixels, ghost resolution |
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
