# Roadmap

Each phase ends in a demo you can run, and in scenario checks that keep it from regressing.

| Phase | Goal | Demo / exit criteria | Status |
|---|---|---|---|
| **P0** | Skeleton: contracts, bus, runtime, CI, single drone in a kinematic sim, GNSS integrity monitor | `python -m swarmnet.sim scenarios --compare`: spoof detected, no false alarms, a crashing extension is isolated | ✅ done |
| **P1** | Real flight stack + visual navigation: PX4 SITL + Gazebo through a ROS 2 adapter; satellite-tile map-matching as a second absolute source; error-state EKF | The drone flies a mission in Gazebo with GNSS spoofed, holding position error < 10 m via map-matching | next |
| **P2** | Swarm + secure comms: N drones, mesh transport port, mutual-auth encrypted links (port legacy TLS), task allocation (auction), degraded-comms behaviour, a Byzantine member scenario | 5 drones complete area coverage with 30 % packet loss and one lying member | |
| **P3** | Platform hardening: extension process isolation and budgets, shared world model / track store, C2 dashboard (map, integrity, tracks) | Dashboard shows the swarm live; an extension exceeding its CPU budget is throttled | |
| **P4** | **E2 GNSS interference mapping**: fuse integrity events from many drones and geolocate jammers/spoofers | Simulated jammer located within 50 m | |
| **P5** | **E3 small-drone detection**: optical small-target detection plus multi-drone triangulation; reuse the legacy C++ int8 engine for on-board inference | Detect a target drone at ≥ 300 m in sim imagery; triangulated track | |
| **P6** | **E1 RF fingerprinting**: IQ-sample classifier and emitter geolocation (TDOA/AoA) | Distinguish N emitters of the same model; locate within tens of metres | |
| **P7** | Hardware: 1 → N real drones (companion Pi/Jetson), field tests within legal limits | Real flight with replayable logs | |

## Open research questions (be honest about these)

- Map-matching over low-texture terrain (forest, water, snow) and across seasons.
- Detecting a spoof slower than the VIO drift bound without map-matching. Can peer cross-checks alone do it?
- Byzantine-tolerant task allocation under heavy packet loss.
- RF fingerprint stability across temperature, distance and different receivers.
