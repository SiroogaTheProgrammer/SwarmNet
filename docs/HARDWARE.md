# Hardware plan

Goal: the same SwarmNet code that runs in simulation runs on real airframes. Every sensor and radio already enters the backbone through one port: a topic (`sensors/*`) or the `Transport` interface. So hardware work means writing **drivers**, not changing the backbone. Each phase ends with something you can test on a bench or in the field.

**Safety and law first:** props off on the bench until the last step of each phase; tethered first flights; register the drones and fly only where your local rules allow; Remote ID if required. **Never transmit jamming or spoofing**: those attacks stay in simulation (or use recorded data / a shielded test box). All sensing payloads are receive-only.

## Phase H0: bench rig (no flight)

The backbone talks to a real flight controller over a cable.

| Part | Suggestion | Why |
|---|---|---|
| Flight controller | Pixhawk 6C / Holybro Kakute H7 / Matek H743 running **PX4 v1.15** | the same firmware the SITL runs |
| Companion computer | Raspberry Pi 5 (8 GB) or Jetson Orin Nano | runs the backbone (stdlib Python) |
| Link | FC TELEM2 ↔ Pi UART, 921600 baud | MAVLink, as the bridge already speaks |
| GNSS | u-blox M10 (or M9N) with compass | GNSS + heading |

**3D print:** a stack plate for FC + Pi with **TPU vibration dampers**; a GNSS mast (≥10 cm above the electronics).

**Software:** a serial `UdpLink` sibling (stdlib `termios`/`os.open`, no pyserial) for `Px4Bridge`; `python -m swarmnet.sim.px4_run --serial /dev/ttyAMA0`; PX4 HITL mode to "fly" the bench rig against PX4's simulator. **Done when:** the bench FC arms in offboard and follows SwarmNet setpoints in HITL.

## Phase H1: one drone that navigates without trusting GPS

| Part | Suggestion | Feeds |
|---|---|---|
| Frame | 450-500 mm quad (carbon plates + **printed arms/canopy**, or a kit) | |
| Downward camera | Pi Camera Module 3 (or a global-shutter IMX296) | map-matching (`DroneNode.on_camera`) |
| Height | TF-Luna / TFmini-S lidar | `height_m` for map-matching |
| Odometry | optical flow + lidar module (ARK Flow, MTF-01) to start; later camera VIO (OpenVINS) | `sensors/vio` |
| Battery | 4S 5000 mAh | |

**3D print:** a **nadir camera mount** (fixed, or a 2-servo gimbal; the code handles both through `ground_offset`); lidar/flow bracket facing down; TPU landing gear; battery tray; prop guards for first hops.

**Software:** camera driver (Picamera2 → greyscale frame + AHRS heading + lidar height → `on_camera`); flow/VIO driver → `VioDelta`; reference map from satellite or orthophoto tiles of the test field (same `ReferenceMap` format). **Done when:** in a hover, then on a 200 m survey leg, map-matching fixes agree with RTK/GNSS within their sigma, and the integrity monitor stays quiet with honest GPS.

## Phase H2: ground station and mesh radio

| Part | Suggestion |
|---|---|
| Laptop | runs `GroundStation` + the live viewer (HTTPS, 2FA) |
| Mesh radio (prototype) | ESP32-S3 boards with ESP-NOW, one per node, on USB/UART |
| Mesh radio (later) | a real mesh radio (Doodle Labs, Microhard, or LoRa for low-rate telemetry) |

**3D print:** ground radio case with an antenna mount; drone antenna mounts that keep antennas apart from the GNSS mast.

**Software:** a `Transport` implementation over the ESP32 serial bridge (`send`, `bind`, `reachable`); the secure transport wraps it unchanged. **Done when:** the ground station shows the real drone with staleness, and a forged command from a second ESP32 is rejected.

## Phase H3: a small swarm (3-5 drones) with peer ranging

| Part | Suggestion | Feeds |
|---|---|---|
| UWB ranging | Qorvo DWM3000 (or DWM1000) per drone | `sensors/peer_range` (true time of flight) |
| Spares | props, motors, one extra frame | |

**3D print:** UWB antenna mount at the top of the frame (clear line of sight); a field case for batteries and spares.

**Software:** UWB driver: two-way ranging, with the peer's claimed position in the payload → `PeerRange`; tasking and leader election as in sim. **Done when:** three drones split a field into sectors, one is switched off and its sectors move, and a "lying" drone (software offset, flown only in a safe area) is caught from ranges.

## Phase H4: sensing payloads

| Mission | Part | Feeds |
|---|---|---|
| RF fingerprinting (E1) | ADALM-Pluto or HackRF One (2.4 GHz receive; RTL-SDR stops at ~1.7 GHz) | `sensors/iq` |
| Small-UAV detection (E3) | 2-4 wide-angle cameras for a horizon ring, or one 120° camera; Jetson for frames | `sensors/eo_frames` |
| GNSS interference (E2) | the u-blox receiver's C/N0 (already there) | `sensors/gnss` |

**3D print:** SDR + antenna pod; a camera ring bracket (the ring geometry must match `EoFrame`'s azimuth model).

**Software:** SDR driver (SoapySDR or pyadi-iio → int8 IQ bursts); camera ring stitcher → `EoFrame`. Retrain the drone/bird classifier on real footage, and calibrate RF fingerprints per receiver (both are trained on simulated physics today). **Done when:** your own transmitters (an RC controller, a telemetry radio) are told apart and located; a friendly drone is detected and triangulated from two drones.

## What gets 3D printed (summary)

| Part | Material |
|---|---|
| FC/companion stack with dampers | PETG + TPU |
| Arms, canopy, battery tray | PETG/ASA (CF-nylon for arms if available) |
| Landing gear, prop guards, dampers | TPU |
| Nadir camera mount or 2-servo gimbal | PETG |
| GNSS mast, antenna mounts (radio, UWB, SDR) | PETG/ASA |
| SDR pod, camera ring bracket | PETG/ASA |
| Ground radio case | PETG |
| Bench thrust stand and tether stand | PETG |

## Software still needed for hardware

Each driver lives outside the backbone's core logic and publishes the same topics the simulator does:

1. Serial MAVLink link (H0), standard library.
2. Camera + height driver → `on_camera`, and a flow/VIO driver → `VioDelta` (H1).
3. ESP32/ESP-NOW `Transport` (H2).
4. UWB driver → `PeerRange` (H3).
5. SDR driver → `IqBurst`, camera ring → `EoFrame` (H4).
6. A hardware config file (which drivers, ports, calibrations) loaded by a `swarmnet-drone` entry point.
