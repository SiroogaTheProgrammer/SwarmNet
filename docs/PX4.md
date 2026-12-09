# Flying SwarmNet on PX4

`backbone/drivers/px4.py` bridges one drone's backbone to a PX4 autopilot over MAVLink (UDP). The MAVLink codec (`backbone/drivers/mavlink.py`) is standard-library only. Its checksums are tested against frames captured from real PX4 (`tests/px4_frames.json`).

## Run it

```bash
tools/px4_sitl.sh build      # ~1.2 GB clone plus the official px4io/px4-dev-base-jammy image; 10-20 min build
tools/px4_sitl.sh start      # PX4 v1.15.4 SITL with its built-in SIH quadcopter simulator
python -m swarmnet.sim.px4_run --listen 127.0.0.1:14540 --duration 120
tools/px4_sitl.sh stop
```

`px4_run` starts a full `DroneNode` (navigation, membership, tasking, guidance), gives it a one-sector survey mission, and lets the bridge do the rest. The bridge streams setpoints, switches PX4 to OFFBOARD, arms, and the drone takes off and flies the lawnmower pattern. A typical run connects, arms, holds 25 m and completes a lap. The navigation estimate stays within ~1-2 m of PX4's own estimate.

`python -m swarmnet.sim.px4_run --fake` runs the same code against a built-in PX4 stand-in (`sim/px4_endpoint.py`: same MAVLink, the SwarmNet multirotor model), faster than real time. The test suite uses it.

## With Gazebo: a 3D world and a camera

```bash
tools/gz_sitl.sh build      # PX4 rebuilt in px4io/px4-dev-simulation-jammy (Gazebo Garden), ~5.6 GB image
tools/gz_sitl.sh start      # SwarmNet terrain world + downward-camera x500 + PX4 + sensor forwarder
python -m swarmnet.sim.px4_run --gazebo --listen 127.0.0.1:14540 --duration 170
tools/gz_sitl.sh stop
```

- `python -m swarmnet.sim.gz_world` generates the world. The ground is SwarmNet's procedural terrain (fields, woods, a lake) at 1 m per pixel, and `reference.json` is the drone's on-board map of it in another season.
- `swarmnet_x500_down` is PX4's x500 with a 48×48 downward camera at 2 Hz, plus Gazebo's odometry publisher.
- `tools/gz_forward.py` runs inside the container and sends camera frames and ground-truth odometry to the host over UDP. The image has no Gazebo Python bindings, so it parses `gz topic -e` text.
- `sim/gz_link.py` turns those into **independent VIO** (ground truth with a scale error and noise, never touched by GNSS) and into `on_camera` frames with heading, height and the body-fixed camera's tilt offset. **Map-matching and the GNSS integrity monitor run on PX4.**

Two lessons, kept as comments in the helper:

- **`GZ_PARTITION` must be set.** gz-transport derives the partition from the user name, which does not exist for our uid inside the container, and then the processes cannot find each other.
- **Raw image bytes contain `{` and `}`.** The text parser counts structure only on structural lines.

## What maps to what

| PX4 (MAVLink) | SwarmNet topic |
|---|---|
| `HIGHRES_IMU` + `ATTITUDE` | `sensors/imu` (body specific force → NED with PX4's attitude, gravity added back, → ENU) |
| `GPS_RAW_INT` | `sensors/gnss` (local ENU around the first fix) |
| `LOCAL_POSITION_NED` | `sensors/vio` (displacement between samples) |
| `nav/setpoint` | `SET_POSITION_TARGET_LOCAL_NED`, OFFBOARD, 20 Hz |

For unattended SITL the runner sets `COM_RCL_EXCEPT=4`, `NAV_DLL_ACT=0`, `NAV_RCL_ACT=0` and `COM_RC_IN_MODE=4`: no RC transmitter, no ground-station link. **Never use these settings on a real vehicle.**

## Limits

- **SIH mode** (`tools/px4_sitl.sh`) has no world or camera, and `sensors/vio` comes from PX4's own GPS-fused estimate. Use the Gazebo mode for map-matching and integrity.
- **Gazebo mode:** the "VIO" is Gazebo ground truth plus a noise model, not a visual-odometry algorithm. The terrain is flat with a texture, not real elevation. Rendering is software (headless), so camera rate and resolution are kept small.
- **One drone per PX4 instance.** A swarm on PX4 means one SITL instance per drone (`-i N`, ports 14540+N), each with its own bridge.
- No MAVLink message signing: keep the autopilot link on board.
