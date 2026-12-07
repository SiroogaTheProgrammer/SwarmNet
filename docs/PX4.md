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

## What maps to what

| PX4 (MAVLink) | SwarmNet topic |
|---|---|
| `HIGHRES_IMU` + `ATTITUDE` | `sensors/imu` (body specific force → NED with PX4's attitude, gravity added back, → ENU) |
| `GPS_RAW_INT` | `sensors/gnss` (local ENU around the first fix) |
| `LOCAL_POSITION_NED` | `sensors/vio` (displacement between samples) |
| `nav/setpoint` | `SET_POSITION_TARGET_LOCAL_NED`, OFFBOARD, 20 Hz |

For unattended SITL the runner sets `COM_RCL_EXCEPT=4`, `NAV_DLL_ACT=0`, `NAV_RCL_ACT=0` and `COM_RC_IN_MODE=4`: no RC transmitter, no ground-station link. **Never use these settings on a real vehicle.**

## Limits

- **SIH, not Gazebo.** PX4's built-in simulator gives real PX4 flight control, estimation and failsafes, but no 3D world or camera. Gazebo (camera imagery for map-matching, obstacles) needs the larger `px4-dev-simulation` image and a GPU-friendly setup. It is the next step.
- **No independent VIO in SITL.** `sensors/vio` comes from PX4's own estimate, which already fuses GPS. The GNSS integrity monitor cannot be demonstrated on PX4 alone; a vehicle needs a real camera-odometry module on that topic.
- **One drone per PX4 instance.** A swarm on PX4 means one SITL instance per drone (`-i N`, ports 14540+N), each with its own bridge.
- No MAVLink message signing: keep the autopilot link on board.
