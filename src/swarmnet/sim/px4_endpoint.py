"""A stand-in PX4 for tests: speaks the same MAVLink as PX4 SITL, flies the multirotor model.

It behaves like PX4 where the bridge depends on it: it only accepts OFFBOARD
mode while a setpoint stream is arriving, only arms in OFFBOARD here, holds
position if the stream stops for 0.5 s, and streams HEARTBEAT (1 Hz), ATTITUDE
and HIGHRES_IMU (50 Hz), LOCAL_POSITION_NED (30 Hz) and GPS_RAW_INT (5 Hz).
The IMU reports body-frame (FRD) specific force derived from the model's real
thrust axis and heading, so the bridge's attitude maths is exercised.
"""

from __future__ import annotations

import math
import random

from swarmnet.backbone.drivers import mavlink as mav
from swarmnet.backbone.drivers.px4 import EARTH_R, G, UdpLink
from swarmnet.contracts import Setpoint, Vec3

from .swarm.flight import Multirotor

HOME_LAT, HOME_LON, HOME_ALT = 45.467456, -73.756441, 31.0  # where PX4's SIH simulator puts home


def _attitude(m: Multirotor) -> list[list[float]]:
    """Body FRD -> NED rotation from the model's thrust axis and heading."""
    bx, by = math.tan(m.tilt_x), math.tan(m.tilt_y)
    k = 1 / math.sqrt(bx * bx + by * by + 1)
    z = (bx * k, by * k, k)  # thrust axis (body up), ENU
    f0 = (math.cos(m.yaw), math.sin(m.yaw), 0.0)
    d = sum(a * b for a, b in zip(f0, z, strict=True))
    xb = [f0[i] - d * z[i] for i in range(3)]
    n = math.sqrt(sum(v * v for v in xb))
    xb = [v / n for v in xb]
    yb = [z[1] * xb[2] - z[2] * xb[1], z[2] * xb[0] - z[0] * xb[2], z[0] * xb[1] - z[1] * xb[0]]
    flu = [[xb[i], yb[i], z[i]] for i in range(3)]  # columns: forward, left, up (ENU)
    # R_ned_frd = T_ned_enu * R_enu_flu * diag(1, -1, -1)
    enu_to_ned = (1, 0, 2)
    out = []
    for row in range(3):
        src = flu[enu_to_ned[row]]
        sign = -1 if row == 2 else 1
        out.append([sign * src[0], -sign * src[1], -sign * src[2]])
    return out


class FakePx4:
    def __init__(
        self,
        bridge_address: tuple[str, int],
        start: Vec3 | None = None,
        seed: int = 0,
        wind: Vec3 | None = None,
    ) -> None:
        self.link = UdpLink(connect=bridge_address, sysid=1, compid=1)
        self.drone = Multirotor(1, start or Vec3(), wind=wind, seed=seed)
        self.rng = random.Random(seed)
        self.t = 0.0
        self.armed = self.offboard = False
        self._last_sp_t = -1e9
        self._sp: Setpoint | None = None
        self._next = {"hb": 0.0, "att": 0.0, "pos": 0.0, "gps": 0.0}
        self.commands: list[int] = []

    def step(self, dt: float) -> None:
        self.t += dt
        for name, _sysid, f in self.link.poll():
            if name == "SET_POSITION_TARGET_LOCAL_NED":
                self._last_sp_t = self.t
                self._sp = Setpoint(self.t, 1, Vec3(f["y"], f["x"], -f["z"]), 12.0)
            elif name == "COMMAND_LONG":
                self.commands.append(f["command"])
                self.link.send("COMMAND_ACK", command=f["command"], result=self._command(f))
        streaming = self.t - self._last_sp_t < 0.5
        if self.offboard and not streaming:
            self.offboard = False  # PX4 failsafe: offboard lost -> hold
        if self.armed:
            hold = Setpoint(self.t, 1, self.drone.pos, 0.0)
            self.drone.on_setpoint(self._sp if (self.offboard and self._sp) else hold)
            self.drone.step(dt, self.drone.pos, self.drone.vel)
            if self.drone.pos.z < 0:  # the ground
                self.drone.pos = Vec3(self.drone.pos.x, self.drone.pos.y, 0.0)
                self.drone.vel = Vec3(self.drone.vel.x, self.drone.vel.y, max(0.0, self.drone.vel.z))
        self._stream()

    def _command(self, f: dict) -> int:
        if f["command"] == mav.MAV_CMD_DO_SET_MODE:
            if int(f["param2"]) == mav.PX4_MAIN_MODE_OFFBOARD and self.t - self._last_sp_t < 0.5:
                self.offboard = True
                return 0  # accepted
            return 1  # temporarily rejected: no setpoint stream yet
        if f["command"] == mav.MAV_CMD_COMPONENT_ARM_DISARM:
            if f["param1"] > 0.5 and not self.offboard:
                return 1
            self.armed = f["param1"] > 0.5
            return 0
        if f["command"] == mav.MAV_CMD_NAV_LAND:
            self._sp = Setpoint(self.t, 1, Vec3(self.drone.pos.x, self.drone.pos.y, 0.0), 2.0)
            return 0
        return 3  # unsupported

    def _due(self, key: str, period: float) -> bool:
        if self.t + 1e-9 >= self._next[key]:
            self._next[key] = max(self._next[key] + period, self.t)
            return True
        return False

    def _stream(self) -> None:
        d, ms = self.drone, int(self.t * 1000) & 0xFFFFFFFF
        if self._due("hb", 1.0):
            armed = mav.MAV_MODE_FLAG_SAFETY_ARMED if self.armed else 0
            base = mav.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED | armed
            mode = (mav.PX4_MAIN_MODE_OFFBOARD if self.offboard else 3) << 16  # 3 = POSCTL
            self.link.send(
                "HEARTBEAT",
                custom_mode=mode,
                type=2,
                autopilot=12,
                base_mode=base,
                system_status=4,
                mavlink_version=3,
            )
        if self._due("att", 0.02):
            r = _attitude(d)
            roll, pitch, yaw = (
                math.atan2(r[2][1], r[2][2]),
                -math.asin(max(-1, min(1, r[2][0]))),
                math.atan2(r[1][0], r[0][0]),
            )
            self.link.send("ATTITUDE", time_boot_ms=ms, roll=roll, pitch=pitch, yaw=yaw)
            a = d.accel if self.armed else Vec3()
            a_ned = (a.y, a.x, -a.z - G)  # specific force = acceleration - gravity (NED, gravity +z)
            fb = [sum(r[k][i] * a_ned[k] for k in range(3)) + self.rng.gauss(0, 0.03) for i in range(3)]
            self.link.send(
                "HIGHRES_IMU",
                time_usec=int(self.t * 1e6),
                xacc=fb[0],
                yacc=fb[1],
                zacc=fb[2],
                fields_updated=0x07,
            )
        if self._due("pos", 1 / 30):
            self.link.send(
                "LOCAL_POSITION_NED",
                time_boot_ms=ms,
                x=d.pos.y,
                y=d.pos.x,
                z=-d.pos.z,
                vx=d.vel.y,
                vy=d.vel.x,
                vz=-d.vel.z,
            )
        if self._due("gps", 0.2):
            g = self.rng.gauss
            lat = HOME_LAT + math.degrees((d.pos.y + g(0, 0.8)) / EARTH_R)
            east_r = EARTH_R * math.cos(math.radians(HOME_LAT))
            lon = HOME_LON + math.degrees((d.pos.x + g(0, 0.8)) / east_r)
            self.link.send(
                "GPS_RAW_INT",
                time_usec=int(self.t * 1e6),
                lat=round(lat * 1e7),
                lon=round(lon * 1e7),
                alt=round((HOME_ALT + d.pos.z) * 1000),
                eph=80,
                epv=120,
                fix_type=3,
                satellites_visible=14,
            )

    def close(self) -> None:
        self.link.close()
