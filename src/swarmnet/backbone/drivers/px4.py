"""PX4 bridge: one drone's backbone <-> a PX4 autopilot over MAVLink (UDP).

Downlink (PX4 -> bus):
  * ``HIGHRES_IMU`` + ``ATTITUDE`` -> ``sensors/imu``: body specific force rotated to
    NED with the autopilot's attitude, gravity added back, converted to ENU;
  * ``GPS_RAW_INT`` -> ``sensors/gnss`` (local ENU around the first fix);
  * ``LOCAL_POSITION_NED`` -> ``sensors/vio`` (displacement between samples).

Uplink (bus -> PX4): ``nav/setpoint`` -> ``SET_POSITION_TARGET_LOCAL_NED`` in
offboard mode, streamed at ``setpoint_hz`` (PX4 leaves offboard if the stream
stops). Before the first setpoint it holds the current position.

Arming sequence (as PX4 requires): stream setpoints for a second, request
OFFBOARD mode, then arm; both requests repeat until a HEARTBEAT confirms them.

Frames: SwarmNet uses ENU (x east, y north, z up) relative to the drone's home
``origin``; PX4's local frame is NED relative to its own EKF origin (the takeoff
point). ``ned = (y - oy, x - ox, -z)``.

Honest limits: PX4 SITL has no camera odometry, so ``sensors/vio`` here comes
from PX4's own local position estimate, which already fuses GNSS. The GNSS
integrity monitor therefore cannot be demonstrated against PX4 alone; a real VIO
module (or a simulated camera) must provide that topic on a vehicle. No MAVLink
message signing (keep the autopilot link on board).
"""

from __future__ import annotations

import math
import socket
from dataclasses import dataclass

from swarmnet.contracts import (
    NAV_SETPOINT,
    SENSOR_GNSS,
    SENSOR_IMU,
    SENSOR_VIO,
    GnssFix,
    ImuSample,
    Setpoint,
    Vec3,
    VioDelta,
)

from ..platform import Bus, Clock
from . import mavlink as mav

EARTH_R = 6_378_137.0
G = 9.80665


class UdpLink:
    """MAVLink over UDP. ``listen`` binds a local port (PX4 SITL talks to 14540) and
    answers whoever spoke last; ``connect`` sends to a known address."""

    def __init__(
        self,
        listen: tuple[str, int] | None = None,
        connect: tuple[str, int] | None = None,
        sysid: int = 245,
        compid: int = 191,
    ) -> None:
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setblocking(False)
        self.sock.bind(listen or ("127.0.0.1", 0))
        self.remote = connect
        self.sysid, self.compid, self._seq = sysid, compid, 0
        self._buf = b""
        self.bad_frames = 0
        self.received = 0

    @property
    def address(self) -> tuple[str, int]:
        return self.sock.getsockname()

    def send(self, name: str, **fields) -> None:
        if self.remote is None:
            return
        self._seq += 1
        self.sock.sendto(mav.encode(name, fields, self._seq, self.sysid, self.compid), self.remote)

    def poll(self) -> list[tuple[str, int, dict]]:
        out = []
        while True:
            try:
                data, addr = self.sock.recvfrom(65535)
            except (BlockingIOError, InterruptedError):
                break
            if self.remote is None or addr != self.remote:
                self.remote = addr  # SITL: reply to whoever is talking to us
            msgs, self._buf, bad = mav.decode_stream(self._buf + data)
            self.bad_frames += bad
            self.received += len(msgs)
            out += msgs
        return out

    def close(self) -> None:
        self.sock.close()


def euler_to_matrix(roll: float, pitch: float, yaw: float) -> list[list[float]]:
    """Body (FRD) -> NED rotation, aerospace ZYX convention (as in MAVLink ATTITUDE)."""
    cr, sr, cp, sp, cy, sy = (
        math.cos(roll),
        math.sin(roll),
        math.cos(pitch),
        math.sin(pitch),
        math.cos(yaw),
        math.sin(yaw),
    )
    return [
        [cp * cy, sr * sp * cy - cr * sy, cr * sp * cy + sr * sy],
        [cp * sy, sr * sp * sy + cr * cy, cr * sp * sy - sr * cy],
        [-sp, sr * cp, cr * cp],
    ]


@dataclass
class BridgeStatus:
    connected: bool = False
    armed: bool = False
    offboard: bool = False
    gnss_fix: bool = False
    acks: dict | None = None
    texts: list | None = None


class Px4Bridge:
    def __init__(
        self,
        bus: Bus,
        clock: Clock,
        node_id: int,
        link: UdpLink,
        origin: Vec3,
        setpoint_hz: float = 20.0,
        imu_sigma: float = 0.05,
        vio_sigma: float = 0.05,
        gnss_cn0_dbhz: float = 40.0,
        auto_arm: bool = True,
        params: dict[str, float] | None = None,
        publish_vio: bool = True,
    ) -> None:
        self.bus, self.clock, self.node_id, self.link = bus, clock, node_id, link
        self.origin = origin
        self.setpoint_period = 1.0 / setpoint_hz
        self.imu_sigma, self.vio_sigma, self.cn0 = imu_sigma, vio_sigma, gnss_cn0_dbhz
        self.auto_arm = auto_arm
        self.publish_vio = publish_vio  # False when a real (independent) odometry source is present
        self.params = dict(params or {})
        self.status = BridgeStatus(acks={}, texts=[])
        self.target: tuple[int, int] = (1, 1)
        self._setpoint: Setpoint | None = None
        self._attitude: tuple[float, float, float] | None = None
        self._last_local: tuple[float, Vec3] | None = None
        self._geo0: tuple[float, float, float] | None = None
        self._first_hb_t: float | None = None
        self._last_sp_t = -1e9
        self._last_req_t = -1e9
        self._params_sent = False
        self.position: Vec3 | None = None  # PX4's own local estimate, in SwarmNet ENU
        bus.subscribe(NAV_SETPOINT, self._on_setpoint)

    # ------------------------------------------------------------------ bus side
    def _on_setpoint(self, sp: Setpoint) -> None:
        if sp.node_id == self.node_id:
            self._setpoint = sp

    def to_ned(self, p: Vec3) -> tuple[float, float, float]:
        return p.y - self.origin.y, p.x - self.origin.x, -p.z

    def from_ned(self, n: float, e: float, d: float) -> Vec3:
        return Vec3(self.origin.x + e, self.origin.y + n, -d)

    # ------------------------------------------------------------------ loop
    def step(self) -> None:
        now = self.clock.now()
        for name, sysid, f in self.link.poll():
            getattr(self, f"_rx_{name.lower()}", lambda *_: None)(now, sysid, f)
        if not self.status.connected:
            return
        if not self._params_sent and self.params:
            for pid, value in self.params.items():
                is_int = float(value).is_integer() and not pid.endswith("_F")
                self.link.send(
                    "PARAM_SET",
                    param_value=_param_bits(value) if is_int else float(value),
                    target_system=self.target[0],
                    target_component=self.target[1],
                    param_id=pid.encode(),
                    param_type=mav.MAV_PARAM_TYPE_INT32 if is_int else mav.MAV_PARAM_TYPE_REAL32,
                )
            self._params_sent = True
        if now - self._last_sp_t >= self.setpoint_period - 1e-9:
            self._last_sp_t = now
            self._send_setpoint(now)
        if self.auto_arm and now - self._first_hb_t > 1.0 and now - self._last_req_t >= 1.0:
            self._last_req_t = now
            if not self.status.offboard:
                self.command(
                    mav.MAV_CMD_DO_SET_MODE, mav.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, mav.PX4_MAIN_MODE_OFFBOARD
                )
            elif not self.status.armed:
                self.command(mav.MAV_CMD_COMPONENT_ARM_DISARM, 1.0)

    def command(self, cmd: int, *params: float) -> None:
        p = list(params) + [0.0] * (7 - len(params))
        self.link.send(
            "COMMAND_LONG",
            **{f"param{i + 1}": float(v) for i, v in enumerate(p)},
            command=cmd,
            target_system=self.target[0],
            target_component=self.target[1],
            confirmation=0,
        )

    def land(self) -> None:
        self.auto_arm = False
        self.command(mav.MAV_CMD_NAV_LAND)

    def _send_setpoint(self, now: float) -> None:
        if self._setpoint is not None:
            n, e, d = self.to_ned(self._setpoint.position)
        elif self.position is not None:
            n, e, d = self.to_ned(self.position)  # hold where we are until guidance speaks
        else:
            return
        self.link.send(
            "SET_POSITION_TARGET_LOCAL_NED",
            time_boot_ms=int(now * 1000) & 0xFFFFFFFF,
            x=n,
            y=e,
            z=d,
            type_mask=mav.POSITION_ONLY_MASK,
            target_system=self.target[0],
            target_component=self.target[1],
            coordinate_frame=mav.MAV_FRAME_LOCAL_NED,
        )

    # ------------------------------------------------------------------ receive handlers
    def _rx_heartbeat(self, now: float, sysid: int, f: dict) -> None:
        if f["type"] in (6, 18):  # GCS / onboard computer: not the autopilot
            return
        self.target = (sysid, 1)
        if not self.status.connected:
            self.status.connected = True
            self._first_hb_t = now
        self.status.armed = bool(f["base_mode"] & mav.MAV_MODE_FLAG_SAFETY_ARMED)
        self.status.offboard = ((f["custom_mode"] >> 16) & 0xFF) == mav.PX4_MAIN_MODE_OFFBOARD

    def _rx_command_ack(self, now: float, sysid: int, f: dict) -> None:
        self.status.acks[f["command"]] = f["result"]

    def _rx_statustext(self, now: float, sysid: int, f: dict) -> None:
        self.status.texts.append(f["text"].rstrip(b"\0").decode(errors="replace"))

    def _rx_attitude(self, now: float, sysid: int, f: dict) -> None:
        self._attitude = (f["roll"], f["pitch"], f["yaw"])

    def _rx_highres_imu(self, now: float, sysid: int, f: dict) -> None:
        if self._attitude is None:
            return
        r = euler_to_matrix(*self._attitude)
        fb = (f["xacc"], f["yacc"], f["zacc"])
        a_ned = [sum(r[i][k] * fb[k] for k in range(3)) for i in range(3)]
        a_ned[2] += G  # specific force -> kinematic acceleration
        self.bus.publish(SENSOR_IMU, ImuSample(now, Vec3(a_ned[1], a_ned[0], -a_ned[2]), self.imu_sigma))

    def _rx_local_position_ned(self, now: float, sysid: int, f: dict) -> None:
        p = self.from_ned(f["x"], f["y"], f["z"])
        self.position = p
        if self._last_local is not None and self.publish_vio:
            t0, p0 = self._last_local
            if now > t0:
                self.bus.publish(SENSOR_VIO, VioDelta(now, now - t0, p - p0, self.vio_sigma))
        self._last_local = (now, p)

    def _rx_gps_raw_int(self, now: float, sysid: int, f: dict) -> None:
        self.status.gnss_fix = f["fix_type"] >= 3
        if not self.status.gnss_fix:
            return
        lat, lon, alt = f["lat"] * 1e-7, f["lon"] * 1e-7, f["alt"] * 1e-3
        if self._geo0 is None:
            self._geo0 = (lat, lon, alt)
        lat0, lon0, alt0 = self._geo0
        e = math.radians(lon - lon0) * EARTH_R * math.cos(math.radians(lat0))
        n = math.radians(lat - lat0) * EARTH_R
        sigma_h = max(0.5, f["eph"] / 100.0) if f["eph"] != 0xFFFF else 5.0
        sigma_v = max(1.0, f["epv"] / 100.0) if f["epv"] != 0xFFFF else 8.0
        self.bus.publish(
            SENSOR_GNSS,
            GnssFix(
                now,
                Vec3(self.origin.x + e, self.origin.y + n, alt - alt0),
                sigma_h,
                sigma_v,
                f["satellites_visible"],
                self.cn0,
            ),
        )


def _param_bits(value: float) -> float:
    """PX4 sends INT32 parameters as their raw bits inside the float field."""
    import struct

    return struct.unpack("<f", struct.pack("<i", int(value)))[0]
