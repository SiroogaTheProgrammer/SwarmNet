"""Minimal MAVLink v2 codec (standard library only) for the messages the PX4 bridge needs.

Frame: ``0xFD | len | incompat | compat | seq | sysid | compid | msgid(3, LE) | payload | crc(2, LE)``.
The checksum is CRC-16/MCRF4XX over everything after the start byte plus the
message's ``CRC_EXTRA`` byte (a hash of its definition, so both ends agree on
the layout). Payload fields are little-endian and ordered by type size, largest
first; MAVLink 2 trims trailing zero bytes, so short payloads are zero-padded
before unpacking and longer ones (extension fields) are cut.

Signing (MAVLink 2 message signing) is not implemented: on a real vehicle the
companion computer talks to the autopilot over a local serial/UDP link that
should not be exposed beyond the airframe.
"""

from __future__ import annotations

import struct
from dataclasses import dataclass

STX = 0xFD


@dataclass(frozen=True)
class MsgDef:
    msg_id: int
    fmt: str
    fields: tuple[str, ...]
    crc_extra: int

    @property
    def size(self) -> int:
        return struct.calcsize(self.fmt)


def _d(msg_id: int, fmt: str, fields: str, crc_extra: int) -> MsgDef:
    return MsgDef(msg_id, "<" + fmt, tuple(fields.split()), crc_extra)


MESSAGES: dict[str, MsgDef] = {
    "HEARTBEAT": _d(0, "IBBBBB", "custom_mode type autopilot base_mode system_status mavlink_version", 50),
    "SYS_STATUS": _d(
        1,
        "IIIHHhHHHHHHb",
        "present enabled health load voltage_battery current_battery "
        "drop_rate_comm errors_comm errors_count1 errors_count2 errors_count3 errors_count4 "
        "battery_remaining",
        124,
    ),
    "PARAM_SET": _d(23, "fBB16sB", "param_value target_system target_component param_id param_type", 168),
    "GPS_RAW_INT": _d(
        24, "QiiiHHHHBB", "time_usec lat lon alt eph epv vel cog fix_type satellites_visible", 24
    ),
    "ATTITUDE": _d(30, "Iffffff", "time_boot_ms roll pitch yaw rollspeed pitchspeed yawspeed", 39),
    "LOCAL_POSITION_NED": _d(32, "Iffffff", "time_boot_ms x y z vx vy vz", 185),
    "COMMAND_LONG": _d(
        76,
        "fffffffHBBB",
        "param1 param2 param3 param4 param5 param6 param7 command "
        "target_system target_component confirmation",
        152,
    ),
    "COMMAND_ACK": _d(77, "HB", "command result", 143),
    "SET_POSITION_TARGET_LOCAL_NED": _d(
        84,
        "IfffffffffffHBBB",
        "time_boot_ms x y z vx vy vz afx afy afz yaw "
        "yaw_rate type_mask target_system target_component coordinate_frame",
        143,
    ),
    "HIGHRES_IMU": _d(
        105,
        "QfffffffffffffH",
        "time_usec xacc yacc zacc xgyro ygyro zgyro xmag ymag zmag "
        "abs_pressure diff_pressure pressure_alt temperature fields_updated",
        93,
    ),
    "STATUSTEXT": _d(253, "B50s", "severity text", 83),
}
BY_ID = {d.msg_id: (name, d) for name, d in MESSAGES.items()}

# commands, modes, masks used by the bridge
MAV_CMD_DO_SET_MODE = 176
MAV_CMD_COMPONENT_ARM_DISARM = 400
MAV_CMD_NAV_LAND = 21
MAV_MODE_FLAG_CUSTOM_MODE_ENABLED = 1
MAV_MODE_FLAG_SAFETY_ARMED = 128
PX4_MAIN_MODE_OFFBOARD = 6
MAV_FRAME_LOCAL_NED = 1
MAV_PARAM_TYPE_INT32 = 6
MAV_PARAM_TYPE_REAL32 = 9
POSITION_ONLY_MASK = 0x0DF8  # ignore velocity, acceleration, yaw, yaw rate


def crc16(data: bytes, crc: int = 0xFFFF) -> int:
    for b in data:
        tmp = (b ^ crc) & 0xFF
        tmp = (tmp ^ (tmp << 4)) & 0xFF
        crc = ((crc >> 8) ^ (tmp << 8) ^ (tmp << 3) ^ (tmp >> 4)) & 0xFFFF
    return crc


def encode(name: str, fields: dict, seq: int, sysid: int, compid: int) -> bytes:
    d = MESSAGES[name]
    payload = struct.pack(d.fmt, *(fields.get(f, 0) for f in d.fields)).rstrip(b"\0") or b"\0"
    header = struct.pack(
        "<BBBBBBBHB", STX, len(payload), 0, 0, seq & 0xFF, sysid, compid, d.msg_id & 0xFFFF, d.msg_id >> 16
    )
    crc = crc16(header[1:] + payload + bytes([d.crc_extra]))
    return header + payload + struct.pack("<H", crc)


def decode_stream(buf: bytes) -> tuple[list[tuple[str, int, dict]], bytes, int]:
    """Parse as many frames as ``buf`` holds: ([(name, sysid, fields)], leftover bytes, bad frames)."""
    out, bad, i = [], 0, 0
    while True:
        j = buf.find(bytes([STX]), i)
        if j < 0:
            return out, b"", bad
        if len(buf) - j < 12:
            return out, buf[j:], bad
        n, incompat = buf[j + 1], buf[j + 2]
        total = 10 + n + 2 + (13 if incompat & 0x01 else 0)
        if len(buf) - j < total:
            return out, buf[j:], bad
        sysid = buf[j + 5]
        msg_id = buf[j + 7] | buf[j + 8] << 8 | buf[j + 9] << 16
        known = BY_ID.get(msg_id)
        if known is None:
            i = j + total  # a message we do not handle: skip it whole
            continue
        name, d = known
        payload = buf[j + 10 : j + 10 + n]
        (crc,) = struct.unpack_from("<H", buf, j + 10 + n)
        if crc16(buf[j + 1 : j + 10 + n] + bytes([d.crc_extra])) != crc:
            bad += 1
            i = j + 1  # resynchronise on the next start byte
            continue
        payload = (payload + bytes(d.size))[: d.size]
        out.append((name, sysid, dict(zip(d.fields, struct.unpack(d.fmt, payload), strict=True))))
        i = j + total
