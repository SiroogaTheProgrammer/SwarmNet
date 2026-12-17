"""PX4 bridge: MAVLink against frames captured from real PX4 SITL, and a full flight against the stand-in.

Set SWARMNET_PX4=1 with PX4 SITL running (tools/px4_sitl.sh start) to also fly on real PX4.
"""

from __future__ import annotations

import json
import os
from pathlib import Path

import pytest

from swarmnet.backbone.drivers import mavlink as mav
from swarmnet.backbone.drivers.px4 import euler_to_matrix
from swarmnet.sim.px4_run import run

FRAMES = json.loads((Path(__file__).with_name("px4_frames.json")).read_text(encoding="utf-8"))


def test_decodes_frames_from_real_px4() -> None:
    for name, hexframe in FRAMES.items():
        msgs, rest, bad = mav.decode_stream(bytes.fromhex(hexframe))
        assert bad == 0 and rest == b"" and [m[0] for m in msgs] == [name]
    hb = mav.decode_stream(bytes.fromhex(FRAMES["HEARTBEAT"]))[0][0][2]
    assert hb["autopilot"] == 12 and hb["type"] == 2  # PX4, quadrotor
    gps = mav.decode_stream(bytes.fromhex(FRAMES["GPS_RAW_INT"]))[0][0][2]
    assert abs(gps["lat"] * 1e-7 - 45.4675) < 0.01 and abs(gps["lon"] * 1e-7 + 73.7564) < 0.01  # SIH home
    assert gps["fix_type"] >= 3 and gps["satellites_visible"] >= 6


def test_encoder_reproduces_a_real_px4_frame_byte_for_byte() -> None:
    raw = bytes.fromhex(FRAMES["HEARTBEAT"])
    _name, sysid, fields = mav.decode_stream(raw)[0][0]
    assert mav.encode("HEARTBEAT", fields, raw[4], sysid, raw[6]) == raw


def test_corrupted_frame_is_rejected_and_parser_resyncs() -> None:
    good = bytes.fromhex(FRAMES["ATTITUDE"])
    bad = bytearray(good)
    bad[15] ^= 0xFF
    msgs, _rest, n_bad = mav.decode_stream(bytes(bad) + good)
    assert n_bad == 1 and [m[0] for m in msgs] == ["ATTITUDE"]


def test_attitude_matrix_is_a_rotation() -> None:
    r = euler_to_matrix(0.1, -0.2, 2.0)
    for i in range(3):
        for j in range(3):
            dot = sum(r[k][i] * r[k][j] for k in range(3))
            assert dot == pytest.approx(1.0 if i == j else 0.0, abs=1e-9)


def test_backbone_flies_a_survey_through_the_bridge() -> None:
    r = run(90.0, fake=True, listen=("127.0.0.1", 0))
    assert r.connected and r.offboard and r.armed
    assert 24 < r.max_altitude < 27
    assert r.waypoints_reached >= 5
    assert sorted(r.nav_errors)[len(r.nav_errors) // 2] < 2.0


@pytest.mark.skipif(os.environ.get("SWARMNET_PX4") != "1", reason="needs PX4 SITL: tools/px4_sitl.sh start")
def test_flies_on_real_px4_sitl() -> None:
    r = run(90.0, fake=False, listen=("127.0.0.1", 14540))
    assert r.armed and r.max_altitude > 20 and r.waypoints_reached >= 3
