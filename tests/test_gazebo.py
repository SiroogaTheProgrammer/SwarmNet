"""PX4 + Gazebo pieces that run without Docker: world generation, the in-container forwarder's
parser, and the link that turns Gazebo odometry and camera frames into SwarmNet inputs.

With the container running (tools/gz_sitl.sh start), SWARMNET_GZ=1 also flies on it."""

from __future__ import annotations

import base64
import json
import math
import os
import socket
import struct
import sys
import time
import zlib
from pathlib import Path

import pytest

from swarmnet.backbone.platform import Bus, SimClock
from swarmnet.contracts import SENSOR_VIO

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))
import gz_forward  # noqa: E402

sys.path.remove(str(ROOT / "tools"))

IMAGE_TEXT = '''header {
  stamp {
    sec: 17
    nsec: 500000000
  }
  data {
    key: "frame_id"
    value: "cam"
  }
}
width: 4
height: 2
step: 4
data: "}}{{\\001\\002ab"
pixel_format_type: L_INT8
header {
  stamp {
    sec: 18
  }
}
width: 4
height: 2
data: "abcdefgh"
'''


class _Proc:
    def __init__(self, text: str) -> None:
        self.stdout = iter(text.splitlines(keepends=True))


def test_forwarder_splits_messages_even_with_braces_inside_image_bytes() -> None:
    blocks = list(gz_forward._blocks(_Proc(IMAGE_TEXT)))
    assert len(blocks) == 2
    assert gz_forward._stamp(blocks[0]) == pytest.approx(17.5) and gz_forward._stamp(blocks[1]) == 18.0


def test_forwarder_parses_odometry_with_omitted_zero_fields() -> None:
    text = '''header {
  stamp {
    sec: 3
  }
}
pose {
  position {
    x: 1.5
    z: -0.25
  }
  orientation {
    z: 0.7071
    w: 0.7071
  }
}
'''
    (block,) = gz_forward._blocks(_Proc(text))
    assert gz_forward._vector(block, "position", "xyz") == [1.5, 0.0, -0.25]
    assert gz_forward._vector(block, "orientation", "xyzw") == [0.0, 0.0, 0.7071, 0.7071]


def test_world_generator_writes_a_valid_texture_and_reference_map(tmp_path) -> None:
    from swarmnet.sim import gz_world
    meta = gz_world.generate(tmp_path)
    png = (tmp_path / "models/swarmnet_terrain/materials/textures/terrain.png").read_bytes()
    assert png[:8] == b"\x89PNG\r\n\x1a\n"
    w, h = struct.unpack(">II", png[16:24])
    n = int(gz_world.SIZE_M / gz_world.RES_M)
    assert (w, h) == (n, n) and len(meta["data"]) == n and len(meta["data"][0]) == n
    assert zlib.crc32(png[12:29]) & 0xFFFFFFFF == struct.unpack(">I", png[29:33])[0]
    for name in ("worlds/swarmnet.sdf", "models/swarmnet_x500_down/model.sdf"):
        assert "swarmnet" in (tmp_path / name).read_text(encoding="utf-8")


class _Node:
    def __init__(self) -> None:
        self.bus = Bus()
        self.calls = []

    def on_camera(self, rows, stamp, **kw) -> None:
        self.calls.append((rows, kw))


def _send(port: int, msg: dict) -> None:
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.sendto(json.dumps(msg).encode(), ("127.0.0.1", port))
    s.close()


def _quat(roll: float, pitch: float, yaw: float) -> list[float]:
    cr, sr, cp, sp = math.cos(roll / 2), math.sin(roll / 2), math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    return [sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy, cr * cp * sy - sr * sp * cy,
            cr * cp * cy + sr * sp * sy]


def test_link_turns_odometry_into_vio_and_corrects_camera_tilt() -> None:
    from swarmnet.sim.gz_link import GzLink, quat_to_euler
    node, clock = _Node(), SimClock()
    vio = []
    node.bus.subscribe(SENSOR_VIO, vio.append)
    link = GzLink(node, listen=("127.0.0.1", 0), vio_sigma=0.0, vio_scale_error=0.0)
    port = link.sock.getsockname()[1]
    q = _quat(0.0, math.radians(10), math.radians(90))  # nose 10 deg down, heading north
    assert quat_to_euler(q)[1] == pytest.approx(math.radians(10))
    for i, x in enumerate((0.0, 1.0)):
        _send(port, {"kind": "odom", "t": i, "p": [x, 0.0, 40.0], "q": q})
        time.sleep(0.05)
        clock.advance(0.05)
        link.poll(clock.now())
    assert vio and vio[-1].delta.x == pytest.approx(1.0)
    data = base64.b64encode(bytes(range(16))).decode()
    _send(port, {"kind": "image", "t": 2.0, "w": 4, "h": 4, "data": data})
    time.sleep(0.05)
    link.poll(clock.now())
    rows, kw = node.calls[-1]
    assert rows[0][0] == pytest.approx(12 / 255)  # flipped: SwarmNet row 0 is the bottom of the frame
    off = kw["ground_offset"]
    # nose down while heading north: the optical axis hits the ground south of the drone
    assert off.y == pytest.approx(-40 * math.tan(math.radians(10)), abs=0.05) and abs(off.x) < 0.05
    link.close()


@pytest.mark.skipif(os.environ.get("SWARMNET_GZ") != "1", reason="needs tools/gz_sitl.sh start")
def test_flies_on_px4_gazebo_with_camera_map_matching() -> None:
    from swarmnet.sim.px4_run import run
    r = run(150.0, fake=False, listen=("127.0.0.1", 14540), altitude=40.0, gazebo=True)
    assert r.armed and r.camera_frames > 50 and len(r.mapmatch_errors) > 20
    assert sorted(r.mapmatch_errors)[len(r.mapmatch_errors) // 2] < 5.0

