"""Gazebo sensors -> one SwarmNet drone: downward camera frames and independent odometry.

``tools/gz_forward.py`` (inside the PX4 simulation container) sends Gazebo's
camera frames and ground-truth odometry as UDP JSON. This link turns them into
what a real vehicle's drivers would provide:

  * **VIO**: displacement of the ground-truth pose with a scale error (0.5 %)
    and white noise, published on ``sensors/vio``. Unlike PX4's own estimate it
    never sees GNSS, so the integrity monitor has its independent reference;
  * **camera**: each frame goes to ``DroneNode.on_camera`` with the heading
    (true yaw plus a compass bias), the height above the flat terrain, the
    pixel angle, and the ground offset of the body-fixed camera's optical axis
    (height x tan(tilt) from the attitude).
"""

from __future__ import annotations

import base64
import json
import math
import random
import socket
from collections import deque

from swarmnet.contracts import SENSOR_VIO, Vec3, VioDelta


def quat_to_euler(q: list[float]) -> tuple[float, float, float]:
    """ENU/FLU quaternion (x, y, z, w) -> roll, pitch, yaw (yaw counter-clockwise from east)."""
    x, y, z, w = q
    roll = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    pitch = math.asin(max(-1.0, min(1.0, 2 * (w * y - z * x))))
    yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    return roll, pitch, yaw


class GzLink:
    def __init__(
        self,
        node,
        listen: tuple[str, int] = ("127.0.0.1", 14600),
        camera_hfov: float = 1.2,
        origin: Vec3 | None = None,
        vio_sigma: float = 0.02,
        vio_scale_error: float = 0.005,
        seed: int = 3,
    ) -> None:
        self.node, self.hfov, self.origin = node, camera_hfov, origin or Vec3()
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setblocking(False)
        self.sock.bind(listen)
        self.vio_sigma, self.k = vio_sigma, 1.0 + vio_scale_error
        self.rng = random.Random(seed)
        self.compass_bias = self.rng.gauss(0, math.radians(1.0))
        self.truth: Vec3 | None = None
        self.attitude = (0.0, 0.0, 0.0)
        self._last: tuple[float, Vec3] | None = None
        self._history: deque[tuple[float, Vec3, tuple[float, float, float]]] = deque(maxlen=200)  # gz time
        self.frames = self.odoms = 0

    def poll(self, now: float) -> None:
        while True:
            try:
                data, _ = self.sock.recvfrom(65535)
            except (BlockingIOError, InterruptedError):
                return
            msg = json.loads(data)
            if msg["kind"] == "odom":
                self._odom(now, msg)
            elif msg["kind"] == "image" and self.truth is not None:
                self._image(now, msg)

    def _odom(self, now: float, m: dict) -> None:
        p = Vec3(self.origin.x + m["p"][0], self.origin.y + m["p"][1], m["p"][2])
        self.truth, self.attitude = p, quat_to_euler(m["q"])
        self._history.append((m["t"], p, self.attitude))
        self.odoms += 1
        if self._last is not None and now > self._last[0]:
            t0, p0 = self._last
            d, g, k = p - p0, self.rng.gauss, self.k
            s = self.vio_sigma
            delta = Vec3(d.x * k + g(0, s), d.y * k + g(0, s), d.z * k + g(0, s))
            self.node.bus.publish(SENSOR_VIO, VioDelta(now, now - t0, delta, self.vio_sigma))
        self._last = (now, p)

    def _image(self, now: float, m: dict) -> None:
        w, h = m["w"], m["h"]
        raw = base64.b64decode(m["data"])
        rows = [[raw[r * w + c] / 255.0 for c in range(w)] for r in range(h)]
        rows.reverse()  # camera rows come top first; SwarmNet images are row 0 = bottom
        # the pose when the frame was taken (Gazebo time), and how far the drone moved since
        _, p_cap, (roll, pitch, yaw) = min(self._history, key=lambda h: abs(h[0] - m["t"]))
        moved = self.truth - p_cap
        height = max(p_cap.z, 1.0)
        # body-fixed camera looking down: tilt moves the optical axis on the ground
        # (FLU, ZYX): pitch > 0 is nose down, so the axis meets the ground behind; roll > 0 lifts the
        # left side, so it meets the ground to the left
        fwd = -height * math.tan(pitch)
        left = height * math.tan(roll)
        cy, sy = math.cos(yaw), math.sin(yaw)
        # ground_offset: where the matched point is relative to the drone *now* = tilt offset at
        # capture minus the motion since (the fix is shifted back by it)
        off = Vec3(fwd * cy - left * sy - moved.x, fwd * sy + left * cy - moved.y, 0.0)
        heading = yaw + self.compass_bias + self.rng.gauss(0, math.radians(0.5))
        self.node.on_camera(
            rows,
            now,
            heading_rad=heading,
            height_m=height + self.rng.gauss(0, 0.3),
            ifov_rad=self.hfov / w,
            heading_sigma_rad=math.radians(1.2),
            ground_offset=off,
        )
        self.frames += 1

    def close(self) -> None:
        self.sock.close()
