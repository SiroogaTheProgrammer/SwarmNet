"""Electro-optical world for small-UAV detection: birds, appearance, chips and full frames.

Objects live in the world, not per drone, so one bird can be seen by several
drones at once - exactly the case that produces false triangulated tracks.

  * **Intruder drones** (0.6 m span) fly their waypoints. Seen from far away
    they are compact dark blobs whose apparent size falls with range; their
    projected area is steady from frame to frame.
  * **Birds** (0.3-1 m span) are spawned near drones, fly erratically (heading
    random walk) and flap at 3-8 Hz. Flapping changes both their projected area
    (so the integrated signal flickers even when they are smaller than a pixel)
    and their aspect ratio. Frames at 1-2 Hz sample the wing beat at effectively
    random phase.
  * **Rendering**: a blob is a Gaussian with the optics blur (1.5 px FWHM) added
    in quadrature; its peak contrast falls once it is near the blur size. Sky is
    a gradient plus world-fixed clouds plus sensor noise (sigma 0.015).

Two sensor outputs:

  * ``render_chip``: a 15x15 window around a known object (the fast path:
    the simulator hands out candidate windows);
  * ``SkyRing.render``: the full 360-degree frame of a ring of sky cameras
    (0.5 mrad pixels, a horizon band from -1 to +5 degrees: 12566 x 209 pixels),
    world-aligned (de-rotated with the drone's heading, including its compass
    error), 8-bit. The detector must find the objects itself. Uses numpy.
"""

from __future__ import annotations

import math
import random
from dataclasses import dataclass

from swarmnet.contracts import Vec3

DRONE_SPAN_M = 0.6
PSF_FWHM_PX = 1.5
SKY_NOISE = 0.015


@dataclass
class Appearance:
    bearing: float  # ENU azimuth [rad]
    elevation: float
    range_m: float
    size_px: float  # geometric-mean blob size in pixels
    aspect: float
    angle: float
    contrast: float


@dataclass
class Bird:
    pos: Vec3
    heading: float
    speed: float
    span: float
    contrast: float
    wing_hz: float
    phase0: float
    life: float

    def appearance(self, sensor: Vec3, t: float, ifov: float) -> Appearance:
        d = self.pos - sensor
        r = max(d.norm(), 1.0)
        s = abs(math.sin(2 * math.pi * self.wing_hz * t + self.phase0))
        area = 0.3 + 0.7 * s  # wings spread vs folded
        return Appearance(
            math.atan2(d.y, d.x),
            math.atan2(d.z, max(1.0, d.norm_h())),
            r,
            self.span * math.sqrt(area) / (r * ifov),
            1.0 + 2.2 * s,
            0.15 * math.sin(t),
            self.contrast,
        )


def drone_appearance(
    pos: Vec3, sensor: Vec3, ifov: float, aspect: float = 1.1, angle: float = 0.3, contrast: float = 0.25
) -> Appearance:
    d = pos - sensor
    r = max(d.norm(), 1.0)
    return Appearance(
        math.atan2(d.y, d.x),
        math.atan2(d.z, max(1.0, d.norm_h())),
        r,
        DRONE_SPAN_M / (r * ifov),
        aspect,
        angle,
        contrast,
    )


class BirdField:
    """Birds shared by the whole world, spawned around the drones."""

    def __init__(self, seed: int, rate_per_s: float = 0.2, max_birds: int = 12) -> None:
        self.rng = random.Random(seed * 17 + 11)
        self.rate, self.max_birds = rate_per_s, max_birds
        self.birds: list[Bird] = []

    def step(self, dt: float, near: list[Vec3]) -> None:
        rng = self.rng
        if near and len(self.birds) < self.max_birds and rng.random() < self.rate * dt:
            c = near[rng.randrange(len(near))]
            a, r = rng.uniform(-math.pi, math.pi), rng.uniform(40, 400)
            pos = Vec3(c.x + r * math.cos(a), c.y + r * math.sin(a), c.z + rng.uniform(-15, 25))
            self.birds.append(
                Bird(
                    pos,
                    rng.uniform(-math.pi, math.pi),
                    rng.uniform(6, 14),
                    rng.uniform(0.3, 1.0),
                    rng.uniform(0.15, 0.3),
                    rng.uniform(3, 8),
                    rng.uniform(0, 6.28),
                    rng.uniform(10, 60),
                )
            )
        for b in self.birds:
            b.heading += rng.gauss(0, math.radians(25) * math.sqrt(dt))  # erratic flight
            b.pos = Vec3(
                b.pos.x + b.speed * math.cos(b.heading) * dt,
                b.pos.y + b.speed * math.sin(b.heading) * dt,
                b.pos.z + rng.gauss(0, 0.5) * math.sqrt(dt),
            )
            b.life -= dt
        self.birds = [b for b in self.birds if b.life > 0]


_BANK_RNG = random.Random(4242)
_NOISE_BANK = [_BANK_RNG.gauss(0, SKY_NOISE) for _ in range(1 << 16)]


def render_chip(rng: random.Random, a: Appearance | None, n: int = 15) -> tuple[tuple[float, ...], ...]:
    """A window of sky around ``a`` (or empty sky when ``a`` is None).

    Sensor noise comes from a fixed bank of Gaussian samples at a random offset:
    statistically the same as fresh draws and much cheaper in pure Python.
    """
    half = (n - 1) / 2
    sky = rng.uniform(0.55, 0.85)
    grad = rng.uniform(-0.01, 0.01)
    off = rng.randrange(len(_NOISE_BANK) - n * n)
    noise = _NOISE_BANK[off : off + n * n]
    if a is None or a.contrast <= 0:
        return tuple(tuple(sky + grad * r + noise[r * n + c] for c in range(n)) for r in range(n))
    maj, mnr = a.size_px * math.sqrt(a.aspect), a.size_px / math.sqrt(a.aspect)
    inv_major = 2.355 / math.hypot(maj, PSF_FWHM_PX)
    inv_minor = 2.355 / math.hypot(mnr, PSF_FWHM_PX)
    amp = a.contrast * (a.size_px**2) / (a.size_px**2 + PSF_FWHM_PX**2)
    ca, sa = math.cos(a.angle), math.sin(a.angle)
    exp = math.exp
    rows = []
    for r in range(n):
        dy = r - half
        row = []
        for c in range(n):
            dx = c - half
            u, v = (dx * ca + dy * sa) * inv_major, (-dx * sa + dy * ca) * inv_minor
            row.append(sky + grad * r - amp * exp(-0.5 * (u * u + v * v)) + noise[r * n + c])
        rows.append(tuple(row))
    return tuple(rows)


class SkyRing:
    """360-degree ring of sky cameras: world-aligned 8-bit frames (numpy)."""

    def __init__(
        self,
        seed: int,
        ifov: float = 0.0005,
        el_min: float = math.radians(-1.0),
        el_max: float = math.radians(5.0),
    ) -> None:
        import numpy as np

        self.np = np
        self.ifov, self.el_min = ifov, el_min
        self.width = int(round(2 * math.pi / ifov))
        self.height = int(round((el_max - el_min) / ifov))
        rng = np.random.default_rng(seed * 13 + 1)
        rows = np.arange(self.height, dtype=np.float32)[:, None]
        grad = 0.62 + 0.12 * rows / self.height  # brighter overhead than at the horizon (row 0)
        # world-fixed clouds: smooth noise at ~300 x 60 px scale, upsampled bilinearly
        cw, ch = self.width // 300 + 2, self.height // 60 + 2
        coarse = rng.uniform(-0.08, 0.08, size=(ch, cw)).astype(np.float32)
        xs = np.linspace(0, cw - 1.001, self.width)
        ys = np.linspace(0, ch - 1.001, self.height)
        x0, y0 = xs.astype(int), ys.astype(int)
        fx, fy = (xs - x0)[None, :], (ys - y0)[:, None]
        c00, c01 = coarse[y0][:, x0], coarse[y0][:, x0 + 1]
        c10, c11 = coarse[y0 + 1][:, x0], coarse[y0 + 1][:, x0 + 1]
        clouds = (c00 * (1 - fx) + c01 * fx) * (1 - fy) + (c10 * (1 - fx) + c11 * fx) * fy
        self.background = (grad + clouds).astype(np.float32)
        n = self.width * self.height
        # sensor noise, drawn once and reused at random offsets (drawing 1.3 M normals per frame is slow)
        self._bank = (rng.standard_normal(n * 3) * SKY_NOISE).astype(np.float32)

    def render(self, rng: random.Random, objects: list[Appearance], heading_error: float) -> bytes:
        np = self.np
        n = self.width * self.height
        off = rng.randrange(len(self._bank) - n)
        img = self.background + self._bank[off : off + n].reshape(self.height, self.width)
        for a in objects:
            self._stamp(img, a, heading_error)
        return (np.clip(img, 0.0, 1.0) * 255.0 + 0.5).astype(np.uint8).tobytes()

    def _stamp(self, img, a: Appearance, heading_error: float) -> None:
        np = self.np
        # the driver de-rotates with its own (slightly wrong) heading: azimuths shift by the error
        col = ((a.bearing + heading_error) % (2 * math.pi)) / self.ifov
        row = (a.elevation - self.el_min) / self.ifov
        if not 7 <= row < self.height - 7:
            return
        maj, mnr = a.size_px * math.sqrt(a.aspect), a.size_px / math.sqrt(a.aspect)
        sig_major = math.hypot(maj, PSF_FWHM_PX) / 2.355
        sig_minor = math.hypot(mnr, PSF_FWHM_PX) / 2.355
        amp = a.contrast * (a.size_px**2) / (a.size_px**2 + PSF_FWHM_PX**2)
        half = int(min(20, max(4, math.ceil(3.5 * sig_major))))
        c0, r0 = int(col), int(row)
        cols = np.arange(c0 - half, c0 + half + 1)
        rows = np.arange(r0 - half, r0 + half + 1)
        dx, dy = (cols - col)[None, :], (rows - row)[:, None]
        ca, sa = math.cos(a.angle), math.sin(a.angle)
        u, v = dx * ca + dy * sa, -dx * sa + dy * ca
        blob = amp * np.exp(-0.5 * ((u / sig_major) ** 2 + (v / sig_minor) ** 2))
        keep = (rows >= 0) & (rows < self.height)  # clip at the top/bottom of the band
        cw = cols % self.width  # wrap around 360 degrees
        img[np.ix_(rows[keep], cw)] -= blob[keep].astype(np.float32)
