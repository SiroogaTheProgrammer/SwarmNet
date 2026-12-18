"""Procedural terrain imagery for visual map-matching.

* the **world** texture is multi-octave value noise (fields, woods, roads at
  several scales); featureless zones (lakes) are nearly flat;
* the drone's **reference map** is the same terrain seen in another season and
  light: a different gain/offset plus fixed per-pixel differences;
* the **camera** samples the world texture at the drone's *true* position,
  heading and height (bilinear, so position is not quantised), with gimbal
  pointing error, lighting change and noise;
* repetitive zones (orchards, housing grids) are periodic, so several positions
  look alike.

So the matcher has to cope with real appearance differences, and it fails over
water because there is genuinely nothing to match - not because a flag says so.
"""

from __future__ import annotations

import math
import random

from swarmnet.backbone.navigation.mapmatch import ReferenceMap
from swarmnet.contracts import Vec3

from .scenario import SwarmScenario


def _value_noise(rows: int, cols: int, cell: int, rng: random.Random) -> list[list[float]]:
    gr, gc = rows // cell + 2, cols // cell + 2
    grid = [[rng.random() for _ in range(gc)] for _ in range(gr)]
    out = [[0.0] * cols for _ in range(rows)]
    for r in range(rows):
        fr, ir = (r / cell) % 1.0, r // cell
        fr = fr * fr * (3 - 2 * fr)
        g0, g1, row = grid[ir], grid[ir + 1], out[r]
        for c in range(cols):
            fc, ic = (c / cell) % 1.0, c // cell
            fc = fc * fc * (3 - 2 * fc)
            a = g0[ic] + (g0[ic + 1] - g0[ic]) * fc
            b = g1[ic] + (g1[ic + 1] - g1[ic]) * fc
            row[c] = a + (b - a) * fr
    return out


class Terrain:
    def __init__(self, scn: SwarmScenario, res_m: float = 8.0, pad_px: int = 40) -> None:
        self.res = res_m
        self.origin = Vec3(scn.area_min.x - pad_px * res_m, scn.area_min.y - pad_px * res_m, 0.0)
        self.cols = int((scn.area_max.x - scn.area_min.x) / res_m) + 2 * pad_px
        self.rows = int((scn.area_max.y - scn.area_min.y) / res_m) + 2 * pad_px
        rng = random.Random(scn.seed * 101 + 5)
        scales = ((24, 0.5), (8, 0.3), (3, 0.2))  # (cell size px, weight): fields, woods, detail
        octaves = [(_value_noise(self.rows, self.cols, cell, rng), w) for cell, w in scales]
        self.world = [
            [sum(o[r][c] * w for o, w in octaves) for c in range(self.cols)] for r in range(self.rows)
        ]
        for z in scn.terrain:
            c0, r0 = self._px(z.min.x, z.min.y)
            c1, r1 = self._px(z.max.x, z.max.y)
            for r in range(max(0, int(r0)), min(self.rows, int(r1) + 1)):
                for c in range(max(0, int(c0)), min(self.cols, int(c1) + 1)):
                    if z.kind == "featureless":
                        self.world[r][c] = 0.3 + 0.01 * rng.random()  # water: flat, faint ripples
                    elif z.kind == "repetitive":  # orchard / housing grid: period 4 px in both axes
                        self.world[r][c] = (
                            0.5
                            + 0.25 * math.sin(math.pi * c / 2) * math.sin(math.pi * r / 2)
                            + 0.02 * rng.random()
                        )
        season = random.Random(scn.seed * 101 + 9)
        self.reference = ReferenceMap(
            [[0.85 * v + 0.08 + season.gauss(0, 0.02) for v in row] for row in self.world], self.origin, res_m
        )

    def _px(self, x: float, y: float) -> tuple[float, float]:
        return (x - self.origin.x) / self.res, (y - self.origin.y) / self.res

    def _sample(self, x: float, y: float) -> float:
        c, r = self._px(x, y)
        c = min(max(c, 0.0), self.cols - 1.001)
        r = min(max(r, 0.0), self.rows - 1.001)
        ic, ir = int(c), int(r)
        fc, fr = c - ic, r - ir
        w = self.world
        a = w[ir][ic] + (w[ir][ic + 1] - w[ir][ic]) * fc
        b = w[ir + 1][ic] + (w[ir + 1][ic + 1] - w[ir + 1][ic]) * fc
        return a + (b - a) * fr

    def camera(
        self,
        truth: Vec3,
        rng: random.Random,
        yaw: float = math.pi / 2,
        gsd_m: float | None = None,
        n: int = 25,
        gimbal_error_rad: float = 0.005,
    ) -> list[list[float]]:
        """Downward frame from a gimballed camera that turns with the airframe.

        Row 0 is the bottom of the frame; "up" in the frame is the nose (``yaw``).
        ``gsd_m`` (metres per pixel) follows height x ifov; default: map resolution.
        The gimbal holds the camera level to within ``gimbal_error_rad``, which shifts
        the footprint by height x tan(error).
        """
        half = (n - 1) / 2
        g = gsd_m or self.res
        gain, offset = rng.uniform(0.8, 1.2), rng.uniform(-0.1, 0.1)
        h = max(truth.z, 1.0)
        cx = truth.x + h * math.tan(rng.gauss(0, gimbal_error_rad))
        cy = truth.y + h * math.tan(rng.gauss(0, gimbal_error_rad))
        rx, ry = math.sin(yaw) * g, -math.cos(yaw) * g  # one pixel to the right
        fx, fy = math.cos(yaw) * g, math.sin(yaw) * g  # one pixel forward
        return [
            [
                gain
                * self._sample(cx + (c - half) * rx + (r - half) * fx, cy + (c - half) * ry + (r - half) * fy)
                + offset
                + rng.gauss(0, 0.03)
                for c in range(n)
            ]
            for r in range(n)
        ]
