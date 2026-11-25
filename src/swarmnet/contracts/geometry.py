"""Geometry primitives shared by every contract.

Positions are metres in a local East-North-Up (ENU) frame anchored at a mission
origin. Geodetic (WGS84) conversion is a backbone service added with the PX4
bridge; keeping contracts in ENU means extensions never do their own datum maths.
"""

from __future__ import annotations

import math
from dataclasses import dataclass


@dataclass(frozen=True, slots=True)
class Vec3:
    x: float = 0.0  # east  [m]
    y: float = 0.0  # north [m]
    z: float = 0.0  # up    [m]

    def __add__(self, o: Vec3) -> Vec3:
        return Vec3(self.x + o.x, self.y + o.y, self.z + o.z)

    def __sub__(self, o: Vec3) -> Vec3:
        return Vec3(self.x - o.x, self.y - o.y, self.z - o.z)

    def __mul__(self, k: float) -> Vec3:
        return Vec3(self.x * k, self.y * k, self.z * k)

    __rmul__ = __mul__

    def norm(self) -> float:
        return math.sqrt(self.x * self.x + self.y * self.y + self.z * self.z)

    def norm_h(self) -> float:
        """Horizontal magnitude (east/north only)."""
        return math.hypot(self.x, self.y)

    @staticmethod
    def mean(vs: list[Vec3]) -> Vec3:
        n = len(vs)
        if n == 0:
            raise ValueError("mean of empty list")
        return Vec3(sum(v.x for v in vs) / n, sum(v.y for v in vs) / n, sum(v.z for v in vs) / n)
