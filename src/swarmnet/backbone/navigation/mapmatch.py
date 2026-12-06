"""Visual map-matching: locate a downward camera image inside a geo-referenced map.

Method: normalised cross-correlation (NCC) of the camera patch against windows
of the on-board reference map, searched around the navigation estimate.

  * the search radius follows the filter's own uncertainty (3 sigma, capped),
    so a well-localised drone searches a small area and false matches are rare;
  * coarse search (step 2 px), then a 3x3 refinement and a parabolic sub-pixel fit;
  * window mean/variance come from integral images, so each candidate costs one
    dot product;
  * a match is accepted only if the peak is high (``min_ncc``) **and** distinct:
    the best correlation more than ``min_margin`` away from the best peak at
    least 3 px away. Over featureless terrain (water, snow) there is no distinct
    peak, so the matcher returns nothing instead of a guess.

Standard library only. Images are lists of rows, row 0 = south, at the map's
resolution (a real system orthorectifies and rescales by altitude first).

Honest limits: no rotation/scale search (assumes a gimballed, north-up camera
at known altitude), a single resolution, and repetitive textures (fields, rows
of houses) can still produce confident wrong peaks.
"""

from __future__ import annotations

import math
from operator import mul

from swarmnet.contracts import MapMatchFix, Vec3


class ReferenceMap:
    def __init__(self, data: list[list[float]], origin: Vec3, res_m: float) -> None:
        """``data[row][col]``: row 0 is the southern edge; pixel (0, 0) is centred on ``origin``."""
        self.data, self.origin, self.res = data, origin, res_m
        self.rows, self.cols = len(data), len(data[0])
        # integral images of v and v^2, padded with a zero row/column
        self._s = [[0.0] * (self.cols + 1) for _ in range(self.rows + 1)]
        self._q = [[0.0] * (self.cols + 1) for _ in range(self.rows + 1)]
        for r in range(self.rows):
            rs = rq = 0.0
            row, s0, s1, q0, q1 = data[r], self._s[r], self._s[r + 1], self._q[r], self._q[r + 1]
            for c in range(self.cols):
                v = row[c]
                rs += v
                rq += v * v
                s1[c + 1] = s0[c + 1] + rs
                q1[c + 1] = q0[c + 1] + rq

    def to_px(self, x: float, y: float) -> tuple[float, float]:
        return (x - self.origin.x) / self.res, (y - self.origin.y) / self.res

    def to_world(self, col: float, row: float) -> tuple[float, float]:
        return self.origin.x + col * self.res, self.origin.y + row * self.res

    def window_stats(self, r0: int, c0: int, n: int) -> tuple[float, float]:
        """Sum and sum of squares of the n x n window with south-west corner (r0, c0)."""
        s, q = self._s, self._q
        r1, c1 = r0 + n, c0 + n
        return (s[r1][c1] - s[r0][c1] - s[r1][c0] + s[r0][c0],
                q[r1][c1] - q[r0][c1] - q[r1][c0] + q[r0][c0])


class MapMatcher:
    def __init__(self, ref: ReferenceMap, min_ncc: float = 0.55, min_margin: float = 0.08,
                 max_search_px: int = 10, base_sigma_px: float = 0.12) -> None:
        self.ref = ref
        self.min_ncc, self.min_margin = min_ncc, min_margin
        self.max_search_px, self.base_sigma_px = max_search_px, base_sigma_px
        self.attempts = self.accepted = 0

    def match(self, image: list[list[float]], prior: Vec3, prior_sigma: float,
              stamp: float) -> MapMatchFix | None:
        self.attempts += 1
        n = len(image)
        flat = [v for row in image for v in row]
        mean = sum(flat) / len(flat)
        cen = [v - mean for v in flat]
        norm = math.sqrt(sum(v * v for v in cen))
        if norm < 1e-6:
            return None
        cam = [v / norm for v in cen]  # zero-mean, unit-norm template

        ref = self.ref
        pc, pr = ref.to_px(prior.x, prior.y)
        half = (n - 1) / 2
        radius = min(self.max_search_px, max(2, math.ceil(3 * prior_sigma / ref.res)))
        c_mid, r_mid = round(pc - half), round(pr - half)  # window corner for the prior
        cache: dict[tuple[int, int], float] = {}

        def ncc(dr: int, dc: int) -> float:
            key = (dr, dc)
            if key in cache:
                return cache[key]
            r0, c0 = r_mid + dr, c_mid + dc
            if r0 < 0 or c0 < 0 or r0 + n > ref.rows or c0 + n > ref.cols:
                cache[key] = -1.0
                return -1.0
            s, q = ref.window_stats(r0, c0, n)
            var = q - s * s / (n * n)
            if var <= 1e-9:
                cache[key] = 0.0
                return 0.0
            w: list[float] = []
            for r in range(r0, r0 + n):
                w.extend(ref.data[r][c0:c0 + n])
            val = sum(map(mul, cam, w)) / math.sqrt(var)
            cache[key] = val
            return val

        coarse = [(ncc(dr, dc), dr, dc) for dr in range(-radius, radius + 1, 2)
                  for dc in range(-radius, radius + 1, 2)]
        _, br, bc = max(coarse)
        best = max((ncc(br + i, bc + j), br + i, bc + j) for i in (-1, 0, 1) for j in (-1, 0, 1))
        peak, br, bc = best
        second = max((v for (dr, dc), v in cache.items() if max(abs(dr - br), abs(dc - bc)) >= 3),
                     default=-1.0)
        quality = peak - second
        if peak < self.min_ncc or quality < self.min_margin:
            return None

        def parabola(m: float, z: float, p: float) -> float:
            d = m - 2 * z + p
            return 0.0 if abs(d) < 1e-9 else max(-0.5, min(0.5, 0.5 * (m - p) / d))

        sub_r = parabola(ncc(br - 1, bc), peak, ncc(br + 1, bc))
        sub_c = parabola(ncc(br, bc - 1), peak, ncc(br, bc + 1))
        col = c_mid + bc + sub_c + half
        row = r_mid + br + sub_r + half
        x, y = ref.to_world(col, row)
        sigma = ref.res * self.base_sigma_px / max(0.25, min(1.0, quality * 4))
        self.accepted += 1
        return MapMatchFix(stamp, Vec3(x, y, prior.z), sigma, max(0.0, min(1.0, peak)))
