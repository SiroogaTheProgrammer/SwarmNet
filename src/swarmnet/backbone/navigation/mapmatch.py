"""Visual map-matching: locate a downward camera image inside a geo-referenced map.

Method: normalised cross-correlation (NCC) of the camera patch against windows
of the on-board reference map, searched around the navigation estimate.

  * the search radius follows the filter's own uncertainty (3 sigma, capped),
    so a well-localised drone searches a small area and false matches are rare;
  * every offset within the radius is evaluated, then a parabolic sub-pixel fit;
  * window mean/variance come from integral images, so each candidate costs one
    dot product;
  * a match is accepted only if the peak is high (``min_ncc``) **and** distinct:
    more than ``min_margin`` above every other local maximum in the window.
    Over featureless terrain (water, snow) there is no distinct peak, so the
    matcher returns nothing instead of a guess;
  * texture must cover at least 6 of 9 blocks of the patch: a frame that is
    mostly water with a strip of shore gives a confident peak that is only
    pinned across the shore, not along it (errors of 10-30 m measured); the
    reported sigma grows as texture coverage falls, and when the correlation
    peak is a ridge (flat along a shoreline or road) rather than a point.

Camera geometry: the camera is on a roll/pitch gimbal, so it looks straight down,
but it turns with the airframe. Each frame comes with the AHRS **heading** and the
altimeter's **height above ground**; the matcher resamples the frame into a
north-up patch at map resolution (rotation by the heading, scale by
``height x ifov / map resolution``, bilinear), so the drone may fly any course at
any height. Compass error is handled by also trying the heading +/- a few
degrees and keeping the best peak.

Repetitive terrain (orchards, field rows, housing blocks) has several equally
good peaks. Two defences: the ambiguity test always looks at least
``min_ambiguity_px`` around the prior, so a second peak one period away is seen
and the frame rejected; and the navigation filter gates every fix against its
own prediction (an innovation test), so a confident wrong peak a whole period
away is refused there.

Standard library only. Images are lists of rows, row 0 = south (for the
resampled patch) or row 0 = the bottom of the frame (camera image, "up" = nose).

Honest limits: a single map resolution (no image pyramid), no perspective
correction for steep terrain, and a period larger than the search window can
still fool both the matcher and the gate if the prior is off by a full period.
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
        return (s[r1][c1] - s[r0][c1] - s[r1][c0] + s[r0][c0], q[r1][c1] - q[r0][c1] - q[r1][c0] + q[r0][c0])


class MapMatcher:
    def __init__(
        self,
        ref: ReferenceMap,
        min_ncc: float = 0.55,
        min_margin: float = 0.08,
        max_search_px: int = 10,
        base_sigma_px: float = 0.12,
        min_ambiguity_px: int = 4,
        heading_step_rad: float = math.radians(3.0),
        resample_sigma_px: float = 0.15,
        min_block_std: float = 0.03,
        min_textured_blocks: int = 6,
        ridge_anisotropy: float = 0.4,
    ) -> None:
        self.ref = ref
        self.min_ambiguity_px, self.heading_step_rad = min_ambiguity_px, heading_step_rad
        # Extra error once a frame is rotated and rescaled: interpolation, residual heading
        # and altimeter error, gimbal pointing. Calibrated in simulation (1.5 m RMS per axis
        # at 8 m map cells, against 0.96 m predicted without it).
        self.resample_sigma_px = resample_sigma_px
        self.min_block_std, self.min_textured_blocks = min_block_std, min_textured_blocks
        self.ridge_anisotropy = ridge_anisotropy
        self.min_ncc, self.min_margin = min_ncc, min_margin
        self.max_search_px, self.base_sigma_px = max_search_px, base_sigma_px
        self.attempts = self.accepted = 0
        self.last_anisotropy = 1.0

    def resample(
        self, image: list[list[float]], heading_rad: float, gsd_m: float
    ) -> list[list[float]] | None:
        """Camera frame (row 0 = bottom, up = nose) -> north-up patch at map resolution."""
        n = len(image)
        half = (n - 1) / 2
        res = self.ref.res
        # largest north-up patch whose rotated corners stay inside the frame
        m_half = math.floor(half * gsd_m / res / math.sqrt(2) - 0.5)
        if m_half < 5:
            return None
        a = heading_rad - math.pi / 2  # camera "up" is the nose; at heading pi/2 the frame is north-up
        ca, sa = math.cos(a), math.sin(a)
        k = res / gsd_m
        out = []
        for i in range(-m_half, m_half + 1):
            row = []
            for j in range(-m_half, m_half + 1):
                # world offset (j, i) map px -> camera frame (rotate by -a) -> camera px
                u = (j * ca + i * sa) * k + half
                v = (-j * sa + i * ca) * k + half
                c0, r0 = int(u), int(v)
                fc, fr = u - c0, v - r0
                c1, r1 = min(c0 + 1, n - 1), min(r0 + 1, n - 1)
                top = image[r0][c0] + (image[r0][c1] - image[r0][c0]) * fc
                bot = image[r1][c0] + (image[r1][c1] - image[r1][c0]) * fc
                row.append(top + (bot - top) * fr)
            out.append(row)
        return out

    def match(
        self,
        image: list[list[float]],
        prior: Vec3,
        prior_sigma: float,
        stamp: float,
        heading_rad: float | None = None,
        gsd_m: float | None = None,
        heading_sigma_rad: float = 0.0,
    ) -> MapMatchFix | None:
        """Locate ``image``. Without ``heading_rad`` the image must already be a north-up
        patch at map resolution; with it, ``gsd_m`` (metres per camera pixel) is required."""
        self.attempts += 1
        if heading_rad is None:
            candidates = [(0.0, image)]
        else:
            if gsd_m is None:
                raise ValueError("gsd_m is required with heading_rad")
            step = max(self.heading_step_rad, 1.5 * heading_sigma_rad)
            candidates = []
            for dh in (0.0, -step, step):
                patch = self.resample(image, heading_rad + dh, gsd_m)
                if patch is None:
                    return None
                candidates.append((dh, patch))
        textured = self._textured(candidates[0][1])
        if textured < self.min_textured_blocks:
            return None
        # full search (with the ambiguity test) at the measured heading; the heading
        # alternatives only refine around that peak and win if they correlate better
        best = self._search(candidates[0][1], prior, prior_sigma)
        if best is None:
            return None
        best = (*best, 0.0)
        anisotropy = self.last_anisotropy  # peak shape of the full search (refinements below overwrite it)
        for dh, patch in candidates[1:]:
            found = self._search(patch, Vec3(best[2], best[3], prior.z), 0.0, radius=2, ambiguity=False)
            if found is not None and found[0] > best[0]:
                best = (found[0], best[1], found[2], found[3], dh)
        peak, quality, x, y, _dh = best
        if peak < self.min_ncc or quality < self.min_margin:
            return None
        sigma = self.ref.res * self.base_sigma_px / max(0.25, min(1.0, quality * 4))
        if heading_rad is not None:
            sigma = math.hypot(sigma, self.ref.res * self.resample_sigma_px)
        sigma *= math.sqrt(9 / textured)  # less texture, fewer constraints (a shoreline pins one axis)
        if anisotropy < self.ridge_anisotropy:  # elongated peak: the flat direction is poorly fixed
            sigma *= math.sqrt(self.ridge_anisotropy / max(anisotropy, 0.1))
        self.accepted += 1
        return MapMatchFix(stamp, Vec3(x, y, prior.z), sigma, max(0.0, min(1.0, peak)))

    def _textured(self, patch: list[list[float]]) -> int:
        """Texture must cover most of the patch. A frame that is mostly water with a strip of
        shore has one usable edge: it pins position across the shore but not along it, yet
        the correlation peak still looks confident. Check a 3x3 grid of blocks."""
        n = len(patch)
        edges = [round(i * n / 3) for i in range(4)]
        textured = 0
        for bi in range(3):
            for bj in range(3):
                rows, cols = range(edges[bi], edges[bi + 1]), range(edges[bj], edges[bj + 1])
                vals = [patch[r][c] for r in rows for c in cols]
                mean = sum(vals) / len(vals)
                if math.sqrt(sum((v - mean) ** 2 for v in vals) / len(vals)) >= self.min_block_std:
                    textured += 1
        return textured

    def _search(
        self,
        image: list[list[float]],
        prior: Vec3,
        prior_sigma: float,
        radius: int | None = None,
        ambiguity: bool = True,
    ) -> tuple[float, float, float, float] | None:
        """NCC search around the prior: (peak, quality, x, y) or None."""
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
        if radius is None:
            radius = min(self.max_search_px, max(self.min_ambiguity_px, math.ceil(3 * prior_sigma / ref.res)))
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
                w.extend(ref.data[r][c0 : c0 + n])
            val = sum(map(mul, cam, w)) / math.sqrt(var)
            cache[key] = val
            return val

        span = range(-radius, radius + 1)
        grid = {(dr, dc): ncc(dr, dc) for dr in span for dc in span}
        (br, bc), peak = max(grid.items(), key=lambda kv: kv[1])
        # Ambiguity: the best *other* local maximum anywhere in the window. A periodic
        # texture puts one a period away, however short the period; noise elsewhere
        # stays well below a true peak.
        second = -1.0
        for (dr, dc), v in grid.items() if ambiguity else ():
            if (dr, dc) == (br, bc) or v <= second:
                continue
            if all(grid.get((dr + i, dc + j), -2.0) <= v for i in (-1, 0, 1) for j in (-1, 0, 1)):
                second = v
        if abs(br) == radius or abs(bc) == radius:
            return None  # best match on the window edge: the true peak may lie outside

        def parabola(m: float, z: float, p: float) -> float:
            d = m - 2 * z + p
            return 0.0 if abs(d) < 1e-9 else max(-0.5, min(0.5, 0.5 * (m - p) / d))

        sub_r = parabola(ncc(br - 1, bc), peak, ncc(br + 1, bc))
        sub_c = parabola(ncc(br, bc - 1), peak, ncc(br, bc + 1))
        x, y = ref.to_world(c_mid + bc + sub_c + half, r_mid + br + sub_r + half)
        # Peak shape: curvature of the NCC surface along its flattest and sharpest directions
        # (second differences 2 px out). A shoreline or a straight road gives a ridge: sharp
        # across, flat along, so the fix is only good across it.
        h = 2
        hrr = 2 * peak - ncc(br - h, bc) - ncc(br + h, bc)
        hcc = 2 * peak - ncc(br, bc - h) - ncc(br, bc + h)
        hrc = (ncc(br + h, bc + h) - ncc(br + h, bc - h) - ncc(br - h, bc + h) + ncc(br - h, bc - h)) / 4
        tr, det = hrr + hcc, hrr * hcc - hrc * hrc
        disc = math.sqrt(max(tr * tr / 4 - det, 0.0))
        lmax, lmin = tr / 2 + disc, tr / 2 - disc
        self.last_anisotropy = max(lmin, 0.0) / lmax if lmax > 1e-9 else 0.0
        return peak, peak - second, x, y
