"""Airfoil coordinate files (.dat) to SolidWorks curves.

Reads the two common formats that airfoiltools.com and the UIUC database serve:

* Selig: a name line, then x y pairs from the trailing edge over the upper surface to the
  leading edge and back along the lower surface to the trailing edge.
* Lednicer: a name line, a line with the point counts of each surface ("61. 61."), then
  the upper surface leading edge -> trailing edge, a blank line, and the lower surface the same way.

The profile is split at the leading edge (the point of smallest x) into a top and a bottom
half. Both halves run leading edge -> trailing edge and share the leading-edge point, so the
two curves meet in SolidWorks. Coordinates are multiplied by ``scale`` (a chord of 200 mm in a
part drawn in millimetres: scale 200).

The output is SolidWorks' "Curve Through XYZ Points" text format: one ``X Y Z`` point per line,
tab separated, Z = 0. The values are in whatever unit the part document uses.
"""

from __future__ import annotations

import re
from dataclasses import dataclass
from itertools import pairwise
from pathlib import Path

Point = tuple[float, float]


@dataclass(frozen=True)
class AirfoilProfile:
    name: str
    top: list[Point]  # leading edge -> trailing edge
    bottom: list[Point]  # leading edge -> trailing edge

    def scaled(self, scale: float) -> AirfoilProfile:
        if not scale > 0:
            raise ValueError(f"scale must be positive, got {scale}")
        return AirfoilProfile(
            self.name,
            [(x * scale, y * scale) for x, y in self.top],
            [(x * scale, y * scale) for x, y in self.bottom],
        )

    @property
    def chord(self) -> float:
        xs = [x for x, _ in self.top + self.bottom]
        return max(xs) - min(xs)

    @property
    def thickness(self) -> float:
        """Largest top-minus-bottom distance at the same x, as a fraction of the chord."""
        best = 0.0
        for x, y in self.top:
            yb = _interp(self.bottom, x)
            if yb is not None:
                best = max(best, y - yb)
        return best / self.chord if self.chord else 0.0


def _interp(curve: list[Point], x: float) -> float | None:
    for (x0, y0), (x1, y1) in pairwise(curve):
        lo, hi = min(x0, x1), max(x0, x1)
        if lo <= x <= hi:
            return y0 if x1 == x0 else y0 + (y1 - y0) * (x - x0) / (x1 - x0)
    return None


def _numbers(line: str) -> list[float] | None:
    parts = line.replace(",", " ").split()
    if len(parts) < 2:
        return None
    try:
        return [float(p) for p in parts[:2]]
    except ValueError:
        return None


def _dedupe(points: list[Point]) -> list[Point]:
    """Drop repeated consecutive points (SolidWorks refuses a curve through the same point twice)."""
    out: list[Point] = []
    for p in points:
        if not out or abs(p[0] - out[-1][0]) > 1e-12 or abs(p[1] - out[-1][1]) > 1e-12:
            out.append(p)
    return out


def parse_dat(text: str, fallback_name: str = "airfoil") -> AirfoilProfile:
    lines = text.splitlines()
    name = ""
    # the name is the first line that is not a coordinate pair
    first = next((i for i, ln in enumerate(lines) if ln.strip()), None)
    if first is None:
        raise ValueError("the file is empty")
    if _numbers(lines[first]) is None:
        name = lines[first].strip()
        body = lines[first + 1 :]
    else:
        body = lines[first:]
    name = name or fallback_name

    pts: list[Point] = []
    for ln in body:
        if not ln.strip():  # Lednicer separates the surfaces with a blank line
            continue
        nums = _numbers(ln)
        if nums is None:
            raise ValueError(f"not a coordinate line: {ln.strip()!r}")
        pts.append((nums[0], nums[1]))
    if len(pts) < 5:
        raise ValueError("too few coordinate points for an airfoil")

    # Lednicer: the first pair are point counts, both > 1 (coordinates are within about 0..1)
    if pts[0][0] > 1.5 and pts[0][1] > 1.5:
        n_up, n_lo = int(round(pts[0][0])), int(round(pts[0][1]))
        rest = pts[1:]
        if len(rest) != n_up + n_lo:
            raise ValueError(f"Lednicer header promises {n_up}+{n_lo} points, the file has {len(rest)}")
        upper, lower = rest[:n_up], rest[n_up:]
        upper = upper[::-1] if upper[0][0] > upper[-1][0] else upper  # make both run LE -> TE
        lower = lower[::-1] if lower[0][0] > lower[-1][0] else lower
        a, b = _dedupe(upper), _dedupe(lower)
    else:
        # Selig: one loop round the section; the leading edge is the point of smallest x
        le = min(range(len(pts)), key=lambda i: (pts[i][0], abs(pts[i][1])))
        if le == 0 or le == len(pts) - 1:
            raise ValueError("could not find the leading edge: the points should go round the section")
        a = _dedupe(list(reversed(pts[: le + 1])))  # first surface, turned to run LE -> TE
        b = _dedupe(pts[le:])

    # the top is the surface that lies above the other; Selig files list it first, but check
    def mean_y(c: list[Point]) -> float:
        return sum(y for _, y in c) / len(c)

    top, bottom = (a, b) if mean_y(a) >= mean_y(b) else (b, a)
    return AirfoilProfile(name, top, bottom)


def read_dat(path: Path) -> AirfoilProfile:
    return parse_dat(path.read_text(encoding="utf-8", errors="replace"), fallback_name=path.stem)


def safe_filename(name: str) -> str:
    """The airfoil name made into a file name: 'NACA 2412 (smoothed)' -> 'NACA_2412_smoothed'."""
    s = re.sub(r"[^A-Za-z0-9._-]+", "_", name.strip()).strip("._")
    return s or "airfoil"


def curve_text(points: list[Point], decimals: int = 6) -> str:
    """SolidWorks 'Curve Through XYZ Points' text: X<TAB>Y<TAB>Z per line."""
    z = f"{0:.{decimals}f}"
    return "".join(f"{x:.{decimals}f}\t{y:.{decimals}f}\t{z}\n" for x, y in points)


def export_curves(
    profile: AirfoilProfile, out_dir: Path, scale: float = 1.0, decimals: int = 6
) -> tuple[Path, Path]:
    """Write <name>_top.txt and <name>_bottom.txt into ``out_dir``; returns their paths."""
    p = profile.scaled(scale)
    out_dir.mkdir(parents=True, exist_ok=True)
    stem = safe_filename(profile.name)
    top, bottom = out_dir / f"{stem}_top.txt", out_dir / f"{stem}_bottom.txt"
    top.write_text(curve_text(p.top, decimals), encoding="utf-8")
    bottom.write_text(curve_text(p.bottom, decimals), encoding="utf-8")
    return top, bottom
