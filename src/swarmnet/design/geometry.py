"""Full 3-D geometry of a drone model: every part as a closed, outward-facing triangle mesh.

The lifting surfaces are placed exactly as ``vlm.build`` places them (x aft, y right, z up; the
leading edge runs along the span direction, swept back by ``sweep_deg``), so what you see is
what the aerodynamics computed. On top of the flat lattice they get thickness and camber:

- **NACA 4-digit** sections are the published equations (closed trailing edge).
- **Every other airfoil** in the library carries aerodynamic data, not coordinates. Its section
  here is *aero-equivalent*: the NACA thickness form at the library's t/c, on a cubic camber
  line ``z/c = x (1 - x) (p + q x)`` whose two coefficients are solved from thin-airfoil
  theory so the section has exactly the library's zero-lift angle and quarter-chord moment.
  A reflexed section (positive Cm0, mh60) comes out reflexed from the equations alone.
- Incidence and twist rotate each section about its quarter chord.

Bodies are drawn from what the model states: the fuselage from its length and width (a
super-elliptic section 1.15 times as tall as wide: the model has no height), booms where tails
sit beyond the fuselage, motors and propeller discs from the propulsion and mass items, lift
rotors, and the battery, payload and avionics as boxes sized from their mass and a typical
density. Placements the model does not state (nacelle span station, rotor booms) are
*schematic*, and each such part says so in its ``note``.

Limits: surfaces overlap the body instead of being trimmed to it (no booleans), tips are flat
caps, and control surfaces are drawn as hinge and side lines, not separate solids.
"""

from __future__ import annotations

import base64
import dataclasses
import json
import math
import re
import struct
from dataclasses import dataclass, field

from . import airfoils
from .model import GEAR_STRUT_DIA, GEAR_WHEEL_WIDTH, Fuselage, Model, Surface, prop_discs, prop_inches

Vec = tuple[float, float, float]

N_CHORD = 24  # section points per side (cosine spaced)
N_SPAN = 14  # stations per half surface
N_RING = 32  # points round a body section

# typical densities for sizing boxes from mass, kg/m^3
DENSITY = {"battery": 2000.0, "payload": 600.0, "avionics": 800.0, "mass": 1000.0}
# mass items that are structure already drawn as surfaces or bodies
STRUCTURE = re.compile(
    r"wing|tail|stab|fin|fuselage|body|boom|skin|spar|nacelle|motor|prop|spinner|servo|winglet|canard|pod|"
    r"tube|rib|glue|paint|wiring|cable|gear|wheel",
    re.I,
)
PAYLOAD = re.compile(r"payload|camera|gimbal|sensor|lidar|thermal", re.I)
AVIONICS = re.compile(
    r"avionic|autopilot|flight controller|fc\b|computer|radio|receiver|gps|telemetry|esc", re.I
)
# spanwise extent of each control surface, as fractions of the semi-span
CONTROL_SPAN = {
    "aileron": (0.50, 0.95),
    "flaperon": (0.15, 0.95),
    "flap": (0.10, 0.50),
    "elevon": (0.30, 0.95),
    "elevator": (0.0, 1.0),
    "rudder": (0.0, 0.95),
    "ruddervator": (0.0, 1.0),
}
HINGE = 0.75  # hinge line, fraction of chord


# ---------------------------------------------------------------------------------- vectors
def _add(a: Vec, b: Vec) -> Vec:
    return (a[0] + b[0], a[1] + b[1], a[2] + b[2])


def _sub(a: Vec, b: Vec) -> Vec:
    return (a[0] - b[0], a[1] - b[1], a[2] - b[2])


def _mul(a: Vec, k: float) -> Vec:
    return (a[0] * k, a[1] * k, a[2] * k)


def _cross(a: Vec, b: Vec) -> Vec:
    return (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])


def _dot(a: Vec, b: Vec) -> float:
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def _unit(a: Vec) -> Vec:
    n = math.sqrt(_dot(a, a))
    return (a[0] / n, a[1] / n, a[2] / n) if n > 0 else (0.0, 0.0, 0.0)


# ---------------------------------------------------------------------------------- sections
def _tri_normal(p0: Vec, p1: Vec, p2: Vec) -> Vec | None:
    """Area-weighted normal, or None for a degenerate triangle: one whose area is negligible
    against its longest edge (collinear points after rounding count as degenerate)."""
    a, b = _sub(p1, p0), _sub(p2, p0)
    n = _cross(a, b)
    nn = _dot(n, n)
    longest = max(_dot(a, a), _dot(b, b), _dot(_sub(p2, p1), _sub(p2, p1)))
    return n if nn > 1e-24 and nn > 1e-14 * longest * longest else None


def naca_thickness(x: float, t: float) -> float:
    """Half thickness of the NACA 4-digit form at chord fraction ``x`` (closed trailing edge)."""
    x = min(max(x, 0.0), 1.0)
    return 5 * t * (0.2969 * math.sqrt(x) - 0.1260 * x - 0.3516 * x**2 + 0.2843 * x**3 - 0.1036 * x**4)


def _naca_digits(name: str) -> tuple[float, float, float] | None:
    m = re.fullmatch(r"naca(\d)(\d)(\d\d)", name.lower())
    if not m:
        return None
    return int(m[1]) / 100, int(m[2]) / 10, int(m[3]) / 100


@dataclass(frozen=True)
class Section:
    """A unit-chord section: camber line z(x) and slope, and thickness t/c."""

    name: str
    thickness: float
    kind: str  # "naca" (published equations) or "aero-equivalent"
    m: float = 0.0  # NACA: max camber
    p: float = 0.0  # NACA: its station
    c1: float = 0.0  # cubic camber: z = x (1 - x) (c1 + c2 x)
    c2: float = 0.0

    def camber(self, x: float) -> tuple[float, float]:
        """(z, dz/dx) of the mean line."""
        if self.kind == "naca":
            m, p = self.m, self.p
            if m == 0 or p == 0:
                return 0.0, 0.0
            if x < p:
                return m / p**2 * (2 * p * x - x * x), 2 * m / p**2 * (p - x)
            return m / (1 - p) ** 2 * ((1 - 2 * p) + 2 * p * x - x * x), 2 * m / (1 - p) ** 2 * (p - x)
        a, b = self.c1, self.c2
        return x * (1 - x) * (a + b * x), a * (1 - 2 * x) + b * (2 * x - 3 * x * x)

    def points(self, n: int = N_CHORD) -> list[tuple[float, float]]:
        """Closed outline, trailing edge -> upper surface -> leading edge -> lower -> trailing
        edge: 2n + 1 points, the first and last both the trailing edge."""
        xs = [(1 + math.cos(math.pi * k / n)) / 2 for k in range(n + 1)]  # 1 -> 0
        upper, lower = [], []
        for x in xs:
            zc, dz = self.camber(x)
            yt = naca_thickness(x, self.thickness)
            th = math.atan(dz)
            upper.append((x - yt * math.sin(th), zc + yt * math.cos(th)))
            lower.append((x + yt * math.sin(th), zc - yt * math.cos(th)))
        return upper + lower[::-1][1:]


def thin_airfoil(slope, n: int = 400) -> tuple[float, float]:
    """(zero-lift angle in rad, Cm about c/4) of a mean line with slope ``slope(x)``, by thin
    airfoil theory: alpha0 = -1/pi int dz/dx (cos th - 1) dth, Cm_c/4 = pi/4 (A2 - A1),
    A_k = 2/pi int dz/dx cos(k th) dth, with x = (1 - cos th) / 2. Midpoint rule."""
    a0 = a1 = a2 = 0.0
    h = math.pi / n
    for i in range(n):
        th = (i + 0.5) * h
        s = slope((1 - math.cos(th)) / 2)
        a0 += s * (math.cos(th) - 1) * h
        a1 += s * math.cos(th) * h
        a2 += s * math.cos(2 * th) * h
    alpha0 = -a0 / math.pi
    return alpha0, math.pi / 4 * (2 / math.pi * a2 - 2 / math.pi * a1)


def section(name: str) -> Section:
    foil = airfoils.get(name)
    d = _naca_digits(name)
    if d is not None:
        m, p, t = d
        return Section(name, t, "naca", m=m, p=p)
    # alpha0 and Cm are linear in (c1, c2): solve the 2x2 system from the unit responses
    r1 = thin_airfoil(lambda x: 1 - 2 * x)
    r2 = thin_airfoil(lambda x: 2 * x - 3 * x * x)
    target = (math.radians(foil.alpha0_deg), foil.cm0)
    det = r1[0] * r2[1] - r2[0] * r1[1]
    c1 = (target[0] * r2[1] - r2[0] * target[1]) / det
    c2 = (r1[0] * target[1] - target[0] * r1[1]) / det
    return Section(name, foil.thickness, "aero-equivalent", c1=c1, c2=c2)


# ---------------------------------------------------------------------------------- parts
@dataclass
class Part:
    name: str
    # wing tail fin fuselage pod boom nacelle motor prop rotor battery payload avionics mass
    kind: str
    group: str  # surfaces | body | propulsion | internal
    vertices: list[Vec] = field(default_factory=list)
    normals: list[Vec] = field(default_factory=list)
    indices: list[tuple[int, int, int]] = field(default_factory=list)
    edges: list[list[Vec]] = field(default_factory=list)  # feature polylines (outlines, hinges)
    note: str = ""
    meta: dict = field(default_factory=dict)

    # -- building
    def add(self, p: Vec, n: Vec = (0.0, 0.0, 0.0)) -> int:
        self.vertices.append(p)
        self.normals.append(n)
        return len(self.vertices) - 1

    def tri(self, a: int, b: int, c: int) -> None:
        self.indices.append((a, b, c))

    def grid(self, rings: list[list[Vec]], wrap: bool) -> list[list[int]]:
        """Skin through ``rings`` (each the same number of points), smooth normals across it.
        ``wrap`` joins each ring's last point to its first."""
        ids = [[self.add(p) for p in ring] for ring in rings]
        m = len(rings[0])
        acc = [[0.0, 0.0, 0.0] for _ in range(len(self.vertices))]
        for j in range(len(rings) - 1):
            for i in range(m if wrap else m - 1):
                i2 = (i + 1) % m
                a, b, c, d = ids[j][i], ids[j][i2], ids[j + 1][i2], ids[j + 1][i]
                for t in ((a, b, c), (a, c, d)):
                    n = self._face(t)
                    if n is None:
                        continue
                    self.tri(*t)
                    for v in t:
                        acc[v][0] += n[0]
                        acc[v][1] += n[1]
                        acc[v][2] += n[2]
        for ring in ids:
            for v in ring:
                self.normals[v] = _unit((acc[v][0], acc[v][1], acc[v][2]))
        return ids

    def _face(self, t: tuple[int, int, int]) -> Vec | None:
        """Area-weighted normal of a triangle, or None when it is degenerate."""
        p0, p1, p2 = (self.vertices[i] for i in t)
        return _tri_normal(p0, p1, p2)

    def flat(self, poly: list[Vec], tris: list[tuple[int, int, int]]) -> None:
        """A flat cap: its own vertices so it shades crisp; triangles over ``poly`` indices."""
        base = len(self.vertices)
        n = (0.0, 0.0, 0.0)
        for t in tris:
            f = _cross(_sub(poly[t[1]], poly[t[0]]), _sub(poly[t[2]], poly[t[0]]))
            n = _add(n, f)
        n = _unit(n)
        for p in poly:
            self.add(p, n)
        for t in tris:
            if _tri_normal(poly[t[0]], poly[t[1]], poly[t[2]]) is not None:
                self.tri(base + t[0], base + t[1], base + t[2])

    def fan(self, ring: list[Vec], apex: Vec) -> None:
        """Close a ring onto one point (a nose or a tail cone), flat-shaded per facet."""
        for i in range(len(ring)):
            a, b = ring[i], ring[(i + 1) % len(ring)]
            n = _unit(_cross(_sub(b, a), _sub(apex, a)))
            ia, ib, ic = self.add(a, n), self.add(b, n), self.add(apex, n)
            if self._face((ia, ib, ic)) is not None:
                self.tri(ia, ib, ic)

    # -- after building
    def _welded(self, tol: float = 1e-7) -> list[int]:
        key: dict[tuple[int, int, int], int] = {}
        return [
            key.setdefault((round(p[0] / tol), round(p[1] / tol), round(p[2] / tol)), len(key))
            for p in self.vertices
        ]

    def orient(self) -> None:
        """Wind every triangle consistently with its neighbours (caps are built separately
        from skins), then outward (positive enclosed volume), and make the normals agree."""
        weld = self._welded()
        tris = [list(t) for t in self.indices]
        by_edge: dict[tuple[int, int], list[int]] = {}
        for k, t in enumerate(tris):
            w = [weld[v] for v in t]
            if len(set(w)) < 3:
                continue
            for a, b in ((w[0], w[1]), (w[1], w[2]), (w[2], w[0])):
                by_edge.setdefault((min(a, b), max(a, b)), []).append(k)

        def directed(k: int) -> set[tuple[int, int]]:
            w = [weld[v] for v in tris[k]]
            return {(w[0], w[1]), (w[1], w[2]), (w[2], w[0])}

        seen = [False] * len(tris)
        for start in range(len(tris)):
            if seen[start]:
                continue
            seen[start] = True
            stack = [start]
            while stack:
                k = stack.pop()
                dk = directed(k)
                for a, b in dk:
                    for m in by_edge.get((min(a, b), max(a, b)), []):
                        if seen[m]:
                            continue
                        seen[m] = True
                        if (a, b) in directed(m):  # same direction on a shared edge: flip it
                            tris[m][1], tris[m][2] = tris[m][2], tris[m][1]
                        stack.append(m)
        self.indices = [tuple(t) for t in tris]  # type: ignore[misc]
        if self.volume() < 0:
            self.indices = [(a, c, b) for a, b, c in self.indices]
            self.normals = [_mul(n, -1.0) for n in self.normals]
        for a, b, c in self.indices:
            f = self._face((a, b, c))
            if f is None:
                continue
            for v in (a, b, c):
                if _dot(self.normals[v], f) < 0:
                    self.normals[v] = _mul(self.normals[v], -1.0)

    def volume(self) -> float:
        v = 0.0
        for a, b, c in self.indices:
            v += _dot(self.vertices[a], _cross(self.vertices[b], self.vertices[c])) / 6
        return v

    def area(self) -> float:
        s = 0.0
        for t in self.indices:
            f = self._face(t)
            if f is not None:
                s += math.sqrt(_dot(f, f)) / 2
        return s

    def centroid(self) -> Vec:
        """Centroid of the enclosed volume (a solid of uniform density)."""
        vol, acc = 0.0, (0.0, 0.0, 0.0)
        for a, b, c in self.indices:
            p0, p1, p2 = self.vertices[a], self.vertices[b], self.vertices[c]
            dv = _dot(p0, _cross(p1, p2)) / 6
            vol += dv
            acc = _add(acc, _mul(_add(_add(p0, p1), p2), dv / 4))
        return _mul(acc, 1 / vol) if vol else (0.0, 0.0, 0.0)

    def is_closed(self, tol: float = 1e-7) -> bool:
        """Watertight and consistently oriented: after welding coincident points, every edge is
        used exactly once in each direction."""
        weld = self._welded(tol)
        count: dict[tuple[int, int], int] = {}
        for a, b, c in self.indices:
            t = (weld[a], weld[b], weld[c])
            if len(set(t)) < 3:
                continue
            for e in ((t[0], t[1]), (t[1], t[2]), (t[2], t[0])):
                count[e] = count.get(e, 0) + 1
        return bool(count) and all(n == 1 and count.get((b, a)) == 1 for (a, b), n in count.items())

    def to_json(self, digits: int = 5) -> dict:
        r = lambda v: round(v, digits)  # noqa: E731
        return {
            "name": self.name,
            "kind": self.kind,
            "group": self.group,
            "note": self.note,
            "meta": self.meta,
            "vertices": [r(c) for p in self.vertices for c in p],
            "normals": [round(c, 4) for n in self.normals for c in n],
            "indices": [i for t in self.indices for i in t],
            "edges": [[r(c) for p in line for c in p] for line in self.edges],
            "area_m2": round(self.area(), 6),
            "volume_m3": round(self.volume(), 9),
            "centroid": [r(c) for c in self.centroid()],
        }


# ---------------------------------------------------------------------------------- surfaces
def _frame(s: Surface, side: int) -> tuple[Vec, Vec, Vec]:
    """(root leading edge, span direction, section 'up') of one side, as vlm._sides lays it."""
    if s.vertical:
        return (s.x, side * s.y, s.z), (0.0, 0.0, 1.0), (0.0, -float(side), 0.0)
    g = math.radians(s.dihedral_deg)
    span = (0.0, side * math.cos(g), math.sin(g))
    up = (0.0, -side * math.sin(g), math.cos(g))
    return (s.x, side * s.y, s.z), span, up


def _station(
    s: Surface, sec: list[tuple[float, float]], side: int, t: float, up: Vec | None = None
) -> list[Vec]:
    """The section ring of surface ``s`` at span fraction ``t`` on ``side``."""
    root, span, up0 = _frame(s, side)
    up = up or up0
    length = s.semi_span
    le = _add(
        _add(root, _mul(span, t * length)), (t * length * math.tan(math.radians(s.sweep_deg)), 0.0, 0.0)
    )
    chord = s.root_chord + t * (s.tip_chord - s.root_chord)
    th = math.radians(s.incidence_deg + t * s.twist_deg)  # nose up positive, about c/4
    ct, st = math.cos(th), math.sin(th)
    out = []
    for x, z in sec:
        dx, dz = (x - 0.25) * chord, z * chord
        rx, rz = dx * ct + dz * st, dz * ct - dx * st
        out.append(_add(_add(le, (0.25 * chord + rx, 0.0, 0.0)), _mul(up, rz)))
    return out


def _cap(part: Part, ring: list[Vec]) -> None:
    """Close a section ring (TE, upper..., LE, lower..., TE) by pairing upper and lower points."""
    n = (len(ring) - 1) // 2
    tris = []
    for k in range(n):
        u0, u1, l0, l1 = k, k + 1, 2 * n - k, 2 * n - k - 1
        tris += [(u0, u1, l1), (u0, l1, l0)]
    part.flat(ring, tris)


def _stations(n: int) -> list[float]:
    """0..1, packed toward both root and tip."""
    return [(1 - math.cos(math.pi * k / n)) / 2 for k in range(n + 1)]


HINGE_GAP = 0.012  # chordwise gap between the hinge wall and the control's nose, fraction of chord
SPAN_GAP = 0.003  # spanwise gap at each end of a control, m


def _surface_z(outline: list[tuple[float, float]], x: float, upper: bool) -> float:
    """z of the outline's upper or lower surface at chord fraction ``x``."""
    n = (len(outline) - 1) // 2
    pts = outline[: n + 1] if upper else outline[n:]
    for (x0, z0), (x1, z1) in zip(pts, pts[1:], strict=False):
        if min(x0, x1) <= x <= max(x0, x1) and x0 != x1:
            return z0 + (z1 - z0) * (x - x0) / (x1 - x0)
    return min(pts, key=lambda q: abs(q[0] - x))[1]


def _hinge_vertices(outline: list[tuple[float, float]], h: float) -> tuple[int, int]:
    """Indices of the upper and lower outline points nearest chord fraction ``h``: the hinge
    wall runs between them, so it meets the skin at vertices (no T-junctions)."""
    n = (len(outline) - 1) // 2
    iu = min(range(1, n), key=lambda i: abs(outline[i][0] - h))
    il = min(range(n + 1, 2 * n), key=lambda i: abs(outline[i][0] - h))
    return iu, il


def hinge_fraction(outline: list[tuple[float, float]], h: float = HINGE) -> float:
    """The hinge line actually used: the mean chord fraction of the two wall vertices."""
    iu, il = _hinge_vertices(outline, h)
    return (outline[iu][0] + outline[il][0]) / 2


def _cut(outline: list[tuple[float, float]], h: float) -> list[tuple[float, float]]:
    """The outline with everything aft of the hinge pushed onto the hinge wall (same point
    count, so it lofts against the full outline: the step between them is the cut-out's side).
    Upper points aft of the wall go to its upper corner, lower ones to its lower corner."""
    n = (len(outline) - 1) // 2
    iu, il = _hinge_vertices(outline, h)
    out = list(outline)
    for i in range(0, iu):
        out[i] = outline[iu]
    for i in range(il + 1, 2 * n + 1):
        out[i] = outline[il]
    return out


def _control_outline(outline: list[tuple[float, float]], h: float) -> list[tuple[float, float]]:
    """Closed loop of the section aft of ``h``: TE, upper surface forward to the hinge, the
    hinge face down, lower surface back to the TE (TE not repeated)."""
    n = (len(outline) - 1) // 2
    upper = [q for q in outline[: n + 1] if q[0] > h]
    lower = [q for q in outline[n:] if q[0] > h][:-1]
    return upper + [(h, _surface_z(outline, h, True)), (h, _surface_z(outline, h, False))] + lower


def _cut_spans(s: Surface) -> list[tuple[str, float, float]]:
    out = []
    for c in s.controls:
        span = CONTROL_SPAN.get(c.lower())
        if span:
            out.append((c, *span))
    return sorted(out, key=lambda q: q[1])


def _side_stations(s: Surface, ts: list[float]) -> list[tuple[float, bool]]:
    """(span fraction, cut?) from root to tip: the wing's stations plus each control's ends,
    each end twice (full and cut) so the loft steps into the cut-out."""
    spans = [(a, b) for _, a, b in _cut_spans(s)]

    def cut(t: float) -> bool:
        return any(a < t < b for a, b in spans)

    ends_ = {t for ab in spans for t in ab}
    marks = sorted(ends_ | {t for t in ts if all(abs(t - e) > 1e-6 for e in ends_)})
    out: list[tuple[float, bool]] = []
    for t in marks:
        starts = any(abs(t - a) < 1e-12 for a, _ in spans)
        ends = any(abs(t - b) < 1e-12 for _, b in spans)
        inside = cut(t)
        if inside or (starts and ends):  # within a cut, or where two controls meet
            out.append((t, True))
        elif starts and ends is False:
            if t > 0:
                out.append((t, False))
            out.append((t, True))
        elif ends:
            out.append((t, True))
            if t < 1:
                out.append((t, False))
        else:
            out.append((t, False))
    return out


def surface_parts(s: Surface) -> list[Part]:
    sec = section(s.airfoil)
    outline = sec.points()
    cut_outline = _cut(outline, HINGE)
    kind = {"wing": "wing", "htail": "tail", "fin": "fin"}.get(s.role, "tail" if not s.vertical else "fin")
    if s.vertical:
        kind = "fin"
    note = "" if sec.kind == "naca" else f"{s.airfoil}: aero-equivalent section (thin-airfoil camber)"
    meta = {"airfoil": s.airfoil, "section": sec.kind, "area_m2": s.area, "span_m": s.span, "mac_m": s.mac}
    stations = _side_stations(s, _stations(N_SPAN))
    parts = []
    one_piece = s.mirror and not s.vertical and abs(s.y) < 1e-9
    sides = [None] if one_piece else ([1, -1] if s.mirror else [1])
    root_up = (0.0, 0.0, 1.0)

    def ring(side: int, t: float, cut: bool, up: Vec | None = None) -> list[Vec]:
        return _station(s, cut_outline if cut else outline, side, t, up=up)

    for side in sides:
        name = s.name if side in (None, 1) or not s.mirror else f"{s.name} (left)"
        if side == 1 and s.mirror and not one_piece:
            name = f"{s.name} (right)"
        part = Part(name, kind, "surfaces", note=note, meta=dict(meta, surface=s.name))
        if side is None:  # left tip -> root -> right tip, one closed solid
            outward = [q for q in stations if q[0] > 0]
            root_cut = any(q == (0.0, True) for q in stations)
            rings = [ring(-1, t, c) for t, c in reversed(outward)]
            rings.append(ring(1, 0.0, root_cut, up=root_up))
            rings += [ring(1, t, c) for t, c in outward]
        else:
            rings = [ring(side, t, c) for t, c in stations]
        # wrap: on a full ring the closing quad is degenerate (both ends are the TE), on a cut
        # ring it is the hinge wall from the upper corner to the lower one
        part.grid(rings, wrap=True)
        _cap(part, rings[0])
        _cap(part, rings[-1])
        part.orient()
        n = N_CHORD
        for r in (rings[0], rings[-1]):
            part.edges.append(r)
        part.edges.append([r[0] for r in rings])  # trailing edge (the hinge wall along a cut)
        part.edges.append([r[n] for r in rings])  # leading edge
        parts.append(part)
        part.meta.setdefault("controls", [])
        parts += _controls(s, outline, side, part)
    return parts


# ---------------------------------------------------------------------------------- structure
SKIN = 0.0015  # skin allowance between the structure and the outer surface, m
LOAD_FACTOR = 4.0  # limit load factor the main spar's caps are sized for
CAP_STRESS = 300e6  # allowable cap stress, Pa: pultruded carbon in compression, conservative
CAP_THICKNESS = 0.001  # each spar cap's thickness, m
RIB_THICKNESS = 0.003  # m
RIB_PITCH = 0.15  # target rib spacing along the span, m
SPAR_X = 0.25  # spar line, fraction of chord (near the thickest point of the usual sections)


def root_bending_moment(mass_kg: float, span: float, n: float = LOAD_FACTOR) -> float:
    """Root bending moment of one wing half, N·m, under elliptic lift at load factor ``n``: each
    half carries n·W/2 at its centroid, 4/(3π) of the semi-span out, so M = n·W·b/(3π)."""
    return n * mass_kg * 9.80665 * span / (3 * math.pi)


def _structure_rings(s: Surface, ts: list[float], one_piece: bool, side: int, sec_at) -> list[list[Vec]]:
    """Rings of a section that depends on the station (``sec_at(t)``), on one side or, for a
    one-piece surface, from the left tip through the root to the right tip."""
    if not one_piece:
        return [_station(s, sec_at(t), side, t) for t in ts]
    outward = [t for t in ts if t > 0]
    rings = [_station(s, sec_at(t), -1, t) for t in reversed(outward)]
    rings.append(_station(s, sec_at(0.0), 1, 0.0, up=(0.0, 0.0, 1.0)))
    return rings + [_station(s, sec_at(t), 1, t) for t in outward]


def _loft(name: str, kind: str, rings: list[list[Vec]], note: str = "", meta: dict | None = None) -> Part:
    """A closed solid through rings of four or more points, flat-capped at both ends."""
    part = Part(name, kind, "structure", note=note, meta=meta or {})
    part.grid(rings, wrap=True)
    for r in (rings[0], rings[-1]):
        part.flat(r, [(0, i, i + 1) for i in range(1, len(r) - 1)])
    part.orient()
    for r in (rings[0], rings[-1]):
        part.edges.append(r + [r[0]])
    for k in range(len(rings[0])):
        part.edges.append([r[k] for r in rings])
    return part


def structure_parts(s: Surface, mass_kg: float | None = None) -> list[Part]:
    """The spar and ribs of one surface, inside its skin. The main wing's spar caps are sized for
    the root bending moment at LOAD_FACTOR (elliptic lift, carbon caps); tail spars are minimum
    gauge. Webs, shear, torsion and buckling are not checked."""
    outline = section(s.airfoil).points()
    zu = lambda x: _surface_z(outline, x, True)  # noqa: E731
    zl = lambda x: _surface_z(outline, x, False)  # noqa: E731
    one_piece = s.mirror and not s.vertical and abs(s.y) < 1e-9
    sides = [1] if one_piece else ([1, -1] if s.mirror else [1])
    chord = lambda t: s.root_chord + t * (s.tip_chord - s.root_chord)  # noqa: E731
    main = s.role == "wing" and not s.vertical and mass_kg is not None

    meta: dict = {"surface": s.name, "spar_x_frac": SPAR_X}
    if main:
        m = root_bending_moment(mass_kg, s.span)
        depth = (zu(SPAR_X) - zl(SPAR_X)) * s.root_chord - 2 * SKIN
        cap_area = m / (depth * CAP_STRESS)
        width = min(max(0.006, cap_area / CAP_THICKNESS), 0.12 * s.root_chord)
        meta |= {
            "root_moment_Nm": round(m, 3),
            "load_factor": LOAD_FACTOR,
            "spar_depth_m": round(depth, 5),
            "cap_area_mm2": round(cap_area * 1e6, 2),
            "cap_width_m": round(width, 4),
        }
        need = f"needs {cap_area * 1e6:.1f} mm² a cap"
        governs = "minimum gauge governs, " if width > cap_area / CAP_THICKNESS + 1e-9 else ""
        meta["minimum_gauge"] = bool(governs)
        note = (
            f"main spar: caps {width * 1000:.0f} × {CAP_THICKNESS * 1000:.0f} mm carbon ({governs}{need} for "
            f"{m:.1f} N·m at the root: {LOAD_FACTOR:g} g, elliptic lift, {CAP_STRESS / 1e6:.0f} MPa); "
            "webs, shear and buckling not checked"
        )
    else:
        width = max(0.005, 0.06 * s.root_chord)
        meta["cap_width_m"] = round(width, 4)
        note = "spar: minimum gauge, not load-sized"

    def spar_sec(t: float) -> list[tuple[float, float]]:
        c = chord(t)
        a, b, sk = SPAR_X - width / (2 * c), SPAR_X + width / (2 * c), SKIN / c

        # keep at least a sliver of depth where the section is very thin (a tip)
        def z(x, upper):
            u, lo = zu(x), zl(x)
            half = max((u - lo) / 2 - sk, 0.25 * (u - lo) / 2)
            mid = (u + lo) / 2
            return mid + half if upper else mid - half

        return [(a, z(a, False)), (b, z(b, False)), (b, z(b, True)), (a, z(a, True))]

    end = 1.0 - 0.6 * SKIN / max(s.semi_span, 1e-6)
    ts = [end * x for x in _stations(N_SPAN)]
    spars = [_loft("", "spar", _structure_rings(s, ts, one_piece, sd, spar_sec)) for sd in sides]
    out = [merge(f"{s.name} spar", "spar", "structure", spars, note=note)]
    out[0].meta = meta

    # ribs: thin plates inset from the skin, from near the nose to just ahead of the hinge line
    aft = hinge_fraction(outline) - 0.03 if _cut_spans(s) else 0.9
    xs = [0.02 + (aft - 0.02) * (1 - math.cos(math.pi * k / 14)) / 2 for k in range(15)]

    def rib_sec(t: float) -> list[tuple[float, float]]:
        sk = SKIN / chord(t)
        up, down = [], []
        for x in xs:
            u, lo = zu(x), zl(x)
            half = max((u - lo) / 2 - sk, 0.3 * (u - lo) / 2)
            mid = (u + lo) / 2
            up.append((x, mid + half))
            down.append((x, mid - half))
        return up + down[::-1]

    n_bays = max(2, math.ceil(s.semi_span / RIB_PITCH))
    pitch_mm = s.semi_span / n_bays * 1000
    d = RIB_THICKNESS / 2 / max(s.semi_span, 1e-6)
    ribs = []
    # a one-piece surface gets ribs on both halves too (one root rib across the centre line)
    for sd in [1, -1] if one_piece else sides:
        for i in range(n_bays + 1):
            t = min(i / n_bays, end - d)
            if one_piece and i == 0:
                if sd != 1:
                    continue
                rings = [
                    _station(s, rib_sec(0.0), -1, d),
                    _station(s, rib_sec(0.0), 1, 0.0, up=(0.0, 0.0, 1.0)),
                    _station(s, rib_sec(0.0), 1, d),
                ]
            else:
                lo_t, hi_t = max(t - d, 0.0), max(t - d, 0.0) + 2 * d
                rings = [_station(s, rib_sec(x), sd, x) for x in (lo_t, hi_t)]
            ribs.append(_loft("", "rib", rings))
    out.append(
        merge(
            f"{s.name} ribs",
            "rib",
            "structure",
            ribs,
            note=f"{len(ribs)} ribs, {RIB_THICKNESS * 1000:.0f} mm thick, {pitch_mm:.0f} mm apart",
        )
    )
    out[-1].meta = {"surface": s.name, "count": len(ribs), "pitch_m": round(s.semi_span / n_bays, 4)}
    return out


def _controls(s: Surface, outline: list[tuple[float, float]], side: int | None, owner: Part) -> list[Part]:
    """The control surfaces of one side (or of a one-piece surface) as closed solids hinged at
    HINGE, with a chordwise and a spanwise gap; their hinge axes go in the owner's meta."""
    out = []
    h = hinge_fraction(outline)
    loop = _control_outline(outline, h + HINGE_GAP)
    k = len(loop)
    # the loop runs TE, upper surface forward, then the hinge face: its first point is the
    # upper hinge corner the control swings about
    iu = next(i for i, q in enumerate(loop) if q[0] <= h + HINGE_GAP + 1e-12)
    g = SPAN_GAP / max(s.semi_span, 1e-6)
    for name, t0, t1 in _cut_spans(s):
        for sd in [1, -1] if side is None else [side]:
            crosses = side is None and t0 == 0.0  # one piece across the root (an elevator)
            if crosses and sd == -1:
                continue
            a = t0 if crosses else t0 + g
            b = t1 - g
            ts = [a + (b - a) * (1 - math.cos(math.pi * i / 8)) / 2 for i in range(9)]
            if crosses:
                stations = [(-1, t) for t in reversed(ts[1:])] + [(1, 0.0)] + [(1, t) for t in ts[1:]]
            else:
                stations = [(sd, t) for t in ts]
            rings = [
                _station(s, loop, si, t, up=(0.0, 0.0, 1.0) if crosses and t == 0.0 else None)
                for si, t in stations
            ]
            label = (
                name
                if (side is None and crosses) or not s.mirror
                else f"{name} ({'right' if sd > 0 else 'left'})"
            )
            if s.name not in ("wing",) and not crosses:
                label = f"{s.name} {label}"
            part = Part(label, "control", "surfaces", note=f"hinged at {h:.0%} chord, {t0:.0%}-{t1:.0%} span")
            part.grid(rings, wrap=True)
            for r in (rings[0], rings[-1]):
                part.flat(r, [(0, i, i + 1) for i in range(1, k - 1)])
            part.orient()
            hinge = [r[iu] for r in rings]  # upper hinge corner
            part.edges += [rings[0] + [rings[0][0]], rings[-1] + [rings[-1][0]], hinge, [r[0] for r in rings]]
            part.meta = {
                "control": name,
                "surface": s.name,
                "hinge_axis": [list(hinge[0]), list(hinge[-1])],
                "span": [t0, t1],
                "hinge": round(h, 4),
            }
            owner.meta["controls"].append(
                {
                    "name": name,
                    "side": 0 if crosses else sd,
                    "span": [t0, t1],
                    "hinge": round(h, 4),
                    "part": label,
                }
            )
            out.append(part)
    return out


# ---------------------------------------------------------------------------------- bodies
def _superellipse(
    cx: float, cy: float, cz: float, a: float, b: float, n: int = N_RING, p: float = 2.6
) -> list[Vec]:
    out = []
    for i in range(n):
        th = 2 * math.pi * i / n
        c, s = math.cos(th), math.sin(th)
        out.append(
            (cx, cy + a * math.copysign(abs(c) ** (2 / p), c), cz + b * math.copysign(abs(s) ** (2 / p), s))
        )
    return out


def body_profile(s: float) -> float:
    """Radius of the fuselage over its length, as a fraction of the widest: an elliptic nose
    (first 22 %), parallel middle, a tail cone to 30 % over the last 45 %."""
    if s < 0.22:
        return math.sqrt(max(0.0, 1 - ((0.22 - s) / 0.22) ** 2))
    if s <= 0.55:
        return 1.0
    return 1 - 0.7 * ((s - 0.55) / 0.45) ** 1.3


def fuselage_part(model: Model, z: float = 0.0) -> Part | None:
    f = model.fuselage
    if f is None or f.length <= 0:
        return None
    w, h = f.width / 2, 0.575 * f.width
    part = Part("fuselage", "fuselage", "body", note="height assumed 1.15 x width (the model has none)")
    stations = [0.004 + 0.996 * (1 - math.cos(math.pi * k / 40)) / 2 for k in range(41)]
    rings = [
        _superellipse(f.x + s * f.length, 0.0, z, w * body_profile(s), h * body_profile(s)) for s in stations
    ]
    part.grid(rings, wrap=True)
    part.fan(rings[0][::-1], (f.x, 0.0, z))
    tail = rings[-1]
    part.fan(tail, (f.x + f.length, 0.0, z))
    part.orient()
    part.edges.append([r[0] for r in rings])
    part.edges.append([r[N_RING // 4] for r in rings])
    part.meta = {"length_m": f.length, "width_m": f.width}
    return part


def cylinder(name: str, kind: str, group: str, a: Vec, b: Vec, r: float, n: int = 16, note: str = "") -> Part:
    """A closed round tube from ``a`` to ``b``."""
    axis = _unit(_sub(b, a))
    ref = (0.0, 0.0, 1.0) if abs(axis[2]) < 0.9 else (1.0, 0.0, 0.0)
    u = _unit(_cross(axis, ref))
    v = _cross(axis, u)

    def ring(c):
        return [
            _add(
                c,
                _add(_mul(u, r * math.cos(2 * math.pi * i / n)), _mul(v, r * math.sin(2 * math.pi * i / n))),
            )
            for i in range(n)
        ]  # noqa: E501, E731

    part = Part(name, kind, group, note=note)
    ra, rb = ring(a), ring(b)
    part.grid([ra, rb], wrap=True)
    part.flat(ra, [(0, i, i + 1) for i in range(1, n - 1)])
    part.flat(rb, [(0, i, i + 1) for i in range(1, n - 1)])
    part.orient()
    part.edges += [ra + [ra[0]], rb + [rb[0]]]
    return part


def box(name: str, kind: str, c: Vec, size: Vec, note: str = "") -> Part:
    hx, hy, hz = (s / 2 for s in size)
    p = [
        (c[0] + sx * hx, c[1] + sy * hy, c[2] + sz * hz) for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)
    ]
    part = Part(name, kind, "internal", note=note)
    for quad in ((0, 1, 3, 2), (4, 6, 7, 5), (0, 4, 5, 1), (2, 3, 7, 6), (0, 2, 6, 4), (1, 5, 7, 3)):
        part.flat([p[i] for i in quad], [(0, 1, 2), (0, 2, 3)])
    part.orient()
    for a, b in (
        (0, 1),
        (1, 3),
        (3, 2),
        (2, 0),
        (4, 5),
        (5, 7),
        (7, 6),
        (6, 4),
        (0, 4),
        (1, 5),
        (2, 6),
        (3, 7),
    ):
        part.edges.append([p[a], p[b]])
    part.meta = {"size_m": list(size)}
    return part


def merge(name: str, kind: str, group: str, solids: list[Part], note: str = "") -> Part:
    """One part made of several closed solids, each already oriented on its own."""
    out = Part(name, kind, group, note=note)
    for sp in solids:
        base = len(out.vertices)
        out.vertices += sp.vertices
        out.normals += sp.normals
        out.indices += [(a + base, b + base, c + base) for a, b, c in sp.indices]
        out.edges += sp.edges
    return out


def _prop_pitch_inches(prop: str) -> float | None:
    """Pitch in inches from a prop name ("9x5" -> 5, "10x4.7E" -> 4.7)."""
    m = re.search(r"\d(?:\.\d+)?\s*x\s*(\d+(?:\.\d+)?)", (prop or "").split(" x ", 1)[-1])
    return float(m[1]) if m else None


def blade_chord(x: float) -> float:
    """Blade chord over radius R at r/R = ``x``: narrow root and tip, widest near 60 % (a
    typical small-UAV propeller planform)."""
    return 0.05 + 0.20 * x**0.7 * (1 - x) ** 0.45


def blade_angle(r: float, pitch: float) -> float:
    """Geometric blade angle (rad) at radius ``r`` for a helical pitch ``pitch`` (both m): the
    blade advances one pitch per turn, so tan(beta) = P / (2 pi r)."""
    return math.atan2(pitch, 2 * math.pi * r)


def propeller(
    name: str,
    hub: Vec,
    dia: float,
    pitch: float,
    *,
    thrust: Vec = (-1.0, 0.0, 0.0),
    blades: int = 2,
    hand: int = 1,
    note: str = "",
) -> tuple[Part, Part]:
    """(blades, spinner) of a propeller centred at ``hub``: each blade a lofted, closed solid
    with the helical twist of its pitch and a cambered section thinning to the tip; the spinner
    an ogive of revolution. ``thrust`` is the direction the propeller pulls, ``hand`` +1/-1 the
    sense of rotation (counter-rotating pairs mirror each other)."""
    R = dia / 2
    ea = _unit(thrust)
    ref = (0.0, 0.0, 1.0) if abs(ea[2]) < 0.9 else (0.0, 1.0, 0.0)
    u = _unit(_cross(ea, ref))
    v = _cross(ea, u)
    r_spin = max(0.13 * R, 0.012)
    xs = [0.10 + 0.90 * (1 - math.cos(math.pi * k / 2 / 11)) for k in range(12)]  # packed to the tip
    solids = []
    for b in range(blades):
        th = 2 * math.pi * b / blades + math.pi / 2
        er = _add(_mul(u, math.cos(th)), _mul(v, math.sin(th)))
        et = _mul(_cross(ea, er), float(hand))  # direction of rotation
        rings = []
        for x in xs:
            r = x * R
            c = blade_chord(min(x, 0.985)) * R
            beta = blade_angle(r, pitch)
            sec = Section("blade", 0.13 - 0.06 * x, "naca", m=0.04, p=0.4)
            chord_dir = _add(_mul(et, -math.cos(beta)), _mul(ea, -math.sin(beta)))  # LE -> TE
            up = _add(_mul(et, -math.sin(beta)), _mul(ea, math.cos(beta)))  # suction side: forward
            centre = _add(hub, _mul(er, r))
            rings.append(
                [
                    _add(centre, _add(_mul(chord_dir, (px - 0.25) * c), _mul(up, pz * c)))
                    for px, pz in sec.points(14)
                ]
            )
        blade = Part(name, "prop", "propulsion")
        blade.grid(rings, wrap=False)
        _cap(blade, rings[0])
        _cap(blade, rings[-1])
        blade.orient()
        blade.edges += [rings[-1], [ring[14] for ring in rings], [ring[0] for ring in rings]]
        solids.append(blade)
    props = merge(name, "prop", "propulsion", solids, note)
    props.meta = {
        "diameter_m": dia,
        "pitch_m": pitch,
        "blades": blades,
        "beta_75_deg": math.degrees(blade_angle(0.75 * R, pitch)),
        "hub": list(hub),  # spin centre, axis (the pull direction) and sense, for animation
        "axis": list(ea),
        "hand": hand,
    }
    # spinner: ogive nose ahead of the hub, flat back
    spin_name = name.replace("propeller", "spinner") if "propeller" in name else f"{name} spinner"
    spin = Part(spin_name, "spinner", "propulsion")
    length = 1.7 * r_spin
    base = _add(hub, _mul(ea, -0.35 * r_spin))
    rings = []
    for k in range(9):
        s_ = k / 9
        rad = r_spin * math.sqrt(max(0.0, 1 - s_**2))
        c = _add(base, _mul(ea, s_ * length))
        rings.append(
            [
                _add(
                    c,
                    _add(
                        _mul(u, rad * math.cos(2 * math.pi * i / 24)),
                        _mul(v, rad * math.sin(2 * math.pi * i / 24)),
                    ),
                )
                for i in range(24)
            ]
        )
    spin.grid(rings, wrap=True)
    spin.fan(rings[-1], _add(base, _mul(ea, length)))
    spin.flat(rings[0], [(0, i, i + 1) for i in range(1, 23)])
    spin.orient()
    return props, spin


def _box_for(
    name: str, kind: str, kg: float, x: float, z: float, max_w: float, max_h: float, note: str = ""
) -> Part:
    """A box of the right volume for its mass, proportions 3 : 1.4 : 1, made longer (same
    volume) where it would not fit the body's width or the wing's depth."""
    vol = kg / DENSITY[kind]
    h = (vol / 4.2) ** (1 / 3)
    lx, wy, hz = 3 * h, 1.4 * h, h
    if max_h and hz > max_h:
        k = max_h / hz
        hz, lx = hz * k, lx / k
    if max_w and wy > max_w:
        k = max_w / wy
        wy, lx = wy * k, lx / k
    return box(name, kind, (x, 0.0, z), (lx, wy, hz), note)


# ---------------------------------------------------------------------------------- the model
def _on_wing(w: Surface, s: Surface) -> bool:
    """Whether fin ``s`` stands on the wing (a winglet) rather than on a boom behind it."""
    if s.y > w.semi_span * 1.02:
        return False
    t = min(1.0, s.y / w.semi_span) if w.semi_span else 0.0
    le = w.x + t * w.semi_span * math.tan(math.radians(w.sweep_deg))
    chord = w.root_chord + t * (w.tip_chord - w.root_chord)
    return s.x < le + chord


def build(model: Model) -> list[Part]:
    """Every part of ``model`` as a closed mesh."""
    parts: list[Part] = []
    for s in model.surfaces:
        parts += surface_parts(s)
        parts += structure_parts(s, model.mass_kg if s is model.wing else None)
    w = model.wing
    f = model.fuselage
    body_z = 0.0
    fus = fuselage_part(model, body_z)
    if fus:
        parts.append(fus)
    body_end = (f.x + f.length) if f else w.x
    body_w = f.width if f else 0.0

    # booms: to every tail surface that sits beyond the body
    r_boom = max(0.006, 0.006 * w.span)
    x0 = w.x + 0.3 * w.root_chord
    fins = [s for s in model.surfaces if s.vertical and s.mirror and s.y > 0.02 and not _on_wing(w, s)]
    if fins:
        for s in fins[:1]:
            for side, label in ((1, "right"), (-1, "left")):
                end = s.x + s.root_chord
                parts.append(
                    cylinder(
                        f"boom ({label})",
                        "boom",
                        "body",
                        (x0, side * s.y, s.z),
                        (end, side * s.y, s.z),
                        r_boom,
                    )
                )
    else:
        tails = [s for s in model.surfaces if s.role != "wing" and s.x > body_end and abs(s.y) < 1e-9]
        if tails:
            end = max(s.x + 0.6 * s.root_chord for s in tails)
            start = body_end - 0.15 * (f.length if f else 0.2)
            parts.append(
                cylinder("tail boom", "boom", "body", (start, 0.0, body_z), (end, 0.0, body_z), r_boom * 1.4)
            )

    # propulsion
    p = model.propulsion
    discs = prop_discs(model)
    if p is not None and discs:
        n = len(discs)
        each_w = p.max_power_w / n
        d_in = prop_inches(p.prop) or (p.diameter_m and p.diameter_m / 0.0254)
        can_r, can_l = (0.011 + 0.00002 * each_w), (0.024 + 0.00003 * each_w)
        for i, disc in enumerate(discs):
            y, z, dia, pusher = disc.y, disc.z, disc.diameter, disc.pusher
            note = "" if disc.stated else "nacelle span station is schematic (the model does not state it)"
            # the motor behind a tractor's disc, ahead of a pusher's (the disc at the stated x)
            mx = disc.x + (0.012 + can_l / 2) * (-1 if pusher else 1) if p.x is not None else disc.x
            tag = "" if n == 1 else f" {i + 1}"
            a, b = (mx - can_l / 2, y, z), (mx + can_l / 2, y, z)
            parts.append(cylinder(f"motor{tag}", "motor", "propulsion", a, b, can_r, note=note))
            if y:  # a nacelle from the motor back into the wing
                aft = w.x + abs(y) * math.tan(math.radians(w.sweep_deg)) + 0.45 * w.root_chord
                lo, hi = (b[0], aft) if not pusher else (aft - 0.9 * w.root_chord, a[0])
                parts.append(
                    cylinder(
                        f"nacelle{tag}", "nacelle", "body", (lo, y, z), (hi, y, z), can_r * 1.25, note=note
                    )
                )
            xp = disc.x if p.x is not None else (b[0] + 0.012 if pusher else a[0] - 0.012)
            p_in = _prop_pitch_inches(p.prop)
            pitch = p_in * 0.0254 if p_in else 0.55 * dia
            blades, spinner = propeller(
                f"propeller{tag}",
                (xp, y, z),
                dia,
                pitch,
                hand=disc.hand,
                blades=3 if re.search(r"3[- ]?blade|tri-?blade", p.prop or "", re.I) else 2,
                note=f"{dia * 1000:.0f} x {pitch * 1000:.0f} mm, blade angle {{beta}} at 75 % radius"
                + ("" if d_in else "; size estimated from power")
                + ("" if p_in else "; pitch assumed 0.55 D"),
            )
            blades.note = blades.note.replace("{beta}", f"{blades.meta['beta_75_deg']:.1f} deg")
            parts += [blades, spinner]
    lr = model.lift_rotors
    if lr is not None and lr.count > 0:
        cg = model.cg_x
        dx = 0.62 * lr.diameter_m
        y = max(0.62 * lr.diameter_m + body_w / 2, 0.2 * w.span)
        note = "rotor and boom placement is schematic (the model does not state it)"
        for side, label in ((1, "right"), (-1, "left")):
            parts.append(
                cylinder(
                    f"rotor boom ({label})",
                    "boom",
                    "body",
                    (cg - dx - 0.03, side * y, w.z),
                    (cg + dx + 0.03, side * y, w.z),
                    r_boom,
                    note=note,
                )  # noqa: E501
            )
        k = 0
        for side in (1, -1):
            for x in [cg - dx, cg + dx][: max(1, lr.count // 2)]:
                k += 1
                blades, spinner = propeller(
                    f"lift rotor {k}",
                    (x, side * y, w.z + 0.035),
                    lr.diameter_m,
                    0.45 * lr.diameter_m,
                    thrust=(0.0, 0.0, 1.0),
                    hand=1 if (k + (side < 0)) % 2 else -1,
                    note=note + "; pitch assumed 0.45 D",
                )
                blades.kind = "rotor"
                parts += [blades, spinner]

    parts += gear_parts(model, body_w if f else 0.0, body_z if f else w.z)

    # internals: battery, payload, avionics
    t_root = section(w.airfoil).thickness * w.root_chord
    inner_z = body_z if f else w.z + 0.04 * w.root_chord
    max_w = 0.8 * body_w if f else 0.35 * w.span
    max_h = (0.8 * 1.15 * body_w) if f else 0.7 * t_root
    pod_span: tuple[float, float] | None = None
    if not f:
        held = [i.x for i in model.mass_items if not STRUCTURE.search(i.name) and i.kg >= 0.015]
        outside = [x for x in held if x < w.x - 0.02 or x > w.x + w.root_chord + 0.02]
        if outside and model.type != "flying_wing":
            # the model states no body, but its avionics sit off the wing: a pod goes round them
            # once they are placed; meanwhile keep the boxes slim, as in a fuselage
            width = max(0.07, 0.12 * w.root_chord + 0.05)
            max_w, max_h = 0.8 * width, 0.8 * 1.15 * width
            pod_span = (min(held) - 0.06, max(max(held) + 0.06, w.x + 0.8 * w.root_chord))
    inside: list[Part] = []
    if model.battery:
        b = model.battery
        inside.append(
            _box_for(b.name or "battery", "battery", b.kg, b.x, inner_z, max_w, max_h, f"{b.wh:.0f} Wh")
        )
    for item in model.mass_items:
        if model.battery and item.name == (model.battery.name or "battery"):
            continue
        if item.kg < 0.015 or STRUCTURE.search(item.name):
            continue
        kind = (
            "payload" if PAYLOAD.search(item.name) else "avionics" if AVIONICS.search(item.name) else "mass"
        )
        inside.append(
            _box_for(item.name, kind, item.kg, item.x, inner_z, max_w, max_h, f"{item.kg * 1000:.0f} g")
        )
    if pod_span is not None:
        pod = _enclose(model, inside, *pod_span)
        if pod:
            pod.name, pod.kind = "pod", "fuselage"
            pod.note = "pod sized to hold the internals (the model states no fuselage)"
            parts.append(pod)
    elif not f:
        fairing = _fairing(model, w, inside)
        if fairing:
            parts.append(fairing)
    body = next((p for p in parts if p.kind in ("fuselage", "pod")), None)
    if body is not None:
        for box_ in inside:
            out_by = _outside(body, box_)
            if out_by > 2e-3:  # under 2 mm is the mesh's own facet error
                box_.meta["outside_body_m"] = round(out_by, 4)
                box_.note = (box_.note + "; " if box_.note else "") + (
                    f"pokes {out_by * 1000:.0f} mm out of the {body.name}: check its station x, or give it a "
                    "fairing"
                )
    return parts + inside


def gear_parts(model: Model, body_w: float, attach_z: float) -> list[Part]:
    """Each ``[[gear]]`` leg: its wheel (a pair: both), and a strut from the axle up into the
    fuselage (a main-gear pair leans in to it) or, with no fuselage, straight up to the wing."""
    out: list[Part] = []
    for i, g in enumerate(model.gear):
        name = g.name or f"gear {i + 1}"
        r = g.wheel_m / 2
        half = GEAR_WHEEL_WIDTH * g.wheel_m / 2
        strut_r = max(0.0015, GEAR_STRUT_DIA / 2 * g.wheel_m)
        for side, label in ((1, "right"), (-1, "left")) if g.y > 0 else ((1, ""),):
            tag = f" ({label})" if label else ""
            y = side * g.y
            out.append(
                cylinder(
                    f"{name} wheel{tag}",
                    "gear",
                    "body",
                    (g.x, y - half, g.z),
                    (g.x, y + half, g.z),
                    r,
                    n=20,
                    note=f"{g.wheel_m * 1000:.0f} mm wheel"
                    + (", braked" if g.brake else "")
                    + (f", steers {g.steer_deg:.0f} deg" if g.steer_deg else ""),
                )
            )
            # the strut meets the wheel at its inboard face (a pair) or its hub
            hub_y = y - side * half if g.y > 0 else y
            top_y = side * min(abs(y), 0.3 * body_w) if body_w > 0 else y
            if attach_z - g.z > r:
                out.append(
                    cylinder(
                        f"{name} strut{tag}",
                        "gear",
                        "body",
                        (g.x, hub_y, g.z),
                        (g.x, top_y, attach_z),
                        strut_r,
                    )
                )
    return out


def _outside(body: Part, box_: Part) -> float:
    """How far (m) any corner of ``box_`` lies outside ``body``'s cross-section at that station
    (the body's rings, read from its vertices; 0 when it is inside)."""
    rings: dict[int, list[Vec]] = {}
    for v in body.vertices:
        rings.setdefault(round(v[0] * 2000), []).append(v)  # 0.5 mm stations
    keys = sorted(rings)
    worst = 0.0
    for x, y, z in box_.vertices:
        k = round(x * 2000)
        if k < keys[0] or k > keys[-1]:
            worst = max(worst, (keys[0] - k) / 2000 if k < keys[0] else (k - keys[-1]) / 2000)
            continue
        near = min(keys, key=lambda q: abs(q - k))
        ring = rings[near]
        zc = (max(p[2] for p in ring) + min(p[2] for p in ring)) / 2
        a = max(abs(p[1]) for p in ring) or 1e-9
        b = (max(p[2] for p in ring) - min(p[2] for p in ring)) / 2 or 1e-9
        # the bodies are superellipses (exponent 2.6): test against that shape, not an ellipse
        r = (abs(y / a) ** 2.6 + abs((z - zc) / b) ** 2.6) ** (1 / 2.6)
        if r > 1:
            worst = max(worst, (r - 1) * min(a, b))
    return worst


def fit_warnings(parts: list[Part]) -> list[str]:
    """What the 3-D model shows does not fit: internals outside the body."""
    return [
        f"{p.name}: {p.note.split('; ')[-1]}"
        for p in parts
        if p.group == "internal" and "outside_body_m" in p.meta
    ]


def wing_depth(w: Surface, x: float) -> tuple[float, float]:
    """(lower z, upper z) of the wing's root section at station ``x`` (incidence ignored, as for
    fitting boxes in); (0, 0) off the chord."""
    sec = section(w.airfoil)
    xc = (x - w.x) / w.root_chord
    if not 0.0 <= xc <= 1.0:
        return 0.0, 0.0
    zc, _ = sec.camber(xc)
    ht = naca_thickness(xc, sec.thickness)
    return w.z + (zc - ht) * w.root_chord, w.z + (zc + ht) * w.root_chord


def _enclose(
    model: Model, boxes: list[Part], lo: float | None = None, hi: float | None = None
) -> Part | None:
    """A body of the fuselage's profile that holds ``boxes`` (and spans ``lo``..``hi`` if
    given): the profile is full width over 22-55 % of its length and still ~85 % of it over
    12-67 %, so the boxes go there and the width carries the margin."""
    if not boxes:
        return None
    x0 = min(v[0] for b in boxes for v in b.vertices)
    x1 = max(v[0] for b in boxes for v in b.vertices)
    wide = max(abs(v[1]) for b in boxes for v in b.vertices) * 2
    zt = max(v[2] for b in boxes for v in b.vertices)
    zb = min(v[2] for b in boxes for v in b.vertices)
    length = (x1 - x0) / 0.55 + 0.02
    start = x0 - 0.12 * length - 0.01
    if lo is not None and hi is not None:
        start, end = min(start, lo), max(start + length, hi)
        length = end - start
    width = max(wide, (zt - zb) / 1.15) / 0.85 + 0.01
    return fuselage_part(
        dataclasses.replace(model, fuselage=Fuselage(length=length, width=width, x=start)), (zt + zb) / 2
    )


def _fairing(model: Model, w: Surface, boxes: list[Part]) -> Part | None:
    """A centre fairing round the internals that need more depth than the wing has where they
    sit (a flying wing's battery bay hump). None when everything fits inside the skin."""
    worst, out = 0.0, []
    for b in boxes:
        xs = [v[0] for v in b.vertices]
        zs = [v[2] for v in b.vertices]
        for x in (min(xs), (min(xs) + max(xs)) / 2, max(xs)):
            lo, hi = wing_depth(w, x)
            over = max(max(zs) - hi, lo - min(zs))
            if over > 1e-3:
                worst = max(worst, over)
                out.append(b)
                break
    if not out:
        return None
    pod = _enclose(model, out)
    if not pod:
        return None
    pod.name, pod.kind = "fairing", "pod"
    pod.note = (
        f"centre fairing: {', '.join(b.name for b in out)} need up to {worst * 1000:.0f} mm more depth "
        "than the wing has where they sit (sized from mass and typical density)"
    )
    return pod


def mesh(model: Model) -> dict:
    """The model as JSON for the app: parts, feature edges, markers and checks."""
    parts = build(model)
    lo = [min(p[i] for part in parts for p in part.vertices) for i in range(3)]
    hi = [max(p[i] for part in parts for p in part.vertices) for i in range(3)]
    w = model.wing
    outer = [
        p
        for p in parts
        if p.group not in ("internal", "structure") and p.kind not in ("prop", "rotor", "spinner")
    ]
    return {
        "codename": model.codename,
        "revision": model.revision,
        "name": model.name,
        "frame": "x aft, y right, z up; metres; origin at the model's datum",
        "parts": [p.to_json() for p in parts],
        "bounds": {"min": [round(v, 5) for v in lo], "max": [round(v, 5) for v in hi]},
        "markers": {
            "cg": [round(model.cg_x, 5), 0.0, 0.0],
            "mac": {
                "x": round(w.mac_x, 5),
                "y": round(w.mac_y, 5),
                "z": round(w.z, 5),
                "chord": round(w.mac, 5),
            },
        },
        "stats": {
            "parts": len(parts),
            "triangles": sum(len(p.indices) for p in parts),
            "wetted_area_m2": round(sum(p.area() for p in outer), 5),
            "enclosed_volume_m3": round(sum(p.volume() for p in outer), 8),
            "closed": all(p.is_closed() for p in parts),
            "overall_m": [round(hi[i] - lo[i], 4) for i in range(3)],
        },
        "fit": fit_warnings(parts),
    }


# ---------------------------------------------------------------------------------- export
def to_obj(parts: list[Part]) -> str:
    out = ["# SwarmNet model: x aft, y right, z up, metres"]
    base = 1
    for p in parts:
        out.append(f"o {p.name.replace(' ', '_')}")
        out += [f"v {v[0]:.6f} {v[1]:.6f} {v[2]:.6f}" for v in p.vertices]
        out += [f"vn {n[0]:.4f} {n[1]:.4f} {n[2]:.4f}" for n in p.normals]
        out += [
            f"f {a + base}//{a + base} {b + base}//{b + base} {c + base}//{c + base}" for a, b, c in p.indices
        ]
        base += len(p.vertices)
    return "\n".join(out) + "\n"


def to_stl(parts: list[Part]) -> bytes:
    """Binary STL of all parts (millimetres, as slicers expect)."""
    tris = [(p, t) for p in parts for t in p.indices]
    out = [b"SwarmNet model, millimetres".ljust(80, b" "), struct.pack("<I", len(tris))]
    for p, (a, b, c) in tris:
        v = [p.vertices[i] for i in (a, b, c)]
        n = _unit(_cross(_sub(v[1], v[0]), _sub(v[2], v[0])))
        out.append(struct.pack("<12fH", *n, *(k * 1000 for q in v for k in q), 0))
    return b"".join(out)


ROLE_COLOR = {
    "surfaces": (0.86, 0.88, 0.90, 1.0),
    "body": (0.74, 0.77, 0.80, 1.0),
    "propulsion": (0.30, 0.32, 0.36, 1.0),
    "internal": (0.53, 0.98, 0.61, 1.0),
    "structure": (0.78, 0.64, 0.42, 1.0),
    "harness": (0.91, 0.36, 0.36, 1.0),
}


def to_gltf(parts: list[Part], name: str = "model") -> str:
    """glTF 2.0 (one JSON file, buffer embedded): y up in glTF, so x_gltf = -x, y_gltf = z,
    z_gltf = y keeps the nose forward and the model upright in any glTF viewer."""
    conv = lambda v: (-v[0], v[2], v[1])  # noqa: E731
    blob = bytearray()
    views, accessors, meshes, nodes, materials = [], [], [], [], []
    for group, rgba in ROLE_COLOR.items():
        materials.append(
            {
                "name": group,
                "pbrMetallicRoughness": {
                    "baseColorFactor": list(rgba),
                    "metallicFactor": 0.1,
                    "roughnessFactor": 0.6,
                },
            }
        )  # noqa: E501
    groups = list(ROLE_COLOR)

    def view(data: bytes, target: int) -> int:
        while len(blob) % 4:
            blob.append(0)
        views.append({"buffer": 0, "byteOffset": len(blob), "byteLength": len(data), "target": target})
        blob.extend(data)
        return len(views) - 1

    for p in parts:
        vs = [conv(v) for v in p.vertices]
        ns = [conv(n) for n in p.normals]
        # conv is a reflection (det -1): swap two indices to keep faces outward
        idx = [i for a, b, c in p.indices for i in (a, c, b)]
        pv = view(struct.pack(f"<{3 * len(vs)}f", *(c for v in vs for c in v)), 34962)
        nv = view(struct.pack(f"<{3 * len(ns)}f", *(c for n in ns for c in n)), 34962)
        iv = view(struct.pack(f"<{len(idx)}I", *idx), 34963)
        lo = [min(v[i] for v in vs) for i in range(3)]
        hi = [max(v[i] for v in vs) for i in range(3)]
        accessors += [
            {"bufferView": pv, "componentType": 5126, "count": len(vs), "type": "VEC3", "min": lo, "max": hi},
            {"bufferView": nv, "componentType": 5126, "count": len(ns), "type": "VEC3"},
            {"bufferView": iv, "componentType": 5125, "count": len(idx), "type": "SCALAR"},
        ]
        k = len(accessors) - 3
        meshes.append(
            {
                "name": p.name,
                "primitives": [
                    {
                        "attributes": {"POSITION": k, "NORMAL": k + 1},
                        "indices": k + 2,
                        "material": groups.index(p.group),
                    }
                ],
            }
        )  # noqa: E501
        nodes.append({"name": p.name, "mesh": len(meshes) - 1})
    doc = {
        "asset": {"version": "2.0", "generator": "swarmnet.design.geometry"},
        "scene": 0,
        "scenes": [{"name": name, "nodes": list(range(len(nodes)))}],
        "nodes": nodes,
        "meshes": meshes,
        "materials": materials,
        "accessors": accessors,
        "bufferViews": views,
        "buffers": [
            {
                "byteLength": len(blob),
                "uri": "data:application/octet-stream;base64," + base64.b64encode(bytes(blob)).decode(),
            }
        ],  # noqa: E501
    }
    return json.dumps(doc)
