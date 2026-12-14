"""Shared build123d helpers for the printable airframes in cad/ (TWX, STX) and the balance minis.

Frame: millimetres. X = -station (the nose is at X = 0, the tail runs toward -X), Y to the right
wing, Z up. Lifting surfaces come from the fleet files (fleet/models/<CODE>/rev-NNN.toml), so
the parts and the aerodynamic analysis describe the same aircraft.

Not part of the SwarmNet package: run with cad/.venv (build123d is not a project dependency).
"""

from __future__ import annotations

import json
import math
import sys
import tomllib
from collections import Counter
from pathlib import Path

from build123d import (
    Axis,
    Box,
    Compound,
    Edge,
    Face,
    Plane,
    Pos,
    Solid,
    Vector,
    Wire,
    export_step,
    revolve,
)
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.BRepTools import BRepTools
from OCP.IMeshTools import IMeshTools_Parameters
from OCP.StlAPI import StlAPI_Writer

ROOT = Path(__file__).resolve().parents[1]

# ------------------------------------------------------------------ print and materials
PRINT_BED = 250.0  # longest printed part, mm
LWPLA_DENSITY = 0.60  # g/cm3, foamed LW-PLA (unfoamed ~1.24)
PETG_DENSITY = 1.27  # horns and motor mounts, printed solid
PLA_DENSITY = 1.24  # plain PLA at 100 % infill (the balance minis)
SKIN = 0.6  # effective skin of solid-modelled LW-PLA parts, mm
VASE_W = 0.5  # spiral-vase wall: one extrusion line, mm
CARBON_MAX = 1000.0  # longest carbon piece you can buy, mm

# ------------------------------------------------------------------ hardware
INSERT_HOLE, INSERT_DEPTH = 4.0, 6.0  # M3 heat-set insert (4.0 mm hole, 5.7 mm long)
BOSS_D = 8.0  # boss around an insert
M3_CLEAR, M3_HEAD = 3.4, 6.2  # clearance hole and counterbore for socket/button heads
SERVO_SCREW_PILOT = 1.6  # the self-tapping screws supplied with the servo

# MG90S / SG90 (same case and mounting). h is measured up from the bottom of the case.
SERVO_L, SERVO_W, SERVO_H = 22.8, 12.4, 22.7
SERVO_TAB_L, SERVO_TAB_H0, SERVO_TAB_T = 32.5, 15.7, 2.5
SERVO_HOLES = 27.8  # tab hole spacing
SERVO_SHAFT_FROM_END, SERVO_SHAFT_TOP = 6.2, 28.5
SERVO_FIT = 0.3  # pocket clearance per side

ROD_FIT = 0.2  # hole = rod + this
HINGE_GAP = 1.5

AIRFOILS = {
    "naca2412": (0.02, 0.4, 0.12),
    "naca0009": (0.0, 0.4, 0.09),
    "naca0012": (0.0, 0.4, 0.12),
    "naca4412": (0.04, 0.4, 0.12),
    "naca4409": (0.04, 0.4, 0.09),
}


# ------------------------------------------------------------------ bookkeeping
class Build:
    def __init__(self):
        self.parts: dict[str, tuple[object, str]] = {}  # name -> (solid, kind)
        self.hw: Counter = Counter()
        self.carbon: list[tuple[str, str, float]] = []  # (name, stock, length)
        self.pushrods: list[tuple[str, float]] = []
        self.features: dict[str, list] = {}  # hole purpose -> cutter solids (for the colour view)
        self.orient: dict[str, dict] = {}  # print rotation when it differs from slice_mk4.ORIENT
        self.skin: dict[str, object] = {}  # vase parts: the single printed wall (mass, overlaps)
        self.notes: list[str] = []  # build steps the BOM lists (cut lines, drill marks)

    def add(self, name, solid, kind, skin=None):
        """kind 'vase': solid is the outer body the slicer spirals around; skin the wall it prints."""
        self.parts[name] = (solid, kind)
        if skin is not None:
            self.skin[name] = skin

    def f(self, purpose, solid):
        """Record a cutter under its purpose (a FEATURES key) and return it unchanged."""
        assert purpose in FEATURES, purpose
        self.features.setdefault(purpose, []).append(solid)
        return solid


# What every hole, slot and pocket is for; cad/load_parts.py colours them with these RGB.
FEATURES = {
    "carbon": ("Carbon spar and rod holes", (0.85, 0.1, 0.1)),
    "screw": ("M3 screw clearance holes and counterbores", (0.1, 0.35, 0.95)),
    "insert": ("M3 heat-set insert holes", (1.0, 0.85, 0.0)),
    "servo": ("Servo pockets and servo screw holes", (0.6, 0.2, 0.85)),
    "slot": ("Hinge slots, horn key slots, fin socket", (0.1, 0.75, 0.25)),
    "pushrod": ("Pushrod tunnels and horn pushrod holes", (0.0, 0.8, 0.85)),
    "wiring": ("Wire channels and lead holes", (1.0, 0.5, 0.0)),
    "equipment": ("Hatch, battery strap, velcro and camera openings", (1.0, 0.4, 0.7)),
}


# ------------------------------------------------------------------ primitives
def P(s, y, z):
    """Station / y / z (mm) to model coordinates."""
    return (-s, y, z)


def cyl(p0, p1, d):
    v = Vector(p1) - Vector(p0)
    return Solid.make_cylinder(d / 2, v.length, Plane(origin=p0, z_dir=v))


def slab(s0, s1, y0, y1, z0, z1):
    return Pos(-(s0 + s1) / 2, (y0 + y1) / 2, (z0 + z1) / 2) * Box(s1 - s0, abs(y1 - y0), z1 - z0)


def rod_y(s, z, d, y0, y1):
    return cyl(P(s, y0, z), P(s, y1, z), d)


def prism(pts, direction):
    return Solid.extrude(Face(Wire.make_polygon([Vector(p) for p in pts], close=True)), Vector(direction))


def fuse(solids):
    out = solids[0]
    for s in solids[1:]:
        out = out + s
    return out


def radial(s, theta_deg, r):
    t = math.radians(theta_deg)
    return P(s, r * math.sin(t), r * math.cos(t))


# ------------------------------------------------------------------ fleet data
def load(code: str, rev: int | None) -> dict:
    fleet = ROOT / "fleet" / "models" / code
    files = sorted(fleet.glob("rev-*.toml"))
    if not files:
        sys.exit(f"no revisions in {fleet}")
    path = files[-1] if rev is None else fleet / f"rev-{rev:03d}.toml"
    data = tomllib.loads(path.read_text())
    data["_path"] = path
    return data


def surface(data: dict, role: str) -> dict:
    s = next(s for s in data["surface"] if s["role"] == role)
    mm = ("x", "y", "z", "span", "root_chord", "tip_chord")
    return {k: (v * 1000 if k in mm else v) for k, v in s.items()}


# ------------------------------------------------------------------ airfoils and surfaces
def naca(name: str, chord: float, te_min: float = 0.8):
    """f(x) -> (upper, lower, camber) in chord fractions, trailing edge thickened to te_min mm."""
    try:
        m, p, t = AIRFOILS[name]
    except KeyError:
        sys.exit(f"airfoil {name!r} has no NACA definition here; add it to AIRFOILS")
    te_nat = 10 * t * (0.2969 - 0.1260 - 0.3516 + 0.2843 - 0.1015)
    extra = max(0.0, (te_min / chord - te_nat) / 2)

    def at(x: float):
        x = min(max(x, 0.0), 1.0)
        yt = (
            5 * t * (0.2969 * math.sqrt(x) - 0.1260 * x - 0.3516 * x**2 + 0.2843 * x**3 - 0.1015 * x**4)
            + extra * x
        )
        if m == 0:
            yc = dy = 0.0
        elif x < p:
            yc, dy = m / p**2 * (2 * p * x - x * x), 2 * m / p**2 * (p - x)
        else:
            yc = m / (1 - p) ** 2 * ((1 - 2 * p) + 2 * p * x - x * x)
            dy = 2 * m / (1 - p) ** 2 * (p - x)
        th = math.atan(dy)
        return (
            (x - yt * math.sin(th), yc + yt * math.cos(th)),
            (x + yt * math.sin(th), yc - yt * math.cos(th)),
            yc,
        )

    return at


def outline(pts_up, pts_lo, a):
    """Closed wire from upper and lower point lists running a -> b."""
    edges = []
    if a <= 0.0:
        edges.append(Edge.make_spline(pts_up[::-1] + pts_lo[1:]))
    else:
        edges.append(Edge.make_spline(pts_up[::-1]))
        edges.append(Edge.make_line(pts_up[0], pts_lo[0]))
        edges.append(Edge.make_spline(pts_lo))
    edges.append(Edge.make_line(pts_lo[-1], pts_up[-1]))
    return Wire(edges)


class Section:
    """One airfoil station of a lifting surface, placed in the aircraft frame (mm)."""

    def __init__(self, af, span, x_le, chord, z, inc_deg=0.0, vertical=False, te_min=0.8):
        self.f = naca(af, chord, te_min)
        self.span, self.x_le, self.c, self.z = span, x_le, chord, z
        self.inc = math.radians(inc_deg)
        self.vertical = vertical

    def point(self, xc, zc):
        dx, dz = (xc - 0.25) * self.c, zc * self.c
        rx = dx * math.cos(self.inc) + dz * math.sin(self.inc)
        rz = -dx * math.sin(self.inc) + dz * math.cos(self.inc)
        X = -(self.x_le + 0.25 * self.c + rx)
        return (X, -rz, self.z + self.span) if self.vertical else (X, self.span, self.z + rz)

    def frac(self, station):
        return (station - self.x_le) / self.c

    def camber(self, xc):
        return self.point(xc, self.f(xc)[2])

    def upper(self, xc):
        return self.point(*self.f(xc)[0])

    def lower(self, xc):
        return self.point(*self.f(xc)[1])

    def wire(self, a=0.0, b=1.0, n=48):
        xs = [a + (b - a) * (1 - math.cos(math.pi * i / n)) / 2 for i in range(n + 1)]
        return outline([self.upper(x) for x in xs], [self.lower(x) for x in xs], a)


def loft(sections, a=0.0, b=1.0):
    return Solid.loft([s.wire(a, b) for s in sections], ruled=True)


def tail_sections(S: dict, F: dict, te_min=0.8):
    """Stab (R, L) and fin sections from the fleet surfaces (mm): tapered, swept on the 40 %
    line for the stab, on the leading edge for the fin."""
    stab = {}
    for sy, tag in ((1, "R"), (-1, "L")):
        tip_le = S["x"] + (S["root_chord"] - S["tip_chord"]) * 0.6
        stab[tag] = [
            Section(S["airfoil"], 0.0, S["x"], S["root_chord"], S.get("z", 0.0), te_min=te_min),
            Section(S["airfoil"], sy * S["span"] / 2, tip_le, S["tip_chord"], S.get("z", 0.0), te_min=te_min),
        ]
    fin_tip_le = F["x"] + F["span"] * math.tan(math.radians(F.get("sweep_deg", 0.0)))
    fin = [
        Section(F["airfoil"], 0.0, F["x"], F["root_chord"], F.get("z", 0.0), vertical=True, te_min=te_min),
        Section(
            F["airfoil"], F["span"], fin_tip_le, F["tip_chord"], F.get("z", 0.0), vertical=True, te_min=te_min
        ),
    ]
    return stab, fin


def revolve_profile(pts_sr, y=0.0, z=0.0):
    """Solid of revolution about the line (y, z) along X; (station, radius) front to back."""
    pts = [(-s, 0.0, r) for s, r in pts_sr]
    edges = [Edge.make_spline(pts)]
    tail, nose = pts[-1], pts[0]
    if tail[2] > 1e-6:
        edges.append(Edge.make_line(tail, (tail[0], 0, 0)))
    edges.append(Edge.make_line((tail[0], 0, 0), (nose[0], 0, 0)))
    if nose[2] > 1e-6:
        edges.append(Edge.make_line((nose[0], 0, 0), nose))
    return Pos(0, y, z) * revolve(Face(Wire(edges)), Axis.X, 360)


def spinner(hub_s, d, length, y=0.0, z=0.0):
    """Spinner cone whose base is at station hub_s, pointing forward."""
    r = d / 2
    pts = [
        (hub_s - length, 0.0),
        (hub_s - length + 0.07 * length, 0.2 * r),
        (hub_s - length + 0.29 * length, 0.57 * r),
        (hub_s - 0.43 * length, 0.87 * r),
        (hub_s - 0.18 * length, 0.98 * r),
        (hub_s - 0.5, r),
    ]
    return revolve_profile(pts, y=y, z=z)


# ------------------------------------------------------------------ bought parts (reference)
def servo_body(origin, long_axis, up, shaft_end):
    """MG90S/SG90 envelope. origin = case-bottom centre; long_axis/up unit vectors (model frame);
    shaft_end = +1 or -1 along long_axis. Returns (solid, shaft_top_point)."""
    o, ax, up = Vector(origin), Vector(long_axis), Vector(up)
    side = ax.cross(up)

    def g(u, w, h):
        return o + ax * u + side * w + up * h

    def box(u0, u1, w0, w1, h0, h1):
        pts = [g(u0, w0, h0), g(u1, w0, h0), g(u1, w1, h0), g(u0, w1, h0)]
        return prism(pts, up * (h1 - h0))

    case = box(-SERVO_L / 2, SERVO_L / 2, -SERVO_W / 2, SERVO_W / 2, 0, SERVO_H)
    tabs = box(
        -SERVO_TAB_L / 2, SERVO_TAB_L / 2, -SERVO_W / 2, SERVO_W / 2, SERVO_TAB_H0, SERVO_TAB_H0 + SERVO_TAB_T
    )
    su = shaft_end * (SERVO_L / 2 - SERVO_SHAFT_FROM_END)
    tower = cyl(g(su, 0, SERVO_H - 0.1), g(su, 0, SERVO_SHAFT_TOP), 5.0)
    return case + tabs + tower, g(su, 0, SERVO_SHAFT_TOP)


def servo_pocket(origin, long_axis, up, top=5.0):
    """Cutter for an MG90S/SG90 with its tabs resting on a face at h = SERVO_TAB_H0 + SERVO_TAB_T
    (screws go into the face) and the case on the -up side of that face. The cutter runs
    `top` mm past the top of the case."""
    o, ax, up = Vector(origin), Vector(long_axis), Vector(up)
    side = ax.cross(up)
    f = SERVO_FIT

    def g(u, w, h):
        return o + ax * u + side * w + up * h

    def box(u0, u1, w0, w1, h0, h1):
        return prism([g(u0, w0, h0), g(u1, w0, h0), g(u1, w1, h0), g(u0, w1, h0)], up * (h1 - h0))

    body = box(-SERVO_L / 2 - f, SERVO_L / 2 + f, -SERVO_W / 2 - f, SERVO_W / 2 + f, -0.6, SERVO_H + top)
    tab = box(
        -SERVO_TAB_L / 2 - f,
        SERVO_TAB_L / 2 + f,
        -SERVO_W / 2 - f,
        SERVO_W / 2 + f,
        SERVO_TAB_H0 - 0.1,
        SERVO_H + top,
    )
    holes = [
        cyl(g(u, 0, SERVO_TAB_H0 + 0.5), g(u, 0, SERVO_TAB_H0 - 8), SERVO_SCREW_PILOT)
        for u in (-SERVO_HOLES / 2, SERVO_HOLES / 2)
    ]
    return fuse([body, tab] + holes)


def prop(center, sign, d, pitch, shaft=3.17, pivot_r=None):
    """Two-blade prop for clearance and looks (buy the real one, never print it). Blade angle
    follows the geometric pitch. With pivot_r it is a folding prop: a yoke with two fork cheeks,
    and each blade's flat root tab sits between them on a 2 mm pivot pin. Without it, a fixed
    prop with a solid hub."""
    R = d / 2
    c0 = Vector(center)
    ea, et, er = Vector(-1, 0, 0), Vector(0, sign, 0), Vector(0, 0, 1)

    def g(a, t, r):
        return c0 + ea * a + et * t + er * r

    def box(a0, a1, t0, t1, r0, r1):
        return prism([g(a0, t0, r0), g(a1, t0, r0), g(a1, t1, r0), g(a0, t1, r0)], er * (r1 - r0))

    r_root = 0.19 if pivot_r else 0.12
    if pivot_r:
        hub = box(-4, 4, -4.4, 4.4, -12, 12)  # centre block on the shaft
        for t0, t1 in ((2.2, 4.4), (-4.4, -2.2)):  # fork cheeks
            hub += box(-4, 4, t0, t1, -pivot_r - 4, pivot_r + 4)
    else:
        hub = cyl(g(-0.25 * R * 0.12 - 3, 0, 0), g(0.25 * R * 0.12 + 3, 0, 0), 2.2 * r_root * R)
    hub -= cyl(g(-8, 0, 0), g(8, 0, 0), shaft)
    chord = [
        (r_root, 0.12),
        (0.3, 0.16),
        (0.45, 0.17),
        (0.6, 0.155),
        (0.75, 0.13),
        (0.9, 0.095),
        (0.985, 0.055),
    ]
    wires = []
    for x, cr in chord:
        r, c = x * R, cr * R
        beta = math.atan(pitch / (2 * math.pi * r))
        dvec = et * -math.cos(beta) + ea * -math.sin(beta)
        n = et * -math.sin(beta) + ea * math.cos(beta)
        f = naca("naca4409", c, te_min=0.6)
        base = c0 + er * r
        xs = [(1 - math.cos(math.pi * i / 24)) / 2 for i in range(25)]
        up = [base + dvec * ((f(t)[0][0] - 0.3) * c) + n * (f(t)[0][1] * c) for t in xs]
        lo = [base + dvec * ((f(t)[1][0] - 0.3) * c) + n * (f(t)[1][1] * c) for t in xs]
        wires.append(outline(up, lo, 0.0))
    blade = Solid.loft(wires, ruled=False)
    if pivot_r:
        blade += box(-4, 4, -2.0, 2.0, pivot_r - 3.5, r_root * R + 4)  # root tab between the cheeks
        blade += cyl(g(0, -4.6, pivot_r), g(0, 4.6, pivot_r), 2.0)  # pivot pin
    return hub + blade + blade.rotate(Axis(c0, (1, 0, 0)), 180)


# ------------------------------------------------------------------ horns and hinges
def horn(hinge_pt, aft, out, normal, rod_u):
    """PETG control horn: plate in the (aft, out) plane, 3 pushrod holes, keys into slots.
    hinge_pt is on the control surface skin at the hinge line; rod_u is how far aft of it the
    surface's torque rod runs, and the keys stop short of it. Returns (horn, slot, middle
    pushrod hole point, pushrod hole cutter)."""
    o, a, v, w = Vector(hinge_pt), Vector(aft), Vector(out), Vector(normal)

    def g(u, vv, ww=0.0):
        return o + a * u + v * vv + w * ww

    def box(u0, u1, v0, v1, w0, t):
        return prism([g(u0, v0, w0), g(u1, v0, w0), g(u1, v1, w0), g(u0, v1, w0)], w * t)

    spans = [(u0, u1) for u0, u1 in ((3.0, rod_u - 3.0), (rod_u + 3.0, 17.0)) if u1 - u0 >= 2.5]
    if not spans:
        spans = [(3.0, 17.0)] if not 0 < rod_u < 20 else []
    plate = prism([g(2, 0, -1), g(18, 0, -1), g(5, 18, -1), g(-4, 18, -1), g(1, 0, -1)], w * 2)
    h = plate + box(2, 18, 0, 1.5, -4, 8)
    for u0, u1 in spans:
        h += box(u0, u1, -4, 0.5, -1, 2)
    holes = fuse([cyl(g(1, depth, -2), g(1, depth, 2), 1.6) for depth in (10, 13, 16)])
    h -= holes
    slot = fuse([box(u0 - 0.2, u1 + 0.2, -4.2, 1.5, -1.15, 2.3) for u0, u1 in spans])
    return h, slot, g(1, 13), holes


def hinge_slots(points, along, across, length=16.0):
    """1 mm CA-hinge slots, `length` wide, 10 mm into each side of the gap."""
    out = []
    for p in points:
        c, a, b = Vector(p), Vector(along), Vector(across)
        n = a.cross(b)
        h = length / 2
        pts = [
            c - a * 10 - b * h - n * 0.5,
            c + a * 10 - b * h - n * 0.5,
            c + a * 10 + b * h - n * 0.5,
            c - a * 10 + b * h - n * 0.5,
        ]
        out.append(prism(pts, n * 1.0))
    return fuse(out)


# ------------------------------------------------------------------ output
def grams(solid, kind):
    if kind in ("shell", "vase"):  # vase: pass the skin
        return solid.volume / 1000 * LWPLA_DENSITY
    if kind == "solid":
        return solid.area * SKIN / 1000 * LWPLA_DENSITY
    if kind == "petg":
        return solid.volume / 1000 * PETG_DENSITY
    if kind == "pla":
        return solid.volume / 1000 * PLA_DENSITY
    return 0.0


MATERIAL = {"petg": "PETG", "pla": "PLA", "shell": "LW-PLA", "solid": "LW-PLA", "vase": "LW-PLA"}


def report(B: Build) -> list[str]:
    lines, total = [], 0.0
    for name in sorted(B.parts):
        solid, kind = B.parts[name]
        if kind == "ref":
            continue
        size = sorted(solid.bounding_box().size, reverse=True)
        g = grams(B.skin.get(name, solid), kind)
        total += g
        fit = "ok" if size[0] <= PRINT_BED else "TOO LONG"
        nsol = len(solid.solids())
        bad = "" if nsol == 1 and solid.is_valid else f"  !! {nsol} solids, valid={solid.is_valid}"
        dims = f"{size[0]:6.0f} x {size[1]:4.0f} x {size[2]:4.0f} mm"
        lines.append(f"{name:15s} {MATERIAL[kind]:6s} {dims} ~{g:5.1f} g {fit}{bad}")
    lines.append(f"{'printed total':15s} ~{total:.0f} g")
    return lines


def bom(B: Build, code: str, rev: int, script: str, pushrod_note: str) -> str:
    out = [
        f"# {code} rev {rev}: bill of materials",
        "",
        f"Generated by `{script}`; do not edit by hand.",
        "",
        "## Printed parts",
        "",
        "| Part | Material | Size (mm) | Est. mass (g) |",
        "|---|---|---|---|",
    ]
    for name in sorted(B.parts):
        solid, kind = B.parts[name]
        if kind == "ref":
            continue
        sz = sorted(solid.bounding_box().size, reverse=True)
        size = f"{sz[0]:.0f} x {sz[1]:.0f} x {sz[2]:.0f}"
        how = " (spiral vase)" if kind == "vase" else ""
        g = grams(B.skin.get(name, solid), kind)
        out.append(f"| {name} | {MATERIAL[kind]}{how} | {size} | {g:.1f} |")
    out += [
        "",
        "## Carbon (every piece <= 1000 mm)",
        "",
        "| Use | Stock | Cut length (mm) |",
        "|---|---|---|",
    ]
    for name, stock, length in B.carbon:
        flag = "" if length <= CARBON_MAX else " **too long**"
        out.append(f"| {name} | {stock} | {length:.0f}{flag} |")
    out += ["", "## Hardware and electronics", "", "| Item | Qty |", "|---|---|"]
    out += [f"| {k} | {v} |" for k, v in sorted(B.hw.items())]
    if B.notes:
        out += ["", "## Build steps", ""] + [f"- {n}" for n in B.notes]
    out += ["", f"## Pushrods ({pushrod_note})", "", "| Surface | Length (mm) |", "|---|---|"]
    out += [f"| {n} | {length:.0f} |" for n, length in B.pushrods]
    return "\n".join(out) + "\n"


def write_stl(solid, path: Path, deflection=0.02, angle=0.1) -> None:
    """Binary STL meshed to an absolute chordal deflection in mm (build123d's export_stl
    uses a size-relative one, which left thin control surfaces ~1 mm off)."""
    BRepTools.Clean_s(solid.wrapped)
    prm = IMeshTools_Parameters()
    prm.Deflection, prm.Angle, prm.Relative, prm.InParallel = deflection, angle, False, True
    BRepMesh_IncrementalMesh(solid.wrapped, prm)
    w = StlAPI_Writer()
    w.ASCIIMode = False
    if not w.Write(solid.wrapped, str(path)):
        raise RuntimeError(f"could not write {path}")


def check(B: Build) -> list[str]:
    """Every pair of parts whose boxes touch: report any shared volume over 1 mm3."""
    names = sorted(B.parts)
    body = {n: B.skin.get(n, B.parts[n][0]) for n in names}
    boxes = {n: body[n].bounding_box() for n in names}
    out = []
    for i, a in enumerate(names):
        for b in names[i + 1 :]:
            if a.startswith("REF_") and b.startswith("REF_"):
                continue
            ba, bb = boxes[a], boxes[b]
            if any(
                tuple(ba.max)[k] < tuple(bb.min)[k] or tuple(bb.max)[k] < tuple(ba.min)[k] for k in range(3)
            ):
                continue
            v = (body[a] & body[b]).volume
            if v > 1.0:
                out.append(f"OVERLAP {a} x {b}: {v:.1f} mm3")
    return out


def finish(B: Build, code: str, rev: int, out: Path, args, script: str, pushrod_note: str) -> int:
    """Report, check and export a build: print/*.stl, ref/*.stl, features/, STEP and BOM.md."""
    print("\n".join(report(B)))
    status = 0
    if any(max(s.bounding_box().size) > PRINT_BED for s, k in B.parts.values() if k != "ref"):
        status = 1
    if any(length > CARBON_MAX for _, _, length in B.carbon):
        print("a carbon piece is longer than CARBON_MAX")
        status = 1
    if args.check:
        problems = check(B)
        print("\n".join(problems) if problems else "no overlaps between any parts")
        status = status or (1 if problems else 0)
    if args.no_export:
        return status
    for sub in ("print", "ref", "features"):
        (out / sub).mkdir(parents=True, exist_ok=True)
    for name, (solid, kind) in B.parts.items():
        write_stl(solid, out / ("ref" if kind == "ref" else "print") / f"{name}.stl")
    kinds = out / "print" / "kinds.json"  # cad/slice_mk4.py reads it (vase parts, orientation)
    old = json.loads(kinds.read_text()) if kinds.exists() else {}
    old.update({n: {"kind": k, "orient": B.orient.get(n)} for n, (_, k) in B.parts.items() if k != "ref"})
    kinds.write_text(json.dumps(old, indent=1))
    if args.only is None:  # every hole by purpose, for the colour-coded view (load_parts.py)
        for purpose, solids in B.features.items():
            write_stl(Compound(children=solids), out / "features" / f"{purpose}.stl")
        legend = {k: {"label": FEATURES[k][0], "rgb": FEATURES[k][1]} for k in B.features}
        (out / "features" / "legend.json").write_text(json.dumps(legend, indent=1))
        children = []
        for name, (solid, _) in B.parts.items():
            solid.label = name
            children.append(solid)
        export_step(Compound(children=children), str(out / f"{code}_rev-{rev:03d}.step"))
        (out / "BOM.md").write_text(bom(B, code, rev, script, pushrod_note))
    print(f"wrote {len(B.parts)} parts to {out}")
    return status
