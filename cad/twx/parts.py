"""TWX printable parts in build123d (solid CAD, STEP + STL), with hardware and a BOM.

The wing, tail and fin come from the fleet file (fleet/models/TWX/rev-NNN.toml), so the
printed parts and the aerodynamic analysis describe the same aircraft. Construction details
(fuselage shape, joints, carbon, servos, motors) are the constants below. Dimensions of
bought parts (MG90S, A2212, inserts) are from datasheets and listings: check them with
calipers before printing and change the constants if yours differ.

Run with the CAD environment (build123d is not a project dependency):
    cad/.venv/bin/python cad/twx/parts.py                 # latest revision, all parts
    cad/.venv/bin/python cad/twx/parts.py --only WING_R3 AILERON_R1
    cad/.venv/bin/python cad/twx/parts.py --check         # also check every pair for overlap
Writes cad/twx/out/rev-NNN/print/<PART>.stl (printed), ref/<PART>.stl (bought parts, for
clearance), TWX_rev-NNN.step (everything) and BOM.md, and prints a part table.

Axes: millimetres. X = -station: the nose is at X = 0 and the tail runs toward -X.
Y to the right wing, Z up. Import the STLs into Blender at scale 0.001 to view them.
"""

from __future__ import annotations

import argparse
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

ROOT = Path(__file__).resolve().parents[2]
FLEET = ROOT / "fleet" / "models" / "TWX"

# ------------------------------------------------------------------ print and materials
PRINT_BED = 250.0  # longest printed part, mm
LWPLA_DENSITY = 0.60  # g/cm3, foamed LW-PLA (unfoamed ~1.24)
PETG_DENSITY = 1.27  # horns and motor mounts, printed solid
SKIN = 0.6  # effective skin of solid-modelled LW-PLA parts, mm
CARBON_MAX = 1000.0  # longest carbon piece you can buy, mm

# ------------------------------------------------------------------ hardware
INSERT_HOLE, INSERT_DEPTH = 4.0, 6.0  # M3 heat-set insert (4.0 mm hole, 5.7 mm long)
BOSS_D = 8.0  # boss around an insert
M3_CLEAR, M3_HEAD = 3.4, 6.2  # clearance hole and counterbore for socket/button heads
SERVO_SCREW_PILOT = 1.6  # the self-tapping screws supplied with the servo

# MG90S (same mounting as SG90). h is measured up from the bottom of the case.
SERVO_L, SERVO_W, SERVO_H = 22.8, 12.4, 22.7
SERVO_TAB_L, SERVO_TAB_H0, SERVO_TAB_T = 32.5, 15.7, 2.5
SERVO_HOLES = 27.8  # tab hole spacing
SERVO_SHAFT_FROM_END, SERVO_SHAFT_TOP = 6.2, 28.5
SERVO_ARM = 12.0  # pushrod hole radius on the servo arm
SERVO_FIT = 0.3  # pocket clearance per side

# A2212/13T 1000 kV: 16/19 mm M3 pattern, 3.17 mm shaft, ~27.5 mm body, 13 A / 150 W max.
MOTOR_D, MOTOR_L = 27.8, 30.0
MOTOR_HOLES = [(8.0, 0.0), (-8.0, 0.0), (0.0, 9.5), (0.0, -9.5)]
# Prop: 9x5 folding blades on a 30 mm spinner (reference geometry only, never print props)
PROP_D, PROP_PITCH, SPINNER_D, SPINNER_L = 228.6, 127.0, 30.0, 28.0
PROP_PIVOT_R = 19.0  # blade pivot pins, from the shaft axis (38 mm yoke)

# ------------------------------------------------------------------ fuselage
FUS_R = 45.0
FUS_LEN = 1140.0
FUS_NOSE = 140.0
FUS_TAPER_FROM = 700.0
FUS_TAIL_R = 6.0
FUS_WALL = 1.0
FUS_CUTS = [0.0, 140.0, 340.0, 540.0, 740.0, 940.0, FUS_LEN]  # <= 216 mm with coupler: fits MK4 Z
SPIGOT, SPIGOT_T, FIT = 12.0, 1.2, 0.15
JOINT_SCREWS = {140.0: (90, 270)}  # degrees from top; nose cap: two side screws
JOINT_SCREWS_DEFAULT = (90, 180, 270)  # sides and belly (button heads, belly-landing safe)

# Stations of wing-related features are measured from the wing leading edge (fleet file).
HATCH = (30.0, 190.0, 20.0)  # under the wing: from, to (behind the LE), half width
RAILS = (2.0, 218.0, 36.0)  # wing saddle rails: behind the LE, outer |y| (4 mm walls)
WING_BOLTS = [(37.0, 32.0), (165.0, 32.0)]  # (behind the LE, |y|): 4 x M3 into rail inserts

BATTERY_FLOOR = (55.0, 126.0, -22.0, 2.0)  # nose bay floor: stations, top z, thickness
BATTERY_STRAP_X = 100.0
DECK = (160.0, 324.0, -28.0, 2.0)  # avionics deck in FUS_2
FC_PATTERN, FC_STATION = 30.5, 250.0  # flight controller, M3 inserts
DECK2 = (348.0, 524.0, -28.0, 2.0)  # deck in FUS_3 (velcro slots)
CAMERA_HOLE = (290.0, 22.0)  # downward camera, station and diameter

BOOM = (480.0, 1030.0, -14.0, 6.0)  # carbon tail boom: stations, z, diameter
BULKHEADS = [500.0, 800.0, 1025.0]
TRAY = (585.0, 640.0, -14.0, 2.5)  # tail servo tray in FUS_4: stations, top z, t
TAIL_SERVO_X, TAIL_SERVO_Y = 610.0, 10.5  # elevator servo at +y, rudder servo at -y
PUSHROD_TUNNEL = 7.0  # slot/tunnel diameter for pushrods

# ------------------------------------------------------------------ wing
WING_SEG = 200.0
AILERON_SEGS = (2, 3)
HINGE_W = 0.75
HINGE_GAP = 1.5
SPAR_MAIN = (0.25, 10.0, 750.0)  # chord fraction, tube OD, length per side (two tubes)
SPAR_JOINER = (8.0, 300.0)  # rod inside the main tubes across the centre
SPAR_REAR = (0.60, 6.0, 400.0)  # one tube, +-400
AIL_ROD = (0.80, 3.0)  # torque rod through both aileron pieces per side
WIRE_CH = (0.36, 8.0, 520.0)  # servo and ESC lead channel
ROD_FIT = 0.2  # hole = rod + this
CLAMP_Y = 40.0  # set-screw clamp on the main spar, from each segment's inboard end
AIL_SERVO_X = 0.35  # aileron servo centre, chord fraction (segment 3, inverted)

# ------------------------------------------------------------------ tail
TAIL_HINGE = 0.65
CTRL_CLEAR = 3.0
STAB_SPAR = (0.30, 6.0, 245.0)  # tube, through-bolted with M3 threaded rod and tip nuts
STAB_ROD = (0.55, 3.0, 240.0)
ELEV_JOINER = (1018.0, 3.0, 240.0)  # station, rod, half length: elevator torque joiner
FIN_TONGUE = (965.0, 1015.0, 13.0, 6.0)  # stations, bottom z, thickness
FIN_BOLT = (990.0, 19.0)  # station, z: M3 from the left into an insert
FIN_ROD = (0.30, 3.0)
RUDDER_ROD = (0.72, 3.0)

# ------------------------------------------------------------------ nacelles
MOTOR_Y, MOTOR_Z = 300.0, 65.0
MOUNT_FACE = 180.0  # front of the PETG motor plate
MOUNT_T = 6.0
NAC = (
    MOUNT_FACE + MOUNT_T,
    100.0,
    22.0,
    50.0,
    10.0,
)  # front, end and taper start (behind the LE), radius, end r
NAC_WALL = 1.2
MOUNT_SCREW_R = 18.0
NAC_BOLTS = [15.0, 92.0]  # behind the LE: nacelle to wing, M3 from below into inserts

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

    def add(self, name, solid, kind):
        self.parts[name] = (solid, kind)

    def f(self, purpose, solid):
        """Record a cutter under its purpose (a FEATURES key) and return it unchanged."""
        assert purpose in FEATURES, purpose
        self.features.setdefault(purpose, []).append(solid)
        return solid


# What every hole, slot and pocket is for; cad/twx/load_parts.py colours them with these RGB.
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


# ------------------------------------------------------------------ fleet data
def load(rev: int | None) -> dict:
    files = sorted(FLEET.glob("rev-*.toml"))
    if not files:
        sys.exit(f"no revisions in {FLEET}")
    path = files[-1] if rev is None else FLEET / f"rev-{rev:03d}.toml"
    data = tomllib.loads(path.read_text())
    data["_path"] = path
    return data


def surface(data: dict, role: str) -> dict:
    s = next(s for s in data["surface"] if s["role"] == role)
    mm = ("x", "y", "z", "span", "root_chord", "tip_chord")
    return {k: (v * 1000 if k in mm else v) for k, v in s.items()}


# ------------------------------------------------------------------ airfoils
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

    def __init__(self, af, span, x_le, chord, z, inc_deg=0.0, vertical=False):
        self.f = naca(af, chord)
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


# ------------------------------------------------------------------ fuselage geometry
def fus_r(s, grow=0.0):
    if s < FUS_NOSE:
        u = (FUS_NOSE - s) / FUS_NOSE
        r = FUS_R * math.sqrt(max(0.0, 1 - u * u))
    elif s <= FUS_TAPER_FROM:
        r = FUS_R
    else:
        u = min(1.0, (s - FUS_TAPER_FROM) / (FUS_LEN - FUS_TAPER_FROM))
        r = FUS_R - (FUS_R - FUS_TAIL_R) * u**1.6
    return r + grow


def fus_in(s):
    return fus_r(s) - FUS_WALL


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


def fus_stations():
    nose = [FUS_NOSE * (1 - math.cos(math.pi / 2 * i / 24)) for i in range(25)]
    body = [FUS_NOSE + 20 * i for i in range(1, int((FUS_LEN - FUS_NOSE) / 20) + 1)]
    return nose + [s for s in body if s < FUS_LEN] + [FUS_LEN]


def fus_outer(grow=0.0):
    pts = [(s, fus_r(s, grow)) for s in fus_stations()]
    if grow:
        pts = [(-grow, 0.0)] + pts[1:] + [(FUS_LEN + grow, pts[-1][1])]
    return revolve_profile(pts)


def fus_inner(wall=FUS_WALL):
    """Inside of the skin, or (wall = FUS_WALL / 2) the mid-wall surface that internal
    features are trimmed to, so they never share a face with the outer skin."""

    def r(s):
        return fus_r(s) - wall

    s0 = next(s for s in (x * 0.5 for x in range(400)) if r(s) > 2.0)
    end = FUS_LEN - wall
    pts = [(s0, 0.0)] + [(s, r(s)) for s in fus_stations() if s0 + 1 < s < end] + [(end, r(end))]
    return revolve_profile(pts)


def spigot(cut):
    def ro(s):
        return fus_in(s) - FIT

    pts = [
        (cut - SPIGOT, ro(cut - SPIGOT)),
        (cut, ro(cut)),
        (cut, fus_in(cut) + 0.3),
        (cut + 4, fus_in(cut + 4) + 0.3),
        (cut + 4, ro(cut + 4) - SPIGOT_T),
        (cut - SPIGOT, ro(cut - SPIGOT) - SPIGOT_T),
    ]
    pts3 = [(-s, 0.0, r) for s, r in pts]
    edges = [Edge.make_line(p, q) for p, q in zip(pts3, pts3[1:] + pts3[:1], strict=False)]
    return revolve(Face(Wire(edges)), Axis.X, 360)


def radial(s, theta_deg, r):
    t = math.radians(theta_deg)
    return P(s, r * math.sin(t), r * math.cos(t))


# ------------------------------------------------------------------ bought parts (reference)
def servo_body(origin, long_axis, up, shaft_end):
    """MG90S envelope. origin = case-bottom centre; long_axis/up unit vectors (model frame);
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


def servo_pocket(origin, long_axis, up):
    """Cutter for an MG90S with its tabs resting on a face at h = SERVO_TAB_H0 + SERVO_TAB_T
    (screws go into the face) and the case on the -up side of that face."""
    o, ax, up = Vector(origin), Vector(long_axis), Vector(up)
    side = ax.cross(up)
    f = SERVO_FIT

    def g(u, w, h):
        return o + ax * u + side * w + up * h

    def box(u0, u1, w0, w1, h0, h1):
        return prism([g(u0, w0, h0), g(u1, w0, h0), g(u1, w1, h0), g(u0, w1, h0)], up * (h1 - h0))

    body = box(-SERVO_L / 2 - f, SERVO_L / 2 + f, -SERVO_W / 2 - f, SERVO_W / 2 + f, -0.6, SERVO_H + 5)
    tab = box(
        -SERVO_TAB_L / 2 - f,
        SERVO_TAB_L / 2 + f,
        -SERVO_W / 2 - f,
        SERVO_W / 2 + f,
        SERVO_TAB_H0 - 0.1,
        SERVO_H + 5,
    )
    holes = [
        cyl(g(u, 0, SERVO_TAB_H0 + 0.5), g(u, 0, SERVO_TAB_H0 - 8), SERVO_SCREW_PILOT)
        for u in (-SERVO_HOLES / 2, SERVO_HOLES / 2)
    ]
    return fuse([body, tab] + holes)


def folding_prop(center, sign=1):
    """9x5 folding prop, blades open, for clearance and looks (buy the real one, never print it).

    A yoke (the aluminium hub that bolts to the spinner backplate) has two fork cheeks; each
    blade's flat root tab sits between them on a 2 mm pivot pin, so the blades fold back along
    the nacelle when the motor stops. Blade angle follows the geometric pitch."""
    R = PROP_D / 2
    c0 = Vector(center)
    ea, et, er = Vector(-1, 0, 0), Vector(0, sign, 0), Vector(0, 0, 1)

    def g(a, t, r):
        return c0 + ea * a + et * t + er * r

    def box(a0, a1, t0, t1, r0, r1):
        return prism([g(a0, t0, r0), g(a1, t0, r0), g(a1, t1, r0), g(a0, t1, r0)], er * (r1 - r0))

    yoke = box(-4, 4, -4.4, 4.4, -12, 12)  # centre block on the shaft
    for t0, t1 in ((2.2, 4.4), (-4.4, -2.2)):  # fork cheeks
        yoke += box(-4, 4, t0, t1, -PROP_PIVOT_R - 4, PROP_PIVOT_R + 4)
    yoke -= cyl(g(-5, 0, 0), g(5, 0, 0), 3.17)
    chord = [
        (0.19, 0.12),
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
        beta = math.atan(PROP_PITCH / (2 * math.pi * r))
        d = et * -math.cos(beta) + ea * -math.sin(beta)
        n = et * -math.sin(beta) + ea * math.cos(beta)
        f = naca("naca4409", c, te_min=0.6)
        base = c0 + er * r
        xs = [(1 - math.cos(math.pi * i / 24)) / 2 for i in range(25)]
        up = [base + d * ((f(t)[0][0] - 0.3) * c) + n * (f(t)[0][1] * c) for t in xs]
        lo = [base + d * ((f(t)[1][0] - 0.3) * c) + n * (f(t)[1][1] * c) for t in xs]
        wires.append(outline(up, lo, 0.0))
    blade = Solid.loft(wires, ruled=False)
    blade += box(-4, 4, -2.0, 2.0, PROP_PIVOT_R - 3.5, 0.19 * R + 4)  # root tab between the cheeks
    pin = cyl(g(0, -4.6, PROP_PIVOT_R), g(0, 4.6, PROP_PIVOT_R), 2.0)
    half = blade + pin
    return yoke + half + half.rotate(Axis(c0, (1, 0, 0)), 180)


# ------------------------------------------------------------------ horns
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


def hinge_slots(points, along, across):
    """1 x 16 mm CA-hinge slots, 10 mm into each side of the gap."""
    out = []
    for p in points:
        c, a, b = Vector(p), Vector(along), Vector(across)
        n = a.cross(b)
        pts = [
            c - a * 10 - b * 8 - n * 0.5,
            c + a * 10 - b * 8 - n * 0.5,
            c + a * 10 + b * 8 - n * 0.5,
            c - a * 10 + b * 8 - n * 0.5,
        ]
        out.append(prism(pts, n * 1.0))
    return fuse(out)


# ------------------------------------------------------------------ build
def build(data, only=None) -> Build:
    B = Build()
    W, S, F = surface(data, "wing"), surface(data, "htail"), surface(data, "fin")
    if abs(W.get("dihedral_deg", 0.0)) > 1e-9:
        sys.exit("parts.py builds a flat wing on straight spars; dihedral needs a spar joiner")
    if W["root_chord"] != W["tip_chord"] or W.get("sweep_deg", 0.0):
        sys.exit("parts.py builds a rectangular wing (equal chords, no sweep)")

    def want(n):
        return only is None or n in only

    c, xle, zw, inc = W["root_chord"], W["x"], W.get("z", 0.0), W.get("incidence_deg", 0.0)
    half = W["span"] / 2
    wing_bolts = [(xle + s, y) for s, y in WING_BOLTS]
    nac_bolts = [xle + s for s in NAC_BOLTS]
    nseg = round(half / WING_SEG)

    def wsec(y):
        return Section(W["airfoil"], y, xle, c, zw, inc)

    ref = wsec(0.0)

    def st(frac):
        return xle + frac * c

    # ---------------- carbon in the wing
    mp, rp, wp = ref.camber(SPAR_MAIN[0]), ref.camber(SPAR_REAR[0]), ref.camber(WIRE_CH[0])
    main_hole = B.f(
        "carbon", cyl((mp[0], -SPAR_MAIN[2], mp[2]), (mp[0], SPAR_MAIN[2], mp[2]), SPAR_MAIN[1] + ROD_FIT)
    )
    rear_hole = B.f(
        "carbon", cyl((rp[0], -SPAR_REAR[2], rp[2]), (rp[0], SPAR_REAR[2], rp[2]), SPAR_REAR[1] + ROD_FIT)
    )
    channel = B.f("wiring", cyl((wp[0], -WIRE_CH[2], wp[2]), (wp[0], WIRE_CH[2], wp[2]), WIRE_CH[1]))
    centre_drop = B.f("wiring", cyl((wp[0], 0, wp[2]), (wp[0], 0, ref.lower(WIRE_CH[0])[2] - 2), 10.0))
    wing_holes = main_hole + rear_hole + channel + centre_drop
    for side in ("L", "R"):
        B.carbon.append((f"main spar {side}", f"tube {SPAR_MAIN[1]:.0f}x8", SPAR_MAIN[2]))
    B.carbon.append(("main spar joiner (inside both tubes)", f"rod {SPAR_JOINER[0]:.0f}", SPAR_JOINER[1]))
    B.carbon.append(("rear spar", f"tube {SPAR_REAR[1]:.0f}x4", 2 * SPAR_REAR[2]))

    wing_env = loft([wsec(-half), wsec(half)])
    ail_hinge = HINGE_W
    gap = HINGE_GAP / c

    # wing-to-fuselage bolts (counterbored from the top, M3 into inserts in the rails)
    wing_bolt_cut, rail_inserts, wing_low = [], [], {}
    for s, yb in wing_bolts:
        for sy in (1, -1):
            y = sy * yb
            sec = wsec(y)
            zl, zu = sec.lower(sec.frac(s))[2], sec.upper(sec.frac(s))[2]
            wing_low[(s, y)] = min(sec.lower(sec.frac(s + d))[2] for d in (-4.5, 0, 4.5))
            wing_bolt_cut.append(B.f("screw", cyl(P(s, y, zl - 1), P(s, y, zu + 1), M3_CLEAR)))
            wing_bolt_cut.append(B.f("screw", cyl(P(s, y, zl + 6), P(s, y, zu + 1), M3_HEAD)))
            rail_inserts.append(
                B.f("insert", cyl(P(s, y, zl + 0.5), P(s, y, zl - INSERT_DEPTH), INSERT_HOLE))
            )
    B.hw["M3x10 socket head (wing to fuselage)"] += 4
    B.hw["M3 heat-set insert"] += 4
    wing_bolt_cut = fuse(wing_bolt_cut)

    # nacelle-to-wing bolts (counterbored from below)
    nac_bolt_cut, nac_inserts = [], []
    for sy in (1, -1):
        y = sy * MOTOR_Y
        sec = wsec(y)
        for s in nac_bolts:
            zl, zu = sec.lower(sec.frac(s))[2], sec.upper(sec.frac(s))[2]
            nac_bolt_cut.append(B.f("screw", cyl(P(s, y, zl - 1), P(s, y, zu + 1), M3_CLEAR)))
            nac_bolt_cut.append(B.f("screw", cyl(P(s, y, zl - 1), P(s, y, zu - 6), M3_HEAD)))
            nac_inserts.append(B.f("insert", cyl(P(s, y, zu - 0.5), P(s, y, zu + INSERT_DEPTH), INSERT_HOLE)))
        # ESC leads: nacelle bay down into the wing channel
        nac_bolt_cut.append(B.f("wiring", cyl((wp[0], y, wp[2]), (wp[0], y, MOTOR_Z), 8.0)))
    B.hw["M3x10 socket head (nacelle to wing)"] += 4
    B.hw["M3 heat-set insert"] += 4
    nac_bolt_cut = fuse(nac_bolt_cut)

    # ---------------- wing segments, ailerons, servos, horns
    for sy, tag in ((1, "R"), (-1, "L")):
        rod_y0, rod_y1 = sy * AILERON_SEGS[0] * WING_SEG, sy * (AILERON_SEGS[-1] + 1) * WING_SEG
        ap = ref.camber(AIL_ROD[0])
        ail_rod = B.f("carbon", cyl((ap[0], rod_y0, ap[2]), (ap[0], rod_y1, ap[2]), AIL_ROD[1] + ROD_FIT))
        B.carbon.append((f"aileron torque rod {tag}", f"rod {AIL_ROD[1]:.0f}", abs(rod_y1 - rod_y0)))
        # aileron servo, inverted in segment 3 with its tabs flush in the lower skin
        ys = sy * (AILERON_SEGS[0] + 0.5) * WING_SEG
        sec = wsec(ys)
        sx = st(AIL_SERVO_X)
        z_skin = sec.lower(AIL_SERVO_X)[2]
        tab_face_h = SERVO_TAB_H0 + SERVO_TAB_T
        origin = P(sx, ys, z_skin + tab_face_h)
        s_body, shaft = servo_body(origin, (0, sy, 0), (0, 0, -1), 1)
        pocket = B.f("servo", servo_pocket(origin, (0, sy, 0), (0, 0, -1)))
        if want(f"REF_SERVO_AIL_{tag}"):
            B.add(f"REF_SERVO_AIL_{tag}", s_body, "ref")
        # horn on the inner aileron, outboard of the servo arm
        yh = shaft.Y + sy * SERVO_ARM
        hs = wsec(yh)
        hinge_st = st(ail_hinge) + HINGE_GAP / 2
        hp = hs.lower(hs.frac(hinge_st + 8))
        h_solid, h_slot, h_hole, h_holes = horn(
            (-hinge_st, yh, hp[2]), (-1, 0, 0), (0, 0, -1), (0, 1, 0), st(AIL_ROD[0]) - hinge_st
        )
        B.f("slot", h_slot)
        B.f("pushrod", h_holes)
        if want(f"HORN_AIL_{tag}"):
            B.add(f"HORN_AIL_{tag}", h_solid, "petg")
        arm = Vector(shaft.X, yh, shaft.Z - 1.5)
        B.pushrods.append((f"aileron {tag}", (h_hole - arm).length))
        for k in range(nseg):
            y0, y1 = sy * k * WING_SEG, sy * (k + 1) * WING_SEG
            secs = [wsec(y0), wsec(y1)]
            ail = k in AILERON_SEGS
            name = f"WING_{tag}{k + 1}"
            hinge_pts = [ref.camber(ail_hinge) for _ in range(2)]
            hinge_pts = [
                (hinge_pts[0][0] - HINGE_GAP / 2, sy * (k * WING_SEG + d), hinge_pts[0][2]) for d in (50, 150)
            ]
            slots = B.f("slot", hinge_slots(hinge_pts, (-1, 0, 0), (0, 1, 0))) if ail else None
            if want(name):
                body = loft(secs, 0.0, ail_hinge - gap / 2 if ail else 1.0) - wing_holes
                if k == 0:
                    body -= wing_bolt_cut
                if k == round(MOTOR_Y // WING_SEG):
                    body -= nac_bolt_cut
                if ail:
                    body -= ail_rod + slots
                if k == AILERON_SEGS[0]:
                    body -= pocket
                # set-screw clamp on the main spar from below
                yc = sy * (k * WING_SEG + CLAMP_Y)
                zl = wsec(yc).lower(SPAR_MAIN[0])[2]
                body -= B.f(
                    "insert",
                    cyl((mp[0], yc, zl - 1), (mp[0], yc, mp[2] - SPAR_MAIN[1] / 2 + 0.5), INSERT_HOLE),
                )
                B.add(name, body, "solid")
            B.hw["M3 heat-set insert"] += 1
            B.hw["M3x8 set screw (spar clamp)"] += 1
            if ail:
                aname = f"AILERON_{tag}{k + 1 - AILERON_SEGS[0]}"
                if want(aname):
                    body = loft(secs, ail_hinge + gap / 2, 1.0) - ail_rod - slots
                    if k == AILERON_SEGS[0]:
                        body -= h_slot
                    B.add(aname, body, "solid")
                B.hw["CA hinge 16x25 mm"] += 2

    # ---------------- fuselage
    shell = fus_outer() - fus_inner()
    outer = fus_outer()
    clear = fus_outer(CTRL_CLEAR)
    mid = fus_inner(FUS_WALL / 2)

    # floors, deck bosses, tray, bulkheads
    s0, s1, zt, t = BATTERY_FLOOR
    shell = shell + (slab(s0, s1, -50, 50, zt - t, zt) & mid)
    s0, s1, zt, t = DECK
    shell = shell + (slab(s0, s1, -50, 50, zt - t, zt) & mid)
    fc = [
        (FC_STATION + dx, dy)
        for dx in (-FC_PATTERN / 2, FC_PATTERN / 2)
        for dy in (-FC_PATTERN / 2, FC_PATTERN / 2)
    ]
    shell = shell + fuse([cyl(P(s, y, DECK[2] - 0.5), P(s, y, DECK[2] + 6), BOSS_D) for s, y in fc])
    B.hw["M3 heat-set insert"] += 4
    B.hw["M3x10 + nylon standoffs (flight controller)"] += 4
    s0, s1, zt, t = DECK2
    shell = shell + (slab(s0, s1, -50, 50, zt - t, zt) & mid)
    s0, s1, zt, t = TRAY
    shell = shell + (slab(s0, s1, -50, 50, zt - t, zt) & mid)
    for b in BULKHEADS:
        ring = (slab(b - 1, b + 1, -50, 50, -50, 50) & mid) - cyl(
            P(b - 2, 0, 0), P(b + 2, 0, 0), 2 * (fus_in(b) - 5)
        )
        strip = slab(b - 1, b + 1, -5, 5, -50, 50) & mid
        shell = shell + ring + strip

    # saddle rails under the wing, with the wing-bolt inserts
    # 4 mm walls fill the gap between the tube and the wing; 9 mm bosses take the inserts.
    # Pieces that would sit above the wing (it is lower than the tube top at the trailing
    # edge) are dropped.
    r0, r1, yb = xle + RAILS[0], xle + RAILS[1], RAILS[2]
    seat = Pos(0, 0, -0.05) * wing_env  # 0.05 mm under the wing: the later wing cut then
    walls = fuse([slab(r0, r1, sy * (yb - 6), sy * (yb - 2), 0, 80) for sy in (1, -1)]) - mid - seat
    above = [r for r in walls.solids() if r.bounding_box().min.Z >= 40]
    walls = walls - fuse(above) if above else walls
    bosses = (
        fuse(
            [
                cyl(P(s, y, 15), P(s, y, zl - 0.3), 9.0)  # flat top just under the
                for (s, y), zl in wing_low.items()
            ]
        )
        - mid
    )  # wing's lower skin
    shell = shell + walls  # trimmed at mid-wall: sharing the inner skin face made OCC
    shell = shell + bosses  # return a filled tube (the check below catches that)
    if shell.volume > 0.25 * outer.volume:
        sys.exit("fuselage boolean filled the tube (OCC); change the order of the additions")

    # cutters applied to every fuselage section
    bs0, bs1, bz, bd = BOOM
    B.carbon.append(("tail boom", f"tube {bd:.0f}x4", bs1 - bs0))
    cut = (
        wing_env
        + B.f("equipment", slab(xle + HATCH[0], xle + HATCH[1], -HATCH[2], HATCH[2], 10, 90))
        + B.f("carbon", cyl(P(bs0, 0, bz), P(bs1, 0, bz), bd + ROD_FIT))
        + fuse(rail_inserts)
    )
    # battery strap and deck velcro slots, camera
    cut += B.f("equipment", slab(BATTERY_STRAP_X - 11, BATTERY_STRAP_X + 11, 28, 31, -40, 0))
    cut += B.f("equipment", slab(BATTERY_STRAP_X - 11, BATTERY_STRAP_X + 11, -31, -28, -40, 0))
    for sx in (390.0, 480.0):
        cut += B.f(
            "equipment", slab(sx - 11, sx + 11, 24, 27, -40, -20) + slab(sx - 11, sx + 11, -27, -24, -40, -20)
        )
    cut += B.f("equipment", cyl(P(CAMERA_HOLE[0], 0, -60), P(CAMERA_HOLE[0], 0, DECK[2] + 1), CAMERA_HOLE[1]))
    cut += B.f(
        "insert", fuse([cyl(P(s, y, DECK[2] - 3), P(s, y, DECK[2] + 6.5), INSERT_HOLE) for s, y in fc])
    )

    # tail servos upright in the tray
    tail_arms = {}
    for name, sy in (("ELEV", 1), ("RUD", -1)):
        y = sy * TAIL_SERVO_Y
        origin = P(TAIL_SERVO_X, y, TRAY[2] - SERVO_TAB_H0)
        body, shaft = servo_body(origin, (-1, 0, 0), (0, 0, 1), 1)
        if want(f"REF_SERVO_{name}"):
            B.add(f"REF_SERVO_{name}", body, "ref")
        cut += B.f("servo", servo_pocket(origin, (-1, 0, 0), (0, 0, 1)))
        tail_arms[name] = Vector(shaft.X, shaft.Y + sy * SERVO_ARM, shaft.Z - 1.5)
    B.hw["MG90S servo"] += 4

    # stab and tail cutters
    stab_secs = {}
    for sy, tag in ((1, "R"), (-1, "L")):
        tip_le = S["x"] + (S["root_chord"] - S["tip_chord"]) * 0.6
        stab_secs[tag] = [
            Section(S["airfoil"], 0.0, S["x"], S["root_chord"], S.get("z", 0.0)),
            Section(S["airfoil"], sy * S["span"] / 2, tip_le, S["tip_chord"], S.get("z", 0.0)),
        ]
    sref = stab_secs["R"][0]
    sp = sref.camber(STAB_SPAR[0])
    rodp = sref.camber(STAB_ROD[0])
    stab_spar_hole = B.f(
        "carbon", cyl((sp[0], -STAB_SPAR[2], sp[2]), (sp[0], STAB_SPAR[2], sp[2]), STAB_SPAR[1] + ROD_FIT)
    )
    stab_rod_hole = B.f(
        "carbon",
        cyl((rodp[0], -STAB_ROD[2], rodp[2]), (rodp[0], STAB_ROD[2], rodp[2]), STAB_ROD[1] + ROD_FIT),
    )
    ej = ELEV_JOINER
    elev_joiner_fus = B.f("carbon", cyl(P(ej[0], -60, 0), P(ej[0], 60, 0), ej[1] + 0.6))  # turns freely here
    elev_joiner = B.f("carbon", cyl(P(ej[0], -ej[2], 0), P(ej[0], ej[2], 0), ej[1] + ROD_FIT))
    B.carbon += [
        ("stab spar (M3 threaded rod inside)", f"tube {STAB_SPAR[1]:.0f}x4", 2 * STAB_SPAR[2]),
        ("stab rear rod", f"rod {STAB_ROD[1]:.0f}", 2 * STAB_ROD[2]),
        ("elevator joiner", f"rod {ej[1]:.0f}", 2 * ej[2]),
    ]
    B.hw["M3 threaded rod, 500 mm (stab through-bolt)"] += 1
    B.hw["M3 nyloc nut"] += 2
    ft0, ft1, fz0, ftk = FIN_TONGUE
    tongue = slab(ft0, ft1, -ftk / 2, ftk / 2, fz0, 34)
    fb_s, fb_z = FIN_BOLT
    cut += (
        stab_spar_hole
        + stab_rod_hole
        + elev_joiner_fus
        + B.f("slot", slab(ft0 - 0.3, ft1 + 0.3, -ftk / 2 - 0.3, ftk / 2 + 0.3, fz0 - 0.3, 45))
        + B.f("screw", cyl(P(fb_s, -40, fb_z), P(fb_s, -ftk / 2 - 0.4, fb_z), M3_CLEAR))
    )
    B.hw["M3x18 button head (fin)"] += 1
    B.hw["M3 heat-set insert"] += 1

    # horns on elevator (right, below) and rudder (left side), pushrod tunnels
    y_eh = fus_r(ej[0]) + CTRL_CLEAR + 8
    es = stab_secs["R"]
    e_sec = Section(
        S["airfoil"],
        y_eh,
        es[0].x_le + (es[1].x_le - es[0].x_le) * y_eh / es[1].span,
        es[0].c + (es[1].c - es[0].c) * y_eh / es[1].span,
        S.get("z", 0.0),
    )
    e_hinge = e_sec.x_le + TAIL_HINGE * e_sec.c + HINGE_GAP / 2
    ep = e_sec.lower(e_sec.frac(e_hinge + 8))
    eh_solid, eh_slot, eh_hole, eh_holes = horn(
        (-e_hinge, y_eh, ep[2]), (-1, 0, 0), (0, 0, -1), (0, 1, 0), ej[0] - e_hinge
    )
    fin_tip_le = F["x"] + F["span"] * math.tan(math.radians(F.get("sweep_deg", 0.0)))
    fsecs = [
        Section(F["airfoil"], 0.0, F["x"], F["root_chord"], F.get("z", 0.0), vertical=True),
        Section(F["airfoil"], F["span"], fin_tip_le, F["tip_chord"], F.get("z", 0.0), vertical=True),
    ]
    zr = 45.0
    fr = (zr - F.get("z", 0.0)) / F["span"]
    r_sec = Section(
        F["airfoil"],
        zr - F.get("z", 0.0),
        F["x"] + (fin_tip_le - F["x"]) * fr,
        F["root_chord"] + (F["tip_chord"] - F["root_chord"]) * fr,
        F.get("z", 0.0),
        vertical=True,
    )
    r_hinge = r_sec.x_le + TAIL_HINGE * r_sec.c + HINGE_GAP / 2
    rp_ = r_sec.upper(r_sec.frac(r_hinge + 8))  # upper = -y side for a fin
    rh_solid, rh_slot, rh_hole, rh_holes = horn(
        (-r_hinge, rp_[1], zr),
        (-1, 0, 0),
        (0, -1, 0),
        (0, 0, 1),
        r_sec.x_le + RUDDER_ROD[0] * r_sec.c - r_hinge,
    )
    for nm, arm, hole in (("elevator", tail_arms["ELEV"], eh_hole), ("rudder", tail_arms["RUD"], rh_hole)):
        cut += B.f("pushrod", cyl(arm, hole, PUSHROD_TUNNEL))
        B.pushrods.append((nm, (hole - arm).length))
    B.f("slot", eh_slot)
    B.f("slot", rh_slot)
    B.f("pushrod", eh_holes)
    B.f("pushrod", rh_holes)
    if want("HORN_ELEV"):
        B.add("HORN_ELEV", eh_solid, "petg")
    if want("HORN_RUD"):
        B.add("HORN_RUD", rh_solid, "petg")

    # fuselage sections, couplers, joint screws
    for i, (a, b) in enumerate(zip(FUS_CUTS, FUS_CUTS[1:], strict=False)):
        name = f"FUS_{i + 1}"
        sec = shell & slab(a - 1e-3 if i == 0 else a, b, -60, 60, -60, 60)
        if i > 0:
            sec = sec + spigot(a)
            sb = a - SPIGOT / 2
            r_sp_in = fus_in(sb) - FIT - SPIGOT_T
            for th in JOINT_SCREWS.get(a, JOINT_SCREWS_DEFAULT):
                sec = sec + cyl(radial(sb, th, r_sp_in + 0.5), radial(sb, th, r_sp_in - 5), BOSS_D)
                sec = sec - B.f(
                    "insert",
                    cyl(radial(sb, th, fus_in(sb) - FIT + 0.01), radial(sb, th, r_sp_in - 5.5), INSERT_HOLE),
                )
                B.hw["M3 heat-set insert"] += 1
                B.hw["M3x6 button head (fuselage joints)"] += 1
        if b < FUS_LEN:  # clearance holes over the next section's coupler inserts
            sb = b - SPIGOT / 2
            for th in JOINT_SCREWS.get(b, JOINT_SCREWS_DEFAULT):
                sec = sec - B.f(
                    "screw", cyl(radial(sb, th, fus_r(sb) + 1), radial(sb, th, fus_in(sb) - 0.05), M3_CLEAR)
                )
        if want(name):
            B.add(name, sec - cut, "shell")

    # ---------------- stab, elevators, fin, rudder
    for sy, tag in ((1, "R"), (-1, "L")):
        secs = stab_secs[tag]
        g = HINGE_GAP / S["root_chord"]
        hp = [(-(secs[0].x_le + TAIL_HINGE * secs[0].c), sy * d, 0.0) for d in (60, 180)]
        slots = B.f("slot", hinge_slots(hp, (-1, 0, 0), (0, 1, 0)))
        B.hw["CA hinge 16x25 mm"] += 2
        nut = B.f(
            "screw",
            cyl((sp[0], sy * (S["span"] / 2 + 1), sp[2]), (sp[0], sy * (STAB_SPAR[2] - 0.5), sp[2]), 7.0),
        )  # nyloc nut recess at the tip
        if want(f"STAB_{tag}"):
            body = loft(secs, 0.0, TAIL_HINGE - g / 2) - outer - stab_spar_hole - stab_rod_hole - slots
            body -= nut
            B.add(f"STAB_{tag}", body, "solid")
        if want(f"ELEVATOR_{tag}"):
            body = loft(secs, TAIL_HINGE + g / 2, 1.0) - clear - elev_joiner - slots
            if tag == "R":
                body -= eh_slot
            B.add(f"ELEVATOR_{tag}", body, "solid")
    g = HINGE_GAP / F["root_chord"]
    # fin rod: straight along the 30 % line, carried down into the tongue
    fa, fb_ = Vector(fsecs[0].camber(FIN_ROD[0])), Vector(fsecs[1].camber(FIN_ROD[0]))
    fr0 = fa + (fb_ - fa) * ((fz0 + 1 - fa.Z) / (fb_.Z - fa.Z))
    fin_rod = B.f("carbon", cyl(fr0, fb_, FIN_ROD[1] + ROD_FIT))
    rud_rod = B.f(
        "carbon", cyl(fsecs[0].camber(RUDDER_ROD[0]), fsecs[1].camber(RUDDER_ROD[0]), RUDDER_ROD[1] + ROD_FIT)
    )
    B.carbon += [
        ("fin rod", f"rod {FIN_ROD[1]:.0f}", math.ceil((fb_ - fr0).length)),
        ("rudder torque rod", f"rod {RUDDER_ROD[1]:.0f}", F["span"]),
    ]
    fhp = []
    for z in (60.0, 120.0, 180.0):
        fr_ = (z - F.get("z", 0.0)) / F["span"]
        le = F["x"] + (fin_tip_le - F["x"]) * fr_
        ch = F["root_chord"] + (F["tip_chord"] - F["root_chord"]) * fr_
        fhp.append(P(le + TAIL_HINGE * ch, 0, z))
    fslots = B.f("slot", hinge_slots(fhp, (-1, 0, 0), (0, 0, 1)))
    B.hw["CA hinge 16x25 mm"] += 3
    if want("FIN"):
        body = (loft(fsecs, 0.0, TAIL_HINGE - g / 2) - outer) + tongue
        body = (
            body
            - fin_rod
            - fslots
            - B.f("insert", cyl(P(fb_s, -ftk / 2 - 0.1, fb_z), P(fb_s, ftk / 2 + 0.1, fb_z), INSERT_HOLE))
        )
        B.add("FIN", body, "solid")
    if want("RUDDER"):
        B.add("RUDDER", loft(fsecs, TAIL_HINGE + g / 2, 1.0) - clear - rud_rod - fslots - rh_slot, "solid")

    # ---------------- nacelles, motor mounts, motors, props
    n0, n1, rn, taper, r_end = NAC[0], xle + NAC[1], NAC[2], xle + NAC[3], NAC[4]
    for sy, tag in ((1, "R"), (-1, "L")):
        y = sy * MOTOR_Y

        def prof(grow, s_from, s_to):
            pts = []
            for i in range(25):
                s = s_from + (s_to - s_from) * i / 24
                r = rn if s <= taper else rn - (rn - r_end) * ((s - taper) / (n1 - taper)) ** 1.5
                pts.append((s, r + grow))
            return pts

        mount_pts = [
            (MOUNT_SCREW_R * math.cos(math.radians(a)), MOUNT_SCREW_R * math.sin(math.radians(a)))
            for a in (45, 135, 225, 315)
        ]
        if want(f"NACELLE_{tag}"):
            body = revolve_profile(prof(0.0, n0, n1), y=y, z=MOTOR_Z)
            bay = revolve_profile(prof(-NAC_WALL, n0 - 1, n1 - 15), y=y, z=MOTOR_Z)
            nac = body - bay
            for dy, dz in mount_pts:
                nac += cyl(P(n0, y + dy, MOTOR_Z + dz), P(n0 + 10, y + dy, MOTOR_Z + dz), BOSS_D)
                nac -= B.f(
                    "insert",
                    cyl(
                        P(n0 - 0.1, y + dy, MOTOR_Z + dz),
                        P(n0 + INSERT_DEPTH + 1, y + dy, MOTOR_Z + dz),
                        INSERT_HOLE,
                    ),
                )
            sec = wsec(y)
            for s in nac_bolts:
                zu = sec.upper(sec.frac(s))[2]
                nac += (
                    cyl(P(s, y, zu - 3), P(s, y, MOTOR_Z + rn + 1), BOSS_D + 1) & body
                )  # column to the top skin
            nac = nac - wing_env - fuse(nac_inserts) - nac_bolt_cut
            B.add(f"NACELLE_{tag}", nac, "shell")
        B.hw["M3 heat-set insert"] += 4
        if want(f"MOTOR_MOUNT_{tag}"):
            plate = cyl(P(MOUNT_FACE, y, MOTOR_Z), P(MOUNT_FACE + MOUNT_T, y, MOTOR_Z), 2 * rn)
            plate -= B.f(
                "wiring", cyl(P(MOUNT_FACE - 1, y, MOTOR_Z), P(MOUNT_FACE + MOUNT_T + 1, y, MOTOR_Z), 10.0)
            )
            for dy, dz in MOTOR_HOLES:
                plate -= B.f(
                    "screw",
                    cyl(
                        P(MOUNT_FACE - 1, y + dy, MOTOR_Z + dz),
                        P(MOUNT_FACE + MOUNT_T + 1, y + dy, MOTOR_Z + dz),
                        M3_CLEAR,
                    ),
                )
                plate -= B.f(
                    "screw",
                    cyl(
                        P(MOUNT_FACE + 3, y + dy, MOTOR_Z + dz),
                        P(MOUNT_FACE + MOUNT_T + 1, y + dy, MOTOR_Z + dz),
                        M3_HEAD,
                    ),
                )
            for dy, dz in mount_pts:
                plate -= B.f(
                    "screw",
                    cyl(
                        P(MOUNT_FACE - 1, y + dy, MOTOR_Z + dz),
                        P(MOUNT_FACE + MOUNT_T + 1, y + dy, MOTOR_Z + dz),
                        M3_CLEAR,
                    ),
                )
                plate -= B.f(
                    "screw",
                    cyl(
                        P(MOUNT_FACE - 1, y + dy, MOTOR_Z + dz),
                        P(MOUNT_FACE + 2.5, y + dy, MOTOR_Z + dz),
                        M3_HEAD,
                    ),
                )
            plate -= B.f(
                "wiring",
                slab(MOUNT_FACE - 1, MOUNT_FACE + MOUNT_T + 1, y - 4, y + 4, MOTOR_Z - 23, MOTOR_Z - 13),
            )
            B.add(f"MOTOR_MOUNT_{tag}", plate, "petg")
        B.hw["M3x6 socket head (motor to plate)"] += 4
        B.hw["M3x10 socket head (plate to nacelle)"] += 4
        hub = MOUNT_FACE - MOTOR_L
        if want(f"REF_MOTOR_{tag}"):
            B.add(
                f"REF_MOTOR_{tag}",
                cyl(P(MOUNT_FACE, y, MOTOR_Z), P(hub, y, MOTOR_Z), MOTOR_D)
                + cyl(P(hub, y, MOTOR_Z), P(hub - 14, y, MOTOR_Z), 3.17),
                "ref",
            )
        if want(f"REF_PROP_{tag}"):
            sp_pts = [
                (hub - SPINNER_L, 0.0),
                (hub - SPINNER_L + 2, 3.0),
                (hub - SPINNER_L + 8, 8.5),
                (hub - 12, 13.0),
                (hub - 5, 14.7),
                (hub - 0.5, SPINNER_D / 2),
            ]
            spinner = revolve_profile(sp_pts, y=y, z=MOTOR_Z)
            prop = folding_prop(P(hub - 7, y, MOTOR_Z), sign=sy)
            B.add(f"REF_PROP_{tag}", spinner + prop, "ref")
    B.hw["A2212/13T 1000 kV motor"] += 2
    B.hw["9x5 folding prop blades + 30 mm spinner, 3.17 mm collet"] += 2

    # ---------------- carbon as reference solids (clearance check)
    def refrod(name, p0, p1, d):
        if want(name):
            B.add(name, cyl(p0, p1, d), "ref")

    refrod("REF_SPAR_MAIN", (mp[0], -SPAR_MAIN[2], mp[2]), (mp[0], SPAR_MAIN[2], mp[2]), SPAR_MAIN[1])
    refrod("REF_SPAR_REAR", (rp[0], -SPAR_REAR[2], rp[2]), (rp[0], SPAR_REAR[2], rp[2]), SPAR_REAR[1])
    refrod("REF_BOOM", P(bs0, 0, bz), P(bs1, 0, bz), bd)
    refrod("REF_STAB_SPAR", (sp[0], -STAB_SPAR[2], sp[2]), (sp[0], STAB_SPAR[2], sp[2]), STAB_SPAR[1])
    refrod("REF_STAB_ROD", (rodp[0], -STAB_ROD[2], rodp[2]), (rodp[0], STAB_ROD[2], rodp[2]), STAB_ROD[1])
    refrod("REF_ELEV_JOINER", P(ej[0], -ej[2], 0), P(ej[0], ej[2], 0), ej[1])
    for sy, tag in ((1, "R"), (-1, "L")):
        ap = ref.camber(AIL_ROD[0])
        refrod(
            f"REF_AIL_ROD_{tag}",
            (ap[0], sy * AILERON_SEGS[0] * WING_SEG, ap[2]),
            (ap[0], sy * (AILERON_SEGS[-1] + 1) * WING_SEG, ap[2]),
            AIL_ROD[1],
        )
    refrod("REF_FIN_ROD", fr0 + (fb_ - fr0).normalized() * 0.5, fb_, FIN_ROD[1])
    refrod("REF_RUDDER_ROD", fsecs[0].camber(RUDDER_ROD[0]), fsecs[1].camber(RUDDER_ROD[0]), RUDDER_ROD[1])
    for h, surf in (
        ("HORN_AIL_R", "AILERON_R1"),
        ("HORN_AIL_L", "AILERON_L1"),
        ("HORN_ELEV", "ELEVATOR_R"),
        ("HORN_RUD", "RUDDER"),
    ):
        if h in B.parts and surf in B.parts:
            B.parts[h] = (B.parts[h][0] - B.parts[surf][0], "petg")  # flange follows the skin
    return B


# ------------------------------------------------------------------ output
def grams(solid, kind):
    if kind == "shell":
        return solid.volume / 1000 * LWPLA_DENSITY
    if kind == "solid":
        return solid.area * SKIN / 1000 * LWPLA_DENSITY
    if kind == "petg":
        return solid.volume / 1000 * PETG_DENSITY
    return 0.0


def report(B: Build) -> list[str]:
    lines, total = [], 0.0
    for name in sorted(B.parts):
        solid, kind = B.parts[name]
        if kind == "ref":
            continue
        size = sorted(solid.bounding_box().size, reverse=True)
        g = grams(solid, kind)
        total += g
        mat = "PETG" if kind == "petg" else "LW-PLA"
        fit = "ok" if size[0] <= PRINT_BED else "TOO LONG"
        nsol = len(solid.solids())
        bad = "" if nsol == 1 and solid.is_valid else f"  !! {nsol} solids, valid={solid.is_valid}"
        lines.append(
            f"{name:15s} {mat:6s} {size[0]:6.0f} x {size[1]:4.0f} x {size[2]:4.0f} mm ~{g:5.1f} g {fit}{bad}"
        )
    lines.append(f"{'printed total':15s} ~{total:.0f} g")
    return lines


def bom(B: Build, rev: int) -> str:
    out = [
        f"# TWX rev {rev}: bill of materials",
        "",
        "Generated by `cad/twx/parts.py`; do not edit by hand.",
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
        mat = "PETG" if kind == "petg" else "LW-PLA"
        out.append(f"| {name} | {mat} | {sz[0]:.0f} x {sz[1]:.0f} x {sz[2]:.0f} | {grams(solid, kind):.1f} |")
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
    out += [
        "",
        "## Pushrods (hole to hole; 2 mm carbon rod with 1.2 mm Z-bend wire ends)",
        "",
        "| Surface | Length (mm) |",
        "|---|---|",
    ]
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
    boxes = {n: B.parts[n][0].bounding_box() for n in names}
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
            v = (B.parts[a][0] & B.parts[b][0]).volume
            if v > 1.0:
                out.append(f"OVERLAP {a} x {b}: {v:.1f} mm3")
    return out


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--rev", type=int)
    ap.add_argument("--only", nargs="*", help="part names to build (default: all)")
    ap.add_argument("--out", type=Path)
    ap.add_argument("--no-export", action="store_true")
    ap.add_argument("--check", action="store_true", help="check every pair of parts for overlap")
    args = ap.parse_args(argv)
    data = load(args.rev)
    rev = data["model"]["revision"]
    B = build(data, set(args.only) if args.only else None)
    print(f"TWX rev {rev} from {data['_path'].relative_to(ROOT)}")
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
    out = args.out or Path(__file__).parent / "out" / f"rev-{rev:03d}"
    for sub in ("print", "ref", "features"):
        (out / sub).mkdir(parents=True, exist_ok=True)
    for name, (solid, kind) in B.parts.items():
        write_stl(solid, out / ("ref" if kind == "ref" else "print") / f"{name}.stl")
    if args.only is None:  # every hole by purpose, for the colour-coded view (load_parts.py)
        for purpose, solids in B.features.items():
            write_stl(Compound(children=solids), out / "features" / f"{purpose}.stl")
        legend = {k: {"label": FEATURES[k][0], "rgb": FEATURES[k][1]} for k in B.features}
        (out / "features" / "legend.json").write_text(json.dumps(legend, indent=1))
    if args.only is None:
        children = []
        for name, (solid, _) in B.parts.items():
            solid.label = name
            children.append(solid)
        export_step(Compound(children=children), str(out / f"TWX_rev-{rev:03d}.step"))
        (out / "BOM.md").write_text(bom(B, rev))
    print(f"wrote {len(B.parts)} parts to {out}")
    return status


if __name__ == "__main__":
    sys.exit(main())
