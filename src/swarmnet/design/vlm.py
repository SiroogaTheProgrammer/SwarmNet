"""Vortex-lattice method (VLM) for a whole aircraft: wing, tails, fins, winglets.

Each lifting surface is cut into panels: ``n_span`` strips per side (packed toward the tip,
where lift changes fastest) by ``n_chord`` chordwise panels. Every panel carries a horseshoe
vortex: a bound segment on its quarter chord and two trailing legs running aft to (nearly)
infinity. Requiring no flow through each panel's three-quarter-chord control point gives one
linear equation per panel; solving them gives every vortex strength (Katz & Plotkin, ch. 12).

The geometry stays flat; incidence, twist and camber (the airfoil's zero-lift angle) tilt the
panel normals instead. That is the usual small-angle VLM: accurate for attached flow and
moderate angles, blind to stall, viscosity and thickness (``airfoils`` adds those per strip).

Because the boundary condition is linear in the free stream, the system is solved once for
each free-stream component (x, y, z); any angle of attack and sideslip is a combination.

Axes: x aft, y right, z up (the model's axes). Coefficients are reported in the usual
flight-mechanics sense: Cm positive nose up, Cl (roll) positive right wing down, Cn (yaw)
positive nose right. Stable aircraft have Cm_alpha < 0, Cn_beta > 0, Cl_beta < 0.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field

from . import airfoils
from .model import Model, Surface

Vec = tuple[float, float, float]
FOUR_PI = 4.0 * math.pi


def _add(a: Vec, b: Vec) -> Vec:
    return (a[0] + b[0], a[1] + b[1], a[2] + b[2])


def _sub(a: Vec, b: Vec) -> Vec:
    return (a[0] - b[0], a[1] - b[1], a[2] - b[2])


def _mul(a: Vec, k: float) -> Vec:
    return (a[0] * k, a[1] * k, a[2] * k)


def _dot(a: Vec, b: Vec) -> float:
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def _cross(a: Vec, b: Vec) -> Vec:
    return (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])


def _unit(a: Vec) -> Vec:
    n = math.sqrt(_dot(a, a))
    return (a[0] / n, a[1] / n, a[2] / n)


def _segment(p: Vec, p1: Vec, p2: Vec) -> Vec:
    """Velocity at ``p`` induced by a straight vortex segment p1 -> p2 of unit strength."""
    r1x, r1y, r1z = p[0] - p1[0], p[1] - p1[1], p[2] - p1[2]
    r2x, r2y, r2z = p[0] - p2[0], p[1] - p2[1], p[2] - p2[2]
    cx, cy, cz = r1y * r2z - r1z * r2y, r1z * r2x - r1x * r2z, r1x * r2y - r1y * r2x
    c2 = cx * cx + cy * cy + cz * cz
    r1 = math.sqrt(r1x * r1x + r1y * r1y + r1z * r1z)
    r2 = math.sqrt(r2x * r2x + r2y * r2y + r2z * r2z)
    if c2 < 1e-12 or r1 < 1e-9 or r2 < 1e-9:  # on the segment's line: no self-induction
        return (0.0, 0.0, 0.0)
    r0x, r0y, r0z = p2[0] - p1[0], p2[1] - p1[1], p2[2] - p1[2]
    k = (r0x * (r1x / r1 - r2x / r2) + r0y * (r1y / r1 - r2y / r2) + r0z * (r1z / r1 - r2z / r2)) / (
        FOUR_PI * c2
    )
    return (cx * k, cy * k, cz * k)


@dataclass(frozen=True)
class Panel:
    a: Vec  # bound vortex start (quarter chord); a -> b points right (horizontal) or up (vertical)
    b: Vec
    cp: Vec  # control point (three-quarter chord, mid-width)
    n: Vec  # normal, tilted by incidence + twist - zero-lift angle
    corners: tuple[Vec, Vec, Vec, Vec]  # leading a, leading b, trailing b, trailing a (for drawing)
    strip: int


@dataclass
class Strip:
    surface: str
    role: str
    vertical: bool
    side: int  # +1 right / upper, -1 left
    station: float  # 0 at the root, 1 at the tip
    mid: Vec  # quarter-chord midpoint
    chord: float
    width: float  # length along the span
    airfoil: airfoils.Airfoil
    panels: list[int] = field(default_factory=list)


@dataclass
class Lattice:
    panels: list[Panel]
    strips: list[Strip]
    s_ref: float
    b_ref: float
    c_ref: float
    lu: list[list[float]] = field(default_factory=list)
    piv: list[int] = field(default_factory=list)
    unit_solutions: dict[str, list[float]] = field(default_factory=dict)  # free stream along x, y, z
    w_mid: list[list[Vec]] = field(default_factory=list)  # induced velocity at bound midpoints
    w_wake: list[list[Vec]] = field(default_factory=list)  # same, trailing legs only (induced drag)


def _sides(s: Surface) -> list[tuple[int, Vec, Vec]]:
    """(side, root leading edge, spanwise unit vector) for each panelled half of a surface."""
    if s.vertical:
        up = (0.0, 0.0, 1.0)
        if s.mirror:
            return [(1, (s.x, s.y, s.z), up), (-1, (s.x, -s.y, s.z), up)]
        return [(1, (s.x, s.y, s.z), up)]
    g = math.radians(s.dihedral_deg)
    right = (1, (s.x, s.y, s.z), (0.0, math.cos(g), math.sin(g)))
    if not s.mirror:
        return [right]
    return [right, (-1, (s.x, -s.y, s.z), (0.0, -math.cos(g), math.sin(g)))]


def build(model: Model, n_span: int = 12, n_chord: int = 4) -> Lattice:
    wing = model.wing
    lat = Lattice([], [], s_ref=wing.area, b_ref=wing.span, c_ref=wing.mac)
    x_hat = (1.0, 0.0, 0.0)
    for s in model.surfaces:
        foil = airfoils.get(s.airfoil)
        length = s.semi_span
        ns = max(3, round(n_span * (1.0 if s.role == "wing" else 0.6)))
        nc = max(1, n_chord if s.role == "wing" else n_chord // 2)
        tan_sweep = math.tan(math.radians(s.sweep_deg))
        stations = [math.sin(math.pi / 2 * k / ns) for k in range(ns + 1)]  # packed toward the tip
        for side, root, span_dir in _sides(s):

            def point(
                t: float, f: float, root=root, span_dir=span_dir, s=s, length=length, tan_sweep=tan_sweep
            ) -> Vec:
                le = _add(_add(root, _mul(span_dir, t * length)), (t * length * tan_sweep, 0.0, 0.0))
                chord = s.root_chord + t * (s.tip_chord - s.root_chord)
                return _add(le, (f * chord, 0.0, 0.0))

            for k in range(ns):
                t0, t1 = stations[k], stations[k + 1]
                tm = (t0 + t1) / 2
                chord = s.root_chord + tm * (s.tip_chord - s.root_chord)
                theta = math.radians(s.incidence_deg + tm * s.twist_deg - foil.alpha0_deg)
                qa, qb = point(t0, 0.25 / nc), point(t1, 0.25 / nc)
                strip = Strip(
                    s.name,
                    s.role,
                    s.vertical,
                    side,
                    tm,
                    _mul(_add(qa, qb), 0.5),
                    chord,
                    (t1 - t0) * length,
                    foil,
                )
                lat.strips.append(strip)
                for j in range(nc):
                    f0, f1 = j / nc, (j + 1) / nc
                    la, lb, ta, tb = point(t0, f0), point(t1, f0), point(t0, f1), point(t1, f1)
                    a = _add(la, _mul(_sub(ta, la), 0.25))
                    b = _add(lb, _mul(_sub(tb, lb), 0.25))
                    corners = (la, lb, tb, ta)
                    if (not s.vertical and b[1] < a[1]) or (s.vertical and b[2] < a[2]):
                        a, b = b, a  # every bound vortex runs right (or up): one sign convention
                        corners = (lb, la, ta, tb)
                    le_mid, te_mid = _mul(_add(la, lb), 0.5), _mul(_add(ta, tb), 0.5)
                    cp = _add(le_mid, _mul(_sub(te_mid, le_mid), 0.75))
                    sdir = _unit(_sub(b, a))
                    n0 = _unit(_cross(x_hat, sdir))
                    chord_dir = _sub(_mul(x_hat, math.cos(theta)), _mul(n0, math.sin(theta)))
                    lat.panels.append(
                        Panel(a, b, cp, _unit(_cross(chord_dir, sdir)), corners, len(lat.strips) - 1)
                    )
                    strip.panels.append(len(lat.panels) - 1)
    _solve(lat)
    return lat


def _legs(p: Vec, pan: Panel, far: float) -> Vec:
    a_far = (pan.a[0] + far, pan.a[1], pan.a[2])
    b_far = (pan.b[0] + far, pan.b[1], pan.b[2])
    return _add(_segment(p, a_far, pan.a), _segment(p, pan.b, b_far))


def _horseshoe(p: Vec, pan: Panel, far: float) -> Vec:
    return _add(_legs(p, pan, far), _segment(p, pan.a, pan.b))


def _lu(a: list[list[float]]) -> tuple[list[list[float]], list[int]]:
    n = len(a)
    a = [row[:] for row in a]
    piv = list(range(n))
    for k in range(n):
        p = max(range(k, n), key=lambda i: abs(a[i][k]))
        if abs(a[p][k]) < 1e-14:
            raise ValueError("vortex lattice is singular: overlapping or zero-size panels")
        a[k], a[p] = a[p], a[k]
        piv[k], piv[p] = piv[p], piv[k]
        akk, rowk = a[k][k], a[k]
        for i in range(k + 1, n):
            rowi = a[i]
            f = rowi[k] / akk
            if f:
                rowi[k] = f
                for j in range(k + 1, n):
                    rowi[j] -= f * rowk[j]
    return a, piv


def _lu_solve(lu: list[list[float]], piv: list[int], rhs: list[float]) -> list[float]:
    n = len(lu)
    y = [rhs[piv[i]] for i in range(n)]
    for i in range(n):
        row = lu[i]
        y[i] -= sum(row[j] * y[j] for j in range(i))
    for i in range(n - 1, -1, -1):
        row = lu[i]
        y[i] = (y[i] - sum(row[j] * y[j] for j in range(i + 1, n))) / row[i]
    return y


def _solve(lat: Lattice) -> None:
    far = 1000.0 * max(lat.b_ref, 1.0)
    pans = lat.panels
    aic = [[_dot(_horseshoe(pi.cp, pj, far), pi.n) for pj in pans] for pi in pans]
    lat.lu, lat.piv = _lu(aic)
    for name, k in (("x", 0), ("y", 1), ("z", 2)):
        lat.unit_solutions[name] = _lu_solve(lat.lu, lat.piv, [-p.n[k] for p in pans])
    mids = [_mul(_add(p.a, p.b), 0.5) for p in pans]
    lat.w_mid = [[_horseshoe(m, pj, far) for pj in pans] for m in mids]
    lat.w_wake = [[_legs(m, pj, far) for pj in pans] for m in mids]


def freestream(alpha_deg: float, beta_deg: float = 0.0) -> Vec:
    """Unit free stream as seen by the aircraft (x aft, y right, z up)."""
    a, b = math.radians(alpha_deg), math.radians(beta_deg)
    return (math.cos(a) * math.cos(b), -math.sin(b), math.sin(a) * math.cos(b))


def circulation(lat: Lattice, v: Vec) -> list[float]:
    gx, gy, gz = lat.unit_solutions["x"], lat.unit_solutions["y"], lat.unit_solutions["z"]
    return [v[0] * gx[i] + v[1] * gy[i] + v[2] * gz[i] for i in range(len(gx))]


def strip_cl(lat: Lattice, gamma: list[float], speed: float = 1.0) -> list[float]:
    """Section lift coefficient of every strip: Kutta-Joukowski on its total circulation."""
    return [2.0 * sum(gamma[i] for i in st.panels) / (speed * st.chord) for st in lat.strips]


@dataclass(frozen=True)
class Coefficients:
    alpha_deg: float
    beta_deg: float
    cl: float  # lift (wind axes)
    cdi: float  # induced drag (near field)
    cy: float  # side force
    cm: float  # pitch, about the reference point, positive nose up (no airfoil cm0)
    croll: float  # roll, positive right wing down
    cn: float  # yaw, positive nose right


def _induced(row: list[Vec], gamma: list[float]) -> Vec:
    ux = uy = uz = 0.0
    for j, g in enumerate(gamma):
        w = row[j]
        ux += g * w[0]
        uy += g * w[1]
        uz += g * w[2]
    return (ux, uy, uz)


def coefficients(lat: Lattice, alpha_deg: float, beta_deg: float, ref: Vec) -> Coefficients:
    """Near-field forces at unit speed and density: F = rho * Gamma * (V_local x bound)."""
    v = freestream(alpha_deg, beta_deg)
    gamma = circulation(lat, v)
    fx = fy = fz = mx = my = mz = 0.0
    drag = 0.0
    for i, pan in enumerate(lat.panels):
        u, w = _induced(lat.w_mid[i], gamma), _induced(lat.w_wake[i], gamma)
        bound = _sub(pan.b, pan.a)
        f = _mul(_cross(_add(v, u), bound), gamma[i])
        # induced drag from the trailing wake alone (Trefftz-plane equivalent): bound-to-bound
        # interactions between chordwise panels cancel in reality but not in the near field
        drag += _dot(_mul(_cross(_add(v, w), bound), gamma[i]), v)
        r = _sub(_mul(_add(pan.a, pan.b), 0.5), ref)
        m = _cross(r, f)
        fx, fy, fz = fx + f[0], fy + f[1], fz + f[2]
        mx, my, mz = mx + m[0], my + m[1], mz + m[2]
    q_s = 0.5 * lat.s_ref  # dynamic pressure x area at rho = 1, V = 1
    a = math.radians(alpha_deg)
    drag_dir, lift_dir = v, (-math.sin(a), 0.0, math.cos(a))
    f = (fx, fy, fz)
    # standard body axes (x forward, y right, z down) are ours rotated 180 deg about y:
    # moments (mx, my, mz) -> (-mx, my, -mz)
    del drag_dir
    return Coefficients(
        alpha_deg,
        beta_deg,
        _dot(f, lift_dir) / q_s,
        drag / q_s,
        fy / q_s,
        my / (q_s * lat.c_ref),
        -mx / (q_s * lat.b_ref),
        -mz / (q_s * lat.b_ref),
    )
