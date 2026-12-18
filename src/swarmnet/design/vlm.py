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

Ground effect: built with ``ground_z``, every horseshoe gets a mirror image of opposite
strength below the plane z = ground_z, so no flow crosses the ground (the method of images,
Katz & Plotkin 12.4). The plane is parallel to the model's x-y plane: the aircraft is level
over it and the wake runs along x, the usual small-angle ground-effect lattice.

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
VORTEX_CORE = 0.01  # core radius between different surfaces, fraction of the reference chord: just
# enough to bound a wake leg passing through another surface, too small to weaken a junction (winglets)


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


def _segment(p: Vec, p1: Vec, p2: Vec, core: float = 0.0) -> Vec:
    """Velocity at ``p`` induced by a straight vortex segment p1 -> p2 of unit strength. With a
    ``core`` radius the 1/d singularity is smoothed to d / (d^2 + core^2) (a Lamb-like core)."""
    r1x, r1y, r1z = p[0] - p1[0], p[1] - p1[1], p[2] - p1[2]
    r2x, r2y, r2z = p[0] - p2[0], p[1] - p2[1], p[2] - p2[2]
    cx, cy, cz = r1y * r2z - r1z * r2y, r1z * r2x - r1x * r2z, r1x * r2y - r1y * r2x
    c2 = cx * cx + cy * cy + cz * cz
    r1 = math.sqrt(r1x * r1x + r1y * r1y + r1z * r1z)
    r2 = math.sqrt(r2x * r2x + r2y * r2y + r2z * r2z)
    if c2 < 1e-12 or r1 < 1e-9 or r2 < 1e-9:  # on the segment's line: no self-induction
        return (0.0, 0.0, 0.0)
    r0x, r0y, r0z = p2[0] - p1[0], p2[1] - p1[1], p2[2] - p1[2]
    if core:
        c2 += core * core * (r0x * r0x + r0y * r0y + r0z * r0z)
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
    trefftz: list[list[float]] = field(default_factory=list)  # strip normal wash per unit strip circulation
    ground_z: float | None = None  # z of a ground plane (model axes), mirrored by images; None: free air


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


def build(model: Model, n_span: int = 12, n_chord: int = 4, ground_z: float | None = None) -> Lattice:
    """The lattice of ``model``, solved; ``ground_z`` adds a ground plane at that z (model axes,
    below every panel)."""
    wing = model.wing
    lat = Lattice([], [], s_ref=wing.area, b_ref=wing.span, c_ref=wing.mac, ground_z=ground_z)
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
    if ground_z is not None and any(min(p.a[2], p.b[2], p.cp[2]) <= ground_z for p in lat.panels):
        raise ValueError("the ground plane cuts the aircraft")
    _solve(lat)
    return lat


@dataclass(frozen=True)
class _Image:
    """A bound vortex mirrored in the ground plane: z -> 2 z_g - z (run with -Gamma)."""

    a: Vec
    b: Vec


def _mirror(p: Vec, gz: float) -> Vec:
    return (p[0], p[1], 2.0 * gz - p[2])


def _influence(p: Vec, pan: Panel, far: float, core: float, gz: float | None) -> Vec:
    """Velocity at ``p`` from panel ``pan``'s horseshoe at unit circulation, with its ground
    image (opposite strength, same core, so the pair is exactly symmetric about the ground)
    when there is a ground."""
    v = _horseshoe(p, pan, far, core)
    if gz is None:
        return v
    img = _Image(_mirror(pan.a, gz), _mirror(pan.b, gz))
    return _sub(v, _horseshoe(p, img, far, core))


def _legs(p: Vec, pan: Panel | _Image, far: float, core: float = 0.0) -> Vec:
    a_far = (pan.a[0] + far, pan.a[1], pan.a[2])
    b_far = (pan.b[0] + far, pan.b[1], pan.b[2])
    return _add(_segment(p, a_far, pan.a, core), _segment(p, pan.b, b_far, core))


def _horseshoe(p: Vec, pan: Panel | _Image, far: float, core: float = 0.0) -> Vec:
    return _add(_legs(p, pan, far, core), _segment(p, pan.a, pan.b, core))


def _cores(lat: Lattice) -> list[list[float]]:
    """Vortex core radius between every pair of panels: none within a surface (the lattice is
    exact there), ``VORTEX_CORE x MAC`` between surfaces. Without it a trailing leg of one
    surface that happens to pass next to a control point of another (a wing's wake through a
    boom-mounted fin, a canard's wake through the wing) induces an unbounded velocity, and the
    answer then depends on where the mesh lines fall (AVL smooths the same way)."""
    rc = VORTEX_CORE * lat.c_ref
    names = [lat.strips[p.strip].surface for p in lat.panels]
    return [[0.0 if a == b else rc for b in names] for a in names]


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
    cores = _cores(lat)
    gz = lat.ground_z
    aic = [
        [_dot(_influence(pi.cp, pj, far, cores[i][j], gz), pi.n) for j, pj in enumerate(pans)]
        for i, pi in enumerate(pans)
    ]
    lat.lu, lat.piv = _lu(aic)
    for name, k in (("x", 0), ("y", 1), ("z", 2)):
        lat.unit_solutions[name] = _lu_solve(lat.lu, lat.piv, [-p.n[k] for p in pans])
    mids = [_mul(_add(p.a, p.b), 0.5) for p in pans]
    lat.w_mid = [
        [_influence(m, pj, far, cores[i][j], gz) for j, pj in enumerate(pans)] for i, m in enumerate(mids)
    ]
    lat.trefftz = _trefftz(lat)


def _strip_edges(lat: Lattice, st: Strip) -> tuple[Vec, Vec]:
    """The strip's bound-vortex end points (its leading panel's), where its wake legs start."""
    p = lat.panels[st.panels[0]]
    return p.a, p.b


def _trefftz(lat: Lattice) -> list[list[float]]:
    """Trefftz-plane influence: far downstream every strip leaves two straight trailing
    vortices along x (+Gamma from its ``b`` end, -Gamma from its ``a`` end), which there look
    like 2-D point vortices in the y-z plane. Entry [i][j] is the wash normal to strip i, at its
    midpoint, from strip j at unit circulation. Induced drag from these is exact for the
    lattice's wake (Katz & Plotkin 12.3), whatever the sweep; the near-field sum is not."""
    pts = [_strip_edges(lat, st) for st in lat.strips]
    rc2 = (VORTEX_CORE * lat.c_ref) ** 2
    gz = lat.ground_z
    out = []
    for si, (a, b) in zip(lat.strips, pts, strict=True):
        my, mz = (a[1] + b[1]) / 2, (a[2] + b[2]) / 2
        ty, tz = b[1] - a[1], b[2] - a[2]
        ln = math.hypot(ty, tz)
        ny, nz = -tz / ln, ty / ln  # x_hat x t: up for a right-running bound vortex
        row = []
        for sj, (qa, qb) in zip(lat.strips, pts, strict=True):
            w = 0.0
            legs = [(qb, 1.0, si.surface != sj.surface), (qa, -1.0, si.surface != sj.surface)]
            if gz is not None:  # the wake's images, opposite in sense, below the ground
                legs += [(_mirror(qb, gz), -1.0, True), (_mirror(qa, gz), 1.0, True)]
            for q, sign, cored in legs:
                ry, rz = my - q[1], mz - q[2]
                r2 = ry * ry + rz * rz + (rc2 if cored else 0.0)
                if r2 < 1e-14:
                    continue
                w += sign * (-rz * ny + ry * nz) / (2 * math.pi * r2)
            row.append(w)
        out.append(row)
    return out


def induced_drag(lat: Lattice, gamma: list[float]) -> float:
    """Trefftz-plane induced drag at unit speed and density (divide by q S for CDi)."""
    g = [sum(gamma[i] for i in st.panels) for st in lat.strips]
    d = 0.0
    for i, (st, row) in enumerate(zip(lat.strips, lat.trefftz, strict=True)):
        a, b = _strip_edges(lat, st)
        ln = math.hypot(b[1] - a[1], b[2] - a[2])
        w = sum(row[j] * g[j] for j in range(len(g)))
        d -= 0.5 * g[i] * w * ln
    return d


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
    cdi: float  # induced drag (Trefftz plane)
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
    for i, pan in enumerate(lat.panels):
        u = _induced(lat.w_mid[i], gamma)
        bound = _sub(pan.b, pan.a)
        f = _mul(_cross(_add(v, u), bound), gamma[i])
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
        induced_drag(lat, gamma) / q_s,
        fy / q_s,
        my / (q_s * lat.c_ref),
        -mx / (q_s * lat.b_ref),
        -mz / (q_s * lat.b_ref),
    )
