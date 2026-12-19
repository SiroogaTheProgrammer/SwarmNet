"""Section polars from the shape: a panel method and an integral boundary layer.

The airfoil library (``airfoils``) carries textbook fits; this module computes a section's
polar from its coordinates, so a section that is not in the library (a downloaded ``.dat``,
one ``airfoil_design`` shapes) gets the same figures the lattice and performance use.

* **Inviscid**: Hess–Smith panels. Constant-strength sources on every panel and one vortex
  strength shared by all, the flow tangent at each panel's midpoint and equal speeds leaving
  the two trailing-edge panels (Kutta). The system does not depend on the angle of attack, so
  one factorisation serves the whole polar (``Inviscid``).
* **Boundary layer**, on each surface from the stagnation point: Thwaites' laminar method,
  transition by Michel's criterion or at laminar separation (a short bubble, reattaching
  turbulent), Head's entrainment method with the Ludwieg–Tillmann skin friction for the
  turbulent layer. Drag by Squire–Young from the trailing-edge momentum thickness.
* **Lift with separation**: the turbulent layer separates where Head's shape factor passes
  ``H_SEP``; the lift is the inviscid lift scaled by Kirchhoff's ((1 + sqrt f) / 2)^2 for a
  separation at chord fraction f, and by ``DECAMBER`` for the boundary layer's displacement
  (an attached section makes about 90 % of its inviscid lift). The stall is where that lift
  peaks.

Checked in ``tests/test_panel.py``: the exact Joukowski solution (lift and surface speeds),
Blasius on a flat plate, thin-airfoil theory's zero-lift angle and moment for NACA sections,
and Abbott & von Doenhoff's measured drag and lift slope.

Limits: no viscous–inviscid coupling (the displacement thickness does not reshape the
flow), so lift is the inviscid lift scaled, not solved; the stall is an estimate (about
±15 % on cl_max); long laminar bubbles that burst at very low Reynolds numbers (below about
60 000) are not modelled; incompressible.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field

TWO_PI = 2 * math.pi
H_SEP = 2.0  # Head's shape factor at turbulent separation (fits NACA 0012 and 2412 cl_max)
H_TRANSITION = 1.4  # turbulent shape factor just after transition
LAMBDA_SEP = -0.09  # Thwaites' laminar separation
DECAMBER = 0.9  # lift of an attached viscous section / inviscid
X_END = 0.99  # the boundary layer is marched to here (chord fraction)
NU = 1.46e-5  # kinematic viscosity of sea-level air (only ratios matter: Re sets everything)


# --------------------------------------------------------------------------- geometry
def naca4(code: str, n: int = 80, closed_te: bool = True) -> list[tuple[float, float]]:
    """A NACA four-digit section, cosine-spaced, as a closed loop from the trailing edge along
    the lower surface to the leading edge and back along the upper (``n`` points a side)."""
    m, p, t = int(code[0]) / 100, int(code[1]) / 10, int(code[2:4]) / 100
    a4 = -0.1036 if closed_te else -0.1015
    upper, lower = [], []
    for k in range(n + 1):
        x = 0.5 * (1 - math.cos(math.pi * k / n))
        yt = 5 * t * (0.2969 * math.sqrt(x) - 0.1260 * x - 0.3516 * x * x + 0.2843 * x**3 + a4 * x**4)
        if p and x < p:
            yc, dy = m / p**2 * (2 * p * x - x * x), 2 * m / p**2 * (p - x)
        elif p:
            yc, dy = m / (1 - p) ** 2 * (1 - 2 * p + 2 * p * x - x * x), 2 * m / (1 - p) ** 2 * (p - x)
        else:
            yc = dy = 0.0
        th = math.atan(dy)
        upper.append((x - yt * math.sin(th), yc + yt * math.cos(th)))
        lower.append((x + yt * math.sin(th), yc - yt * math.cos(th)))
    return lower[::-1] + upper[1:]


def from_surfaces(upper: list[tuple[float, float]], lower: list[tuple[float, float]]):
    """A loop from separate surfaces, each from the leading edge to the trailing edge."""
    return lower[::-1] + upper[1:]


def thickness(pts: list[tuple[float, float]]) -> float:
    """Maximum thickness / chord (upper minus lower at the same x)."""
    le = min(range(len(pts)), key=lambda i: pts[i][0])
    lower = sorted(pts[: le + 1])
    upper = sorted(pts[le:])
    best = 0.0
    for k in range(1, 60):
        x = k / 60
        best = max(best, _interp(upper, x) - _interp(lower, x))
    chord = max(p[0] for p in pts) - pts[le][0]
    return best / chord


def _interp(curve: list[tuple[float, float]], x: float) -> float:
    for (x0, y0), (x1, y1) in zip(curve, curve[1:], strict=False):
        if x0 <= x <= x1 and x1 > x0:
            return y0 + (y1 - y0) * (x - x0) / (x1 - x0)
    return curve[-1][1] if x > curve[-1][0] else curve[0][1]


# --------------------------------------------------------------------------- inviscid
def _lu(a: list[list[float]]) -> tuple[list[list[float]], list[int]]:
    n = len(a)
    a = [row[:] for row in a]
    piv = list(range(n))
    for k in range(n):
        p = max(range(k, n), key=lambda i: abs(a[i][k]))
        if p != k:
            a[k], a[p] = a[p], a[k]
            piv[k], piv[p] = piv[p], piv[k]
        akk = a[k][k]
        rowk = a[k]
        for i in range(k + 1, n):
            f = a[i][k] / akk
            if f:
                rowi = a[i]
                rowi[k] = f
                for j in range(k + 1, n):
                    rowi[j] -= f * rowk[j]
    return a, piv


def _solve(lu: tuple[list[list[float]], list[int]], b: list[float]) -> list[float]:
    a, piv = lu
    n = len(a)
    y = [b[p] for p in piv]
    for i in range(n):
        row = a[i]
        y[i] -= sum(row[j] * y[j] for j in range(i))
    for i in range(n - 1, -1, -1):
        row = a[i]
        y[i] = (y[i] - sum(row[j] * y[j] for j in range(i + 1, n))) / row[i]
    return y


@dataclass
class Inviscid:
    """Hess–Smith panels on a loop (trailing edge, lower surface, leading edge, upper surface,
    trailing edge). ``speeds(alpha)`` gives the tangential speed / V at each panel midpoint
    (positive along the loop's direction, i.e. aft on the upper surface)."""

    pts: list[tuple[float, float]]
    xm: list[float] = field(init=False)
    ym: list[float] = field(init=False)
    length: list[float] = field(init=False)
    cos_t: list[float] = field(init=False)
    sin_t: list[float] = field(init=False)

    def __post_init__(self):
        p = self.pts
        n = len(p) - 1
        self.xm = [(p[i][0] + p[i + 1][0]) / 2 for i in range(n)]
        self.ym = [(p[i][1] + p[i + 1][1]) / 2 for i in range(n)]
        self.length = [math.hypot(p[i + 1][0] - p[i][0], p[i + 1][1] - p[i][1]) for i in range(n)]
        self.cos_t = [(p[i + 1][0] - p[i][0]) / self.length[i] for i in range(n)]
        self.sin_t = [(p[i + 1][1] - p[i][1]) / self.length[i] for i in range(n)]
        # velocity at midpoint i from a unit source on panel j: (us, vs); from the unit
        # (clockwise) vortex: (vs rotated -90 deg) = (vs_y, -vs_x)
        ns, ts, nv, tv = [], [], [], []
        for i in range(n):
            ci, si = self.cos_t[i], self.sin_t[i]
            rn_s, rt_s, rn_v, rt_v = [], [], [], []
            for j in range(n):
                cj, sj, lj = self.cos_t[j], self.sin_t[j], self.length[j]
                dx, dy = self.xm[i] - p[j][0], self.ym[i] - p[j][1]
                xi, eta = dx * cj + dy * sj, -dx * sj + dy * cj
                if i == j:
                    lnr, beta = 0.0, math.pi
                else:
                    r1 = xi * xi + eta * eta
                    r2 = (xi - lj) ** 2 + eta * eta
                    lnr = 0.5 * math.log(r1 / r2)
                    beta = math.atan2(eta * lj, xi * (xi - lj) + eta * eta)
                u_xi, u_eta = lnr / TWO_PI, beta / TWO_PI  # source, panel frame
                gx, gy = u_xi * cj - u_eta * sj, u_xi * sj + u_eta * cj
                vx, vy = gy, -gx  # clockwise vortex sheet: the source's field turned -90 deg
                rn_s.append(-gx * si + gy * ci)
                rt_s.append(gx * ci + gy * si)
                rn_v.append(-vx * si + vy * ci)
                rt_v.append(vx * ci + vy * si)
            ns.append(rn_s)
            ts.append(rt_s)
            nv.append(rn_v)
            tv.append(rt_v)
        self._ts, self._tv = ts, tv
        a = [ns[i] + [sum(nv[i])] for i in range(n)]
        # Kutta: tangential speeds on the first and last panels sum to zero
        a.append([ts[0][j] + ts[n - 1][j] for j in range(n)] + [sum(tv[0]) + sum(tv[n - 1])])
        self._lu = _lu(a)
        self._unit = {}
        for key, (vx, vy) in (("cos", (1.0, 0.0)), ("sin", (0.0, 1.0))):
            rhs = [-(-vx * self.sin_t[i] + vy * self.cos_t[i]) for i in range(n)]
            rhs.append(-(vx * (self.cos_t[0] + self.cos_t[n - 1]) + vy * (self.sin_t[0] + self.sin_t[n - 1])))
            sol = _solve(self._lu, rhs)
            q, g = sol[:n], sol[n]
            vt = [
                vx * self.cos_t[i]
                + vy * self.sin_t[i]
                + sum(ts[i][j] * q[j] for j in range(n))
                + g * sum(tv[i])
                for i in range(n)
            ]
            self._unit[key] = (vt, g)

    @property
    def n(self) -> int:
        return len(self.length)

    def speeds(self, alpha: float) -> list[float]:
        c, s = math.cos(alpha), math.sin(alpha)
        vc, vs = self._unit["cos"][0], self._unit["sin"][0]
        return [c * a + s * b for a, b in zip(vc, vs, strict=True)]

    def circulation_cl(self, alpha: float) -> float:
        """Lift from Kutta–Joukowski: 2 Gamma / (V c), Gamma the vortex strength times the
        perimeter."""
        g = math.cos(alpha) * self._unit["cos"][1] + math.sin(alpha) * self._unit["sin"][1]
        return 2 * g * sum(self.length) / self.chord

    @property
    def chord(self) -> float:
        xs = [p[0] for p in self.pts]
        return max(xs) - min(xs)

    def forces(self, alpha: float) -> tuple[float, float]:
        """(cl, cm about the quarter chord) from the surface pressures."""
        vt = self.speeds(alpha)
        fx = fy = m = 0.0
        x_ref = min(p[0] for p in self.pts) + 0.25 * self.chord
        for i in range(self.n):
            cp = 1 - vt[i] ** 2
            # pressure pushes inward: -cp n length, n the outward normal (-sin, cos) (the loop
            # runs clockwise, so outward is to the left of the direction of travel)
            nx, ny = -self.sin_t[i], self.cos_t[i]
            dfx, dfy = -cp * nx * self.length[i], -cp * ny * self.length[i]
            fx += dfx
            fy += dfy
            m += (self.xm[i] - x_ref) * (-dfy) + self.ym[i] * dfx
        c = self.chord
        ca, sa = math.cos(alpha), math.sin(alpha)
        return (fy * ca - fx * sa) / c, m / (c * c)


# --------------------------------------------------------------------------- boundary layer
@dataclass
class Surface:
    """One surface's boundary layer, stagnation point to trailing edge."""

    x_transition: float  # chord fraction (1: laminar to the end)
    x_separation: float  # chord fraction where the turbulent layer separates (1: attached)
    theta_te: float  # momentum thickness at the trailing edge / chord
    h_te: float  # shape factor there
    ue_te: float  # edge speed there / V
    laminar_bubble: bool  # transition forced by laminar separation


def _h1_of_h(h: float) -> float:
    if h <= 1.6:
        return 3.3 + 0.8234 * (h - 1.1) ** -1.287
    return 3.3 + 1.5501 * (h - 0.6778) ** -3.064


def _h_of_h1(h1: float) -> float:
    if h1 >= 5.3:
        return 1.1 + ((h1 - 3.3) / 0.8234) ** (1 / -1.287)
    return 0.6778 + ((h1 - 3.3) / 1.5501) ** (1 / -3.064)


def march(s: list[float], ue: list[float], x: list[float], re: float, chord: float = 1.0) -> Surface:
    """Integral boundary layer along arc length ``s`` (from the stagnation point, chord
    units) with edge speeds ``ue`` (/V, positive) at chord stations ``x``; ``re`` = V c / nu."""
    nu = chord / re  # V = 1
    n = len(s)
    # Thwaites from the stagnation point: theta^2 = 0.45 nu / ue^6 * int ue^5 ds, started
    # with the stagnation value 0.075 nu / (due/ds)
    integral = 0.0
    theta = math.sqrt(0.075 * nu / max(ue[0] / max(s[0], 1e-9), 1e-6)) if s[0] > 0 else 0.0
    turbulent = False
    bubble = False
    x_tr, x_sep = 1.0, 1.0
    h = 2.59
    for k in range(1, n):
        ds = s[k] - s[k - 1]
        if ds <= 0:
            continue
        due = (ue[k] - ue[k - 1]) / ds
        if not turbulent:
            integral += 0.5 * (ue[k] ** 5 + ue[k - 1] ** 5) * ds
            th2 = 0.45 * nu * integral / ue[k] ** 6 + (theta**2 if k == 1 else 0.0) * (ue[0] / ue[k]) ** 6
            if k == 1:
                integral += theta**2 * ue[0] ** 6 / (0.45 * nu)
                th2 = 0.45 * nu * integral / ue[k] ** 6
            theta = math.sqrt(max(th2, 1e-30))
            lam = th2 / nu * due
            re_theta = ue[k] * theta / nu
            re_x = ue[k] * s[k] / nu
            michel = re_theta > 1.174 * (1 + 22400 / max(re_x, 1.0)) * re_x**0.46
            if lam < LAMBDA_SEP or michel:
                turbulent = True
                bubble = not michel
                x_tr = x[k]
                h = H_TRANSITION
            continue
        # Head: d(theta)/ds = cf/2 - (h + 2) theta/ue due/ds; d(ue theta H1)/ds = ue F(H1)
        if x_sep < 1.0:
            continue
        h1 = _h1_of_h(h)
        steps = max(1, int(ds / (0.002 * chord)))
        dt = ds / steps
        u0, u1 = ue[k - 1], ue[k]
        for j in range(steps):
            u = u0 + (u1 - u0) * (j + 0.5) / steps
            re_theta = max(u * theta / nu, 50.0)
            cf = 0.246 * 10 ** (-0.678 * h) * re_theta**-0.268
            dtheta = cf / 2 - (h + 2) * theta / u * due
            f = 0.0306 * max(h1 - 3.0, 1e-6) ** -0.6169
            dflux = u * f  # d(u theta H1)/ds
            flux = u * theta * h1 + dflux * dt
            theta = max(theta + dtheta * dt, 1e-9)
            u_next = u0 + (u1 - u0) * (j + 1) / steps
            h1 = max(flux / (u_next * theta), 3.32)
            h = _h_of_h1(h1)
            if h > H_SEP:
                x_sep = x[k]
                break
    return Surface(x_tr, x_sep, theta / chord, h, ue[-1], bubble)


@dataclass(frozen=True)
class Point:
    alpha_deg: float
    cl: float
    cd: float
    cm: float
    cl_inviscid: float
    upper: Surface
    lower: Surface


class Section:
    """A shape's polar: ``point(alpha, re)``, ``polar(alphas, re)``."""

    def __init__(self, pts: list[tuple[float, float]]):
        self.pts = pts
        self.inv = Inviscid(pts)
        self.thickness = thickness(pts)
        p = pts
        self._s = [0.0]
        for i in range(1, len(p)):
            self._s.append(self._s[-1] + math.hypot(p[i][0] - p[i - 1][0], p[i][1] - p[i - 1][1]))

    def point(self, alpha_deg: float, re: float) -> Point:
        inv = self.inv
        a = math.radians(alpha_deg)
        vt = inv.speeds(a)
        cl_inv, cm = inv.forces(a)
        n = inv.n
        # stagnation: where the tangential speed changes sign (negative on the lower part of the
        # loop near the leading edge, positive after)
        k = next((i for i in range(n - 1) if vt[i] <= 0 < vt[i + 1]), None)
        if k is None:
            k = min(range(n), key=lambda i: abs(vt[i]))
        f = vt[k] / (vt[k] - vt[k + 1]) if k + 1 < n and vt[k] != vt[k + 1] else 0.5
        s_mid = [(self._s[i] + self._s[i + 1]) / 2 for i in range(n)]
        s_stag = s_mid[k] + f * (s_mid[min(k + 1, n - 1)] - s_mid[k])
        x0 = min(q[0] for q in self.pts)
        c = inv.chord
        # march to 99 % chord: the inviscid flow stagnates at a closed trailing edge, which no
        # real boundary layer sees (it leaves as a wake), and Squire-Young wants the edge there
        end = x0 + X_END * c
        up = [i for i in range(k + 1, n) if inv.xm[i] <= end]
        lo = [i for i in range(k, -1, -1) if inv.xm[i] <= end]
        upper = march(
            [s_mid[i] - s_stag for i in up],
            [abs(vt[i]) for i in up],
            [(inv.xm[i] - x0) / c for i in up],
            re,
            c,
        )
        lower = march(
            [s_stag - s_mid[i] for i in lo],
            [abs(vt[i]) for i in lo],
            [(inv.xm[i] - x0) / c for i in lo],
            re,
            c,
        )
        cd = sum(
            2 * sf.theta_te * max(sf.ue_te, 0.3) ** ((min(sf.h_te, 2.5) + 5) / 2) for sf in (upper, lower)
        )
        # separation: Kirchhoff's lift of a plate separated at f, and the separated wake's drag
        sep = upper.x_separation if cl_inv >= 0 else lower.x_separation
        kirchhoff = ((1 + math.sqrt(max(sep, 0.0))) / 2) ** 2
        cl = DECAMBER * cl_inv * kirchhoff
        if sep < 1.0:
            cd += 0.5 * (1 - sep) ** 2 * abs(math.sin(a)) + 0.02 * (1 - sep)
        return Point(alpha_deg, cl, cd, cm * DECAMBER, cl_inv, upper, lower)

    def polar(self, alphas: list[float], re: float) -> list[Point]:
        return [self.point(a, re) for a in alphas]

    def zero_lift(self) -> float:
        """Zero-lift angle, deg (inviscid; the scaling keeps the zero)."""
        c0 = self.inv.circulation_cl(0.0)
        c1 = self.inv.circulation_cl(math.radians(1.0))
        return -c0 / (c1 - c0)

    def cl_max(
        self, re: float, alpha_lo: float = 0.0, alpha_hi: float = 24.0, step: float = 0.5
    ) -> tuple[float, float]:
        """(cl_max, its angle in deg): the peak of the viscous lift curve."""
        best = (-math.inf, alpha_lo)
        a = alpha_lo
        while a <= alpha_hi:
            p = self.point(a, re)
            if p.cl > best[0]:
                best = (p.cl, a)
            a += step
        return best
