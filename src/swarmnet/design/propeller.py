"""Blade-element propeller: what a fixed-pitch prop does when the air crosses its disc.

The 6-DOF model takes a prop's thrust from its power and static thrust (``sixdof``), and its
torque and slipstream from momentum theory (``slipstream``). This module adds the two loads
that only the blades explain. Both arise when the disc meets the air at an angle (the aircraft
at an angle of attack or sideslip, or turning about a CG the disc is away from):

* **Normal force** (a helicopter's H-force): the advancing blade's extra drag and the tilt of
  its lift leave a net force in the disc plane. It points against the hub's sideways motion
  through the air, so a tractor prop ahead of the CG acts like a small fin ahead of the CG:
  it moves the neutral point forward.
* **Thrust offset** (P-factor): the advancing blade meets the air faster and makes more
  thrust, so the thrust's line moves to that side. With a right-hand prop (clockwise seen
  from behind) climbing nose-high, the right-hand, descending blade pulls harder and the
  nose yaws left.

The model is a strip-by-strip, azimuth-by-azimuth sum over the blades (``loads``): lift slope
``LIFT_SLOPE`` up to ``BLADE_STALL``, then a flat plate; constant geometric pitch (the blade
angle is atan(P / (2 pi r))); a uniform induced inflow from momentum theory that includes the
cross-flow (Glauert). The chord is set so that the static thrust coefficient matches the
``C_T0`` the rest of the simulator uses (``slipstream.prop_speed``), so this prop is the one
the slipstream and torque assume. Tables (``table``) give the thrust, the power and both
cross-flow loads against advance ratio J and the cross-flow ratio mu = V_cross / (n D); in
flight the operating J follows from the thrust and the axial speed (``operating_point``).

Checked in ``tests/test_propeller.py`` against the classical closed forms of an untwisted
blade (in-plane force sigma a theta lambda mu / 4, thrust-offset moment
sigma a mu (theta / 3 - lambda / 4) / 2), the zero-thrust advance ratio of a real
pitch, and the mirror symmetry of a left-hand prop.

The section's lift slope, drag and zero-lift angle (``SECTION``) are fitted to the UIUC
Propeller Database's wind-tunnel runs of APC Thin Electric props (``prop_calibration``,
``prop_calibration.json``); the fitted lift slope also absorbs the tip loss the strips leave
out.

Limits: no non-uniform (skewed-wake) inflow, so no side force across the cross-flow; blades
are rigid; a prop making no thrust is taken as stopped (an ESC's brake, a folding prop), not
windmilling; the motor bell's spin is left out of the gyroscopic moment.
"""

from __future__ import annotations

import json
import math
import re
from bisect import bisect_left
from collections.abc import Callable
from dataclasses import dataclass
from functools import lru_cache
from pathlib import Path

LIFT_SLOPE = 5.7  # per rad: a thin section, 2 pi less tip loss and thickness
BLADE_CD = 0.02  # profile drag of the section
BLADE_STALL = math.radians(15.0)  # past the zero-lift angle
ZERO_LIFT = math.radians(-2.0)  # a cambered section lifts at zero geometric angle
# the blade section as first written, and as calibrated against wind-tunnel data
# (``prop_calibration``); ``cd2`` is the drag's rise with the angle off zero lift, per rad^2
SECTION_UNCALIBRATED = {"lift_slope": LIFT_SLOPE, "cd0": BLADE_CD, "cd2": 0.0, "alpha0_deg": -2.0}
SECTION = dict(SECTION_UNCALIBRATED)
_CAL = Path(__file__).with_name("prop_calibration.json")
if _CAL.is_file():
    SECTION.update(json.loads(_CAL.read_text(encoding="utf-8"))["section"])
BLADES = 2
ROOT = 0.15  # the hub: the blade starts at 15 % of the radius
RADIAL = 12  # strips per blade
AZIMUTH = 16  # positions round the disc (one when the flow is axial)
PITCH_RATIO = 0.55  # pitch / diameter when the prop's name does not say
C_T0 = 0.10  # static thrust / (rho n^2 D^4): the value ``slipstream.C_T0`` assumes
# prop mass ~ k D^3 (APC E-type 8-13 inch: 9x6E 13 g, 10x7E 20 g, 12x6E 31 g); blades taper,
# so the inertia is about a quarter of m R^2
MASS_PER_D3 = 1.1  # kg / m^3
INERTIA_FACTOR = 0.25
MU_GRID = (0.0, 0.05, 0.1, 0.2, 0.35, 0.5, 0.75, 1.0)
J_STEP = 0.05


@dataclass(frozen=True)
class Loads:
    """What the blades do, time-averaged over a turn. Directions: ``t`` the thrust axis, ``c``
    the hub's motion across the disc (through still air), ``s = t x c``."""

    thrust: float  # N, along t
    torque: float  # N m, the shaft torque the blades take
    h: float  # N, in-plane force along c (negative: against the hub's motion)
    side: float  # N, in-plane force along s
    m_c: float  # N m, moment about the hub along c (the thrust's offset)
    m_s: float  # N m, along s
    v_induced: float  # m/s


def pitch_ratio(prop: str) -> float:
    """Pitch / diameter from a prop name: "9x5", "10x4.7", "2 x 9x5 folding", "8 x 6 pusher"."""
    m = re.search(r"(\d+(?:\.\d+)?)x(\d+(?:\.\d+)?)", prop or "") or re.search(
        r"(\d+(?:\.\d+)?)\s*x\s*(\d+(?:\.\d+)?)\s*(?:$|[a-z])", prop or ""
    )
    if not m or float(m[1]) <= 0:
        return PITCH_RATIO
    return float(m[2]) / float(m[1])


def _section(
    alpha: float, lift_slope: float, stall: float | None, cd0: float, alpha0: float, cd2: float = 0.0
) -> tuple[float, float]:
    alpha = (alpha - alpha0 + math.pi) % (2 * math.pi) - math.pi
    if stall is None or abs(alpha) <= stall:
        return lift_slope * alpha, cd0 + cd2 * alpha * alpha
    # past the stall: a flat plate's lift shape, scaled to meet the attached line at the stall
    k = lift_slope * stall / math.sin(2 * stall)
    return k * math.sin(2 * alpha), cd0 + 2.0 * math.sin(alpha) ** 2


def loads(
    radius: float,
    chord: float | Callable[[float], float],
    theta: Callable[[float], float],
    n: float,
    v_axial: float,
    v_cross: float,
    rho: float = 1.225,
    *,
    blades: int = BLADES,
    lift_slope: float = SECTION["lift_slope"],
    cd0: float = SECTION["cd0"],
    cd2: float = SECTION["cd2"],
    stall: float | None = BLADE_STALL,
    alpha0: float = math.radians(SECTION["alpha0_deg"]),
    root: float = ROOT,
    v_induced: float | None = None,
    hand: int = 1,
    radial: int = RADIAL,
    azimuth: int = AZIMUTH,
) -> Loads:
    """Blade-element loads of a prop turning at ``n`` rev/s (``hand`` +1: clockwise seen from
    behind) with the air coming at ``v_axial`` along its axis and its hub moving ``v_cross``
    across the disc. ``theta(r)`` is the blade angle at radius r; ``chord`` a constant or a
    function of r (a measured blade, ``prop_calibration``). With ``v_induced`` None the
    induced inflow is solved from momentum theory (with the cross-flow, Glauert)."""
    omega = 2 * math.pi * n
    dr = radius * (1 - root) / radial
    rs = [radius * root + dr * (i + 0.5) for i in range(radial)]
    th = [theta(r) for r in rs]
    cs = [chord(r) for r in rs] if callable(chord) else [chord] * len(rs)
    m = azimuth if v_cross != 0.0 else 1
    psis = [2 * math.pi * (j + 0.5) / m for j in range(m)]
    w_az = blades / m
    area = math.pi * radius * radius

    def total(vi: float) -> Loads:
        up = v_axial + vi
        t = q = h = side = mc = ms = 0.0
        for psi in psis:
            sp, cp = math.sin(psi), math.cos(psi)
            for r, ang, ch in zip(rs, th, cs, strict=True):
                ut = omega * r - hand * v_cross * sp
                w2 = ut * ut + up * up
                if w2 <= 0.0:
                    continue
                cl, cd = _section(ang - math.atan2(up, ut), lift_slope, stall, cd0, alpha0, cd2)
                qe = 0.5 * rho * w2 * ch * dr * w_az
                wv = math.sqrt(w2)
                dt = qe * (cl * ut - cd * up) / wv
                f_tau = -qe * (cl * up + cd * ut) / wv  # along the blade's motion
                t += dt
                q -= f_tau * r
                # the blade's motion: hand (cos psi s - sin psi c); its place: cos psi c + sin psi s
                h -= hand * f_tau * sp
                side += hand * f_tau * cp
                # r x t for r = cos psi c + sin psi s: sin psi c - cos psi s
                mc += dt * r * sp
                ms -= dt * r * cp
        return Loads(t, q, h, side, mc, ms, vi)

    if v_induced is not None:
        return total(v_induced)

    # momentum: T = 2 rho A v_i sqrt((V_a + v_i)^2 + V_c^2)
    # the blades' thrust falls as v_i grows and momentum's rises: one root, bracketed and found
    # by regula falsi (Illinois)
    def gap(vi: float) -> tuple[float, Loads]:
        ld = total(vi)
        return ld.thrust - 2 * rho * area * vi * math.hypot(v_axial + vi, v_cross), ld

    g_lo, ld_lo = gap(0.0)
    if g_lo <= 0.0:
        return ld_lo  # no thrust: no induced flow
    lo, hi = 0.0, max(1e-3, omega * radius)
    g_hi, ld_hi = gap(hi)
    while g_hi > 0.0 and hi < 1e3:
        lo, g_lo, ld_lo = hi, g_hi, ld_hi
        hi *= 2.0
        g_hi, ld_hi = gap(hi)
    side = 0
    ld = ld_lo
    for _ in range(60):
        vi = (lo * g_hi - hi * g_lo) / (g_hi - g_lo)
        g, ld = gap(vi)
        if abs(g) <= 1e-9 * max(1.0, abs(ld.thrust)) or hi - lo < 1e-9 * max(1.0, omega * radius):
            break
        if g > 0.0:
            lo, g_lo = vi, g
            if side == 1:
                g_hi *= 0.5
            side = 1
        else:
            hi, g_hi = vi, g
            if side == -1:
                g_lo *= 0.5
            side = -1
    return ld


def helix(diameter: float, ratio: float) -> Callable[[float], float]:
    """The blade angle of a constant-pitch prop: atan(P / (2 pi r))."""
    pitch = ratio * diameter
    return lambda r: math.atan2(pitch, 2 * math.pi * r)


@dataclass(frozen=True)
class Table:
    """A prop's loads against advance ratio J = V / (n D) and cross-flow ratio mu = V_c / (n D),
    as coefficients on rho n^2 D^4 (forces) and rho n^2 D^5 (moments), right hand."""

    pitch_ratio: float
    chord_ratio: float  # chord / radius, set so the static thrust coefficient is C_T0
    j: tuple[float, ...]
    ct: tuple[float, ...]  # at mu = 0
    cp: tuple[float, ...]  # power / (rho n^3 D^5), at mu = 0
    y: tuple[float, ...]  # J / sqrt(C_T): rises with J, so J follows from thrust and speed
    mu: tuple[float, ...]
    ch: tuple[tuple[float, ...], ...]  # [J][mu]: in-plane force along the hub's cross motion
    cm: tuple[tuple[float, ...], ...]  # [J][mu]: thrust-offset moment along it

    @property
    def j_zero(self) -> float:
        """Advance ratio of zero thrust (the table's end)."""
        return self.j[-1]


def _coeffs(ratio: float, chord_ratio: float, j: float, mu: float) -> Loads:
    return loads(0.5, 0.5 * chord_ratio, helix(1.0, ratio), 1.0, j, mu, 1.0)


@lru_cache(maxsize=32)
def table(ratio: float) -> Table:
    """The coefficient tables of a prop of this pitch ratio (cached: they are dimensionless)."""
    ratio = round(ratio, 3)
    lo, hi = 0.01, 0.6
    for _ in range(40):  # the chord that gives the static thrust coefficient C_T0
        mid = 0.5 * (lo + hi)
        if _coeffs(ratio, mid, 0.0, 0.0).thrust < C_T0:
            lo = mid
        else:
            hi = mid
    chord = 0.5 * (lo + hi)
    js, ct, cp, ys, ch, cm = [], [], [], [], [], []
    j = 0.0
    while True:
        axial = _coeffs(ratio, chord, j, 0.0)
        if axial.thrust <= 1e-4 or j > 3.0:
            break
        js.append(j)
        ct.append(axial.thrust)
        cp.append(2 * math.pi * axial.torque)
        ys.append(j / math.sqrt(axial.thrust))
        row_h, row_m = [], []
        for mu in MU_GRID:
            ld = axial if mu == 0.0 else _coeffs(ratio, chord, j, mu)
            row_h.append(ld.h)
            row_m.append(ld.m_c)
        ch.append(tuple(row_h))
        cm.append(tuple(row_m))
        j = round(j + J_STEP, 6)
    # close the table at zero thrust, by straight-line extrapolation of the last step
    if len(js) >= 2:
        j0 = js[-1] + ct[-1] * (js[-1] - js[-2]) / max(1e-9, ct[-2] - ct[-1])
        js.append(j0)
        ct.append(0.0)
        cp.append(cp[-1])
        ys.append(math.inf)
        ch.append(ch[-1])
        cm.append(cm[-1])
    return Table(ratio, chord, tuple(js), tuple(ct), tuple(cp), tuple(ys), MU_GRID, tuple(ch), tuple(cm))


def _segment(xs: tuple[float, ...], x: float) -> tuple[int, float]:
    """Segment index and fraction of ``x`` in the increasing ``xs`` (clamped to the ends)."""
    if x <= xs[0]:
        return 0, 0.0
    i = bisect_left(xs, x)
    if i >= len(xs):
        return len(xs) - 2, 1.0
    return i - 1, (x - xs[i - 1]) / (xs[i] - xs[i - 1])


def _ct(tab: Table, j: float) -> float:
    i, f = _segment(tab.j, j)
    return tab.ct[i] + f * (tab.ct[i + 1] - tab.ct[i])


def operating_point(
    tab: Table, thrust: float, v_axial: float, rho: float, diameter: float
) -> tuple[float, float]:
    """(J, n rev/s) at which this prop makes ``thrust`` with the air coming at ``v_axial``:
    J / sqrt(C_T) = V_a D sqrt(rho / T) fixes J whatever the speed; then T = C_T rho n^2 D^4.
    No thrust: (J at zero thrust, 0), the prop stopped."""
    if thrust <= 0.0:
        return tab.j_zero, 0.0
    y = max(0.0, v_axial) * diameter * math.sqrt(rho / thrust)
    i = min(max(0, bisect_left(tab.y, y) - 1), len(tab.y) - 2)
    # C_T = c0 + s (J - j0) on this step: J^2 = y^2 C_T(J), a quadratic with one positive root
    j0, c0 = tab.j[i], tab.ct[i]
    s = (tab.ct[i + 1] - c0) / (tab.j[i + 1] - j0)
    y2 = y * y
    j = 0.5 * (y2 * s + math.sqrt(max(0.0, y2 * y2 * s * s + 4.0 * y2 * (c0 - s * j0))))
    ct = _ct(tab, j)
    if ct <= 0.0:
        return j, 0.0
    return j, math.sqrt(thrust / (ct * rho * diameter**4))


def cross_loads(
    tab: Table, j: float, n: float, v_cross: float, rho: float, diameter: float
) -> tuple[float, float]:
    """(in-plane force along the hub's cross motion N, thrust-offset moment along it N m) of a
    right-hand prop at (J, n) with its hub moving ``v_cross`` across the disc; a left-hand prop
    has the same force and the opposite moment. Past the table's last mu, straight on."""
    if n <= 0.0 or v_cross <= 0.0:
        return 0.0, 0.0
    mu = v_cross / (n * diameter)
    i, f = _segment(tab.j, j)
    mus = tab.mu
    k = min(max(0, bisect_left(mus, mu) - 1), len(mus) - 2)
    g = (mu - mus[k]) / (mus[k + 1] - mus[k])  # past the last mu: straight on

    def at(rows: tuple[tuple[float, ...], ...]) -> float:
        a = rows[i][k] + g * (rows[i][k + 1] - rows[i][k])
        b = rows[i + 1][k] + g * (rows[i + 1][k + 1] - rows[i + 1][k])
        return a + f * (b - a)

    scale = rho * n * n * diameter**4
    return at(tab.ch) * scale, at(tab.cm) * scale * diameter


def inertia(diameter: float) -> float:
    """Polar moment of inertia of a prop, kg m^2 (from its catalogue mass, ``MASS_PER_D3``)."""
    mass = MASS_PER_D3 * diameter**3
    return INERTIA_FACTOR * mass * (diameter / 2) ** 2
