"""Propeller slipstream on the vortex lattice: what the props' wash does to the wing and tail.

Each prop is an actuator disc (momentum theory, Glauert). Behind a disc carrying thrust ``T``
at axial speed ``V`` the air speeds up by ``dv = sqrt(V^2 + 2 T / (rho A)) - V`` far
downstream, half of it at the disc; along the axis the increase grows as
``dv/2 (1 + s / sqrt(s^2 + R^2))`` (``s`` downstream of the disc) and the tube contracts to keep
the mass flow. The blades also leave the air turning with them (swirl): the torque ``Q``
becomes angular momentum, ``Q = rho V_disc Omega pi R^4 / 2`` for a solid-body swirl ``Omega``.

The jet enters the lattice as onset flow: every panel the tube covers (by the share of its
span inside the tube) sees the free stream plus the jet's axial and swirl velocity, both in the
boundary condition and in the Kutta-Joukowski force, so the extra lift, the elevator and rudder
working in faster air, and the extra downwash the boosted wing throws on the tail all come
from the same solve. Forces are quadratic in the onset, so with the jet's axial increase ``dv``
and swirl speed ``ws`` (at the disc edge) every force and moment is exactly

    F = F_free + dv (u Fx + v Fy + w Fz) + dv^2 Fjj + dv V delta Fc + dv^2 delta Fcj
          + ws (u Sx + v Sy + w Sz) + ws^2 Sss + dv ws Sjs

(``u v w`` the body air velocity, ``delta`` a control deflection); ``tables`` returns those
coefficients and the flight model adds the products. The tube's shape is taken at one
reference loading (contraction changes slowly with it).

Honest limits: the jet runs along the thrust axis (not bent by the wing's downwash or the angle
of attack), the propeller's own normal force at an angle of attack, its thrust offset and its
gyroscopic moment are ``propeller``'s (the 6-DOF model adds them), the jet's extra profile drag
uses each strip's section drag at a typical lift, and the fuselage in the wash is not counted.
The jet is frozen: a surface does not weaken the swirl it straightens, so one with a chord long
against the prop's radius can take back a little more than the whole torque (FWX: wing and tail
about 1.06 of it). Swirl needs the prop's speed: from the static thrust and a static thrust
coefficient ``C_T0`` typical of small fixed-pitch props.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field

from . import airfoils, controls, vlm
from .model import Model, PropDisc, prop_discs

C_T0 = 0.10  # static thrust / (rho n^2 D^4) of a small fixed-pitch prop (APC-type data: 0.08..0.12)

Six = tuple[float, float, float, float, float, float]


def far_wake_increase(v_axial: float, thrust: float, rho: float, area: float) -> float:
    """Momentum theory: how much faster than ``v_axial`` the air leaves the disc far behind."""
    va = max(0.0, v_axial)
    if thrust <= 0.0:
        return 0.0
    return math.sqrt(va * va + 2.0 * thrust / (rho * area)) - va


def axial_fraction(s: float, radius: float) -> float:
    """Share of the far-wake speed increase reached ``s`` downstream of the disc (negative:
    upstream): a half at the disc, all of it far behind (the actuator disc's own field)."""
    return 0.5 * (1.0 + s / math.sqrt(s * s + radius * radius))


def tube_radius(s: float, radius: float, mu: float) -> float:
    """Radius of the stream tube through the disc ``s`` downstream, by continuity, for a far-wake
    increase ``mu`` times the free-stream speed (``mu`` 1: contracts to 0.87 R)."""
    return radius * math.sqrt((1.0 + 0.5 * mu) / (1.0 + mu * axial_fraction(s, radius)))


def overlap(a: tuple[float, float], b: tuple[float, float], centre: tuple[float, float], r: float):
    """The share of the segment a -> b (y, z) inside the circle, and the middle of that part."""
    dy, dz = b[0] - a[0], b[1] - a[1]
    fy, fz = a[0] - centre[0], a[1] - centre[1]
    qa = dy * dy + dz * dz
    if qa < 1e-18:
        return 0.0, a
    qb = fy * dy + fz * dz
    qc = fy * fy + fz * fz - r * r
    disc = qb * qb - qa * qc
    if disc <= 0.0:
        return 0.0, a
    sq = math.sqrt(disc)
    t1, t2 = max(0.0, (-qb - sq) / qa), min(1.0, (-qb + sq) / qa)
    if t2 <= t1:
        return 0.0, a
    tm = 0.5 * (t1 + t2)
    return t2 - t1, (a[0] + tm * dy, a[1] + tm * dz)


def wash(discs: tuple[PropDisc, ...], a: vlm.Vec, b: vlm.Vec, x: float, mu: float) -> tuple[float, vlm.Vec]:
    """At station ``x`` (model axes) of a panel whose span runs a -> b: the jet's axial speed
    increase per unit far-wake increase, and its swirl velocity per unit swirl speed at a disc
    edge, both as the panel's average (the share of it the tube covers)."""
    ax = 0.0
    sw = [0.0, 0.0, 0.0]
    for d in discs:
        rad = 0.5 * d.diameter
        s = x - d.x  # downstream of the disc is aft (+x) for a tractor and a pusher alike
        r = tube_radius(s, rad, mu)
        frac, (ym, zm) = overlap((a[1], a[2]), (b[1], b[2]), (d.y, d.z), r)
        if frac <= 0.0:
            continue
        ax += frac * axial_fraction(s, rad)
        if s > 0.0:  # the swirl starts at the blades; angular momentum is kept as the tube shrinks
            om = frac * (rad / r) ** 2 / rad
            # turning with the blades: right-hand about the flight direction (-x here)
            sw[1] += om * d.hand * (zm - d.z)
            sw[2] -= om * d.hand * (ym - d.y)
    return ax, (sw[0], sw[1], sw[2])


@dataclass(frozen=True)
class Tables:
    """Slipstream force and moment coefficients, body axes (x forward, y right, z down) about the
    centre of gravity, per unit air density: multiply as the module docstring says (N and N m
    for speeds in m/s)."""

    fu: Six
    fv: Six
    fw: Six
    fjj: Six
    fc: dict[str, Six] = field(default_factory=dict)
    fcj: dict[str, Six] = field(default_factory=dict)
    su: Six = (0.0,) * 6
    sv: Six = (0.0,) * 6
    sw: Six = (0.0,) * 6
    sss: Six = (0.0,) * 6
    sjs: Six = (0.0,) * 6
    drag1: float = 0.0  # sum of (strip area x section cd x jet share): profile drag in the wash, m^2
    drag2: float = 0.0  # the same with the share squared


def _induced_all(lat: vlm.Lattice, gamma: list[float]) -> list[vlm.Vec]:
    return [vlm._induced(row, gamma) for row in lat.w_mid]


def _force(lat: vlm.Lattice, ref: vlm.Vec, gamma: list[float], vel: list[vlm.Vec]) -> Six:
    """Kutta-Joukowski sum rho Gamma (V x l) at unit density, moments about ``ref``, turned from
    lattice axes (x aft, y right, z up) into body axes (x forward, y right, z down)."""
    fx = fy = fz = mx = my = mz = 0.0
    for i, pan in enumerate(lat.panels):
        g = gamma[i]
        if g == 0.0:
            continue
        f = vlm._mul(vlm._cross(vel[i], vlm._sub(pan.b, pan.a)), g)
        m = vlm._cross(vlm._sub(vlm._mul(vlm._add(pan.a, pan.b), 0.5), ref), f)
        fx, fy, fz = fx + f[0], fy + f[1], fz + f[2]
        mx, my, mz = mx + m[0], my + m[1], mz + m[2]
    return (-fx, fy, -fz, -mx, my, -mz)


class _State:
    """A circulation and the onset it sees at the bound-vortex midpoints."""

    def __init__(self, lat: vlm.Lattice, gamma: list[float], onset: list[vlm.Vec]):
        self.gamma, self.onset = gamma, onset
        self.ind = _induced_all(lat, gamma)


def _add6(a: Six, b: Six) -> Six:
    return tuple(x + y for x, y in zip(a, b, strict=True))  # type: ignore[return-value]


def _cross_force(lat: vlm.Lattice, ref: vlm.Vec, a: _State, b: _State) -> Six:
    """The part of the force of a + b that is in neither alone (the bilinear cross term)."""
    va = [vlm._add(b.onset[i], b.ind[i]) for i in range(len(lat.panels))]
    vb = [vlm._add(a.onset[i], a.ind[i]) for i in range(len(lat.panels))]
    return _add6(_force(lat, ref, a.gamma, va), _force(lat, ref, b.gamma, vb))


def _self_force(lat: vlm.Lattice, ref: vlm.Vec, a: _State) -> Six:
    return _force(lat, ref, a.gamma, [vlm._add(a.onset[i], a.ind[i]) for i in range(len(lat.panels))])


def tables(
    model: Model,
    lat: vlm.Lattice,
    ref: vlm.Vec,
    alpha_deg: float,
    mu: float,
    v_ref: float,
    rho: float,
    discs: tuple[PropDisc, ...] | None = None,
    axial: list[float] | None = None,
) -> Tables | None:
    """The slipstream coefficients of ``model`` on its (solved) lattice, controls linearised at
    ``alpha_deg`` as ``controls.derivatives`` does; ``mu`` sets the tube's contraction. None
    without props. ``axial`` (per panel, tests) replaces the jet's axial share and drops swirl."""
    discs = prop_discs(model) if discs is None else discs
    if not discs and axial is None:
        return None
    pans = lat.panels
    n = len(pans)
    zero = (0.0, 0.0, 0.0)
    if axial is not None:
        j_cp = j_mid = list(axial)
        s_cp = s_mid = [zero] * n
    else:
        j_cp, s_cp, j_mid, s_mid = [], [], [], []
        for p in pans:
            jc, sc = wash(discs, p.a, p.b, p.cp[0], mu)
            jm, sm = wash(discs, p.a, p.b, 0.5 * (p.a[0] + p.b[0]), mu)
            j_cp.append(jc)
            s_cp.append(sc)
            j_mid.append(jm)
            s_mid.append(sm)

    def solve(rhs: list[float]) -> list[float]:
        return vlm._lu_solve(lat.lu, lat.piv, rhs) if any(rhs) else [0.0] * n

    free = {
        k: _State(lat, lat.unit_solutions[k], [tuple(1.0 if i == j else 0.0 for i in range(3))] * n)  # type: ignore[misc]
        for j, k in enumerate("xyz")
    }
    jet = _State(
        lat, solve([-j_cp[i] * pans[i].n[0] for i in range(n)]), [(j_mid[i], 0.0, 0.0) for i in range(n)]
    )
    swirl = _State(lat, solve([-vlm._dot(s_cp[i], pans[i].n) for i in range(n)]), s_mid)
    out = {
        "fu": _cross_force(lat, ref, free["x"], jet),
        # lattice y is the onset's -v (body v is the aircraft's own sideways speed)
        "fv": tuple(-c for c in _cross_force(lat, ref, free["y"], jet)),
        "fw": _cross_force(lat, ref, free["z"], jet),
        "fjj": _self_force(lat, ref, jet),
    }
    if any(any(s) for s in s_cp):
        out["su"] = _cross_force(lat, ref, free["x"], swirl)
        out["sv"] = tuple(-c for c in _cross_force(lat, ref, free["y"], swirl))
        out["sw"] = _cross_force(lat, ref, free["z"], swirl)
        out["sss"] = _self_force(lat, ref, swirl)
        out["sjs"] = _cross_force(lat, ref, jet, swirl)
    vt = vlm.freestream(alpha_deg, 0.0)
    fc: dict[str, Six] = {}
    fcj: dict[str, Six] = {}
    for ch in controls.CHANNELS:
        th = controls.deflection_angles(model, lat, ch)
        if not any(th):
            continue
        cd = [controls._chord_dir(p) for p in pans]
        ctl = _State(lat, solve([-vlm._dot(vt, cd[i]) * th[i] for i in range(n)]), [zero] * n)
        cj = _State(lat, solve([-j_cp[i] * cd[i][0] * th[i] for i in range(n)]), [zero] * n)
        # dv V delta: the deflected surface in the jet, and the jet-made circulation of the flap
        # in the free stream; dv^2 delta: the jet's flap circulation in the jet
        fc[ch] = _add6(_cross_force(lat, ref, ctl, jet), _cross_force(lat, ref, cj, _vt_state(lat, vt, free)))
        fcj[ch] = _cross_force(lat, ref, cj, jet)
    # profile drag of the strips in the wash (section drag at a typical lift)
    d1 = d2 = 0.0
    for st in lat.strips:
        share = sum(j_mid[i] for i in st.panels) / max(1, len(st.panels))
        if share == 0.0:
            continue
        re = airfoils.reynolds(v_ref, st.chord, rho)
        cd = st.airfoil.cd(0.0 if st.vertical else 0.3, re)
        d1 += st.chord * st.width * cd * share
        d2 += st.chord * st.width * cd * share * share
    return Tables(**out, fc=fc, fcj=fcj, drag1=d1, drag2=d2)  # type: ignore[arg-type]


def _vt_state(lat: vlm.Lattice, vt: vlm.Vec, free: dict[str, _State]) -> _State:
    """The unit free stream at the controls' linearisation angle, as one state."""
    gamma = [
        vt[0] * gx + vt[1] * gy + vt[2] * gz
        for gx, gy, gz in zip(*(free[k].gamma for k in "xyz"), strict=True)
    ]
    ind = [
        vlm._add(vlm._add(vlm._mul(a, vt[0]), vlm._mul(b, vt[1])), vlm._mul(c, vt[2]))
        for a, b, c in zip(*(free[k].ind for k in "xyz"), strict=True)
    ]
    st = _State.__new__(_State)
    st.gamma, st.onset, st.ind = gamma, [vt] * len(lat.panels), ind
    return st


def prop_speed(static_thrust_each: float, diameter: float, rho: float) -> float:
    """Shaft speed, rad/s, from the static thrust and ``C_T0`` (T = C_T0 rho n^2 D^4)."""
    if static_thrust_each <= 0.0 or diameter <= 0.0:
        return 0.0
    return 2.0 * math.pi * math.sqrt(static_thrust_each / (C_T0 * rho * diameter**4))


def swirl_speed(torque: float, v_disc: float, rho: float, radius: float) -> float:
    """Tangential speed at the disc edge of a solid-body swirl carrying ``torque``'s angular
    momentum through the disc at axial speed ``v_disc``."""
    if torque <= 0.0 or v_disc <= 1e-6:
        return 0.0
    return 2.0 * torque / (rho * v_disc * math.pi * radius**3)
