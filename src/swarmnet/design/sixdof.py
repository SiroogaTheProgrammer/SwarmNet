"""Six-degree-of-freedom flight simulation of a fleet design: aero model, trim, time response.

The aerodynamic model is built once from the design's own analysis, so a change in ``fleet/``
changes how the aircraft flies:

* lift, pitching moment and their alpha slopes, stall angle and moment at zero alpha from the
  vortex-lattice + airfoil report (``performance.analyse``);
* the drag polar ``CD = CD0 + K (CL - CL_md)^2``, least-squares fitted to the report's
  level-flight drag (profile drag per strip at its Reynolds number, induced drag, parasite);
* rate and sideslip derivatives (``synth.dynamics.stability_derivatives``) and control
  derivatives (``controls``) from the lattice at the trim angle of attack;
* mass and inertia from the model's mass items (``synth.dynamics.inertia_tensor``);
* thrust ``throttle x min(static thrust, eta P / V)`` from the propulsion, along the thrust
  line through each prop disc (``model.prop_discs``), with the torque reaction and the
  slipstream (``slipstream``: each disc's jet and swirl over the wing and tail as onset flow on
  the lattice), and the blades' own loads (``propeller``, blade elements): each prop's normal
  force and thrust offset (P-factor) when the air crosses its disc, and the gyroscopic moment
  of its spin; a tractor loses a little static margin, a pusher gains some. An aircraft whose
  props do not cancel trims in all six axes (bank, aileron, rudder); ``power_effects=False``
  gives the power-off model of ``synth.dynamics``.

Past the stall each horizontal lifting surface works strip by strip (``StallStrip``, from the
lattice's own spanwise strips, merged to a few per side): every strip sees its own angle from
the relative wind plus the rotation, and once it passes its section stall angle its lift and
drag follow the Viterna-Corrigan post-stall curves at its own dynamic pressure, with the centre
of pressure moving aft. So one wing can stall before the other: a rudder nudge at the stall
drops a wing, roll damping reverses just past the stall (autorotation) and a full-deflection
spin entry gives an incipient spin. Below the stall the strips add exactly nothing and the
lattice's derivatives stand. A design without strips falls back to the lumped flat plate
``2 sin^2(a) cos(a)`` with a sigmoid (Beard & McLain, *Small Unmanned Aircraft*, 4.2).

The equations of motion are the standard rigid-body ones in body axes (x forward, y right,
z down), attitude as a unit quaternion, integrated with fourth-order Runge-Kutta. Control
surfaces follow their commands through a first-order servo (``SERVO_TAU``) and are limited to
``MAX_DEFLECTION``. Turbulence is the Dryden model of MIL-F-8785C at low altitude, driven by a
seeded random stream so a run repeats exactly.

Honest limits: quasi-steady aerodynamics (no unsteady lift or dynamic stall beyond the
alpha-dot terms); the fins stall in strips like the wing and the fuselage adds its cross-flow
drag (Allen and Perkins), so a held spin settles and its recovery is flown. A stalled
tailplane's wake blankets the fin strips in its path (``tail_shade``: the tail's chord swept
along the flow, NASA's tail-damping geometry), taking their yaw damping and rudder at spin
angles of attack; but the fleet's held spins settle steep, at an angle of attack under 30
degrees where the tailplane's wake passes behind the fin, so no flat spin is predicted (tested);
a control surface's deflection moves its strips' zero-lift angle and stall; ground effect (``ground``: the
lattice with its image in the ground) acts within a span or two of it, level. The airframe
meets the ground at the outermost points of its 3D model (``contact_points``), each a spring
and damper with sliding friction on grass, so a glide ends in a belly landing that slides to
a stop, a banked touchdown catches a wingtip, and a prop that sticks out below the belly
strikes (tested in ``tests/test_contact.py``). A design with ``[[gear]]`` rolls on its
wheels instead (``gear_forces``: sprung tyres, rolling and braking friction, side force with
slip angle, nose- or tail-wheel steering) and is flown off and back onto the ground by the
take-off and landing pilots (``simulate(..., takeoff=True)`` / ``land=True``; tested in
``tests/test_gear.py``). The linear modes in
``synth.dynamics`` come from the same derivatives; the tests check the nonlinear response
against them.
"""

from __future__ import annotations

import dataclasses
import math
import random
from dataclasses import asdict, dataclass, field

from . import airfoils, controls, geometry, ground, propeller, slipstream, vlm
from .geometry import body_profile
from .model import Model, prop_discs
from .performance import analyse
from .synth import dynamics

G = 9.81
MAX_DEFLECTION = math.radians(25.0)
SERVO_TAU = 0.05  # s, first-order servo lag
STALL_SHARPNESS = 70.0  # sigmoid M of the stall blend, per radian: the lift breaks over about 2 degrees
TURBULENCE_W20 = {"none": 0.0, "light": 7.7, "moderate": 15.4, "severe": 23.1}  # m/s at 6 m (15/30/45 kt)


@dataclass(frozen=True)
class StallStrip:
    """One spanwise strip of a wing, for the departure from attached flow past its own stall.

    Below the stall the lumped derivatives carry everything (they come from the same lattice);
    the strips only add what the stall takes away, strip by strip, so a wing whose tip stalls
    first, or one that is rolling (the down-going wing sees more angle), loses lift on one
    side: wing drop and autorotation."""

    area: float  # strip area / reference area
    x: float  # body axes from the centre of gravity, m (x forward, y right, z down)
    y: float
    z: float
    ny: float  # upward normal in body axes (0, ny, nz): dihedral tilts it inboard
    nz: float
    slope: float  # lift slope of the strip in the lattice, per rad (induced effects included)
    offset: float  # rad, its zero-lift angle below the aircraft's (twist, incidence, camber)
    stall: float  # rad, angle above its zero-lift line at which it reaches its section CLmax
    cd_max: float = 1.2  # Viterna's flat-plate drag at 90 degrees, 1.11 + 0.018 AR
    chord: float = 0.0  # m: the stalled normal force moves aft, from a quarter to half chord
    # zero-lift angle shift per radian of each channel (STRIP_CHANNELS) on this strip: a
    # deflected elevator, aileron or flap moves where its strip stalls
    dzl: tuple[float, float, float, float] = (0.0, 0.0, 0.0, 0.0)
    # a fin strip (normal sideways): stalls on sideslip and yaw rate; the lumped side-force,
    # roll and yaw derivatives carry it below the stall
    vertical: bool = False
    # a fin strip: its length along the span (m), and the tailplane section beside it (body x
    # of its leading and trailing edges, z, y; empty: none), whose stalled wake can blanket it
    span: float = 0.0
    shade: tuple[float, ...] = ()


STRIP_CHANNELS = ("elevator", "aileron", "rudder", "flap")
FLAP_CLMAX_GAIN = 0.6  # share of a plain flap's lift increment that also raises the section's
# maximum lift (handbook plain-flap data: about 0.5 to 0.7), so a surface deflected trailing edge
# down stalls at a lower angle of attack, and one deflected up at a higher one


@dataclass(frozen=True)
class AeroModel:
    codename: str
    revision: int
    alt_m: float
    rho: float
    mass: float
    ixx: float
    iyy: float
    izz: float
    ixz: float
    s: float
    b: float
    c: float
    # longitudinal (per radian; rates per non-dimensional rate p b / 2V, q c / 2V, r b / 2V)
    cl0: float
    cl_alpha: float
    cl_q: float
    cl_alpha_dot: float
    cd0: float
    k: float
    cl_md: float  # lift coefficient of minimum drag
    polar: tuple[tuple[float, float], ...]  # (CL, CD) of the analysis's level-flight curve, CL rising
    cm0: float
    cm_alpha: float
    cm_q: float
    cm_alpha_dot: float
    alpha_stall: float  # rad, stall angle from the analysis (lift at its maximum)
    cl_max: float
    alpha_blend: float  # rad, centre of the attached -> flat-plate blend, placed so the peak is cl_max
    # lateral-directional
    cy_beta: float
    cy_p: float
    cy_r: float
    croll_beta: float
    croll_p: float
    croll_r: float
    cn_beta: float
    cn_p: float
    cn_r: float
    # controls: {channel: {"cl", "cdi", "cy", "cm", "croll", "cn"}} per radian
    control: dict[str, dict[str, float]] = field(default_factory=dict)
    # propulsion
    static_thrust_n: float = 0.0
    thrust_power_w: float = 0.0
    v_trim: float = 0.0  # where the rate derivatives were taken
    # post-stall wing strips (see StallStrip); empty: the whole aircraft stalls as one
    strips: tuple[StallStrip, ...] = ()
    strip_dz_max: tuple[float, float, float, float] = (0.0, 0.0, 0.0, 0.0)  # largest |dzl| per channel
    strip_shift: float = 0.0  # rad, common shift of the strip stall angles, so the lift peak is cl_max
    strip_margin: float = 0.0  # rad, smallest (stall onset - zero-lift offset) over the strips
    strip_reach: float = 0.0  # m, farthest strip from the CG
    # ground effect (design/ground.py): rows of (CG height / span, d_cl0, cl_alpha ratio, phi,
    # d_cm0, d_cm_alpha), and the wing's free-air induced-drag factor CDi / CL^2
    ground: tuple[tuple[float, float, float, float, float, float], ...] = ()
    k_induced: float = 0.0
    # power effects (design/slipstream.py): each prop's disc centre in body axes from the CG
    # (x forward, y right, z down), its hand (+1 clockwise seen from behind); the thrust line;
    # shaft power at full throttle and the prop's speed (for the torque); the slipstream tables
    discs: tuple[tuple[float, float, float, int], ...] = ()
    disc_area: float = 0.0  # m^2, each
    thrust_dir: tuple[float, float, float] = (1.0, 0.0, 0.0)
    shaft_power_w: float = 0.0
    prop_omega: float = 0.0  # rad/s
    slip: slipstream.Tables | None = None
    # the blades (design/propeller.py): normal force and thrust offset across the disc, and the
    # spinning prop's gyroscopic moment; None leaves them out
    prop_table: propeller.Table | None = None
    prop_diameter: float = 0.0  # m
    prop_inertia: float = 0.0  # kg m^2, each prop
    asymmetric: bool = False  # torque or swirl that needs aileron and rudder to fly straight
    # fuselage cross-flow (Allen and Perkins): stations (x, z body axes from the CG, m; and the
    # side and vertical cross-flow drag areas eta Cdc h dx, eta Cdc w dx, m^2)
    body: tuple[tuple[float, float, float, float], ...] = ()
    # where the airframe can touch the ground (body axes from the CG) and the springs there
    contacts: tuple[Contact, ...] = ()
    contact_reach: float = 0.0  # m: the farthest contact point from the CG
    contact_k: float = 0.0  # N/m, each point
    contact_c: float = 0.0  # N s/m, each point
    # landing gear (``gear_forces``): each wheel's axle, spring and damper
    wheels: tuple[Wheel, ...] = ()

    def to_dict(self) -> dict:
        d = asdict(self)
        for k in (
            "strips",
            "slip",
            "body",
            "contacts",
            "prop_table",
            "wheels",
        ):  # geometry and tables, not results
            d.pop(k)
        return d


def _fit_polar(curve: list[dict]) -> tuple[float, float, float]:
    """Least squares CD = a + b CL + c CL^2 over the report's level-flight curve, returned as
    (CD0, K, CL_md) of CD = CD0 + K (CL - CL_md)^2."""
    rows = [(1.0, r["cl"], r["cl"] ** 2, r["cd"]) for r in curve]
    if len(rows) < 3:
        cl = [r["cl"] for r in curve] or [0.5]
        cd = [r["cd"] for r in curve] or [0.05]
        return min(cd), 0.05, sum(cl) / len(cl)
    ata = [[sum(r[i] * r[j] for r in rows) for j in range(3)] for i in range(3)]
    atb = [sum(r[i] * r[3] for r in rows) for i in range(3)]
    a, b, c = _solve3(ata, atb)
    if c <= 1e-6:  # degenerate fit: fall back to a plain parabola through the minimum
        best = min(curve, key=lambda r: r["cd"])
        return best["cd"], 0.05, best["cl"]
    cl_md = -b / (2 * c)
    return a - c * cl_md * cl_md, c, cl_md


def _solve3(a: list[list[float]], b: list[float]) -> list[float]:
    m = [row[:] + [rhs] for row, rhs in zip(a, b, strict=True)]
    for col in range(3):
        piv = max(range(col, 3), key=lambda r: abs(m[r][col]))
        m[col], m[piv] = m[piv], m[col]
        for r in range(3):
            if r != col and m[col][col] != 0:
                f = m[r][col] / m[col][col]
                m[r] = [x - f * y for x, y in zip(m[r], m[col], strict=True)]
    return [m[i][3] / m[i][i] for i in range(3)]


def aero_model(
    model: Model, alt_m: float = 0.0, n_span: int = 12, n_chord: int = 4, power_effects: bool = True
) -> AeroModel:
    """Build the flight model of a fixed-wing, flying-wing or quadplane design. With
    ``power_effects`` off, thrust acts along the x axis at the CG and the props leave no wash or
    torque (the power-off model the linear analysis in ``synth.dynamics`` describes)."""
    if model.type == "multirotor":
        raise ValueError("six-degree-of-freedom flight needs a wing: multirotors are not modelled here")
    rep = analyse(model, alt_m, n_span, n_chord)
    rho = rep["conditions"]["rho"]
    lat = vlm.build(model, n_span, n_chord)
    stab = rep["stability"]
    alpha_t = rep["trim"]["alpha_deg"] if rep["trim"]["alpha_deg"] is not None else 2.0
    v_t = rep["trim"]["v"] or 1.3 * rep["performance"]["v_stall"]
    iner = dynamics.inertia_tensor(model)
    d = dynamics.stability_derivatives(model, lat, alt_m, v_t, alpha_t, cg_z=iner["cg_z_m"])
    ctrl = controls.derivatives(model, lat, alpha_t, (model.cg_x, 0.0, iner["cg_z_m"]))
    cm0 = next((p["cm"] for p in rep["polar"] if abs(p["alpha"]) < 1e-9), None)
    if cm0 is None:  # interpolate the moment curve to zero alpha
        cm0 = rep["polar"][0]["cm"] - stab["cm_alpha"] * math.radians(rep["polar"][0]["alpha"])
    cd0, k, cl_md = _fit_polar(rep["curve"])
    polar = tuple(sorted((r["cl"], r["cd"]) for r in rep["curve"]))
    prop = model.propulsion
    eta = prop.prop_efficiency * prop.motor_efficiency if prop else 0.0
    strips = _stall_strips(
        model,
        lat,
        rho,
        rep["performance"]["v_stall"],
        iner["cg_z_m"],
        rep["trim"]["alpha_deg"] if rep["trim"]["alpha_deg"] is not None else 2.0,
    )
    ge = ground.ground_effect(model, iner["cg_z_m"])
    ge_rows = tuple(
        (r["h_over_b"], r["d_cl0"], r["cl_alpha_ratio"], r["phi"], r["d_cm0"], r["d_cm_alpha"])
        for r in ge["rows"]
    )
    wing_strips = tuple(st for st in strips if not st.vertical)
    shift = (
        _strip_shift(stab["cl0"], stab["cl_alpha"], rep["stall"]["cl_max"], wing_strips)
        if wing_strips
        else 0.0
    )
    power = _power_effects(model, lat, rho, alpha_t, v_t, iner["cg_z_m"]) if power_effects and prop else {}
    return AeroModel(
        codename=model.codename,
        revision=model.revision,
        alt_m=alt_m,
        rho=rho,
        mass=iner["mass_kg"],
        ixx=iner["ixx"],
        iyy=iner["iyy"],
        izz=iner["izz"],
        ixz=iner["ixz"],
        s=lat.s_ref,
        b=lat.b_ref,
        c=lat.c_ref,
        cl0=stab["cl0"],
        cl_alpha=stab["cl_alpha"],
        cl_q=d["cl_q"],
        cl_alpha_dot=d["cl_alpha_dot"],
        cd0=cd0,
        k=k,
        cl_md=cl_md,
        polar=polar,
        cm0=cm0,
        cm_alpha=stab["cm_alpha"],
        cm_q=d["cm_q"],
        cm_alpha_dot=d["cm_alpha_dot"],
        alpha_stall=math.radians(rep["stall"]["alpha_deg"]),
        cl_max=rep["stall"]["cl_max"],
        alpha_blend=_blend_centre(
            stab["cl0"], stab["cl_alpha"], rep["stall"]["cl_max"], math.radians(rep["stall"]["alpha_deg"])
        ),
        cy_beta=d["cy_beta"],
        cy_p=d["cy_p"],
        cy_r=d["cy_r"],
        croll_beta=d["cl_beta"],
        croll_p=d["cl_p"],
        croll_r=d["cl_r"],
        cn_beta=d["cn_beta"],
        cn_p=d["cn_p"],
        cn_r=d["cn_r"],
        control=ctrl,
        static_thrust_n=prop.static_thrust_n if prop else 0.0,
        thrust_power_w=prop.max_power_w * eta if prop else 0.0,
        v_trim=v_t,
        strips=strips,
        strip_shift=shift,
        strip_margin=min(
            (st.stall + (0.0 if st.vertical else shift) - STRIP_BLEND - abs(st.offset) for st in strips),
            default=0.0,
        ),
        strip_dz_max=tuple(max((abs(st.dzl[c]) for st in strips), default=0.0) for c in range(4)),  # type: ignore[arg-type]
        strip_reach=max((math.sqrt(st.x**2 + st.y**2 + st.z**2) for st in strips), default=0.0),
        ground=ge_rows,
        k_induced=ge["k_induced"],
        body=body_crossflow(model, iner["cg_z_m"]),
        **power,
        **_contacts(model, iner["cg_z_m"], iner["mass_kg"], power),
    )


def _power_effects(
    model: Model, lat: vlm.Lattice, rho: float, alpha_t: float, v_t: float, cg_z: float
) -> dict:
    """Prop discs, thrust line, torque and slipstream tables for ``AeroModel``."""
    p = model.propulsion
    discs = prop_discs(model)
    if p is None or not discs:
        return {}
    n = len(discs)
    dia = discs[0].diameter
    area = math.pi * dia * dia / 4
    dn, rt = math.radians(p.down_thrust_deg), math.radians(p.right_thrust_deg)
    # the tube's contraction at full throttle and the trim speed
    t_each = (
        min(p.static_thrust_n, p.max_power_w * p.prop_efficiency * p.motor_efficiency / max(v_t, 1.0)) / n
    )
    mu = slipstream.far_wake_increase(v_t, t_each, rho, area) / max(v_t, 1.0)
    tab = slipstream.tables(model, lat, (model.cg_x, 0.0, cg_z), alpha_t, mu, v_t, rho, discs)
    body = tuple((-(d.x - model.cg_x), d.y, -(d.z - cg_z), d.hand) for d in discs)
    asym = abs(sum(d.hand for d in discs)) > 0 or abs(sum(d.y for d in discs)) > 1e-6 or rt != 0.0
    return {
        "discs": body,
        "disc_area": area,
        "thrust_dir": (math.cos(dn) * math.cos(rt), math.cos(dn) * math.sin(rt), math.sin(dn)),
        "shaft_power_w": p.max_power_w * p.motor_efficiency,
        "prop_omega": slipstream.prop_speed(p.static_thrust_n / n, dia, rho),
        "slip": tab,
        "asymmetric": asym,
        "prop_table": propeller.table(propeller.pitch_ratio(p.prop)),
        "prop_diameter": dia,
        "prop_inertia": propeller.inertia(dia),
    }


def prop_cross(
    am: AeroModel, vb: tuple[float, float, float], rates: tuple[float, float, float], thrust: float
) -> tuple[list[float], list[float]]:
    """Force and moment (body axes, about the CG) of what the blades do beyond thrust and
    torque: each prop's normal force and thrust offset (P-factor) when its hub moves across
    the disc, through the air at the CG's speed plus the turn about the CG, and the gyroscopic
    moment of its spin (the airframe feels -omega x H). The prop's speed follows from its share
    of the thrust and the axial speed (``propeller.operating_point``); no thrust, no spin."""
    f = [0.0, 0.0, 0.0]
    m = [0.0, 0.0, 0.0]
    tab, n_discs = am.prop_table, len(am.discs)
    if tab is None or not n_discs:
        return f, m
    tk = thrust / n_discs
    tx, ty, tz = am.thrust_dir
    p, q, r = rates
    d, rho = am.prop_diameter, am.rho
    for x, y, z, hand in am.discs:
        hx, hy, hz = vb[0] + q * z - r * y, vb[1] + r * x - p * z, vb[2] + p * y - q * x
        va = hx * tx + hy * ty + hz * tz
        j, n = propeller.operating_point(tab, tk, va, rho, d)
        if n <= 0.0:
            continue
        cx, cy, cz = hx - va * tx, hy - va * ty, hz - va * tz
        vc = math.sqrt(cx * cx + cy * cy + cz * cz)
        if vc > 1e-9:
            h, mc = propeller.cross_loads(tab, j, n, vc, rho, d)
            ex, ey, ez = cx / vc, cy / vc, cz / vc
            fx, fy, fz = h * ex, h * ey, h * ez
            f[0] += fx
            f[1] += fy
            f[2] += fz
            # at the hub, and the thrust's offset (a left-hand prop's the other way)
            m[0] += y * fz - z * fy + hand * mc * ex
            m[1] += z * fx - x * fz + hand * mc * ey
            m[2] += x * fy - y * fx + hand * mc * ez
        spin = am.prop_inertia * 2.0 * math.pi * n * hand
        bx, by, bz = spin * tx, spin * ty, spin * tz
        m[0] -= q * bz - r * by
        m[1] -= r * bx - p * bz
        m[2] -= p * by - q * bx
    return f, m


def power_terms(
    am: AeroModel, vb: tuple[float, float, float], surf: dict[str, float], throttle: float, thrust: float
) -> tuple[list[float], list[float], float, float]:
    """Force and moment (body axes, N and N m) of the props beyond pure thrust at the CG along x:
    the thrust line, the torque reaction and the slipstream; with the jet's far-wake speed
    increase and its swirl speed at the disc edge (m/s)."""
    f = [thrust * am.thrust_dir[0], thrust * am.thrust_dir[1], thrust * am.thrust_dir[2]]
    m = [0.0, 0.0, 0.0]
    n = len(am.discs)
    if not n:
        return f, m, 0.0, 0.0
    u, v, w = vb
    tk = thrust / n
    q_each = (
        max(0.0, min(1.0, throttle)) * am.shaft_power_w / (n * am.prop_omega) if am.prop_omega > 0 else 0.0
    )
    tx, ty, tz = am.thrust_dir
    for x, y, z, hand in am.discs:
        fx, fy, fz = tk * tx, tk * ty, tk * tz
        m[0] += y * fz - z * fy - hand * q_each * tx  # the airframe turns against the prop
        m[1] += z * fx - x * fz - hand * q_each * ty
        m[2] += x * fy - y * fx - hand * q_each * tz
    tab = am.slip
    if tab is None:
        return f, m, 0.0, 0.0
    rho = am.rho
    dv = slipstream.far_wake_increase(u, tk, rho, am.disc_area)
    radius = math.sqrt(am.disc_area / math.pi)
    ws = slipstream.swirl_speed(q_each, max(0.0, u) + 0.5 * dv, rho, radius)
    if dv == 0.0 and ws == 0.0:
        return f, m, 0.0, 0.0
    vt = math.sqrt(u * u + v * v + w * w)
    out = [0.0] * 6
    for k in range(6):
        c = dv * (u * tab.fu[k] + v * tab.fv[k] + w * tab.fw[k]) + dv * dv * tab.fjj[k]
        c += (
            ws * (u * tab.su[k] + v * tab.sv[k] + w * tab.sw[k]) + ws * ws * tab.sss[k] + dv * ws * tab.sjs[k]
        )
        for ch, d in surf.items():
            if d and ch in tab.fc:
                c += d * (dv * vt * tab.fc[ch][k] + dv * dv * tab.fcj[ch][k])
        out[k] = rho * c
    # profile drag of what the jet washes: q rises by (u + dv a)^2 - u^2 over its share a
    out[0] -= 0.5 * rho * (2.0 * max(0.0, u) * dv * tab.drag1 + dv * dv * tab.drag2)
    return (
        [f[0] + out[0], f[1] + out[1], f[2] + out[2]],
        [m[0] + out[3], m[1] + out[4], m[2] + out[5]],
        dv,
        ws,
    )


def _stall_strips(
    model: Model, lat: vlm.Lattice, rho: float, v_stall: float, cg_z: float, alpha_t: float = 0.0
) -> tuple:
    """Every lifting strip, each with its lattice lift line (downwash and sidewash included) and
    its section CLmax at the stall Reynolds number (the numbers the analysis uses to find where
    the wing stalls first): horizontal ones (wing, tailplane, canard) on the angle of attack,
    fins on the sideslip, both at the trim angle ``alpha_t`` (degrees) for a fin's own loading."""
    gx, gy, gz = lat.unit_solutions["x"], lat.unit_solutions["y"], lat.unit_solutions["z"]
    a1 = math.radians(4.0)
    cl_a = vlm.strip_cl(lat, gx)
    cl_b = vlm.strip_cl(lat, [math.cos(a1) * gx[i] + math.sin(a1) * gz[i] for i in range(len(gx))])
    at = math.radians(alpha_t)
    g_t = [math.cos(at) * gx[i] + math.sin(at) * gz[i] for i in range(len(gx))]
    cl_t = vlm.strip_cl(lat, g_t)
    # lattice +y onset is body -v; a fin's angle grows with -v ny (see aero_forces)
    cl_s = vlm.strip_cl(lat, [math.cos(a1) * g_t[i] + math.sin(a1) * gy[i] for i in range(len(gx))])
    v = v_stall if math.isfinite(v_stall) and v_stall > 0 else 12.0
    cd_max = 1.11 + 0.018 * min(50.0, lat.b_ref**2 / lat.s_ref)
    tilt = {ch: controls.deflection_angles(model, lat, ch) for ch in STRIP_CHANNELS}
    out, fins = [], []
    for i, st in enumerate(lat.strips):
        pan = lat.panels[st.panels[0]]
        sx, sy, sz = (pan.b[k] - pan.a[k] for k in range(3))
        ns = math.sqrt(sy * sy + sz * sz) or 1.0
        ny, nz = -sz / ns, -sy / ns
        cl_max = st.airfoil.cl_max_at(airfoils.reynolds(v, st.chord, rho))
        if st.vertical:
            if abs(ny) < 0.5:
                continue
            slope = (cl_s[i] - cl_t[i]) / (a1 * ny)
            if slope <= 0.1:
                continue
            fins.append(
                StallStrip(
                    span=st.width,
                    shade=_tail_beside(model, lat, st, cg_z),
                    area=st.chord * st.width / lat.s_ref,
                    x=model.cg_x - st.mid[0],
                    y=st.mid[1],
                    z=-(st.mid[2] - cg_z),
                    ny=ny,
                    nz=nz,
                    slope=slope,
                    offset=cl_t[i] / slope,
                    stall=cl_max / slope,
                    cd_max=cd_max,
                    chord=st.chord,
                    dzl=tuple(tilt[ch][st.panels[0]] for ch in STRIP_CHANNELS),  # type: ignore[arg-type]
                    vertical=True,
                )
            )
            continue
        slope = (cl_b[i] - cl_a[i]) / a1
        if slope <= 0.1:
            continue
        out.append(
            StallStrip(
                area=st.chord * st.width / lat.s_ref,
                x=model.cg_x - st.mid[0],
                y=st.mid[1],
                z=-(st.mid[2] - cg_z),
                ny=ny,
                nz=nz,
                slope=slope,
                offset=cl_a[i] / slope,
                stall=cl_max / slope,
                cd_max=cd_max,
                chord=st.chord,
                dzl=tuple(tilt[ch][st.panels[0]] for ch in STRIP_CHANNELS),  # type: ignore[arg-type]
            )
        )
    return _merge_strips(out, STRIPS_PER_SIDE) + _merge_fins(fins, STRIPS_PER_FIN)


STRIPS_PER_FIN = 3  # post-stall strips per fin: root, middle, tip

STRIPS_PER_SIDE = 6  # post-stall strips per wing half: enough to tell root from tip


def _merge_strips(strips: list, per_side: int) -> tuple:
    """Merge neighbouring lattice strips (they come root to tip, one wing half after the other)
    into ``per_side`` per half, area weighted; the stall angle is the earliest of the group,
    so the wing still stalls where the lattice says it does first."""
    halves: list[list] = []
    for st in strips:
        if halves and (halves[-1][-1].y > 0) == (st.y > 0) and abs(st.y) > abs(halves[-1][-1].y):
            halves[-1].append(st)
        else:
            halves.append([st])
    out = []
    for half in halves:
        n = max(1, math.ceil(len(half) / per_side))
        for k in range(0, len(half), n):
            g = half[k : k + n]
            a = sum(x.area for x in g)

            def avg(attr: str, g=g, a=a) -> float:
                return sum(getattr(x, attr) * x.area for x in g) / a

            out.append(
                StallStrip(
                    area=a,
                    x=avg("x"),
                    y=avg("y"),
                    z=avg("z"),
                    ny=avg("ny"),
                    nz=avg("nz"),
                    slope=avg("slope"),
                    offset=avg("offset"),
                    stall=min(x.stall for x in g),
                    cd_max=g[0].cd_max,
                    chord=avg("chord"),
                    dzl=tuple(sum(x.dzl[c] * x.area for x in g) / a for c in range(4)),  # type: ignore[arg-type]
                )
            )
    return tuple(out)


def _merge_fins(strips: list, per_fin: int) -> tuple:
    """Merge each fin's strips (root to tip, one fin after another) into ``per_fin``."""
    fins: list[list] = []
    for st in strips:
        if fins and abs(fins[-1][-1].y - st.y) < 0.02 and st.z < fins[-1][-1].z:
            fins[-1].append(st)
        else:
            fins.append([st])
    out = []
    for fin in fins:
        n = max(1, math.ceil(len(fin) / per_fin))
        for k in range(0, len(fin), n):
            g = fin[k : k + n]
            a = sum(x.area for x in g)
            out.append(
                dataclasses.replace(
                    g[0],
                    area=a,
                    **{
                        f: sum(getattr(x, f) * x.area for x in g) / a
                        for f in ("x", "y", "z", "ny", "nz", "slope", "offset", "chord")
                    },
                    stall=min(x.stall for x in g),
                    dzl=tuple(sum(x.dzl[c] * x.area for x in g) / a for c in range(4)),
                    span=sum(x.span for x in g),
                )
            )
    return tuple(out)


def _tail_beside(model: Model, lat: vlm.Lattice, fin: vlm.Strip, cg_z: float) -> tuple[float, ...]:
    """The tailplane section at a fin strip's spanwise station, as (leading edge, trailing
    edge, z, y) in body axes from the CG; empty when no tailplane reaches it."""
    best, gap = None, math.inf
    for st in lat.strips:
        if st.vertical or st.role != "htail":
            continue
        d = abs(st.mid[1] - fin.mid[1])
        if d <= 0.5 * st.width + 0.01 and d < gap:
            best, gap = st, d
    if best is None:
        return ()
    le = model.cg_x - (best.mid[0] - 0.25 * best.chord)
    te = model.cg_x - (best.mid[0] + 0.75 * best.chord)
    return (le, te, -(best.mid[2] - cg_z), best.mid[1])


# the fin in a stalled tailplane's wake: the dynamic pressure left there (NASA's spin-tunnel
# criterion counts the shielded fin and rudder as lost; a wake keeps a little), and the tail's
# angle of attack over which its wake grows from a thin attached one to a stalled plate's
FIN_WAKE_Q = 0.2
TAIL_WAKE_ALPHA = (math.radians(15.0), math.radians(25.0))
SHADE_SAMPLES = 4  # heights across a fin strip


def tail_shade(st: StallStrip, du: float, dw: float) -> float:
    """Share (0..1) of a fin strip in the wake of the tailplane beside it, with the air passing
    the tailplane at (-du, -dw) in body x and z: the wake is the tailplane's chord swept
    downstream along that line (the geometric form of NASA's tail-damping criterion, whose 30
    and 60 degree lines bound it at those angles of attack), weighted by how stalled the
    tailplane is. Sampled at ``SHADE_SAMPLES`` heights across the strip's span."""
    if not st.shade:
        return 0.0
    le, te, z_t = st.shade[0], st.shade[1], st.shade[2]
    a_t = math.atan2(abs(dw), max(1e-9, abs(du))) if du > 0 else math.pi / 2
    lo_a, hi_a = TAIL_WAKE_ALPHA
    grow = max(0.0, min(1.0, (a_t - lo_a) / (hi_a - lo_a)))
    dx, dz = -du, -dw
    if grow == 0.0 or abs(dz) < 1e-9:
        return 0.0
    fin_le, fin_te = st.x + 0.25 * st.chord, st.x - 0.75 * st.chord
    # the fin strip's span runs along (ny, nz) turned a quarter: (nz, -ny) in y, z
    total = 0.0
    for k in range(SHADE_SAMPLES):
        zp = st.z + (2.0 * (k + 0.5) / SHADE_SAMPLES - 1.0) * 0.5 * st.span * abs(st.ny)
        t = (zp - z_t) / dz
        if t <= 0.0:
            continue
        lo, hi = max(fin_te - t * dx, te), min(fin_le - t * dx, le)
        if hi > lo:
            total += (hi - lo) / (fin_le - fin_te)
    return grow * total / SHADE_SAMPLES


# Allen and Perkins' cross-flow drag factor of a finite body against its fineness ratio, for a
# cylinder's subcritical cross-flow drag coefficient (Hoerner, Fluid-Dynamic Drag, 3-11)
CROSSFLOW_CD = 1.2
CROSSFLOW_ETA = ((1.0, 0.53), (2.0, 0.57), (5.0, 0.62), (10.0, 0.66), (20.0, 0.72), (40.0, 0.80))
BODY_STATIONS = 16


def crossflow_eta(fineness: float) -> float:
    """Allen and Perkins' eta for a body of length / width ``fineness`` (interpolated)."""
    t = CROSSFLOW_ETA
    if fineness <= t[0][0]:
        return t[0][1]
    for (x0, y0), (x1, y1) in zip(t, t[1:], strict=False):
        if fineness <= x1:
            return y0 + (y1 - y0) * (fineness - x0) / (x1 - x0)
    return t[-1][1]


def body_crossflow(model: Model, cg_z: float) -> tuple[tuple[float, float, float, float], ...]:
    """The fuselage as cross-flow stations: the shape the 3D model draws (geometry.body_profile,
    height 1.15 x width), each with its side and vertical drag area eta Cdc h dx, eta Cdc w dx.
    Its viscous cross-flow is quadratic in the cross velocity, so it is nothing in attached
    flight and the main damping of a spinning body. Empty without a ``[fuselage]``."""
    f = model.fuselage
    if f is None or f.length <= 0 or f.width <= 0:
        return ()
    k = crossflow_eta(f.length / f.width) * CROSSFLOW_CD
    dx = f.length / BODY_STATIONS
    out = []
    for i in range(BODY_STATIONS):
        sm = (i + 0.5) / BODY_STATIONS
        w = f.width * body_profile(sm)
        out.append((model.cg_x - (f.x + sm * f.length), cg_z, k * 1.15 * w * dx, k * w * dx))
    return tuple(out)


def body_forces(
    am: AeroModel, u: float, v: float, w: float, p: float, q: float, r: float
) -> tuple[list[float], list[float]]:
    """Fuselage cross-flow force and moment (N, N m, body axes) at each station's own cross
    velocity, rotation included: 1/2 rho Vn^2 per drag area, against the cross flow."""
    f = [0.0, 0.0, 0.0]
    m = [0.0, 0.0, 0.0]
    if not am.body:
        return f, m
    h = 0.5 * am.rho
    for x, z, ky, kz in am.body:
        vy = v + r * x - p * z
        vz = w - q * x
        vn = math.sqrt(vy * vy + vz * vz)
        if vn == 0.0:
            continue
        fy, fz = -h * ky * vn * vy, -h * kz * vn * vz
        f[1] += fy
        f[2] += fz
        m[0] -= z * fy
        m[1] -= x * fz
        m[2] += x * fy
    return f, m


def viterna(a: float, a_s: float, cl_s: float, cd_max: float) -> tuple[float, float]:
    """Post-stall lift and the drag above the stall point (Viterna and Corrigan, 1982): a flat
    plate of drag ``cd_max`` at 90 degrees, joined to the attached curve at the stall point
    (``a_s``, ``cl_s``). Below the stall it holds the stall values; it is odd in ``a``."""
    sgn = 1.0 if a >= 0 else -1.0
    x = min(max(abs(a), a_s), math.pi / 2)
    ss, cs = math.sin(a_s), math.cos(a_s)
    a2 = (cl_s - cd_max * ss * cs) * ss / (cs * cs)
    sx, cx = math.sin(x), math.cos(x)
    cl = 0.5 * cd_max * math.sin(2 * x) + a2 * cx * cx / sx
    return sgn * cl, cd_max * (sx * sx - ss * ss)


STRIP_BLEND = math.radians(1.5)  # a strip's flow separates over +-1.5 degrees about its stall


def _strip_blend(a: float, a0: float) -> float:
    """0 (attached) .. 1 (separated): a smoothstep from a0 - STRIP_BLEND to a0 + STRIP_BLEND in
    |a|. Exactly zero below, so attached flight is the lattice's straight line untouched."""
    t = (abs(a) - a0 + STRIP_BLEND) / (2 * STRIP_BLEND)
    if t <= 0.0:
        return 0.0
    if t >= 1.0:
        return 1.0
    return t * t * (3 - 2 * t)


def _strips_attached(
    am: AeroModel, u: float, v: float, w: float, p: float, q: float, r: float, dz: float = 0.0
) -> bool:
    """True when no strip can be near its stall: a bound on every strip's angle, from the
    largest normal and smallest axial velocity any point within ``strip_reach`` can see, less
    ``dz``, the most any deflected control moves a strip toward its stall. Lets attached flight
    skip the strip loop; the loop then adds exactly nothing anyway."""
    rr = am.strip_reach * (abs(p) + abs(q) + abs(r))
    ax = u - rr
    if ax <= 0.0:
        return False
    return math.atan((abs(v) + abs(w) + rr) / ax) < am.strip_margin - dz


def _strip_lift_loss(st: StallStrip, a_zl: float, shift: float) -> float:
    """The section lift a strip loses, in steady straight flight at ``a_zl`` above its zero-lift
    line, as its Viterna post-stall curve takes over from the lattice's straight line."""
    a0 = st.stall + shift
    sig = _strip_blend(a_zl, a0)
    if sig == 0.0:
        return 0.0
    return sig * (viterna(a_zl, a0, st.slope * a0, st.cd_max)[0] - st.slope * a_zl)


def _strip_lift_peak(cl0: float, cla: float, strips: tuple, shift: float) -> float:
    best = -1e9
    for i in range(241):
        a = math.radians(i * 0.125)
        loss = sum(st.area * _strip_lift_loss(st, a + st.offset, shift) for st in strips)
        best = max(best, cl0 + cla * a + loss)
    return best


def _strip_shift(cl0: float, cla: float, cl_max: float, strips: tuple) -> float:
    """The common shift of every strip's stall angle that puts the aircraft's lift peak at the
    analysis's CLmax (bisection; the peak rises as the stall moves out). The order and spacing
    in which the strips stall stay the lattice's."""
    lo, hi = math.radians(-4.0), math.radians(8.0)
    if _strip_lift_peak(cl0, cla, strips, hi) <= cl_max:
        return hi
    if _strip_lift_peak(cl0, cla, strips, lo) >= cl_max:
        return lo
    for _ in range(30):
        mid = 0.5 * (lo + hi)
        if _strip_lift_peak(cl0, cla, strips, mid) < cl_max:
            lo = mid
        else:
            hi = mid
    return 0.5 * (lo + hi)


# ---------------------------------------------------------------------------- state and forces
# state: [n, e, d, u, v, w, q0, q1, q2, q3, p, q, r, de, da, dr, df]  (NED position, body
# velocity, attitude quaternion body->NED, body rates, actual surface deflections)
N_STATE = 17
CHANNEL_INDEX = {"elevator": 13, "aileron": 14, "rudder": 15, "flap": 16}


def euler_to_quat(phi: float, theta: float, psi: float) -> tuple[float, float, float, float]:
    cr, sr = math.cos(phi / 2), math.sin(phi / 2)
    cp, sp = math.cos(theta / 2), math.sin(theta / 2)
    cy, sy = math.cos(psi / 2), math.sin(psi / 2)
    return (
        cr * cp * cy + sr * sp * sy,
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
    )


def quat_to_euler(q0: float, q1: float, q2: float, q3: float) -> tuple[float, float, float]:
    phi = math.atan2(2 * (q0 * q1 + q2 * q3), 1 - 2 * (q1 * q1 + q2 * q2))
    theta = math.asin(max(-1.0, min(1.0, 2 * (q0 * q2 - q3 * q1))))
    psi = math.atan2(2 * (q0 * q3 + q1 * q2), 1 - 2 * (q2 * q2 + q3 * q3))
    return phi, theta, psi


def _rot(q0: float, q1: float, q2: float, q3: float) -> list[list[float]]:
    """Body -> NED rotation matrix."""
    return [
        [1 - 2 * (q2 * q2 + q3 * q3), 2 * (q1 * q2 - q0 * q3), 2 * (q1 * q3 + q0 * q2)],
        [2 * (q1 * q2 + q0 * q3), 1 - 2 * (q1 * q1 + q3 * q3), 2 * (q2 * q3 - q0 * q1)],
        [2 * (q1 * q3 - q0 * q2), 2 * (q2 * q3 + q0 * q1), 1 - 2 * (q1 * q1 + q2 * q2)],
    ]


def _lift_peak(cl0: float, cla: float, a0: float) -> float:
    best = -1e9
    for i in range(241):
        a = math.radians(i * 0.125)
        sig = _stall_blend(a, a0)
        flat = 2.0 * math.sin(a) ** 2 * math.cos(a)
        best = max(best, (1 - sig) * (cl0 + cla * a) + sig * flat)
    return best


def drag_coefficient(am: AeroModel, cl: float) -> float:
    """Attached-flow drag at lift coefficient ``cl``: the analysis's own level-flight polar
    (profile drag strip by strip at its Reynolds number, induced, parasite) where it has
    points, the fitted parabola beyond them, shifted to meet the table's ends."""
    pts = am.polar
    if len(pts) < 2:
        return am.cd0 + am.k * (cl - am.cl_md) ** 2
    if cl <= pts[0][0] or cl >= pts[-1][0]:
        end = pts[0] if cl <= pts[0][0] else pts[-1]
        return end[1] + am.k * ((cl - am.cl_md) ** 2 - (end[0] - am.cl_md) ** 2)
    lo, hi = 0, len(pts) - 1
    while hi - lo > 1:
        mid = (lo + hi) // 2
        if pts[mid][0] <= cl:
            lo = mid
        else:
            hi = mid
    (c0, d0), (c1, d1) = pts[lo], pts[hi]
    return d0 + (d1 - d0) * (cl - c0) / (c1 - c0) if c1 > c0 else d0


def _blend_centre(cl0: float, cla: float, cl_max: float, alpha_stall: float) -> float:
    """The blend centre whose lift curve peaks at the analysis's CLmax (bisection; the peak
    rises monotonically as the centre moves out)."""
    lo, hi = alpha_stall - math.radians(4.0), alpha_stall + math.radians(8.0)
    if _lift_peak(cl0, cla, hi) <= cl_max:
        return hi
    if _lift_peak(cl0, cla, lo) >= cl_max:
        return lo
    for _ in range(40):
        mid = 0.5 * (lo + hi)
        if _lift_peak(cl0, cla, mid) < cl_max:
            lo = mid
        else:
            hi = mid
    return 0.5 * (lo + hi)


def _stall_blend(alpha: float, a0: float) -> float:
    """Sigmoid 0 (attached) .. 1 (separated) around +-a0."""
    m = STALL_SHARPNESS
    e1 = math.exp(min(60.0, -m * (alpha - a0)))
    e2 = math.exp(min(60.0, m * (alpha + a0)))
    return (1 + e1 + e2) / ((1 + e1) * (1 + e2))


@dataclass
class Aero:
    """Everything one evaluation of the aerodynamics produced (for logging)."""

    v: float
    alpha: float
    beta: float
    cl: float
    cd: float
    cm: float
    thrust: float
    force: tuple[float, float, float]
    moment: tuple[float, float, float]
    stalled: float


GROUND_FADE = 2.0  # above the table's top row the effect fades to nothing by this many times it


def ground_factors(am: AeroModel, h_agl: float) -> tuple[float, float, float, float, float] | None:
    """(d_cl0, cl_alpha ratio, phi, d_cm0, d_cm_alpha) at CG height ``h_agl`` (m) above the
    ground, interpolated in the design's ground-effect table; held at the lowest row below it,
    faded linearly to free air above the top row; None in free air."""
    rows = am.ground
    if not rows:
        return None
    hb = max(0.0, h_agl) / am.b
    top = rows[-1]
    if hb >= top[0] * GROUND_FADE:
        return None
    if hb >= top[0]:
        f = 1.0 - (hb - top[0]) / (top[0] * (GROUND_FADE - 1.0))
        return (f * top[1], 1.0 + f * (top[2] - 1.0), 1.0 + f * (top[3] - 1.0), f * top[4], f * top[5])
    if hb <= rows[0][0]:
        return rows[0][1:]
    for lo, hi in zip(rows, rows[1:], strict=False):
        if lo[0] <= hb <= hi[0]:
            t = (hb - lo[0]) / (hi[0] - lo[0])
            return tuple(a + t * (b - a) for a, b in zip(lo[1:], hi[1:], strict=True))
    return None


def aero_forces(
    am: AeroModel,
    vb: tuple[float, float, float],
    rates: tuple[float, float, float],
    surf: dict[str, float],
    throttle: float,
    alpha_dot: float = 0.0,
    h_agl: float | None = None,
) -> Aero:
    """Body-axis force and moment from the relative wind ``vb`` (body axes), body rates and
    surface deflections (radians); ``h_agl``, the CG's height above the ground (m), adds ground
    effect (None: free air)."""
    u, v, w = vb
    p, q, r = rates
    vt = math.sqrt(u * u + v * v + w * w)
    vt = max(vt, 0.1)
    alpha = math.atan2(w, u)
    beta = math.asin(max(-1.0, min(1.0, v / vt)))
    ge = ground_factors(am, h_agl) if h_agl is not None else None
    # near the ground: more lift at the same alpha (the images cut the downwash)
    ge_cl = ge[0] + (ge[1] - 1.0) * am.cl_alpha * alpha if ge else 0.0
    ph, qh, rh = p * am.b / (2 * vt), q * am.c / (2 * vt), r * am.b / (2 * vt)
    adh = alpha_dot * am.c / (2 * vt)
    ctl = am.control

    def dc(key: str) -> float:
        return sum(ctl[ch][key] * surf.get(ch, 0.0) for ch in ctl)

    extra_f = [0.0, 0.0, 0.0]  # stalled strips, per unit qbar S: force (body axes) ...
    extra_m = [0.0, 0.0, 0.0]  # ... and its moment about the CG, m
    if am.strips:
        # Each strip at its own angle: the relative wind plus rotation (omega x r), taken along
        # its own normal, so a rolling or sideslipping wing stalls one side first. A stalled
        # strip's Viterna force (drag along its own flow, lift across it, at its own dynamic
        # pressure) replaces the straight-line lift the lumped derivatives gave it, as a force
        # vector with its moment arm: it opposes the strip's motion through the air, so
        # rotation can only be damped or driven by lift, never fed by drag.
        lx0, lz0 = math.sin(alpha), -math.cos(alpha)
        d_lift = sig = area = 0.0
        defl = [surf.get(ch, 0.0) for ch in STRIP_CHANNELS]
        dz_bound = (1.0 - FLAP_CLMAX_GAIN) * sum(
            m * abs(d) for m, d in zip(am.strip_dz_max, defl, strict=True)
        )
        for st in () if _strips_attached(am, u, v, w, p, q, r, dz_bound) else am.strips:
            area += st.area
            su = u + q * st.z - r * st.y
            sv = v + r * st.x - p * st.z
            sw = w + p * st.y - q * st.x
            shift = sum(k * d for k, d in zip(st.dzl, defl, strict=True))
            a_zl = math.atan2(-(sv * st.ny + sw * st.nz), su) + st.offset + shift
            # the deflection raises (or lowers) the section's maximum lift by a share of its own
            # lift: the stall moves by the rest, and Viterna joins on at the moved stall point
            ctr = FLAP_CLMAX_GAIN * shift
            a0 = st.stall + (0.0 if st.vertical else am.strip_shift)
            s_i = _strip_blend(a_zl - ctr, a0)
            keep = 1.0
            if st.shade:  # a fin strip in the stalled tailplane's wake keeps a little of its q
                x_t, y_t, z_t = 0.5 * (st.shade[0] + st.shade[1]), st.shade[3], st.shade[2]
                keep -= (1.0 - FIN_WAKE_Q) * tail_shade(st, u + q * z_t - r * y_t, w + p * y_t - q * x_t)
            if s_i == 0.0 and keep == 1.0:
                continue
            sig += st.area * s_i
            a_s = max(math.radians(2.0), a0 + ctr if a_zl >= ctr else a0 - ctr)
            cl_post, cd_post = viterna(a_zl, a_s, st.slope * a_s, st.cd_max)
            vi2 = su * su + sv * sv + sw * sw
            vi = math.sqrt(vi2) or 1e-9
            dx, dy, dz = su / vi, sv / vi, sw / vi  # strip's motion through the air
            # up normal (0, ny, nz) with its along-flow part removed: the lift direction
            nd = st.ny * dy + st.nz * dz
            ux, uy, uz = -nd * dx, st.ny - nd * dy, st.nz - nd * dz
            un = math.sqrt(ux * ux + uy * uy + uz * uz) or 1e-9
            ux, uy, uz = ux / un, uy / un, uz / un
            k = st.area * vi2 / (vt * vt)
            post = (
                k * (cl_post * ux - cd_post * dx),
                k * (cl_post * uy - cd_post * dy),
                k * (cl_post * uz - cd_post * dz),
            )
            fx, fy, fz = s_i * post[0], s_i * post[1], s_i * post[2]
            # the post-stall force acts aft of the quarter chord: a quarter to half a chord
            cp = 0.25 * max(0.0, min(1.0, (abs(a_zl - ctr) - a0) / (math.pi / 2 - a0))) * st.chord
            if st.vertical:
                # a fin's straight line, as the lumped side-force, roll and yaw derivatives
                # carry it: along its normal, at its sideslip and rate-induced angle. The strip
                # gives keep x (its stalled share's Viterna force + the rest's straight line):
                # take back what the lumped derivatives gave beyond that
                fx, fy, fz = keep * fx, keep * fy, keep * fz
                lin = (1.0 - keep * (1.0 - s_i)) * st.area * st.slope
                lin *= st.offset + shift - (sv * st.ny + sw * st.nz) / vt
                gy, gz = fy - lin * st.ny, fz - lin * st.nz
                extra_f[0] += fx
                extra_f[1] += gy
                extra_f[2] += gz
                extra_m[0] += st.y * gz - st.z * gy
                extra_m[1] += st.z * fx - (st.x - cp) * fz + st.x * lin * st.nz
                extra_m[2] += (st.x - cp) * fy - st.x * lin * st.ny - st.y * fx
                continue
            # the lumped straight line for this strip: angle linearised in rates and sideslip
            a_lin = alpha + st.offset + shift - ((sv - v) * st.ny + (sw - w) * st.nz + v * st.ny) / vt
            lin = st.area * st.slope * a_lin
            d_lift += s_i * (cl_post * k - lin)
            extra_f[0] += fx - s_i * lin * lx0
            extra_f[1] += fy
            extra_f[2] += fz - s_i * lin * lz0
            # its moment, less the straight-line lift's as the lumped derivatives apply it
            # (cl_alpha with cm_alpha, croll_p: roll and pitch about body axes, at any alpha)
            extra_m[0] += st.y * fz - st.z * fy + s_i * lin * st.y
            extra_m[1] += st.z * fx - (st.x - cp) * fz - s_i * lin * st.x
            extra_m[2] += (st.x - cp) * fy - st.y * fx
        sig /= area or 1.0
        cl = am.cl0 + am.cl_alpha * alpha + ge_cl + am.cl_q * qh + am.cl_alpha_dot * adh + dc("cl")
        cd = drag_coefficient(am, cl + d_lift)  # attached-flow drag of what still lifts
        cl_log = cl + d_lift
        cm_stall = am.cm_alpha * alpha
        d_roll = d_yaw = 0.0
    else:
        sig = _stall_blend(alpha, am.alpha_blend)
        cl_lin = am.cl0 + am.cl_alpha * alpha + ge_cl
        cl_flat = 2.0 * math.copysign(1.0, alpha) * math.sin(alpha) ** 2 * math.cos(alpha)
        cl = (1 - sig) * cl_lin + sig * cl_flat + am.cl_q * qh + am.cl_alpha_dot * adh + dc("cl")
        cd_att = drag_coefficient(am, cl)
        cd_flat = am.cd0 + 2.0 * math.sin(alpha) ** 2
        cd = (1 - sig) * cd_att + sig * max(cd_att, cd_flat)
        d_roll = d_yaw = 0.0
        # past the stall the restoring moment stops growing with alpha: it follows the bounded
        # flat-plate normal force (sin alpha), not the attached-flow straight line
        cm_stall = am.cm_alpha * ((1 - sig) * alpha + sig * math.sin(alpha))
        cl_log = cl
    cm = am.cm0 + cm_stall + am.cm_q * qh + am.cm_alpha_dot * adh + dc("cm")
    if ge:
        # less induced drag for the lift (Wieselsberger's phi), and less downwash at the tail
        cd = max(am.cd0 * 0.5, cd - (1.0 - ge[2]) * am.k_induced * cl_log * cl_log)
        cm += ge[3] + ge[4] * alpha
    cy = am.cy_beta * beta + am.cy_p * ph + am.cy_r * rh + dc("cy")
    croll = am.croll_beta * beta + am.croll_p * ph + am.croll_r * rh + dc("croll") + d_roll
    cn = am.cn_beta * beta + am.cn_p * ph + am.cn_r * rh + dc("cn") + d_yaw

    qbar_s = 0.5 * am.rho * vt * vt * am.s
    # drag along -V, lift perpendicular to V in the body x-z plane, side force along y
    vx, vy, vz = u / vt, v / vt, w / vt
    lx, lz = math.sin(alpha), -math.cos(alpha)
    thrust = max(0.0, min(1.0, throttle)) * min(am.static_thrust_n, am.thrust_power_w / vt)
    pf, pm, _, _ = power_terms(am, (u, v, w), surf, throttle, thrust)
    if am.prop_table is not None:
        xf, xm = prop_cross(am, (u, v, w), rates, thrust)
        pf = [pf[0] + xf[0], pf[1] + xf[1], pf[2] + xf[2]]
        pm = [pm[0] + xm[0], pm[1] + xm[1], pm[2] + xm[2]]
    bf, bm = body_forces(am, u, v, w, p, q, r)
    fx = qbar_s * (-cd * vx + cl * lx + extra_f[0]) + pf[0] + bf[0]
    fy = qbar_s * (-cd * vy + cy + extra_f[1]) + pf[1] + bf[1]
    fz = qbar_s * (-cd * vz + cl * lz + extra_f[2]) + pf[2] + bf[2]
    mom = (
        qbar_s * (am.b * croll + extra_m[0]) + pm[0] + bm[0],
        qbar_s * (am.c * cm + extra_m[1]) + pm[1] + bm[1],
        qbar_s * (am.b * cn + extra_m[2]) + pm[2] + bm[2],
    )
    if am.slip is not None:  # the wash's lift and pitch, in the logged coefficients
        dfx, dfz = pf[0] - thrust * am.thrust_dir[0], pf[2] - thrust * am.thrust_dir[2]
        cl_log += (dfx * lx + dfz * lz) / qbar_s
    cm_log = cm + extra_m[1] / am.c + (pm[1] / (qbar_s * am.c) if am.discs else 0.0)
    return Aero(vt, alpha, beta, cl_log, cd, cm_log, thrust, (fx, fy, fz), mom, sig)


ALPHA_DOT_ITERATIONS = 3


def _derivative(
    am: AeroModel,
    x: list[float],
    cmd: dict[str, float],
    throttle: float,
    wind_ned: tuple,
    ground: bool = False,
    contact: bool = False,
) -> list[float]:
    """State derivative. The alpha-dot terms make the vertical force depend on its own result
    (w-dot), so it is solved by fixed-point iteration: the loop gain is
    C_L_alpha_dot q S c / (2 m V^2), well under one for any aeroplane."""
    _, _, _, u, v, w, q0, q1, q2, q3, p, q, r = x[:13]
    rm = _rot(q0, q1, q2, q3)
    # wind into body axes (R^T w)
    wb = tuple(rm[0][i] * wind_ned[0] + rm[1][i] * wind_ned[1] + rm[2][i] * wind_ned[2] for i in range(3))
    surf = {ch: x[i] for ch, i in CHANNEL_INDEX.items()}
    ur, vr, wr = u - wb[0], v - wb[1], w - wb[2]
    m = am.mass
    gb = (rm[2][0] * G, rm[2][1] * G, rm[2][2] * G)  # gravity (0, 0, g) NED, in body axes
    cf, cm = (
        (contact_forces(am, x, cmd.get("brake", 0.0))[:2]) if contact else ((0.0, 0.0, 0.0), (0.0, 0.0, 0.0))
    )
    alpha_dot = 0.0
    for _ in range(ALPHA_DOT_ITERATIONS):
        a = aero_forces(am, (ur, vr, wr), (p, q, r), surf, throttle, alpha_dot, -x[2] if ground else None)
        du = r * v - q * w + gb[0] + (a.force[0] + cf[0]) / m
        dw = q * u - p * v + gb[2] + (a.force[2] + cf[2]) / m
        alpha_dot = (ur * dw - wr * du) / max(1e-6, ur * ur + wr * wr)
    dv = p * w - r * u + gb[1] + (a.force[1] + cf[1]) / m
    ixx, iyy, izz, ixz = am.ixx, am.iyy, am.izz, am.ixz
    lm, mm, nm = a.moment[0] + cm[0], a.moment[1] + cm[1], a.moment[2] + cm[2]
    # I w_dot = M - w x (I w), with the xz product of inertia
    h1 = lm - (q * r * (izz - iyy) - ixz * p * q)
    h2 = mm - (p * r * (ixx - izz) + ixz * (p * p - r * r))
    h3 = nm - (p * q * (iyy - ixx) + ixz * q * r)
    det = ixx * izz - ixz * ixz
    dp = (izz * h1 + ixz * h3) / det
    dq = h2 / iyy
    dr = (ixz * h1 + ixx * h3) / det
    dq0 = 0.5 * (-p * q1 - q * q2 - r * q3)
    dq1 = 0.5 * (p * q0 + r * q2 - q * q3)
    dq2 = 0.5 * (q * q0 - r * q1 + p * q3)
    dq3 = 0.5 * (r * q0 + q * q1 - p * q2)
    vn = [rm[i][0] * u + rm[i][1] * v + rm[i][2] * w for i in range(3)]
    out = [vn[0], vn[1], vn[2], du, dv, dw, dq0, dq1, dq2, dq3, dp, dq, dr]
    for ch, i in CHANNEL_INDEX.items():
        target = max(-MAX_DEFLECTION, min(MAX_DEFLECTION, cmd.get(ch, 0.0)))
        out.append((target - x[i]) / SERVO_TAU)
    return out


# ---------------------------------------------------------------------------- ground contact
# The airframe meets the ground where the 3D model says it does: the outermost points of its
# skin (wing, tail, fin, fuselage, nacelles, motors), each a spring and damper with sliding
# friction. Without ``[[gear]]`` a design belly-lands on them; its wheels are ``gear_forces``.
# The rim of each prop disc only reports a prop strike: a stopped blade may lie level, a
# turning one breaks or folds; neither holds the aircraft up.
CONTACT_SINK_M = 0.015  # the weight on three points sinks them this far (grass, foam belly)
CONTACT_ZETA = 0.7  # damping of that spring, of critical
GROUND_FRICTION = 0.4  # sliding friction on grass: a belly landing
CONTACT_SLIP = 0.05  # m/s: friction fades in below this sliding speed (no stick-slip chatter)
CONTACT_DIRECTIONS = 160  # directions over the sphere whose extreme skin points can touch
CONTACT_SKIP = ("structure", "internal")  # inside the skin
PROP_RIM_POINTS = 12
CONTACT_MERGE_M = 0.03  # skin points closer than this are one contact (one spring per patch)
CONTACT_SUBSTEPS = 4  # integration steps per time step while a contact point is near the ground
REST_SPEED = 0.2  # m/s over the ground, and turning under 0.2 rad/s: at rest


@dataclass(frozen=True)
class Contact:
    x: float  # body axes from the CG (x forward, y right, z down), m
    y: float
    z: float
    part: str  # the part it belongs to: wing, tail, fin, fuselage, pod, nacelle, motor, prop...


def contact_points(
    model: Model, cg_z: float, discs: tuple = (), disc_radius: float = 0.0, thrust_dir=(1.0, 0.0, 0.0)
) -> tuple[Contact, ...]:
    """The points of the 3D model (``geometry.build``) that can touch a flat ground in any
    attitude: for each of CONTACT_DIRECTIONS directions spread over the sphere, the skin
    vertex farthest along it (the convex hull's corners, so the belly, nose, tail, wingtips,
    fin tip; those within CONTACT_MERGE_M of a lower one dropped, so a small part such as a
    spinner is one spring, not a dozen), and points round the rim of each prop disc."""
    pts: list[tuple[float, float, float, str]] = []
    for part in geometry.build(model):
        if part.group in CONTACT_SKIP or part.kind in ("prop", "rotor", "gear"):
            continue
        # a control surface touches as what it is (aileron, elevator, rudder, flap)
        label = part.name.split(" (")[0].split()[-1] if part.kind == "control" else part.kind
        for x, y, z in part.vertices:
            pts.append((model.cg_x - x, y, cg_z - z, label))
    if not pts:
        return ()
    chosen: dict[tuple[float, float, float], tuple[float, float, float, str]] = {}
    golden = math.pi * (3.0 - math.sqrt(5.0))
    n = CONTACT_DIRECTIONS
    dirs = [
        (1.0, 0.0, 0.0),
        (-1.0, 0.0, 0.0),
        (0.0, 1.0, 0.0),
        (0.0, -1.0, 0.0),
        (0.0, 0.0, 1.0),
        (0.0, 0.0, -1.0),
    ]
    for i in range(n):
        dz = 1.0 - 2.0 * (i + 0.5) / n
        rr = math.sqrt(max(0.0, 1.0 - dz * dz))
        dx, dy = rr * math.cos(i * golden), rr * math.sin(i * golden)
        dirs += [(dx, dy, dz), (dx, -dy, dz)]  # mirrored: a symmetric airframe gets symmetric contacts
    for dx, dy, dz in dirs:
        best = max(pts, key=lambda q: q[0] * dx + q[1] * dy + q[2] * dz)
        chosen[(round(best[0], 3), round(best[1], 3), round(best[2], 3))] = best
    out: list[Contact] = []
    for c in sorted(chosen.values(), key=lambda q: -q[2]):  # lowest first: it carries the patch
        if all((c[0] - o.x) ** 2 + (c[1] - o.y) ** 2 + (c[2] - o.z) ** 2 > CONTACT_MERGE_M**2 for o in out):
            out.append(Contact(*c))
    if discs and disc_radius > 0:
        ax = thrust_dir
        # two unit vectors in the disc plane
        e1 = (0.0, 1.0, 0.0) if abs(ax[1]) < 0.9 else (1.0, 0.0, 0.0)
        e1 = _unit3(_sub3(e1, tuple(_dot3(e1, ax) * a for a in ax)))
        e2 = _cross3(ax, e1)
        for d in discs:
            for k in range(PROP_RIM_POINTS):
                t = 2 * math.pi * k / PROP_RIM_POINTS
                c, sn = math.cos(t) * disc_radius, math.sin(t) * disc_radius
                out.append(
                    Contact(
                        d[0] + c * e1[0] + sn * e2[0],
                        d[1] + c * e1[1] + sn * e2[1],
                        d[2] + c * e1[2] + sn * e2[2],
                        "prop",
                    )
                )
    return tuple(out)


def _dot3(a, b) -> float:
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def _sub3(a, b) -> tuple[float, float, float]:
    return (a[0] - b[0], a[1] - b[1], a[2] - b[2])


def _cross3(a, b) -> tuple[float, float, float]:
    return (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])


def _unit3(a) -> tuple[float, float, float]:
    n = math.sqrt(_dot3(a, a)) or 1.0
    return (a[0] / n, a[1] / n, a[2] / n)


def _contacts(model: Model, cg_z: float, mass: float, power: dict) -> dict:
    """AeroModel's contact fields: the points and each one's spring and damper (the weight on
    three points sinks them CONTACT_SINK_M, damped CONTACT_ZETA of critical)."""
    area = power.get("disc_area", 0.0)
    pts = contact_points(
        model,
        cg_z,
        power.get("discs", ()),
        math.sqrt(area / math.pi) if area else 0.0,
        power.get("thrust_dir", (1.0, 0.0, 0.0)),
    )
    if not pts:
        return {}
    k = mass * G / (3 * CONTACT_SINK_M)
    gear = wheels(model, cg_z, mass)
    reach = [math.sqrt(c.x * c.x + c.y * c.y + c.z * c.z) for c in pts]
    reach += [math.sqrt(g.x * g.x + g.y * g.y + g.z * g.z) + g.radius for g in gear]
    return {
        "contacts": pts,
        "wheels": gear,
        "contact_reach": max(reach),
        "contact_k": k,
        "contact_c": 2 * CONTACT_ZETA * math.sqrt(k * mass / 3),
    }


def contact_forces(
    am: AeroModel, x: list[float], brake: float = 0.0
) -> tuple[list[float], list[float], float, set[str]]:
    """The ground's push on the airframe (force N and moment N m, body axes), the total normal
    load (N) and the parts touching: each contact point below the ground (NED z = 0) is a
    spring and damper along the vertical and slides with Coulomb friction (a prop rim point
    only reports that it touched); the wheels roll (``gear_forces``, ``brake`` 0..1)."""
    f = [0.0, 0.0, 0.0]
    m = [0.0, 0.0, 0.0]
    if not am.contacts or -x[2] > am.contact_reach:
        return f, m, 0.0, set()
    if am.wheels:
        f, m, load, parts = gear_forces(am, x, brake)
    else:
        load, parts = 0.0, set()
    u, v, w = x[3], x[4], x[5]
    p, q, r = x[10], x[11], x[12]
    rm = _rot(*x[6:10])
    for c in am.contacts:
        depth = x[2] + rm[2][0] * c.x + rm[2][1] * c.y + rm[2][2] * c.z
        if depth <= 0.0:
            continue
        parts.add(c.part)
        if c.part == "prop":
            continue
        bx, by, bz = u + q * c.z - r * c.y, v + r * c.x - p * c.z, w + p * c.y - q * c.x
        vn = [rm[i][0] * bx + rm[i][1] * by + rm[i][2] * bz for i in range(3)]
        n = am.contact_k * depth + am.contact_c * vn[2]
        if n <= 0.0:
            continue
        slide = max(math.hypot(vn[0], vn[1]), CONTACT_SLIP)
        fn = (-GROUND_FRICTION * n * vn[0] / slide, -GROUND_FRICTION * n * vn[1] / slide, -n)
        fb = [rm[0][i] * fn[0] + rm[1][i] * fn[1] + rm[2][i] * fn[2] for i in range(3)]
        for i in range(3):
            f[i] += fb[i]
        m[0] += c.y * fb[2] - c.z * fb[1]
        m[1] += c.z * fb[0] - c.x * fb[2]
        m[2] += c.x * fb[1] - c.y * fb[0]
        load += n
    return f, m, load, parts


# ---------------------------------------------------------------------------- landing gear
# Wheels on short, dry grass (Raymer, Aircraft Design, table 17.1: rolling 0.05 on hard turf,
# 0.04 on concrete; braked 0.3 to 0.5 on dry concrete, less on grass). Each wheel's spring
# carries its share of the weight standing (lever rule between the gear ahead of and behind
# the CG) at GEAR_SINK; the tyre's side force grows with its slip angle to GEAR_SIDE_MU of the
# load at GEAR_SLIP_SAT, and the rolling, braking and side forces share one friction circle.
GEAR_ROLL = 0.05
GEAR_BRAKE = 0.35
GEAR_SIDE_MU = 0.5
GEAR_SLIP_SAT = math.radians(8.0)
GEAR_SINK = 0.012  # m: tyre and leg give under the standing weight
GEAR_ZETA = 0.5
GEAR_CREEP = 0.5  # m/s: below this rolling speed the side force is a damper (no 1/0 slip angle)


@dataclass(frozen=True)
class Wheel:
    x: float  # axle, body axes from the CG (x forward, y right, z down), m
    y: float
    z: float
    radius: float
    k: float  # N/m
    c: float  # N s/m
    steer: float  # rad at full rudder, signed so the wheel yaws the nose as the rudder does
    brake: bool
    name: str


def _gear_loads(xs: list[float], weight: float) -> list[float]:
    """Each wheel's standing load: the weight split by the lever rule between the wheels ahead
    of the CG and those behind it (each group at its mean station), shared equally within a
    group; all on one side: shared equally."""
    fwd = [i for i, x in enumerate(xs) if x > 0]
    aft = [i for i, x in enumerate(xs) if x <= 0]
    if not fwd or not aft:
        return [weight / len(xs)] * len(xs)
    xf = sum(xs[i] for i in fwd) / len(fwd)
    xa = sum(xs[i] for i in aft) / len(aft)
    nf = weight * (-xa) / (xf - xa)
    loads = [0.0] * len(xs)
    for i in fwd:
        loads[i] = nf / len(fwd)
    for i in aft:
        loads[i] = (weight - nf) / len(aft)
    return loads


def wheels(model: Model, cg_z: float, mass: float) -> tuple[Wheel, ...]:
    """The model's ``[[gear]]`` as wheels in body axes, each with the spring that carries its
    standing load at GEAR_SINK and a damper GEAR_ZETA of critical for that load."""
    legs = []
    for g in model.gear:
        for side in (1, -1) if g.y > 0 else (1,):
            legs.append((g, side))
    if not legs:
        return ()
    xs = [model.cg_x - g.x for g, _ in legs]
    loads = _gear_loads(xs, mass * G)
    out = []
    for (g, side), xb, n in zip(legs, xs, loads, strict=True):
        k = max(n, 0.05 * mass * G) / GEAR_SINK
        m_share = max(n, 0.05 * mass * G) / G
        tag = "" if g.y == 0 else (" (right)" if side > 0 else " (left)")
        out.append(
            Wheel(
                x=xb,
                y=side * g.y,
                z=cg_z - g.z,
                radius=g.wheel_m / 2,
                k=k,
                c=2 * GEAR_ZETA * math.sqrt(k * m_share),
                # rudder + yaws the nose left: a nose wheel turns left, a tail wheel right
                steer=math.radians(g.steer_deg) * (-1.0 if xb > 0 else 1.0),
                brake=g.brake,
                name=(g.name or "wheel") + tag,
            )
        )
    return tuple(out)


def gear_forces(
    am: AeroModel, x: list[float], brake: float = 0.0
) -> tuple[list[float], list[float], float, set[str]]:
    """The wheels' push on the airframe (force and moment, body axes), their total load and
    the wheels touching. Each wheel touches at the lowest point of its rim (the axle plus its
    radius along the ground's down, in the wheel's plane); a spring and damper hold it up; it
    rolls along its heading (the body's x, turned by its steering with the rudder) against
    rolling friction and, if braked, ``brake`` x GEAR_BRAKE; across it the tyre's side force
    grows with the slip angle; together within the friction circle."""
    f = [0.0, 0.0, 0.0]
    m = [0.0, 0.0, 0.0]
    load, parts = 0.0, set()
    u, v, w = x[3], x[4], x[5]
    p, q, r = x[10], x[11], x[12]
    rm = _rot(*x[6:10])
    down = (rm[2][0], rm[2][1], rm[2][2])  # the ground's down, in body axes
    dxz = math.hypot(down[0], down[2]) or 1.0
    rudder = x[CHANNEL_INDEX["rudder"]] / MAX_DEFLECTION
    for wh in am.wheels:
        # the rim's lowest point: the wheel turns about body y, so its plane is body x-z
        cx, cy, cz = wh.x + wh.radius * down[0] / dxz, wh.y, wh.z + wh.radius * down[2] / dxz
        depth = x[2] + rm[2][0] * cx + rm[2][1] * cy + rm[2][2] * cz
        if depth <= 0.0:
            continue
        bx, by, bz = u + q * cz - r * cy, v + r * cx - p * cz, w + p * cy - q * cx
        vn = [rm[i][0] * bx + rm[i][1] * by + rm[i][2] * bz for i in range(3)]
        n = wh.k * depth + wh.c * vn[2]
        if n <= 0.0:
            continue
        parts.add(wh.name)
        # heading over the ground: body x turned by the steering, flattened
        d = wh.steer * rudder
        hb = (math.cos(d), math.sin(d), 0.0)
        hn = (rm[0][0] * hb[0] + rm[0][1] * hb[1], rm[1][0] * hb[0] + rm[1][1] * hb[1])
        hl = math.hypot(*hn) or 1.0
        er = (hn[0] / hl, hn[1] / hl)
        el = (-er[1], er[0])
        vr = vn[0] * er[0] + vn[1] * er[1]
        vl = vn[0] * el[0] + vn[1] * el[1]
        mu_r = GEAR_ROLL + (GEAR_BRAKE * max(0.0, min(1.0, brake)) if wh.brake else 0.0)
        fr = -mu_r * n * vr / max(abs(vr), CONTACT_SLIP)
        fl = -GEAR_SIDE_MU * n * max(-1.0, min(1.0, vl / (GEAR_SLIP_SAT * max(abs(vr), GEAR_CREEP))))
        cap = GEAR_SIDE_MU * n
        mag = math.hypot(fr, fl)
        if mag > cap:
            fr, fl = fr * cap / mag, fl * cap / mag
        fn = (fr * er[0] + fl * el[0], fr * er[1] + fl * el[1], -n)
        fb = [rm[0][i] * fn[0] + rm[1][i] * fn[1] + rm[2][i] * fn[2] for i in range(3)]
        for i in range(3):
            f[i] += fb[i]
        m[0] += cy * fb[2] - cz * fb[1]
        m[1] += cz * fb[0] - cx * fb[2]
        m[2] += cx * fb[1] - cy * fb[0]
        load += n
    return f, m, load, parts


# ---------------------------------------------------------------------------- trim
@dataclass(frozen=True)
class Trim:
    v: float
    gamma_deg: float
    alpha_deg: float
    elevator_deg: float
    throttle: float
    flap_deg: float
    cl: float
    cd: float
    ok: bool
    note: str = ""
    # straight flight against the props' torque and swirl (zero for a symmetric aircraft): the
    # bank that balances the side force, and the aileron and rudder (or, with no rudder, the
    # sideslip) that hold the heading
    bank_deg: float = 0.0
    aileron_deg: float = 0.0
    rudder_deg: float = 0.0
    beta_deg: float = 0.0

    def to_dict(self) -> dict:
        return asdict(self)

    def surfaces(self) -> dict[str, float]:
        """The trimmed control deflections, radians."""
        out = {"elevator": math.radians(self.elevator_deg), "flap": math.radians(self.flap_deg)}
        if self.aileron_deg or self.rudder_deg:
            out["aileron"] = math.radians(self.aileron_deg)
            out["rudder"] = math.radians(self.rudder_deg)
        return out


def _pitch_for_path(gamma: float, alpha: float, phi: float, beta: float) -> float:
    """Pitch attitude that puts the flight path at ``gamma`` (straight flight, banked ``phi``,
    sideslipping ``beta``): sin g = cos a cos b sin t - (sin f sin b + cos f sin a cos b) cos t."""
    a = math.cos(alpha) * math.cos(beta)
    b = math.sin(phi) * math.sin(beta) + math.cos(phi) * math.sin(alpha) * math.cos(beta)
    r = math.hypot(a, b)
    return math.asin(max(-1.0, min(1.0, math.sin(gamma) / r))) + math.atan2(b, a)


def _trim_residual(
    am: AeroModel,
    v: float,
    gamma: float,
    alpha: float,
    de: float,
    thr: float,
    df: float,
    h_agl: float | None = None,
    lateral: tuple[float, float, float, float] | None = None,
):
    """Accelerations in straight flight; with ``lateral`` = (bank, aileron, rudder, sideslip)
    all six, else the three of the symmetric plane."""
    phi, da, dr, beta = lateral or (0.0, 0.0, 0.0, 0.0)
    theta = _pitch_for_path(gamma, alpha, phi, beta) if lateral else alpha + gamma
    surf = {"elevator": de, "flap": df}
    if lateral:
        surf.update(aileron=da, rudder=dr)
    x = _state(h_agl or 0.0, v, alpha, theta, 0.0, surf, phi, beta)
    d = _derivative(am, x, surf, thr, (0.0, 0.0, 0.0), h_agl is not None)
    if lateral:
        return d[3], d[5], d[11], d[4], d[10], d[12]
    return d[3], d[5], d[11]


def _solve_n(a: list[list[float]], b: list[float]) -> list[float]:
    """Gaussian elimination with partial pivoting."""
    n = len(b)
    m = [row[:] + [b[i]] for i, row in enumerate(a)]
    for c in range(n):
        piv = max(range(c, n), key=lambda r: abs(m[r][c]))
        if abs(m[piv][c]) < 1e-14:
            raise ZeroDivisionError("singular")
        m[c], m[piv] = m[piv], m[c]
        for r in range(c + 1, n):
            f = m[r][c] / m[c][c]
            for k in range(c, n + 1):
                m[r][k] -= f * m[c][k]
    x = [0.0] * n
    for r in range(n - 1, -1, -1):
        x[r] = (m[r][n] - sum(m[r][k] * x[k] for k in range(r + 1, n))) / m[r][r]
    return x


def trim(
    am: AeroModel,
    v: float,
    gamma_deg: float = 0.0,
    flap_deg: float = 0.0,
    throttle: float | None = None,
    h_agl: float | None = None,
) -> Trim:
    """Steady straight flight at airspeed ``v`` and flight-path angle ``gamma_deg``: solves
    angle of attack, elevator and throttle (or, with ``throttle`` given, the flight path:
    ``trim(am, v, throttle=0)`` is the steady glide). Newton iteration on the nonlinear
    equations of motion with a finite-difference Jacobian. ``h_agl`` (CG height above the
    ground, m) trims in ground effect; None is free air."""
    df = math.radians(flap_deg)
    gamma = math.radians(gamma_deg)
    # linear first guess: CL for the weight, then the elevator that zeroes Cm
    cl_req = am.mass * G * math.cos(gamma) / (0.5 * am.rho * v * v * am.s)
    ce = am.control.get("elevator", {"cl": 0.0, "cm": -1e-3})
    cfl = am.control.get("flap", {"cl": 0.0, "cm": 0.0})
    a11, a12, b1 = am.cl_alpha, ce["cl"], cl_req - am.cl0 - cfl["cl"] * df
    a21, a22, b2 = am.cm_alpha, ce["cm"], -am.cm0 - cfl["cm"] * df
    det = a11 * a22 - a12 * a21
    alpha = (b1 * a22 - a12 * b2) / det if det else 0.05
    de = (a11 * b2 - a21 * b1) / det if det else 0.0
    free_gamma = throttle is not None
    third = gamma if free_gamma else 0.5
    # with torque or swirl: bank, aileron and rudder too (sideslip in place of a missing rudder)
    has_rudder = "rudder" in am.control
    lat_on = am.asymmetric
    xs = [alpha, de, third] + ([0.0, 0.0, 0.0] if lat_on else [])

    def res(xv: list[float]) -> tuple[float, ...]:
        a, e, t = xv[0], xv[1], xv[2]
        lat = None
        if lat_on:
            lat = (xv[3], xv[4], xv[5], 0.0) if has_rudder else (xv[3], xv[4], 0.0, xv[5])
        if free_gamma:
            return _trim_residual(am, v, t, a, e, throttle, df, h_agl, lat)
        return _trim_residual(am, v, gamma, a, e, t, df, h_agl, lat)

    nx = len(xs)
    lim = [math.radians(3.0), math.radians(3.0), 0.2, math.radians(5.0), math.radians(3.0), math.radians(3.0)]
    for _ in range(40):
        r0 = res(xs)
        if max(abs(x) for x in r0) < 1e-7:
            break
        h = 1e-6
        cols = []
        for k in range(nx):
            xk = xs[:]
            xk[k] += h
            rk = res(xk)
            cols.append([(rk[i] - r0[i]) / h for i in range(nx)])
        jac = [[cols[j][i] for j in range(nx)] for i in range(nx)]
        try:
            step = _solve_n(jac, [-x for x in r0])
        except ZeroDivisionError:
            break
        xs = [xs[i] + max(-lim[i], min(lim[i], step[i])) for i in range(nx)]
    alpha, de, third = xs[0], xs[1], xs[2]
    lat_x = ((xs[3], xs[4], xs[5], 0.0) if has_rudder else (xs[3], xs[4], 0.0, xs[5])) if lat_on else None
    if not free_gamma and third < 0.0:
        # no power needed at this speed: the steady state is a glide on idle
        g = trim(am, v, flap_deg=flap_deg, throttle=0.0, h_agl=h_agl)
        note = "; ".join(x for x in (g.note, f"needs no power: glides at {g.gamma_deg:.1f} deg on idle") if x)
        return dataclasses.replace(g, throttle=0.0, note=note)
    r0 = (
        _trim_residual(am, v, third, alpha, de, throttle, df, h_agl, lat_x)
        if free_gamma
        else _trim_residual(am, v, gamma, alpha, de, third, df, h_agl, lat_x)
    )
    thr = throttle if free_gamma else third
    gam = third if free_gamma else gamma
    notes = []
    if max(abs(x) for x in r0) > 1e-4:
        notes.append("did not converge")
    if not free_gamma and thr > 1.0:
        notes.append(f"needs {thr:.0%} throttle: not enough power")
    if not free_gamma and thr < 0.0:
        notes.append("needs negative thrust: descend or slow down")
    if abs(de) > MAX_DEFLECTION:
        notes.append(f"needs {math.degrees(de):.0f} deg of elevator: beyond its travel")
    phi_t, da_t, dr_t, beta_t = lat_x or (0.0, 0.0, 0.0, 0.0)
    for name, d in (("aileron", da_t), ("rudder", dr_t)):
        if abs(d) > MAX_DEFLECTION:
            notes.append(f"needs {math.degrees(d):.0f} deg of {name} to fly straight: beyond its travel")
    if alpha > am.alpha_stall:
        notes.append("beyond the stall angle")
    cb = math.cos(beta_t)
    a = aero_forces(
        am,
        (v * math.cos(alpha) * cb, v * math.sin(beta_t), v * math.sin(alpha) * cb),
        (0.0, 0.0, 0.0),
        {"elevator": de, "flap": df, "aileron": da_t, "rudder": dr_t},
        thr,
        h_agl=h_agl,
    )
    return Trim(
        v,
        math.degrees(gam),
        math.degrees(alpha),
        math.degrees(de),
        thr,
        flap_deg,
        a.cl,
        a.cd,
        not notes,
        "; ".join(notes),
        math.degrees(phi_t),
        math.degrees(da_t),
        math.degrees(dr_t),
        math.degrees(beta_t),
    )


def _state(
    alt: float,
    v: float,
    alpha: float,
    theta: float,
    psi: float,
    surf: dict[str, float],
    phi: float = 0.0,
    beta: float = 0.0,
) -> list[float]:
    q = euler_to_quat(phi, theta, psi)
    cb = math.cos(beta)
    x = [
        0.0,
        0.0,
        -alt,
        v * math.cos(alpha) * cb,
        v * math.sin(beta),
        v * math.sin(alpha) * cb,
        *q,
        0.0,
        0.0,
        0.0,
    ]
    x += [surf.get(ch, 0.0) for ch in CHANNEL_INDEX]
    return x


# ---------------------------------------------------------------------------- inputs
@dataclass(frozen=True)
class Input:
    """One control input on top of trim: ``kind`` step | doublet | pulse, ``channel``
    elevator | aileron | rudder | flap | throttle, amplitude in degrees (throttle: fraction)."""

    channel: str
    kind: str = "doublet"
    amplitude: float = 3.0
    t0: float = 1.0
    width: float = 0.5

    def value(self, t: float) -> float:
        dt = t - self.t0
        if dt < 0:
            return 0.0
        if self.kind == "step":
            return self.amplitude
        if self.kind == "pulse":
            return self.amplitude if dt < self.width else 0.0
        if self.kind == "doublet":
            if dt < self.width:
                return self.amplitude
            if dt < 2 * self.width:
                return -self.amplitude
            return 0.0
        raise ValueError(f"unknown input kind {self.kind!r}")


SPIN_HOLD_S = 4.0  # pro-spin controls held this long in the "spin" manoeuvre
DEVELOPED_HOLD_S = 10.0  # ... and this long in "developed-spin", then the standard recovery
RECOVERY_RUDDER_S = 3.0  # full opposite rudder held this long in the recovery
DEVELOPED_RUN_S = 1.0 + DEVELOPED_HOLD_S + RECOVERY_RUDDER_S + 10.0  # and 10 s to recover

MANEUVERS: dict[str, list[Input]] = {
    "none": [],
    "elevator-doublet": [Input("elevator", "doublet", 3.0, 1.0, 0.3)],
    "elevator-pulse": [Input("elevator", "pulse", -4.0, 1.0, 1.0)],
    "phugoid": [Input("elevator", "pulse", -1.0, 1.0, 1.0)],
    "aileron-doublet": [Input("aileron", "doublet", 8.0, 1.0, 0.5)],
    "aileron-step": [Input("aileron", "pulse", 6.0, 1.0, 1.5)],
    "rudder-doublet": [Input("rudder", "doublet", 8.0, 1.0, 0.5)],
    "throttle-step": [Input("throttle", "step", 0.2, 1.0)],
    "stall": [Input("elevator", "pulse", -12.0, 1.0, 4.0), Input("throttle", "pulse", -1.0, 1.0, 6.0)],
    # from the steady power-off glide at GLIDE_START_M to the ground (ground effect): hands off
    # onto its belly, or with landing gear flared onto the main wheels and braked (LandingPilot)
    "landing": [],
    # from rest on the landing gear: full power, rotate, climb out to 15 m (TakeoffPilot)
    "takeoff": [],
    # full up elevator and full rudder for 4 s, power off, then hands off
    "spin": [
        Input("elevator", "pulse", -25.0, 1.0, SPIN_HOLD_S),
        Input("rudder", "pulse", 25.0, 1.0, SPIN_HOLD_S),
        Input("throttle", "pulse", -1.0, 1.0, SPIN_HOLD_S + 6.0),
    ],
    # pro-spin held until the spin settles, then the standard recovery (power off, ailerons
    # neutral, full opposite rudder, elevator forward of neutral) and hands off
    "developed-spin": [
        Input("elevator", "pulse", -25.0, 1.0, DEVELOPED_HOLD_S),
        Input("rudder", "pulse", 25.0, 1.0, DEVELOPED_HOLD_S),
        Input("rudder", "pulse", -25.0, 1.0 + DEVELOPED_HOLD_S, RECOVERY_RUDDER_S),
        Input("elevator", "pulse", 5.0, 1.0 + DEVELOPED_HOLD_S, RECOVERY_RUDDER_S),
        Input("throttle", "pulse", -1.0, 1.0, DEVELOPED_HOLD_S + RECOVERY_RUDDER_S + 6.0),
    ],
}


# ---------------------------------------------------------------------------- autopilot
@dataclass(frozen=True)
class Autopilot:
    """Attitude hold: wings level with the ailerons, pitch attitude at trim with the elevator,
    yaw damper on the rudder (``autopilot_for`` places the gains). It is the simplest loop a
    real autopilot has; the point is to see the airframe's gust response, not to tune a
    controller."""

    kphi: float
    kp: float
    ktheta: float
    kq: float
    kr: float
    theta0: float
    psi_hold: bool = False

    def command(self, x: list[float], trim_cmd: dict[str, float]) -> dict[str, float]:
        phi, theta, _ = quat_to_euler(*x[6:10])
        p, q, r = x[10], x[11], x[12]
        out = dict(trim_cmd)
        out["aileron"] = out.get("aileron", 0.0) - self.kphi * phi - self.kp * p
        out["elevator"] = out.get("elevator", 0.0) + self.ktheta * (theta - self.theta0) + self.kq * q
        out["rudder"] = out.get("rudder", 0.0) + self.kr * r
        return out


def autopilot_for(
    am: AeroModel, v: float, theta0: float, bandwidth: float = 3.0, zeta: float = 0.7
) -> Autopilot:
    """Proportional-derivative gains that add an attitude loop of ``bandwidth`` rad/s and
    damping ``zeta`` on top of the airframe's own stiffness and damping, from the control
    power (L_da, M_de, N_dr) at this speed."""
    qs = 0.5 * am.rho * v * v * am.s
    lda = qs * am.b * am.control.get("aileron", {}).get("croll", 0.0) / am.ixx
    mde = qs * am.c * am.control.get("elevator", {}).get("cm", 0.0) / am.iyy
    ndr = qs * am.b * am.control.get("rudder", {}).get("cn", 0.0) / am.izz
    nr = qs * am.b * am.b * am.cn_r / (2 * v * am.izz)
    wn2, damp = bandwidth * bandwidth, 2 * zeta * bandwidth
    # aileron > 0 rolls right (L_da > 0); elevator > 0 pitches nose down (M_de < 0)
    kphi, kp = (wn2 / lda, damp / lda) if lda > 0 else (0.0, 0.0)
    ktheta, kq = (-wn2 / mde, -damp / mde) if mde < 0 else (0.0, 0.0)
    kr = nr / ndr if ndr else 0.0  # yaw damper: doubles the airframe's own yaw damping
    return Autopilot(kphi, kp, ktheta, kq, kr, theta0)


# ---------------------------------------------------------------------------- simulation
@dataclass
class Result:
    trim: Trim
    t: list[float] = field(default_factory=list)
    series: dict[str, list[float]] = field(default_factory=dict)
    events: list[str] = field(default_factory=list)
    # the first touch of the ground and what followed (None: never touched); see ``simulate``
    touchdown: dict | None = None
    # a take-off run from rest (``simulate(..., takeoff=True)``): rotation, lift-off, the
    # distance to clear TAKEOFF_OBSTACLE_M; None: not a take-off
    takeoff: dict | None = None

    def summary(self) -> dict:
        s = self.series
        # angle of attack means nothing at a standstill: leave out what was rolled or slid slowly
        fast = [x >= 0.3 * max(s["v"]) for x in s["v"]] if s.get("v") else []
        out = {
            "duration_s": self.t[-1] if self.t else 0.0,
            "alt_change_m": s["alt"][-1] - s["alt"][0] if s.get("alt") else 0.0,
            "min_v": min(s["v"]) if s.get("v") else 0.0,
            "max_v": max(s["v"]) if s.get("v") else 0.0,
            "max_alpha_deg": max((a for a, f in zip(s["alpha"], fast, strict=True) if f), default=0.0)
            if s.get("alpha")
            else 0.0,
            "max_nz_g": max(s["nz"]) if s.get("nz") else 0.0,
            "min_nz_g": min(s["nz"]) if s.get("nz") else 0.0,
            "max_bank_deg": max(abs(x) for x in s["phi"]) if s.get("phi") else 0.0,
            "stalled_s": sum(1 for x, f in zip(s.get("stall", []), fast, strict=False) if x > 0.5 and f)
            * (self.t[1] - self.t[0] if len(self.t) > 1 else 0),
        }
        return out

    def to_dict(self) -> dict:
        return {
            "trim": self.trim.to_dict(),
            "t": self.t,
            "series": self.series,
            "events": self.events,
            "summary": self.summary(),
            "touchdown": self.touchdown,
            "takeoff": self.takeoff,
        }


LOG_KEYS = (
    "alt",
    "v",
    "alpha",
    "beta",
    "phi",
    "theta",
    "psi",
    "p",
    "q",
    "r",
    "nz",
    "elevator",
    "aileron",
    "rudder",
    "throttle",
    "north",
    "east",
    "stall",
    "gust_w",
)


def _log(
    res: Result, t: float, am: AeroModel, x: list[float], wind: tuple, gust_w: float, thr: float, h_agl
) -> Aero:
    """Append one row of LOG_KEYS to ``res`` (``nz``: the aerodynamic load factor)."""
    rm = _rot(*x[6:10])
    wb = tuple(rm[0][i] * wind[0] + rm[1][i] * wind[1] + rm[2][i] * wind[2] for i in range(3))
    surf = {ch: x[i] for ch, i in CHANNEL_INDEX.items()}
    a = aero_forces(am, (x[3] - wb[0], x[4] - wb[1], x[5] - wb[2]), tuple(x[10:13]), surf, thr, h_agl=h_agl)
    phi, theta, psi = quat_to_euler(*x[6:10])
    row = (
        -x[2],
        a.v,
        math.degrees(a.alpha),
        math.degrees(a.beta),
        math.degrees(phi),
        math.degrees(theta),
        math.degrees(psi),
        math.degrees(x[10]),
        math.degrees(x[11]),
        math.degrees(x[12]),
        -a.force[2] / (am.mass * G),
        math.degrees(x[13]),
        math.degrees(x[14]),
        math.degrees(x[15]),
        thr,
        x[0],
        x[1],
        a.stalled,
        gust_w,
    )
    res.t.append(round(t, 6))
    for k, val in zip(LOG_KEYS, row, strict=True):
        res.series[k].append(val)
    return a


def rk4_step(
    am: AeroModel,
    x: list[float],
    cmd: dict[str, float],
    throttle: float,
    wind: tuple,
    h: float,
    ground: bool = False,
    contact: bool = False,
) -> list[float]:
    """One fourth-order Runge-Kutta step of ``h`` seconds, the attitude quaternion renormalised."""
    k1 = _derivative(am, x, cmd, throttle, wind, ground, contact)
    k2 = _derivative(
        am, [a + 0.5 * h * b for a, b in zip(x, k1, strict=True)], cmd, throttle, wind, ground, contact
    )
    k3 = _derivative(
        am, [a + 0.5 * h * b for a, b in zip(x, k2, strict=True)], cmd, throttle, wind, ground, contact
    )
    k4 = _derivative(
        am, [a + h * b for a, b in zip(x, k3, strict=True)], cmd, throttle, wind, ground, contact
    )
    x = [a + h / 6 * (b + 2 * c + 2 * d + e) for a, b, c, d, e in zip(x, k1, k2, k3, k4, strict=True)]
    qn = math.sqrt(sum(c * c for c in x[6:10]))
    x[6:10] = [c / qn for c in x[6:10]]
    return x


def simulate(
    am: AeroModel,
    v: float | None = None,
    duration: float = 20.0,
    inputs: list[Input] | None = None,
    *,
    alt_m: float = 100.0,
    dt: float = 0.005,
    log_every: float = 0.05,
    turbulence: str = "none",
    wind_ned: tuple[float, float, float] = (0.0, 0.0, 0.0),
    seed: int = 1,
    flap_deg: float = 0.0,
    autopilot: bool = False,
    discrete_gust: tuple[float, float, float] | None = None,
    ground_effect: bool = True,
    glide: bool = False,
    contact: bool = True,
    takeoff: bool = False,
    land: bool = False,
) -> Result:
    """Trim at ``v`` (default: the design's trim speed), then fly ``duration`` seconds with the
    given inputs added to the trim controls. ``discrete_gust`` is a discrete vertical "1 - cos" gust
    (start time s, gradient distance H m, peak upward speed m/s) as in the certification
    specifications: the air rises over 2H of flight path and falls back. Within a span or two
    of the ground (``alt_m`` is the CG's height above it) ground effect acts, from the trim on;
    ``ground_effect=False`` flies the same run as if in free air. ``glide`` starts in the steady
    power-off glide at ``v`` instead of level flight.

    The airframe meets the ground at its contact points (``contact_forces``) and slides to a
    stop: ``Result.touchdown`` holds the first touch (time, airspeed, sink rate, attitude, the
    parts that touched) and what followed (peak ground load, slide, heading change, whether
    the prop struck, at rest or not); the run ends at rest. ``contact=False`` (or a design
    with no 3D model) ends it when the CG reaches the ground. ``land`` (an aircraft with
    landing gear, from a glide) has the ``LandingPilot`` fly it: the glide attitude held, the
    flare onto the main wheels, the nose lowered and the brakes on.

    ``takeoff`` starts at rest on the landing gear instead (``rest_state``) and flies a
    take-off (``TakeoffPilot``): full power, wings level and the heading held with the rudder
    and nose-wheel steering, rotation at TAKEOFF_VR x the stall speed to the attitude of the
    full-power climb at TAKEOFF_V2 x the stall speed (that climb is ``Result.trim``); it ends
    when the aircraft has climbed TAKEOFF_OBSTACLE_M (``Result.takeoff``)."""
    if takeoff:
        return _takeoff(am, duration, dt=dt, log_every=log_every, wind_ned=wind_ned)
    v = v or am.v_trim
    near = ground_effect and ground_factors(am, alt_m) is not None
    tr = trim(am, v, flap_deg=flap_deg, h_agl=alt_m if near else None, throttle=0.0 if glide else None)
    alpha, thr0 = math.radians(tr.alpha_deg), min(1.0, max(0.0, tr.throttle))
    trim_surf = tr.surfaces()
    phi0, beta0 = math.radians(tr.bank_deg), math.radians(tr.beta_deg)
    theta0 = _pitch_for_path(math.radians(tr.gamma_deg), alpha, phi0, beta0)
    x = _state(alt_m, v, alpha, theta0, 0.0, trim_surf, phi0, beta0)
    pilot = autopilot_for(am, v, theta0) if autopilot else None
    lander = landing_pilot(am, v, theta0, trim_surf) if land and am.wheels else None
    inputs = inputs or []
    res = Result(tr)
    if tr.note:
        res.events.append(f"trim: {tr.note}")
    for k in LOG_KEYS:
        res.series[k] = []
    rng = random.Random(seed)
    w20 = TURBULENCE_W20.get(turbulence)
    if w20 is None:
        raise ValueError(f"turbulence is one of {', '.join(TURBULENCE_W20)}")
    gust = [0.0, 0.0, 0.0]
    discrete = discrete_gust
    steps = int(round(duration / dt))
    log_n = max(1, int(round(log_every / dt)))
    stalled_logged = False
    use_contact = contact and bool(am.contacts)
    td: dict | None = None
    touched: set[str] = set()
    rest_s = 0.0
    for n in range(steps + 1):
        t = n * dt
        if use_contact and -x[2] <= am.contact_reach:
            _, _, load, parts = contact_forces(am, x)
            if "prop" in parts and "prop" not in touched:
                res.events.append(f"t={t:.2f} s: prop strike")
                touched.add("prop")
            parts.discard("prop")
            if parts:
                rm = _rot(*x[6:10])
                vn = [rm[i][0] * x[3] + rm[i][1] * x[4] + rm[i][2] * x[5] for i in range(3)]
                phi, theta, psi = quat_to_euler(*x[6:10])
                if td is None:
                    touched |= parts  # the first touch is its own event
                    td = {
                        "t_s": round(t, 3),
                        "airspeed": round(math.sqrt(x[3] ** 2 + x[4] ** 2 + x[5] ** 2), 2),
                        "sink_mps": round(vn[2], 2),
                        "ground_speed": round(math.hypot(vn[0], vn[1]), 2),
                        "pitch_deg": round(math.degrees(theta), 1),
                        "bank_deg": round(math.degrees(phi), 1),
                        "first": sorted(parts),
                        "north": x[0],
                        "east": x[1],
                        "psi": psi,
                        "peak_g": 0.0,
                    }
                    res.events.append(
                        f"t={t:.2f} s: reached the ground on the {' and '.join(sorted(parts))}, "
                        f"sinking {vn[2]:.2f} m/s at {math.hypot(vn[0], vn[1]):.1f} m/s"
                    )
                for part in sorted(parts - touched):
                    res.events.append(f"t={t:.2f} s: the {part} touches")
                touched |= parts
                td["peak_g"] = max(td["peak_g"], load / (am.mass * G))
                still = math.hypot(vn[0], vn[1]) < REST_SPEED and max(abs(c) for c in x[10:13]) < 0.2
                rest_s = rest_s + dt if still else 0.0
                td.update(
                    slide_m=math.hypot(x[0] - td["north"], x[1] - td["east"]),
                    heading_change_deg=math.degrees(
                        math.atan2(math.sin(psi - td["psi"]), math.cos(psi - td["psi"]))
                    ),
                    final_bank_deg=math.degrees(phi),
                    final_pitch_deg=math.degrees(theta),
                )
            else:
                rest_s = 0.0
        cmd = pilot.command(x, trim_surf) if pilot else dict(trim_surf)
        thr = thr0
        if lander is not None:
            cmd = lander.command(x, t, dt, wheel_height(am, x), td is not None)
            thr = thr0 = 0.0
        for inp in inputs:
            val = inp.value(t)
            if inp.channel == "throttle":
                thr += val
            else:
                cmd[inp.channel] = cmd.get(inp.channel, 0.0) + math.radians(val)
        thr = max(0.0, min(1.0, thr))
        # Dryden turbulence (MIL-F-8785C low altitude), body-ish axes approximated in NED
        h_ft = max(10.0, (-x[2]) / 0.3048)
        if w20 > 0:
            sw = 0.1 * w20
            su = sw / (0.177 + 0.000823 * h_ft) ** 0.4
            lu = h_ft / (0.177 + 0.000823 * h_ft) ** 1.2 * 0.3048
            lw = h_ft * 0.3048
            vt = max(1.0, math.sqrt(x[3] ** 2 + x[4] ** 2 + x[5] ** 2))
            for i, (sig, ln) in enumerate(((su, lu), (su, lu), (sw, lw))):
                a = math.exp(-vt * dt / ln)
                gust[i] = a * gust[i] + sig * math.sqrt(1 - a * a) * rng.gauss(0.0, 1.0)
        wind = (wind_ned[0] + gust[0], wind_ned[1] + gust[1], wind_ned[2] + gust[2])
        if discrete is not None and t >= discrete[0]:
            s_path = (t - discrete[0]) * v  # flight path since the gust began (close enough at gust speeds)
            if s_path < 2 * discrete[1]:
                wind = (
                    wind[0],
                    wind[1],
                    wind[2] - 0.5 * discrete[2] * (1 - math.cos(math.pi * s_path / discrete[1])),
                )
        if n % log_n == 0:
            a = _log(res, t, am, x, wind, -(wind[2] - wind_ned[2]), thr, -x[2] if ground_effect else None)
            if a.stalled > 0.5 and not stalled_logged and td is None:
                res.events.append(f"t={t:.2f} s: stall (alpha {math.degrees(a.alpha):.1f} deg)")
                stalled_logged = True
            if not use_contact and -x[2] < 0:
                res.events.append(f"t={t:.2f} s: reached the ground")
                break
        if use_contact and (rest_s >= 0.5 or -x[2] < -am.contact_reach):
            if -x[2] < -am.contact_reach:
                res.events.append(f"t={t:.2f} s: through the ground (a contact point missed)")
            else:
                res.events.append(f"t={t:.2f} s: at rest, {td['slide_m']:.1f} m from the first touch")
            break
        if n == steps:
            break
        # on the ground the contact springs and dampers are the stiffest terms: smaller steps
        sub = CONTACT_SUBSTEPS if use_contact and -x[2] <= am.contact_reach else 1
        for _ in range(sub):
            x = rk4_step(am, x, cmd, thr, wind, dt / sub, ground_effect, use_contact)
    if td is not None:
        res.touchdown = {
            **{k: v_ for k, v_ in td.items() if k not in ("north", "east", "psi")},
            "peak_g": round(td["peak_g"], 2),
            "slide_m": round(td.get("slide_m", 0.0), 2),
            "heading_change_deg": round(td.get("heading_change_deg", 0.0), 1),
            "final_bank_deg": round(td.get("final_bank_deg", 0.0), 1),
            "final_pitch_deg": round(td.get("final_pitch_deg", 0.0), 1),
            "parts": sorted(touched),
            "prop_strike": "prop" in touched,
            "at_rest": rest_s >= 0.5,
        }
    return res


# ---------------------------------------------------------------------------- take-off
TAKEOFF_VR = 1.1  # rotate at this multiple of the stall speed
TAKEOFF_V2 = 1.2  # ... to the attitude of the full-power climb at this multiple
TAKEOFF_OBSTACLE_M = 15.0  # the 50 ft screen height of the take-off distance
ROTATE_RATE = math.radians(8.0)  # rad/s, pitch attitude rate in the rotation
CLIMB_PITCH_MAX = math.radians(15.0)  # the climb-out attitude, at most (a strong motor climbs steeper)
TAKEOFF_BANDWIDTH = 6.0  # rad/s: the take-off pilot's attitude loops
PITCH_KI = 3.0  # 1/s: the take-off attitude loop's integral gain, per unit of its proportional gain
HOLD_DOWN_RAD = math.radians(2.0)  # before rotation: full forward stick once the nose is up this much
SETTLE_S = 2.0  # on the gear, brakes on and power off, before the run starts
STEER_KPSI = 2.0  # rudder (rad) per radian of heading off the runway line
STEER_KR = 0.5  # ... per rad/s of yaw rate


def stall_speed(am: AeroModel) -> float:
    """Clean 1 g stall speed (m/s) from the maximum lift coefficient."""
    return math.sqrt(2 * am.mass * G / (am.rho * am.s * am.cl_max))


def climb_out(am: AeroModel, v2: float) -> Trim:
    """The full-power climb after take-off: at ``v2``, or, if that climb is steeper than
    CLIMB_PITCH_MAX in attitude, at the faster speed where its attitude is CLIMB_PITCH_MAX."""

    def pitch(tr: Trim) -> float:
        return math.radians(tr.alpha_deg + tr.gamma_deg)

    tr = trim(am, v2, throttle=1.0)
    if pitch(tr) <= CLIMB_PITCH_MAX:
        return tr
    lo, hi = v2, 2.0 * v2
    top = trim(am, hi, throttle=1.0)
    while pitch(top) > CLIMB_PITCH_MAX and hi < 6.0 * v2:
        lo, hi = hi, 1.5 * hi
        top = trim(am, hi, throttle=1.0)
    for _ in range(30):
        mid = 0.5 * (lo + hi)
        tr = trim(am, mid, throttle=1.0)
        lo, hi = (mid, hi) if pitch(tr) > CLIMB_PITCH_MAX else (lo, mid)
        if hi - lo < 0.01:
            break
    return tr


FLARE_S = 1.5  # the landing flare starts this long before the glide would reach the ground
FLARE_MIN_M = 0.5  # ... and no lower than this
FLARE_PITCH = math.radians(6.0)  # the touchdown attitude, at most (main wheels first)
DEROTATE_RATE = math.radians(4.0)  # rad/s: the nose lowered onto its wheel after touchdown
TAIL_MARGIN = math.radians(2.0)  # the touchdown attitude stays this far under a tail strike
FLARE_SINK = 0.15  # m/s: the sink rate the flare closes on at the ground (it does touch down)
FLARE_GAIN = 0.15  # rad of pitch per m/s of sink above the flare's commanded sink
NOSE_OVER_MARGIN = 0.5  # a tail-dragger brakes to this fraction of its nose-over deceleration
FLARE_HOLD = 0.4  # the flare's attitude floor reaches the touchdown attitude this far up, x its height
NOSE_UP = math.radians(3.0)  # a tricycle touches down at least this far nose-up of its attitude at rest


def wheel_height(am: AeroModel, x: list[float]) -> float:
    """Height of the lowest wheel's rim above the ground, m (inf: no wheels)."""
    rm = _rot(*x[6:10])
    return min(
        (-(x[2] + rm[2][0] * w.x + rm[2][1] * w.y + rm[2][2] * w.z) - w.radius for w in am.wheels),
        default=math.inf,
    )


def tail_clearance(am: AeroModel) -> float:
    """Pitch (rad) above the attitude at rest at which the airframe, rocking back on its
    rearmost wheels, first touches the ground behind them (the tip-back or tail-strike angle);
    inf: nothing behind them."""
    if not am.wheels:
        return math.inf
    x = rest_state(am)
    theta = quat_to_euler(*x[6:10])[1]
    rm = _rot(*x[6:10])
    w = min(am.wheels, key=lambda w: w.x)

    def depth(px: float, py: float, pz: float) -> float:
        return rm[2][0] * px + rm[2][1] * py + rm[2][2] * pz

    ax = w.x  # pivot on the axle line, at the rim's bottom
    ad = depth(w.x, 0.0, w.z) + w.radius
    best = math.inf
    for c in am.contacts:
        if c.part == "prop" or c.x >= ax:
            continue
        up = ad - depth(c.x, c.y, c.z)  # how far above the ground it sits
        back = (ax - c.x) * math.cos(theta)
        best = min(best, math.atan2(up, back))
    return best


@dataclass
class LandingPilot:
    """Glide attitude held with the elevator, wings level, heading held with the rudder;
    FLARE_S from the ground (``flare_m`` of wheel height) the exponential flare: the sink rate
    commanded down in proportion to the height (from the glide's to FLARE_SINK at the ground), the
    nose raised for it at most at ROTATE_RATE and at most to the touchdown attitude
    (``theta_td``: a tail-dragger three-point, a tricycle FLARE_PITCH, under a tail strike);
    from touchdown the nose lowered at DEROTATE_RATE to its attitude at rest and the brakes on."""

    theta_glide: float
    theta_td: float
    theta_rest: float
    trim: dict[str, float]
    gains: Autopilot
    v_ref: float
    v_low: float
    sink_glide: float  # m/s, the glide's
    theta_hold: float  # the least attitude at touchdown: the mains first, or three-point
    flare_m: float  # wheel height where the flare starts
    hold_at: float = FLARE_HOLD  # the floor reaches theta_hold this far up, x flare_m (tail-dragger: 0)
    brake_max: float = 1.0  # a tail-dragger brakes gently or it noses over
    tail_down: bool = False  # a tail-dragger: stick fully back on the ground, the tail pinned
    phase: str = "glide"
    target: float = 0.0
    t_phase: float = 0.0
    theta_phase: float = 0.0
    integral: float = 0.0

    def command(self, x: list[float], t: float, dt: float, h_wheels: float, touched: bool) -> dict:
        phi, theta, psi = quat_to_euler(*x[6:10])
        p, q, r = x[10], x[11], x[12]
        nxt = (
            "ground" if touched else "flare" if h_wheels < self.flare_m or self.phase == "flare" else "glide"
        )
        if nxt != self.phase:
            self.phase, self.t_phase, self.theta_phase, self.integral = nxt, t, theta, 0.0
            self.target = theta
        g = self.gains
        airspeed = math.sqrt(x[3] ** 2 + x[4] ** 2 + x[5] ** 2)
        gain = (self.v_ref / max(airspeed, self.v_low)) ** 2
        el = t - self.t_phase
        if self.phase == "glide":
            target = self.theta_glide
        elif self.phase == "flare":
            rm = _rot(*x[6:10])
            sink = sum(rm[2][i] * x[3 + i] for i in range(3))
            frac = max(0.0, min(1.0, h_wheels / self.flare_m))
            want = FLARE_SINK + (self.sink_glide - FLARE_SINK) * frac
            # the floor rises to the touchdown attitude as the height runs out: the mains first
            rise = min(1.0, (1.0 - frac) / (1.0 - self.hold_at))
            floor = self.theta_glide + max(0.0, self.theta_hold - self.theta_glide) * rise
            goal = min(self.theta_td, max(floor, self.theta_glide + FLARE_GAIN * (sink - want)))
            step = ROTATE_RATE * dt
            self.target = max(self.target - step, min(self.target + step, goal))
            target = self.target
        else:  # down onto the nose wheel, or the tail wheel (tail-dragger)
            span = DEROTATE_RATE * el
            target = self.theta_phase + max(-span, min(span, self.theta_rest - self.theta_phase))
        err = theta - target
        self.integral = max(-1.0, min(1.0, self.integral + err * dt))
        out = {
            "elevator": self.trim.get("elevator", 0.0)
            + gain * (g.ktheta * (err + PITCH_KI * self.integral) + g.kq * q),
            "aileron": self.trim.get("aileron", 0.0) - gain * (g.kphi * phi + g.kp * p),
            "rudder": self.trim.get("rudder", 0.0) + STEER_KPSI * psi + STEER_KR * r,
        }
        if self.phase == "ground":
            out["brake"] = self.brake_max
            if self.tail_down:
                out["elevator"] = -MAX_DEFLECTION
        return out


def landing_pilot(am: AeroModel, v: float, theta_glide: float, trim_surf: dict[str, float]) -> LandingPilot:
    """The ``LandingPilot`` for a glide at ``v`` (attitude ``theta_glide``, controls ``trim_surf``)."""
    theta_rest = quat_to_euler(*rest_state(am)[6:10])[1]
    clear = tail_clearance(am)
    # a tail-dragger lands three-point; a tricycle on its mains, under a tail strike
    tail_down = theta_rest > math.radians(3.0)
    td = (
        theta_rest
        if tail_down
        else min(max(FLARE_PITCH, theta_rest + NOSE_UP), theta_rest + clear - TAIL_MARGIN)
    )
    hold = td if tail_down else min(td, theta_rest + NOSE_UP)
    gains = autopilot_for(am, v, theta_glide, bandwidth=TAKEOFF_BANDWIDTH)
    tr = trim(am, v, throttle=0.0)
    sink = -v * math.sin(math.radians(tr.gamma_deg))
    flare = max(FLARE_MIN_M, FLARE_S * sink)
    # a tricycle holds its nose up early; a tail-dragger reaches three-point only at the ground
    # (sooner, it balloons and stalls in from the hold-off)
    hold_at = 0.0 if tail_down else FLARE_HOLD
    brake = 1.0
    if tail_down:
        # the brakes' deceleration b GEAR_BRAKE g tips it over the mains past tan(phi) g, phi the
        # CG's angle behind them from the vertical: brake to NOSE_OVER_MARGIN of that
        brake = max(0.0, min(1.0, NOSE_OVER_MARGIN * cg_behind_mains(am) / GEAR_BRAKE))
    return LandingPilot(
        theta_glide,
        td,
        theta_rest,
        dict(trim_surf),
        gains,
        v,
        stall_speed(am),
        sink,
        hold,
        flare,
        hold_at,
        brake_max=brake,
        tail_down=tail_down,
    )


def cg_behind_mains(am: AeroModel) -> float:
    """tan of the CG's angle behind the braked (else foremost) wheels' contact, from the
    vertical, standing at rest: the deceleration (in g) at which it noses over on them."""
    x = rest_state(am)
    rm = _rot(*x[6:10])
    mains = [w for w in am.wheels if w.brake] or [max(am.wheels, key=lambda w: w.x)]
    n = sum(sum(rm[0][j] * p for j, p in enumerate((w.x, w.y, w.z + w.radius))) for w in mains) / len(mains)
    d = sum(sum(rm[2][j] * p for j, p in enumerate((w.x, w.y, w.z + w.radius))) for w in mains) / len(mains)
    return n / d if d > 0 else 0.0


def rest_state(am: AeroModel) -> list[float]:
    """At rest on the landing gear, heading north: pitched so the foremost and rearmost wheels
    touch together (one wheel station, or none: level, on its skin), at the height where they
    touch. ``simulate(..., takeoff=True)`` lets the springs settle from here."""
    ws = sorted(am.wheels, key=lambda w: w.x)
    theta = 0.0
    if ws and ws[-1].x - ws[0].x > 1e-3:
        f, r = ws[-1], ws[0]
        a, b, c = f.x - r.x, f.z - r.z, f.radius - r.radius
        for _ in range(8):  # -sin(t) a + cos(t) b + c = 0
            theta = math.atan2(b + c / math.cos(theta), a)
    x = _state(0.0, 0.0, 0.0, theta, 0.0, {})
    rm = _rot(*x[6:10])
    pts = [(w.x, w.y, w.z) for w in ws] + [(c.x, c.y, c.z) for c in am.contacts if c.part != "prop"]
    radii = [w.radius for w in ws] + [0.0] * (len(pts) - len(ws))
    depth = max(
        rm[2][0] * p[0] + rm[2][1] * p[1] + rm[2][2] * p[2] + r for p, r in zip(pts, radii, strict=True)
    )
    x[2] = -depth
    return x


def settle(am: AeroModel, dt: float = 0.005, seconds: float = SETTLE_S) -> list[float]:
    """``rest_state`` after ``seconds`` on the springs, brakes on and power off: standing
    still on the gear at the origin, heading north."""
    x = rest_state(am)
    sub = CONTACT_SUBSTEPS
    for _ in range(int(round(seconds / dt))):
        for _ in range(sub):
            x = rk4_step(am, x, {"brake": 1.0}, 0.0, (0.0, 0.0, 0.0), dt / sub, True, True)
    x[0] = x[1] = 0.0
    return x


@dataclass
class TakeoffPilot:
    """Full power; wings level with the ailerons; the runway heading held with the rudder (and
    the nose or tail wheel's steering with it); the attitude it stood at held with the
    elevator until ``v_r`` (the slipstream over the tail may lift a nose wheel at full power:
    the pilot holds it down), then the nose raised at ROTATE_RATE to ``theta2`` and held there
    with the climb's trim elevator and an attitude loop."""

    v_r: float
    theta2: float
    theta0: float
    trim: dict[str, float]
    gains: Autopilot  # at the climb-out speed ``v_climb``; scaled by dynamic pressure below it
    v_climb: float
    integral: float = 0.0  # rad s of attitude error since the rotation (the loop's I term)

    def command(
        self, x: list[float], airspeed: float, rotate_t: float | None, theta_r: float, t: float, dt: float
    ) -> dict:
        """The controls for this step; ``dt`` advances the attitude loop's integrator."""
        phi, theta, psi = quat_to_euler(*x[6:10])
        p, q, r = x[10], x[11], x[12]
        g = self.gains
        gain = (self.v_climb / max(airspeed, self.v_r)) ** 2  # the same control power per degree
        out = {
            "aileron": self.trim.get("aileron", 0.0) - gain * (g.kphi * phi + g.kp * p),
            "rudder": self.trim.get("rudder", 0.0) + STEER_KPSI * psi + STEER_KR * r,
            # forward stick as the nose rises, full by HOLD_DOWN_RAD
            "elevator": MAX_DEFLECTION * max(0.0, min(1.0, (theta - self.theta0) / HOLD_DOWN_RAD)) + g.kq * q,
        }
        if rotate_t is not None:
            target = min(self.theta2, theta_r + ROTATE_RATE * (t - rotate_t))
            err = theta - target
            # the integral takes out what the airframe's own pitch stiffness leaves of the error
            self.integral = max(-1.0, min(1.0, self.integral + err * dt))
            pid = g.ktheta * (err + PITCH_KI * self.integral) + g.kq * q
            out["elevator"] = self.trim.get("elevator", 0.0) + gain * pid
        return out


def _takeoff(
    am: AeroModel,
    duration: float,
    *,
    dt: float = 0.005,
    log_every: float = 0.05,
    wind_ned: tuple[float, float, float] = (0.0, 0.0, 0.0),
) -> Result:
    """``simulate(..., takeoff=True)``: see there."""
    if not am.wheels:
        raise ValueError(
            f"{am.codename} has no landing gear ([[gear]] in its model): it cannot take off a runway"
        )
    vs = stall_speed(am)
    v_r, v2 = TAKEOFF_VR * vs, TAKEOFF_V2 * vs
    tr = climb_out(am, v2)
    theta2 = math.radians(tr.alpha_deg + tr.gamma_deg)
    res = Result(tr)
    if tr.note:
        res.events.append(f"climb trim: {tr.note}")
    for k in LOG_KEYS:
        res.series[k] = []
    x = settle(am, dt)
    sub = CONTACT_SUBSTEPS
    h0 = -x[2]
    pitch0 = quat_to_euler(*x[6:10])[1]
    pilot = TakeoffPilot(
        v_r, theta2, pitch0, tr.surfaces(), autopilot_for(am, tr.v, theta2, bandwidth=TAKEOFF_BANDWIDTH), tr.v
    )
    wheel_names = {w.name for w in am.wheels}
    out: dict = {
        "v_stall": round(vs, 2),
        "v_r": round(v_r, 2),
        "v2": round(v2, 2),
        "climb_pitch_deg": round(math.degrees(theta2), 1),
        "rest_pitch_deg": round(math.degrees(pitch0), 2),
        "rest_height_m": round(h0, 4),
        "obstacle_m": TAKEOFF_OBSTACLE_M,
    }
    rotate_t, theta_r, air_s, lifted = None, 0.0, 0.0, False
    touched: set[str] = set()
    steps = int(round(duration / dt))
    log_n = max(1, int(round(log_every / dt)))
    stalled_logged = False
    for n in range(steps + 1):
        t = n * dt
        rm = _rot(*x[6:10])
        wb = tuple(rm[0][i] * wind_ned[0] + rm[1][i] * wind_ned[1] + rm[2][i] * wind_ned[2] for i in range(3))
        airspeed = math.sqrt(sum((x[3 + i] - wb[i]) ** 2 for i in range(3)))
        near = -x[2] <= am.contact_reach
        parts = contact_forces(am, x)[3] if near else set()
        for part in sorted(parts - touched - wheel_names):
            label = "prop strike" if part == "prop" else f"the {part} touches the ground"
            res.events.append(f"t={t:.2f} s: {label}")
            if part != "prop":
                out["tail_strike"] = True
            touched.add(part)
        if rotate_t is None and airspeed >= v_r:
            rotate_t, theta_r, air_s = t, quat_to_euler(*x[6:10])[1], 0.0
            out.update(rotate_s=round(t, 2), rotate_at_m=round(x[0], 2))
            res.events.append(f"t={t:.2f} s: rotate at {airspeed:.1f} m/s, {x[0]:.1f} m down the runway")
        on_wheels = bool(parts & wheel_names)
        air_s = 0.0 if on_wheels else air_s + dt
        if not lifted and rotate_t is not None and air_s >= 0.1:
            lifted = True
            t_lo = t - air_s
            out.update(liftoff_s=round(t_lo, 2), liftoff_mps=round(airspeed, 2), ground_roll_m=round(x[0], 2))
            res.events.append(f"t={t_lo:.2f} s: lift-off at {airspeed:.1f} m/s after {x[0]:.1f} m")
        cmd = pilot.command(x, airspeed, rotate_t, theta_r, t, dt)
        if n % log_n == 0:
            a = _log(res, t, am, x, wind_ned, 0.0, 1.0, -x[2])
            if a.stalled > 0.5 and not stalled_logged and airspeed > 0.5 * vs:
                res.events.append(f"t={t:.2f} s: stall (alpha {math.degrees(a.alpha):.1f} deg)")
                stalled_logged = True
        if lifted and -x[2] - h0 >= TAKEOFF_OBSTACLE_M:
            rmn = _rot(*x[6:10])
            climb = -sum(rmn[2][i] * x[3 + i] for i in range(3))
            out.update(distance_m=round(x[0], 1), time_s=round(t, 2), climb_mps=round(climb, 2))
            res.events.append(f"t={t:.2f} s: {TAKEOFF_OBSTACLE_M:.0f} m up, {x[0]:.1f} m from the start")
            break
        if n == steps:
            res.events.append(f"t={t:.2f} s: not {TAKEOFF_OBSTACLE_M:.0f} m up by the end of the run")
            break
        k = sub if near else 1
        for _ in range(k):
            x = rk4_step(am, x, cmd, 1.0, wind_ned, dt / k, True, True)
    phi, theta, psi = quat_to_euler(*x[6:10])
    out.update(
        cleared="distance_m" in out,
        heading_change_deg=round(math.degrees(psi), 1),
        drift_m=round(max(abs(e) for e in res.series["east"]) if res.series["east"] else 0.0, 2),
        tail_strike=out.get("tail_strike", False),
        prop_strike="prop" in touched,
    )
    res.takeoff = out
    return res


# ---------------------------------------------------------------------------- linearisation
def _euler_derivative(am: AeroModel, y: list[float], surf: dict[str, float], throttle: float) -> list[float]:
    """d/dt of y = [u, v, w, p, q, r, phi, theta, psi] (Euler-angle attitude) from the full model."""
    u, v, w, p, q, r, phi, th, psi = y
    qq = euler_to_quat(phi, th, psi)
    x = [0.0, 0.0, -100.0, u, v, w, *qq, p, q, r] + [surf.get(ch, 0.0) for ch in CHANNEL_INDEX]
    d = _derivative(am, x, surf, throttle, (0.0, 0.0, 0.0))
    # Euler-angle rates from the body rates (the kinematic equations)
    cphi, sphi, cth, tth = math.cos(phi), math.sin(phi), math.cos(th), math.tan(th)
    dphi = p + (q * sphi + r * cphi) * tth
    dth = q * cphi - r * sphi
    dpsi = (q * sphi + r * cphi) / cth
    return [d[3], d[4], d[5], d[10], d[11], d[12], dphi, dth, dpsi]


def linearize(am: AeroModel, tr: Trim) -> dict:
    """Small-perturbation state matrices of the nonlinear model about a trim (central differences),
    split into longitudinal [u, w, q, theta] and lateral [v, p, r, phi], with their eigenvalues
    classified into the classical modes."""
    a, g = math.radians(tr.alpha_deg), math.radians(tr.gamma_deg)
    phi, beta = math.radians(tr.bank_deg), math.radians(tr.beta_deg)
    surf = tr.surfaces()
    cb = math.cos(beta)
    th = _pitch_for_path(g, a, phi, beta)
    y0 = [
        tr.v * math.cos(a) * cb,
        tr.v * math.sin(beta),
        tr.v * math.sin(a) * cb,
        0.0,
        0.0,
        0.0,
        phi,
        th,
        0.0,
    ]
    n = len(y0)
    jac = [[0.0] * n for _ in range(n)]
    for j in range(n):
        h = 1e-5 * max(1.0, abs(y0[j]))
        yp, ym = y0[:], y0[:]
        yp[j] += h
        ym[j] -= h
        fp = _euler_derivative(am, yp, surf, tr.throttle)
        fm = _euler_derivative(am, ym, surf, tr.throttle)
        for i in range(n):
            jac[i][j] = (fp[i] - fm[i]) / (2 * h)
    lon_i, lat_i = (0, 2, 4, 7), (1, 3, 5, 6)
    a_lon = [[jac[i][j] for j in lon_i] for i in lon_i]
    a_lat = [[jac[i][j] for j in lat_i] for i in lat_i]
    sp, ph = dynamics._classify_longitudinal(dynamics.eigenvalues_4x4(a_lon))
    dr, roll, spiral = dynamics._classify_lateral(dynamics.eigenvalues_4x4(a_lat))
    return {
        "a_lon": a_lon,
        "a_lat": a_lat,
        "short_period": sp,
        "phugoid": ph,
        "dutch_roll": dr,
        "roll": roll,
        "spiral": spiral,
    }


# ---------------------------------------------------------------------------- flight test
def _level(value: float | None, bands: list[tuple[float, float]]) -> int:
    """1, 2 or 3 for the first (lo, hi) band containing value, 4 if none (worse than level 3)."""
    if value is None:
        return 4
    for i, (lo, hi) in enumerate(bands):
        if lo <= value <= hi:
            return i + 1
    return 4


def handling_qualities(am: AeroModel, lin: dict, v: float) -> list[dict]:
    """Rate the linear modes against MIL-F-8785C, Class I (small, light aeroplanes), flight phase
    Category B (cruise, climb, gentle manoeuvres). Level 1 is clearly adequate for the task,
    2 adequate with extra workload, 3 controllable, 4 worse. The specification is written for
    piloted aircraft; an autopilot can fly level 2-3 bare-airframe dynamics, but a level-1 airframe
    is easier to tune and more forgiving when the autopilot is degraded or the pilot flies FPV."""
    inf = float("inf")
    sp, ph, dr, roll, sp_ = lin["short_period"], lin["phugoid"], lin["dutch_roll"], lin["roll"], lin["spiral"]
    n_alpha = 0.5 * am.rho * v * v * am.s * am.cl_alpha / (am.mass * G)  # g per radian
    cap = sp["omega_n"] ** 2 / n_alpha if n_alpha > 0 else None
    tau_roll = -1.0 / roll["real"] if roll["real"] < 0 else inf
    spiral_t2 = sp_["t_double_s"] if not sp_["stable"] else inf
    ph_t2 = ph["t_double_s"] if not ph["stable"] else inf
    rows = [
        (
            "short period damping",
            sp["zeta"],
            "",
            [(0.30, 2.0), (0.20, 2.0), (0.15, inf)],
            "zeta 0.30-2.0 (L1), 0.20-2.0 (L2), > 0.15 (L3)",
        ),
        (
            "control anticipation",
            cap,
            "1/s^2",
            [(0.085, 3.6), (0.038, 10.0), (0.0, inf)],
            "omega_sp^2 / (n/alpha): 0.085-3.6 (L1), 0.038-10 (L2); not rated: frequencies grow as"
            " 1/sqrt(size), so a small aircraft always sits high",
        ),
        ("phugoid damping", ph["zeta"], "", [(0.04, inf), (0.0, inf)], "zeta > 0.04 (L1), > 0 (L2)"),
    ]
    if not ph["stable"]:
        rows.append(
            ("phugoid time to double", ph_t2, "s", [(inf, inf), (inf, inf), (55.0, inf)], "> 55 s (L3)")
        )
    rows += [
        (
            "dutch roll damping",
            dr["zeta"],
            "",
            [(0.08, inf), (0.02, inf), (0.0, inf)],
            "zeta > 0.08 (L1), > 0.02 (L2), > 0 (L3)",
        ),
        (
            "dutch roll zeta*omega",
            dr["zeta"] * dr["omega_n"],
            "1/s",
            [(0.15, inf), (0.05, inf), (-inf, inf)],
            "> 0.15 (L1), > 0.05 (L2)",
        ),
        ("dutch roll frequency", dr["omega_n"], "rad/s", [(0.4, inf), (0.4, inf), (0.4, inf)], "> 0.4 rad/s"),
        (
            "roll mode time constant",
            tau_roll,
            "s",
            [(0.0, 1.4), (0.0, 3.0), (0.0, 10.0)],
            "< 1.4 s (L1), < 3 s (L2), < 10 s (L3)",
        ),
        (
            "spiral time to double",
            spiral_t2,
            "s",
            [(20.0, inf), (12.0, inf), (4.0, inf)],
            "> 20 s (L1), > 12 s (L2), > 4 s (L3); a stable spiral passes",
        ),
    ]
    out = []
    for name, val, unit, bands, rule in rows:
        out.append(
            {
                "criterion": name,
                "value": None if val is None or val == inf else val,
                "unit": unit,
                "level": _level(val, bands),
                "rule": rule,
                "rated": name != "control anticipation",
            }
        )
    return out


def envelope(am: AeroModel, alt_note: str = "", n: int = 40) -> dict:
    """Level-flight envelope from trims across the speed range: the slowest speed that trims
    below the stall angle, the fastest the power allows (both refined by bisection), the speeds
    for best endurance (least power) and best range (least drag), and the steepest climb.
    Drag here is the thrust level flight needs, so power effects (the wash's lift and drag,
    the thrust line) count; with ``power_effects`` off it is the airframe's drag."""
    w = am.mass * G
    v_stall = math.sqrt(2 * w / (am.rho * am.s * max(0.1, am.cl0 + am.cl_alpha * am.alpha_stall)))
    v_hi = max(4.0 * v_stall, 3.0 * am.v_trim)
    rows = []
    for i in range(n + 1):
        v = v_stall * 0.95 + (v_hi - v_stall * 0.95) * i / n
        t = trim(am, v)
        thrust_avail = min(am.static_thrust_n, am.thrust_power_w / v)
        drag = t.throttle * thrust_avail  # thrust needed (its tilt with alpha is second order)
        climb = (thrust_avail - drag) * v / w  # m/s, small-angle excess power
        rows.append(
            {
                "v": v,
                "alpha_deg": t.alpha_deg,
                "elevator_deg": t.elevator_deg,
                "throttle": t.throttle,
                "gamma_deg": t.gamma_deg,
                "drag_n": drag,
                "power_w": drag * v,
                "climb_ms": climb,
                "ok": t.ok and t.gamma_deg >= -0.01,
                "note": t.note,
            }
        )
    flyable = [r for r in rows if r["ok"]]
    if not flyable:
        return {"rows": rows, "v_min": None, "v_max": None, "note": "no speed trims in level flight"}

    def ok(v: float) -> bool:
        t = trim(am, v)
        return t.ok and t.gamma_deg >= -0.01

    def edge(good: float, bad: float) -> float:
        for _ in range(12):
            mid = 0.5 * (good + bad)
            good, bad = (mid, bad) if ok(mid) else (good, mid)
        return good

    i0, i1 = rows.index(flyable[0]), rows.index(flyable[-1])
    v_min = edge(rows[i0]["v"], rows[i0 - 1]["v"]) if i0 > 0 else rows[0]["v"]
    v_max = edge(rows[i1]["v"], rows[i1 + 1]["v"]) if i1 + 1 < len(rows) else rows[-1]["v"]
    best_e = min(flyable, key=lambda r: r["power_w"])
    best_r = min(flyable, key=lambda r: r["drag_n"])
    best_c = max(flyable, key=lambda r: r["climb_ms"])
    return {
        "rows": rows,
        "v_stall": v_stall,
        "v_min": v_min,
        "v_max": v_max,
        "v_max_limited_by": "power" if i1 + 1 < len(rows) else "sweep",
        "v_best_endurance": best_e["v"],
        "v_best_range": best_r["v"],
        "best_ld": w / best_r["drag_n"],
        "max_climb_ms": best_c["climb_ms"],
        "v_best_climb": best_c["v"],
        "note": alt_note,
    }


def pratt_load(am: AeroModel, v: float, u: float) -> float:
    """Pratt's gust load-factor increment (CS-23.341): plunge only, rigid, with the empirical
    alleviation factor for the 1 - cos gust of gradient 12.5 chords."""
    wing_loading = am.mass * G / am.s
    mu = 2 * wing_loading / (am.rho * am.c * am.cl_alpha * G)
    kg = 0.88 * mu / (5.3 + mu)
    return kg * am.rho * u * v * am.cl_alpha / (2 * wing_loading)


def gust_response(am: AeroModel, v: float, u: float, alt_m: float = 150.0) -> dict:
    """Fly a vertical 1 - cos gust of peak ``u`` (m/s, gradient 12.5 chords, as in CS-23) hands
    off and compare the peak load with Pratt's formula. The simulation adds what Pratt leaves
    out: the aircraft pitching in the gust (a tailless, light-inertia design sheds much of the
    load), the stall capping a large gust, and the speed change."""
    h = 12.5 * am.c
    r = simulate(am, v, 1.0 + 4 * h / v + 1.0, [], alt_m=alt_m, discrete_gust=(1.0, h, u), log_every=0.01)
    peak = max(r.series["nz"])
    pratt = pratt_load(am, v, u)
    return {
        "u_mps": u,
        "h_m": round(h, 2),
        "v": round(v, 2),
        "n_sim_g": round(peak, 3),
        "n_pratt_g": round(1.0 + pratt, 3),
        "ratio": round((peak - 1.0) / pratt, 3) if pratt > 0 else None,
        "max_alpha_deg": round(max(r.series["alpha"]), 2),
        "stalled": any(x > 0.5 for x in r.series["stall"]),
        "events": r.events,
    }


def spin_entry(am: AeroModel, v: float, alt_m: float = 300.0) -> dict:
    """Fly the "spin" manoeuvre (full up elevator and rudder, power off, held SPIN_HOLD_S, then
    hands off) and report how far it went: turns of heading, peak rates, bank, height lost and
    how long after release the aircraft was flying again (below the stall, every rate under 30
    deg/s in roll and yaw, held for a second: the rotation has stopped and the wing flies; the
    pitch rate of the dive pull-out that follows is ordinary flight; None if not within 10 s).
    The spin held until it settles is ``developed_spin``."""
    r = simulate(am, v, 1.0 + SPIN_HOLD_S + 10.0, MANEUVERS["spin"], alt_m=alt_m, log_every=0.05)
    s, t = r.series, r.t
    dt = t[1] - t[0]
    release = 1.0 + SPIN_HOLD_S
    heading = sum(x for ti, x in zip(t, s["r"], strict=True) if 1.0 <= ti < release) * dt
    stall_deg = math.degrees(am.alpha_stall)
    recovered, calm = None, 0.0
    for i, ti in enumerate(t):
        if ti < release:
            continue
        flying = abs(s["alpha"][i]) < stall_deg and max(abs(s["p"][i]), abs(s["r"][i])) < 30.0
        calm = calm + dt if flying else 0.0
        if calm >= 1.0:
            recovered = round(ti - 1.0 - release, 2)
            break
    return {
        "rudder": "rudder" in am.control,
        "turns": round(abs(heading) / 360.0, 2),
        "max_yaw_rate_dps": round(max(abs(x) for x in s["r"]), 1),
        "max_roll_rate_dps": round(max(abs(x) for x in s["p"]), 1),
        "max_bank_deg": round(max(abs(x) for x in s["phi"]), 1),
        "max_alpha_deg": round(max(s["alpha"]), 1),
        "height_lost_m": round(s["alt"][0] - min(s["alt"]), 1),
        "recovered_s": recovered,
        "events": r.events,
    }


def spin_rate(p: float, q: float, r: float, phi: float, theta: float) -> float:
    """The body rates' component about the vertical (earth axes, positive turning right seen
    from above), the same units as the rates: how fast a spin turns."""
    return -p * math.sin(theta) + (q * math.sin(phi) + r * math.cos(phi)) * math.cos(theta)


SPIN_TYPES = ((30.0, "steep"), (45.0, "moderate"), (90.0, "flat"))  # mean alpha bands, degrees


def developed_spin(am: AeroModel, v: float, alt_m: float = 800.0) -> dict:
    """Fly "developed-spin": pro-spin controls (full up elevator and rudder, power off) for
    DEVELOPED_HOLD_S, then the standard recovery. The last three seconds of the hold are the
    developed spin: its turn rate about the vertical, angle of attack and sideslip, attitude,
    airspeed and sink rate, how steady it is, and its type by angle of attack (steep below 30
    degrees, flat above 45). A steady spin's sink must lie between the vertical dive and a
    flat plate falling broadside (checked). Then the turns and height the recovery takes, to
    rolling and yawing below 30 deg/s with the wing flying (None: not within 10 s)."""
    r = simulate(am, v, DEVELOPED_RUN_S, MANEUVERS["developed-spin"], alt_m=alt_m, log_every=0.05)
    s, t = r.series, r.t
    dt = t[1] - t[0]
    d2r = math.radians
    om = [
        math.degrees(spin_rate(d2r(p), d2r(q), d2r(rr), d2r(ph), d2r(th)))
        for p, q, rr, ph, th in zip(s["p"], s["q"], s["r"], s["phi"], s["theta"], strict=True)
    ]
    release = 1.0 + DEVELOPED_HOLD_S
    win = [i for i, ti in enumerate(t) if release - 3.0 <= ti < release]
    vz = [(s["alt"][i] - s["alt"][i - 1]) / dt for i in win]

    def mean(xs: list[float]) -> float:
        return sum(xs) / len(xs)

    w_om = [om[i] for i in win]
    m_om = mean(w_om)
    alpha = mean([s["alpha"][i] for i in win])
    spinning = abs(m_om) > 60.0 and alpha > math.degrees(am.alpha_stall)
    stall_deg = math.degrees(am.alpha_stall)
    recovered = turns = lost = None
    calm, ang = 0.0, 0.0
    h0 = s["alt"][win[-1]] if win else s["alt"][0]
    for i, ti in enumerate(t):
        if ti < release:
            continue
        ang += om[i] * dt
        flying = abs(s["alpha"][i]) < stall_deg and max(abs(s["p"][i]), abs(s["r"][i])) < 30.0
        calm = calm + dt if flying else 0.0
        if calm >= 0.5:
            recovered = round(ti - 0.5 - release, 2)
            turns = round(abs(ang) / 360.0, 2)
            lost = round(h0 - s["alt"][i], 1)
            break
    w, rho, sref = am.mass * G, am.rho, am.s
    kind = next(k for lim, k in SPIN_TYPES if alpha < lim) if spinning else "none"
    return {
        "rudder": "rudder" in am.control,
        "spinning": spinning,
        "type": kind,
        "turn_rate_dps": round(m_om, 1),
        "seconds_per_turn": round(360.0 / abs(m_om), 2) if m_om else None,
        "turn_rate_spread_dps": round(max(w_om) - min(w_om), 1),
        "alpha_deg": round(alpha, 1),
        "beta_deg": round(mean([s["beta"][i] for i in win]), 1),
        "pitch_deg": round(mean([s["theta"][i] for i in win]), 1),
        "bank_deg": round(mean([s["phi"][i] for i in win]), 1),
        "v": round(mean([s["v"][i] for i in win]), 2),
        "sink_mps": round(-mean(vz), 2),
        # a flat plate falling broadside (CD 1.2 on the wing) and a dive at zero lift (CD0)
        "sink_flat_plate_mps": round(math.sqrt(2 * w / (rho * sref * 1.2)), 2),
        "sink_dive_mps": round(math.sqrt(2 * w / (rho * sref * am.cd0)), 2),
        "recovered_s": recovered,
        "recovery_turns": turns,
        "recovery_height_m": lost,
        "events": r.events,
    }


GROUND_HEIGHTS = (0.1, 0.25, 0.5)  # CG height over span for the ground-effect trims
GLIDE_START_M = 8.0


def ground_run(am: AeroModel, v: float) -> dict:
    """Ground effect on the card: level trim at ``v`` with the CG at a tenth, a quarter and half
    a span above the ground against free air (drag, angle of attack, the elevator to hold it,
    throttle), and a hands-off power-off glide from GLIDE_START_M to the ground, flown with and
    without ground effect: the sink rate and pitch at the first touch show whether the ground
    cushions the aircraft or drops its nose; then the belly landing (``touchdown``: the parts
    that touched, peak ground load, slide on grass, prop strike)."""
    free = trim(am, v)
    trims = []
    for hb in GROUND_HEIGHTS:
        t = trim(am, v, h_agl=hb * am.b)
        trims.append(
            {
                "h_over_b": hb,
                "h_m": round(hb * am.b, 3),
                "drag_change": round(t.cd / free.cd - 1.0, 4),
                "alpha_deg": round(t.alpha_deg, 2),
                "elevator_deg": round(t.elevator_deg, 2),
                "throttle": round(t.throttle, 3),
            }
        )
    glides = {}
    for key, ge in (("ground", True), ("free", False)):
        r = simulate(am, v, 60.0, [], alt_m=GLIDE_START_M, glide=True, ground_effect=ge, log_every=0.01)
        s, t, td = r.series, r.t, r.touchdown
        if td is None:  # no contact points (or the run ended in the air): the last sample
            k = min(5, len(t) - 1)
            i = len(t) - 1
            sink = (s["alt"][-1 - k] - s["alt"][-1]) / (t[-1] - t[-1 - k]) if k else 0.0
        else:
            i = min(range(len(t)), key=lambda j: abs(t[j] - td["t_s"]))
            sink = td["sink_mps"]
        glides[key] = {
            "t_s": round(t[i], 2),
            "distance_m": round(s["north"][i], 1),
            "sink_mps": round(sink, 2),
            "theta_deg": round(s["theta"][i], 1),
            "alpha_deg": round(s["alpha"][i], 1),
            "v": round(s["v"][i], 1),
            "reached_ground": td is not None or any("ground" in e for e in r.events),
            "touchdown": td,
        }
    return {
        "v": round(v, 2),
        "wheels": bool(am.wheels),
        "free": {"alpha_deg": round(free.alpha_deg, 2), "elevator_deg": round(free.elevator_deg, 2)},
        "trims": trims,
        "glide": glides,
        "glide_from_m": GLIDE_START_M,
    }


def runway(am: AeroModel) -> dict | None:
    """Take-off and landing on the landing gear (None: it has none): the take-off run from rest
    (``simulate(..., takeoff=True)``), and the landing from the power-off glide at
    GLIDE_START_M flown by the ``LandingPilot``: touchdown, peak load and the braked roll."""
    if not am.wheels:
        return None
    to = simulate(am, duration=40.0, takeoff=True, log_every=0.1)
    ld = simulate(am, None, 90.0, [], alt_m=GLIDE_START_M, glide=True, land=True, log_every=0.1)
    return {
        "takeoff": to.takeoff,
        "takeoff_events": to.events,
        "landing": ld.touchdown,
        "landing_events": ld.events,
        "tail_clearance_deg": round(math.degrees(tail_clearance(am)), 1),
        "wheels": [w.name for w in am.wheels],
        "rolling": GEAR_ROLL,
        "braked": GEAR_BRAKE,
    }


def power_off(am: AeroModel) -> AeroModel:
    """The same aircraft with thrust along x at the CG and no wash or torque (as
    ``aero_model(..., power_effects=False)``, without building it again)."""
    return dataclasses.replace(
        am,
        discs=(),
        disc_area=0.0,
        thrust_dir=(1.0, 0.0, 0.0),
        shaft_power_w=0.0,
        prop_omega=0.0,
        slip=None,
        asymmetric=False,
    )


def power_run(am: AeroModel, v: float) -> dict | None:
    """Power effects on the card: the props (where, which way they turn), the jet at cruise and
    full power, the trim at cruise and in a full-power climb against the same aircraft with the
    power effects off (what the elevator, aileron and rudder must hold), and how much harder the
    elevator works at full power. None without props."""
    if not am.discs:
        return None
    off = power_off(am)
    out: dict = {
        "props": [
            {
                "x_m": round(x, 3),
                "y_m": round(y, 3),
                "z_m": round(z, 3),
                "turns": "right" if h > 0 else "left",
                "pusher": x < 0.0,
            }
            for x, y, z, h in am.discs
        ],
        "diameter_m": round(2.0 * math.sqrt(am.disc_area / math.pi), 3),
        "asymmetric": am.asymmetric,
    }
    rows = {}
    for key, thr in (("cruise", None), ("climb", 1.0)):
        on, bare = trim(am, v, throttle=thr), trim(off, v, throttle=thr)
        a = math.radians(on.alpha_deg)
        vb = (v * math.cos(a), 0.0, v * math.sin(a))
        thrust = on.throttle * min(am.static_thrust_n, am.thrust_power_w / v)
        _, _, dv, ws = power_terms(am, vb, on.surfaces(), on.throttle, thrust)
        rows[key] = {
            "throttle": round(on.throttle, 3),
            "gamma_deg": round(on.gamma_deg, 2),
            "gamma_off_deg": round(bare.gamma_deg, 2),
            "jet_mps": round(dv, 2),
            "swirl_mps": round(ws, 2),
            "alpha_deg": round(on.alpha_deg, 2),
            "alpha_off_deg": round(bare.alpha_deg, 2),
            "elevator_deg": round(on.elevator_deg, 2),
            "elevator_off_deg": round(bare.elevator_deg, 2),
            "aileron_deg": round(on.aileron_deg, 2),
            "rudder_deg": round(on.rudder_deg, 2),
            "beta_deg": round(on.beta_deg, 2),
            "bank_deg": round(on.bank_deg, 2),
            "note": on.note,
        }
    out.update(rows)
    tr = trim(am, v)
    a = math.radians(tr.alpha_deg)
    vb = (v * math.cos(a), 0.0, v * math.sin(a))

    def pitch_power(thr: float) -> float:
        up, dn = tr.surfaces(), tr.surfaces()
        up["elevator"] = up.get("elevator", 0.0) + math.radians(1.0)
        dn["elevator"] = dn.get("elevator", 0.0) - math.radians(1.0)
        return (
            aero_forces(am, vb, (0, 0, 0), up, thr).moment[1]
            - aero_forces(am, vb, (0, 0, 0), dn, thr).moment[1]
        )

    idle = pitch_power(0.0)
    out["elevator_gain"] = round(pitch_power(1.0) / idle, 3) if idle else None
    return out


def flight_test(
    model: Model, alt_m: float = 0.0, v: float | None = None, turbulence: str = "moderate", seed: int = 1
) -> dict:
    """The full card: aero model, trim, envelope, linear modes and handling qualities, and the
    standard manoeuvres flown in the nonlinear simulation, hands off (elevator doublet, phugoid,
    aileron and rudder doublets, a stall entry and release), a minute in turbulence with the
    attitude-hold autopilot on, two discrete gusts, a spin entry, a developed spin and its
    recovery, ground effect and the props' power effects."""
    am = aero_model(model, alt_m)
    v = v or am.v_trim
    tr = trim(am, v)
    lin = linearize(am, tr)
    hq = handling_qualities(am, lin, v)
    env = envelope(am)
    runs = {}
    for name, dur in (
        ("elevator-doublet", 6.0),
        ("phugoid", 40.0),
        ("aileron-doublet", 8.0),
        ("rudder-doublet", 10.0),
        ("stall", 12.0),
    ):
        r = simulate(am, v, dur, MANEUVERS[name], alt_m=alt_m + 150.0, log_every=0.05)
        runs[name] = {"summary": r.summary(), "events": r.events}
    r = simulate(
        am, v, 60.0, [], alt_m=alt_m + 150.0, turbulence=turbulence, seed=seed, log_every=0.05, autopilot=True
    )
    gust = r.summary()
    gust["rms_nz_g"] = math.sqrt(sum((x - 1.0) ** 2 for x in r.series["nz"]) / len(r.series["nz"]))
    gust["rms_bank_deg"] = math.sqrt(sum(x * x for x in r.series["phi"]) / len(r.series["phi"]))
    runs[f"turbulence-{turbulence}"] = {"summary": gust, "events": r.events}
    # discrete gusts: a light one (linear range) and the CS-23 rough-air gust (30 ft/s)
    gusts = [gust_response(am, v, u, alt_m + 150.0) for u in (2.0, 9.14)]
    spin = spin_entry(am, v, alt_m + 300.0)
    developed = developed_spin(am, v, alt_m + 800.0)
    near_ground = ground_run(am, v)
    strip = runway(am)
    power = power_run(am, v)
    modes = {k: lin[k] for k in ("short_period", "phugoid", "dutch_roll", "roll", "spiral")}
    return {
        "model": f"{model.codename} rev {model.revision}",
        "alt_m": alt_m,
        "aero": {k: val for k, val in am.to_dict().items() if k != "control"},
        "control": am.control,
        "trim": tr.to_dict(),
        "envelope": env,
        "modes": modes,
        "handling": hq,
        "worst_level": max(h["level"] for h in hq if h["rated"]),
        "runs": runs,
        "gusts": gusts,
        "spin": spin,
        "developed_spin": developed,
        "ground": near_ground,
        "runway": strip,
        "power": power,
    }


def takeoff_lines(to: dict) -> list[str]:
    """A take-off run (``Result.takeoff``) as text."""
    if "liftoff_s" not in to:
        return ["    take-off: DOES NOT LIFT OFF"]
    line = (
        f"    take-off: rotate at {to['v_r']:.1f} m/s after {to.get('rotate_at_m', 0):.0f} m, "
        f"lift-off at {to['liftoff_mps']:.1f} m/s after {to['ground_roll_m']:.0f} m"
    )
    if to.get("cleared"):
        line += (
            f", {to['obstacle_m']:.0f} m up after {to['distance_m']:.0f} m ({to['time_s']:.1f} s), "
            f"climbing {to['climb_mps']:.1f} m/s"
        )
    else:
        line += f", NOT {to['obstacle_m']:.0f} m up by the end of the run"
    out = [line]
    warn = [
        w for w, on in (("tail strike", to.get("tail_strike")), ("prop strike", to.get("prop_strike"))) if on
    ]
    if warn:
        out.append(f"      {' and '.join(warn).upper()} on the take-off")
    return out


def runway_lines(rw: dict | None) -> list[str]:
    """The card's take-off and landing on the wheels, as text."""
    if not rw:
        return []
    out = [
        f"  runway (wheels on grass: rolling {rw['rolling']}, braked {rw['braked']}; "
        f"tail strike at {rw['tail_clearance_deg']:.0f} deg nose-up)"
    ]
    out += takeoff_lines(rw["takeoff"] or {})
    ld = rw["landing"]
    if ld:
        out.append(
            f"    landing (flared, then braked): on the {' and '.join(ld['first'])} "
            f"at {ld['airspeed']:.1f} m/s, sinking {ld['sink_mps']:.2f} m/s, peak {ld['peak_g']:.1f} g; "
            f"stops in {ld['slide_m']:.0f} m" + ("; THE PROP STRIKES" if ld["prop_strike"] else "")
        )
    return out


def card_lines(card: dict) -> list[str]:
    """The flight-test card as text."""
    t, e = card["trim"], card["envelope"]
    lines = [f"{card['model']} flight test (6-DOF, sea level + {card['alt_m']:.0f} m)"]
    lines.append(
        f"  trim      {t['v']:.1f} m/s  alpha {t['alpha_deg']:+.2f} deg"
        f"  elevator {t['elevator_deg']:+.2f} deg  throttle {t['throttle']:.0%}"
        + (f"  ({t['note']})" if t["note"] else "")
    )
    if e.get("v_min") is not None:
        lines.append(
            f"  envelope  {e['v_min']:.1f}-{e['v_max']:.1f} m/s level (stall {e['v_stall']:.1f})  "
            f"endurance {e['v_best_endurance']:.1f}  range {e['v_best_range']:.1f} (L/D {e['best_ld']:.1f})  "
            f"climb {e['max_climb_ms']:.1f} m/s at {e['v_best_climb']:.1f}"
        )
    lines.append("  modes")
    for k, md in card["modes"].items():
        per = f"period {md['period_s']:.2f} s" if md.get("period_s") else "aperiodic"
        th = md.get("t_half_or_t_double")
        tt = f"{'half' if md['stable'] else 'DOUBLE'} {th:.2f} s" if th else ""
        lines.append(f"    {k:13} wn {md['omega_n']:6.2f}  zeta {md['zeta']:+.2f}  {per:16} {tt}")
    lines.append(f"  handling qualities (MIL-F-8785C class I, cat B): worst level {card['worst_level']}")
    for h in card["handling"]:
        val = "-" if h["value"] is None else f"{h['value']:.3g}"
        lvl = f"L{h['level']}" if h["level"] < 4 else "L>3"
        lines.append(
            f"    {lvl if h['rated'] else 'info':4} {h['criterion']:24} {val:>8} {h['unit']:6} {h['rule']}"
        )
    lines.append("  discrete gusts (1 - cos, 12.5 chords; Pratt is plunge-only)")
    for gr in card.get("gusts", []):
        lines.append(
            f"    {gr['u_mps']:4.1f} m/s at {gr['v']:4.1f} m/s   n {gr['n_sim_g']:.2f} g simulated, "
            f"{gr['n_pratt_g']:.2f} g Pratt ({gr['ratio']:.2f}x)  alpha max {gr['max_alpha_deg']:.1f}"
            + ("  STALLED" if gr["stalled"] else "")
        )
    sp = card.get("spin")
    if sp:
        lines.append("  spin entry (full up and rudder 4 s, power off, then hands off)")
        if not sp["rudder"]:
            lines.append("    no rudder: no yaw to start a spin")
        rec = (
            f"flying again {sp['recovered_s']:.1f} s after release"
            if sp["recovered_s"] is not None
            else "NOT RECOVERED in 10 s"
        )
        lines.append(
            f"    {sp['turns']:.2f} turns  yaw {sp['max_yaw_rate_dps']:.0f} deg/s  "
            f"roll {sp['max_roll_rate_dps']:.0f} deg/s  bank {sp['max_bank_deg']:.0f}  "
            f"alpha max {sp['max_alpha_deg']:.0f}  lost {sp['height_lost_m']:.0f} m  {rec}"
        )
    ds = card.get("developed_spin")
    if ds and ds["rudder"]:
        hold = f"{DEVELOPED_HOLD_S:.0f} s"
        if not ds["spinning"]:
            lines.append(f"  developed spin (pro-spin held {hold}): does not spin")
        else:
            lines.append(
                f"  developed spin (pro-spin held {hold}, power off; then opposite rudder, stick forward)"
            )
            turn = "right" if ds["turn_rate_dps"] > 0 else "left"
            lines.append(
                f"    {ds['type']}, turning {turn} {abs(ds['turn_rate_dps']):.0f} deg/s "
                f"({ds['seconds_per_turn']:.2f} s a turn)  alpha {ds['alpha_deg']:.0f}  "
                f"sideslip {ds['beta_deg']:+.0f}  pitch {ds['pitch_deg']:+.0f}  bank {ds['bank_deg']:+.0f}"
            )
            lines.append(
                f"    {ds['v']:.1f} m/s, sinking {ds['sink_mps']:.1f} m/s "
                f"(flat plate {ds['sink_flat_plate_mps']:.1f}, dive {ds['sink_dive_mps']:.1f})"
            )
            rec = (
                f"recovers in {ds['recovered_s']:.1f} s, {ds['recovery_turns']:.2f} turns, "
                f"{ds['recovery_height_m']:.0f} m"
                if ds["recovered_s"] is not None
                else "DOES NOT RECOVER in 10 s"
            )
            lines.append(f"    {rec}")
    gd = card.get("ground")
    if gd:
        fr = gd["free"]
        lines.append(
            f"  ground effect (level at {gd['v']:.1f} m/s; free air alpha {fr['alpha_deg']:.1f}, "
            f"elevator {fr['elevator_deg']:+.1f}; elevator - is trailing edge up)"
        )
        for tr_ in gd["trims"]:
            lines.append(
                f"    CG at {tr_['h_over_b']:.2f} span ({tr_['h_m']:.2f} m)  "
                f"drag {tr_['drag_change']:+.0%}  alpha {tr_['alpha_deg']:.1f}  "
                f"elevator {tr_['elevator_deg']:+.1f}  throttle {tr_['throttle']:.0%}"
            )
        g, f = gd["glide"]["ground"], gd["glide"]["free"]
        verdict = (
            "nose drops near the ground: hold the flare"
            if g["theta_deg"] < f["theta_deg"] - 1.0
            else "the ground cushions it"
            if g["sink_mps"] < f["sink_mps"]
            else "little change"
        )
        lines.append(
            f"    hands-off glide from {gd['glide_from_m']:.0f} m: touchdown sink {g['sink_mps']:.2f} m/s "
            f"(free air {f['sink_mps']:.2f}), pitch {g['theta_deg']:+.1f} deg "
            f"({f['theta_deg']:+.1f}): {verdict}"
        )
        td = g.get("touchdown")
        if td and gd.get("wheels"):
            lines.append(
                f"    hands off it lands on the {' and '.join(td['first'])}: peak {td['peak_g']:.1f} g"
                + ("; the prop strikes: flare it (see the runway)" if td["prop_strike"] else "")
            )
        elif td:
            lines.append(
                f"    belly landing on the {' and '.join(td['first'])}: peak {td['peak_g']:.1f} g, "
                f"slides {td['slide_m']:.0f} m on grass (friction {GROUND_FRICTION}), heading "
                f"{td['heading_change_deg']:+.0f} deg"
                + ("; the prop strikes: fold it or carry spares" if td["prop_strike"] else "")
            )
    lines += runway_lines(card.get("runway"))
    pw = card.get("power")
    if pw:
        props = ", ".join(
            f"{'pusher' if p['pusher'] else 'tractor'} turning {p['turns']}"
            + (f" at y {p['y_m']:+.2f}" if p["y_m"] else "")
            for p in pw["props"]
        )
        lines.append(f"  power effects ({props}, {pw['diameter_m'] * 1000:.0f} mm; against power off)")
        for key, label in (("cruise", "cruise"), ("climb", "full power")):
            r = pw[key]
            lat = (
                f"  aileron {r['aileron_deg']:+.1f}  rudder {r['rudder_deg']:+.1f}"
                + (f"  sideslip {r['beta_deg']:+.1f}" if r["beta_deg"] else "")
                + f"  bank {r['bank_deg']:+.1f}"
                if pw["asymmetric"]
                else ""
            )
            path = f"  climb {r['gamma_deg']:+.1f} deg ({r['gamma_off_deg']:+.1f})" if key == "climb" else ""
            lines.append(
                f"    {label:10} jet +{r['jet_mps']:.1f} m/s, swirl {r['swirl_mps']:.1f}{path}  "
                f"alpha {r['alpha_deg']:.1f} ({r['alpha_off_deg']:.1f})  "
                f"elevator {r['elevator_deg']:+.1f} ({r['elevator_off_deg']:+.1f}){lat}"
                + (f"  ({r['note']})" if r["note"] else "")
            )
        if pw.get("elevator_gain"):
            lines.append(f"    elevator power at full throttle {pw['elevator_gain']:.2f}x idle")
    lines.append("  manoeuvres")
    for k, r in card["runs"].items():
        sm = r["summary"]
        lines.append(
            f"    {k:20} v {sm['min_v']:5.1f}-{sm['max_v']:5.1f}  alpha max {sm['max_alpha_deg']:5.1f}  "
            f"n {sm['min_nz_g']:+.2f}..{sm['max_nz_g']:+.2f} g  bank {sm['max_bank_deg']:4.0f}  "
            f"dh {sm['alt_change_m']:+6.1f} m" + ("  " + "; ".join(r["events"]) if r["events"] else "")
        )
    return lines


# ---------------------------------------------------------------------------- response analysis
def oscillation(
    t: list[float], y: list[float], t_from: float = 0.0, t_to: float | None = None
) -> dict | None:
    """Period and damping ratio of a decaying oscillation in ``y`` (after removing its final
    value), from successive peaks (logarithmic decrement). None if fewer than two peaks."""
    pts = [(ti, yi) for ti, yi in zip(t, y, strict=True) if ti >= t_from and (t_to is None or ti <= t_to)]
    if len(pts) < 5:
        return None
    tail = [p[1] for p in pts[-max(3, len(pts) // 10) :]]
    mean = sum(tail) / len(tail)
    ys = [p[1] - mean for p in pts]
    ts = [p[0] for p in pts]
    peaks = []
    for i in range(1, len(ys) - 1):
        if (
            abs(ys[i]) >= abs(ys[i - 1])
            and abs(ys[i]) > abs(ys[i + 1])
            and (ys[i] > 0) == (ys[i - 1] > 0) == (ys[i + 1] > 0)
        ):
            # parabolic refinement of the extremum
            y0, y1, y2 = ys[i - 1], ys[i], ys[i + 1]
            den = y0 - 2 * y1 + y2
            off = 0.5 * (y0 - y2) / den if den else 0.0
            peaks.append((ts[i] + off * (ts[1] - ts[0]), abs(y1 - 0.25 * (y0 - y2) * off), ys[i] > 0))
    # alternate signs: half periods
    alt = [peaks[0]] if peaks else []
    for pk in peaks[1:]:
        if pk[2] != alt[-1][2]:
            alt.append(pk)
    if len(alt) < 3:
        return None
    half = [(alt[i + 1][0] - alt[i][0]) for i in range(len(alt) - 1)]
    period = 2 * sum(half) / len(half)
    decs = [math.log(alt[i][1] / alt[i + 2][1]) for i in range(len(alt) - 2) if alt[i + 2][1] > 0]
    delta = sum(decs) / len(decs) if decs else 0.0
    zeta = delta / math.sqrt(4 * math.pi**2 + delta * delta)
    return {"period_s": period, "zeta": zeta, "peaks": len(alt)}


def density(alt_m: float) -> float:
    return airfoils.isa_density(alt_m)
