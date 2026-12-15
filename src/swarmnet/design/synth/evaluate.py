"""One design point: geometry -> aerodynamics -> balance -> trim -> mass -> performance.

This is the function the optimizer minimises. It uses the same vortex lattice as
``performance.analyse`` (on a coarse mesh, a few milliseconds a call) so the optimizer and the
full report see the same physics; ``verify`` re-runs the winner on the fine mesh.

Steps, in order:

1. **Planform** from the design variables (``families.surfaces``), wing root at x = 0.
2. **Lattice** at two values of the trim knob (tail incidence or washout): lift slope,
   neutral point, and every derivative of CL and Cm with respect to angle of attack and knob.
   Everything is linear in both (small-angle VLM), so two solves give the exact linear model.
3. **Balance**: the centre of gravity is put at ``neutral point - static margin x MAC`` (the
   family's target) by sliding the wing along the body (tube families) or by placing the
   battery (tailless, canard). Where that lands is a constraint: it has to fit the body.
4. **Mass** from ``mass`` (structure, motor sized for climb and hand launch, battery from its
   Wh) and **performance** (power required vs speed, loiter, best range) in a fixed point:
   heavier needs more spar and motor, which is heavier.
5. **Trim**: solve CL(alpha, knob) = CL needed at the operating speed and Cm_cg = 0 together.
   Rebuild the lattice at the trim knob for the trimmed induced drag and stall.
6. **Stall**: first wing strip to reach its section maximum (Reynolds-corrected), as in
   ``analyse``. **Lateral**: Cn_beta and Cl_beta from a 5 deg sideslip case about the CG.

Returns objective, constraints (``g <= 0`` is satisfied, scaled so 1 is "a lot") and every
number a designer wants to see.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field

from .. import airfoils, vlm
from ..model import Battery, Component, Fuselage, MassItem, Model, Propulsion
from ..performance import G, fuselage_k
from . import mass as mm
from .families import Family, shifted, surfaces, wing_of
from .mission import Mission

ETA_PROP, ETA_MOTOR = 0.65, 0.85
FIGURE_OF_MERIT = 0.6  # static propeller
USABLE = 0.85  # battery depth of discharge
LAUNCH_TW = 0.55  # static thrust / weight for a hand or bungee launch
MISC_CDA = 0.0015  # antennas, servo horns, seams, cooling: m^2
LOITER_STALL_MARGIN = 1.3  # nobody loiters closer to stall than this
MIN_TIP_CHORD = 0.05  # m: buildable, and Reynolds number
CANARD_STALL_MARGIN = math.radians(1.5)  # canard stalls at least this far below the wing
TRIM_PASSES = 12  # trim <-> stall <-> operating point; converges in 3-6
SOFT_STALL = 0.002  # rad: at most ~0.3 deg (conservative) below the hard first-strip stall

SENSORS = (  # the avionics lump, split so check_model sees the core's sensors
    ("fc", "flight controller", 0.25, ("imu", "baro", "compass")),
    ("gnss", "GNSS receiver", 0.15, ("gnss", "compass")),
    ("mesh", "mesh radio", 0.20, ("radio.mesh",)),
    ("downcam", "downward camera", 0.15, ("camera.down",)),
    ("companion", "companion computer", 0.25, ("compute",)),
)


@dataclass
class Result:
    family: str
    airfoil: str
    x: dict[str, float]
    objective: float
    constraints: dict[str, float]  # name -> g (<= 0 satisfied)
    metrics: dict[str, float] = field(default_factory=dict)
    model: Model | None = None
    ok: bool = True  # False: the geometry itself failed (singular lattice, no lift)
    error: str = ""

    @property
    def violation(self) -> float:
        return max([0.0] + [g for g in self.constraints.values()])


def _cf_turbulent(re: float) -> float:
    return 0.455 / (math.log10(max(re, 1e4)) ** 2.58)


def body_cda(length: float, diameter: float, v: float, rho: float) -> float:
    """Drag area of a body of revolution: turbulent skin friction x Raymer form factor."""
    if length <= 0:
        return 0.0
    f = length / diameter
    ff = 1 + 60 / f**3 + f / 400
    return _cf_turbulent(airfoils.reynolds(v, length, rho)) * ff * 0.8 * math.pi * diameter * length


def _golden(fn, lo: float, hi: float, iters: int = 45) -> float:
    """Argmin of a unimodal function on [lo, hi]."""
    r = (math.sqrt(5) - 1) / 2
    a, b = lo, hi
    c, d = b - r * (b - a), a + r * (b - a)
    fc, fd = fn(c), fn(d)
    for _ in range(iters):
        if fc < fd:
            b, d, fd = d, c, fc
            c = b - r * (b - a)
            fc = fn(c)
        else:
            a, c, fc = c, d, fd
            d = a + r * (b - a)
            fd = fn(d)
    return (a + b) / 2


def _lattice(surfs, family: Family) -> vlm.Lattice:
    return vlm.build(Model("synth", "SYN", family.model_type, 1, surfs), *family.mesh)


def _polar(lat: vlm.Lattice, alpha_deg: float) -> tuple[float, float, float]:
    """Induced-drag polar CDi = c0 + c1 CL + c2 CL^2 through three angles around ``alpha_deg``.
    A twisted or trimmed aircraft has its minimum induced drag away from CL = 0, so the plain
    CL^2 / (pi AR e) form would be wrong for it."""
    pts = [vlm.coefficients(lat, alpha_deg + d, 0, (0, 0, 0)) for d in (-3.0, 0.0, 3.0)]
    (x0, y0), (x1, y1), (x2, y2) = ((p.cl, p.cdi) for p in pts)
    d01, d12 = (y1 - y0) / (x1 - x0), (y2 - y1) / (x2 - x1)
    c2 = (d12 - d01) / (x2 - x0)
    c1 = d01 - c2 * (x0 + x1)
    return (y0 - c1 * x0 - c2 * x0 * x0, c1, c2)


def _cdi(p: tuple[float, float, float], cl: float) -> float:
    return max(0.0, p[0] + p[1] * cl + p[2] * cl * cl)


class _Lin:
    """CL and Cm (about the wing root LE) as linear functions of alpha (rad) and knob (deg)."""

    def __init__(self, lat0: vlm.Lattice, lat1: vlm.Lattice, dk: float):
        o = (0.0, 0.0, 0.0)
        a0, a4, b0 = (
            vlm.coefficients(lat0, 0, 0, o),
            vlm.coefficients(lat0, 4, 0, o),
            vlm.coefficients(lat1, 0, 0, o),
        )
        r4 = math.radians(4)
        self.cl0, self.cm0 = a0.cl, a0.cm
        self.cl_a, self.cm_a = (a4.cl - a0.cl) / r4, (a4.cm - a0.cm) / r4
        self.cl_k, self.cm_k = (b0.cl - a0.cl) / dk, (b0.cm - a0.cm) / dk
        self.c = lat0.c_ref


def _cm_foil(lat: vlm.Lattice) -> float:
    return sum(st.airfoil.cm0 * st.chord * st.chord * st.width for st in lat.strips if not st.vertical) / (
        lat.s_ref * lat.c_ref
    )


def _stall(lat: vlm.Lattice, v_guess: float, rho: float, role: str = "wing") -> tuple[float, float]:
    """(alpha at the first stall of a ``role`` strip [rad], its spanwise station) by linear
    extrapolation of every strip's lift from two angles; Reynolds number at ``v_guess``."""
    gx, gz = lat.unit_solutions["x"], lat.unit_solutions["z"]
    a1 = math.radians(5)
    cl0 = vlm.strip_cl(lat, gx)
    cl1 = vlm.strip_cl(lat, [math.cos(a1) * gx[i] + math.sin(a1) * gz[i] for i in range(len(gx))])
    alphas, stations = [], []
    for i, st in enumerate(lat.strips):
        if st.role != role:
            continue
        slope = (cl1[i] - cl0[i]) / a1
        if slope <= 0:
            continue
        alphas.append((st.airfoil.cl_max_at(airfoils.reynolds(v_guess, st.chord, rho)) - cl0[i]) / slope)
        stations.append(st.station)
    # smooth minimum (log-sum-exp, width SOFT_STALL rad): the first strip to stall changes with the
    # planform, and a hard min would put kinks in the objective that derivatives cannot see
    lo = min(alphas)
    w = [math.exp(-(a - lo) / SOFT_STALL) for a in alphas]
    soft = lo - SOFT_STALL * math.log(sum(w))
    station = sum(wi * st for wi, st in zip(w, stations, strict=True)) / sum(w)
    return soft, station


def evaluate(
    family: Family, u: list[float], mission: Mission, airfoil: str, build_model: bool = False
) -> Result:
    x = {v.name: v.value(ui) for v, ui in zip(family.variables, u, strict=True)}
    try:
        return _evaluate(family, x, mission, airfoil, build_model)
    except (ValueError, ZeroDivisionError, OverflowError) as e:
        return Result(family.name, airfoil, x, math.inf, {"geometry": 10.0}, ok=False, error=str(e))


def _evaluate(family: Family, x: dict, mission: Mission, airfoil: str, build_model: bool) -> Result:
    foil = airfoils.get(airfoil)
    rho = airfoils.isa_density(mission.alt_m)
    wing = wing_of(x, x.get("sweep", 0.0), foil.thickness)
    s, b, c = wing.area, wing.span, wing.mac
    k_lo, k_hi = family.knob_bounds
    k0 = 0.5 * (k_lo + k_hi)
    dk = 2.0
    surfs0, lay = surfaces(family, x, k0, airfoil, foil.thickness)
    surfs1, _ = surfaces(family, x, k0 + dk, airfoil, foil.thickness)
    lat0, lat1 = _lattice(surfs0, family), _lattice(surfs1, family)
    lin = _Lin(lat0, lat1, dk)
    if lin.cl_a <= 0.5:
        raise ValueError("no lift slope")
    cm_foil = _cm_foil(lat0)
    np_wing = -lin.cm_a * c / lin.cl_a  # neutral point, surfaces alone, from the root LE
    tube = family.name in ("conventional", "twin_boom")
    has_body = family.name in ("conventional", "twin_boom", "canard")

    n_servos = 2 + sum(
        len(sg.controls) * (2 if sg.mirror and sg.role != "fin" else 1) for sg in surfs0 if sg.role != "wing"
    )

    # ------------------------------------------------------------ fixed point: mass, balance, performance
    m = max(0.5, 3 * mission.payload_kg + 0.6)
    wh = x["battery_wh"]
    m_bat = mm.battery_kg(wh, mission.battery_wh_per_kg)
    k_ind = _polar(lat0, 4.0)
    a_st, _ = _stall(lat0, 10.0, rho)
    cl_max = lin.cl0 + lin.cl_a * a_st
    x_w = 0.3
    cm_a_fus = 0.0
    state: dict = {}
    prev = (math.inf, math.inf)
    for it in range(120):
        w_n = m * G
        bay_l, bay_d = mm.bay_size(mission.payload_kg, m_bat, mission.avionics_kg)
        # ---- body and balance
        if tube or family.name == "canard":
            if family.name == "canard":
                x_w = 0.05 - lay["x_nose_surface"]
            fus_len = (
                x_w + lay["x_tail_end"] if family.name == "conventional" else x_w + wing.root_chord + 0.05
            )
            if family.name == "twin_boom":
                fus_len = max(bay_l + 0.1, x_w + wing.root_chord + 0.02)
            fus_len = max(fus_len, bay_l + 0.08)
            x0 = (x_w + 0.25 * wing.root_chord) / fus_len
            cm_a_fus = math.degrees(fuselage_k(x0) * bay_d**2 * fus_len / (c * s))
        else:
            fus_len = bay_l
            cm_a_fus = 0.0
        x_np = np_wing - cm_a_fus * c / lin.cl_a  # relative to the wing root LE
        x_cg = x_np - family.static_margin * c  # target, relative to the wing root LE

        # ---- performance at this weight
        cda = MISC_CDA
        perf = _performance(
            family, wing, surfs0, w_n, rho, cl_max, k_ind, mission, fus_len, bay_d, lay, cda, wh
        )
        p_max = perf["p_max_w"]
        # ---- masses: (name, kg, x, attached to the wing group?)
        items: list[tuple[str, float, float, bool]] = [
            ("wing (skin, ribs)", mm.wing_kg(s, mission.material), wing.mac_x + 0.42 * c, True),
            (
                "wing spar",
                mm.spar_kg(w_n, b, wing.root_chord, foil.thickness, mission.load_factor),
                wing.quarter_mac,
                True,
            ),
            ("servos and wiring", mm.SERVO_KG * n_servos + 0.02, 0.5 * wing.root_chord, True),
        ]
        for sg in surfs0:
            if sg.role != "wing":
                items.append(
                    (f"{sg.name}", mm.tail_kg(sg.area, mission.material), sg.mac_x + 0.4 * sg.mac, True)
                )
        motor = mm.motor_kg(p_max)
        if family.name == "conventional":
            items.append(("motor, ESC, propeller", motor, 0.03, False))
        elif family.name == "canard":
            items.append(("motor, ESC, propeller", motor, wing.root_chord + 0.05, True))
        else:
            items.append(("motor, ESC, propeller", motor, wing.root_chord + 0.03, True))
        if has_body:
            items.append(("fuselage", mm.fuselage_kg(fus_len, bay_d, mission.material), None, False))  # type: ignore[arg-type]
        else:
            items.append(
                (
                    "centre pod",
                    mm.fuselage_kg(fus_len, bay_d, mission.material) * 0.6,
                    0.3 * wing.root_chord,
                    True,
                )
            )
        if family.name == "twin_boom":
            boom_len = lay["x_tail_end"] - 0.3 * wing.root_chord
            items.append(
                ("tail booms", 2 * mm.BOOM_KG_PER_M * boom_len, 0.3 * wing.root_chord + boom_len / 2, True)
            )
        m_new = sum(i[1] for i in items) + m_bat + mission.payload_kg + mission.avionics_kg

        # ---- place things so the CG lands on x_cg (absolute frame: nose at 0, or wing root LE at 0)
        bay0 = 0.05 if family.name != "canard" else 0.08
        if tube:
            fixed = [
                ("payload", mission.payload_kg, bay0 + 0.5 * bay_l),
                ("avionics", mission.avionics_kg, bay0 + 0.3 * bay_l),
                ("battery", m_bat, bay0 + 0.45 * bay_l),
            ]
            mb = sum(i[1] for i in fixed) + sum(i[1] for i in items if not i[3] and i[2] is not None)
            mom_b = sum(i[1] * i[2] for i in fixed) + sum(
                i[1] * i[2] for i in items if not i[3] and i[2] is not None
            )
            mg = sum(i[1] for i in items if i[3])
            mom_g = sum(i[1] * i[2] for i in items if i[3])
            m_f = next(i[1] for i in items if i[0] == "fuselage")
            # fuselage CG at 45 % of its length; its length grows with x_w for the conventional tube
            grow = 1.0 if family.name == "conventional" else 0.0
            const_len = lay["x_tail_end"] if family.name == "conventional" else fus_len
            total = mb + mg + m_f
            # total * (x_w + x_cg) = mom_b + mom_g + mg x_w + m_f 0.45 (grow x_w + const_len)
            x_w_new = (mom_b + mom_g + 0.45 * m_f * const_len - total * x_cg) / (
                total - mg - 0.45 * m_f * grow
            )
            x_w = x_w_new
            bat_x = bay0 + 0.45 * bay_l
            layout_g = [(0.10 - x_w) / c]  # the wing may not sit ahead of the nose
            placed = fixed + [
                (n, k, (xx if not att else xx + x_w) if xx is not None else 0.45 * fus_len)
                for n, k, xx, att in items
            ]
        else:
            # battery slides; everything else is fixed. Canard: absolute frame from the nose.
            off = x_w if family.name == "canard" else 0.0
            pay_x = (bay0 + 0.5 * bay_l) if family.name == "canard" else 0.35 * wing.root_chord
            av_x = (bay0 + 0.25 * bay_l) if family.name == "canard" else 0.20 * wing.root_chord
            others = [("payload", mission.payload_kg, pay_x), ("avionics", mission.avionics_kg, av_x)]
            others += [(n, k, (xx + off) if xx is not None else 0.45 * fus_len) for n, k, xx, att in items]
            mo = sum(i[1] for i in others)
            mom = sum(i[1] * i[2] for i in others)
            bat_x = ((mo + m_bat) * (x_cg + off) - mom) / m_bat
            if family.name == "canard":
                lo, hi = bay0, x_w + 0.8 * wing.root_chord
            else:
                lo, hi = -0.35 * wing.root_chord, 0.75 * wing.root_chord
            layout_g = [(lo - bat_x) / c, (bat_x - hi) / c]
            placed = others + [("battery", m_bat, bat_x)]
        state = dict(
            items=items,
            placed=placed,
            perf=perf,
            x_np=x_np,
            x_cg=x_cg,
            fus_len=fus_len,
            bay_d=bay_d,
            layout_g=layout_g,
            cm_a_fus=cm_a_fus,
            bat_x=bat_x,
            motor=motor,
            x_w=x_w if has_body else 0.0,
        )
        m = m_new
        cur = (m, state["x_w"] + state["bat_x"])
        if it > 4 and abs(cur[0] - prev[0]) < 1e-12 and abs(cur[1] - prev[1]) < 1e-12:
            break
        prev = cur

    perf = state["perf"]
    w_n = m * G
    x_cg, x_np = state["x_cg"], state["x_np"]

    # ------------------------------------------------------------------ trim at the operating CL
    def trim(cl_t: float) -> tuple[float, float]:
        cma = lin.cm_a + state["cm_a_fus"]  # per rad, about the root LE
        # CL = cl0 + cl_a a + cl_k d ;  Cm_cg = cm0 + cm_foil + cma a + cm_k d + CL x_cg / c = 0
        a11, a12, r1 = lin.cl_a, lin.cl_k, cl_t - lin.cl0
        a21 = cma + lin.cl_a * x_cg / c
        a22 = lin.cm_k + lin.cl_k * x_cg / c
        r2 = -(lin.cm0 + cm_foil + lin.cl0 * x_cg / c)
        det = a11 * a22 - a12 * a21
        if abs(det) < 1e-12:
            raise ValueError("pitch trim is singular")
        alpha = (r1 * a22 - a12 * r2) / det
        dk_ = (a11 * r2 - a21 * r1) / det
        return alpha, k0 + dk_

    # trim, stall and the operating point depend on each other (the stall is taken on the
    # trimmed lattice, the operating speed on the stall): iterate them to a consistent knob,
    # so the model written out is trimmed at the speed the metrics report
    alpha_t, knob = trim(perf["cl_op"])
    v_s = perf["v_stall"]
    a_canard = a_wing = 0.0
    prev: tuple[float, float] | None = None
    for _ in range(TRIM_PASSES):
        surfs_t, _ = surfaces(family, x, knob, airfoil, foil.thickness)
        lat_t = _lattice(surfs_t, family)
        k_ind = _polar(lat_t, math.degrees(alpha_t))
        cl0_t = vlm.coefficients(lat_t, 0, 0, (0, 0, 0)).cl
        for _ in range(30):  # stall depends on Reynolds, so on v_s: converge it on this lattice
            v_s_used = v_s
            a_st, station = _stall(lat_t, v_s, rho)
            if family.name == "canard":
                # the foreplane must stall first, so the nose drops before the wing can stall: the
                # aircraft's usable CLmax is where the canard stalls (the canard's price)
                a_wing, a_canard = a_st, _stall(lat_t, v_s, rho, role="htail")[0]
                a_st = min(a_st, a_canard)
            cl_max = cl0_t + lin.cl_a * a_st
            v_s = math.sqrt(2 * w_n / (rho * s * max(cl_max, 0.05)))
            if abs(v_s - v_s_used) < 1e-12 * v_s:
                break
        perf = _performance(
            family,
            wing,
            surfs0,
            w_n,
            rho,
            cl_max,
            k_ind,
            mission,
            state["fus_len"],
            state["bay_d"],
            lay,
            MISC_CDA,
            wh,
        )
        knob_used = knob
        alpha_t, knob = trim(perf["cl_op"])
        if abs(knob - knob_used) < 1e-10:
            break
        # secant on h(k) = g(k) - k, where g is one trim-stall-performance pass: the map is
        # nearly linear, so this takes 2-3 passes where plain substitution takes 5-6
        h = knob - knob_used
        if prev is not None and abs(h - prev[1]) > 1e-14:
            step = -h * (knob_used - prev[0]) / (h - prev[1])
            prev = (knob_used, h)
            knob = knob_used + step  # alpha_t (it only centres the polar fit) is the last trim's
        else:
            prev = (knob_used, h)
    if abs(knob - knob_used) > 1e-6:
        raise ValueError("trim, stall and operating speed do not converge together")
    if knob != knob_used:  # rebuild exactly at the final knob (a change below 1e-6 deg)
        surfs_t, _ = surfaces(family, x, knob, airfoil, foil.thickness)
        lat_t = _lattice(surfs_t, family)

    # ------------------------------------------------------------------ lateral-directional, about the CG
    ref = (x_cg, 0.0, 0.0)
    a_deg = math.degrees(alpha_t)
    s0, s5 = vlm.coefficients(lat_t, a_deg, 0.0, ref), vlm.coefficients(lat_t, a_deg, 5.0, ref)
    cn_b = (s5.cn - s0.cn) / math.radians(5)
    cl_b = (s5.croll - s0.croll) / math.radians(5)

    # ------------------------------------------------------------------ objective and constraints
    k_lo, k_hi = family.knob_bounds
    span_k = k_hi - k_lo
    g: dict[str, float] = {}
    if mission.endurance_min > 0:
        g["endurance"] = (mission.endurance_min - perf["endurance_min"]) / mission.endurance_min
    if mission.range_km > 0:
        g["range"] = (mission.range_km - perf["range_km"]) / mission.range_km
    g["stall_speed"] = (perf["v_stall"] - mission.v_stall_max_mps) / mission.v_stall_max_mps
    if mission.v_cruise_mps > 0:
        g["cruise_above_stall"] = (
            LOITER_STALL_MARGIN * perf["v_stall"] - mission.v_cruise_mps
        ) / mission.v_cruise_mps
    g["trim_knob_high"] = (knob - k_hi) / span_k
    g["trim_knob_low"] = (k_lo - knob) / span_k
    g["trim_alpha"] = (math.degrees(alpha_t) - family.alpha_max) / family.alpha_max
    g["weathercock"] = (family.cn_beta_min - cn_b) / family.cn_beta_min
    g["dihedral_effect"] = (cl_b - family.cl_beta_max) / abs(family.cl_beta_max)
    g["tip_chord"] = (MIN_TIP_CHORD - wing.tip_chord) / MIN_TIP_CHORD
    for i, v in enumerate(state["layout_g"]):
        g[f"balance_fits_{i}"] = v
    if family.name == "flying_wing" or family.name == "delta":
        g["tip_stall"] = (station - 0.85) / 0.15  # stall must start inboard of 85 % half-span
    if family.name == "canard":
        g["canard_stalls_first"] = (a_canard + CANARD_STALL_MARGIN - a_wing) / CANARD_STALL_MARGIN
    if mission.max_mass_kg > 0:
        g["max_mass"] = (m - mission.max_mass_kg) / mission.max_mass_kg

    if mission.objective == "min_mass":
        obj = m
    elif mission.objective == "min_power":
        obj = perf["p_op_w"]
    else:
        obj = -perf["endurance_min"]

    metrics = {
        "mass_kg": m,
        "battery_wh": x["battery_wh"],
        "battery_kg": m_bat,
        "wing_area_m2": s,
        "span_m": b,
        "aspect_ratio": b * b / s,
        "root_chord_m": wing.root_chord,
        "tip_chord_m": wing.tip_chord,
        "mac_m": c,
        "wing_loading_kg_m2": m / s,
        "cl_alpha": lin.cl_a,
        "x_np_m": x_np + state["x_w"],
        "x_cg_m": x_cg + state["x_w"],
        "static_margin": (x_np - x_cg) / c,
        "trim_knob_deg": knob,
        "trim_alpha_deg": math.degrees(alpha_t),
        "span_efficiency": perf["cl_op"] ** 2
        / (math.pi * (b * b / s) * max(_cdi(k_ind, perf["cl_op"]), 1e-9)),
        "cl_max": cl_max,
        "stall_station": station,
        "cn_beta": cn_b,
        "cl_beta": cl_b,
        "x_wing_m": state["x_w"],
        "battery_x_m": state["bat_x"],
        "fuselage_length_m": state["fus_len"],
        **{k: v for k, v in perf.items() if isinstance(v, float)},
    }
    res = Result(family.name, airfoil, x, obj, g, metrics)
    if build_model:
        res.model = _model(family, x, mission, surfs_t, state, perf, m_bat, airfoil, knob)
    return res


def _performance(
    family, wing, surfs, w_n, rho, cl_max, k_ind, mission, fus_len, bay_d, lay, misc, wh
) -> dict:
    s = wing.area
    eta = ETA_PROP * ETA_MOTOR
    v_s = math.sqrt(2 * w_n / (rho * s * max(cl_max, 0.05)))

    def cda_body(v: float) -> float:
        d = misc + body_cda(fus_len, bay_d, v, rho) * (
            1.0 if family.name in ("conventional", "twin_boom", "canard") else 0.6
        )
        if family.name == "twin_boom":
            d += 2 * body_cda(lay["x_tail_end"] - 0.3 * wing.root_chord, 0.02, v, rho)
        return d

    def cd(v: float) -> tuple[float, float]:
        cl = 2 * w_n / (rho * v * v * s)
        prof = 0.0
        for sg in surfs:
            re = airfoils.reynolds(v, sg.mac, rho)
            cl_s = cl if sg.role == "wing" else 0.0
            prof += airfoils.get(sg.airfoil).cd(cl_s, re) * sg.area
        return cl, prof / s + cda_body(v) / s + _cdi(k_ind, cl)

    def p_elec(v: float) -> float:
        _, cdv = cd(v)
        return 0.5 * rho * v**3 * s * cdv / eta + mission.avionics_w

    v_lo = LOITER_STALL_MARGIN * v_s
    v_mp = _golden(p_elec, v_lo, 6 * v_s)
    v_br = _golden(lambda v: p_elec(v) / v, v_lo, 8 * v_s)
    v_op = mission.v_cruise_mps if mission.v_cruise_mps > 0 else v_mp
    cl_op, cd_op = cd(v_op)
    p_op = p_elec(v_op)
    p_br = p_elec(v_br)
    usable_wh = USABLE * wh
    # motor: sustained climb at 1.4 Vs, or a hand launch at LAUNCH_TW static thrust, +20 %
    v_y = 1.4 * v_s
    _, cd_y = cd(v_y)
    p_climb = (0.5 * rho * v_y**3 * s * cd_y + w_n * mission.climb_mps) / eta + mission.avionics_w
    d_prop = min(0.6, max(0.15, 0.08 * w_n**0.4))
    a_prop = math.pi * d_prop**2 / 4
    t_launch = LAUNCH_TW * w_n
    p_launch = t_launch**1.5 / math.sqrt(2 * rho * a_prop) / (FIGURE_OF_MERIT * ETA_MOTOR)
    p_max = 1.2 * 0.5 * (p_climb + p_launch + math.sqrt((p_climb - p_launch) ** 2 + 1.0))  # smooth max
    t_static = (p_max * ETA_MOTOR * FIGURE_OF_MERIT) ** (2 / 3) * (2 * rho * a_prop) ** (1 / 3)
    return {
        "v_stall": v_s,
        "v_min_power": v_mp,
        "v_best_range": v_br,
        "v_op": v_op,
        "cl_op": cl_op,
        "cd_op": cd_op,
        "ld_op": cl_op / cd_op,
        "p_op_w": p_op,
        "p_max_w": p_max,
        "static_thrust_n": t_static,
        "prop_diameter_m": d_prop,
        "endurance_min": 60 * usable_wh / p_op,
        "range_km": v_br * usable_wh * 3.6 / p_br,
    }


def _model(family, x, mission, surfs, state, perf, m_bat, airfoil, knob) -> Model:
    x_w = state["x_w"]
    abs_surfs = shifted(surfs, x_w) if x_w else surfs
    masses = []
    for n, k, xx in state["placed"]:
        if n in ("battery", "avionics"):
            continue
        masses.append(MassItem(n, round(k, 4), round(xx, 4)))
    av_x = next(xx for n, _, xx in state["placed"] if n == "avionics")
    comps = tuple(
        Component(cid, name, round(frac * mission.avionics_kg, 4), round(av_x, 4), provides)
        for cid, name, frac, provides in SENSORS
    )
    fus = None
    if family.name in ("conventional", "twin_boom", "canard"):
        fus = Fuselage(round(state["fus_len"], 4), round(state["bay_d"], 4), 0.0)
    cda = MISC_CDA + body_cda(
        state["fus_len"], state["bay_d"], perf["v_op"], airfoils.isa_density(mission.alt_m)
    ) * (1.0 if fus else 0.6)
    return Model(
        name=f"Synthesised {family.name.replace('_', ' ')}",
        codename="SYN",
        type=family.model_type,
        revision=1,
        surfaces=abs_surfs,
        masses=tuple(masses),
        components=comps,
        propulsion=Propulsion(
            round(perf["p_max_w"], 1),
            round(perf["static_thrust_n"], 2),
            ETA_PROP,
            ETA_MOTOR,
            motor=f"{perf['p_max_w']:.0f} W class",
            prop=f"{perf['prop_diameter_m'] * 39.37:.0f} in",
        ),
        battery=Battery(
            round(x["battery_wh"], 2),
            round(m_bat, 4),
            round(state["bat_x"], 4),
            USABLE,
            name=f"{x['battery_wh']:.0f} Wh pack",
        ),
        fuselage=fus,
        parasite_cda_m2=round(cda, 5),
        avionics_w=mission.avionics_w,
        notes=f"Synthesised by swarmnet.design.synth: family {family.name}, airfoil {airfoil}, "
        f"objective {mission.objective}. Trim knob {family.knob} = {knob:.2f} deg.",
    )
