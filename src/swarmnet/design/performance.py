"""Aerodynamic and flight-performance report for a model revision.

Built on the vortex lattice (lift, induced drag, moments, stability) plus per-strip airfoil
data (profile drag, section stall) and the model's mass, battery and propulsion.

What it reports, and how:

* **Stability**: lift slope, neutral point and static margin (Cm_alpha about the centre of
  gravity), dihedral effect Cl_beta and weathercock stability Cn_beta from a sideslip case.
  With a ``[fuselage]``, its destabilising moment is added by Raymer's empirical method
  (Aircraft Design 16.3.8, fig. 16.14), which moves the neutral point forward. The CG range is
  the band of CG stations that gives a static margin from 5 to 15 %.
* **Trim**: the angle where the pitching moment about the centre of gravity is zero
  (including each airfoil's own moment), and the speed that trim lift gives in level flight.
  No elevator: this is where the aircraft flies hands-off as built.
* **Stall**: first-strip stall: the lift coefficient at which any wing strip reaches its
  section maximum. Also where on the span it starts (tip stall is the dangerous kind).
* **Performance** at sea level (or ``alt_m``): power required vs speed, minimum-power and
  best-glide speeds, endurance, range, maximum level speed, climb rate, turn radius, glide.
  Propeller and motor efficiencies are constants (honest limit: real ones vary with speed).
* **Quadplane**: hover power from momentum theory with a figure of merit.

Honest limits: linear aerodynamics (no post-stall), induced drag within about 5 %, the
fuselage only as an empirical pitching moment (none without ``[fuselage]``; its drag is in
``parasite_cda_m2``; the landing gear's comes from its wheels and struts, ``gear_cda_m2``),
no elevator or flap model, no propeller slipstream, still air.
"""

from __future__ import annotations

import math

from . import airfoils, controls, vlm
from .model import Model

G = 9.81
CG_MARGINS = (0.05, 0.15)  # static margin band for the recommended CG range (aft, forward limit)


def fuselage_k(x0: float) -> float:
    """Raymer's empirical fuselage pitching-moment factor K_fus, per degree (fig. 16.14), as
    digitised in FAST-GA. x0: the wing root quarter chord, as a fraction of the fuselage length
    from its nose; the curve covers 0.1 to 0.62."""
    x0 = min(max(x0, 0.1), 0.62)
    return 0.01 - 0.063 * x0 + 0.211 * x0 * x0


def fuselage_cm_alpha(model: Model, s: float, c: float) -> float:
    """Cm_alpha the fuselage adds, per radian (positive: destabilising). 0 without one."""
    f = model.fuselage
    if f is None or f.length <= 0:
        return 0.0
    w = model.wing
    x0 = (w.x + 0.25 * w.root_chord - f.x) / f.length
    return math.degrees(fuselage_k(x0) * f.width**2 * f.length / (c * s))


def _interp(x: float, xs: list[float], ys: list[float]) -> float:
    if x <= xs[0]:
        i = 0
    elif x >= xs[-1]:
        i = len(xs) - 2
    else:
        i = next(k for k in range(len(xs) - 1) if xs[k] <= x <= xs[k + 1])
    t = (x - xs[i]) / (xs[i + 1] - xs[i])
    return ys[i] + t * (ys[i + 1] - ys[i])


def analyse(
    model: Model,
    alt_m: float = 0.0,
    n_span: int = 12,
    n_chord: int = 4,
    *,
    refine: bool = False,
    trimmed: bool = False,
) -> dict:
    """The vortex-lattice and performance report. With ``refine`` the stall angle is the
    interpolated crossing of the first strip's section maximum (not the 0.25 deg step past it)
    and the speeds for least power, best glide and best range are golden-section optima (not
    the 0.5 m/s grid point), so every figure varies smoothly with the design: what a
    gradient-based optimiser (``design/tune.py``) needs.

    With ``trimmed`` the power curve is flown trimmed: at each speed the angle of attack and the
    elevator (elevons, ruddervators) are solved together for the weight's lift and zero pitching
    moment about the CG (airfoil and fuselage moments included), and the drag is that of the
    trimmed circulation: induced from the Trefftz plane, profile strip by strip at each strip's
    own lift, so a tail carrying a download costs what it costs and the CG moves the figures.
    Without it the polar is the one at the stab's set incidence. The stall stays untrimmed in
    both."""
    rho = airfoils.isa_density(alt_m)
    lat = vlm.build(model, n_span, n_chord)
    s, c, b = lat.s_ref, lat.c_ref, lat.b_ref
    mass, cg = model.mass_kg, model.cg_x
    weight = mass * G
    ref = (cg, 0.0, 0.0)
    warnings: list[str] = []

    # ---------------------------------------------------------------- linear derivatives
    c0, c4 = vlm.coefficients(lat, 0.0, 0.0, ref), vlm.coefficients(lat, 4.0, 0.0, ref)
    cl_a = (c4.cl - c0.cl) / math.radians(4)  # per radian
    cm_a_fus = fuselage_cm_alpha(model, s, c)
    cm_a = (c4.cm - c0.cm) / math.radians(4) + cm_a_fus
    x_np = cg - cm_a * c / cl_a
    margin = (x_np - cg) / c
    cg_range = (x_np - CG_MARGINS[1] * c, x_np - CG_MARGINS[0] * c)  # forward, aft
    beta = vlm.coefficients(lat, 2.0, 5.0, ref)
    side_ref = vlm.coefficients(lat, 2.0, 0.0, ref)
    cl_b = (beta.croll - side_ref.croll) / math.radians(5)
    cn_b = (beta.cn - side_ref.cn) / math.radians(5)
    cy_b = (beta.cy - side_ref.cy) / math.radians(5)

    # airfoil moments about each strip's quarter chord (the flat lattice has none)
    cm_foil = sum(st.airfoil.cm0 * st.chord * st.chord * st.width for st in lat.strips if not st.vertical) / (
        s * c
    )

    # ---------------------------------------------------------------- polar over alpha
    gx, gz = lat.unit_solutions["x"], lat.unit_solutions["z"]
    wing_strips = [i for i, st in enumerate(lat.strips) if st.role == "wing"]

    def strip_cls(alpha_deg: float) -> list[float]:
        a = math.radians(alpha_deg)
        gamma = [math.cos(a) * gx[i] + math.sin(a) * gz[i] for i in range(len(gx))]
        return vlm.strip_cl(lat, gamma)

    def stall_ratio(alpha_deg: float, speed: float) -> tuple[float, int]:
        cls = strip_cls(alpha_deg)
        worst, at = -1.0, -1
        for i in wing_strips:
            st = lat.strips[i]
            r = cls[i] / st.airfoil.cl_max_at(airfoils.reynolds(speed, st.chord, rho))
            if r > worst:
                worst, at = r, i
        return worst, at

    # stall: march alpha until the first wing strip reaches its section maximum. Reynolds number
    # depends on speed, which depends on CL: iterate twice from a rough guess.
    v_guess = 12.0
    alpha_stall, stall_strip = 15.0, -1
    for _ in range(3):
        a, r_prev = -2.0, None
        while a < 25.0:
            r, at = stall_ratio(a, v_guess)
            if r >= 1.0:
                break
            r_prev = r
            a += 0.25
        if refine and r_prev is not None:  # where the ratio crosses 1 (Illinois regula falsi)
            lo, hi, f_lo, f_hi, side = a - 0.25, a, r_prev - 1.0, r - 1.0, 0
            for _ in range(40):
                mid = (lo * f_hi - hi * f_lo) / (f_hi - f_lo)
                f_mid = stall_ratio(mid, v_guess)[0] - 1.0
                if abs(f_mid) < 1e-12 or hi - lo < 1e-10:
                    break
                if (f_mid > 0) == (f_hi > 0):
                    hi, f_hi = mid, f_mid
                    if side == 1:
                        f_lo /= 2
                    side = 1
                else:
                    lo, f_lo = mid, f_mid
                    if side == -1:
                        f_hi /= 2
                    side = -1
            a = mid
        alpha_stall, stall_strip = a, at
        cl_max = c0.cl + cl_a * math.radians(alpha_stall)
        v_guess = math.sqrt(2 * weight / (rho * s * max(cl_max, 0.05)))
    cl_max = c0.cl + cl_a * math.radians(alpha_stall)
    v_stall = math.sqrt(2 * weight / (rho * s * cl_max)) if cl_max > 0 else math.inf
    st = lat.strips[stall_strip]
    stall_station = st.station

    alphas = [a / 2 for a in range(-8, int(alpha_stall * 2) + 1)]
    polar = []
    for a in alphas:
        k = vlm.coefficients(lat, a, 0.0, ref)
        polar.append(
            {"alpha": a, "cl": k.cl, "cdi": k.cdi, "cm": k.cm + cm_foil + cm_a_fus * math.radians(a)}
        )
    cls_p = [p["cl"] for p in polar]
    cdi_p = [p["cdi"] for p in polar]

    # ---------------------------------------------------------------- trim
    cm_at = [p["cm"] for p in polar]
    alpha_trim = None
    for i in range(len(polar) - 1):
        if (cm_at[i] >= 0) != (cm_at[i + 1] >= 0):
            t = cm_at[i] / (cm_at[i] - cm_at[i + 1])
            alpha_trim = alphas[i] + t * (alphas[i + 1] - alphas[i])
            break
    cl_trim = c0.cl + cl_a * math.radians(alpha_trim) if alpha_trim is not None else None
    v_trim = math.sqrt(2 * weight / (rho * s * cl_trim)) if cl_trim and cl_trim > 0 else None

    # ---------------------------------------------------------------- drag at a flight speed
    parasite = model.parasite_cda_m2 + model.gear_cda_m2

    # the elevator's circulation per radian, and its lift and moment slopes (controls.py)
    trim_lin = None
    if trimmed:
        dtheta = controls.deflection_angles(model, lat, "elevator")
        if any(dtheta):
            v4 = vlm.freestream(4.0, 0.0)
            rhs = [-vlm._dot(v4, controls._chord_dir(p)) * d for p, d in zip(lat.panels, dtheta, strict=True)]
            dgam = vlm._lu_solve(lat.lu, lat.piv, rhs)
            de = controls.derivatives(model, lat, 4.0, ref)["elevator"]
            trim_lin = (dgam, de["cl"], de["cm"])
    cm0 = c0.cm + cm_foil

    def trim_state(cl: float) -> tuple[float, float, list[float]] | None:
        """(alpha deg, elevator rad, circulation) for lift coefficient ``cl`` at Cm = 0."""
        if trim_lin is None:
            return None
        dgam, cl_d, cm_d = trim_lin
        det = cl_a * cm_d - cl_d * cm_a
        if abs(det) < 1e-12:
            return None
        a = ((cl - c0.cl) * cm_d - cl_d * -cm0) / det
        d = (cl_a * -cm0 - cm_a * (cl - c0.cl)) / det
        gam = [math.cos(a) * gx[i] + math.sin(a) * gz[i] + d * dgam[i] for i in range(len(gx))]
        return math.degrees(a), d, gam

    def drag_coeffs(speed: float) -> tuple[float, float, float, float]:
        """(CL, alpha, CD induced, CD profile + parasite) in level flight at ``speed``."""
        cl = 2 * weight / (rho * speed * speed * s)
        ts = trim_state(cl)
        if ts is not None:
            alpha, _, gam = ts
            cdi = vlm.induced_drag(lat, gam) / (0.5 * s)
            cls = vlm.strip_cl(lat, gam)
        else:
            alpha = math.degrees((cl - c0.cl) / cl_a)
            cdi = _interp(cl, cls_p, cdi_p)
            cls = strip_cls(alpha)
        cdp = 0.0
        for i, strip in enumerate(lat.strips):
            re = airfoils.reynolds(speed, strip.chord, rho)
            cdp += strip.airfoil.cd(cls[i], re) * strip.chord * strip.width
        return cl, alpha, cdi, cdp / s + parasite / s

    prop = model.propulsion
    eta = (prop.prop_efficiency * prop.motor_efficiency) if prop else 0.5
    p_avail = prop.max_power_w * eta if prop else 0.0  # thrust power
    avionics = model.avionics_w
    usable_wh = model.battery.wh * model.battery.usable_fraction if model.battery else 0.0

    def point(v: float, digits: int | None = 2) -> dict:
        cl, alpha, cdi, cdp = drag_coeffs(v)
        cd = cdi + cdp
        d = 0.5 * rho * v * v * s * cd
        p_req = d * v
        return {
            "v": round(v, digits) if digits is not None else v,
            "cl": cl,
            "alpha": alpha,
            "cd": cd,
            "cdi": cdi,
            "cdp": cdp,
            "ld": cl / cd,
            "drag_n": d,
            "p_req_w": p_req,
            "p_elec_w": p_req / eta + avionics,
            "climb_mps": (p_avail - p_req) / weight,
        }

    curve = []
    v = 1.05 * v_stall
    v_top = max(3.5 * v_stall, 30.0)
    while v <= v_top:
        curve.append(point(v))
        v += 0.5

    def best(key, sign: float) -> dict:
        """The grid point that maximises ``sign * key``, or with ``refine`` the golden-section
        optimum within a grid step of it."""
        top = max(curve, key=lambda r: sign * key(r))
        if not refine:
            return top
        lo, hi = max(1.05 * v_stall, top["v"] - 0.5), min(v_top, top["v"] + 0.5)
        g = (math.sqrt(5) - 1) / 2
        a, b = hi - g * (hi - lo), lo + g * (hi - lo)
        fa, fb = sign * key(point(a, None)), sign * key(point(b, None))
        for _ in range(40):
            if fa > fb:
                hi, b, fb = b, a, fa
                a = hi - g * (hi - lo)
                fa = sign * key(point(a, None))
            else:
                lo, a, fa = a, b, fb
                b = lo + g * (hi - lo)
                fb = sign * key(point(b, None))
        return point(0.5 * (lo + hi), None)

    best_glide = best(lambda r: r["ld"], 1.0)
    min_power = best(lambda r: r["p_elec_w"], -1.0)
    # nobody loiters 5 % above stall: endurance is quoted at a safe loiter speed
    if refine:
        loiter = point(max(min_power["v"], 1.25 * v_stall), None)
    else:
        loiter = min(
            (r for r in curve if r["v"] >= max(min_power["v"], 1.25 * v_stall)), key=lambda r: r["v"]
        )
    best_range = best(lambda r: r["v"] / r["p_elec_w"], 1.0)
    flyable = [r for r in curve if r["p_req_w"] <= p_avail]
    v_max = max(r["v"] for r in flyable) if flyable else None
    best_climb = max(curve, key=lambda r: r["climb_mps"])

    def turn(bank_deg: float) -> dict:
        phi = math.radians(bank_deg)
        speed = 1.2 * v_stall / math.sqrt(math.cos(phi))
        return {"bank_deg": bank_deg, "v": speed, "radius_m": speed * speed / (G * math.tan(phi))}

    perf = {
        "v_stall": v_stall,
        "v_min_power": min_power["v"],
        "v_best_glide": best_glide["v"],
        "v_best_range": best_range["v"],
        "v_max_level": v_max,
        "ld_max": best_glide["ld"],
        "sink_mps": best_glide["v"] / best_glide["ld"],
        "v_loiter": loiter["v"],
        "trimmed": trim_lin is not None,
        "elevator_loiter_deg": (
            math.degrees(ts[1]) if (ts := trim_state(loiter["cl"])) is not None else None
        ),
        "p_cruise_w": loiter["p_elec_w"],
        "endurance_min": 60 * usable_wh / loiter["p_elec_w"] if usable_wh else 0.0,
        "range_km": best_range["v"] * usable_wh * 3.6 / best_range["p_elec_w"] if usable_wh else 0.0,
        "climb_mps": best_climb["climb_mps"],
        "v_climb": best_climb["v"],
        "turns": [turn(30), turn(45)],
        "thrust_to_weight": (prop.static_thrust_n / weight) if prop else 0.0,
        "parasite_cda_m2": model.parasite_cda_m2,
        "gear_cda_m2": model.gear_cda_m2,
    }

    hover = None
    if model.lift_rotors:
        lr = model.lift_rotors
        area = lr.count * math.pi * (lr.diameter_m / 2) ** 2
        p_ideal = weight**1.5 / math.sqrt(2 * rho * area)
        p_hover = p_ideal / (lr.figure_of_merit * lr.motor_efficiency) + avionics
        hover = {
            "power_w": p_hover,
            "disk_loading_n_m2": weight / area,
            "endurance_min": 60 * usable_wh / p_hover if usable_wh else 0.0,
            "power_margin": (lr.max_power_w / p_hover) if lr.max_power_w else None,
        }
        if lr.max_power_w and lr.max_power_w < 1.3 * p_hover:
            warnings.append(
                f"lift rotors have {lr.max_power_w:.0f} W for {p_hover:.0f} W hover: "
                "under 30 % margin for control and gusts"
            )

    # ---------------------------------------------------------------- verdicts
    if margin < 0:
        warnings.append(
            f"statically unstable in pitch: neutral point {(cg - x_np) * 1000:.0f} mm ahead of "
            "the centre of gravity. Move weight forward"
        )
    elif margin < 0.05:
        warnings.append(f"static margin {margin:.0%} is thin: twitchy in pitch, sensitive to CG errors")
    elif margin > 0.30:
        warnings.append(f"static margin {margin:.0%} is large: nose-heavy, needs a lot of up elevator")
    if cn_b <= 0:
        warnings.append("no weathercock stability (Cn_beta <= 0): enlarge the fin or move it aft")
    if cl_b >= 0:
        warnings.append("no dihedral effect (Cl_beta >= 0): add dihedral or sweep")
    if alpha_trim is None:
        warnings.append("does not trim between -4 deg and stall: check incidences, airfoil moment and CG")
    elif cl_trim is not None and cl_trim > 0.95 * cl_max:
        warnings.append("trims at or near stall: reduce tail incidence or move the CG aft")
    elif cl_trim is not None and cl_trim <= 0:
        warnings.append("trims at zero or negative lift: it would dive. Increase tail down-load or reflex")
    if lat.strips[stall_strip].role == "wing" and stall_station > 0.7:
        warnings.append(
            f"wing stalls first at {stall_station:.0%} of the half-span (tip stall: risk of a "
            "wing drop). Add washout or less taper"
        )
    if perf["thrust_to_weight"] and perf["thrust_to_weight"] < 0.5 and model.type != "quadplane":
        warnings.append(f"static thrust/weight {perf['thrust_to_weight']:.2f}: hand launch will be hard")
    if v_max is None:
        warnings.append("not enough power for level flight at any speed")

    span_cls = strip_cls(alpha_trim if alpha_trim is not None else 4.0)
    spanwise = [
        {
            "surface": lat.strips[i].surface,
            "y": lat.strips[i].mid[1],
            "z": lat.strips[i].mid[2],
            "station": lat.strips[i].station,
            "chord": lat.strips[i].chord,
            "role": lat.strips[i].role,
            "vertical": lat.strips[i].vertical,  # every strip, in lattice order: panels index into this
            "cl": span_cls[i],
            "cl_max": lat.strips[i].airfoil.cl_max_at(
                airfoils.reynolds(v_trim or v_guess, lat.strips[i].chord, rho)
            ),
        }
        for i in range(len(lat.strips))
    ]

    return {
        "model": {
            "codename": model.codename,
            "name": model.name,
            "revision": model.revision,
            "type": model.type,
        },
        "conditions": {"alt_m": alt_m, "rho": rho},
        "geometry": {
            "s_ref": s,
            "b_ref": b,
            "c_ref": c,
            "aspect_ratio": b * b / s,
            "mass_kg": mass,
            "cg_x": cg,
            "wing_loading_kg_m2": mass / s,
            "panels": len(lat.panels),
            "mac_x": model.wing.mac_x,
            "mac": model.wing.mac,
        },
        "stability": {
            "cl0": c0.cl,
            "cl_alpha": cl_a,
            "cm_alpha": cm_a,
            "cm_airfoils": cm_foil,
            "x_np": x_np,
            "static_margin": margin,
            "cm_alpha_fuselage": cm_a_fus,
            "cg_range": list(cg_range),
            "cg_range_margins": list(CG_MARGINS),
            "cl_beta": cl_b,
            "cn_beta": cn_b,
            "cy_beta": cy_b,
        },
        "trim": {"alpha_deg": alpha_trim, "cl": cl_trim, "v": v_trim},
        "stall": {
            "cl_max": cl_max,
            "alpha_deg": alpha_stall,
            "surface": st.surface,
            "station": stall_station,
        },
        "performance": perf,
        "hover": hover,
        "polar": polar,
        "curve": curve,
        "spanwise": spanwise,
        "panels": [{"corners": [list(p) for p in pan.corners], "strip": pan.strip} for pan in lat.panels],
        "warnings": warnings,
    }


def summary_lines(report: dict) -> list[str]:
    """The report's headline numbers as short text lines (for the CLI)."""
    g, st, tr, sl, p = (report[k] for k in ("geometry", "stability", "trim", "stall", "performance"))
    lines = [
        f"{report['model']['name']} ({report['model']['codename']} rev {report['model']['revision']})",
        f"  mass {g['mass_kg']:.2f} kg, wing {g['s_ref']:.3f} m2, span {g['b_ref']:.2f} m, "
        f"AR {g['aspect_ratio']:.1f}, loading {g['wing_loading_kg_m2']:.1f} kg/m2",
        f"  CL_alpha {st['cl_alpha']:.2f}/rad, static margin {st['static_margin']:.1%}, "
        f"Cn_beta {st['cn_beta']:+.3f}, Cl_beta {st['cl_beta']:+.3f}",
        f"  CG {g['cg_x'] * 1000:.0f} mm, neutral point {st['x_np'] * 1000:.0f} mm; balance between "
        f"{st['cg_range'][0] * 1000:.0f} and {st['cg_range'][1] * 1000:.0f} mm "
        f"({st['cg_range_margins'][1]:.0%} to {st['cg_range_margins'][0]:.0%} margin)"
        + ("" if st["cm_alpha_fuselage"] else ", no [fuselage]: body moment not counted"),
        f"  stall {p['v_stall']:.1f} m/s (CLmax {sl['cl_max']:.2f}), trim "
        + (f"{tr['v']:.1f} m/s at {tr['alpha_deg']:.1f} deg" if tr["v"] else "none"),
        f"  best glide L/D {p['ld_max']:.1f} at {p['v_best_glide']:.1f} m/s, "
        f"loiter {p['p_cruise_w']:.0f} W at {p['v_loiter']:.1f} m/s",
        f"  endurance {p['endurance_min']:.0f} min, range {p['range_km']:.1f} km, max level "
        + (f"{p['v_max_level']:.1f} m/s" if p["v_max_level"] else "n/a"),
    ]
    if p.get("trimmed"):
        lines.append(
            f"  flown trimmed: elevator {p['elevator_loiter_deg']:+.1f} deg at loiter (+ trailing edge down)"
        )
    if p.get("gear_cda_m2"):
        lines.append(
            f"  drag area: body {p['parasite_cda_m2'] * 1e4:.0f} cm2 + landing gear "
            f"{p['gear_cda_m2'] * 1e4:.0f} cm2 (wheels and struts, unfaired)"
        )
    if report["hover"]:
        h = report["hover"]
        lines.append(f"  hover {h['power_w']:.0f} W, {h['endurance_min']:.1f} min on the battery")
    lines += [f"  ! {w}" for w in report["warnings"]]
    return lines
