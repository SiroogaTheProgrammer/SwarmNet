"""Wing loads from the vortex lattice: shear, bending and torsion along the span, and the spar
the 3D model draws checked against them.

The lift on each strip of the right wing half comes from the lattice at the load case's angle
of attack, so taper, twist, sweep, outer panels and the tail's trim load shape it (an elliptic
wing gives the textbook root moment ``n W b / (3 pi)``; a rectangular one puts more outboard,
``tests/test_loads.py``). The cases are a symmetric pull-up at the manoeuvring speed (trimmed
by the elevator), a push-over at the cruise speed (-0.4 n, CS-23 normal category), and the
CS-23 50 ft/s gusts at the cruise speed (Pratt's alleviation, elevator held), each capped by
the stall the wing reaches first (the negative one at 0.6 of the positive CLmax).

The spar is the one ``geometry.structure_parts`` puts in the 3D model: two carbon caps of the
drawn width and ``CAP_THICKNESS`` at ``SPAR_X`` of the chord, as deep as the section there.
Their stress is ``M / (A_cap h)`` and the bending stiffness ``E A_cap h^2 / 2``, so the margin
and the tip deflection follow at every station (a tapered spar can peak outboard).

The wing's own mass (the mass items named "wing...") relieves it: n g times its mass, spread
along the span in proportion to the chord, pulls against the lift. The skin's torsion, the
divergence speed, aileron reversal and the twist at cruise come from ``aeroelastic.py`` with the
same lattice and the same caps.

Not modelled: webs, buckling, winglets' side loads, the relief of fuel-free masses carried in
the wing (motors on nacelles, batteries), and the twist's feedback on the load cases.
"""

from __future__ import annotations

import math

from . import aeroelastic, airfoils, controls, geometry, vlm
from .model import Model

G = 9.80665
E_CARBON = 120e9  # pultruded carbon cap, Pa
GUST_MPS = 15.24  # CS-23.333 design gust at V_C (50 ft/s)
NEGATIVE_FRACTION = 0.4  # CS-23.337: negative limit load factor, normal category
NEGATIVE_CL_MAX = 0.6  # a cambered section's negative stall, as a fraction of the positive
STATIONS = 41


def _isa_rho(alt_m: float) -> float:
    t = 288.15 - 0.0065 * max(0.0, min(11000.0, alt_m))
    return 1.225 * (t / 288.15) ** 4.2561


def spar(model: Model) -> dict | None:
    """The main spar the 3D model draws: cap width, thickness, the spar line, and the depth
    fraction (spar depth = ``depth_frac * chord - 2 SKIN``)."""
    w = model.wing
    parts = geometry.structure_parts(w, model.mass_kg)
    meta = next((p.meta for p in parts if p.kind == "spar" and "cap_width_m" in p.meta), None)
    if meta is None or "spar_depth_m" not in meta:
        return None
    depth_frac = (meta["spar_depth_m"] + 2 * geometry.SKIN) / w.root_chord
    return {
        "cap_width_m": meta["cap_width_m"],
        "cap_thickness_m": geometry.CAP_THICKNESS,
        "cap_area_m2": meta["cap_width_m"] * geometry.CAP_THICKNESS,
        "x_frac": geometry.SPAR_X,
        "depth_frac": depth_frac,
        "allowable_pa": geometry.CAP_STRESS,
        "minimum_gauge": meta.get("minimum_gauge", False),
    }


class _Aero:
    """The lattice's linear circulation in alpha and elevator, trimmed about the CG."""

    def __init__(self, model: Model, lat: vlm.Lattice):
        self.lat = lat
        s, c = lat.s_ref, lat.c_ref
        ref = (model.cg_x, 0.0, 0.0)
        c0, c4 = vlm.coefficients(lat, 0.0, 0.0, ref), vlm.coefficients(lat, 4.0, 0.0, ref)
        self.cl0, self.cl_a = c0.cl, (c4.cl - c0.cl) / math.radians(4)
        from .performance import fuselage_cm_alpha

        self.cm_a = (c4.cm - c0.cm) / math.radians(4) + fuselage_cm_alpha(model, s, c)
        cm_foil = sum(st.airfoil.cm0 * st.chord**2 * st.width for st in lat.strips if not st.vertical) / (
            s * c
        )
        self.cm0 = c0.cm + cm_foil
        self.gx, self.gz = lat.unit_solutions["x"], lat.unit_solutions["z"]
        self.elev = None
        dtheta = controls.deflection_angles(model, lat, "elevator")
        if any(dtheta):
            v4 = vlm.freestream(4.0, 0.0)
            rhs = [-vlm._dot(v4, controls._chord_dir(p)) * d for p, d in zip(lat.panels, dtheta, strict=True)]
            de = controls.derivatives(model, lat, 4.0, ref)["elevator"]
            self.elev = (vlm._lu_solve(lat.lu, lat.piv, rhs), de["cl"], de["cm"])

    def gamma(self, a_rad: float, d_rad: float = 0.0) -> list[float]:
        dg = self.elev[0] if self.elev else None
        return [
            math.cos(a_rad) * self.gx[i] + math.sin(a_rad) * self.gz[i] + (d_rad * dg[i] if dg else 0.0)
            for i in range(len(self.gx))
        ]

    def trim(self, cl: float) -> tuple[float, float]:
        """(alpha rad, elevator rad) for ``cl`` at zero Cm; untrimmed (elevator 0) without one."""
        if self.elev is not None:
            _, cl_d, cm_d = self.elev
            det = self.cl_a * cm_d - cl_d * self.cm_a
            if abs(det) > 1e-12:
                a = ((cl - self.cl0) * cm_d + cl_d * self.cm0) / det
                d = (self.cl_a * -self.cm0 - self.cm_a * (cl - self.cl0)) / det
                return a, d
        return (cl - self.cl0) / self.cl_a, 0.0


def wing_mass_kg(model: Model) -> float:
    """The wing's own structure: the mass items whose names start with "wing"."""
    return sum(i.kg for i in model.mass_items if i.name.lower().startswith("wing"))


def _distribution(
    model: Model, lat: vlm.Lattice, gam: list[float], q: float, sp: dict | None, n_g: float = 0.0
) -> dict:
    """Shear, bending, torsion (about the spar line), stress and deflection along the right
    wing half, for circulation ``gam`` (per unit speed) at dynamic pressure ``q``, with the
    wing's own mass at load factor ``n_g`` pulling against it."""
    w = model.wing
    y0 = w.y
    wing_strips = [st for st in lat.strips if st.role == "wing" and not st.vertical]
    relief = n_g * G * wing_mass_kg(model) / max(sum(st.chord * st.width for st in wing_strips), 1e-12)
    loads = []  # (y, normal force N, torque about the spar N·m)
    for st in lat.strips:
        if st.role != "wing" or st.vertical or st.side != 1:
            continue
        le = [lat.panels[st.panels[0]].corners[k] for k in (0, 1)]
        x_spar = (le[0][0] + le[1][0]) / 2 + geometry.SPAR_X * st.chord
        f = t = 0.0
        for j in st.panels:
            p = lat.panels[j]
            fj = 2 * q * gam[j] * st.width
            f += fj
            t += fj * (x_spar - (p.a[0] + p.b[0]) / 2)  # lift ahead of the spar twists nose up
        t += q * st.airfoil.cm0 * st.chord**2 * st.width
        f -= relief * st.chord * st.width  # its share of the wing's weight at n g
        loads.append((st.mid[1], f, t))
    semi = w.semi_span
    ys = [y0 + semi * k / (STATIONS - 1) for k in range(STATIONS)]
    rows = []
    for y in ys:
        out = [(yi, fi, ti) for yi, fi, ti in loads if yi > y]
        shear = sum(fi for _, fi, _ in out)
        moment = sum(fi * (yi - y) for yi, fi, _ in out)
        torque = sum(ti for _, _, ti in out)
        rows.append({"y": y, "shear_n": shear, "moment_nm": moment, "torque_nm": torque})
    if sp is not None:
        theta = defl = 0.0
        prev = None
        for r in rows:
            t = (r["y"] - y0) / semi
            chord = w.root_chord + t * (w.tip_chord - w.root_chord)
            h = max(sp["depth_frac"] * chord - 2 * geometry.SKIN, 1e-4)
            r["depth_m"] = h
            r["stress_pa"] = abs(r["moment_nm"]) / (sp["cap_area_m2"] * h)
            curv = r["moment_nm"] / (E_CARBON * sp["cap_area_m2"] * h * h / 2)
            if prev is not None:
                dy = r["y"] - prev[0]
                new_theta = theta + 0.5 * (curv + prev[1]) * dy
                defl += 0.5 * (theta + new_theta) * dy
                theta = new_theta
            r["deflection_m"] = defl
            prev = (r["y"], curv)
    return {"rows": rows, "lift_n": 2 * sum(f for _, f, _ in loads)}


def analyse(
    model: Model,
    n: float = geometry.LOAD_FACTOR,
    v_cruise: float | None = None,
    alt_m: float = 0.0,
    n_span: int = 16,
    n_chord: int = 4,
    *,
    material: str = "printed",
    v_max: float | None = None,
) -> dict:
    """The load cases, the spanwise loads of the worst, the spar's margin, and the wing's
    static aeroelasticity (``aeroelastic.py``: the skin of ``material``; ``v_max`` the top
    speed, for the dive speed it must be clear to)."""
    if model.type == "multirotor":
        raise ValueError("a multirotor has no wing to load")
    lat = vlm.build(model, n_span, n_chord)
    aero = _Aero(model, lat)
    rho = _isa_rho(alt_m)
    s, weight = lat.s_ref, model.mass_kg * G
    ws = weight / s
    re = airfoils.reynolds(10.0, model.wing.mac, rho)
    cl_max = airfoils.get(model.wing.airfoil).cl_max_at(re) * 0.9  # the wing stalls before its section
    v_s = math.sqrt(2 * ws / (rho * cl_max))
    v_a = v_s * math.sqrt(n)
    v_c = max(v_cruise or 0.0, v_a)  # V_C no slower than V_A (CS-23.335 asks more)
    mu = 2 * ws / (rho * model.wing.mac * aero.cl_a * G)
    kg = 0.88 * mu / (5.3 + mu)
    dn = kg * rho * GUST_MPS * v_c * aero.cl_a / (2 * ws)
    n_stall_c = (v_c / v_s) ** 2
    sp = spar(model)

    cases = []

    def case(name: str, n_case: float, v: float, gust: bool) -> None:
        q = 0.5 * rho * v * v
        cl = n_case * weight / (q * s)
        if gust:  # trimmed in level flight, then the gust's angle with the elevator held
            a1, d1 = aero.trim(weight / (q * s))
            a, d = a1 + (cl - weight / (q * s)) / aero.cl_a, d1
        else:
            a, d = aero.trim(cl)
        dist = _distribution(model, lat, aero.gamma(a, d), q, sp, n_case)
        root = dist["rows"][0]
        worst = max(dist["rows"], key=lambda r: r.get("stress_pa", 0.0))
        cases.append(
            {
                "name": name,
                "n": n_case,
                "v": v,
                "alpha_deg": math.degrees(a),
                "elevator_deg": math.degrees(d),
                "wing_lift_n": dist["lift_n"] + n_case * G * wing_mass_kg(model),  # before relief
                "root_shear_n": root["shear_n"],
                "root_moment_nm": root["moment_nm"],
                "root_torque_nm": root["torque_nm"],
                "max_stress_pa": worst.get("stress_pa"),
                "max_stress_y": worst["y"],
                "tip_deflection_m": dist["rows"][-1].get("deflection_m"),
                "rows": dist["rows"],
            }
        )

    case(f"pull-up {n:g} g at V_A", n, v_a, False)
    case(f"push-over {-NEGATIVE_FRACTION * n:g} g at V_C", -NEGATIVE_FRACTION * n, v_c, False)
    up, down = min(1 + dn, n_stall_c), max(1 - dn, -NEGATIVE_CL_MAX * n_stall_c)
    case(f"gust +{GUST_MPS:g} m/s at V_C", up, v_c, True)
    case(f"gust -{GUST_MPS:g} m/s at V_C", down, v_c, True)
    q_c = 0.5 * rho * v_c * v_c
    one_g = _distribution(model, lat, aero.gamma(*aero.trim(weight / (q_c * s))), q_c, sp, 1.0)

    out: dict = {
        "n_limit": n,
        "v_stall": v_s,
        "v_a": v_a,
        "v_c": v_c,
        "gust_dn": dn,
        "gust_stall_limited": 1 + dn > n_stall_c,
        "elliptic_root_moment_nm": geometry.root_bending_moment(model.mass_kg, model.wing.span, n),
        "spar": sp,
        "wing_mass_kg": wing_mass_kg(model),
        "aeroelastic": aeroelastic.analyse(
            model,
            lat,
            material=material,
            cap_area_m2=sp["cap_area_m2"] if sp else 0.0,
            v_cruise=v_c,
            v_max=v_max,
            rho=rho,
        ),
        "cases": [{k: v for k, v in c.items() if k != "rows"} for c in cases],
    }
    if sp is not None:
        governing = max(cases, key=lambda c: c["max_stress_pa"])
        ms = sp["allowable_pa"] / governing["max_stress_pa"] - 1
        out |= {
            "governing": governing["name"],
            "margin": ms,
            "n_allowable": n * (1 + ms),  # every case scales with the limit load factor
            "tip_deflection_1g_m": one_g["rows"][-1]["deflection_m"],
            "tip_deflection_limit_m": cases[0]["tip_deflection_m"],
            "rows": governing["rows"],
        }
    else:
        out["rows"] = cases[0]["rows"]
    return out


def lines(d: dict, model: Model) -> list[str]:
    semi = model.wing.semi_span
    out = [
        f"{model.codename} rev {model.revision}: wing loads, {model.mass_kg:.2f} kg,"
        f" limit {d['n_limit']:g} g",
        f"  V_S {d['v_stall']:.1f} m/s (0.9 of the section's CLmax), V_A {d['v_a']:.1f},"
        f" V_C {d['v_c']:.1f} m/s; gust {GUST_MPS:g} m/s adds {d['gust_dn']:.2f} g"
        + (" (stall-limited)" if d["gust_stall_limited"] else ""),
    ]
    for c in d["cases"]:
        stress = f", spar {c['max_stress_pa'] / 1e6:.0f} MPa" if c["max_stress_pa"] is not None else ""
        out.append(
            f"  {c['name']:<26} n {c['n']:+.2f}  alpha {c['alpha_deg']:5.1f} deg"
            f"  root: shear {c['root_shear_n']:.1f} N, moment {c['root_moment_nm']:.2f} N·m,"
            f" torque {c['root_torque_nm']:+.2f} N·m{stress}"
        )
    pull = d["cases"][0]
    out.append(
        f"  root moment {pull['root_moment_nm'] / d['elliptic_root_moment_nm']:.2f}x the elliptic wing's"
        f" ({d['elliptic_root_moment_nm']:.2f} N·m)"
        + (f", {d['wing_mass_kg']:.2f} kg of wing relieving it" if d["wing_mass_kg"] else "")
    )
    sp = d["spar"]
    if sp is None:
        out.append("  no main spar in the 3D model to check")
        return out + aeroelastic.lines(d["aeroelastic"])
    out.append(
        f"  spar: caps {sp['cap_width_m'] * 1000:.0f} x {sp['cap_thickness_m'] * 1000:.0f} mm carbon at "
        f"{sp['x_frac']:.0%} chord" + (" (minimum gauge)" if sp["minimum_gauge"] else "")
    )
    out.append(
        f"  margin of safety {d['margin']:+.0%} ({d['governing']},"
        f" {sp['allowable_pa'] / 1e6:.0f} MPa allowable): good to about {d['n_allowable']:.1f} g"
    )
    out.append(
        f"  tip deflection {d['tip_deflection_1g_m'] * 1000:.1f} mm at 1 g, "
        f"{d['tip_deflection_limit_m'] * 1000:.0f} mm"
        f" ({d['tip_deflection_limit_m'] / semi:.1%} of the half-span) at {d['n_limit']:g} g"
    )
    return out + aeroelastic.lines(d["aeroelastic"])
