"""V-n flight & gust envelope, climb/turn performance, and CG-sweep 6-DoF qualification.

Pure standard library (design -> contracts rule). Takes any SwarmNet fleet `Model` (or uploaded
TOML path), runs VLM aerodynamics + 6-DoF linearised dynamics across the CG envelope, computes
the V-n maneuvering and Pratt gust load-factor diagrams, sustained climb/turn limits, and
produces an honest PASS / WARN / FAIL flight-readiness scorecard.

CLI:
    python -m swarmnet.design.envelope TWX [--rev N] [--alt 0] [--json]
"""

from __future__ import annotations

import argparse
import dataclasses
import json
import math
from pathlib import Path

from . import model, performance
from .synth import dynamics

G = 9.80665


def isa_density(alt_m: float) -> float:
    """ISA tropospheric air density (kg/m^3), valid up to 11 km."""
    h = max(0.0, min(11000.0, alt_m))
    t = 288.15 - 0.0065 * h
    return 1.225 * (t / 288.15) ** 4.2561


def _shift_cg_model(m: model.Model, target_cg_x: float) -> model.Model:
    """Return a copy of `m` with all mass items translated uniformly so CG lands at `target_cg_x`."""
    dx = target_cg_x - m.cg_x
    masses = tuple(dataclasses.replace(it, x=it.x + dx) for it in m.masses)
    comps = tuple(dataclasses.replace(c, x=c.x + dx) for c in m.components)
    bat = dataclasses.replace(m.battery, x=m.battery.x + dx) if m.battery else None
    return dataclasses.replace(m, masses=masses, components=comps, battery=bat)


def flight_envelope(
    m: model.Model,
    *,
    alt_m: float = 0.0,
    n_pos: float = 4.0,
    n_neg: float = -2.0,
    gust_mps: float = 9.14,  # 30 ft/s FAR/CS-23 rough-air cruise gust
) -> dict:
    """Compute V-n diagram, Pratt gust loads, climb/turn limits, and CG-sweep 6-DoF qualification."""
    rep = performance.analyse(m, alt_m=alt_m)
    geo = rep["geometry"]
    st = rep["stability"]
    perf = rep["performance"]
    trim = rep["trim"]

    rho = isa_density(alt_m)
    mass = m.mass_kg
    weight = mass * G
    s_ref = geo["s_ref"]
    b_ref = geo["b_ref"]
    c_ref = geo["c_ref"]
    ws = weight / s_ref  # wing loading, N/m^2

    v_stall = float(perf["v_stall"])
    cl_max = weight / (0.5 * rho * v_stall * v_stall * s_ref) if v_stall > 0 else 1.1
    cl_min = -0.65 * cl_max  # conservative inverted CL_max estimate
    cl_alpha = max(1.0, float(st.get("cl_alpha", 4.5)))  # per radian

    v_a = v_stall * math.sqrt(max(1.0, n_pos))
    v_cruise = float(trim.get("v") or perf.get("v_best_glide") or perf.get("v_loiter") or 1.45 * v_stall)
    v_cruise = max(v_cruise, 1.25 * v_stall)
    v_d = max(1.4 * v_cruise, 1.25 * v_a)

    # Pratt gust alleviation factor (FAR 23.341)
    mu_g = 2.0 * ws / (rho * c_ref * cl_alpha * G)
    k_g = (0.88 * mu_g) / (5.3 + mu_g)

    def gust_dn(v: float, u_de: float) -> float:
        return (k_g * rho * u_de * v * cl_alpha) / (2.0 * ws)

    vn_curve = []
    n_pts = 20
    for i in range(n_pts + 1):
        v = v_stall * 0.8 + (v_d - v_stall * 0.8) * (i / n_pts)
        q = 0.5 * rho * v * v
        n_aero_pos = min(n_pos, (q * s_ref * cl_max) / weight)
        n_aero_neg = max(n_neg, (q * s_ref * cl_min) / weight)
        dn = gust_dn(v, gust_mps)
        vn_curve.append(
            {
                "v_mps": round(v, 2),
                "n_pos": round(n_aero_pos, 2),
                "n_neg": round(n_aero_neg, 2),
                "n_gust_pos": round(1.0 + dn, 2),
                "n_gust_neg": round(1.0 - dn, 2),
            }
        )

    n_gust_vc = 1.0 + gust_dn(v_cruise, gust_mps)
    n_gust_vd = 1.0 + gust_dn(v_d, 0.5 * gust_mps)

    # Climb & sustained turn performance from the VLM power curve
    p_max_elec = m.propulsion.max_power_w if m.propulsion else 0.0
    eta_prop = (m.propulsion.prop_efficiency * m.propulsion.motor_efficiency) if m.propulsion else 0.55
    p_avail_shaft = p_max_elec * eta_prop
    avionics_w = m.avionics_w

    best_rc = 0.0
    best_rc_v = v_cruise
    best_climb_deg = 0.0
    for pt in rep.get("curve", []):
        v = float(pt["v"])
        p_req_elec = float(pt["p_elec_w"])
        p_excess_elec = max(0.0, p_max_elec - p_req_elec)
        p_excess_shaft = p_excess_elec * eta_prop
        rc = p_excess_shaft / weight if weight > 0 else 0.0
        if rc > best_rc:
            best_rc = rc
            best_rc_v = v
            best_climb_deg = math.degrees(math.asin(min(1.0, rc / max(0.1, v))))

    # Sustained level turn at v_cruise (limited by both CL_max stall and available shaft power)
    q_c = 0.5 * rho * v_cruise * v_cruise
    n_stall_turn = (q_c * s_ref * cl_max) / weight
    n_struct_turn = n_pos * 0.85
    # Estimate power-limited load factor from cruise excess power: P_turn ≈ P_drag0 + n^2 * P_ind
    p_cruise_elec = float(perf.get("p_cruise_w") or 0.0)
    p_drag_cruise = max(1.0, (p_cruise_elec - avionics_w) * eta_prop)
    p_ratio = p_avail_shaft / p_drag_cruise if p_avail_shaft > p_drag_cruise else 1.0
    # Assuming ~50% induced drag at cruise, n_pwr^2 ≈ 1 + 2*(p_ratio - 1)
    n_power_turn = math.sqrt(max(1.0, 1.0 + 2.0 * (p_ratio - 1.0)))
    n_turn_max = max(1.0, min(n_stall_turn, n_struct_turn, n_power_turn))
    bank_max_deg = math.degrees(math.acos(1.0 / n_turn_max)) if n_turn_max > 1.0 else 0.0
    turn_radius_m = (
        (v_cruise * v_cruise) / (G * math.sqrt(n_turn_max * n_turn_max - 1.0))
        if n_turn_max > 1.02
        else None
    )

    # Elliptic wing root bending moment at +n_pos
    root_bm_nm = (n_pos * weight * b_ref) / (3.0 * math.pi)

    # CG-envelope sweep: forward limit, nominal CG, aft limit -> 6-DoF modes
    lo_cg, hi_cg = st["cg_range"]
    alpha_trim = float(trim["alpha_deg"]) if trim.get("alpha_deg") is not None else 2.5
    cg_points = [
        ("forward_limit", lo_cg),
        ("nominal", m.cg_x),
        ("aft_limit", hi_cg),
    ]
    cg_sweep = []
    nom_dyn = None
    for label, x_cg in cg_points:
        shifted = m if label == "nominal" else _shift_cg_model(m, x_cg)
        dyn = dynamics.modes(shifted, alt_m, v_cruise, alpha_trim)
        if label == "nominal":
            nom_dyn = dyn
        sm = (st["x_np"] - x_cg) / c_ref
        cg_sweep.append(
            {
                "case": label,
                "cg_x_m": round(x_cg, 4),
                "static_margin": round(sm, 4),
                "short_period_zeta": round(dyn["short_period"]["zeta"], 3),
                "short_period_wn": round(dyn["short_period"]["omega_n"], 2),
                "dutch_roll_zeta": round(dyn["dutch_roll"]["zeta"], 3),
                "spiral_stable": dyn["spiral"]["stable"],
                "spiral_t_s": dyn["spiral"]["t_half_or_t_double"],
            }
        )

    assert nom_dyn is not None
    sm_nom = float(st["static_margin"])
    sp_z = float(nom_dyn["short_period"]["zeta"])
    dr_z = float(nom_dyn["dutch_roll"]["zeta"])
    spiral_ok = bool(nom_dyn["spiral"]["stable"]) or (
        nom_dyn["spiral"]["t_half_or_t_double"] is not None
        and nom_dyn["spiral"]["t_half_or_t_double"] >= 12.0
    )

    checks_out = [
        {
            "check": "static_margin",
            "status": "PASS" if 0.05 <= sm_nom <= 0.22 else ("WARN" if sm_nom > 0.02 else "FAIL"),
            "detail": f"SM = {sm_nom:.1%} (recommended 5–20%)",
        },
        {
            "check": "cg_in_safe_band",
            "status": "PASS" if lo_cg <= m.cg_x <= hi_cg else "FAIL",
            "detail": f"CG = {m.cg_x * 1000:.0f} mm (safe {lo_cg * 1000:.0f}–{hi_cg * 1000:.0f} mm)",
        },
        {
            "check": "climb_performance",
            "status": "PASS" if best_rc >= 2.0 else ("WARN" if best_rc >= 0.8 else "FAIL"),
            "detail": f"max climb {best_rc:.1f} m/s ({best_climb_deg:.1f}° at {best_rc_v:.1f} m/s)",
        },
        {
            "check": "gust_load_margin",
            "status": "PASS" if max(n_gust_vc, n_gust_vd) <= n_pos else "WARN",
            "detail": f"gust peak {max(n_gust_vc, n_gust_vd):.2f} g vs limit +{n_pos:.1f} g",
        },
        {
            "check": "short_period_damping",
            "status": "PASS" if nom_dyn["short_period"]["stable"] and sp_z >= 0.30 else "WARN",
            "detail": f"ζ = {sp_z:.2f}, ωn = {nom_dyn['short_period']['omega_n']:.1f} rad/s",
        },
        {
            "check": "dutch_roll_damping",
            "status": "PASS" if nom_dyn["dutch_roll"]["stable"] and dr_z >= 0.08 else "WARN",
            "detail": f"ζ = {dr_z:.2f}, ωn = {nom_dyn['dutch_roll']['omega_n']:.1f} rad/s",
        },
        {
            "check": "spiral_mode",
            "status": "PASS" if spiral_ok else "WARN",
            "detail": (
                "stable"
                if nom_dyn["spiral"]["stable"]
                else f"divergent T2 = {nom_dyn['spiral']['t_half_or_t_double']:.1f} s"
            ),
        },
    ]

    overall = (
        "FAIL"
        if any(c["status"] == "FAIL" for c in checks_out)
        else ("WARN" if any(c["status"] == "WARN" for c in checks_out) else "PASS")
    )

    return {
        "model": {"codename": m.codename, "revision": m.revision, "name": m.name},
        "overall": overall,
        "alt_m": alt_m,
        "speeds_mps": {
            "v_stall": round(v_stall, 2),
            "v_maneuver": round(v_a, 2),
            "v_cruise": round(v_cruise, 2),
            "v_dive": round(v_d, 2),
        },
        "loads": {
            "n_pos_limit": n_pos,
            "n_neg_limit": n_neg,
            "gust_mps": gust_mps,
            "pratt_kg": round(k_g, 3),
            "n_gust_cruise": round(n_gust_vc, 2),
            "n_gust_dive": round(n_gust_vd, 2),
            "root_bending_nm": round(root_bm_nm, 2),
        },
        "maneuver": {
            "max_climb_mps": round(best_rc, 2),
            "max_climb_deg": round(best_climb_deg, 1),
            "best_climb_speed_mps": round(best_rc_v, 1),
            "max_sustained_load_g": round(n_turn_max, 2),
            "max_sustained_bank_deg": round(bank_max_deg, 1),
            "min_turn_radius_m": round(turn_radius_m, 1) if turn_radius_m is not None else None,
        },
        "vn_curve": vn_curve,
        "cg_sweep": cg_sweep,
        "checks": checks_out,
    }


def _resolve_model(target: str, fleet: str, rev: int | None) -> model.Model:
    p = Path(target)
    if p.is_file():
        return model.load_model(p)
    folder = Path(fleet) / "models" / target.upper()
    files = sorted(folder.glob("rev-*.toml"))
    if not files:
        raise FileNotFoundError(f"no model revisions found for {target!r} in {folder}")
    chosen = files[-1] if rev is None else folder / f"rev-{rev:03d}.toml"
    return model.load_model(chosen)


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description="Flight envelope (V-n, gust, climb, turn, CG 6-DoF test).")
    ap.add_argument("target", help="fleet model code (e.g. TWX) or path to a .toml file")
    ap.add_argument("--rev", type=int, default=None)
    ap.add_argument("--alt", type=float, default=0.0)
    ap.add_argument("--fleet", default="fleet")
    ap.add_argument("--json", action="store_true")
    ns = ap.parse_args(argv)

    m = _resolve_model(ns.target, ns.fleet, ns.rev)
    res = flight_envelope(m, alt_m=ns.alt)
    if ns.json:
        print(json.dumps(res))
    else:
        sp = res["speeds_mps"]
        mn = res["maneuver"]
        ld = res["loads"]
        print(
            f"{m.codename} rev {m.revision} [{res['overall']}]: "
            f"Vs={sp['v_stall']} Va={sp['v_maneuver']} Vc={sp['v_cruise']} Vd={sp['v_dive']} m/s"
        )
        print(
            f"  climb {mn['max_climb_mps']} m/s ({mn['max_climb_deg']}°) · "
            f"bank {mn['max_sustained_bank_deg']}° (Rmin {mn['min_turn_radius_m']} m) · "
            f"gust {ld['n_gust_cruise']}g · root BM {ld['root_bending_nm']} N·m"
        )
        for c in res["checks"]:
            print(f"  [{c['status']}] {c['check']}: {c['detail']}")
    return 0 if res["overall"] != "FAIL" else 1


if __name__ == "__main__":
    raise SystemExit(main())
