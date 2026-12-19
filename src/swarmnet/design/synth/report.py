"""Output of a synthesis: text for the terminal, JSON for the app, TOML for ``fleet/``."""

from __future__ import annotations

import dataclasses
import math

from ..model import Model
from .core import FEASIBLE, Synthesis


def _fmt(v) -> str:
    if isinstance(v, bool):
        return "true" if v else "false"
    if isinstance(v, int | float):
        if isinstance(v, float) and not math.isfinite(v):
            raise ValueError("non-finite number in model")
        return repr(round(v, 5)) if isinstance(v, float) else str(v)
    if isinstance(v, str):
        return '"' + v.replace("\\", "\\\\").replace('"', '\\"') + '"'
    if isinstance(v, list | tuple):
        return "[" + ", ".join(_fmt(x) for x in v) + "]"
    raise TypeError(type(v))


def _table(obj, skip: set[str], defaults: object | None = None) -> list[str]:
    out = []
    for f in dataclasses.fields(obj):
        if f.name in skip:
            continue
        v = getattr(obj, f.name)
        if defaults is not None and v == getattr(defaults, f.name, object()):
            continue
        if v in ("", ()) or v is None:
            continue
        out.append(f"{f.name} = {_fmt(v)}")
    return out


def model_toml(m: Model, header: str = "", mission=None) -> str:
    """A fleet revision file that ``design.model.load_model`` reads back to the same model;
    with ``mission``, the ``[mission]`` it was designed for (``design/requirements.py``)."""
    lines = [f"# {line}" for line in header.splitlines()] + ([""] if header else [])
    lines += ["[model]"]
    lines += _table(
        m,
        {
            "surfaces",
            "masses",
            "components",
            "propulsion",
            "battery",
            "lift_rotors",
            "fuselage",
            "extensions",
            "path",
        },
    )
    for s in m.surfaces:
        lines += ["", "[[surface]]"] + _table(s, set())
    if m.fuselage:
        lines += ["", "[fuselage]"] + _table(m.fuselage, set())
    for it in m.masses:
        lines += ["", "[[mass]]"] + _table(it, set())
    for c in m.components:
        lines += ["", "[[component]]"] + _table(c, set())
    if m.propulsion:
        lines += ["", "[propulsion]"] + _table(m.propulsion, set())
    if m.battery:
        lines += ["", "[battery]"] + _table(m.battery, set())
    if m.extensions:
        lines += ["", "[software]", f"extensions = {_fmt(list(m.extensions))}"]
    out = "\n".join(lines) + "\n"
    if mission is not None:
        from ..requirements import mission_toml

        out += "\n" + mission_toml(mission)
    return out


def to_json(syn: Synthesis) -> dict:
    r = syn.result
    cert = syn.certificate
    ver = syn.verification
    return {
        "family": syn.family.name,
        "family_doc": syn.family.doc,
        "mission": dataclasses.asdict(syn.mission),
        "ok": syn.ok,
        "message": syn.message,
        "seconds": syn.seconds,
        "surrogate": syn.surrogate,
        "airfoil": r.airfoil if r else None,
        "variables": [
            {
                "name": v.name,
                "value": r.x[v.name] if r else None,
                "lo": v.lo,
                "hi": v.hi,
                "unit": v.unit,
                "doc": v.doc,
            }
            for v in syn.family.variables
        ],
        "objective": {"kind": syn.mission.objective, "value": r.objective if r else None},
        "constraints": r.constraints if r else {},
        "metrics": r.metrics if r else {},
        "certificate": dataclasses.asdict(cert) if cert else None,
        "multistart": {
            "agreement": syn.agreement,
            "airfoils": [
                {
                    "airfoil": fr.airfoil,
                    "evaluations": fr.evals,
                    "best": fr.best.f if fr.best else None,
                    "runs": [
                        {
                            "f": x.f,
                            "violation": x.violation,
                            "iterations": x.iterations,
                            "converged": x.converged,
                        }
                        for x in fr.runs
                    ],
                }
                for fr in syn.foils
            ],
        },
        "verification": {k: v for k, v in ver.items() if k != "report"} if ver else None,
        "dynamics": syn.dynamics,
        "model_toml": model_toml(r.model, mission=syn.mission) if r and r.model else None,
    }


def lines(syn: Synthesis) -> list[str]:
    r = syn.result
    if r is None:
        return [syn.message]
    mt = r.metrics
    out = [
        f"{syn.family.name}: {syn.family.doc}",
        ("OPTIMUM" if syn.ok else "NO FEASIBLE DESIGN")
        + f" ({syn.mission.objective}, {syn.seconds:.0f} s)"
        + (f": {syn.message}" if syn.message else ""),
        f"  airfoil {r.airfoil}; "
        + ", ".join(
            f"{v.name} {r.x[v.name]:.3g}{(' ' + v.unit) if v.unit else ''}" for v in syn.family.variables
        ),
        f"  mass {mt['mass_kg']:.3f} kg (battery {mt['battery_kg']:.3f} kg, {mt['battery_wh']:.0f} Wh), wing "
        f"{mt['wing_area_m2']:.3f} m2, span {mt['span_m']:.2f} m, AR {mt['aspect_ratio']:.1f}, chords "
        f"{mt['root_chord_m'] * 1000:.0f}/{mt['tip_chord_m'] * 1000:.0f} mm",
        f"  CG {mt['x_cg_m'] * 1000:.0f} mm, neutral point {mt['x_np_m'] * 1000:.0f} mm (static margin "
        f"{mt['static_margin']:.0%}); trim {syn.family.knob} {mt['trim_knob_deg']:+.2f} deg at alpha "
        f"{mt['trim_alpha_deg']:.1f} deg",
        f"  stall {mt['v_stall']:.1f} m/s (CLmax {mt['cl_max']:.2f}, "
        f"starts at {mt['stall_station']:.0%} half-span); "
        f"flies {mt['v_op']:.1f} m/s at L/D {mt['ld_op']:.1f}, {mt['p_op_w']:.0f} W",
        f"  endurance {mt['endurance_min']:.0f} min, range {mt['range_km']:.0f} km; "
        f"motor {mt['p_max_w']:.0f} W, static thrust {mt['static_thrust_n']:.1f} N; "
        f"Cn_beta {mt['cn_beta']:+.3f}, Cl_beta {mt['cl_beta']:+.3f}",
    ]
    tight = [k for k, v in r.constraints.items() if v > -1e-4]
    out.append(f"  binding constraints: {', '.join(tight) or 'none'}")
    if syn.certificate:
        out += syn.certificate.lines()
    feas_runs = sum(x.violation <= FEASIBLE for fr in syn.foils for x in fr.runs)
    out.append(
        f"  multistart: {syn.agreement:.0%} of starts on {r.airfoil} reach the optimum; "
        f"{feas_runs}/{sum(len(fr.runs) for fr in syn.foils)} runs feasible "
        f"over {len(syn.foils)} airfoil(s): "
        + ", ".join(
            f"{fr.airfoil} {fr.best.f * 1:.4g}" if fr.best else f"{fr.airfoil} infeasible" for fr in syn.foils
        )
    )
    if syn.verification:
        v = syn.verification
        out.append("  verification on the full vortex-lattice report: " + ("PASS" if v["ok"] else "MISMATCH"))
        for row in v["rows"]:
            if row.get("error") is not None:
                out.append(
                    f"    {'ok ' if row['ok'] else 'BAD'} {row['what']:22} synth {row['synth']:.4g}  "
                    f"analyse {row['analyse']:.4g}  ({row['error']:+.1%})"
                )
            else:
                out.append(f"    {'ok ' if row['ok'] else 'BAD'} {row['what']}: {row['analyse']}")
        out += [f"    ! {w}" for w in v["warnings"]]
    if syn.dynamics:
        d = syn.dynamics
        sp, ph, dr = d["short_period"], d["phugoid"], d["dutch_roll"]
        rl, sr = d["roll"], d["spiral"]
        sr_t = (
            f"t{'1/2' if sr['stable'] else '2'} {sr['t_half_or_t_double']:.1f} s"
            if sr["t_half_or_t_double"] is not None
            else "neutral"
        )
        out.append(
            f"  6-DoF modes: short period wn {sp['omega_n']:.2f} rad/s (z {sp['zeta']:.2f}), "
            f"phugoid wn {ph['omega_n']:.2f} (z {ph['zeta']:.2f}), "
            f"dutch roll wn {dr['omega_n']:.2f} (z {dr['zeta']:.2f}), "
            f"roll {rl['real']:+.2f}/s, spiral {sr_t}"
        )
        out += [f"    ! {w}" for w in d["warnings"]]
    return out
