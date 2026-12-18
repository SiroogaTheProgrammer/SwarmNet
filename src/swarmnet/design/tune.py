"""Tune the aircraft on the bench: the synthesis optimiser run on a design that exists.

Synthesis (``design/synth``) draws a new airframe for a mission from a family's parameters.
This starts from a revision as it is (hand-drawn, synthesised, configured) and moves a few of
its numbers to make one figure of the vortex-lattice report as good as it can be, with the
rest held in bounds:

* **Variables** (each only where the aircraft has the part): wing span and chord (each a
  factor; aspect ratio, taper and sweep follow, the root quarter chord stays put and parts on
  the tips move with them), stab area (a V-tail's horizontal projection, ``configure``), and
  the battery's station, which moves the CG.
* **Objective**: endurance, range, best glide ratio, or the lowest stall speed.
* **Constraints**: static margin in a band (5-15 % by default), stall speed no higher than now
  (unless that is the objective), weathercock stability at least half of what it was, a
  horizontal tail volume of at least 0.30 when the stab is sized (the lattice's margin does
  not see the pitch damping and control power a small stab loses), and an optional span
  limit. An aircraft with a ``[mission]`` (``requirements.py``) is held to it instead: its
  stall and span limits, and its endurance, range, climb, top speed and mass as constraints
  (so a design that misses one is first brought back inside).

The figures are ``performance.analyse(..., refine=True, trimmed=True)``, smooth in the design, and the
solver is synthesis's SQP with its Karush-Kuhn-Tucker certificate (``synth/optimize.py``).
Structure is estimated as configure does (``synth.mass``: printed skin by area, a
minimum-gauge spar by span, the tail's estimate), booked as one ``[[mass]]`` item to replace
with weighed parts. Honest limits: a local optimum from the current design, of the lattice's
model; flight-test the result.
"""

from __future__ import annotations

import dataclasses
import math
import time
from dataclasses import dataclass, field

from . import configure, requirements
from .model import MassItem, Model, Surface, model_from_toml
from .performance import analyse
from .synth.mass import SPAR_MIN_KG_PER_M, WING_AREAL
from .synth.optimize import Certificate, Problem, certify, solve_from

# objective -> (performance key, +1 to maximise / -1 to minimise, label, unit)
OBJECTIVES = {
    "endurance": ("endurance_min", 1.0, "endurance", "min"),
    "range": ("range_km", 1.0, "range", "km"),
    "glide": ("ld_max", 1.0, "best glide ratio", ""),
    "stall": ("v_stall", -1.0, "stall speed", "m/s"),
}
VARIABLES = ("span", "chord", "stab", "battery")
BOUNDS = {"span": (0.8, 1.2), "chord": (0.75, 1.25), "stab": (0.5, 1.8)}
BATTERY_TRAVEL_M = 0.15  # each way
MARGIN = (0.05, 0.15)
V_H_MIN = 0.30  # below this a stab lacks pitch damping and authority the static margin won't show
CN_BETA_KEEP = 0.5
MASS_NAME = "tuned geometry (design tune: estimated, weigh it)"


@dataclass
class Variable:
    name: str
    label: str
    lo: float
    hi: float
    now: float  # the value in the revision
    unit: str = ""

    def value(self, u: float) -> float:
        return self.lo + u * (self.hi - self.lo)

    def unit_of(self, v: float) -> float:
        return (v - self.lo) / (self.hi - self.lo) if self.hi > self.lo else 0.0


@dataclass
class Tuning:
    text: str  # the revision text, tuned
    objective: str
    before: dict  # figures: objective, static margin, stall, mass, ...
    after: dict
    values: dict[str, tuple[float, float]]  # variable -> (before, after), in its unit
    certificate: Certificate | None
    feasible: bool
    evaluations: int
    seconds: float
    notes: list[str] = field(default_factory=list)


def _tails(model: Model) -> list[int]:
    return [
        i
        for i, s in enumerate(model.surfaces)
        if (s.role == "htail" and not configure._canard(model, s)) or s.role == "vtail"
    ]


def _on_tips(model: Model) -> list[int]:
    """Surfaces mounted on the wing tips (winglets, tip fins)."""
    w = model.wing
    return [
        i
        for i, s in enumerate(model.surfaces)
        if s is not w and s.vertical and abs(s.y - w.semi_span) < 0.02 * max(w.semi_span, 0.1)
    ]


def variables(
    model: Model,
    which: tuple[str, ...] = VARIABLES,
    max_span: float | None = None,
    min_span: float | None = None,
) -> list[Variable]:
    out = []
    w = model.wing
    for name in which:
        if name == "span":
            lo, hi = BOUNDS["span"]
            if min_span is not None:
                lo = max(lo, min(min_span / w.span, 1.0))
            if max_span is not None:
                hi = min(hi, max_span / w.span)
                if hi <= lo:
                    raise ValueError(
                        f"a {max_span:.2f} m span limit is under {lo:.0%} of today's {w.span:.2f} m"
                    )
            out.append(Variable("span", "wing span", w.span * lo, w.span * hi, w.span, "m"))
        elif name == "chord":
            lo, hi = BOUNDS["chord"]
            out.append(
                Variable("chord", "wing root chord", w.root_chord * lo, w.root_chord * hi, w.root_chord, "m")
            )
        elif name == "stab" and _tails(model):
            lo, hi = BOUNDS["stab"]
            out.append(Variable("stab", "stab area (factor)", lo, hi, 1.0, "x"))
        elif name == "battery" and model.battery is not None:
            x = model.battery.x
            lo, hi = x - BATTERY_TRAVEL_M, x + BATTERY_TRAVEL_M
            if model.fuselage is not None:
                f = model.fuselage
                lo, hi = max(lo, f.x + 0.05 * f.length), min(hi, f.x + 0.8 * f.length)
                lo, hi = min(lo, x), max(hi, x)
            out.append(Variable("battery", "battery station", lo, hi, x, "m"))
        elif name not in VARIABLES:
            raise ValueError(f"unknown variable {name!r}; known: {', '.join(VARIABLES)}")
    if not out:
        raise ValueError("nothing to tune on this aircraft")
    return out


def _wing(w: Surface, span: float, chord: float) -> Surface:
    k = chord / w.root_chord
    return dataclasses.replace(
        w,
        span=span,
        root_chord=chord,
        tip_chord=w.tip_chord * k,
        x=w.x + 0.25 * w.root_chord * (1 - k),  # the root quarter chord stays where it was
    )


def _tip(s: Surface) -> tuple[float, float, float]:
    """Leading edge of the tip chord."""
    return (
        s.x + s.semi_span * math.tan(math.radians(s.sweep_deg)),
        s.y + s.semi_span,
        s.z + s.semi_span * math.tan(math.radians(s.dihedral_deg)),
    )


def apply(model: Model, values: dict[str, float]) -> tuple[Model, dict[int, Surface], float, float]:
    """The model with ``values`` set: (model, changed surfaces by index, estimated structure kg
    added, its station). The mass is not in the model's items yet: ``with_mass`` adds it."""
    surfs = list(model.surfaces)
    changed: dict[int, Surface] = {}
    w0 = model.wing
    wi = model.surfaces.index(w0)
    kg, moment = 0.0, 0.0
    if "span" in values or "chord" in values:
        w1 = _wing(w0, values.get("span", w0.span), values.get("chord", w0.root_chord))
        changed[wi] = surfs[wi] = w1
        t0, t1 = _tip(w0), _tip(w1)
        for i in _on_tips(model):
            s = surfs[i]
            changed[i] = surfs[i] = dataclasses.replace(
                s, x=s.x + t1[0] - t0[0], y=s.y + t1[1] - t0[1], z=s.z + t1[2] - t0[2]
            )
        dkg = WING_AREAL[configure.MATERIAL] * (w1.area - w0.area) + SPAR_MIN_KG_PER_M * (w1.span - w0.span)
        kg += dkg
        moment += dkg * configure.quarter_mac_x(w1)
    if "stab" in values:
        for i in _tails(model):
            s0 = model.surfaces[i]
            s1 = configure._sized(model, s0, values["stab"], 1.0)
            changed[i] = surfs[i] = s1
            dkg = configure.surface_kg(s1) - configure.surface_kg(s0)
            kg += dkg
            moment += dkg * configure.quarter_mac_x(s1)
    m = dataclasses.replace(model, surfaces=tuple(surfs))
    if "battery" in values and model.battery is not None:
        m = dataclasses.replace(m, battery=dataclasses.replace(model.battery, x=values["battery"]))
    x = moment / kg if abs(kg) > 1e-9 else configure.quarter_mac_x(w0)
    return m, changed, kg, x


def with_mass(model: Model, kg: float, x: float) -> Model:
    if abs(kg) < 1e-9:
        return model
    return dataclasses.replace(model, masses=(*model.masses, MassItem(MASS_NAME, kg, x)))


def figures(model: Model, cruise: float = 0.0) -> dict:
    """The tuned-for figures, trimmed; with ``cruise`` (m/s) the endurance flying at it too."""
    r = analyse(model, refine=True, trimmed=True)
    p, st = r["performance"], r["stability"]
    out = {
        "endurance_min": p["endurance_min"],
        "range_km": p["range_km"],
        "ld_max": p["ld_max"],
        "v_stall": p["v_stall"],
        "v_loiter": p["v_loiter"],
        "static_margin": st["static_margin"],
        "cn_beta": st["cn_beta"],
        "mass_kg": model.mass_kg,
        "span_m": model.wing.span,
        "wing_area_m2": model.wing.area,
        "aspect_ratio": model.wing.aspect_ratio,
        "climb_mps": p["climb_mps"],
        "v_max_level": p["v_max_level"] or 0.0,
    }
    if cruise:
        out["endurance_cruise_min"] = requirements.endurance_at(model, r, cruise) or 0.0
    return out


def mission_constraints(mission, objective: str, f: dict) -> dict[str, float]:
    """The ``[mission]``'s requirements as constraints ``g <= 0`` (scaled by the need); the
    objective's own requirement is left to the objective."""
    g: dict[str, float] = {}
    if mission is None:
        return g
    if mission.endurance_min > 0 and objective != "endurance":
        have = f["endurance_cruise_min"] if mission.v_cruise_mps else f["endurance_min"]
        g["mission_endurance"] = (mission.endurance_min - have) / mission.endurance_min
    if mission.range_km > 0 and objective != "range":
        g["mission_range"] = (mission.range_km - f["range_km"]) / mission.range_km
    if mission.climb_mps > 0:
        g["mission_climb"] = (mission.climb_mps - f["climb_mps"]) / mission.climb_mps
    if mission.v_cruise_mps:
        g["mission_top_speed"] = (mission.v_cruise_mps - f["v_max_level"]) / mission.v_cruise_mps
    if mission.max_mass_kg > 0:
        g["mission_mass"] = (f["mass_kg"] - mission.max_mass_kg) / mission.max_mass_kg
    return g


def tune(
    text: str,
    objective: str = "endurance",
    *,
    which: tuple[str, ...] = VARIABLES,
    margin: tuple[float, float] = MARGIN,
    max_stall: float | None = None,
    max_span: float | None = None,
    iterations: int = 40,
    progress=None,
) -> Tuning:
    """Optimise ``objective`` over ``which`` from the revision ``text``; returns the tuned
    text and the before/after figures with the optimiser's certificate."""
    if objective not in OBJECTIVES:
        raise ValueError(f"unknown objective {objective!r}; known: {', '.join(OBJECTIVES)}")
    if not margin[0] < margin[1]:
        raise ValueError("the static margin band must run from low to high")
    t0 = time.time()
    model = model_from_toml(text)
    mission = requirements.mission_of(text)
    min_span = None
    if mission is not None:  # the aircraft's own requirements bound it, not today's figures
        max_span = min(max_span, mission.max_span_m) if max_span is not None else mission.max_span_m
        min_span = mission.min_span_m
        if max_stall is None and objective != "stall":
            max_stall = mission.v_stall_max_mps
    cruise = mission.v_cruise_mps if mission is not None else 0.0
    vars_ = variables(model, which, max_span, min_span)
    names = [v.name for v in vars_]
    key, sign, label, unit = OBJECTIVES[objective]
    base = figures(model, cruise)
    if base[key] <= 0:
        raise ValueError(f"the aircraft has no {label} to improve (is there a battery?)")
    stall_cap = max_stall if max_stall is not None else (None if objective == "stall" else base["v_stall"])
    cnb_min = CN_BETA_KEEP * base["cn_beta"] if base["cn_beta"] > 0 else None
    vh_min = min(V_H_MIN, configure.volumes(model, None)["v_h"]) if "stab" in names else None

    def evaluate(u: list[float]) -> tuple[float, dict[str, float]]:
        vals = {v.name: v.value(ui) for v, ui in zip(vars_, u, strict=True)}
        m, _, kg, x = apply(model, vals)
        vol = configure.volumes(m, None)
        try:
            f = figures(with_mass(m, kg, x), cruise)
        except (ValueError, ZeroDivisionError):
            return math.inf, {}
        g = {
            "margin_low": (margin[0] - f["static_margin"]) / 0.05,
            "margin_high": (f["static_margin"] - margin[1]) / 0.05,
        }
        if stall_cap is not None:
            g["stall"] = (f["v_stall"] - stall_cap) / stall_cap
        if cnb_min is not None:
            g["cn_beta"] = (cnb_min - f["cn_beta"]) / cnb_min
        if vh_min:
            g["tail_volume"] = (vh_min - vol["v_h"]) / vh_min
        g.update(mission_constraints(mission, objective, f))
        if progress:
            progress({"event": "evaluation", "objective": f[key]})
        return -sign * f[key] / base[key], g

    prob = Problem(evaluate, len(vars_))
    u0 = [v.unit_of(v.now) for v in vars_]
    run = solve_from(prob, u0, iters=iterations)
    feasible = run.violation <= 1e-4
    if not feasible:  # nothing found inside the bounds: report the start, changed nothing
        return Tuning(
            text,
            objective,
            base,
            base,
            {v.name: (v.now, v.now) for v in vars_},
            None,
            False,
            prob.evals,
            time.time() - t0,
            [
                "no design inside the bounds meets every constraint; closest misses "
                + ", ".join(
                    f"{k.replace('_', ' ')} by {v:.2f}"
                    for k, v in sorted(prob(run.u)[1].items(), key=lambda t: -t[1])
                    if v > 0
                )
            ],
        )
    cert = certify(prob, run.u, names)
    vals = {v.name: v.value(ui) for v, ui in zip(vars_, run.u, strict=True)}
    new_model, changed, kg, x = apply(model, vals)
    new_text = text
    for i, s in changed.items():
        old = model.surfaces[i]
        fields = {k: round(getattr(s, k), 4) for k in ("span", "root_chord", "tip_chord", "x", "y", "z")}
        fields["dihedral_deg"] = round(s.dihedral_deg, 2)
        fields = {k: v for k, v in fields.items() if abs(v - round(getattr(old, k), 4)) > 1e-9}
        if fields:
            new_text = configure.set_fields(new_text, "surface", i, fields)
    if "battery" in vals:
        new_text = configure.set_fields(new_text, "battery", 0, {"x": round(vals["battery"], 4)})
    if abs(kg) >= 0.0005:
        new_text = configure.append_table(
            new_text, "mass", configure.mass_toml(MassItem(MASS_NAME, round(kg, 3), round(x, 4)))
        )
    after = figures(model_from_toml(new_text), cruise)
    notes = [
        f"{label}: {base[key]:.3g} -> {after[key]:.3g} {unit}".rstrip()
        + f" ({(after[key] / base[key] - 1) * 100:+.1f} %)",
    ]
    if abs(kg) >= 0.0005:
        notes.append(f"about {kg * 1000:+.0f} g of structure, estimated: weigh it")
    if model.gear:
        notes.append("the CG or the wing moved: check the landing gear (design gear)")
    if mission is not None:
        rows = requirements.check(model_from_toml(new_text), mission)
        missed = [r["name"] for r in rows if not r["ok"]]
        notes.append(
            f"mission: {len(rows) - len(missed)} of {len(rows)} requirements met"
            + (f" (missed: {', '.join(missed)})" if missed else "")
        )
    return Tuning(
        new_text,
        objective,
        base,
        after,
        {v.name: (v.now, vals[v.name]) for v in vars_},
        cert,
        True,
        prob.evals,
        time.time() - t0,
        notes,
    )


def lines(t: Tuning, model: Model | None = None) -> list[str]:
    key, _, label, unit = OBJECTIVES[t.objective]
    vars_ = {v.name: v for v in variables(model)} if model is not None else {}
    out = [f"tune for {label}: {t.evaluations} lattice evaluations, {t.seconds:.0f} s"]
    for name, (a, b) in t.values.items():
        v = vars_.get(name)
        lab, u = (v.label, v.unit) if v else (name, "")
        out.append(f"  {lab:<20} {a:8.3f} -> {b:8.3f} {u}")
    rows = (
        ("endurance", "endurance_min", "min", 1),
        ("range", "range_km", "km", 1),
        ("best glide L/D", "ld_max", "", 2),
        ("stall", "v_stall", "m/s", 2),
        ("static margin", "static_margin", "%", 1),
        ("Cn_beta", "cn_beta", "/rad", 3),
        ("mass", "mass_kg", "kg", 3),
    )
    for lab, k, u, d in rows:
        a, b = t.before[k], t.after[k]
        if u == "%":
            a, b = a * 100, b * 100
        out.append(f"  {lab:<20} {a:8.{d}f} -> {b:8.{d}f} {u}")
    out += [f"  {n}" for n in t.notes]
    if t.certificate is not None:
        out += t.certificate.lines()
    return out
