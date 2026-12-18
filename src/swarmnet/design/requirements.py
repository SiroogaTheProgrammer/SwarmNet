"""The aircraft's mission, carried with it, and whether the design on the bench still meets it.

Synthesis designs to a ``Mission`` (``synth/mission.py``). The mission travels in the revision
file as a ``[mission]`` table (the model reader ignores it; this reads it), so an aircraft that
was synthesised, then edited, configured or tuned in SHAPE · 3D is checked against what it
was for: every requirement, what it needs, what the design gives (trimmed polar), and the
margin. ``design mission`` and the app's analysis show it; ``tune`` holds it as constraints.

Requirements checked: endurance (at the cruise speed, else at the loiter speed), range, stall
speed, span limits, sustained climb, top speed above the cruise speed, take-off mass cap, and
the payload booked in the mass items (items named for it), and the wing's strength at the
load factor (``loads.py``: the 3D model's spar under the lattice's span loading, manoeuvre and
gust cases), and its freedom from divergence, aileron reversal and flutter to 1.2 V_D
(``aeroelastic.py``, the mission's build material as the skin). Not checked: the battery's
pack energy, which the revision gives as Wh directly.
"""

from __future__ import annotations

import dataclasses
import math
import tomllib

from . import configure
from .model import Model
from .performance import analyse
from .synth.mission import Mission

PAYLOAD_WORDS = ("payload", "camera", "gimbal", "sensor pod")


def mission_of(text: str) -> Mission | None:
    """The ``[mission]`` table of a revision text, or None."""
    raw = tomllib.loads(text).get("mission")
    if raw is None:
        return None
    known = {f.name for f in dataclasses.fields(Mission)}
    unknown = set(raw) - known
    if unknown:
        raise ValueError(f"unknown mission field(s): {', '.join(sorted(unknown))}")
    m = Mission(**raw)
    problems = m.problems()
    if problems:
        raise ValueError("; ".join(problems))
    return m


def mission_toml(m: Mission) -> str:
    """The ``[mission]`` table, every field that differs from the default (and the core ones)."""
    base = Mission()
    core = {"payload_kg", "endurance_min", "v_stall_max_mps", "max_span_m"}
    out = ["[mission]"]
    for f in dataclasses.fields(Mission):
        v = getattr(m, f.name)
        if f.name in core or v != getattr(base, f.name):
            out.append(f"{f.name} = {configure._fmt(round(v, 4) if isinstance(v, float) else v)}")
    return "\n".join(out) + "\n"


def set_mission(text: str, m: Mission | None) -> str:
    """The text with its ``[mission]`` replaced by ``m`` (None: removed)."""
    lines = text.splitlines(keepends=True)
    if configure._spans(lines, "mission"):
        text = configure.remove_table(text, "mission", 0).rstrip("\n") + "\n"
    if m is None:
        return text
    return text.rstrip("\n") + "\n\n" + mission_toml(m)


def _interp(x: float, xs: list[float], ys: list[float]) -> float | None:
    if not xs or x < xs[0] or x > xs[-1]:
        return None
    for i in range(len(xs) - 1):
        if xs[i] <= x <= xs[i + 1]:
            t = (x - xs[i]) / (xs[i + 1] - xs[i]) if xs[i + 1] > xs[i] else 0.0
            return ys[i] + t * (ys[i + 1] - ys[i])
    return ys[-1]


def payload_kg(model: Model) -> float:
    return sum(i.kg for i in model.mass_items if any(w in i.name.lower() for w in PAYLOAD_WORDS))


def endurance_at(model: Model, report: dict, v: float) -> float | None:
    """Endurance in minutes flying level at ``v`` (from the power curve), or None off it."""
    curve = report["curve"]
    p = _interp(v, [r["v"] for r in curve], [r["p_elec_w"] for r in curve])
    if p is None or not model.battery:
        return None
    return 60 * model.battery.wh * model.battery.usable_fraction / p


def check(model: Model, mission: Mission, report: dict | None = None) -> list[dict]:
    """One row per requirement: name, need, have, unit, ok, and ``margin`` (positive when met,
    a fraction of the need)."""
    r = report or analyse(model, mission.alt_m, refine=True, trimmed=True)
    p = r["performance"]
    rows: list[dict] = []

    def row(name: str, need: float, have: float | None, unit: str, at_least: bool, note: str = "") -> None:
        if have is None:
            rows.append({"name": name, "need": need, "have": None, "unit": unit, "ok": False, "margin": -1.0})
        else:
            margin = (have - need) / need if at_least else (need - have) / need
            rows.append(
                {
                    "name": name,
                    "need": need,
                    "have": have,
                    "unit": unit,
                    "ok": margin >= -1e-9,
                    "margin": margin,
                }
            )
        if note:
            rows[-1]["note"] = note

    if mission.endurance_min > 0:
        if mission.v_cruise_mps:
            row(
                "endurance",
                mission.endurance_min,
                endurance_at(model, r, mission.v_cruise_mps),
                "min",
                True,
                f"at {mission.v_cruise_mps:.1f} m/s",
            )
        else:
            row("endurance", mission.endurance_min, p["endurance_min"], "min", True, "at the loiter speed")
    if mission.range_km > 0:
        row("range", mission.range_km, p["range_km"], "km", True)
    row("stall speed", mission.v_stall_max_mps, p["v_stall"], "m/s", False)
    span = model.wing.span
    row("span", mission.max_span_m, span, "m", False, "at most")
    row("span (least)", mission.min_span_m, span, "m", True, "at least")
    if mission.climb_mps > 0:
        row("climb", mission.climb_mps, p["climb_mps"], "m/s", True)
    if mission.v_cruise_mps:
        row("top speed", mission.v_cruise_mps, p["v_max_level"], "m/s", True, "level, above the cruise speed")
    if mission.max_mass_kg > 0:
        row("take-off mass", mission.max_mass_kg, model.mass_kg, "kg", False)
    if model.type != "multirotor":
        strength = wing_strength(model, mission, p)
        if strength is not None:
            row(
                "wing strength",
                mission.load_factor,
                strength["n_allowable"],
                "g",
                True,
                f"spar of the 3D model; governed by {strength['governing']}",
            )
            ae = strength["aeroelastic"]
            speeds = [v for v in (ae["v_divergence"], ae["v_reversal"], ae["v_flutter"]) if v is not None]
            row(
                "aeroelastic",
                ae["v_clear"],
                min(speeds) if speeds else 400.0,
                "m/s",
                True,
                f"divergence, aileron reversal and flutter, {mission.material} skin, clear to 1.2 V_D"
                + ("" if speeds else "; none below 400 m/s"),
            )
    if mission.payload_kg > 0:
        row(
            "payload",
            mission.payload_kg,
            payload_kg(model),
            "kg",
            True,
            "mass items named payload, camera, gimbal or sensor pod",
        )
    return rows


def from_design(model: Model, alt_m: float = 0.0) -> Mission:
    """A mission that holds the design to what it does today (rounded so it meets it): its
    loiter endurance, stall speed, span, climb and booked payload."""
    p = analyse(model, alt_m, refine=True, trimmed=True)["performance"]
    span = model.wing.span
    return Mission(
        payload_kg=math.floor(payload_kg(model) * 100) / 100,
        endurance_min=float(math.floor(p["endurance_min"] / 5) * 5),
        v_stall_max_mps=math.ceil(p["v_stall"] * 2) / 2,
        max_span_m=round(span, 3),
        min_span_m=round(min(0.5, 0.9 * span), 3),
        alt_m=alt_m,
        climb_mps=float(min(3.0, math.floor(p["climb_mps"] * 2) / 2)),
    )


def family_of(model: Model) -> str:
    """The synthesis family (``synth/families.py``) the airframe is laid out like: a canard,
    a tailless wing (a delta when it is swept and pointed), twin booms (a pair of fins off the
    centre line) or a conventional tail. Quadplanes count by their fixed-wing layout."""
    roles = {s.role for s in model.surfaces}
    if any(s.role == "htail" and s.x < model.wing.x for s in model.surfaces):
        return "canard"  # a tailplane ahead of the wing
    if not roles & {"htail", "vtail"}:
        w = model.wing
        return "delta" if w.sweep_deg >= 30 and w.tip_chord <= 0.3 * w.root_chord else "flying_wing"
    if any(s.role == "fin" and s.mirror and s.y > 0 for s in model.surfaces):
        return "twin_boom"
    return "conventional"


def wing_strength(model: Model, mission: Mission, perf: dict | None = None) -> dict | None:
    """The wing loads at the mission's load factor and cruise speed (``loads.py``), or None
    without a spar to check."""
    from . import loads

    cruise = mission.v_cruise_mps or (perf or {}).get("v_best_range") or None
    d = loads.analyse(
        model,
        mission.load_factor,
        cruise,
        mission.alt_m,
        material=mission.material,
        v_max=(perf or {}).get("v_max_level"),
    )
    return d if d.get("spar") is not None else None


def lines(rows: list[dict]) -> list[str]:
    out = []
    for r in rows:
        have = "n/a" if r["have"] is None else f"{r['have']:.3g}"
        mark = "ok  " if r["ok"] else "MISS"
        note = f"  ({r['note']})" if r.get("note") else ""
        out.append(f"  {mark} {r['name']:<14} need {r['need']:.3g} {r['unit']}, has {have}{note}")
    met = sum(r["ok"] for r in rows)
    out.append(f"  {met} of {len(rows)} requirements met")
    return out
