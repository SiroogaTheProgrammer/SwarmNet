"""Checks on the fleet: consistent files, sane geometry, and hardware that matches software.

Every finding is a ``Finding`` with a level: ``error`` (the file is wrong or the model cannot
work), ``warning`` (it will work, with a gap you should know about), ``info``.
"""

from __future__ import annotations

import re
from dataclasses import dataclass
from functools import cache
from importlib.metadata import entry_points
from pathlib import Path

from .model import (
    LOG_KINDS,
    MODEL_TYPES,
    PROP_ROTATIONS,
    SURFACE_ROLES,
    UNIT_STATUSES,
    Fleet,
    Model,
    prop_count,
)

ENTRY_POINT_GROUP = "swarmnet.extensions"  # same registry the onboard runtime resolves names in

# What the onboard core (backbone) uses, with what it does without it.
CORE_NEEDS = {
    "imu": ("error", "the navigation filter is driven by the IMU"),
    "baro": ("error", "altitude hold needs a barometer"),
    "radio.mesh": ("error", "no mesh radio: the drone cannot join the swarm or hear the ground"),
    "gnss": ("warning", "no GNSS: navigation relies on map-matching and peers from take-off"),
    "camera.down": ("warning", "no downward camera: no map-matching, so no defence against a GNSS spoof"),
    "compass": ("warning", "no compass: map-matching cannot fix heading"),
    "radio.ranging": ("info", "no ranging radio: no peer ranging over water, no liar detection"),
}
CODENAME = re.compile(r"^[A-Z][A-Z0-9]{1,7}$")


@dataclass(frozen=True)
class Finding:
    level: str  # error | warning | info
    where: str  # "KST rev 2", "KST-01", a file
    text: str


@cache
def extension_requirements() -> dict[str, tuple[str, ...]]:
    """Extension name -> sensors it requires, from every installed extension's manifest."""
    out: dict[str, tuple[str, ...]] = {}
    for ep in entry_points(group=ENTRY_POINT_GROUP):
        try:
            cls = ep.load()
        except Exception:  # noqa: BLE001 - a broken extension is reported, not fatal here
            continue
        out[ep.name] = tuple(getattr(cls.manifest, "requires_sensors", ()))
    return out


def check_model(m: Model) -> list[Finding]:
    where = f"{m.codename} rev {m.revision}"
    out: list[Finding] = []

    def add(level: str, text: str) -> None:
        out.append(Finding(level, where, text))

    if m.type not in MODEL_TYPES:
        add("error", f"type {m.type!r} is not one of {', '.join(MODEL_TYPES)}")
    if not CODENAME.match(m.codename):
        add("error", f"code name {m.codename!r}: 2-8 capitals or digits, starting with a letter")
    if Path(m.path).parent.name != m.codename:
        add("error", f"file is in folder {Path(m.path).parent.name!r}, not {m.codename!r}")
    if Path(m.path).stem != f"rev-{m.revision:03d}":
        add("error", f"file name should be rev-{m.revision:03d}.toml")
    wings = [s for s in m.surfaces if s.role == "wing"]
    if m.type != "multirotor" and len(wings) != 1:
        add("error", f"needs exactly one surface with role 'wing' (has {len(wings)})")
    for s in m.surfaces:
        if s.role not in SURFACE_ROLES:
            add("error", f"surface {s.name!r}: role {s.role!r} is not one of {', '.join(SURFACE_ROLES)}")
        if min(s.span, s.root_chord, s.tip_chord) <= 0:
            add("error", f"surface {s.name!r}: span and chords must be positive")
        if s.role == "fin" and not s.vertical:
            add("error", f"surface {s.name!r}: a fin must be vertical")
    if m.type == "fixed_wing" and not any(s.role in ("htail", "vtail") for s in m.surfaces):
        add("error", "a conventional fixed-wing needs a horizontal or V tail (or make it a flying_wing)")
    if m.type in ("fixed_wing", "flying_wing", "quadplane") and not any(
        s.vertical or s.role == "vtail" for s in m.surfaces
    ):
        add("warning", "no vertical surface: no weathercock stability (add a fin or winglets)")
    if m.type == "quadplane" and m.lift_rotors is None:
        add("error", "a quadplane needs [lift_rotors]")
    if m.propulsion is None and m.type != "multirotor":
        add("error", "no [propulsion]")
    if m.battery is None:
        add("error", "no [battery]")
    if m.mass_kg <= 0:
        add("error", "no mass items")
    if m.propulsion and m.mass_kg > 0 and m.propulsion.static_thrust_n / (m.mass_kg * 9.81) < 0.3:
        add(
            "warning",
            f"static thrust to weight {m.propulsion.static_thrust_n / (m.mass_kg * 9.81):.2f}: "
            "weak climb and hand launch",
        )
    if m.propulsion and m.propulsion.rotation not in PROP_ROTATIONS:
        add("error", f"[propulsion] rotation is one of {', '.join(r for r in PROP_ROTATIONS if r)}")
    if m.propulsion and m.propulsion.rotation in ("outboard", "inboard") and prop_count(m.propulsion) < 2:
        add("error", f"[propulsion] rotation {m.propulsion.rotation!r} is for a pair of props")
    have = m.sensors
    for sensor, (level, why) in CORE_NEEDS.items():
        if sensor not in have:
            add(level, why)
    reqs = extension_requirements()
    for ext in m.extensions:
        if ext not in reqs:
            add("error", f"extension {ext!r} is not installed")
            continue
        missing = [s for s in reqs[ext] if s not in have]
        if missing:
            add("error", f"extension {ext!r} needs {', '.join(missing)}, which no component provides")
    if m.gear:
        from .gear import checks as gear_checks

        try:
            g = gear_checks(m)
        except (ValueError, ZeroDivisionError) as e:
            add("error", f"landing gear: {e}")
        else:
            for level, text in g["findings"] if g else ():
                add(level, f"landing gear: {text}")
    return out


def check_fleet(fleet: Fleet) -> list[Finding]:
    out = [Finding("error", "fleet", e) for e in fleet.errors]
    for code, revs in fleet.models.items():
        names = {m.name for m in revs}
        if len(names) > 1:
            out.append(
                Finding("warning", code, f"revisions disagree on the name: {', '.join(sorted(names))}")
            )
        seen = [m.revision for m in revs]
        if seen != list(range(1, len(seen) + 1)):
            out.append(Finding("warning", code, f"revisions are {seen}, expected 1..{len(seen)}"))
        for m in revs:
            out += check_model(m)
    nodes: dict[int, str] = {}
    for u in fleet.units:
        if u.model not in fleet.models:
            out.append(Finding("error", u.tail, f"model {u.model!r} does not exist"))
        elif fleet.revision(u.model, u.revision) is None:
            out.append(Finding("error", u.tail, f"{u.model} has no revision {u.revision}"))
        if not u.tail.startswith(u.model + "-"):
            out.append(Finding("warning", u.tail, f"tail number does not start with {u.model}-"))
        if u.status not in UNIT_STATUSES:
            out.append(
                Finding("error", u.tail, f"status {u.status!r} is not one of {', '.join(UNIT_STATUSES)}")
            )
        if u.node_id in nodes:
            out.append(Finding("error", u.tail, f"node_id {u.node_id} is also used by {nodes[u.node_id]}"))
        nodes[u.node_id] = u.tail
        if u.node_id <= 0:
            out.append(Finding("error", u.tail, "node_id must be positive (0 is the ground station)"))
        for e in u.log:
            if e.kind not in LOG_KINDS:
                out.append(
                    Finding(
                        "error",
                        u.tail,
                        f"log entry {e.date}: kind {e.kind!r} is not one of {', '.join(LOG_KINDS)}",
                    )
                )
        dates = [e.date for e in u.log]
        if dates != sorted(dates):
            out.append(Finding("warning", u.tail, "logbook is not in date order"))
    return out


def diff_models(a: Model, b: Model) -> list[str]:
    """What changed from revision ``a`` to ``b``, one line per change, in plain words."""
    out: list[str] = []

    def num(label: str, x: float, y: float, unit: str, fmt: str = ".3g") -> None:
        if abs(x - y) > 1e-9:
            out.append(f"{label}: {x:{fmt}} {unit} -> {y:{fmt}} {unit}".replace("  ", " "))

    sa, sb = {s.name: s for s in a.surfaces}, {s.name: s for s in b.surfaces}
    for name in sorted(set(sa) | set(sb)):
        if name not in sb:
            out.append(f"surface {name} removed")
        elif name not in sa:
            out.append(f"surface {name} added")
        else:
            for f in (
                "span",
                "root_chord",
                "tip_chord",
                "sweep_deg",
                "dihedral_deg",
                "twist_deg",
                "incidence_deg",
                "x",
            ):
                num(
                    f"{name} {f.replace('_deg', '').replace('_', ' ')}",
                    getattr(sa[name], f),
                    getattr(sb[name], f),
                    "°" if f.endswith("_deg") else "m",
                )
            if sa[name].airfoil != sb[name].airfoil:
                out.append(f"{name} airfoil: {sa[name].airfoil} -> {sb[name].airfoil}")
    num("mass", a.mass_kg, b.mass_kg, "kg")
    num("centre of gravity", a.cg_x, b.cg_x, "m")
    if a.battery and b.battery:
        num("battery", a.battery.wh, b.battery.wh, "Wh")
    if a.propulsion and b.propulsion:
        num("motor power", a.propulsion.max_power_w, b.propulsion.max_power_w, "W")
    ca, cb = {c.id for c in a.components}, {c.id for c in b.components}
    out += [f"component {c} added" for c in sorted(cb - ca)] + [
        f"component {c} removed" for c in sorted(ca - cb)
    ]
    ea, eb = set(a.extensions), set(b.extensions)
    out += [f"extension {e} added" for e in sorted(eb - ea)] + [
        f"extension {e} removed" for e in sorted(ea - eb)
    ]
    return out
