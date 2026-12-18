"""Drone models (designs) and units (physical aircraft), read from ``fleet/``.

A **model** is a design with a name and a code name (``Kestrel``, ``KST``). Every change is a
new **revision**, one TOML file each: ``fleet/models/<CODE>/rev-NNN.toml``. A **unit** is one
aircraft built to a model revision: ``fleet/units/<TAIL>.toml``, with its logbook.

Axes: x aft from the datum (usually the nose), y to the right wing, z up. Metres, kilograms.
Lifting surfaces are trapezoids described from their root: a wing has its root on the
centreline and is mirrored; a fin is vertical and not mirrored; winglets are vertical, mirrored
and start at their own ``y``.
"""

from __future__ import annotations

import math
import re
import tomllib
from dataclasses import dataclass, field
from pathlib import Path

MODEL_TYPES = ("fixed_wing", "flying_wing", "quadplane", "multirotor")
SURFACE_ROLES = ("wing", "htail", "vtail", "fin")
UNIT_STATUSES = ("building", "active", "grounded", "retired", "example")
LOG_KINDS = ("built", "flight", "software", "repair", "parts", "incident", "inspection", "note", "retired")


@dataclass(frozen=True)
class Surface:
    name: str
    role: str
    x: float  # leading edge of the root chord
    span: float  # wing/tail: tip to tip when mirrored; fin: height
    root_chord: float
    tip_chord: float
    y: float = 0.0
    z: float = 0.0
    sweep_deg: float = 0.0  # leading-edge sweep
    dihedral_deg: float = 0.0
    twist_deg: float = 0.0  # tip incidence minus root incidence (negative = washout)
    incidence_deg: float = 0.0
    airfoil: str = "naca0012"
    mirror: bool = True
    vertical: bool = False
    controls: tuple[str, ...] = ()

    @property
    def semi_span(self) -> float:
        return self.span / 2 if self.mirror and not self.vertical else self.span

    @property
    def area(self) -> float:
        n = 2 if self.mirror else 1
        return n * self.semi_span * (self.root_chord + self.tip_chord) / 2

    @property
    def aspect_ratio(self) -> float:
        if self.vertical:  # per panel: a fin, or one of a pair of winglets
            return self.span**2 / (self.area / (2 if self.mirror else 1))
        return self.span**2 / self.area

    @property
    def taper(self) -> float:
        return self.tip_chord / self.root_chord

    @property
    def mac(self) -> float:
        """Mean aerodynamic chord."""
        lam = self.taper
        return 2 / 3 * self.root_chord * (1 + lam + lam * lam) / (1 + lam)

    @property
    def mac_y(self) -> float:
        """Spanwise station of the mean aerodynamic chord (from the root)."""
        lam = self.taper
        return self.semi_span / 3 * (1 + 2 * lam) / (1 + lam)

    @property
    def mac_x(self) -> float:
        """Leading edge of the mean aerodynamic chord."""
        return self.x + self.mac_y * math.tan(math.radians(self.sweep_deg))


@dataclass(frozen=True)
class MassItem:
    name: str
    kg: float
    x: float
    z: float = 0.0


@dataclass(frozen=True)
class Component:
    """A piece of on-board hardware. ``provides`` names the sensors and links extensions can
    ask for (``Manifest.requires_sensors``), e.g. ``("camera.eo",)``."""

    id: str
    name: str
    kg: float = 0.0
    x: float = 0.0
    provides: tuple[str, ...] = ()


PROP_ROTATIONS = ("", "right", "left", "outboard", "inboard")


@dataclass(frozen=True)
class Propulsion:
    """The cruise motor(s) and propeller(s). Where a prop sits and which way it turns matter to
    the flight model (thrust line, torque, slipstream over the wing and tail); every field
    after ``prop`` is optional and, left out, is worked out as ``prop_discs`` says."""

    max_power_w: float  # electrical, cruise motor(s)
    static_thrust_n: float
    prop_efficiency: float = 0.65
    motor_efficiency: float = 0.85
    motor: str = ""
    prop: str = ""
    count: int | None = None  # props; None: the "2 x" of ``motor`` or ``prop``, else one
    diameter_m: float | None = None  # None: from ``prop`` ("9x5" is a 9 inch prop)
    x: float | None = None  # disc centre, model axes; None: the cruise motor's mass item
    y: float | None = None  # a pair sits at +-y; None: on the centreline (one prop)
    z: float | None = None
    # "right" / "left": clockwise / anticlockwise seen from behind; a pair turns "outboard" or
    # "inboard" (the tops of the discs moving away from or toward the fuselage). "" : right
    # for a tractor, left for a pusher (a standard motor turned round), outboard for a pair
    rotation: str = ""
    down_thrust_deg: float = 0.0  # thrust line tilted down from the x axis
    right_thrust_deg: float = 0.0  # ... and to the right


@dataclass(frozen=True)
class Fuselage:
    """The body, for its pitching moment (it moves the neutral point forward). Optional: a
    model without one is analysed with the lifting surfaces alone."""

    length: float  # nose to tail, m
    width: float  # widest, m
    x: float = 0.0  # station of the nose


@dataclass(frozen=True)
class Battery:
    wh: float
    kg: float
    x: float
    usable_fraction: float = 0.8
    name: str = ""


@dataclass(frozen=True)
class LiftRotors:
    """Quadplane vertical lift: ``count`` rotors of ``diameter_m``."""

    count: int
    diameter_m: float
    figure_of_merit: float = 0.6
    max_power_w: float = 0.0  # electrical, all rotors together
    motor_efficiency: float = 0.85


@dataclass(frozen=True)
class PropDisc:
    """One propeller as the analyses use it (``prop_discs``)."""

    x: float  # disc centre, model axes (x aft, y right, z up), m
    y: float
    z: float
    diameter: float  # m
    hand: int  # +1 turns clockwise seen from behind (right-hand about the flight direction), -1 not
    pusher: bool
    stated: bool  # False: the position is a guess (no x / y in [propulsion], no motor mass item)


def prop_inches(prop: str) -> float | None:
    """Diameter in inches from a prop name: "9x5", "10x4.7", "2 x 9x5 folding" (the count's
    "2 x" is spaced, a size is not), "8 x 6 pusher"."""
    m = re.search(r"(\d+(?:\.\d+)?)x\d", prop or "") or re.search(r"(\d+(?:\.\d+)?)\s*x\s*\d", prop or "")
    return float(m[1]) if m else None


def prop_count(p: Propulsion) -> int:
    if p.count:
        return p.count
    for text in (p.motor, p.prop):
        m = re.match(r"\s*(\d+)\s*x\s", text or "")
        if m:
            return int(m[1])
    return 1


def _cruise_motor(model: Model) -> MassItem | None:
    for i in model.mass_items:
        if re.search(r"motor", i.name, re.I) and not re.search(r"lift|vtol|rotor", i.name, re.I):
            return i
    return None


def prop_discs(model: Model) -> tuple[PropDisc, ...]:
    """The cruise propellers: what ``[propulsion]`` states, the rest worked out. The size comes
    from the prop name (else from the power); the station from the cruise motor's mass item
    (else just ahead of the fuselage or wing); one prop sits on the centreline (on the body
    axis if there is a fuselage), a pair at +-``y`` (else at 22 % of the span, a guess). A prop
    is a pusher if the name says so or it sits behind mid-chord."""
    p = model.propulsion
    if p is None or model.type == "multirotor":
        return ()
    w = model.wing
    n = prop_count(p)
    d_in = prop_inches(p.prop)
    dia = p.diameter_m or (d_in * 0.0254 if d_in else min(0.35, 0.12 + 0.0006 * p.max_power_w / n))
    motor = _cruise_motor(model)
    f = model.fuselage
    if p.x is not None:
        x = p.x
    elif motor is not None:
        x = motor.x
    else:
        x = (f.x - 0.03) if f else w.x - 0.06
    pusher = "pusher" in f"{p.prop} {p.motor}".lower() or x > w.x + 0.5 * w.root_chord
    if p.z is not None:
        z = p.z
    elif motor is not None and motor.z:
        z = motor.z
    else:
        z = 0.0 if (f and n == 1) else w.z
    if n == 1:
        ys = [p.y or 0.0]
    else:
        y0 = p.y if p.y is not None else 0.22 * w.span / max(1, n // 2)  # inner pair; others outboard
        ys = [y0 * (1 if i % 2 == 0 else -1) * (1 + i // 2) for i in range(n)]
    rot = p.rotation or ("outboard" if n > 1 else "left" if pusher else "right")
    out = []
    for y in ys:
        if rot in ("right", "left"):
            hand = 1 if rot == "right" else -1
        else:  # a right-hand prop on the right wing turns its top outboard
            side = 1 if y >= 0 else -1
            hand = side if rot == "outboard" else -side
        stated = (p.x is not None or motor is not None) and (n == 1 or p.y is not None)
        out.append(PropDisc(x, y, z, dia, hand, pusher, stated))
    return tuple(out)


@dataclass(frozen=True)
class Model:
    name: str
    codename: str
    type: str
    revision: int
    surfaces: tuple[Surface, ...]
    masses: tuple[MassItem, ...] = ()
    components: tuple[Component, ...] = ()
    propulsion: Propulsion | None = None
    battery: Battery | None = None
    lift_rotors: LiftRotors | None = None
    fuselage: Fuselage | None = None
    extensions: tuple[str, ...] = ()
    autopilot: str = "undecided"
    parasite_cda_m2: float = 0.004  # drag area of everything but the lifting surfaces (fuselage, gear, booms)
    avionics_w: float = 6.0  # electrical power for flight controller, computer, radios, sensors
    date: str = ""
    notes: str = ""
    path: str = ""

    # ---------------------------------------------------------------- derived
    @property
    def wing(self) -> Surface:
        return next(s for s in self.surfaces if s.role == "wing")

    @property
    def mass_items(self) -> list[MassItem]:
        items = list(self.masses)
        items += [MassItem(c.name or c.id, c.kg, c.x) for c in self.components if c.kg > 0]
        if self.battery:
            items.append(MassItem(self.battery.name or "battery", self.battery.kg, self.battery.x))
        return items

    @property
    def mass_kg(self) -> float:
        return sum(m.kg for m in self.mass_items)

    @property
    def cg_x(self) -> float:
        m = self.mass_kg
        return sum(i.kg * i.x for i in self.mass_items) / m if m > 0 else 0.0

    @property
    def wing_loading(self) -> float:
        """kg per square metre of wing."""
        return self.mass_kg / self.wing.area

    @property
    def sensors(self) -> set[str]:
        return {p for c in self.components for p in c.provides}


@dataclass(frozen=True)
class LogEntry:
    date: str
    kind: str
    text: str
    hours: float = 0.0  # flight time for a "flight" entry
    software: str = ""  # version, for a "software" entry


@dataclass(frozen=True)
class Unit:
    tail: str
    model: str  # codename
    revision: int
    node_id: int
    status: str = "active"
    name: str = ""
    serial: str = ""
    log: tuple[LogEntry, ...] = ()
    path: str = ""

    @property
    def flight_hours(self) -> float:
        return sum(e.hours for e in self.log if e.kind == "flight")


# ---------------------------------------------------------------- reading
def _tuple(v) -> tuple:
    return tuple(v) if isinstance(v, list) else (v,) if isinstance(v, str) and v else ()


def _build(cls, raw: dict, where: str, **fixed):
    names = {f for f in cls.__dataclass_fields__}  # type: ignore[attr-defined]
    unknown = set(raw) - names
    if unknown:
        raise ValueError(f"{where}: unknown field(s) {', '.join(sorted(unknown))}")
    kw = {k: (_tuple(v) if isinstance(v, list) else v) for k, v in raw.items()}
    kw.update(fixed)
    try:
        return cls(**kw)
    except TypeError as e:
        raise ValueError(f"{where}: {e}") from None


def load_model(path: Path) -> Model:
    return model_from_toml(path.read_text(encoding="utf-8"), str(path))


def model_from_toml(text: str, where: str = "<model>") -> Model:
    """A model from the text of a revision file (what ``load_model`` reads from disk): the app
    sends edited text this way to re-mesh and re-analyse it before anything is saved."""
    raw = tomllib.loads(text)
    head = dict(raw.get("model", {}))
    surfaces = tuple(_build(Surface, s, f"{where} [[surface]]") for s in raw.get("surface", []))
    masses = tuple(_build(MassItem, m, f"{where} [[mass]]") for m in raw.get("mass", []))
    comps = tuple(_build(Component, c, f"{where} [[component]]") for c in raw.get("component", []))
    prop = _build(Propulsion, raw["propulsion"], f"{where} [propulsion]") if "propulsion" in raw else None
    bat = _build(Battery, raw["battery"], f"{where} [battery]") if "battery" in raw else None
    lift = _build(LiftRotors, raw["lift_rotors"], f"{where} [lift_rotors]") if "lift_rotors" in raw else None
    fus = _build(Fuselage, raw["fuselage"], f"{where} [fuselage]") if "fuselage" in raw else None
    exts = tuple(raw.get("software", {}).get("extensions", []))
    return _build(
        Model,
        head,
        f"{where} [model]",
        surfaces=surfaces,
        masses=masses,
        components=comps,
        propulsion=prop,
        battery=bat,
        lift_rotors=lift,
        fuselage=fus,
        extensions=exts,
        path=where if where != "<model>" else "",
    )


def load_unit(path: Path) -> Unit:
    raw = tomllib.loads(path.read_text(encoding="utf-8"))
    where = str(path)
    log = tuple(_build(LogEntry, e, f"{where} [[log]]") for e in raw.get("log", []))
    return _build(Unit, dict(raw.get("unit", {})), f"{where} [unit]", log=log, path=where)


@dataclass
class Fleet:
    """Every model revision and unit under a ``fleet/`` folder."""

    root: Path
    models: dict[str, list[Model]] = field(default_factory=dict)  # codename -> revisions, oldest first
    units: list[Unit] = field(default_factory=list)
    errors: list[str] = field(default_factory=list)  # files that could not be read

    @classmethod
    def load(cls, root: Path) -> Fleet:
        fleet = cls(Path(root))
        for path in sorted((fleet.root / "models").glob("*/rev-*.toml")):
            try:
                m = load_model(path)
            except (ValueError, tomllib.TOMLDecodeError) as e:
                fleet.errors.append(str(e))
                continue
            fleet.models.setdefault(m.codename, []).append(m)
        for revs in fleet.models.values():
            revs.sort(key=lambda m: m.revision)
        for path in sorted((fleet.root / "units").glob("*.toml")):
            try:
                fleet.units.append(load_unit(path))
            except (ValueError, tomllib.TOMLDecodeError) as e:
                fleet.errors.append(str(e))
        return fleet

    def latest(self, codename: str) -> Model:
        return self.models[codename][-1]

    def revision(self, codename: str, rev: int) -> Model | None:
        return next((m for m in self.models.get(codename, []) if m.revision == rev), None)
