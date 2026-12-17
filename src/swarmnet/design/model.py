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


@dataclass(frozen=True)
class Propulsion:
    max_power_w: float  # electrical, cruise motor(s)
    static_thrust_n: float
    prop_efficiency: float = 0.65
    motor_efficiency: float = 0.85
    motor: str = ""
    prop: str = ""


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
