"""What the aircraft has to do: the mission the synthesis designs for.

A ``Mission`` is the only input the designer gives. Everything else (span, chords, sweep,
tail sizes, battery, motor, where the wing sits on the fuselage) is chosen by the optimizer.

Families are the generic layouts the optimizer may use. Each is a fixed topology with free
proportions: "conventional" is a tube with the wing in front and the tail behind (a crop
duster or an airliner), "flying_wing" is a swept tailless wing (a B-2 style wing), "delta" is a
low-aspect-ratio tailless wing (an F-117 or a Vulcan style planform), and so on. A family
fixes *which* surfaces exist; the optimizer fixes *their* sizes.
"""

from __future__ import annotations

import math
import tomllib
from dataclasses import dataclass, fields
from pathlib import Path

FAMILIES = ("conventional", "twin_boom", "canard", "flying_wing", "delta")
OBJECTIVES = ("min_mass", "min_power", "max_endurance")
MATERIALS = ("foam", "printed", "composite")


@dataclass(frozen=True)
class Mission:
    payload_kg: float = 0.3
    endurance_min: float = 45.0  # required at v_cruise (or at the loiter speed when v_cruise is 0)
    range_km: float = 0.0  # optional, at the best-range speed
    v_cruise_mps: float = 0.0  # 0: loiter (minimum power, kept 30 % above stall)
    v_stall_max_mps: float = 11.0  # hand launch and belly landing
    max_span_m: float = 2.0
    min_span_m: float = 0.5
    alt_m: float = 0.0
    climb_mps: float = 3.0  # sustained climb the motor is sized for
    load_factor: float = 4.0  # limit load the spar is sized for (ultimate = 1.5 x this)
    material: str = "printed"
    battery_wh_per_kg: float = 160.0  # pack level: LiPo ~150, Li-ion 18650/21700 ~200-240
    avionics_kg: float = 0.18  # flight controller, GNSS, radios, companion, wiring
    avionics_w: float = 7.0
    max_mass_kg: float = 0.0  # cap on take-off mass (needed for max_endurance)
    objective: str = "min_mass"

    def problems(self) -> list[str]:
        """Inputs that make no sense, in words. Empty when the mission is valid."""
        out = []
        if self.objective not in OBJECTIVES:
            out.append(f"objective {self.objective!r} is not one of {', '.join(OBJECTIVES)}")
        if self.material not in MATERIALS:
            out.append(f"material {self.material!r} is not one of {', '.join(MATERIALS)}")
        if self.payload_kg < 0:
            out.append("payload must be zero or more")
        if not 0 < self.min_span_m < self.max_span_m:
            out.append("need 0 < min span < max span")
        if self.v_stall_max_mps <= 3:
            out.append("stall speed limit must be above 3 m/s")
        if self.v_cruise_mps and self.v_cruise_mps < 1.3 * 3:
            out.append("cruise speed is too low to fly")
        if self.endurance_min < 0 or self.range_km < 0:
            out.append("endurance and range must be zero or more")
        if self.objective == "max_endurance" and self.max_mass_kg <= 0:
            out.append("max_endurance needs max_mass_kg (otherwise a bigger battery always wins)")
        if self.battery_wh_per_kg <= 0 or not math.isfinite(self.battery_wh_per_kg):
            out.append("battery specific energy must be positive")
        if self.load_factor < 1.5:
            out.append("load factor below 1.5 g is not a flyable structure")
        return out


def load_mission(path: Path) -> Mission:
    """A mission from a TOML file: the fields of ``Mission`` under ``[mission]``."""
    raw = tomllib.loads(Path(path).read_text(encoding="utf-8")).get("mission", {})
    known = {f.name for f in fields(Mission)}
    unknown = set(raw) - known
    if unknown:
        raise ValueError(f"{path}: unknown mission field(s) {', '.join(sorted(unknown))}")
    return Mission(**raw)
