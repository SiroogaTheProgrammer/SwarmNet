"""A learned stand-in for ``synth.evaluate``: every constraint and the objective of a design in
a fraction of a millisecond instead of tens.

One network per family, trained on ``dataset`` samples (``tools/train_design_nets.py``). It
predicts the physical figures (mass, power, endurance, range and stall speed, on a log scale)
and the family's other constraints directly; the mission's own constraints (endurance, range,
stall, cruise above stall, mass cap) are then formed exactly as ``synth.evaluate`` forms them,
so the network never has to learn the mission's arithmetic.

Synthesis uses it two ways (``synth --surrogate``): to choose its starting points (thousands
of candidates screened, the best few optimised on the surrogate) and to rank the airfoils
(the clearly worse ones get one real start instead of several). The real solver then
optimises from those starts and certifies the result: the surrogate never decides.
"""

from __future__ import annotations

import json
import math
from functools import cache
from pathlib import Path

from ..synth.evaluate import LOITER_STALL_MARGIN
from ..synth.families import Family
from ..synth.mission import Mission
from .nets import MLP

WEIGHTS = Path(__file__).with_name("surrogate.json")
LOGGED = ("mass_kg", "p_op_w", "endurance_min", "range_km", "v_stall")
G_CLIP = 3.0  # constraints are learned clipped: past this they are just "badly violated"
MATERIALS = ("foam", "printed", "composite")


def mission_features(m: Mission) -> list[float]:
    """The mission as network inputs (scaled to order one; the network standardises them)."""
    return [
        math.log1p(m.payload_kg),
        m.endurance_min / 100,
        m.range_km / 100,
        m.v_cruise_mps / 20,
        m.v_stall_max_mps / 10,
        m.min_span_m,
        m.max_span_m,
        m.alt_m / 1000,
        m.climb_mps / 3,
        m.load_factor / 4,
        m.battery_wh_per_kg / 200,
        m.avionics_kg,
        m.avionics_w / 10,
        math.log1p(m.max_mass_kg),
        *[1.0 if m.material == x else 0.0 for x in MATERIALS],
    ]


def features(family: Family, mission: Mission, airfoil: str, u: list[float]) -> list[float]:
    return [*u, *[1.0 if airfoil == a else 0.0 for a in family.airfoils], *mission_features(mission)]


def targets(family_name: str, constraints: dict, metrics: dict) -> dict[str, float]:
    """What the network learns from one sample: logged figures and the family's own constraints."""
    out = {f"log_{k}": math.log(max(metrics[k], 1e-3)) for k in LOGGED if k in metrics}
    for k, v in constraints.items():
        if k not in MISSION_CONSTRAINTS:
            out[k] = max(-G_CLIP, min(G_CLIP, v))
    return out


MISSION_CONSTRAINTS = ("endurance", "range", "stall_speed", "cruise_above_stall", "max_mass")


def mission_constraints(m: Mission, fig: dict[str, float]) -> dict[str, float]:
    """``synth.evaluate``'s mission constraints from the figures."""
    g = {}
    if m.endurance_min > 0:
        g["endurance"] = (m.endurance_min - fig["endurance_min"]) / m.endurance_min
    if m.range_km > 0:
        g["range"] = (m.range_km - fig["range_km"]) / m.range_km
    g["stall_speed"] = (fig["v_stall"] - m.v_stall_max_mps) / m.v_stall_max_mps
    if m.v_cruise_mps > 0:
        g["cruise_above_stall"] = (LOITER_STALL_MARGIN * fig["v_stall"] - m.v_cruise_mps) / m.v_cruise_mps
    if m.max_mass_kg > 0:
        g["max_mass"] = (fig["mass_kg"] - m.max_mass_kg) / m.max_mass_kg
    return g


def objective(m: Mission, fig: dict[str, float]) -> float:
    if m.objective == "min_mass":
        return fig["mass_kg"]
    if m.objective == "min_power":
        return fig["p_op_w"]
    return -fig["endurance_min"]


class Surrogate:
    """The trained networks, one per family."""

    def __init__(self, data: dict):
        self.nets = {fam: MLP(d) for fam, d in data["families"].items()}
        self.meta = data.get("meta", {})

    @classmethod
    def load(cls, path: Path = WEIGHTS) -> Surrogate | None:
        return _load(str(path))

    def has(self, family: str) -> bool:
        return family in self.nets

    def predict(self, family: Family, mission: Mission, airfoil: str, u: list[float]) -> tuple[float, dict]:
        """(objective, constraints) as ``synth.evaluate`` would give them, predicted."""
        net = self.nets[family.name]
        y = dict(zip(net.outputs, net(features(family, mission, airfoil, u)), strict=True))
        fig = {k: math.exp(y[f"log_{k}"]) for k in LOGGED}
        g = {k: v for k, v in y.items() if not k.startswith("log_")}
        g |= mission_constraints(mission, fig)
        return objective(mission, fig), g

    def figures(self, family: Family, mission: Mission, airfoil: str, u: list[float]) -> dict[str, float]:
        net = self.nets[family.name]
        y = dict(zip(net.outputs, net(features(family, mission, airfoil, u)), strict=True))
        return {k: math.exp(y[f"log_{k}"]) for k in LOGGED}


@cache
def _load(path: str) -> Surrogate | None:
    p = Path(path)
    if not p.exists():
        return None
    return Surrogate(json.loads(p.read_text(encoding="utf-8")))
