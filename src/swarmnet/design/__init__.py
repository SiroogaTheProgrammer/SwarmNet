"""Design layer: your drone models and units, and their aerodynamics.

* ``model``: models (designs, one TOML per revision) and units (physical aircraft + logbook)
  read from ``fleet/``;
* ``checks``: validation, and hardware-vs-extension matching;
* ``airfoils``, ``vlm``, ``performance``: section data, the vortex-lattice solver and the
  flight-performance report.

Standard library only; depends on ``contracts`` alone. The simulator reads it; the desktop
app runs ``python -m swarmnet.design ... --json``.
"""

from .checks import Finding, check_fleet, check_model, diff_models
from .model import (
    Battery,
    Component,
    Fleet,
    Fuselage,
    LiftRotors,
    LogEntry,
    MassItem,
    Model,
    Propulsion,
    Surface,
    Unit,
)
from .performance import analyse

__all__ = [
    "Battery",
    "Component",
    "Finding",
    "Fleet",
    "Fuselage",
    "LiftRotors",
    "LogEntry",
    "MassItem",
    "Model",
    "Propulsion",
    "Surface",
    "Unit",
    "analyse",
    "check_fleet",
    "check_model",
    "diff_models",
]
