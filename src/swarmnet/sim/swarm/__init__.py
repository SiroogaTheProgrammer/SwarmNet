"""Multi-drone simulation: N drone backbones + ground station in one world, recordable for the viewer."""

from .recorder import Recorder
from .runner import SwarmResult, SwarmSim, evaluate_swarm, run_swarm
from .scenario import SwarmScenario, is_swarm, load_swarm

__all__ = [
    "Recorder",
    "SwarmResult",
    "SwarmScenario",
    "SwarmSim",
    "evaluate_swarm",
    "is_swarm",
    "load_swarm",
    "run_swarm",
]
