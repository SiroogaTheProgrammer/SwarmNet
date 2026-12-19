"""Mission in, design out: a network per family that proposes the optimal design of each
airfoil for a mission at once, with no search.

Training data (``optima``): random missions (``dataset.random_mission``), each optimised
for every family and airfoil on the surrogate (``search.plan``: screened candidates, the best
polished by SQP), and the optimum then run once through the real solver (``synth.evaluate``),
which records whether it is truly feasible and its true objective. The generator learns the
mission -> optimum map from the samples the real solver found feasible
(``tools/train_design_nets.py generator``).

In synthesis (``synth --surrogate``) the generator's design for each airfoil is the first
candidate the surrogate polishes (``search.plan``'s ``seeds``), so a mission is often solved
from its first start; the real solver still optimises from there and certifies the winner.
"""

from __future__ import annotations

import json
import math
import os
import random
import time
from concurrent.futures import ProcessPoolExecutor
from dataclasses import asdict
from functools import cache
from pathlib import Path

from ..synth.evaluate import evaluate
from ..synth.families import Family, families
from ..synth.mission import Mission
from .dataset import FAMILIES, random_mission
from .nets import MLP
from .surrogate import Surrogate, mission_features

WEIGHTS = Path(__file__).with_name("generator.json")
FEASIBLE = 1e-3  # the real solver's constraints at the surrogate's optimum, unpolished


def features(family: Family, mission: Mission, airfoil: str) -> list[float]:
    return [*[1.0 if airfoil == a else 0.0 for a in family.airfoils], *mission_features(mission)]


def optimum(seed: int, index: int, family_names: tuple[str, ...] = FAMILIES) -> dict:
    """Mission ``index`` of run ``seed``, optimised on the surrogate for every family and
    airfoil, each optimum checked once by the real solver."""
    from .search import plan

    sur = Surrogate.load()
    if sur is None:
        raise RuntimeError("no surrogate weights: train it first (tools/train_design_nets.py surrogate)")
    m = random_mission(random.Random(seed * 1_000_003 + index + 500_000_000))
    fams = families(m.min_span_m, m.max_span_m)
    out: dict = {"seed": seed, "index": index, "mission": asdict(m), "families": {}}
    for name in family_names:
        fam = fams[name]
        if not sur.has(name):
            continue
        p = plan(sur, fam, m, list(fam.airfoils), 1, seed=index, candidates=300, polish=2)
        per = {}
        for foil in fam.airfoils:
            u = p.starts[foil][0]
            r = evaluate(fam, u, m, foil)
            per[foil] = {
                "u": [round(v, 5) for v in u],
                "predicted": p.predicted[foil] if math.isfinite(p.predicted[foil]) else None,
                "objective": r.objective if r.ok and math.isfinite(r.objective) else None,
                "violation": max(r.constraints.values()) if r.ok and r.constraints else None,
            }
        out["families"][name] = per
    return out


def _chunk(seed: int, start: int, stop: int) -> list[str]:
    return [json.dumps(optimum(seed, i), separators=(",", ":")) for i in range(start, stop)]


def generate_optima(
    out: Path, missions: int, seed: int = 0, jobs: int = 0, append: bool = False, progress=None
):
    out.parent.mkdir(parents=True, exist_ok=True)
    have = 0
    if append and out.exists():
        with out.open(encoding="utf-8") as f:
            have = sum(1 for _ in f)
    t0 = time.time()
    ranges = [(s, min(s + 4, missions)) for s in range(have, missions, 4)]
    written = 0
    with (
        out.open("a" if append else "w", encoding="utf-8") as f,
        ProcessPoolExecutor(max_workers=jobs or os.cpu_count() or 1) as pool,
    ):
        for lines in pool.map(_chunk, [seed] * len(ranges), *zip(*ranges, strict=True)):
            for line in lines:
                f.write(line + "\n")
            written += len(lines)
            f.flush()
            if progress:
                progress({"done": have + written, "of": missions, "seconds": time.time() - t0})
    return {"written": written, "total": have + written, "seconds": time.time() - t0}


class Generator:
    def __init__(self, data: dict):
        self.nets = {fam: MLP(d) for fam, d in data["families"].items()}
        self.meta = data.get("meta", {})

    @classmethod
    def load(cls, path: Path = WEIGHTS) -> Generator | None:
        return _load(str(path))

    def has(self, family: str) -> bool:
        return family in self.nets

    def propose(self, family: Family, mission: Mission, airfoil: str) -> list[float]:
        """The design (unit box) the generator expects to be optimal."""
        u = self.nets[family.name](features(family, mission, airfoil))
        return [min(1.0, max(0.0, v)) for v in u]


@cache
def _load(path: str) -> Generator | None:
    p = Path(path)
    if not p.exists():
        return None
    return Generator(json.loads(p.read_text(encoding="utf-8")))
