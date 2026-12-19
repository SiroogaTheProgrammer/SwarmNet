"""Training data from the design solvers: random missions, random designs, exact labels.

Each sample is one call of ``synth.evaluate``: a mission, a family, an airfoil and a point of
the family's unit box, labelled with what the physics says (every constraint, the mass, the
power, the endurance, the stall speed...). Samples are written as JSON lines, one per design,
so a run can be stopped and continued (``--append``) and shards concatenated.

Deterministic: a sample's mission and design come from ``random.Random(seed * 1_000_003 + i)``,
so the same seed and index always give the same sample, whatever the number of workers.

    python -m swarmnet.design learn dataset --samples 200000 --out data/design/samples.jsonl

Not in the data: designs outside the families' boxes (the synthesis never goes there), and
the full aircraft analysis (``performance.analyse``), which ``synth.verify`` re-checks.
"""

from __future__ import annotations

import json
import math
import os
import random
import time
from collections.abc import Iterator
from concurrent.futures import ProcessPoolExecutor
from dataclasses import asdict, dataclass
from pathlib import Path

from ..synth.evaluate import evaluate
from ..synth.families import families
from ..synth.mission import Mission

FAMILIES = ("conventional", "twin_boom", "canard", "flying_wing", "delta")

# what every sample records from the metrics (the constraints are recorded whole)
METRICS = (
    "mass_kg",
    "battery_kg",
    "p_op_w",
    "endurance_min",
    "range_km",
    "v_stall",
    "v_op",
    "static_margin",
    "trim_knob_deg",
    "trim_alpha_deg",
    "cn_beta",
    "cl_beta",
    "ld_op",
    "stall_station",
)


def random_mission(rnd: random.Random) -> Mission:
    """A mission somebody could ask for: a small UAV from a palm-sized glider to a 3.5 m
    survey wing, loiter or cruise, endurance or range, any of the objectives."""
    lo = rnd.uniform(0.3, 1.2)
    hi = lo + rnd.uniform(0.4, 2.6)
    objective = rnd.choices(("min_mass", "min_power", "max_endurance"), (0.6, 0.2, 0.2))[0]
    payload = 0.0 if rnd.random() < 0.15 else math.exp(rnd.uniform(math.log(0.02), math.log(2.0)))
    by_range = rnd.random() < 0.2
    m = Mission(
        payload_kg=payload,
        endurance_min=0.0 if by_range else rnd.uniform(10.0, 150.0),
        range_km=rnd.uniform(5.0, 120.0) if by_range else 0.0,
        v_cruise_mps=0.0 if rnd.random() < 0.6 else rnd.uniform(9.0, 28.0),
        v_stall_max_mps=rnd.uniform(6.5, 16.0),
        max_span_m=hi,
        min_span_m=lo,
        alt_m=rnd.choice((0.0, 0.0, rnd.uniform(0.0, 3000.0))),
        climb_mps=rnd.uniform(1.0, 5.0),
        load_factor=rnd.uniform(3.0, 6.0),
        material=rnd.choice(("foam", "printed", "composite")),
        battery_wh_per_kg=rnd.uniform(130.0, 260.0),
        avionics_kg=rnd.uniform(0.05, 0.4),
        avionics_w=rnd.uniform(2.0, 15.0),
        max_mass_kg=rnd.uniform(0.5, 8.0) if objective == "max_endurance" or rnd.random() < 0.1 else 0.0,
        objective=objective,
    )
    assert not m.problems(), m.problems()
    return m


@dataclass(frozen=True)
class Sample:
    seed: int
    index: int
    family: str
    airfoil: str
    mission: dict
    u: list[float]
    ok: bool
    objective: float | None
    constraints: dict[str, float]
    metrics: dict[str, float]

    def to_json(self) -> str:
        return json.dumps(asdict(self), separators=(",", ":"))


def sample(seed: int, index: int, family: str | None = None) -> Sample:
    """Sample ``index`` of run ``seed``: its mission, family, airfoil and design, evaluated."""
    rnd = random.Random(seed * 1_000_003 + index)
    m = random_mission(rnd)
    fam_name = family or FAMILIES[index % len(FAMILIES)]
    fam = families(m.min_span_m, m.max_span_m)[fam_name]
    foil = rnd.choice(fam.airfoils)
    u = [rnd.random() for _ in fam.variables]
    r = evaluate(fam, u, m, foil)
    finite = r.ok and math.isfinite(r.objective)
    return Sample(
        seed,
        index,
        fam_name,
        foil,
        asdict(m),
        u,
        finite,
        r.objective if finite else None,
        {k: float(v) for k, v in r.constraints.items()} if finite else {},
        {k: float(r.metrics[k]) for k in METRICS if k in r.metrics} if finite else {},
    )


def _chunk(seed: int, start: int, stop: int, family: str | None) -> list[str]:
    return [sample(seed, i, family).to_json() for i in range(start, stop)]


def generate(
    out: Path,
    samples: int,
    seed: int = 0,
    jobs: int = 0,
    family: str | None = None,
    append: bool = False,
    chunk: int = 200,
    progress=None,
) -> dict:
    """Write ``samples`` samples to ``out`` (JSON lines); with ``append``, continue after the
    ones already there. Returns counts and the time taken."""
    out.parent.mkdir(parents=True, exist_ok=True)
    have = 0
    if append and out.exists():
        with out.open(encoding="utf-8") as f:
            have = sum(1 for _ in f)
    t0 = time.time()
    jobs = jobs or os.cpu_count() or 1
    ranges = [(s, min(s + chunk, samples)) for s in range(have, samples, chunk)]
    written = failed = 0
    with out.open("a" if append else "w", encoding="utf-8") as f:
        if jobs == 1:
            results: Iterator[list[str]] = (_chunk(seed, a, b, family) for a, b in ranges)
        else:
            pool = ProcessPoolExecutor(max_workers=jobs)
            results = pool.map(_chunk, *zip(*[(seed, a, b, family) for a, b in ranges], strict=True))
        try:
            for lines in results:  # in order, so the file is the same for any number of workers
                for line in lines:
                    f.write(line + "\n")
                    written += 1
                    failed += '"ok":false' in line
                f.flush()
                if progress:
                    progress({"done": have + written, "of": samples, "seconds": time.time() - t0})
        finally:
            if jobs != 1:
                pool.shutdown()
    return {"written": written, "failed": failed, "total": have + written, "seconds": time.time() - t0}


def read(path: Path) -> Iterator[Sample]:
    with Path(path).open(encoding="utf-8") as f:
        for line in f:
            if line.strip():
                yield Sample(**json.loads(line))
