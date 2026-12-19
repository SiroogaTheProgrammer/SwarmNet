"""The mission-to-design generator (``design/learn/generator.py``)."""

from __future__ import annotations

import pytest

from swarmnet.design.learn import generator
from swarmnet.design.learn.search import plan
from swarmnet.design.learn.surrogate import Surrogate
from swarmnet.design.synth.evaluate import evaluate
from swarmnet.design.synth.families import families
from swarmnet.design.synth.mission import Mission


def _flat(n_in: int, outs: list[float]) -> dict:
    """A network that ignores its inputs and returns ``outs``."""
    return {
        "layers": [{"w": [[0.0] * n_in for _ in outs], "b": list(outs)}],
        "x_mean": [0.0] * n_in, "x_std": [1.0] * n_in,
        "y_mean": [0.0] * len(outs), "y_std": [1.0] * len(outs),
    }  # fmt: skip


def test_proposals_stay_in_the_box_and_seed_the_plan():
    fam = families(0.6, 2.0)["conventional"]
    m = Mission()
    n_in = len(generator.features(fam, m, fam.airfoils[0]))
    gen = generator.Generator({"families": {"conventional": _flat(n_in, [1.4, -0.3] + [0.5] * 6)}})
    u = gen.propose(fam, m, fam.airfoils[0])
    assert u[:2] == [1.0, 0.0] and len(u) == len(fam.variables)

    class Bowl:  # a surrogate whose optimum is the generator's proposal
        def predict(self, fam, mission, foil, v):
            return 1 + sum((a - b) ** 2 for a, b in zip(v, u, strict=True)), {"g": -1.0}

    p = plan(Bowl(), fam, m, [fam.airfoils[0]], 2, candidates=0, polish=1, seeds={fam.airfoils[0]: u})
    assert max(abs(a - b) for a, b in zip(p.starts[fam.airfoils[0]][0], u, strict=True)) < 1e-6


@pytest.mark.skipif(Surrogate.load() is None, reason="no trained surrogate")
def test_an_optimum_record_is_the_real_solvers_verdict():
    rec = generator.optimum(11, 0, ("conventional",))
    m = Mission(**rec["mission"])
    fam = families(m.min_span_m, m.max_span_m)["conventional"]
    assert set(rec["families"]["conventional"]) == set(fam.airfoils)
    foil, r = next(iter(rec["families"]["conventional"].items()))
    real = evaluate(fam, r["u"], m, foil)
    assert r["violation"] == pytest.approx(max(real.constraints.values()), abs=1e-3)


GEN = generator.Generator.load()


@pytest.mark.skipif(GEN is None or Surrogate.load() is None, reason="no trained generator")
def test_one_polish_from_the_generators_design_finds_the_full_searchs_optimum():
    """For missions it never saw, the generator's design polished once on the surrogate reaches
    the optimum of the full search (600 candidates, several polished) at a tenth of the cost."""
    import math
    import random

    from swarmnet.design.learn.dataset import random_mission

    sur = Surrogate.load()
    same = total = 0
    for k in range(6):
        m = random_mission(random.Random(424242 + k))
        fam = families(m.min_span_m, m.max_span_m)["conventional"]
        foil = fam.airfoils[0]
        seeded = plan(sur, fam, m, [foil], 1, candidates=0, polish=1, seeds={foil: GEN.propose(fam, m, foil)})
        full = plan(sur, fam, m, [foil], 1)
        if not math.isfinite(full.predicted[foil]):
            continue
        total += 1
        same += seeded.predicted[foil] <= full.predicted[foil] + 0.01 * abs(full.predicted[foil])
    assert total >= 4 and same >= total - 1
