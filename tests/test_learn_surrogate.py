"""The learned surrogate (``design/learn``): its arithmetic is synthesis's, its network is the
trainer's, and synthesis with it still answers to the real physics."""

from __future__ import annotations

import math
import random
import statistics

import pytest

from swarmnet.design.learn import dataset, search
from swarmnet.design.learn.nets import MLP
from swarmnet.design.learn.surrogate import (
    MISSION_CONSTRAINTS,
    Surrogate,
    mission_constraints,
    objective,
    targets,
)
from swarmnet.design.synth.core import FEASIBLE, synthesize
from swarmnet.design.synth.families import families
from swarmnet.design.synth.mission import Mission


def test_mlp_is_the_trainers_network():
    """Standardise, tanh hidden layers, linear out, de-standardise: by hand on a 2-2-1 net."""
    d = {
        "layers": [{"w": [[1.0, -2.0], [0.5, 0.25]], "b": [0.1, -0.2]}, {"w": [[2.0, -1.0]], "b": [0.3]}],
        "x_mean": [1.0, 2.0],
        "x_std": [2.0, 4.0],
        "y_mean": [10.0],
        "y_std": [3.0],
    }
    x = [3.0, -2.0]
    h0 = [(3 - 1) / 2, (-2 - 2) / 4]
    h1 = [math.tanh(0.1 + h0[0] - 2 * h0[1]), math.tanh(-0.2 + 0.5 * h0[0] + 0.25 * h0[1])]
    want = (0.3 + 2 * h1[0] - h1[1]) * 3 + 10
    assert MLP(d)(x) == pytest.approx([want], rel=1e-12)


def test_mission_constraints_and_objective_are_evaluates_own():
    """Fed the solver's own figures, the surrogate's mission constraints and objective are the
    solver's exactly: the network only has to learn the aircraft, not the mission."""
    seen = 0
    for i in range(60):
        s = dataset.sample(3, i)
        if not s.metrics:
            continue
        m = Mission(**s.mission)
        g = mission_constraints(m, s.metrics)
        assert set(g) == {k for k in s.constraints if k in MISSION_CONSTRAINTS}
        for k, v in g.items():
            assert v == pytest.approx(s.constraints[k], rel=1e-9, abs=1e-12)
        assert objective(m, s.metrics) == pytest.approx(s.objective, rel=1e-9)
        t = targets(s.family, s.constraints, s.metrics)
        assert all(abs(v) <= 3.0 for k, v in t.items() if not k.startswith("log_"))
        seen += 1
    assert seen > 30


class _Bowl:
    """A surrogate whose objective is a bowl centred on a known point, one airfoil far worse."""

    def __init__(self, centre, worse):
        self.centre, self.worse = centre, worse

    def predict(self, fam, mission, foil, u):
        f = 1.0 + sum((a - b) ** 2 for a, b in zip(u, self.centre, strict=True))
        return f + (5.0 if foil == self.worse else 0.0), {"g": u[0] - 0.9}


def test_plan_starts_at_the_surrogates_optimum_and_drops_bad_airfoils():
    fam = families(0.6, 2.0)["conventional"]
    n = len(fam.variables)
    centre = [0.3 + 0.4 * random.Random(1).random() for _ in range(n)]
    foils = list(fam.airfoils)
    p = search.plan(_Bowl(centre, foils[-1]), fam, Mission(), foils, 3, seed=0)
    for foil in foils[:-1]:
        assert len(p.starts[foil]) == 3
        assert max(abs(a - b) for a, b in zip(p.starts[foil][0], centre, strict=True)) < 0.02
        assert p.feasible[foil]
    assert len(p.starts[foils[-1]]) == 1  # predicted 5x worse: one real start, not three
    assert p.predicted[foils[-1]] > p.predicted[foils[0]] + 4


SUR = Surrogate.load()
needs_weights = pytest.mark.skipif(SUR is None, reason="no trained surrogate weights")


@needs_weights
def test_surrogate_predicts_held_out_designs():
    """On samples it was not trained on (another seed): mass and stall speed within a few
    percent, power within about ten (medians), and the endurance ordering mostly right. Designs
    that cannot fly (hundreds of kilowatts to stay up) are predicted only as "very bad": a
    known blind spot that costs nothing, since synthesis never starts there."""
    errs: dict[str, list[float]] = {"mass_kg": [], "v_stall": [], "p_op_w": []}
    pairs = []
    for i in range(200):
        s = dataset.sample(987_654, i)
        if not s.ok:
            continue
        fam = families(s.mission["min_span_m"], s.mission["max_span_m"])[s.family]
        fig = SUR.figures(fam, Mission(**s.mission), s.airfoil, s.u)
        for k, e in errs.items():
            e.append(abs(math.log(fig[k] / s.metrics[k])))
        pairs.append((fig["endurance_min"], s.metrics["endurance_min"]))
    assert statistics.median(errs["mass_kg"]) < 0.06
    assert statistics.median(errs["v_stall"]) < 0.06
    assert statistics.median(errs["p_op_w"]) < 0.15
    agree = sum((a[0] - b[0]) * (a[1] - b[1]) > 0 for k, a in enumerate(pairs) for b in pairs[k + 1 :])
    assert agree / (len(pairs) * (len(pairs) - 1) / 2) > 0.8  # Kendall concordance


@needs_weights
def test_synthesis_with_the_surrogate_is_still_certified_by_the_physics():
    m = Mission(payload_kg=0.2, endurance_min=40, v_stall_max_mps=10, min_span_m=0.8, max_span_m=1.6)
    syn = synthesize(m, "conventional", ["clark_y", "e387"], n_starts=2, seed=0, surrogate=True)
    assert syn.surrogate is not None and set(syn.surrogate["predicted"]) == {"clark_y", "e387"}
    assert syn.ok and syn.result is not None and syn.result.ok
    assert max(syn.result.constraints.values()) <= FEASIBLE  # the real solver's constraints
    assert syn.certificate is not None
