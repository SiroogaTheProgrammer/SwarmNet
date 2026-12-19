"""The design dataset (``design/learn/dataset.py``): valid missions, exact labels, deterministic."""

from __future__ import annotations

import json

from swarmnet.design.learn import dataset
from swarmnet.design.synth.evaluate import evaluate
from swarmnet.design.synth.families import families
from swarmnet.design.synth.mission import Mission


def test_random_missions_are_valid_and_varied():
    import random

    rnd = random.Random(0)
    ms = [dataset.random_mission(rnd) for _ in range(300)]
    assert all(not m.problems() for m in ms)
    assert {m.objective for m in ms} == {"min_mass", "min_power", "max_endurance"}
    assert {m.material for m in ms} == {"foam", "printed", "composite"}
    assert any(m.range_km > 0 for m in ms) and any(m.v_cruise_mps > 0 for m in ms)


def test_a_sample_is_the_physics_exactly():
    s = dataset.sample(7, 3)
    m = Mission(**s.mission)
    fam = families(m.min_span_m, m.max_span_m)[s.family]
    r = evaluate(fam, s.u, m, s.airfoil)
    assert s.ok and s.objective == r.objective
    assert s.constraints == r.constraints
    assert s.metrics["mass_kg"] == r.metrics["mass_kg"]


def test_samples_cycle_the_families_and_repeat_exactly():
    a = [dataset.sample(1, i) for i in range(5)]
    assert [s.family for s in a] == list(dataset.FAMILIES)
    assert dataset.sample(1, 2).to_json() == a[2].to_json()
    assert dataset.sample(2, 2).to_json() != a[2].to_json()


def test_generate_is_the_same_for_any_number_of_workers_and_continues(tmp_path):
    one, many = tmp_path / "one.jsonl", tmp_path / "many.jsonl"
    dataset.generate(one, 12, seed=5, jobs=1, chunk=4)
    dataset.generate(many, 7, seed=5, jobs=2, chunk=4)
    r = dataset.generate(many, 12, seed=5, jobs=2, chunk=4, append=True)
    assert r["written"] == 5 and r["total"] == 12
    assert one.read_text() == many.read_text()
    rows = [json.loads(line) for line in one.read_text().splitlines()]
    assert [row["index"] for row in rows] == list(range(12))
    assert len(list(dataset.read(one))) == 12
