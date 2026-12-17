from __future__ import annotations

from pathlib import Path

import pytest

from swarmnet.sim.runner import evaluate, run
from swarmnet.sim.scenario import load
from swarmnet.sim.swarm import is_swarm

SCENARIOS = [p for p in sorted((Path(__file__).resolve().parents[1] / "scenarios").glob("*.toml"))
             if not is_swarm(p)]


@pytest.mark.parametrize("path", SCENARIOS, ids=lambda p: p.stem)
def test_scenario_checks_pass(path: Path) -> None:
    scn = load(path)
    failed = [(n, d) for n, ok, d in evaluate(scn, run(scn)) if not ok]
    assert not failed


def test_integrity_monitor_beats_naive_fusion_under_spoofing() -> None:
    scn = load(next(p for p in SCENARIOS if p.stem == "p0_gnss_spoof_drag"))
    guarded, naive = run(scn), run(scn, integrity_monitor=False)
    assert naive.final_error > 10 * guarded.final_error


def test_scenario_rejects_unknown_keys(tmp_path: Path) -> None:
    p = tmp_path / "bad.toml"
    p.write_text('duraton = 10.0\n', encoding="utf-8")  # typo must not silently fall back to the default
    with pytest.raises(ValueError, match="unknown keys"):
        load(p)


def test_runs_are_deterministic() -> None:
    scn = load(SCENARIOS[0])
    assert run(scn).errors == run(scn).errors
