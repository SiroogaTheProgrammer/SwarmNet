"""The trimmed power curve (``performance.analyse(..., trimmed=True)``): every speed flown at
the angle of attack and elevator that give the weight's lift at zero pitching moment about the
CG, its drag from that circulation. Checked against the six-degree-of-freedom model's own trim
(a separate aerodynamic model, ``sixdof.trim``) and against what the CG should do to it."""

from __future__ import annotations

import dataclasses
import math
from pathlib import Path

import pytest

from swarmnet.design import Fleet, sixdof
from swarmnet.design.performance import analyse

FLEET = Fleet.load(Path(__file__).resolve().parents[1] / "fleet")


def _with_battery(code: str, dx: float):
    m = FLEET.latest(code)
    return dataclasses.replace(m, battery=dataclasses.replace(m.battery, x=m.battery.x + dx))


@pytest.mark.parametrize("code", ["STX", "FLX", "FWX", "TWX"])
def test_the_trim_elevator_is_the_six_axis_models(code: str) -> None:
    m = FLEET.latest(code)
    p = analyse(m, refine=True, trimmed=True)["performance"]
    assert p["trimmed"]
    tr = sixdof.trim(sixdof.aero_model(m, power_effects=False), p["v_loiter"])
    assert tr.ok
    assert p["elevator_loiter_deg"] == pytest.approx(math.degrees(tr.surfaces()["elevator"]), abs=0.5)


def test_a_flying_wing_pays_for_its_reflex() -> None:
    """A flying wing trims with its elevons up, so the trimmed polar is worse than the one at
    neutral elevons; a conventional aircraft trimmed near neutral barely changes."""
    flx, stx = FLEET.latest("FLX"), FLEET.latest("STX")
    a, b = analyse(flx, refine=True)["performance"], analyse(flx, refine=True, trimmed=True)["performance"]
    assert b["elevator_loiter_deg"] < -2.0 and b["ld_max"] < 0.98 * a["ld_max"]
    a, b = analyse(stx, refine=True)["performance"], analyse(stx, refine=True, trimmed=True)["performance"]
    assert abs(b["elevator_loiter_deg"]) < 1.0 and b["ld_max"] == pytest.approx(a["ld_max"], rel=0.01)


def test_a_forward_cg_costs_up_elevator_and_endurance() -> None:
    runs = [analyse(_with_battery("STX", dx), refine=True, trimmed=True) for dx in (0.03, 0.0, -0.03)]
    margins = [r["stability"]["static_margin"] for r in runs]
    elevators = [r["performance"]["elevator_loiter_deg"] for r in runs]
    endurance = [r["performance"]["endurance_min"] for r in runs]
    assert margins == sorted(margins)  # forward CG: more margin
    assert elevators == sorted(elevators, reverse=True)  # and more up elevator (negative)
    assert endurance == sorted(endurance, reverse=True)  # and less endurance


def test_untrimmed_the_cg_does_not_change_cruise_performance() -> None:
    """The default (``trimmed=False``) polar is the lattice's at the stab's set incidence:
    moving the CG changes the margin but not the drag. What the library's other callers get;
    the app's analyses (``design analyse``, ``mesh --analyse``) fly trimmed unless
    ``--untrimmed``."""
    a, b = analyse(FLEET.latest("STX"), refine=True), analyse(_with_battery("STX", 0.05), refine=True)
    assert a["stability"]["static_margin"] != pytest.approx(b["stability"]["static_margin"], abs=0.01)
    assert a["performance"]["endurance_min"] == pytest.approx(b["performance"]["endurance_min"], rel=1e-9)
    assert not a["performance"]["trimmed"] and a["performance"]["elevator_loiter_deg"] is None


def test_without_an_elevator_it_falls_back_to_the_untrimmed_polar() -> None:
    m = FLEET.latest("STX")
    bare = dataclasses.replace(m, surfaces=tuple(dataclasses.replace(s, controls=()) for s in m.surfaces))
    a, b = analyse(bare, refine=True), analyse(bare, refine=True, trimmed=True)
    assert not b["performance"]["trimmed"]
    assert a["performance"]["endurance_min"] == b["performance"]["endurance_min"]
