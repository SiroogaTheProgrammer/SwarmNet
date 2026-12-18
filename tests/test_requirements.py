"""The mission an aircraft is for, carried in its revision and checked on the bench
(``design/requirements.py``), held by Tune and written by synthesis."""

from __future__ import annotations

import json
import subprocess
import sys
from pathlib import Path

import pytest

from swarmnet.design import Fleet, requirements, tune
from swarmnet.design.model import model_from_toml
from swarmnet.design.synth.mission import Mission
from swarmnet.design.synth.report import model_toml

ROOT = Path(__file__).resolve().parents[1]


@pytest.fixture(scope="module")
def fleet() -> Fleet:
    return Fleet.load(ROOT / "fleet")


def _text(fleet: Fleet, code: str) -> str:
    return Path(fleet.latest(code).path).read_text()


def test_mission_round_trips_through_the_revision_text(fleet):
    text = _text(fleet, "STX")
    assert requirements.mission_of(text) is None
    m = Mission(payload_kg=0.2, endurance_min=45, v_cruise_mps=14, v_stall_max_mps=10, max_span_m=1.2)
    with_m = requirements.set_mission(text, m)
    assert requirements.mission_of(with_m) == m
    # the model reader ignores it: the aircraft is the same
    assert model_from_toml(with_m) == model_from_toml(text)
    # replacing keeps one table; clearing gives back the text
    again = requirements.set_mission(with_m, Mission(endurance_min=30))
    assert again.count("[mission]") == 1 and requirements.mission_of(again).endurance_min == 30
    assert requirements.set_mission(with_m, None) == text


def test_a_bad_mission_is_refused(fleet):
    text = _text(fleet, "STX")
    with pytest.raises(ValueError, match="unknown mission field"):
        requirements.mission_of(text + "\n[mission]\nendurance = 30\n")
    with pytest.raises(ValueError):
        requirements.mission_of(text + "\n[mission]\nmax_span_m = 0.3\nmin_span_m = 0.5\n")


def test_check_judges_each_requirement_on_the_trimmed_polar(fleet):
    m = fleet.latest("STX")
    easy = requirements.check(
        m, Mission(payload_kg=0, endurance_min=30, v_stall_max_mps=12, max_span_m=1.0, climb_mps=2)
    )
    assert all(r["ok"] and r["margin"] >= 0 for r in easy)
    hard = Mission(endurance_min=200, v_stall_max_mps=8, max_span_m=0.7, payload_kg=0.5, max_mass_kg=0.5)
    rows = {r["name"]: r for r in requirements.check(m, hard)}
    for name in ("endurance", "stall speed", "span", "payload", "take-off mass"):
        assert not rows[name]["ok"] and rows[name]["margin"] < 0, name
    assert rows["span"]["have"] == pytest.approx(m.wing.span)
    assert rows["take-off mass"]["have"] == pytest.approx(m.mass_kg)
    assert requirements.lines(list(rows.values()))[-1].endswith(f"of {len(rows)} requirements met")


def test_endurance_at_the_cruise_speed_comes_off_the_power_curve(fleet):
    m = fleet.latest("STX")
    loiter = requirements.check(m, Mission(endurance_min=60))[0]
    fast = requirements.check(m, Mission(endurance_min=60, v_cruise_mps=20))[0]
    # flying faster than the loiter speed costs endurance
    assert fast["have"] < loiter["have"]
    assert "20.0 m/s" in fast["note"]


def test_a_mission_held_to_todays_figures_is_met(fleet):
    for code in ("STX", "FLX", "TWX"):
        m = fleet.latest(code)
        mission = requirements.from_design(m)
        assert not mission.problems()
        rows = requirements.check(m, mission)
        assert all(r["ok"] for r in rows), (code, [r for r in rows if not r["ok"]])


def test_synthesis_writes_the_mission_into_the_revision(fleet):
    m = fleet.latest("STX")
    mission = Mission(payload_kg=0.1, endurance_min=40, v_stall_max_mps=11, max_span_m=1.0)
    text = model_toml(m, "STX", mission)
    assert requirements.mission_of(text) == mission
    assert model_from_toml(text).wing.span == pytest.approx(m.wing.span)


def test_tune_keeps_to_the_aircrafts_mission(fleet):
    """With a [mission], Tune's span limit is the mission's, not just its own bounds, and the
    requirements it is not optimising stay met."""
    text = requirements.set_mission(
        _text(fleet, "STX"),
        Mission(payload_kg=0, endurance_min=60, v_stall_max_mps=10.6, max_span_m=0.86, climb_mps=3),
    )
    t = tune.tune(text, "glide", which=("span",), iterations=20)
    assert t.feasible
    tuned = model_from_toml(t.text)
    assert tuned.wing.span <= 0.86 + 1e-6
    assert t.after["ld_max"] > t.before["ld_max"]
    assert requirements.mission_of(t.text) == requirements.mission_of(text)
    assert all(r["ok"] for r in requirements.check(tuned, requirements.mission_of(t.text)))
    assert any(n.startswith("mission: 7 of 7 requirements met") for n in t.notes)


def test_mission_command_sets_checks_and_clears():
    run = [sys.executable, "-m", "swarmnet.design", "mission", "STX", "--json"]
    out = subprocess.run(
        run + ["--set", "endurance=60", "--set", "stall=11"], capture_output=True, text=True, check=True
    )
    d = json.loads(out.stdout)
    assert d["mission"]["endurance_min"] == 60 and d["mission"]["v_stall_max_mps"] == 11
    assert requirements.mission_of(d["toml"]).endurance_min == 60
    assert d["requirements"] and d["lines"][-1].strip().endswith("requirements met")
    cleared = subprocess.run(
        [sys.executable, "-m", "swarmnet.design", "mission", "--stdin", "--json", "--clear"],
        input=d["toml"],
        capture_output=True,
        text=True,
        check=True,
    )
    assert requirements.mission_of(json.loads(cleared.stdout)["toml"]) is None
    bad = subprocess.run(run + ["--set", "wingspan=2"], capture_output=True, text=True)
    assert bad.returncode != 0 and "FIELD=VALUE" in bad.stderr


@pytest.mark.parametrize("name", ["conventional", "twin_boom", "canard", "flying_wing", "delta"])
def test_every_synthesis_family_is_recognised_from_its_layout(name):
    """``family_of`` reads the family back from the surfaces synthesis lays out (mid-range
    variables), so --like and the app's FROM BENCH send an aircraft back to its own family."""
    from swarmnet.design.model import Model
    from swarmnet.design.synth.families import families, surfaces

    fam = families(0.5, 2.0)[name]
    x = {v.name: v.value(0.5) for v in fam.variables}
    surfs, _ = surfaces(fam, x, 0.0, fam.airfoils[0], 0.12)
    m = Model("t", "TT", fam.model_type, 1, surfs, masses=())
    assert requirements.family_of(m) == name


def test_fleet_families_and_synth_like_take_the_models_mission():
    from swarmnet.design.synth.cli import _like

    fleet = Fleet.load(ROOT / "fleet")
    assert requirements.family_of(fleet.latest("FLX")) == "flying_wing"
    assert requirements.family_of(fleet.latest("TWX")) == "conventional"
    mission, family = _like("TWX", ROOT / "fleet")
    held = requirements.mission_of(_text(fleet, "TWX"))
    assert mission == (held or requirements.from_design(fleet.latest("TWX"))) and family == "conventional"
    with pytest.raises(SystemExit):
        _like("NOPE", ROOT / "fleet")
