"""Tuning the design on the bench (``design/tune.py``, ``design tune``, SHAPE · 3D's Tune):
the smooth (``refine``) performance figures it optimises, the optimum it reaches with its
certificate, the constraints it keeps, the mass it books and the text it writes."""

from __future__ import annotations

import contextlib
import dataclasses
import io
import json
from functools import cache
from pathlib import Path

import pytest

from swarmnet.design import Fleet, configure, sixdof, tune
from swarmnet.design.__main__ import main
from swarmnet.design.model import model_from_toml
from swarmnet.design.performance import analyse
from swarmnet.design.synth.mass import SPAR_MIN_KG_PER_M, WING_AREAL

FLEET = Path(__file__).resolve().parents[1] / "fleet"


@cache
def _text(code: str) -> str:
    return Path(Fleet.load(FLEET).latest(code).path).read_text()


@cache
def _tuned(code: str, objective: str = "endurance", which: tuple[str, ...] = tune.VARIABLES) -> tune.Tuning:
    return tune.tune(_text(code), objective, which=which)


def _spanned(code: str, k: float):
    m = model_from_toml(_text(code))
    w = m.wing
    return dataclasses.replace(m, surfaces=(dataclasses.replace(w, span=w.span * k), *m.surfaces[1:]))


# --- the refined figures ---


def test_refined_figures_are_the_optima_the_grid_brackets() -> None:
    m = model_from_toml(_text("STX"))
    grid, fine = analyse(m)["performance"], analyse(m, refine=True)["performance"]
    assert fine["ld_max"] >= grid["ld_max"] - 1e-9
    assert abs(fine["v_best_glide"] - grid["v_best_glide"]) <= 0.5
    assert abs(fine["v_min_power"] - grid["v_min_power"]) <= 0.5
    # the stall crossing lies inside the 0.25 deg step the march stopped at: under 2 % in speed
    assert fine["v_stall"] == pytest.approx(grid["v_stall"], rel=0.02)


@pytest.mark.parametrize("key", ["v_stall", "endurance_min", "range_km", "ld_max"])
def test_refined_figures_vary_smoothly_with_the_design(key: str) -> None:
    """Central differences at two step sizes agree: what the optimiser's gradients need (the
    grid figures move in jumps)."""

    def f(k: float) -> float:
        return analyse(_spanned("STX", k), refine=True)["performance"][key]

    d1 = (f(1 + 1e-3) - f(1 - 1e-3)) / 2e-3
    d2 = (f(1 + 4e-3) - f(1 - 4e-3)) / 8e-3
    assert d1 == pytest.approx(d2, rel=0.05, abs=1e-6)
    assert d1 != 0.0


def test_the_cg_does_not_change_cruise_performance_a_known_blind_spot() -> None:
    """The drag polar is the lattice's at the stab's set incidence, not trimmed: moving the CG
    changes the static margin but not the trim drag, so tune's battery station is free in the
    objective (a zero eigenvalue in its certificate) and is set by the margin band alone."""
    m = model_from_toml(_text("STX"))
    moved = dataclasses.replace(m, battery=dataclasses.replace(m.battery, x=m.battery.x + 0.05))
    a, b = analyse(m, refine=True), analyse(moved, refine=True)
    assert a["stability"]["static_margin"] != pytest.approx(b["stability"]["static_margin"], abs=0.01)
    assert a["performance"]["endurance_min"] == pytest.approx(b["performance"]["endurance_min"], rel=1e-9)


# --- the optimum ---


def test_endurance_tuning_improves_it_inside_every_constraint() -> None:
    t = _tuned("STX")
    assert t.feasible and t.after["endurance_min"] > 1.1 * t.before["endurance_min"]
    assert tune.MARGIN[0] - 0.002 <= t.after["static_margin"] <= tune.MARGIN[1] + 0.002
    assert t.after["v_stall"] <= t.before["v_stall"] * 1.002
    assert t.after["cn_beta"] >= tune.CN_BETA_KEEP * t.before["cn_beta"] * 0.99
    assert configure.volumes(model_from_toml(t.text))["v_h"] >= tune.V_H_MIN - 0.002
    assert t.certificate is not None and t.certificate.verdict in ("KKT point", "strict local minimum")
    assert t.certificate.feasible and t.certificate.stationarity < 1e-3
    assert "span at upper bound" in t.certificate.active  # more span, until the bound stops it
    span0, span1 = t.values["span"]
    assert span1 == pytest.approx(span0 * tune.BOUNDS["span"][1], rel=1e-6)


def test_tuning_writes_the_revision_text_and_books_the_structure() -> None:
    t = _tuned("STX")
    before, after = model_from_toml(_text("STX")), model_from_toml(t.text)
    w0, w1 = before.wing, after.wing
    kg = WING_AREAL[configure.MATERIAL] * (w1.area - w0.area) + SPAR_MIN_KG_PER_M * (w1.span - w0.span)
    kg += configure.surface_kg(after.surfaces[1]) - configure.surface_kg(before.surfaces[1])
    booked = [i for i in after.masses if i.name == tune.MASS_NAME]
    assert len(booked) == 1 and booked[0].kg == pytest.approx(kg, abs=1e-3)
    assert after.mass_kg == pytest.approx(before.mass_kg + kg, abs=1e-3)
    # the wing keeps its taper and root quarter chord; the fin is untouched
    assert w1.taper == pytest.approx(w0.taper, rel=1e-3)
    assert w1.x + 0.25 * w1.root_chord == pytest.approx(w0.x + 0.25 * w0.root_chord, abs=2e-4)
    assert after.surfaces[2] == before.surfaces[2]
    assert after.battery.x == pytest.approx(t.values["battery"][1], abs=1e-4)
    for line in _text("STX").splitlines():  # comments and untouched lines all stay
        if line.lstrip().startswith("#"):
            assert line in t.text
    # what was reported is what the text gives
    assert tune.figures(after)["endurance_min"] == pytest.approx(t.after["endurance_min"], rel=1e-9)


def test_parts_on_the_tips_move_with_the_wing() -> None:
    t = _tuned("FLX")
    m = model_from_toml(t.text)
    w = m.wing
    for i in tune._on_tips(model_from_toml(_text("FLX"))):
        assert m.surfaces[i].y == pytest.approx(w.semi_span, abs=1e-3)


def test_one_variable_and_a_span_limit() -> None:
    t = _tuned("STX", "endurance", ("chord",))
    assert list(t.values) == ["chord"]
    before, after = model_from_toml(_text("STX")), model_from_toml(t.text)
    assert after.wing.span == before.wing.span and after.surfaces[1:] == before.surfaces[1:]
    assert after.wing.root_chord != before.wing.root_chord
    capped = tune.tune(_text("STX"), "range", which=("span",), max_span=0.85)
    assert model_from_toml(capped.text).wing.span <= 0.85 + 1e-4


def test_stall_tuning_lowers_the_stall_speed() -> None:
    t = _tuned("FLX", "stall", ("span", "chord", "battery"))
    assert t.feasible and t.after["v_stall"] < 0.95 * t.before["v_stall"]


def test_an_impossible_band_changes_nothing_and_says_what_it_misses() -> None:
    t = tune.tune(_text("STX"), "endurance", which=("span", "battery"), margin=(0.6, 0.7), iterations=6)
    assert not t.feasible and t.text == _text("STX") and t.certificate is None
    assert "margin low" in t.notes[0]


def test_bad_requests_are_refused() -> None:
    with pytest.raises(ValueError, match="objective"):
        tune.tune(_text("STX"), "speed")
    with pytest.raises(ValueError, match="variable"):
        tune.tune(_text("STX"), which=("sweep",))
    with pytest.raises(ValueError, match="low to high"):
        tune.tune(_text("STX"), margin=(0.2, 0.1))
    with pytest.raises(ValueError, match="span limit"):
        tune.tune(_text("STX"), max_span=0.3)


def test_the_tuned_aircraft_trims_and_flies_in_six_axes() -> None:
    am = sixdof.aero_model(model_from_toml(_tuned("STX").text))
    tr = sixdof.trim(am, 13.0)
    assert not tr.note and abs(tr.surfaces().get("elevator", 0.0)) < sixdof.MAX_DEFLECTION
    res = sixdof.simulate(am, 13.0, 10.0, sixdof.MANEUVERS["elevator-doublet"])
    assert max(abs(a) for a in res.series["alpha"]) < 15.0


def test_the_cli_returns_the_tuned_text() -> None:
    buf = io.StringIO()
    with contextlib.redirect_stdout(buf):
        assert (
            main(["tune", "STX", "--objective", "range", "--vary", "chord", "--band", "4", "16", "--json"])
            == 0
        )
    d = json.loads(buf.getvalue())
    assert d["feasible"] and d["objective"] == "range" and list(d["values"]) == ["chord"]
    assert d["values"]["chord"]["label"] == "wing root chord"
    assert d["after"]["range_km"] >= d["before"]["range_km"]
    assert model_from_toml(d["toml"]).wing.root_chord == pytest.approx(
        d["values"]["chord"]["after"], abs=1e-4
    )
