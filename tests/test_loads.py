"""Wing loads from the lattice and the 3D model's spar (``design/loads.py``), checked against
closed forms: the lift carries n W, an elliptically loaded wing's centroid sits at 4/(3 pi) of
the half-span, a rectangular one's between that and Schrenk's, the beam's deflection matches
the unit-load method, and a spar sized for the elliptic load has no margin to spare."""

from __future__ import annotations

import json
import math
import subprocess
import sys
from pathlib import Path

import pytest

from swarmnet.design import Fleet, MassItem, Model, Surface, geometry, loads, requirements
from swarmnet.design.synth.mission import Mission

G = 9.80665
ELLIPTIC = 4 / (3 * math.pi)
SCHRENK = (ELLIPTIC + 0.5) / 2  # rectangular wing: the mean of elliptic and uniform loading
ROOT = Path(__file__).resolve().parents[1]


def _wing(ar: float, taper: float, kg: float = 1.0) -> Model:
    c = 0.2
    span = ar * c * (1 + taper) / 2
    w = Surface("wing", "wing", x=0.0, span=span, root_chord=c, tip_chord=c * taper, airfoil="naca0012")
    return Model("t", "TT", "flying_wing", 1, (w,), masses=(MassItem("m", kg, 0.05),))


def _centroid(d: dict, m: Model) -> float:
    pull = d["cases"][0]
    return pull["root_moment_nm"] / pull["root_shear_n"] / m.wing.semi_span


def test_the_wing_carries_n_times_the_weight():
    m = _wing(8, 0.5)
    d = loads.analyse(m, n=3.0)
    for c in d["cases"]:
        assert 2 * c["root_shear_n"] == pytest.approx(c["n"] * m.mass_kg * G, rel=0.01), c["name"]


def test_a_near_elliptic_wing_has_its_lift_centroid_at_four_over_three_pi():
    m = _wing(8, 0.4)  # taper 0.4 is the classical near-elliptic loading
    d = loads.analyse(m)
    assert _centroid(d, m) == pytest.approx(ELLIPTIC, rel=0.01)
    assert d["cases"][0]["root_moment_nm"] == pytest.approx(d["elliptic_root_moment_nm"], rel=0.02)


def test_a_rectangular_wing_loads_its_tips_more_towards_schrenk():
    low, high = (_centroid(loads.analyse(_wing(ar, 1.0)), _wing(ar, 1.0)) for ar in (6, 12))
    assert ELLIPTIC < low < high < SCHRENK + 0.005


def test_deflection_matches_the_unit_load_method():
    m = _wing(10, 0.5, kg=3.0)
    d = loads.analyse(m)
    sp, rows = d["spar"], d["rows"]
    tip = rows[-1]["y"]

    def integrand(r):
        ei = loads.E_CARBON * sp["cap_area_m2"] * r["depth_m"] ** 2 / 2
        return r["moment_nm"] * (tip - r["y"]) / ei

    virtual = sum(
        0.5 * (integrand(a) + integrand(b)) * (b["y"] - a["y"]) for a, b in zip(rows, rows[1:], strict=False)
    )
    assert rows[-1]["deflection_m"] == pytest.approx(virtual, rel=0.03)
    assert rows[0]["stress_pa"] == pytest.approx(
        abs(rows[0]["moment_nm"]) / (sp["cap_area_m2"] * rows[0]["depth_m"]), rel=1e-9
    )


def test_a_spar_sized_for_the_elliptic_load_has_no_margin_to_spare():
    """Heavy enough that the 3D model sizes its caps for the load (not minimum gauge): at the
    load factor it was sized for, the lattice's near-elliptic load uses it all."""
    m = _wing(8, 0.4, kg=20.0)
    d = loads.analyse(m, n=geometry.LOAD_FACTOR)
    assert not d["spar"]["minimum_gauge"]
    assert d["margin"] == pytest.approx(0.0, abs=0.05)
    assert d["n_allowable"] == pytest.approx(geometry.LOAD_FACTOR, rel=0.05)
    # twice the load factor halves what it can take
    assert loads.analyse(m, n=8.0)["margin"] == pytest.approx(-0.5, abs=0.03)


def test_gusts_are_capped_by_the_stall():
    m = _wing(8, 0.5)
    d = loads.analyse(m, v_cruise=25.0)
    assert d["gust_stall_limited"]
    up = next(c for c in d["cases"] if c["name"].startswith("gust +"))
    assert up["n"] == pytest.approx((d["v_c"] / d["v_stall"]) ** 2, rel=1e-6)
    down = next(c for c in d["cases"] if c["name"].startswith("gust -"))
    assert down["n"] == pytest.approx(-loads.NEGATIVE_CL_MAX * up["n"], rel=1e-6)


def test_the_tails_trim_load_moves_with_the_cg():
    """Trimmed, wing and tail together carry n W; with the CG behind the wing's aerodynamic
    centre the tail lifts, and moving the CG forward turns that into a down-load the wing
    carries on top of the weight."""
    import dataclasses

    twx = Fleet.load(ROOT / "fleet").latest("TWX")
    nose = dataclasses.replace(twx, masses=(*twx.masses, MassItem("nose ballast", 0.6, 0.0)))
    shares = []
    for m in (twx, nose):
        pull = loads.analyse(m)["cases"][0]
        assert pull["elevator_deg"] != 0.0
        shares.append(pull["wing_lift_n"] / (4 * m.mass_kg * G))
    aft, fwd = shares
    assert aft < 1.0 < fwd


def test_the_mission_checks_the_wings_strength():
    stx = Fleet.load(ROOT / "fleet").latest("STX")
    ok = {r["name"]: r for r in requirements.check(stx, Mission(payload_kg=0, load_factor=4))}
    assert ok["wing strength"]["ok"] and ok["wing strength"]["have"] > 4
    weak = {r["name"]: r for r in requirements.check(stx, Mission(payload_kg=0, load_factor=60))}
    assert not weak["wing strength"]["ok"]


def test_loads_command():
    out = subprocess.run(
        [sys.executable, "-m", "swarmnet.design", "loads", "TWX", "--load-factor", "4.4", "--json"],
        capture_output=True,
        text=True,
        check=True,
    )
    d = json.loads(out.stdout)
    assert d["n_limit"] == 4.4 and len(d["cases"]) == 4 and d["rows"]
    assert any(line.strip().startswith("margin of safety") for line in d["lines"])


def test_the_wings_own_weight_relieves_the_root_by_its_moment():
    """A rectangular wing's mass, spread with the chord, pulls down at half the half-span: the
    root moment drops by n g (m/2)(b/4), exactly (the strips' midpoints integrate y exactly)."""
    import dataclasses

    bare = _wing(8, 1.0, kg=2.0)
    relieved = dataclasses.replace(
        bare, masses=(MassItem("m", 1.0, 0.05), MassItem("wing structure", 1.0, 0.05))
    )
    a, b = loads.analyse(bare)["cases"][0], loads.analyse(relieved)["cases"][0]
    semi = bare.wing.semi_span
    assert a["root_moment_nm"] - b["root_moment_nm"] == pytest.approx(4 * G * 0.5 * semi / 2, rel=1e-6)
    assert a["root_shear_n"] - b["root_shear_n"] == pytest.approx(4 * G * 0.5, rel=1e-6)
    assert b["wing_lift_n"] == pytest.approx(a["wing_lift_n"], rel=1e-9)
