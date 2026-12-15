"""Analytic & fleet verification tests for V-n flight envelope and CG-sweep qualification."""

from __future__ import annotations

import math
from pathlib import Path

from swarmnet.design import model
from swarmnet.design.envelope import flight_envelope, isa_density


def _load_fleet_model(code: str) -> model.Model:
    files = sorted((Path("fleet/models") / code).glob("rev-*.toml"))
    assert files, f"missing fleet model {code}"
    return model.load_model(files[-1])


def test_isa_density_sea_level_and_altitude():
    assert math.isclose(isa_density(0.0), 1.225, rel_tol=1e-6)
    assert 0.90 < isa_density(3000.0) < 0.92


def test_vn_maneuver_and_gust_relations_on_fleet():
    """Va = Vs * sqrt(n_pos), elliptic root BM = n*W*b/(3*pi), and CG sweep covers all 3 points."""
    for code in ("TWX", "STX", "FLX", "FWX", "QPX"):
        m = _load_fleet_model(code)
        env = flight_envelope(m, n_pos=4.0, n_neg=-2.0)
        sp = env["speeds_mps"]
        assert sp["v_stall"] > 4.0
        assert math.isclose(sp["v_maneuver"], sp["v_stall"] * 2.0, abs_tol=0.05)
        assert sp["v_dive"] >= sp["v_cruise"] * 1.39

        expected_bm = 4.0 * (m.mass_kg * 9.80665) * m.wing.span / (3.0 * math.pi)
        assert math.isclose(env["loads"]["root_bending_nm"], expected_bm, rel_tol=1e-2)
        assert 0.0 < env["loads"]["pratt_kg"] < 0.88
        assert len(env["vn_curve"]) == 21
        assert len(env["cg_sweep"]) == 3
        # Forward CG must always have larger static margin than aft CG
        assert env["cg_sweep"][0]["static_margin"] > env["cg_sweep"][2]["static_margin"]
        assert env["overall"] in ("PASS", "WARN", "FAIL")
