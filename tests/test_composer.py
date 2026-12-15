"""End-to-end verification tests for the complex aircraft composer."""

from __future__ import annotations

import math
from pathlib import Path

from swarmnet.design import checks, geometry, model
from swarmnet.design.composer import CONFIGS, AircraftSpec, compose, save_composed


def test_all_ten_configs_compose_balance_check_and_mesh(tmp_path: Path):
    """Every configuration produces a valid, VLM-balanced TOML that meshes as closed 3D solids."""
    for idx, cfg in enumerate(CONFIGS):
        code = f"T{idx}X"
        spec = AircraftSpec(
            config=cfg,
            codename=code,
            span_m=1.6,
            payload_kg=0.35,
            battery_wh=85.0,
            target_margin=0.10,
        )
        res = compose(spec)
        assert res["ok"], f"{cfg} had errors: {res['errors']}"
        assert res["mass_kg"] > 0.4
        assert res["v_stall"] > 4.0
        assert res["ld_max"] > 4.0
        # Auto-balancer should place static margin within 1.5 percentage points of 10%
        assert abs(res["static_margin"] - 0.10) < 0.015, f"{cfg}: SM={res['static_margin']}"
        assert "short_period" in res["dynamics"]
        assert "phugoid" in res["dynamics"]

        # Round-trip save -> load_model -> check_model -> 3D geometry mesh
        saved = save_composed(res, fleet_dir=tmp_path)
        loaded = model.load_model(saved)
        errs = [f for f in checks.check_model(loaded) if f.level == "error"]
        assert not errs, f"{cfg} round-trip check errors: {errs}"
        built = geometry.mesh(loaded)
        assert built["stats"]["closed"] is True, f"{cfg} 3D mesh was not closed"
        assert built["stats"]["triangles"] > 200
        assert not built.get("fit"), f"{cfg} had fuselage fit warnings: {built.get('fit')}"


def test_custom_vtail_parameters_and_target_margin(tmp_path: Path):
    """Custom span, sweep, airfoil and target static margin are honoured accurately."""
    spec = AircraftSpec(
        config="v_tail",
        codename="VTL",
        name="Long-range V-tail",
        span_m=2.2,
        aspect_ratio=12.0,
        sweep_deg=6.0,
        airfoil="sd7037",
        payload_kg=0.6,
        battery_wh=140.0,
        material="composite",
        target_margin=0.12,
    )
    res = compose(spec)
    assert res["ok"]
    assert math.isclose(res["span_m"], 2.2, rel_tol=1e-6)
    assert abs(res["static_margin"] - 0.12) < 0.01
    p1 = save_composed(res, fleet_dir=tmp_path)
    p2 = save_composed(res, fleet_dir=tmp_path)
    assert p1.name == "rev-001.toml"
    assert p2.name == "rev-002.toml"
