"""Design layer: fleet registry, checks, vortex lattice and performance."""

from __future__ import annotations

import dataclasses
import json
import math
import shutil
from pathlib import Path

import pytest

from swarmnet.design import (
    Component,
    Fleet,
    Fuselage,
    MassItem,
    Model,
    Surface,
    analyse,
    check_fleet,
    check_model,
    vlm,
)
from swarmnet.design.__main__ import main as cli
from swarmnet.design.performance import fuselage_k

FLEET = Path(__file__).resolve().parents[1] / "fleet"


def _wing_only(ar: float, taper: float, **kw) -> Model:
    c = 0.2
    span = ar * c * (1 + taper) / 2
    w = Surface(
        "wing", "wing", x=0.0, span=span, root_chord=c, tip_chord=c * taper, airfoil="flat_plate", **kw
    )
    return Model("t", "TT", "flying_wing", 1, (w,), masses=(MassItem("m", 1, 0.05),))


def _slope_and_e(m: Model) -> tuple[float, float, float]:
    lat = vlm.build(m)
    c0, c5 = vlm.coefficients(lat, 0, 0, (0, 0, 0)), vlm.coefficients(lat, 5, 0, (0, 0, 0))
    a = (c5.cl - c0.cl) / math.radians(5)
    ar = m.wing.aspect_ratio
    xnp = -(c5.cm - c0.cm) / math.radians(5) * m.wing.mac / a
    return a, c5.cl**2 / (math.pi * ar * c5.cdi), (xnp - m.wing.mac_x) / m.wing.mac


@pytest.mark.parametrize("ar,taper", [(8, 1.0), (8, 0.4), (5, 0.6), (12, 0.5)])
def test_lattice_matches_lifting_surface_theory(ar: float, taper: float) -> None:
    a, e, np_frac = _slope_and_e(_wing_only(ar, taper))
    helmbold = 2 * math.pi * ar / (2 + math.sqrt(ar * ar + 4))
    assert abs(a / helmbold - 1) < 0.06, (a, helmbold)  # lattices sit a few % under Helmbold
    assert 0.90 < e < 1.06, e  # honest limit: induced drag within about 5 %
    assert 0.20 < np_frac < 0.28, np_frac  # neutral point of a straight wing: quarter chord


def test_sweep_moves_neutral_point_aft_and_dihedral_adds_roll_stability() -> None:
    straight = analyse(_with_fin(_wing_only(8, 0.5)))
    swept = analyse(_with_fin(_wing_only(8, 0.5, sweep_deg=25)))
    assert swept["stability"]["x_np"] > straight["stability"]["x_np"] + 0.05
    flat = analyse(_with_fin(_wing_only(8, 0.5)))["stability"]["cl_beta"]
    dihedral = analyse(_with_fin(_wing_only(8, 0.5, dihedral_deg=6)))["stability"]["cl_beta"]
    assert dihedral < flat - 0.02  # more negative = more stable


def _with_fin(m: Model) -> Model:
    fin = Surface(
        "fin",
        "fin",
        x=0.5,
        span=0.15,
        root_chord=0.15,
        tip_chord=0.1,
        vertical=True,
        mirror=False,
        airfoil="naca0009",
    )
    return dataclasses.replace(m, surfaces=m.surfaces + (fin,))


def test_fin_gives_weathercock_stability() -> None:
    bare = _wing_only(8, 0.5)
    assert analyse(_with_fin(bare))["stability"]["cn_beta"] > analyse(bare)["stability"]["cn_beta"] + 0.02


def test_cg_behind_neutral_point_is_called_unstable() -> None:
    m = _with_fin(_wing_only(8, 0.5))
    m = dataclasses.replace(m, masses=(MassItem("m", 1.0, 0.3),))  # far aft of the quarter chord
    r = analyse(m)
    assert r["stability"]["static_margin"] < 0
    assert any("unstable in pitch" in w for w in r["warnings"])


def test_fuselage_factor_follows_raymer_curve() -> None:
    # Raymer fig. 16.14 (FAST-GA digitisation): small near the nose, rising aft, clamped to the chart
    assert fuselage_k(0.25) == pytest.approx(0.01 - 0.063 * 0.25 + 0.211 * 0.0625)
    assert fuselage_k(0.6) > fuselage_k(0.3) > 0
    assert fuselage_k(0.0) == fuselage_k(0.1) and fuselage_k(0.9) == fuselage_k(0.62)


def test_fuselage_moves_neutral_point_forward_by_its_moment() -> None:
    m = _with_fin(_wing_only(8, 0.5))
    bare = analyse(m)
    body = analyse(dataclasses.replace(m, fuselage=Fuselage(length=0.6, width=0.08, x=-0.15)))
    sb, sf = bare["stability"], body["stability"]
    assert sb["cm_alpha_fuselage"] == 0 and sf["cm_alpha_fuselage"] > 0  # destabilising
    assert sf["cl_alpha"] == pytest.approx(sb["cl_alpha"])  # a moment, no lift
    c = body["geometry"]["c_ref"]
    shift = sf["cm_alpha_fuselage"] * c / sf["cl_alpha"]
    assert sb["x_np"] - sf["x_np"] == pytest.approx(shift, rel=1e-9)
    assert sf["static_margin"] < sb["static_margin"]


def test_cg_range_is_the_five_to_fifteen_percent_margin_band() -> None:
    m = _with_fin(_wing_only(8, 0.5))
    st, g = (analyse(m)[k] for k in ("stability", "geometry"))
    fwd, aft = st["cg_range"]
    assert fwd < aft < st["x_np"]
    assert (st["x_np"] - fwd) / g["c_ref"] == pytest.approx(0.15)
    assert (st["x_np"] - aft) / g["c_ref"] == pytest.approx(0.05)


def test_templates_are_valid_stable_and_trim() -> None:
    fleet = Fleet.load(FLEET)
    assert not [f for f in check_fleet(fleet) if f.level == "error"]
    for code in ("FWX", "FLX", "QPX"):
        r = analyse(fleet.latest(code))
        assert 0.05 < r["stability"]["static_margin"] < 0.2, code
        assert r["stability"]["cn_beta"] > 0 and r["stability"]["cl_beta"] < 0, code
        assert r["trim"]["v"] and r["trim"]["v"] > 1.15 * r["performance"]["v_stall"], code
        assert not r["warnings"], (code, r["warnings"])
        assert 30 < r["performance"]["endurance_min"] < 200, code  # sane for 1-4 kg electric drones
    assert fleet.latest("QPX").lift_rotors and analyse(fleet.latest("QPX"))["hover"]["power_w"] > 200


def test_extension_without_its_hardware_is_an_error() -> None:
    m = Fleet.load(FLEET).latest("FLX")
    bad = dataclasses.replace(m, extensions=("small_uav_detector",))
    assert any(f.level == "error" and "camera.eo" in f.text for f in check_model(bad))
    fixed = dataclasses.replace(
        bad, components=bad.components + (Component("cam", "sky camera", provides=("camera.eo",)),)
    )
    assert not [f for f in check_model(fixed) if "camera.eo" in f.text]


def test_fleet_checks_catch_bad_units(tmp_path: Path) -> None:
    shutil.copytree(FLEET, tmp_path / "fleet")
    units = tmp_path / "fleet" / "units"
    (units / "FWX-02.toml").write_text('[unit]\ntail = "FWX-02"\nmodel = "FWX"\nrevision = 9\nnode_id = 11\n',
                                       encoding="utf-8")
    findings = check_fleet(Fleet.load(tmp_path / "fleet"))
    texts = " / ".join(f.text for f in findings if f.level == "error")
    assert "no revision 9" in texts and "node_id 11 is also used" in texts


def test_cli_lists_and_reports_history(capsys: pytest.CaptureFixture[str]) -> None:
    assert cli(["list", "--json"]) == 0
    listing = json.loads(capsys.readouterr().out)
    assert {m["codename"] for m in listing["models"]} >= {"FWX", "FLX", "QPX"}
    assert cli(["history", "FWX", "--json"]) == 0
    history = json.loads(capsys.readouterr().out)
    assert "wing span: 1.5 m -> 1.6 m" in history[1]["changes"]
    assert cli(["check"]) == 0
