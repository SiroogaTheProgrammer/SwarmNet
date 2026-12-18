"""Ground effect (design/ground.py, the image lattice in design/vlm.py, and the flight model in
design/sixdof.py), checked against Wieselsberger's formula, Hoerner's fit and the image method's
own symmetry."""

from __future__ import annotations

from functools import cache
from pathlib import Path

import pytest

from swarmnet.design import Fleet, MassItem, Model, Surface, ground, sixdof, vlm

FLEET = Path(__file__).resolve().parents[1] / "fleet"


def _wing(ar: float = 8.0, taper: float = 0.5, **kw) -> Model:
    c = 0.2
    span = ar * c * (1 + taper) / 2
    w = Surface(
        "wing", "wing", x=0.0, span=span, root_chord=c, tip_chord=c * taper, airfoil="flat_plate", **kw
    )
    return Model("t", "TT", "flying_wing", 1, (w,), masses=(MassItem("m", 1, 0.05),))


@cache
def _am(code: str) -> sixdof.AeroModel:
    return sixdof.aero_model(Fleet.load(FLEET).latest(code))


@pytest.mark.parametrize("ar,taper", [(8, 0.5), (6, 1.0)])
def test_induced_drag_factor_matches_wieselsberger_and_hoerner(ar: float, taper: float) -> None:
    """A flat wing at a tenth of its span keeps only about half its induced drag."""
    g = ground.ground_effect(_wing(ar, taper), heights=(0.05, 0.1, 0.2, 0.5, 1.0))
    for row in g["rows"]:
        hb, phi = row["h_over_b"], row["phi"]
        if hb <= 0.25:  # Wieselsberger's range
            assert phi == pytest.approx(ground.wieselsberger(hb), abs=0.03), hb
        assert phi == pytest.approx(ground.hoerner(hb), abs=0.03), hb
    phis = [r["phi"] for r in g["rows"]]
    assert phis == sorted(phis) and phis[-1] < 1.0


def test_ground_raises_the_lift_slope_and_fades_with_height() -> None:
    rows = ground.ground_effect(_wing(), heights=(0.05, 0.1, 0.2, 0.5, 1.0, 20.0))["rows"]
    ratios = [r["cl_alpha_ratio"] for r in rows]
    assert ratios == sorted(ratios, reverse=True)
    assert 1.1 < ratios[1] < 1.3  # about +20 % at a tenth of a span for AR 8
    assert ratios[-1] == pytest.approx(1.0, abs=2e-3) and rows[-1]["phi"] == pytest.approx(1.0, abs=2e-3)


def test_no_flow_crosses_the_ground() -> None:
    """The image method's defining property: the wash normal to the ground is zero on it."""
    gz = -0.12
    lat = vlm.build(_wing(), ground_z=gz)
    gamma = vlm.circulation(lat, vlm.freestream(5.0))
    far = 1000.0 * lat.b_ref
    for p in ((0.1, 0.0, gz), (0.05, 0.4, gz), (-0.3, -0.7, gz), (0.6, 1.2, gz)):
        w = sum(g * vlm._influence(p, pan, far, 0.0, gz)[2] for g, pan in zip(gamma, lat.panels, strict=True))
        assert abs(w) < 1e-9
    free = vlm.build(_wing())
    assert free.ground_z is None and lat.ground_z == gz


def test_a_ground_through_the_aircraft_is_refused() -> None:
    with pytest.raises(ValueError, match="ground plane cuts"):
        vlm.build(_wing(dihedral_deg=-5.0), ground_z=-0.02)


def test_flight_model_is_unchanged_away_from_the_ground() -> None:
    am = _am("TWX")
    vb, rates = (12.0, 0.3, 0.8), (0.1, 0.05, -0.02)
    far = sixdof.aero_forces(am, vb, rates, {}, 0.4, h_agl=10 * am.b)
    free = sixdof.aero_forces(am, vb, rates, {}, 0.4)
    assert far.force == free.force and far.moment == free.moment
    assert sixdof.ground_factors(am, 10 * am.b) is None


@pytest.mark.parametrize("code", ["FWX", "FLX", "TWX", "STX", "QPX"])
def test_level_flight_near_the_ground_costs_less(code: str) -> None:
    """Lower drag and a lower angle of attack at a tenth of a span; a tail behind the wing sees
    less downwash, so tailed designs need more up elevator to hold it (elevator more negative)."""
    am = _am(code)
    free, near = sixdof.trim(am, am.v_trim), sixdof.trim(am, am.v_trim, h_agl=0.1 * am.b)
    assert near.ok
    assert near.cd < 0.95 * free.cd
    assert near.alpha_deg < free.alpha_deg - 0.5
    if code != "FLX":
        assert near.elevator_deg < free.elevator_deg - 1.0


def test_hands_off_the_tailed_aircraft_drops_its_nose_and_the_flying_wing_floats() -> None:
    """Gliding hands-off to the ground: losing the tail's downwash pitches a conventional
    aircraft down and it lands harder than in free air (hold the flare); a flying wing has no
    tail in the wing's wash and the ground only cushions it."""
    twx, flx = (
        sixdof.ground_run(_am("TWX"), _am("TWX").v_trim),
        sixdof.ground_run(_am("FLX"), _am("FLX").v_trim),
    )
    for g in (twx, flx):
        assert g["glide"]["ground"]["reached_ground"] and g["glide"]["free"]["reached_ground"]
    assert twx["glide"]["ground"]["theta_deg"] < twx["glide"]["free"]["theta_deg"] - 2.0
    assert twx["glide"]["ground"]["sink_mps"] > twx["glide"]["free"]["sink_mps"]
    assert flx["glide"]["ground"]["sink_mps"] < flx["glide"]["free"]["sink_mps"]
    assert [t["h_over_b"] for t in twx["trims"]] == list(sixdof.GROUND_HEIGHTS)
    assert any("ground effect" in line for line in sixdof.card_lines({**_card_stub(), "ground": twx}))


def _card_stub() -> dict:
    return {
        "model": "TWX rev 3",
        "alt_m": 0.0,
        "trim": {"v": 10.6, "alpha_deg": 6.0, "elevator_deg": 0.2, "throttle": 0.15, "note": ""},
        "envelope": {},
        "modes": {},
        "worst_level": 1,
        "handling": [],
        "runs": {},
    }
