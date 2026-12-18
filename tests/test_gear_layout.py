"""The landing-gear layout tool (``design/gear.py``, ``design gear``): the gear it lays out meets
the textbook angles (tip-back, CG behind the mains, overturn, Raymer ch. 11 / Currey), its
measurements agree with the flight model's statics, the revision text round-trips, and an
aircraft on the laid-out gear takes off and lands on it without striking."""

from __future__ import annotations

import contextlib
import dataclasses
import io
import json
import math
import re
from functools import cache
from pathlib import Path

import pytest

from swarmnet.design import Fleet, gear, sixdof
from swarmnet.design.__main__ import main
from swarmnet.design.checks import check_model
from swarmnet.design.model import Gear, model_from_toml

FLEET = Path(__file__).resolve().parents[1] / "fleet"
WINGED = ("FWX", "STX", "TWX", "QPX", "FLX")
G = sixdof.G


@cache
def _model(code: str):
    return Fleet.load(FLEET).latest(code)


@cache
def _laid(code: str, kind: str):
    m = _model(code)
    return dataclasses.replace(m, gear=gear.layout(m, kind))


def _headers(text: str) -> int:
    return sum(line.strip() == "[[gear]]" for line in text.splitlines())


@pytest.mark.parametrize("code", WINGED)
def test_a_tricycle_layout_meets_the_textbook_angles(code: str) -> None:
    c = gear.checks(_laid(code, "tricycle"))
    assert c is not None and c["kind"] == "tricycle" and c["findings"] == []
    assert c["cg_angle_deg"] >= gear.TIP_BACK_MIN_DEG  # it does not sit on its tail
    lo, hi = gear.NOSE_SHARE_RANGE
    assert lo <= c["single_share"] <= hi  # a light, steerable nose wheel
    assert c["overturn_deg"] <= gear.OVERTURN_MAX_DEG
    assert c["tail_strike_deg"] >= gear.TAIL_DOWN_MIN_DEG  # room to rotate
    assert c["prop_clear_m"] >= gear.PROP_CLEAR_MIN_M - 1e-9
    assert c["belly_clear_m"] >= gear.BELLY_CLEAR_M - 0.005
    assert abs(c["rest_pitch_deg"]) < 3.0


@pytest.mark.parametrize("code", WINGED)
def test_a_tail_dragger_layout_sits_three_point_with_the_cg_behind_the_mains(code: str) -> None:
    c = gear.checks(_laid(code, "taildragger"))
    assert c is not None and c["kind"] == "taildragger" and c["findings"] == []
    assert c["rest_pitch_deg"] == pytest.approx(gear.THREE_POINT_DEG, abs=2.0)
    lo, hi = gear.TAILDRAGGER_CG_RANGE
    assert lo - 1 <= c["cg_angle_deg"] <= hi + 1
    assert c["overturn_deg"] <= gear.OVERTURN_MAX_DEG
    assert c["prop_clear_m"] > 0 and c["prop_clear_tail_up_m"] > 0  # also with the tail raised
    assert c["belly_clear_m"] > 0
    assert 0.03 < c["single_share"] < 0.25  # the tail wheel carries a little


def test_the_gear_measured_standing_matches_the_flight_models_statics() -> None:
    """The geometric nose-wheel share is the lever rule on the settled flight model, and the
    tail-dragger's CG angle is the flight model's nose-over deceleration, two independent
    computations of the same standing aircraft."""
    for code, kind in (("FWX", "tricycle"), ("TWX", "tricycle"), ("STX", "taildragger")):
        m = _laid(code, kind)
        c = gear.checks(m)
        am = sixdof.aero_model(m)
        x = sixdof.settle(am)
        weight = am.mass * G
        single = [w for w in am.wheels if w.y == 0]
        assert single
        share = sum(sixdof.gear_forces(dataclasses.replace(am, wheels=(w,)), x)[2] for w in single) / weight
        assert share == pytest.approx(c["single_share"], abs=0.02), (code, kind)
        if kind == "taildragger":
            tan_cg = sixdof.cg_behind_mains(am)
            assert math.degrees(math.atan(tan_cg)) == pytest.approx(c["cg_angle_deg"], abs=1.5)


def test_fwx_rev_3_gear_by_hand() -> None:
    """FWX rev 3 stands level (both contacts 165 mm under the datum): the nose wheel's share
    and the tip-back angle are the lever rule and atan(distance / height)."""
    m = _model("FWX")
    nose, main_ = sorted(m.gear, key=lambda g: g.x)
    zc = nose.z - nose.wheel_m / 2
    assert zc == pytest.approx(main_.z - main_.wheel_m / 2, abs=1e-9)
    xc, zcg = gear._cg(m)
    c = gear.checks(m)
    assert c["rest_pitch_deg"] == pytest.approx(0.0, abs=1e-6)
    assert c["single_share"] == pytest.approx((main_.x - xc) / (main_.x - nose.x), abs=1e-3)
    assert c["cg_height_m"] == pytest.approx(zcg - zc, abs=1e-3)
    assert c["cg_angle_deg"] == pytest.approx(math.degrees(math.atan2(main_.x - xc, zcg - zc)), abs=0.05)
    assert c["wheelbase_m"] == pytest.approx(main_.x - nose.x, abs=1e-3)
    assert c["findings"] == []


def test_checks_need_one_centreline_wheel_and_one_pair() -> None:
    m = _model("FWX")
    assert gear.checks(dataclasses.replace(m, gear=())) is None
    assert gear.checks(dataclasses.replace(m, gear=m.gear[1:])) is None


def test_bad_gear_is_found_by_the_fleet_check() -> None:
    """Short legs: the prop and the airframe touch the ground standing."""
    m = _model("FWX")
    short = tuple(dataclasses.replace(g, z=g.z + 0.08) for g in m.gear)
    found = [f for f in check_model(dataclasses.replace(m, gear=short)) if "landing gear" in f.text]
    assert any(f.level == "error" and "prop" in f.text for f in found)
    # the CG ahead of the mains: a tricycle that sits on its tail
    aft = tuple(dataclasses.replace(g, x=g.x - 0.3) if g.y else g for g in m.gear)
    texts = [f.text for f in check_model(dataclasses.replace(m, gear=aft)) if f.level == "error"]
    assert any("landing gear" in t for t in texts)
    assert not [f for f in check_model(m) if "landing gear" in f.text]


@pytest.mark.parametrize("code", WINGED)
def test_the_revision_text_round_trips(code: str) -> None:
    m = _model(code)
    src = Path(m.path).read_text()
    for kind in ("tricycle", "taildragger"):
        g = gear.layout(m, kind)
        text = gear.replace_gear(src, g)
        back = model_from_toml(text)
        assert back.gear == g and _headers(text) == 2
        assert gear.replace_gear(text, g) == text  # idempotent
        assert dataclasses.replace(back, gear=(), path=m.path) == dataclasses.replace(m, gear=())
        bare = gear.replace_gear(text, ())
        assert model_from_toml(bare).gear == () and _headers(bare) == 0 and "laid out by" not in bare
        # the new tables sit before [propulsion], not inside it
        assert text.index("[[gear]]") < text.index("[propulsion]") or "[[gear]]" in src


def test_gear_is_appended_when_there_is_no_propulsion_table() -> None:
    m = _model("FWX")
    src = re.sub(r"(?ms)^\[propulsion\].*?(?=^\[)", "", gear.replace_gear(Path(m.path).read_text(), ()))
    assert "[propulsion]" not in src
    g = (Gear(x=0.1, z=-0.1, wheel_m=0.04, name="tail wheel"), Gear(x=0.0, y=0.1, z=-0.1, wheel_m=0.05))
    assert model_from_toml(gear.replace_gear(src, g)).gear == g


def test_the_cli_lays_out_gear_and_returns_the_new_revision_text() -> None:
    buf = io.StringIO()
    with contextlib.redirect_stdout(buf):
        assert main(["gear", "STX", "--layout", "tricycle", "--json"]) == 0
    d = json.loads(buf.getvalue())
    assert d["layout"] == "tricycle" and d["checks"]["kind"] == "tricycle" and d["lines"]
    assert model_from_toml(d["toml"]).gear == gear.layout(_model("STX"), "tricycle")
    buf = io.StringIO()
    with contextlib.redirect_stdout(buf):
        assert main(["gear", "FWX", "--json"]) == 0
    d = json.loads(buf.getvalue())
    assert "toml" not in d and d["checks"] == json.loads(json.dumps(gear.checks(_model("FWX"))))


def test_a_tail_dragger_brakes_short_of_nosing_over() -> None:
    am = sixdof.aero_model(_laid("STX", "taildragger"))
    pilot = sixdof.landing_pilot(am, 12.0, 0.0, {})
    assert pilot.tail_down and pilot.brake_max * sixdof.GEAR_BRAKE < sixdof.cg_behind_mains(am)
    tri = sixdof.landing_pilot(sixdof.aero_model(_model("FWX")), 12.0, 0.0, {})
    assert not tri.tail_down and tri.brake_max == 1.0


@pytest.mark.parametrize(("code", "kind"), [("FWX", "tricycle"), ("TWX", "taildragger")])
def test_the_laid_out_gear_takes_off_and_lands_without_a_strike(code: str, kind: str) -> None:
    rw = sixdof.runway(sixdof.aero_model(_laid(code, kind)))
    to, ld = rw["takeoff"], rw["landing"]
    assert to["liftoff_s"] and not to.get("tail_strike")
    assert not any("strike" in e or "touches the ground" in e for e in rw["takeoff_events"])
    assert ld["at_rest"] and not ld["prop_strike"]
    assert all("main gear" in p for p in ld["first"])
    assert ld["sink_mps"] < 1.0 and ld["peak_g"] < 2.5
    assert not any(p in ld["parts"] for p in ("fuselage", "wing", "prop"))
