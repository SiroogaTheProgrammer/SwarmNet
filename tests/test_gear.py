"""Landing gear (``[[gear]]`` in a model revision): the wheels on the 3D model, their springs
and tyres in the flight model, and the take-off and landing flown on them. Checked against
statics (the lever rule), the coast-down distance v^2 / (2 mu g), the kinematic turn of a
steered nose wheel (r = V tan(delta) / L) and the textbook ground roll to rotation."""

from __future__ import annotations

import dataclasses
import math
from functools import cache
from pathlib import Path

import pytest

from swarmnet.design import Fleet, geometry, sixdof
from swarmnet.design.model import Gear, MassItem

FLEET = Path(__file__).resolve().parents[1] / "fleet"
G = sixdof.G
TAIL_DRAGGER = (
    Gear(x=0.12, y=0.08, z=-0.125, wheel_m=0.05, brake=True, name="main gear"),
    Gear(x=0.62, z=-0.03, wheel_m=0.03, steer_deg=30, name="tail wheel"),
)


@cache
def _model(code: str, rev: int | None = None):
    fleet = Fleet.load(FLEET)
    return fleet.revision(code, rev) if rev else fleet.latest(code)


@cache
def _am(code: str = "FWX") -> sixdof.AeroModel:
    """FWX (a tricycle from rev 3), or "STX-TD": STX on a made-up tail-dragger gear."""
    if code == "STX-TD":
        return sixdof.aero_model(dataclasses.replace(_model("STX"), gear=TAIL_DRAGGER))
    return sixdof.aero_model(_model(code))


@cache
def _takeoff(code: str = "FWX") -> sixdof.Result:
    return sixdof.simulate(_am(code), duration=40.0, takeoff=True, log_every=0.1)


@cache
def _landing(code: str = "FWX") -> sixdof.Result:
    am = _am(code)
    return sixdof.simulate(am, None, 90.0, [], alt_m=sixdof.GLIDE_START_M, glide=True, land=True)


def _roll(am, x0, v0: float, cmd: dict, seconds: float, dt: float = 0.002):
    """Roll from ``x0`` at ``v0`` along the body x, power off, no wind: (t, state) samples
    until it stops or ``seconds`` run out."""
    x = list(x0)
    x[3] = v0
    out, t = [(0.0, list(x))], 0.0
    while t < seconds:
        x = sixdof.rk4_step(am, x, cmd, 0.0, (0.0, 0.0, 0.0), dt, True, True)
        t += dt
        out.append((t, list(x)))
        if t > 0.5 and math.hypot(x[3], x[4]) < 0.02:
            break
    return out


# --- data and the 3D model ---


def test_the_fwx_rev_3_gear_is_parsed_with_pairs_and_mass() -> None:
    m = _model("FWX")
    assert m.revision >= 3 and [g.wheels for g in m.gear] == [1, 2]
    nose, main = m.gear
    assert nose.steer_deg > 0 and not nose.brake and main.brake and main.y > 0
    items = {i.name: i for i in m.mass_items}
    assert items["nose gear"].kg == nose.kg and items["main gear"].kg == main.kg
    # the unit FWX-01 stays built to rev 2, which has no gear
    assert _model("FWX", 2).gear == ()


def test_the_3d_model_draws_each_wheel_on_its_axle_with_a_strut() -> None:
    m = _model("FWX")
    parts = [p for p in geometry.build(m) if p.kind == "gear"]
    wheels = [p for p in parts if "wheel" in p.name]
    struts = [p for p in parts if "strut" in p.name]
    assert len(wheels) == 3 and len(struts) == 3
    for g in m.gear:
        for p in (p for p in wheels if p.name.startswith(g.name)):
            zs = [v[2] for v in p.vertices]
            assert min(zs) == pytest.approx(g.z - g.wheel_m / 2, abs=1e-3)
            assert max(zs) == pytest.approx(g.z + g.wheel_m / 2, abs=1e-3)


def test_the_gear_is_not_skin_the_flight_model_rolls_on_it_instead() -> None:
    am = _am()
    assert all("gear" not in c.part and "wheel" not in c.part for c in am.contacts)
    assert [w.name for w in am.wheels] == ["nose gear", "main gear (right)", "main gear (left)"]
    nose, right, _ = am.wheels
    # rudder + yaws the nose left: the nose wheel turns left with it
    assert nose.steer < 0 and right.steer == 0.0 and right.brake and not nose.brake


def test_the_gear_costs_its_drag_area_in_the_polar() -> None:
    """Hoerner: an unfaired tyre CD 0.25 on diameter x width, a round strut 1.2 on its
    diameter x exposed length (FWX has no fuselage: the struts go straight up to the wing)."""
    from swarmnet.design import model as mdl
    from swarmnet.design import performance

    m = _model("FWX")
    by_hand = 0.0
    for g in m.gear:
        d = g.wheel_m
        strut = m.wing.z - g.z - d / 2
        by_hand += g.wheels * (0.25 * d * 0.35 * d + 1.2 * 0.1 * d * strut)
    assert m.gear_cda_m2 == pytest.approx(by_hand, rel=1e-9)
    assert mdl.GEAR_WHEEL_CD == 0.25 and mdl.GEAR_STRUT_CD == 1.2
    # the polar carries it: the same aircraft with the gear's mass as plain mass items and
    # its drag area added to the body's has the same curve, point for point
    same = dataclasses.replace(
        m,
        gear=(),
        parasite_cda_m2=m.parasite_cda_m2 + by_hand,
        masses=m.masses + tuple(MassItem(g.name, g.kg, g.x, g.z) for g in m.gear),
    )
    rep, ref = performance.analyse(m), performance.analyse(same)
    assert rep["performance"]["gear_cda_m2"] == pytest.approx(by_hand)
    for r, q in zip(rep["curve"], ref["curve"], strict=True):
        assert r["cd"] == pytest.approx(q["cd"], rel=1e-9)
    s_ref = rep["geometry"]["s_ref"]
    bare = performance.analyse(dataclasses.replace(same, parasite_cda_m2=m.parasite_cda_m2))
    for r, q in zip(rep["curve"], bare["curve"], strict=True):
        assert r["cd"] - q["cd"] == pytest.approx(by_hand / s_ref, rel=1e-6)


# --- standing, rolling, braking, steering ---


def test_standing_the_wheels_carry_the_weight_by_the_lever_rule() -> None:
    am = _am()
    x = sixdof.settle(am)
    f, m, load, parts = sixdof.gear_forces(am, x)
    weight = am.mass * G
    assert load == pytest.approx(weight, rel=0.002) and len(parts) == 3
    assert abs(f[0]) < 0.005 * weight and abs(m[1]) < 0.001 * weight
    lever = sixdof._gear_loads([w.x for w in am.wheels], weight)
    for wh, n in zip(am.wheels, lever, strict=True):
        one = dataclasses.replace(am, wheels=(wh,))
        assert sixdof.gear_forces(one, x)[2] == pytest.approx(n, rel=0.01), wh.name
    assert 0.1 < lever[0] / weight < 0.25  # a light nose wheel, steerable and liftable
    # it stands level-ish on its tyres, at the springs' sink
    assert abs(math.degrees(sixdof.quat_to_euler(*x[6:10])[1])) < 2.0


def test_an_unbraked_coast_down_stops_in_v2_over_2_mu_g() -> None:
    am = _am()
    for v0 in (1.0, 2.0):
        run = _roll(am, sixdof.settle(am), v0, {}, 10.0)
        dist = run[-1][1][0]
        assert dist == pytest.approx(v0 * v0 / (2 * sixdof.GEAR_ROLL * G), rel=0.03)


def test_the_brakes_stop_it_in_the_braked_distance_less_the_forward_load_transfer() -> None:
    am = _am()
    weight = am.mass * G
    lever = sixdof._gear_loads([w.x for w in am.wheels], weight)
    mains = sum(n for w, n in zip(am.wheels, lever, strict=True) if w.brake) / weight
    v0 = 3.0
    dist = _roll(am, sixdof.settle(am), v0, {"brake": 1.0}, 10.0)[-1][1][0]
    static = v0 * v0 / (2 * G * (sixdof.GEAR_ROLL + sixdof.GEAR_BRAKE * mains))
    # braking pitches the load onto the unbraked nose wheel: a little longer than static shares
    assert static < dist < 1.25 * static
    assert dist < 0.3 * v0 * v0 / (2 * sixdof.GEAR_ROLL * G)


def test_a_steered_nose_wheel_turns_at_v_tan_delta_over_the_wheelbase() -> None:
    am = _am()
    nose = am.wheels[0]
    base = nose.x - am.wheels[1].x
    x = sixdof.settle(am)
    x[sixdof.CHANNEL_INDEX["rudder"]] = sixdof.MAX_DEFLECTION  # full rudder +: nose left
    run = _roll(am, x, 1.0, {"rudder": sixdof.MAX_DEFLECTION}, 0.8)
    t, s = run[-1]
    v = math.hypot(s[3], s[4])
    r_kin = v * math.tan(nose.steer) / base
    assert s[12] < 0 and s[12] == pytest.approx(r_kin, rel=0.05)


# --- take-off ---


@pytest.mark.parametrize("code", ["FWX", "STX-TD"])
def test_the_takeoff_rotates_at_vr_and_clears_the_obstacle_straight(code: str) -> None:
    res = _takeoff(code)
    to = res.takeoff
    assert to["cleared"] and not to["tail_strike"] and not to["prop_strike"]
    assert to["v_r"] == pytest.approx(sixdof.TAKEOFF_VR * to["v_stall"], rel=0.01)
    assert to["rotate_at_m"] < to["ground_roll_m"] < to["distance_m"]
    assert to["liftoff_mps"] >= 0.98 * to["v_r"] and to["climb_pitch_deg"] <= 15.0 + 1e-6
    assert abs(to["heading_change_deg"]) < 2.0 and to["drift_m"] < 4.0
    assert to["climb_mps"] > 1.0
    assert any("rotate" in e for e in res.events) and any("lift-off" in e for e in res.events)


def test_the_ground_roll_to_rotation_matches_the_textbook_estimate() -> None:
    """Raymer: s = V^2 / (2 g (T/W - mu)), thrust at about 0.7 V_R, drag and lift small below
    rotation; the simulation spins up the prop and holds the nose down, so within 25%."""
    am = _am()
    to = _takeoff().takeoff
    v = 0.7 * to["v_r"]
    thrust = min(am.static_thrust_n, am.thrust_power_w / v)
    s = to["v_r"] ** 2 / (2 * G * (thrust / (am.mass * G) - sixdof.GEAR_ROLL))
    assert to["rotate_at_m"] == pytest.approx(s, rel=0.25)


def test_a_takeoff_needs_wheels() -> None:
    with pytest.raises(ValueError, match="wheels|gear"):
        sixdof.simulate(_am("STX"), duration=10.0, takeoff=True)
    assert sixdof.runway(_am("STX")) is None


# --- landing ---


@pytest.mark.parametrize("code", ["FWX", "STX-TD"])
def test_the_landing_pilot_flares_onto_the_mains_and_brakes_to_a_stop(code: str) -> None:
    td = _landing(code).touchdown
    assert td is not None and td["at_rest"] and not td["prop_strike"]
    assert all("main gear" in p for p in td["first"])
    assert td["sink_mps"] < 1.0 and td["peak_g"] < 2.5 and abs(td["bank_deg"]) < 1
    assert abs(td["heading_change_deg"]) < 3
    assert all("wing" not in p and "fuselage" not in p for p in td["parts"])
    am = _am(code)
    weight = am.mass * G
    lever = sixdof._gear_loads([w.x for w in am.wheels], weight)
    mains = sum(n for w, n in zip(am.wheels, lever, strict=True) if w.brake) / weight
    v = td["ground_speed"]
    braked = v * v / (2 * G * (sixdof.GEAR_ROLL + sixdof.GEAR_BRAKE * mains))
    # the wing still lifts as it slows: less load on the brakes, a longer roll; drag helps
    assert 0.8 * braked < td["slide_m"] < 2.5 * braked


def test_the_tricycle_lands_nose_up_and_the_tail_dragger_three_point() -> None:
    tri = _landing("FWX").touchdown
    td = _landing("STX-TD").touchdown
    assert tri["pitch_deg"] > 0.0 and tri["final_pitch_deg"] < tri["pitch_deg"]
    assert td["pitch_deg"] > 4.0 and td["final_pitch_deg"] > 10.0  # the tail sits on its wheel
    assert "tail wheel" in td["parts"]


def test_the_card_has_the_runway_for_wheeled_designs() -> None:
    rw = sixdof.runway(_am())
    assert rw is not None and rw["takeoff"]["cleared"] and rw["landing"]["at_rest"]
    lines = "\n".join(sixdof.runway_lines(rw))
    assert "take-off" in lines.lower() and "landing" in lines.lower()
    assert sixdof.runway_lines(None) == []
