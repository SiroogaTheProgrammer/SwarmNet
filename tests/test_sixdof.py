"""Control derivatives and the six-degree-of-freedom flight simulation (design/controls.py,
design/sixdof.py), checked against theory and against the linear modes of synth.dynamics."""

from __future__ import annotations

import dataclasses
import json
import math
from functools import cache
from pathlib import Path

import pytest

from swarmnet.design import Fleet, Surface, analyse, controls, sixdof, vlm
from swarmnet.design.__main__ import main as cli
from swarmnet.design.synth import dynamics

FLEET = Path(__file__).resolve().parents[1] / "fleet"
WINGED = ("FWX", "FLX", "QPX", "TWX", "STX")


@cache
def _model(code: str):
    return Fleet.load(FLEET).latest(code)


@cache
def _am(code: str) -> sixdof.AeroModel:
    return sixdof.aero_model(_model(code))


@cache
def _off(code: str) -> sixdof.AeroModel:
    """Power off (no wash, torque or thrust-line moment): what ``synth.dynamics`` describes, and
    the airframe alone for tests that isolate one aerodynamic effect."""
    return sixdof.aero_model(_model(code), power_effects=False)


# ---------------------------------------------------------------- controls


def test_flap_effectiveness_follows_thin_airfoil_theory() -> None:
    assert controls.effectiveness(0.0) == pytest.approx(0.0, abs=1e-12)
    assert controls.effectiveness(1.0) == pytest.approx(1.0)
    # Anderson fig. 4.29: a quarter-chord flap turns the section by about 0.6 of its deflection
    assert controls.effectiveness(0.25) == pytest.approx(0.609, abs=0.01)
    vals = [controls.effectiveness(i / 20) for i in range(21)]
    assert vals == sorted(vals)


@pytest.mark.parametrize("code", WINGED)
def test_controls_do_the_obvious_thing(code: str) -> None:
    c = _am(code).control
    assert c["elevator"]["cm"] < 0 < c["elevator"]["cl"]  # trailing edge down: nose down
    assert c["aileron"]["croll"] > 0  # roll right
    assert abs(c["aileron"]["cl"]) < 0.02 * abs(c["elevator"]["cl"]) + 1e-3  # antisymmetric: no lift
    if "rudder" in c and c["rudder"]["cy"]:
        assert c["rudder"]["cn"] < 0  # trailing edge left: nose left


def test_v_tail_ruddervators_mix_elevator_and_rudder() -> None:
    base = _model("FWX")
    vtail = Surface(
        "vtail",
        "vtail",
        x=0.9,
        span=0.6,
        root_chord=0.16,
        tip_chord=0.1,
        dihedral_deg=35.0,
        airfoil="naca0009",
        controls=("ruddervator",),
    )
    m = dataclasses.replace(base, surfaces=(base.wing, vtail))
    d = controls.derivatives(m, vlm.build(m), 2.0, (m.cg_x, 0.0, 0.0))
    assert d["elevator"]["cm"] < 0 < d["elevator"]["cl"]  # both halves down: nose down
    assert d["rudder"]["cn"] < 0, d["rudder"]  # differential: nose left, as a plain rudder
    assert d["rudder"]["cy"] > 0  # the tail pushed left... the aircraft feels a force right
    assert abs(d["rudder"]["cl"]) < 1e-3 and abs(d["elevator"]["cn"]) < 1e-4


# ---------------------------------------------------------------- aero model and trim


@pytest.mark.parametrize("code", WINGED)
def test_lift_curve_peaks_at_the_analysis_cl_max(code: str) -> None:
    am = _am(code)
    assert sixdof._lift_peak(am.cl0, am.cl_alpha, am.alpha_blend) == pytest.approx(am.cl_max, rel=1e-3)
    assert am.alpha_blend >= am.alpha_stall - math.radians(4.0)


@pytest.mark.parametrize("code", WINGED)
def test_trim_balances_and_a_trimmed_aircraft_flies_straight(code: str) -> None:
    am = _am(code)
    tr = sixdof.trim(am, am.v_trim)
    assert tr.ok, tr.note
    # all six axes at the trimmed state (an asymmetric aircraft trims with bank, aileron and
    # sideslip, and its P-factor couples them into pitch)
    lateral = (
        tuple(math.radians(a) for a in (tr.bank_deg, tr.aileron_deg, tr.rudder_deg, tr.beta_deg))
        if am.asymmetric
        else None
    )
    res = sixdof._trim_residual(
        am,
        tr.v,
        0.0,
        math.radians(tr.alpha_deg),
        math.radians(tr.elevator_deg),
        tr.throttle,
        0.0,
        lateral=lateral,
    )
    assert max(abs(x) for x in res) < 1e-5
    run = sixdof.simulate(am, duration=20.0)
    s = run.series
    assert abs(s["alt"][-1] - s["alt"][0]) < 0.5
    assert abs(s["v"][-1] - s["v"][0]) < 0.05
    # no roll appears from nothing: the bank stays at its trim (wings level unless asymmetric)
    assert max(abs(x - tr.bank_deg) for x in s["phi"]) < 0.1
    assert abs(tr.bank_deg) < 0.5


def test_glide_trim_sinks_at_the_drag_over_lift_angle() -> None:
    am = _am("FWX")
    g = sixdof.trim(am, 10.0, throttle=0.0)
    assert g.ok, g.note
    assert math.radians(-g.gamma_deg) == pytest.approx(math.atan(g.cd / g.cl), rel=0.02)
    run = sixdof.simulate(am, 10.0, 10.0)  # power-on trim, then hands off: steady
    assert abs(run.series["alt"][-1] - run.series["alt"][0]) < 0.5


@pytest.mark.parametrize("code", ("FWX", "FLX", "TWX"))
def test_envelope_agrees_with_the_performance_report(code: str) -> None:
    perf = analyse(_model(code), 0.0)["performance"]
    env = sixdof.envelope(_am(code))
    assert env["best_ld"] == pytest.approx(perf["ld_max"], rel=0.05)
    assert env["v_max"] == pytest.approx(perf["v_max_level"], rel=0.05)
    assert env["max_climb_ms"] == pytest.approx(perf["climb_mps"], rel=0.1)
    assert perf["v_stall"] * 0.98 < env["v_min"] < perf["v_stall"] * 1.25  # trimmed CLmax is lower


# ---------------------------------------------------------------- dynamics


@pytest.mark.parametrize("code", WINGED)
def test_linearised_simulator_matches_the_linear_modes(code: str) -> None:
    am, m = _off(code), _model(code)
    tr = sixdof.trim(am, am.v_trim)
    lin = sixdof.linearize(am, tr)
    ref = dynamics.modes(m, 0.0, am.v_trim, tr.alpha_deg)
    for mode, tol in (("short_period", 0.10), ("phugoid", 0.05), ("dutch_roll", 0.05), ("roll", 0.05)):
        assert lin[mode]["omega_n"] == pytest.approx(ref[mode]["omega_n"], rel=tol), mode
    assert lin["short_period"]["zeta"] == pytest.approx(ref["short_period"]["zeta"], abs=0.1)
    assert lin["spiral"]["stable"] == ref["spiral"]["stable"] or abs(ref["spiral"]["real"]) < 0.05


@pytest.mark.parametrize("code", ("FWX", "STX"))
def test_nonlinear_phugoid_has_the_linear_period_and_damping(code: str) -> None:
    am = _off(code)  # with a single prop's torque the spiral mode joins in over a minute
    tr = sixdof.trim(am, am.v_trim)
    lin = sixdof.linearize(am, tr)["phugoid"]
    run = sixdof.simulate(am, duration=60.0, inputs=sixdof.MANEUVERS["phugoid"])
    osc = sixdof.oscillation(run.t, run.series["v"], 3.0)
    assert osc is not None and osc["peaks"] >= 6
    assert osc["period_s"] == pytest.approx(lin["period_s"], rel=0.03)
    assert osc["zeta"] == pytest.approx(lin["zeta"], abs=0.02)


def test_controls_move_the_aircraft_the_right_way() -> None:
    am = _am("FWX")
    up = sixdof.simulate(am, duration=2.0, inputs=[sixdof.Input("elevator", "step", -3.0, 0.5)])
    assert up.series["theta"][-1] > up.series["theta"][0] + 2.0  # trailing edge up: nose up
    right = sixdof.simulate(am, duration=2.0, inputs=[sixdof.Input("aileron", "step", 3.0, 0.5)])
    assert right.series["phi"][-1] > 10.0  # roll right
    left = sixdof.simulate(am, duration=1.0, inputs=[sixdof.Input("rudder", "step", 5.0, 0.2)])
    assert min(left.series["r"]) < -1.0  # nose left (negative yaw rate)
    power = sixdof.simulate(am, duration=8.0, inputs=[sixdof.Input("throttle", "step", 0.3, 0.5)])
    assert max(power.series["alt"]) > power.series["alt"][0] + 3.0  # more power: climb


def test_stall_breaks_the_lift_and_the_aircraft_recovers_when_released() -> None:
    am = _am("FWX")
    run = sixdof.simulate(am, duration=20.0, inputs=sixdof.MANEUVERS["stall"])
    assert any("stall" in e for e in run.events)
    assert max(run.series["alpha"]) > math.degrees(am.alpha_stall)
    # elevator released at 5 s: within a second and a half the wing is flying again. (Hands
    # off, the big phugoid the stall left behind zooms it into secondary stalls later on.)
    after = [a for t, a in zip(run.t, run.series["alpha"], strict=True) if 6.5 < t < 9.0]
    assert max(after) < math.degrees(am.alpha_stall)
    assert all(h > 0 for h in run.series["alt"])


TAILED = ("FWX", "QPX", "TWX", "STX")


def _clp(am: sixdof.AeroModel, alpha_deg: float, v: float = 15.0, ph: float = 0.02) -> float:
    """Roll-damping derivative d(C_roll)/d(pb/2V) by a central difference at ``alpha_deg``."""
    a = math.radians(alpha_deg)
    vb = (v * math.cos(a), 0.0, v * math.sin(a))
    p = ph * 2 * v / am.b
    up = sixdof.aero_forces(am, vb, (p, 0.0, 0.0), {}, 0.0)
    dn = sixdof.aero_forces(am, vb, (-p, 0.0, 0.0), {}, 0.0)
    return (up.moment[0] - dn.moment[0]) / (0.5 * am.rho * v * v * am.s * am.b) / (2 * ph)


@pytest.mark.parametrize("code", WINGED)
def test_stall_strips_leave_attached_flight_to_the_lattice(code: str) -> None:
    """Below the stall the strips add nothing: forces and moments are the lattice's own, even
    rolling, pitching and sideslipping (the fast path and the loop agree)."""
    am = _am(code)
    assert am.strips and all(st.vertical == (abs(st.nz) < 0.5) for st in am.strips)
    bare = dataclasses.replace(am, strips=())
    looped = dataclasses.replace(am, strip_reach=1e9)  # defeats the attached-flow fast path
    for alpha_deg, rates, beta in ((2.0, (0.0, 0.0, 0.0), 0.0), (4.0, (0.4, 0.2, -0.3), 0.05)):
        a = math.radians(alpha_deg)
        vb = (12 * math.cos(a) * math.cos(beta), 12 * math.sin(beta), 12 * math.sin(a) * math.cos(beta))
        with_strips = sixdof.aero_forces(am, vb, rates, {}, 0.5)
        through_loop = sixdof.aero_forces(looped, vb, rates, {}, 0.5)
        assert with_strips.force == through_loop.force and with_strips.moment == through_loop.moment
        # the lumped fallback's stall sigmoid is never exactly zero: it leaks a little below it
        lumped = sixdof.aero_forces(bare, vb, rates, {}, 0.5)
        assert with_strips.force == pytest.approx(lumped.force, rel=1e-3, abs=1e-9)
        assert with_strips.moment == pytest.approx(lumped.moment, rel=1e-3, abs=1e-9)
        assert with_strips.stalled == 0.0


@pytest.mark.parametrize("code", WINGED)
def test_roll_damping_reverses_just_past_the_stall(code: str) -> None:
    """Autorotation: a few degrees past the stall the down-going wing is the more stalled one and
    loses lift, so rolling feeds itself (C_lp > 0), as wind-tunnel rotary-balance data show; well
    past the stall both wings are deep in it and the damping comes back."""
    am = _am(code)
    stall = math.degrees(am.alpha_stall)
    bare = dataclasses.replace(am, body=())  # the fuselage's cross-flow is not the lattice's
    assert _clp(bare, stall - 3.0) == pytest.approx(am.croll_p, rel=1e-6)  # the lattice's, attached
    assert _clp(am, stall + 4.0) > 0.0
    assert _clp(am, stall + 25.0) < _clp(am, stall + 4.0)


@pytest.mark.parametrize("code", TAILED)
def test_a_rudder_nudge_at_the_stall_drops_a_wing(code: str) -> None:
    """A symmetric stall stays wings level; two degrees of rudder at the break stall one wing
    first and it drops past 45 degrees of bank. The lumped flat plate (no strips) barely notices.
    Power off: with the prop's torque trimmed out at cruise and the power cut for the stall, a
    single-prop aircraft drops a wing anyway (``test_power_cut_at_the_stall_...``)."""
    am = _off(code)
    nudge = [sixdof.Input("rudder", "pulse", 2.0, 1.0, 1.0)]
    sym = sixdof.simulate(am, duration=10.0, inputs=sixdof.MANEUVERS["stall"], alt_m=300.0)
    drop = sixdof.simulate(am, duration=10.0, inputs=sixdof.MANEUVERS["stall"] + nudge, alt_m=300.0)
    lumped = sixdof.simulate(
        dataclasses.replace(am, strips=()),
        duration=10.0,
        inputs=sixdof.MANEUVERS["stall"] + nudge,
        alt_m=300.0,
    )
    assert sym.summary()["max_bank_deg"] < 1.0
    assert drop.summary()["max_bank_deg"] > 45.0
    assert lumped.summary()["max_bank_deg"] < 15.0


@pytest.mark.parametrize("code", TAILED)
def test_spin_entry_turns_and_recovers_hands_off(code: str) -> None:
    """Full up elevator and rudder, power off: an incipient spin (heading turns, fast roll), and
    hands off it flies again within a few seconds; the height lost is a real number to plan by."""
    sp = sixdof.spin_entry(_am(code), _am(code).v_trim)
    assert sp["rudder"]
    assert sp["turns"] > 0.4
    assert sp["max_roll_rate_dps"] > 200.0
    assert sp["recovered_s"] is not None and sp["recovered_s"] < 6.0
    assert 20.0 < sp["height_lost_m"] < 200.0


@pytest.mark.parametrize("code", TAILED)
def test_fin_stalls_in_a_large_sideslip(code: str) -> None:
    """Below its stall the fin is the lattice's (directional stability linear in sideslip);
    past it (about 15 degrees) the fin's side force and yaw moment stop growing."""
    am = dataclasses.replace(sixdof.power_off(_am(code)), body=())
    assert any(st.vertical for st in am.strips)

    def cn(beta_deg: float) -> float:
        b = math.radians(beta_deg)
        a = sixdof.aero_forces(am, (12 * math.cos(b), 12 * math.sin(b), 0.0), (0, 0, 0), {}, 0.0)
        return a.moment[2] / (0.5 * am.rho * 144 * am.s * am.b)

    assert cn(8.0) == pytest.approx(am.cn_beta * math.radians(8.0), rel=1e-6)
    assert cn(30.0) < 0.7 * am.cn_beta * math.radians(30.0)


def test_fuselage_crossflow_damps_a_yawing_body() -> None:
    """A uniform body of side drag area k per station turning at r, no translation: the yaw
    moment is -1/2 rho k r|r| sum(x^3 sign x), against the rotation."""
    am = _am("TWX")
    body = tuple((0.5 - (i + 0.5) / 20, 0.0, 0.001, 0.001) for i in range(20))
    am = dataclasses.replace(am, body=body)
    r = 3.0
    f, m = sixdof.body_forces(am, 0.0, 0.0, 0.0, 0.0, 0.0, r)
    want = -0.5 * am.rho * sum(0.001 * (r * x) * abs(r * x) * x for x, *_ in body)
    assert m[2] == pytest.approx(want) and m[2] < 0.0
    assert f[1] == pytest.approx(0.0, abs=1e-12)  # symmetric about the CG
    assert sixdof.crossflow_eta(5.0) == pytest.approx(0.62)
    assert sixdof.body_crossflow(_model("FWX"), 0.0) == ()  # no [fuselage]


@pytest.mark.parametrize("code", TAILED)
def test_held_pro_spin_settles_and_the_standard_recovery_stops_it(code: str) -> None:
    """Pro-spin controls held 10 s: a steady autorotation (turn rate steady, wing stalled) whose
    sink lies between a flat plate falling broadside and the zero-lift dive; the standard
    recovery stops the rotation within a turn. Known blind spot: the spin settles steep (alpha
    below 30), where the stalled tailplane's wake (``tail_shade``, tests/test_tail_wake.py)
    passes behind the fin, so nothing flattens it: a flat spin is not predicted. This test pins
    that down."""
    d = sixdof.developed_spin(_am(code), _am(code).v_trim)
    assert d["spinning"] and d["turn_rate_spread_dps"] < 0.15 * abs(d["turn_rate_dps"])
    assert d["sink_flat_plate_mps"] < d["sink_mps"] < d["sink_dive_mps"]
    assert d["recovered_s"] is not None and d["recovery_turns"] < 1.0
    assert d["type"] == "steep"  # the blind spot


def test_no_rudder_no_spin() -> None:
    assert not sixdof.developed_spin(_am("FLX"), _am("FLX").v_trim)["spinning"]


def test_attitude_hold_rides_out_turbulence_the_bare_airframe_does_not() -> None:
    # FWX rev 2, spiral unstable; rev 3's landing gear hangs mass under the CG and slows the
    # spiral (on this seed it drifts only 14 deg; 25 to 40 on the next three)
    am = sixdof.aero_model(Fleet.load(FLEET).revision("FWX", 2))
    held = sixdof.simulate(am, duration=40.0, turbulence="moderate", seed=4, autopilot=True)
    free = sixdof.simulate(am, duration=40.0, turbulence="moderate", seed=4)
    assert max(abs(x) for x in held.series["phi"]) < 5.0
    assert max(abs(x) for x in free.series["phi"]) > 15.0


def test_turbulence_is_deterministic_for_a_seed() -> None:
    am = _am("FLX")
    a = sixdof.simulate(am, duration=5.0, turbulence="light", seed=7)
    b = sixdof.simulate(am, duration=5.0, turbulence="light", seed=7)
    c = sixdof.simulate(am, duration=5.0, turbulence="light", seed=8)
    assert a.series == b.series
    assert a.series["alt"] != c.series["alt"]
    gust = a.series["gust_w"]
    sigma = math.sqrt(sum(g * g for g in gust) / len(gust))
    assert 0.1 < sigma < 2.0  # light: sigma_w = 0.77 m/s near the ground


def test_multirotors_are_refused() -> None:
    m = dataclasses.replace(_model("FWX"), type="multirotor")
    with pytest.raises(ValueError, match="multirotor"):
        sixdof.aero_model(m)


def test_flight_test_card_and_cli(capsys: pytest.CaptureFixture[str]) -> None:
    card = sixdof.flight_test(_model("FLX"))
    assert {"short_period", "phugoid", "dutch_roll", "roll", "spiral"} <= set(card["modes"])
    assert card["worst_level"] in (1, 2, 3, 4)
    assert {h["criterion"] for h in card["handling"]} >= {"short period damping", "spiral time to double"}
    assert "stall" in card["runs"]
    assert [g["u_mps"] for g in card["gusts"]] == [2.0, 9.14]
    assert any("discrete gusts" in line for line in sixdof.card_lines(card))
    assert card["spin"]["rudder"] is False  # FLX is a flying wing: elevons only
    assert any("no rudder" in line for line in sixdof.card_lines(card))
    assert cli(["flighttest", "FLX"]) == 0
    assert "handling qualities" in capsys.readouterr().out
    assert (
        cli(
            [
                "fly",
                "FWX",
                "--duration",
                "3",
                "--maneuver",
                "aileron-doublet",
                "--input",
                "rudder:pulse:4:1:0.5",
                "--json",
            ]
        )
        == 0
    )
    d = json.loads(capsys.readouterr().out)
    assert d["model"].startswith("FWX") and len(d["t"]) == len(d["series"]["phi"]) > 10
    assert d["lines"][0].startswith("FWX rev")  # the app's console prints these
    with pytest.raises(SystemExit):
        cli(["fly", "FWX", "--maneuver", "loop-the-loop"])


# ------------------------------------------------------------------------------ discrete gusts
@pytest.mark.parametrize("code", ["FWX", "FLX", "TWX", "STX", "QPX"])
def test_plunge_only_gust_load_matches_pratt(code: str) -> None:
    """With pitch frozen (huge Iyy) the aircraft only plunges, which is what Pratt's formula
    models: the simulated load increment of a light 1 - cos gust agrees with it (Pratt's
    alleviation factor is an empirical fit, hence the 15 %)."""
    am = _am(code)
    frozen = dataclasses.replace(am, iyy=am.iyy * 1e4)
    v = 1.5 * am.v_trim
    g = sixdof.gust_response(frozen, v, 1.0)
    assert not g["stalled"]
    assert 0.9 < g["ratio"] < 1.15, g


@pytest.mark.parametrize("code", ["FWX", "TWX", "STX", "QPX"])
def test_tailed_aircraft_take_about_the_pratt_gust_load(code: str) -> None:
    am = _am(code)
    g = sixdof.gust_response(am, 1.5 * am.v_trim, 1.0)
    assert 0.85 < g["ratio"] < 1.15, g


def test_flying_wing_pitches_into_the_gust_and_sheds_load() -> None:
    """FLX has a tenth of the pitch inertia and pitch damping of the tailed designs, so it
    weathercocks into a gust before the load builds: Pratt overstates its load by about half.
    The plunge-only Pratt number in the V-n check is conservative for it."""
    am = _am("FLX")
    g = sixdof.gust_response(am, 1.5 * am.v_trim, 1.0)
    assert g["ratio"] < 0.7, g


def test_a_large_gust_is_capped_by_the_stall() -> None:
    """A 30 ft/s gust at the trim speed of a small UAV is far past the stall: lift, and so the
    load, cannot exceed what cl_max gives at that speed, whatever Pratt says."""
    am = _am("STX")
    v = am.v_trim
    g = sixdof.gust_response(am, v, 9.14)
    cap = 0.5 * am.rho * (v + 1.0) ** 2 * am.s * am.cl_max / (am.mass * sixdof.G)
    assert g["stalled"]
    assert g["n_sim_g"] < min(g["n_pratt_g"], cap * 1.15), (g, cap)
