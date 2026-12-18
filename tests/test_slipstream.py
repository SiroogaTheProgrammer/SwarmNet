"""Propeller power effects (design/slipstream.py and the props in design/sixdof.py): the actuator
disc against momentum theory, the slipstream on the lattice against the lattice itself, swirl
against the torque that makes it, and what each does to trim and handling."""

from __future__ import annotations

import dataclasses
import math
from functools import cache
from pathlib import Path

import pytest

from swarmnet.design import Fleet, Surface, checks, controls, sixdof, slipstream, vlm
from swarmnet.design.model import MassItem, Model, PropDisc, prop_discs

FLEET = Path(__file__).resolve().parents[1] / "fleet"
RHO = 1.225


@cache
def _model(code: str) -> Model:
    return Fleet.load(FLEET).latest(code)


@cache
def _am(code: str) -> sixdof.AeroModel:
    return sixdof.aero_model(_model(code))


# ---------------------------------------------------------------- momentum theory


def test_static_wake_speed_is_momentum_theory() -> None:
    """Static thrust T through a disc of area A: the far wake leaves at sqrt(2 T / (rho A)), and
    in flight the thrust is the mass flow through the disc times the speed it gains."""
    area, t = 0.05, 8.0
    assert slipstream.far_wake_increase(0.0, t, RHO, area) == pytest.approx(math.sqrt(2 * t / (RHO * area)))
    for v in (5.0, 15.0, 30.0):
        dv = slipstream.far_wake_increase(v, t, RHO, area)
        assert RHO * area * (v + 0.5 * dv) * dv == pytest.approx(t, rel=1e-12)
    assert slipstream.far_wake_increase(10.0, 0.0, RHO, area) == 0.0


def test_actuator_disc_field_and_contraction() -> None:
    """Half the far-wake increase at the disc, all of it far behind, a little ahead; the tube
    contracts to 1/sqrt(2) of the disc static and not at all with no thrust."""
    r = 0.1
    assert slipstream.axial_fraction(0.0, r) == pytest.approx(0.5)
    assert slipstream.axial_fraction(100.0, r) == pytest.approx(1.0, abs=1e-5)
    assert 0.0 < slipstream.axial_fraction(-0.2, r) < 0.1
    assert slipstream.tube_radius(1e3, r, 1e9) == pytest.approx(r / math.sqrt(2), rel=1e-4)
    assert slipstream.tube_radius(0.5, r, 0.0) == pytest.approx(r)
    assert slipstream.tube_radius(0.0, r, 3.0) == pytest.approx(r)


def test_segment_circle_overlap() -> None:
    share, mid = slipstream.overlap((-1.0, 0.0), (1.0, 0.0), (0.0, 0.0), 0.5)
    assert share == pytest.approx(0.5) and mid == pytest.approx((0.0, 0.0))
    share, mid = slipstream.overlap((0.0, 0.0), (1.0, 0.0), (0.0, 0.0), 0.5)
    assert share == pytest.approx(0.5) and mid == pytest.approx((0.25, 0.0))
    assert slipstream.overlap((-1.0, 0.6), (1.0, 0.6), (0.0, 0.0), 0.5)[0] == 0.0


def test_swirl_carries_the_shaft_torque() -> None:
    """Solid-body swirl ws at the disc edge: the angular momentum flux rho V pi R^3 ws / 2 is Q."""
    q, v, r = 0.3, 12.0, 0.12
    ws = slipstream.swirl_speed(q, v, RHO, r)
    assert RHO * v * math.pi * r**3 * ws / 2 == pytest.approx(q)


# ---------------------------------------------------------------- the jet on the lattice


def _lattice_force(lat: vlm.Lattice, ref: vlm.Vec, u: float, v: float, w: float) -> tuple[float, ...]:
    """Body-axis force and moment of the lattice in a uniform onset (body u, v, w), unit density."""
    gx, gy, gz = (lat.unit_solutions[k] for k in "xyz")
    on = (u, -v, w)  # lattice axes: x aft, y right, z up; the air comes from ahead
    gamma = [on[0] * a + on[1] * b + on[2] * c for a, b, c in zip(gx, gy, gz, strict=True)]
    fx, fy, fz, mx, my, mz = controls._forces(lat, on, gamma, ref)
    return (-fx, fy, -fz, -mx, my, -mz)


@pytest.mark.parametrize("code", ("FWX", "TWX"))
def test_a_jet_covering_everything_is_just_faster_air(code: str) -> None:
    """If the jet covered every panel uniformly the aircraft would simply fly in faster air: the
    tables' exact quadratic decomposition must give the lattice's own force at (u + dv, v, w)."""
    m = _model(code)
    lat = vlm.build(m, 12, 4)
    ref = (m.cg_x, 0.0, 0.0)
    tab = slipstream.tables(m, lat, ref, 2.0, 0.5, 12.0, RHO, axial=[1.0] * len(lat.panels))
    assert tab is not None
    u, v, w, dv = 11.0, 0.8, 0.9, 6.0
    want = [
        a - b
        for a, b in zip(
            _lattice_force(lat, ref, u + dv, v, w), _lattice_force(lat, ref, u, v, w), strict=True
        )
    ]
    got = [dv * (u * tab.fu[k] + v * tab.fv[k] + w * tab.fw[k]) + dv * dv * tab.fjj[k] for k in range(6)]
    assert got == pytest.approx(want, rel=1e-9, abs=1e-12)


def _flat_wing() -> Model:
    w = Surface("wing", "wing", x=0.0, span=1.6, root_chord=0.2, tip_chord=0.2, airfoil="flat_plate")
    return Model("t", "TT", "flying_wing", 1, (w,), masses=(MassItem("m", 1, 0.05),))


def test_a_jet_on_a_flat_wing_lifts_only_at_an_angle_of_attack() -> None:
    """Uncambered and untwisted: the jet alone (along the chord) makes no lift; with the wing at
    an angle of attack the faster air in the tube adds lift (up, body -z) and no side force."""
    m = _flat_wing()
    lat = vlm.build(m, 12, 4)
    disc = (PropDisc(x=-0.2, y=0.0, z=0.0, diameter=0.3, hand=0, pusher=False, stated=True),)
    tab = slipstream.tables(m, lat, (0.05, 0.0, 0.0), 0.0, 0.5, 12.0, RHO, disc)
    assert tab is not None
    assert tab.fu[2] == pytest.approx(0.0, abs=1e-12) and tab.fjj[2] == pytest.approx(0.0, abs=1e-12)
    assert tab.fw[2] < 0.0  # positive w (nose up): more lift in the jet
    assert tab.fw[1] == pytest.approx(0.0, abs=1e-12) and tab.fw[3] == pytest.approx(0.0, abs=1e-12)


def test_swirl_on_the_wing_takes_back_most_of_the_torque() -> None:
    """The wing straightens the swirl behind a right-hand tractor (FWX): it rolls the aircraft
    right, against the torque reaction, by a good share of the torque, in flight with the
    thrust that makes that torque. Not a strict bound: the wing's own trailing vortices carry
    angular momentum too, and the jet is frozen (the wing does not weaken the swirl it sits in),
    so with a chord long against the prop's radius the lattice can take back more than all."""
    m = _model("FWX")
    wing_only = dataclasses.replace(m, surfaces=tuple(s for s in m.surfaces if s.role == "wing"))
    lat = vlm.build(wing_only, 12, 4)
    discs = prop_discs(m)
    assert len(discs) == 1 and discs[0].hand == 1 and not discs[0].pusher
    tab = slipstream.tables(wing_only, lat, (m.cg_x, 0.0, 0.0), 2.0, 0.5, 11.0, RHO, discs)
    assert tab is not None
    u, q, thrust = 11.0, 0.25, 12.0
    area = math.pi * discs[0].diameter ** 2 / 4
    dv = slipstream.far_wake_increase(u, thrust, RHO, area)
    ws = slipstream.swirl_speed(q, u + 0.5 * dv, RHO, discs[0].diameter / 2)
    roll = RHO * (ws * u * tab.su[3] + ws * ws * tab.sss[3] + dv * ws * tab.sjs[3])
    assert 0.5 * q < roll < 1.2 * q


# ---------------------------------------------------------------- the props on the aircraft


def test_prop_discs_come_from_the_propulsion_block() -> None:
    fwx, flx, twx = (prop_discs(_model(c)) for c in ("FWX", "FLX", "TWX"))
    assert len(fwx) == 1 and not fwx[0].pusher and fwx[0].hand == 1  # tractor, turns right by default
    assert len(flx) == 1 and flx[0].pusher and flx[0].hand == -1  # pusher, seen from ahead
    assert len(twx) == 2 and all(d.stated for d in twx)
    right, left = sorted(twx, key=lambda d: -d.y)
    assert right.y == pytest.approx(0.30) and left.y == pytest.approx(-0.30)
    assert (right.hand, left.hand) == (1, -1)  # "outboard": tops of the discs turn away from the body


def test_checks_refuse_a_bad_rotation() -> None:
    m = _model("FWX")
    bad = dataclasses.replace(m, propulsion=dataclasses.replace(m.propulsion, rotation="sideways"))
    assert any("rotation" in f.text and f.level == "error" for f in checks.check_model(bad))
    single = dataclasses.replace(m, propulsion=dataclasses.replace(m.propulsion, rotation="outboard"))
    assert any("pair of props" in f.text and f.level == "error" for f in checks.check_model(single))
    assert not [f for f in checks.check_model(m) if "rotation" in f.text]


def test_counter_rotating_twin_has_no_lateral_power_effect() -> None:
    am = _am("TWX")
    assert not am.asymmetric
    a = math.radians(4.0)
    vb = (12 * math.cos(a), 0.0, 12 * math.sin(a))
    f, mom, dv, ws = sixdof.power_terms(am, vb, {}, 1.0, 8.0)
    assert dv > 0 and ws > 0
    assert f[1] == pytest.approx(0.0, abs=1e-9)
    assert mom[0] == pytest.approx(0.0, abs=1e-9) and mom[2] == pytest.approx(0.0, abs=1e-9)


def test_props_above_the_cg_pitch_the_nose_down() -> None:
    """TWX's motors sit above the centre of gravity: thrust alone (no wash) pitches nose down,
    so it trims with more up elevator at full power than power off."""
    am = _am("TWX")
    assert all(d[2] < 0 for d in am.discs)  # body z down: above the CG
    _, mom, _, _ = sixdof.power_terms(dataclasses.replace(am, slip=None), (12.0, 0.0, 0.0), {}, 1.0, 8.0)
    assert mom[1] < 0.0
    off = sixdof.aero_model(_model("TWX"), power_effects=False)
    on, bare = sixdof.trim(am, am.v_trim, throttle=1.0), sixdof.trim(off, off.v_trim, throttle=1.0)
    assert on.elevator_deg < bare.elevator_deg - 1.0  # trailing edge up: nose up


@pytest.mark.parametrize("code,ratio", [("FWX", 1.5), ("STX", 1.5), ("FLX", None)])
def test_a_tail_in_the_jet_works_harder_with_power(code: str, ratio: float | None) -> None:
    """Elevator pitch power at full throttle against the same flight power off: a tractor's
    tail sits in the jet and gains; a pusher's surfaces sit ahead of it and do not."""
    am = _am(code)
    tr = sixdof.trim(am, am.v_trim)
    a = math.radians(tr.alpha_deg)
    vb = (am.v_trim * math.cos(a), 0.0, am.v_trim * math.sin(a))

    def power(thr: float) -> float:
        up, dn = tr.surfaces(), tr.surfaces()
        up["elevator"] += math.radians(2.0)
        dn["elevator"] -= math.radians(2.0)
        return (
            sixdof.aero_forces(am, vb, (0, 0, 0), up, thr).moment[1]
            - (sixdof.aero_forces(am, vb, (0, 0, 0), dn, thr).moment[1])
        )

    gain = power(1.0) / power(0.0)
    if ratio is None:
        assert gain == pytest.approx(1.0, abs=0.02)
    else:
        assert gain > ratio


@pytest.mark.parametrize("code,sign", [("FWX", -1.0), ("STX", -1.0), ("QPX", 1.0)])
def test_a_single_prop_needs_rudder_against_its_swirl(code: str, sign: float) -> None:
    """A right-hand tractor's swirl strikes the fin from the left and yaws the nose left: it
    trims with right rudder (negative here), more of it at full power in a climb; a left-hand
    pusher the other way. Trimmed, it flies straight hands off."""
    am = _am(code)
    assert am.asymmetric
    cruise = sixdof.trim(am, am.v_trim)
    climb = sixdof.trim(am, am.v_trim, gamma_deg=5.0, throttle=None)
    assert cruise.ok and math.copysign(1.0, cruise.rudder_deg) == sign
    assert abs(climb.rudder_deg) > abs(cruise.rudder_deg)
    run = sixdof.simulate(am, duration=10.0)
    assert max(abs(p) for p in run.series["phi"]) < 0.5
    assert max(abs(p) for p in run.series["psi"]) < 0.5


@pytest.mark.parametrize("code", ("FWX", "QPX", "STX"))
def test_power_cut_at_the_stall_drops_a_single_props_wing(code: str) -> None:
    """Trimmed against the torque and swirl at cruise, then power off for the stall: the rudder
    and aileron trim is now an input of its own, and the wing drops (power-off, the same stall
    stays wings level: test_a_rudder_nudge_at_the_stall_drops_a_wing). The counter-rotating
    twin has nothing to trim out and stays level."""
    run = sixdof.simulate(_am(code), duration=10.0, inputs=sixdof.MANEUVERS["stall"], alt_m=300.0)
    assert run.summary()["max_bank_deg"] > 30.0
    twin = sixdof.simulate(_am("TWX"), duration=10.0, inputs=sixdof.MANEUVERS["stall"], alt_m=300.0)
    assert twin.summary()["max_bank_deg"] < 1.0


# ---------------------------------------------------------------- controls move the stall


def test_a_deflected_aileron_moves_its_strips_stall() -> None:
    """Trailing edge down raises a section's lift and lowers the angle it stalls at: just below
    the clean stall, full aileron stalls the wing whose aileron is down and the roll falls short
    of the lattice's straight line; past the stall the aileron loses much of its power (before
    strips saw the controls, it kept all of it). Well below the stall nothing changes, and the
    attached-flow fast path agrees with the strip loop with the controls deflected."""
    am = _am("FWX")
    assert any(st.dzl[1] for st in am.strips)
    flat = dataclasses.replace(
        am, strips=tuple(dataclasses.replace(st, dzl=(0.0,) * 4) for st in am.strips), strip_dz_max=(0.0,) * 4
    )
    looped = dataclasses.replace(am, strip_reach=1e9)
    ail = {"aileron": math.radians(20.0)}

    def at(model: sixdof.AeroModel, alpha_deg: float, surf: dict[str, float]) -> sixdof.Aero:
        a = math.radians(alpha_deg)
        return sixdof.aero_forces(model, (12 * math.cos(a), 0.0, 12 * math.sin(a)), (0, 0, 0), surf, 0.0)

    stall = math.degrees(am.alpha_stall)
    near = stall - 2.0
    assert at(am, near, {}).stalled == 0.0
    assert at(am, near, ail).stalled > 0.0 and at(flat, near, ail).stalled == 0.0
    assert 0.0 < at(am, near, ail).moment[0] < 0.95 * at(flat, near, ail).moment[0]
    past, attached = at(am, stall + 2.0, ail), at(am, 2.0, ail)
    assert 0.0 < past.moment[0] - at(am, stall + 2.0, {}).moment[0] < 0.7 * attached.moment[0]
    low = at(am, 2.0, ail)
    assert low.moment == at(flat, 2.0, ail).moment and low.stalled == 0.0
    for alpha_deg in (2.0, near, stall + 3.0):
        assert at(am, alpha_deg, ail).moment == pytest.approx(at(looped, alpha_deg, ail).moment, rel=1e-12)
