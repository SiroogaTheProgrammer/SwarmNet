"""The blade-element propeller (design/propeller.py) and what it adds to the 6-DOF model: the
prop's normal force and thrust offset (P-factor) across the disc, and its gyroscopic moment."""

from __future__ import annotations

import dataclasses
import math
from functools import cache
from pathlib import Path

import pytest

from swarmnet.design import Fleet, propeller, sixdof

FLEET = Path(__file__).resolve().parents[1] / "fleet"


@cache
def _am(code: str) -> sixdof.AeroModel:
    return sixdof.aero_model(Fleet.load(FLEET).latest(code))


# an untwisted blade of constant chord with a given uniform inflow and no profile drag: the
# classical small-angle rotor results, integrated from the root cut-out x0 to the tip
R, CHORD, THETA, BLADES, A, X0 = 0.5, 0.05, 0.1, 2, 5.7, 0.25


def _untwisted(lam: float, mu: float) -> tuple[propeller.Loads, float, float]:
    tip = 2 * math.pi * R  # n = 1 rev/s
    ld = propeller.loads(
        R, CHORD, lambda r: THETA, 1.0, 0.0, mu * tip, 1.0,
        blades=BLADES, lift_slope=A, cd0=0.0, cd2=0.0, stall=None, alpha0=0.0, root=X0,
        v_induced=lam * tip, radial=400, azimuth=64,
    )  # fmt: skip
    return ld, math.pi * R * R * tip * tip, BLADES * CHORD / (math.pi * R)


@pytest.mark.parametrize("lam, mu", [(0.01, 0.02), (0.005, 0.01), (0.01, 0.05)])
def test_blade_sums_match_the_closed_forms_of_an_untwisted_blade(lam: float, mu: float) -> None:
    ld, norm, sigma = _untwisted(lam, mu)
    ct = sigma * A / 2 * (THETA * (1 - X0**3) / 3 + THETA * mu * mu / 2 * (1 - X0) - lam / 2 * (1 - X0**2))
    ch = sigma * A * THETA * lam * mu / 4 * (1 - X0)
    cm = sigma * A * mu * (THETA * (1 - X0**3) / 3 - lam * (1 - X0**2) / 4) / 2
    assert ld.thrust / norm == pytest.approx(ct, rel=1e-3)
    # against the hub's motion, and the advancing side pulls harder (right hand: -c)
    assert -ld.h / norm == pytest.approx(ch, rel=1e-3)
    assert -ld.m_c / (norm * R) == pytest.approx(cm, rel=1e-3)
    # uniform inflow: nothing across the cross-flow
    assert abs(ld.side) < 1e-9 * abs(ld.h) + 1e-15 and abs(ld.m_s) < 1e-9 * abs(ld.m_c) + 1e-15


def test_a_left_hand_prop_mirrors_a_right_hand_one() -> None:
    args = (0.1, 0.02, propeller.helix(0.2, 0.6), 150.0, 10.0, 3.0)
    r, lft = propeller.loads(*args, hand=1), propeller.loads(*args, hand=-1)
    assert lft.thrust == pytest.approx(r.thrust) and lft.torque == pytest.approx(r.torque)
    assert lft.h == pytest.approx(r.h) and r.h < 0.0
    assert lft.m_c == pytest.approx(-r.m_c) and r.m_c < 0.0


def test_momentum_inflow_carries_the_thrust() -> None:
    radius, rho = 0.1, 1.225
    ld = propeller.loads(radius, 0.02, propeller.helix(0.2, 0.6), 150.0, 10.0, 2.0, rho)
    vi = ld.v_induced
    momentum = 2 * rho * math.pi * radius**2 * vi * math.hypot(10.0 + vi, 2.0)
    assert ld.thrust == pytest.approx(momentum, rel=1e-6)


@pytest.mark.parametrize("ratio", [0.44, 0.556, 0.667, 0.8])
def test_the_prop_is_the_one_the_simulator_assumes(ratio: float) -> None:
    tab = propeller.table(ratio)
    assert tab.ct[0] == pytest.approx(propeller.C_T0, rel=1e-4)  # static thrust: slipstream.C_T0
    figure_of_merit = tab.ct[0] ** 1.5 / (math.sqrt(2) * tab.cp[0])
    # small props fall well short of the ideal disc: the UIUC static tests of APC Thin Electric
    # props measure 0.28 (8x8) to 0.57 (10x5), falling as the pitch rises
    assert 0.3 < figure_of_merit < 0.6
    # thrust falls steadily with advance ratio, to zero a little past the geometric pitch (a
    # cambered blade still lifts at zero angle): the UIUC wind-tunnel runs of APC Thin Electric
    # props reach zero thrust at 1.07..1.36 x P/D
    assert all(a > b for a, b in zip(tab.ct, tab.ct[1:], strict=False))
    assert 1.05 < tab.j_zero / ratio < 1.36
    best = max(c * j / p for c, j, p in zip(tab.ct, tab.j, tab.cp, strict=True))
    # measured APC Thin Electric peaks are 0.63 (9x4.5) to 0.74 (8x8). The calibrated section
    # reads real blades within 8 % (tests/test_prop_calibration.py), but this constant-chord
    # stand-in, its chord set by the static thrust, is wider than a real blade at low pitch and
    # reads about 0.50 at P/D 0.44: a known limit of the generic prop, not of the section
    assert 0.45 < best < 0.86


@pytest.mark.parametrize(
    "name, ratio",
    [("9x5", 5 / 9), ("2 x 9x5 folding", 5 / 9), ("8 x 6 pusher", 0.75), ("10x4.7", 0.47), ("", 0.55)],
)
def test_pitch_ratio_from_the_prop_name(name: str, ratio: float) -> None:
    assert propeller.pitch_ratio(name) == pytest.approx(ratio)


@pytest.mark.parametrize("thrust, v", [(5.0, 0.0), (5.0, 8.0), (2.0, 15.0), (0.3, 20.0), (0.05, 21.0)])
def test_operating_point_makes_the_thrust_at_the_speed(thrust: float, v: float) -> None:
    tab, rho, d = propeller.table(0.556), 1.225, 0.229
    j, n = propeller.operating_point(tab, thrust, v, rho, d)
    i = max(k for k in range(len(tab.j) - 1) if tab.j[k] <= j)
    ct = tab.ct[i] + (j - tab.j[i]) / (tab.j[i + 1] - tab.j[i]) * (tab.ct[i + 1] - tab.ct[i])
    assert ct * rho * n * n * d**4 == pytest.approx(thrust, rel=1e-4)
    assert j == pytest.approx(v / (n * d), abs=1e-4)
    assert propeller.operating_point(tab, 0.0, v, rho, d)[1] == 0.0  # no thrust: stopped


def test_prop_inertia_from_its_catalogue_mass() -> None:
    i9 = propeller.inertia(9 * 0.0254)  # a 9 inch APC E prop weighs about 13 g
    assert 2.5e-5 < i9 < 6e-5
    assert propeller.inertia(2 * 0.229) == pytest.approx(32 * propeller.inertia(0.229))


def _single(am: sixdof.AeroModel, x: float, hand: int) -> sixdof.AeroModel:
    return dataclasses.replace(am, discs=((x, 0.0, 0.0, hand),), thrust_dir=(1.0, 0.0, 0.0))


@pytest.mark.parametrize("hand", [1, -1])
def test_nose_high_a_tractor_prop_lifts_its_nose_and_yaws_it_to_the_rising_blade(hand: int) -> None:
    am = _single(_am("STX"), 0.25, hand)
    v, a = 12.0, math.radians(10.0)
    f, m = sixdof.prop_cross(am, (v * math.cos(a), 0.0, v * math.sin(a)), (0.0, 0.0, 0.0), 3.0)
    assert f[2] < 0.0 and abs(f[1]) < 1e-12  # the normal force points up, the way the air goes
    assert m[1] == pytest.approx(-0.25 * f[2])  # ahead of the CG: nose up (destabilising)
    # P-factor: the descending blade pulls harder, so a right-hand prop yaws the nose left
    assert m[2] * hand < 0.0


def test_a_spinning_prop_turns_a_pitch_into_a_yaw() -> None:
    am = _single(_am("STX"), 0.0, 1)  # at the CG: no cross-flow from the pitch rate
    q, thrust, v = 1.5, 3.0, 12.0
    _, n = propeller.operating_point(am.prop_table, thrust, v, am.rho, am.prop_diameter)
    f, m = sixdof.prop_cross(am, (v, 0.0, 0.0), (0.0, q, 0.0), thrust)
    spin = am.prop_inertia * 2 * math.pi * n
    # -omega x H with H along +x: pitching up, a right-hand prop yaws the nose right
    assert m[2] == pytest.approx(q * spin) and m[2] > 0.0
    assert f == [0.0, 0.0, 0.0] and m[0] == 0.0 and m[1] == 0.0


def test_the_tractor_prop_moves_the_neutral_point_forward() -> None:
    am = _am("STX")
    bare = dataclasses.replace(am, prop_table=None)
    v, thr = am.v_trim, 0.6

    def cm_slope(model: sixdof.AeroModel) -> float:
        out = []
        for a in (math.radians(2.0), math.radians(6.0)):
            ae = sixdof.aero_forces(model, (v * math.cos(a), 0.0, v * math.sin(a)), (0.0, 0.0, 0.0), {}, thr)
            out.append(ae.moment[1] / (0.5 * model.rho * v * v * model.s * model.c))
        return (out[1] - out[0]) / math.radians(4.0)

    with_prop, without = cm_slope(am), cm_slope(bare)
    assert without < 0.0
    shift = (with_prop - without) / am.cl_alpha  # of the mean chord
    assert 0.001 < shift < 0.05  # a little less static margin, not a different aircraft


def test_power_off_has_no_prop_loads() -> None:
    off = sixdof.aero_model(Fleet.load(FLEET).latest("STX"), power_effects=False)
    assert off.prop_table is None
    f, m = sixdof.prop_cross(off, (12.0, 0.0, 2.0), (0.3, 0.5, 0.2), 3.0)
    assert f == [0.0, 0.0, 0.0] and m == [0.0, 0.0, 0.0]
