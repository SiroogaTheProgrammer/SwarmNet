"""The tailplane's stalled wake blanketing the fin (sixdof.tail_shade): the geometry of the
swept wake, and what it takes from the fin's yaw damping at spin angles of attack."""

from __future__ import annotations

import dataclasses
import math
from functools import cache
from pathlib import Path

import pytest

from swarmnet.design import Fleet, sixdof

FLEET = Path(__file__).resolve().parents[1] / "fleet"


@cache
def _am(code: str) -> sixdof.AeroModel:
    return sixdof.aero_model(Fleet.load(FLEET).latest(code))


# a tailplane chord from x = 0 (leading edge) to -0.1 at z = 0 (body axes: x forward, z down)
TAIL = (0.0, -0.1, 0.0, 0.0)


def _fin(le: float, z: float, chord: float = 0.1) -> sixdof.StallStrip:
    """A thin fin strip (one height) with its leading edge at ``le``."""
    return sixdof.StallStrip(
        area=0.01, x=le - 0.25 * chord, y=0.0, z=z, ny=1.0, nz=0.0, slope=3.0, offset=0.0,
        stall=0.3, chord=chord, vertical=True, span=1e-9, shade=TAIL,
    )  # fmt: skip


def _flow(alpha_deg: float) -> tuple[float, float]:
    a = math.radians(alpha_deg)
    return math.cos(a), math.sin(a)


def test_the_wake_is_the_tail_chord_swept_along_the_flow() -> None:
    # at 45 degrees the air rises as fast as it goes aft: a strip 5 cm above the tail is
    # covered where it sits 5 cm behind the tail's chord
    assert sixdof.tail_shade(_fin(-0.05, -0.05), *_flow(45.0)) == pytest.approx(1.0)
    assert sixdof.tail_shade(_fin(-0.10, -0.05), *_flow(45.0)) == pytest.approx(0.5)
    assert sixdof.tail_shade(_fin(-0.15, -0.05), *_flow(45.0)) == pytest.approx(0.0, abs=1e-6)
    assert sixdof.tail_shade(_fin(0.0, -0.05), *_flow(45.0)) == pytest.approx(0.5)
    # flatter flow (60 degrees): the same height is covered closer behind the tail
    h = 0.05 / math.tan(math.radians(60.0))
    assert sixdof.tail_shade(_fin(-h, -0.05), *_flow(60.0)) == pytest.approx(1.0)


def test_an_attached_tail_leaves_a_thin_wake() -> None:
    fin = _fin(-0.05, -0.05)
    assert sixdof.tail_shade(fin, *_flow(5.0)) == 0.0
    lo, hi = (math.degrees(a) for a in sixdof.TAIL_WAKE_ALPHA)
    assert sixdof.tail_shade(fin, *_flow(lo)) == 0.0
    # between the two the wake grows: half-way, a strip wholly in its path is half covered
    mid = 0.5 * (lo + hi)
    h = 0.05 / math.tan(math.radians(mid))
    assert sixdof.tail_shade(_fin(-h, -0.05), *_flow(mid)) == pytest.approx(0.5)


def test_a_fin_below_the_tail_is_clear_nose_up_and_covered_nose_down() -> None:
    # a T-tail's fin hangs below the tailplane: the rising wake misses it ...
    assert sixdof.tail_shade(_fin(-0.05, 0.05), *_flow(45.0)) == 0.0
    # ... and an inverted spin's sinking wake covers it
    assert sixdof.tail_shade(_fin(-0.05, 0.05), *_flow(-45.0)) == pytest.approx(1.0)


def test_no_tailplane_beside_it_no_shade() -> None:
    fin = dataclasses.replace(_fin(-0.05, -0.05), shade=())
    assert sixdof.tail_shade(fin, *_flow(45.0)) == 0.0


def test_conventional_tails_carry_their_tailplane_beside_the_fin() -> None:
    for code in ("TWX", "STX", "FWX"):
        fins = [st for st in _am(code).strips if st.vertical]
        assert fins and all(len(st.shade) == 4 for st in fins), code
        for st in fins:
            le, te, z, _ = st.shade
            assert le > te  # body x forward
            assert st.z <= z + 0.02  # the fin stands on (or above) the tailplane


def _yaw_damping(am: sixdof.AeroModel, alpha_deg: float) -> float:
    """Yaw moment per unit yaw rate at an angle of attack (N m s / rad)."""
    v = am.v_trim
    a = math.radians(alpha_deg)
    vb = (v * math.cos(a), 0.0, v * math.sin(a))
    n0 = sixdof.aero_forces(am, vb, (0.0, 0.0, 0.0), {}, 0.0).moment[2]
    n1 = sixdof.aero_forces(am, vb, (0.0, 0.0, 0.5), {}, 0.0).moment[2]
    return (n1 - n0) / 0.5


@pytest.mark.parametrize("code", ["STX", "FWX"])
def test_the_wake_takes_yaw_damping_at_spin_angles_only(code: str) -> None:
    am = _am(code)
    clear = dataclasses.replace(
        am, strips=tuple(dataclasses.replace(st, shade=()) if st.vertical else st for st in am.strips)
    )
    # cruise: nothing changes
    assert _yaw_damping(am, 4.0) == pytest.approx(_yaw_damping(clear, 4.0), rel=1e-9)
    # a spin's angle of attack: the blanketed fin damps less
    assert _yaw_damping(clear, 45.0) < 0.0
    assert _yaw_damping(am, 45.0) > _yaw_damping(clear, 45.0)
