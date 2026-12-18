"""Ground contact in the six-degree-of-freedom model (design/sixdof.py): the airframe meets the
ground at the outermost points of its 3D model (design/geometry.py), each a spring and damper
with Coulomb friction. Checked against statics (resting, the ground carries the weight) and
the sliding-friction stopping distance v^2 / (2 mu g)."""

from __future__ import annotations

import dataclasses
import math
from functools import cache
from pathlib import Path

import pytest

from swarmnet.design import Fleet, geometry, sixdof
from swarmnet.design.synth import dynamics

FLEET = Path(__file__).resolve().parents[1] / "fleet"
# belly-landers: FWX from rev 3 has landing gear (tests/test_gear.py), rev 2 none
WINGED = ("FWX@2", "QPX", "TWX", "STX", "FLX")


@cache
def _model(code: str):
    """The latest revision of ``code``, or ``CODE@N`` for revision N."""
    name, _, rev = code.partition("@")
    fleet = Fleet.load(FLEET)
    return fleet.revision(name, int(rev)) if rev else fleet.latest(name)


@cache
def _am(code: str) -> sixdof.AeroModel:
    return sixdof.aero_model(_model(code))


def _vacuum(code: str) -> sixdof.AeroModel:
    """The same airframe with (almost) no air: only gravity and the ground act."""
    return dataclasses.replace(_am(code), rho=1e-9)


def _run(am: sixdof.AeroModel, x: list[float], seconds: float, dt: float = 0.005) -> list[float]:
    for _ in range(int(round(seconds / dt)) * sixdof.CONTACT_SUBSTEPS):
        x = sixdof.rk4_step(am, x, {}, 0.0, (0.0, 0.0, 0.0), dt / sixdof.CONTACT_SUBSTEPS, False, True)
    return x


def _settled(code: str) -> list[float]:
    """At rest on the ground: dropped from 2 cm and left 3 s."""
    am = _vacuum(code)
    low = max(c.z for c in am.contacts if c.part != "prop")
    x = sixdof._state(low + 0.02, 0.0, 0.0, 0.0, 0.0, {})
    return _run(am, x, 3.0)


@pytest.mark.parametrize("code", WINGED)
def test_contact_points_are_the_outermost_skin(code: str) -> None:
    """The belly (the lowest skin vertex) and both wingtips are contact points; the prop rim
    points lie on the disc's rim. Landing gear is not skin: its wheels roll (``gear_forces``)."""
    m, am = _model(code), _am(code)
    cg_z = dynamics.inertia_tensor(m)["cg_z_m"]
    skin = [
        v
        for p in geometry.build(m)
        if p.group not in sixdof.CONTACT_SKIP and p.kind not in ("prop", "rotor", "gear")
        for v in p.vertices
    ]
    pts = [c for c in am.contacts if c.part != "prop"]
    tol = sixdof.CONTACT_MERGE_M  # nearby points merge into the lowest of them
    assert max(c.y for c in pts) == pytest.approx(max(v[1] for v in skin), abs=tol)
    assert min(c.y for c in pts) == pytest.approx(min(v[1] for v in skin), abs=tol)
    lowest = max(pts, key=lambda c: c.z)
    assert lowest.z == pytest.approx(cg_z - min(v[2] for v in skin), abs=1e-6)
    rim = [c for c in am.contacts if c.part == "prop"]
    radius = math.sqrt(am.disc_area / math.pi)
    centres = [d[:3] for d in am.discs]
    assert len(rim) == sixdof.PROP_RIM_POINTS * len(centres)
    for c in rim:
        assert min(math.dist((c.x, c.y, c.z), d) for d in centres) == pytest.approx(radius)


@pytest.mark.parametrize("code", WINGED)
def test_at_rest_the_ground_carries_the_weight(code: str) -> None:
    am = _vacuum(code)
    x = _settled(code)
    _, m, load, parts = sixdof.contact_forces(am, x)
    assert load == pytest.approx(am.mass * sixdof.G, rel=0.01)
    assert max(abs(c) for c in m) < 0.02 * am.mass * sixdof.G * am.c  # and balances it
    phi, theta, _ = sixdof.quat_to_euler(*x[6:10])
    assert abs(math.degrees(phi)) < 3 and abs(math.degrees(theta)) < 3
    if code != "FLX":  # a flying wing rests on its pod and wing; the rest on the belly and tail
        assert "wing" not in parts


@pytest.mark.parametrize("code", ["TWX", "FLX"])
def test_a_belly_slide_stops_in_v2_over_2_mu_g(code: str) -> None:
    am = _vacuum(code)
    x = _settled(code)
    x[3] = 8.0  # sliding forward at 8 m/s
    north0, t = x[0], 0.0
    while math.hypot(x[3], x[4]) > 0.01 and t < 5.0:
        x = _run(am, x, 0.005)
        t += 0.005
    assert x[0] - north0 == pytest.approx(8.0**2 / (2 * sixdof.GROUND_FRICTION * sixdof.G), rel=0.03)
    assert t == pytest.approx(8.0 / (sixdof.GROUND_FRICTION * sixdof.G), rel=0.03)


@pytest.mark.parametrize("code", WINGED)
def test_a_hands_off_glide_ends_in_a_belly_landing(code: str) -> None:
    am = _am(code)
    r = sixdof.simulate(am, am.v_trim, 60.0, [], alt_m=sixdof.GLIDE_START_M, glide=True)
    td = r.touchdown
    assert td is not None and td["at_rest"]
    assert abs(td["bank_deg"]) < 2 and (code == "FLX" or "wing" not in td["first"])
    assert 0.5 < td["sink_mps"] < 3.0 and td["peak_g"] < 8.0
    v = td["ground_speed"]
    # friction alone stops it in v^2 / (2 mu g); lift unloads the belly, drag helps the brake
    stop = v * v / (2 * sixdof.GROUND_FRICTION * sixdof.G)
    assert 0.6 * stop < td["slide_m"] < 3 * stop
    assert abs(td["heading_change_deg"]) < 15
    assert any("at rest" in e for e in r.events)


def test_the_stx_fixed_prop_strikes_in_a_belly_landing() -> None:
    """STX's notes: a fixed prop, "carry spares, it takes the belly landings"."""
    am = _am("STX")
    r = sixdof.simulate(am, am.v_trim, 60.0, [], alt_m=sixdof.GLIDE_START_M, glide=True)
    assert r.touchdown["prop_strike"] and any("prop strike" in e for e in r.events)


@pytest.mark.parametrize("code", ["TWX", "FWX@2"])
def test_a_banked_touchdown_catches_a_wingtip_and_ground_loops(code: str) -> None:
    am = _am(code)
    aileron = [sixdof.Input("aileron", "step", 6.0, 2.0)]
    r = sixdof.simulate(am, am.v_trim, 60.0, aileron, alt_m=sixdof.GLIDE_START_M, glide=True)
    td = r.touchdown
    assert td["first"] == ["wing"] and abs(td["bank_deg"]) > 45
    assert abs(td["heading_change_deg"]) > 30


def test_without_contact_the_run_ends_when_the_cg_reaches_the_ground() -> None:
    am = _am("TWX")
    r = sixdof.simulate(am, am.v_trim, 60.0, [], alt_m=sixdof.GLIDE_START_M, glide=True, contact=False)
    assert r.touchdown is None and r.events[-1].endswith("reached the ground")
    assert r.series["alt"][-1] < 0.0
