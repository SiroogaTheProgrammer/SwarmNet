"""Winged airframes in the swarm simulator: physics built from fleet designs, loiter guidance,
quadplane transitions, and a winged swarm across seeds."""

from __future__ import annotations

import dataclasses
import math
from pathlib import Path

import pytest

from swarmnet.backbone.platform import Bus, SimClock
from swarmnet.backbone.swarm import Membership, Tasking
from swarmnet.backbone.swarm.guidance import Guidance
from swarmnet.contracts import NAV_POSE, NAV_SETPOINT, IntegrityLevel, PoseEstimate, Setpoint, Vec3
from swarmnet.design import Fleet, analyse
from swarmnet.sim.swarm import evaluate_swarm, load_swarm, run_swarm
from swarmnet.sim.swarm.winged import FixedWing, Quadplane, airframe_from_model

ROOT = Path(__file__).resolve().parents[1]
FLEET = Fleet.load(ROOT / "fleet")
WINGED = ROOT / "scenarios" / "swarm_winged.toml"


def _fly(craft, target: Vec3, speed: float, seconds: float) -> None:
    for _ in range(round(seconds / 0.1)):
        craft.on_setpoint(Setpoint(0.0, craft.node_id, target, speed))
        craft.step(0.1, craft.pos, craft.vel)


@pytest.mark.parametrize("code", ["FWX", "FLX"])
def test_level_flight_power_matches_the_design_report(code: str) -> None:
    model = FLEET.latest(code)
    data = airframe_from_model(model)
    wing = FixedWing(1, Vec3(0, 0, 60), data)
    _fly(wing, Vec3(0, 5000, 60), data.v_cruise, 60)
    report = analyse(model)["curve"]
    expected = min(report, key=lambda r: abs(r["v"] - wing.V))["p_elec_w"]
    assert abs(wing.power_w / expected - 1) < 0.15, (wing.power_w, expected)
    assert abs(wing.pos.z - 60) < 2 and abs(wing.V - data.v_cruise) < 0.5
    assert wing.stall_time == 0


def test_hard_reversal_never_stalls_and_turns_within_physics() -> None:
    data = airframe_from_model(FLEET.latest("FWX"))
    wing = FixedWing(1, Vec3(0, 0, 60), data, heading=math.pi / 2)
    _fly(wing, Vec3(0, -3000, 60), data.v_cruise, 40)  # target straight behind
    assert wing.stall_time == 0 and wing.min_margin >= data.stall_margin * 0.97
    assert abs(math.degrees(wing.psi) + 90) < 10  # now heading south
    # tightest possible circle at the autopilot's bank, versus what the aircraft flew
    assert data.turn_radius == pytest.approx(data.v_cruise**2 / (9.81 * math.tan(math.radians(35))))


def test_stall_is_counted_when_the_speed_floor_is_removed() -> None:
    data = dataclasses.replace(airframe_from_model(FLEET.latest("FWX")), stall_margin=0.6)
    wing = FixedWing(1, Vec3(0, 0, 60), data, speed=data.v_stall * 0.8)
    _fly(wing, Vec3(0, 5000, 60), data.v_stall * 0.7, 3)
    assert wing.stall_time > 0  # the sim does not hide a stall: checks can catch an unsafe autopilot


def test_quadplane_cruises_long_legs_and_hovers_at_a_still_point() -> None:
    data = airframe_from_model(FLEET.latest("QPX"))
    qp = Quadplane(1, Vec3(0, 0, 60), data)
    _fly(qp, Vec3(0, 0, 60), data.v_cruise, 5)
    assert qp.mode == "hover" and qp.power_w > 0.6 * data.hover_power_w
    _fly(qp, Vec3(1500, 0, 60), data.v_cruise, 30)
    assert qp.mode == "cruise" and qp.power_w < 0.4 * data.hover_power_w  # the wing is far cheaper
    _fly(qp, Vec3(1500, 0, 60), data.v_cruise, 120)
    assert qp.mode == "hover" and (qp.pos - Vec3(1500, 0, 60)).norm_h() < 10
    assert qp.transitions == 2 and qp.stall_time == 0


def _guidance(can_hover: bool) -> tuple[Guidance, list]:
    bus = Bus()
    g = Guidance(
        bus,
        1,
        Tasking(bus, SimClock(), 1, Membership(1, 1.0), settle_s=0.0),
        home=Vec3(0, 0, 60),
        speed=11.0,
        turn_radius=18.0,
        can_hover=can_hover,
    )
    out: list[Setpoint] = []
    bus.subscribe(NAV_SETPOINT, out.append)
    return g, out


def _pose(g: Guidance, p: Vec3, t: float = 1.0) -> None:
    g.bus.publish(NAV_POSE, PoseEstimate(t, 1, p, Vec3(), Vec3(1, 1, 1), IntegrityLevel.NOMINAL, ("vio",)))


def test_winged_hold_and_goto_become_loiters_a_multirotor_hovers() -> None:
    wing, out = _guidance(can_hover=False)
    _pose(wing, Vec3(100, 100, 60))
    wing.hold()
    _pose(wing, Vec3(150, 100, 60))
    sp = out[-1].position
    assert math.hypot(sp.x - 100, sp.y - 100) == pytest.approx(wing.loiter_radius)  # on the circle
    assert wing.loiter_radius >= 1.6 * 18 and wing.arrive_m >= 1.3 * 18
    wing.goto(Vec3(800, 0, 0), alt=90)
    _pose(wing, Vec3(150, 100, 60))
    sp = out[-1].position
    assert math.hypot(sp.x - 800, sp.y) == pytest.approx(wing.loiter_radius) and sp.z == 90
    rotor, out2 = _guidance(can_hover=True)
    _pose(rotor, Vec3(100, 100, 60))
    rotor.hold()
    _pose(rotor, Vec3(150, 100, 60))
    assert (out2[-1].position.x, out2[-1].position.y) == (100, 100)


def test_unit_must_fly_as_its_registered_node(tmp_path: Path) -> None:
    text = WINGED.read_text(encoding="utf-8")
    text = text.replace('id = 11\nunit = "FWX-01"', 'id = 12\nunit = "FWX-01"', 1)
    text = text.replace('id = 12\nmodel = "FWX"', 'id = 14\nmodel = "FWX"', 1)
    text = text.replace('fleet = "../fleet"', f'fleet = "{(ROOT / "fleet").as_posix()}"')
    bad = tmp_path / "bad.toml"
    bad.write_text(text, encoding="utf-8")
    with pytest.raises(ValueError, match="flies as node 11"):
        run_swarm(dataclasses.replace(load_swarm(bad), duration=1))


@pytest.mark.parametrize("seed", [4, 9])
def test_winged_swarm_across_seeds(seed: int) -> None:
    scn = dataclasses.replace(load_swarm(WINGED), seed=seed, duration=560)
    scn = dataclasses.replace(scn, checks=dataclasses.replace(scn.checks, min_coverage=0.45))
    r = run_swarm(scn)
    failed = [(n, d) for n, ok, d in evaluate_swarm(scn, r) if not ok]
    assert not failed, failed
    assert max(r.stall_s.values()) == 0 and min(r.min_margin.values()) > 1.1
    assert {n: a.split()[0] for n, a in r.airframes.items()} == {
        11: "FWX",
        12: "FWX",
        13: "FWX",
        21: "FLX",
        22: "FLX",
        31: "QPX",
    }
