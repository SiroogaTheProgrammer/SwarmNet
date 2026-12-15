"""Flight actions as part motions (design/actuate.py): the sign conventions, the mixing per
architecture, and that every key names a real CAD part."""

from __future__ import annotations

import json
from pathlib import Path

import pytest

from swarmnet.design import Fleet, actuate, geometry
from swarmnet.design.__main__ import main as design_cli

FLEET = Fleet.load(Path(__file__).resolve().parents[1] / "fleet")


@pytest.mark.parametrize("code", sorted(FLEET.models))
def test_every_key_is_a_part_and_every_control_moves_somewhere(code: str) -> None:
    parts = geometry.build(FLEET.latest(code))
    names = {p.name for p in parts}
    acts = actuate.actions(FLEET.latest(code), parts)
    assert {"neutral", "cruise"} <= set(acts)
    for name, act in acts.items():
        assert set(act["surfaces"]) <= names and set(act["motors"]) <= names, name
        assert all(0.0 <= t <= 1.0 for t in act["motors"].values()), name
        assert all(abs(d) <= 25.0 for d in act["surfaces"].values()), name
    assert not any(acts["neutral"]["surfaces"].values()) and not any(acts["neutral"]["motors"].values())
    for p in parts:
        if p.kind == "control":
            assert any(act["surfaces"][p.name] for act in acts.values()), p.name


def test_roll_right_raises_the_right_aileron_and_lowers_the_left() -> None:
    s = actuate.actions(FLEET.latest("STX"))["roll_right"]["surfaces"]
    assert s["aileron (right)"] < 0 < s["aileron (left)"]  # positive is trailing edge down
    assert s["aileron (right)"] == -s["aileron (left)"]
    assert s["elevator"] == 0 and s["fin rudder"] == 0


def test_elevons_mix_pitch_and_roll() -> None:
    acts = actuate.actions(FLEET.latest("FLX"))
    up = acts["pitch_up"]["surfaces"]
    assert up["elevon (right)"] == up["elevon (left)"] < 0  # nose up: both trailing edges up
    roll = acts["roll_left"]["surfaces"]
    assert roll["elevon (left)"] < 0 < roll["elevon (right)"]
    assert "hover" not in acts and "flaps" not in acts and "yaw_left" not in acts  # nothing to do it with


def test_rudder_and_twin_props_yaw_the_same_way() -> None:
    m = FLEET.latest("TWX")
    parts = geometry.build(m)
    act = actuate.actions(m, parts)["yaw_right"]
    assert act["surfaces"]["fin rudder"] > 0  # trailing edge to the right: nose right
    hub_y = {p.name: p.meta["hub"][1] for p in parts if p.kind == "prop"}
    left = next(n for n, y in hub_y.items() if y < 0)
    right = next(n for n, y in hub_y.items() if y > 0)
    assert act["motors"][left] > act["motors"][right]  # the left motor pushes the nose right


def test_hover_spins_only_the_lift_rotors_and_flaps_go_down() -> None:
    m = FLEET.latest("QPX")
    parts = geometry.build(m)
    acts = actuate.actions(m, parts)
    kinds = {p.name: p.kind for p in parts}
    hover = acts["hover"]["motors"]
    assert all((t > 0) == (kinds[n] == "rotor") for n, t in hover.items())
    flaps = acts["flaps"]["surfaces"]
    assert flaps["flap (right)"] == flaps["flap (left)"] > 0


def test_props_carry_their_hub_and_spin_axis() -> None:
    for p in geometry.build(FLEET.latest("QPX")):
        if p.kind in ("prop", "rotor"):
            assert len(p.meta["hub"]) == 3 and abs(sum(c * c for c in p.meta["axis"]) - 1) < 1e-9
            assert p.meta["hand"] in (1, -1)
            if p.kind == "rotor":
                assert p.meta["axis"] == [0.0, 0.0, 1.0]


def test_mesh_json_carries_the_actions_and_the_cli_prints_them(capsys) -> None:
    assert design_cli(["mesh", "QPX", "--json"]) == 0
    d = json.loads(capsys.readouterr().out)
    names = {p["name"] for p in d["parts"]}
    assert set(d["actions"]["hover"]["motors"]) <= names
    assert design_cli(["actuate", "TWX", "--action", "yaw_left"]) == 0
    out = capsys.readouterr().out
    assert out.startswith("yaw_left") and "fin rudder -20 deg" in out
    with pytest.raises(SystemExit):
        design_cli(["actuate", "FLX", "--action", "hover"])
