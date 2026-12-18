"""Changing an aircraft's configuration (``design/configure.py``, ``design configure``, the
SHAPE · 3D Configuration section): added surfaces meet the textbook tail volumes (Raymer table
6.4; a V-tail's projections, Purser and Campbell, NACA Report 823), mass is booked both ways,
tail sizing hits a volume or a static margin through the vortex lattice, and the revision
text keeps everything else, comments included."""

from __future__ import annotations

import contextlib
import dataclasses
import io
import json
import math
from functools import cache
from pathlib import Path

import pytest

from swarmnet.design import Fleet, configure, sixdof
from swarmnet.design.__main__ import main
from swarmnet.design.model import model_from_toml
from swarmnet.design.performance import analyse

FLEET = Path(__file__).resolve().parents[1] / "fleet"


@cache
def _text(code: str) -> str:
    return Path(Fleet.load(FLEET).latest(code).path).read_text()


@cache
def _stab(code: str) -> dict:
    return analyse(model_from_toml(_text(code)))["stability"]


def _stability(text: str) -> dict:
    return analyse(model_from_toml(text))["stability"]


def test_tail_volumes_by_hand() -> None:
    m = model_from_toml(_text("STX"))
    w, stab, fin = m.surfaces
    xq = lambda s: s.mac_x + 0.25 * s.mac  # noqa: E731
    v_h = stab.area * (xq(stab) - xq(w)) / (w.area * w.mac)
    v_v = fin.area * (xq(fin) - xq(w)) / (w.area * w.span)
    vol = configure.volumes(m)
    assert vol["v_h"] == pytest.approx(v_h, abs=1e-4) and vol["v_v"] == pytest.approx(v_v, abs=1e-4)
    assert vol["v_c"] == 0.0


def test_a_v_tail_takes_the_stab_and_fins_place_with_both_projections() -> None:
    text, notes = configure.add(_text("STX"), "vtail")
    m = model_from_toml(text)
    roles = [s.role for s in m.surfaces]
    assert roles == ["wing", "vtail"] and len(notes) == 3
    vt = m.surfaces[1]
    vol = configure.volumes(m)
    assert vol["v_h"] == pytest.approx(configure.V_H, rel=0.02)
    assert vol["v_v"] == pytest.approx(configure.V_V, rel=0.02)
    w = m.wing
    arm = configure.quarter_mac_x(vt) - configure.quarter_mac_x(w)
    s_h, s_v = configure.V_H * w.area * w.mac / arm, configure.V_V * w.area * w.span / arm
    assert vt.dihedral_deg == pytest.approx(math.degrees(math.atan(math.sqrt(s_v / s_h))), abs=0.5)
    assert vt.controls == ("ruddervator",)
    # mass: the V-tail's estimate on, the stab and fin's estimates off
    before = model_from_toml(_text("STX"))
    added = [i for i in m.mass_items if "added by design configure" in i.name]
    removed = [i for i in m.mass_items if "removed" in i.name]
    assert len(added) == 1 and len(removed) == 2 and all(i.kg < 0 for i in removed)
    assert added[0].kg == pytest.approx(configure.surface_kg(vt), abs=1e-3)
    assert m.mass_kg == pytest.approx(
        before.mass_kg + configure.surface_kg(vt) - sum(configure.surface_kg(s) for s in before.surfaces[1:]),
        abs=2e-3,
    )


def test_a_stab_on_a_flying_wing_meets_the_volume_and_adds_pitch_stability() -> None:
    text, _ = configure.add(_text("FLX"), "htail")
    m = model_from_toml(text)
    assert configure.volumes(m)["v_h"] == pytest.approx(configure.V_H, rel=0.02)
    assert _stability(text)["static_margin"] > _stab("FLX")["static_margin"] + 0.03


def test_a_fin_on_a_flying_wing_adds_weathercock_stability() -> None:
    text, _ = configure.add(_text("FLX"), "fin")
    vol = configure.volumes(model_from_toml(text))
    assert vol["v_v"] == pytest.approx(
        configure.V_V + configure.volumes(model_from_toml(_text("FLX")))["v_v"], rel=0.03
    )
    assert _stability(text)["cn_beta"] > 2 * _stab("FLX")["cn_beta"]


def test_a_canard_sits_ahead_of_the_wing_and_destabilises_in_pitch() -> None:
    text, _ = configure.add(_text("STX"), "canard")
    m = model_from_toml(text)
    assert configure.volumes(m)["v_c"] == pytest.approx(configure.V_C, rel=0.02)
    assert configure.quarter_mac_x(m.surfaces[-1]) < configure.quarter_mac_x(m.wing)
    assert _stability(text)["x_np"] < _stab("STX")["x_np"]  # the neutral point moves forward


def test_winglets_sit_on_the_tips() -> None:
    m = model_from_toml(configure.add(_text("STX"), "winglets")[0])
    wl = m.surfaces[-1]
    assert wl.vertical and wl.mirror and wl.y == pytest.approx(m.wing.semi_span, abs=1e-3)
    assert wl.span == pytest.approx(configure.WINGLET_HEIGHT * m.wing.semi_span, abs=1e-3)


@pytest.mark.parametrize(
    ("code", "kind"), [("STX", "htail"), ("STX", "fin"), ("FLX", "winglets"), ("FWX", "htail")]
)
def test_a_second_surface_of_a_kind_is_refused(code: str, kind: str) -> None:
    with pytest.raises(ValueError, match="already"):
        configure.add(_text(code), kind)


def test_removing_the_fin_takes_its_mass_and_weathercock_stability() -> None:
    text, notes = configure.remove(_text("STX"), 2)
    m = model_from_toml(text)
    before = model_from_toml(_text("STX"))
    assert [s.name for s in m.surfaces] == ["wing", "stab"]
    assert m.mass_kg == pytest.approx(before.mass_kg - configure.surface_kg(before.surfaces[2]), abs=1e-3)
    assert _stability(text)["cn_beta"] < 0.1 * _stab("STX")["cn_beta"]
    with pytest.raises(ValueError, match="wing"):
        configure.remove(_text("STX"), 0)
    with pytest.raises(ValueError):
        configure.remove(_text("STX"), 7)


@pytest.mark.parametrize(("code", "target"), [("STX", 0.15), ("FWX", 0.08), ("TWX", 0.12)])
def test_the_stab_is_sized_for_a_static_margin_through_the_lattice(code: str, target: float) -> None:
    text, notes = configure.size_tails(_text(code), static_margin=target)
    assert _stability(text)["static_margin"] == pytest.approx(target, abs=0.003)
    before, after = model_from_toml(_text(code)), model_from_toml(text)
    # only the stab changed; it kept its aspect ratio, taper and trailing edge
    for a, b in zip(before.surfaces, after.surfaces, strict=True):
        if a.role == "htail":
            assert b.aspect_ratio == pytest.approx(a.aspect_ratio, rel=2e-3)
            assert b.taper == pytest.approx(a.taper, rel=2e-3)
            assert b.x + b.root_chord == pytest.approx(a.x + a.root_chord, abs=2e-4)
        else:
            assert a == b


def test_an_out_of_reach_margin_says_so() -> None:
    with pytest.raises(ValueError, match="cannot reach"):
        configure.size_tails(_text("STX"), static_margin=0.9)


def test_the_tails_are_sized_to_volumes_and_a_v_tail_keeps_its_other_projection() -> None:
    text, _ = configure.size_tails(_text("STX"), v_h=0.5, v_v=0.04)
    vol = configure.volumes(model_from_toml(text))
    assert vol["v_h"] == pytest.approx(0.5, abs=0.002) and vol["v_v"] == pytest.approx(0.04, abs=0.0005)
    vt, _ = configure.add(_text("STX"), "vtail")
    v0 = configure.volumes(model_from_toml(vt))
    sized, _ = configure.size_tails(vt, static_margin=0.12)
    v1 = configure.volumes(model_from_toml(sized))
    assert v1["v_v"] == pytest.approx(v0["v_v"], rel=0.03) and v1["v_h"] != pytest.approx(v0["v_h"], rel=0.03)


def test_the_revision_text_keeps_the_rest_and_its_comments() -> None:
    src = _text("STX")
    text, _ = configure.add(src, "winglets")
    for line in src.splitlines():
        assert line in text  # nothing taken away: the surface and its mass are added
    before, after = model_from_toml(src), model_from_toml(text)
    keep = ("surfaces", "masses")
    assert all(
        getattr(before, f.name) == getattr(after, f.name)
        for f in dataclasses.fields(before)
        if f.name not in keep
    )
    sized, _ = configure.size_tails(src, v_h=0.5)
    assert "# flat, on one straight 8 mm tube" in sized
    assert configure.set_fields("[[surface]]\nspan = 1.0   # note\n", "surface", 0, {"span": 2.0}) == (
        "[[surface]]\nspan = 2.0   # note\n"
    )
    assert configure.set_fields('[[surface]]\nname = "a"\n', "surface", 0, {"x": 0.5}) == (
        '[[surface]]\nx = 0.5\nname = "a"\n'
    )


def test_a_reconfigured_aircraft_trims_and_flies_in_six_axes() -> None:
    text, _ = configure.add(_text("STX"), "vtail")
    text, _ = configure.size_tails(text, static_margin=0.10)
    am = sixdof.aero_model(model_from_toml(text))
    tr = sixdof.trim(am, 13.0)
    assert not tr.note and abs(tr.surfaces().get("elevator", 0.0)) < sixdof.MAX_DEFLECTION
    res = sixdof.simulate(am, 13.0, 10.0, sixdof.MANEUVERS["elevator-doublet"])
    assert max(abs(a) for a in res.series["alpha"]) < 15.0  # no departure


def test_the_cli_returns_the_new_text_and_the_volumes() -> None:
    buf = io.StringIO()
    with contextlib.redirect_stdout(buf):
        assert main(["configure", "STX", "--add", "vtail", "--margin", "10", "--json"]) == 0
    d = json.loads(buf.getvalue())
    assert [s.role for s in model_from_toml(d["toml"]).surfaces] == ["wing", "vtail"]
    assert len(d["notes"]) == 4 and d["volumes"]["v_v"] > 0.03
    buf = io.StringIO()
    with contextlib.redirect_stdout(buf):
        assert main(["configure", "FWX", "--json"]) == 0
    d = json.loads(buf.getvalue())
    assert "toml" not in d and d["volumes"] == configure.volumes(model_from_toml(_text("FWX")))
    buf = io.StringIO()
    with contextlib.redirect_stdout(buf):
        assert main(["show", "STX", "--json"]) == 0
    disc = json.loads(buf.getvalue())["discs"][0]
    assert disc["x"] == pytest.approx(-0.042) and disc["diameter"] == pytest.approx(8 * 0.0254)
