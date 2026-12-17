"""3-D geometry: sections against thin-airfoil theory and the NACA equations, closed meshes,
volumes and areas against closed forms, the placement the aerodynamics uses, and exports."""

from __future__ import annotations

import json
import math
import struct
from pathlib import Path

import pytest

from swarmnet.design import Fleet, airfoils, geometry, vlm
from swarmnet.design.__main__ import main as design_cli
from swarmnet.design.model import Model, Surface, model_from_toml

FLEET = Fleet.load(Path(__file__).resolve().parents[1] / "fleet")


def _wing(**kw) -> Surface:
    base = dict(name="wing", role="wing", x=0.0, span=2.0, root_chord=0.2, tip_chord=0.2, airfoil="naca0012")
    base.update(kw)
    return Surface(**base)


def _model(*surfaces: Surface) -> Model:
    return Model("t", "TST", "fixed_wing", 1, tuple(surfaces))


def test_naca_mean_line_gives_the_textbook_thin_airfoil_values() -> None:
    """NACA 2412 by thin-airfoil theory: alpha0 = -2.08 deg, Cm_c/4 = -0.053 (Abbott & von
    Doenhoff's thin-airfoil column; the measured values are -2.1 and -0.05)."""
    s = geometry.section("naca2412")
    a0, cm = geometry.thin_airfoil(lambda x: s.camber(x)[1])
    assert math.degrees(a0) == pytest.approx(-2.077, abs=0.005)
    assert cm == pytest.approx(-0.0531, abs=0.0005)


@pytest.mark.parametrize("name", ["clark_y", "e387", "sd7037", "mh45", "mh60"])
def test_aero_equivalent_sections_reproduce_the_library_data(name: str) -> None:
    foil = airfoils.get(name)
    s = geometry.section(name)
    assert s.kind == "aero-equivalent"
    a0, cm = geometry.thin_airfoil(lambda x: s.camber(x)[1])
    assert math.degrees(a0) == pytest.approx(foil.alpha0_deg, abs=1e-6)
    assert cm == pytest.approx(foil.cm0, abs=1e-6)
    # the outline has the library's thickness
    pts = s.points(60)
    n = 60
    t = max(pts[k][1] - pts[2 * n - k][1] for k in range(n + 1))
    assert t == pytest.approx(foil.thickness, rel=0.03)


def test_a_positive_moment_section_comes_out_reflexed() -> None:
    s = geometry.section("mh60")  # Cm0 > 0: the mean line must turn up near the trailing edge
    z = [s.camber(x / 100)[0] for x in range(101)]
    assert min(z[80:]) < 0 < max(z[:50])
    assert s.camber(0.95)[1] > 0


def test_section_area_matches_the_naca_integral() -> None:
    """Area of the NACA 00tt form: 10 t * int(...) dx = 0.68085 t c^2."""
    pts = geometry.section("naca0012").points(200)
    area = 0.5 * abs(sum(pts[i][0] * pts[i - 1][1] - pts[i - 1][0] * pts[i][1] for i in range(len(pts))))
    assert area == pytest.approx(0.68085 * 0.12, rel=2e-3)


def _skin(m):
    """The model's parts without the internal structure (spar and ribs)."""
    return [p for p in geometry.build(m) if p.group != "structure"]


def test_straight_wing_volume_and_closure() -> None:
    m = _model(_wing())
    (w,) = _skin(m)
    assert w.is_closed()
    assert w.volume() == pytest.approx(0.68085 * 0.12 * 0.2**2 * 2.0, rel=5e-3)
    # wetted area of a thin wing is a little over twice its planform
    assert 2.0 * 0.4 < w.area() < 2.1 * 0.4


def test_tapered_wing_volume_is_the_frustum_integral() -> None:
    m = _model(_wing(root_chord=0.3, tip_chord=0.1, sweep_deg=20, dihedral_deg=5, twist_deg=-3))
    (w,) = _skin(m)
    # chord linear in span: int c^2 dy over a half = L (cr^2 + cr ct + ct^2) / 3
    vol = 2 * 0.68085 * 0.12 * 1.0 * (0.09 + 0.03 + 0.01) / 3
    assert w.is_closed()
    assert w.volume() == pytest.approx(vol, rel=1e-2)


def test_planform_sits_where_the_vortex_lattice_puts_it() -> None:
    """The mesh's leading and trailing edges follow vlm.build's panel corners: what you see is
    what was analysed."""
    s = _wing(root_chord=0.3, tip_chord=0.15, sweep_deg=25, dihedral_deg=6, x=0.1, z=0.02)
    m = _model(s)
    (w,) = _skin(m)
    lat = vlm.build(m, 8, 1)
    tip_le = max((q for p in lat.panels for q in (p.a, p.b)), key=lambda q: q[1])
    near = min(w.vertices, key=lambda v: (v[0] - tip_le[0] + 0.25 * 0.15) ** 2 + (v[1] - tip_le[1]) ** 2)
    assert near[1] == pytest.approx(tip_le[1], abs=1e-3)
    assert near[0] == pytest.approx(tip_le[0] - 0.25 * 0.15, abs=3e-3)  # panel a is at the quarter chord
    assert max(v[1] for v in w.vertices) == pytest.approx(s.semi_span * math.cos(math.radians(6)), abs=1e-3)


def test_incidence_raises_the_leading_edge() -> None:
    (flat,) = _skin(_model(_wing()))
    (up,) = _skin(_model(_wing(incidence_deg=5)))
    le = lambda part: min(part.vertices, key=lambda v: v[0])  # noqa: E731
    # rotated nose-up about the quarter chord: the LE rises by 0.25 c sin(5 deg)
    assert le(up)[2] - le(flat)[2] == pytest.approx(0.25 * 0.2 * math.sin(math.radians(5)), rel=0.02)


def test_cylinder_and_box_are_exact() -> None:
    c = geometry.cylinder("c", "boom", "body", (0, 0, 0), (1, 0, 0), 0.1, n=64)
    assert c.is_closed()
    assert c.volume() == pytest.approx(math.pi * 0.01, rel=2e-3)
    b = geometry.box("b", "battery", (1, 2, 3), (0.1, 0.2, 0.3))
    assert b.is_closed()
    assert b.volume() == pytest.approx(0.006, rel=1e-9)
    assert b.centroid() == pytest.approx((1, 2, 3), abs=1e-9)


@pytest.mark.parametrize("code", sorted(FLEET.models))
def test_every_fleet_model_meshes_closed_and_outward(code: str) -> None:
    m = FLEET.latest(code)
    parts = geometry.build(m)
    assert parts
    for p in parts:
        assert p.is_closed(), p.name
        assert p.volume() > 0, p.name
    d = geometry.mesh(m)
    assert d["stats"]["closed"]
    span = max(s.span for s in m.surfaces if s.role == "wing")
    assert d["stats"]["overall_m"][1] == pytest.approx(
        span * math.cos(math.radians(m.wing.dihedral_deg)), rel=0.05
    )


def test_winglets_get_no_booms_and_boom_tails_do() -> None:
    flx = [p.name for p in geometry.build(FLEET.latest("FLX"))]
    assert not any("boom" in n for n in flx)
    w = _wing(span=1.6)
    fins = Surface("fins", "fin", 0.9, 0.2, 0.15, 0.1, y=0.3, vertical=True, mirror=True)
    names = [p.name for p in geometry.build(_model(w, fins))]
    assert "boom (right)" in names and "boom (left)" in names


def test_batteries_are_sized_from_mass() -> None:
    parts = geometry.build(FLEET.latest("TWX"))
    bat = next(p for p in parts if p.kind == "battery")
    m = FLEET.latest("TWX").battery
    assert bat.volume() == pytest.approx(m.kg / geometry.DENSITY["battery"], rel=1e-6)


def test_exports(tmp_path: Path) -> None:
    parts = geometry.build(FLEET.latest("FWX"))
    stl = geometry.to_stl(parts)
    (n,) = struct.unpack("<I", stl[80:84])
    assert n == sum(len(p.indices) for p in parts) and len(stl) == 84 + 50 * n
    obj = geometry.to_obj(parts)
    assert obj.count("\no ") == len(parts)
    g = json.loads(geometry.to_gltf(parts, "FWX"))
    assert g["asset"]["version"] == "2.0" and len(g["meshes"]) == len(parts)
    assert g["buffers"][0]["uri"].startswith("data:application/octet-stream;base64,")


def test_cli_meshes_edited_text_from_stdin(monkeypatch, capsys) -> None:
    import io

    text = Path(FLEET.latest("FLX").path).read_text(encoding="utf-8").replace("span = 1.40", "span = 1.50", 1)
    model_from_toml(text)  # still a valid model
    monkeypatch.setattr("sys.stdin", io.StringIO(text))
    assert design_cli(["mesh", "--stdin", "--json", "--analyse"]) == 0
    d = json.loads(capsys.readouterr().out)
    assert d["stats"]["closed"] and "np" in d["markers"]
    assert 0 < d["analysis"]["static_margin"] < 0.3


def test_internals_sit_inside_the_skin_or_get_a_fairing():
    # FLX's battery and avionics need more depth than its 10 % wing has where the CG puts them:
    # the model gets a centre fairing that encloses them, and says why
    for code in sorted(FLEET.models):
        parts = geometry.build(FLEET.latest(code))
        pods = [p for p in parts if p.kind == "pod" or p.kind == "fuselage"]
        wing = next(p for p in parts if p.kind == "wing")
        model = FLEET.latest(code)
        for b in (p for p in parts if p.group == "internal"):
            if pods:
                continue  # a body holds them (checked by its own sizing)
            for x, _, z in b.vertices:
                lo, hi = geometry.wing_depth(model.wing, x)
                assert lo - 1e-3 <= z <= hi + 1e-3, (code, b.name)
        if code == "FLX":
            fairing = next(p for p in parts if p.name == "fairing")
            assert "more depth" in fairing.note
            assert fairing.is_closed()
            assert wing.is_closed()


def test_blade_angle_follows_the_helical_pitch():
    # a 9x5 prop at 75 % radius: tan(beta) = P / (2 pi r) = 5 / (2 pi 3.375) -> 13.26 deg
    r = 0.75 * 4.5 * 0.0254
    assert math.degrees(geometry.blade_angle(r, 5 * 0.0254)) == pytest.approx(13.26, abs=0.01)
    blades, spinner = geometry.propeller("propeller", (0.0, 0.0, 0.0), 0.2286, 0.127)
    assert blades.is_closed() and spinner.is_closed()
    assert blades.volume() > 0 and spinner.volume() > 0
    ys = [abs(p[1]) for p in blades.vertices] + [abs(p[2]) for p in blades.vertices]
    assert max(ys) == pytest.approx(0.2286 / 2, rel=0.02)  # tip at the stated radius
    assert blades.meta["beta_75_deg"] == pytest.approx(13.26, abs=0.01)


def test_control_surfaces_are_cut_out_and_hinged():
    s = _wing(controls=("aileron",))
    parts = geometry.surface_parts(s)
    wing = next(p for p in parts if p.kind == "wing")
    ail = [p for p in parts if p.kind == "control"]
    assert [p.name for p in ail] == ["aileron (right)", "aileron (left)"]
    assert wing.is_closed() and all(p.is_closed() for p in ail)
    plain = next(p for p in geometry.surface_parts(_wing()) if p.kind == "wing")
    # the cut-out is the control plus its gaps: the pieces together are a little less
    together = wing.volume() + sum(p.volume() for p in ail)
    assert 0.97 * plain.volume() < together < plain.volume()
    h = geometry.hinge_fraction(geometry.section(s.airfoil).points())
    for p in ail:
        x_hinge = s.x + h * s.root_chord
        assert min(v[0] for v in p.vertices) > x_hinge  # all aft of the hinge (untwisted wing)
        a, b = p.meta["hinge_axis"]
        assert a[0] == pytest.approx(b[0], abs=1e-9)  # a straight wing hinges along y
        # on the hinge line itself (its upper corner), not somewhere on the control's skin
        assert a[0] == pytest.approx(s.x + (h + geometry.HINGE_GAP) * s.root_chord, abs=1e-3 * s.root_chord)
        assert a[0] == pytest.approx(min(v[0] for v in p.vertices), abs=1e-9)
    span = sorted(abs(v[1]) for p in ail for v in p.vertices)
    assert span[0] == pytest.approx(0.5 * s.span / 2 + geometry.SPAN_GAP, abs=1e-6)


@pytest.mark.parametrize("code", sorted(FLEET.models))
def test_internals_fit_the_body(code):
    # the drawn pods and fairings are sized round the internals; stated fuselages must hold them
    assert geometry.mesh(FLEET.latest(code))["fit"] == []


def test_a_box_outside_the_fuselage_is_flagged():
    import dataclasses

    m = FLEET.latest("TWX")
    moved = dataclasses.replace(m, battery=dataclasses.replace(m.battery, x=m.fuselage.x - 0.05))
    fit = geometry.mesh(moved)["fit"]
    assert any(m.battery.name in w and "pokes" in w for w in fit)


def test_root_moment_matches_integrated_elliptic_lift():
    # one half carries n·W/2 with an elliptic spanwise distribution; integrate L(y)·y numerically
    mass, span, n = 3.0, 2.0, 4.0
    s, k = span / 2, 20000
    lift = n * mass * 9.80665 / 2
    l0 = lift / (math.pi * s / 4)  # area of a quarter ellipse is π·s·l0/4
    dy = s / k
    m = sum(l0 * math.sqrt(1 - (y / s) ** 2) * y * dy for y in ((i + 0.5) * dy for i in range(k)))
    assert geometry.root_bending_moment(mass, span, n) == pytest.approx(m, rel=1e-4)


@pytest.mark.parametrize("code", sorted(FLEET.models))
def test_spar_and_ribs_sit_inside_the_wing(code):
    m = FLEET.latest(code)
    parts = geometry.build(m)
    wing = [p for p in parts if p.meta.get("surface") == m.wing.name and p.group == "surfaces"]
    structure = [p for p in parts if p.group == "structure" and p.meta.get("surface") == m.wing.name]
    assert {p.kind for p in structure} == {"spar", "rib"}
    for p in structure:
        assert p.is_closed()
        assert 0 < p.volume() < sum(w.volume() for w in wing)
    lo = [min(v[i] for w in wing for v in w.vertices) for i in range(3)]
    hi = [max(v[i] for w in wing for v in w.vertices) for i in range(3)]
    for p in structure:
        for v in p.vertices:
            assert all(lo[i] - 1e-6 <= v[i] <= hi[i] + 1e-6 for i in range(3))
    spar = next(p for p in structure if p.kind == "spar")
    # the caps carry the root moment at the allowable stress (or the minimum gauge is larger)
    meta = spar.meta
    carried = meta["cap_width_m"] * geometry.CAP_THICKNESS * meta["spar_depth_m"] * geometry.CAP_STRESS
    assert carried >= meta["root_moment_Nm"] * (1 - 1e-3)


def test_structure_is_not_wetted_area():
    m = FLEET.latest("TWX")
    out = geometry.mesh(m)
    parts = geometry.build(m)
    skin = [
        p
        for p in parts
        if p.group not in ("internal", "structure") and p.kind not in ("prop", "rotor", "spinner")
    ]
    assert out["stats"]["wetted_area_m2"] == pytest.approx(sum(p.area() for p in skin), abs=1e-4)


@pytest.mark.parametrize("code", sorted(FLEET.models))
def test_airframe_and_structure_are_left_right_symmetric(code):
    # internals may sit off the centre line; the airframe, its structure and the props must not
    parts = [p for p in geometry.build(FLEET.latest(code)) if p.group != "internal"]
    area = sum(p.area() for p in parts)
    y = sum(p.area() * p.centroid()[1] for p in parts) / area
    # 1 mm: the quads' diagonals of a twisted surface do not mirror, which leaves ~0.2 mm of
    # triangulation asymmetry; a missing or one-sided part shows as centimetres
    assert abs(y) < 1e-3, y
    for p in parts:
        if p.group == "structure":
            ys = [v[1] for v in p.vertices]
            assert min(ys) == pytest.approx(-max(ys), abs=1e-6) or min(ys) > 0 or max(ys) < 0, p.name


ARCHITECTURES = __import__("swarmnet.design.composer", fromlist=["ARCHITECTURES"]).ARCHITECTURES


@pytest.mark.parametrize("arch", ARCHITECTURES)
def test_every_composed_architecture_meshes_with_structure_inside(arch):
    from swarmnet.design import composer

    m = composer.compose(arch)
    parts = geometry.build(m)
    assert all(p.is_closed() for p in parts if p.group != "internal"), [
        p.name for p in parts if not p.is_closed()
    ]
    assert geometry.fit_warnings(parts) == []
    # every lifting surface gets a spar and ribs, inside its own skin's box
    for s in m.surfaces:
        skin = [p for p in parts if p.meta.get("surface") == s.name and p.group == "surfaces"]
        inner = [p for p in parts if p.meta.get("surface") == s.name and p.group == "structure"]
        assert {p.kind for p in inner} == {"spar", "rib"}, s.name
        lo = [min(v[i] for w in skin for v in w.vertices) for i in range(3)]
        hi = [max(v[i] for w in skin for v in w.vertices) for i in range(3)]
        for p in inner:
            assert all(lo[i] - 1e-6 <= v[i] <= hi[i] + 1e-6 for v in p.vertices for i in range(3)), p.name
    # left/right symmetric (internals excepted), within the triangulation tolerance of the fleet test
    body = [p for p in parts if p.group != "internal"]
    area = sum(p.area() for p in body)
    assert abs(sum(p.area() * p.centroid()[1] for p in body) / area) < 1e-3


@pytest.mark.parametrize("code", sorted(FLEET.models))
def test_harness_parts_are_closed_and_inside_the_airframe(code):
    from swarmnet.design import harness3d

    m = FLEET.latest(code)
    airframe = geometry.build(m)
    parts, summary = harness3d.harness_parts(m)
    assert parts and summary["runs"] > 0 and summary["harness_g"] > 0
    lo = [min(v[i] for p in airframe for v in p.vertices) for i in range(3)]
    hi = [max(v[i] for p in airframe for v in p.vertices) for i in range(3)]
    for p in parts:
        assert p.group == "harness"
        assert p.is_closed(), p.name
        # within the airframe's overall box (a tube's radius of tolerance)
        for v in p.vertices:
            assert all(lo[i] - 0.01 <= v[i] <= hi[i] + 0.01 for i in range(3)), (p.name, v)


def test_mesh_cli_adds_the_harness_without_touching_the_airframe_stats():
    import json
    import subprocess
    import sys

    run = lambda *extra: json.loads(  # noqa: E731
        subprocess.run(
            [sys.executable, "-m", "swarmnet.design", "mesh", "TWX", "--json", *extra],
            capture_output=True,
            text=True,
            check=True,
        ).stdout
    )
    bare, wired = run(), run("--harness")
    assert bare["stats"] == wired["stats"]  # wires are not wetted area, volume or parts of the airframe
    assert [p for p in bare["parts"] if p["group"] == "harness"] == []
    assert len(wired["parts"]) > len(bare["parts"])
    assert wired["harness"]["runs"] > 0


def _rotate(q, a, b, deg):
    """q rotated by ``deg`` about the line a->b (Rodrigues)."""
    k = [b[i] - a[i] for i in range(3)]
    n = math.sqrt(sum(c * c for c in k))
    k = [c / n for c in k]
    v = [q[i] - a[i] for i in range(3)]
    c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg))
    kv = sum(k[i] * v[i] for i in range(3))
    kxv = [k[1] * v[2] - k[2] * v[1], k[2] * v[0] - k[0] * v[2], k[0] * v[1] - k[1] * v[0]]
    return [a[i] + v[i] * c + kxv[i] * s + k[i] * kv * (1 - c) for i in range(3)]


@pytest.mark.parametrize("code", sorted(FLEET.models))
def test_controls_swing_about_their_own_hinge_line(code: str) -> None:
    """Regression: the hinge axis once sat on the lower skin near the trailing edge, so a
    deflected control swung off the wing. Every control must lie aft of its hinge axis, and a
    25 degree swing must keep its hinge edge in place and move its trailing edge by
    2 sin(12.5 deg) times its chord (the chord of a circle)."""
    controls = [p for p in geometry.build(FLEET.latest(code)) if p.kind == "control"]
    for p in controls:
        a, b = p.meta["hinge_axis"]
        axis = [b[i] - a[i] for i in range(3)]
        n2 = sum(c * c for c in axis)
        vertical = abs(axis[2]) > abs(axis[1])
        reach = 0.0
        for v in p.vertices:
            t = sum((v[i] - a[i]) * axis[i] for i in range(3)) / n2
            foot = [a[i] + t * axis[i] for i in range(3)]
            assert v[0] >= foot[0] - 2e-3, (p.name, v)  # nothing ahead (incidence tilts it <1 mm)
            reach = max(reach, math.dist(v, foot))
            if not vertical:  # a horizontal control's hinge is its upper corner: nothing above it
                assert v[2] <= foot[2] + 2e-3, (p.name, v)
        assert 0.0 < reach < 0.5 * max(s.root_chord for s in FLEET.latest(code).surfaces), p.name
        for q in (a, b):
            assert math.dist(_rotate(q, a, b, 25), q) < 1e-9
        te = max(p.vertices, key=lambda v: v[0])
        moved = math.dist(_rotate(te, a, b, 25), te)
        t = sum((te[i] - a[i]) * axis[i] for i in range(3)) / n2
        r = math.dist(te, [a[i] + t * axis[i] for i in range(3)])
        assert moved == pytest.approx(2 * r * math.sin(math.radians(12.5)), rel=1e-9)
