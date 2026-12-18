"""Static aeroelasticity (``design/aeroelastic.py``): the thin-walled section against the
circular tube, the closed cell's independence of where it is cut, divergence against strip
theory, and reversal and divergence scaling with the skin's stiffness."""

from __future__ import annotations

import math
from pathlib import Path

import pytest

from swarmnet.design import Fleet, MassItem, Model, Surface, aeroelastic, controls, loads, vlm

ROOT = Path(__file__).resolve().parents[1]


def _circle(n: int = 200) -> list[tuple[float, float]]:
    return [
        (0.5 + 0.5 * math.cos(2 * math.pi * k / n), 0.5 * math.sin(2 * math.pi * k / n)) for k in range(n)
    ]


def test_a_thin_circular_tube_twists_about_its_centre_with_bredts_constant():
    r, t, g = 0.05, 0.001, 1e9
    s = aeroelastic.section("naca0012", 2 * r, (t, 3e9, g), outline=_circle())
    assert s.x_sc_frac == pytest.approx(0.5, abs=1e-9)
    assert s.gj_nm2 == pytest.approx(g * 2 * math.pi * r**3 * t, rel=1e-3)


def test_the_shear_centre_does_not_depend_on_where_the_cell_is_cut():
    from swarmnet.design import geometry

    pts = geometry.section("naca2412").points(60)[:-1]
    base = aeroelastic.section("naca2412", 0.2, cap_area_m2=6e-6, outline=pts)
    for shift in (7, 31, 77):
        turned = pts[shift:] + pts[:shift]
        s = aeroelastic.section("naca2412", 0.2, cap_area_m2=0.0, outline=turned)
        ref = aeroelastic.section("naca2412", 0.2, cap_area_m2=0.0, outline=pts)
        assert s.x_sc_frac == pytest.approx(ref.x_sc_frac, abs=1e-9)
    # a mirror image (nose to tail) puts the shear centre at the mirror point
    mirrored = [(1 - x, z) for x, z in reversed(pts)]
    a = aeroelastic.section("naca0012", 0.2, outline=pts)
    b = aeroelastic.section("naca0012", 0.2, outline=mirrored)
    assert a.x_sc_frac + b.x_sc_frac == pytest.approx(1.0, abs=1e-9)
    # carbon caps on the spar line pull the shear centre towards it
    assert abs(base.x_sc_frac - geometry.SPAR_X) < abs(a.x_sc_frac - geometry.SPAR_X) + 0.05


def _straight(ar: float) -> Model:
    c = 0.2
    w = Surface("wing", "wing", x=0.0, span=ar * c, root_chord=c, tip_chord=c, airfoil="naca0012")
    return Model("t", "TT", "flying_wing", 1, (w,), masses=(MassItem("m", 1, 0.05),))


@pytest.mark.parametrize("ar", [12, 20])
def test_divergence_matches_strip_theory(ar):
    """A uniform clamped wing diverges at q = pi^2 GJ / (4 L^2 e c^2 a) by strip theory. With
    the lattice's own lift slope the lattice comes out a little higher: tip loss unloads the
    outboard strips, which twist most."""
    m = _straight(ar)
    lat = vlm.build(m, 16, 4)
    k0, k4 = vlm.coefficients(lat, 0, 0, (0, 0, 0)), vlm.coefficients(lat, 4, 0, (0, 0, 0))
    a = (k4.cl - k0.cl) / math.radians(4)
    d = aeroelastic.analyse(m, lat, x_ea_frac=0.35)
    c, semi = 0.2, m.wing.semi_span
    strip = math.pi**2 * d["gj_root_nm2"] / (4 * semi**2 * 0.10 * c * c * a)
    assert 1.0 < d["q_divergence"] / strip < 1.12


def test_an_elastic_axis_ahead_of_the_lift_does_not_diverge():
    m = _straight(12)
    assert aeroelastic.analyse(m, x_ea_frac=0.15)["v_divergence"] is None


def test_divergence_and_reversal_scale_with_the_skins_stiffness(monkeypatch):
    twx = Fleet.load(ROOT / "fleet").latest("TWX")
    lat = vlm.build(twx, 16, 4)
    monkeypatch.setitem(aeroelastic.SKINS, "soft", (0.001, 1e8, 1e7))
    monkeypatch.setitem(aeroelastic.SKINS, "stiff", (0.001, 1e8, 4e7))
    soft = aeroelastic.analyse(twx, lat, material="soft", x_ea_frac=0.40)
    stiff = aeroelastic.analyse(twx, lat, material="stiff", x_ea_frac=0.40)
    assert stiff["q_divergence"] == pytest.approx(4 * soft["q_divergence"], rel=1e-4)
    assert stiff["q_reversal"] == pytest.approx(4 * soft["q_reversal"], rel=1e-4)


def test_a_foam_wing_loses_its_ailerons_long_before_a_printed_one():
    twx = Fleet.load(ROOT / "fleet").latest("TWX")
    cap = loads.spar(twx)["cap_area_m2"]
    foam = aeroelastic.analyse(twx, material="foam", cap_area_m2=cap, v_cruise=16)
    printed = aeroelastic.analyse(twx, material="printed", cap_area_m2=cap, v_cruise=16)
    assert foam["v_reversal"] < 40 < printed["v_reversal"]
    assert foam["aileron_effectiveness"] < printed["aileron_effectiveness"] <= 1.0
    # and its tip twists further under the same cruise load
    assert abs(foam["tip_twist_deg"]) > 10 * abs(printed["tip_twist_deg"])


def test_the_flap_moment_is_glauerts():
    # a quarter-chord flap: -sin(th)(1 - cos th)/2 at cos th = -1/2
    assert controls.flap_moment(0.25) == pytest.approx(-0.5 * math.sqrt(3) / 2 * 1.5, rel=1e-12)
    assert controls.flap_moment(0.0) == pytest.approx(0.0, abs=1e-12)


def _swept(sweep: float, ar: float = 12, kg: float = 1.0) -> Model:
    c = 0.2
    w = Surface(
        "wing", "wing", x=0.0, span=ar * c, root_chord=c, tip_chord=c, sweep_deg=sweep, airfoil="naca0012"
    )
    return Model("t", "TT", "flying_wing", 1, (w,), masses=(MassItem("m", kg, 0.05),))


def test_a_swept_wings_bending_slope_is_the_cantilevers():
    """With no torque, a uniform lift p per metre gives a streamwise angle at the tip of
    -sin L / cos^2 L * p b^3 / (6 EI): the cantilever's slope, along the swept axis."""
    m = _swept(30)
    fw = aeroelastic.Flexible(m, vlm.build(m, 16, 4), x_ea_frac=0.25)
    assert math.degrees(fw.sweep_rad) == pytest.approx(30, abs=1e-6)
    p = 10.0
    lift = [p * fw.lat.strips[k].width for k in fw.right]
    tip = max(range(fw.n), key=lambda i: fw.span_pos[i])
    got = fw.flex([0.0] * fw.n, lift)[tip]
    b, ei, lam = m.wing.semi_span, fw.secs[0].ei_nm2, math.radians(30)
    want = -math.sin(lam) / math.cos(lam) ** 2 * p * b**3 / (6 * ei)
    assert got == pytest.approx(want, rel=0.02)


def test_sweep_forward_brings_divergence_on_and_sweep_back_puts_it_off(monkeypatch):
    monkeypatch.setitem(aeroelastic.SKINS, "soft", (0.001, 1e8, 1e7))
    q = {}
    for sweep in (-20, 0, 20):
        m = _swept(sweep)
        q[sweep] = aeroelastic.analyse(m, material="soft", x_ea_frac=0.40)["q_divergence"]
    assert q[0] is not None and q[-20] is not None
    assert q[-20] < q[0] and (q[20] is None or q[20] > 2 * q[0])
    # the wash-out is the bending's: a stiff beam leaves the swept-back wing to its torsion
    m = _swept(20)
    lat = vlm.build(m, 16, 4)
    stiff = aeroelastic.Flexible(m, lat, material="soft", x_ea_frac=0.40, ei_scale=1e6)
    assert stiff.q_divergence(0.5 * 1.225 * 400**2) is not None


def test_the_load_cases_fly_on_the_flexible_wing(monkeypatch):
    """A swept-forward wing bending under load washes its tips in and moves its lift outboard
    (more root moment), a swept-back one inboard; either way the wing still carries n W. (Stiff
    in torsion, soft caps: the bending's effect alone.)"""
    monkeypatch.setitem(aeroelastic.SKINS, "soft", (0.001, 1e8, 1e10))
    monkeypatch.setattr(aeroelastic, "E_CAP", 1e10)  # swept forward it diverges at 28 m/s, above V_A
    for sweep, more in ((-20, True), (20, False)):
        m = _swept(sweep, ar=10, kg=2.0)
        rigid = loads.analyse(m, material="soft", elastic=False)["cases"][0]
        flex = loads.analyse(m, material="soft")["cases"][0]
        assert flex["wing_lift_n"] == pytest.approx(4 * 2.0 * 9.80665, rel=1e-4)
        assert rigid["wing_lift_n"] == pytest.approx(4 * 2.0 * 9.80665, rel=1e-4)
        assert not flex["past_divergence"]
        assert (flex["root_moment_nm"] > 1.01 * rigid["root_moment_nm"]) is more
        assert (flex["root_moment_nm"] < 0.99 * rigid["root_moment_nm"]) is not more
        assert (flex["tip_twist_deg"] > 0) is more


def test_a_case_past_divergence_flies_rigid_and_says_so(monkeypatch):
    monkeypatch.setitem(aeroelastic.SKINS, "soft", (0.001, 1e8, 1e10))
    monkeypatch.setattr(aeroelastic, "E_CAP", 2e9)  # swept forward, diverges at 16 m/s
    d = loads.analyse(_swept(-20, ar=10, kg=2.0), material="soft")
    assert d["aeroelastic"]["v_divergence"] < d["v_a"]
    assert all(c["past_divergence"] for c in d["cases"])
    assert not d["aeroelastic"]["ok"]
    assert any("past divergence" in line for line in loads.lines(d, _swept(-20, ar=10, kg=2.0)))
