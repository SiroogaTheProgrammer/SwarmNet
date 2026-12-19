"""Designed sections (``design/airfoil_design.py``): the shape, the fitted figures, the
optimisation and the round trip through ``fleet/airfoils``."""

from __future__ import annotations

import math

import pytest

from swarmnet.design import airfoil_design as ad
from swarmnet.design import airfoils, panel


def test_cst_reproduces_a_naca_section():
    pts = panel.naca4("2412", 80)
    up, lo = ad.fit(pts)
    sec = panel.Section(ad.shape(up, lo))
    ref = panel.Section(pts)
    assert sec.thickness == pytest.approx(0.12, abs=0.002)
    assert sec.zero_lift() == pytest.approx(ref.zero_lift(), abs=0.1)
    assert sec.inv.circulation_cl(math.radians(4)) == pytest.approx(
        ref.inv.circulation_cl(math.radians(4)), rel=0.01
    )


def test_fitted_figures_are_the_polars():
    sec = panel.Section(panel.naca4("2412", 70))
    foil = ad.to_airfoil(sec, "t2412", 3e5)
    assert foil.alpha0_deg == pytest.approx(sec.zero_lift(), abs=1e-3)
    assert foil.cl_max == pytest.approx(sec.cl_max(3e5)[0], abs=1e-3)
    # the bucket parabola reads the polar's drag back within a few percent where it was fitted
    for a in (0.0, 2.0, 4.0):
        p = sec.point(a, 3e5)
        assert foil.cd(p.cl, 3e5) == pytest.approx(p.cd, rel=0.08)
    # and it lands near the hand-made library entry for the same section
    lib = airfoils.get("naca2412")
    assert foil.cm0 == pytest.approx(lib.cm0, abs=0.01)
    assert foil.cd_min == pytest.approx(lib.cd_min, rel=0.2)


def test_design_beats_its_start_and_keeps_its_constraints():
    spec = ad.Spec(cl=0.4, re=2e5, cm_min=-0.01)  # a flying wing's section: no nose-down moment
    d = ad.design(spec, "2412", iters=12)
    assert d.feasible
    assert d.cm >= spec.cm_min - 1e-3
    assert spec.t_min - 1e-3 <= d.thickness <= spec.t_max + 1e-3
    assert d.cl_max >= spec.stall_needed() - 1e-3
    assert d.cd < d.cd_start


def test_a_saved_design_loads_back_for_synthesis(tmp_path, monkeypatch):
    sec = panel.Section(panel.naca4("4412", 60))
    foil = ad.to_airfoil(sec, "my_foil", 2e5, note="test")
    monkeypatch.setattr(airfoils, "FLEET_AIRFOILS", tmp_path)
    (tmp_path / "my_foil.toml").write_text(ad.to_toml(foil, sec.pts, ad.Spec(0.6, 2e5)), encoding="utf-8")
    got = airfoils.get("my_foil")
    assert got == foil
    with pytest.raises(ValueError, match="my_foil"):
        airfoils.get("nope")
    # and the .dat it writes is a Selig file the reader takes back
    from swarmnet.design.airfoil_dat import parse_dat

    prof = parse_dat(ad.dat("my_foil", sec.pts))
    assert prof.thickness == pytest.approx(sec.thickness, abs=0.003)
