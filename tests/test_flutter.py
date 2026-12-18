"""Flutter (``design/flutter.py``): Theodorsen's function against its tables, the eigenvalue
solver, and the Goland wing, the standard check case of bending-torsion flutter."""

from __future__ import annotations

import dataclasses
import math
from pathlib import Path

import pytest

from swarmnet.design import Fleet, aeroelastic, flutter, loads, vlm

ROOT = Path(__file__).resolve().parents[1]


@pytest.mark.parametrize(
    ("k", "f", "g"),
    [(0.1, 0.8319, -0.1723), (0.5, 0.5979, -0.1507), (1.0, 0.5394, -0.1003)],  # Bisplinghoff table 5-1
)
def test_theodorsens_function_matches_its_table(k, f, g):
    c = flutter.theodorsen(k)
    assert c.real == pytest.approx(f, abs=1e-4)
    assert c.imag == pytest.approx(g, abs=1e-4)


def test_theodorsens_function_runs_from_steady_to_half():
    assert flutter.theodorsen(0.0) == 1.0
    assert flutter.theodorsen(1e-4).real == pytest.approx(1.0, abs=2e-3)
    assert flutter.theodorsen(30.0).real == pytest.approx(0.5, abs=1e-3)
    assert flutter.theodorsen(17.9).real == pytest.approx(flutter.theodorsen(18.1).real, abs=1e-3)


def test_the_eigenvalue_solver():
    roots = sorted(flutter.eigenvalues([[6, -11, 6], [1, 0, 0], [0, 1, 0]]), key=lambda z: z.real)
    assert [r.real for r in roots] == pytest.approx([1, 2, 3], abs=1e-10)
    a = [[1 + 2j, 3, -1j, 0.5], [2, -1j, 4, 1], [0.3j, 1, 2, -2], [1, 1j, 0, 3 - 1j]]
    lam = flutter.eigenvalues(a)
    assert sum(lam) == pytest.approx(sum(a[i][i] for i in range(4)), abs=1e-10)
    # each is a root of det(A - lam I): the smallest singular direction vanishes
    for v in lam:
        m = [[a[r][c] - (v if r == c else 0) for c in range(4)] for r in range(4)]
        assert abs(_det(m)) < 1e-8 * max(1.0, abs(v)) ** 4


def _det(m):
    m = [row[:] for row in m]
    d = 1
    for c in range(len(m)):
        p = max(range(c, len(m)), key=lambda r: abs(m[r][c]))
        m[c], m[p] = m[p], m[c]
        d *= m[c][c] * (-1 if p != c else 1)
        for r in range(c + 1, len(m)):
            f = m[r][c] / m[c][c]
            for k in range(c, len(m)):
                m[r][k] -= f * m[c][k]
    return d


def _goland(n: int = 40, **over) -> list[flutter.Station]:
    """The Goland wing: 6.096 m half-span, 1.8288 m chord, elastic axis 33 %, mass centre 43 %,
    35.71 kg/m, 8.64 kg·m about the axis, EI 9.77e6, GJ 0.987e6 (SI, as in Beran et al.)."""
    span, c = 6.096, 1.8288
    b = c / 2
    base = dict(
        b=b, a=(0.33 - 0.5) * c / b, x_alpha=0.10 * c / b, m=35.71, i_alpha=8.64, ei=9.77e6, gj=0.987e6
    )
    base.update(over)
    return [flutter.Station(y=(i + 0.5) * span / n, width=span / n, **base) for i in range(n)]


def test_the_goland_wing_flutters_where_it_should():
    """Strip theory with Theodorsen's lift: 137.2 m/s at 70.7 rad/s (Goland 1945)."""
    r = flutter.flutter(_goland())
    assert r["v_flutter"] == pytest.approx(137.2, rel=0.02)
    assert r["omega_flutter"] == pytest.approx(70.7, rel=0.02)


def test_the_goland_wings_uncoupled_modes_are_the_beams():
    """Mass centre on the axis: first bending 3.516 sqrt(EI / m L^4), first torsion
    (pi / 2) sqrt(GJ / I L^2)."""
    w = flutter.Wing(_goland(x_alpha=0.0))
    span = 6.096
    bend = 3.516 * math.sqrt(9.77e6 / (35.71 * span**4))
    tors = math.pi / 2 * math.sqrt(0.987e6 / (8.64 * span**2))
    f = w.frequencies()
    assert f[0] == pytest.approx(bend, rel=0.005)
    assert f[1] == pytest.approx(tors, rel=0.005)


def test_flutter_speed_goes_as_the_root_of_the_stiffness():
    """Stiffness times s leaves A(k) alone and scales every omega by sqrt(s): so does V_F."""
    base = flutter.flutter(_goland(20))["v_flutter"]
    stiff = flutter.flutter(_goland(20, ei=4 * 9.77e6, gj=4 * 0.987e6))["v_flutter"]
    assert stiff == pytest.approx(2 * base, rel=1e-3)


def test_moving_the_mass_centre_forward_puts_flutter_off():
    """Mass balance: the further forward the mass centre, the higher the flutter speed."""
    v = [flutter.flutter(_goland(20, x_alpha=x))["v_flutter"] for x in (0.30, 0.20, 0.10)]
    assert v[0] < v[1] and (v[2] is None or v[2] > v[1])


def test_a_foam_wing_flutters_far_below_a_printed_one():
    twx = Fleet.load(ROOT / "fleet").latest("TWX")
    lat = vlm.build(twx, 16, 4)
    cap = loads.spar(twx)["cap_area_m2"]
    out = {}
    for mat in ("printed", "foam"):
        fw = aeroelastic.Flexible(twx, lat, material=mat, cap_area_m2=cap)
        out[mat] = flutter.analyse(twx, fw)
    assert out["foam"]["v_flutter"] < 0.5 * out["printed"]["v_flutter"]
    assert out["printed"]["v_flutter"] > 60  # well clear of its 31 m/s
    # the lattice's lift slope falls toward the tip
    st = flutter.stations_of(twx, aeroelastic.Flexible(twx, lat, cap_area_m2=cap))
    tip, root = max(st, key=lambda s: s.y), min(st, key=lambda s: s.y)
    assert tip.cla < root.cla < 2 * math.pi
    assert dataclasses.asdict(root)["m"] > 0
