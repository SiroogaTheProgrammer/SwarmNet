"""The section polar (``design/panel.py``) against exact and measured cases."""

from __future__ import annotations

import cmath
import math

import pytest

from swarmnet.design import panel


def karman_trefftz(mu_x: float, mu_y: float, tau_deg: float, n: int = 160):
    """A Karman-Trefftz section (a circle through zeta = b, mapped by
    (z - kb) / (z + kb) = ((zeta - b) / (zeta + b))^k, k = 2 - tau / pi: a Joukowski section
    with a trailing-edge angle tau), as a loop from the trailing edge along the lower surface,
    with the exact surface speed at each point."""
    b = 1.0
    z0 = complex(-mu_x, mu_y)
    a = abs(b - z0)
    beta = math.asin(mu_y / a)
    k = 2 - math.radians(tau_deg) / math.pi
    pts, speed = [], []
    for i in range(n + 1):
        th = -beta - 2 * math.pi * i / n
        zeta = z0 + a * cmath.exp(1j * th)
        w = ((zeta - b) / (zeta + b)) ** k if 0 < i < n else 0j
        z = k * b * (1 + w) / (1 - w)
        pts.append((z.real, z.imag))
        if 0 < i < n:
            dz = 2 * k * b / (1 - w) ** 2 * k * w * 2 * b / (zeta * zeta - b * b)
            speed.append((th, abs(dz)))
    return pts, a, beta, speed


def test_karman_trefftz_lift_and_surface_speed_are_exact():
    pts, a, beta, speed = karman_trefftz(0.08, 0.06, 10.0)
    inv = panel.Inviscid(pts)
    alpha = math.radians(4.0)
    exact_cl = 8 * math.pi * a * math.sin(alpha + beta) / inv.chord
    assert inv.circulation_cl(alpha) == pytest.approx(exact_cl, rel=0.005)
    assert inv.forces(alpha)[0] == pytest.approx(exact_cl, rel=0.02)
    # on the circle the speed is 2 V |sin(theta - alpha) + sin(alpha + beta)|, over |dz/dzeta|
    exact = max(2 * abs(math.sin(th - alpha) + math.sin(alpha + beta)) / d for th, d in speed)
    assert max(abs(v) for v in inv.speeds(alpha)) == pytest.approx(exact, rel=0.03)


def test_thin_airfoil_zero_lift_angle_and_moment():
    """NACA 2412: thin-airfoil theory gives alpha0 = -2.08 deg and cm_c/4 = -0.053 (Abbott &
    von Doenhoff measure -2.0 and -0.047); NACA 4412, -4.15 and -0.106 (-4.0 and -0.093)."""
    for code, a0, cm in (("2412", -2.08, -0.053), ("4412", -4.15, -0.106)):
        s = panel.Section(panel.naca4(code, 70))
        assert s.zero_lift() == pytest.approx(a0, abs=0.2)
        assert s.inv.forces(math.radians(s.zero_lift()))[1] == pytest.approx(cm, abs=0.01)
    s = panel.Section(panel.naca4("0012", 70))
    assert s.zero_lift() == pytest.approx(0.0, abs=1e-6)
    # a thick section's inviscid lift slope: 2 pi (1 + 0.77 t/c)
    slope = (s.inv.circulation_cl(math.radians(2)) - s.inv.circulation_cl(0.0)) / math.radians(2)
    assert slope == pytest.approx(2 * math.pi * (1 + 0.77 * 0.12), rel=0.02)


def test_blasius_on_a_flat_plate():
    """Constant edge speed: Thwaites gives theta = 0.671 x / sqrt(Re_x) (Blasius 0.664), and a
    long enough plate goes turbulent by Michel's criterion."""
    xs = [k / 400 for k in range(1, 401)]
    re = 1e5
    sf = panel.march(xs, [1.0] * len(xs), xs, re)
    assert sf.x_transition == 1.0  # Re 1e5: laminar to the end
    assert sf.theta_te == pytest.approx(0.664 / math.sqrt(re), rel=0.02)
    sf = panel.march(xs, [1.0] * len(xs), xs, 1e7)
    assert 0.05 < sf.x_transition < 0.4 and not sf.laminar_bubble
    # mostly turbulent: near the one-seventh power law's 0.036 x / Re_x^0.2 (which assumes
    # turbulence from the leading edge, so it is an upper bound)
    assert 0.8 * 0.036 / 1e7**0.2 < sf.theta_te < 0.036 / 1e7**0.2


def test_naca0012_drag_and_lift_slope_match_abbott():
    """Abbott & von Doenhoff, NACA 0012 smooth at Re 3e6: cd 0.0058 at zero lift, lift slope
    0.106 per degree."""
    s = panel.Section(panel.naca4("0012", 70))
    p0, p4 = s.point(0, 3e6), s.point(4, 3e6)
    assert p0.cd == pytest.approx(0.0058, rel=0.15)
    assert (p4.cl - p0.cl) / 4 == pytest.approx(0.106, rel=0.05)
    assert s.point(0, 2e5).cd > 1.2 * p0.cd  # lower Reynolds number, more drag


def test_stall_falls_with_reynolds_number_and_matches_abbott_uncambered():
    """cl_max at Re 3e6: NACA 0012 1.45 and 2412 1.55 (Abbott); 0012 at Re 2e5 about 0.9
    (Sheldahl & Klimas)."""
    s12 = panel.Section(panel.naca4("0012", 70))
    s2412 = panel.Section(panel.naca4("2412", 70))
    assert s12.cl_max(3e6)[0] == pytest.approx(1.45, rel=0.15)
    assert s2412.cl_max(3e6)[0] == pytest.approx(1.55, rel=0.15)
    assert s12.cl_max(2e5)[0] == pytest.approx(0.9, rel=0.15)
    assert s12.cl_max(2e5)[0] < s12.cl_max(1e6)[0] < s12.cl_max(3e6)[0]


def test_cambered_stall_is_overestimated_a_known_blind_spot():
    """NACA 4412 stalls at cl 1.55 (Abbott, Re 3e6); this model, which scales the inviscid
    lift by a separation from the inviscid pressures, says over 1.8: without viscous-inviscid
    coupling, aft camber's early trailing-edge separation is missed."""
    s = panel.Section(panel.naca4("4412", 70))
    assert s.cl_max(3e6)[0] > 1.15 * 1.55
