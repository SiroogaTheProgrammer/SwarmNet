"""Linearised 6-DoF flight dynamics: solver accuracy, analytic mode checks, and fleet models.

Checked against closed-form flight-mechanics approximations before being trusted on synthesised
airframes:
- Lanchester phugoid: omega_p ≈ sqrt(2) * g / V, zeta_p ≈ 1 / (sqrt(2) * L/D) in the high-mu limit.
- Second-order short-period approximation: omega_sp^2 ≈ Z_w * M_q - V * M_w.
- Roll subsidence: lambda_roll ≈ L_p.
- Dutch roll: omega_dr ≈ sqrt(V * N_v).
- Spiral mode: adding dihedral moves the spiral root toward stability.
"""

from __future__ import annotations

import json
import math
from pathlib import Path

import pytest

from swarmnet.design import analyse
from swarmnet.design.model import Battery, Fleet, Fuselage, MassItem, Model, Propulsion, Surface
from swarmnet.design.performance import G
from swarmnet.design.synth.dynamics import eigenvalues_4x4, inertia_tensor, modes

FLEET_ROOT = Path(__file__).resolve().parents[1] / "fleet"


def _plane(
    mass_kg: float = 2.0,
    span_m: float = 1.6,
    dihedral_deg: float = 4.0,
    cg_x: float = 0.36,
    tail_x: float = 0.96,
    fin_span: float = 0.22,
) -> Model:
    """Clean conventional aircraft for analytic flight-dynamics tests."""
    wing = Surface(
        "wing",
        "wing",
        x=0.30,
        span=span_m,
        root_chord=0.20,
        tip_chord=0.20,
        dihedral_deg=dihedral_deg,
        incidence_deg=2.0,
        airfoil="naca2412",
    )
    htail = Surface(
        "htail",
        "htail",
        x=tail_x,
        span=0.52,
        root_chord=0.12,
        tip_chord=0.12,
        incidence_deg=-1.5,
        airfoil="naca0009",
    )
    fin = Surface(
        "fin",
        "fin",
        x=tail_x,
        span=fin_span,
        root_chord=0.15,
        tip_chord=0.10,
        sweep_deg=20.0,
        vertical=True,
        mirror=False,
        airfoil="naca0009",
    )
    # Place masses so total mass == mass_kg and exact CG == cg_x.
    m_wing = 0.20 * mass_kg
    m_tail = 0.08 * mass_kg
    m_fus = 0.12 * mass_kg
    m_core = mass_kg - m_wing - m_tail - m_fus
    x_wing = 0.38
    x_tail = tail_x + 0.05
    x_fus = 0.55
    x_core = (mass_kg * cg_x - m_wing * x_wing - m_tail * x_tail - m_fus * x_fus) / m_core
    return Model(
        name="Analytic trainer",
        codename="ANT",
        type="fixed_wing",
        revision=1,
        surfaces=(wing, htail, fin),
        masses=(
            MassItem("wing structure", m_wing, x_wing),
            MassItem("htail", m_tail, x_tail),
            MassItem("fuselage", m_fus, x_fus),
            MassItem("payload", m_core, x_core),
        ),
        fuselage=Fuselage(length=tail_x + 0.14, width=0.08, x=0.0),
        propulsion=Propulsion(max_power_w=300.0, static_thrust_n=15.0),
        battery=Battery(wh=50.0, kg=0.0, x=x_core),
        parasite_cda_m2=0.005,
    )


# ------------------------------------------------------------------------- 4x4 eigensolver
def test_eigenvalues_4x4_handles_scale_separation_and_complex_pairs() -> None:
    # Block-diagonal matrix with roll (-30), spiral (+0.015), dutch roll (-0.6 +/- 4.2j).
    # Similar to a real lateral-directional state matrix (2000:1 root ratio).
    a = [
        [-30.0, 0.0, 0.0, 0.0],
        [0.0, 0.015, 0.0, 0.0],
        [0.0, 0.0, -0.6, 4.2],
        [0.0, 0.0, -4.2, -0.6],
    ]
    # Apply a non-trivial similarity transform S A S^-1 to destroy block structure.
    s = [
        [1.0, 0.3, -0.2, 0.5],
        [0.0, 1.0, 0.4, -0.1],
        [0.0, 0.0, 1.0, 0.2],
        [0.0, 0.0, 0.0, 1.0],
    ]
    # Invert upper-triangular S
    sinv = [[0.0] * 4 for _ in range(4)]
    for j in range(4):
        sinv[j][j] = 1.0
        for i in range(j - 1, -1, -1):
            sinv[i][j] = -sum(s[i][k] * sinv[k][j] for k in range(i + 1, j + 1))

    def matmul(x: list[list[float]], y: list[list[float]]) -> list[list[float]]:
        return [[sum(x[i][k] * y[k][j] for k in range(4)) for j in range(4)] for i in range(4)]

    m = matmul(matmul(s, a), sinv)
    roots = eigenvalues_4x4(m)
    expected = [-30.0 + 0j, 0.015 + 0j, -0.6 + 4.2j, -0.6 - 4.2j]
    for target in expected:
        closest = min(roots, key=lambda r: abs(r - target))
        assert abs(closest - target) < 1e-9


# ------------------------------------------------------------------------- inertia tensor
def test_inertia_tensor_parallel_axis_and_positivity() -> None:
    base = _plane(mass_kg=2.0, cg_x=0.36)
    i0 = inertia_tensor(base)
    assert i0["ixx"] > 0 and i0["iyy"] > 0 and i0["izz"] > 0
    assert i0["ixx"] * i0["izz"] > i0["ixz"] ** 2

    # Adding two equal symmetric point masses at cg_x +/- d must add 2 * dm * d^2 to Iyy and Izz
    # without moving the CG (exact parallel-axis theorem, plus tiny compact self-inertia).
    dm, d = 0.25, 0.40
    cg = i0["cg_x_m"]
    weighted = Model(
        **{
            **base.__dict__,
            "masses": base.masses + (MassItem("fwd", dm, cg - d), MassItem("aft", dm, cg + d)),
        }
    )
    i1 = inertia_tensor(weighted)
    assert i1["cg_x_m"] == pytest.approx(cg, abs=1e-9)
    added = 2.0 * dm * d * d + 2.0 * (0.4 * dm * 0.03**2)
    assert i1["iyy"] - i0["iyy"] == pytest.approx(added, rel=1e-6)
    assert i1["izz"] - i0["izz"] == pytest.approx(added, rel=1e-6)


# ------------------------------------------------------------------------- analytic flight mechanics
def test_phugoid_matches_lanchester_in_the_high_wing_loading_limit() -> None:
    # Lanchester's phugoid (omega = sqrt(2)*g/V, zeta = 1/(sqrt(2)*L/D)) assumes high relative
    # density mu = 2m/(rho S c) so short-period pitch damping does not couple into the phugoid.
    m = _plane(mass_kg=25.0, cg_x=0.35)
    rep = analyse(m)
    v = rep["trim"]["v"]
    alpha = rep["trim"]["alpha_deg"]
    assert v is not None and alpha is not None

    d = modes(m, 0.0, v, alpha)
    ld = d["conditions"]["ld"]
    wn_lan = math.sqrt(2.0) * G / v
    zeta_lan = 1.0 / (math.sqrt(2.0) * ld)

    ph = d["phugoid"]
    assert ph["stable"]
    assert ph["omega_n"] == pytest.approx(wn_lan, rel=0.05)
    assert ph["zeta"] == pytest.approx(zeta_lan, rel=0.15)


def test_short_period_matches_second_order_approximation() -> None:
    m = _plane(mass_kg=4.0, cg_x=0.36)
    rep = analyse(m)
    v = rep["trim"]["v"]
    alpha = rep["trim"]["alpha_deg"]
    assert v is not None and alpha is not None

    d = modes(m, 0.0, v, alpha)
    der = d["derivatives"]
    iner = d["inertia"]
    rho = d["conditions"]["rho"]
    s, c = m.wing.area, m.wing.mac
    q_s = 0.5 * rho * v * v * s

    z_w = -q_s * (der["cl_alpha"] + der["cd0"]) / (iner["mass_kg"] * v)
    m_w = q_s * c * der["cm_alpha"] / (iner["iyy"] * v)
    m_q = q_s * c * c * der["cm_q"] / (2.0 * iner["iyy"] * v)
    m_w_dot = q_s * c * c * der["cm_alpha_dot"] / (2.0 * iner["iyy"] * v * v)

    wn_approx = math.sqrt(z_w * m_q - v * m_w)
    zeta_approx = -(z_w + m_q + v * m_w_dot) / (2.0 * wn_approx)

    sp = d["short_period"]
    assert sp["stable"]
    assert sp["omega_n"] == pytest.approx(wn_approx, rel=0.05)
    assert sp["zeta"] == pytest.approx(zeta_approx, rel=0.08)


def test_lateral_modes_and_derivatives_match_analytic_approximations() -> None:
    m = _plane(mass_kg=3.0, dihedral_deg=4.0, cg_x=0.36)
    rep = analyse(m)
    v = rep["trim"]["v"]
    alpha = rep["trim"]["alpha_deg"]
    assert v is not None and alpha is not None

    d = modes(m, 0.0, v, alpha)
    der = d["derivatives"]
    iner = d["inertia"]
    rho = d["conditions"]["rho"]
    s, b = m.wing.area, m.wing.span
    q_s = 0.5 * rho * v * v * s

    # Classical signs for a statically stable aircraft at positive lift
    assert der["cm_alpha"] < 0
    assert der["cm_q"] < 0
    assert der["cl_p"] < 0
    assert der["cn_r"] < 0
    assert der["cn_beta"] > 0
    assert der["cl_beta"] < 0
    assert der["cl_r"] > 0
    assert der["cn_p"] < 0

    # Roll subsidence eigenvalue ≈ L_p
    l_p = q_s * b * b * der["cl_p"] / (2.0 * iner["ixx"] * v)
    assert d["roll"]["stable"]
    assert d["roll"]["real"] == pytest.approx(l_p, rel=0.10)

    # Dutch roll frequency ≈ sqrt(V * N_v)
    n_v = q_s * b * der["cn_beta"] / (iner["izz"] * v)
    wn_dr_approx = math.sqrt(v * n_v)
    assert d["dutch_roll"]["stable"]
    assert d["dutch_roll"]["omega_n"] == pytest.approx(wn_dr_approx, rel=0.15)


def test_dihedral_stabilizes_the_spiral_mode() -> None:
    low_d = _plane(mass_kg=2.0, dihedral_deg=1.0, cg_x=0.36)
    high_d = _plane(mass_kg=2.0, dihedral_deg=8.0, cg_x=0.36)
    d_low = modes(low_d, 0.0, 14.0, 3.0)
    d_high = modes(high_d, 0.0, 14.0, 3.0)
    assert d_high["derivatives"]["cl_beta"] < d_low["derivatives"]["cl_beta"]
    assert d_high["spiral"]["real"] < d_low["spiral"]["real"]


def test_aft_cg_triggers_unstable_short_period_and_warning() -> None:
    unstable = _plane(mass_kg=2.0, cg_x=0.60)  # well aft of the neutral point
    d = modes(unstable, 0.0, 14.0, 2.0)
    assert not d["short_period"]["stable"]
    assert any("short-period" in w for w in d["warnings"])


# ------------------------------------------------------------------------- fleet models & JSON
def test_fleet_templates_produce_complete_json_serializable_modes() -> None:
    fleet = Fleet.load(FLEET_ROOT)
    for code in ("FWX", "FLX"):
        m = fleet.latest(code)
        rep = analyse(m)
        v = rep["trim"]["v"]
        alpha = rep["trim"]["alpha_deg"]
        assert v is not None and alpha is not None
        d = modes(m, 0.0, v, alpha)
        encoded = json.dumps(d)
        decoded = json.loads(encoded)
        for key in ("short_period", "phugoid", "dutch_roll", "spiral", "roll"):
            mode = decoded[key]
            assert {"eigenvalue", "omega_n", "zeta", "t_half_or_t_double"} <= set(mode)
            assert math.isfinite(mode["omega_n"])
            assert math.isfinite(mode["zeta"])
        assert decoded["short_period"]["stable"]
        assert decoded["phugoid"]["stable"]
        assert decoded["dutch_roll"]["stable"]
        assert decoded["roll"]["stable"]
        assert decoded["inertia"]["ixx"] > 0
