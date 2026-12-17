"""Design synthesis: optimizer correctness, physics invariants, and end-to-end optimal designs.

The optimizer is checked against problems with known closed-form optima before it is trusted
with airframes; the airframes are checked against the full vortex-lattice report.
"""

from __future__ import annotations

import dataclasses
import json
import math
from pathlib import Path

import pytest

from swarmnet.design import analyse, vlm
from swarmnet.design.model import Model, Surface, load_model
from swarmnet.design.synth import mass as mm
from swarmnet.design.synth.cli import main as synth_cli
from swarmnet.design.synth.core import as_codename, synthesize
from swarmnet.design.synth.evaluate import evaluate
from swarmnet.design.synth.families import families
from swarmnet.design.synth.mission import Mission
from swarmnet.design.synth.optimize import Problem, certify, nnls, null_space, solve_from, sym_eigenvalues
from swarmnet.design.synth.report import model_toml

MISSION = Mission(payload_kg=0.3, endurance_min=60, max_span_m=2.0)


# ------------------------------------------------------------------------- the optimizer itself
def test_sqp_finds_the_closed_form_minimum_power_and_best_glide_lift_coefficients() -> None:
    cd0, k = 0.02, 0.045  # parabolic polar: min power at CL = sqrt(3 CD0 / k), best L/D at sqrt(CD0 / k)

    def cl_of(u: list[float]) -> float:
        return 0.1 + 1.4 * u[0]

    p = Problem(lambda u: ((cd0 + k * cl_of(u) ** 2) / cl_of(u) ** 1.5, {}), 1)
    assert cl_of(solve_from(p, [0.1]).u) == pytest.approx(math.sqrt(3 * cd0 / k), rel=1e-4)
    p = Problem(lambda u: ((cd0 + k * cl_of(u) ** 2) / cl_of(u), {}), 1)
    assert cl_of(solve_from(p, [0.9]).u) == pytest.approx(math.sqrt(cd0 / k), rel=1e-4)


def test_sqp_solves_hock_schittkowski_71_and_certifies_it() -> None:
    def hs71(u: list[float]):
        x = [1 + 4 * t for t in u]
        return x[0] * x[3] * (x[0] + x[1] + x[2]) + x[2], {
            "product": (25 - x[0] * x[1] * x[2] * x[3]) / 25,
            "sphere": (sum(t * t for t in x) - 40) / 40,
        }

    p = Problem(hs71, 4)
    run = solve_from(p, [0.5] * 4)
    assert run.f == pytest.approx(17.0140173, rel=1e-5)  # published optimum
    assert [1 + 4 * t for t in run.u] == pytest.approx([1.0, 4.742999, 3.8211503, 1.3794082], abs=2e-3)
    cert = certify(p, run.u, list("abcd"))
    assert cert.verdict == "strict local minimum"
    assert "a at lower bound" in cert.active


def test_certificate_recovers_the_lagrange_multiplier_and_curvature() -> None:
    # min x + y on the unit disk: x = y = -1/sqrt 2, multiplier 1/sqrt 2; Hessian 2 lambda (x 4 for u-scaling)
    p = Problem(
        lambda u: ((2 * u[0] - 1) + (2 * u[1] - 1), {"disk": (2 * u[0] - 1) ** 2 + (2 * u[1] - 1) ** 2 - 1}),
        2,
    )
    run = solve_from(p, [0.6, 0.7])
    cert = certify(p, run.u, ["x", "y"])
    assert cert.multipliers["disk"] == pytest.approx(1 / math.sqrt(2), rel=1e-4)
    assert cert.reduced_hessian_eigs == pytest.approx([8 / math.sqrt(2)], rel=1e-2)
    assert cert.verdict == "strict local minimum"


def test_certificate_rejects_a_saddle() -> None:
    p = Problem(lambda u: ((u[0] - 0.5) ** 2 - (u[1] - 0.5) ** 2, {}), 2)
    cert = certify(p, [0.5, 0.5], ["x", "y"])
    assert cert.second_order == "indefinite" and cert.verdict != "strict local minimum"


def test_linear_algebra_helpers() -> None:
    assert nnls([[1.0, 0.0], [0.0, 1.0]], [2.0, -3.0]) == pytest.approx([2.0, 0.0])
    assert sym_eigenvalues([[2.0, 1.0], [1.0, 2.0]]) == pytest.approx([1.0, 3.0])
    z = null_space([[1.0, 1.0, 0.0]], 3)
    assert len(z) == 2 and all(abs(v[0] + v[1]) < 1e-12 for v in z)


# ------------------------------------------------------------------------- physics invariants
def test_trefftz_induced_drag_is_physical_for_swept_wings() -> None:
    def e(sweep: float) -> float:
        w = Surface("wing", "wing", 0.0, 1.6, 0.2, 0.2, sweep_deg=sweep, airfoil="flat_plate")
        lat = vlm.build(Model("t", "TT", "flying_wing", 1, (w,)))
        c = vlm.coefficients(lat, 5, 0, (0, 0, 0))
        return c.cl**2 / (math.pi * 8 * c.cdi)

    # a planar wing cannot beat e = 1 by more than the lattice's discretisation (a few %). The old
    # near-field sum gave e = 1.8 on a swept wing. Sweeping an untapered wing moves lift outboard,
    # away from elliptic, so e must fall, not rise.
    assert 0.95 < e(0) < 1.04
    assert 0.88 < e(30) < e(0)


def test_a_wake_passing_through_another_surface_stays_bounded() -> None:
    """A twin-boom design whose wing wake runs in the plane of a boom fin: without the
    inter-surface vortex core the coarse lattice gave a lift slope of 8.9/rad and negative
    induced drag, and even the fine lattice put the neutral point 25 % MAC off."""
    fam = families(0.5, 2.0)["twin_boom"]
    x = {"span": 1.3089, "aspect_ratio": 13.5981, "taper": 0.3956, "battery_wh": 26.0, "v_h": 0.3645,
         "v_v": 0.0215, "tail_arm": 2.8228, "dihedral": 1.3357}  # fmt: skip
    r = evaluate(fam, [v.unit_of(x[v.name]) for v in fam.variables], MISSION, "naca2412", build_model=True)
    out = []
    for mesh in ((8, 1), (20, 6)):
        lat = vlm.build(r.model, *mesh)
        a0, a4 = vlm.coefficients(lat, 0, 0, (0, 0, 0)), vlm.coefficients(lat, 4, 0, (0, 0, 0))
        cla = (a4.cl - a0.cl) / math.radians(4)
        out.append((cla, -(a4.cm - a0.cm) / math.radians(4) * lat.c_ref / cla, a4.cdi))
    (cla_c, np_c, cdi_c), (cla_f, np_f, cdi_f) = out
    assert cla_c == pytest.approx(cla_f, rel=0.03)
    assert np_c == pytest.approx(np_f, abs=0.02 * r.model.wing.mac)
    assert cdi_c > 0 and cdi_f > 0


def test_spar_mass_is_minimum_gauge_small_and_grows_with_span_cubed_large() -> None:
    small = mm.spar_kg(20.0, 1.5, 0.2, 0.12, 4.0)
    assert small == pytest.approx(mm.SPAR_MIN_KG_PER_M * 1.5)
    big1, big2 = mm.spar_kg(2000.0, 10.0, 0.5, 0.12, 4.0), mm.spar_kg(2000.0, 20.0, 0.5, 0.12, 4.0)
    assert big2 / big1 == pytest.approx(8.0, rel=1e-6)  # stiffness-sized: b^3 at fixed weight and depth


@pytest.mark.parametrize("name", ["conventional", "twin_boom", "canard", "flying_wing", "delta"])
def test_every_family_balances_at_its_static_margin(name: str) -> None:
    fam = families(MISSION.min_span_m, MISSION.max_span_m)[name]
    r = evaluate(fam, [0.5] * len(fam.variables), MISSION, fam.airfoils[0], build_model=True)
    assert r.ok, r.error
    assert r.model is not None
    assert r.model.mass_kg == pytest.approx(r.metrics["mass_kg"], abs=1e-3)  # the file rounds to 0.1 g
    assert r.model.cg_x == pytest.approx(r.metrics["x_cg_m"], abs=1e-3)
    full = analyse(r.model)["stability"]["static_margin"]
    assert full == pytest.approx(fam.static_margin, abs=0.03)  # fine lattice agrees with the placement


def test_more_battery_means_more_mass_and_more_endurance() -> None:
    fam = families(0.5, 2.0)["conventional"]
    i = [v.name for v in fam.variables].index("battery_wh")
    lo, hi = [0.5] * len(fam.variables), [0.5] * len(fam.variables)
    lo[i], hi[i] = 0.4, 0.6
    a, b = evaluate(fam, lo, MISSION, "naca2412"), evaluate(fam, hi, MISSION, "naca2412")
    assert b.metrics["mass_kg"] > a.metrics["mass_kg"]
    assert b.metrics["endurance_min"] > a.metrics["endurance_min"]


def test_mission_validation() -> None:
    assert Mission().problems() == []
    assert Mission(objective="max_endurance").problems()  # needs a mass cap
    assert Mission(min_span_m=3, max_span_m=2).problems()
    with pytest.raises(ValueError):
        synthesize(Mission(), "zeppelin")


# ------------------------------------------------------------------------- end to end
@pytest.fixture(scope="module")
def conventional():
    return synthesize(MISSION, "conventional", airfoils=["naca2412"], n_starts=1)


@pytest.fixture(scope="module")
def flying_wing():
    return synthesize(MISSION, "flying_wing", airfoils=["mh45"], n_starts=2)


@pytest.mark.parametrize("which", ["conventional", "flying_wing"])
def test_optimum_is_feasible_certified_and_verified(which: str, request: pytest.FixtureRequest) -> None:
    syn = request.getfixturevalue(which)
    assert syn.ok, syn.message
    r = syn.result
    assert r.metrics["endurance_min"] >= MISSION.endurance_min * (1 - 1e-4)
    assert r.metrics["v_stall"] <= MISSION.v_stall_max_mps * (1 + 1e-4)
    assert syn.certificate.verdict == "strict local minimum", syn.certificate.lines()
    assert syn.certificate.stationarity < 1e-2
    assert all(v >= 0 for v in syn.certificate.multipliers.values())
    assert syn.verification["ok"], syn.verification["rows"]
    # the requirement that sized it is binding: a lighter aircraft would miss the mission
    assert "endurance" in syn.certificate.active


def test_optimum_cannot_be_improved_by_any_feasible_nudge(conventional) -> None:
    """Brute-force check of the certificate: no small feasible move lowers the mass."""
    syn = conventional
    fam = syn.family
    u = [v.unit_of(syn.result.x[v.name]) for v in fam.variables]
    best = syn.result.objective
    for i in range(len(u)):
        for step in (-0.01, 0.01):
            v = u[:]
            v[i] = min(1.0, max(0.0, v[i] + step))
            r = evaluate(fam, v, MISSION, syn.result.airfoil)
            if r.violation <= 1e-6:
                assert r.objective >= best - 1e-6, (fam.variables[i].name, step)


def test_flying_wing_needs_sweep_and_washout_to_trim(flying_wing) -> None:
    x, mt = flying_wing.result.x, flying_wing.result.metrics
    assert x["sweep"] > 10  # a tailless wing trims with washout only if the tips are behind the CG
    assert mt["trim_knob_deg"] < -2
    assert flying_wing.agreement == 1.0  # both starts reach the same optimum


def test_synthesised_model_round_trips_through_the_fleet_format(conventional, tmp_path: Path) -> None:
    m = as_codename(conventional, "SYNC", 1, date="2026-12-15")
    path = tmp_path / "models" / "SYNC" / "rev-001.toml"
    path.parent.mkdir(parents=True)
    path.write_text(model_toml(m, "test"), encoding="utf-8")
    back = load_model(path)

    for a, b in zip(back.surfaces, m.surfaces, strict=True):
        for va, vb in zip(dataclasses.astuple(a), dataclasses.astuple(b), strict=True):
            assert va == (pytest.approx(vb, abs=2e-4) if isinstance(vb, float) else vb)  # TOML keeps 4 dp
    assert back.mass_kg == pytest.approx(m.mass_kg, rel=1e-3)
    assert back.cg_x == pytest.approx(m.cg_x, abs=1e-3)
    assert analyse(back)["stability"]["static_margin"] == pytest.approx(0.10, abs=0.03)


def test_cli_writes_the_next_revision(tmp_path: Path, capsys: pytest.CaptureFixture[str]) -> None:
    (tmp_path / "models").mkdir()
    (tmp_path / "units").mkdir()
    args = [
        "--family",
        "conventional",
        "--airfoil",
        "naca2412",
        "--starts",
        "1",
        "--payload",
        "0.3",
        "--endurance",
        "60",
        "--max-span",
        "2",
        "--no-verify",
        "--fleet",
        str(tmp_path),
        "--write",
        "SYNX",
        "--json",
    ]
    assert synth_cli(args, tmp_path) == 0
    out = json.loads(capsys.readouterr().out)
    assert Path(out["written"]).parts[-2:] == ("SYNX", "rev-001.toml")
    best = out["ranking"][0]
    assert {sf["name"] for sf in best["model"]["surfaces"]} >= {"wing", "stab"}  # `show --json` shape
    assert best["model"]["mass_kg"] == pytest.approx(best["metrics"]["mass_kg"], rel=1e-3)
    assert out["ranking"][0]["certificate"]["verdict"] == "strict local minimum"
    assert load_model(Path(out["written"])).codename == "SYNX"
    assert synth_cli(args, tmp_path) == 0  # a second run never overwrites: it adds rev 2
    assert Path(json.loads(capsys.readouterr().out)["written"]).parts[-2:] == ("SYNX", "rev-002.toml")


def test_progress_events_and_a_pool_give_the_same_design(flying_wing) -> None:
    """The airfoil jobs through an executor (as the CLI's process pool runs them) reach the
    serial answer, and report each start, then certify, verify and done, in that order."""
    from concurrent.futures import ThreadPoolExecutor

    events: list[dict] = []
    with ThreadPoolExecutor(2) as pool:
        syn = synthesize(MISSION, "flying_wing", ["mh45"], n_starts=2, pool=pool, progress=events.append)
    assert syn.result.objective == pytest.approx(flying_wing.result.objective, rel=1e-9)
    kinds = [e["event"] for e in events]
    assert kinds[0] == "family_start" and kinds[-1] == "family_done"
    assert kinds.count("start_done") == 2
    assert [e["stage"] for e in events if e["event"] == "stage"] == ["certify", "verify", "dynamics"]
