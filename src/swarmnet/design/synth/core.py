"""Synthesis driver: mission + family -> optimal design, its certificate and its verification.

The airfoil is a discrete choice: every candidate section of the family is optimised in turn
and the best is kept, so the result is optimal over that list (exhaustively), and over the
continuous variables (certified locally, multistart for global evidence).
"""

from __future__ import annotations

import json
import sys
import time
from collections.abc import Callable
from concurrent.futures import Executor
from dataclasses import dataclass, field, replace

from .dynamics import modes as dynamic_modes
from .evaluate import Result, evaluate
from .families import Family, families
from .mission import Mission
from .optimize import Certificate, Problem, Run, certify, solve_from, starts
from .verify import verify

FEASIBLE = 1e-6  # the solver's own tolerance: a run outside it has not converged to a feasible point


@dataclass
class FoilRun:
    airfoil: str
    best: Run | None
    runs: list[Run]
    evals: int


@dataclass
class Synthesis:
    mission: Mission
    family: Family
    result: Result | None
    certificate: Certificate | None
    foils: list[FoilRun] = field(default_factory=list)
    agreement: float = 0.0  # fraction of feasible starts (winning airfoil) within 0.5 % of the best
    verification: dict | None = None
    dynamics: dict | None = None
    seconds: float = 0.0
    message: str = ""
    surrogate: dict | None = None  # what the surrogate predicted per airfoil, and the starts it gave

    @property
    def ok(self) -> bool:
        return self.result is not None and self.result.violation <= FEASIBLE


Progress = Callable[[dict], None]


def emit_stderr(event: dict) -> None:
    """Progress sink for the CLI: one JSON line on stderr (short lines are written atomically,
    so worker processes can share the stream)."""
    sys.stderr.write(json.dumps(event) + "\n")
    sys.stderr.flush()


def solve_foil(
    mission: Mission,
    family: str,
    foil: str,
    n_starts: int,
    seed: int,
    progress: Progress | None = None,
    start_points: list[list[float]] | None = None,
) -> tuple[FoilRun, float]:
    """Every multistart run for one airfoil: an independent job (picklable, so a process pool
    can run the airfoils of every family at once). Returns the runs and the objective scale.
    ``start_points`` (the surrogate's, ``learn.search``) replace the usual spread of starts."""
    fam = families(mission.min_span_m, mission.max_span_m)[family]
    n = len(fam.variables)
    prob = Problem(lambda u: _fg(evaluate(fam, u, mission, foil)), n)
    f_mid, _ = prob([0.5] * n)
    prob.scale = abs(f_mid) if f_mid and abs(f_mid) < float("inf") else 1.0
    prob.cache.clear()
    runs = []
    points = start_points or starts(n, n_starts, seed)
    n_starts = len(points)
    for k, u0 in enumerate(points):
        run = solve_from(prob, u0)
        run.f *= prob.scale  # back to kg / W / min: airfoils are compared on the real objective
        runs.append(run)
        if progress:
            progress({"event": "start_done", "family": family, "airfoil": foil, "start": k + 1,
                      "starts": n_starts, "f": run.f, "feasible": run.violation <= FEASIBLE})  # fmt: skip
    feas = [r for r in runs if r.violation <= FEASIBLE]
    return FoilRun(foil, min(feas, key=lambda r: r.f) if feas else None, runs, prob.evals), prob.scale


def synthesize(
    mission: Mission,
    family: str,
    airfoils: list[str] | None = None,
    n_starts: int = 4,
    seed: int = 0,
    do_verify: bool = True,
    pool: Executor | None = None,
    progress: Progress | None = None,
    surrogate: bool = False,
) -> Synthesis:
    """Optimise ``family`` for ``mission``. With ``pool`` (a process pool) the airfoils are
    solved in parallel; the result is identical either way. ``progress`` receives events:
    ``start_done`` per multistart run (from the workers), then ``stage`` (certify, verify) and
    ``family_done``. With ``surrogate`` (and trained weights for the family) the learned
    surrogate chooses the starting points and ranks the airfoils (``learn.search``); the real
    solver still optimises from them and certifies the winner."""
    t0 = time.time()
    problems = mission.problems()
    fams = families(mission.min_span_m, mission.max_span_m)
    if family not in fams:
        problems.append(f"unknown family {family!r}; known: {', '.join(fams)}")
    if problems:
        raise ValueError("; ".join(problems))
    fam = fams[family]
    names = [v.name for v in fam.variables]
    foils = airfoils or list(fam.airfoils)
    out = Synthesis(mission, fam, None, None)
    points: dict[str, list[list[float]] | None] = dict.fromkeys(foils)
    if surrogate:
        from ..learn.search import plan
        from ..learn.surrogate import Surrogate

        sur = Surrogate.load()
        if sur is not None and sur.has(family):
            if progress:
                progress({"event": "stage", "family": family, "stage": "surrogate", "airfoil": ""})
            from ..learn.generator import Generator

            gen = Generator.load()
            seeds = {f: gen.propose(fam, mission, f) for f in foils} if gen and gen.has(family) else None
            # with the generator's design to polish first, a smaller screen finds the same optima
            p = plan(sur, fam, mission, foils, n_starts, seed, seeds=seeds, candidates=120 if seeds else 600)
            points = dict(p.starts)
            out.surrogate = {"predicted": p.predicted, "starts": {f: len(v) for f, v in p.starts.items()}}
    if progress:
        progress({"event": "family_start", "family": family, "airfoils": foils, "starts": n_starts})
    if pool is None:
        solved = [solve_foil(mission, family, f, n_starts, seed, progress, points[f]) for f in foils]
    else:
        futs = [
            pool.submit(solve_foil, mission, family, f, n_starts, seed, progress, points[f]) for f in foils
        ]
        solved = [fu.result() for fu in futs]
    best: tuple[float, str, Run, float] | None = None
    for foil, (fr, scale) in zip(foils, solved, strict=True):
        out.foils.append(fr)
        if fr.best and (best is None or fr.best.f < best[0]):
            best = (fr.best.f, foil, fr.best, scale)
    if best is None:
        least = min((r for fr in out.foils for r in fr.runs), key=lambda r: r.violation)
        res = evaluate(fam, least.u, mission, next(fr.airfoil for fr in out.foils if least in fr.runs))
        out.result = res
        worst = sorted(res.constraints.items(), key=lambda t: -t[1])[:3]
        out.message = "no feasible design: closest still misses " + ", ".join(
            f"{k} by {v:.0%}" for k, v in worst if v > 0
        )
        out.seconds = time.time() - t0
        if progress:
            progress({"event": "family_done", "family": family, "ok": False, "seconds": out.seconds})
        return out
    f_best, foil, run, scale = best
    res = evaluate(fam, run.u, mission, foil, build_model=True)
    out.result = res
    if progress:
        progress({"event": "stage", "family": family, "stage": "certify", "airfoil": foil})
    prob = Problem(lambda u: _fg(evaluate(fam, u, mission, foil)), len(names))
    prob.scale = scale  # the same scaled problem the solver saw, so the multipliers match
    out.certificate = certify(prob, run.u, names)
    winners = next(fr for fr in out.foils if fr.airfoil == foil)
    feas = [r for r in winners.runs if r.violation <= FEASIBLE]
    out.agreement = sum(abs(r.f - f_best) <= 0.005 * abs(f_best) for r in feas) / len(winners.runs)
    if do_verify and res.model is not None:
        if progress:
            progress({"event": "stage", "family": family, "stage": "verify", "airfoil": foil})
        out.verification = verify(res.model, res.metrics, mission.alt_m)
    if res.model is not None:
        if progress:
            progress({"event": "stage", "family": family, "stage": "dynamics", "airfoil": foil})
        out.dynamics = dynamic_modes(
            res.model, mission.alt_m, res.metrics["v_op"], res.metrics["trim_alpha_deg"]
        )
    out.seconds = time.time() - t0
    if progress:
        progress({"event": "family_done", "family": family, "ok": out.ok, "seconds": out.seconds})
    return out


def _fg(r: Result) -> tuple[float, dict[str, float]]:
    return r.objective, r.constraints


def as_codename(syn: Synthesis, codename: str, revision: int = 1, name: str = "", date: str = ""):
    """The winning model, renamed for the fleet."""
    assert syn.result and syn.result.model
    return replace(
        syn.result.model, codename=codename, revision=revision, name=name or syn.result.model.name, date=date
    )
