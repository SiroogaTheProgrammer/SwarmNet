"""Where synthesis should start, from the surrogate: candidate screening and airfoil ranking.

For every airfoil of a family: thousands of random designs are scored on the surrogate
(objective plus a penalty on its predicted violation), the best few, kept apart from each
other, are optimised on the surrogate with synthesis's own SQP, and the resulting optima
become the real solver's starting points. Airfoils whose predicted optimum is clearly worse
than the best airfoil's get a single real start instead of all of them. Every start is then
solved, and the winner certified, by the real physics (``synth.core``).
"""

from __future__ import annotations

import math
import random
import zlib
from dataclasses import dataclass

from ..synth.families import Family
from ..synth.mission import Mission
from ..synth.optimize import Problem, solve_from, starts
from .surrogate import Surrogate

CANDIDATES = 600  # random designs screened per airfoil
POLISH = 5  # of them optimised on the surrogate
APART = 0.12  # in the unit box: candidates closer than this to a kept one are the same basin
KEEP_WITHIN = 0.04  # airfoils predicted within 4 % of the best keep every start


@dataclass
class Plan:
    starts: dict[str, list[list[float]]]  # airfoil -> the real solver's starting points
    predicted: dict[str, float]  # airfoil -> the surrogate's optimum objective (inf: none feasible)
    feasible: dict[str, bool]


def _violation(g: dict) -> float:
    return max([0.0] + list(g.values()))


def plan(
    sur: Surrogate,
    fam: Family,
    mission: Mission,
    foils: list[str],
    n_starts: int,
    seed: int = 0,
    candidates: int = CANDIDATES,
    polish: int = POLISH,
    seeds: dict[str, list[float]] | None = None,
) -> Plan:
    """``seeds``: a design per airfoil to try first (the generator's, ``learn.generator``)."""
    n = len(fam.variables)
    out = Plan({}, {}, {})
    best_by_foil: dict[str, list[tuple[bool, float, list[float]]]] = {}
    for foil in foils:
        prob = Problem(lambda u, f=foil: sur.predict(fam, mission, f, u), n)
        f_mid, _ = prob([0.5] * n)
        prob.scale = abs(f_mid) if f_mid and math.isfinite(f_mid) else 1.0
        prob.cache.clear()
        rnd = random.Random(seed * 7919 + zlib.crc32(foil.encode()))
        cands = starts(n, 1, seed) + [[rnd.random() for _ in range(n)] for _ in range(candidates)]
        if seeds and foil in seeds:
            cands.insert(0, [min(1.0, max(0.0, v)) for v in seeds[foil]])
        scored = []
        for u in cands:
            f, g = prob(u)
            scored.append((f + 5.0 * _violation(g), u))
        scored.sort(key=lambda t: t[0])
        kept: list[list[float]] = []
        for _, u in scored:
            if all(max(abs(a - b) for a, b in zip(u, k, strict=True)) > APART for k in kept):
                kept.append(u)
            if len(kept) == polish:
                break
        optima = []
        for u in kept:
            try:
                run = solve_from(prob, u, iters=40)
            except (ValueError, ZeroDivisionError, OverflowError):  # a degenerate model: keep it unpolished
                f, g = prob(u)
                optima.append((_violation(g) <= 1e-3, f * prob.scale, u))
                continue
            optima.append((run.violation <= 1e-3, run.f * prob.scale, run.u))
        optima.sort(key=lambda t: (not t[0], t[1]))
        best_by_foil[foil] = optima
        ok = optima[0][0]
        out.predicted[foil] = optima[0][1] if ok else math.inf
        out.feasible[foil] = ok
    best = min(out.predicted.values())
    for foil, optima in best_by_foil.items():
        p = out.predicted[foil]
        keep_all = math.isfinite(best) and math.isfinite(p) and p <= best + KEEP_WITHIN * abs(best)
        keep_all = keep_all or not math.isfinite(best)  # nothing predicted feasible: trust nobody
        count = n_starts if keep_all else 1
        chosen: list[list[float]] = []
        for _, _, u in optima:  # the surrogate's optima first, then the usual spread of starts
            if all(max(abs(a - b) for a, b in zip(u, k, strict=True)) > 1e-3 for k in chosen):
                chosen.append(u)
        if len(chosen) < count:
            chosen += starts(n, count, seed)[: count - len(chosen)]
        out.starts[foil] = chosen[:count]
    return out
