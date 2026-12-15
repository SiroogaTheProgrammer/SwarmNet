"""Constrained optimizer and its optimality certificate. Standard library only.

**Problem.** Minimise ``f(u)`` subject to ``g_i(u) <= 0`` and ``0 <= u <= 1`` (every design
variable is scaled to the unit interval by its family's bounds).

**Method.** Sequential quadratic programming (Nocedal & Wright, ch. 18): at each iterate a
quadratic model of the Lagrangian (damped-BFGS Hessian) is minimised subject to the
linearised constraints, the box and a step limit; that QP is solved exactly in its dual
(Hildreth's method), with capped multipliers so an infeasible linearisation still yields the
step that reduces violation most. An l1 merit function with an Armijo line search globalises
it. Gradients are forward differences. Several starts (the centre of the box plus a Latin
hypercube) guard against local minima.

**Certificate.** "Optimal" is a claim that can be checked. At the returned point we test the
Karush-Kuhn-Tucker conditions with central-difference derivatives:

1. *Feasibility*: every ``g_i <= tol``.
2. *Stationarity*: ``grad f + sum lambda_j grad a_j = 0`` over the active constraints and
   bounds, with the multipliers found by non-negative least squares. The relative residual is
   reported.
3. *Dual feasibility*: every multiplier ``>= 0`` (NNLS guarantees it; a stationary point that
   needed a negative one would leave a large residual instead).
4. *Second order*: the Hessian of the Lagrangian projected on the null space of the active
   constraint gradients is positive definite (every eigenvalue reported), which makes the point
   a strict local minimum. With as many active constraints as variables the null space is
   empty, and strictly positive multipliers make the point a vertex minimum.

These prove a *local* optimum of the *model*. The multistart reports how many starts reached
the same objective: evidence for a global optimum, not a proof (the problem is not convex).
"""

from __future__ import annotations

import math
import random
from collections.abc import Callable
from dataclasses import dataclass, field

Fun = Callable[[list[float]], tuple[float, dict[str, float]]]


# ------------------------------------------------------------------------------- linear algebra
def _solve(a: list[list[float]], b: list[float]) -> list[float] | None:
    n = len(b)
    m = [row[:] + [b[i]] for i, row in enumerate(a)]
    for k in range(n):
        p = max(range(k, n), key=lambda i: abs(m[i][k]))
        if abs(m[p][k]) < 1e-14:
            return None
        m[k], m[p] = m[p], m[k]
        for i in range(k + 1, n):
            f = m[i][k] / m[k][k]
            for j in range(k, n + 1):
                m[i][j] -= f * m[k][j]
    x = [0.0] * n
    for i in range(n - 1, -1, -1):
        x[i] = (m[i][n] - sum(m[i][j] * x[j] for j in range(i + 1, n))) / m[i][i]
    return x


def nnls(cols: list[list[float]], target: list[float], iters: int = 200) -> list[float]:
    """Lawson-Hanson: min || sum_j x_j cols[j] - target || with x >= 0."""
    k = len(cols)
    if k == 0:
        return []
    x = [0.0] * k
    passive: set[int] = set()

    def resid(xv: list[float]) -> list[float]:
        return [target[i] - sum(xv[j] * cols[j][i] for j in range(k)) for i in range(len(target))]

    for _ in range(iters):
        r = resid(x)
        w = [sum(cols[j][i] * r[i] for i in range(len(r))) for j in range(k)]
        cand = [j for j in range(k) if j not in passive and w[j] > 1e-12]
        if not cand:
            break
        passive.add(max(cand, key=lambda j: w[j]))
        while True:
            p = sorted(passive)
            ata = [[sum(cols[a][i] * cols[b][i] for i in range(len(target))) for b in p] for a in p]
            atb = [sum(cols[a][i] * target[i] for i in range(len(target))) for a in p]
            z = _solve(ata, atb)
            if z is None:  # dependent columns: drop the newest
                passive.discard(p[-1])
                break
            if all(zi > 0 for zi in z):
                x = [0.0] * k
                for j, zi in zip(p, z, strict=True):
                    x[j] = zi
                break
            alpha = min(x[j] / (x[j] - zi) for j, zi in zip(p, z, strict=True) if zi <= 0)
            for j, zi in zip(p, z, strict=True):
                x[j] += alpha * (zi - x[j])
            for j in p:
                if x[j] <= 1e-14:
                    passive.discard(j)
                    x[j] = 0.0
    return x


def sym_eigenvalues(a: list[list[float]]) -> list[float]:
    """Eigenvalues of a symmetric matrix (cyclic Jacobi)."""
    n = len(a)
    m = [row[:] for row in a]
    for _ in range(100):
        off = sum(m[i][j] ** 2 for i in range(n) for j in range(n) if i != j)
        if off < 1e-22:
            break
        for p in range(n):
            for q in range(p + 1, n):
                if abs(m[p][q]) < 1e-30:
                    continue
                theta = (m[q][q] - m[p][p]) / (2 * m[p][q])
                t = (1 if theta >= 0 else -1) / (abs(theta) + math.sqrt(theta * theta + 1))
                c = 1 / math.sqrt(t * t + 1)
                s = t * c
                for k in range(n):
                    mkp, mkq = m[k][p], m[k][q]
                    m[k][p], m[k][q] = c * mkp - s * mkq, s * mkp + c * mkq
                for k in range(n):
                    mpk, mqk = m[p][k], m[q][k]
                    m[p][k], m[q][k] = c * mpk - s * mqk, s * mpk + c * mqk
    return sorted(m[i][i] for i in range(n))


def null_space(rows: list[list[float]], n: int) -> list[list[float]]:
    """Orthonormal basis of the vectors orthogonal to every row (Gram-Schmidt)."""
    basis: list[list[float]] = []
    for r in rows:
        v = r[:]
        for q in basis:
            d = sum(v[i] * q[i] for i in range(n))
            v = [v[i] - d * q[i] for i in range(n)]
        nv = math.sqrt(sum(t * t for t in v))
        if nv > 1e-9:
            basis.append([t / nv for t in v])
    out: list[list[float]] = []
    for k in range(n):
        v = [1.0 if i == k else 0.0 for i in range(n)]
        for q in basis + out:
            d = sum(v[i] * q[i] for i in range(n))
            v = [v[i] - d * q[i] for i in range(n)]
        nv = math.sqrt(sum(t * t for t in v))
        if nv > 1e-6:
            out.append([t / nv for t in v])
    return out


# ------------------------------------------------------------------------------- the optimizer
class Problem:
    """Wraps the evaluation with a cache and a fixed objective scale."""

    def __init__(self, fun: Fun, n: int):
        self.fun, self.n = fun, n
        self.cache: dict[tuple[float, ...], tuple[float, dict[str, float]]] = {}
        self.scale = 1.0
        self.evals = 0
        self.names: list[str] = []

    def __call__(self, u: list[float]) -> tuple[float, dict[str, float]]:
        key = tuple(u)
        hit = self.cache.get(key)
        if hit is None:
            self.evals += 1
            f, g = self.fun(list(u))
            if math.isfinite(f):
                self.names = self.names or sorted(g)
            else:  # the geometry failed: every constraint reads as badly violated
                g = dict.fromkeys(self.names or list(g), 10.0)
            hit = (f / self.scale if math.isfinite(f) else math.inf, g)
            self.cache[key] = hit
        return hit


def _clip(u: list[float]) -> list[float]:
    return [min(1.0, max(0.0, x)) for x in u]


def _jacobian(prob: Problem, u: list[float], h: float = 1e-6) -> tuple[list[float], dict[str, list[float]]]:
    """Forward differences of f and every g at u (stepping inward at a bound)."""
    f0, g0 = prob(u)
    gf: list[float] = []
    jg: dict[str, list[float]] = {k: [] for k in g0}
    for i in range(len(u)):
        step = h if u[i] + h <= 1.0 else -h
        v = u[:]
        v[i] += step
        fv, gv = prob(v)
        if not math.isfinite(fv):
            fv, gv = f0 + 1e3 * step, {k: g0[k] + 1e3 * step for k in g0}
        gf.append((fv - f0) / step)
        for k in g0:
            jg[k].append((gv[k] - g0[k]) / step)
    return gf, jg


def _chol_inverse(b: list[list[float]]) -> list[list[float]]:
    n = len(b)
    cols = [_solve(b, [1.0 if i == j else 0.0 for i in range(n)]) for j in range(n)]
    if any(c is None for c in cols):
        raise ValueError("singular Hessian")
    return [[cols[j][i] for j in range(n)] for i in range(n)]  # type: ignore[index]


def qp(
    b: list[list[float]],
    g: list[float],
    a: list[list[float]],
    r: list[float],
    cap: float = 1e4,
    sweeps: int = 3000,
) -> tuple[list[float], list[float]]:
    """min 1/2 d'Bd + g'd  s.t.  A d <= r, by Hildreth's dual coordinate ascent with the
    multipliers capped at ``cap`` (an exact l1 penalty: an infeasible linearisation still gives
    the step that reduces violation most). Returns (d, multipliers)."""
    n, m = len(g), len(r)
    bi = _chol_inverse(b)
    big = [[sum(bi[i][k] * a[j][k] for k in range(n)) for j in range(m)] for i in range(n)]  # B^-1 A'
    h = [[sum(a[i][k] * big[k][j] for k in range(n)) for j in range(m)] for i in range(m)]
    bg = [sum(bi[i][k] * g[k] for k in range(n)) for i in range(n)]
    q = [sum(a[i][k] * bg[k] for k in range(n)) + r[i] for i in range(m)]
    lam = [0.0] * m
    for _ in range(sweeps):
        change = 0.0
        for i in range(m):
            if h[i][i] <= 1e-14:
                continue
            grad = q[i] + sum(h[i][j] * lam[j] for j in range(m))
            new = min(cap, max(0.0, lam[i] - grad / h[i][i]))
            change = max(change, abs(new - lam[i]))
            lam[i] = new
        if change < 1e-13:
            break
    d = [-(bg[i] + sum(big[i][j] * lam[j] for j in range(m))) for i in range(n)]
    return d, lam


@dataclass
class Run:
    start: list[float]
    u: list[float]
    f: float
    violation: float
    iterations: int
    converged: bool = False


def solve_from(
    prob: Problem,
    u0: list[float],
    iters: int = 80,
    feas_tol: float = 1e-6,
    step_tol: float = 1e-7,
    trust: float = 0.25,
    stall_iters: int = 6,
) -> Run:
    """SQP: quadratic model of the Lagrangian (damped BFGS), linearised constraints, the box
    and a step limit as rows of the QP; l1 merit line search."""
    n = len(u0)
    u = _clip(u0)
    f, g = prob(u)
    if not math.isfinite(f):
        return Run(u0, u, f, math.inf, 0)
    names = sorted(g)
    gf, jg = _jacobian(prob, u)
    bm = [[1.0 if i == j else 0.0 for j in range(n)] for i in range(n)]
    mu = 1.0
    converged = False
    it = 0
    history: list[float] = []
    for it in range(iters):  # noqa: B007 - the count is reported in Run.iterations
        rows, rhs = [], []
        for k in names:
            rows.append(jg[k])
            rhs.append(-g[k])
        for i in range(n):
            e = [1.0 if j == i else 0.0 for j in range(n)]
            rows.append(e)
            rhs.append(min(1.0 - u[i], trust))
            rows.append([-x for x in e])
            rhs.append(min(u[i], trust))
        d, lam = qp(bm, gf, rows, rhs)
        lam_c = dict(zip(names, lam[: len(names)], strict=True))
        viol = sum(max(0.0, g[k]) for k in names)
        dn = max(abs(x) for x in d)
        if dn < step_tol and max([0.0] + [g[k] for k in names]) <= feas_tol:
            converged = True
            break
        mu = max(mu, 1.5 * max([0.0] + list(lam_c.values())))
        merit0 = f + mu * viol
        slope = sum(gf[i] * d[i] for i in range(n)) - mu * viol
        t = 1.0
        accepted = False
        for _ls in range(30):
            v = _clip([u[i] + t * d[i] for i in range(n)])
            fv, gv = prob(v)
            if math.isfinite(fv):
                mv = fv + mu * sum(max(0.0, gv[k]) for k in names)
                if mv <= merit0 + 1e-4 * t * min(slope, 0.0) or (dn * t < step_tol and mv <= merit0 + 1e-12):
                    accepted = True
                    break
            t *= 0.5
        if not accepted:
            if all(abs(bm[i][j] - (i == j)) < 1e-15 for i in range(n) for j in range(n)):
                break  # already steepest-descent-like: nothing more to gain
            bm = [[1.0 if i == j else 0.0 for j in range(n)] for i in range(n)]
            continue
        gf2, jg2 = _jacobian(prob, v)
        s = [v[i] - u[i] for i in range(n)]
        y = [
            (gf2[i] + sum(lam_c[k] * jg2[k][i] for k in names))
            - (gf[i] + sum(lam_c[k] * jg[k][i] for k in names))
            for i in range(n)
        ]
        bs = [sum(bm[i][j] * s[j] for j in range(n)) for i in range(n)]
        sbs = sum(s[i] * bs[i] for i in range(n))
        sy = sum(s[i] * y[i] for i in range(n))
        if sbs > 1e-16:
            if sy < 0.2 * sbs:  # Powell damping keeps B positive definite
                th = 0.8 * sbs / (sbs - sy)
                y = [th * y[i] + (1 - th) * bs[i] for i in range(n)]
                sy = sum(s[i] * y[i] for i in range(n))
            for i in range(n):
                for j in range(n):
                    bm[i][j] += y[i] * y[j] / sy - bs[i] * bs[j] / sbs
        u, f, g, gf, jg = v, fv, gv, gf2, jg2
        # stagnation: feasible and the objective has stopped moving (finite-difference noise floor)
        history.append(f)
        if (
            len(history) > stall_iters
            and max(g.values(), default=0.0) <= feas_tol
            and abs(history[-1 - stall_iters] - f) <= 1e-9 * max(1.0, abs(f))
        ):
            converged = True
            break
    return Run(u0, u, f, max([0.0] + list(g.values())), it + 1, converged)


def starts(n: int, count: int, seed: int) -> list[list[float]]:
    """The box centre, then a Latin hypercube (one sample per stratum in every coordinate)."""
    rnd = random.Random(seed)
    out = [[0.5] * n]
    m = max(0, count - 1)
    if m:
        cols = []
        for _ in range(n):
            perm = list(range(m))
            rnd.shuffle(perm)
            cols.append([(p + rnd.random()) / m for p in perm])
        out += [[0.1 + 0.8 * cols[i][k] for i in range(n)] for k in range(m)]
    return out


# ------------------------------------------------------------------------------- certificate
@dataclass
class Certificate:
    feasible: bool
    max_violation: float
    active: list[str]  # constraint and bound names
    multipliers: dict[str, float]
    stationarity: float  # |grad f + A lambda| / max(|grad f|, 1)
    reduced_hessian_eigs: list[float]
    second_order: str  # "positive definite", "vertex", "semidefinite", "indefinite"
    verdict: str  # "strict local minimum" | "KKT point" | "not certified"
    gradient: list[float] = field(default_factory=list)

    def lines(self) -> list[str]:
        mult = ", ".join(
            f"{k} {v:.3g}" for k, v in sorted(self.multipliers.items(), key=lambda t: -t[1]) if v > 0
        )
        eig = ", ".join(f"{e:.3g}" for e in self.reduced_hessian_eigs) or "none (vertex)"
        return [
            f"  certificate: {self.verdict}",
            f"    feasible {self.feasible} (max g {self.max_violation:.1e}), "
            f"stationarity residual {self.stationarity:.1e}",
            f"    active: {', '.join(self.active) or 'none'}",
            f"    multipliers: {mult or 'all zero (unconstrained minimum)'}",
            f"    reduced Hessian eigenvalues: {eig} ({self.second_order})",
        ]


def certify(
    prob: Problem,
    u: list[float],
    names: list[str],
    h: float = 1e-5,
    act_tol: float = 1e-4,
    feas_tol: float = 1e-4,
) -> Certificate:
    n = len(u)
    f0, g0 = prob(u)
    cnames = sorted(g0)

    def at(v: list[float]) -> tuple[float, dict[str, float]]:
        return prob(_clip(v))

    def central(i: int) -> tuple[float, dict[str, float]]:
        lo, hi = u[:], u[:]
        a, b = max(0.0, u[i] - h), min(1.0, u[i] + h)
        lo[i], hi[i] = a, b
        (fl, gl), (fh, gh) = at(lo), at(hi)
        return (fh - fl) / (b - a), {k: (gh[k] - gl[k]) / (b - a) for k in cnames}

    parts = [central(i) for i in range(n)]
    gf = [p[0] for p in parts]
    gg = {k: [p[1][k] for p in parts] for k in cnames}
    active_c = [k for k in cnames if g0[k] > -act_tol]
    cols, labels = [], []
    for k in active_c:
        cols.append(gg[k])
        labels.append(k)
    for i in range(n):
        if u[i] <= 1e-9:
            cols.append([-1.0 if j == i else 0.0 for j in range(n)])
            labels.append(f"{names[i]} at lower bound")
        elif u[i] >= 1 - 1e-9:
            cols.append([1.0 if j == i else 0.0 for j in range(n)])
            labels.append(f"{names[i]} at upper bound")
    lam = nnls(cols, [-x for x in gf])
    r = [gf[i] + sum(lam[j] * cols[j][i] for j in range(len(cols))) for i in range(n)]
    gnorm = math.sqrt(sum(x * x for x in gf))
    # relative to |grad f|, floored at 1: the objective is scaled to about 1 and u to [0, 1], so an
    # unconstrained minimum (grad f -> 0) is judged on the absolute residual
    stat = math.sqrt(sum(x * x for x in r)) / max(gnorm, 1.0)
    mult = dict(zip(labels, lam, strict=True))

    # Hessian of the Lagrangian by differences of central gradients
    lam_c = {k: mult.get(k, 0.0) for k in cnames}

    def grad_l(v: list[float]) -> list[float]:
        out = []
        for i in range(n):
            lo, hi = v[:], v[:]
            a, b = max(0.0, v[i] - h), min(1.0, v[i] + h)
            lo[i], hi[i] = a, b
            (fl, gl), (fh, gh) = at(lo), at(hi)
            out.append(
                ((fh + sum(lam_c[k] * gh[k] for k in cnames)) - (fl + sum(lam_c[k] * gl[k] for k in cnames)))
                / (b - a)
            )
        return out

    z = null_space(cols, n)
    eigs: list[float] = []
    if z:
        hstep = 1e-3
        base = grad_l(u)
        hess = []
        for i in range(n):
            v = u[:]
            step = hstep if u[i] + hstep <= 1 else -hstep
            v[i] += step
            gi = grad_l(v)
            hess.append([(gi[j] - base[j]) / step for j in range(n)])
        hs = [[(hess[i][j] + hess[j][i]) / 2 for j in range(n)] for i in range(n)]
        red = [
            [sum(z[a][i] * hs[i][j] * z[b][j] for i in range(n) for j in range(n)) for b in range(len(z))]
            for a in range(len(z))
        ]
        eigs = sym_eigenvalues(red)
    scale = max([abs(e) for e in eigs] + [1e-9])
    if not z:
        strict = all(v > 1e-8 for v in lam) and len(cols) >= n
        second = "vertex" if strict else "semidefinite"
    elif eigs[0] > 1e-6 * scale:
        second = "positive definite"
    elif eigs[0] > -1e-3 * scale:
        second = "semidefinite"
    else:
        second = "indefinite"
    viol = max([0.0] + [g0[k] for k in cnames])
    feasible = viol <= feas_tol
    if feasible and stat < 2e-2 and second in ("positive definite", "vertex"):
        verdict = "strict local minimum"
    elif feasible and stat < 2e-2:
        verdict = "KKT point"
    else:
        verdict = "not certified"
    return Certificate(feasible, viol, labels, mult, stat, eigs, second, verdict, gf)
