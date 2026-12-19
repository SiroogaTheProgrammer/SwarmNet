"""Design a wing section for a mission's operating point, on the panel polar (``panel``).

The shape is Kulfan's class-shape transformation (CST): each surface is
sqrt(x) (1 - x) times a Bernstein polynomial whose weights are the design variables, which
gives a round nose and a sharp trailing edge for any weights. A library section (NACA four
digit) is fitted first and the search starts there; it then minimises the drag averaged over
a band around the design lift coefficient (so the bucket is not a single point), subject to

* the stall: cl_max at the design Reynolds number at least ``cl_max_min``,
* the pitching moment no more nose-down than ``cm_min`` (a flying wing wants about 0),
* the thickness at least ``t_min`` (the spar) and at most ``t_max``,
* the surfaces apart everywhere aft of the nose (no crossing),

with synthesis's SQP (``synth.optimize``). The result becomes an ``airfoils.Airfoil`` (the
fitted figures the lattice and performance read: zero-lift angle, cl_max, cm0 and the drag
bucket at the design Reynolds number) and coordinates for a ``.dat`` file, and can be kept in
``fleet/airfoils/<name>.toml`` where ``airfoils.get`` finds it.

Checked in ``tests/test_airfoil_design.py``: CST reproduces a NACA section, the fitted figures
are the polar's, the design beats its starting point at the design point and keeps every
constraint, and a stored design loads back.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from pathlib import Path

from . import panel
from .airfoils import Airfoil
from .synth.optimize import Problem, solve_from

ORDER = 5  # Bernstein order: six weights a surface
POINTS = 60  # per surface


def _bern(order: int, i: int, x: float) -> float:
    return math.comb(order, i) * x**i * (1 - x) ** (order - i)


def _class(x: float) -> float:
    return math.sqrt(x) * (1 - x)


def surface(weights: list[float], xs: list[float]) -> list[float]:
    order = len(weights) - 1
    return [_class(x) * sum(w * _bern(order, i, x) for i, w in enumerate(weights)) for x in xs]


def stations(n: int = POINTS) -> list[float]:
    return [0.5 * (1 - math.cos(math.pi * k / n)) for k in range(n + 1)]


def shape(upper: list[float], lower: list[float], n: int = POINTS) -> list[tuple[float, float]]:
    """The loop (trailing edge, lower surface, leading edge, upper) of CST weights."""
    xs = stations(n)
    yu, yl = surface(upper, xs), surface(lower, xs)
    return panel.from_surfaces(list(zip(xs, yu, strict=True)), list(zip(xs, yl, strict=True)))


def fit(pts: list[tuple[float, float]], order: int = ORDER) -> tuple[list[float], list[float]]:
    """Least-squares CST weights of a loop's surfaces (chord normalised to 0..1)."""
    le = min(range(len(pts)), key=lambda i: pts[i][0])
    x0 = pts[le][0]
    c = max(p[0] for p in pts) - x0
    out = []
    for part in (pts[le:], pts[: le + 1]):
        rows, ys = [], []
        for x, y in part:
            x = (x - x0) / c
            if 0.002 < x < 0.998:
                rows.append([_class(x) * _bern(order, i, x) for i in range(order + 1)])
                ys.append((y - pts[le][1]) / c)
        out.append(_lstsq(rows, ys))
    return out[0], out[1]


def _lstsq(rows: list[list[float]], ys: list[float]) -> list[float]:
    n = len(rows[0])
    a = [[sum(r[i] * r[j] for r in rows) for j in range(n)] for i in range(n)]
    b = [sum(r[i] * y for r, y in zip(rows, ys, strict=True)) for i in range(n)]
    for k in range(n):  # Gauss-Jordan (n is small and the normal matrix is positive definite)
        p = max(range(k, n), key=lambda i: abs(a[i][k]))
        a[k], a[p], b[k], b[p] = a[p], a[k], b[p], b[k]
        for i in range(n):
            if i != k:
                f = a[i][k] / a[k][k]
                a[i] = [x - f * y for x, y in zip(a[i], a[k], strict=True)]
                b[i] -= f * b[k]
    return [b[i] / a[i][i] for i in range(n)]


# --------------------------------------------------------------------------- figures
def alpha_for(sec: panel.Section, cl: float, re: float) -> float:
    """The angle (deg) at which the section makes ``cl`` (secant on the viscous lift)."""
    a0 = sec.zero_lift()
    a = a0 + cl / 0.1
    for _ in range(4):
        p = sec.point(a, re)
        slope = max((p.cl - 0.0) / (a - a0), 0.02) if abs(a - a0) > 1e-6 else 0.1
        a += (cl - p.cl) / slope
    return a


def to_airfoil(sec: panel.Section, name: str, re: float, note: str = "") -> Airfoil:
    """The library's figures for a section: zero-lift angle, cl_max and cm0 at ``re``, and the
    drag bucket (a parabola in cl fitted to the attached polar) at ``re``."""
    a0 = sec.zero_lift()
    cl_max, a_max = sec.cl_max(re)
    cm0 = sec.point(a0, re).cm
    pts = [
        p for p in sec.polar([a0 + k * (a_max - a0) / 10 for k in range(-3, 8)], re) if p.cl < 0.8 * cl_max
    ]
    # cd = c0 + c1 cl + c2 cl^2  ->  cd_min + k (cl - cl*)^2
    c0, c1, c2 = _lstsq([[1.0, p.cl, p.cl * p.cl] for p in pts], [p.cd for p in pts])
    c2 = max(c2, 1e-4)
    cl_star = -c1 / (2 * c2)
    cd_min = c0 - c1 * c1 / (4 * c2)
    return Airfoil(
        name, round(a0, 3), round(cl_max, 3), round(cm0, 4), round(max(cd_min, 1e-4), 5),
        round(cl_star, 3), round(c2, 5), round(sec.thickness, 4), re_ref=re, note=note,
    )  # fmt: skip


# --------------------------------------------------------------------------- design
@dataclass
class Spec:
    cl: float  # design (cruise or loiter) section lift coefficient
    re: float  # design Reynolds number
    cl_max_min: float = 0.0  # 0: cl / 0.7, the loiter margin
    cm_min: float = -0.12
    t_min: float = 0.09
    t_max: float = 0.16
    band: float = 0.15  # drag averaged over cl - band .. cl + band

    def stall_needed(self) -> float:
        return self.cl_max_min or self.cl / 0.7


@dataclass
class Design:
    upper: list[float]
    lower: list[float]
    cd: float  # band-averaged drag at the design point
    cd_start: float
    cm: float
    cl_max: float
    thickness: float
    feasible: bool
    evals: int

    def points(self, n: int = POINTS) -> list[tuple[float, float]]:
        return shape(self.upper, self.lower, n)


SPAN_U = (-0.15, 0.25)  # weights are searched within these offsets of the starting fit
SPAN_L = (-0.25, 0.15)


def _evaluate(upper, lower, spec: Spec) -> tuple[float, dict]:
    pts = shape(upper, lower)
    xs = stations()
    gap = min(
        u - lo for u, lo, x in zip(surface(upper, xs), surface(lower, xs), xs, strict=True) if 0.02 < x < 0.95
    )
    try:
        sec = panel.Section(pts)
        cds = []
        for cl in (spec.cl - spec.band, spec.cl, spec.cl + spec.band):
            cds.append(sec.point(alpha_for(sec, cl, spec.re), spec.re).cd)
        cl_max = sec.cl_max(spec.re)[0]
        cm = sec.point(sec.zero_lift(), spec.re).cm
    except (ValueError, ZeroDivisionError, OverflowError):
        return math.inf, {}
    t = sec.thickness
    g = {
        "stall": (spec.stall_needed() - cl_max) / spec.stall_needed(),
        "moment": (spec.cm_min - cm) / 0.05,
        "thick_min": (spec.t_min - t) / spec.t_min,
        "thick_max": (t - spec.t_max) / spec.t_max,
        "no_crossing": (0.004 - gap) / 0.004,
    }
    return sum(cds) / len(cds), g


def design(spec: Spec, start: str = "2412", iters: int = 25) -> Design:
    """Optimise the section from a NACA four-digit start."""
    u0, l0 = fit(panel.naca4(start, 80))
    n = len(u0) + len(l0)

    def weights(u):
        up = [w + SPAN_U[0] + (SPAN_U[1] - SPAN_U[0]) * v for w, v in zip(u0, u[: len(u0)], strict=True)]
        lo = [w + SPAN_L[0] + (SPAN_L[1] - SPAN_L[0]) * v for w, v in zip(l0, u[len(u0) :], strict=True)]
        return up, lo

    mid = [-SPAN_U[0] / (SPAN_U[1] - SPAN_U[0])] * len(u0) + [-SPAN_L[0] / (SPAN_L[1] - SPAN_L[0])] * len(l0)
    prob = Problem(lambda u: _evaluate(*weights(u), spec), n)
    f0, _ = prob(mid)
    prob.scale = f0
    prob.cache.clear()
    run = solve_from(prob, mid, iters=iters)
    up, lo = weights(run.u)
    cd, g = _evaluate(up, lo, spec)
    sec = panel.Section(shape(up, lo))
    return Design(
        up, lo, cd, f0, sec.point(sec.zero_lift(), spec.re).cm, sec.cl_max(spec.re)[0], sec.thickness,
        max(g.values()) <= 1e-3, prob.evals,
    )  # fmt: skip


# --------------------------------------------------------------------------- storage
def dat(name: str, pts: list[tuple[float, float]]) -> str:
    """Selig format: upper surface trailing edge to leading edge, then the lower back."""
    le = min(range(len(pts)), key=lambda i: pts[i][0])
    order = pts[le:][::-1] + pts[1 : le + 1][::-1]
    return name + "\n" + "".join(f"{x:.6f} {y:.6f}\n" for x, y in order)


def to_toml(foil: Airfoil, pts: list[tuple[float, float]], spec: Spec | None = None) -> str:
    lines = [
        f'name = "{foil.name}"',
        f'note = "{foil.note}"',
        f"alpha0_deg = {foil.alpha0_deg}",
        f"cl_max = {foil.cl_max}",
        f"cm0 = {foil.cm0}",
        f"cd_min = {foil.cd_min}",
        f"cl_cd_min = {foil.cl_cd_min}",
        f"k = {foil.k}",
        f"thickness = {foil.thickness}",
        f"re_ref = {foil.re_ref:.0f}",
    ]
    if spec:
        lines.append(
            f"design = {{ cl = {spec.cl}, re = {spec.re:.0f}, cm_min = {spec.cm_min}, t_min = {spec.t_min} }}"
        )
    lines.append(
        "# x, y from the trailing edge along the lower surface, round the nose, back along the upper"
    )
    lines.append("coordinates = [")
    lines += [f"  [{x:.6f}, {y:.6f}]," for x, y in pts]
    lines.append("]")
    return "\n".join(lines) + "\n"


def load(path: Path) -> Airfoil:
    import tomllib

    d = tomllib.loads(path.read_text(encoding="utf-8"))
    return Airfoil(
        d["name"], d["alpha0_deg"], d["cl_max"], d["cm0"], d["cd_min"], d["cl_cd_min"], d["k"],
        d["thickness"], re_ref=d["re_ref"], note=d.get("note", ""),
    )  # fmt: skip
