"""The blade-element propeller (``propeller``) checked and calibrated against wind-tunnel data.

The UIUC Propeller Database (Brandt, Deters, Ananda, Dantsker and Selig, University of
Illinois at Urbana-Champaign, https://m-selig.ae.illinois.edu/props/propDB.html) measured APC
Thin Electric props in a wind tunnel: thrust and power coefficients against advance ratio at
several speeds of rotation, and each blade's chord and twist along the radius. The data is not
in the repository (download ``UIUC-propDB.zip`` from that page into ``data/uiuc-props/``);
the fitted constants and the errors are (``prop_calibration.json``).

``predict`` runs ``propeller.loads`` on a measured blade (its own chord and twist, not the
constant-pitch stand-in), and ``calibrate`` fits the blade section's lift slope, profile
drag (with a lift-dependent part) and zero-lift angle to every measured point by
Gauss–Newton, weighing thrust and power alike. ``propeller.SECTION`` then uses the fitted
section; the static thrust coefficient the rest of the simulator assumes (``C_T0``) still
sets the chord of the generic constant-pitch prop.

Checked in ``tests/test_prop_calibration.py``: the reader on synthetic files, the fit
recovering known constants from data the model made itself, and (when the data is present)
the calibrated model against the measurements.
"""

from __future__ import annotations

import json
import math
import re
from dataclasses import dataclass, field
from pathlib import Path

from . import propeller

DATA = Path(__file__).resolve().parents[3] / "data" / "uiuc-props"
RESULT = Path(__file__).with_name("prop_calibration.json")
SOURCE = "UIUC Propeller Database, Vol. 1 (Brandt, Deters, Ananda, Dantsker, Selig), APC Thin Electric"
PARAMS = ("lift_slope", "cd0", "cd2", "alpha0_deg")


@dataclass
class Prop:
    name: str  # e.g. apce_10x7
    r: list[float]  # r/R
    c: list[float]  # c/R
    beta: list[float]  # deg
    runs: list[tuple[int, list[tuple[float, float, float]]]] = field(default_factory=list)  # rpm, (J, CT, CP)

    def chord(self, r_over_r: float) -> float:
        return _interp(self.r, self.c, r_over_r)

    def twist(self, r_over_r: float) -> float:
        return math.radians(_interp(self.r, self.beta, r_over_r))


def _interp(xs: list[float], ys: list[float], x: float) -> float:
    if x <= xs[0]:
        return ys[0]
    for (x0, y0), (x1, y1) in zip(zip(xs, ys, strict=True), zip(xs[1:], ys[1:], strict=True), strict=True):
        if x <= x1:
            return y0 + (y1 - y0) * (x - x0) / (x1 - x0)
    return ys[-1]


def _table(text: str) -> list[list[float]]:
    rows = []
    for line in text.splitlines():
        parts = line.split()
        try:
            rows.append([float(p) for p in parts])
        except ValueError:
            continue  # the header
    return [r for r in rows if r]


def read_dir(folder: Path, prefix: str = "apce_") -> list[Prop]:
    """Every prop in ``folder`` with a geometry file (``<name>_geom.txt``: r/R, c/R, beta) and
    wind-tunnel runs (``<name>_<id>_<rpm>.txt``: J, CT, CP, eta)."""
    props = []
    for geom in sorted(folder.glob(f"{prefix}*_geom.txt")):
        name = geom.name[: -len("_geom.txt")]
        g = _table(geom.read_text(encoding="utf-8", errors="replace"))
        p = Prop(name, [r[0] for r in g], [r[1] for r in g], [r[2] for r in g])
        for run in sorted(folder.glob(f"{name}_*.txt")):
            m = re.fullmatch(re.escape(name) + r"_[a-z]+\d+_(\d+)\.txt", run.name)
            if not m:
                continue  # geometry, static
            pts = [
                (r[0], r[1], r[2])
                for r in _table(run.read_text(encoding="utf-8", errors="replace"))
                if len(r) >= 3
            ]
            if pts:
                p.runs.append((int(m.group(1)), pts))
        if p.runs:
            props.append(p)
    return props


def find_data(root: Path = DATA) -> Path | None:
    """The folder of the APC Thin Electric files in an unpacked UIUC-propDB.zip, if present."""
    for cand in root.glob("**/volume-1/data"):
        if any(cand.glob("apce_*_geom.txt")):
            return cand
    return None


def predict(prop: Prop, j: float, params: dict[str, float]) -> tuple[float, float]:
    """(CT, CP) of a measured blade at advance ratio ``j`` with the section ``params``."""
    radius = 0.5  # D = 1, n = 1, rho = 1: forces are C_T, torque C_Q, V = J
    ld = propeller.loads(
        radius, lambda r: prop.chord(r / radius) * radius, lambda r: prop.twist(r / radius), 1.0, j, 0.0, 1.0,
        lift_slope=params["lift_slope"], cd0=params["cd0"], alpha0=math.radians(params["alpha0_deg"]),
        cd2=params["cd2"], root=prop.r[0],
    )  # fmt: skip
    return ld.thrust, 2 * math.pi * ld.torque


def points(props: list[Prop], per_run: int = 6) -> list[tuple[Prop, float, float, float]]:
    """Measured (prop, J, CT, CP), thinned to ``per_run`` points per run, thrusting only."""
    out = []
    for p in props:
        for _, pts in p.runs:
            pts = [q for q in pts if q[1] > 0.005]
            step = max(1, len(pts) // per_run)
            out += [(p, *q) for q in pts[::step]]
    return out


def residuals(pts, params: dict[str, float]) -> list[float]:
    """Errors in C_T and C_P, each over the measured static C_T scale (about 0.1) so that
    thrust and power weigh alike."""
    res = []
    for p, j, ct, cp in pts:
        ct_m, cp_m = predict(p, j, params)
        res += [(ct_m - ct) / 0.1, (cp_m - cp) / 0.05]
    return res


def rms(pts, params) -> tuple[float, float]:
    """Root-mean-square error in C_T and in C_P."""
    e_t = e_p = 0.0
    for p, j, ct, cp in pts:
        ct_m, cp_m = predict(p, j, params)
        e_t += (ct_m - ct) ** 2
        e_p += (cp_m - cp) ** 2
    return math.sqrt(e_t / len(pts)), math.sqrt(e_p / len(pts))


def calibrate(pts, start: dict[str, float] | None = None, iters: int = 15) -> dict[str, float]:
    """Gauss–Newton (Levenberg-damped) on the section constants."""
    x = dict(start or propeller.SECTION)
    scale = {"lift_slope": 1.0, "cd0": 0.01, "cd2": 0.01, "alpha0_deg": 1.0}
    lam = 1e-3
    r = residuals(pts, x)
    cost = sum(v * v for v in r)
    for _ in range(iters):
        cols = []
        for k in PARAMS:
            h = 1e-3 * scale[k]
            xp = dict(x)
            xp[k] += h
            rp = residuals(pts, xp)
            cols.append([(a - b) / h * scale[k] for a, b in zip(rp, r, strict=True)])
        n = len(PARAMS)
        jtj = [
            [sum(a * b for a, b in zip(cols[i], cols[j], strict=True)) for j in range(n)] for i in range(n)
        ]
        jtr = [sum(a * b for a, b in zip(cols[i], r, strict=True)) for i in range(n)]
        while True:
            a = [[jtj[i][j] + (lam * jtj[i][i] if i == j else 0.0) for j in range(n)] for i in range(n)]
            step = _solve(a, [-v for v in jtr])
            xn = {k: x[k] + s * scale[k] for k, s in zip(PARAMS, step, strict=True)}
            xn["cd0"] = max(xn["cd0"], 1e-4)
            xn["cd2"] = max(xn["cd2"], 0.0)
            rn = residuals(pts, xn)
            cn = sum(v * v for v in rn)
            if cn < cost:
                x, r, lam = xn, rn, lam / 3
                improved = cost - cn
                cost = cn
                break
            lam *= 10
            if lam > 1e6:
                return x
        if improved < 1e-6 * cost:
            break
    return x


def _solve(a: list[list[float]], b: list[float]) -> list[float]:
    n = len(b)
    m = [row[:] + [v] for row, v in zip(a, b, strict=True)]
    for k in range(n):
        p = max(range(k, n), key=lambda i: abs(m[i][k]))
        m[k], m[p] = m[p], m[k]
        for i in range(n):
            if i != k:
                f = m[i][k] / m[k][k]
                m[i] = [x - f * y for x, y in zip(m[i], m[k], strict=True)]
    return [m[i][n] / m[i][i] for i in range(n)]


def report(props: list[Prop], params: dict[str, float], before: dict[str, float]) -> dict:
    per = {}
    for p in props:
        pts = points([p], per_run=100)
        per[p.name] = {
            "before": [round(v, 4) for v in rms(pts, before)],
            "after": [round(v, 4) for v in rms(pts, params)],
            "points": len(pts),
        }
    allp = points(props, per_run=100)
    return {
        "source": SOURCE,
        "section": {k: round(v, 5) for k, v in params.items()},
        "before": {k: round(v, 5) for k, v in before.items()},
        "rms_ct_cp_before": [round(v, 4) for v in rms(allp, before)],
        "rms_ct_cp_after": [round(v, 4) for v in rms(allp, params)],
        "props": per,
    }


def main(argv: list[str] | None = None) -> int:
    import argparse

    ap = argparse.ArgumentParser(prog="python -m swarmnet.design.prop_calibration", description=__doc__)
    ap.add_argument(
        "--data", type=Path, help="the folder of apce_* files (default: found under data/uiuc-props)"
    )
    ap.add_argument("--write", action="store_true", help=f"write {RESULT.name}")
    a = ap.parse_args(argv)
    folder = a.data or find_data()
    if folder is None:
        raise SystemExit("no UIUC data: unpack UIUC-propDB.zip into data/uiuc-props/")
    props = read_dir(folder)
    before = dict(propeller.SECTION_UNCALIBRATED)
    params = calibrate(points(props), before)
    rep = report(props, params, before)
    print(json.dumps(rep, indent=1))
    if a.write:
        RESULT.write_text(json.dumps(rep, indent=1) + "\n", encoding="utf-8")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
