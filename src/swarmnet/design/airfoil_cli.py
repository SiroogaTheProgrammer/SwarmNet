"""``python -m swarmnet.design foil polar|design``: section polars from shapes, and designed
sections (``panel``, ``airfoil_design``)."""

from __future__ import annotations

import argparse
import json
import re
from pathlib import Path

from . import airfoil_design as ad
from . import panel
from .airfoil_dat import read_dat
from .airfoils import FLEET_AIRFOILS


def _shape(src: str) -> tuple[str, list[tuple[float, float]]]:
    m = re.fullmatch(r"(?:naca)?(\d{4})", src.lower())
    if m:
        return f"naca{m.group(1)}", panel.naca4(m.group(1), 80)
    path = Path(src)
    if path.suffix == ".toml":
        import tomllib

        d = tomllib.loads(path.read_text(encoding="utf-8"))
        return d["name"], [tuple(p) for p in d["coordinates"]]
    if not path.is_file() and (FLEET_AIRFOILS / f"{src}.toml").is_file():
        return _shape(str(FLEET_AIRFOILS / f"{src}.toml"))
    prof = read_dat(path)
    return prof.name, panel.from_surfaces(prof.top, prof.bottom)


def main(argv: list[str]) -> int:
    ap = argparse.ArgumentParser(prog="python -m swarmnet.design foil", description=__doc__)
    sub = ap.add_subparsers(dest="cmd", required=True)
    p = sub.add_parser("polar", help="a section's polar and its fitted library figures")
    p.add_argument("source", help="NACA four digits (2412), a .dat file, or a fleet airfoil name")
    p.add_argument("--re", type=float, default=2e5)
    p.add_argument("--alpha", type=float, nargs=3, default=(-4.0, 16.0, 1.0), metavar=("FROM", "TO", "STEP"))
    p.add_argument("--json", action="store_true")
    d = sub.add_parser("design", help="design a section for a lift coefficient and Reynolds number")
    d.add_argument("--cl", type=float, required=True, help="design section lift coefficient")
    d.add_argument("--re", type=float, required=True, help="design Reynolds number")
    d.add_argument("--cl-max", type=float, default=0.0, help="stall at least this (default cl / 0.7)")
    d.add_argument("--cm-min", type=float, default=-0.12, help="pitching moment at least this (wings: ~0)")
    d.add_argument("--t-min", type=float, default=0.09)
    d.add_argument("--t-max", type=float, default=0.16)
    d.add_argument("--start", default="2412", help="NACA four-digit start")
    d.add_argument("--iters", type=int, default=25)
    d.add_argument("--name", default="", help="save as fleet/airfoils/NAME.toml (synthesis can then use it)")
    d.add_argument("--dat", type=Path, help="also write a Selig .dat")
    d.add_argument("--json", action="store_true")
    a = ap.parse_args(argv)
    if a.cmd == "polar":
        name, pts = _shape(a.source)
        sec = panel.Section(pts)
        lo, hi, step = a.alpha
        alphas = [lo + k * step for k in range(int(round((hi - lo) / step)) + 1)]
        pol = sec.polar(alphas, a.re)
        foil = ad.to_airfoil(sec, name, a.re)
        rows = [
            {
                "alpha": p.alpha_deg,
                "cl": round(p.cl, 4),
                "cd": round(p.cd, 5),
                "cm": round(p.cm, 4),
                "xtr_upper": round(p.upper.x_transition, 3),
                "xtr_lower": round(p.lower.x_transition, 3),
                "x_sep": round(p.upper.x_separation, 3),
            }  # fmt: skip
            for p in pol
        ]
        if a.json:
            print(
                json.dumps(
                    {"name": name, "re": a.re, "thickness": sec.thickness, "polar": rows, "fit": vars(foil)}
                )
            )
        else:
            print(f"{name}  Re {a.re:.0f}  t/c {sec.thickness:.3f}")
            print(" alpha     cl      cd       cm   xtr_u  xtr_l  x_sep")
            for r in rows:
                print(
                    f"{r['alpha']:6.1f} {r['cl']:6.3f} {r['cd']:7.5f} {r['cm']:8.4f} "
                    f"{r['xtr_upper']:6.2f} {r['xtr_lower']:6.2f} {r['x_sep']:6.2f}"
                )
            print(
                f"fit: alpha0 {foil.alpha0_deg} deg, cl_max {foil.cl_max}, cm0 {foil.cm0}, "
                f"cd_min {foil.cd_min} at cl {foil.cl_cd_min}, k {foil.k}"
            )
        return 0
    spec = ad.Spec(a.cl, a.re, a.cl_max, a.cm_min, a.t_min, a.t_max)
    res = ad.design(spec, a.start, a.iters)
    pts = res.points()
    name = a.name or "designed"
    foil = ad.to_airfoil(panel.Section(pts), name, a.re, note=f"designed for cl {a.cl} at Re {a.re:.0f}")
    saved = None
    if a.name:
        FLEET_AIRFOILS.mkdir(parents=True, exist_ok=True)
        saved = FLEET_AIRFOILS / f"{a.name}.toml"
        saved.write_text(ad.to_toml(foil, pts, spec), encoding="utf-8")
    if a.dat:
        a.dat.write_text(ad.dat(name, pts), encoding="utf-8")
    out = {
        "feasible": res.feasible, "cd": res.cd, "cd_start": res.cd_start, "cm": res.cm, "cl_max": res.cl_max,
        "thickness": res.thickness, "evaluations": res.evals, "fit": vars(foil),
        "saved": str(saved) if saved else None,
    }  # fmt: skip
    if a.json:
        print(json.dumps(out))
    else:
        print(
            f"{'feasible' if res.feasible else 'NOT feasible'}: drag {res.cd_start:.5f} -> {res.cd:.5f} "
            f"(averaged over cl {a.cl - spec.band:.2f}..{a.cl + spec.band:.2f}), cm {res.cm:.3f}, "
            f"cl_max {res.cl_max:.2f}, t/c {res.thickness:.3f}, {res.evals} evaluations"
        )
        if saved:
            print(f"saved {saved}: synthesis can use it with --airfoil {a.name}")
    return 0 if res.feasible else 1
