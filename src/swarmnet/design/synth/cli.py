"""``python -m swarmnet.design synth``: design an optimal airframe for a mission.

    python -m swarmnet.design synth --family conventional --payload 0.3 --endurance 60
    python -m swarmnet.design synth --family all --payload 0.5 --endurance 45 --max-span 1.6
    python -m swarmnet.design synth --mission mission.toml --family flying_wing --write FWS
    python -m swarmnet.design synth --like TWX --write TWX

``--like CODE`` takes the mission from model CODE's latest revision (its ``[mission]``, or the
figures it flies today when it has none) and, unless ``--family`` says otherwise, the family
its layout matches: synthesis redesigns that aircraft from scratch for the same job. ``--mission``
also accepts a model revision file, which carries its mission as a ``[mission]`` table.

``--family all`` optimises every family and ranks them. ``--write CODE`` saves the winner as
the next revision of ``fleet/models/CODE`` (never overwriting a revision). ``--json`` prints
the full result (certificate, verification, TOML) for the app.
"""

from __future__ import annotations

import argparse
import dataclasses
import datetime
import json
import multiprocessing
import os
from concurrent.futures import ProcessPoolExecutor, ThreadPoolExecutor
from pathlib import Path

from ..model import Fleet
from .core import as_codename, emit_stderr, synthesize
from .families import families
from .mission import FAMILIES, MATERIALS, OBJECTIVES, Mission, load_mission
from .report import lines, model_toml, to_json

FLAGS = {  # flag -> Mission field
    "payload": "payload_kg",
    "endurance": "endurance_min",
    "range": "range_km",
    "cruise": "v_cruise_mps",
    "stall": "v_stall_max_mps",
    "max_span": "max_span_m",
    "min_span": "min_span_m",
    "alt": "alt_m",
    "climb": "climb_mps",
    "load_factor": "load_factor",
    "wh_per_kg": "battery_wh_per_kg",
    "avionics_kg": "avionics_kg",
    "avionics_w": "avionics_w",
    "max_mass": "max_mass_kg",
}


def _like(code: str, fleet_dir: Path) -> tuple[Mission, str]:
    """The mission model ``code`` is for, and the family it is laid out like."""
    from .. import requirements

    try:
        m = Fleet.load(fleet_dir).latest(code)
    except KeyError:
        raise SystemExit(f"--like: no model {code!r} in {fleet_dir}") from None
    mission = requirements.mission_of(Path(m.path).read_text()) if m.path else None
    return mission or requirements.from_design(m), requirements.family_of(m)


def main(argv: list[str], default_fleet: Path) -> int:
    ap = argparse.ArgumentParser(
        prog="python -m swarmnet.design synth",
        description=__doc__,
        formatter_class=argparse.RawDescriptionHelpFormatter,
    )
    ap.add_argument("--family", choices=(*FAMILIES, "all"), help="default: all, or the --like model's")
    ap.add_argument("--like", metavar="CODE", help="the mission (and family) of fleet model CODE")
    ap.add_argument("--mission", type=Path, help="TOML file with a [mission] table (flags override it)")
    for flag, fld in FLAGS.items():
        ap.add_argument("--" + flag.replace("_", "-"), type=float, dest=flag, help=f"Mission.{fld}")
    ap.add_argument("--material", choices=MATERIALS)
    ap.add_argument("--objective", choices=OBJECTIVES)
    ap.add_argument("--airfoil", action="append", help="limit the airfoils tried (repeatable)")
    ap.add_argument("--starts", type=int, default=3, help="optimizer starts per airfoil")
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument(
        "--surrogate",
        action="store_true",
        help="start from the learned surrogate's optima and rank airfoils by it (design/learn)",
    )
    ap.add_argument("--no-verify", action="store_true")
    ap.add_argument(
        "--write", metavar="CODE", help="save the best design as the next revision of fleet/models/CODE"
    )
    ap.add_argument("--fleet", type=Path, default=default_fleet)
    ap.add_argument("--json", action="store_true")
    ap.add_argument(
        "--jobs", type=int, default=0, help="worker processes (default: one per core; 1 = no pool)"
    )
    ap.add_argument(
        "--progress", action="store_true", help="stream progress as JSON lines on stderr (for the app)"
    )
    a = ap.parse_args(argv)

    base = load_mission(a.mission) if a.mission else Mission()
    if a.like:
        base, like_family = _like(a.like, a.fleet)
        a.family = a.family or like_family
    a.family = a.family or "all"
    over = {fld: getattr(a, flag) for flag, fld in FLAGS.items() if getattr(a, flag) is not None}
    if a.material:
        over["material"] = a.material
    if a.objective:
        over["objective"] = a.objective
    mission = dataclasses.replace(base, **over)
    if mission.problems():
        raise SystemExit("mission: " + "; ".join(mission.problems()))
    names = list(families(mission.min_span_m, mission.max_span_m)) if a.family == "all" else [a.family]
    progress = emit_stderr if a.progress else None
    jobs = a.jobs or os.cpu_count() or 1
    if jobs == 1:
        results = [
            synthesize(
                mission,
                n,
                a.airfoil,
                a.starts,
                a.seed,
                not a.no_verify,
                progress=progress,
                surrogate=a.surrogate,
            )
            for n in names
        ]
    else:
        # one process pool runs every (family, airfoil) job; each family's driver is a thread
        # that only waits on its airfoils, then certifies and verifies the winner
        with (
            ProcessPoolExecutor(max_workers=jobs, mp_context=multiprocessing.get_context("spawn")) as pool,
            ThreadPoolExecutor(max_workers=len(names)) as drivers,
        ):
            futs = [
                drivers.submit(
                    synthesize,
                    mission,
                    n,
                    a.airfoil,
                    a.starts,
                    a.seed,
                    not a.no_verify,
                    pool,
                    progress,
                    a.surrogate,
                )
                for n in names
            ]
            results = [f.result() for f in futs]
    ranked = sorted(results, key=lambda s: (not s.ok, s.result.objective if s.result else float("inf")))
    best = ranked[0]

    written = None
    if a.write and best.ok:
        fleet = Fleet.load(a.fleet)
        rev = (fleet.latest(a.write).revision + 1) if a.write in fleet.models else 1
        model = as_codename(best, a.write, rev, date=datetime.date.today().isoformat())
        path = a.fleet / "models" / a.write / f"rev-{rev:03d}.toml"
        path.parent.mkdir(parents=True, exist_ok=True)
        header = (
            f"{a.write} rev {rev}: synthesised by `python -m swarmnet.design synth` ({best.family.name}).\n"
            f"Mission: {json.dumps(dataclasses.asdict(mission))}\n"
            "Masses are model estimates: weigh real parts and add a new revision."
        )
        path.write_text(model_toml(model, header, best.mission), encoding="utf-8")
        written = str(path)

    if a.json:
        from ..__main__ import _model_json  # the `show --json` shape, so the app draws it as-is

        out = []
        for s in ranked:
            d = to_json(s)
            d["model"] = _model_json(s.result.model) if s.result and s.result.model else None
            out.append(d)
        print(json.dumps({"ranking": out, "written": written}, default=str))
    else:
        for s in ranked:
            print("\n".join(lines(s)))
            print()
        if len(ranked) > 1:
            unit = {"min_mass": "kg", "min_power": "W", "max_endurance": "min"}[mission.objective]
            print("ranking (" + mission.objective + "):")
            for i, s in enumerate(ranked, 1):
                v = s.result.objective if s.result else float("nan")
                print(f"  {i}. {s.family.name:13} {abs(v):.3f} {unit}" + ("" if s.ok else "  (infeasible)"))
        if written:
            print(f"wrote {written}")
        elif a.write:
            print("nothing written: no feasible design")
    return 0 if best.ok else 1
