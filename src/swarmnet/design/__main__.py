"""Fleet registry and aerodynamics from the command line (the desktop app calls these too).

    python -m swarmnet.design list               # models and units
    python -m swarmnet.design check              # validate fleet/ (exit 1 on an error)
    python -m swarmnet.design show KST           # one model (latest revision, or --rev N)
    python -m swarmnet.design history KST        # revisions and what changed
    python -m swarmnet.design unit KST-01        # a unit and its logbook
    python -m swarmnet.design analyse KST        # vortex-lattice + performance report
    python -m swarmnet.design mesh KST --json     # full 3-D model: parts, edges, markers
    python -m swarmnet.design mesh KST --stl kst.stl   (or --obj / --gltf PATH)
    python -m swarmnet.design synth --family flying_wing --payload 0.5 --endurance 60
                                                 # optimal airframe for a mission (synth --help)

Add ``--json`` for machine-readable output. ``--fleet DIR`` points at another fleet folder.
"""

from __future__ import annotations

import argparse
import dataclasses
import json
import sys
import tomllib
from pathlib import Path

from . import airfoils
from .checks import CORE_NEEDS, check_fleet, check_model, diff_models, extension_requirements
from .model import Fleet, Model, model_from_toml
from .performance import analyse, summary_lines

DEFAULT_FLEET = Path(__file__).resolve().parents[3] / "fleet"


def _model_json(m: Model) -> dict:
    d = dataclasses.asdict(m)
    d.update(
        mass_kg=m.mass_kg,
        cg_x=m.cg_x,
        wing_loading=m.wing_loading if m.type != "multirotor" else None,
        sensors=sorted(m.sensors),
        surfaces=[
            {
                **dataclasses.asdict(s),
                "area": s.area,
                "aspect_ratio": s.aspect_ratio,
                "mac": s.mac,
                "mac_x": s.mac_x,
            }
            for s in m.surfaces
        ],
        mass_items=[dataclasses.asdict(i) for i in m.mass_items],
    )
    reqs = extension_requirements()
    d["extension_needs"] = {e: list(reqs.get(e, ())) for e in m.extensions}
    d["findings"] = [dataclasses.asdict(f) for f in check_model(m)]
    return d


def _mesh(m: Model, a: argparse.Namespace) -> int:
    from . import geometry

    parts = geometry.build(m)
    wrote = []
    for path, data in (
        (a.obj, lambda: geometry.to_obj(parts)),
        (a.gltf, lambda: geometry.to_gltf(parts, m.codename)),
    ):
        if path:
            path.write_text(data())
            wrote.append(str(path))
    if a.stl:
        a.stl.write_bytes(geometry.to_stl(parts))
        wrote.append(str(a.stl))
    if a.json:
        d = geometry.mesh(m)
        if a.analyse:
            try:
                r = analyse(m, a.alt)
                st, p = r["stability"], r["performance"]
                d["markers"]["np"] = [round(st["x_np"], 5), 0.0, 0.0]
                d["analysis"] = {
                    "static_margin": st["static_margin"],
                    "x_np": st["x_np"],
                    "cg_range": st["cg_range"],
                    "v_stall": p["v_stall"],
                    "ld_max": p["ld_max"],
                    "endurance_min": p["endurance_min"],
                    "range_km": p["range_km"],
                    "trim_v": r["trim"]["v"],
                    "warnings": r["warnings"],
                }
            except (ValueError, ZeroDivisionError) as e:
                d["analysis"] = {"error": str(e)}
        d["mass_kg"] = m.mass_kg
        d["findings"] = [dataclasses.asdict(f) for f in check_model(m) if f.level == "error"]
        print(json.dumps(d))
    else:
        st = geometry.mesh(m)["stats"]
        print(
            f"{m.codename} rev {m.revision}: {st['parts']} parts, {st['triangles']} triangles, "
            f"{'closed' if st['closed'] else 'NOT closed'}, wetted {st['wetted_area_m2']:.3f} m2, "
            f"overall {' x '.join(f'{v:.3f}' for v in st['overall_m'])} m"
        )
        for w in wrote:
            print(f"wrote {w}")
    return 0


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(
        prog="python -m swarmnet.design",
        description=__doc__,
        formatter_class=argparse.RawDescriptionHelpFormatter,
    )
    ap.add_argument(
        "command", choices=("list", "check", "show", "history", "unit", "analyse", "airfoils", "mesh")
    )
    ap.add_argument("name", nargs="?", help="model code name or unit tail number")
    ap.add_argument("--rev", type=int, help="model revision (default: latest)")
    ap.add_argument("--alt", type=float, default=0.0, help="altitude for the analysis, m")
    ap.add_argument("--fleet", type=Path, default=DEFAULT_FLEET)
    ap.add_argument("--json", action="store_true")
    ap.add_argument("--stdin", action="store_true", help="read the model (revision-file TOML) from stdin")
    ap.add_argument("--obj", type=Path, help="mesh: write a Wavefront OBJ")
    ap.add_argument("--stl", type=Path, help="mesh: write a binary STL (millimetres)")
    ap.add_argument("--gltf", type=Path, help="mesh: write a glTF 2.0 file (.gltf, buffer embedded)")
    ap.add_argument("--analyse", action="store_true", help="mesh: add the neutral point and key numbers")
    argv = sys.argv[1:] if argv is None else argv
    if argv and argv[0] == "synth":
        from .synth.cli import main as synth_main

        return synth_main(argv[1:], DEFAULT_FLEET)
    a = ap.parse_args(argv)
    fleet = Fleet.load(a.fleet)

    def out(obj, text_lines: list[str]) -> None:
        print(json.dumps(obj, default=str) if a.json else "\n".join(text_lines))

    def pick() -> Model:
        if a.stdin:
            try:
                return model_from_toml(sys.stdin.read())
            except (ValueError, tomllib.TOMLDecodeError) as e:
                raise SystemExit(f"model: {e}") from None
        if not a.name or a.name not in fleet.models:
            raise SystemExit(f"unknown model {a.name!r}; known: {', '.join(sorted(fleet.models)) or 'none'}")
        m = fleet.revision(a.name, a.rev) if a.rev else fleet.latest(a.name)
        if m is None:
            raise SystemExit(f"{a.name} has no revision {a.rev}")
        return m

    if a.command == "list":
        models = [
            {
                "codename": c,
                "name": revs[-1].name,
                "type": revs[-1].type,
                "revisions": len(revs),
                "latest": revs[-1].revision,
                "mass_kg": revs[-1].mass_kg,
                "span_m": revs[-1].wing.span if revs[-1].type != "multirotor" else None,
                "units": [u.tail for u in fleet.units if u.model == c],
            }
            for c, revs in sorted(fleet.models.items())
        ]
        units = [
            {
                "tail": u.tail,
                "name": u.name,
                "model": u.model,
                "revision": u.revision,
                "node_id": u.node_id,
                "status": u.status,
                "flight_hours": u.flight_hours,
                "log_entries": len(u.log),
            }
            for u in fleet.units
        ]
        findings = check_fleet(fleet)
        out(
            {
                "fleet": str(fleet.root),
                "models": models,
                "units": units,
                "errors": sum(f.level == "error" for f in findings),
                "warnings": sum(f.level == "warning" for f in findings),
                "core_needs": {k: list(v) for k, v in CORE_NEEDS.items()},
                "extensions": {k: list(v) for k, v in extension_requirements().items()},
                "airfoils": sorted(airfoils.AIRFOILS),
            },
            [
                f"{m['codename']:8} {m['name']:28} {m['type']:12} rev {m['latest']}  {m['mass_kg']:.2f} kg"
                for m in models
            ]
            + [""]
            + [
                f"{u['tail']:10} {u['model']:8} rev {u['revision']}  node {u['node_id']}  {u['status']}"
                for u in units
            ],
        )
        return 0
    if a.command == "check":
        findings = check_fleet(fleet)
        out(
            [dataclasses.asdict(f) for f in findings],
            [f"{f.level.upper():8} {f.where:14} {f.text}" for f in findings] or ["fleet OK"],
        )
        return 1 if any(f.level == "error" for f in findings) else 0
    if a.command == "mesh":
        return _mesh(pick(), a)
    if a.command == "show":
        m = pick()
        d = _model_json(m)
        out(
            d,
            [f"{m.name} ({m.codename} rev {m.revision}), {m.type}, {m.mass_kg:.2f} kg, CG x={m.cg_x:.3f} m"]
            + [f"  {f['level']}: {f['text']}" for f in d["findings"]],
        )
        return 0
    if a.command == "history":
        if a.name not in fleet.models:
            raise SystemExit(f"unknown model {a.name!r}")
        revs = fleet.models[a.name]
        items = [
            {
                "revision": m.revision,
                "date": m.date,
                "notes": m.notes,
                "mass_kg": m.mass_kg,
                "span_m": m.wing.span if m.type != "multirotor" else None,
                "changes": diff_models(revs[i - 1], m) if i else ["first revision"],
            }
            for i, m in enumerate(revs)
        ]
        out(
            items,
            [
                f"rev {i['revision']} {i['date']}: {i['notes']}\n    " + "\n    ".join(i["changes"])
                for i in items
            ],
        )
        return 0
    if a.command == "unit":
        u = next((u for u in fleet.units if u.tail == a.name), None)
        if u is None:
            raise SystemExit(f"unknown unit {a.name!r}")
        d = dataclasses.asdict(u)
        d["flight_hours"] = u.flight_hours
        out(
            d,
            [f"{u.tail} ({u.model} rev {u.revision}), node {u.node_id}, {u.status}, {u.flight_hours:.1f} h"]
            + [f"  {e.date}  {e.kind:10} {e.text}" for e in u.log],
        )
        return 0
    if a.command == "airfoils":
        out(
            {k: dataclasses.asdict(v) for k, v in airfoils.AIRFOILS.items()},
            [
                f"{k:12} a0 {v.alpha0_deg:+.1f}  clmax {v.cl_max:.2f}  cm0 {v.cm0:+.3f}  {v.note}"
                for k, v in airfoils.AIRFOILS.items()
            ],
        )
        return 0
    m = pick()  # analyse
    if m.type == "multirotor":
        raise SystemExit("aerodynamic analysis is for winged models")
    report = analyse(m, a.alt)
    out(report, summary_lines(report))
    return 0


if __name__ == "__main__":
    sys.exit(main())
