"""Fleet registry and aerodynamics from the command line (the desktop app calls these too).

    python -m swarmnet.design list               # models and units
    python -m swarmnet.design check              # validate fleet/ (exit 1 on an error)
    python -m swarmnet.design show KST           # one model (latest revision, or --rev N)
    python -m swarmnet.design history KST        # revisions and what changed
    python -m swarmnet.design unit KST-01        # a unit and its logbook
    python -m swarmnet.design analyse KST        # vortex-lattice + performance report
    python -m swarmnet.design mesh KST --json     # full 3-D model: parts, edges, markers
    python -m swarmnet.design mesh KST --stl kst.stl   (or --obj / --gltf PATH)
    python -m swarmnet.design dat s1223.dat --scale 200 --out curves/
                                                 # airfoil .dat -> <name>_top.txt + <name>_bottom.txt
                                                 # (SolidWorks "Curve Through XYZ Points")
    python -m swarmnet.design fly FWX --maneuver aileron-doublet --turbulence light
                                                 # 6-DOF nonlinear flight from trim (sixdof.py)
    python -m swarmnet.design flighttest FWX     # envelope, modes, handling qualities, manoeuvres
    python -m swarmnet.design configure STX --add vtail   (--remove N, --vh X --vv Y, --margin PCT)
                                                 # change the configuration: surfaces, tail sizes
    python -m swarmnet.design tune STX --objective endurance   (--vary span,chord,stab,battery)
                                                 # optimise the design on the bench (tune.py)
    python -m swarmnet.design loads STX --load-factor 4.4  # wing loads and the spar's margin
    python -m swarmnet.design mission STX --set payload=0.2 --set endurance=60
                                                 # the requirements it is for, met or missed
    python -m swarmnet.design gear STX --layout tricycle
                                                 # lay out landing gear (or check the one it has)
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

from . import airfoils, sixdof
from .checks import CORE_NEEDS, check_fleet, check_model, diff_models, extension_requirements
from .model import Fleet, Model, model_from_toml, prop_discs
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
        # the props where the analyses put them (stated or worked out)
        discs=[dataclasses.asdict(p) for p in prop_discs(m)],
    )
    reqs = extension_requirements()
    d["extension_needs"] = {e: list(reqs.get(e, ())) for e in m.extensions}
    d["findings"] = [dataclasses.asdict(f) for f in check_model(m)]
    return d


def _gear(a: argparse.Namespace, fleet: Fleet, out) -> int:
    """Check a model's landing gear, or (``--layout``) lay out a new one: the checks of the
    result and, with ``--json``, the revision text with its ``[[gear]]`` replaced."""
    from . import gear

    text = _source(a, fleet)
    try:
        m = model_from_toml(text)
    except (ValueError, tomllib.TOMLDecodeError) as e:
        raise SystemExit(f"model: {e}") from None
    d: dict = {"layout": a.layout}
    if a.layout:
        try:
            g = () if a.layout == "none" else gear.layout(m, a.layout)
        except ValueError as e:
            raise SystemExit(str(e)) from None
        text = gear.replace_gear(text, g)
        m = dataclasses.replace(m, gear=g)
        d["toml"] = text
    c = gear.checks(m)
    d["gear"] = [dataclasses.asdict(g) for g in m.gear]
    d["checks"] = c
    lines = [f"{m.codename} rev {m.revision} landing gear" + (f" (laid out: {a.layout})" if a.layout else "")]
    lines += gear.summary_lines(c)
    d["lines"] = lines[:]
    if a.layout and m.gear:
        lines += ["", gear.gear_toml(m.gear)]
    out(d, lines)
    return 0


def _source(a: argparse.Namespace, fleet: Fleet) -> str:
    """The revision text: stdin, or the fleet's file for NAME (--rev)."""
    if a.stdin:
        return sys.stdin.read()
    if not a.name or a.name not in fleet.models:
        raise SystemExit(f"unknown model {a.name!r}")
    found = fleet.revision(a.name, a.rev) if a.rev else fleet.latest(a.name)
    if found is None:
        raise SystemExit(f"{a.name} has no revision {a.rev}")
    return Path(found.path).read_text()


def _configure(a: argparse.Namespace, fleet: Fleet, out) -> int:
    """Add or remove a surface, or size the tails (``configure.py``); with none of those, the
    tail volumes. ``--json`` has the new revision text as ``toml``."""
    from . import configure

    text = _source(a, fleet)
    notes: list[str] = []
    try:
        if a.remove is not None:
            text, n = configure.remove(text, a.remove - 1)
            notes += n
        if a.add:
            text, n = configure.add(text, a.add)
            notes += n
        if a.margin is not None or a.vh is not None or a.vv is not None:
            text, n = configure.size_tails(
                text, v_h=a.vh, v_v=a.vv, static_margin=None if a.margin is None else a.margin / 100
            )
            notes += n
        m = model_from_toml(text)
    except (ValueError, tomllib.TOMLDecodeError) as e:
        raise SystemExit(f"configure: {e}") from None
    vol = configure.volumes(m)
    changed = bool(notes)
    lines = [f"{m.codename} rev {m.revision}" + (" (changed, unsaved)" if changed else "")]
    lines += [f"  {n}" for n in notes]
    lines.append(
        f"  tail volumes: horizontal {vol['v_h']:.3f} (textbook {configure.V_H}), "
        f"vertical {vol['v_v']:.3f} ({configure.V_V})" + (f", canard {vol['v_c']:.3f}" if vol["v_c"] else "")
    )
    d = {"volumes": vol, "notes": notes, "lines": lines, "surfaces": [s.name for s in m.surfaces]}
    if changed:
        d["toml"] = text
    out(d, lines)
    return 0


def _loads(m: Model, a: argparse.Namespace, out) -> int:
    """Wing loads and the spar's margin (``loads.py``); ``--json`` has the governing case's
    spanwise rows."""
    from . import loads

    try:
        d = loads.analyse(m, a.load_factor, a.cruise, a.alt, material=a.skin, v_max=a.v_max)
    except ValueError as e:
        raise SystemExit(f"loads: {e}") from None
    lines = loads.lines(d, m)
    out(d | {"lines": lines}, lines)
    return 0


def _loads_summary(m: Model, text: str | None, perf: dict, alt_m: float) -> dict | None:
    """The spar's margin for the bench: at the mission's load factor and cruise speed if the
    text has a ``[mission]``, else at the 3D model's sizing load factor."""
    from . import geometry, loads, requirements

    if m.type == "multirotor":
        return None
    try:
        mission = requirements.mission_of(text) if text else None
    except (ValueError, tomllib.TOMLDecodeError):
        mission = None
    n = mission.load_factor if mission else geometry.LOAD_FACTOR
    cruise = (mission.v_cruise_mps if mission else 0.0) or perf.get("v_best_range")
    try:
        d = loads.analyse(
            m,
            n,
            cruise,
            alt_m,
            material=mission.material if mission else "printed",
            v_max=perf.get("v_max_level"),
        )
    except ValueError:
        return None
    ae = d["aeroelastic"]
    if d["spar"] is None:
        return None
    return {
        "n_limit": n,
        "margin": d["margin"],
        "n_allowable": d["n_allowable"],
        "governing": d["governing"],
        "root_moment_nm": d["cases"][0]["root_moment_nm"],
        "elliptic_root_moment_nm": d["elliptic_root_moment_nm"],
        "tip_deflection_limit_m": d["tip_deflection_limit_m"],
        "tip_twist_limit_deg": d["cases"][0]["tip_twist_deg"],  # elastic, in the pull-up
        "semi_span_m": m.wing.semi_span,
        "material": ae["material"],
        "v_divergence": ae["v_divergence"],
        "v_reversal": ae["v_reversal"],
        "v_flutter": ae["v_flutter"],
        "flutter_hz": ae["omega_flutter"] / 6.283185307179586 if ae["omega_flutter"] else None,
        "v_clear": ae["v_clear"],
        "aeroelastic_ok": ae["ok"],
        "tip_twist_deg": ae["tip_twist_deg"],
        "aileron_effectiveness": ae["aileron_effectiveness"],
    }


def _mission_rows(m: Model, text: str | None, report: dict | None = None) -> list | None:
    """The requirements of the text's ``[mission]`` against ``m``, or None without one."""
    from . import requirements

    if not text:
        return None
    try:
        mission = requirements.mission_of(text)
    except (ValueError, tomllib.TOMLDecodeError):
        return None
    if mission is None:
        return None
    if report is not None and not report["performance"].get("trimmed"):
        report = None  # the requirements are judged on the trimmed polar
    return requirements.check(m, mission, report)


def _mission(a: argparse.Namespace, fleet: Fleet, out) -> int:
    """The design against its ``[mission]``; ``--set FIELD=VALUE`` (synth's flag names or the
    Mission fields) edits the mission, ``--clear`` removes it: ``--json`` then has ``toml``."""
    from . import requirements
    from .synth.cli import FLAGS
    from .synth.mission import Mission

    text = _source(a, fleet)
    try:
        m = model_from_toml(text)
        mission = requirements.mission_of(text)
        changed = False
        if a.clear:
            text, mission, changed = requirements.set_mission(text, None), None, True
        if a.from_design:
            mission, changed = requirements.from_design(m), True
            text = requirements.set_mission(text, mission)
        if a.set:
            fields = {f.name: f.type for f in dataclasses.fields(Mission)}
            vals = dataclasses.asdict(mission or Mission())
            for item in a.set:
                key, eq, value = item.partition("=")
                key = FLAGS.get(key.strip().replace("-", "_"), key.strip())
                if not eq or key not in fields:
                    raise ValueError(f"--set {item!r}: use FIELD=VALUE with FIELD one of {', '.join(fields)}")
                vals[key] = value.strip() if key in ("material", "objective") else float(value)
            mission = Mission(**vals)
            problems = mission.problems()
            if problems:
                raise ValueError("; ".join(problems))
            text, changed = requirements.set_mission(text, mission), True
    except (ValueError, tomllib.TOMLDecodeError) as e:
        raise SystemExit(f"mission: {e}") from None
    head = f"{m.codename} rev {m.revision}" + (" (mission changed, unsaved)" if changed else "")
    if mission is None:
        lines = [head, "  no [mission]: set one with --set payload=0.3 endurance=60 ..."]
        d = {"mission": None, "requirements": [], "lines": lines}
    else:
        rows = requirements.check(m, mission)
        lines = [head] + requirements.lines(rows)
        d = {"mission": dataclasses.asdict(mission), "requirements": rows, "lines": lines}
    d["family"] = requirements.family_of(m)  # the synthesis family it is laid out like
    if changed:
        d["toml"] = text
        d["notes"] = [lines[-1].strip()] if mission is not None else ["mission removed"]
    out(d, lines)
    return 0


def _tune(a: argparse.Namespace, fleet: Fleet, out) -> int:
    """Optimise the design for one figure (``tune.py``). ``--json`` has the tuned revision
    text as ``toml`` when it found a better design."""
    from . import tune

    text = _source(a, fleet)
    try:
        model = model_from_toml(text)
        t = tune.tune(
            text,
            a.objective,
            which=tuple(v.strip() for v in a.vary.split(",") if v.strip()),
            margin=(a.band[0] / 100, a.band[1] / 100),
            max_stall=a.max_stall,
            max_span=a.max_span,
        )
    except (ValueError, tomllib.TOMLDecodeError) as e:
        raise SystemExit(f"tune: {e}") from None
    lines = [f"{model.codename} rev {model.revision}" + (" (tuned, unsaved)" if t.feasible else "")]
    lines += tune.lines(t, model)
    labels = {v.name: v.label for v in tune.variables(model)}
    d = {
        "objective": t.objective,
        "feasible": t.feasible,
        "before": t.before,
        "after": t.after,
        "values": {k: {"label": labels.get(k, k), "before": b, "after": c} for k, (b, c) in t.values.items()},
        "certificate": t.certificate.verdict if t.certificate else None,
        "evaluations": t.evaluations,
        "seconds": t.seconds,
        "notes": t.notes,
        "lines": lines,
    }
    if t.feasible:
        d["toml"] = t.text
    out(d, lines)
    return 0


def _mesh(m: Model, a: argparse.Namespace, text: str | None = None) -> int:
    from . import geometry

    parts = geometry.build(m)
    harness = None
    if a.harness:
        from . import harness3d

        try:
            extra, harness = harness3d.harness_parts(m)
        except Exception as e:  # the airframe must still mesh when the electrical design cannot be made
            extra, harness = [], {"error": f"{type(e).__name__}: {e}"}
        parts = parts + extra
    wrote = []
    for path, data in (
        (a.obj, lambda: geometry.to_obj(parts)),
        (a.gltf, lambda: geometry.to_gltf(parts, m.codename)),
    ):
        if path:
            path.write_text(data(), encoding="utf-8")
            wrote.append(str(path))
    if a.stl:
        a.stl.write_bytes(geometry.to_stl(parts))
        wrote.append(str(a.stl))
    if a.json:
        from . import actuate

        d = geometry.mesh(m)
        d["actions"] = actuate.actions(m, [p for p in parts if p.group != "harness"])
        if harness is not None:
            d["parts"] += [p.to_json() for p in extra]
            d["harness"] = harness
        if a.analyse:
            try:
                r = analyse(m, a.alt, trimmed=not a.untrimmed)
                st, p = r["stability"], r["performance"]
                d["markers"]["np"] = [round(st["x_np"], 5), 0.0, 0.0]
                d["analysis"] = {
                    "static_margin": st["static_margin"],
                    "x_np": st["x_np"],
                    "cn_beta": st["cn_beta"],
                    "cg_range": st["cg_range"],
                    "v_stall": p["v_stall"],
                    "ld_max": p["ld_max"],
                    "endurance_min": p["endurance_min"],
                    "range_km": p["range_km"],
                    "trim_v": r["trim"]["v"],
                    "elevator_loiter_deg": p.get("elevator_loiter_deg"),
                    "mission": _mission_rows(m, text, r),
                    "warnings": r["warnings"],
                }
                d["analysis"]["loads"] = _loads_summary(m, text, p, a.alt)
                from .configure import volumes

                d["analysis"]["volumes"] = volumes(m)
                if m.gear:
                    from . import gear

                    d["analysis"]["gear"] = gear.checks(m)
                    d["analysis"]["gear_cda_m2"] = m.gear_cda_m2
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


def _balance_mesh(a: argparse.Namespace) -> int:
    """Balance an uploaded STL/OBJ: printed shell (or solid) plus point masses."""
    from . import mesh_balance as mb

    points = []
    for spec in a.point:
        name, _, rest = spec.rpartition("=")
        kg, _, where = rest.partition("@")
        xyz = [float(v) for v in where.split(",")] if where else [0.0]
        xyz += [0.0] * (3 - len(xyz))
        points.append(mb.PointMass(name, float(kg), xyz[0], xyz[1], xyz[2], movable=True))
    d = mb.balance_mesh(
        a.mesh,
        shell_mm=a.shell_mm,
        infill=a.infill,
        material=a.material,
        mode="solid" if a.solid else "shell",
        points=points,
        target_x_m=a.target_x,
    )
    if a.json:
        # the triangles too, in the shape `mesh --json` gives parts, so the app can draw the silhouette
        tris = mb.load_mesh(a.mesh).triangles
        step = max(1, len(tris) // 40000)
        verts = [round(c, 5) for t in tris[::step] for p in t for c in p]
        d["parts"] = [
            {
                "name": a.mesh.name,
                "group": "body",
                "kind": "mesh",
                "vertices": verts,
                "indices": list(range(len(verts) // 3)),
            }
        ]
        print(json.dumps(d, default=str))
    else:
        cg = d["cg_m"]
        where = ", ".join(f"{c * 1000:.1f}" for c in cg)
        print(f"{a.mesh.name}: {d['mass_kg']:.3f} kg, CG ({where}) mm")
        for f in d.get("fixes", []):
            print(f"  fix: {f.get('text', f)}")
        for w in d.get("warnings", []):
            print(f"  warning: {w}")
    return 0


def _dat(a: argparse.Namespace) -> int:
    """Split an airfoil .dat into top and bottom curve files for SolidWorks."""
    from . import airfoil_dat

    if not a.name:
        raise SystemExit("dat: give the .dat file, e.g. python -m swarmnet.design dat s1223.dat --scale 200")
    src = Path(a.name)
    try:
        prof = airfoil_dat.read_dat(src)
        scaled = prof.scaled(a.scale)
        out_dir = a.out or src.parent
        stem = airfoil_dat.safe_filename(prof.name)
        top, bottom = out_dir / f"{stem}_top.txt", out_dir / f"{stem}_bottom.txt"
        if not a.dry_run:
            top, bottom = airfoil_dat.export_curves(prof, out_dir, a.scale, a.decimals)
    except (OSError, ValueError) as e:
        raise SystemExit(f"dat: {e}") from None
    info = {
        "name": prof.name,
        "scale": a.scale,
        "chord": scaled.chord,
        "thickness": prof.thickness,
        "written": not a.dry_run,
        "top": {"file": str(top), "points": [list(p) for p in scaled.top]},
        "bottom": {"file": str(bottom), "points": [list(p) for p in scaled.bottom]},
    }
    if a.json:
        print(json.dumps(info))
    else:
        verb = "would write" if a.dry_run else "->"
        print(f"{prof.name}: chord {info['chord']:g}, thickness {prof.thickness:.1%} (scale {a.scale:g})")
        print(f"  top    {len(prof.top):3} points {verb} {top}")
        print(f"  bottom {len(prof.bottom):3} points {verb} {bottom}")
    return 0


def _inputs(a: argparse.Namespace) -> list[sixdof.Input]:
    inputs: list[sixdof.Input] = []
    for name in (x.strip() for x in a.maneuver.split(",") if x.strip()):
        if name not in sixdof.MANEUVERS:
            raise SystemExit(f"unknown manoeuvre {name!r}; known: {', '.join(sixdof.MANEUVERS)}")
        inputs += sixdof.MANEUVERS[name]
    for spec in a.input:
        parts = spec.split(":")
        if len(parts) < 3 or parts[0] not in (*sixdof.CHANNEL_INDEX, "throttle"):
            raise SystemExit(f"--input {spec!r}: CHANNEL:KIND:AMP[:T0[:WIDTH]]")
        try:
            nums = [float(x) for x in parts[2:]]
        except ValueError:
            raise SystemExit(f"--input {spec!r}: numbers expected after the kind") from None
        inputs.append(sixdof.Input(parts[0], parts[1], *nums))
        if parts[1] not in ("step", "pulse", "doublet"):
            raise SystemExit(f"--input {spec!r}: kind is step, pulse or doublet")
    return inputs


def _fly(a: argparse.Namespace, m: Model, out) -> int:
    if m.type == "multirotor":
        raise SystemExit("six-degree-of-freedom flight is for winged models")
    if a.turbulence not in sixdof.TURBULENCE_W20:
        raise SystemExit(f"--turbulence is one of {', '.join(sixdof.TURBULENCE_W20)}")
    if a.command == "flighttest":
        card = sixdof.flight_test(m, a.alt, a.speed, a.turbulence if a.turbulence != "none" else "moderate")
        card["lines"] = sixdof.card_lines(card)
        out(card, card["lines"])
        return 0
    am = sixdof.aero_model(m, a.alt)
    names = [x.strip() for x in a.maneuver.split(",")]
    glide = "landing" in names
    takeoff = "takeoff" in names
    if takeoff and not am.wheels:
        raise SystemExit(
            f"{m.codename} rev {m.revision} has no landing gear ([[gear]]): it cannot take off a runway"
        )
    spin = any("spin" in x for x in names)  # a spin loses some 20 m a second
    height = a.height if a.height is not None else sixdof.GLIDE_START_M if glide else 800.0 if spin else 150.0
    if a.duration is None:
        a.duration = sixdof.DEVELOPED_RUN_S if "developed-spin" in names else 40.0 if takeoff else 20.0
    res = sixdof.simulate(
        am,
        a.speed,
        a.duration,
        _inputs(a),
        alt_m=height,
        glide=glide,
        turbulence=a.turbulence,
        seed=a.seed,
        flap_deg=a.flap,
        autopilot=a.autopilot,
        log_every=a.every,
        land=glide,
        takeoff=takeoff,
    )
    d = res.to_dict()
    d["model"] = f"{m.codename} rev {m.revision}"
    t, sm = res.trim, res.summary()
    lines = [
        f"{m.codename} rev {m.revision}: {a.maneuver}, {a.duration:.0f} s, turbulence {a.turbulence}"
        + (
            ", the take-off pilot"
            if takeoff
            else ", the landing pilot"
            if glide and am.wheels
            else ", attitude hold"
            if a.autopilot
            else ", hands off"
        ),
        f"  trim  {t.v:.1f} m/s  alpha {t.alpha_deg:+.2f} deg  elevator {t.elevator_deg:+.2f} deg"
        f"  throttle {t.throttle:.0%}  path {t.gamma_deg:+.1f} deg" + (f"  ({t.note})" if t.note else ""),
        f"  speed {sm['min_v']:.1f}-{sm['max_v']:.1f} m/s   alpha max {sm['max_alpha_deg']:.1f} deg"
        f"   load {sm['min_nz_g']:+.2f}..{sm['max_nz_g']:+.2f} g   bank max {sm['max_bank_deg']:.0f} deg",
        f"  height change {sm['alt_change_m']:+.1f} m   stalled {sm['stalled_s']:.1f} s",
        *[f"  {e}" for e in res.events],
    ]
    td = res.touchdown
    if td:
        lines.append(
            f"  touchdown on the {' and '.join(td['first'])}: {td['airspeed']:.1f} m/s, sinking "
            f"{td['sink_mps']:.2f} m/s, pitch {td['pitch_deg']:+.1f} deg, bank {td['bank_deg']:+.1f} deg"
        )
        lines.append(
            f"  {'roll-out' if am.wheels else 'belly landing'}: peak {td['peak_g']:.1f} g, "
            f"{'rolled' if am.wheels else 'slid'} {td['slide_m']:.1f} m, heading "
            f"{td['heading_change_deg']:+.0f} deg"
            + (", PROP STRIKE" if td["prop_strike"] else "")
            + (", at rest" if td["at_rest"] else ", still moving")
            + (f", ended {td['final_bank_deg']:+.0f} deg bank" if abs(td["final_bank_deg"]) > 30 else "")
        )
    to = res.takeoff
    if to:
        lines += sixdof.takeoff_lines(to)
    d["lines"] = lines
    out(d, lines)
    return 0


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(
        prog="python -m swarmnet.design",
        description=__doc__,
        formatter_class=argparse.RawDescriptionHelpFormatter,
    )
    ap.add_argument(
        "command",
        choices=(
            "list",
            "check",
            "show",
            "history",
            "unit",
            "analyse",
            "airfoils",
            "mesh",
            "balance",
            "actuate",
            "dat",
            "fly",
            "flighttest",
            "gear",
            "configure",
            "tune",
            "mission",
            "loads",
        ),
    )
    ap.add_argument("name", nargs="?", help="model code name, unit tail number, or (dat) the .dat file")
    ap.add_argument("--rev", type=int, help="model revision (default: latest)")
    ap.add_argument("--alt", type=float, default=0.0, help="altitude for the analysis, m")
    ap.add_argument("--fleet", type=Path, default=DEFAULT_FLEET)
    ap.add_argument(
        "--untrimmed",
        action="store_true",
        help="analyse/mesh --analyse: the power curve at the stab's set incidence, not trimmed",
    )
    ap.add_argument("--json", action="store_true")
    ap.add_argument("--stdin", action="store_true", help="read the model (revision-file TOML) from stdin")
    ap.add_argument("--obj", type=Path, help="mesh: write a Wavefront OBJ")
    ap.add_argument("--stl", type=Path, help="mesh: write a binary STL (millimetres)")
    ap.add_argument("--gltf", type=Path, help="mesh: write a glTF 2.0 file (.gltf, buffer embedded)")
    ap.add_argument("--analyse", action="store_true", help="mesh: add the neutral point and key numbers")
    ap.add_argument("--target", type=float, default=0.10, help="balance: static margin to aim for")
    ap.add_argument("--mesh", type=Path, help="balance: an uploaded STL or OBJ instead of a model")
    ap.add_argument("--harness", action="store_true", help="mesh: add the wiring harness and boards")
    ap.add_argument("--material", default="pla", help="balance --mesh: airframe material")
    ap.add_argument("--shell-mm", type=float, default=0.8, help="balance --mesh: wall thickness, mm")
    ap.add_argument("--infill", type=float, default=0.08, help="balance --mesh: infill fraction")
    ap.add_argument("--solid", action="store_true", help="balance --mesh: solid body, not a printed shell")
    ap.add_argument(
        "--point",
        action="append",
        default=[],
        metavar="NAME=KG@X[,Y,Z]",
        help="balance --mesh: a point mass, m",
    )
    ap.add_argument("--action", help="actuate: one action (default: all)")
    ap.add_argument(
        "--scale", type=float, default=1.0, help="dat: multiply the coordinates (chord 200 mm: 200)"
    )
    ap.add_argument("--out", type=Path, help="dat: folder for the curve files (default: next to the .dat)")
    ap.add_argument("--decimals", type=int, default=6, help="dat: digits after the decimal point")
    ap.add_argument("--dry-run", action="store_true", help="dat: read and split only, write no files")
    ap.add_argument("--target-x", type=float, help="balance --mesh: CG to aim for, m from the datum")
    ap.add_argument(
        "--move", action="append", default=[], metavar="ITEM=X", help="balance: what-if position, m"
    )
    ap.add_argument("--speed", type=float, help="fly/flighttest: airspeed, m/s (default: trim speed)")
    ap.add_argument(
        "--maneuver",
        default="elevator-doublet",
        help="fly: " + ", ".join(sixdof.MANEUVERS) + " (comma-separated)",
    )
    ap.add_argument(
        "--input",
        action="append",
        default=[],
        metavar="CH:KIND:AMP[:T0[:WIDTH]]",
        help="fly: extra input, e.g. aileron:step:5:2 (degrees; throttle as a fraction)",
    )
    ap.add_argument(
        "--duration", type=float, help="fly: seconds (default 20; developed-spin: hold, recovery and 10 s)"
    )
    ap.add_argument(
        "--height",
        type=float,
        help="fly: CG height above the ground, m (default 150; landing: 8); below a span or two "
        "ground effect acts",
    )
    ap.add_argument(
        "--turbulence", default="none", help="fly/flighttest: " + ", ".join(sixdof.TURBULENCE_W20)
    )
    ap.add_argument("--seed", type=int, default=1, help="fly: turbulence seed")
    ap.add_argument("--autopilot", action="store_true", help="fly: attitude hold on")
    ap.add_argument("--flap", type=float, default=0.0, help="fly: flap deflection, degrees")
    ap.add_argument("--every", type=float, default=0.05, help="fly --json: log interval, s")
    ap.add_argument(
        "--add", help="configure: add a surface: htail, fin, vtail (replaces stab and fin), canard, winglets"
    )
    ap.add_argument("--remove", type=int, help="configure: remove surface number N (1 = the first)")
    ap.add_argument("--vh", type=float, help="configure: size the stab to this tail volume")
    ap.add_argument("--vv", type=float, help="configure: size the fins to this tail volume")
    ap.add_argument(
        "--margin", type=float, help="configure: size the stab for this static margin, %% of the MAC"
    )
    ap.add_argument(
        "--objective", default="endurance", help="tune: endurance, range, glide (best L/D) or stall"
    )
    ap.add_argument("--vary", default="span,chord,stab,battery", help="tune: the variables, comma-separated")
    ap.add_argument(
        "--band",
        type=float,
        nargs=2,
        default=(5.0, 15.0),
        metavar=("LO", "HI"),
        help="tune: static margin, %%",
    )
    ap.add_argument("--max-stall", type=float, help="tune: stall speed limit, m/s (default: today's)")
    ap.add_argument("--max-span", type=float, help="tune: span limit, m")
    ap.add_argument(
        "--set",
        action="append",
        default=[],
        metavar="FIELD=VALUE",
        help="mission: set a requirement (repeat)",
    )
    ap.add_argument("--clear", action="store_true", help="mission: remove the [mission]")
    ap.add_argument("--load-factor", type=float, default=4.0, help="loads: limit load factor, g")
    ap.add_argument("--cruise", type=float, help="loads: cruise speed V_C, m/s (default V_A)")
    ap.add_argument(
        "--skin", default="printed", choices=("printed", "composite", "foam"), help="loads: the wing's skin"
    )
    ap.add_argument("--v-max", type=float, help="loads: top speed, m/s, for the dive speed to clear")
    ap.add_argument(
        "--from-design", action="store_true", help="mission: hold the design to what it does today"
    )
    ap.add_argument(
        "--layout",
        choices=("tricycle", "taildragger", "none"),
        help="gear: lay out a new landing gear (none: remove it); without, check the gear it has",
    )
    argv = sys.argv[1:] if argv is None else argv
    if argv and argv[0] == "synth":
        from .synth.cli import main as synth_main

        return synth_main(argv[1:], DEFAULT_FLEET)
    if argv and argv[0] == "foil":
        from .airfoil_cli import main as foil_main

        return foil_main(argv[1:])
    if argv and argv[0] == "learn":
        from .learn.cli import main as learn_main

        return learn_main(argv[1:])
    a = ap.parse_args(argv)
    if a.command == "dat":
        return _dat(a)
    fleet = Fleet.load(a.fleet)

    def out(obj, text_lines: list[str]) -> None:
        print(json.dumps(obj, default=str) if a.json else "\n".join(text_lines))

    picked: dict[str, str] = {}  # the revision text pick() read from stdin

    def pick() -> Model:
        if a.stdin:
            try:
                picked["text"] = sys.stdin.read()
                return model_from_toml(picked["text"])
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
        m = pick()
        text = picked.get("text")
        if text is None and m.path:
            text = Path(m.path).read_text()
        return _mesh(m, a, text)
    if a.command == "actuate":
        from . import actuate

        acts = actuate.actions(pick())
        if a.action:
            if a.action not in acts:
                raise SystemExit(f"unknown action {a.action!r}; known: {', '.join(acts)}")
            acts = {a.action: acts[a.action]}
        lines = []
        for name, act in acts.items():
            moving = [f"{k} {v:+.0f} deg" for k, v in act["surfaces"].items() if v]
            moving += [f"{k} {v:.0%}" for k, v in act["motors"].items() if v]
            lines.append(f"{name:<11} {', '.join(moving) or 'everything neutral'}")
        out(acts, lines)
        return 0
    if a.command == "balance" and a.mesh:
        return _balance_mesh(a)
    if a.command == "balance":
        from . import balance as bal

        m = pick()
        moves = {}
        for mv in a.move:
            name, _, x = mv.rpartition("=")
            moves[name] = float(x)
        if moves:
            m = bal.with_positions(m, moves)
        b = bal.balance(m, a.target)
        out(b, bal.summary_lines(b))
        return 0
    if a.command == "gear":
        return _gear(a, fleet, out)
    if a.command == "configure":
        return _configure(a, fleet, out)
    if a.command == "tune":
        return _tune(a, fleet, out)
    if a.command == "loads":
        return _loads(pick(), a, out)
    if a.command == "mission":
        return _mission(a, fleet, out)
    if a.command == "show":
        m = pick()
        d = _model_json(m)
        text = picked.get("text") or (Path(m.path).read_text() if m.path else "")
        try:
            from .requirements import mission_of

            mission = mission_of(text) if text else None
        except (ValueError, tomllib.TOMLDecodeError):
            mission = None
        d["mission"] = dataclasses.asdict(mission) if mission else None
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
    if a.command in ("fly", "flighttest"):
        return _fly(a, pick(), out)
    m = pick()  # analyse
    if m.type == "multirotor":
        raise SystemExit("aerodynamic analysis is for winged models")
    report = analyse(m, a.alt, trimmed=not a.untrimmed)
    out(report, summary_lines(report))
    return 0


if __name__ == "__main__":
    sys.exit(main())
