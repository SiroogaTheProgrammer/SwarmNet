"""One-piece balance minis of the printable designs: shape and centre of gravity, not flight.

Each mini is the outer shape of a design (cad/<code>/parts.py: shape()) scaled down to about
200 mm span, printed in one piece in PLA at 100 % infill. A solid print of uniform density does
not balance where the real aircraft does (the real one is a thin shell full of heavy parts), so
the fuselage is hollow: a closed void behind the CG and an open nose bay ahead of it, and the
script works out how much ballast in that bay moves the balance to the design CG from the fleet
file (design analyse), and whether steel BBs, lead shot or tungsten putty is dense enough.

Balance it on two pencil points in the dimples under the wing, at the design CG: fill the bay
until it sits level, then close the hole with tape or a drop of glue. The groove
around the belly marks the same station.

Run with the CAD environment (build123d is not a project dependency):
    cad/.venv/bin/python cad/minis.py [TWX STX] [--no-export]
Writes cad/minis/out/<CODE>_mini.stl and cad/minis/out/MINIS.md.
"""

from __future__ import annotations

import argparse
import importlib.util
import json
import os
import subprocess
import sys
from pathlib import Path

from build123d import Cone, Pos

sys.path.insert(0, str(Path(__file__).resolve().parent))
from airframe import PLA_DENSITY, Section, cyl, fuse, load, revolve_profile, slab, surface, write_stl  # noqa: E402

ROOT = Path(__file__).resolve().parents[1]
HERE = Path(__file__).resolve().parent

SCALE = {"TWX": 8.0, "STX": 2.5}  # full size / mini: both come out at 200 mm span
MIN_T = 1.6  # mm in the mini: prop blades
SHOT_DENSITY = 4.5  # g/cm3: 4.5 mm steel BBs poured in (7.8 g/cm3 at ~58 % packing)
LEAD_DENSITY = 6.6  # g/cm3: lead fishing shot poured in (11.3 at ~58 %)
PUTTY_DENSITY = 10.0  # g/cm3: tungsten putty pressed in
BAY_AFT = 0.15  # the nose bay ends this far (chords) ahead of the design CG
WALL = 1.2  # mm in the mini: fuselage skin
BULKHEAD = 1.5  # mm in the mini: between the nose bay and the closed void behind it
FILL_HOLE = 5.5  # mm in the mini: pour the BBs in here
DIMPLE = (3.0, 1.5)  # mm in the mini: cone diameter, depth (fits a pencil point)
DIMPLE_Y = 0.35  # of the half span
GROOVE = (0.8, 0.5)  # mm in the mini: width, depth


def parts_module(code: str):
    path = HERE / code.lower() / "parts.py"
    spec = importlib.util.spec_from_file_location(f"{code.lower()}_parts", path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def design_cg(code: str) -> float:
    """Design CG station (mm) from the fleet analysis; swarmnet.design is standard-library only."""
    env = dict(os.environ, PYTHONPATH=str(ROOT / "src"))
    out = subprocess.run(
        [sys.executable, "-m", "swarmnet.design", "analyse", code, "--json"],
        capture_output=True,
        text=True,
        check=True,
        env=env,
        cwd=ROOT,
    )
    return json.loads(out.stdout)["geometry"]["cg_x"] * 1000.0


def station(solid) -> float:
    return -solid.center().X  # build123d: centre of mass for a solid


def blades(center, d, k):
    """A plain two-blade bar at rest across the span, MIN_T thick in the mini."""
    t, w = MIN_T * k, 0.08 * d
    x, y, z = center
    return slab(-x - t / 2, -x + t / 2, y - d / 2, y + d / 2, z - w / 2, z + w / 2)


def cavity(mod, s0, s1, w):
    """Inside of the fuselage between two stations, w in from the skin (closed ends)."""
    pts = [(s0 + (s1 - s0) * i / 40, mod.fus_r(s0 + (s1 - s0) * i / 40) - w) for i in range(41)]
    return revolve_profile(pts)


def build_mini(code: str):
    k = SCALE[code]
    mod = parts_module(code)
    data = load(code, None)
    sh = mod.shape(data)
    W = surface(data, "wing")
    xd = design_cg(code)

    # hollow fuselage: an open nose bay ahead of the wing takes the shot, a closed void behind
    w = WALL * k
    s_front = next(x / 2 for x in range(2 * int(mod.FUS_LEN)) if mod.fus_r(x / 2) - w > 1.5 * k)
    s_front = max(s_front, w)
    s_split = xd - BAY_AFT * W["root_chord"]
    s_end = next(
        mod.FUS_LEN - x / 2 for x in range(2 * int(mod.FUS_LEN)) if mod.fus_r(mod.FUS_LEN - x / 2) - w > k
    )
    bay = cavity(mod, s_front, s_split, w)
    if "motor" in sh and abs(sh["motor"].center().Y) < 1:  # a single nose motor: hollow it too
        mb = sh["motor"].bounding_box()
        bay = bay + cyl((mb.min.X + w, 0, 0), (min(mb.max.X, -s_front) + w, 0, 0), mb.size.Z - 2 * w)
    void = cavity(mod, s_split + BULKHEAD * k, s_end, w)
    s_h = s_front + 0.3 * (s_split - s_front)
    fill = cyl((-s_h, 0, 0), (-s_h, 0, mod.fus_r(s_h) + 1), FILL_HOLE * k)
    body = sh["fuselage"] - bay - void - fill
    for n in ("wing", "stab", "fin", "saddle", "nacelles", "motor", "spinner"):
        if n in sh:
            body = body + sh[n]
    for c, d in sh["props"]:
        body = body + blades(c, d, k)

    # balance marks: dimples under the wing and a groove round the belly, at the design CG
    ref = Section(W["airfoil"], 0.0, W["x"], W["root_chord"], W.get("z", 0.0), W.get("incidence_deg", 0.0))
    frac = ref.frac(xd)
    dd, dz = DIMPLE[0] * k, DIMPLE[1] * k
    marks = []
    for sy in (1, -1):
        zl = ref.lower(frac)[2]
        cone = Pos(-xd, sy * DIMPLE_Y * W["span"] / 2, zl - 0.01) * Cone(dd / 2, 0, dz, align=None)
        marks.append(cone)
    r_f = mod.fus_r(xd)
    gw, gd = GROOVE[0] * k, GROOVE[1] * k
    ring = cyl((-xd + gw / 2, 0, 0), (-xd - gw / 2, 0, 0), 2 * r_f + 2) - cyl(
        (-xd + gw, 0, 0), (-xd - gw, 0, 0), 2 * (r_f - gd)
    )
    marks.append(ring & slab(xd - gw, xd + gw, -r_f - 5, r_f + 5, -r_f - 5, 0))
    body = body - fuse(marks)

    # ballast: the shot settles in the nose bay; its centre is about the bay's
    m_print = body.volume * PLA_DENSITY / 1000.0  # g at full scale
    x_print = station(body)
    bay_left = bay - body  # what the wing or nacelles leave of the bay
    x_shot = station(bay_left)
    m_shot = m_print * (x_print - xd) / (xd - x_shot)
    capacity = bay_left.volume * SHOT_DENSITY / 1000.0
    trial = body
    mini = trial.scale(1 / k)
    bb = mini.bounding_box()
    mini = Pos(-bb.min.X, -(bb.min.Y + bb.max.Y) / 2, -bb.min.Z) * mini  # on the bed, centred
    # mass at the mini's scale
    m_mini = mini.volume * PLA_DENSITY / 1000.0
    m_shot_mini = m_shot / k**3
    info = {
        "code": code,
        "scale": k,
        "print_g": m_mini,
        "shot_g": m_shot_mini,
        "capacity_g": capacity / k**3,
        "capacity_lead_g": capacity / k**3 * LEAD_DENSITY / SHOT_DENSITY,
        "capacity_putty_g": capacity / k**3 * PUTTY_DENSITY / SHOT_DENSITY,
        "cg_design": xd,
        "cg_mini": xd / k,
        "cg_frac": frac,
        "cg_print_no_shot": x_print / k,
    }
    return mini, info


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("codes", nargs="*", default=list(SCALE))
    ap.add_argument("--out", type=Path, default=HERE / "minis" / "out")
    ap.add_argument("--no-export", action="store_true")
    args = ap.parse_args(argv)
    lines = [
        "# Balance minis",
        "",
        "One-piece PLA prints at 100 % infill, upright on organic supports. Generated by "
        "`cad/minis.py` from `fleet/models/<CODE>`; do not edit.",
        "",
        "Balance each on two pencil points in the dimples under the wing (the design CG). "
        "Fill the nose bay through the hole on top (steel BBs, lead shot or tungsten putty, as the "
        "table says) until it sits level, then tape the hole shut.",
        "",
        "| Mini | Scale | Span x length x height (mm) | Print (g) | Ballast (g) "
        "| Bay holds, steel / lead / putty (g) | Design CG |",
        "|---|---|---|---|---|---|---|",
    ]
    if not args.no_export:
        args.out.mkdir(parents=True, exist_ok=True)
    for code in args.codes:
        mini, i = build_mini(code)
        bb = mini.bounding_box()
        span, length, height = bb.size.Y, bb.size.X, bb.size.Z
        if i["shot_g"] <= i["capacity_g"]:
            warn = " (steel BBs)"
        elif i["shot_g"] <= i["capacity_lead_g"]:
            warn = " (lead shot: steel BBs do not fit)"
        elif i["shot_g"] <= i["capacity_putty_g"]:
            warn = " (tungsten putty: lead shot does not fit)"
        else:
            warn = (
                f" (bay holds {i['capacity_putty_g']:.1f} g of tungsten putty: tape the rest under the nose)"
            )
        print(
            f"{code} 1:{i['scale']:g}  {span:.0f} x {length:.0f} x {height:.0f} mm  "
            f"print ~{i['print_g']:.0f} g  shot ~{i['shot_g']:.1f} g in the nose bay{warn}"
        )
        print(
            f"    balances at {i['cg_print_no_shot']:.1f} mm without shot; design CG {i['cg_mini']:.1f} mm "
            f"from the nose datum ({i['cg_design']:.0f} mm full size, {100 * i['cg_frac']:.0f} % chord)"
        )
        if not mini.is_valid or len(mini.solids()) != 1:
            print(f"    !! {len(mini.solids())} solids, valid={mini.is_valid}")
        lines.append(
            f"| {code} | 1:{i['scale']:g} | {span:.0f} x {length:.0f} x {height:.0f} | {i['print_g']:.0f} "
            f"| ~{i['shot_g']:.1f}{warn} | {i['capacity_g']:.1f} / {i['capacity_lead_g']:.1f} "
            f"/ {i['capacity_putty_g']:.1f} | "
            f"{100 * i['cg_frac']:.0f} % chord |"
        )
        if not args.no_export:
            write_stl(mini, args.out / f"{code}_mini.stl", deflection=0.03)
    if not args.no_export:
        (args.out / "MINIS.md").write_text("\n".join(lines) + "\n")
        print(f"wrote {args.out}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
