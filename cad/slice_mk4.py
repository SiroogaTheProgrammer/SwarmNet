"""Slice every printed part of a design (TWX, STX) or the balance minis for an Original Prusa
MK4 (Input Shaper, 0.4 nozzle) and report print time and filament per part. Uses PrusaSlicer's
own MK4 profiles.

Needs PrusaSlicer (flatpak install --user flathub com.prusa3d.PrusaSlicer) and a build:
    cad/.venv/bin/python cad/twx/parts.py
    python3 cad/slice_mk4.py TWX            # writes cad/twx/out/rev-NNN/PRINT.md
    python3 cad/slice_mk4.py TWX --only FUS_1 --keep-gcode   # .../gcode/FUS_1.gcode for the MK4
    cad/.venv/bin/python cad/minis.py && python3 cad/slice_mk4.py minis   # cad/minis/out/PRINT.md

Every part is placed in the orientation it should print in (see ORIENT): wing panels standing
on their root rib, fuselage sections on their cut face, tail surfaces on their flat hinge face.
A build may override the family and orientation per part in print/kinds.json (written by
airframe.finish): spiral-vase sections, glued-in fittings.
Supports are off except where SUPPORT says. The minis print upright in PLA at 100 % infill
on organic supports from the bed (none inside the closed fuselage void). The LW-PLA settings
are a starting point taken from published LW-PLA guidance: run a temperature and flow
calibration on your spool first.
Times are PrusaSlicer's estimates; the MK4 is usually within a few percent of them.
"""

from __future__ import annotations

import argparse
import json
import math
import re
import struct
import subprocess
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent  # cad/
PRINTER = "Original Prusa MK4 Input Shaper 0.4 nozzle"
BED = (250.0, 210.0, 220.0)  # MK4 build volume, mm

# Generic PLA profile, changed for foaming LW-PLA (colorFabb LW-PLA / PolyLight style).
LWPLA = {
    "temperature": 245,
    "first-layer-temperature": 235,
    "extrusion-multiplier": 0.50,  # foams ~2x at 245 C: calibrate on your spool
    "filament-density": 1.24,  # raw (unfoamed) granulate density: grams = filament fed
    "filament-max-volumetric-speed": 8,
    "max-fan-speed": 30,
    "min-fan-speed": 10,
    "perimeter-speed": 45,
    "external-perimeter-speed": 35,
    "infill-speed": 60,
    "top-solid-infill-speed": 40,
    "retract-length": 0,  # foaming material: retraction makes gaps, wipe instead
}
PETG = {}

# Part families: (print profile, filament profile, filament overrides, slicing overrides)
SHELL = {
    "perimeters": 2,
    "fill-density": "8%",
    "fill-pattern": "gyroid",
    "top-solid-layers": 3,
    "bottom-solid-layers": 2,
}
SURFACE = {
    "perimeters": 1,
    "fill-density": "0%",
    "top-solid-layers": 2,
    "bottom-solid-layers": 2,
    "thin-walls": True,
}
STRONG = {
    "perimeters": 4,
    "fill-density": "40%",
    "fill-pattern": "gyroid",
    "top-solid-layers": 5,
    "bottom-solid-layers": 4,
}
VASE = {  # one continuous line per layer: no travel, so no strings and nothing to snag
    "spiral-vase": True,
    "perimeters": 1,
    "fill-density": "0%",
    "top-solid-layers": 0,
    "bottom-solid-layers": 0,  # open ends: the sections are tubes
    "external-perimeter-extrusion-width": 0.5,  # airframe.VASE_W
}
MINI = {
    "perimeters": 2,
    "fill-density": "100%",
    "fill-pattern": "rectilinear",
    "support-material": True,
    "support-material-style": "organic",
    "support-material-buildplate-only": True,
}
FAMILIES = {
    "shell": ("0.20mm STRUCTURAL @MK4IS 0.4", "Generic PLA @PGIS", LWPLA, SHELL),
    "surface": ("0.20mm STRUCTURAL @MK4IS 0.4", "Generic PLA @PGIS", LWPLA, SURFACE),
    "petg": ("0.20mm STRUCTURAL @MK4IS 0.4", "Prusament PETG @PGIS", PETG, STRONG),
    "mini": ("0.15mm SPEED @MK4IS 0.4", "Generic PLA @PGIS", {}, MINI),
    "vase": ("0.20mm STRUCTURAL @MK4IS 0.4", "Generic PLA @PGIS", LWPLA, VASE),
}
KIND_FAMILY = {"vase": "vase", "shell": "shell", "solid": "surface", "petg": "petg", "pla": "mini"}


def family(name: str, kinds: dict | None = None) -> str:
    """From the build's print/kinds.json when it lists the part, else from the name."""
    if kinds and name in kinds:
        return KIND_FAMILY[kinds[name]["kind"]]
    if name.endswith("_mini"):
        return "mini"
    if name.startswith(("HORN", "MOTOR_MOUNT")):
        return "petg"
    if name.startswith(("FUS", "NACELLE")):
        return "shell"
    return "surface"


# Rotations (degrees) applied in PrusaSlicer, in the order x, y, z. Model frame: X forward
# (nose at 0, tail at -X), Y right, Z up.
ORIENT = {
    "WING": {"rotate-x": 90},  # stand on the root rib, span up
    "AILERON": {"rotate-x": 90},
    "FUS": {"rotate-y": -90},  # stand on the aft cut face, coupler up
    "NACELLE": {"rotate-y": 90},  # stand on the front ring
    "STAB": {"rotate-y": -90},  # stand on the flat hinge face, leading edge up
    "ELEVATOR": {"rotate-y": 90},  # stand on the flat hinge face, trailing edge up
    "FIN": {"rotate-y": -90},  # hinge face down; the tongue needs support
    "RUDDER": {"rotate-y": 90},
    "HORN_AIL": {"rotate-x": 90},  # plate flat on the bed
    "HORN_ELEV": {"rotate-x": 90},
    "HORN_RUD": {},
    "MOTOR_MOUNT": {"rotate-y": 90},
}
SUPPORT = {"FIN"}  # parts that need supports from the bed


def orient(name: str, kinds: dict | None = None) -> dict:
    if kinds and (kinds.get(name) or {}).get("orient") is not None:
        return kinds[name]["orient"]
    return next((v for k, v in ORIENT.items() if name.startswith(k)), {})


def place(src: Path, dst: Path, rot: dict) -> tuple[float, float, float]:
    """Rotate a binary STL as ORIENT says, sit it on z=0 centred on the bed, and return its
    printed size (x, y, z) in mm. Done here so PrusaSlicer gets the part exactly where it prints."""
    data = src.read_bytes()
    n = struct.unpack_from("<I", data, 80)[0]
    tris = [struct.unpack_from("<12f", data, 84 + 50 * i) for i in range(n)]
    mats = []
    for axis, deg in (
        ("x", rot.get("rotate-x", 0)),
        ("y", rot.get("rotate-y", 0)),
        ("z", rot.get("rotate-z", 0)),
    ):
        c, s_ = math.cos(math.radians(deg)), math.sin(math.radians(deg))
        mats.append(
            {
                "x": ((1, 0, 0), (0, c, -s_), (0, s_, c)),
                "y": ((c, 0, s_), (0, 1, 0), (-s_, 0, c)),
                "z": ((c, -s_, 0), (s_, c, 0), (0, 0, 1)),
            }[axis]
        )

    def tf(v):
        for m in mats:
            v = tuple(sum(m[r][k] * v[k] for k in range(3)) for r in range(3))
        return v

    out = [[tf(t[3 * j : 3 * j + 3]) for j in range(4)] for t in tris]
    pts = [p for t in out for p in t[1:]]
    lo = [min(p[k] for p in pts) for k in range(3)]
    hi = [max(p[k] for p in pts) for k in range(3)]
    if (hi[0] - lo[0] > BED[0] or hi[1] - lo[1] > BED[1]) and "rotate-z" not in rot:
        return place(src, dst, {**rot, "rotate-z": 90})  # long side along the 250 mm axis
    shift = (BED[0] / 2 - (lo[0] + hi[0]) / 2, BED[1] / 2 - (lo[1] + hi[1]) / 2, -lo[2])
    buf = bytearray(data[:84])
    for t in out:
        verts = [tuple(p[k] + shift[k] for k in range(3)) for p in t[1:]]
        buf += struct.pack("<12fH", *t[0], *verts[0], *verts[1], *verts[2], 0)
    dst.write_bytes(bytes(buf))
    return tuple(hi[k] - lo[k] for k in range(3))


def slicer() -> list[str]:
    try:
        subprocess.run(["flatpak", "info", "com.prusa3d.PrusaSlicer"], check=True, capture_output=True)
    except (OSError, subprocess.CalledProcessError):
        sys.exit("PrusaSlicer not found: flatpak install --user flathub com.prusa3d.PrusaSlicer")
    return ["flatpak", "run", f"--filesystem={HERE}", "--command=prusa-slicer", "com.prusa3d.PrusaSlicer"]


def datadir(out: Path) -> Path:
    """A private PrusaSlicer config dir with the MK4 and the two filaments enabled."""
    d = out / ".prusaslicer"
    (d / "vendor").mkdir(parents=True, exist_ok=True)
    (d / "PrusaSlicer.ini").write_text(
        "[vendor:PrusaResearch]\nmodel_MK4IS = 0.4\n\n"
        "[filaments]\nGeneric PLA @PGIS = 1\nPrusament PETG @PGIS = 1\n\n"
        f"[presets]\nprinter = {PRINTER}\n"
    )
    vendor = d / "vendor" / "PrusaResearch.ini"
    if not vendor.exists():
        cmd = slicer()[:-2] + [
            "--command=sh",
            "com.prusa3d.PrusaSlicer",
            "-c",
            f"cp /app/share/PrusaSlicer/profiles/PrusaResearch.ini '{vendor}'",
        ]
        subprocess.run(cmd, check=True)
    return d


def presets(vendor: Path):
    """Parse PrusaResearch.ini into {"printer:NAME": {key: value}} with inheritance resolved."""
    raw: dict[str, dict[str, str]] = {}
    cur = None
    for line in vendor.read_text().splitlines():
        if line.startswith("[") and line.rstrip().endswith("]"):
            cur = raw.setdefault(line.strip()[1:-1], {})
        elif cur is not None and " = " in line and not line.startswith("#"):
            k, v = line.split(" = ", 1)
            cur[k.strip()] = v

    def resolve(sec: str) -> dict[str, str]:
        kind = sec.split(":", 1)[0]
        own = raw[sec]
        out: dict[str, str] = {}
        for parent in filter(None, (x.strip() for x in own.get("inherits", "").split(";"))):
            out.update(resolve(f"{kind}:{parent}"))
        out.update(own)
        out.pop("inherits", None)
        return out

    return resolve


def config(dd: Path, print_p: str, fil_p: str) -> Path:
    """One flat .ini with the MK4 printer, print and filament presets. PrusaSlicer 2.9's CLI
    silently falls back to a default 200 mm printer with --printer-profile, so load this instead."""
    path = dd / f"{print_p}__{fil_p}.ini".replace(" ", "_").replace("@", "")
    if path.exists():
        return path
    resolve = presets(dd / "vendor" / "PrusaResearch.ini")
    merged: dict[str, str] = {}
    for sec in (f"printer:{PRINTER}", f"print:{print_p}", f"filament:{fil_p}"):
        merged.update(resolve(sec))
    for k in [k for k in merged if k.startswith(("compatible_", "renamed_from", "alias"))]:
        del merged[k]
    merged.update(printer_settings_id=PRINTER, print_settings_id=print_p, filament_settings_id=fil_p)
    path.write_text("".join(f"{k} = {v}\n" for k, v in sorted(merged.items())))
    return path


def hms(s: str) -> int:
    """'1d 2h 3m 4s' -> seconds."""
    mult = {"d": 86400, "h": 3600, "m": 60, "s": 1}
    return sum(int(n) * mult[u] for n, u in re.findall(r"(\d+)([dhms])", s))


def fmt(sec: int) -> str:
    h, m = divmod(round(sec / 60), 60)
    return f"{h}h {m:02d}m"


def slice_part(stl: Path, gdir: Path, dd: Path, keep: bool = False, kinds: dict | None = None) -> dict:
    name = stl.stem
    fam = family(name, kinds)
    print_p, fil_p, fil_over, over = FAMILIES[fam]
    out = gdir / f"{name}.gcode"
    args = slicer() + [
        "--datadir",
        str(dd),
        "--load",
        str(config(dd, print_p, fil_p)),
        "--export-gcode",
        "--no-binary-gcode",
        "--output",
        str(out),
    ]
    placed = gdir / f"{name}.placed.stl"
    size = place(stl, placed, orient(name, kinds))
    if any(size[k] > BED[k] for k in range(3)):
        return {
            "name": name,
            "error": [f"does not fit the MK4 as oriented: {size[0]:.0f} x {size[1]:.0f} x {size[2]:.0f} mm"],
        }
    opts = {**fil_over, **over}
    if fam != "mini":
        opts["support-material"] = name in SUPPORT
        if name in SUPPORT:
            opts["support-material-buildplate-only"] = True
    opts["brim-width"] = {"surface": 5, "mini": 3, "vase": 8}.get(
        fam, 0
    )  # tall thin parts on a small footprint
    for k, v in opts.items():
        if isinstance(v, bool):  # PrusaSlicer booleans are --name / --no-name
            args.append(f"--{k}" if v else f"--no-{k}")
        else:
            args += [f"--{k}", str(v)]
    args += ["--dont-arrange", str(placed)]
    run = subprocess.run(args, capture_output=True, text=True)
    placed.unlink()
    if run.returncode or not out.exists():
        return {"name": name, "error": (run.stderr or run.stdout).strip().splitlines()[-1:]}
    text = out.read_text(errors="ignore")
    tail = text[-20000:]

    def grab(pat):
        m = re.search(pat, tail)
        return m.group(1) if m else None

    grams = float(grab(r"; (?:total )?filament used \[g\] = ([\d.]+)") or 0)
    metres = float(grab(r"; (?:total )?filament used \[mm\] = ([\d.]+)") or 0) / 1000
    t = hms(grab(r"; estimated printing time \(normal mode\) = (.+)") or "0s")
    zmax = max((float(z) for z in re.findall(r"\n;Z:([\d.]+)", text)), default=0.0)
    if not keep:
        out.unlink()  # keep the folder small; reslice a part when you print it
    return {"name": name, "family": fam, "grams": grams, "metres": metres, "seconds": t, "height": zmax}


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("target", help="TWX, STX (a design's printed parts) or minis")
    ap.add_argument("--rev", help="out/rev-NNN folder name (default: latest)")
    ap.add_argument("--only", nargs="*")
    ap.add_argument("--keep-gcode", action="store_true", help="keep the .gcode files to print")
    args = ap.parse_args(argv)
    if args.target.lower() == "minis":
        rev = HERE / "minis" / "out"
        stls = sorted(rev.glob("*_mini.stl"))
        if not stls:
            sys.exit("no minis: run cad/minis.py first")
        title, script = "Balance minis", "cad/minis.py"
    else:
        code = args.target.upper()
        revs = sorted((HERE / code.lower() / "out").glob("rev-*"))
        if not revs:
            sys.exit(f"no build: run cad/{code.lower()}/parts.py first")
        rev = HERE / code.lower() / "out" / args.rev if args.rev else revs[-1]
        stls = sorted((rev / "print").glob("*.stl"))
        title, script = f"{code} {rev.name}", f"cad/{code.lower()}/parts.py"
    kinds_file = rev / "print" / "kinds.json"
    kinds = json.loads(kinds_file.read_text()) if kinds_file.exists() else {}
    gdir = rev / "gcode"
    gdir.mkdir(exist_ok=True)
    dd = datadir(rev)
    if args.only:
        stls = [s for s in stls if s.stem in args.only]
    rows = []
    for stl in stls:
        r = slice_part(stl, gdir, dd, args.keep_gcode, kinds)
        rows.append(r)
        if "error" in r:
            print(f"{r['name']:15s} FAILED: {r['error']}")
        else:
            print(
                f"{r['name']:15s} {r['family']:7s} {fmt(r['seconds']):>8s} {r['grams']:6.1f} g "
                f"{r['metres']:6.1f} m  {r['height']:5.1f} mm tall"
            )
    ok = [r for r in rows if "error" not in r]
    lines = [
        f"# {title}: MK4 print time and filament",
        "",
        f"PrusaSlicer, {PRINTER}. Generated by `cad/slice_mk4.py` from the `{script}` build.",
        "",
        "| Part | Material | Settings | Time | Filament (g) | Filament (m) |",
        "|---|---|---|---|---|---|",
    ]
    label = {
        "shell": ("LW-PLA", "2 walls, 8 % gyroid"),
        "surface": ("LW-PLA", "1 wall, 0 % infill"),
        "petg": ("PETG", "4 walls, 40 % gyroid"),
        "mini": ("PLA", "0.15 mm, 100 % infill, organic supports"),
        "vase": ("LW-PLA", "spiral vase: one continuous line"),
    }
    for r in ok:
        mat, how = label[r["family"]]
        lines.append(
            f"| {r['name']} | {mat} | {how} | {fmt(r['seconds'])} | {r['grams']:.1f} | {r['metres']:.1f} |"
        )
    for mat in ("LW-PLA", "PETG", "PLA"):
        sel = [r for r in ok if label[r["family"]][0] == mat]
        if sel:
            lines.append(
                f"| **{mat} total** | | | **{fmt(sum(r['seconds'] for r in sel))}** | "
                f"**{sum(r['grams'] for r in sel):.0f}** | **{sum(r['metres'] for r in sel):.0f}** |"
            )
    (rev / "PRINT.md").write_text("\n".join(lines) + "\n")
    for mat in ("LW-PLA", "PETG", "PLA"):
        sel = [r for r in ok if label[r["family"]][0] == mat]
        if not sel:
            continue
        print(
            f"{mat}: {len(sel)} parts, {fmt(sum(r['seconds'] for r in sel))}, "
            f"{sum(r['grams'] for r in sel):.0f} g, {sum(r['metres'] for r in sel):.0f} m"
        )
    return 1 if len(ok) != len(rows) else 0


if __name__ == "__main__":
    sys.exit(main())
