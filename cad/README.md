# CAD

Printable airframes. Each design reads its wing, tail and fin from `fleet/models/<CODE>/`, so
the parts you print and the aerodynamic analysis (`python -m swarmnet.design analyse`) describe
the same aircraft. CAD tooling is not part of the SwarmNet package and has its own environment. Shared
helpers (airfoils, lofts, servos, props, horns, mass report, BOM, STL/STEP export, overlap
check) are in `airframe.py`; each design's `parts.py` keeps only its own layout.

## Setup (once)

```bash
uv venv --python 3.12 cad/.venv
uv pip install -p cad/.venv/bin/python build123d
```

## TWX: twin-motor tube-and-wing (LW-PLA)

```bash
cad/.venv/bin/python cad/twx/parts.py --check     # all parts, overlap check, BOM
cad/.venv/bin/python cad/twx/parts.py --only WING_R3 AILERON_R1
blender --python cad/load_parts.py -- TWX         # view it: see-through parts, holes coloured by purpose
```

Output goes to `cad/twx/out/rev-NNN/`:
- `print/*.stl`: parts to print, in mm.
- `ref/*.stl`: bought parts (carbon, servos, motors, props), for clearance only.
- `TWX_rev-NNN.step`: the full assembly.
- `BOM.md`: carbon cut list, screws, inserts, servos and pushrod lengths.
- `features/*.stl` + `legend.json`: every hole, slot and pocket grouped by purpose (carbon,
  screw, insert, servo, slot, pushrod, wiring, equipment), for the colour-coded view.

The script exits 1 in three cases: a printed part is longer than 250 mm, a carbon piece is
longer than 1000 mm, or (with `--check`) any two parts overlap by more than 1 mm³. Overlap
includes the carbon rods, servos, motors and props against the printed parts.

**Measure before printing.** Bought-part dimensions come from datasheets and listings. They
are the `SERVO_*`, `MOTOR_*` and insert constants at the top of `parts.py`. Check the MG90S
tab-hole spacing (27.8 mm) and the A2212 bolt pattern (16/19 mm) with calipers.

| Parts | Material | Notes |
|---|---|---|
| `FUS_1..6` | LW-PLA, 1 mm wall | Each section's 12 mm coupler slides into the one ahead and takes M3 heat-set inserts: 3 per joint (sides and belly), 2 on the nose cap. M3x6 button heads go through the section ahead, so any section can be swapped. Internal parts: battery floor with strap slots (`FUS_1`), avionics deck with a 30.5 mm FC insert pattern and a 22 mm camera hole (`FUS_2`), second deck (`FUS_3`), tail servo tray (`FUS_4`), and three bulkheads that carry the 6 mm carbon tail boom. |
| `WING_L1..4`, `WING_R1..4` | LW-PLA | Two 10x8 mm tubes (750 mm each) joined by an 8 mm rod (300 mm) through the centre, at 25 % chord. 6 mm rear spar (800 mm) at 60 %. 8 mm lead channel at 36 % with a drop into the hatch. Each segment clamps the main spar with an M3 set screw in an insert from below. The wing bolts to rails on the fuselage with 4 x M3x10 into inserts. |
| `AILERON_*` | LW-PLA | CA hinges in slots; a 3 mm carbon torque rod joins the two pieces on each side. |
| `STAB_L/R`, `ELEVATOR_L/R` | LW-PLA | 6 mm stab spar with an M3 threaded rod inside, nyloc nuts in the tip recesses. 3 mm rear rod. Elevators join on a 3 mm carbon rod that turns freely through the fuselage. |
| `FIN`, `RUDDER` | LW-PLA | Fin tongue drops into a slot in `FUS_6`, held by one M3x18 into an insert. 3 mm carbon rods in fin and rudder. |
| `NACELLE_L/R` | LW-PLA | ESC bay. Bolted to the wing with 2 x M3 from below. Front ring has 4 inserts for the motor plate. |
| `MOTOR_MOUNT_L/R` | **PETG** | Plate for an A2212 (16/19 mm pattern, M3x6) and 4 x M3x10 into the nacelle. Keeps motor heat off the LW-PLA. |
| `HORN_*` | **PETG** | Keyed into slots in the control surfaces and glued. Three pushrod holes for throw adjustment. |

Servos: four MG90S (the fifth allowed is not needed):
- Ailerons: one inverted in each `WING_x3` pocket, tabs flush with the lower skin.
- Elevator and rudder: upright in the `FUS_4` tray.
- The tail pushrods run in tunnels through the fuselage.

Props: 9x5 folding blades on a 30 mm spinner. Buy them, do not print them. `REF_PROP_*` is
for clearance only. It is modelled as a real folding prop, all one connected solid: a yoke
on the 3.17 mm motor shaft, a 2 mm pivot pin each side at 19 mm radius, and each blade's root
tab sitting in the yoke cheeks.

The wing and tail are solid models: print them with 1-2 walls and 0-5 % infill, and the
slicer turns the spar holes into sleeves. Mass estimates assume foamed LW-PLA at 0.6 g/cm³ and
PETG at 1.27 g/cm³. Weigh the parts and update the fleet file.

## STX: 50 cm single-motor test aircraft (LW-PLA)

A small, cheap airframe to test on before risking TWX: 500 mm span, 100 mm chord, about 260 g
ready to fly, stall about 9 m/s. Same construction as TWX, scaled down.

```bash
cad/.venv/bin/python cad/stx/parts.py --check     # 34 parts, overlap check, BOM
blender --python cad/load_parts.py -- STX
```

| Parts | Material | Notes |
|---|---|---|
| `FUS_1..3` | LW-PLA, **spiral vase** (one 0.5 mm line) | Each layer is one closed loop, so the printer never travels or retracts: no strings, nothing to snag. The STL is the solid outer body; slice it with spiral vase on (`slice_mk4.py` does, from `print/kinds.json`). 10 mm couplers at the back of `FUS_1` and `FUS_2`, glued into the next section. Hatches (wing, tail servos), battery-strap slots and the fin slot are moulded as cut lines; dowel, stab-rod and pushrod holes as drill marks. `FUS_1` prints on its coupler, `FUS_2` and `FUS_3` on their wide front end. |
| `BATTERY_FLOOR`, `TRAY_AIL`, `TRAY_TAIL`, `RAIL_R/L` | LW-PLA | Glued in after printing (BOM.md, Build steps): the floor from the back of `FUS_1`, both trays from the front of `FUS_2`, the saddle rails on top either side of the wing hatch. |
| `FIREWALL` | **PETG** | Cup glued into the open nose; carries the 4 inserts for the motor plate. |
| `WING_L1/L2`, `WING_R1/R2` | LW-PLA | Four 125 mm segments glued onto one 6 mm carbon tube (500 mm) at 25 % chord, 3 mm rear rod at 55 %. The wing sits on the saddle rails and is held by rubber bands over two 3 mm carbon dowels through the fuselage (drilled at the marks), so it knocks off in a crash. |
| `AILERON_L/R` | LW-PLA | On the outer segments, CA hinges. Each is driven by a 1.5 mm steel torque wire along the hinge line that drops into the hatch at the root; short links join both wires to the one SG90. |
| `STAB_L/R`, `ELEVATOR_L/R`, `FIN`, `RUDDER` | LW-PLA | 3 mm stab spar, 2 mm rods, 1.5 mm elevator joiner; fin tongue glued in the `FUS_3` slot. |
| `MOTOR_MOUNT` | **PETG** | 2204 2300 kV (16/19 mm pattern) on a plate screwed to 4 inserts in the firewall. Fixed 6x4 prop. |
| `HORN_ELEV`, `HORN_RUD` | **PETG** | Pushrods in tunnels from the two tail SG90s. |

Servos: three SG90 (same body as the MG90S). Print time on the MK4: LW-PLA 20 parts,
15h 04m, 68 g; PETG 4 parts, 43 min, 10 g.

## Balance minis (PLA, one print each)

Non-flying shape and CG models of TWX (1:8) and STX (1:2.5), both 200 mm span:

```bash
cad/.venv/bin/python cad/minis.py                 # minis/out/<CODE>_mini.stl + MINIS.md
python3 cad/slice_mk4.py minis
blender --python cad/load_parts.py -- minis
```

Each design's `parts.py` has a `shape()` with its outer surfaces. A solid print does not balance
where the real aircraft does, so the mini's fuselage is hollow: a closed void behind the CG and
an open nose bay ahead of it. `minis.py` computes how much ballast in the bay brings the print's
balance to the design CG (`design analyse`), and whether steel BBs, lead shot or tungsten putty
fits. Balance the mini on two pencil points in the dimples under the wing; a groove round the
belly marks the same station. Print upright in PLA at 100 % infill on organic supports from the
bed: TWX about 1h 27m and 25 g, STX about 2h 42m and 53 g. TWX needs about 18 g of tungsten
putty, STX about 31 g of lead shot.

## Print time and filament (Prusa MK4)

```bash
flatpak install --user flathub com.prusa3d.PrusaSlicer     # once
python3 cad/slice_mk4.py TWX                               # all parts -> twx/out/rev-NNN/PRINT.md
python3 cad/slice_mk4.py TWX --only FUS_1 --keep-gcode     # gcode to print one part
python3 cad/slice_mk4.py STX                               # stx/out/rev-NNN/PRINT.md
python3 cad/slice_mk4.py minis                             # minis/out/PRINT.md
```

The script slices with Prusa's own "Original Prusa MK4 Input Shaper 0.4 nozzle" and
"0.20mm STRUCTURAL" profiles, resolved from the bundled vendor file into one config. PrusaSlicer
2.9's `--printer-profile` silently falls back to a 200 mm default printer, so the script avoids
it. It turns each part to its print orientation, centred on the bed, and stops if a part does not fit
250 x 210 x 220 mm:
- Wing and aileron panels stand on their root rib.
- Fuselage sections stand on their cut face. The cuts are at 140/340/540/740/940 mm, so each
  section with its coupler is at most 212 mm tall.
- Tail surfaces stand on their hinge face. Only the fin uses supports (build plate only).

LW-PLA uses Generic PLA with foaming settings: 245 C, flow 0.50, no retraction, slow fan. These
are a starting point; calibrate temperature and flow on your spool first. The grams figure is
filament fed into the printer.

`twx/build_twx.py` is the first Blender block-out, kept for renders only.
