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

## TWX: twin-motor tube-and-wing (PLA)

Rev 3 balances on a 3S 4200 mAh LiPo (about 320 g) on the nose bay floor, front end at 55 mm;
the wing and the nacelles on it sit 40 mm further aft than rev 1 (static margin about 8 %).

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
| `FUS_1..6` | PLA, 1 mm wall | Each section's 12 mm coupler slides into the one ahead and takes M3 heat-set inserts: 3 per joint (sides and belly), 2 on the nose cap. M3x6 button heads go through the section ahead, so any section can be swapped. Internal parts: battery floor with strap slots (`FUS_1`), avionics deck with a 30.5 mm FC insert pattern and a 22 mm camera hole (`FUS_2`), second deck (`FUS_3`), tail servo tray (`FUS_4`), and three bulkheads that carry the 6 mm carbon tail boom. |
| `WING_L1..4`, `WING_R1..4` | PLA | Two 10x8 mm tubes (750 mm each) joined by an 8 mm rod (300 mm) through the centre, at 25 % chord. 6 mm rear spar (800 mm) at 60 %. 8 mm lead channel at 36 % with a drop into the hatch. Each segment clamps the main spar with an M3 set screw in an insert from below. The wing bolts to rails on the fuselage with 4 x M3x10 into inserts. |
| `AILERON_*` | PLA | CA hinges in slots; a 3 mm carbon torque rod joins the two pieces on each side. |
| `STAB_L/R`, `ELEVATOR_L/R` | PLA | 6 mm stab spar with an M3 threaded rod inside, nyloc nuts in the tip recesses. 3 mm rear rod. Elevators join on a 3 mm carbon rod that turns freely through the fuselage. |
| `FIN`, `RUDDER` | PLA | Fin tongue drops into a slot in `FUS_6`, held by one M3x18 into an insert. 3 mm carbon rods in fin and rudder. |
| `NACELLE_L/R` | PLA | ESC bay. Bolted to the wing with 2 x M3 from below. Front ring has 4 inserts for the motor plate. |
| `MOTOR_MOUNT_L/R` | **PETG** | Plate for an A2212 (16/19 mm pattern, M3x6) and 4 x M3x10 into the nacelle. Keeps motor heat off the PLA. |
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
slicer turns the spar holes into sleeves. Mass estimates assume regular PLA at 1.24 g/cm³ and
PETG at 1.27 g/cm³. Weigh the parts and update the fleet file.
Print time on the MK4: PLA 26 parts, 76h 53m, 1117 g; PETG 6 parts, 1h 14m, 18 g.

## STX: 80 cm single-motor test aircraft (PLA)

A cheaper airframe to test on before risking TWX: 800 mm span, 160 mm chord, 61 mm tube, about
0.90 kg ready to fly with the 3S 4200 mAh LiPo that balances it, stall about 10 m/s. Same
construction as TWX, scaled down. Rev 3 is rev 1 scaled 1.6x with the wing 10 mm further forward.

```bash
cad/.venv/bin/python cad/stx/parts.py --check     # all parts, overlap check, BOM
blender --python cad/load_parts.py -- STX
```

| Parts | Material | Notes |
|---|---|---|
| `FUS_1..4` | PLA | 1 mm wall (2 perimeters), printed standing on the front face with no supports; all four fit on one plate. The firewall (with 4 insert bosses for the motor plate), battery floor, servo trays and saddle rails are printed in; every hatch, slot and rod hole is printed open. 10 mm couplers at the back of `FUS_1..3`, glued into the next section. Clean-up is the brim, and a drill through a rod hole if a rod is tight. |
| `WING_L1/L2`, `WING_R1/R2` | PLA | Four 200 mm segments glued onto one 8 mm carbon tube (800 mm) at 25 % chord, 3 mm rear rod at 55 %. The wing sits on the saddle rails and is held by rubber bands over two 3 mm carbon dowels through holes in the fuselage, so it knocks off in a crash. |
| `AILERON_L/R` | PLA | On the outer segments, CA hinges. Each is driven by a 2 mm steel torque wire along the hinge line that drops into the hatch at the root; short links join both wires to the one MG90S. |
| `STAB_L/R`, `ELEVATOR_L/R`, `FIN`, `RUDDER` | PLA | 4 mm stab spar, 2 mm rods, 2 mm elevator joiner; fin tongue glued in the `FUS_4` slot. |
| `MOTOR_MOUNT` | **PETG** | 2212 1400 kV (16/19 mm pattern) on a plate screwed to 4 inserts in the firewall. Fixed 8x4 prop, 30 A ESC, 3S. |
| `HORN_ELEV`, `HORN_RUD` | **PETG** | Pushrods in tunnels from the two tail MG90S. |

Battery: 3S 4200 mAh LiPo (about 140 x 45 x 25 mm) on the battery floor, 55-195 mm, put in through
the 48 mm wing hatch and strapped through the slots at 125 mm. Servos: three MG90S (SG90 body).
Print time on the MK4: PLA 16 parts, 28h 59m, 391 g; PETG 3 parts, 0h 38m, 11 g.

## Balance minis (PLA, one print each)

Non-flying shape and CG models of TWX (1:8) and STX (1:4), both 200 mm span:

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
bed: TWX about 1h 27m and 25 g, STX about 2h 37m and 52 g. TWX needs about 13 g of lead
shot, STX about 36 g of tungsten putty (lead shot does not fit its bay).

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

The airframe is regular PLA on PrusaSlicer's Generic PLA profile, with light infill: 8 % gyroid
in the thick parts, one wall and no infill in the thin ones. The grams figure is filament fed
into the printer.

`twx/build_twx.py` is the first Blender block-out, kept for renders only.
