# CAD

Printable airframes. Each design reads its wing, tail and fin from `fleet/models/<CODE>/`, so
the parts you print and the aerodynamic analysis (`python -m swarmnet.design analyse`) describe
the same aircraft. CAD tooling is not part of the SwarmNet package and has its own environment.

## Setup (once)

```bash
uv venv --python 3.12 cad/.venv
uv pip install -p cad/.venv/bin/python build123d
```

## TWX: twin-motor tube-and-wing (LW-PLA)

```bash
cad/.venv/bin/python cad/twx/parts.py --check     # all parts, overlap check, BOM
cad/.venv/bin/python cad/twx/parts.py --only WING_R3 AILERON_R1
blender --python cad/twx/load_parts.py            # view it: see-through parts, holes coloured by purpose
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

## Print time and filament (Prusa MK4)

```bash
flatpak install --user flathub com.prusa3d.PrusaSlicer     # once
python3 cad/twx/slice_mk4.py                               # all parts -> out/rev-NNN/PRINT.md
python3 cad/twx/slice_mk4.py --only FUS_1 --keep-gcode     # gcode to print one part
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
