# Design synthesis: from a mission to an optimal airframe

`python -m swarmnet.design synth` designs the airframe instead of analysing one you drew. You
state the mission (payload, endurance or range, stall-speed limit, span limit, build
material, battery chemistry) and pick a **family** (a layout). The tool returns the
proportions that minimise the objective (take-off mass by default), a **certificate** that the
result is a constrained optimum, and a **re-check** on the full vortex-lattice report. It can
write the result into `fleet/` as a new model revision, and the CAD and simulator then use it
like any other design.

```bash
python -m swarmnet.design synth --family all --payload 0.3 --endurance 60 --max-span 2
python -m swarmnet.design synth --family flying_wing --payload 0.5 --endurance 45 --write FWS
python -m swarmnet.design synth --mission mission.toml --objective min_power --json
```

`--jobs N` sets the worker processes. The default is one per core: every (family, airfoil)
job shares one pool, and the answer is the same as a serial run. `--progress` streams JSON
lines on stderr (`family_start`, `start_done` per multistart run, `stage` certify/verify,
`family_done`) for the app. With `--json`, each result carries its `model` in the
`show --json` shape.

Example, 8 cores, mission 0.3 kg payload, 60 min, Vs <= 11 m/s, span <= 2 m, `--starts 3`:

| family | airfoil | take-off mass | span | certificate | starts agreeing | fine-mesh check | time |
|---|---|---|---|---|---|---|---|
| flying_wing | mh45 | 1.028 kg | 1.15 m | strict local minimum | 3/3 | pass | 4 min |
| delta | mh60 | 1.097 kg | 0.84 m | strict local minimum | 2/3 | pass | 15 min |
| twin_boom | naca4412 | 1.138 kg | 1.33 m | strict local minimum | 3/3 | pass | 8 min |
| conventional | naca4412 | 1.149 kg | 1.30 m | strict local minimum | 2/3 | pass | 7 min |
| canard | naca2412 | 1.286 kg | 1.63 m | strict local minimum | 2/3 | pass | 7 min |

It is not a generator that proposes shapes. Every number comes from physics with stated
assumptions, and every "optimal" comes with the conditions that prove it.

## Families

A family fixes which surfaces exist and how they connect. The optimizer chooses their sizes.

| family | layout | free variables | pitch trim | static margin |
|---|---|---|---|---|
| `conventional` | tube, wing ahead, tail behind (trainer, crop duster, airliner) | span, AR, taper, battery Wh, tail volumes V_h and V_v, tail arm, dihedral | tail incidence | 10 % |
| `twin_boom` | short pod, pusher between two booms, tail between the fins | same | tail incidence | 10 % |
| `canard` | foreplane ahead of an aft wing, pusher | span, AR, taper, Wh, canard volume, fin volume, arm, dihedral | canard incidence | 10 % |
| `flying_wing` | swept tailless wing, winglet fins | span, AR, taper, Wh, sweep, winglet height, dihedral | washout | 6 % |
| `delta` | low-AR tailless delta, centre fin | span, AR (1.5-4), taper, Wh, sweep (30-65 deg), fin height, dihedral | washout | 6 % |

The wing airfoil is a discrete choice. Every candidate in the family's list is optimised, and
the best is kept, so the airfoil choice is optimal over that list by enumeration.

## What one design point computes (`synth/evaluate.py`)

1. **Planform** from the variables. Tails are sized from volume coefficients and the arm.
2. **Aerodynamics**: the project's vortex lattice (`design/vlm.py`) on a coarse mesh
   (8 strips per half-wing; 4 chordwise panels for the delta). Two solves at two trim-knob
   settings give CL and Cm as exact linear functions of angle of attack and knob.
3. **Balance**: the centre of gravity is placed at `neutral point - static margin x MAC`. Tube
   families slide the wing along the body, and canards and tailless designs place the battery.
   Where it lands is a constraint: it has to fit inside the body.
4. **Mass** (`synth/mass.py`): skin and ribs by areal density for the material. The carbon spar
   is the heaviest of strength (ultimate 1.5 n W, elliptic load), stiffness (tip deflection at
   1 g under 5 % of the half-span) and minimum gauge. Fuselage is a tube around a payload bay.
   Motor, ESC and propeller are sized for 3 m/s climb or a hand launch at 0.55 thrust to
   weight. Battery is Wh divided by the pack specific energy. These are solved as a fixed point,
   because more mass needs more spar and more motor.
5. **Trim**: CL(alpha, knob) equals the CL needed at the operating speed, and Cm about the CG is
   zero. Both are solved together, then the lattice is rebuilt at the trim knob for trimmed
   induced drag (a quadratic polar, since a twisted wing's minimum is not at CL = 0) and stall.
6. **Stall**: the first wing strip to reach its Reynolds-corrected section maximum, as a smooth
   minimum (so derivatives exist). On a canard, the canard must stall at least 1.5 deg before
   the wing, and the aircraft's usable CLmax is the canard's stall.
7. **Performance**: power required vs speed with Reynolds-dependent profile drag, a body drag
   buildup (turbulent skin friction x Raymer form factor), loiter (minimum power, at least
   1.3 Vs) and best-range speeds, endurance and range on 85 % of the battery.
8. **Lateral**: Cn_beta and Cl_beta from a 5 deg sideslip about the CG, at the trim angle.

Constraints (`g <= 0`, each scaled so 1 is a large miss): endurance, range, stall speed, cruise
above 1.3 Vs, trim knob within its range, trim angle under the family limit, Cn_beta and
Cl_beta minimums, buildable tip chord, CG reachable, tip stall inboard of 85 % half-span
(tailless), canard stalls first, maximum mass.

## The optimizer and its certificate (`synth/optimize.py`)

**SQP**: a quadratic model of the Lagrangian with a damped-BFGS Hessian, linearised
constraints, the box and a step limit. Each QP is solved exactly in its dual (Hildreth), with
capped multipliers so an infeasible linearisation still gives the most-improving step. An
l1-merit line search globalises it. Gradients are forward differences. The design is
restarted from the box centre and a Latin hypercube.

The certificate is checked at the answer, with central differences:

1. **Feasible**: every constraint `g <= 1e-4`.
2. **Stationary**: `grad f + sum(lambda_j grad g_j) = 0` over the active constraints and bounds,
   with multipliers from non-negative least squares, so they are `>= 0` by construction. The
   residual is reported.
3. **Second order**: the Hessian of the Lagrangian, projected on the null space of the active
   gradients, is positive definite. With as many active constraints as variables (a **vertex**)
   the null space is empty, and strictly positive multipliers make it a strict minimum.

"strict local minimum" means all three hold. That proves a local optimum *of the model*. The
multistart reports how many starts reached the same value. This is evidence for a global
optimum, not a proof, because the problem is not convex.

The multipliers are the design's sensitivities. A multiplier of 0.19 on `endurance` means one
more percent of required endurance costs about 0.19 % of the objective, scaled.

**Checked against closed forms** (`tests/test_synth.py`):

- Minimum-power CL = sqrt(3 CD0 / k) and best-L/D CL = sqrt(CD0 / k), to 1e-4.
- Hock-Schittkowski problem 71: 17.0140, the published optimum.
- The disk problem's Lagrange multiplier 1/sqrt 2 and its curvature.
- A saddle point is rejected.

## Verification (`synth/verify.py`)

The winner is re-analysed with `performance.analyse` on the fine lattice (12 x 4). Each row
has a tolerance: stall speed 8 %, static margin 3 % MAC, neutral point 4 % MAC, trim speed 10 %,
lift slope 6 %, and Cn_beta and Cl_beta at the trim angle 15 % (better than predicted is
accepted). A miss is printed as `BAD`. The canard's stall is compared one-sided, because
`analyse` stalls on the wing and does not know the canard stalls first.

## Fixes to the shared aerodynamics this work found

- **Induced drag of swept wings.** `vlm.coefficients` summed near-field forces from the
  trailing legs only, which is exact only for unswept wings. A plain 25 deg swept wing came out
  at e = 1.8. It now uses the Trefftz plane. Unswept wings are unchanged. FLX's best L/D falls
  from 17.1 to 12.9, and its endurance from 105 to 92 min: the old report over-promised.
- **Wakes through other surfaces.** A trailing vortex of one surface passing next to another
  surface's control point (a wing's wake in the plane of a boom-mounted fin) induced an
  unbounded velocity. The answer then depended on where the mesh lines fell: lift slope
  8.9 /rad and negative induced drag on one twin-boom design, with the neutral point 25 % MAC
  off even on the fine mesh. Influences between different surfaces now use a vortex core of
  1 % of the MAC. This is enough to bound the singularity, and too small to weaken a junction:
  FLX's winglets move its neutral point by 0.3 mm. Within one surface the lattice is unchanged.

## Honest limits

- The model is linear aerodynamics, with no post-stall, no propeller slipstream and still air.
  Propeller and motor efficiencies are constants.
- The mass model is a set of physical scalings with fixed densities. Weigh real parts and add
  a revision.
- No control-surface sizing or roll-rate requirement. Fin and dihedral are sized for static
  Cn_beta and Cl_beta only. **Dynamic modes** (short period, phugoid, dutch roll, spiral) are
  not yet constraints.
- The coarse lattice reads span efficiency 3-6 % high. The fine-mesh verification reports the
  effect on each design, and the shape of the optimum is insensitive to a constant bias.
- Optimality is local and of the model. Multistart agreement is the evidence for "global".
