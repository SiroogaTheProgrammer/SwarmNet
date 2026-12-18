# SwarmNet: notes for AI assistants

Read `README.md`, `docs/ARCHITECTURE.md` and `docs/EXTENSION_CONTRACT.md` first. The original project brief is `docs/MEGA_PROMPT.md`.

## Commands
- `pip install -e ".[dev]"` (use `.venv/`)
- `pytest`: unit, architecture and scenario tests. Must pass before any commit.
- `ruff check .`
- `python -m swarmnet.sim scenarios --compare -v`: scenario battery (single-drone and swarm); exit 1 on a failed check.
- `python -m swarmnet.sim scenarios/swarm_contested.toml --record out/swarm_contested.json` then `python -m swarmnet.ground.viewer out/swarm_contested.json`: record and replay a swarm run.
- `python -m swarmnet.sim.swarm.live scenarios/swarm_cyber.toml --speed 5 --demo-users`: live run with operator login (password + TOTP code) and commands; add `--self-signed` for HTTPS.
- `tools/px4_sitl.sh build|start|stop` then `python -m swarmnet.sim.px4_run --listen 127.0.0.1:14540`: fly one drone on real PX4 SITL in Docker (`--fake` uses the built-in stand-in). `SWARMNET_PX4=1 pytest tests/test_px4.py` runs the real-PX4 test.
- `tools/gz_sitl.sh build|start|stop` then `python -m swarmnet.sim.px4_run --gazebo --listen 127.0.0.1:14540`: PX4 + Gazebo with the SwarmNet terrain and a downward camera; `SWARMNET_GZ=1 pytest tests/test_gazebo.py` flies it.
- `cmake -S gcs -B gcs/build && cmake --build gcs/build -j && ./gcs/build/swarmnet-gcs`: the C++/Qt 6 desktop ground-control app (needs `sudo apt install qt6-base-dev qt6-base-dev-tools libgl-dev libssl-dev`); `ctest --test-dir gcs/build`. It talks to the live server API only; keep role checks server-side.
- `python tools/sign_release.py keygen|sign|verify`: offline release signing for software updates.
- `python tools/train_uav_classifier.py`: retrain the small-UAV classifier (writes `extensions/small_uav/model.json`); `--check` evaluates the committed model. Retrain whenever the EO renderer or `track_features` changes.

- `python -m swarmnet.sim scenarios/swarm_winged.toml -v`: the winged swarm (fixed-wing, flying wing, quadplane from `fleet/`); scenario drones take `unit = "TAIL"` or `model = "CODE"`.
- `cad/.venv/bin/python cad/twx/parts.py --check` (or `cad/stx/parts.py`): printable TWX / STX parts (build123d, STEP + STL + BOM, overlap check) from `fleet/models/<CODE>`; shared helpers in `cad/airframe.py`; setup in `cad/README.md`. CAD has its own venv; never add build123d to the project.
- `cad/.venv/bin/python cad/minis.py`: one-piece balance minis of TWX and STX (hollow fuselage, nose ballast bay, CG dimples) from each design's `shape()` and its fleet CG.
- `python3 cad/slice_mk4.py TWX|STX|minis`: slice with PrusaSlicer (flatpak) for a Prusa MK4; per-part time and filament in `PRINT.md` next to the STLs.
- `blender --python cad/load_parts.py -- STX`: view a build (TWX default, or `minis`).
- `python -m swarmnet.design dat FOIL.dat --scale 200 [--out DIR]`: split an airfoil `.dat` (Selig or Lednicer, e.g. from airfoiltools.com) into `<name>_top.txt` and `<name>_bottom.txt`, scaled, for SolidWorks "Curve Through XYZ Points" (`design/airfoil_dat.py`). In the app: Design → Airfoils (`gcs/src/AirfoilBench.cpp`, `--airfoil FILE`) and the console's `airfoil <file.dat> [scale S] [out DIR]`.
- `python -m swarmnet.design flighttest CODE` / `fly CODE --maneuver stall|spin|developed-spin|landing [--height H] [--turbulence light] [--autopilot]`: the six-degree-of-freedom flight test (`design/sixdof.py`, checked against `synth/dynamics.py`, the performance report and Pratt in `tests/test_sixdof.py`). Past the stall each wing/tail strip stalls on its own (`StallStrip`, Viterna); attached flight must stay the lattice's (tested). Fins stall in strips too (`StallStrip.vertical`) and the fuselage adds Allen–Perkins cross-flow (`body_crossflow`/`body_forces`), so `developed_spin` settles and recovers; the stalled tailplane's wake blankets fin strips in its path (`tail_shade`, `tests/test_tail_wake.py`), but held spins settle steep, under the angle where it reaches the fin, so no flat spin (a known blind spot, tested). Ground contact: the 3D model's outermost skin points (`contact_points`, from `geometry.build`) are springs with friction, so runs end in a belly landing (`Result.touchdown`), checked against statics and v²/(2μg) in `tests/test_contact.py`. Ground effect: `vlm.build(..., ground_z=)` image lattice and `design/ground.py`, checked against Wieselsberger in `tests/test_ground.py`. Power effects: props from `[propulsion]` (`model.prop_discs`), slipstream jet and swirl on the lattice (`design/slipstream.py`), torque and thrust line, and the blades' normal force, P-factor and gyroscopic moment (`design/propeller.py`, blade elements, checked against closed forms in `tests/test_propeller.py`); asymmetric aircraft trim in six axes; `aero_model(..., power_effects=False)` is what `synth.dynamics` describes (`tests/test_slipstream.py`). In the app: Design → Aircraft → Flight test ("Watch in 3D" replays the run on the 3D model: attitude, surfaces, props, touchdown; the maths is `gcs/src/FlightPose.h`, unit-tested), and the console's `fly <CODE> [maneuver M] [turbulence X]` and `replay`.
- `python -m swarmnet.design check|list|show|history|unit|analyse [NAME] [--json]`: the fleet registry (`fleet/models/<CODE>/rev-NNN.toml`, `fleet/units/<TAIL>.toml`) and the vortex-lattice + performance report. The app's Design area calls these.

## Invariants
- Dependency rule (enforced by `tests/test_architecture.py`): extensions -> contracts only; backbone -> contracts; ground -> backbone + contracts; design -> contracts; sim -> ground + backbone + design + contracts. Never weaken the test to make an import pass.
- `contracts`, `backbone`, `ground` and `design` are standard-library only. The one exception (`cryptography` in `backbone/comms/security.py`, ADR 0004) is listed in `THIRD_PARTY_EXCEPTIONS`; adding another needs the owner's approval and an ADR.
- Messages on a node's bus can come from other nodes: on-drone consumers check `node_id`. The bridge's accept list keeps drones need-to-know.
- Fused estimates and the navigation filter report an honest sigma (tested). Swarm checks test "truth within k·σ". Check new swarm behaviour across several seeds, not one.
- Operator actions go through `GroundStation.command`/`approve`/`reject` (role check + audit). Never add a path that bypasses them.
- The app's local-model agent acts only through `MainWindow::runCommand` (the terminal's path). Acting commands wait for the operator's y/N unless they turned on auto-approve; declaring a drone lost always asks; the agent may not change its own settings.
- Any change to `contracts/` bumps `CONTRACT_VERSION` and adds a changelog line in `docs/EXTENSION_CONTRACT.md`.
- Backbone code reads time only from an injected `Clock`. Sims are deterministic for a given seed.
- Every new behaviour gets a scenario (`scenarios/*.toml` with `[checks]`) or a unit test. Attack behaviour exists only in simulation.
- Drone designs are data in `fleet/`, never code. Never edit a model revision that a unit is built to; add the next revision. Aerodynamics changes are checked against the analytic cases in `tests/test_design.py`.
- Be honest about limits: document blind spots as tests (see `test_slow_drag_below_drift_bound_is_a_known_blind_spot`).
- Work in phases (`docs/ROADMAP.md`); scaffold one phase at a time.
