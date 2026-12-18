# SwarmNet Ground Control (C++ / Qt 6)

A desktop app for Ubuntu and the project's workspace. It opens on a home panel with three areas (and a shortcut card to Electronics):

| Area | What it is for |
|---|---|
| **Design** | **Aircraft** is one workbench around the aircraft "on the bench" (picked at the top right): **1 · Synthesize** an airframe from a mission (FROM BENCH takes the bench aircraft's own mission and family, so synthesis redesigns it for the same job; the button shows ✓ while runs carry that mission, and putting another aircraft on the bench drops it), **2 · Shape · 3D** the whole aircraft (edit any dimension; it re-meshes and re-analyses live), **3 · Aerodynamics** (vortex lattice and performance) and **4 · Flight test** (six-degree-of-freedom simulation). Every step works on the same aircraft, unsaved edits included. **Fleet:** your **models** (one file per revision), **units** (physical aircraft with a logbook) and **history**. **Build:** **balance**, **airfoils** for CAD, **electronics** |
| **Code & Tests** | **Editor:** a code map that keeps the **onboard core** (backbone), each **extension** (with the hardware it needs), contracts, ground, design, simulator, fleet data and the app apart. **Tests:** Python tests, the scenario battery, the fleet check, lint, and the app's own tests, with pass/fail per job |
| **Operations** | Fly the swarm, **simulated or real**: a simulation is the digital twin of a real mission, so both start from one **Launch** page and share the map, commands, task requests, signed software rollout and the log. Simulation picks a scenario, launches it live, runs its checks headless or records a replay. Real drones has a preflight checklist per unit, generated from its model's hardware and extensions, and a test of the PX4 bridge against its stand-in; the MAVLink link comes in roadmap phase W6 |

The app opens as a **full-screen console**, which is the main way to work it. `F2` (or **▤ GUI** / **▣ CONSOLE**) switches to the plain GUI and back, and the app remembers your choice.

The app draws the console itself, not a system terminal, so commands answer with visual blocks in the scrollback:
- **`map`:** a live, clickable map (click to select drones, right-click to pick a point).
- **`status` and `watch`:** a fleet table with battery bars and link pips; `watch` keeps it live until `Esc`.
- **`analyse`:** the vortex lattice over the planform, plus power and L/D charts.
- **`log` and `history`:** timelines.
- **`models`:** planform thumbnails.
- **`test`:** a live progress block that ends in a large **PASSED** / **FAILED**.

Effects are CRT scanlines and a vignette, a phosphor glow on new output, typewriter text and a boot sequence; `fx off` turns them off.

In **agent** mode a local language model works the app through the same commands, and anything that acts waits for your `y` (or a click on **[Y] RUN**). In the GUI, `F12` drops the console in along the bottom.

Keys:
- **Console:** `F2` switches console and GUI, `Ctrl+L` focuses the input, `PgUp` / `PgDn` scroll, and `Esc` stops a `watch`.
- **GUI:** `1`-`6` on the home panel, `Ctrl+1`-`Ctrl+6` anywhere, and `Home` (or `Ctrl+0`) to return.

![Console](docs/console.png)
![Typing / lists every command](docs/palette.png)
![Console: models, vortex lattice, test run](docs/console-design.png)
![Home (GUI)](docs/home.png)
![Design: aerodynamics](docs/aero.png)
![Operations: one drone selected](docs/operations.png)

**Look:** a clean, dark operations console.
- **Palette:** a charcoal floor (`#111315`) with panels lifted one step (`#191C1F`) and off-white type. Mint (`#87FA9C`) marks what is live, what is selected and every control that sends a command. Amber (`#FEC133`) marks caution: degraded drones, uncertain estimates and terrain where map-matching is blind. Signal orange (`#F2692E`) marks threats and danger. Cyan (`#5CE1E6`) is kept for measured data: radio links, the ruler, a chart's second series.
- **Navigation:** an icon rail on the left switches areas (home, operations, simulator, testing, code, field, design; `Ctrl+0`–`Ctrl+6` still work), with the menu and the console at its foot. The strip along the top names the open area and carries chips for the mission state, the clock and the link.
- **Operations:** the map takes the whole area and the panels float over it as frosted glass, a blurred copy of the map under a translucent tint with a hairline edge. On the left: the mission card (`OP: NAME`, its phase, drones up, degraded navigation, threats and tracks, requests waiting) and the mint **AI assistant** panel (the local model's state, the scenario's brief and the latest events worth reading; click it to open the console). On the right: the fleet, then the command panel while drones are selected and the request panel while a request waits. In a narrow window the left panels step aside for the map. Everything that scrolls (events, audit, backend output) is on the **Log** tab.
- **Map:** contour lines traced from the simulator's own terrain (its featureless zones read as water, with a glowing shoreline), chips across the top (view, cursor coordinates, scale), bracket corners on the operating area and a mint target ring on the ground station. Each drone is a dark square tile with bracket corners in its state colour and a white caption tag: a dome for multirotors and hovering quadplanes, an aircraft outline along the heading for drones on a wing. Blind terrain is an amber dotted sector with a leader line to a card, and a single selected drone gets a glass stats card. The toolbar along the bottom holds layers, ruler and fit, the mission timeline (a tick for every warning, the playhead in mint) and zoom.
- **Panels and type:** panels have 4 px corners and one cut corner. A panel waiting for the operator gets a mint edge bar and a filled mint badge. Icons are line drawings on a 24-unit grid with a 1.5 px stroke. Charts use ruler axes with minor ticks, "+" grid marks and a soft wash under the lead series. The interface is set in Chakra Petch; the console and code are set in IBM Plex Mono. Both are bundled under the SIL Open Font License.
- **Cursors:** a large arrow everywhere, and a 56 px mint crosshair over the map.
- **Motion:** one slow radar sweep, which **≡ → Radar sweep** (or `S`) turns off.

## Build and run

```bash
sudo apt install -y qt6-base-dev qt6-base-dev-tools libgl-dev libssl-dev cmake g++
cmake -S gcs -B gcs/build -DCMAKE_BUILD_TYPE=Release
cmake --build gcs/build -j
./gcs/build/swarmnet-gcs
```

The Python side must be set up as in the main README (`pip install -e ".[dev]"` in `.venv`). The app finds the repo by walking up from its binary.

### On Windows

Either download `swarmnet-gcs-windows` from the latest CI run (Actions → ci → Artifacts) and unzip it into `gcs\dist` of your checkout, so the app can walk up to the repo, or build it yourself:

1. Install Visual Studio 2022 (Desktop development with C++, which brings CMake and Ninja), Qt 6.8 for MSVC 2022 64-bit (Qt online installer), and OpenSSL 3 (`winget install ShiningLight.OpenSSL.Dev`).
2. In a "x64 Native Tools Command Prompt for VS 2022":

```bat
set PATH=C:\Qt\6.8.3\msvc2022_64\bin;C:\Program Files\OpenSSL-Win64\bin;%PATH%
cmake -S gcs -B gcs\build -G Ninja -DCMAKE_BUILD_TYPE=Release -DCMAKE_PREFIX_PATH=C:\Qt\6.8.3\msvc2022_64 -DOPENSSL_ROOT_DIR="C:\Program Files\OpenSSL-Win64"
cmake --build gcs\build
gcs\build\swarmnet-gcs.exe
```

Adjust the Qt and OpenSSL folders to where they were installed. To run the app outside that prompt, `windeployqt gcs\build\swarmnet-gcs.exe` copies the Qt DLLs next to it (and copy `libcrypto-3-x64.dll` from OpenSSL's `bin`). The app uses `.venv\Scripts\python.exe`, else `python` on PATH.

## How it fits together

```
swarmnet-gcs (C++/Qt)  --HTTP(S) + session token-->  python -m swarmnet.sim.swarm.live  -->  swarm (simulated now, real later)
        \--- starts/stops it as a child process, runs tools/*.py and pytest via the repo's .venv
```

The app is a client of the ground station's API, the same one the browser viewer uses. The server enforces roles, two-factor login and the audit log, so the app cannot bypass them; it only shows the buttons a role may use.

## Terminal

```
› sim start winged speed 5        # fly the winged swarm live (log in when asked)
› status                          # every drone: model, navigation, battery, mode, position, link
› goto D11,D12 900 900 alt 80     # several drones, exact point and altitude (wings loiter there)
› orbit D31 1200 600 r 200 for 90
› hold D21 · rtb all · resume sel · flight D13 speed 14
› tasks · approve 1
› analyse FLX rev 1               # vortex lattice: numbers here, charts in Design
› test pytest · test scenarios    # output streams into the terminal
› layer satellite · truth on · area design
› map · watch · models · history FWX · log FWX-01 · fx off · gui
```

Type **`/`** to see every command with a one-line description. The list filters as you type (`/ag` shows only the agent commands) and disappears when the `/` is deleted. `↑`/`↓` pick an entry, `Tab`, `Enter` or a click fills it in, and while you type a command's arguments the list shows what they should be.

Drone ids are written `D11,D12`, `11,12`, `sel` (the map selection) or `all`. Several commands can go on one line, separated by `;`. `↑` brings back earlier commands (kept between sessions), and `Tab` completes a word. Warnings and operator actions from the live run scroll by in the terminal, and the header shows the latest event and the mission clock.

### Local language model (agent mode)

Click **AGENT** in the terminal header, or type `agent on`. Plain text then goes to a local model, and `/command` still runs a command yourself.

**Server:** the app talks to any OpenAI-compatible server on your machine: Ollama (default `http://127.0.0.1:11434`), llama.cpp's `llama-server`, LM Studio (`:1234`) or vLLM. Nothing leaves the machine unless you point it elsewhere. For example, with Ollama:

```bash
curl -fsSL https://ollama.com/install.sh | sh
```

```bash
ollama pull qwen2.5:7b-instruct
```

**Settings:** `agent url http://127.0.0.1:1234` and `agent model <name>` change the server and model, and `agent models` lists what the server offers. Each setting is remembered.

**The model runs only while it is needed:**
- **Starting:** switching to agent mode, or asking something while no server answers, starts the server. The app runs `ollama serve` if Ollama is installed, or your own command (`agent server llama-server -m ~/models/qwen.gguf --port 8080`, together with `agent url http://127.0.0.1:8080`). A question asked meanwhile waits and is sent once the server is up.
- **Downloading:** with Ollama, a model that isn't downloaded yet triggers a question first: **DOWNLOAD MODEL [Y/N]** (several GB, once). The download runs as a progress block.
- **Stopping:** `agent stop` or **■ STOP MODEL** in the header shuts the server down and frees its memory. For a server SwarmNet did not start (an Ollama system service, say), it only unloads the model and leaves the server running.
- **Idle:** a server SwarmNet started also stops after 15 minutes unused (`agent idle <minutes>`, `0` turns this off), and always when the app closes.
- **Status:** the header shows the state (○ OFF · ◌ STARTING · ● UP), and `agent status` shows the details.

**Tools:** the model gets ten tools:
- get the status, command drones, approve or reject a task;
- list scenarios and start one;
- list models, analyse a model;
- run tests, switch view;
- run a terminal command.

Each tool call is turned into a terminal command and shown as `▸ hold D21`. It then runs through the same code path as a typed command, so the server's role checks and audit log apply.

**Safety:** commands that act wait for your `y/N`. These are drone commands, task decisions, pause, starting or stopping a simulation, tests, and log in or out. `agent auto on` lets the agent act without asking, except **declaring a drone lost**, which always asks. The model cannot change the agent's own settings.

## Design area

Everything here is computed by `python -m swarmnet.design` (the same code the tests use), from the files in `fleet/`.

**The aircraft workbench.** One aircraft is on the bench at a time; the picker at the top right of the Aircraft stage chooses it, a synthesis result opened in 3-D replaces it (shown as unsaved), and **Flight test** or **Analyse aerodynamics** on a model puts that revision on it. The 3-D step edits it; aerodynamics and flight test always run on what is on the bench, edits included (the edited text goes to the tools on stdin), and re-run when you come back to them after a change.

- **Flight test** (`python -m swarmnet.design flighttest|fly`, `sixdof.py`). A rigid-body six-degree-of-freedom model built from the design's own vortex-lattice derivatives (the control derivatives from each control surface's strips), the analysis drag polar, the inertia build-up and the propulsion, with every wing and tail strip stalling on its own past the stall (Viterna–Corrigan lift and drag at the strip's own angle and dynamic pressure, so a wing can drop and a spin can start), first-order servos and Dryden turbulence. The **test card** gives the trim, the trimmed level-flight envelope, the five dynamic modes linearised from the nonlinear model, MIL-F-8785C handling-quality levels, the standard manoeuvres flown hands off, a minute in turbulence with an attitude-hold autopilot, two discrete 1 − cos gusts compared with Pratt's formula, a spin entry (turns, rates, height lost, hands-off recovery time), a developed spin (pro-spin held 10 s: its type, turn rate, angle of attack, attitude and sink rate against a falling flat plate and a dive, then the turns and height the standard recovery takes), power effects (the props' jet and swirl, the trim at cruise and full power against power off: elevator, aileron, rudder, bank; how much harder the elevator works at full throttle), and ground effect (level trims at a tenth, a quarter and half a span: drag, angle of attack, elevator; and a hands-off glide to the ground with and without it, ending in a belly landing: the parts that touch, peak ground load, slide on grass, prop strike). **Fly** runs one manoeuvre (doublets, phugoid, stall and release, spin entry, developed spin, glide to land, steps, take-off) with charts of attitude, airflow and load, speed and height, and the controls. Checked against the linear modes (`synth/dynamics.py`), the performance report and Pratt's formula with pitch frozen; past the stall, roll damping reverses (autorotation) and a rudder nudge drops a wing (`tests/test_sixdof.py`). Ground effect comes from the vortex lattice with its mirror image in the ground (`design/ground.py`), checked against Wieselsberger's formula and Hoerner's fit (`tests/test_ground.py`). A deflected control surface moves its strips' zero-lift angle and stall (an aileron loses power past the stall). Power effects come from actuator discs placed from the design's `[propulsion]` block (`x`, `y`, `z`, `rotation`, `down_thrust_deg`, `right_thrust_deg`; `model.prop_discs`): the jet and swirl enter the vortex lattice as onset flow (`design/slipstream.py`), with the torque reaction and the thrust line, so a single prop trims with rudder and aileron and drops a wing when the power comes off at the stall, checked against momentum theory and the lattice itself (`tests/test_slipstream.py`). The fins stall in strips like the wing (directional stability levels off past about 15° of sideslip) and the fuselage adds its viscous cross-flow drag (Allen and Perkins, from the body shape the 3D model draws), so a held spin settles into a steady one and its recovery is flown (`tests/test_sixdof.py`). The props' own blades are summed element by element (`propeller.py`): their normal force and thrust offset (P-factor) when the air crosses the disc, and their spin's gyroscopic moment, with the blade area set so the static thrust coefficient is the one the slipstream assumes (`tests/test_propeller.py` checks the sums against the classical untwisted-blade results); a tractor prop costs a little static margin, a pusher adds some. A stalled tailplane's wake blankets the fin strips in its path (the tail's chord swept along the flow, the geometry of NASA's tail-damping criterion), taking yaw damping and rudder at spin angles of attack; held spins still settle steep, below where the wake reaches the fin, so a flat spin is not predicted (pinned by a test). Not modelled: the jet bending with the downwash. The airframe meets the ground at the outermost points of its own 3D model (the convex hull of the skin `geometry.build` makes), each a spring and damper with Coulomb friction on grass; the prop disc's rim only reports a strike. Resting, the ground carries the weight, and a slide stops in v²/(2μg) (`tests/test_contact.py`); a banked touchdown catches a wingtip and ground-loops. A revision with `[[gear]]` (axle station and height, a pair or one wheel, diameter, steering, brakes, mass) rolls on its wheels instead: each is a spring and damper sized for its share of the weight, with rolling and braking friction and a tyre side force that grows with the slip angle; the nose or tail wheel steers with the rudder. The **runway** section of the card flies the take-off (full power from rest, nose held down to rotation at 1.1× the stall speed, then the climb attitude: rotate and lift-off speeds and distances, distance over 15 m, tail or prop strike) and the landing (the glide, an exponential flare onto the main wheels, three-point for a tail-dragger, then the brakes: sink rate, peak g, roll-out). **Fly** has *Take-off*, and *Glide to land* uses the landing pilot when there are wheels. Checked against the lever rule, the coast-down distance v²/(2μg), the steered turn r = V tan δ / L and the textbook ground roll (`tests/test_gear.py`). FWX from revision 3 has a tricycle gear. **Configuration in SHAPE · 3D** (`design/configure.py`; console `configure <CODE> [add KIND] [remove N] [margin PCT] [vh X] [vv Y]`): *Add surface* puts on a stabiliser, fin, V-tail (in place of the stab and fin, its dihedral from the two projections, Purser and Campbell), canard or winglets, sized for the textbook tail volumes against this wing (V_h 0.45, V_v 0.035, canard 0.12) with an estimated mass item; *Remove* on each surface takes it off with its estimated mass; *Size tails* scales the tails to those volumes, or the stab for an 8, 10 or 15 % static margin through the vortex lattice (a V-tail keeps its vertical share). The Propulsion section moves and sizes the prop (station, height, diameter, down and right thrust, static thrust, power) where the analyses put it, and the analysis shows the tail volumes and the weathercock derivative Cn_β. Every change re-meshes, re-analyses and flies on the same aircraft, unsaved until **Save revision**. **Tune in SHAPE · 3D** (`design/tune.py`; console `tune <CODE> [endurance|range|glide|stall]`): the synthesis optimiser run on the aircraft on the bench. It moves the wing span and chord (±20 % and ±25 %; taper, sweep and the root quarter chord kept, tip parts following), the stab area and the battery station to make endurance, range, best glide or the stall speed as good as it can be, with the static margin kept at 5–15 %, the stall speed no higher, half the weathercock stability and a horizontal tail volume of at least 0.30. The structure it adds or saves is booked as one estimated mass item, and the optimiser's certificate (KKT point / strict local minimum) shows with the result under the analysis. **The mission it is for** (`design/requirements.py`; console `mission <CODE> [hold|clear]`) travels in the revision as `[mission]`: synthesis writes the mission it designed to, and *Hold it to today's figures* in the Mission section records one for any aircraft. The analysis then lists every requirement, met or missed (endurance at the cruise speed or at loiter, range, stall speed, span, climb, top speed, mass, booked payload), after every edit, and Tune keeps to it: its span and stall limits, and its other requirements as constraints. **Wing loads** (`design/loads.py`; console `loads <CODE> [g N]`): the lattice's span loading at a pull-up at the manoeuvring speed, a push-over and the 50 ft/s gusts at the cruise speed (stall-capped) gives the shear, bending and torsion along the span; the analysis shows the margin of the spar the 3D model draws at the mission's load factor (4 g without one), the load factor it is good to, and the tip deflection, with the wing's own mass relieving it. Its static aeroelasticity comes from the same lattice (`design/aeroelastic.py`): the skin of the mission's build material (printed by default) and the spar caps make a closed cell whose shear centre is the elastic axis; the speeds at which the wing would diverge or its ailerons reverse are listed with how effective the ailerons still are at cruise, and the wing's flutter speed and frequency (its bending and torsion modes in Theodorsen's unsteady flow, root clamped) next to them; the mission check asks for all three to be clear of 1.2 V_D. The load cases are flown on the flexible wing (its twist, and a swept wing's bending, move the lift along the span), and the tip deflection row adds the tip's elastic twist in the pull-up. The analysis flies the **trimmed polar**: at every speed the elevator (elevons on a flying wing) holds zero pitching moment about the CG, so a forward CG or a reflexed flying wing pays its trim drag in the endurance, range and L/D shown, and the elevator it takes at loiter is listed. **Landing gear in SHAPE · 3D:** *Tricycle*, *Tail-dragger* or *None* lays out a gear for the aircraft on the bench, edits included (`design/gear.py`; console `gear <CODE> [tricycle|taildragger|none]`, `python -m swarmnet.design gear CODE --layout KIND`): the mains placed for a 15° tip-back angle and a light nose wheel (about 12 % of the weight), or for a 12° three-point attitude with the CG about 20° behind the mains; the track for an overturn angle of 50° (at most 63°); leg length for the prop's tips (15 % of its diameter) and the belly over the ground; wheel sizes and gear mass from the weight. Each leg then has its station, axle height, half-track and wheel diameter to edit, and the analysis shows the nose or tail wheel's load, the tip-back or CG angle, overturn, prop clearance (tail up for a tail-dragger), the tail-strike angle and the wheels' drag area; the fleet check reports a gear that sits on its tail, noses over or strikes. Laid-out gear on every design takes off and lands without a strike, and a tail-dragger brakes only to half its nose-over deceleration with the stick held back (`tests/test_gear_layout.py`). It stays unsaved until **Save revision**. **Watch in 3D** (console: `replay`) plays the last run on the SHAPE · 3D model in real time: it turns about its CG to the run's attitude (heading relative to the start), each control surface moves by its role from the elevator, aileron and rudder channels, the props turn with the throttle, and a run that ends on the ground comes down onto the floor grid; a chip shows time, airspeed, height, α and bank. The frame and hinge-sign mapping is `src/FlightPose.h`, checked in `tests/test_core.cpp`.

- **Models.** Each model has a top-view drawing with the centre of gravity, plus its surfaces, mass breakdown, hardware, and extensions (with any missing hardware flagged), and the findings of the fleet check. **New model** copies a template or one of your models. **New revision** copies the latest revision to the next number. Both open the file in Code.
- **Units · logbook.** Each physical aircraft has a timeline: built, flights (with hours), software, repairs, incidents, parts. **New unit** picks the tail number and swarm node id; **Add log entry** appends to the unit's file.
- **Aerodynamics.** The report shows:
  - the vortex lattice drawn over the planform, each panel coloured by how close its strip is to stalling, with the neutral point;
  - power needed and L/D against speed, lift and pitching moment against angle of attack, and spanwise loading against the stall limit;
  - stall, hands-off trim, best glide, loiter power, endurance, range, top speed, climb and turn radius;
  - static margin, Cn_β and Cl_β, and hover power for a quadplane.
- **Design history.** Every revision with what changed and its effect on endurance, stall speed, static margin and L/D.

## Operations tabs

| Tab | What it does |
|---|---|
| **Launch** | **Simulation** or **Real drones**. Simulation: pick a scenario and speed, **Launch**, **Stop**, run its checks or record a replay. Real drones: pick a unit and read its preflight checklist. |
| **Map** | Map (ground picture, or simulation truth) over satellite imagery or the simulator's terrain: drones, radio links, fused estimates. Fleet list (state and battery). Commands for the selected drones, with exact parameters. Waiting mission requests to approve or reject. |
| **Software rollout** | Generate the release key (once). Package the current code (`tools/build_release.py`, reproducible tar.gz), sign it (`tools/sign_release.py`) and push it as a canary-first campaign (commander only). Watch each drone download, stage, switch at home, health-check and roll back. |
| **Log** | Events, the audit log, and the output of the backend the app started. Demo passwords and authenticator secrets are filtered out. |

## Commanding drones

Select one drone by clicking it, on the map or in the fleet list. Ctrl/Shift+click adds or removes one, Shift+drag on the map box-selects, and Esc clears. Every command goes to every selected drone, one audited command each.

| Command | What the drone does | Parameters |
|---|---|---|
| **Go to** | flies to the point and hovers there until **Resume**; several drones spread 40 m around it | point, altitude |
| **Orbit** | circles the point, then goes back to its survey | point, radius, time, altitude |
| **Hold** | hovers where it is now until **Resume** | — |
| **Set flight** | keeps this cruise speed and/or altitude from now on | speed, altitude |
| **Return to base**, **Resume** | as named | — |
| **Declare lost** | removed from the quorum; on a secure mesh its keys are revoked (one drone at a time) | — |

The point is a right-click on the map, or typed as metres east (E) and north (N). **Auto** leaves altitude or speed as they are. The drones clamp speed to 2–20 m/s and altitude to 20–150 m. The server passes on only these parameters, and only as numbers.

## The map

The buttons at the top right of the map:
- **+** and **−** zoom, and **Fit** shows the whole area (or use the wheel and double-click).
- **Ruler** (`R`): click a start, then an end, to measure distance and bearing from north. Esc clears it.
- **Layers** picks the imagery and turns overlays on and off: radio links, threats and tracks, and the grid.

There are two kinds of imagery:
- **Satellite** shows Esri World Imagery tiles, fetched on demand and cached on disk (300 MB at most). The simulated world is in local metres, so **Layers → Satellite location…** pins the centre of the operating area to a latitude and longitude. The default is PX4's SITL home in Zurich. Over real hardware the photo shows the real place. In the simulator it is only a backdrop: its lake and woods do not line up with the simulated ones.
- **Sim terrain** shows the simulator's own overhead terrain, the same texture the drones' cameras match against (`GET /api/terrain`).

## Window size

Each area, and each tabbed page inside it, takes its minimum size from the page shown, not the largest page. The window therefore shrinks to roughly 860 × 450, and it opens sized to the screen (at most 1500 × 920), which suits HiDPI laptops. The Operations side column scrolls when the window is short, and the area tabs scroll when it is narrow. `--size WxH` opens at a given size and prints the minimum.

## The ≡ menu and shortcuts

The strip at the top holds the area tabs, the link state, **Pause** (`Space`) and the **≡** menu. The menu holds log in and log out, **Truth view** (`T`), **Radar sweep** (`S`), the satellite location and **App update**. App update checks a folder or an `https://` URL for `manifest.json` and installs only a build that is signed by the release key, matches its SHA-256 and is newer. It swaps the binary atomically, keeping the previous build as `swarmnet-gcs.previous`, and restarts.

In **Operations → Launch → Simulation**, pick a scenario and speed, then **Launch**. The app starts `swarmnet.sim.swarm.live` with throw-away demo accounts (commander, operator, viewer) and, if you have generated one, your release public key, so the drones trust your releases. **Log in…** has a *Use demo account* button. It fills the password and computes the current 2FA code from the demo secret. For real accounts, type the code from your authenticator app.

## Publishing an app update

```bash
cmake -S gcs -B gcs/build -DGCS_VERSION=0.2.0 && cmake --build gcs/build -j
python tools/gcs_publish.py gcs/build/swarmnet-gcs --version 0.2.0 --out gcs/dist --key ~/.config/SwarmNet/swarmnet-gcs/release.key
```

Or use **App update → Publish a new build**. Point running apps at `gcs/dist` (or serve it over HTTPS) and press **Check for updates**.

## Scripting

`--connect URL --demo-login FILE --role commander --tab N --truth --select 2,4 --imagery satellite --design-tab N --analyse CODE --size WxH --terminal "cmd; cmd" --agent-url URL --agent-model NAME --ask "text" --screenshot out.png --after 6` logs in, opens an area (`--tab`: 0 home, 1 design, 2 code & tests, 3 operations, simulated or real), saves a screenshot and quits. `SWARMNET_TERMINAL_ECHO=1` copies the terminal to stderr. CI and the docs screenshots use these options. `--version` prints the compiled-in version (the self-updater relies on it).

## Security notes

- **Release key:** it lives in `~/.config/SwarmNet/swarmnet-gcs/release.key` (mode 0600). Whoever holds it can update every drone and every copy of this app. On a real deployment, keep it offline or on a hardware token, not on the operator's laptop.
- **HTTPS:** start the backend with `--self-signed` (or a real certificate) and pin that certificate in the login dialog.
- **The code editor and backend restart are for development and simulation.** On an operational ground station they should be disabled, or limited to a signed-release workflow.
