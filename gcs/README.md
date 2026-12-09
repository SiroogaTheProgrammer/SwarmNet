# SwarmNet Ground Control (C++ / Qt 6)

A desktop app for Ubuntu that runs and commands SwarmNet: the live operational picture, operator commands, task approvals, signed drone software updates, a built-in code editor, and signed self-updates.

![Operations tab](docs/operations.png)

**Look:** cyber-brutalist, closer to a game HUD than to office software.
- **Palette:** a black void with bone-white type. Hacker green (`#00FF41`) marks what is live and every control that sends a command. Orange-red marks threats and danger, and amber marks uncertain estimates. There is no blue anywhere.
- **Minimal by default:** the map takes the screen. Beside it sits the fleet, one line per drone: its worst problem, or its navigation state when it has none. The command panel appears only while drones are selected, and the request panel only while a request is waiting. Everything that scrolls (events, audit, backend output) is on the **Log** tab; the latest event is one line at the bottom of the window.
- **Map:** sparse dots, scanlines, the radio range as a dotted ring, and bone domes for your own drones, over optional imagery. No axis labels or range rings. A single selected drone gets a two-line callout. The truth view is flagged with hazard stripes.
- **Frames and type:** square "plates" with `+` ticks at the corners, The mission clock, bottom right, is a hand-drawn 5×7 dot-matrix display. Everything else is set in IBM Plex Mono, bundled under the SIL Open Font License.
- **Cursors:** a large arrow everywhere, and a 56 px green crosshair over the map.
- **Motion:** one slow radar sweep, which **≡ → Radar sweep** (or `S`) turns off.

## Build and run

```bash
sudo apt install -y qt6-base-dev qt6-base-dev-tools libgl-dev libssl-dev cmake g++
cmake -S gcs -B gcs/build -DCMAKE_BUILD_TYPE=Release
cmake --build gcs/build -j
./gcs/build/swarmnet-gcs
```

The Python side must be set up as in the main README (`pip install -e ".[dev]"` in `.venv`). The app finds the repo by walking up from its binary.

## How it fits together

```
swarmnet-gcs (C++/Qt)  --HTTP(S) + session token-->  python -m swarmnet.sim.swarm.live  -->  swarm (simulated now, real later)
        \--- starts/stops it as a child process, runs tools/*.py and pytest via the repo's .venv
```

The app is a client of the ground station's API, the same one the browser viewer uses. The server enforces roles, two-factor login and the audit log, so the app cannot bypass them; it only shows the buttons a role may use.

## Tabs

| Tab | What it does |
|---|---|
| **Operations** | Map (ground picture, or simulation truth) over satellite imagery or the simulator's terrain: drones, radio links, fused estimates. Fleet list (state and battery). Commands for the selected drones, with exact parameters. Waiting mission requests to approve or reject. |
| **Drone software** | Generate the release key (once). Package the current code (`tools/build_release.py`, reproducible tar.gz), sign it (`tools/sign_release.py`) and push it as a canary-first campaign (commander only). Watch each drone download, stage, switch at home, health-check and roll back. |
| **Code** | Edit SwarmNet's files (Python, TOML scenarios, docs) with line numbers and highlighting; save (atomic); run the tests or a scenario; restart the backend so the running simulation uses the new code. |
| **App update** | Check a folder or an `https://` URL for `manifest.json`. Install only a build that is signed by the release key, matches its SHA-256 and is newer; swap the binary atomically (the previous build is kept as `swarmnet-gcs.previous`) and restart. |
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

## The ≡ menu and shortcuts

The strip at the top keeps only the tabs, the link state, **Pause** (`Space`) and the **≡** menu. The menu holds log in and log out, **Truth view** (`T`), **Radar sweep** (`S`), the satellite location and the simulated backend.

Pick a scenario and speed, then **Start**. The app starts `swarmnet.sim.swarm.live` with throw-away demo accounts (commander, operator, viewer) and, if you have generated one, your release public key, so the drones trust your releases. **Log in…** has a *Use demo account* button. It fills the password and computes the current 2FA code from the demo secret. For real accounts, type the code from your authenticator app.

## Publishing an app update

```bash
cmake -S gcs -B gcs/build -DGCS_VERSION=0.2.0 && cmake --build gcs/build -j
python tools/gcs_publish.py gcs/build/swarmnet-gcs --version 0.2.0 --out gcs/dist --key ~/.config/SwarmNet/swarmnet-gcs/release.key
```

Or use **App update → Publish a new build**. Point running apps at `gcs/dist` (or serve it over HTTPS) and press **Check for updates**.

## Scripting

`--connect URL --demo-login FILE --role commander --tab N --truth --select 2,4 --imagery satellite --screenshot out.png --after 6` logs in, opens a tab, saves a screenshot and quits. CI and the docs screenshots use these options. `--version` prints the compiled-in version (the self-updater relies on it).

## Security notes

- **Release key:** it lives in `~/.config/SwarmNet/swarmnet-gcs/release.key` (mode 0600). Whoever holds it can update every drone and every copy of this app. On a real deployment, keep it offline or on a hardware token, not on the operator's laptop.
- **HTTPS:** start the backend with `--self-signed` (or a real certificate) and pin that certificate in the login dialog.
- **The code editor and backend restart are for development and simulation.** On an operational ground station they should be disabled, or limited to a signed-release workflow.
