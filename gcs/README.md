# SwarmNet Ground Control (C++ / Qt 6)

A desktop app for Ubuntu that runs and commands SwarmNet: the live operational picture, operator commands, task approvals, signed drone software updates, a built-in code editor, and signed self-updates.

![Operations tab](docs/operations.png)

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
| **Operations** | Map (ground picture, or simulation truth): drones, radio links, sectors, fused estimates. Fleet table (navigation integrity, link, sectors, battery, software version, status). Commands: return to base, resume, investigate a right-clicked point, declare lost. Mission task requests to approve or reject. Events and audit log. |
| **Drone software** | Generate the release key (once). Package the current code (`tools/build_release.py`, reproducible tar.gz), sign it (`tools/sign_release.py`) and push it as a canary-first campaign (commander only). Watch each drone download, stage, switch at home, health-check and roll back. |
| **Code** | Edit SwarmNet's files (Python, TOML scenarios, docs) with line numbers and highlighting; save (atomic); run the tests or a scenario; restart the backend so the running simulation uses the new code. |
| **App update** | Check a folder or an `https://` URL for `manifest.json`. Install only a build that is signed by the release key, matches its SHA-256 and is newer; swap the binary atomically (the previous build is kept as `swarmnet-gcs.previous`) and restart. |
| **Backend log** | Output of the backend the app started. Demo passwords and authenticator secrets are filtered out. |

## Toolbar

Pick a scenario and speed, then **Start backend**. The app starts `swarmnet.sim.swarm.live` with throw-away demo accounts (commander, operator, viewer) and, if you have generated one, your release public key, so the drones trust your releases. **Log in…** has a *Use demo account* button. It fills the password and computes the current 2FA code from the demo secret. For real accounts, type the code from your authenticator app.

## Publishing an app update

```bash
cmake -S gcs -B gcs/build -DGCS_VERSION=0.2.0 && cmake --build gcs/build -j
python tools/gcs_publish.py gcs/build/swarmnet-gcs --version 0.2.0 --out gcs/dist --key ~/.config/SwarmNet/swarmnet-gcs/release.key
```

Or use **App update → Publish a new build**. Point running apps at `gcs/dist` (or serve it over HTTPS) and press **Check for updates**.

## Scripting

`--connect URL --demo-login FILE --role commander --tab N --truth --screenshot out.png --after 6` logs in, opens a tab, saves a screenshot and quits. CI and the docs screenshots use these options. `--version` prints the compiled-in version (the self-updater relies on it).

## Security notes

- **Release key:** it lives in `~/.config/SwarmNet/swarmnet-gcs/release.key` (mode 0600). Whoever holds it can update every drone and every copy of this app. On a real deployment, keep it offline or on a hardware token, not on the operator's laptop.
- **HTTPS:** start the backend with `--self-signed` (or a real certificate) and pin that certificate in the login dialog.
- **The code editor and backend restart are for development and simulation.** On an operational ground station they should be disabled, or limited to a signed-release workflow.
