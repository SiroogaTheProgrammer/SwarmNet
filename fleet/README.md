# Fleet

Your drone **models** (designs) and **units** (physical aircraft). The desktop app's **Design**
area shows them; `python -m swarmnet.design check` validates them.

- `models/<CODE>/rev-NNN.toml`: one file per design revision. Never edit an old revision that a
  unit is built to; copy it to the next number and change that.
- `units/<TAIL>.toml`: one physical aircraft: its model and revision, the swarm `node_id` it
  flies as, its status and its logbook (`[[log]]` entries, oldest first).

`FWX`, `FLX` and `QPX` are templates for a conventional fixed-wing, a flying wing and a
quadplane; `FWX-01` is an example unit. Copy them for your own designs and delete them when
you no longer need them.

Hardware `provides` names: `imu`, `baro`, `compass`, `gnss`, `camera.down` (map-matching),
`camera.eo` (sky/forward camera for drone detection), `sdr`, `radio.mesh`, `radio.ranging`
(UWB), `compute`. Extensions list what they need in `requires_sensors`; `check` reports any
model that runs an extension without the hardware for it.
