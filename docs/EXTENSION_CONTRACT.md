# Extension contract (v0.3)

An extension is a Python package that subclasses `swarmnet.contracts.Extension`. It imports **only** from `swarmnet.contracts`. Copy [`src/swarmnet/extensions/hello`](../src/swarmnet/extensions/hello/__init__.py) to start a new one.

## Manifest

```python
manifest = Manifest(
    name="gnss_mapping", version="0.1.0", contract="0.1",
    consumes=(NAV_POSE, NAV_INTEGRITY, SENSOR_GNSS),
    produces=(EXT_DETECTIONS, EXT_ALERTS, TASK_REQUESTS),
    requires_sensors=("gnss.raw",),
    capabilities=("gnss.interference_map",),
    config_schema={"min_confidence": 0.5},   # every config key, with its default
)
```

The runtime enforces the manifest:
- `contract`: the major version must match the runtime's, or loading is refused.
- `consumes` / `produces`: subscribing or publishing outside these lists raises `ContractError`, and the extension is marked FAILED.
- `config_schema`: unknown config keys are refused at load time.

## Where an extension runs

The same contract works on a drone and on the ground station. Each node has its own runtime. A mission often has two halves:

| Mission | Drone half (observes) | Ground half (fuses) |
|---|---|---|
| E2 GNSS interference | `gnss_observer` | `gnss_mapper` |
| E3 small UAVs | `small_uav_detector` | `bearing_triangulator` |

Scenarios choose with `where = "drone"` or `where = "ground"`.

**Messages on your bus may come from other nodes.** The ground station receives everything relayed from the mesh. Drones only accept what they need (peers' heartbeats, assignments, the mission). An extension that cares about *its own* drone must check `msg.node_id == ctx.node_id`. A ground-side fuser should skip its own outputs (`d.node_id == ctx.node_id`) and expect duplicates and late arrivals: store-and-forward delivers reports after link outages, so de-duplicate by `(node_id, kind, stamp)`.

## Lifecycle

`configure(ctx)` → `activate()` ⇄ `deactivate()` → `shutdown()`. Subscribe in `configure`. Callbacks are delivered only while the extension is active. If any hook or callback raises, *that extension* is marked FAILED and detached. Everything else keeps running.

## What `ctx` offers

| | |
|---|---|
| `ctx.node_id` | this node's id (drones 1..N, ground station 0) |
| `ctx.now()` | node clock (simulated or real) |
| `ctx.config` | merged config (defaults plus overrides) |
| `ctx.log` | logger |
| `ctx.subscribe(topic, cb)` | declared topics only |
| `ctx.publish(topic, msg)` | declared topics only; the payload type is checked |
| `ctx.every(interval_s, cb)` | run `cb` on a schedule (node clock); for periodic fusion, re-publishing, timeouts |

Every callback is timed. `manifest.max_cpu_fraction` is CPU seconds per real-time second. Above it the extension shows as DEGRADED, and if the node enforces budgets, callbacks beyond the per-window allowance are shed.

To make the swarm *do* something (move, re-task, add a sensor pass), publish a `TaskRequest`. The backbone decides whether and which drone does it. Extensions never command flight.

## Standard outputs

- `Detection`: something sensed (position and/or bearing, sigma, confidence, sensor pose, a reference to recorded evidence, and kind-specific `attributes`). A fused product uses `attributes["cluster"]` as a stable id and `attributes["ttl_s"]` for how long the ground should keep showing it. Report an **honest sigma**: the scenario checks test "truth within k·σ", not just distance.
- `Alert`: something an operator should see
- `TaskRequest`: something the swarm should do

## Registering

- Inside this repo: add an entry point under `[project.entry-points."swarmnet.extensions"]` in `pyproject.toml`.
- Third-party package: declare the same entry-point group in *its own* `pyproject.toml`. No change to SwarmNet is needed.
- Scenarios reference extensions by entry-point name (`spec = "hello"`) or path (`spec = "pkg.module:Class"`).

## Versioning

| Change | Version bump |
|---|---|
| New optional field with a default, or a new topic | minor (0.1 → 0.2) |
| Renamed or removed field, changed meaning, new required field | major (0.x → 1.0); refused by older runtimes |

Record every change in the changelog below.

## Changelog

- **0.1**: initial: sensors (`GnssFix`, `VioDelta`), `PoseEstimate`, `NavIntegrityEvent`, `Detection`, `Alert`, `TaskRequest`, `Heartbeat`.
- **0.3**: sensors `ImuSample`, `EoChip`; operator `Command` on `ground/commands`; `Heartbeat.available`; `ExtensionContext.every` (timers); CPU budgets reported per extension. Additions only, so 0.1/0.2 extensions still load.
- **0.2**: new sensors `MapMatchFix`, `EoContact`; `Setpoint`; ground-to-swarm intent `Mission`/`Sector`; swarm decisions `Assignment` (with `epoch`); `Detection.attributes`. New topics `sensors/mapmatch`, `sensors/eo_contacts`, `nav/setpoint`, `swarm/assignments`, `ground/mission`. All additions have defaults, so 0.1 extensions still load.
