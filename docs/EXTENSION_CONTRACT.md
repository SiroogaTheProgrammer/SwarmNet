# Extension contract (v0.1)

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

## Lifecycle

`configure(ctx)` → `activate()` ⇄ `deactivate()` → `shutdown()`. Subscribe in `configure`. Callbacks are delivered only while the extension is active. If any hook or callback raises, *that extension* is marked FAILED and detached. Everything else keeps running.

## What `ctx` offers

| | |
|---|---|
| `ctx.node_id` | this drone's id |
| `ctx.now()` | node clock (simulated or real) |
| `ctx.config` | merged config (defaults plus overrides) |
| `ctx.log` | logger |
| `ctx.subscribe(topic, cb)` | declared topics only |
| `ctx.publish(topic, msg)` | declared topics only; the payload type is checked |

To make the swarm *do* something (move, re-task, add a sensor pass), publish a `TaskRequest`. The backbone decides whether and which drone does it. Extensions never command flight.

## Standard outputs

- `Detection`: something sensed (position and/or bearing, sigma, confidence, sensor pose, and a reference to recorded evidence)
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
