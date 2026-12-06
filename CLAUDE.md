# SwarmNet: notes for AI assistants

Read `README.md`, `docs/ARCHITECTURE.md` and `docs/EXTENSION_CONTRACT.md` first. The original project brief is `docs/MEGA_PROMPT.md`.

## Commands
- `pip install -e ".[dev]"` (use `.venv/`)
- `pytest`: unit, architecture and scenario tests. Must pass before any commit.
- `ruff check .`
- `python -m swarmnet.sim scenarios --compare -v`: scenario battery (single-drone and swarm); exit 1 on a failed check.
- `python -m swarmnet.sim scenarios/swarm_contested.toml --record out/swarm_contested.json` then `python -m swarmnet.ground.viewer out/swarm_contested.json`: record and replay a swarm run.

## Invariants
- Dependency rule (enforced by `tests/test_architecture.py`): extensions -> contracts only; backbone -> contracts; ground -> backbone + contracts; sim -> ground + backbone + contracts. Never weaken the test to make an import pass.
- `contracts`, `backbone` and `ground` are standard-library only.
- Messages on a node's bus can come from other nodes: on-drone consumers check `node_id`. The bridge's accept list keeps drones need-to-know.
- Fused estimates report an honest sigma; swarm checks test "truth within k·σ". Check new swarm behaviour across several seeds, not one.
- Any change to `contracts/` bumps `CONTRACT_VERSION` and adds a changelog line in `docs/EXTENSION_CONTRACT.md`.
- Backbone code reads time only from an injected `Clock`. Sims are deterministic for a given seed.
- Every new behaviour gets a scenario (`scenarios/*.toml` with `[checks]`) or a unit test. Attack behaviour exists only in simulation.
- Be honest about limits: document blind spots as tests (see `test_slow_drag_below_drift_bound_is_a_known_blind_spot`).
- Work in phases (`docs/ROADMAP.md`); scaffold one phase at a time.
