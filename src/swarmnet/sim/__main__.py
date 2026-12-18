"""CLI: ``python -m swarmnet.sim scenarios/... [--compare] [--record out/run.json]``.

Single-drone scenarios (P0) and swarm scenarios (``type = "swarm"``) are both
accepted. Exit code 1 if any scenario check fails, so the same command works in CI.
"""

from __future__ import annotations

import argparse
import sys
import time
from pathlib import Path

from .runner import RunResult, evaluate, run
from .scenario import load
from .swarm import Recorder, evaluate_swarm, is_swarm, load_swarm, run_swarm


def _summary(r: RunResult) -> str:
    lat = r.detection_latency
    return (
        f"  integrity monitor: {'on ' if r.integrity_monitor else 'off'} | "
        f"err rms {r.rms_error:6.1f} m  max {r.max_error:6.1f} m  final {r.final_error:6.1f} m | "
        f"detect {'-' if lat is None else f'{lat:.1f}s':>6} | false alarms {r.false_alarms}"
    )


def _run_single(path: Path, args) -> list[tuple[str, bool, str]]:
    scn = load(path)
    print(f"\n== {scn.name}: {scn.description}")
    res = run(scn)
    print(_summary(res))
    if args.compare:
        print(_summary(run(scn, integrity_monitor=False)))
    if args.verbose:
        for e in res.events:
            print(f"    t={e.stamp:6.1f}s  {e.source} {e.anomaly.value:<20} stat={e.test_statistic:6.1f}")
        for a in res.alerts:
            print(f"    t={a.stamp:6.1f}s  [{a.severity.value}] {a.source}: {a.message}")
    return evaluate(scn, res)


def _run_swarm(path: Path, args) -> list[tuple[str, bool, str]]:
    scn = load_swarm(path)
    print(f"\n== {scn.name} (swarm, {len(scn.drones)} drones): {scn.description}")
    rec = Recorder(scn.record_dt) if args.record else None
    t0 = time.perf_counter()
    res = run_swarm(scn, rec)
    print(
        f"  simulated {scn.duration:.0f}s in {time.perf_counter() - t0:.1f}s | radio delivered "
        f"{res.radio_delivered} dropped {res.radio_dropped}"
    )
    for nid, err in sorted(res.max_error.items()):
        tag = " (naive)" if nid in res.naive else ""
        print(f"    drone {nid}{tag}: max nav error {err:6.1f} m")
    for e in sorted(res.estimates, key=lambda d: d.kind):
        where = (
            f"at ({e.position.x:.0f}, {e.position.y:.0f}) ±{e.sigma.x if e.sigma else 0:.0f} m"
            if e.position is not None
            else "(no position)"
        )
        print(f"    ground estimate {e.kind} #{int(e.attributes.get('cluster', 0))} {where}")
    if args.verbose:
        for a in res.alerts:
            print(f"    t={a.stamp:6.1f}s  [{a.severity.value}] {a.source}: {a.message}")
    if rec is not None:
        out = Path(args.record)
        if len(args.scenarios) > 1 or out.suffix != ".json":
            out = (out if out.suffix != ".json" else out.parent) / f"{scn.name}.json"
        rec.save(out, res)
        print(f"  recorded -> {out}  (view: python -m swarmnet.ground.viewer {out})")
    return evaluate_swarm(scn, res)


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(prog="swarmnet-sim", description=__doc__)
    ap.add_argument("scenarios", nargs="+", type=Path, help="scenario .toml files or directories")
    ap.add_argument(
        "--compare", action="store_true", help="single-drone: also run without the integrity monitor"
    )
    ap.add_argument("--record", metavar="PATH", help="swarm: save a replay (.json file, or a directory)")
    ap.add_argument("-v", "--verbose", action="store_true", help="print events and alerts")
    args = ap.parse_args(argv)

    paths = [p for a in args.scenarios for p in (sorted(a.glob("*.toml")) if a.is_dir() else [a])]
    failed = 0
    for path in paths:
        checks = _run_swarm(path, args) if is_swarm(path) else _run_single(path, args)
        for name, ok, detail in checks:
            failed += not ok
            print(f"    [{'PASS' if ok else 'FAIL'}] {name}: {detail}")
    print(f"\n{len(paths)} scenario(s), {failed} failed check(s)")
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
