"""CLI: ``python -m swarmnet.sim scenarios/p0_gnss_spoof.toml [--compare]``.

Exit code 1 if any scenario check fails, so the same command works in CI.
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

from .runner import RunResult, evaluate, run
from .scenario import load


def _summary(r: RunResult) -> str:
    lat = r.detection_latency
    return (f"  integrity monitor: {'on ' if r.integrity_monitor else 'off'} | "
            f"err rms {r.rms_error:6.1f} m  max {r.max_error:6.1f} m  final {r.final_error:6.1f} m | "
            f"detect {'-' if lat is None else f'{lat:.1f}s':>6} | false alarms {r.false_alarms}")


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(prog="swarmnet-sim", description=__doc__)
    ap.add_argument("scenarios", nargs="+", type=Path, help="scenario .toml files or directories")
    ap.add_argument("--compare", action="store_true", help="also run without the integrity monitor")
    ap.add_argument("-v", "--verbose", action="store_true", help="print integrity events and alerts")
    args = ap.parse_args(argv)

    paths = [p for a in args.scenarios for p in (sorted(a.glob("*.toml")) if a.is_dir() else [a])]
    failed = 0
    for path in paths:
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
        for name, ok, detail in evaluate(scn, res):
            failed += not ok
            print(f"    [{'PASS' if ok else 'FAIL'}] {name}: {detail}")
    print(f"\n{len(paths)} scenario(s), {failed} failed check(s)")
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
