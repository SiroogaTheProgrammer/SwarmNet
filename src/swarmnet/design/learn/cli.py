"""``python -m swarmnet.design learn``: data and networks for synthesis.

python -m swarmnet.design learn dataset --samples 200000 --out data/design/samples.jsonl
python -m swarmnet.design learn dataset --samples 1000 --family delta --seed 3 --jobs 1
python -m swarmnet.design learn optima --missions 3000 --out data/design/optima.jsonl
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

from . import dataset


def main(argv: list[str]) -> int:
    ap = argparse.ArgumentParser(prog="python -m swarmnet.design learn", description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)  # fmt: skip
    sub = ap.add_subparsers(dest="cmd", required=True)
    d = sub.add_parser("dataset", help="random missions and designs through the synthesis physics")
    d.add_argument("--samples", type=int, default=10000)
    d.add_argument("--out", type=Path, default=Path("data/design/samples.jsonl"))
    d.add_argument("--seed", type=int, default=0)
    d.add_argument("--family", choices=dataset.FAMILIES, help="only this family (default: all, in turn)")
    d.add_argument("--jobs", type=int, default=0, help="worker processes (default: one per core)")
    d.add_argument("--append", action="store_true", help="continue a file that is already there")
    d.add_argument("--json", action="store_true")
    o = sub.add_parser(
        "optima", help="random missions optimised on the surrogate, checked by the real solver"
    )
    o.add_argument("--missions", type=int, default=1000)
    o.add_argument("--out", type=Path, default=Path("data/design/optima.jsonl"))
    o.add_argument("--seed", type=int, default=0)
    o.add_argument("--jobs", type=int, default=0)
    o.add_argument("--append", action="store_true")
    o.add_argument("--json", action="store_true")
    a = ap.parse_args(argv)
    if a.cmd == "optima":
        from .generator import generate_optima

        def show(p: dict) -> None:
            if not a.json:
                sys.stderr.write(f"\r{p['done']}/{p['of']} missions, {p['seconds']:.0f} s ")
                sys.stderr.flush()

        r = generate_optima(a.out, a.missions, a.seed, a.jobs, a.append, progress=show)
        print(
            json.dumps(r | {"out": str(a.out)}) if a.json else f"\nwrote {r['written']} missions to {a.out}"
        )
        return 0

    if a.cmd == "dataset":

        def progress(p: dict) -> None:
            if not a.json:
                rate = p["done"] / max(p["seconds"], 1e-9)
                sys.stderr.write(f"\r{p['done']}/{p['of']} samples, {rate:.0f}/s ")
                sys.stderr.flush()

        r = dataset.generate(a.out, a.samples, a.seed, a.jobs, a.family, a.append, progress=progress)
        if a.json:
            print(json.dumps(r | {"out": str(a.out)}))
        else:
            sys.stderr.write("\n")
            print(
                f"wrote {r['written']} samples to {a.out} ({r['total']} in all, {r['failed']} whose geometry "
                f"failed) in {r['seconds']:.0f} s"
            )
    return 0
