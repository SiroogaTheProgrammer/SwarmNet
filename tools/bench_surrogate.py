"""Synthesis with and without the learned surrogate, on random missions it never saw.

    python tools/bench_surrogate.py [--missions 12] [--starts 3] [--seed 77] [--family F]

For each mission and family: the real solver's evaluations, the seconds, whether a feasible
design was found and its objective, both ways. The surrogate only chooses the starts and ranks
the airfoils; both answers are the real solver's.
"""

from __future__ import annotations

import argparse
import json
import random
import sys
import time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))

from swarmnet.design.learn.dataset import FAMILIES, random_mission  # noqa: E402
from swarmnet.design.synth.core import synthesize  # noqa: E402


def one(args):
    seed, k, fam, starts, sur = args
    m = random_mission(random.Random(seed * 1_000_003 + k + 900_000_000))
    t = time.time()
    syn = synthesize(m, fam, None, n_starts=starts, seed=0, do_verify=False, surrogate=sur)
    return {
        "mission": k,
        "family": fam,
        "surrogate": sur,
        "evals": sum(f.evals for f in syn.foils),
        "seconds": time.time() - t,
        "ok": syn.ok,
        "f": syn.result.objective if syn.ok else None,
        "objective": m.objective,
    }


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--missions", type=int, default=12)
    ap.add_argument("--starts", type=int, default=3)
    ap.add_argument("--seed", type=int, default=77)
    ap.add_argument("--family", choices=FAMILIES)
    ap.add_argument("--jobs", type=int, default=0)
    a = ap.parse_args()
    fams = [a.family] if a.family else [f for f in FAMILIES if f != "delta"]
    jobs = [(a.seed, k, f, a.starts, s) for k in range(a.missions) for f in fams for s in (False, True)]
    with ProcessPoolExecutor(max_workers=a.jobs or None) as pool:
        rows = list(pool.map(one, jobs))
    by = {}
    for r in rows:
        by.setdefault((r["mission"], r["family"]), {})[r["surrogate"]] = r
    tot = {False: [0, 0.0, 0], True: [0, 0.0, 0]}
    better = worse = same = found_only = lost = 0
    for (k, fam), d in sorted(by.items()):
        for s in (False, True):
            tot[s][0] += d[s]["evals"]
            tot[s][1] += d[s]["seconds"]
            tot[s][2] += d[s]["ok"]
        b, s_ = d[False], d[True]
        if b["ok"] and s_["ok"]:
            rel = (s_["f"] - b["f"]) / max(abs(b["f"]), 1e-9)
            if rel < -0.005:
                better += 1
            elif rel > 0.005:
                worse += 1
            else:
                same += 1
        elif s_["ok"]:
            found_only += 1
        elif b["ok"]:
            lost += 1
        print(json.dumps({"mission": k, "family": fam, "base": [b["evals"], b["ok"], b["f"]],
                          "surrogate": [s_["evals"], s_["ok"], s_["f"]]}))  # fmt: skip
    print(
        f"evaluations: {tot[False][0]} -> {tot[True][0]} ({tot[True][0] / tot[False][0]:.0%}); "
        f"seconds {tot[False][1]:.0f} -> {tot[True][1]:.0f}; feasible {tot[False][2]} -> {tot[True][2]}; "
        f"objective better {better}, same {same}, worse {worse}; found only with it {found_only}, "
        f"lost with it {lost}"
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
