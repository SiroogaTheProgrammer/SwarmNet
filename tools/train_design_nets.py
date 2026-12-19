"""Train synthesis's networks and write their weights into ``swarmnet/design/learn``.

    python tools/train_design_nets.py surrogate [--data data/design/samples.jsonl]
    python tools/train_design_nets.py generator [--data data/design/optima.jsonl]

The surrogate (``design/learn/surrogate.py``): one network per family, design + airfoil +
mission -> logged figures and the family's own constraints, from ``learn dataset`` samples.
The generator (``design/learn/generator.py``): mission -> the optimal design of each family
and airfoil, from ``learn optima`` (synthesised optima of random missions).

Training: tanh multilayer perceptrons, minibatch Adam on the mean squared error
of standardised targets (a target a sample does not have is masked out), 10 % held out for
early stopping, fixed seed: deterministic. numpy here only; inference in the design package is
the standard library (``design/learn/nets.py``), as for the small-UAV classifier.
"""

from __future__ import annotations

import argparse
import json
import math
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

from swarmnet.design.learn import dataset, surrogate  # noqa: E402
from swarmnet.design.synth.families import families  # noqa: E402
from swarmnet.design.synth.mission import Mission  # noqa: E402

LEARN = ROOT / "src" / "swarmnet" / "design" / "learn"


def fit(
    x: np.ndarray,
    y: np.ndarray,
    mask: np.ndarray,
    hidden: tuple[int, ...] = (64, 64),
    epochs: int = 400,
    batch: int = 256,
    lr: float = 2e-3,
    l2: float = 1e-6,
    seed: int = 0,
    patience: int = 30,
    log=print,
) -> tuple[dict, dict]:
    """Train; returns the network as JSON-ready dict and the held-out error per output (in
    the target's own units, root mean square)."""
    rng = np.random.default_rng(seed)
    n = len(x)
    order = rng.permutation(n)
    n_val = max(1, n // 10)
    val, tr = order[:n_val], order[n_val:]
    x_mean, x_std = x[tr].mean(0), x[tr].std(0) + 1e-9
    ym = np.where(mask[tr], y[tr], np.nan)
    y_mean = np.nan_to_num(np.nanmean(ym, 0))
    y_std = np.nan_to_num(np.nanstd(ym, 0)) + 1e-9
    xs, ys = (x - x_mean) / x_std, (np.nan_to_num(y) - y_mean) / y_std
    sizes = [x.shape[1], *hidden, y.shape[1]]
    w = [rng.normal(0, 1 / math.sqrt(a), (b, a)) for a, b in zip(sizes, sizes[1:], strict=False)]
    b = [np.zeros(s) for s in sizes[1:]]
    params = w + b
    m1 = [np.zeros_like(p) for p in params]
    m2 = [np.zeros_like(p) for p in params]
    step = 0

    def forward(xb):
        hs = [xb]
        for k in range(len(w)):
            z = hs[-1] @ w[k].T + b[k]
            hs.append(z if k == len(w) - 1 else np.tanh(z))
        return hs

    def loss(idx):
        out = forward(xs[idx])[-1]
        m = mask[idx]
        return float((((out - ys[idx]) ** 2) * m).sum() / max(m.sum(), 1))

    best, best_params, since = math.inf, None, 0
    for epoch in range(epochs):
        rng.shuffle(tr)
        for s in range(0, len(tr), batch):
            idx = tr[s : s + batch]
            hs = forward(xs[idx])
            m = mask[idx]
            d = 2 * (hs[-1] - ys[idx]) * m / max(m.sum(), 1)
            gw, gb = [None] * len(w), [None] * len(w)
            for k in range(len(w) - 1, -1, -1):
                gw[k] = d.T @ hs[k] + l2 * w[k]
                gb[k] = d.sum(0)
                if k:
                    d = (d @ w[k]) * (1 - hs[k] ** 2)
            step += 1
            for i, (p, g) in enumerate(zip(params, gw + gb, strict=True)):
                m1[i] = 0.9 * m1[i] + 0.1 * g
                m2[i] = 0.999 * m2[i] + 0.001 * g * g
                p -= lr * (m1[i] / (1 - 0.9**step)) / (np.sqrt(m2[i] / (1 - 0.999**step)) + 1e-8)
        v = loss(val)
        if v < best * (1 - 1e-4):
            best, best_params, since = v, [p.copy() for p in params], 0
        else:
            since += 1
        if epoch % 20 == 0:
            log(f"  epoch {epoch}: train {loss(tr[:20000]):.4f}, held out {v:.4f}")
        if since >= patience:
            break
    for p, q in zip(params, best_params, strict=True):
        p[...] = q
    out = forward(xs[val])[-1]
    err = {}
    for j in range(y.shape[1]):
        mj = mask[val][:, j]
        if mj.any():
            err[j] = float(np.sqrt((((out[mj, j] - ys[val][mj, j]) * y_std[j]) ** 2).mean()))
    rnd = lambda a: [float(f"{v:.6g}") for v in np.ravel(a)]  # noqa: E731
    net = {
        "layers": [{"w": [rnd(r) for r in w[k]], "b": rnd(b[k])} for k in range(len(w))],
        "x_mean": rnd(x_mean),
        "x_std": rnd(x_std),
        "y_mean": rnd(y_mean),
        "y_std": rnd(y_std),
    }
    return net, err


def train_surrogate(path: Path, limit: int | None, epochs: int) -> None:
    rows: dict[str, list] = {}
    for k, s in enumerate(dataset.read(path)):
        if limit and k >= limit:
            break
        if s.ok:
            rows.setdefault(s.family, []).append(s)
    out = {"families": {}, "meta": {"samples": {}, "rms": {}, "data": str(path.name)}}
    for fam_name, samples in sorted(rows.items()):
        fam0 = families(0.5, 2.0)[fam_name]  # the variable names and airfoils do not depend on the spans
        tg = [surrogate.targets(fam_name, s.constraints, s.metrics) for s in samples]
        names = sorted({k for t in tg for k in t})
        x = np.array(
            [surrogate.features(fam0, Mission(**s.mission), s.airfoil, s.u) for s in samples], dtype=float
        )
        y = np.array([[t.get(k, np.nan) for k in names] for t in tg], dtype=float)
        mask = ~np.isnan(y)
        print(f"{fam_name}: {len(samples)} samples, {x.shape[1]} inputs, {len(names)} outputs")
        net, err = fit(x, y, mask, epochs=epochs)
        net["inputs"] = [v.name for v in fam0.variables] + list(fam0.airfoils) + ["mission"]
        net["outputs"] = names
        out["families"][fam_name] = net
        out["meta"]["samples"][fam_name] = len(samples)
        out["meta"]["rms"][fam_name] = {names[j]: round(e, 4) for j, e in err.items()}
        for j, e in err.items():
            print(f"    {names[j]:24} held-out rms {e:.4f}")
    (LEARN / "surrogate.json").write_text(json.dumps(out, separators=(",", ":")), encoding="utf-8")
    print(f"wrote {LEARN / 'surrogate.json'}")


def train_generator(path: Path, epochs: int) -> None:
    """Mission (+ airfoil) -> the surrogate's optimum, from ``learn optima`` records the real
    solver could evaluate (``violation`` known and under ``MAX_VIOLATION``)."""
    from swarmnet.design.learn import generator

    max_violation = 0.5
    rows: dict[str, list] = {}
    with path.open(encoding="utf-8") as f:
        for line in f:
            rec = json.loads(line)
            m = Mission(**rec["mission"])
            fams = families(m.min_span_m, m.max_span_m)
            for fam_name, per in rec["families"].items():
                for foil, r in per.items():
                    if r["violation"] is not None and r["violation"] <= max_violation:
                        rows.setdefault(fam_name, []).append(
                            (generator.features(fams[fam_name], m, foil), r["u"])
                        )
    out = {
        "families": {},
        "meta": {"samples": {}, "rms_u": {}, "data": path.name, "max_violation": max_violation},
    }
    for fam_name, data in sorted(rows.items()):
        x = np.array([d[0] for d in data], dtype=float)
        y = np.array([d[1] for d in data], dtype=float)
        print(f"{fam_name}: {len(data)} optima, {x.shape[1]} inputs, {y.shape[1]} outputs")
        net, err = fit(x, y, np.ones_like(y, dtype=bool), hidden=(64, 64), epochs=epochs)
        fam0 = families(0.5, 2.0)[fam_name]
        net["inputs"] = list(fam0.airfoils) + ["mission"]
        net["outputs"] = [v.name for v in fam0.variables]
        out["families"][fam_name] = net
        out["meta"]["samples"][fam_name] = len(data)
        out["meta"]["rms_u"][fam_name] = {net["outputs"][j]: round(e, 4) for j, e in err.items()}
        for j, e in err.items():
            print(f"    {net['outputs'][j]:14} held-out rms {e:.4f} (unit box)")
    (LEARN / "generator.json").write_text(json.dumps(out, separators=(",", ":")), encoding="utf-8")
    print(f"wrote {LEARN / 'generator.json'}")


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("which", choices=("surrogate", "generator"))
    ap.add_argument("--data", type=Path)
    ap.add_argument("--limit", type=int, help="use only the first N samples")
    ap.add_argument("--epochs", type=int, default=400)
    a = ap.parse_args()
    if a.which == "surrogate":
        train_surrogate(a.data or ROOT / "data" / "design" / "samples.jsonl", a.limit, a.epochs)
    else:
        train_generator(a.data or ROOT / "data" / "design" / "optima.jsonl", a.epochs)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
