"""Train the small-UAV track classifier and write its weights next to the extension.

    python tools/train_uav_classifier.py            # train, evaluate, write model.json
    python tools/train_uav_classifier.py --check    # evaluate the committed model only

Data: labelled sequences from ``swarmnet.sim.swarm.uav_dataset`` (drones vs
birds, chips at 2 Hz and frame cut-outs at 1 Hz). Features: exactly the ones the
on-board detector computes (``swarmnet.extensions.small_uav.track_features``),
on every prefix of 4..8 frames, as the detector decides as soon as it has 4.
Model: a small neural network (one tanh hidden layer of 12 units, sigmoid
output), full-batch Adam with L2, fixed seed - deterministic. A linear model is
not enough: brightness argues for "drone" only up to the contrast a 0.6 m drone
can have; brighter objects are close birds, which the shape features expose.

The decision threshold is set so that at most 3 % of bird tracks pass on the
validation set (different seed); recall at that threshold, and the old
hand-written rule on the same data, are stored in the model file.

Lives outside the package on purpose: it is the one place that may use both the
simulator (ground truth) and the extension (features).
"""

from __future__ import annotations

import argparse
import json
import math
import statistics
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))

from swarmnet.extensions.small_uav import FEATURES, MODEL_PATH, Model, chip_measure, track_features  # noqa: E402
from swarmnet.sim.swarm.uav_dataset import dataset  # noqa: E402

MIN_FRAMES, HISTORY = 4, 8
MAX_BIRD_PASS = 0.03


def samples(n_per_class: int, seed: int) -> tuple[np.ndarray, np.ndarray, list[list[tuple]]]:
    xs, ys, hists = [], [], []
    for mode, s in (("pixels", seed), ("frames", seed + 1)):
        for label, seq in dataset(n_per_class, s, mode):
            hist = [(t, b, *chip_measure(px)) for t, b, px in seq]
            for k in range(MIN_FRAMES, min(len(hist), HISTORY) + 1):
                xs.append(track_features(hist[:k]))
                ys.append(label)
                hists.append(hist[:k])
    return np.array(xs, dtype=float), np.array(ys, dtype=float), hists


def fit(x: np.ndarray, y: np.ndarray, hidden: int = 12, epochs: int = 4000, lr: float = 0.01,
        l2: float = 1e-4, seed: int = 7) -> dict:
    rng = np.random.default_rng(seed)
    w1 = rng.normal(0, 1 / math.sqrt(x.shape[1]), (hidden, x.shape[1]))
    b1, w2, b2 = np.zeros(hidden), rng.normal(0, 1 / math.sqrt(hidden), hidden), 0.0
    params = [w1, b1, w2, np.array([b2])]
    m = [np.zeros_like(p) for p in params]
    v = [np.zeros_like(p) for p in params]
    for step in range(1, epochs + 1):
        w1, b1, w2, b2a = params
        h = np.tanh(x @ w1.T + b1)
        p = 1 / (1 + np.exp(-np.clip(h @ w2 + b2a[0], -30, 30)))
        dz = (p - y) / len(y)
        dh = np.outer(dz, w2) * (1 - h * h)
        grads = [dh.T @ x + l2 * w1, dh.sum(axis=0), h.T @ dz + l2 * w2, np.array([dz.sum()])]
        for i, g in enumerate(grads):  # Adam
            m[i] = 0.9 * m[i] + 0.1 * g
            v[i] = 0.999 * v[i] + 0.001 * g * g
            m_hat, v_hat = m[i] / (1 - 0.9 ** step), v[i] / (1 - 0.999 ** step)
            params[i] = params[i] - lr * m_hat / (np.sqrt(v_hat) + 1e-8)
    w1, b1, w2, b2a = params
    return {"w1": w1.round(6).tolist(), "b1": b1.round(6).tolist(), "w2": w2.round(6).tolist(),
            "b2": round(float(b2a[0]), 6)}


def rule(hist: list[tuple]) -> bool:
    """The original hand-written rule (min_cnr 4.5, aspect std 0.35, aspect 2.2, shape from 8 px)."""
    cnrs, aspects = [h[2] for h in hist], [h[4] for h in hist]
    if statistics.median(h[3] for h in hist) >= 8.0:
        shape_ok = statistics.pstdev(aspects) <= 0.35 and statistics.median(aspects) <= 2.2
    else:
        shape_ok = True
    return shape_ok and statistics.median(cnrs) >= 4.5


def evaluate(model: Model, x: np.ndarray, y: np.ndarray, hists: list) -> dict:
    p = np.array([model.probability(list(f)) for f in x])
    passed = p >= model.threshold
    rule_pass = np.array([rule(h) for h in hists])
    pos, neg = y == 1, y == 0
    return {"recall": round(float(passed[pos].mean()), 3),
            "bird_pass_rate": round(float(passed[neg].mean()), 3),
            "rule_recall": round(float(rule_pass[pos].mean()), 3),
            "rule_bird_pass_rate": round(float(rule_pass[neg].mean()), 3)}


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--n", type=int, default=1500, help="sequences per class and mode")
    ap.add_argument("--check", action="store_true", help="only evaluate the committed model")
    args = ap.parse_args(argv)
    xv, yv, hv = samples(args.n // 3, seed=2002)
    if args.check:
        print(json.dumps(evaluate(Model.load(), xv, yv, hv), indent=2))
        return 0
    xt, yt, _ = samples(args.n, seed=1001)
    mean, std = xt.mean(axis=0), xt.std(axis=0) + 1e-9
    data = {"features": list(FEATURES), "mean": mean.round(6).tolist(), "std": std.round(6).tolist(),
            **fit((xt - mean) / std, yt), "threshold": 0.5}
    model = Model(data)
    pv = np.array([model.probability(list(f)) for f in xv])
    birds = np.sort(pv[yv == 0])
    data["threshold"] = round(float(max(0.5, birds[math.ceil((1 - MAX_BIRD_PASS) * len(birds)) - 1])), 4)
    model = Model(data)
    data["metrics"] = {**evaluate(model, xv, yv, hv), "n_train": int(len(yt)), "n_validation": int(len(yv)),
                       "max_bird_pass": MAX_BIRD_PASS}
    MODEL_PATH.write_text(json.dumps(data, indent=2) + "\n", encoding="utf-8")
    print(f"wrote {MODEL_PATH}")
    print(json.dumps(data["metrics"], indent=2))
    return 0


if __name__ == "__main__":
    sys.exit(main())
