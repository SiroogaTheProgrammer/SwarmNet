"""A small multilayer perceptron, inference only, standard library.

Weights come from ``tools/train_design_nets.py`` (numpy) as JSON: per layer a weight matrix
(rows = outputs) and a bias; tanh between layers, linear out; inputs and outputs standardised
with the training set's means and deviations, stored with the weights.
"""

from __future__ import annotations

import math


class MLP:
    def __init__(self, d: dict):
        self.layers = [(layer["w"], layer["b"]) for layer in d["layers"]]
        self.x_mean, self.x_std = d["x_mean"], d["x_std"]
        self.y_mean, self.y_std = d["y_mean"], d["y_std"]
        self.inputs, self.outputs = d.get("inputs", []), d.get("outputs", [])

    def __call__(self, x: list[float]) -> list[float]:
        h = [(v - m) / s for v, m, s in zip(x, self.x_mean, self.x_std, strict=True)]
        last = len(self.layers) - 1
        for k, (w, b) in enumerate(self.layers):
            z = [
                bi + sum(wij * hj for wij, hj in zip(row, h, strict=True))
                for row, bi in zip(w, b, strict=True)
            ]
            h = z if k == last else [math.tanh(v) for v in z]
        return [v * s + m for v, m, s in zip(h, self.y_mean, self.y_std, strict=True)]
