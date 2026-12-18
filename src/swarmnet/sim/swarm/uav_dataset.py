"""Labelled image sequences for training and testing the small-UAV classifier.

Each sequence is what one drone's detector would see of one object over a few
frames: ``(label, [(t, bearing, pixels), ...])`` with label 1 for an intruder
drone and 0 for a bird. Objects and the observing drone move as in the swarm
sim (straight legs and turns for drones, erratic flight and flapping for birds),
rendered with the same code (``eo.py``), as chips (2 Hz) or frame cut-outs
(1 Hz, 8-bit), 0.5 mrad pixels. Only frames the detector would pick up are kept.

Lives in ``sim`` because it is ground truth; feature extraction stays in the
extension, so training (tools/train_uav_classifier.py) uses exactly the
features the detector computes on board.
"""

from __future__ import annotations

import math
import random

from swarmnet.contracts import Vec3

from .eo import SKY_NOISE, Bird, drone_appearance, render_chip

Frame = tuple[float, float, tuple[tuple[float, ...], ...]]


def _cnr(pixels) -> float:
    n = len(pixels)
    border = [pixels[r][c] for r in range(n) for c in range(n) if r in (0, n - 1) or c in (0, n - 1)]
    bg = sum(border) / len(border)
    return max(abs(v - bg) for row in pixels for v in row) / SKY_NOISE


def _quantise(pixels) -> tuple[tuple[float, ...], ...]:
    return tuple(tuple(round(min(1.0, max(0.0, v)) * 255) / 255 for v in row) for row in pixels)


def sequence(rng: random.Random, label: int, mode: str = "pixels", frames: int = 8) -> list[Frame]:
    hz = 1.0 if mode == "frames" else 2.0
    ifov = 0.0005
    gate = 4.5 if mode == "frames" else 2.25  # detector threshold (frames) / chip-level gate (chips)
    sub = 0.1
    obs_h, obs_turn = rng.uniform(-math.pi, math.pi), rng.choice((0.0, 0.0, rng.uniform(-0.5, 0.5)))
    obs = Vec3(0, 0, 60)
    bias = rng.gauss(0, math.radians(1.0))
    a = rng.uniform(-math.pi, math.pi)
    if label:
        r = rng.uniform(80, 1100)
        pos = Vec3(r * math.cos(a), r * math.sin(a), 60 + rng.uniform(-10, 25))
        heading, speed = rng.uniform(-math.pi, math.pi), rng.uniform(8, 20)
        turn_at = rng.uniform(0, frames / hz) if rng.random() < 0.3 else math.inf
        bird = None
    else:
        r = rng.uniform(30, 800)
        bird = Bird(
            Vec3(r * math.cos(a), r * math.sin(a), 60 + rng.uniform(-15, 25)),
            rng.uniform(-math.pi, math.pi),
            rng.uniform(6, 14),
            rng.uniform(0.3, 1.0),
            rng.uniform(0.15, 0.3),
            rng.uniform(3, 8),
            rng.uniform(0, 6.28),
            1e9,
        )
    out: list[Frame] = []
    t = rng.uniform(0, 100)
    for _ in range(frames):
        for _ in range(round(1 / hz / sub)):  # move everything at 10 Hz between frames
            obs_h += obs_turn * sub
            obs = Vec3(obs.x + 12 * math.cos(obs_h) * sub, obs.y + 12 * math.sin(obs_h) * sub, obs.z)
            if bird is None:
                if t >= turn_at:
                    heading += math.pi / 2
                    turn_at = math.inf
                pos = Vec3(
                    pos.x + speed * math.cos(heading) * sub, pos.y + speed * math.sin(heading) * sub, pos.z
                )
            else:
                bird.heading += rng.gauss(0, math.radians(25) * math.sqrt(sub))
                bird.pos = Vec3(
                    bird.pos.x + bird.speed * math.cos(bird.heading) * sub,
                    bird.pos.y + bird.speed * math.sin(bird.heading) * sub,
                    bird.pos.z,
                )
            t += sub
        app = drone_appearance(pos, obs, ifov) if bird is None else bird.appearance(obs, t, ifov)
        pixels = render_chip(rng, app)
        if mode == "frames":
            pixels = _quantise(pixels)
        if _cnr(pixels) < gate:
            continue  # the detector would not have picked this frame up
        bearing = app.bearing + bias + rng.gauss(0, math.radians(0.05 if mode == "pixels" else 0.01))
        out.append((t, bearing, pixels))
    return out


def dataset(n_per_class: int, seed: int, mode: str = "pixels") -> list[tuple[int, list[Frame]]]:
    rng = random.Random(seed)
    return [(label, sequence(rng, label, mode)) for _ in range(n_per_class) for label in (1, 0)]
