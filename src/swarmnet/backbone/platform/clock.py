"""Clocks. Backbone code never calls ``time.time()`` directly, so the same logic
runs deterministically in simulation and in real time on hardware."""

from __future__ import annotations

import time
from typing import Protocol


class Clock(Protocol):
    def now(self) -> float: ...


class SimClock:
    def __init__(self, start: float = 0.0) -> None:
        self._t = start

    def now(self) -> float:
        return self._t

    def advance(self, dt: float) -> None:
        if dt < 0:
            raise ValueError("time cannot go backwards")
        self._t += dt


class WallClock:
    def now(self) -> float:
        return time.monotonic()
