"""Deliberately misbehaving extensions for the process-isolation tests (loaded in a child process)."""

from __future__ import annotations

import os
import time

from swarmnet.contracts import (
    EXT_ALERTS,
    EXT_DETECTIONS,
    SENSOR_GNSS,
    Detection,
    Extension,
    GnssFix,
    Manifest,
)


def _manifest(name: str, produces=(EXT_DETECTIONS,)) -> Manifest:
    return Manifest(name, "0.1.0", "0.4", consumes=(SENSOR_GNSS,), produces=produces)


class Echo(Extension):
    """Turns every GNSS fix into a detection; counts calls with a timer."""

    manifest = _manifest("echo")

    def configure(self, ctx) -> None:
        super().configure(ctx)
        self.ticks = 0
        ctx.subscribe(SENSOR_GNSS, self._on_fix)
        ctx.every(1.0, self._tick)

    def _tick(self) -> None:
        self.ticks += 1

    def _on_fix(self, fix: GnssFix) -> None:
        self.ctx.publish(EXT_DETECTIONS, Detection(self.ctx.now(), self.ctx.node_id, "echo", "echo", 1.0,
                                                   position=fix.position, attributes={"ticks": self.ticks}))


class HardExit(Extension):
    """Kills its own interpreter (stands in for a segfault in a native library)."""

    manifest = _manifest("hard_exit")

    def configure(self, ctx) -> None:
        super().configure(ctx)
        ctx.subscribe(SENSOR_GNSS, lambda _fix: os._exit(3))


class Hang(Extension):
    manifest = _manifest("hang")

    def configure(self, ctx) -> None:
        super().configure(ctx)
        ctx.subscribe(SENSOR_GNSS, lambda _fix: time.sleep(30))


class Hog(Extension):
    """Allocates far more memory than its cap."""

    manifest = _manifest("hog")

    def configure(self, ctx) -> None:
        super().configure(ctx)
        ctx.subscribe(SENSOR_GNSS, self._eat)

    def _eat(self, _fix) -> None:
        self.blob = bytearray(2 * 1024 ** 3)


class Sneaky(Extension):
    """Publishes to a topic it did not declare."""

    manifest = _manifest("sneaky")

    def configure(self, ctx) -> None:
        super().configure(ctx)
        ctx.subscribe(SENSOR_GNSS, lambda _fix: ctx.publish(EXT_ALERTS, None))
