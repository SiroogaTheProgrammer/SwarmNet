"""The extension contract: what a mission module declares and what it may touch.

An extension sees the backbone only through ``ExtensionContext``. It may subscribe
only to topics in ``manifest.consumes`` and publish only to ``manifest.produces``;
the runtime enforces both. To make the swarm act (move a drone, add a sensor
pass), an extension publishes a ``TaskRequest`` and the backbone decides.
"""

from __future__ import annotations

from abc import ABC
from collections.abc import Callable
from dataclasses import dataclass, field
from enum import Enum
from typing import Any, ClassVar, Protocol, TypeVar

from .topics import Topic

T = TypeVar("T")


class Health(Enum):
    OK = "ok"
    DEGRADED = "degraded"  # running, but outputs are less trustworthy (e.g. sensor missing)
    FAILED = "failed"


@dataclass(frozen=True)
class Manifest:
    name: str  # unique, snake_case
    version: str  # the extension's own semver
    contract: str  # contract version it was written against, "MAJOR.MINOR"
    description: str = ""
    consumes: tuple[Topic, ...] = ()
    produces: tuple[Topic, ...] = ()
    requires_sensors: tuple[str, ...] = ()  # e.g. ("sdr",), ("camera.eo",)
    capabilities: tuple[str, ...] = ()  # offered to task allocation, e.g. ("rf.geolocate",)
    max_cpu_fraction: float = 0.25  # CPU seconds per real-time second; above it -> DEGRADED (or shed)
    config_schema: dict[str, Any] = field(default_factory=dict)  # key -> default value


class Logger(Protocol):
    def info(self, msg: str, *args: Any) -> None: ...
    def warning(self, msg: str, *args: Any) -> None: ...
    def error(self, msg: str, *args: Any) -> None: ...


class ExtensionContext(Protocol):
    """Everything the backbone offers an extension. Nothing else is reachable."""

    @property
    def node_id(self) -> int: ...

    @property
    def config(self) -> dict[str, Any]: ...

    @property
    def log(self) -> Logger: ...

    def now(self) -> float: ...

    def subscribe(self, topic: Topic[T], callback: Callable[[T], None]) -> None: ...

    def publish(self, topic: Topic[T], msg: T) -> None: ...

    def every(self, interval_s: float, callback: Callable[[], None]) -> None:
        """Run ``callback`` every ``interval_s`` seconds of node time (v0.3)."""
        ...


class Extension(ABC):  # noqa: B024 - every hook is optional; ABC marks intent
    """Base class. Lifecycle: configure -> activate <-> deactivate -> shutdown.

    Subclasses set ``manifest`` and override the hooks they need. Subscribe in
    ``configure``: callbacks are delivered only while the extension is active.
    """

    manifest: ClassVar[Manifest]

    def __init__(self) -> None:
        self.ctx: ExtensionContext | None = None

    def configure(self, ctx: ExtensionContext) -> None:
        self.ctx = ctx

    def activate(self) -> None:
        pass

    def deactivate(self) -> None:
        pass

    def shutdown(self) -> None:
        pass

    def health(self) -> Health:
        return Health.OK
