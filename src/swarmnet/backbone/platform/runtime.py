"""Extension runtime: loads, isolates and supervises extensions.

Guarantees the backbone relies on:
  * an extension is reachable only through its ``ExtensionContext``;
  * it can subscribe/publish only to topics its manifest declares;
  * an exception inside an extension marks *that* extension FAILED and detaches
    it; the backbone and other extensions keep running;
  * extensions written against an incompatible contract major version are refused.

Process-level isolation and CPU/bandwidth budgets arrive in P3; the interface
here does not change when they do.
"""

from __future__ import annotations

import importlib
import logging
from collections.abc import Callable
from dataclasses import dataclass, field
from enum import Enum
from importlib.metadata import entry_points
from typing import Any, TypeVar

from swarmnet.contracts import CONTRACT_VERSION, Extension, Health, Topic

from .bus import Bus, Subscription
from .clock import Clock

T = TypeVar("T")
ENTRY_POINT_GROUP = "swarmnet.extensions"


class State(Enum):
    LOADED = "loaded"
    CONFIGURED = "configured"
    ACTIVE = "active"
    INACTIVE = "inactive"
    FAILED = "failed"
    SHUT_DOWN = "shut_down"


class ContractError(RuntimeError):
    pass


@dataclass
class Handle:
    ext: Extension
    state: State = State.LOADED
    error: str | None = None
    subs: list[Subscription] = field(default_factory=list)

    @property
    def name(self) -> str:
        return self.ext.manifest.name


class _Context:
    """The concrete ExtensionContext handed to one extension."""

    def __init__(self, runtime: ExtensionRuntime, handle: Handle, config: dict[str, Any]) -> None:
        self._rt = runtime
        self._h = handle
        self._config = config
        self._log = logging.getLogger(f"swarmnet.ext.{handle.name}")

    @property
    def node_id(self) -> int:
        return self._rt.node_id

    @property
    def config(self) -> dict[str, Any]:
        return self._config

    @property
    def log(self) -> logging.Logger:
        return self._log

    def now(self) -> float:
        return self._rt.clock.now()

    def subscribe(self, topic: Topic[T], callback: Callable[[T], None]) -> None:
        if topic not in self._h.ext.manifest.consumes:
            raise ContractError(f"{self._h.name} subscribed to undeclared topic {topic.name}")
        h, rt = self._h, self._rt

        def guarded(msg: T) -> None:
            if h.state is not State.ACTIVE:
                return
            try:
                callback(msg)
            except Exception as exc:  # isolate: one bad extension must not stop the drone
                rt._fail(h, f"callback on {topic.name}: {exc!r}")

        h.subs.append(self._rt.bus.subscribe(topic, guarded))

    def publish(self, topic: Topic[T], msg: T) -> None:
        if topic not in self._h.ext.manifest.produces:
            raise ContractError(f"{self._h.name} published to undeclared topic {topic.name}")
        self._rt.bus.publish(topic, msg)


def _compatible(contract: str) -> bool:
    return contract.split(".")[0] == CONTRACT_VERSION.split(".")[0]


def resolve(spec: str | type[Extension]) -> type[Extension]:
    """``spec`` is a class, ``"package.module:Class"``, or an entry-point name."""
    if isinstance(spec, type):
        return spec
    if ":" in spec:
        module, _, attr = spec.partition(":")
        return getattr(importlib.import_module(module), attr)
    for ep in entry_points(group=ENTRY_POINT_GROUP):
        if ep.name == spec:
            return ep.load()
    raise LookupError(f"no extension named {spec!r} (not a 'module:Class' path or registered entry point)")


class ExtensionRuntime:
    def __init__(self, bus: Bus, clock: Clock, node_id: int) -> None:
        self.bus = bus
        self.clock = clock
        self.node_id = node_id
        self.handles: dict[str, Handle] = {}
        self._log = logging.getLogger("swarmnet.runtime")

    def load(self, spec: str | type[Extension], config: dict[str, Any] | None = None) -> Handle:
        cls = resolve(spec)
        manifest = getattr(cls, "manifest", None)
        if manifest is None:
            raise ContractError(f"{cls.__name__} has no manifest")
        if not _compatible(manifest.contract):
            raise ContractError(
                f"{manifest.name} targets contract {manifest.contract}, runtime provides {CONTRACT_VERSION}"
            )
        if manifest.name in self.handles:
            raise ContractError(f"extension {manifest.name!r} already loaded")
        merged = {**manifest.config_schema, **(config or {})}
        unknown = set(merged) - set(manifest.config_schema)
        if unknown:
            raise ContractError(f"{manifest.name}: unknown config keys {sorted(unknown)}")
        handle = Handle(cls())
        self.handles[manifest.name] = handle
        self._call(handle, "configure", _Context(self, handle, merged), next_state=State.CONFIGURED)
        return handle

    def activate(self, name: str) -> None:
        h = self.handles[name]
        if h.state in (State.CONFIGURED, State.INACTIVE):
            self._call(h, "activate", next_state=State.ACTIVE)

    def deactivate(self, name: str) -> None:
        h = self.handles[name]
        if h.state is State.ACTIVE:
            self._call(h, "deactivate", next_state=State.INACTIVE)

    def activate_all(self) -> None:
        for name in list(self.handles):
            self.activate(name)

    def shutdown_all(self) -> None:
        for h in self.handles.values():
            if h.state in (State.FAILED, State.SHUT_DOWN):
                continue
            if h.state is State.ACTIVE:
                self._call(h, "deactivate", next_state=State.INACTIVE)
            self._call(h, "shutdown", next_state=State.SHUT_DOWN)
            self._detach(h)

    def status(self) -> dict[str, dict[str, Any]]:
        out = {}
        for name, h in self.handles.items():
            health = Health.FAILED
            if h.state is not State.FAILED:
                try:
                    health = h.ext.health()
                except Exception as exc:
                    self._fail(h, f"health(): {exc!r}")
            out[name] = {"state": h.state.value, "health": health.value, "error": h.error}
        return out

    # ------------------------------------------------------------------ internals
    def _call(self, h: Handle, hook: str, *args: Any, next_state: State) -> None:
        try:
            getattr(h.ext, hook)(*args)
        except Exception as exc:
            self._fail(h, f"{hook}(): {exc!r}")
            return
        h.state = next_state

    def _fail(self, h: Handle, reason: str) -> None:
        h.state = State.FAILED
        h.error = reason
        self._detach(h)
        self._log.error("extension %s failed: %s", h.name, reason)

    def _detach(self, h: Handle) -> None:
        for s in h.subs:
            s.cancel()
        h.subs.clear()
