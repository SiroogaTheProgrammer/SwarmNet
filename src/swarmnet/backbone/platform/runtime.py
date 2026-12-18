"""Extension runtime: loads, isolates and supervises extensions.

Guarantees the backbone relies on:
  * an extension is reachable only through its ``ExtensionContext``;
  * it can subscribe/publish only to topics its manifest declares;
  * an exception inside an extension marks *that* extension FAILED and detaches
    it; the backbone and other extensions keep running;
  * extensions written against an incompatible contract major version are refused;
  * **timers**: ``ctx.every(interval, cb)`` runs ``cb`` on the node clock (fired by
    ``tick``), so an extension can act on a schedule without waiting for a message;
  * **CPU budgets**: every callback is timed. CPU seconds used per *node-clock*
    second is the load the extension would put on a real companion computer
    running in real time (in simulation it answers "would this keep up?"). Above
    ``manifest.max_cpu_fraction`` the extension is reported DEGRADED; with
    ``enforce_budgets`` it gets an allowance per window (fraction x window) and
    callbacks beyond it are shed until the next window, so a runaway extension
    cannot starve navigation.

  * **process isolation** (``load(..., isolated=True)``): the extension runs in
    a child process behind a proxy (``sandbox.py``), so a segfault, a hang or a
    memory blow-up costs only that extension. Same contract, same supervision.
"""

from __future__ import annotations

import importlib
import logging
import time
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
class _Timer:
    interval: float
    callback: Callable[[], None]
    due: float


@dataclass
class Handle:
    ext: Extension
    state: State = State.LOADED
    error: str | None = None
    subs: list[Subscription] = field(default_factory=list)
    timers: list[_Timer] = field(default_factory=list)
    cpu_window: float = 0.0  # CPU seconds used in the current budget window
    cpu_fraction: float = 0.0  # last completed window: CPU s per node-clock s
    over_budget: bool = False
    throttled: bool = False  # hit its allowance in the current window
    shed: int = 0  # callbacks skipped because of the budget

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
            rt._run(h, lambda: callback(msg), f"callback on {topic.name}")

        h.subs.append(self._rt.bus.subscribe(topic, guarded))

    def every(self, interval_s: float, callback: Callable[[], None]) -> None:
        if interval_s <= 0:
            raise ContractError(f"{self._h.name}: timer interval must be positive")
        self._h.timers.append(_Timer(interval_s, callback, self._rt.clock.now() + interval_s))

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
    def __init__(
        self,
        bus: Bus,
        clock: Clock,
        node_id: int,
        *,
        budget_window_s: float = 10.0,
        enforce_budgets: bool = False,
        cpu_clock: Callable[[], float] = time.perf_counter,
    ) -> None:
        self.bus = bus
        self.clock = clock
        self.node_id = node_id
        self.handles: dict[str, Handle] = {}
        self.budget_window_s = budget_window_s
        self.enforce_budgets = enforce_budgets
        self._cpu_clock = cpu_clock
        self._window_start = clock.now()
        self._log = logging.getLogger("swarmnet.runtime")

    def load(
        self,
        spec: str | type[Extension],
        config: dict[str, Any] | None = None,
        *,
        isolated: bool = False,
        call_timeout_s: float = 2.0,
        memory_mb: int | None = 1024,
    ) -> Handle:
        instance: Extension | None = None
        if isolated:
            from .sandbox import spawn  # imported lazily: most nodes never isolate anything

            instance = spawn(spec, call_timeout_s=call_timeout_s, memory_mb=memory_mb)
            cls = type(instance)
        else:
            cls = resolve(spec)
        manifest = getattr(cls, "manifest", None)
        if manifest is None:
            raise ContractError(f"{cls.__name__} has no manifest")
        if not _compatible(manifest.contract):
            if instance is not None:
                instance.terminate()
            raise ContractError(
                f"{manifest.name} targets contract {manifest.contract}, runtime provides {CONTRACT_VERSION}"
            )
        problem = None
        if manifest.name in self.handles:
            problem = f"extension {manifest.name!r} already loaded"
        merged = {**manifest.config_schema, **(config or {})}
        unknown = set(merged) - set(manifest.config_schema)
        if unknown:
            problem = f"{manifest.name}: unknown config keys {sorted(unknown)}"
        if problem:
            if instance is not None:
                instance.terminate()
            raise ContractError(problem)
        handle = Handle(instance if instance is not None else cls())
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
            if health is Health.OK and h.over_budget:
                health = Health.DEGRADED
            out[name] = {
                "state": h.state.value,
                "health": health.value,
                "error": h.error,
                "cpu_fraction": round(h.cpu_fraction, 4),
                "over_budget": h.over_budget,
                "shed": h.shed,
            }
        return out

    def tick(self, now: float) -> None:
        """Fire due timers and roll the CPU budget window. Call from the node's periodic loop."""
        for h in list(self.handles.values()):
            for timer in list(h.timers):
                if now + 1e-9 >= timer.due:
                    timer.due = max(timer.due + timer.interval, now)
                    self._run(h, timer.callback, "timer")
        elapsed = now - self._window_start
        if elapsed >= self.budget_window_s:
            for h in self.handles.values():
                h.cpu_fraction = h.cpu_window / elapsed
                was = h.over_budget
                h.over_budget = h.throttled or h.cpu_fraction > h.ext.manifest.max_cpu_fraction
                h.throttled = False
                if h.over_budget and not was:
                    self._log.warning(
                        "extension %s over CPU budget: %.0f%% > %.0f%%",
                        h.name,
                        100 * h.cpu_fraction,
                        100 * h.ext.manifest.max_cpu_fraction,
                    )
                h.cpu_window = 0.0
            self._window_start = now

    # ------------------------------------------------------------------ internals
    def _run(self, h: Handle, fn: Callable[[], None], what: str) -> None:
        """Run one extension callback: only while active, timed, isolated, budget-aware."""
        if h.state is not State.ACTIVE:
            return
        if self.enforce_budgets and h.cpu_window >= h.ext.manifest.max_cpu_fraction * self.budget_window_s:
            h.throttled = True  # allowance for this window used up: shed until the next one
            h.shed += 1
            return
        t0 = self._cpu_clock()
        try:
            fn()
        except Exception as exc:  # isolate: one bad extension must not stop the drone
            self._fail(h, f"{what}: {exc!r}")
        finally:
            h.cpu_window += self._cpu_clock() - t0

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
        h.timers.clear()
        terminate = getattr(h.ext, "terminate", None)  # isolated: stop the child process
        if terminate is not None:
            try:
                terminate()
            except Exception as exc:
                self._log.warning("could not stop %s cleanly: %r", h.name, exc)
