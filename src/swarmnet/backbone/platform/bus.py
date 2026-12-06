"""In-process typed publish/subscribe bus.

This is the P0 implementation of the bus *port*. Delivery is synchronous and
FIFO: a message published from inside a callback is queued and delivered after
the current one finishes, so ordering is deterministic and recursion is bounded.
A ROS 2 / Zenoh adapter (P1+) implements the same ``publish``/``subscribe``
surface, so nothing above this file changes when the transport does.
"""

from __future__ import annotations

from collections import defaultdict, deque
from collections.abc import Callable
from dataclasses import dataclass
from typing import Any, TypeVar

from swarmnet.contracts import Topic

T = TypeVar("T")


@dataclass(eq=False)
class Subscription:
    topic: Topic
    callback: Callable[[Any], None]
    _bus: Bus

    def cancel(self) -> None:
        self._bus._unsubscribe(self)


class Bus:
    def __init__(self) -> None:
        self._subs: dict[str, list[Subscription]] = defaultdict(list)
        self._queue: deque[tuple[Topic, Any]] = deque()
        self._dispatching = False
        self.published: dict[str, int] = defaultdict(int)  # per-topic counters for telemetry

    def subscribe(self, topic: Topic[T], callback: Callable[[T], None]) -> Subscription:
        sub = Subscription(topic, callback, self)
        self._subs[topic.name].append(sub)
        return sub

    def _unsubscribe(self, sub: Subscription) -> None:
        subs = self._subs.get(sub.topic.name, [])
        if sub in subs:
            subs.remove(sub)

    def publish(self, topic: Topic[T], msg: T) -> None:
        if not isinstance(msg, topic.msg_type):
            raise TypeError(f"{topic.name} expects {topic.msg_type.__name__}, got {type(msg).__name__}")
        self._queue.append((topic, msg))
        if self._dispatching:
            return
        self._dispatching = True
        try:
            while self._queue:
                t, m = self._queue.popleft()
                self.published[t.name] += 1
                for sub in list(self._subs.get(t.name, ())):
                    sub.callback(m)
        finally:
            self._dispatching = False
            self._queue.clear()  # an exception aborts the batch rather than leaving stale messages
