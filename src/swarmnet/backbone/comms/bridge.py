"""Bus <-> mesh bridge.

Three rules:
  * **no relay loops**: a node forwards only messages it *originated*
    (``msg.node_id == own id``). Messages received from the mesh are republished
    on the local bus, where the bridge sees them again but does not forward them.
    Multi-hop relaying is the transport's job, not the bridge's.
  * **need to know**: only topics in ``accept`` are republished locally. A drone
    accepts peers' heartbeats and assignments but not their poses, so nothing on
    board can mistake another drone's position for its own. The ground accepts all.
  * **store and forward**: messages on ``reliable`` topics are held in a bounded
    outbox while ``sink`` (the ground) is unreachable, and flushed in order when a
    route returns. Drones work out of contact for minutes; what they learned
    there (a spoofer, a jammer) must still reach the operator.
"""

from __future__ import annotations

from collections import deque
from collections.abc import Callable, Collection
from dataclasses import dataclass
from typing import Any, Protocol

from swarmnet.contracts import Topic

from ..platform import Bus, Clock


@dataclass(frozen=True, slots=True)
class Envelope:
    src: int
    topic: Topic
    msg: Any
    sent: float


class Transport(Protocol):
    def send(self, env: Envelope) -> None: ...

    def bind(self, node_id: int, receiver: Callable[[Envelope], None]) -> None: ...

    def reachable(self, src: int, dst: int) -> bool:
        """Route knowledge, as a mesh routing protocol (OLSR, BATMAN) would provide."""
        ...


class CommsBridge:
    def __init__(
        self,
        bus: Bus,
        clock: Clock,
        node_id: int,
        transport: Transport,
        topics: dict[Topic, float],
        accept: Collection[Topic] | None = None,
        reliable: Collection[Topic] = (),
        sink: int | None = None,
        outbox_limit: int = 2000,
    ) -> None:
        """``topics``: what to send, mapped to the minimum send interval in seconds (0 = every message).
        ``accept``: which received topics to republish on the local bus (None = all).
        ``reliable`` + ``sink``: topics to hold while ``sink`` is unreachable."""
        self.bus, self.clock, self.node_id, self.transport = bus, clock, node_id, transport
        self._interval = dict(topics)
        self._accept = None if accept is None else {t.name for t in accept}
        self._reliable = {t.name for t in reliable}
        self.sink = sink
        self.outbox: deque[Envelope] = deque(maxlen=outbox_limit)  # oldest dropped when full
        self.rejected = 0
        self._last: dict[str, float] = {}
        self.sent = 0
        self.received = 0
        self.flushed = 0
        for topic in topics:
            bus.subscribe(topic, self._forwarder(topic))
        transport.bind(node_id, self._on_receive)

    def _sink_reachable(self) -> bool:
        return self.sink is None or self.transport.reachable(self.node_id, self.sink)

    def _forwarder(self, topic: Topic) -> Callable[[Any], None]:
        def forward(msg: Any) -> None:
            if getattr(msg, "node_id", None) != self.node_id:
                return  # not ours: received from the mesh, or a foreign message
            now = self.clock.now()
            last = self._last.get(topic.name)
            if last is not None and now - last < self._interval[topic] - 1e-9:
                return
            self._last[topic.name] = now
            env = Envelope(self.node_id, topic, msg, now)
            if topic.name in self._reliable and not self._sink_reachable():
                self.outbox.append(env)
                return
            self.flush()
            self.sent += 1
            self.transport.send(env)

        return forward

    def flush(self) -> None:
        """Send held messages, oldest first, if the sink is reachable again."""
        if not self.outbox or not self._sink_reachable():
            return
        while self.outbox:
            self.flushed += 1
            self.sent += 1
            self.transport.send(self.outbox.popleft())

    def _on_receive(self, env: Envelope) -> None:
        if env.src == self.node_id:
            return
        if self._accept is not None and env.topic.name not in self._accept:
            self.rejected += 1
            return
        self.received += 1
        self.bus.publish(env.topic, env.msg)
