"""Membership and leader election (B2), transport-independent.

Ported in design from the legacy swarmBalancer simulator (legacy/swarm-balancer
branch, python/swarm/sim/membership.py), rewritten to be pure logic: it is fed
heartbeats and a time, and reports changes. Wiring to a transport is the
caller's job, which keeps this testable and reusable over any comms layer.

* A peer silent for ``timeout`` is *suspected*; heard again, it is *readmitted*.
* Leader = live member with the highest priority (ties -> lowest id). Every node
  evaluates the same rule on its own view, so views converge on one leader within
  one timeout of a failure, with no extra election messages.

Not yet handled (P2): Byzantine members lying in heartbeats, partitions that
elect two leaders, authenticated heartbeats. Those live in comms + consensus.
"""

from __future__ import annotations

from collections.abc import Callable
from dataclasses import dataclass

from swarmnet.contracts import Heartbeat

MemberChange = Callable[[int, bool], None]  # (node_id, alive)


@dataclass
class _Peer:
    last_seen: float
    priority: float
    hb: Heartbeat | None = None
    suspected: bool = False


class Membership:
    def __init__(self, node_id: int, priority: float, timeout_s: float = 1.5,
                 on_change: MemberChange | None = None) -> None:
        self.node_id = node_id
        self.priority = priority
        self.timeout_s = timeout_s
        self.on_change = on_change
        self._peers: dict[int, _Peer] = {}

    def on_heartbeat(self, hb: Heartbeat, now: float) -> None:
        if hb.node_id == self.node_id:
            return
        peer = self._peers.get(hb.node_id)
        if peer is None:
            self._peers[hb.node_id] = _Peer(now, hb.priority, hb)
            self._notify(hb.node_id, True)
            return
        # P2: reject replayed/out-of-order heartbeats (hb.seq <= peer.hb.seq) once links are authenticated.
        peer.last_seen, peer.priority, peer.hb = now, hb.priority, hb
        if peer.suspected:
            peer.suspected = False
            self._notify(hb.node_id, True)

    def tick(self, now: float) -> None:
        for pid, peer in self._peers.items():
            if not peer.suspected and now - peer.last_seen > self.timeout_s:
                peer.suspected = True
                self._notify(pid, False)

    def forget(self, node_id: int) -> None:
        """Operator declared ``node_id`` lost for good: drop it from the quorum base.

        This is the human decision that unblocks a swarm which lost half its members.
        If the drone is heard again it simply rejoins.
        """
        if self._peers.pop(node_id, None) is not None:
            self._notify(node_id, False)

    def live_members(self) -> list[int]:
        return sorted([self.node_id] + [pid for pid, p in self._peers.items() if not p.suspected])

    def leader(self) -> int:
        def key(i: int) -> tuple[float, int]:
            prio = self.priority if i == self.node_id else self._peers[i].priority
            return (prio, -i)

        return max(self.live_members(), key=key)

    def is_leader(self) -> bool:
        return self.leader() == self.node_id

    def has_quorum(self) -> bool:
        """True if the live members are a strict majority of every member ever seen.

        Only one side of a network partition can have a quorum, so only one leader
        may change shared decisions (split-brain protection). Trade-off: if half or
        more of the fleet is genuinely lost, nobody has a quorum until an operator
        declares those drones lost.
        """
        return 2 * len(self.live_members()) > len(self._peers) + 1

    def heartbeat_of(self, node_id: int) -> Heartbeat | None:
        peer = self._peers.get(node_id)
        return peer.hb if peer else None

    def _notify(self, node_id: int, alive: bool) -> None:
        if self.on_change:
            self.on_change(node_id, alive)
