"""Sector allocation (B2): the ground gives intent, the swarm decides who flies what.

The current leader (from ``Membership``) owns the assignment table:
  * **sticky**: a sector stays with its drone while that drone is alive, so the
    swarm does not reshuffle on every heartbeat;
  * **failover**: sectors of a suspected drone go to the least-loaded, nearest
    live drone;
  * **rebalance**: if one drone has 2+ more sectors than another, one moves.

The leader re-broadcasts the whole table every ``publish_interval_s``. That is
idempotent, so lost messages heal themselves. Every table carries an **epoch**
that the leader bumps on each change; drones adopt any table with an epoch at
least as high as theirs. So when a partition heals and an old leader with a
stale table takes over again, it first adopts the newer table it hears.

Partitions: only a leader whose side holds a strict majority of all drones ever
seen may change or publish the table (``Membership.has_quorum``). A cut-off
minority keeps flying its last assignment - intent survives comms loss.

Not handled yet (honest): Byzantine leaders are not detected, and if half or
more of the fleet is lost nobody has a quorum until an operator intervenes.
"""

from __future__ import annotations

from swarmnet.contracts import ASSIGNMENTS, MISSION, Assignment, Mission, Vec3

from ..platform import Bus, Clock
from .membership import Membership


class Tasking:
    def __init__(
        self,
        bus: Bus,
        clock: Clock,
        node_id: int,
        membership: Membership,
        publish_interval_s: float = 2.0,
        settle_s: float = 3.0,
    ) -> None:
        self.bus, self.clock, self.node_id = bus, clock, node_id
        self.membership = membership
        self.publish_interval_s = publish_interval_s
        self.settle_s = settle_s  # wait for heartbeats before the first allocation
        self.mission: Mission | None = None
        self._mission_t = 0.0
        self.table: dict[int, int] = {}  # sector_id -> assignee
        self.epoch = 0
        self.own_position = Vec3()
        self.available = True  # False while an operator override has this drone busy
        self._last_publish = -1e9
        self.changes = 0  # how often our own sector list changed (for telemetry)
        self._own: tuple[int, ...] = ()
        bus.subscribe(MISSION, self._on_mission)
        bus.subscribe(ASSIGNMENTS, self._on_assignment)

    # ------------------------------------------------------------------ inputs
    def _on_mission(self, m: Mission) -> None:
        if self.mission is None or m.mission_id != self.mission.mission_id:
            self.mission = m
            self._mission_t = self.clock.now()
            self.table = {}
            self.epoch = 0

    def _on_assignment(self, a: Assignment) -> None:
        if self.mission is None or a.mission_id != self.mission.mission_id:
            return
        if a.epoch < self.epoch:
            return  # stale table (e.g. from before a partition healed)
        # Only a quorum leader publishes, so any table at our epoch or newer is authoritative.
        self.epoch = a.epoch
        self.table[a.sector_id] = a.assignee
        self._note_own()

    # ------------------------------------------------------------------ outputs
    def own_sectors(self) -> tuple[int, ...]:
        return tuple(sorted(s for s, a in self.table.items() if a == self.node_id))

    def tick(self, now: float) -> None:
        if self.mission is None or not self.membership.is_leader():
            return
        if now - self._mission_t < self.settle_s:
            return
        if not self.membership.has_quorum():
            return  # minority partition: keep flying the last known table, change nothing
        changed = self._allocate()
        if changed:
            self.epoch += 1
        if changed or now - self._last_publish >= self.publish_interval_s:
            self._last_publish = now
            for sid, assignee in sorted(self.table.items()):
                self.bus.publish(
                    ASSIGNMENTS,
                    Assignment(now, self.node_id, self.mission.mission_id, sid, assignee, self.epoch),
                )

    # ------------------------------------------------------------------ allocation
    def _allocate(self) -> bool:
        assert self.mission is not None
        # Workers: live members not busy with an operator override. Busy drones still count
        # for quorum, but their sectors go to someone who can fly them.
        live = [m for m in self.membership.live_members() if self._is_available(m)]
        if not live:
            return False
        sectors = {s.sector_id: s for s in self.mission.sectors}
        before = dict(self.table)
        self.table = {sid: a for sid, a in self.table.items() if a in live and sid in sectors}
        load = {m: 0 for m in live}
        for a in self.table.values():
            load[a] += 1

        def dist(member: int, sid: int) -> float:
            return (self._position_of(member) - sectors[sid].center).norm_h()

        for sid in sorted(set(sectors) - set(self.table)):
            best = min(live, key=lambda m: (load[m], dist(m, sid), m))
            self.table[sid] = best
            load[best] += 1

        while live:
            hi = max(live, key=lambda m: (load[m], -m))
            lo = min(live, key=lambda m: (load[m], m))
            if load[hi] - load[lo] < 2:
                break
            sid = min((s for s, a in self.table.items() if a == hi), key=lambda s: (dist(lo, s), s))
            self.table[sid] = lo
            load[hi] -= 1
            load[lo] += 1

        self._note_own()
        return self.table != before

    def _is_available(self, member: int) -> bool:
        if member == self.node_id:
            return self.available
        hb = self.membership.heartbeat_of(member)
        return hb.available if hb is not None else True

    def _position_of(self, member: int) -> Vec3:
        if member == self.node_id:
            return self.own_position
        hb = self.membership.heartbeat_of(member)
        return hb.position if hb and hb.position else Vec3()

    def _note_own(self) -> None:
        own = self.own_sectors()
        if own != self._own:
            self._own = own
            self.changes += 1
