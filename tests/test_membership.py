from __future__ import annotations

from swarmnet.backbone.swarm import Membership
from swarmnet.contracts import Heartbeat


def hb(node: int, prio: float, t: float = 0.0) -> Heartbeat:
    return Heartbeat(t, node, seq=0, priority=prio)


def test_leader_failover_and_readmit() -> None:
    changes = []
    m = Membership(node_id=1, priority=1.0, timeout_s=1.5, on_change=lambda i, a: changes.append((i, a)))
    m.on_heartbeat(hb(2, 5.0), now=0.0)
    m.on_heartbeat(hb(3, 3.0), now=0.0)
    assert m.leader() == 2 and not m.is_leader()

    # node 2 goes silent
    for t in (0.5, 1.0, 1.5):
        m.on_heartbeat(hb(3, 3.0, t), now=t)
        m.tick(t)
    m.tick(2.0)
    assert (2, False) in changes and m.leader() == 3

    m.on_heartbeat(hb(2, 5.0, 3.0), now=3.0)
    assert changes[-1] == (2, True) and m.leader() == 2


def test_tie_goes_to_lowest_id_on_every_node() -> None:
    views = []
    for me in (4, 7, 9):
        m = Membership(me, priority=1.0)
        for other in (4, 7, 9):
            m.on_heartbeat(hb(other, 1.0), now=0.0)
        views.append(m.leader())
    assert views == [4, 4, 4]  # all nodes agree without exchanging votes


def test_own_heartbeat_ignored() -> None:
    m = Membership(1, 1.0)
    m.on_heartbeat(hb(1, 9.0), now=0.0)
    assert m.live_members() == [1]
