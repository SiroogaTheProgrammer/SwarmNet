"""Fleet maintenance and software update campaigns (ground side).

**Maintenance.** From every heartbeat: airborne hours since the last service
(``Heartbeat.flight_time_s``) and battery. A drone past its service interval is
flagged *maintenance due* and is no longer chosen for new tasks; a low battery
raises a warning. One alert per state change.

**Update campaigns.** Pushing software to a fleet is a high-impact action, so
only a ``commander`` may start one (audited, like every command). A campaign:

  1. offers the signed release to every live drone and streams the image in
     chunks over the mesh, re-sending the chunks each drone reports missing;
  2. **canary**: activates the first drone that staged it (it flies home,
     switches slots, health-checks); a rollback or rejection halts the
     campaign and nothing else is touched;
  3. **rollout**: then one drone at a time, so the swarm keeps covering its
     sectors (a drone switching builds is unavailable and its sectors move);
  4. done when every target runs the new build; halted (critical alert) if any
     drone rolls back or every drone rejects the release.

The ground only distributes what it was given. It cannot sign releases (the
release key lives offline), so a compromised ground station cannot push
firmware either.
"""

from __future__ import annotations

import hashlib
from dataclasses import dataclass, field
from typing import TYPE_CHECKING

from swarmnet.contracts import (
    EXT_ALERTS,
    UPDATE_CHUNK,
    UPDATE_OFFER,
    Alert,
    Heartbeat,
    Severity,
    UpdateChunk,
    UpdateOffer,
    UpdateStatus,
)

if TYPE_CHECKING:
    from .station import GroundStation

CAMPAIGN_ROLES = ("commander",)


@dataclass
class Campaign:
    campaign_id: int
    version: str
    image: bytes
    offer: UpdateOffer
    operator: str
    targets: tuple[int, ...]
    started: float
    stage: str = "distributing"  # distributing | canary | rollout | done | halted
    states: dict[int, UpdateStatus] = field(default_factory=dict)
    activating: int | None = None
    activating_since: float = 0.0
    detail: str = ""
    last_offer: float = -1e9

    def state(self, node: int) -> str:
        st = self.states.get(node)
        return st.state if st else "offered"


class FleetManager:
    def __init__(
        self,
        station: GroundStation,
        service_interval_h: float = 50.0,
        battery_low: float = 0.25,
        chunk_size: int = 8192,
        offer_interval_s: float = 10.0,
        activation_timeout_s: float = 240.0,
    ) -> None:
        self.station = station
        self.service_interval_s = service_interval_h * 3600
        self.battery_low = battery_low
        self.chunk_size = chunk_size
        self.offer_interval_s, self.activation_timeout_s = offer_interval_s, activation_timeout_s
        self.campaigns: list[Campaign] = []
        self.maintenance_due: set[int] = set()
        self.low_battery: set[int] = set()
        self.log: list[tuple[float, str, str]] = []  # (time, message, severity) for viewers
        self._resent: dict[tuple[int, int], float] = {}

    # ------------------------------------------------------------------ maintenance
    def on_heartbeat(self, hb: Heartbeat) -> None:
        if hb.flight_time_s >= self.service_interval_s and hb.node_id not in self.maintenance_due:
            self.maintenance_due.add(hb.node_id)
            hours, limit = hb.flight_time_s / 3600, self.service_interval_s / 3600
            self._alert(
                Severity.WARNING,
                f"D{hb.node_id} maintenance due: {hours:.1f} h airborne since "
                f"its last service (limit {limit:.0f} h)",
            )
        low = hb.battery < self.battery_low
        if low and hb.node_id not in self.low_battery:
            self.low_battery.add(hb.node_id)
            self._alert(
                Severity.WARNING, f"D{hb.node_id} battery low ({hb.battery:.0%}): return to base soon"
            )
        elif not low:
            self.low_battery.discard(hb.node_id)

    def fit_for_tasking(self, node: int) -> bool:
        return node not in self.maintenance_due and node not in self.low_battery

    def report(self) -> list[dict]:
        out = []
        for n, e in sorted(self.station.fleet.items()):
            hb_soft = getattr(e, "software", "")
            out.append(
                {
                    "node": n,
                    "software": hb_soft,
                    "maintenance_due": n in self.maintenance_due,
                    "battery_low": n in self.low_battery,
                }
            )
        return out

    # ------------------------------------------------------------------ campaigns
    def start_campaign(
        self, image: bytes, version: str, signature: bytes, *, operator: str, role: str
    ) -> Campaign | None:
        st = self.station
        now = st.clock.now()
        allowed = role in CAMPAIGN_ROLES
        from .station import AuditEntry

        st.audit.append(
            AuditEntry(
                now,
                operator,
                role,
                f"update_campaign {version}",
                0,
                allowed,
                "" if allowed else "only a commander may push software",
            )
        )
        if not allowed:
            return None
        targets = tuple(
            sorted(n for n, e in st.fleet.items() if n not in st.declared_lost and e.staleness(now) < 30)
        )
        cid = len(self.campaigns) + 1
        offer = UpdateOffer(
            now,
            0,
            cid,
            version,
            len(image),
            hashlib.sha256(image).hexdigest(),
            signature,
            self.chunk_size,
            targets,
        )
        c = Campaign(cid, version, image, offer, operator, targets, now)
        self.campaigns.append(c)
        self._alert(
            Severity.INFO,
            f"update campaign #{cid} ({version}) started by {operator} for "
            f"{', '.join(f'D{t}' for t in targets)}",
        )
        self._send_offer(c, now)
        for i in range(self._n_chunks(c)):
            self._send_chunk(c, i)
        return c

    def _n_chunks(self, c: Campaign) -> int:
        return max(1, -(-len(c.image) // self.chunk_size))

    def _send_offer(self, c: Campaign, now: float) -> None:
        c.last_offer = now
        o = c.offer
        self.station.bus.publish(
            UPDATE_OFFER,
            UpdateOffer(
                now, 0, o.campaign_id, o.version, o.size, o.sha256, o.signature, o.chunk_size, o.targets
            ),
        )

    def _send_chunk(self, c: Campaign, i: int) -> None:
        data = c.image[i * self.chunk_size : (i + 1) * self.chunk_size]
        chunk = UpdateChunk(self.station.clock.now(), 0, c.campaign_id, i, data)
        self.station.bus.publish(UPDATE_CHUNK, chunk)

    def on_status(self, s: UpdateStatus) -> None:
        c = next((x for x in self.campaigns if x.campaign_id == s.campaign_id), None)
        if c is None or s.node_id not in c.targets:
            return
        c.states[s.node_id] = s
        if s.state == "downloading":
            now = self.station.clock.now()
            for i in s.missing:  # re-send what this drone lacks (at most every 2 s per chunk)
                if now - self._resent.get((c.campaign_id, i), -1e9) >= 2.0:
                    self._resent[(c.campaign_id, i)] = now
                    self._send_chunk(c, i)

    def tick(self, now: float) -> None:
        for c in self.campaigns:
            if c.stage in ("done", "halted"):
                continue
            unanswered = [t for t in c.targets if c.state(t) in ("offered", "downloading")]
            if unanswered and now - c.last_offer >= self.offer_interval_s:
                self._send_offer(c, now)
            self._advance(c, now)

    def _advance(self, c: Campaign, now: float) -> None:
        live = [t for t in c.targets if t not in self.station.declared_lost]
        states = {t: c.state(t) for t in live}
        if live and all(s == "rejected" for s in states.values()):
            reasons = sorted({c.states[t].detail for t in live})
            self._halt(c, f"every drone rejected it: {'; '.join(reasons)}")
            return
        if c.activating is not None:
            s = states.get(c.activating)
            if s == "healthy":
                self._alert(
                    Severity.INFO, f"campaign #{c.campaign_id}: D{c.activating} healthy on {c.version}"
                )
                c.activating = None
                if c.stage == "canary":
                    c.stage = "rollout"
            elif s in ("rolled_back", "rejected"):
                why = c.states[c.activating].detail
                self._halt(c, f"D{c.activating} {s.replace('_', ' ')} ({why}); no other drone touched")
                return
            elif now - c.activating_since > self.activation_timeout_s:
                self._halt(c, f"D{c.activating} did not report back within {self.activation_timeout_s:.0f} s")
                return
            else:
                return
        if all(
            s == "healthy" or s == "rejected" and "not newer" in c.states[t].detail for t, s in states.items()
        ):
            c.stage = "done"
            self._alert(
                Severity.INFO,
                f"campaign #{c.campaign_id} complete: {c.version} on {', '.join(f'D{t}' for t in live)}",
            )
            return
        staged = [t for t in live if states[t] == "staged"]
        # drones in good order go first (a canary should not also be due for service)
        nxt = min(staged, key=lambda t: (not self.fit_for_tasking(t), t), default=None)
        if nxt is None:
            return
        if c.stage == "distributing":
            c.stage = "canary"
        who = f"campaign #{c.campaign_id} ({c.operator})"
        cmd = self.station.command("update_activate", nxt, operator=who, role="commander")
        if cmd is not None:
            c.activating, c.activating_since = nxt, now
            label = "canary" if c.stage == "canary" else "next"
            self._alert(
                Severity.INFO,
                f"campaign #{c.campaign_id}: {label} D{nxt} flies home to switch to {c.version}",
            )

    def _halt(self, c: Campaign, why: str) -> None:
        c.stage, c.detail, c.activating = "halted", why, None
        self._alert(Severity.CRITICAL, f"campaign #{c.campaign_id} ({c.version}) HALTED: {why}")

    def _alert(self, sev: Severity, msg: str) -> None:
        now = self.station.clock.now()
        self.log.append((now, msg, sev.value))
        self.station.bus.publish(EXT_ALERTS, Alert(now, 0, "fleet", sev, msg))
