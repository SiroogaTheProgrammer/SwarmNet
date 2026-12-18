"""On-drone software update agent: verify, download, stage, activate safely, roll back.

The ground offers a release (``ground/update_offer``) and streams it in chunks
(``ground/update_chunk``). The agent:

  1. **verifies the offer** before downloading anything: Ed25519 signature by the
     *release* key (provisioned at manufacture; a swarm key cannot sign
     releases) over the release manifest, and a version strictly newer than the
     running one (no rollback to an old, vulnerable build);
  2. **downloads** chunks, re-requesting missing ones in its status reports;
  3. **checks the SHA-256** of the reassembled image against the signed hash and
     writes it to the *inactive* slot (A/B), so the running software is untouched;
  4. **activates** only when the ground commands it (``update_activate``) *and*
     the drone is safe: it flies home first and switches at home;
  5. **health-checks** the new build for ``health_window_s`` (navigation alive,
     no failed extensions, a probe the node supplies) and **rolls back** to the
     previous slot on any failure, then reports why.

Status goes back on ``swarm/update_status``; the latest state is repeated every
few seconds for a minute after each change, because the mesh is lossy and the
ground's rollout waits on it. Standard library plus the release
verification in ``comms/security.py`` (the one module allowed to use
``cryptography``).

Honest limits: the "slots" are in memory in simulation (on hardware they are
partitions and a bootloader flag); the health probe can only catch faults that
show within its window; and a release key compromise defeats all of this, so
that key must live offline (hardware token), never on a drone or the ground station.
"""

from __future__ import annotations

import hashlib
import math
from collections.abc import Callable
from dataclasses import dataclass

from swarmnet.contracts import (
    UPDATE_CHUNK,
    UPDATE_OFFER,
    UPDATE_STATUS,
    UpdateChunk,
    UpdateOffer,
    UpdateStatus,
    release_manifest,
)

from .platform import Bus, Clock

GROUND_ID = 0


def version_tuple(v: str) -> tuple[int, ...]:
    try:
        return tuple(int(x) for x in v.split("."))
    except ValueError:
        return (-1,)


@dataclass
class _Download:
    offer: UpdateOffer
    chunks: dict[int, bytes]
    total: int


class UpdateAgent:
    def __init__(
        self,
        bus: Bus,
        clock: Clock,
        node_id: int,
        version: str,
        release_key: bytes | None,
        health_probe: Callable[[], str | None],
        on_activate: Callable[[str], None],
        health_window_s: float = 20.0,
        status_interval_s: float = 3.0,
        repeat_s: float = 60.0,
    ) -> None:
        self.bus, self.clock, self.node_id = bus, clock, node_id
        self.version = version
        self.release_key = release_key
        self.health_probe, self.on_activate = health_probe, on_activate
        self.health_window_s, self.status_interval_s = health_window_s, status_interval_s
        self.repeat_s = repeat_s
        self.slots: dict[str, str | None] = {"active": version, "inactive": None}
        self.staged: UpdateOffer | None = None
        self.pending_activation = False
        self._dl: _Download | None = None
        self._activating: tuple[UpdateOffer, float, str] | None = None  # offer, since, previous version
        self._seen: set[tuple[int, str]] = set()
        self._last_status = -1e9
        self._latest: UpdateStatus | None = None
        self._latest_since = -1e9
        self.history: list[UpdateStatus] = []
        bus.subscribe(UPDATE_OFFER, self._on_offer)
        bus.subscribe(UPDATE_CHUNK, self._on_chunk)

    # ------------------------------------------------------------------ inputs
    def _status(
        self, offer: UpdateOffer, state: str, missing: tuple[int, ...] = (), detail: str = ""
    ) -> None:
        st = UpdateStatus(
            self.clock.now(), self.node_id, offer.campaign_id, offer.version, state, missing, detail
        )
        self.history.append(st)
        self._latest, self._latest_since, self._last_status = st, st.stamp, st.stamp
        self.bus.publish(UPDATE_STATUS, st)

    def _on_offer(self, o: UpdateOffer) -> None:
        if o.node_id != GROUND_ID or (o.targets and self.node_id not in o.targets):
            return
        key = (o.campaign_id, o.version)
        if key in self._seen:
            return
        self._seen.add(key)
        if self.release_key is None:
            self._status(o, "rejected", detail="no release key provisioned")
            return
        from .comms.security import verify_release

        manifest = release_manifest(o.campaign_id, o.version, o.size, o.sha256)
        if not verify_release(self.release_key, o.signature, manifest):
            self._status(o, "rejected", detail="bad release signature")
            return
        if version_tuple(o.version) <= version_tuple(self.version):
            self._status(o, "rejected", detail=f"not newer than {self.version}: rollback refused")
            return
        self._dl = _Download(o, {}, max(1, math.ceil(o.size / o.chunk_size)))
        self._status(o, "downloading", self._missing())

    def _on_chunk(self, c: UpdateChunk) -> None:
        dl = self._dl
        if dl is None or c.node_id != GROUND_ID or c.campaign_id != dl.offer.campaign_id:
            return
        if 0 <= c.index < dl.total and len(c.data) <= dl.offer.chunk_size:
            dl.chunks[c.index] = c.data
        if len(dl.chunks) == dl.total:
            image = b"".join(dl.chunks[i] for i in range(dl.total))
            self._dl = None
            if len(image) != dl.offer.size or hashlib.sha256(image).hexdigest() != dl.offer.sha256:
                self._status(dl.offer, "rejected", detail="image hash does not match the signed release")
                self._seen.discard((dl.offer.campaign_id, dl.offer.version))  # allow a clean retry
                return
            self.slots["inactive"] = dl.offer.version
            self.staged = dl.offer
            self._status(dl.offer, "staged")

    def _missing(self) -> tuple[int, ...]:
        dl = self._dl
        return tuple(i for i in range(dl.total) if i not in dl.chunks)[:32] if dl else ()

    # ------------------------------------------------------------------ activation
    def request_activation(self) -> bool:
        """The ground ordered the switch. Returns False if nothing is staged."""
        if self.staged is None:
            return False
        self.pending_activation = True
        return True

    def activate_now(self) -> None:
        """Called by the node once it is safe (at home). Swaps slots and starts the health window."""
        offer = self.staged
        if offer is None:
            return
        previous = self.version
        self.slots = {"active": offer.version, "inactive": previous}
        self.version = offer.version
        self.staged, self.pending_activation = None, False
        self.on_activate(offer.version)
        self._activating = (offer, self.clock.now(), previous)
        self._status(offer, "activating")

    @property
    def busy(self) -> bool:
        return self.pending_activation or self._activating is not None

    def tick(self, now: float) -> None:
        if self._activating is not None:
            offer, since, previous = self._activating
            problem = self.health_probe()
            if problem is not None:
                self.slots = {"active": previous, "inactive": offer.version}
                self.version = previous
                self._activating = None
                self.on_activate(previous)
                self._status(offer, "rolled_back", detail=problem)
            elif now - since >= self.health_window_s:
                self._activating = None
                self._status(offer, "healthy")
        if self._dl is not None and now - self._last_status >= self.status_interval_s:
            self._status(self._dl.offer, "downloading", self._missing())
        elif (
            self._latest is not None
            and now - self._last_status >= self.status_interval_s
            and now - self._latest_since <= self.repeat_s
        ):
            # the mesh is lossy and the ground waits on these: repeat the latest state for a while
            self._last_status = now
            old = self._latest
            self.bus.publish(
                UPDATE_STATUS,
                UpdateStatus(
                    now, self.node_id, old.campaign_id, old.version, old.state, old.missing, old.detail
                ),
            )
