"""Ground truth for the swarm simulation: flight, sensors, threats, intruders, radio.

Everything here is the *world*, which the backbone never sees directly. It only
receives sensor messages on its bus, as it would from real drivers.

Physics models (deliberately simple, documented so they can be challenged):
  * GNSS jamming: J/N(d) = P - 20 log10(d) (free space), C/N0 = C0 - 10 log10(1 + J/N);
    the receiver loses lock below ``gnss_loss_cn0_dbhz``.
  * GNSS spoofing: inside the spoofer's radius the receiver reports a position
    that drags away at ``drag_mps`` from the moment it entered; C/N0 rises 3 dB.
  * Map-matching: absolute fix (sigma ~4 m) at 1 Hz, except over featureless zones.
  * EO detector: detection probability 0.95 exp(-(r/450 m)^2), 0.8 deg bearing noise,
    plus random low-confidence clutter (birds).
  * Radio: unit-disk range, multi-hop relaying over the connectivity graph,
    independent loss and latency per hop.
"""

from __future__ import annotations

import heapq
import itertools
import math
import random
from collections import deque
from collections.abc import Callable

from swarmnet.backbone.comms import Envelope
from swarmnet.contracts import EoContact, GnssFix, MapMatchFix, Setpoint, Vec3, VioDelta

from .scenario import Intruder, SwarmScenario


class TruthDrone:
    def __init__(self, node_id: int, start: Vec3) -> None:
        self.node_id = node_id
        self.pos = start
        self.alive = True
        self.setpoint: Setpoint | None = None

    def on_setpoint(self, sp: Setpoint) -> None:
        self.setpoint = sp

    def step(self, dt: float, estimate: Vec3) -> Vec3:
        """Fly toward the setpoint *as the autopilot believes*: direction comes from
        (setpoint - estimated position). A wrong estimate moves the real drone wrongly."""
        if not self.alive or self.setpoint is None:
            return Vec3()
        to = self.setpoint.position - estimate
        d = to.norm()
        if d < 1e-6:
            return Vec3()
        step = min(d, self.setpoint.speed * dt)
        delta = to * (step / d)
        self.pos = self.pos + delta
        return delta


class IntruderTruth:
    def __init__(self, spec: Intruder) -> None:
        self.spec = spec
        self.pos = spec.waypoints[0]
        self._target = 1 % len(spec.waypoints)

    def active(self, t: float) -> bool:
        return self.spec.start <= t < self.spec.end

    def step(self, t: float, dt: float) -> None:
        if not self.active(t) or len(self.spec.waypoints) < 2:
            return
        remaining = self.spec.speed * dt
        while remaining > 1e-9:
            to = self.spec.waypoints[self._target] - self.pos
            d = to.norm()
            if d <= remaining:
                self.pos = self.spec.waypoints[self._target]
                self._target = (self._target + 1) % len(self.spec.waypoints)
                remaining -= d
            else:
                self.pos = self.pos + to * (remaining / d)
                remaining = 0.0


class DroneSensors:
    def __init__(self, scn: SwarmScenario, node_id: int) -> None:
        self.scn = scn
        self.rng = random.Random(scn.seed * 1000 + node_id)
        self._next_gnss = 0.0
        self._next_mm = 0.0
        self._next_eo = 0.0
        self._spoof_entry: dict[int, float] = {}
        self.last_cn0 = scn.gnss_cn0_dbhz
        self.spoof_offset = Vec3()

    def vio(self, t: float, dt: float, true_delta: Vec3) -> VioDelta:
        g, s, k = self.rng.gauss, self.scn.vio_sigma, 1.0 + self.scn.vio_scale_error
        d = Vec3(true_delta.x * k + g(0, s), true_delta.y * k + g(0, s), true_delta.z * k + g(0, s))
        return VioDelta(t, dt, d, s)

    def cn0(self, t: float, truth: Vec3) -> float:
        jn_lin = 0.0
        for j in self.scn.jammers:
            if j.start <= t < j.end:
                d = max(10.0, (truth - j.position).norm())
                jn_lin += 10 ** ((j.power_db - 20 * math.log10(d)) / 10)
        return self.scn.gnss_cn0_dbhz - 10 * math.log10(1 + jn_lin)

    def gnss(self, t: float, truth: Vec3) -> GnssFix | None:
        if t + 1e-9 < self._next_gnss:
            return None
        self._next_gnss += 0.2  # 5 Hz
        cn0 = self.cn0(t, truth)
        offset = Vec3()
        for i, s in enumerate(self.scn.spoofers):
            inside = s.start <= t < s.end and (truth - s.position).norm_h() <= s.radius_m
            if inside:
                entry = self._spoof_entry.setdefault(i, t)
                offset = offset + s.drag_mps * (t - entry)
                cn0 = max(cn0, self.scn.gnss_cn0_dbhz) + 3.0  # spoofer overpowers the real signal
            else:
                self._spoof_entry.pop(i, None)  # receiver re-locks on the real signal
        self.spoof_offset = offset
        cn0 += self.rng.gauss(0, 0.5)
        self.last_cn0 = cn0
        if cn0 < self.scn.gnss_loss_cn0_dbhz:
            return None
        g, sh, sv = self.rng.gauss, self.scn.gnss_sigma_h, self.scn.gnss_sigma_v
        p = truth + offset + Vec3(g(0, sh), g(0, sh), g(0, sv))
        return GnssFix(t, p, sh, sv, 12, cn0)

    def mapmatch(self, t: float, truth: Vec3) -> MapMatchFix | None:
        if t + 1e-9 < self._next_mm:
            return None
        self._next_mm += 1.0
        if any(z.kind == "featureless" and z.contains(truth) for z in self.scn.terrain):
            return None
        g, s = self.rng.gauss, self.scn.mapmatch_sigma
        return MapMatchFix(t, Vec3(truth.x + g(0, s), truth.y + g(0, s), truth.z), s, 0.8)

    def eo(self, t: float, truth: Vec3, intruders: list[Vec3]) -> list[EoContact]:
        if t + 1e-9 < self._next_eo:
            return []
        self._next_eo += 0.5  # 2 Hz
        out = []
        for p in intruders:
            r = (p - truth).norm()
            if r > 900 or self.rng.random() > 0.95 * math.exp(-((r / 450) ** 2)):
                continue
            bearing = math.atan2(p.y - truth.y, p.x - truth.x) + self.rng.gauss(0, math.radians(0.8))
            elev = math.atan2(p.z - truth.z, max(1.0, (p - truth).norm_h()))
            out.append(EoContact(t, bearing, elev, 2000.0 / max(r, 1.0), self.rng.uniform(0.6, 0.95)))
        if self.rng.random() < 0.25:  # clutter: birds, glints
            out.append(EoContact(t, self.rng.uniform(-math.pi, math.pi), self.rng.uniform(-0.2, 0.4),
                                 self.rng.uniform(1, 6), self.rng.uniform(0.2, 0.65)))
        return out


class SimRadio:
    """Shared multi-hop radio; implements the backbone's ``Transport`` port."""

    def __init__(self, cfg, seed: int) -> None:
        self.cfg = cfg
        self.rng = random.Random(seed * 7919 + 1)
        self.positions: dict[int, Vec3] = {}
        self.edges: list[tuple[int, int]] = []
        self._hops: dict[int, dict[int, int]] = {}
        self._receivers: dict[int, Callable[[Envelope], None]] = {}
        self._queue: list[tuple[float, int, int, Envelope]] = []
        self._seq = itertools.count()
        self.now = 0.0
        self.delivered = 0
        self.dropped = 0

    def bind(self, node_id: int, receiver: Callable[[Envelope], None]) -> None:
        self._receivers[node_id] = receiver

    def set_positions(self, now: float, positions: dict[int, Vec3]) -> None:
        self.now = now
        self.positions = positions
        ids = sorted(positions)
        r = self.cfg.range_m
        self.edges = [(a, b) for i, a in enumerate(ids) for b in ids[i + 1:]
                      if (positions[a] - positions[b]).norm() <= r]
        adj: dict[int, list[int]] = {i: [] for i in ids}
        for a, b in self.edges:
            adj[a].append(b)
            adj[b].append(a)
        self._hops = {}
        for src in ids:  # BFS hop counts
            dist = {src: 0}
            q = deque([src])
            while q:
                u = q.popleft()
                for v in adj[u]:
                    if v not in dist:
                        dist[v] = dist[u] + 1
                        q.append(v)
            self._hops[src] = dist

    def hops(self, a: int, b: int) -> int | None:
        return self._hops.get(a, {}).get(b)

    def reachable(self, src: int, dst: int) -> bool:
        return self.hops(src, dst) is not None

    def send(self, env: Envelope) -> None:
        for dst, h in self._hops.get(env.src, {}).items():
            if dst == env.src or dst not in self._receivers:
                continue
            if self.rng.random() > (1 - self.cfg.loss) ** h:
                self.dropped += 1
                continue
            heapq.heappush(self._queue, (self.now + h * self.cfg.latency_s, next(self._seq), dst, env))

    def deliver(self, now: float) -> None:
        while self._queue and self._queue[0][0] <= now + 1e-9:
            _, _, dst, env = heapq.heappop(self._queue)
            if dst in self.positions:  # dead nodes receive nothing
                self.delivered += 1
                self._receivers[dst](env)
