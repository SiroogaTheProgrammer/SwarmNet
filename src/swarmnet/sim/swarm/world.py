"""Ground truth for the swarm simulation: flight, sensors, threats, intruders, radio.

Everything here is the *world*, which the backbone never sees directly. It only
receives sensor messages on its bus, as it would from real drivers.

Physics models (deliberately simple, documented so they can be challenged):
  * Flight: point mass. The autopilot commands a ground velocity toward the
    setpoint (slowing down near it) from the *estimated* position and velocity,
    with acceleration limited to ``max_accel``. Wind acts as drag toward the
    local wind velocity (steady wind + Ornstein-Uhlenbeck gusts per drone).
  * IMU: true acceleration + slowly drifting bias + white noise.
  * EO chips (``eo_mode = "pixels"``): 15x15 sky windows around candidates, 0.5 mrad
    per pixel. A small drone (0.6 m span) is a compact dark blob whose size falls
    with range and fades below a pixel; birds (0.3-1 m, kept near each drone for a
    while) flap, so their blob changes shape every frame; empty windows add noise
    candidates. Bearing noise 0.5 deg.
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
from swarmnet.contracts import EoChip, EoContact, GnssFix, ImuSample, MapMatchFix, Setpoint, Vec3, VioDelta

from .scenario import Intruder, SwarmScenario


class TruthDrone:
    """Point-mass flight with an acceleration-limited velocity controller and wind."""

    def __init__(self, node_id: int, start: Vec3, scn: SwarmScenario | None = None) -> None:
        self.node_id = node_id
        self.pos = start
        self.vel = Vec3()
        self.accel = Vec3()  # last true acceleration (what an ideal IMU would measure)
        self.alive = True
        self.setpoint: Setpoint | None = None
        self.max_accel = scn.max_accel if scn else 4.0
        self.tau = scn.velocity_tau_s if scn else 0.8
        self.drag = scn.wind_drag if scn else 0.15
        self.wind = scn.wind_mps if scn else Vec3()
        self.gust_sigma = scn.gust_sigma if scn else 0.0
        self.gust_tau = scn.gust_tau_s if scn else 5.0
        self.gust = Vec3()
        self.rng = random.Random((scn.seed if scn else 0) * 31 + node_id)

    def on_setpoint(self, sp: Setpoint) -> None:
        self.setpoint = sp

    def _gust_step(self, dt: float) -> None:
        if self.gust_sigma <= 0:
            return
        a = math.exp(-dt / self.gust_tau)
        b = self.gust_sigma * math.sqrt(1 - a * a)
        g = self.rng.gauss
        self.gust = Vec3(self.gust.x * a + b * g(0, 1), self.gust.y * a + b * g(0, 1), 0.0)

    def step(self, dt: float, estimate: Vec3, est_vel: Vec3 | None = None) -> Vec3:
        """Advance one step; returns the true displacement.

        Steering uses (setpoint - *estimated* position) and the *estimated* velocity,
        like a real autopilot: a fooled navigation estimate flies the real drone wrong.
        """
        if not self.alive:
            return Vec3()
        est_vel = self.vel if est_vel is None else est_vel
        if self.setpoint is not None:
            to = self.setpoint.position - estimate
            d = to.norm()
            speed = min(self.setpoint.speed, math.sqrt(2 * self.max_accel * 0.6 * d))  # brake into the point
            v_cmd = to * (speed / d) if d > 1e-6 else Vec3()
        else:
            v_cmd = Vec3()
        a_cmd = (v_cmd - est_vel) * (1.0 / self.tau)
        n = a_cmd.norm()
        if n > self.max_accel:
            a_cmd = a_cmd * (self.max_accel / n)
        self._gust_step(dt)
        wind = self.wind + self.gust
        a_wind = Vec3(wind.x - self.vel.x, wind.y - self.vel.y, 0.0) * self.drag
        self.accel = a_cmd + a_wind
        start = self.pos
        self.pos = self.pos + self.vel * dt + self.accel * (0.5 * dt * dt)
        self.vel = self.vel + self.accel * dt
        return self.pos - start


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
        self._imu_bias = Vec3()
        self._birds: list[list[float]] = []  # [bearing, range_m, phase, life_s, span_m, contrast]
        self.last_cn0 = scn.gnss_cn0_dbhz
        self.spoof_offset = Vec3()

    def vio(self, t: float, dt: float, true_delta: Vec3) -> VioDelta:
        g, s, k = self.rng.gauss, self.scn.vio_sigma, 1.0 + self.scn.vio_scale_error
        d = Vec3(true_delta.x * k + g(0, s), true_delta.y * k + g(0, s), true_delta.z * k + g(0, s))
        return VioDelta(t, dt, d, s)

    def imu(self, t: float, dt: float, true_accel: Vec3) -> ImuSample:
        g, s, b = self.rng.gauss, self.scn.imu_sigma, self.scn.imu_bias_walk * math.sqrt(dt)
        bias = self._imu_bias
        self._imu_bias = Vec3(bias.x + g(0, b), bias.y + g(0, b), bias.z + g(0, b))
        a = true_accel + self._imu_bias
        return ImuSample(t, Vec3(a.x + g(0, s), a.y + g(0, s), a.z + g(0, s)), s)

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

    def camera_due(self, t: float) -> bool:
        if t + 1e-9 < self._next_mm:
            return False
        self._next_mm += 1.0  # 1 Hz
        return True

    def mapmatch(self, t: float, truth: Vec3) -> MapMatchFix | None:
        """Stand-in (``mapmatch_mode = "model"``): noisy truth, none over featureless zones."""
        if not self.camera_due(t):
            return None
        if any(z.kind == "featureless" and z.contains(truth) for z in self.scn.terrain):
            return None
        g, s = self.rng.gauss, self.scn.mapmatch_sigma
        return MapMatchFix(t, Vec3(truth.x + g(0, s), truth.y + g(0, s), truth.z), s, 0.8)

    IFOV = 0.0005  # rad per pixel
    CHIP = 15

    def _chip(self, size_px: float, aspect: float, angle: float,
              contrast: float) -> tuple[tuple[float, ...], ...]:
        g, n, half = self.rng.gauss, self.CHIP, (self.CHIP - 1) / 2
        sky = self.rng.uniform(0.55, 0.85)
        grad = self.rng.uniform(-0.01, 0.01)
        psf = 1.5  # optics + atmosphere blur, FWHM in pixels
        maj, mnr = size_px * math.sqrt(aspect), size_px / math.sqrt(aspect)
        sig_major = math.hypot(maj, psf) / 2.355
        sig_minor = math.hypot(mnr, psf) / 2.355
        # blur spreads a small object's contrast: peak falls once it is near the blur size
        amp = contrast * (size_px * size_px) / (size_px * size_px + psf * psf)
        ca, sa = math.cos(angle), math.sin(angle)
        rows = []
        for r in range(n):
            row = []
            for c in range(n):
                dx, dy = c - half, r - half
                u, v = dx * ca + dy * sa, -dx * sa + dy * ca
                blob = 0.0
                if contrast:
                    blob = amp * math.exp(-0.5 * ((u / sig_major) ** 2 + (v / sig_minor) ** 2))
                row.append(sky + grad * r - blob + g(0, 0.015))
            rows.append(tuple(row))
        return tuple(rows)

    def eo_chips(self, t: float, truth: Vec3, intruders: list[Vec3]) -> list[EoChip]:
        if t + 1e-9 < self._next_eo:
            return []
        dt = 0.5
        self._next_eo += dt  # 2 Hz
        rng, out = self.rng, []
        for p in intruders:
            r = (p - truth).norm()
            if r > 1000:
                continue
            bearing = math.atan2(p.y - truth.y, p.x - truth.x) + rng.gauss(0, math.radians(0.5))
            elev = math.atan2(p.z - truth.z, max(1.0, (p - truth).norm_h()))
            size = 0.6 / (r * self.IFOV)
            pix = self._chip(size, rng.uniform(1.0, 1.25), rng.uniform(0, math.pi), 0.25)
            out.append(EoChip(t, bearing, elev, pix, self.IFOV))
        # birds: appear near the drone, linger, flap (shape changes every frame)
        if rng.random() < 0.02 and len(self._birds) < 3:
            self._birds.append([rng.uniform(-math.pi, math.pi), rng.uniform(40, 300), rng.uniform(0, 6.28),
                                rng.uniform(10, 60), rng.uniform(0.3, 1.0), rng.uniform(0.15, 0.3)])
        for b in self._birds:
            b[0] += rng.gauss(0, math.radians(1.5))
            b[2] += rng.uniform(1.5, 3.0)  # wing beats between frames
            b[3] -= dt
            flap = 1.0 + 2.0 * abs(math.sin(b[2]))
            size = b[4] / (b[1] * self.IFOV)
            pix = self._chip(size, flap, rng.uniform(0, 0.3), b[5])
            out.append(EoChip(t, b[0], rng.uniform(-0.05, 0.2), pix, self.IFOV))
        self._birds = [b for b in self._birds if b[3] > 0]
        if rng.random() < 0.3:  # empty candidate window (glint, cloud edge)
            out.append(EoChip(t, rng.uniform(-math.pi, math.pi), 0.0, self._chip(0, 1, 0, 0.0), self.IFOV))
        return out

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
        self.bytes = 0
        self.taps: list[Callable[[Envelope, Vec3], None]] = []  # eavesdroppers (attackers)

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
        if isinstance(env.msg, (bytes, bytearray)):
            self.bytes += len(env.msg)
        src_pos = self.positions.get(env.src)
        if src_pos is not None:
            for tap in self.taps:
                tap(env, src_pos)
        for dst, h in self._hops.get(env.src, {}).items():
            if dst == env.src or dst not in self._receivers:
                continue
            if self.rng.random() > (1 - self.cfg.loss) ** h:
                self.dropped += 1
                continue
            heapq.heappush(self._queue, (self.now + h * self.cfg.latency_s, next(self._seq), dst, env))

    def inject(self, env: Envelope, position: Vec3, range_m: float) -> int:
        """A transmitter that is not a mesh member: every node in direct range hears it."""
        n = 0
        for dst, p in self.positions.items():
            if dst in self._receivers and (p - position).norm() <= range_m:
                heapq.heappush(self._queue, (self.now + self.cfg.latency_s, next(self._seq), dst, env))
                n += 1
        return n

    def deliver(self, now: float) -> None:
        while self._queue and self._queue[0][0] <= now + 1e-9:
            _, _, dst, env = heapq.heappop(self._queue)
            if dst in self.positions:  # dead nodes receive nothing
                self.delivered += 1
                self._receivers[dst](env)


class RadioAttacker:
    """Hostile transmitter (simulation only): forges and replays mesh traffic.

    * ``forge_rtb``: a "return to base, everyone" command claiming to be the ground;
    * ``forge_assignment``: claims to be the leader and hands every sector to one
      drone with a huge epoch, so honest tables could never override it;
    * ``replay``: records frames it overhears and re-transmits old ones.

    With secure comms it does not hold any swarm key: forged frames fail signature
    checks and replays fail the replay window. Without them, it simply works.
    """

    FORGED_ID_BASE = 900_000

    def __init__(self, spec, radio: SimRadio, secure: bool, seed: int, sectors: tuple, clock) -> None:
        self.spec, self.radio, self.secure, self.sectors, self.clock = spec, radio, secure, sectors, clock
        self.rng = random.Random(seed * 7 + 3)
        self.recorded: list[Envelope] = []
        self.sent = 0
        self._next = spec.start
        self._sealer = None
        if secure:
            from swarmnet.backbone.comms.security import Keyring, SecureTransport
            ring, privs = Keyring.provision([0], seed=None)  # its own keys: not the swarm's
            self._sealer = SecureTransport(radio, 0, privs[0], ring, clock)
        radio.taps.append(self._overhear)

    def _overhear(self, env: Envelope, src_pos: Vec3) -> None:
        if (src_pos - self.spec.position).norm() <= self.spec.range_m and len(self.recorded) < 500:
            self.recorded.append(env)

    def _forge(self, t: float) -> Envelope | None:
        from swarmnet.contracts import ASSIGNMENTS, COMMANDS, Assignment, Command
        k = self.FORGED_ID_BASE + self.sent
        if self.spec.kind == "forge_rtb":
            topic, msg = COMMANDS, Command(t, 0, k, "rtb", 0, operator="attacker")
        elif self.spec.kind == "forge_assignment":
            sid = self.sectors[self.sent % len(self.sectors)].sector_id
            topic, msg = ASSIGNMENTS, Assignment(t, 1, "survey-1", sid, 1, epoch=10**6)
        else:
            return None
        env = Envelope(msg.node_id, topic, msg, t)
        if self._sealer is not None:  # best effort: signed with a key the swarm does not trust
            return Envelope(msg.node_id, topic, self._sealer.seal(env), t)
        return env

    def step(self, t: float) -> None:
        s = self.spec
        if not (s.start <= t < s.end) or t + 1e-9 < self._next:
            return
        self._next = t + s.interval_s
        if s.kind == "replay":
            if not self.recorded:
                return
            env = self.recorded[self.rng.randrange(len(self.recorded))]
        else:
            env = self._forge(t)
        if env is not None:
            self.sent += 1
            self.radio.inject(env, s.position, s.range_m)
