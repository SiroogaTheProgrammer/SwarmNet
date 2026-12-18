"""Ground truth for the swarm simulation: flight, sensors, threats, intruders, radio.

Everything here is the *world*, which the backbone never sees directly. It only
receives sensor messages on its bus, as it would from real drivers.

Physics models (deliberately simple, documented so they can be challenged):
  * Flight: multirotor with motor and attitude lags, drag on airspeed, wind and
    gusts, flown by a cascaded autopilot from the *estimated* state
    (see ``flight.py``).
  * IMU: true acceleration + slowly drifting bias + white noise, plus the
    gravity leak from the attitude estimator's small tilt error (g x sin(error)).
  * EO (see ``eo.py``): intruders and birds are world objects. ``eo_mode = "pixels"``
    hands the detector 15x15 windows around them (0.5 mrad pixels) plus empty
    windows; ``eo_mode = "frames"`` renders the full 360-degree sky ring (0.5 mrad,
    8-bit) and the detector must find them. Bearings carry the compass bias.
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
from swarmnet.contracts import EoChip, EoContact, EoFrame, GnssFix, ImuSample, MapMatchFix, Vec3, VioDelta

from .eo import Appearance, Bird, SkyRing, drone_appearance, render_chip
from .scenario import Intruder, SwarmScenario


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
        self._tilt_err = (0.0, 0.0)
        self.compass_bias = self.rng.gauss(0, math.radians(1.0))  # per-airframe magnetic deviation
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
        # attitude-estimate tilt error (OU, ~0.2 deg): rotating to ENU leaks g * sin(error) sideways
        k = math.exp(-dt / 30.0)
        w = math.radians(0.2) * math.sqrt(1 - k * k)
        self._tilt_err = (self._tilt_err[0] * k + g(0, w), self._tilt_err[1] * k + g(0, w))
        leak = Vec3(9.81 * math.sin(self._tilt_err[0]), 9.81 * math.sin(self._tilt_err[1]), 0.0)
        a = true_accel + self._imu_bias + leak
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

    COMPASS_SIGMA = math.radians(0.5)  # white noise on top of the bias

    def heading(self, true_yaw: float) -> float:
        """AHRS heading (compass-aided): bias + noise."""
        return true_yaw + self.compass_bias + self.rng.gauss(0, self.COMPASS_SIGMA)

    def altimeter(self, true_height: float) -> float:
        """Height above ground (laser/baro), 0.5 m noise."""
        return true_height + self.rng.gauss(0, 0.5)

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

    IFOV = 0.0005  # chip mode: rad per pixel
    EO_BEARING_NOISE = math.radians(0.05)  # centroid noise; the compass bias comes on top

    def eo_due(self, t: float, hz: float) -> bool:
        if t + 1e-9 < self._next_eo:
            return False
        self._next_eo += 1.0 / hz
        return True

    def _objects(
        self, t: float, truth: Vec3, intruders: list[Vec3], birds: list[Bird], ifov: float
    ) -> list[Appearance]:
        out = [drone_appearance(p, truth, ifov) for p in intruders if (p - truth).norm() <= 1500]
        out += [b.appearance(truth, t, ifov) for b in birds if (b.pos - truth).norm() <= 800]
        return out

    def eo_chips(self, t: float, truth: Vec3, intruders: list[Vec3], birds: list[Bird]) -> list[EoChip]:
        """Fast path: 15x15 windows around every object in range, plus empty windows."""
        if not self.eo_due(t, 2.0):
            return []
        rng, out = self.rng, []
        for a in self._objects(t, truth, intruders, birds, self.IFOV):
            if a.range_m > 1000:
                continue
            bearing = a.bearing + self.compass_bias + rng.gauss(0, self.EO_BEARING_NOISE)
            out.append(EoChip(t, bearing, a.elevation, render_chip(rng, a), self.IFOV))
        if rng.random() < 0.3:  # empty candidate window (glint, cloud edge)
            out.append(EoChip(t, rng.uniform(-math.pi, math.pi), 0.0, render_chip(rng, None), self.IFOV))
        return out

    def eo_frame(
        self, t: float, truth: Vec3, intruders: list[Vec3], birds: list[Bird], ring: SkyRing, hz: float
    ) -> EoFrame | None:
        """Full 360-degree sky frame; the detector has to find the objects itself."""
        if not self.eo_due(t, hz):
            return None
        objs = self._objects(t, truth, intruders, birds, ring.ifov)
        err = self.compass_bias + self.rng.gauss(0, self.COMPASS_SIGMA)
        pixels = ring.render(self.rng, objs, err)
        return EoFrame(t, 0.0, ring.el_min, ring.width, ring.height, ring.ifov, pixels)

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
            out.append(
                EoContact(
                    t,
                    self.rng.uniform(-math.pi, math.pi),
                    self.rng.uniform(-0.2, 0.4),
                    self.rng.uniform(1, 6),
                    self.rng.uniform(0.2, 0.65),
                )
            )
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
        self.edges = [
            (a, b)
            for i, a in enumerate(ids)
            for b in ids[i + 1 :]
            if (positions[a] - positions[b]).norm() <= r
        ]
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
    * ``replay``: records frames it overhears and re-transmits old ones;
    * ``captured``: the drone ``node`` fell into hostile hands at ``start`` and its
      keys were extracted. The attacker reads every frame it can decrypt and keeps
      announcing the drone as alive and available (heartbeats signed with its real
      key), so the swarm hands it sectors it will never fly.

    With secure comms the first three hold no swarm key: forged frames fail
    signature checks and replays fail the replay window. A captured drone *does*
    hold valid keys, so it works until the ground revokes it (``declare_lost``);
    after that its frames are refused and new group keys are never sent to it.
    Without secure comms all of them simply work.
    """

    FORGED_ID_BASE = 900_000

    def __init__(
        self,
        spec,
        radio: SimRadio,
        secure: bool,
        seed: int,
        sectors: tuple,
        clock,
        transports: dict | None = None,
    ) -> None:
        self.spec, self.radio, self.secure, self.sectors, self.clock = spec, radio, secure, sectors, clock
        self._transports = transports or {}
        self._clone = None  # captured: a copy of the victim's key state
        self._accepted_at_capture = 0
        self.read_times: list[tuple[float, int]] = []  # (time, sender) of frames it could decrypt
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
        if (src_pos - self.spec.position).norm() > self.spec.range_m:
            return
        if self.spec.kind == "captured":
            self._read(env)
        elif len(self.recorded) < 500:
            self.recorded.append(env)

    # ------------------------------------------------------------------ captured drone
    def _capture(self) -> None:
        victim = self._transports.get(self.spec.node)
        if victim is None or not hasattr(victim, "key"):
            return
        from swarmnet.backbone.comms.security import SecureTransport

        class _Mute:  # the clone never transmits through the mesh API; it injects raw frames
            def bind(self, *_a) -> None: ...
            def send(self, _env) -> None: ...
            def reachable(self, *_a) -> bool:
                return False

        c = SecureTransport(_Mute(), victim.node_id, victim.key, victim.keyring, self.clock)
        c._aead, c.epoch, c._counter = dict(victim._aead), victim.epoch, victim._counter + 1000
        self._clone = c
        self._accepted_at_capture = self._accepted_total()

    def _accepted_total(self) -> int:
        n = self.spec.node
        return sum(
            t.stats.accepted_from.get(n, 0)
            for i, t in self._transports.items()
            if i != n and hasattr(t, "stats")
        )

    def _read(self, env: Envelope) -> None:
        """Try to read an overheard frame with the stolen keys; follow rekeys meant for the victim."""
        c, frame = self._clone, env.msg
        if c is None or not isinstance(frame, (bytes, bytearray)):
            return
        from swarmnet.backbone.comms.security import HEADER, KIND_REKEY, SIG_LEN

        if len(frame) < HEADER.size + SIG_LEN + 16:
            return
        _v, kind, _src, epoch, _n, _ts, nonce = HEADER.unpack(frame[: HEADER.size])
        if kind == KIND_REKEY:
            c.open(frame)  # a rotation that still includes the victim hands the attacker the new key
            return
        aead = c._aead.get(epoch)  # every key it ever held, ignoring retirement
        if aead is None:
            return
        try:
            aead.decrypt(nonce, bytes(frame[HEADER.size : -SIG_LEN]), bytes(frame[: HEADER.size]))
        except Exception:
            return
        self.read_times.append((self.clock.now(), env.src))

    def _forge_heartbeat(self, t: float) -> Envelope | None:
        from swarmnet.contracts import SWARM_HEARTBEAT, Heartbeat

        n = self.spec.node
        hb = Heartbeat(t, n, 10_000 + self.sent, 1.0, 0.9, 0.0, (), self.spec.position, True)
        env = Envelope(n, SWARM_HEARTBEAT, hb, t)
        if not self.secure:
            return env
        if self._clone is None:
            return None
        return Envelope(n, SWARM_HEARTBEAT, self._clone.seal(env), t)

    def captured_report(self, transports: dict) -> dict:
        """What the stolen keys achieved, judged per member from the moment *it* learned of
        the revocation: a member cut off from the ground cannot know any sooner."""
        n = self.spec.node
        ground = transports.get(0)
        revoked_at = getattr(ground, "revoked_at", {}).get(n)
        learned = {
            i: t.revoked_at.get(n, math.inf)
            for i, t in transports.items()
            if i != n and hasattr(t, "revoked_at")
        }
        margin = 1.0  # a member switches key the moment the rekey arrives; frames in flight
        read_after = sum(t >= learned.get(src, math.inf) + margin for t, src in self.read_times)
        accepted_after = sum(
            t.stats.last_accepted.get(n, -math.inf) >= learned[i] + margin
            for i, t in transports.items()
            if i in learned
        )
        exposure = None
        if revoked_at is not None:
            exposure = max((v - revoked_at for v in learned.values()), default=0.0)
        return {
            "node": n,
            "revoked_at": revoked_at,
            "exposure_s": exposure,
            "read_before": len(self.read_times) - read_after,
            "read_after": read_after,
            "accepted": self._accepted_total() - self._accepted_at_capture,
            "accepted_after": accepted_after,
        }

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
        if s.kind == "captured":
            if self.secure and self._clone is None:
                self._capture()
            env = self._forge_heartbeat(t)
        elif s.kind == "replay":
            if not self.recorded:
                return
            env = self.recorded[self.rng.randrange(len(self.recorded))]
        else:
            env = self._forge(t)
        if env is not None:
            self.sent += 1
            self.radio.inject(env, s.position, s.range_m)


class LyingTransport:
    """Wraps a compromised drone's transport: every position it shares leaves shifted."""

    def __init__(self, inner, spec, clock) -> None:
        self.inner, self.spec, self.clock = inner, spec, clock

    def bind(self, node_id: int, receiver) -> None:
        self.inner.bind(node_id, receiver)

    def reachable(self, src: int, dst: int) -> bool:
        return self.inner.reachable(src, dst)

    def lying(self) -> bool:
        return self.clock.now() >= self.spec.start

    def send(self, env: Envelope) -> None:
        import dataclasses

        msg = env.msg
        if (
            self.lying()
            and getattr(msg, "position", None) is not None
            and type(msg).__name__ in ("PoseEstimate", "Heartbeat")
        ):
            fake = dataclasses.replace(msg, position=msg.position + self.spec.offset)
            env = Envelope(env.src, env.topic, fake, env.sent)
        self.inner.send(env)
