"""Run a swarm scenario: N drone backbones + a ground station in one simulated world."""

from __future__ import annotations

import math
import random
import statistics
from dataclasses import dataclass, field, replace

from swarmnet.backbone.navigation import IntegrityConfig, NavConfig
from swarmnet.backbone.node import DroneConfig, DroneNode
from swarmnet.backbone.platform import SimClock
from swarmnet.contracts import (
    EXT_ALERTS,
    EXT_DETECTIONS,
    NAV_INTEGRITY,
    NAV_SETPOINT,
    SENSOR_EO,
    SENSOR_EO_CHIPS,
    SENSOR_EO_FRAMES,
    SENSOR_GNSS,
    SENSOR_IMU,
    SENSOR_IQ,
    SENSOR_MAPMATCH,
    SENSOR_PEER_RANGE,
    SENSOR_VIO,
    Alert,
    Detection,
    Mission,
    NavIntegrityEvent,
    PeerRange,
    Vec3,
)
from swarmnet.ground import GroundStation

from .eo import BirdField, SkyRing
from .flight import FlightParams, Multirotor
from .recorder import Recorder
from .rf import Emitter, Receiver
from .scenario import SwarmScenario
from .terrain import Terrain
from .winged import AirframeData, FixedWing, Quadplane, airframe_from_model
from .world import DroneSensors, IntruderTruth, LyingTransport, RadioAttacker, SimRadio


@dataclass
class SwarmResult:
    scenario: str
    max_error: dict[int, float] = field(default_factory=dict)  # per drone, horizontal [m]
    naive: set[int] = field(default_factory=set)
    alerts: list[Alert] = field(default_factory=list)
    integrity: list[NavIntegrityEvent] = field(default_factory=list)
    estimates: list[Detection] = field(default_factory=list)  # fused ground products, final
    track_errors: list[float] = field(default_factory=list)
    track_ids: set[int] = field(default_factory=set)
    reassign_latency: dict[int, float | None] = field(default_factory=dict)  # failed node -> s
    failed_extensions: list[str] = field(default_factory=list)
    guarded_spoofed: set[int] = field(default_factory=set)  # protected drones that entered a spoof zone
    onsets_delivered: int = 0  # spoofing reports that actually reached the ground
    radio_delivered: int = 0
    radio_dropped: int = 0
    radio_bytes: int = 0
    attack_frames: int = 0
    forged_obeyed: list[tuple[int, str]] = field(default_factory=list)  # (drone, what)
    security_rejected: dict[str, int] = field(default_factory=dict)
    tasks: list = field(default_factory=list)  # PendingTask records from the ground
    captured: list[dict] = field(default_factory=list)  # per captured-drone attacker: what it achieved
    flagged: dict[int, float] = field(default_factory=dict)  # node -> time the ground convicted it as a liar
    software: dict[int, str] = field(default_factory=dict)  # node -> running version at the end (live drones)
    campaigns: list = field(default_factory=list)
    maintenance_due: set[int] = field(default_factory=set)
    declared_lost: set[int] = field(default_factory=set)
    audit: list = field(default_factory=list)
    airframes: dict[int, str] = field(default_factory=dict)  # node -> "multirotor", "FWX rev 2 (fixed_wing)"
    stall_s: dict[int, float] = field(default_factory=dict)  # winged node -> seconds with the wing stalled
    min_margin: dict[int, float] = field(default_factory=dict)  # winged node -> lowest airspeed / stall speed
    coverage: float = 0.0  # share of the survey area some footprint passed over
    hold_dev: dict[int, float] = field(default_factory=dict)  # node -> worst distance from its hold point

    def guarded_max_error(self) -> float:
        return max((e for n, e in self.max_error.items() if n not in self.naive), default=0.0)

    def naive_max_error(self) -> float:
        return max((e for n, e in self.max_error.items() if n in self.naive), default=0.0)


class SwarmSim:
    def __init__(
        self, scn: SwarmScenario, recorder: Recorder | None = None, release_public: bytes | None = None
    ) -> None:
        self.scn = scn
        self.clock = SimClock()
        self.radio = SimRadio(scn.radio, scn.seed)
        self.recorder = recorder
        integrity = replace(IntegrityConfig(), **scn.nav)
        self.mission = Mission(0.0, 0, "survey-1", scn.sectors(), scn.altitude, scn.lane_spacing_m)
        self.transports: dict[int, object] = {}
        ids = [0] + [d.id for d in scn.drones]
        if scn.secure_comms:
            from swarmnet.backbone.comms.security import Keyring, SecureTransport

            keyring, privs = Keyring.provision(ids, seed=scn.seed)  # out-of-band provisioning, simulated
            self.transports = {
                n: SecureTransport(
                    self.radio,
                    n,
                    privs[n],
                    keyring.for_node(n),
                    self.clock,
                    rotate_every_s=scn.key_rotation_s if n == 0 else None,
                )
                for n in ids
            }
        else:
            self.transports = {n: self.radio for n in ids}
        self.ground = GroundStation(self.clock, self.transports[0], self.mission, scn.ground_extensions)
        self.ground.fleet_manager.service_interval_s = scn.service_interval_h * 3600
        self._pending_campaigns = sorted(scn.campaigns, key=lambda c: c.at)
        self._fleet_log_seen = 0
        self.release_key = None
        if scn.campaigns:
            from swarmnet.backbone.comms.security import release_keypair

            self.release_key = release_keypair(scn.seed)  # held offline by the project, simulated
        if release_public is not None:  # a real release key (tools/sign_release.py keygen): drones trust it
            self.release_key = (None, release_public)
        self.terrain = Terrain(scn) if scn.mapmatch_mode == "image" else None
        # downward camera: one pixel covers one map cell at mission altitude
        self.camera_ifov = (self.terrain.res if self.terrain else 8.0) / scn.altitude
        self.nodes: dict[int, DroneNode] = {}
        self.truth: dict[int, Multirotor] = {}
        flight = FlightParams.from_dict(
            {
                "max_accel": scn.max_accel,
                "velocity_tau_s": scn.velocity_tau_s,
                "drag_lin": scn.wind_drag,
                **scn.flight,
            }
        )
        self.sensors: dict[int, DroneSensors] = {}
        self.result = SwarmResult(scn.name, naive={d.id for d in scn.drones if d.naive})
        self.result.max_error = {d.id: 0.0 for d in scn.drones}
        self.airframe_data: dict[int, AirframeData] = {}
        designs: dict[tuple[str, int], AirframeData] = {}
        for spec in scn.drones:
            ad = self._airframe(spec, designs) if (spec.unit or spec.model) else None
            if ad is not None:
                self.airframe_data[spec.id] = ad
        for spec in scn.drones:
            start = Vec3(spec.launch.x, spec.launch.y, scn.altitude)
            ad = self.airframe_data.get(spec.id)
            nav = NavConfig(
                initial_position=start,
                integrity=integrity,
                vio_scale_sigma=integrity.vio_scale_sigma,
                use_integrity_monitor=not spec.naive,
                use_map_matching=not spec.naive,
                use_peer_ranging=scn.peer_ranging and not spec.naive,
            )
            cfg = DroneConfig(
                spec.id,
                home=start,
                priority=spec.priority,
                speed=ad.v_cruise if ad else scn.speed_mps,
                nav=nav,
                turn_radius_m=ad.turn_radius if ad else 0.0,
                can_hover=ad.can_hover if ad else True,
                extensions=scn.drone_extensions,
                reference_map=self.terrain.reference if self.terrain else None,
                release_key=self.release_key[1] if self.release_key else None,
                flight_time_s=spec.flight_time_h * 3600,
            )
            transport = self.transports[spec.id]
            liar = next((x for x in scn.liars if x.node == spec.id), None)
            if liar is not None:
                transport = LyingTransport(transport, liar, self.clock)
            node = DroneNode(cfg, self.clock, transport)
            node.on_software = self._software_hook(node)
            env = (scn.wind_mps, scn.gust_sigma, scn.gust_tau_s, scn.seed)
            if ad is None:
                truth = Multirotor(spec.id, start, flight, *env)
                self.result.airframes.setdefault(spec.id, "multirotor")
            elif ad.can_hover:
                truth = Quadplane(spec.id, start, ad, *env)
            else:  # launched beforehand: starts airborne at cruise, facing the area's centre
                c = (scn.area_min + scn.area_max) * 0.5
                truth = FixedWing(spec.id, start, ad, *env, heading=math.atan2(c.y - start.y, c.x - start.x))
            if ad is not None:
                self.result.airframes[spec.id] = f"{ad.codename} rev {ad.revision} ({ad.type})"
            node.bus.subscribe(NAV_SETPOINT, truth.on_setpoint)
            self.nodes[spec.id], self.truth[spec.id] = node, truth
            self.sensors[spec.id] = DroneSensors(scn, spec.id)
        # coverage: 25 m cells of the survey area that some drone's footprint passed over
        self._cell = 25.0
        self._footprint = scn.lane_spacing_m / 2
        self._covered: set[tuple[int, int]] = set()
        self._next_cover = 0.0
        self._holds: dict[int, tuple[float, Vec3]] = {}  # node -> (time, true position) of an active hold
        self.intruders = [IntruderTruth(i) for i in scn.intruders]
        self.birds = BirdField(scn.seed, scn.bird_rate_per_s, scn.max_birds)
        self.sky = SkyRing(scn.seed) if scn.eo_mode == "frames" else None
        self.attackers = [
            RadioAttacker(
                a, self.radio, scn.secure_comms, scn.seed + i, scn.sectors(), self.clock, self.transports
            )
            for i, a in enumerate(scn.attackers)
        ]
        self._rotations_seen = 0
        self._ranging_rng = random.Random(scn.seed * 97 + 5)
        self._next_ranging = 0.0
        self._next_accuse = {x.node: x.start for x in scn.liars if x.accuse}
        self.emitters = [Emitter.build(i + 1, e, scn.seed) for i, e in enumerate(scn.emitters)]
        self.receivers = {d.id: Receiver(scn.seed, d.id) for d in scn.drones} if self.emitters else {}
        self._pending_operator = sorted(scn.operator, key=lambda o: o.at)
        self._pending_failures = sorted(scn.failures, key=lambda f: f.at)
        self._failed: dict[int, tuple[float, set[int]]] = {}  # node -> (time, sectors it held)
        g = self.ground.bus
        g.subscribe(EXT_ALERTS, self.result.alerts.append)
        g.subscribe(NAV_INTEGRITY, self.result.integrity.append)
        g.subscribe(EXT_DETECTIONS, self._on_ground_detection)

    def _airframe(self, spec, designs: dict) -> AirframeData | None:
        """The airframe of a scenario drone named by fleet unit or model (one design report per revision)."""
        from pathlib import Path

        from swarmnet.design import Fleet

        if not hasattr(self, "_fleet"):
            self._fleet = Fleet.load(Path(self.scn.fleet_dir))
        fleet = self._fleet
        code, rev = spec.model, spec.revision
        if spec.unit:
            unit = next((u for u in fleet.units if u.tail == spec.unit), None)
            if unit is None:
                raise ValueError(f"drone {spec.id}: unit {spec.unit!r} is not in {self.scn.fleet_dir}")
            if unit.node_id != spec.id:
                raise ValueError(
                    f"drone {spec.id}: unit {spec.unit} flies as node {unit.node_id}, not {spec.id}"
                )
            code, rev = unit.model, unit.revision
        if code not in fleet.models:
            raise ValueError(f"drone {spec.id}: model {code!r} is not in {self.scn.fleet_dir}")
        model = fleet.revision(code, rev) if rev else fleet.latest(code)
        if model is None:
            raise ValueError(f"drone {spec.id}: {code} has no revision {rev}")
        if model.type == "multirotor":  # flies on the scenario's multirotor model
            self.result.airframes[spec.id] = f"{model.codename} rev {model.revision} (multirotor)"
            return None
        key = (model.codename, model.revision)
        if key not in designs:
            designs[key] = airframe_from_model(model)
        return designs[key]

    def _track_coverage(self, t: float) -> None:
        if t < self._next_cover:
            return
        self._next_cover = t + 1.0
        lo, hi, cell, r = self.scn.area_min, self.scn.area_max, self._cell, self._footprint
        for i in self.alive_ids():
            p = self.truth[i].pos
            x0, x1 = int((max(lo.x, p.x - r) - lo.x) // cell), int((min(hi.x, p.x + r) - lo.x) // cell)
            for cx in range(x0, x1 + 1):
                for cy in range(
                    int((max(lo.y, p.y - r) - lo.y) // cell), int((min(hi.y, p.y + r) - lo.y) // cell) + 1
                ):
                    self._covered.add((cx, cy))
        nx = math.ceil((hi.x - lo.x) / cell)
        ny = math.ceil((hi.y - lo.y) / cell)
        self.result.coverage = len({c for c in self._covered if c[0] < nx and c[1] < ny}) / (nx * ny)

    def _track_holds(self, t: float) -> None:
        for nid, (since, at) in self._holds.items():
            if t - since < 45.0 or not self.truth[nid].alive:  # settle: fly there / turn onto the loiter
                continue
            dev = (self.truth[nid].pos - at).norm_h()
            self.result.hold_dev[nid] = max(self.result.hold_dev.get(nid, 0.0), dev)

    # ------------------------------------------------------------------ scoring hooks
    def _on_ground_detection(self, d: Detection) -> None:
        if d.kind == "swarm.liar":
            self.result.flagged.setdefault(int(d.attributes["suspect"]), d.stamp)
        if d.kind == "gnss.spoof_onset":
            self.result.onsets_delivered += 1
        if d.kind == "uav.track" and d.position is not None:
            active = [i.pos for i in self.intruders if i.active(d.stamp)]
            if active:
                self.result.track_errors.append(min((p - d.position).norm_h() for p in active))
            self.result.track_ids.add(int(d.attributes.get("cluster", 0)))
        if self.recorder:
            self.recorder.on_ground_detection(d)

    def alive_ids(self) -> list[int]:
        return [i for i, t in self.truth.items() if t.alive]

    def quorum_leader(self) -> int | None:
        """The leader whose decisions count: leads its partition and holds a quorum."""
        for i in self.alive_ids():
            m = self.nodes[i].membership
            if m.is_leader() and m.has_quorum():
                return i
        return None

    # ------------------------------------------------------------------ main loop
    def step(self) -> None:
        scn = self.scn
        self.clock.advance(scn.dt)
        t = self.clock.now()
        while self._pending_failures and self._pending_failures[0].at <= t:
            f = self._pending_failures.pop(0)
            if f.node in self.truth and self.truth[f.node].alive:
                self.truth[f.node].alive = False
                held = set(self.nodes[f.node].tasking.own_sectors())  # truth: what it was flying
                self._failed[f.node] = (t, held)
                self.result.reassign_latency[f.node] = None
                if self.recorder:
                    self.recorder.event(
                        t, "failure", f.node, f"drone {f.node} lost (simulated failure)", "critical"
                    )

        positions = {0: self.ground_pos} | {i: self.truth[i].pos for i in self.alive_ids()}
        self.radio.set_positions(t, positions)
        for a in self.attackers:
            a.step(t)
        self.radio.deliver(t)
        self._operator_step(t)
        self._campaign_step(t)

        for it in self.intruders:
            it.step(t, scn.dt)
        intruder_pos = [it.pos for it in self.intruders if it.active(t)]
        if scn.eo_mode in ("pixels", "frames"):
            self.birds.step(scn.dt, [self.truth[i].pos for i in self.alive_ids()])
        birds = self.birds.birds

        for nid in self.alive_ids():
            node, truth, sens = self.nodes[nid], self.truth[nid], self.sensors[nid]
            delta = truth.step(scn.dt, node.nav.pos, node.nav.vel)
            node.bus.publish(SENSOR_IMU, sens.imu(t, scn.dt, truth.accel))
            # Odometry for (t-dt, t] first, then fixes stamped t: publishing a fix before the
            # motion that led to it biases gnss-vio by one step along the velocity, and that
            # bias flips sign on every turn - which looks exactly like a spoof to the monitor.
            node.bus.publish(SENSOR_VIO, sens.vio(t, scn.dt, delta))
            fix = sens.gnss(t, truth.pos)
            if fix is not None:
                node.bus.publish(SENSOR_GNSS, fix)
            if self.terrain is not None:
                if sens.camera_due(t):  # flat world: height above ground = z
                    img = self.terrain.camera(truth.pos, sens.rng, truth.yaw, truth.pos.z * self.camera_ifov)
                    node.on_camera(
                        img,
                        t,
                        heading_rad=sens.heading(truth.yaw),
                        height_m=sens.altimeter(truth.pos.z),
                        ifov_rad=self.camera_ifov,
                        heading_sigma_rad=math.radians(1.2),
                    )
            else:
                mm = sens.mapmatch(t, truth.pos)
                if mm is not None:
                    node.bus.publish(SENSOR_MAPMATCH, mm)
            if scn.eo_mode == "frames":
                frame = sens.eo_frame(t, truth.pos, intruder_pos, birds, self.sky, scn.eo_frame_hz)
                if frame is not None:
                    node.bus.publish(SENSOR_EO_FRAMES, frame)
            elif scn.eo_mode == "pixels":
                for chip in sens.eo_chips(t, truth.pos, intruder_pos, birds):
                    node.bus.publish(SENSOR_EO_CHIPS, chip)
            else:
                for c in sens.eo(t, truth.pos, intruder_pos):
                    node.bus.publish(SENSOR_EO, c)
            if sens.spoof_offset.norm_h() > 0 and nid not in self.result.naive:
                self.result.guarded_spoofed.add(nid)
            node.battery = max(0.0, node.battery - truth.drain(scn.dt, scn.battery_endurance_s))
            node.tick(t)
            err = (node.nav.pos - truth.pos).norm_h()
            if err > self.result.max_error[nid]:
                self.result.max_error[nid] = err

        self._track_coverage(t)
        if self._holds:
            self._track_holds(t)
        if self.emitters:
            self._radio_emitters(t)
        if scn.peer_ranging and t + 1e-9 >= self._next_ranging:
            self._next_ranging += 1.0
            self._ranging(t)
        self._lies(t)
        self.ground.tick(t)
        rotations = getattr(self.transports[0], "rotations", [])
        for tr, epoch, revoked in rotations[self._rotations_seen :]:
            if self.recorder:
                why = f", revoked {list(revoked)}" if revoked else ""
                self.recorder.event(tr, "security", 0, f"group key rotated to epoch {epoch}{why}", "info")
        self._rotations_seen = len(rotations)
        leader = self.quorum_leader()
        table = self.nodes[leader].tasking.table if leader is not None else {}
        for nid, (tf, held) in self._failed.items():
            # "re-assigned" = the swarm's authoritative table (quorum leader) no longer has the
            # failed drone on any sector it was flying
            if self.result.reassign_latency[nid] is None and all(
                table.get(s) not in (None, nid) for s in held
            ):
                self.result.reassign_latency[nid] = t - tf
                if self.recorder:
                    self.recorder.event(
                        t,
                        "assign",
                        nid,
                        f"sectors {sorted(held)} of drone {nid} re-assigned after {t - tf:.1f}s",
                        "info",
                    )
        if self.recorder:
            self.recorder.capture(t, self)

    def claimed(self, nid: int, t: float) -> tuple[Vec3, float]:
        """What drone ``nid`` says about itself in a ranging exchange."""
        nav = self.nodes[nid].nav
        pos = nav.pos
        liar = next((x for x in self.scn.liars if x.node == nid and t >= x.start), None)
        if liar is not None:
            pos = pos + liar.offset
        return pos, math.sqrt(max(nav.var.x, nav.var.y, 0.0))

    def _ranging(self, t: float) -> None:
        """Two-way time-of-flight ranging between direct radio neighbours, both directions."""
        scn, g = self.scn, self._ranging_rng.gauss
        alive = self.alive_ids()
        for a in alive:
            for b in alive:
                if a == b or self.radio.hops(a, b) != 1:
                    continue
                true = (self.truth[a].pos - self.truth[b].pos).norm()
                if true > scn.ranging_range_m:
                    continue
                pos, sigma = self.claimed(b, t)
                self.nodes[a].bus.publish(
                    SENSOR_PEER_RANGE,
                    PeerRange(t, a, b, true + g(0, scn.ranging_sigma_m), scn.ranging_sigma_m, pos, sigma),
                )

    def _software_hook(self, node):
        broken = {c.version for c in self.scn.campaigns if c.broken}

        def hook(version: str) -> None:
            if version in broken and node.runtime.handles:  # the new build crashes an extension
                h = next(iter(node.runtime.handles.values()))
                node.runtime._fail(h, f"crash in build {version}")

        return hook

    def _campaign_step(self, t: float) -> None:
        """Start scheduled update campaigns: build, sign (or tamper with) and hand to the ground."""
        import hashlib

        from swarmnet.backbone.comms.security import release_keypair, sign_release
        from swarmnet.contracts import release_manifest

        while self._pending_campaigns and self._pending_campaigns[0].at <= t:
            spec = self._pending_campaigns.pop(0)
            seed = hashlib.sha256(spec.version.encode()).digest()
            image = (seed * (spec.size_kb * 1024 // len(seed) + 1))[: spec.size_kb * 1024]
            cid = len(self.ground.fleet_manager.campaigns) + 1
            manifest = release_manifest(cid, spec.version, len(image), hashlib.sha256(image).hexdigest())
            key = release_keypair(None)[0] if spec.tamper == "signature" else self.release_key[0]
            signature = sign_release(key, manifest)
            if spec.tamper == "image":
                image = image[:-16] + b"\xde\xad\xbe\xef" * 4  # swapped after signing: hash mismatch
            fm = self.ground.fleet_manager
            c = fm.start_campaign(image, spec.version, signature, operator=spec.operator, role=spec.role)
            if self.recorder and c is None:
                msg = f"{spec.operator} ({spec.role}): update {spec.version} - REFUSED"
                self.recorder.event(t, "operator", 0, msg, "warning")
        log = self.ground.fleet_manager.log
        if self.recorder:
            for tt, msg, sev in log[self._fleet_log_seen :]:
                self.recorder.event(tt, "fleet", 0, msg, sev)
        self._fleet_log_seen = len(log)

    def _radio_emitters(self, t: float) -> None:
        """Every drone's SDR hears each emitter burst it is in range of (own noise, own oscillator)."""
        alive = self.alive_ids()
        for nid in alive:
            ok = self.sensors[nid].last_cn0 >= self.scn.gnss_loss_cn0_dbhz
            self.receivers[nid].step(self.scn.dt, ok)
        for e in self.emitters:
            if not (e.start <= t < e.end) or t + 1e-9 < e._next:
                continue
            e._next += e.interval_s
            for nid in alive:
                tr = self.truth[nid]
                burst = self.receivers[nid].receive(e, t, tr.pos, tr.vel)
                if burst is not None:
                    self.nodes[nid].bus.publish(SENSOR_IQ, burst)

    def _lies(self, t: float) -> None:
        """Liars that accuse an honest peer send fabricated suspicion reports."""
        for liar in self.scn.liars:
            due = self._next_accuse.get(liar.node)
            if due is None or t + 1e-9 < due or liar.node not in self.alive_ids():
                continue
            self._next_accuse[liar.node] = t + 5.0
            node = self.nodes[liar.node]
            if node.pose is not None:
                node.bus.publish(
                    EXT_DETECTIONS,
                    Detection(
                        t,
                        liar.node,
                        "peer_integrity_observer",
                        "swarm.peer_suspect",
                        1.0,
                        sensor_pose=node.pose,
                        attributes={"suspect": liar.accuse, "z": 9.0, "residual_m": 50.0, "samples": 10},
                    ),
                )

    def _operator_step(self, t: float) -> None:
        """Scripted operator actions and (optional) automatic approval of task requests."""
        while self._pending_operator and self._pending_operator[0].at <= t:
            o = self._pending_operator.pop(0)
            c = self.ground.command(o.command, o.target, o.position, operator=o.operator, role=o.role)
            if c and o.target in self.truth:
                self._holds.pop(o.target, None)  # any new command ends a hold
                if o.command == "hold":
                    self._holds[o.target] = (t, self.truth[o.target].pos)
            if self.recorder:
                self.recorder.event(
                    t,
                    "operator",
                    o.target,
                    f"{o.operator} ({o.role}): {o.command} D{o.target}" + ("" if c else " - REFUSED"),
                    "info" if c else "warning",
                )
        delay = self.scn.auto_approve_tasks_after_s
        if delay is None:
            return
        for task in self.ground.tasks:
            if task.status == "pending" and t - task.request.stamp >= delay:
                r = task.request
                c = self.ground.approve(
                    task.task_id,
                    operator="auto-approve",
                    role="operator",
                    radius_m=float(r.details.get("radius_m", 300.0)),
                )
                if c and self.recorder:
                    self.recorder.event(
                        t,
                        "operator",
                        c.target,
                        f"task #{task.task_id} approved: D{c.target} investigates "
                        f"({r.details.get('reason', r.capability)})",
                        "info",
                    )

    @property
    def ground_pos(self) -> Vec3:
        return self.scn.ground_station

    def run(self) -> SwarmResult:
        steps = round(self.scn.duration / self.scn.dt)
        for _ in range(steps):
            self.step()
        r = self.result
        r.estimates = self.ground.current_estimates(self.clock.now())
        for owner, rt in [("ground", self.ground.runtime)] + [
            (f"drone {i}", n.runtime) for i, n in self.nodes.items()
        ]:
            for name, st in rt.status().items():
                if st["state"] == "failed":
                    r.failed_extensions.append(f"{owner}: {name} ({st['error']})")
        r.radio_delivered, r.radio_dropped = self.radio.delivered, self.radio.dropped
        r.radio_bytes = self.radio.bytes
        r.attack_frames = sum(a.sent for a in self.attackers)
        forged = RadioAttacker.FORGED_ID_BASE
        for i, n in self.nodes.items():
            r.forged_obeyed += [(i, f"command {c.command}") for c in n.executed if c.command_id >= forged]
            if n.tasking.epoch >= 10**6:
                r.forged_obeyed.append((i, "forged sector table"))
        if self.scn.secure_comms:
            for t in self.transports.values():
                for k, v in vars(t.stats).items():
                    if k.startswith("rejected_"):
                        r.security_rejected[k[9:]] = r.security_rejected.get(k[9:], 0) + v
        r.tasks, r.audit = list(self.ground.tasks), list(self.ground.audit)
        for i in self.airframe_data:
            r.stall_s[i] = self.truth[i].stall_time
            r.min_margin[i] = self.truth[i].min_margin
        r.declared_lost = set(self.ground.declared_lost)
        r.software = {i: self.nodes[i].update.version for i in self.alive_ids()}
        r.campaigns = list(self.ground.fleet_manager.campaigns)
        r.maintenance_due = set(self.ground.fleet_manager.maintenance_due)
        for a in self.attackers:
            if a.spec.kind == "captured":
                r.captured.append(a.captured_report(self.transports))
        for n in self.nodes.values():
            n.shutdown()
        self.ground.shutdown()
        return r


def run_swarm(scn: SwarmScenario, recorder: Recorder | None = None) -> SwarmResult:
    return SwarmSim(scn, recorder).run()


def evaluate_swarm(scn: SwarmScenario, r: SwarmResult) -> list[tuple[str, bool, str]]:
    c, out = scn.checks, []

    def nearest(kind: str, truths: list[Vec3]) -> list[float]:
        ests = [e.position for e in r.estimates if e.kind == kind and e.position is not None]
        return [min(((p - e).norm_h() for e in ests), default=math.inf) for p in truths]

    if c.jammer_error_m is not None:
        errs = nearest("gnss.jammer", [j.position for j in scn.jammers])
        out.append(
            (
                "jammer_error_m",
                all(e <= c.jammer_error_m for e in errs),
                ", ".join(f"{e:.0f}" for e in errs) + f" <= {c.jammer_error_m}",
            )
        )
    if c.spoof_zone_within_sigma is not None:
        k, details, ok = c.spoof_zone_within_sigma, [], True
        zones = [e for e in r.estimates if e.kind == "gnss.spoof_zone" and e.position and e.sigma]
        # The ground can only estimate what reached it: no protected drone in the zone, or a
        # detection lost together with its drone, means there is honestly nothing to estimate.
        if not r.onsets_delivered:
            why = (
                "detected, but the report was lost with the drone"
                if r.guarded_spoofed
                else "no protected drone entered a spoof zone"
            )
            out.append(("spoof_zone_within_sigma", True, f"nothing delivered ({why})"))
        for s in scn.spoofers if r.onsets_delivered else ():
            best = min(zones, key=lambda e: (e.position - s.position).norm_h(), default=None)
            if best is None:
                ok = False
                details.append("no estimate")
                continue
            err = (best.position - s.position).norm_h()
            ok &= err <= k * best.sigma.x
            details.append(f"{err:.0f} m <= {k} x {best.sigma.x:.0f} m")
        if r.onsets_delivered:
            out.append(("spoof_zone_within_sigma", ok, ", ".join(details)))
    if c.track_error_p50_m is not None:
        p50 = statistics.median(r.track_errors) if r.track_errors else math.inf
        out.append(
            (
                "track_error_p50_m",
                p50 <= c.track_error_p50_m,
                f"{p50:.0f} <= {c.track_error_p50_m} ({len(r.track_errors)} updates)",
            )
        )
    if c.track_precision_min is not None:
        e = r.track_errors
        prec = sum(x <= 60 for x in e) / len(e) if e else 0.0
        out.append(
            (
                "track_precision_min",
                prec >= c.track_precision_min,
                f"{prec:.0%} >= {c.track_precision_min:.0%} of {len(e)} track updates within 60 m",
            )
        )
    if c.min_tracks is not None:
        out.append(("min_tracks", len(r.track_ids) >= c.min_tracks, f"{len(r.track_ids)} >= {c.min_tracks}"))
    if c.max_guarded_error_m is not None:
        e = r.guarded_max_error()
        out.append(("max_guarded_error_m", e <= c.max_guarded_error_m, f"{e:.1f} <= {c.max_guarded_error_m}"))
    if c.reassign_within_s is not None:
        lats = list(r.reassign_latency.values())
        ok = bool(lats) and all(x is not None and x <= c.reassign_within_s for x in lats)
        out.append(
            (
                "reassign_within_s",
                ok,
                ", ".join("never" if x is None else f"{x:.1f}" for x in lats) + f" <= {c.reassign_within_s}",
            )
        )
    if c.naive_worse_than_guarded:
        out.append(
            (
                "naive_worse_than_guarded",
                r.naive_max_error() > 3 * r.guarded_max_error(),
                f"naive {r.naive_max_error():.0f} m vs guarded {r.guarded_max_error():.0f} m",
            )
        )
    if c.attack_contained:
        rej = sum(r.security_rejected.values())
        out.append(
            (
                "attack_contained",
                not r.forged_obeyed and (r.attack_frames == 0 or rej > 0),
                f"{r.attack_frames} hostile frames, {rej} rejected, obeyed: {r.forged_obeyed or 'none'}",
            )
        )
    if c.attack_effective:
        out.append(
            (
                "attack_effective",
                bool(r.forged_obeyed),
                f"{len(r.forged_obeyed)} drone(s) obeyed forged traffic",
            )
        )
    if c.task_investigated:
        done = [t for t in r.tasks if t.status == "approved" and t.assigned_to is not None]
        out.append(("task_investigated", bool(done), f"{len(done)} approved / {len(r.tasks)} requested"))
    if c.captured_contained:
        ok, details = bool(r.captured), []
        for rep in r.captured:
            good = (
                rep["revoked_at"] is not None
                and rep["exposure_s"] != math.inf
                and rep["read_after"] == 0
                and rep["accepted_after"] == 0
            )
            ok &= good
            if rep["revoked_at"] is None:
                when = "never revoked"
            else:
                when = (
                    f"revoked at {rep['revoked_at']:.0f}s, all members knew within {rep['exposure_s']:.0f}s"
                )
            details.append(
                f"D{rep['node']} {when}: before that it read {rep['read_before']} frames and got "
                f"{rep['accepted']} heartbeats accepted; after: read {rep['read_after']}, "
                f"{rep['accepted_after']} members still accepting"
            )
        out.append(("captured_contained", ok, "; ".join(details) or "no captured-drone attacker"))
    liars = {x.node: x.start for x in scn.liars}
    if c.liar_flagged_within_s is not None:
        lat = {n: r.flagged[n] - t0 if n in r.flagged else None for n, t0 in liars.items()}
        ok = bool(lat) and all(v is not None and v <= c.liar_flagged_within_s for v in lat.values())
        txt = ", ".join(f"D{n}: {'never' if v is None else f'{v:.0f} s'}" for n, v in lat.items())
        out.append(("liar_flagged_within_s", ok, f"{txt} <= {c.liar_flagged_within_s}"))
    if c.honest_never_flagged:
        wrong = sorted(set(r.flagged) - set(liars))
        out.append(("honest_never_flagged", not wrong, f"wrongly convicted: {wrong or 'none'}"))
    if c.liar_quarantined:
        missing = sorted(set(liars) - r.declared_lost)
        out.append(
            (
                "liar_quarantined",
                bool(liars) and not missing,
                f"declared lost: {sorted(r.declared_lost)}; not quarantined: {missing or 'none'}",
            )
        )
    if c.rf_emitters_identified or c.rf_locate_within_sigma is not None or c.rf_locate_error_m is not None:
        t_end = scn.duration
        truths = [e for e in scn.emitters if e.start <= t_end - 30 and e.end > t_end]
        ests = [e for e in r.estimates if e.kind == "rf.emitter" and e.position is not None]
        nearest = (
            [min(range(len(truths)), key=lambda i: (truths[i].position - e.position).norm_h()) for e in ests]
            if truths
            else []
        )
        if c.rf_emitters_identified:
            one_to_one = sorted(nearest) == list(range(len(truths)))
            out.append(
                (
                    "rf_emitters_identified",
                    one_to_one,
                    f"{len(ests)} identities for {len(truths)} active emitters"
                    + ("" if one_to_one else f" (matched to {sorted(nearest)})"),
                )
            )
        pairs = zip(ests, nearest, strict=True)
        errs = [((truths[i].position - e.position).norm_h(), e.sigma.x) for e, i in pairs]
        if c.rf_locate_within_sigma is not None:
            k = c.rf_locate_within_sigma
            ok = bool(errs) and all(err <= k * sg for err, sg in errs)
            txt = ", ".join(f"{err:.0f} m <= {k} x {sg:.0f}" for err, sg in errs)
            out.append(("rf_locate_within_sigma", ok, txt))
        if c.rf_locate_error_m is not None:
            ok = bool(errs) and all(err <= c.rf_locate_error_m for err, _ in errs)
            out.append(
                (
                    "rf_locate_error_m",
                    ok,
                    ", ".join(f"{err:.0f}" for err, _ in errs) + f" <= {c.rf_locate_error_m}",
                )
            )

    def campaign(version):
        return next((x for x in r.campaigns if x.version == version), None)

    if c.update_rolled_out:
        v, camp = c.update_rolled_out, campaign(c.update_rolled_out)
        live = {n: sv for n, sv in r.software.items() if n not in r.declared_lost}
        ok = bool(live) and all(sv == v for sv in live.values()) and camp is not None and camp.stage == "done"
        out.append(
            (
                "update_rolled_out",
                ok,
                f"campaign {camp.stage if camp else 'missing'}; running: "
                + ", ".join(f"D{n} {sv}" for n, sv in sorted(live.items())),
            )
        )
    if c.update_halted:
        v, camp = c.update_halted, campaign(c.update_halted)
        tried = sorted(n for n, st in (camp.states.items() if camp else ()) if st.state == "rolled_back")
        ok = camp is not None and camp.stage == "halted" and v not in r.software.values() and len(tried) <= 1
        stage, detail = (camp.stage, camp.detail) if camp else ("missing", "")
        running = sorted(n for n, sv in r.software.items() if sv == v) or "none"
        out.append(
            (
                "update_halted",
                ok,
                f"campaign {stage} ({detail}); rolled back on {tried or 'none'}; running {v} on {running}",
            )
        )
    if c.update_rejected:
        v, camp = c.update_rejected, campaign(c.update_rejected)
        states = {n: st.state for n, st in camp.states.items()} if camp else {}
        ok = (
            camp is not None
            and camp.stage == "halted"
            and bool(states)
            and all(s == "rejected" for s in states.values())
            and v not in r.software.values()
        )
        why = sorted({st.detail for st in camp.states.values()}) if camp else []
        txt = f"{len(states)} drones: {sorted(set(states.values()))} ({'; '.join(why)})"
        out.append(("update_rejected", ok, txt))
    if c.maintenance_flagged is not None:
        want = set(c.maintenance_flagged)
        out.append(
            (
                "maintenance_flagged",
                r.maintenance_due == want,
                f"flagged {sorted(r.maintenance_due)}, expected {sorted(want)}",
            )
        )
    out.append(("extensions_healthy", not r.failed_extensions, "; ".join(r.failed_extensions) or "all ok"))
    if c.min_coverage is not None:
        out.append(
            ("min_coverage", r.coverage >= c.min_coverage, f"{r.coverage:.0%} >= {c.min_coverage:.0%}")
        )
    if c.max_stall_s is not None:
        worst = max(r.stall_s.values(), default=0.0)
        margins = ", ".join(f"D{n} x{m:.2f}" for n, m in sorted(r.min_margin.items()))
        out.append(
            (
                "max_stall_s",
                worst <= c.max_stall_s,
                f"{worst:.1f} s <= {c.max_stall_s} "
                f"(lowest airspeed / stall speed: {margins or 'no winged drones'})",
            )
        )
    if c.hold_within_m is not None:
        worst = max(r.hold_dev.values(), default=math.inf)
        out.append(
            (
                "hold_within_m",
                worst <= c.hold_within_m,
                ", ".join(f"D{n} {d:.0f} m" for n, d in sorted(r.hold_dev.items())) + f" <= {c.hold_within_m}"
                if r.hold_dev
                else "no settled hold",
            )
        )
    return out
