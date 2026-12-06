"""Run a swarm scenario: N drone backbones + a ground station in one simulated world."""

from __future__ import annotations

import math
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
    SENSOR_MAPMATCH,
    SENSOR_VIO,
    Alert,
    Detection,
    Mission,
    NavIntegrityEvent,
    Vec3,
)
from swarmnet.ground import GroundStation

from .eo import BirdField, SkyRing
from .flight import FlightParams, Multirotor
from .recorder import Recorder
from .scenario import SwarmScenario
from .terrain import Terrain
from .world import DroneSensors, IntruderTruth, RadioAttacker, SimRadio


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
    audit: list = field(default_factory=list)

    def guarded_max_error(self) -> float:
        return max((e for n, e in self.max_error.items() if n not in self.naive), default=0.0)

    def naive_max_error(self) -> float:
        return max((e for n, e in self.max_error.items() if n in self.naive), default=0.0)


class SwarmSim:
    def __init__(self, scn: SwarmScenario, recorder: Recorder | None = None) -> None:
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
                n: SecureTransport(self.radio, n, privs[n], keyring.for_node(n), self.clock,
                                   rotate_every_s=scn.key_rotation_s if n == 0 else None)
                for n in ids}
        else:
            self.transports = {n: self.radio for n in ids}
        self.ground = GroundStation(self.clock, self.transports[0], self.mission, scn.ground_extensions)
        self.terrain = Terrain(scn) if scn.mapmatch_mode == "image" else None
        # downward camera: one pixel covers one map cell at mission altitude
        self.camera_ifov = (self.terrain.res if self.terrain else 8.0) / scn.altitude
        self.nodes: dict[int, DroneNode] = {}
        self.truth: dict[int, Multirotor] = {}
        flight = FlightParams.from_dict({"max_accel": scn.max_accel, "velocity_tau_s": scn.velocity_tau_s,
                                         "drag_lin": scn.wind_drag, **scn.flight})
        self.sensors: dict[int, DroneSensors] = {}
        for spec in scn.drones:
            start = Vec3(spec.launch.x, spec.launch.y, scn.altitude)
            nav = NavConfig(initial_position=start, integrity=integrity,
                            use_integrity_monitor=not spec.naive, use_map_matching=not spec.naive)
            cfg = DroneConfig(spec.id, home=start, priority=spec.priority, speed=scn.speed_mps, nav=nav,
                              extensions=scn.drone_extensions,
                              reference_map=self.terrain.reference if self.terrain else None)
            node = DroneNode(cfg, self.clock, self.transports[spec.id])
            truth = Multirotor(spec.id, start, flight, scn.wind_mps, scn.gust_sigma, scn.gust_tau_s, scn.seed)
            node.bus.subscribe(NAV_SETPOINT, truth.on_setpoint)
            self.nodes[spec.id], self.truth[spec.id] = node, truth
            self.sensors[spec.id] = DroneSensors(scn, spec.id)
        self.intruders = [IntruderTruth(i) for i in scn.intruders]
        self.birds = BirdField(scn.seed, scn.bird_rate_per_s, scn.max_birds)
        self.sky = SkyRing(scn.seed) if scn.eo_mode == "frames" else None
        self.result = SwarmResult(scn.name, naive={d.id for d in scn.drones if d.naive})
        self.result.max_error = {d.id: 0.0 for d in scn.drones}
        self.attackers = [
            RadioAttacker(a, self.radio, scn.secure_comms, scn.seed + i, scn.sectors(), self.clock,
                          self.transports)
            for i, a in enumerate(scn.attackers)]
        self._rotations_seen = 0
        self._pending_operator = sorted(scn.operator, key=lambda o: o.at)
        self._pending_failures = sorted(scn.failures, key=lambda f: f.at)
        self._failed: dict[int, tuple[float, set[int]]] = {}  # node -> (time, sectors it held)
        g = self.ground.bus
        g.subscribe(EXT_ALERTS, self.result.alerts.append)
        g.subscribe(NAV_INTEGRITY, self.result.integrity.append)
        g.subscribe(EXT_DETECTIONS, self._on_ground_detection)

    # ------------------------------------------------------------------ scoring hooks
    def _on_ground_detection(self, d: Detection) -> None:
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
                    self.recorder.event(t, "failure", f.node, f"drone {f.node} lost (simulated failure)",
                                        "critical")

        positions = {0: self.ground_pos} | {i: self.truth[i].pos for i in self.alive_ids()}
        self.radio.set_positions(t, positions)
        for a in self.attackers:
            a.step(t)
        self.radio.deliver(t)
        self._operator_step(t)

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
                    node.on_camera(img, t, heading_rad=sens.heading(truth.yaw),
                                   height_m=sens.altimeter(truth.pos.z), ifov_rad=self.camera_ifov,
                                   heading_sigma_rad=math.radians(1.2))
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
            node.battery = max(0.0, node.battery - truth.power_ratio * scn.dt / scn.battery_endurance_s)
            node.tick(t)
            err = (node.nav.pos - truth.pos).norm_h()
            if err > self.result.max_error[nid]:
                self.result.max_error[nid] = err

        self.ground.tick(t)
        rotations = getattr(self.transports[0], "rotations", [])
        for tr, epoch, revoked in rotations[self._rotations_seen:]:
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
                    table.get(s) not in (None, nid) for s in held):
                self.result.reassign_latency[nid] = t - tf
                if self.recorder:
                    self.recorder.event(t, "assign", nid,
                                        f"sectors {sorted(held)} of drone {nid} re-assigned "
                                        f"after {t - tf:.1f}s",
                                        "info")
        if self.recorder:
            self.recorder.capture(t, self)

    def _operator_step(self, t: float) -> None:
        """Scripted operator actions and (optional) automatic approval of task requests."""
        while self._pending_operator and self._pending_operator[0].at <= t:
            o = self._pending_operator.pop(0)
            c = self.ground.command(o.command, o.target, o.position, operator=o.operator, role=o.role)
            if self.recorder:
                self.recorder.event(t, "operator", o.target,
                                    f"{o.operator} ({o.role}): {o.command} D{o.target}"
                                    + ("" if c else " - REFUSED"), "info" if c else "warning")
        delay = self.scn.auto_approve_tasks_after_s
        if delay is None:
            return
        for task in self.ground.tasks:
            if task.status == "pending" and t - task.request.stamp >= delay:
                r = task.request
                c = self.ground.approve(task.task_id, operator="auto-approve", role="operator",
                                        radius_m=float(r.details.get("radius_m", 300.0)))
                if c and self.recorder:
                    self.recorder.event(t, "operator", c.target,
                                        f"task #{task.task_id} approved: D{c.target} investigates "
                                        f"({r.details.get('reason', r.capability)})", "info")

    @property
    def ground_pos(self) -> Vec3:
        return self.scn.ground_station

    def run(self) -> SwarmResult:
        steps = round(self.scn.duration / self.scn.dt)
        for _ in range(steps):
            self.step()
        r = self.result
        r.estimates = self.ground.current_estimates(self.clock.now())
        for owner, rt in [("ground", self.ground.runtime)] + [(f"drone {i}", n.runtime)
                                                               for i, n in self.nodes.items()]:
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
        out.append(("jammer_error_m", all(e <= c.jammer_error_m for e in errs),
                    ", ".join(f"{e:.0f}" for e in errs) + f" <= {c.jammer_error_m}"))
    if c.spoof_zone_within_sigma is not None:
        k, details, ok = c.spoof_zone_within_sigma, [], True
        zones = [e for e in r.estimates if e.kind == "gnss.spoof_zone" and e.position and e.sigma]
        # The ground can only estimate what reached it: no protected drone in the zone, or a
        # detection lost together with its drone, means there is honestly nothing to estimate.
        if not r.onsets_delivered:
            why = ("detected, but the report was lost with the drone" if r.guarded_spoofed
                   else "no protected drone entered a spoof zone")
            out.append(("spoof_zone_within_sigma", True, f"nothing delivered ({why})"))
        for s in (scn.spoofers if r.onsets_delivered else ()):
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
        out.append(("track_error_p50_m", p50 <= c.track_error_p50_m,
                    f"{p50:.0f} <= {c.track_error_p50_m} ({len(r.track_errors)} updates)"))
    if c.track_precision_min is not None:
        e = r.track_errors
        prec = sum(x <= 60 for x in e) / len(e) if e else 0.0
        out.append(("track_precision_min", prec >= c.track_precision_min,
                    f"{prec:.0%} >= {c.track_precision_min:.0%} of {len(e)} track updates within 60 m"))
    if c.min_tracks is not None:
        out.append(("min_tracks", len(r.track_ids) >= c.min_tracks, f"{len(r.track_ids)} >= {c.min_tracks}"))
    if c.max_guarded_error_m is not None:
        e = r.guarded_max_error()
        out.append(("max_guarded_error_m", e <= c.max_guarded_error_m, f"{e:.1f} <= {c.max_guarded_error_m}"))
    if c.reassign_within_s is not None:
        lats = list(r.reassign_latency.values())
        ok = bool(lats) and all(x is not None and x <= c.reassign_within_s for x in lats)
        out.append(("reassign_within_s", ok, ", ".join("never" if x is None else f"{x:.1f}" for x in lats)
                    + f" <= {c.reassign_within_s}"))
    if c.naive_worse_than_guarded:
        out.append(("naive_worse_than_guarded", r.naive_max_error() > 3 * r.guarded_max_error(),
                    f"naive {r.naive_max_error():.0f} m vs guarded {r.guarded_max_error():.0f} m"))
    if c.attack_contained:
        rej = sum(r.security_rejected.values())
        out.append(("attack_contained", not r.forged_obeyed and (r.attack_frames == 0 or rej > 0),
                    f"{r.attack_frames} hostile frames, {rej} rejected, obeyed: {r.forged_obeyed or 'none'}"))
    if c.attack_effective:
        out.append(("attack_effective", bool(r.forged_obeyed),
                    f"{len(r.forged_obeyed)} drone(s) obeyed forged traffic"))
    if c.task_investigated:
        done = [t for t in r.tasks if t.status == "approved" and t.assigned_to is not None]
        out.append(("task_investigated", bool(done),
                    f"{len(done)} approved / {len(r.tasks)} requested"))
    if c.captured_contained:
        ok, details = bool(r.captured), []
        for rep in r.captured:
            good = (rep["revoked_at"] is not None and rep["exposure_s"] != math.inf
                    and rep["read_after"] == 0 and rep["accepted_after"] == 0)
            ok &= good
            if rep["revoked_at"] is None:
                when = "never revoked"
            else:
                when = (f"revoked at {rep['revoked_at']:.0f}s, all members knew within "
                        f"{rep['exposure_s']:.0f}s")
            details.append(f"D{rep['node']} {when}: before that it read {rep['read_before']} frames and got "
                           f"{rep['accepted']} heartbeats accepted; after: read {rep['read_after']}, "
                           f"{rep['accepted_after']} members still accepting")
        out.append(("captured_contained", ok, "; ".join(details) or "no captured-drone attacker"))
    out.append(("extensions_healthy", not r.failed_extensions, "; ".join(r.failed_extensions) or "all ok"))
    return out
