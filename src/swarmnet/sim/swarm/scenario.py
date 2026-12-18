"""Swarm scenario files (TOML with ``type = "swarm"``).

A swarm scenario describes the world (area, terrain, threats, intruders), the
fleet, the radio, the mission and which extensions run on drones and ground.
Unknown keys are rejected so typos fail loudly.
"""

from __future__ import annotations

import math
import tomllib
from dataclasses import dataclass, field, fields
from pathlib import Path
from typing import Any

from swarmnet.contracts import Sector, Vec3

_VEC_KEYS = {
    "position",
    "launch",
    "min",
    "max",
    "drag_mps",
    "ground_station",
    "area_min",
    "area_max",
    "wind_mps",
    "offset",
}


@dataclass(frozen=True)
class DroneSpec:
    id: int
    launch: Vec3
    naive: bool = False  # legacy autopilot: trusts GNSS blindly, no map-matching
    priority: float = 1.0
    flight_time_h: float = 0.0  # airborne hours since its last service (from the logbook)
    unit: str = ""  # fly this physical aircraft from fleet/units (its model revision decides the airframe)
    model: str = ""  # or a fleet model by code name (latest revision unless `revision` is set)
    revision: int = 0


@dataclass(frozen=True)
class Jammer:
    position: Vec3
    power_db: float = 63.5  # J/N at 1 m; 63.5 dB denies GNSS within ~300 m
    start: float = 0.0
    end: float = math.inf


@dataclass(frozen=True)
class Spoofer:
    position: Vec3
    radius_m: float = 250.0
    drag_mps: Vec3 = Vec3(1.0, 0.0, 0.0)
    start: float = 0.0
    end: float = math.inf


@dataclass(frozen=True)
class Intruder:
    waypoints: tuple[Vec3, ...]
    speed: float = 15.0
    start: float = 0.0
    end: float = math.inf


@dataclass(frozen=True)
class Zone:
    min: Vec3
    max: Vec3
    kind: str = "featureless"  # featureless (water, snow: no map-matching) | repetitive (periodic texture)
    label: str = ""

    def contains(self, p: Vec3) -> bool:
        return self.min.x <= p.x <= self.max.x and self.min.y <= p.y <= self.max.y


@dataclass(frozen=True)
class Attacker:
    """A hostile radio on the ground. Only transmits into the swarm's own mesh (simulation)."""

    position: Vec3
    kind: str = "forge_rtb"  # forge_rtb | forge_assignment | replay | captured
    node: int = 0  # captured: the drone whose keys the attacker extracted (from ``start``)
    start: float = 0.0
    end: float = math.inf
    interval_s: float = 15.0
    range_m: float = 900.0


@dataclass(frozen=True)
class EmitterSpec:
    """A ground radio transmitter with its own hardware fingerprint (models: see sim/swarm/rf.py)."""

    position: Vec3
    model: str = "ctrl-A"
    power_dbm: float = 20.0
    interval_s: float = 0.5
    start: float = 0.0
    end: float = math.inf


@dataclass(frozen=True)
class CampaignSpec:
    """A software update campaign started from the ground at ``at``.

    ``broken``: the build crashes an extension once running (the health check must catch
    it and roll back). ``tamper``: "signature" (signed with a key that is not the release
    key) or "image" (image swapped after signing, so its hash does not match).
    """

    at: float
    version: str
    operator: str = "release-manager"
    role: str = "commander"
    size_kb: int = 48
    broken: bool = False
    tamper: str = ""


@dataclass(frozen=True)
class Liar:
    """A compromised member (valid keys, hostile software): from ``start`` it reports every
    position it shares (ranging, heartbeats, poses) shifted by ``offset``, and optionally
    accuses an honest peer (``accuse``) of lying. Its own flight stays correct."""

    node: int
    offset: Vec3
    start: float = 0.0
    accuse: int = 0


@dataclass(frozen=True)
class OperatorAction:
    """A scripted operator command (stands in for a human at the ground station)."""

    at: float
    command: str
    target: int = 0
    position: Vec3 | None = None
    operator: str = "sim-operator"
    role: str = "operator"


@dataclass(frozen=True)
class Failure:
    node: int
    at: float


@dataclass(frozen=True)
class Radio:
    range_m: float = 900.0
    loss: float = 0.05  # per hop
    latency_s: float = 0.05  # per hop


@dataclass(frozen=True)
class SwarmChecks:
    jammer_error_m: float | None = None  # every jammer has a fused estimate within this distance
    spoof_zone_within_sigma: float | None = None  # true spoofer within k * reported sigma (honesty)
    track_error_p50_m: float | None = None  # median error of small-UAV tracks
    min_tracks: int | None = None
    track_precision_min: float | None = None  # share of track updates within 60 m of a real intruder
    max_guarded_error_m: float | None = None  # worst navigation error of integrity-protected drones
    reassign_within_s: float | None = None  # failed drone's sectors re-assigned within this time
    naive_worse_than_guarded: bool | None = None
    attack_contained: bool | None = None  # no drone obeyed a forged command, no forged table adopted
    attack_effective: bool | None = None  # (insecure runs) the attack did take effect
    task_investigated: bool | None = None  # an extension's task request was approved and flown
    captured_contained: bool | None = None  # after revocation a captured drone's keys read and send nothing
    liar_flagged_within_s: float | None = None  # every liar convicted by the ground within this time of lying
    honest_never_flagged: bool | None = None
    liar_quarantined: bool | None = None  # convicted liars declared lost (keys revoked on a secure mesh)
    rf_emitters_identified: bool | None = None  # one ground identity per active emitter, no merges or ghosts
    rf_locate_within_sigma: float | None = None  # every emitter within k x reported sigma
    rf_locate_error_m: float | None = None
    update_rolled_out: str | None = None  # this version runs on every live drone at the end
    update_halted: str | None = None  # this (broken) version runs nowhere; campaign halted after the canary
    update_rejected: str | None = None  # this (tampered) version was rejected by every drone, never staged
    maintenance_flagged: tuple[int, ...] | None = None  # exactly these drones were flagged for service
    min_coverage: float | None = None  # share of the survey area every footprint passed over
    max_stall_s: float | None = None  # total time any winged drone spent with its wing stalled
    hold_within_m: float | None = None  # after a hold settles, the drone stays this close to the hold point


@dataclass(frozen=True)
class SwarmScenario:
    name: str
    description: str = ""
    fleet_dir: str = ""  # absolute path of the fleet/ folder (from `fleet = "..."`, default ../fleet)
    seed: int = 1
    dt: float = 0.1
    duration: float = 600.0
    record_dt: float = 0.5
    area_min: Vec3 = Vec3(0, 0, 0)
    area_max: Vec3 = Vec3(2000, 2000, 0)
    ground_station: Vec3 = Vec3(100, 100, 0)
    altitude: float = 60.0
    lane_spacing_m: float = 100.0
    sector_grid: tuple[int, int] = (3, 2)
    speed_mps: float = 12.0
    gnss_sigma_h: float = 1.5
    gnss_sigma_v: float = 3.0
    gnss_cn0_dbhz: float = 42.0
    gnss_loss_cn0_dbhz: float = 28.0
    mapmatch_sigma: float = 4.0  # only for mapmatch_mode = "model"
    eo_mode: str = "pixels"  # "frames": full sky frames | "pixels": windows around objects | "contacts"
    eo_frame_hz: float = 1.0  # frames mode
    bird_rate_per_s: float = 0.2  # new birds per second (world-wide, near the drones)
    max_birds: int = 12
    mapmatch_mode: str = "image"  # "image": render camera + real NCC matching; "model": noisy-truth stand-in
    vio_sigma: float = 0.02
    vio_scale_error: float = 0.003
    battery_endurance_s: float = 1800.0
    # flight physics (multirotor model: see sim/swarm/flight.py; [flight] overrides any FlightParams)
    max_accel: float = 4.0  # autopilot horizontal acceleration limit [m/s^2]
    velocity_tau_s: float = 0.8  # velocity controller time constant
    wind_mps: Vec3 = Vec3()
    wind_drag: float = 0.15  # [1/s]: linear aerodynamic drag on airspeed
    flight: dict[str, Any] = field(default_factory=dict)
    gust_sigma: float = 0.0  # [m/s]
    gust_tau_s: float = 5.0
    imu_sigma: float = 0.05  # accelerometer white noise [m/s^2]
    imu_bias_walk: float = 0.002  # accelerometer bias random walk [m/s^2 / sqrt(s)]
    radio: Radio = field(default_factory=Radio)
    nav: dict[str, Any] = field(default_factory=dict)
    drones: tuple[DroneSpec, ...] = ()
    terrain: tuple[Zone, ...] = ()
    jammers: tuple[Jammer, ...] = ()
    spoofers: tuple[Spoofer, ...] = ()
    intruders: tuple[Intruder, ...] = ()
    failures: tuple[Failure, ...] = ()
    attackers: tuple[Attacker, ...] = ()
    operator: tuple[OperatorAction, ...] = ()
    secure_comms: bool = False
    key_rotation_s: float | None = None  # scheduled group-key rotation by the ground (secure comms)
    peer_ranging: bool = False  # radio time-of-flight ranging between direct neighbours
    ranging_sigma_m: float = 0.5
    ranging_range_m: float = 900.0
    liars: tuple[Liar, ...] = ()
    emitters: tuple[EmitterSpec, ...] = ()
    campaigns: tuple[CampaignSpec, ...] = ()
    service_interval_h: float = 50.0
    auto_approve_tasks_after_s: float | None = None  # None: tasks wait for a human
    drone_extensions: tuple[tuple, ...] = ()  # (spec, config, load options)
    ground_extensions: tuple[tuple, ...] = ()
    checks: SwarmChecks = field(default_factory=SwarmChecks)

    def sectors(self) -> tuple[Sector, ...]:
        cols, rows = self.sector_grid
        w = (self.area_max.x - self.area_min.x) / cols
        h = (self.area_max.y - self.area_min.y) / rows
        out = []
        for r in range(rows):
            for c in range(cols):
                x0, y0 = self.area_min.x + c * w, self.area_min.y + r * h
                out.append(Sector(len(out) + 1, Vec3(x0, y0, 0), Vec3(x0 + w, y0 + h, 0)))
        return tuple(out)


def _vec(v: Any) -> Vec3:
    if len(v) == 2:
        return Vec3(float(v[0]), float(v[1]), 0.0)
    if len(v) == 3:
        return Vec3(*map(float, v))
    raise ValueError(f"expected [x, y] or [x, y, z], got {v!r}")


def _build(cls: type, data: dict[str, Any], where: str) -> Any:
    allowed = {f.name for f in fields(cls)}
    unknown = set(data) - allowed
    if unknown:
        raise ValueError(f"{where}: unknown keys {sorted(unknown)}")
    kw = {}
    for k, v in data.items():
        if k in _VEC_KEYS:
            v = _vec(v)
        elif k == "waypoints":
            v = tuple(_vec(w) for w in v)
        kw[k] = v
    return cls(**kw)


def is_swarm(path: str | Path) -> bool:
    return tomllib.loads(Path(path).read_text(encoding="utf-8")).get("type") == "swarm"


def load_swarm(path: str | Path) -> SwarmScenario:
    path = Path(path)
    raw = dict(tomllib.loads(path.read_text(encoding="utf-8")))
    if raw.pop("type", None) != "swarm":
        raise ValueError(f'{path.name}: not a swarm scenario (missing type = "swarm")')
    kw: dict[str, Any] = {}
    lists = {
        "drones": DroneSpec,
        "terrain": Zone,
        "jammers": Jammer,
        "spoofers": Spoofer,
        "intruders": Intruder,
        "failures": Failure,
        "attackers": Attacker,
        "operator": OperatorAction,
        "liars": Liar,
        "emitters": EmitterSpec,
        "campaigns": CampaignSpec,
    }
    exts: dict[str, list] = {"drone": [], "ground": []}
    for key, value in raw.items():
        if key in lists:
            kw[key] = tuple(_build(lists[key], d, f"{path.name} {key}[{i}]") for i, d in enumerate(value))
        elif key == "radio":
            kw[key] = _build(Radio, value, f"{path.name} radio")
        elif key == "checks":
            kw[key] = _build(SwarmChecks, value, f"{path.name} checks")
        elif key == "extensions":
            for i, e in enumerate(value):
                where = e.get("where", "drone")
                if where not in exts or "spec" not in e or set(e) - {"spec", "where", "config", "isolated"}:
                    raise ValueError(
                        f"{path.name} extensions[{i}]: need spec, where = drone|ground, "
                        "config, optional isolated = true"
                    )
                opts = {"isolated": bool(e.get("isolated"))}
                exts[where].append((e["spec"], dict(e.get("config", {})), opts))
        elif key == "fleet":
            kw["fleet_dir"] = str((path.parent / value).resolve())
        elif key == "sector_grid":
            kw[key] = (int(value[0]), int(value[1]))
        elif key in _VEC_KEYS:
            kw[key] = _vec(value)
        else:
            kw[key] = value
    kw["drone_extensions"] = tuple(exts["drone"])
    kw["ground_extensions"] = tuple(exts["ground"])
    kw.setdefault("name", path.stem)
    kw.setdefault("fleet_dir", str((path.parent.parent / "fleet").resolve()))
    allowed = {f.name for f in fields(SwarmScenario)}
    unknown = set(kw) - allowed
    if unknown:
        raise ValueError(f"{path.name}: unknown keys {sorted(unknown)}")
    if not kw.get("drones"):
        raise ValueError(f"{path.name}: at least one [[drones]] entry is required")
    return SwarmScenario(**kw)
