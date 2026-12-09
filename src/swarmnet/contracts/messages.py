"""Message schemas. Every message is an immutable dataclass with a ``stamp``.

``stamp`` is seconds on the node's clock (simulated or wall). Clocks across the
swarm are kept in sync by the backbone; extensions treat stamps as comparable.

Changing a field here is a contract change: bump ``CONTRACT_VERSION`` in
``swarmnet.contracts`` (minor for additions with defaults, major for anything else)
and note it in docs/EXTENSION_CONTRACT.md.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from enum import Enum
from typing import Any

from .geometry import Vec3

# --------------------------------------------------------------------------- sensors
# Raw sensor feeds are part of the contract because some extensions need them
# (e.g. GNSS interference mapping reads raw fixes, not just the fused pose).


@dataclass(frozen=True, slots=True)
class GnssFix:
    stamp: float
    position: Vec3
    sigma_h: float  # receiver-reported 1-sigma accuracy per horizontal axis [m]
    sigma_v: float  # 1-sigma vertical accuracy [m]
    num_sats: int
    cn0_dbhz: float  # mean carrier-to-noise density; drops under jamming, often *rises* under spoofing


@dataclass(frozen=True, slots=True)
class VioDelta:
    """Displacement since the previous VIO sample, already rotated into ENU."""

    stamp: float
    dt: float
    delta: Vec3
    sigma: float  # 1-sigma error of this delta per axis [m]


@dataclass(frozen=True, slots=True)
class EoChip:
    """A small image window around a candidate object from the EO camera (v0.3).

    Pixels are brightness 0..1, row 0 = bottom. Stays on the drone's bus (never
    sent over the mesh). ``ifov_rad`` is the angle one pixel covers.
    """

    stamp: float
    bearing_rad: float  # ENU azimuth of the chip centre, counter-clockwise from east
    elevation_rad: float
    pixels: tuple[tuple[float, ...], ...]
    ifov_rad: float


@dataclass(frozen=True, slots=True)
class EoFrame:
    """A full frame from the EO sky camera ring (v0.4). Stays on the drone's bus.

    8-bit brightness, row-major, ``width x height`` bytes, row 0 = bottom. The
    driver de-rotates the ring with the AHRS heading, so columns are world
    azimuths: column ``c`` looks at ENU azimuth ``azimuth_rad + c * ifov_rad``
    (counter-clockwise from east) and row ``r`` at elevation
    ``elevation_rad + r * ifov_rad``.
    """

    stamp: float
    azimuth_rad: float
    elevation_rad: float
    width: int
    height: int
    ifov_rad: float
    pixels: bytes


@dataclass(frozen=True, slots=True)
class PeerRange:
    """Two-way radio ranging with a peer drone (v0.5).

    ``node_id`` measured the distance to ``peer_id``; the peer embeds its own
    claimed position and 1-sigma in the exchange. Distance comes from radio time
    of flight, which the peer cannot fake by lying about where it is, so a
    claimed position inconsistent with the measured range exposes a liar (or a
    spoofed peer).
    """

    stamp: float
    node_id: int
    peer_id: int
    range_m: float
    sigma: float
    peer_position: Vec3
    peer_sigma: float


@dataclass(frozen=True, slots=True)
class IqBurst:
    """Baseband samples of one received radio burst from the drone's SDR (v0.5). Stays on board.

    ``samples``: interleaved signed 8-bit I and Q, ``scale`` volts (arbitrary
    units) per count. ``center_hz`` is where the receiver was tuned; the
    receiver's own oscillator error is part of what it measures.
    """

    stamp: float
    center_hz: float
    sample_rate_hz: float
    samples: bytes
    scale: float
    rssi_dbm: float


@dataclass(frozen=True, slots=True)
class ImuSample:
    """Accelerometer reading rotated into ENU with gravity removed (v0.3)."""

    stamp: float
    accel: Vec3  # [m/s^2]
    sigma: float  # 1-sigma noise per axis [m/s^2]


@dataclass(frozen=True, slots=True)
class MapMatchFix:
    """Absolute position from matching the downward camera to geo-referenced imagery (v0.2).
    Radio cannot spoof it; it is unavailable over featureless terrain (water, forest, snow)."""

    stamp: float
    position: Vec3
    sigma: float  # 1-sigma per horizontal axis [m]
    quality: float  # 0..1 match score


@dataclass(frozen=True, slots=True)
class EoContact:
    """One blob from the on-board electro-optical detector (v0.2). Includes clutter (birds)."""

    stamp: float
    bearing_rad: float  # ENU azimuth, counter-clockwise from east (attitude-compensated)
    elevation_rad: float
    size_px: float
    confidence: float


# --------------------------------------------------------------------------- navigation


class IntegrityLevel(Enum):
    NOMINAL = "nominal"  # all primary sources trusted and mutually consistent
    DEGRADED = "degraded"  # navigating without at least one primary source (e.g. GNSS rejected)
    LOST = "lost"  # no absolute reference and uncertainty above the mission limit


@dataclass(frozen=True, slots=True)
class PoseEstimate:
    stamp: float
    node_id: int
    position: Vec3
    velocity: Vec3
    sigma: Vec3  # per-axis 1-sigma position uncertainty [m]
    integrity: IntegrityLevel
    active_sources: tuple[str, ...]


class Anomaly(Enum):
    SPOOFING_SUSPECTED = "spoofing_suspected"
    JAMMING_SUSPECTED = "jamming_suspected"
    SOURCE_LOST = "source_lost"
    SOURCE_RESTORED = "source_restored"


@dataclass(frozen=True, slots=True)
class NavIntegrityEvent:
    stamp: float
    node_id: int
    source: str  # e.g. "gnss"
    anomaly: Anomaly
    confidence: float  # 0..1
    test_statistic: float  # detector-specific; documented by the detector
    pose_at_event: Vec3  # best estimate of where the drone was (useful for geolocating emitters)


# --------------------------------------------------------------------------- extension outputs


class Severity(Enum):
    INFO = "info"
    WARNING = "warning"
    CRITICAL = "critical"


@dataclass(frozen=True, slots=True)
class Detection:
    """Something an extension sensed. Either a position, a bearing, or both."""

    stamp: float
    node_id: int
    extension: str
    kind: str  # namespaced, e.g. "rf.emitter", "uav.small", "gnss.interference"
    confidence: float
    position: Vec3 | None = None
    bearing_rad: float | None = None  # ENU azimuth from sensor_pose, counter-clockwise from east
    sigma: Vec3 | None = None
    sensor_pose: PoseEstimate | None = None
    evidence_ref: str | None = None  # pointer to recorded raw data, never the data itself
    attributes: dict[str, float] = field(default_factory=dict)  # kind-specific numbers (v0.2)


@dataclass(frozen=True, slots=True)
class Alert:
    stamp: float
    node_id: int
    source: str
    severity: Severity
    message: str


@dataclass(frozen=True, slots=True)
class TaskRequest:
    """An extension asking the swarm to do something. The backbone decides whether and who."""

    stamp: float
    node_id: int
    requester: str
    capability: str  # capability the task needs, matched against manifests/heartbeats
    priority: int = 0
    position: Vec3 | None = None
    ttl_s: float = 60.0
    details: dict[str, Any] = field(default_factory=dict)


# --------------------------------------------------------------------------- swarm


@dataclass(frozen=True, slots=True)
class Heartbeat:
    stamp: float
    node_id: int
    seq: int
    priority: float  # leader-election priority; higher wins, ties go to the lowest id
    battery: float = 1.0  # 0..1
    load: float = 0.0  # 0..1
    capabilities: tuple[str, ...] = ()
    position: Vec3 | None = None
    available: bool = True  # False on an operator override (RTB, investigate): sectors go elsewhere (v0.3)
    software: str = ""  # running software version (v0.5)
    flight_time_s: float = 0.0  # airborne time since the last maintenance reset (v0.5)


@dataclass(frozen=True, slots=True)
class UpdateOffer:
    """A signed software release offered by the ground (v0.5).

    ``signature`` is an Ed25519 signature by the *release* key (not a swarm
    key) over ``release_manifest(campaign_id, version, size, sha256)``. Drones
    verify it, the hash of the reassembled image, and that ``version`` is newer
    than what they run (no rollback to old, vulnerable builds).
    """

    stamp: float
    node_id: int
    campaign_id: int
    version: str
    size: int
    sha256: str
    signature: bytes
    chunk_size: int
    targets: tuple[int, ...] = ()


@dataclass(frozen=True, slots=True)
class UpdateChunk:
    stamp: float
    node_id: int
    campaign_id: int
    index: int
    data: bytes


@dataclass(frozen=True, slots=True)
class UpdateStatus:
    """A drone's progress on an update campaign (v0.5).

    ``state``: downloading | staged | rejected | activating | healthy | rolled_back.
    ``missing`` lists chunk indices still needed (the ground re-sends them).
    """

    stamp: float
    node_id: int
    campaign_id: int
    version: str
    state: str
    missing: tuple[int, ...] = ()
    detail: str = ""


def release_manifest(campaign_id: int, version: str, size: int, sha256: str) -> bytes:
    """The bytes a release signature covers."""
    return f"swarmnet-release|{campaign_id}|{version}|{size}|{sha256}".encode()


@dataclass(frozen=True, slots=True)
class Command:
    """An operator's order, sent from the ground (v0.3; v0.6 adds goto, hold, set_flight).

    Commands: ``declare_lost`` (target is gone for good: shrinks the quorum base),
    ``rtb`` (target returns to base), ``resume`` (target goes back to its tasks),
    ``investigate`` (target orbits ``position`` at ``args['radius_m']`` for
    ``args['duration_s']``, optionally at ``args['alt_m']``), ``goto`` (target flies to
    ``position``, optionally at ``args['alt_m']``, and hovers there until resumed),
    ``hold`` (target hovers where it is until resumed), ``set_flight`` (target keeps
    ``args['speed_mps']`` and/or ``args['alt_m']`` from now on). Drones clamp speed to
    2-20 m/s and altitude to 20-150 m.
    ``target`` 0 means every drone. Drones act only on commands that passed
    authentication on the mesh; the ground checks the operator's role first.
    """

    stamp: float
    node_id: int  # always the ground station (0)
    command_id: int
    command: str
    target: int = 0
    position: Vec3 | None = None
    operator: str = ""
    args: dict[str, float] = field(default_factory=dict)


@dataclass(frozen=True, slots=True)
class Setpoint:
    """Where guidance wants the autopilot to fly next, in the navigation (estimated) frame (v0.2)."""

    stamp: float
    node_id: int
    position: Vec3
    speed: float


@dataclass(frozen=True, slots=True)
class Sector:
    sector_id: int
    min: Vec3  # south-west corner (x, y used)
    max: Vec3  # north-east corner

    @property
    def center(self) -> Vec3:
        return Vec3((self.min.x + self.max.x) / 2, (self.min.y + self.max.y) / 2, 0.0)


@dataclass(frozen=True, slots=True)
class Mission:
    """Intent from the ground: survey these sectors. The swarm decides who flies what (v0.2)."""

    stamp: float
    node_id: int
    mission_id: str
    sectors: tuple[Sector, ...]
    altitude: float = 60.0
    lane_spacing_m: float = 100.0


@dataclass(frozen=True, slots=True)
class Assignment:
    """The swarm leader's decision: ``assignee`` flies ``sector_id`` (v0.2)."""

    stamp: float
    node_id: int  # the leader that decided
    mission_id: str
    sector_id: int
    assignee: int
    epoch: int = 0  # version of the whole table; higher wins (heals stale tables after partitions)
