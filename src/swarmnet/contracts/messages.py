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
