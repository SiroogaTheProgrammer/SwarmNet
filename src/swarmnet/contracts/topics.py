"""Typed topics: the only way data moves between modules.

A topic binds a name to a message type, so the bus can reject a wrong payload at
the publisher instead of letting it surface three modules later.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Generic, TypeVar

from .messages import (
    Alert,
    Assignment,
    Command,
    Detection,
    EoChip,
    EoContact,
    EoFrame,
    GnssFix,
    Heartbeat,
    ImuSample,
    IqBurst,
    MapMatchFix,
    Mission,
    NavIntegrityEvent,
    PeerRange,
    PoseEstimate,
    Setpoint,
    TaskRequest,
    UpdateChunk,
    UpdateOffer,
    UpdateStatus,
    VioDelta,
)

T = TypeVar("T")


@dataclass(frozen=True, slots=True)
class Topic(Generic[T]):
    name: str
    msg_type: type[T]

    def __str__(self) -> str:
        return self.name


# Sensors (published by drivers / the simulator)
SENSOR_GNSS = Topic("sensors/gnss", GnssFix)
SENSOR_VIO = Topic("sensors/vio", VioDelta)
SENSOR_MAPMATCH = Topic("sensors/mapmatch", MapMatchFix)
SENSOR_EO = Topic("sensors/eo_contacts", EoContact)
SENSOR_IMU = Topic("sensors/imu", ImuSample)
SENSOR_EO_CHIPS = Topic("sensors/eo_chips", EoChip)
SENSOR_EO_FRAMES = Topic("sensors/eo_frames", EoFrame)
SENSOR_PEER_RANGE = Topic("sensors/peer_range", PeerRange)
SENSOR_IQ = Topic("sensors/iq", IqBurst)

# Navigation (published by backbone.navigation / guidance)
NAV_POSE = Topic("nav/pose", PoseEstimate)
NAV_INTEGRITY = Topic("nav/integrity", NavIntegrityEvent)
NAV_SETPOINT = Topic("nav/setpoint", Setpoint)

# Swarm (published by backbone.swarm)
SWARM_HEARTBEAT = Topic("swarm/heartbeat", Heartbeat)
ASSIGNMENTS = Topic("swarm/assignments", Assignment)

# Ground segment
MISSION = Topic("ground/mission", Mission)
COMMANDS = Topic("ground/commands", Command)
UPDATE_OFFER = Topic("ground/update_offer", UpdateOffer)
UPDATE_CHUNK = Topic("ground/update_chunk", UpdateChunk)
UPDATE_STATUS = Topic("swarm/update_status", UpdateStatus)

# Extension outputs
EXT_DETECTIONS = Topic("ext/detections", Detection)
EXT_ALERTS = Topic("ext/alerts", Alert)
TASK_REQUESTS = Topic("swarm/task_requests", TaskRequest)

ALL_TOPICS: tuple[Topic, ...] = (
    SENSOR_GNSS,
    SENSOR_VIO,
    SENSOR_MAPMATCH,
    SENSOR_EO,
    SENSOR_IMU,
    SENSOR_EO_CHIPS,
    SENSOR_EO_FRAMES,
    SENSOR_PEER_RANGE,
    SENSOR_IQ,
    NAV_POSE,
    NAV_INTEGRITY,
    NAV_SETPOINT,
    SWARM_HEARTBEAT,
    ASSIGNMENTS,
    MISSION,
    COMMANDS,
    UPDATE_OFFER,
    UPDATE_CHUNK,
    UPDATE_STATUS,
    EXT_DETECTIONS,
    EXT_ALERTS,
    TASK_REQUESTS,
)
