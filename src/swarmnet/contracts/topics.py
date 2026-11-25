"""Typed topics: the only way data moves between modules.

A topic binds a name to a message type, so the bus can reject a wrong payload at
the publisher instead of letting it surface three modules later.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Generic, TypeVar

from .messages import (
    Alert,
    Detection,
    GnssFix,
    Heartbeat,
    NavIntegrityEvent,
    PoseEstimate,
    TaskRequest,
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

# Navigation (published by backbone.navigation)
NAV_POSE = Topic("nav/pose", PoseEstimate)
NAV_INTEGRITY = Topic("nav/integrity", NavIntegrityEvent)

# Swarm (published by backbone.swarm)
SWARM_HEARTBEAT = Topic("swarm/heartbeat", Heartbeat)

# Extension outputs
EXT_DETECTIONS = Topic("ext/detections", Detection)
EXT_ALERTS = Topic("ext/alerts", Alert)
TASK_REQUESTS = Topic("swarm/task_requests", TaskRequest)

ALL_TOPICS: tuple[Topic, ...] = (
    SENSOR_GNSS,
    SENSOR_VIO,
    NAV_POSE,
    NAV_INTEGRITY,
    SWARM_HEARTBEAT,
    EXT_DETECTIONS,
    EXT_ALERTS,
    TASK_REQUESTS,
)
