"""Public, versioned contracts. Extensions may import from here and nowhere else in swarmnet."""

from .extension import Extension, ExtensionContext, Health, Logger, Manifest
from .geometry import Vec3
from .messages import (
    Alert,
    Anomaly,
    Assignment,
    Detection,
    EoContact,
    GnssFix,
    Heartbeat,
    IntegrityLevel,
    MapMatchFix,
    Mission,
    NavIntegrityEvent,
    PoseEstimate,
    Sector,
    Setpoint,
    Severity,
    TaskRequest,
    VioDelta,
)
from .topics import (
    ALL_TOPICS,
    ASSIGNMENTS,
    EXT_ALERTS,
    EXT_DETECTIONS,
    MISSION,
    NAV_INTEGRITY,
    NAV_POSE,
    NAV_SETPOINT,
    SENSOR_EO,
    SENSOR_GNSS,
    SENSOR_MAPMATCH,
    SENSOR_VIO,
    SWARM_HEARTBEAT,
    TASK_REQUESTS,
    Topic,
)

CONTRACT_VERSION = "0.2"

__all__ = [
    "ALL_TOPICS", "ASSIGNMENTS", "CONTRACT_VERSION", "EXT_ALERTS", "EXT_DETECTIONS", "MISSION",
    "NAV_INTEGRITY", "NAV_POSE", "NAV_SETPOINT", "SENSOR_EO", "SENSOR_GNSS", "SENSOR_MAPMATCH",
    "SENSOR_VIO", "SWARM_HEARTBEAT", "TASK_REQUESTS",
    "Alert", "Anomaly", "Assignment", "Detection", "EoContact", "Extension", "ExtensionContext",
    "GnssFix", "Health", "Heartbeat", "IntegrityLevel", "Logger", "MapMatchFix", "Manifest", "Mission",
    "NavIntegrityEvent", "PoseEstimate", "Sector", "Setpoint", "Severity", "TaskRequest", "Topic", "Vec3",
    "VioDelta",
]
