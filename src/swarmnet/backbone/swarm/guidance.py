"""Guidance (B2): turn assigned sectors into setpoints (lawnmower survey).

Guidance works in the *estimated* frame: it steers by the navigation estimate,
exactly like a real autopilot. If navigation is fooled, the drone physically
flies to the wrong place - which is why navigation integrity matters.
"""

from __future__ import annotations

import math

from swarmnet.contracts import NAV_POSE, NAV_SETPOINT, Mission, PoseEstimate, Sector, Setpoint, Vec3

from ..platform import Bus
from .tasking import Tasking


def lawnmower(sector: Sector, spacing: float, altitude: float) -> list[Vec3]:
    """Lanes along x, stepping north by ``spacing``, alternating direction."""
    pts: list[Vec3] = []
    y = sector.min.y + spacing / 2
    lane = 0
    while y < sector.max.y:
        xs = (sector.min.x + spacing / 4, sector.max.x - spacing / 4)
        if lane % 2:
            xs = xs[::-1]
        pts += [Vec3(xs[0], y, altitude), Vec3(xs[1], y, altitude)]
        y += spacing
        lane += 1
    return pts


MIN_SPEED, MAX_SPEED = 2.0, 20.0  # m/s an operator may set
MIN_ALT, MAX_ALT = 20.0, 150.0  # m above ground an operator may set
MIN_ORBIT_M = 20.0


def _clamp_alt(alt: float | None) -> float | None:
    return None if alt is None else min(max(alt, MIN_ALT), MAX_ALT)


class Guidance:
    def __init__(self, bus: Bus, node_id: int, tasking: Tasking, home: Vec3,
                 speed: float = 12.0, arrive_m: float = 15.0) -> None:
        self.bus, self.node_id, self.tasking = bus, node_id, tasking
        self.home, self.speed, self.arrive_m = home, speed, arrive_m
        self.plan: list[Vec3] = []
        self.index = 0
        self.laps = 0  # completed full passes over all own sectors
        self._planned_for: tuple[str | None, tuple[int, ...]] = (None, ())
        self.target: Vec3 = home
        # Operator overrides: ("rtb",), ("loiter", center, radius, until, alt), ("goto", point, alt)
        # or ("hold", point). The sector plan is paused, not lost, and resumes where it stopped.
        self.override: tuple | None = None
        self.altitude: float | None = None  # operator's altitude for this drone; None: the mission's
        self._position: Vec3 | None = None
        bus.subscribe(NAV_POSE, self._on_pose)

    @property
    def mode(self) -> str:
        if self.override is None:
            return "survey" if self.plan else "idle"
        return {"rtb": "rtb", "loiter": "investigate", "goto": "goto", "hold": "hold"}[self.override[0]]

    def return_to_base(self) -> None:
        self.override = ("rtb",)

    def loiter(self, center: Vec3, radius: float, until: float, alt: float | None = None) -> None:
        self.override = ("loiter", center, max(radius, MIN_ORBIT_M), until, _clamp_alt(alt))

    def goto(self, point: Vec3, alt: float | None = None) -> None:
        """Fly to ``point`` (x, y) and hover there until resumed."""
        self.override = ("goto", point, _clamp_alt(alt))

    def hold(self) -> None:
        """Hover where the drone is now, until resumed."""
        self.override = ("hold", self._position or self.home)

    def set_flight(self, speed: float | None = None, alt: float | None = None) -> None:
        """Operator limits that stay until changed: cruise speed and altitude."""
        if speed is not None:
            self.speed = min(max(speed, MIN_SPEED), MAX_SPEED)
        if alt is not None:
            self.altitude = _clamp_alt(alt)

    def resume(self) -> None:
        self.override = None

    @property
    def progress(self) -> float:
        return self.index / len(self.plan) if self.plan else 0.0

    def _replan(self, mission: Mission | None, own: tuple[int, ...], pos: Vec3) -> None:
        self._planned_for = (mission.mission_id if mission else None, own)
        self.plan, self.index = [], 0
        if mission is None or not own:
            return
        by_id = {s.sector_id: s for s in mission.sectors}
        for sid in own:
            self.plan += lawnmower(by_id[sid], mission.lane_spacing_m, mission.altitude)
        if self.plan:  # start at the nearest point instead of flying back to lane 0
            self.index = min(range(len(self.plan)), key=lambda i: (self.plan[i] - pos).norm_h())

    def _on_pose(self, pose: PoseEstimate) -> None:
        if pose.node_id != self.node_id:
            return  # defence in depth: the bridge already keeps peers' poses off the drone bus
        self.tasking.own_position = self._position = pose.position
        mission, own = self.tasking.mission, self.tasking.own_sectors()
        if (mission.mission_id if mission else None, own) != self._planned_for:
            self._replan(mission, own, pose.position)
        if self.override is not None and self.override[0] == "loiter" and pose.stamp > self.override[3]:
            self.override = None
        cruise_alt = (self.altitude if self.altitude is not None
                      else mission.altitude if mission else self.home.z)
        if self.override is not None:
            kind = self.override[0]
            if kind == "rtb":
                self.target = self.home
            elif kind == "goto":
                p, alt = self.override[1], self.override[2]
                self.target = Vec3(p.x, p.y, alt if alt is not None else cruise_alt)
            elif kind == "hold":
                p = self.override[1]
                self.target = Vec3(p.x, p.y, p.z if p.z > 5.0 else cruise_alt)
            else:
                _, c, r, _until, alt = self.override
                theta = pose.stamp * self.speed / r  # orbit at cruise speed
                self.target = Vec3(c.x + r * math.cos(theta), c.y + r * math.sin(theta),
                                   alt if alt is not None else cruise_alt)
        elif self.plan:
            if (self.plan[self.index] - pose.position).norm_h() < self.arrive_m:
                self.index += 1
                if self.index >= len(self.plan):
                    self.index = 0
                    self.laps += 1
            pt = self.plan[self.index]
            self.target = pt if self.altitude is None else Vec3(pt.x, pt.y, self.altitude)
        else:
            self.target = self.home
        self.bus.publish(NAV_SETPOINT, Setpoint(pose.stamp, self.node_id, self.target, self.speed))
