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
        # Operator overrides: ("rtb",) or ("loiter", center, radius, until). The sector plan is
        # paused, not lost, and resumes where it stopped.
        self.override: tuple | None = None
        bus.subscribe(NAV_POSE, self._on_pose)

    @property
    def mode(self) -> str:
        if self.override is None:
            return "survey" if self.plan else "idle"
        return "rtb" if self.override[0] == "rtb" else "investigate"

    def return_to_base(self) -> None:
        self.override = ("rtb",)

    def loiter(self, center: Vec3, radius: float, until: float) -> None:
        self.override = ("loiter", center, radius, until)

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
        self.tasking.own_position = pose.position
        mission, own = self.tasking.mission, self.tasking.own_sectors()
        if (mission.mission_id if mission else None, own) != self._planned_for:
            self._replan(mission, own, pose.position)
        if self.override is not None and self.override[0] == "loiter" and pose.stamp > self.override[3]:
            self.override = None
        if self.override is not None:
            if self.override[0] == "rtb":
                self.target = self.home
            else:
                _, c, r, _until = self.override
                theta = pose.stamp * self.speed / r  # orbit at cruise speed
                alt = mission.altitude if mission else self.home.z
                self.target = Vec3(c.x + r * math.cos(theta), c.y + r * math.sin(theta), alt)
        elif self.plan:
            if (self.plan[self.index] - pose.position).norm_h() < self.arrive_m:
                self.index += 1
                if self.index >= len(self.plan):
                    self.index = 0
                    self.laps += 1
            self.target = self.plan[self.index]
        else:
            self.target = self.home
        self.bus.publish(NAV_SETPOINT, Setpoint(pose.stamp, self.node_id, self.target, self.speed))
