"""Fly one SwarmNet drone through the PX4 bridge.

    python -m swarmnet.sim.px4_run --fake                 # built-in PX4 stand-in, faster than real time
    python -m swarmnet.sim.px4_run --listen 0.0.0.0:14540 # real PX4 SITL (see docs/PX4.md), real time

The drone runs its full backbone (navigation, membership, tasking, guidance) and
surveys a small sector. Setpoints go to PX4 in offboard mode; PX4's IMU, GPS
and local position come back as sensor topics.
"""

from __future__ import annotations

import argparse
import math
import sys
import time
from dataclasses import dataclass, field

from swarmnet.backbone.drivers.px4 import Px4Bridge, UdpLink
from swarmnet.backbone.navigation import NavConfig
from swarmnet.backbone.node import DroneConfig, DroneNode
from swarmnet.backbone.platform import SimClock, WallClock
from swarmnet.contracts import MISSION, Mission, Sector, Vec3

# PX4 parameters for unattended SITL: no RC transmitter, no ground station link.
SITL_PARAMS = {"COM_RCL_EXCEPT": 4, "NAV_DLL_ACT": 0, "NAV_RCL_ACT": 0, "COM_RC_IN_MODE": 4}


class _NoRadio:
    def bind(self, *_a) -> None: ...
    def send(self, _env) -> None: ...
    def reachable(self, *_a) -> bool: return False


@dataclass
class Px4RunResult:
    connected: bool = False
    armed: bool = False
    offboard: bool = False
    max_altitude: float = 0.0
    waypoints_reached: int = 0
    nav_errors: list[float] = field(default_factory=list)  # estimate vs PX4 (or truth for the fake)
    texts: list[str] = field(default_factory=list)


def _mission(alt: float) -> Mission:
    return Mission(0.0, 0, "px4-demo", (Sector(1, Vec3(20, 20, 0), Vec3(180, 140, 0)),), alt, 40.0)


def run(duration: float, fake: bool, listen: tuple[str, int], altitude: float = 25.0,
        realtime: bool | None = None, verbose: bool = False) -> Px4RunResult:
    realtime = (not fake) if realtime is None else realtime
    clock = WallClock() if realtime else SimClock()
    nav = NavConfig(initial_position=Vec3(0, 0, 0), initial_sigma=2.0)
    node = DroneNode(DroneConfig(1, home=Vec3(0, 0, altitude), speed=8.0, nav=nav), clock, _NoRadio())
    node.guidance.arrive_m = 6.0
    link = UdpLink(listen=listen)
    bridge = Px4Bridge(node.bus, clock, 1, link, Vec3(0, 0, 0), params=None if fake else SITL_PARAMS)
    px4 = None
    if fake:
        from .px4_endpoint import FakePx4
        px4 = FakePx4(link.address, seed=3)
    res = Px4RunResult()
    t0, dt, last_tick, last_print = clock.now(), 0.02, -1.0, -10.0
    mission_sent = False
    try:
        while clock.now() - t0 < duration:
            if px4 is not None:
                px4.step(dt)
            if isinstance(clock, SimClock):
                clock.advance(dt)
            else:
                time.sleep(dt)
            bridge.step()
            now = clock.now()
            if bridge.status.connected and not mission_sent:
                node.bus.publish(MISSION, _mission(altitude))
                mission_sent = True
            if now - last_tick >= 0.1:
                last_tick = now
                node.tick(now)
            truth = px4.drone.pos if px4 is not None else bridge.position
            if truth is not None and bridge.status.armed:
                res.max_altitude = max(res.max_altitude, truth.z)
                if truth.z > 5:
                    res.nav_errors.append(math.dist((node.nav.pos.x, node.nav.pos.y), (truth.x, truth.y)))
            if verbose and now - last_print >= 2.0:
                last_print = now
                s = bridge.status
                print(f"t={now - t0:6.1f}s conn={s.connected} offboard={s.offboard} armed={s.armed} "
                      f"pos={truth} wp={node.guidance.index}/{len(node.guidance.plan)}", flush=True)
    finally:
        res.connected, res.armed, res.offboard = (bridge.status.connected, bridge.status.armed,
                                                  bridge.status.offboard)
        res.waypoints_reached = node.guidance.index + node.guidance.laps * len(node.guidance.plan)
        res.texts = list(bridge.status.texts)
        node.shutdown()
        link.close()
        if px4 is not None:
            px4.close()
    return res


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(prog="swarmnet-px4", description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--fake", action="store_true", help="use the built-in PX4 stand-in")
    ap.add_argument("--listen", default="127.0.0.1:14540", help="local UDP address PX4 sends MAVLink to")
    ap.add_argument("--duration", type=float, default=120.0)
    ap.add_argument("--altitude", type=float, default=25.0)
    args = ap.parse_args(argv)
    host, _, port = args.listen.rpartition(":")
    r = run(args.duration, args.fake, (host or "127.0.0.1", int(port)), args.altitude, verbose=True)
    p50 = sorted(r.nav_errors)[len(r.nav_errors) // 2] if r.nav_errors else float("nan")
    print(f"connected={r.connected} offboard={r.offboard} armed={r.armed} max_alt={r.max_altitude:.1f} m "
          f"waypoints={r.waypoints_reached} nav error p50={p50:.2f} m")
    for t in r.texts[-10:]:
        print("PX4:", t)
    return 0 if r.armed and r.waypoints_reached >= 3 else 1


if __name__ == "__main__":
    sys.exit(main())
