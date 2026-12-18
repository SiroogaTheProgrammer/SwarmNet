"""Multirotor flight model and cascaded autopilot (ground truth for the swarm sim).

Replaces the earlier point mass. The airframe can only push along its own thrust
axis, so to accelerate sideways it must first tilt, and tilting takes time:

  * **Motors**: total thrust follows the command with a first-order lag
    (``motor_tau_s``), limited to ``thrust_to_weight`` x weight.
  * **Attitude**: the thrust axis is described by two tilt angles (toward east,
    toward north). An attitude loop turns tilt error into a rate command (limited
    to ``max_tilt_rate``), and the body rate follows it with a lag
    (``rate_tau_s``, the airframe's inertia plus the rate controller). Yaw is a
    separate, rate-limited loop; the nose follows the flight direction.
  * **Aerodynamics**: linear + quadratic drag on the *airspeed* (velocity relative
    to steady wind plus Ornstein-Uhlenbeck gusts).
  * **Autopilot** (PX4-style cascade, fed by the *navigation estimate*, never by
    truth): position -> velocity setpoint (braking curve) -> PI velocity loop ->
    acceleration -> thrust vector -> tilt + collective thrust. The integrator
    learns the wind. Altitude is held the same way on the vertical axis.
  * **Energy**: electrical power grows with thrust^1.5 (momentum theory), so
    fast flight and fighting wind drain the battery faster than hovering.

Integration: semi-implicit Euler at ``substep_s`` (default 20 ms) inside each
simulation step; lags use exact exponential factors so they are stable at any
step size. Plain floats in the inner loop keep it cheap.

Honest limits: rigid body without explicit inertia tensor or individual rotors
(rotor failure, ground effect and blade flapping are not modelled), and the
autopilot runs at the simulation rate (10 Hz) rather than PX4's 50-250 Hz.
"""

from __future__ import annotations

import math
import random
from dataclasses import dataclass, fields

from swarmnet.contracts import Setpoint, Vec3

G = 9.81


@dataclass(frozen=True)
class FlightParams:
    thrust_to_weight: float = 2.2
    max_tilt_deg: float = 35.0
    motor_tau_s: float = 0.04
    rate_tau_s: float = 0.06
    tilt_gain: float = 6.0  # attitude P gain [1/s]
    max_tilt_rate: float = 3.0  # [rad/s]
    max_yaw_rate: float = 1.0  # [rad/s]
    drag_lin: float = 0.15  # [1/s]
    drag_quad: float = 0.01  # [1/m]
    max_accel: float = 4.0  # autopilot's horizontal acceleration limit [m/s^2]
    velocity_tau_s: float = 0.8  # velocity loop time constant (Kp = 1 / tau)
    velocity_ki: float = 0.4  # velocity loop integral gain [1/s^2]
    position_gain: float = 1.0  # [1/s]
    max_climb: float = 3.0  # [m/s]
    altitude_gain: float = 1.0  # [1/s]
    substep_s: float = 0.02

    @classmethod
    def from_dict(cls, data: dict) -> FlightParams:
        allowed = {f.name for f in fields(cls)}
        unknown = set(data) - allowed
        if unknown:
            raise ValueError(f"unknown flight parameters {sorted(unknown)}")
        return cls(**data)


class Multirotor:
    """One airframe: truth state, physics and its autopilot."""

    airframe_kind = "multirotor"
    stall_time = 0.0  # a multirotor cannot stall; winged airframes count it
    min_margin = math.inf

    def __init__(
        self,
        node_id: int,
        start: Vec3,
        params: FlightParams | None = None,
        wind: Vec3 | None = None,
        gust_sigma: float = 0.0,
        gust_tau: float = 5.0,
        seed: int = 0,
    ) -> None:
        self.node_id = node_id
        self.p = params or FlightParams()
        self.pos = start
        self.vel = Vec3()
        self.accel = Vec3()  # true acceleration over the last step, gravity removed (what an IMU senses)
        self.alive = True
        self.setpoint: Setpoint | None = None
        self.wind, self.gust_sigma, self.gust_tau = wind or Vec3(), gust_sigma, gust_tau
        self.gust = Vec3()
        self.rng = random.Random(seed * 31 + node_id)
        self.tilt_x = self.tilt_y = 0.0  # thrust-axis tilt toward east / north [rad]
        self.rate_x = self.rate_y = 0.0
        self.yaw = math.pi / 2  # ENU heading, counter-clockwise from east; starts facing north
        self._yaw_cmd = self.yaw
        self.thrust = G  # specific thrust [m/s^2]: starts hovering
        self.power_ratio = 1.0  # electrical power / hover power
        self._integ = [0.0, 0.0, 0.0]  # velocity-loop integrator (learns wind and drag)
        self._cmd = (0.0, 0.0, G)  # current specific-force command (thrust vector) [m/s^2]

    # ------------------------------------------------------------------ views
    @property
    def tilt_deg(self) -> float:
        return math.degrees(math.atan(math.hypot(math.tan(self.tilt_x), math.tan(self.tilt_y))))

    def on_setpoint(self, sp: Setpoint) -> None:
        self.setpoint = sp

    def drain(self, dt: float, endurance_s: float) -> float:
        """Share of the battery used over the last step (the scenario's hover endurance)."""
        return self.power_ratio * dt / endurance_s

    # ------------------------------------------------------------------ autopilot (estimate-driven)
    def _autopilot(self, dt: float, est: Vec3, est_vel: Vec3) -> None:
        p = self.p
        sp = self.setpoint
        if sp is not None:
            to = Vec3(sp.position.x - est.x, sp.position.y - est.y, 0.0)
            d = to.norm_h()
            # braking curve far out, linear near the point (the square root alone has infinite gain at 0)
            speed = min(sp.speed, math.sqrt(2 * p.max_accel * 0.6 * d), p.position_gain * d)
            vx, vy = (to.x * speed / d, to.y * speed / d) if d > 1e-6 else (0.0, 0.0)
            vz = max(-p.max_climb, min(p.max_climb, p.altitude_gain * (sp.position.z - est.z)))
        else:
            vx = vy = vz = 0.0
        kp = 1.0 / p.velocity_tau_s
        err = (vx - est_vel.x, vy - est_vel.y, vz - est_vel.z)
        a = [kp * e + i for e, i in zip(err, self._integ, strict=True)]
        ah = math.hypot(a[0], a[1])
        tilt_lim = (G + a[2]) * math.tan(math.radians(p.max_tilt_deg))
        lim = min(p.max_accel, tilt_lim)
        saturated = ah > lim
        if saturated:
            a[0], a[1] = a[0] * lim / ah, a[1] * lim / ah
        a[2] = max(-0.6 * G, min(a[2], (p.thrust_to_weight - 1.0) * G * 0.8))
        if not saturated:  # anti-windup: integrate only while the command is achievable
            for k in range(3):
                self._integ[k] = max(-3.0, min(3.0, self._integ[k] + p.velocity_ki * err[k] * dt))
        self._cmd = (a[0], a[1], a[2] + G)
        speed_h = math.hypot(est_vel.x, est_vel.y)
        if speed_h > 2.0:  # nose (and camera) follow the flight direction; hold heading when slow
            self._yaw_cmd = math.atan2(est_vel.y, est_vel.x)

    def _gust_step(self, dt: float) -> None:
        if self.gust_sigma <= 0:
            return
        a = math.exp(-dt / self.gust_tau)
        b = self.gust_sigma * math.sqrt(1 - a * a)
        g = self.rng.gauss
        self.gust = Vec3(self.gust.x * a + b * g(0, 1), self.gust.y * a + b * g(0, 1), 0.0)

    # ------------------------------------------------------------------ physics
    def step(self, dt: float, estimate: Vec3, est_vel: Vec3 | None = None) -> Vec3:
        """Advance one simulation step; returns the true displacement."""
        if not self.alive:
            return Vec3()
        self._autopilot(dt, estimate, self.vel if est_vel is None else est_vel)
        self._gust_step(dt)
        p = self.p
        fx, fy, fz = self._cmd
        fz = max(fz, 0.1)
        tx_cmd, ty_cmd = math.atan(fx / fz), math.atan(fy / fz)
        t_cmd = min(math.sqrt(fx * fx + fy * fy + fz * fz), p.thrust_to_weight * G)
        wx, wy = self.wind.x + self.gust.x, self.wind.y + self.gust.y
        n = max(1, round(dt / p.substep_s))
        h = dt / n
        k_motor = 1 - math.exp(-h / p.motor_tau_s)
        k_rate = 1 - math.exp(-h / p.rate_tau_s)
        x, y, z = self.pos.x, self.pos.y, self.pos.z
        vx, vy, vz = self.vel.x, self.vel.y, self.vel.z
        tx, ty, rx, ry, thrust = self.tilt_x, self.tilt_y, self.rate_x, self.rate_y, self.thrust
        mr = p.max_tilt_rate
        power = 0.0
        for _ in range(n):
            thrust += (t_cmd - thrust) * k_motor
            rcx = max(-mr, min(mr, p.tilt_gain * (tx_cmd - tx)))
            rcy = max(-mr, min(mr, p.tilt_gain * (ty_cmd - ty)))
            rx += (rcx - rx) * k_rate
            ry += (rcy - ry) * k_rate
            tx += rx * h
            ty += ry * h
            bx, by = math.tan(tx), math.tan(ty)
            inv = 1.0 / math.sqrt(bx * bx + by * by + 1.0)
            ux, uy, uz = vx - wx, vy - wy, vz
            drag = p.drag_lin + p.drag_quad * math.sqrt(ux * ux + uy * uy + uz * uz)
            ax = thrust * bx * inv - drag * ux
            ay = thrust * by * inv - drag * uy
            az = thrust * inv - G - drag * uz
            vx += ax * h
            vy += ay * h
            vz += az * h
            x += vx * h
            y += vy * h
            z += vz * h
            power += (thrust / G) ** 1.5
        dyaw = (self._yaw_cmd - self.yaw + math.pi) % (2 * math.pi) - math.pi
        self.yaw += max(-p.max_yaw_rate * dt, min(p.max_yaw_rate * dt, dyaw))
        start, v0 = self.pos, self.vel
        self.pos, self.vel = Vec3(x, y, z), Vec3(vx, vy, vz)
        self.accel = (self.vel - v0) * (1.0 / dt)
        self.tilt_x, self.tilt_y, self.rate_x, self.rate_y, self.thrust = tx, ty, rx, ry, thrust
        self.power_ratio = power / n
        return self.pos - start
