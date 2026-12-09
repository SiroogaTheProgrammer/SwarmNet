"""Winged airframes for the swarm simulator: fixed-wing and quadplane, built from a fleet model.

Every number comes from the model's own design data (``swarmnet.design``): the drag polar is a
parabola ``CD = CD0 + K CL^2`` fitted to the vortex-lattice + airfoil report, stall from the
report's first-strip CL_max, thrust and electrical power from the propulsion, energy from the
battery. So a design change in ``fleet/`` changes how the aircraft flies here.

**Fixed-wing physics** (point mass in coordinated flight, semi-implicit Euler at 20 ms):

  * heading turns at ``g tan(bank) / V``; bank follows the autopilot with a roll lag;
  * airspeed: ``dV/dt = (T - D) / m - g sin(gamma)``; drag from the polar at the lift the load
    factor (``1 / cos bank``) demands;
  * if that lift needs more than CL_max the wing **stalls**: lift is capped, the aircraft sinks,
    and the event is counted (scenario checks require none);
  * thrust is ``throttle x min(static thrust, thrust power / V)``; electrical power is thrust
    power over propeller and motor efficiency, plus avionics;
  * the ground track is the air path plus wind and gusts (the same gust process as multirotors).

**Autopilot** (fed by the navigation estimate and an airspeed sensor, never by truth):
pursuit (L1-style) lateral guidance toward the setpoint, a speed floor that keeps a margin
above stall even at the maximum bank, throttle from the drag the speed needs plus a PI loop,
and climb from the altitude error within the climb rate the power allows.

**Quadplane**: hovers on its lift rotors (the multirotor model, with hover power from the
design's momentum theory). For legs longer than ``cruise_after_m`` it transitions: the pusher
accelerates while the lift rotors carry whatever lift the wing cannot yet make (no stall during
transition, rotor power for the missing lift). Close to a setpoint that stops moving (hold, go
to, RTB) it transitions back to hover.

Honest limits: no launch or landing (winged drones start airborne at cruise speed), no
sideslip or roll/pitch rotational dynamics beyond first-order lags, constant propeller
efficiency, flat-earth still-air polar plus wind.
"""

from __future__ import annotations

import math
import random
from dataclasses import dataclass

from swarmnet.contracts import Setpoint, Vec3
from swarmnet.design import Model, analyse

from .flight import FlightParams, Multirotor

G = 9.81
RHO = 1.225


@dataclass(frozen=True)
class AirframeData:
    """What the simulator needs from a fleet model, derived once from its design report."""

    codename: str
    revision: int
    type: str  # fixed_wing | flying_wing | quadplane
    mass_kg: float
    s_ref: float
    cd0: float
    k: float
    cl_max: float
    v_stall: float  # 1 g, level
    v_cruise: float  # autopilot cruise / loiter speed, keeps the stall margin at max bank
    v_max: float
    max_climb: float
    static_thrust_n: float
    thrust_power_w: float  # at full throttle
    eta: float  # propeller x motor
    avionics_w: float
    usable_j: float
    max_bank_deg: float = 35.0
    hover_power_w: float = 0.0  # quadplane: electrical, in hover, including avionics
    stall_margin: float = 1.2  # autopilot keeps V >= margin x stall speed at the current bank

    @property
    def can_hover(self) -> bool:
        return self.type == "quadplane"

    @property
    def turn_radius(self) -> float:
        """At cruise speed and the autopilot's maximum bank."""
        return self.v_cruise**2 / (G * math.tan(math.radians(self.max_bank_deg)))

    def v_min(self, bank_deg: float | None = None) -> float:
        bank = math.radians(self.max_bank_deg if bank_deg is None else bank_deg)
        return self.stall_margin * self.v_stall / math.sqrt(math.cos(bank))


def airframe_from_model(model: Model) -> AirframeData:
    if model.type not in ("fixed_wing", "flying_wing", "quadplane"):
        raise ValueError(f"{model.codename}: not a winged model ({model.type})")
    r = analyse(model)
    pts = [(c["cl"], c["cd"]) for c in r["curve"]]
    n = len(pts)
    sx = sum(cl * cl for cl, _ in pts)
    sy = sum(cd for _, cd in pts)
    sxx = sum((cl * cl) ** 2 for cl, _ in pts)
    sxy = sum(cl * cl * cd for cl, cd in pts)
    k = (n * sxy - sx * sy) / (n * sxx - sx * sx)
    cd0 = (sy - k * sx) / n
    p, prop = r["performance"], model.propulsion
    assert prop is not None and model.battery is not None
    eta = prop.prop_efficiency * prop.motor_efficiency
    base = AirframeData(
        codename=model.codename,
        revision=model.revision,
        type=model.type,
        mass_kg=model.mass_kg,
        s_ref=r["geometry"]["s_ref"],
        cd0=cd0,
        k=k,
        cl_max=r["stall"]["cl_max"],
        v_stall=p["v_stall"],
        v_cruise=0.0,
        v_max=p["v_max_level"] or 1.5 * p["v_stall"],
        max_climb=max(0.5, p["climb_mps"]),
        static_thrust_n=prop.static_thrust_n,
        thrust_power_w=prop.max_power_w * eta,
        eta=eta,
        avionics_w=model.avionics_w,
        usable_j=model.battery.wh * model.battery.usable_fraction * 3600,
        hover_power_w=(r["hover"] or {}).get("power_w", 0.0),
    )
    v_cruise = max(p["v_loiter"], base.v_min())
    return AirframeData(**{**base.__dict__, "v_cruise": v_cruise})


def _wrap(a: float) -> float:
    return (a + math.pi) % (2 * math.pi) - math.pi


class FixedWing:
    """Truth state, physics and autopilot of one fixed-wing aircraft (same interface as Multirotor)."""

    airframe_kind = "wing"

    def __init__(
        self,
        node_id: int,
        start: Vec3,
        data: AirframeData,
        wind: Vec3 | None = None,
        gust_sigma: float = 0.0,
        gust_tau: float = 5.0,
        seed: int = 0,
        heading: float = math.pi / 2,
        speed: float | None = None,
        vtol_assist: bool = False,
    ) -> None:
        self.node_id, self.d = node_id, data
        self.pos = start
        self.V = speed if speed is not None else data.v_cruise
        self.psi = heading  # air heading, ENU, counter-clockwise from east
        self.gamma = 0.0
        self.bank = 0.0
        self.throttle = 0.5
        self.wind, self.gust_sigma, self.gust_tau = wind or Vec3(), gust_sigma, gust_tau
        self.gust = Vec3()
        self.rng = random.Random(seed * 31 + node_id)
        self.vel = self._ground_velocity()
        self.accel = Vec3()
        self.alive = True
        self.setpoint: Setpoint | None = None
        self.vtol_assist = vtol_assist  # quadplane transition: lift rotors carry the missing lift
        self.power_w = 0.0
        self.stall_time = 0.0  # seconds spent with the wing stalled
        self.min_margin = math.inf  # lowest airspeed / stall speed at the load factor flown
        self._bank_cmd = self._gamma_cmd = 0.0
        self._throttle_cmd = 0.5
        self._speed_integ = 0.0

    # ------------------------------------------------------------------ views
    @property
    def yaw(self) -> float:
        return self.psi  # the nose (and the gimballed camera) point along the air heading

    @property
    def airspeed(self) -> float:
        return self.V

    def on_setpoint(self, sp: Setpoint) -> None:
        self.setpoint = sp

    def _ground_velocity(self) -> Vec3:
        c = math.cos(self.gamma)
        return Vec3(
            self.V * c * math.cos(self.psi) + self.wind.x + self.gust.x,
            self.V * c * math.sin(self.psi) + self.wind.y + self.gust.y,
            self.V * math.sin(self.gamma),
        )

    def _thrust(self, throttle: float, v: float) -> float:
        return throttle * min(self.d.static_thrust_n, self.d.thrust_power_w / max(v, 1.0))

    def _drag(self, v: float, cl: float) -> float:
        return 0.5 * RHO * v * v * self.d.s_ref * (self.d.cd0 + self.d.k * cl * cl)

    # ------------------------------------------------------------------ autopilot (estimate-driven)
    def _autopilot(self, est: Vec3, est_vel: Vec3) -> None:
        d, sp = self.d, self.setpoint
        target = (
            sp.position
            if sp is not None
            else est + Vec3(math.cos(self.psi) * 200, math.sin(self.psi) * 200, 0)
        )
        rx, ry = target.x - est.x, target.y - est.y
        dist = math.hypot(rx, ry)
        vg = math.hypot(est_vel.x, est_vel.y)
        course = math.atan2(est_vel.y, est_vel.x) if vg > 1.0 else self.psi
        eta = _wrap(math.atan2(ry, rx) - course)
        max_bank = math.radians(d.max_bank_deg)
        if dist < 1.0:
            bank = 0.0
        elif abs(eta) > math.pi / 2:  # target behind: turn toward it as hard as allowed
            bank = math.copysign(max_bank, eta)
        else:
            l1 = min(max(dist, 1.2 * d.turn_radius), 4 * d.turn_radius)
            a_lat = 2 * vg * vg * math.sin(eta) / l1
            bank = max(-max_bank, min(max_bank, math.atan2(a_lat, G)))
        self._bank_cmd = bank
        # speed: the commanded cruise, never below the stall margin at the bank being flown
        v_tgt = min(
            max(sp.speed if sp is not None else d.v_cruise, d.v_min(max(abs(math.degrees(self.bank)), 20.0))),
            0.95 * d.v_max,
        )
        z_err = (target.z - est.z) if sp is not None else 0.0
        climb = max(-2.5, min(0.7 * d.max_climb, 0.5 * z_err))
        self._gamma_cmd = math.asin(max(-0.3, min(0.3, climb / max(self.V, 1.0))))
        n = 1 / math.cos(self.bank)
        cl = n * d.mass_kg * G / (0.5 * RHO * max(v_tgt, 1.0) ** 2 * d.s_ref)
        t_need = self._drag(v_tgt, min(cl, d.cl_max)) + d.mass_kg * G * math.sin(self._gamma_cmd)
        t_full = self._thrust(1.0, v_tgt)
        err = v_tgt - self.V  # pitot airspeed
        self._speed_integ = max(-0.3, min(0.3, self._speed_integ + 0.02 * err))
        self._throttle_cmd = max(0.0, min(1.0, t_need / t_full + 0.15 * err + self._speed_integ))

    def _gust_step(self, dt: float) -> None:
        if self.gust_sigma <= 0:
            return
        a = math.exp(-dt / self.gust_tau)
        b = self.gust_sigma * math.sqrt(1 - a * a)
        g = self.rng.gauss
        self.gust = Vec3(self.gust.x * a + b * g(0, 1), self.gust.y * a + b * g(0, 1), 0.0)

    # ------------------------------------------------------------------ physics
    def step(self, dt: float, estimate: Vec3, est_vel: Vec3 | None = None) -> Vec3:
        if not self.alive:
            return Vec3()
        self._autopilot(estimate, self.vel if est_vel is None else est_vel)
        self._gust_step(dt)
        d = self.d
        n_sub = max(1, round(dt / 0.02))
        h = dt / n_sub
        k_roll, k_pitch, k_thr = 1 - math.exp(-h / 0.3), 1 - math.exp(-h / 0.6), 1 - math.exp(-h / 0.2)
        x, y, z = self.pos.x, self.pos.y, self.pos.z
        energy = 0.0
        start, v0 = self.pos, self.vel
        for _ in range(n_sub):
            self.bank += (self._bank_cmd - self.bank) * k_roll
            self.gamma += (self._gamma_cmd - self.gamma) * k_pitch
            self.throttle += (self._throttle_cmd - self.throttle) * k_thr
            v = max(self.V, 1.0)
            q_s = 0.5 * RHO * v * v * d.s_ref
            n = 1 / math.cos(self.bank)
            cl_need = n * d.mass_kg * G * math.cos(self.gamma) / q_s
            rotor_w = 0.0
            if cl_need > d.cl_max:
                if self.vtol_assist:  # lift rotors make up the difference
                    missing = (cl_need - d.cl_max) / cl_need
                    rotor_w = d.hover_power_w * missing**1.5
                else:  # stalled: lift capped, the flight path bends down
                    self.stall_time += h
                    self.gamma -= G * (1 - d.cl_max / cl_need) / v * h
                cl = d.cl_max
            else:
                cl = cl_need
            if not self.vtol_assist:
                self.min_margin = min(self.min_margin, v / (d.v_stall * math.sqrt(n)))
            thrust = self._thrust(self.throttle, v)
            drag = self._drag(v, cl)
            self.V = max(1.0, self.V + ((thrust - drag) / d.mass_kg - G * math.sin(self.gamma)) * h)
            self.psi = _wrap(self.psi + G * math.tan(self.bank) / v * h)
            self.vel = self._ground_velocity()
            x, y, z = x + self.vel.x * h, y + self.vel.y * h, z + self.vel.z * h
            energy += (thrust * v / d.eta + d.avionics_w + rotor_w) * h
        self.pos = Vec3(x, y, z)
        self.accel = (self.vel - v0) * (1.0 / dt)
        self.power_w = energy / dt
        return self.pos - start

    def drain(self, dt: float, default_endurance_s: float) -> float:
        """Share of the battery used over the last step."""
        del default_endurance_s  # the model's own battery decides
        return self.power_w * dt / self.d.usable_j


class Quadplane:
    """Hover on lift rotors near a stopped setpoint, fly on the wing for long legs."""

    airframe_kind = "quadplane"

    def __init__(
        self,
        node_id: int,
        start: Vec3,
        data: AirframeData,
        wind: Vec3 | None = None,
        gust_sigma: float = 0.0,
        gust_tau: float = 5.0,
        seed: int = 0,
        cruise_after_m: float = 150.0,
        hover_within_m: float = 60.0,
    ) -> None:
        self.node_id, self.d = node_id, data
        self._env = (wind, gust_sigma, gust_tau, seed)
        self.hover_params = FlightParams(
            max_accel=2.5, max_tilt_deg=22.0, thrust_to_weight=1.8, drag_quad=0.02, velocity_tau_s=1.0
        )
        self.rotor = Multirotor(node_id, start, self.hover_params, wind, gust_sigma, gust_tau, seed)
        self.wing: FixedWing | None = None
        self.cruise_after_m, self.hover_within_m = cruise_after_m, hover_within_m
        self.mode = "hover"  # hover | transition | cruise
        self.setpoint: Setpoint | None = None
        self._sp_still_since = 0.0
        self._last_sp: Vec3 | None = None
        self._t = 0.0
        self.alive = True
        self.power_w = 0.0
        self.transitions = 0

    @property
    def active(self):
        return self.wing if self.wing is not None else self.rotor

    @property
    def pos(self) -> Vec3:
        return self.active.pos

    @property
    def vel(self) -> Vec3:
        return self.active.vel

    @property
    def accel(self) -> Vec3:
        return self.active.accel

    @property
    def yaw(self) -> float:
        return self.active.yaw

    @property
    def stall_time(self) -> float:
        return 0.0 if self.wing is None else self.wing.stall_time

    @property
    def min_margin(self) -> float:
        return math.inf if self.wing is None else self.wing.min_margin

    def on_setpoint(self, sp: Setpoint) -> None:
        # "still" = has not drifted 5 m from where it settled (a slowly moving carrot is not still)
        if self._last_sp is None or (sp.position - self._last_sp).norm_h() > 5.0:
            self._sp_still_since = self._t
            self._last_sp = sp.position
        self.setpoint = sp
        self.rotor.on_setpoint(sp)
        if self.wing is not None:
            self.wing.on_setpoint(sp)

    def _switch(self, estimate: Vec3) -> None:
        sp = self.setpoint
        if sp is None:
            return
        dist = (sp.position - estimate).norm_h()
        still = self._t - self._sp_still_since > 3.0
        if self.wing is None and dist > self.cruise_after_m:
            r = self.rotor
            heading = math.atan2(sp.position.y - r.pos.y, sp.position.x - r.pos.x)
            wind, gs, gt, seed = self._env
            self.wing = FixedWing(
                self.node_id,
                r.pos,
                self.d,
                wind,
                gs,
                gt,
                seed,
                heading=heading,
                speed=max(2.0, r.vel.norm_h()),
                vtol_assist=True,
            )
            self.wing.on_setpoint(sp)
            self.mode = "transition"
            self.transitions += 1
        elif self.wing is not None and self.mode == "transition" and self.d.v_min() <= self.wing.V:
            self.wing.vtol_assist = False
            self.mode = "cruise"
        elif self.wing is not None and dist < self.hover_within_m and still:
            w = self.wing
            self.rotor.pos, self.rotor.vel, self.rotor.yaw = w.pos, w.vel, w.yaw
            self.rotor._yaw_cmd = w.yaw
            self.wing = None
            self.mode = "hover"
            self.transitions += 1

    def step(self, dt: float, estimate: Vec3, est_vel: Vec3 | None = None) -> Vec3:
        if not self.alive:
            return Vec3()
        self._t += dt
        self._switch(estimate)
        delta = self.active.step(dt, estimate, est_vel)
        if self.wing is None:
            self.power_w = self.d.hover_power_w * self.rotor.power_ratio
        else:
            self.power_w = self.wing.power_w
        return delta

    def drain(self, dt: float, default_endurance_s: float) -> float:
        del default_endurance_s
        return self.power_w * dt / self.d.usable_j
