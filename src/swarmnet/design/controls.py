"""Control-surface effectiveness from the vortex lattice: elevator, aileron, rudder and flap.

A plain flap of chord fraction ``cf`` deflected by ``delta`` changes a thin section's effective
angle of attack by ``tau * delta``. Thin-airfoil theory gives

    tau = 1 - (theta_f - sin theta_f) / pi,   theta_f = arccos(2 cf - 1)

(Anderson, *Fundamentals of Aerodynamics*, 4.8). Real hinged surfaces lose some of that to the
gap and the boundary layer; ``HINGE_LOSS`` takes the usual 15 % off for small deflections.

In the lattice a deflection tilts the normal of every panel in the control's spanwise extent by
``tau * delta``. The geometry stays flat, as for incidence and twist, so only the right-hand
side of the no-flow condition changes. For a normal ``n = cos(t) n0 + sin(t) x`` the change is
``dn/dt = chord direction``, so a deflection adds ``-(V . chord) * tau * delta`` to each affected
panel's right-hand side. One extra solve with the already factorised influence matrix gives the
circulation it adds, and the forces follow from the same near-field sum as ``vlm.coefficients``.

Fleet TOML names the controls a surface carries (``controls = ["aileron", "flap"]``). Where each
sits along the span and how deep it is comes from ``LAYOUT`` (typical small-UAV proportions).

**Sign conventions** (chosen so a positive command does the "obvious" thing):

* elevator ``de > 0``: trailing edge down, so more tail lift: **nose down** (Cm_de < 0);
* aileron ``da > 0``: right aileron up, left down: **roll right** (Cl_da > 0);
* rudder ``dr > 0``: trailing edge left: **nose left** (Cn_dr < 0);
* flap ``df > 0``: both trailing edges down: more lift.

Elevons are elevator + aileron, ruddervators (V-tail) elevator + rudder, mixed as on the
aircraft: each half moves by the sum or difference of the two commands.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

from . import vlm
from .model import Model

HINGE_LOSS = 0.85  # fraction of ideal thin-airfoil flap effectiveness kept (gap, boundary layer)
CHANNELS = ("elevator", "aileron", "rudder", "flap")


@dataclass(frozen=True)
class Layout:
    station0: float  # spanwise start, fraction of the semi-span (0 root)
    station1: float  # spanwise end
    chord_fraction: float  # control chord / local chord


LAYOUT: dict[str, Layout] = {
    "aileron": Layout(0.55, 0.95, 0.25),
    "flap": Layout(0.08, 0.55, 0.25),
    "elevator": Layout(0.0, 1.0, 0.35),
    "rudder": Layout(0.0, 0.95, 0.35),
    "elevon": Layout(0.25, 0.95, 0.20),
    "ruddervator": Layout(0.0, 1.0, 0.35),
}


def effectiveness(chord_fraction: float) -> float:
    """Ideal flap effectiveness d(alpha_eff)/d(delta) of a thin section (0..1)."""
    cf = min(1.0, max(0.0, chord_fraction))
    theta = math.acos(2.0 * cf - 1.0)
    return 1.0 - (theta - math.sin(theta)) / math.pi


def flap_moment(chord_fraction: float) -> float:
    """Thin-airfoil pitching moment of a flap about the quarter chord, per radian of
    deflection (Glauert): ``-sin(th) (1 - cos(th)) / 2`` with ``cos(th) = 2 E - 1``. The
    lattice tilts the whole strip for a control (lift as from an incidence change, centred at
    the quarter chord), so this is the moment it leaves out: the flap's aft-loaded pressure."""
    cf = min(1.0, max(0.0, chord_fraction))
    theta = math.acos(2.0 * cf - 1.0)
    return -0.5 * math.sin(theta) * (1.0 - math.cos(theta))


def strip_moments(model: Model, lat: vlm.Lattice, channel: str) -> list[float]:
    """Section pitching moment about the quarter chord of every strip, per radian of channel
    command (``flap_moment`` with the hinge loss), for what the lattice's tilt leaves out."""
    by_name = {s.name: s for s in model.surfaces}
    out = [0.0] * len(lat.strips)
    for k, st in enumerate(lat.strips):
        surf = by_name.get(st.surface)
        if surf is None:
            continue
        for control in surf.controls:
            lay = LAYOUT.get(control)
            if lay is None or not (lay.station0 <= st.station <= lay.station1):
                continue
            out[k] += (
                _strip_gain(control, channel, st.side, st.vertical)
                * flap_moment(lay.chord_fraction)
                * HINGE_LOSS
            )
    return out


def _strip_gain(control: str, channel: str, side: int, vertical: bool) -> float:
    """How far one strip turns, per unit channel command, in panel-normal angle (before tau).
    Positive turns the normal toward the chord direction: more lift on a horizontal surface,
    a push to the left on a fin whose spanwise direction is up."""
    if control == "elevator":
        return 1.0 if channel == "elevator" else 0.0
    if control == "flap":
        return 1.0 if channel == "flap" else 0.0
    if control == "aileron":
        return -float(side) if channel == "aileron" else 0.0  # right side up for da > 0
    if control == "rudder":
        return -1.0 if channel == "rudder" else 0.0  # sign fixed by the fin's normal (see tests)
    if control == "elevon":
        return {"elevator": 1.0, "aileron": -float(side)}.get(channel, 0.0)
    if control == "ruddervator":
        # V-tail: both halves down for elevator; differential for rudder. Each half's lift
        # leans inboard, so for the tail to swing right (nose left) the left half lifts more
        # and the right half less (sign pinned by test_v_tail_ruddervators_...)
        return {"elevator": 1.0, "rudder": -float(side)}.get(channel, 0.0)
    return 0.0


def deflection_angles(model: Model, lat: vlm.Lattice, channel: str) -> list[float]:
    """Normal tilt of every panel, radians per radian of channel command."""
    by_name = {s.name: s for s in model.surfaces}
    out = [0.0] * len(lat.panels)
    for st in lat.strips:
        surf = by_name.get(st.surface)
        if surf is None:
            continue
        for control in surf.controls:
            lay = LAYOUT.get(control)
            if lay is None or not (lay.station0 <= st.station <= lay.station1):
                continue
            g = _strip_gain(control, channel, st.side, st.vertical)
            if g == 0.0:
                continue
            tau = effectiveness(lay.chord_fraction) * HINGE_LOSS
            for i in st.panels:
                out[i] += g * tau
    return out


def _chord_dir(pan: vlm.Panel) -> vlm.Vec:
    sdir = vlm._unit(vlm._sub(pan.b, pan.a))
    return vlm._cross(sdir, pan.n)


def _forces(lat: vlm.Lattice, v: vlm.Vec, gamma: list[float], ref: vlm.Vec) -> tuple[float, ...]:
    """(fx, fy, fz, mx, my, mz) at unit speed and density, the near-field sum of vlm."""
    fx = fy = fz = mx = my = mz = 0.0
    for i, pan in enumerate(lat.panels):
        u = vlm._induced(lat.w_mid[i], gamma)
        f = vlm._mul(vlm._cross(vlm._add(v, u), vlm._sub(pan.b, pan.a)), gamma[i])
        m = vlm._cross(vlm._sub(vlm._mul(vlm._add(pan.a, pan.b), 0.5), ref), f)
        fx, fy, fz = fx + f[0], fy + f[1], fz + f[2]
        mx, my, mz = mx + m[0], my + m[1], mz + m[2]
    return fx, fy, fz, mx, my, mz


def _coeffs(lat: vlm.Lattice, alpha_deg: float, gamma: list[float], ref: vlm.Vec) -> dict[str, float]:
    v = vlm.freestream(alpha_deg, 0.0)
    fx, fy, fz, mx, my, mz = _forces(lat, v, gamma, ref)
    q_s = 0.5 * lat.s_ref
    a = math.radians(alpha_deg)
    return {
        "cl": (-math.sin(a) * fx + math.cos(a) * fz) / q_s,
        "cdi": vlm.induced_drag(lat, gamma) / q_s,
        "cy": fy / q_s,
        "cm": my / (q_s * lat.c_ref),
        "croll": -mx / (q_s * lat.b_ref),
        "cn": -mz / (q_s * lat.b_ref),
    }


def derivatives(
    model: Model, lat: vlm.Lattice, alpha_deg: float, ref: vlm.Vec
) -> dict[str, dict[str, float]]:
    """Control derivatives per radian of each channel the aircraft has, at ``alpha_deg``.

    ``{"elevator": {"cl": .., "cdi": .., "cy": .., "cm": .., "croll": .., "cn": ..}, ...}``;
    a channel with no surface is left out. Central difference over +-2 degrees, so the
    induced-drag entry is the slope there (about zero for a symmetric control at trim).
    """
    v = vlm.freestream(alpha_deg, 0.0)
    gamma0 = vlm.circulation(lat, v)
    eps = math.radians(2.0)
    out: dict[str, dict[str, float]] = {}
    for channel in CHANNELS:
        dtheta = deflection_angles(model, lat, channel)
        if not any(dtheta):
            continue
        rhs = [-vlm._dot(v, _chord_dir(pan)) * d for pan, d in zip(lat.panels, dtheta, strict=True)]
        dgamma = vlm._lu_solve(lat.lu, lat.piv, rhs)
        plus = _coeffs(lat, alpha_deg, [g + eps * d for g, d in zip(gamma0, dgamma, strict=True)], ref)
        minus = _coeffs(lat, alpha_deg, [g - eps * d for g, d in zip(gamma0, dgamma, strict=True)], ref)
        out[channel] = {k: (plus[k] - minus[k]) / (2 * eps) for k in plus}
    return out
