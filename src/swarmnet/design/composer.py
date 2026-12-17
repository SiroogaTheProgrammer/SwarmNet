"""Parametric complex-aircraft composer for SwarmNet (local LM & CLI builder).

Pure standard library (design -> contracts rule). Composes 10 distinct multi-surface aircraft
architectures (conventional, v_tail, t_tail, twin_boom, canard, tandem_wing, biplane,
flying_wing, delta, quadplane), sizes structure/propulsion/battery masses from physics, solves
the aerodynamic neutral point via VLM, automatically places the battery (and tail/wing trim) to
hit the target static margin, verifies 6-DoF flight dynamics and fleet checks, and emits a clean
`fleet/models/<CODE>/rev-NNN.toml` file ready for 3D CAD and BalanceBench.

CLI:
    python -m swarmnet.design.composer --config v_tail --span 1.8 --payload 0.5 --code VTL --json
"""

from __future__ import annotations

import argparse
import dataclasses
import datetime
import json
import math
import re
import sys
from dataclasses import dataclass
from pathlib import Path

from . import airfoils, balance, checks, geometry, model, performance
from .synth import dynamics

CONFIGS: tuple[str, ...] = (
    "conventional",
    "v_tail",
    "t_tail",
    "twin_boom",
    "canard",
    "tandem_wing",
    "biplane",
    "flying_wing",
    "delta",
    "quadplane",
)
ARCHITECTURES: tuple[str, ...] = CONFIGS

# Effective areal structure mass (kg/m^2 of wing area) and spar factor by construction material.
_MAT_AREAL: dict[str, float] = {"foam": 0.42, "printed": 0.78, "composite": 0.52}
_MAT_SPAR: dict[str, float] = {"foam": 0.045, "printed": 0.055, "composite": 0.032}
_CODENAME_RE = re.compile(r"^[A-Z][A-Z0-9]{1,7}$")


@dataclass(frozen=True)
class AircraftSpec:
    config: str = "conventional"
    codename: str = "CMP"
    name: str = ""
    span_m: float = 1.6
    aspect_ratio: float | None = None
    taper: float | None = None
    sweep_deg: float | None = None
    dihedral_deg: float | None = None
    twist_deg: float | None = None
    airfoil: str = ""
    payload_kg: float = 0.4
    battery_wh: float = 90.0
    material: str = "printed"
    target_margin: float = 0.10
    alt_m: float = 0.0


def _default_params(spec: AircraftSpec) -> dict:
    cfg = spec.config
    if cfg == "flying_wing":
        return {"ar": 7.5, "taper": 0.50, "sweep": 24.0, "dihedral": 0.0, "twist": -4.5, "foil": "mh60"}
    if cfg == "delta":
        return {"ar": 3.4, "taper": 0.20, "sweep": 42.0, "dihedral": 0.0, "twist": -3.5, "foil": "mh60"}
    if cfg == "canard":
        return {"ar": 8.5, "taper": 0.60, "sweep": 14.0, "dihedral": 2.0, "twist": -2.0, "foil": "naca2412"}
    if cfg == "tandem_wing":
        return {"ar": 9.0, "taper": 0.70, "sweep": 4.0, "dihedral": 2.0, "twist": -1.5, "foil": "naca2412"}
    if cfg == "biplane":
        return {"ar": 7.0, "taper": 0.85, "sweep": 0.0, "dihedral": 2.5, "twist": -1.0, "foil": "naca4412"}
    if cfg == "quadplane":
        return {"ar": 8.2, "taper": 0.68, "sweep": 0.0, "dihedral": 2.0, "twist": -2.0, "foil": "naca4412"}
    if cfg == "v_tail":
        return {"ar": 10.0, "taper": 0.62, "sweep": 4.0, "dihedral": 3.0, "twist": -2.0, "foil": "sd7037"}
    if cfg == "t_tail":
        return {"ar": 10.5, "taper": 0.60, "sweep": 3.0, "dihedral": 2.5, "twist": -2.0, "foil": "sd7037"}
    if cfg == "twin_boom":
        return {"ar": 9.0, "taper": 0.72, "sweep": 0.0, "dihedral": 2.0, "twist": -2.0, "foil": "naca4412"}
    return {"ar": 9.0, "taper": 0.65, "sweep": 2.0, "dihedral": 2.5, "twist": -2.0, "foil": "naca4412"}


def _build_initial_model(spec: AircraftSpec) -> model.Model:
    if spec.config not in CONFIGS:
        raise ValueError(f"unknown config {spec.config!r}; expected one of {', '.join(CONFIGS)}")
    code = spec.codename.strip().upper()
    if not _CODENAME_RE.match(code):
        raise ValueError(f"invalid codename {code!r}: must be 2-8 uppercase letters/digits starting with A-Z")
    if spec.material not in _MAT_AREAL:
        raise ValueError(f"unknown material {spec.material!r}; choose printed, foam or composite")
    if not (0.5 <= spec.span_m <= 8.0):
        raise ValueError(f"span_m={spec.span_m} out of supported range [0.5, 8.0]")
    if not (0.0 <= spec.payload_kg <= 25.0):
        raise ValueError(f"payload_kg={spec.payload_kg} out of supported range [0.0, 25.0]")
    if not (10.0 <= spec.battery_wh <= 2000.0):
        raise ValueError(f"battery_wh={spec.battery_wh} out of supported range [10, 2000]")

    d = _default_params(spec)
    ar = spec.aspect_ratio if spec.aspect_ratio is not None else d["ar"]
    taper = spec.taper if spec.taper is not None else d["taper"]
    sweep = spec.sweep_deg if spec.sweep_deg is not None else d["sweep"]
    dihedral = spec.dihedral_deg if spec.dihedral_deg is not None else d["dihedral"]
    twist = spec.twist_deg if spec.twist_deg is not None else d["twist"]
    foil = (spec.airfoil or d["foil"]).strip().lower()
    if foil not in airfoils.AIRFOILS:
        raise ValueError(f"unknown airfoil {foil!r}; choose from {', '.join(sorted(airfoils.AIRFOILS))}")

    b = spec.span_m
    s_wing = (b * b) / ar
    c_mean = s_wing / b
    c_root = 2.0 * c_mean / (1.0 + taper)
    c_tip = c_root * taper
    cfg = spec.config

    surfaces: list[model.Surface] = []
    fuselage: model.Fuselage | None = None
    lift_rotors: model.LiftRotors | None = None
    model_type = "fixed_wing"

    if cfg == "flying_wing":
        model_type = "flying_wing"
        wing_x = 0.0
        wing = model.Surface(
            name="wing",
            role="wing",
            x=wing_x,
            span=b,
            root_chord=c_root,
            tip_chord=c_tip,
            sweep_deg=sweep,
            dihedral_deg=dihedral,
            twist_deg=twist,
            incidence_deg=1.5,
            airfoil=foil,
            controls=("elevon",),
        )
        tip_le = wing_x + (b * 0.5) * math.tan(math.radians(sweep))
        wlet_h = max(0.08, 0.11 * b)
        winglets = model.Surface(
            name="winglets",
            role="fin",
            x=tip_le + 0.10 * c_tip,
            y=b * 0.5,
            span=wlet_h,
            root_chord=max(0.06, 0.90 * c_tip),
            tip_chord=max(0.04, 0.52 * c_tip),
            sweep_deg=26.0,
            vertical=True,
            mirror=True,
            airfoil="naca0009",
        )
        surfaces = [wing, winglets]
        fuselage = model.Fuselage(
            length=max(0.56, 1.85 * c_root),
            width=max(0.105, 0.068 * b),
            x=-0.16,
        )

    elif cfg == "delta":
        model_type = "flying_wing"
        wing_x = 0.0
        wing = model.Surface(
            name="delta_wing",
            role="wing",
            x=wing_x,
            span=b,
            root_chord=c_root,
            tip_chord=c_tip,
            sweep_deg=sweep,
            dihedral_deg=dihedral,
            twist_deg=twist,
            incidence_deg=1.5,
            airfoil=foil,
            controls=("elevon",),
        )
        fin = model.Surface(
            name="fin",
            role="fin",
            x=wing_x + 0.52 * c_root,
            span=max(0.11, 0.16 * b),
            root_chord=max(0.10, 0.45 * c_root),
            tip_chord=max(0.05, 0.22 * c_root),
            sweep_deg=34.0,
            vertical=True,
            mirror=False,
            airfoil="naca0009",
            controls=("rudder",),
        )
        surfaces = [wing, fin]
        fuselage = model.Fuselage(
            length=max(0.68, 1.25 * c_root),
            width=max(0.105, 0.075 * b),
            x=-0.16,
        )

    elif cfg == "canard":
        wing_x = 0.46 * b
        wing = model.Surface(
            name="wing",
            role="wing",
            x=wing_x,
            span=b,
            root_chord=c_root,
            tip_chord=c_tip,
            sweep_deg=sweep,
            dihedral_deg=dihedral,
            twist_deg=twist,
            incidence_deg=1.0,
            airfoil=foil,
            controls=("aileron", "flap"),
        )
        c_can = 0.56 * c_mean
        canard = model.Surface(
            name="canard",
            role="htail",
            x=0.08 * b,
            z=0.02,
            span=0.40 * b,
            root_chord=1.15 * c_can,
            tip_chord=0.80 * c_can,
            sweep_deg=6.0,
            incidence_deg=2.8,
            airfoil="naca2412",
            controls=("elevator",),
        )
        tip_le = wing_x + (b * 0.5) * math.tan(math.radians(sweep))
        winglets = model.Surface(
            name="winglets",
            role="fin",
            x=tip_le,
            y=b * 0.5,
            span=max(0.10, 0.13 * b),
            root_chord=max(0.07, 0.95 * c_tip),
            tip_chord=max(0.04, 0.55 * c_tip),
            sweep_deg=25.0,
            vertical=True,
            mirror=True,
            airfoil="naca0009",
            controls=("rudder",),
        )
        surfaces = [canard, wing, winglets]
        fuselage = model.Fuselage(length=wing_x + c_root + 0.08, width=max(0.08, 0.065 * b), x=0.0)

    elif cfg == "tandem_wing":
        fore_x = 0.14 * b
        aft_x = fore_x + 2.4 * c_mean
        fore = model.Surface(
            name="fore_wing",
            role="wing",
            x=fore_x,
            z=-0.02,
            span=0.92 * b,
            root_chord=0.85 * c_root,
            tip_chord=0.85 * c_tip,
            sweep_deg=sweep,
            dihedral_deg=dihedral,
            twist_deg=twist,
            incidence_deg=3.0,
            airfoil=foil,
            controls=("elevator",),
        )
        aft = model.Surface(
            name="aft_wing",
            role="htail",
            x=aft_x,
            z=0.06,
            span=b,
            root_chord=0.90 * c_root,
            tip_chord=0.90 * c_tip,
            sweep_deg=sweep,
            dihedral_deg=dihedral,
            twist_deg=twist,
            incidence_deg=0.5,
            airfoil=foil,
            controls=("aileron",),
        )
        fin = model.Surface(
            name="fin",
            role="fin",
            x=aft_x + 0.15 * c_root,
            span=max(0.14, 0.14 * b),
            root_chord=max(0.12, 0.95 * c_root),
            tip_chord=max(0.06, 0.55 * c_root),
            sweep_deg=24.0,
            vertical=True,
            mirror=False,
            airfoil="naca0009",
            controls=("rudder",),
        )
        surfaces = [fore, aft, fin]
        fuselage = model.Fuselage(length=aft_x + c_root + 0.06, width=max(0.08, 0.065 * b), x=0.0)

    elif cfg == "biplane":
        wing_x = 0.20 * b
        gap_z = max(0.10, 0.95 * c_mean)
        stagger_x = 0.45 * c_mean
        lower = model.Surface(
            name="lower_wing",
            role="wing",
            x=wing_x,
            z=-0.02,
            span=b,
            root_chord=0.78 * c_root,
            tip_chord=0.78 * c_tip,
            sweep_deg=sweep,
            dihedral_deg=dihedral,
            twist_deg=twist,
            incidence_deg=2.2,
            airfoil=foil,
            controls=("aileron",),
        )
        upper = model.Surface(
            name="upper_wing",
            role="htail",
            x=wing_x + stagger_x,
            z=gap_z,
            span=0.95 * b,
            root_chord=0.76 * c_root,
            tip_chord=0.76 * c_tip,
            sweep_deg=sweep,
            dihedral_deg=max(0.0, dihedral - 1.0),
            twist_deg=twist,
            incidence_deg=0.2,
            airfoil=foil,
            controls=("elevator",),
        )
        tail_x = wing_x + 2.6 * c_mean
        fin = model.Surface(
            name="fin",
            role="fin",
            x=tail_x,
            span=max(0.14, 0.15 * b),
            root_chord=max(0.11, 0.80 * c_mean),
            tip_chord=max(0.06, 0.48 * c_mean),
            sweep_deg=22.0,
            vertical=True,
            mirror=False,
            airfoil="naca0009",
            controls=("rudder",),
        )
        surfaces = [lower, upper, fin]
        fuselage = model.Fuselage(length=tail_x + 0.85 * c_mean, width=max(0.09, 0.07 * b), x=0.0)

    else:
        # conventional, v_tail, t_tail, twin_boom, quadplane
        if cfg == "quadplane":
            model_type = "quadplane"
        wing_x = 0.22 * b
        tail_arm = (0.44 if cfg == "quadplane" else 0.48) * b
        tail_x = wing_x + tail_arm
        wing = model.Surface(
            name="wing",
            role="wing",
            x=wing_x,
            span=b,
            root_chord=c_root,
            tip_chord=c_tip,
            sweep_deg=sweep,
            dihedral_deg=dihedral,
            twist_deg=twist,
            incidence_deg=2.0,
            airfoil=foil,
            controls=("aileron", "flap"),
        )
        ht_span = 0.34 * b
        ht_cr = 0.60 * c_mean
        ht_ct = 0.44 * c_mean
        fin_h = max(0.12, 0.14 * b)
        fin_cr = 0.78 * c_mean
        fin_ct = 0.46 * c_mean

        if cfg == "v_tail":
            vtail = model.Surface(
                name="vtail",
                role="vtail",
                x=tail_x,
                span=0.38 * b,
                root_chord=0.68 * c_mean,
                tip_chord=0.46 * c_mean,
                sweep_deg=10.0,
                dihedral_deg=35.0,
                incidence_deg=-0.5,
                airfoil="naca0009",
                controls=("ruddervator",),
            )
            surfaces = [wing, vtail]
        elif cfg == "t_tail":
            fin = model.Surface(
                name="fin",
                role="fin",
                x=tail_x - 0.04 * b,
                span=fin_h,
                root_chord=fin_cr,
                tip_chord=fin_ct,
                sweep_deg=28.0,
                vertical=True,
                mirror=False,
                airfoil="naca0009",
                controls=("rudder",),
            )
            stab = model.Surface(
                name="t_stab",
                role="htail",
                x=tail_x - 0.04 * b + fin_h * math.tan(math.radians(28.0)),
                z=fin_h,
                span=ht_span,
                root_chord=ht_cr,
                tip_chord=ht_ct,
                incidence_deg=-0.5,
                airfoil="naca0009",
                controls=("elevator",),
            )
            surfaces = [wing, stab, fin]
        elif cfg == "twin_boom":
            boom_y = 0.24 * b
            stab = model.Surface(
                name="stab",
                role="htail",
                x=tail_x,
                z=0.10 * b,
                span=2.0 * boom_y,
                root_chord=ht_cr,
                tip_chord=ht_cr,
                incidence_deg=-0.5,
                airfoil="naca0009",
                controls=("elevator",),
            )
            fins = model.Surface(
                name="twin_fins",
                role="fin",
                x=tail_x - 0.03,
                y=boom_y,
                span=0.12 * b,
                root_chord=0.68 * c_mean,
                tip_chord=0.42 * c_mean,
                sweep_deg=20.0,
                vertical=True,
                mirror=True,
                airfoil="naca0009",
                controls=("rudder",),
            )
            surfaces = [wing, stab, fins]
        else:
            stab = model.Surface(
                name="stab",
                role="htail",
                x=tail_x,
                span=ht_span,
                root_chord=ht_cr,
                tip_chord=ht_ct,
                incidence_deg=-0.5,
                airfoil="naca0009",
                controls=("elevator",),
            )
            fin = model.Surface(
                name="fin",
                role="fin",
                x=tail_x - 0.02,
                span=fin_h,
                root_chord=fin_cr,
                tip_chord=fin_ct,
                sweep_deg=24.0,
                vertical=True,
                mirror=False,
                airfoil="naca0009",
                controls=("rudder",),
            )
            surfaces = [wing, stab, fin]

        fus_len = (wing_x + c_root + 0.14) if cfg == "twin_boom" else (tail_x + ht_cr + 0.03)
        fuselage = model.Fuselage(length=fus_len, width=max(0.08, 0.068 * b), x=0.0)

    # Mass buildup from surface areas, span-cubed spar, fuselage, propulsion, battery, avionics
    wing_surf = next(s for s in surfaces if s.role == "wing")
    tail_area = sum(s.area for s in surfaces if s is not wing_surf)
    m_wing = _MAT_AREAL[spec.material] * wing_surf.area + _MAT_SPAR[spec.material] * (b**2.4)
    m_tail = 0.65 * _MAT_AREAL[spec.material] * tail_area
    m_fus = 0.30 * (fuselage.length * fuselage.width * 10.0) if fuselage else 0.12
    m_bat = spec.battery_wh / 185.0  # ~185 Wh/kg Li-ion pack
    m_avionics = 0.14
    m_payload = spec.payload_kg

    # Preliminary total mass for propulsion sizing
    m_est = m_wing + m_tail + m_fus + m_bat + m_avionics + m_payload + 0.16
    if cfg == "quadplane":
        m_vtol = 0.14 * m_est
        m_est += m_vtol
        rotor_d = max(0.20, min(0.45, 0.16 * b))
        lift_rotors = model.LiftRotors(
            count=4,
            diameter_m=round(rotor_d, 3),
            figure_of_merit=0.62,
            max_power_w=round(620.0 * m_est, 0),
        )
    else:
        m_vtol = 0.0

    p_max_w = max(140.0, round(155.0 * m_est, 0))
    thrust_n = round(max(6.0, 9.81 * 0.65 * m_est), 1)
    m_prop = max(0.07, 0.00038 * p_max_w)
    prop_in = int(round(max(6.0, min(16.0, 5.5 * b))))
    prop_pitch = max(4, int(round(prop_in * 0.55)))

    wing_cg_x = wing_surf.mac_x + 0.36 * wing_surf.mac
    aft_surfs = [s for s in surfaces if s is not wing_surf]
    tail_cg_x = (
        sum(s.area * (s.mac_x + 0.35 * s.mac) for s in aft_surfs) / max(1e-6, tail_area)
        if aft_surfs
        else wing_cg_x
    )
    fus_mid_x = fuselage.x + 0.45 * fuselage.length if fuselage else wing_cg_x
    motor_x = (
        (fuselage.x + fuselage.length - 0.03)
        if cfg in ("flying_wing", "delta", "canard", "twin_boom", "quadplane") and fuselage
        else (fuselage.x + 0.03 if fuselage else 0.02)
    )

    masses = [
        model.MassItem("wing structure", round(m_wing, 3), round(wing_cg_x, 4)),
        model.MassItem("fuselage and hardware", round(m_fus, 3), round(fus_mid_x, 4)),
        model.MassItem("propulsion (motor and ESC)", round(m_prop, 3), round(motor_x, 4)),
    ]
    if m_tail > 0.005:
        masses.append(model.MassItem("secondary surfaces / tail", round(m_tail, 3), round(tail_cg_x, 4)))
    if m_vtol > 0.0:
        masses.append(model.MassItem("VTOL rotors, booms and ESCs", round(m_vtol, 3), round(wing_cg_x, 4)))

    # Keep avionics, payload, and battery inside the fuselage's full-width parallel bay (0.22..0.55 L)
    if fuselage:
        bay_lo = fuselage.x + 0.25 * fuselage.length
        bay_hi = fuselage.x + 0.52 * fuselage.length
        bay_mid = 0.5 * (bay_lo + bay_hi)
    else:
        bay_lo, bay_mid, bay_hi = wing_cg_x - 0.05, wing_cg_x, wing_cg_x + 0.05

    def _in_bay(x: float) -> float:
        return max(bay_lo, min(bay_hi, x))

    fc_x = _in_bay(bay_mid)
    pay_x = _in_bay(bay_lo + 0.25 * (bay_hi - bay_lo))
    components = [
        model.Component("fc", "flight controller", 0.05, round(fc_x, 4), ("imu", "baro", "compass")),
        model.Component(
            "mesh", "mesh radio", 0.04, round(_in_bay(fc_x + 0.02), 4), ("radio.mesh", "radio.ranging")
        ),
        model.Component("gnss", "GNSS receiver", 0.03, round(_in_bay(fc_x + 0.03), 4), ("gnss",)),
        model.Component("downcam", "downward camera", 0.02, round(_in_bay(fc_x + 0.01), 4), ("camera.down",)),
    ]
    if m_payload > 0.0:
        components.append(
            model.Component(
                "payload", "mission payload", round(m_payload, 3), round(pay_x, 4), ("camera.eo",)
            )
        )

    bat_x = _in_bay(bay_mid)
    battery = model.Battery(
        wh=round(spec.battery_wh, 1),
        kg=round(m_bat, 3),
        x=round(bat_x, 4),
        usable_fraction=0.82,
        name=f"{round(spec.battery_wh):.0f} Wh Li-ion pack",
    )
    propulsion = model.Propulsion(
        max_power_w=p_max_w,
        static_thrust_n=thrust_n,
        prop_efficiency=0.66,
        motor_efficiency=0.86,
        motor=f"{int(p_max_w)} W brushless",
        prop=f"{prop_in}x{prop_pitch}",
    )

    cda = 0.004 * (b / 1.5) ** 1.6
    if cfg == "quadplane":
        cda *= 2.4
    elif cfg in ("twin_boom", "biplane"):
        cda *= 1.45

    pretty_name = spec.name.strip() or f"{cfg.replace('_', ' ').title()} {b:.2f} m"
    today = datetime.date.today().isoformat()
    return model.Model(
        name=pretty_name,
        codename=code,
        type=model_type,
        revision=1,
        surfaces=tuple(surfaces),
        masses=tuple(masses),
        components=tuple(components),
        propulsion=propulsion,
        battery=battery,
        lift_rotors=lift_rotors,
        fuselage=fuselage,
        autopilot="px4",
        parasite_cda_m2=round(cda, 5),
        avionics_w=8.0 if cfg == "quadplane" else 6.0,
        date=today,
        notes=(
            f"Composed ({cfg}, {spec.material}) and VLM-balanced "
            f"to {spec.target_margin:.0%} static margin."
        ),
        path=f"fleet/models/{code}/rev-001.toml",
    )


def _bay_bounds(m: model.Model) -> tuple[float, float]:
    """Safe longitudinal bay [lo, hi] inside the fuselage's full-width zone (s in 0.25..0.52)."""
    f = m.fuselage
    if not f:
        return (m.wing.x + 0.02, m.wing.x + m.wing.root_chord - 0.04)
    # Leave ~60 mm inside the 0.22..0.55 parallel zone so a typical Li-ion pack fits with zero poke-out
    lo = f.x + 0.25 * f.length
    hi = f.x + 0.52 * f.length
    if hi <= lo:
        mid = f.x + 0.38 * f.length
        return (mid, mid)
    return (lo, hi)


def _ensure_fit(m: model.Model) -> model.Model:
    """Grow the fuselage/pod envelope gently if any placed internal box pokes through the skin."""
    cur = m
    for _ in range(8):
        if not geometry.fit_warnings(geometry.build(cur)):
            return cur
        f = cur.fuselage
        if not f:
            return cur
        xs = [c.x for c in cur.components if c.kg > 0]
        if cur.battery:
            xs.append(cur.battery.x)
        xs += [mi.x for mi in cur.masses if "ballast" in mi.name.lower()]
        min_x = min(xs) if xs else f.x + 0.3 * f.length
        max_x = max(xs) if xs else f.x + 0.5 * f.length
        # Keep [min_x - 0.07, max_x + 0.07] inside the parallel 0.22..0.55 zone
        need_x0 = min(f.x, min_x - 0.08 - 0.22 * f.length)
        need_len = max(f.length * 1.12, (max_x + 0.08 - need_x0) / 0.53)
        need_w = round(f.width * 1.12, 4)
        cur = dataclasses.replace(
            cur,
            fuselage=model.Fuselage(length=round(need_len, 4), width=need_w, x=round(need_x0, 4)),
        )
    return cur


def _auto_balance(m: model.Model, target_margin: float, alt_m: float) -> tuple[model.Model, dict]:
    """Run VLM analysis, solve legal battery placement (and in-bay trim ballast if needed) to hit
    `target_margin` with zero fuselage fit protrusions, then re-analyse."""
    cur = _ensure_fit(m)
    for _ in range(2):
        rep = performance.analyse(cur, alt_m=alt_m)
        x_np = rep["stability"]["x_np"]
        mac = rep["geometry"]["c_ref"]
        x_target = x_np - target_margin * mac

        # Move battery strictly inside the full-width bay; extend the bay if x_req lies outside it
        bay_lo, bay_hi = _bay_bounds(cur)
        if cur.battery and cur.battery.kg > 0:
            x_req = cur.battery.x + cur.mass_kg * (x_target - cur.cg_x) / cur.battery.kg
            if cur.fuselage and x_req < bay_lo:
                f = cur.fuselage
                shift = bay_lo - x_req + 0.03
                new_x = round(f.x - shift * 1.4, 4)
                new_len = round(f.length + shift * 1.4, 4)
                cur = dataclasses.replace(
                    cur, fuselage=model.Fuselage(length=new_len, width=f.width, x=new_x)
                )
                bay_lo, bay_hi = _bay_bounds(cur)
            elif cur.fuselage and x_req > bay_hi:
                f = cur.fuselage
                need_len = max(f.length, (x_req + 0.03 - f.x) / 0.50)
                cur = dataclasses.replace(
                    cur, fuselage=model.Fuselage(length=round(need_len, 4), width=f.width, x=f.x)
                )
                bay_lo, bay_hi = _bay_bounds(cur)
            x_clamped = max(bay_lo, min(bay_hi, x_req))
            cur = dataclasses.replace(
                cur, battery=dataclasses.replace(cur.battery, x=round(x_clamped, 4))
            )

        # If battery still hit a bay stop, add exact minimal in-bay trim ballast
        err = x_target - cur.cg_x
        if abs(err) > 0.002:
            x_b = bay_lo if err < 0 else bay_hi
            if abs(x_b - x_target) > 0.015:
                b_kg = cur.mass_kg * err / (x_b - x_target)
                if 0.002 < b_kg < 0.35 * cur.mass_kg:
                    kept = tuple(mi for mi in cur.masses if mi.name != "trim ballast")
                    cur = dataclasses.replace(
                        cur,
                        masses=kept + (model.MassItem("trim ballast", round(b_kg, 4), round(x_b, 4)),),
                    )
        cur = _ensure_fit(cur)

    final_rep = performance.analyse(cur, alt_m=alt_m)
    return cur, final_rep


def model_to_toml(m: model.Model) -> str:
    """Serialize a `Model` to clean, idiomatic SwarmNet fleet TOML."""
    def q(s: str) -> str:
        return json.dumps(s)

    lines = [
        f"# {m.codename} rev {m.revision}: {m.name}",
        "# Generated by swarmnet.design.composer (VLM-balanced).",
        "",
        "[model]",
        f"name = {q(m.name)}",
        f"codename = {q(m.codename)}",
        f"type = {q(m.type)}",
        f"revision = {m.revision}",
        f"date = {q(m.date)}",
        f"notes = {q(m.notes)}",
        f"autopilot = {q(m.autopilot)}",
        f"parasite_cda_m2 = {m.parasite_cda_m2:.5f}",
        f"avionics_w = {m.avionics_w:.1f}",
        "",
    ]
    if m.fuselage:
        lines += [
            "[fuselage]",
            f"x = {m.fuselage.x:.4f}",
            f"length = {m.fuselage.length:.4f}",
            f"width = {m.fuselage.width:.4f}",
            "",
        ]
    for s in m.surfaces:
        lines += [
            "[[surface]]",
            f"name = {q(s.name)}",
            f"role = {q(s.role)}",
            f"x = {s.x:.4f}",
            f"y = {s.y:.4f}",
            f"z = {s.z:.4f}",
            f"span = {s.span:.4f}",
            f"root_chord = {s.root_chord:.4f}",
            f"tip_chord = {s.tip_chord:.4f}",
            f"sweep_deg = {s.sweep_deg:.2f}",
            f"dihedral_deg = {s.dihedral_deg:.2f}",
            f"twist_deg = {s.twist_deg:.2f}",
            f"incidence_deg = {s.incidence_deg:.2f}",
            f"airfoil = {q(s.airfoil)}",
            f"mirror = {'true' if s.mirror else 'false'}",
            f"vertical = {'true' if s.vertical else 'false'}",
            f"controls = [{', '.join(q(c) for c in s.controls)}]",
            "",
        ]
    for mi in m.masses:
        lines += [
            "[[mass]]",
            f"name = {q(mi.name)}",
            f"kg = {mi.kg:.4f}",
            f"x = {mi.x:.4f}",
        ]
    lines.append("")
    for c in m.components:
        lines += [
            "[[component]]",
            f"id = {q(c.id)}",
            f"name = {q(c.name)}",
            f"kg = {c.kg:.4f}",
            f"x = {c.x:.4f}",
            f"provides = [{', '.join(q(p) for p in c.provides)}]",
        ]
    lines.append("")
    if m.propulsion:
        p = m.propulsion
        lines += [
            "[propulsion]",
            f"motor = {q(p.motor)}",
            f"prop = {q(p.prop)}",
            f"max_power_w = {p.max_power_w:.1f}",
            f"static_thrust_n = {p.static_thrust_n:.1f}",
            f"prop_efficiency = {p.prop_efficiency:.2f}",
            f"motor_efficiency = {p.motor_efficiency:.2f}",
            "",
        ]
    if m.lift_rotors:
        lr = m.lift_rotors
        lines += [
            "[lift_rotors]",
            f"count = {lr.count}",
            f"diameter_m = {lr.diameter_m:.3f}",
            f"figure_of_merit = {lr.figure_of_merit:.2f}",
            f"max_power_w = {lr.max_power_w:.1f}",
            f"motor_efficiency = {lr.motor_efficiency:.2f}",
            "",
        ]
    if m.battery:
        b = m.battery
        lines += [
            "[battery]",
            f"name = {q(b.name)}",
            f"wh = {b.wh:.1f}",
            f"kg = {b.kg:.4f}",
            f"x = {b.x:.4f}",
            f"usable_fraction = {b.usable_fraction:.2f}",
            "",
        ]
    return "\n".join(lines)


def compose(spec: AircraftSpec | str, **kwargs) -> dict | model.Model:
    """Compose, VLM-balance, validate, and run 6-DoF dynamics.

    Accepts either an `AircraftSpec` (returning the full report dict) or an architecture name
    string plus keyword fields, e.g. `compose("v_tail", span_m=2.0)` (returning the balanced `Model`).
    """
    if isinstance(spec, str):
        return compose(AircraftSpec(config=spec, **kwargs))["_model"]  # type: ignore[index]
    raw = _build_initial_model(spec)
    balanced, aero = _auto_balance(raw, target_margin=spec.target_margin, alt_m=spec.alt_m)
    bal = balance.balance(balanced, target_margin=spec.target_margin, report=aero)
    findings = checks.check_model(balanced)

    trim = aero.get("trim", {})
    perf = aero.get("performance", {})
    v_op = trim.get("v") or perf.get("v_loiter") or perf.get("v_best_glide") or 14.0
    alpha_op = trim.get("alpha_deg") if trim.get("alpha_deg") is not None else 2.0
    dyn = dynamics.modes(balanced, spec.alt_m, float(v_op), float(alpha_op))

    errors = [f.text for f in findings if f.level == "error"]
    return {
        "ok": len(errors) == 0,
        "config": spec.config,
        "codename": balanced.codename,
        "name": balanced.name,
        "type": balanced.type,
        "mass_kg": balanced.mass_kg,
        "span_m": balanced.wing.span,
        "static_margin": aero["stability"]["static_margin"],
        "v_stall": perf.get("v_stall"),
        "ld_max": perf.get("ld_max"),
        "endurance_min": perf.get("endurance_min"),
        "range_km": perf.get("range_km"),
        "cg_x": balanced.cg_x,
        "x_np": aero["stability"]["x_np"],
        "balance_status": bal["status"],
        "dynamics": dyn,
        "errors": errors,
        "warnings": [f.text for f in findings if f.level == "warning"] + list(aero.get("warnings", [])),
        "model_toml": model_to_toml(balanced),
        "_model": balanced,
    }


def save_composed(result: dict, fleet_dir: str | Path = "fleet") -> Path:
    """Write a composed aircraft as the next revision in `fleet/models/<CODE>/rev-NNN.toml`."""
    code = result["codename"]
    folder = Path(fleet_dir) / "models" / code
    folder.mkdir(parents=True, exist_ok=True)
    existing = sorted(folder.glob("rev-*.toml"))
    next_rev = len(existing) + 1
    m: model.Model = dataclasses.replace(
        result["_model"],
        revision=next_rev,
        path=str(folder / f"rev-{next_rev:03d}.toml"),
    )
    out_path = folder / f"rev-{next_rev:03d}.toml"
    out_path.write_text(model_to_toml(m), encoding="utf-8")
    return out_path


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description="Compose a VLM-balanced complex aircraft model.")
    ap.add_argument("--config", default="conventional", choices=CONFIGS)
    ap.add_argument("--code", default="CMP", help="2-8 char uppercase fleet code name")
    ap.add_argument("--name", default="")
    ap.add_argument("--span", type=float, default=1.6)
    ap.add_argument("--ar", type=float, default=None)
    ap.add_argument("--taper", type=float, default=None)
    ap.add_argument("--sweep", type=float, default=None)
    ap.add_argument("--dihedral", type=float, default=None)
    ap.add_argument("--twist", type=float, default=None)
    ap.add_argument("--airfoil", default="")
    ap.add_argument("--payload", type=float, default=0.4)
    ap.add_argument("--battery-wh", type=float, default=90.0)
    ap.add_argument("--material", default="printed", choices=tuple(_MAT_AREAL))
    ap.add_argument("--margin", type=float, default=0.10)
    ap.add_argument("--alt", type=float, default=0.0)
    ap.add_argument("--write", action="store_true", help="write next revision to fleet/models/<CODE>/")
    ap.add_argument("--fleet", default="fleet")
    ap.add_argument("--json", action="store_true")
    ns = ap.parse_args(argv)

    spec = AircraftSpec(
        config=ns.config,
        codename=ns.code,
        name=ns.name,
        span_m=ns.span,
        aspect_ratio=ns.ar,
        taper=ns.taper,
        sweep_deg=ns.sweep,
        dihedral_deg=ns.dihedral,
        twist_deg=ns.twist,
        airfoil=ns.airfoil,
        payload_kg=ns.payload,
        battery_wh=ns.battery_wh,
        material=ns.material,
        target_margin=ns.margin,
        alt_m=ns.alt,
    )
    res = compose(spec)
    written = str(save_composed(res, ns.fleet)) if ns.write and res["ok"] else ""
    payload = {k: v for k, v in res.items() if k != "_model"}
    payload["written"] = written

    if ns.json:
        print(json.dumps(payload))
    else:
        print(
            f"{payload['codename']} ({payload['config']}): {payload['mass_kg']:.2f} kg, "
            f"span {payload['span_m']:.2f} m, SM {payload['static_margin']:.1%}, "
            f"stall {payload['v_stall']:.1f} m/s, L/D {payload['ld_max']:.1f}, "
            f"endurance {payload['endurance_min']:.0f} min ({payload['balance_status']})"
        )
        if written:
            print(f"wrote {written}")
        for e in payload["errors"]:
            print(f"ERROR: {e}", file=sys.stderr)
    return 0 if payload["ok"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
