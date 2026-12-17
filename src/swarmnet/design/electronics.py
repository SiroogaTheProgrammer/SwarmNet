"""Aircraft electronics, power-tree, wiring-harness, and avionics architecture generator.

Pure Python standard library (zero external dependencies). Given any SwarmNet ``Model``,
this module sizes and generates a complete electrical & avionics engineering package:

* Battery pack & bus-voltage analysis (cell count, chemistry, worst-case currents sized at
  loaded-empty voltage ``V_empty_loaded``, and continuous/burst C-rate checks).
* Isolated power-distribution tree (VBAT main bus, flight-critical 5 V logic rail,
  dedicated servo UBEC rail, and compute/payload rails with headroom checks).
* Multi-motor & VTOL propulsion ESC/motor architecture positioned directly from
  ``geometry.build(model)`` so 3D wiring tubes terminate at the real nacelle & rotor hubs.
* On-board ESC rating verification (parses ``"<N> A ESC"`` items in model masses/components).
* Flight-controller selection & full pinout allocation (PWM/DShot, UART, I2C, CAN, USB/CSI)
  with ready-to-load ArduPilot ``.param`` mappings.
* 3D-routed wire harness in the exact ``geometry.py`` body frame (x aft, y right, z up)
  with ASTM B258 AWG wire-gauge sizing for ampacity and voltage drop at 60 C.
* Electrical Rules Check (ERC): channel limits, C-rate, ESC sizing, voltage drop,
  compass/ESC EMI separation, and avionics power budget vs ``model.avionics_w``.
* Exports: structured JSON, public ``harness_3d(design)`` & ``harness_paths(model)``,
  dark-theme SVG schematic, KiCad Eeschema netlist (``.net``), CSV BOM, and ``.param``.
"""

from __future__ import annotations

import argparse
import csv
import html
import io
import json
import math
import re
import sys
from dataclasses import asdict, dataclass, replace
from pathlib import Path

from . import actuate, geometry
from .model import Fleet, Model, Surface, load_model

# ASTM B258 copper resistance at 20 C, paired with:
#   burst_free_air_a : 200 C silicone-jacket UAV/RC free-air burst rating (e.g. Alpha Wire /
#                      common drone silicone wire tables, short-duration open-air airflow).
#   chassis_cont_a   : conservative enclosed-chassis continuous ampacity (MIL-W-5088L / NEC
#                      bundled-wire basis, e.g. 55 A for 10 AWG, 41 A for 12 AWG).
# Tuple: (awg, r_ohm_per_m_20c, burst_free_air_a, chassis_cont_a, mass_g_per_m_single)
AWG_TABLE: tuple[tuple[int, float, float, float, float], ...] = (
    (10, 0.00328, 140.0, 55.0, 54.0),
    (12, 0.00521, 90.0, 41.0, 34.0),
    (14, 0.00829, 55.0, 32.0, 22.0),
    (16, 0.01320, 35.0, 22.0, 14.5),
    (18, 0.02100, 22.0, 16.0, 9.5),
    (20, 0.03330, 14.0, 11.0, 6.2),
    (22, 0.05290, 8.0, 7.0, 4.1),
    (24, 0.08420, 4.5, 3.5, 2.8),
    (26, 0.13400, 2.5, 2.2, 1.9),
    (28, 0.21300, 1.4, 1.2, 1.3),
)
COPPER_TEMP_FACTOR_60C = 1.0 + 0.00393 * (60.0 - 20.0)
ROUTING_SLACK = 1.25

_CELL_RE = re.compile(r"\b(\d{1,2})\s*S\b", re.I)
_MAH_RE = re.compile(r"(\d+(?:\.\d+)?)\s*mAh\b", re.I)
_AH_RE = re.compile(r"(\d+(?:\.\d+)?)\s*Ah\b", re.I)
_ESC_RATING_RE = re.compile(r"(\d+)\s*A\s*ESCs?\b", re.I)
_PORT_RE = re.compile(r"^(PWM|UART|I2C|CAN|USB|CSI/USB)(\d+)$", re.I)

DYNAMIC_ACTIONS: tuple[str, ...] = actuate.ACTIONS
_ACTION_ALIASES: dict[str, str] = {
    "turn_left": "roll_left",
    "turn_right": "roll_right",
    "deploy_flaps": "flaps",
    "vtol_hover": "hover",
    "cruise_trim": "cruise",
}


@dataclass(frozen=True)
class PackSpec:
    cells: int
    chemistry: str
    nominal_v: float
    full_v: float
    min_v: float  # loaded-empty voltage used for worst-case peak current sizing
    capacity_ah: float
    wh: float
    cruise_current_a: float
    peak_current_a: float  # worst-case peak current at loaded-empty voltage (min_v)
    peak_c_rate: float
    connector: str


@dataclass(frozen=True)
class PowerRail:
    name: str
    voltage_v: float
    cruise_w: float
    peak_w: float
    cruise_a: float
    peak_a: float
    regulator: str
    rated_a: float
    headroom_pct: float
    consumers: tuple[str, ...]


@dataclass(frozen=True)
class Device:
    ref: str
    category: str
    name: str
    spec: str
    rail: str
    cruise_w: float
    peak_w: float
    mass_g: float
    connector: str
    bus: str
    x: float
    y: float
    z: float
    dims_m: tuple[float, float, float]
    provides: tuple[str, ...] = ()


@dataclass(frozen=True)
class WireRun:
    id: str
    net: str
    kind: str  # power | servo | bus | rf
    src_ref: str
    dst_ref: str
    conductors: int
    awg: int
    current_a: float
    length_m: float
    vdrop_v: float
    vdrop_pct: float
    loss_w: float
    mass_g: float
    connector: str
    waypoints: tuple[tuple[float, float, float], ...]


@dataclass(frozen=True)
class PinMapping:
    port: str
    protocol: str
    target_ref: str
    target_name: str
    ardupilot_param: str


@dataclass(frozen=True)
class ElectricalFinding:
    level: str  # error | warning | info
    code: str
    text: str


@dataclass(frozen=True)
class ElectronicsDesign:
    codename: str
    model_name: str
    revision: int
    aircraft_type: str
    autopilot: str
    redundancy: str
    pack: PackSpec
    rails: tuple[PowerRail, ...]
    devices: tuple[Device, ...]
    wires: tuple[WireRun, ...]
    pinout: tuple[PinMapping, ...]
    findings: tuple[ElectricalFinding, ...]
    total_avionics_cruise_w: float
    total_avionics_peak_w: float
    total_propulsion_peak_w: float
    harness_mass_g: float
    electronics_mass_g: float
    ref_to_part: tuple[tuple[str, str], ...] = ()
    cad_actions: tuple[tuple[str, dict], ...] = ()

    def to_dict(self) -> dict:
        action_names = [name for name, _ in self.cad_actions] or ["neutral"]
        return {
            "codename": self.codename,
            "model_name": self.model_name,
            "revision": self.revision,
            "aircraft_type": self.aircraft_type,
            "autopilot": self.autopilot,
            "redundancy": self.redundancy,
            "summary": {
                "cells": self.pack.cells,
                "chemistry": self.pack.chemistry,
                "nominal_v": self.pack.nominal_v,
                "min_v": self.pack.min_v,
                "capacity_ah": self.pack.capacity_ah,
                "peak_current_a": self.pack.peak_current_a,
                "peak_c_rate": self.pack.peak_c_rate,
                "avionics_cruise_w": self.total_avionics_cruise_w,
                "avionics_peak_w": self.total_avionics_peak_w,
                "propulsion_peak_w": self.total_propulsion_peak_w,
                "harness_mass_g": self.harness_mass_g,
                "electronics_mass_g": self.electronics_mass_g,
                "device_count": len(self.devices),
                "wire_count": len(self.wires),
                "errors": sum(1 for f in self.findings if f.level == "error"),
                "warnings": sum(1 for f in self.findings if f.level == "warning"),
            },
            "pack": asdict(self.pack),
            "rails": [asdict(r) for r in self.rails],
            "devices": [asdict(d) for d in self.devices],
            "wires": [asdict(w) for w in self.wires],
            "pinout": [asdict(p) for p in self.pinout],
            "findings": [asdict(f) for f in self.findings],
            "ref_to_part": dict(self.ref_to_part),
            "harness_3d": harness_3d(self),
            "bom": _bom_rows(self),
            "actions": {name: evaluate_action(self, name) for name in action_names},
        }

    def to_svg(self) -> str:
        return render_schematic_svg(self)

    def to_kicad_netlist(self) -> str:
        return render_kicad_netlist(self)

    def to_bom_csv(self) -> str:
        return render_bom_csv(self)

    def to_ardupilot_params(self) -> str:
        return render_ardupilot_params(self)

    def to_pins_header(self) -> str:
        return render_pins_header(self)

    def to_python_bindings(self) -> str:
        return render_python_bindings(self)

    def to_text(self) -> str:
        return format_report(self)


def _connector_for_current(amps: float) -> str:
    if amps <= 25.0:
        return "XT30"
    if amps <= 60.0:
        return "XT60"
    if amps <= 110.0:
        return "XT90-S"
    return "AS150"


def _select_awg(
    current_a: float,
    length_m: float,
    voltage_v: float,
    max_vdrop_pct: float,
    min_awg: int = 26,
    max_awg: int = 10,
) -> tuple[int, float, float, float, bool]:
    """Return ``(awg, vdrop_v, vdrop_pct, loss_w, uses_burst_rating)`` at 60 C."""
    chosen = AWG_TABLE[0]
    for row in reversed(AWG_TABLE):
        awg, r20, burst_a, _, _ = row
        if awg > min_awg or awg < max_awg:
            continue
        r_loop = 2.0 * length_m * r20 * COPPER_TEMP_FACTOR_60C
        vdrop = current_a * r_loop
        pct = 100.0 * vdrop / max(voltage_v, 0.1)
        if burst_a >= max(current_a * 1.2, 0.5) and pct <= max_vdrop_pct:
            chosen = row
            break
    awg, r20, _, chassis_a, _ = chosen
    r_loop = 2.0 * length_m * r20 * COPPER_TEMP_FACTOR_60C
    vdrop = current_a * r_loop
    pct = 100.0 * vdrop / max(voltage_v, 0.1)
    loss = current_a * vdrop
    return awg, round(vdrop, 4), round(pct, 2), round(loss, 3), current_a > chassis_a


def _chassis_ampacity(awg: int) -> float:
    return next((c for a, _, _, c, _ in AWG_TABLE if a == awg), 1.2)


def _wire_mass_g(awg: int, length_m: float, conductors: int) -> float:
    per_m = next((m for a, _, _, _, m in AWG_TABLE if a == awg), 2.8)
    jacket = 1.15 if conductors >= 3 else 1.05
    return round(per_m * conductors * length_m * jacket, 2)


def _polyline_length(pts: tuple[tuple[float, float, float], ...]) -> float:
    total = 0.0
    for a, b in zip(pts, pts[1:], strict=False):
        total += math.dist(a, b)
    return max(0.04, total)


def _part_center(part: geometry.Part) -> tuple[float, float, float]:
    xs = [v[0] for v in part.vertices]
    ys = [v[1] for v in part.vertices]
    zs = [v[2] for v in part.vertices]
    return (
        round((min(xs) + max(xs)) * 0.5, 4),
        round((min(ys) + max(ys)) * 0.5, 4),
        round((min(zs) + max(zs)) * 0.5, 4),
    )


def _route_points(
    a: tuple[float, float, float],
    b: tuple[float, float, float],
    spine_z: float = 0.0,
) -> tuple[tuple[float, float, float], ...]:
    """Clean orthogonal fuselage-spine + spanwise wing/boom cable routing."""
    pts: list[tuple[float, float, float]] = [a]
    if abs(a[1]) > 0.02 and abs(b[1]) > 0.02 and a[1] * b[1] < 0:
        pts.append((a[0], 0.0, spine_z))
        pts.append((b[0], 0.0, spine_z))
    elif abs(b[1] - a[1]) > 0.03:
        # Route longitudinally along fuselage spine, then out along wing/boom spar
        pts.append((b[0], a[1], spine_z))
        if abs(b[2] - spine_z) > 0.015:
            pts.append((b[0], a[1], b[2]))
    elif abs(b[0] - a[0]) > 0.05 and abs(b[2] - a[2]) > 0.02:
        pts.append((b[0], a[1], a[2]))
    pts.append(b)
    cleaned: list[tuple[float, float, float]] = []
    for p in pts:
        rp = (round(p[0], 4), round(p[1], 4), round(p[2], 4))
        if not cleaned or math.dist(cleaned[-1], rp) > 1e-4:
            cleaned.append(rp)
    return tuple(cleaned)


def _infer_pack(model: Model, peak_total_w: float, cruise_total_w: float) -> PackSpec:
    bat = model.battery
    name = bat.name if bat else ""
    wh = bat.wh if bat and bat.wh > 0 else max(20.0, model.mass_kg * 50.0)
    chem = "li-ion" if re.search(r"li-?ion|18650|21700", name, re.I) else "lipo"
    m_cell = _CELL_RE.search(name)
    if m_cell:
        cells = max(2, min(14, int(m_cell.group(1))))
    elif peak_total_w <= 110.0:
        cells = 2
    elif peak_total_w <= 420.0:
        cells = 3
    elif peak_total_w <= 900.0:
        cells = 4
    elif peak_total_w <= 3500.0:
        cells = 6
    else:
        cells = 12
    v_cell = 3.6 if chem == "li-ion" else 3.7
    v_min_cell = 3.0 if chem == "li-ion" else 3.3
    nom_v = round(cells * v_cell, 2)
    full_v = round(cells * 4.2, 2)
    min_v = round(cells * v_min_cell, 2)

    m_mah = _MAH_RE.search(name)
    m_ah = _AH_RE.search(name)
    if m_mah:
        cap_ah = float(m_mah.group(1)) / 1000.0
    elif m_ah:
        cap_ah = float(m_ah.group(1))
    else:
        cap_ah = wh / max(nom_v, 1.0)
    cap_ah = round(max(0.2, cap_ah), 2)
    # Worst-case peak current occurs at loaded-empty voltage (min_v)
    peak_a = round(peak_total_w / max(min_v, 1.0), 1)
    cruise_a = round(cruise_total_w / max(nom_v, 1.0), 1)
    peak_c = round(peak_a / max(cap_ah, 0.1), 2)
    return PackSpec(
        cells=cells,
        chemistry=chem,
        nominal_v=nom_v,
        full_v=full_v,
        min_v=min_v,
        capacity_ah=cap_ah,
        wh=round(wh, 1),
        cruise_current_a=cruise_a,
        peak_current_a=peak_a,
        peak_c_rate=peak_c,
        connector=_connector_for_current(peak_a),
    )


def _control_actuators(model: Model) -> list[dict]:
    """Expand every surface control in ``model.surfaces`` into individual physical servos."""
    servos: list[dict] = []
    if model.mass_kg < 0.5:
        s_spec, s_mass, s_cruise_w, s_peak_w = "9g micro analog servo (SG90 class)", 9.0, 0.15, 2.5
    elif model.mass_kg < 2.5:
        s_spec, s_mass, s_cruise_w, s_peak_w = "12g metal-gear digital servo (MG90D class)", 14.0, 0.25, 4.5
    else:
        s_spec, s_mass, s_cruise_w, s_peak_w = "25g HV metal-gear digital servo", 26.0, 0.40, 8.5

    def surface_pt(s: Surface, side: int) -> tuple[float, float, float]:
        if s.vertical:
            return (
                round(s.x + 0.55 * s.root_chord, 3),
                round(side * s.y, 3),
                round(s.z + 0.25 * s.span, 3),
            )
        y_frac = 0.48 if s.role == "wing" else 0.35
        y_abs = s.y + y_frac * s.semi_span if side != 0 else 0.0
        sweep_dx = abs(y_abs - s.y) * math.tan(math.radians(s.sweep_deg))
        dih_dz = abs(y_abs - s.y) * math.tan(math.radians(s.dihedral_deg))
        x = s.x + sweep_dx + 0.62 * (s.root_chord + s.tip_chord) * 0.5
        return (round(x, 3), round(side * y_abs, 3), round(s.z + dih_dz, 3))

    for s in model.surfaces:
        for ctrl in s.controls:
            c = ctrl.lower()
            if c in ("aileron", "flap", "elevon", "flaperon", "spoiler"):
                for side, tag in ((-1, "L"), (1, "R")):
                    pt = surface_pt(s, side)
                    fn = {"aileron": 4, "flap": 2, "elevon": 77 if side < 0 else 78}.get(c, 4)
                    servos.append(
                        {
                            "label": f"{s.name} {c} ({tag})",
                            "ctrl": c,
                            "side": tag,
                            "fn": fn,
                            "spec": s_spec,
                            "mass_g": s_mass,
                            "cruise_w": s_cruise_w,
                            "peak_w": s_peak_w,
                            "pos": pt,
                        }
                    )
            elif c in ("ruddervator", "vtail"):
                for side, tag in ((-1, "L"), (1, "R")):
                    pt = surface_pt(s, side)
                    servos.append(
                        {
                            "label": f"{s.name} ruddervator ({tag})",
                            "ctrl": c,
                            "side": tag,
                            "fn": 79 if side < 0 else 80,
                            "spec": s_spec,
                            "mass_g": s_mass,
                            "cruise_w": s_cruise_w,
                            "peak_w": s_peak_w,
                            "pos": pt,
                        }
                    )
            elif c == "elevator":
                servos.append(
                    {
                        "label": f"{s.name} elevator",
                        "ctrl": c,
                        "side": "C",
                        "fn": 19,
                        "spec": s_spec,
                        "mass_g": s_mass,
                        "cruise_w": s_cruise_w,
                        "peak_w": s_peak_w,
                        "pos": surface_pt(s, 0),
                    }
                )
            elif c == "rudder":
                servos.append(
                    {
                        "label": f"{s.name} rudder",
                        "ctrl": c,
                        "side": "C",
                        "fn": 21,
                        "spec": s_spec,
                        "mass_g": s_mass,
                        "cruise_w": s_cruise_w,
                        "peak_w": s_peak_w,
                        "pos": surface_pt(s, 0),
                    }
                )
    return servos


def _classify_component(comp_id: str, name: str, provides: tuple[str, ...]) -> dict:
    low = f"{comp_id} {name}".lower()
    prov = set(provides)
    if "compute" in prov or any(k in low for k in ("companion", "jetson", "orin", "pi ", "raspberry")):
        if "jetson" in low or "orin" in low:
            return {
                "category": "compute",
                "rail": "12V_COMPUTE",
                "cruise_w": 7.5,
                "peak_w": 15.0,
                "bus_kind": "uart",
                "protocol": "MAVLink2 921600",
                "connector": "JST-GH 6-pin + XT30",
                "dims": (0.100, 0.079, 0.028),
            }
        if "zero" in low:
            return {
                "category": "compute",
                "rail": "5V_COMPUTE",
                "cruise_w": 1.4,
                "peak_w": 2.8,
                "bus_kind": "uart",
                "protocol": "MAVLink2 921600",
                "connector": "JST-GH 6-pin",
                "dims": (0.065, 0.030, 0.010),
            }
        return {
            "category": "compute",
            "rail": "5V_COMPUTE",
            "cruise_w": 4.5,
            "peak_w": 10.0,
            "bus_kind": "uart",
            "protocol": "MAVLink2 921600",
            "connector": "JST-GH 6-pin + USB-C",
            "dims": (0.085, 0.056, 0.018),
        }
    if "gnss" in prov or "gnss" in low or "gps" in low:
        return {
            "category": "sensor",
            "rail": "5V_FC",
            "cruise_w": 0.35,
            "peak_w": 0.5,
            "bus_kind": "uart+i2c" if "compass" in prov else "uart",
            "protocol": "UBX 115200 + I2C Mag" if "compass" in prov else "UBX 115200",
            "connector": "JST-GH 6-pin",
            "dims": (0.036, 0.036, 0.012),
        }
    if "radio.mesh" in prov or "mesh" in low or "telemetry" in low:
        return {
            "category": "radio",
            "rail": "5V_FC",
            "cruise_w": 1.2,
            "peak_w": 2.8,
            "bus_kind": "uart",
            "protocol": "SwarmNet Mesh / MAVLink 115200",
            "connector": "JST-GH 4-pin + SMA",
            "dims": (0.045, 0.028, 0.010),
        }
    if "radio.ranging" in prov or "uwb" in low:
        return {
            "category": "radio",
            "rail": "5V_FC",
            "cruise_w": 0.4,
            "peak_w": 0.8,
            "bus_kind": "uart",
            "protocol": "UWB TWR 115200",
            "connector": "JST-GH 4-pin + U.FL",
            "dims": (0.030, 0.022, 0.008),
        }
    if "sdr" in prov or "sdr" in low:
        return {
            "category": "payload",
            "rail": "5V_COMPUTE",
            "cruise_w": 2.2,
            "peak_w": 3.5,
            "bus_kind": "usb",
            "protocol": "USB 3.0 to Companion",
            "connector": "USB-C + SMA",
            "dims": (0.068, 0.040, 0.014),
        }
    if "camera.down" in prov or "camera.eo" in prov or "camera" in low or "skyring" in low:
        is_ring = "ring" in low or "360" in low or "camera.eo" in prov
        return {
            "category": "camera",
            "rail": "5V_COMPUTE",
            "cruise_w": 2.4 if is_ring else 0.9,
            "peak_w": 3.8 if is_ring else 1.5,
            "bus_kind": "csi_usb",
            "protocol": "USB3 / MIPI-CSI to Companion",
            "connector": "FFC / JST-GH 4-pin",
            "dims": (0.055, 0.055, 0.024) if is_ring else (0.032, 0.032, 0.018),
        }
    if "airspeed" in prov or "airspeed" in low or "pitot" in low:
        return {
            "category": "sensor",
            "rail": "5V_FC",
            "cruise_w": 0.15,
            "peak_w": 0.25,
            "bus_kind": "i2c",
            "protocol": "I2C MS4525DO / DroneCAN",
            "connector": "JST-GH 4-pin",
            "dims": (0.024, 0.018, 0.010),
        }
    return {
        "category": "payload",
        "rail": "5V_FC",
        "cruise_w": 0.5,
        "peak_w": 1.0,
        "bus_kind": "uart",
        "protocol": "Aux UART / I2C",
        "connector": "JST-GH 4-pin",
        "dims": (0.035, 0.025, 0.012),
    }


def _select_fc(model: Model, pwm_needed: int, uarts_needed: int, redundancy: str) -> dict:
    if redundancy == "minimal" or (model.mass_kg < 0.5 and pwm_needed <= 6 and uarts_needed <= 4):
        return {
            "spec": "F405 Mini Wing FC (5 UART, 1 I2C, 6 PWM, integrated 5V BEC)",
            "max_pwm": 6,
            "max_uart": 5,
            "max_can": 0,
            "cruise_w": 0.6,
            "peak_w": 1.0,
            "mass_g": 12.0,
            "dims": (0.032, 0.026, 0.008),
        }
    if redundancy == "dual" or model.type == "quadplane" or pwm_needed > 10 or uarts_needed > 6:
        return {
            "spec": "H743 VTOL / Redundant FC (8 UART, 2 DroneCAN, 2 I2C, 14 PWM, triple IMU)",
            "max_pwm": 14,
            "max_uart": 8,
            "max_can": 2,
            "cruise_w": 1.4,
            "peak_w": 2.2,
            "mass_g": 48.0,
            "dims": (0.054, 0.038, 0.016),
        }
    return {
        "spec": "H743 Wing FC (7 UART, 2 DroneCAN, 2 I2C, 11 PWM, dual IMU)",
        "max_pwm": 11,
        "max_uart": 7,
        "max_can": 2,
        "cruise_w": 1.1,
        "peak_w": 1.8,
        "mass_g": 36.0,
        "dims": (0.048, 0.032, 0.014),
    }


def _declared_esc_ratings(model: Model) -> list[tuple[str, int]]:
    """Parse explicit on-board ESC ratings (e.g. ``'two 20 A ESCs'``, ``'30 A ESC'``)."""
    found: list[tuple[str, int]] = []
    names = [m.name for m in model.masses] + [c.name for c in model.components]
    for label in names:
        m = _ESC_RATING_RE.search(label)
        if m:
            found.append((label, int(m.group(1))))
    return found


def _standard_esc_rating(amps: float) -> int:
    for rating in (12, 20, 30, 40, 50, 60, 80, 100, 120, 160):
        if rating >= amps * 1.3:
            return rating
    return int(math.ceil(amps * 1.3 / 20.0) * 20)


def _standard_bec_rating(amps: float) -> float:
    for rating in (2.0, 3.0, 5.0, 8.0, 10.0, 15.0, 20.0):
        if rating >= amps * 1.4:
            return rating
    return round(math.ceil(amps * 1.4), 1)


def generate_electronics(
    model: Model,
    *,
    autopilot: str = "",
    redundancy: str = "auto",
    pin_overrides: dict[str, str] | None = None,
) -> ElectronicsDesign:
    """Generate a full avionics, power-tree, pinout, and 3D wire-harness design for ``model``."""
    ap = (autopilot or model.autopilot or "ardupilot").strip().lower()
    if ap in ("", "undecided"):
        ap = "ardupilot"
    red = redundancy.strip().lower()
    if red == "auto":
        if model.mass_kg < 0.5:
            red = "minimal"
        elif model.type == "quadplane" or model.mass_kg >= 5.0:
            red = "dual"
        else:
            red = "standard"

    # Extract real 3D part locations from geometry.build(model)
    geo_parts = geometry.build(model)
    geo_motors = [p for p in geo_parts if p.group == "propulsion" and p.kind == "motor"]
    geo_props = [p for p in geo_parts if p.group == "propulsion" and p.kind == "prop"]
    geo_rotors = [p for p in geo_parts if p.group == "propulsion" and p.kind == "rotor"]
    geo_controls = [p for p in geo_parts if p.kind == "control"]
    geo_internals = {p.name: _part_center(p) for p in geo_parts if p.group == "internal"}
    cad_actions_map = actuate.actions(model, geo_parts)
    ref_to_part: dict[str, str] = {}

    prop_peak_w = model.propulsion.max_power_w if model.propulsion else 0.0
    lift_peak_w = model.lift_rotors.max_power_w if model.lift_rotors else 0.0
    # Worst-case simultaneous transition/climb peak: all lift rotors + cruise propulsion
    total_prop_peak_w = round(lift_peak_w + prop_peak_w, 1)
    prop_cruise_w = round(
        max(15.0, 0.28 * prop_peak_w + (0.05 * lift_peak_w if prop_peak_w == 0 else 0.0)),
        1,
    )

    servos = _control_actuators(model)
    lift_count = len(geo_rotors) if geo_rotors else (model.lift_rotors.count if model.lift_rotors else 0)
    cruise_motor_count = len(geo_motors) if geo_motors else (1 if model.propulsion else 0)
    pwm_needed = lift_count + cruise_motor_count + len(servos)

    fc_comp = next(
        (c for c in model.components if c.id == "fc" or "flight controller" in c.name.lower()),
        None,
    )
    other_comps = [c for c in model.components if c is not fc_comp]
    comp_meta = [(c, _classify_component(c.id, c.name, c.provides)) for c in other_comps]

    uarts_needed = 1 + (0 if red == "minimal" else 1)
    for _, meta in comp_meta:
        if "uart" in meta["bus_kind"]:
            uarts_needed += 1
    if red == "dual":
        uarts_needed += 1

    fc_info = _select_fc(model, pwm_needed, uarts_needed, red)
    has_compute = any(m["category"] == "compute" for _, m in comp_meta)
    compute_rail = next(
        (m["rail"] for _, m in comp_meta if m["category"] == "compute"),
        "5V_COMPUTE",
    )

    bat_name = model.battery.name if model.battery and model.battery.name else "battery"
    bat_pos = geo_internals.get(bat_name, (model.battery.x if model.battery else model.cg_x, 0.0, 0.0))
    fc_pos = (
        geo_internals.get(fc_comp.name, (fc_comp.x, 0.0, 0.012))
        if fc_comp
        else (round(bat_pos[0] + 0.06, 3), 0.0, 0.012)
    )
    spine_z = round(fc_pos[2], 4)
    pdb_pos = (round((bat_pos[0] + fc_pos[0]) * 0.5, 4), 0.0, round(spine_z - 0.008, 4))

    est_av_cruise = fc_info["cruise_w"] + sum(m["cruise_w"] for _, m in comp_meta) + sum(
        s["cruise_w"] for s in servos
    )
    est_av_peak = fc_info["peak_w"] + sum(m["peak_w"] for _, m in comp_meta) + sum(
        s["peak_w"] for s in servos
    )
    pack = _infer_pack(model, total_prop_peak_w + est_av_peak, prop_cruise_w + est_av_cruise)

    devices: list[Device] = []
    wires: list[WireRun] = []
    pinout: list[PinMapping] = []
    findings: list[ElectricalFinding] = []
    burst_wires: list[tuple[WireRun, float]] = []
    wire_seq = 0

    def add_wire(
        net: str,
        kind: str,
        src: Device,
        dst: Device,
        conductors: int,
        current_a: float,
        voltage_v: float,
        connector: str,
        max_vdrop_pct: float = 2.0,
        min_awg: int = 26,
    ) -> WireRun:
        nonlocal wire_seq
        wire_seq += 1
        pts = _route_points((src.x, src.y, src.z), (dst.x, dst.y, dst.z), spine_z=spine_z)
        length = round(_polyline_length(pts) * ROUTING_SLACK, 3)
        awg, vdrop_v, vdrop_pct, loss_w, burst = _select_awg(
            current_a, length, voltage_v, max_vdrop_pct, min_awg=min_awg
        )
        mass_g = _wire_mass_g(awg, length, conductors)
        w = WireRun(
            id=f"W{wire_seq:02d}",
            net=net,
            kind=kind,
            src_ref=src.ref,
            dst_ref=dst.ref,
            conductors=conductors,
            awg=awg,
            current_a=round(current_a, 2),
            length_m=length,
            vdrop_v=vdrop_v,
            vdrop_pct=vdrop_pct,
            loss_w=loss_w,
            mass_g=mass_g,
            connector=connector,
            waypoints=pts,
        )
        wires.append(w)
        if burst and kind == "power":
            burst_wires.append((w, _chassis_ampacity(awg)))
        return w

    # 1. Battery, Power Module, PDB, BECs, Flight Controller
    bat_dev = Device(
        ref="BAT1",
        category="battery",
        name=bat_name,
        spec=f"{pack.cells}S {pack.capacity_ah:.2f} Ah {pack.chemistry.upper()} ({pack.nominal_v:.1f} V)",
        rail="VBAT",
        cruise_w=0.0,
        peak_w=0.0,
        mass_g=round((model.battery.kg if model.battery else 0.25) * 1000.0, 1),
        connector=pack.connector,
        bus="VBAT Source",
        x=bat_pos[0],
        y=bat_pos[1],
        z=bat_pos[2],
        dims_m=(0.11, 0.048, 0.036) if model.mass_kg >= 0.8 else (0.055, 0.025, 0.018),
    )
    devices.append(bat_dev)

    pm_dev = Device(
        ref="PM1",
        category="power",
        name="Power module & current sensor" + (" (dual)" if red == "dual" else ""),
        spec=f"{int(max(30, math.ceil(pack.peak_current_a * 1.25)))} A hall sensor + 5V/3A FC BEC",
        rail="VBAT",
        cruise_w=0.4,
        peak_w=0.8,
        mass_g=32.0 if red == "dual" else (12.0 if red == "minimal" else 22.0),
        connector=pack.connector,
        bus="I2C / Analog V/I sense",
        x=round(bat_pos[0] + 0.03, 4),
        y=0.0,
        z=pdb_pos[2],
        dims_m=(0.038, 0.028, 0.012),
    )
    devices.append(pm_dev)
    add_wire("VBAT_IN", "power", bat_dev, pm_dev, 2, pack.peak_current_a, pack.min_v, pack.connector, 1.5)

    pdb_dev = Device(
        ref="PDB1",
        category="power",
        name="Power distribution board",
        spec=(
            f"{pack.cells}S {int(max(40, math.ceil(pack.peak_current_a * 1.25)))} A "
            "PDB w/ TVS + 1000uF ESR cap"
        ),
        rail="VBAT",
        cruise_w=0.2,
        peak_w=0.5,
        mass_g=28.0 if lift_count >= 4 else (8.0 if red == "minimal" else 16.0),
        connector="Solder pads / " + pack.connector,
        bus="VBAT Bus",
        x=pdb_pos[0],
        y=pdb_pos[1],
        z=pdb_pos[2],
        dims_m=(0.048, 0.048, 0.008) if lift_count >= 4 else (0.036, 0.036, 0.006),
    )
    devices.append(pdb_dev)
    add_wire("VBAT_BUS", "power", pm_dev, pdb_dev, 2, pack.peak_current_a, pack.min_v, pack.connector, 1.5)

    fc_dev = Device(
        ref="FC1",
        category="fc",
        name=fc_comp.name if fc_comp else "Flight controller",
        spec=fc_info["spec"],
        rail="5V_FC",
        cruise_w=fc_info["cruise_w"],
        peak_w=fc_info["peak_w"],
        mass_g=round(fc_comp.kg * 1000.0, 1) if fc_comp and fc_comp.kg > 0 else fc_info["mass_g"],
        connector="JST-GH 6-pin",
        bus=f"{ap.upper()} Core",
        x=fc_pos[0],
        y=fc_pos[1],
        z=fc_pos[2],
        dims_m=fc_info["dims"],
        provides=fc_comp.provides if fc_comp else ("imu", "baro", "compass"),
    )
    devices.append(fc_dev)

    servo_cruise_w = sum(s["cruise_w"] for s in servos)
    servo_peak_w = sum(s["peak_w"] for s in servos)
    servo_v = 5.5 if model.mass_kg >= 1.5 else 5.0
    servo_bec_rated = _standard_bec_rating(servo_peak_w / servo_v) if servos else 3.0
    if servos:
        bec_servo = Device(
            ref="BEC1",
            category="power",
            name="Servo rail UBEC (isolated)",
            spec=f"{servo_v:.1f}V {servo_bec_rated:.0f}A switching UBEC (isolated from FC)",
            rail="VBAT",
            cruise_w=round(servo_cruise_w * 0.12, 2),
            peak_w=round(servo_peak_w * 0.14, 2),
            mass_g=18.0 if servo_bec_rated >= 8.0 else 10.0,
            connector="XT30 / JR 3-pin",
            bus="5V_SERVO Rail",
            x=round(fc_pos[0] + 0.03, 4),
            y=0.018,
            z=spine_z,
            dims_m=(0.034, 0.022, 0.010),
        )
        devices.append(bec_servo)
        add_wire(
            "VBAT_BEC_SERVO",
            "power",
            pdb_dev,
            bec_servo,
            2,
            max(0.5, servo_peak_w / max(pack.min_v * 0.88, 1.0)),
            pack.min_v,
            "JST-VH / Solder",
            2.0,
            min_awg=22,
        )
        add_wire(
            "5V_SERVO_BUS",
            "power",
            bec_servo,
            fc_dev,
            2,
            servo_peak_w / servo_v,
            servo_v,
            "JR 3-pin (x2)",
            2.5,
            min_awg=22,
        )

    bec_comp: Device | None = None
    comp_rail_v = 12.0 if compute_rail == "12V_COMPUTE" else 5.0
    comp_consumers_w = sum(m["peak_w"] for _, m in comp_meta if m["rail"] in ("12V_COMPUTE", "5V_COMPUTE"))
    if has_compute:
        comp_rated = _standard_bec_rating(comp_consumers_w / comp_rail_v)
        bec_comp = Device(
            ref="BEC2",
            category="power",
            name="Compute & payload regulator",
            spec=f"{comp_rail_v:.0f}V {comp_rated:.0f}A high-efficiency buck converter",
            rail="VBAT",
            cruise_w=round(comp_consumers_w * 0.08, 2),
            peak_w=round(comp_consumers_w * 0.12, 2),
            mass_g=24.0 if comp_rail_v >= 12.0 else 14.0,
            connector="XT30 / JST-GH",
            bus=compute_rail,
            x=round(pdb_pos[0] - 0.02, 4),
            y=-0.018,
            z=spine_z,
            dims_m=(0.042, 0.026, 0.012),
        )
        devices.append(bec_comp)
        add_wire(
            "VBAT_BEC_COMP",
            "power",
            pdb_dev,
            bec_comp,
            2,
            max(0.5, comp_consumers_w / max(pack.min_v * 0.90, 1.0)),
            pack.min_v,
            "XT30",
            2.0,
            min_awg=22,
        )

    fc_5v_peak_w = fc_info["peak_w"] + sum(m["peak_w"] for _, m in comp_meta if m["rail"] == "5V_FC") + 0.6
    add_wire(
        "5V_FC_POWER",
        "power",
        pm_dev,
        fc_dev,
        6,
        fc_5v_peak_w / 5.0,
        5.0,
        "JST-GH 6-pin (5V+V+I)",
        2.5,
        min_awg=24,
    )

    # 2. VTOL Lift ESCs + Motors (positioned from geometry.build rotors)
    pwm_ch = 0
    esc_idx = 0
    motor_idx = 0
    required_esc_currents: list[tuple[str, float]] = []

    if model.lift_rotors and lift_count > 0:
        lr = model.lift_rotors
        per_motor_w = lr.max_power_w / lift_count
        per_motor_a = per_motor_w / max(pack.min_v, 1.0)
        phase_a = per_motor_a * 1.05  # phase RMS >= DC bus current under PWM switching
        esc_rating = _standard_esc_rating(per_motor_a)
        rotor_centers = [_part_center(p) for p in geo_rotors] if geo_rotors else []
        for i in range(lift_count):
            pwm_ch += 1
            esc_idx += 1
            motor_idx += 1
            if i < len(rotor_centers):
                mx, my, mz = rotor_centers[i]
                tag = f"{'F' if mx < fc_pos[0] else 'R'}{'R' if my >= 0 else 'L'}"
            else:
                mx, my, mz, tag = fc_pos[0], (0.35 if i % 2 == 0 else -0.35), spine_z + 0.02, f"L{i + 1}"
            fn = 33 + (i % 4)
            esc_x = round(mx + (0.05 if mx < pdb_pos[0] else -0.05), 4)
            esc_dev = Device(
                ref=f"ESC{esc_idx}",
                category="esc",
                name=f"Lift ESC {i + 1} ({tag})",
                spec=f"{esc_rating}A {pack.cells}S BLHeli_32 DShot600 ESC",
                rail="VBAT",
                cruise_w=0.0,
                peak_w=round(per_motor_w * 0.05, 1),
                mass_g=round(max(12.0, esc_rating * 0.55), 1),
                connector="MR30 / Solder",
                bus=f"PWM{pwm_ch} (DShot600)",
                x=esc_x,
                y=round(my * 0.78, 4),
                z=mz,
                dims_m=(0.036, 0.018, 0.008),
            )
            mot_dev = Device(
                ref=f"M{motor_idx}",
                category="motor",
                name=f"Lift motor {i + 1} ({tag})",
                spec=f"{per_motor_w:.0f}W brushless ({lr.diameter_m * 39.37:.0f} in prop)",
                rail="VBAT",
                cruise_w=0.0,
                peak_w=round(per_motor_w, 1),
                mass_g=round(max(45.0, per_motor_w * 0.14), 1),
                connector="3-phase MR30",
                bus=f"3-phase from {esc_dev.ref}",
                x=mx,
                y=my,
                z=mz,
                dims_m=(0.042, 0.042, 0.032),
            )
            devices.extend([esc_dev, mot_dev])
            if i < len(geo_rotors):
                ref_to_part[esc_dev.ref] = geo_rotors[i].name
                ref_to_part[mot_dev.ref] = geo_rotors[i].name
            required_esc_currents.append((esc_dev.ref, per_motor_a))
            add_wire(
                f"VBAT_{esc_dev.ref}", "power", pdb_dev, esc_dev, 2, per_motor_a, pack.min_v, "Solder", 2.0
            )
            add_wire(
                f"PHASE_{mot_dev.ref}", "power", esc_dev, mot_dev, 3, phase_a, pack.min_v, "MR30 3-pin", 2.0
            )
            add_wire(
                f"DSHOT_M{pwm_ch}", "bus", fc_dev, esc_dev, 2, 0.05, 5.0, "JST-SH 2-pin", 5.0, min_awg=26
            )
            pinout.append(
                PinMapping(
                    port=f"PWM{pwm_ch}",
                    protocol="DShot600",
                    target_ref=esc_dev.ref,
                    target_name=mot_dev.name,
                    ardupilot_param=f"SERVO{pwm_ch}_FUNCTION={fn}",
                )
            )

    # 3. Cruise Propulsion ESCs + Motors (1 per motor part in geometry.build!)
    if model.propulsion:
        p = model.propulsion
        n_mot = max(1, len(geo_motors))
        motor_centers = (
            [_part_center(mp) for mp in geo_motors]
            if geo_motors
            else [(0.03, 0.0, spine_z)]
        )
        per_mot_peak_w = p.max_power_w / n_mot
        per_mot_cruise_w = prop_cruise_w / n_mot
        per_mot_a = per_mot_peak_w / max(pack.min_v, 1.0)
        phase_a = per_mot_a * 1.05  # phase RMS >= DC bus current
        esc_rating = _standard_esc_rating(per_mot_a)
        for i, (mx, my, mz) in enumerate(motor_centers, start=1):
            pwm_ch += 1
            esc_idx += 1
            motor_idx += 1
            side_tag = "" if n_mot == 1 else (" (R)" if my >= 0 else " (L)")
            # Place ESC inboard in nacelle/fuselage near motor (keeps phase leads tidy)
            if abs(my) > 0.05:
                esc_pos = (round(mx + 0.035, 4), round(my * 0.82, 4), mz)
            else:
                esc_pos = (round(mx + (0.06 if mx < pdb_pos[0] else -0.06), 4), my, mz)
            esc_dev = Device(
                ref=f"ESC{esc_idx}",
                category="esc",
                name=f"Cruise ESC{'' if n_mot == 1 else f' {i}'}{side_tag}",
                spec=f"{esc_rating}A {pack.cells}S BLHeli_32 / Telemetry ESC",
                rail="VBAT",
                cruise_w=round(per_mot_cruise_w * 0.05, 2),
                peak_w=round(per_mot_peak_w * 0.05, 1),
                mass_g=round(max(10.0, esc_rating * 0.65), 1),
                connector=_connector_for_current(per_mot_a),
                bus=f"PWM{pwm_ch} (DShot300 / PWM)",
                x=esc_pos[0],
                y=esc_pos[1],
                z=esc_pos[2],
                dims_m=(0.042, 0.022, 0.010),
            )
            mot_dev = Device(
                ref=f"M{motor_idx}",
                category="motor",
                name=f"Cruise motor{'' if n_mot == 1 else f' {i}'}{side_tag}"
                + (f" ({p.motor})" if p.motor else ""),
                spec=f"{per_mot_peak_w:.0f}W · {p.static_thrust_n / n_mot:.1f} N"
                + (f" · {p.prop}" if p.prop else ""),
                rail="VBAT",
                cruise_w=round(per_mot_cruise_w, 2),
                peak_w=round(per_mot_peak_w, 1),
                mass_g=round(max(24.0, per_mot_peak_w * 0.22), 1),
                connector="3.5mm bullets / MR30",
                bus=f"3-phase from {esc_dev.ref}",
                x=mx,
                y=my,
                z=mz,
                dims_m=(0.036, 0.036, 0.034),
            )
            devices.extend([esc_dev, mot_dev])
            if i - 1 < len(geo_props):
                ref_to_part[esc_dev.ref] = geo_props[i - 1].name
                ref_to_part[mot_dev.ref] = geo_props[i - 1].name
            required_esc_currents.append((esc_dev.ref, per_mot_a))
            add_wire(
                f"VBAT_{esc_dev.ref}",
                "power",
                pdb_dev,
                esc_dev,
                2,
                per_mot_a,
                pack.min_v,
                _connector_for_current(per_mot_a),
                2.0,
            )
            add_wire(
                f"PHASE_{mot_dev.ref}",
                "power",
                esc_dev,
                mot_dev,
                3,
                phase_a,
                pack.min_v,
                "3.5mm bullets",
                2.0,
            )
            thr_net = "PWM_THROTTLE" if n_mot == 1 else f"PWM_THROTTLE_{i}"
            add_wire(thr_net, "bus", fc_dev, esc_dev, 2, 0.05, 5.0, "JR / JST-SH", 5.0, min_awg=26)
            thr_fn = 70 if n_mot == 1 else (74 if my >= 0 else 73)
            pinout.append(
                PinMapping(
                    port=f"PWM{pwm_ch}",
                    protocol="DShot300 / PWM",
                    target_ref=esc_dev.ref,
                    target_name=mot_dev.name,
                    ardupilot_param=f"SERVO{pwm_ch}_FUNCTION={thr_fn}",
                )
            )

    # 4. Control Surface Servos (matched 1-to-1 to geometry.build control part names)
    used_ctrl_parts: set[str] = set()
    for i, s in enumerate(servos, start=1):
        pwm_ch += 1
        sx, sy, sz = s["pos"]
        want_ctrl = s["ctrl"]
        want_side = {"L": -1, "R": 1}.get(s["side"], 0)
        matched_part = None
        for cp in geo_controls:
            if cp.name in used_ctrl_parts:
                continue
            c_kind = str(cp.meta.get("control", "")).lower()
            c_side = 1 if cp.name.endswith("(right)") else (-1 if cp.name.endswith("(left)") else 0)
            if c_kind == want_ctrl and c_side == want_side:
                matched_part = cp
                break
        if matched_part is not None:
            used_ctrl_parts.add(matched_part.name)
            ref_to_part[f"SRV{i}"] = matched_part.name
        srv_dev = Device(
            ref=f"SRV{i}",
            category="servo",
            name=s["label"],
            spec=s["spec"],
            rail="5V_SERVO",
            cruise_w=s["cruise_w"],
            peak_w=s["peak_w"],
            mass_g=s["mass_g"],
            connector="JR 3-pin",
            bus=f"PWM{pwm_ch} (50Hz)",
            x=sx,
            y=sy,
            z=sz,
            dims_m=(0.024, 0.012, 0.024),
        )
        devices.append(srv_dev)
        add_wire(
            f"SERVO_{i}_{s['ctrl'].upper()}_{s['side']}",
            "servo",
            fc_dev,
            srv_dev,
            3,
            s["peak_w"] / servo_v,
            servo_v,
            "JR 3-pin",
            3.0,
            min_awg=26,
        )
        pinout.append(
            PinMapping(
                port=f"PWM{pwm_ch}",
                protocol="PWM 50 Hz",
                target_ref=srv_dev.ref,
                target_name=srv_dev.name,
                ardupilot_param=f"SERVO{pwm_ch}_FUNCTION={s['fn']}",
            )
        )

    # 5. RC Receiver
    uart_idx = 0
    i2c_idx = 0
    usb_idx = 0

    def next_uart() -> str:
        nonlocal uart_idx
        uart_idx += 1
        return f"UART{uart_idx}"

    rc_port = next_uart()
    rc_dev = Device(
        ref="RX1",
        category="radio",
        name="RC safety receiver (ELRS 900/2.4 GHz)",
        spec="ExpressLRS diversity receiver (CRSF)",
        rail="5V_FC",
        cruise_w=0.3,
        peak_w=0.6,
        mass_g=4.0,
        connector="JST-GH 4-pin + U.FL",
        bus=f"{rc_port} (CRSF 420k)",
        x=round(fc_pos[0] + 0.04, 4),
        y=-0.012,
        z=round(spine_z + 0.008, 4),
        dims_m=(0.020, 0.014, 0.005),
    )
    devices.append(rc_dev)
    add_wire(f"{rc_port}_RC", "bus", fc_dev, rc_dev, 4, 0.12, 5.0, "JST-GH 4-pin", 5.0, min_awg=28)
    pinout.append(
        PinMapping(
            port=rc_port,
            protocol="CRSF 420000",
            target_ref=rc_dev.ref,
            target_name=rc_dev.name,
            ardupilot_param=f"SERIAL{uart_idx}_PROTOCOL=23",
        )
    )

    # 6. Model Components (using geometry.build internal positions where available)
    compute_dev: Device | None = None
    ordered_meta = sorted(comp_meta, key=lambda pair: 0 if pair[1]["category"] == "compute" else 1)
    for idx, (comp, meta) in enumerate(ordered_meta, start=1):
        bus_kind = meta["bus_kind"]
        ref = f"U{idx}"
        bus_desc = meta["protocol"]
        port_label = ""
        ap_param = ""
        if "uart" in bus_kind:
            port_label = next_uart()
            bus_desc = f"{port_label} ({meta['protocol']})"
            if meta["category"] == "compute":
                ap_param = f"SERIAL{uart_idx}_PROTOCOL=2"
            elif "gnss" in comp.provides or "gnss" in comp.id.lower():
                ap_param = f"SERIAL{uart_idx}_PROTOCOL=5"
            elif "radio.mesh" in comp.provides:
                ap_param = f"SERIAL{uart_idx}_PROTOCOL=2"
            else:
                ap_param = f"SERIAL{uart_idx}_PROTOCOL=1"
        elif bus_kind == "i2c":
            i2c_idx += 1
            port_label = f"I2C{i2c_idx}"
            bus_desc = f"{port_label} ({meta['protocol']})"
            ap_param = "ARSPD_BUS=1"
        elif bus_kind in ("usb", "csi_usb"):
            usb_idx += 1
            port_label = f"USB{usb_idx}" if bus_kind == "usb" else f"CSI/USB{usb_idx}"
            bus_desc = f"{port_label} ({meta['protocol']})"
            ap_param = "# Companion bus"

        rail = meta["rail"]
        if rail in ("12V_COMPUTE", "5V_COMPUTE") and bec_comp is None:
            rail = "5V_FC"

        default_z = (
            round(spine_z + 0.015, 4)
            if "gnss" in comp.provides
            else (round(spine_z - 0.018, 4) if "camera.down" in comp.provides else spine_z)
        )
        cpos = geo_internals.get(comp.name, (round(comp.x, 4), 0.0, default_z))
        dev = Device(
            ref=ref,
            category=meta["category"],
            name=comp.name or comp.id,
            spec=f"{comp.name} ({', '.join(comp.provides) if comp.provides else meta['category']})",
            rail=rail,
            cruise_w=meta["cruise_w"],
            peak_w=meta["peak_w"],
            mass_g=round(comp.kg * 1000.0, 1) if comp.kg > 0 else 25.0,
            connector=meta["connector"],
            bus=bus_desc,
            x=cpos[0],
            y=cpos[1],
            z=cpos[2],
            dims_m=meta["dims"],
            provides=comp.provides,
        )
        devices.append(dev)
        if meta["category"] == "compute":
            compute_dev = dev

        if meta["category"] == "compute" and bec_comp is not None:
            add_wire(
                f"{rail}_{dev.ref}",
                "power",
                bec_comp,
                dev,
                2,
                dev.peak_w / comp_rail_v,
                comp_rail_v,
                "XT30 / USB-C",
                2.5,
                min_awg=22,
            )
            add_wire(
                f"{port_label}_MAVLINK", "bus", fc_dev, dev, 4, 0.05, 5.0, "JST-GH 6-pin", 5.0, min_awg=26
            )
        elif bus_kind in ("usb", "csi_usb") and compute_dev is not None:
            add_wire(
                f"{port_label}_{dev.ref}",
                "bus",
                compute_dev,
                dev,
                4,
                dev.peak_w / 5.0,
                5.0,
                meta["connector"],
                3.0,
                min_awg=24,
            )
        else:
            src_dev = bec_comp if (rail in ("12V_COMPUTE", "5V_COMPUTE") and bec_comp) else fc_dev
            cond = 6 if bus_kind == "uart+i2c" else 4
            add_wire(
                f"{port_label or 'BUS'}_{dev.ref}",
                "bus",
                src_dev,
                dev,
                cond,
                dev.peak_w / (comp_rail_v if src_dev is bec_comp else 5.0),
                comp_rail_v if src_dev is bec_comp else 5.0,
                meta["connector"],
                3.0,
                min_awg=26,
            )

        if port_label:
            pinout.append(
                PinMapping(
                    port=port_label,
                    protocol=meta["protocol"],
                    target_ref=dev.ref,
                    target_name=dev.name,
                    ardupilot_param=ap_param,
                )
            )
        if bus_kind == "uart+i2c":
            i2c_idx += 1
            pinout.append(
                PinMapping(
                    port=f"I2C{i2c_idx}",
                    protocol="I2C Compass (400 kHz)",
                    target_ref=dev.ref,
                    target_name=f"{dev.name} magnetometer",
                    ardupilot_param="COMPASS_EXTERNAL=1",
                )
            )

    if red == "dual":
        p2 = next_uart()
        gnss2 = Device(
            ref="GNSS2",
            category="sensor",
            name="Secondary GNSS / DroneCAN mag",
            spec="M10 DroneCAN GNSS + IST8310 compass (redundant)",
            rail="5V_FC",
            cruise_w=0.4,
            peak_w=0.6,
            mass_g=24.0,
            connector="JST-GH 4-pin (CAN)",
            bus=f"CAN1 / {p2}",
            x=round(fc_pos[0] + 0.14, 4),
            y=0.0,
            z=round(spine_z + 0.02, 4),
            dims_m=(0.036, 0.036, 0.012),
            provides=("gnss", "compass"),
        )
        devices.append(gnss2)
        add_wire("CAN1_GNSS2", "bus", fc_dev, gnss2, 4, 0.15, 5.0, "JST-GH 4-pin", 3.0, min_awg=26)
        pinout.append(
            PinMapping(
                port="CAN1",
                protocol="DroneCAN 1 Mbps",
                target_ref=gnss2.ref,
                target_name=gnss2.name,
                ardupilot_param="CAN_P1_DRIVER=1",
            )
        )

    # 7. Aggregate Power Rails
    rail_buckets: dict[str, list[Device]] = {}
    for d in devices:
        if d.category == "battery":
            continue
        rail_buckets.setdefault(d.rail, []).append(d)

    rails: list[PowerRail] = []
    vbat_cruise = prop_cruise_w + sum(
        d.cruise_w for d in devices if d.category not in ("battery", "motor")
    )
    vbat_peak = total_prop_peak_w + sum(
        d.peak_w for d in devices if d.category not in ("battery", "motor", "esc")
    )
    vbat_peak_a = vbat_peak / max(pack.min_v, 1.0)
    vbat_rated = max(30.0, math.ceil(pack.peak_current_a * 1.25))
    rails.append(
        PowerRail(
            name="VBAT",
            voltage_v=pack.nominal_v,
            cruise_w=round(vbat_cruise, 1),
            peak_w=round(vbat_peak, 1),
            cruise_a=round(vbat_cruise / pack.nominal_v, 2),
            peak_a=round(vbat_peak_a, 2),
            regulator=(
                f"Direct {pack.cells}S bus via {pm_dev.ref} "
                f"({pack.connector}, sized at {pack.min_v:.1f}V)"
            ),
            rated_a=round(vbat_rated, 1),
            headroom_pct=round(100.0 * (vbat_rated - vbat_peak_a) / vbat_rated, 1),
            consumers=tuple(d.ref for d in devices if d.rail == "VBAT" and d.category != "battery"),
        )
    )

    fc_devs = rail_buckets.get("5V_FC", [])
    fc_c_w = sum(d.cruise_w for d in fc_devs)
    fc_p_w = sum(d.peak_w for d in fc_devs)
    fc_rated = _standard_bec_rating(fc_p_w / 5.0)
    rails.append(
        PowerRail(
            name="5V_FC",
            voltage_v=5.0,
            cruise_w=round(fc_c_w, 2),
            peak_w=round(fc_p_w, 2),
            cruise_a=round(fc_c_w / 5.0, 2),
            peak_a=round(fc_p_w / 5.0, 2),
            regulator=f"5V {fc_rated:.0f}A flight-critical BEC ({pm_dev.ref})",
            rated_a=fc_rated,
            headroom_pct=round(100.0 * (fc_rated - fc_p_w / 5.0) / fc_rated, 1),
            consumers=tuple(d.ref for d in fc_devs),
        )
    )

    if servos:
        srv_devs = rail_buckets.get("5V_SERVO", [])
        rails.append(
            PowerRail(
                name="5V_SERVO",
                voltage_v=servo_v,
                cruise_w=round(servo_cruise_w, 2),
                peak_w=round(servo_peak_w, 2),
                cruise_a=round(servo_cruise_w / servo_v, 2),
                peak_a=round(servo_peak_w / servo_v, 2),
                regulator=f"{servo_v:.1f}V {servo_bec_rated:.0f}A isolated servo UBEC (BEC1)",
                rated_a=servo_bec_rated,
                headroom_pct=round(100.0 * (servo_bec_rated - servo_peak_w / servo_v) / servo_bec_rated, 1),
                consumers=tuple(d.ref for d in srv_devs),
            )
        )

    if has_compute and bec_comp is not None:
        c_devs = [d for d in devices if d.rail in ("12V_COMPUTE", "5V_COMPUTE")]
        c_cw = sum(d.cruise_w for d in c_devs)
        c_pw = sum(d.peak_w for d in c_devs)
        c_rated = _standard_bec_rating(c_pw / comp_rail_v)
        rails.append(
            PowerRail(
                name=compute_rail,
                voltage_v=comp_rail_v,
                cruise_w=round(c_cw, 2),
                peak_w=round(c_pw, 2),
                cruise_a=round(c_cw / comp_rail_v, 2),
                peak_a=round(c_pw / comp_rail_v, 2),
                regulator=f"{comp_rail_v:.0f}V {c_rated:.0f}A buck (BEC2)",
                rated_a=c_rated,
                headroom_pct=round(100.0 * (c_rated - c_pw / comp_rail_v) / c_rated, 1),
                consumers=tuple(d.ref for d in c_devs),
            )
        )

    # 8. Electrical Rules Check (ERC)
    if pwm_ch > fc_info["max_pwm"]:
        findings.append(
            ElectricalFinding(
                "error",
                "ERC_PWM_OVERFLOW",
                f"Needs {pwm_ch} PWM/DShot outputs but selected FC provides {fc_info['max_pwm']}.",
            )
        )
    if uart_idx > fc_info["max_uart"]:
        findings.append(
            ElectricalFinding(
                "error",
                "ERC_UART_OVERFLOW",
                f"Needs {uart_idx} UARTs but selected FC provides {fc_info['max_uart']}.",
            )
        )

    # C-rate check at loaded-empty voltage (V_empty_loaded)
    c_warn, c_err = (6.0, 10.0) if pack.chemistry == "li-ion" else (25.0, 40.0)
    if pack.peak_c_rate > c_err:
        findings.append(
            ElectricalFinding(
                "error",
                "ERC_C_RATE",
                f"Worst-case discharge {pack.peak_c_rate:.1f}C ({pack.peak_current_a:.0f} A at "
                f"{pack.min_v:.1f} V loaded-empty) exceeds {pack.chemistry.upper()} hard limit "
                f"({c_err:.0f}C); switch to LiPo, higher capacity, or higher cell count.",
            )
        )
    elif pack.peak_c_rate > c_warn:
        findings.append(
            ElectricalFinding(
                "warning",
                "ERC_C_RATE",
                f"Worst-case discharge {pack.peak_c_rate:.1f}C ({pack.peak_current_a:.0f} A at "
                f"{pack.min_v:.1f} V loaded-empty) exceeds continuous {pack.chemistry.upper()} "
                f"limit ({c_warn:.0f}C).",
            )
        )

    # Verify declared on-board ESC ratings (e.g. "two 20 A ESCs", "30 A ESC")
    if required_esc_currents:
        max_req_esc_a = max(a for _, a in required_esc_currents)
        for esc_label, board_a in _declared_esc_ratings(model):
            if board_a < max_req_esc_a:
                findings.append(
                    ElectricalFinding(
                        "error",
                        "ERC_ESC_RATING",
                        f"On-board {esc_label!r} ({board_a} A) is below peak loaded-empty current "
                        f"({max_req_esc_a:.1f} A).",
                    )
                )
            elif board_a < max_req_esc_a * 1.25:
                findings.append(
                    ElectricalFinding(
                        "warning",
                        "ERC_ESC_MARGIN",
                        f"On-board {esc_label!r} ({board_a} A) has < 25% margin over peak "
                        f"loaded-empty current ({max_req_esc_a:.1f} A).",
                    )
                )

    for w in wires:
        if w.kind == "power" and w.vdrop_pct > 2.5:
            findings.append(
                ElectricalFinding(
                    "warning",
                    "ERC_VDROP",
                    f"Wire {w.id} ({w.net}, {w.awg} AWG, {w.length_m:.2f} m) drops {w.vdrop_pct:.1f}%.",
                )
            )

    if burst_wires:
        worst_w, chassis_a = max(burst_wires, key=lambda pair: pair[0].current_a)
        findings.append(
            ElectricalFinding(
                "info",
                "ERC_WIRE_BURST",
                f"High-current power leads ({len(burst_wires)} runs, e.g. {worst_w.id} "
                f"{worst_w.awg} AWG at {worst_w.current_a:.0f} A) use 200 C silicone burst / "
                f"free-air ratings (conservative enclosed-chassis rating is {chassis_a:.0f} A).",
            )
        )

    high_curr = [d for d in devices if d.category in ("battery", "power", "esc")]
    for d in devices:
        if "compass" in d.provides and d.category != "fc":
            min_sep = min(
                (math.dist((d.x, d.y, d.z), (h.x, h.y, h.z)) for h in high_curr),
                default=1.0,
            )
            if min_sep < 0.08:
                findings.append(
                    ElectricalFinding(
                        "warning",
                        "ERC_COMPASS_EMI",
                        f"Compass on {d.ref} ({d.name}) is {min_sep * 100:.1f} cm from high-current "
                        "power wiring (< 8 cm); mount on mast or aft spine to reduce magnetic noise.",
                    )
                )

    av_cruise_w = round(sum(r.cruise_w for r in rails if r.name != "VBAT"), 2)
    av_peak_w = round(sum(r.peak_w for r in rails if r.name != "VBAT"), 2)
    if model.avionics_w > 0:
        ratio = av_cruise_w / model.avionics_w
        if ratio > 1.5:
            findings.append(
                ElectricalFinding(
                    "warning",
                    "ERC_AVIONICS_W",
                    f"Estimated avionics cruise load ({av_cruise_w:.1f} W, peak {av_peak_w:.1f} W) "
                    f"exceeds 1.5x model.avionics_w ({model.avionics_w:.1f} W); performance "
                    "endurance estimates will be optimistic.",
                )
            )
        elif abs(av_cruise_w - model.avionics_w) / model.avionics_w > 0.4:
            findings.append(
                ElectricalFinding(
                    "info",
                    "ERC_AVIONICS_W",
                    f"Estimated avionics cruise load is {av_cruise_w:.1f} W (peak {av_peak_w:.1f} W) "
                    f"vs model.avionics_w = {model.avionics_w:.1f} W.",
                )
            )

    harness_g = round(sum(w.mass_g for w in wires), 1)
    elec_g = round(sum(d.mass_g for d in devices if d.category != "battery") + harness_g, 1)

    if not any(f.level in ("error", "warning") for f in findings):
        findings.append(
            ElectricalFinding(
                "info",
                "ERC_PASS",
                f"All electrical rules passed ({len(devices)} devices, {len(wires)} wire runs, "
                f"harness {harness_g:.0f} g).",
            )
        )

    design = ElectronicsDesign(
        codename=model.codename,
        model_name=model.name,
        revision=model.revision,
        aircraft_type=model.type,
        autopilot=ap,
        redundancy=red,
        pack=pack,
        rails=tuple(rails),
        devices=tuple(devices),
        wires=tuple(wires),
        pinout=tuple(pinout),
        findings=tuple(findings),
        total_avionics_cruise_w=av_cruise_w,
        total_avionics_peak_w=av_peak_w,
        total_propulsion_peak_w=total_prop_peak_w,
        harness_mass_g=harness_g,
        electronics_mass_g=elec_g,
        ref_to_part=tuple(ref_to_part.items()),
        cad_actions=tuple(cad_actions_map.items()),
    )
    if pin_overrides:
        for ref, port in pin_overrides.items():
            design = assign_pin(design, ref, port)
    return design


def _rewrite_param_for_port(param: str, new_port: str) -> str:
    m = _PORT_RE.match(new_port.strip())
    if not m or not param or param.startswith("#"):
        return param
    kind, num = m.group(1).upper(), m.group(2)
    if kind == "PWM" and param.startswith("SERVO"):
        return re.sub(r"^SERVO\d+", f"SERVO{num}", param)
    if kind == "UART" and param.startswith("SERIAL"):
        return re.sub(r"^SERIAL\d+", f"SERIAL{num}", param)
    if kind == "CAN" and param.startswith("CAN_P"):
        return re.sub(r"^CAN_P\d+", f"CAN_P{num}", param)
    return param


def assign_pin(design: ElectronicsDesign, ref: str, pin: str) -> ElectronicsDesign:
    """Return a new ``ElectronicsDesign`` with device ``ref`` reassigned to FC port ``pin``.

    Updates the pinout entry, ArduPilot parameter index, device bus label, and matching wire net,
    and re-checks exclusive port conflicts (``ERC_PIN_CONFLICT``).
    """
    ref_up = ref.strip().upper()
    port_up = pin.strip().upper()
    if not ref_up or not port_up:
        return design

    old_port = ""
    new_pinout: list[PinMapping] = []
    matched = False
    for p in design.pinout:
        if not matched and p.target_ref.upper() == ref_up:
            old_port = p.port
            matched = True
            new_pinout.append(
                replace(
                    p,
                    port=port_up,
                    ardupilot_param=_rewrite_param_for_port(p.ardupilot_param, port_up),
                )
            )
        else:
            new_pinout.append(p)
    if not matched:
        return design

    new_devices = tuple(
        replace(d, bus=d.bus.replace(old_port, port_up, 1))
        if d.ref.upper() == ref_up and old_port and old_port in d.bus
        else d
        for d in design.devices
    )
    new_wires = tuple(
        replace(w, net=w.net.replace(old_port, port_up, 1))
        if w.dst_ref.upper() == ref_up and old_port and w.net.startswith(old_port)
        else w
        for w in design.wires
    )

    # Re-evaluate exclusive port conflicts (PWM & UART cannot be shared; I2C/CAN are buses)
    kept = [f for f in design.findings if f.code not in ("ERC_PIN_CONFLICT", "ERC_PASS")]
    seen: dict[str, list[str]] = {}
    for p in new_pinout:
        if p.port.startswith(("PWM", "UART")):
            seen.setdefault(p.port, []).append(p.target_ref)
    for port, refs in sorted(seen.items()):
        if len(refs) > 1:
            kept.append(
                ElectricalFinding(
                    "error",
                    "ERC_PIN_CONFLICT",
                    f"Port {port} is assigned to multiple devices ({', '.join(refs)}).",
                )
            )
    if not any(f.level in ("error", "warning") for f in kept):
        kept.append(
            ElectricalFinding(
                "info",
                "ERC_PASS",
                f"All electrical rules passed ({len(new_devices)} devices, {len(new_wires)} "
                f"wire runs, harness {design.harness_mass_g:.0f} g).",
            )
        )

    return replace(
        design,
        devices=new_devices,
        wires=new_wires,
        pinout=tuple(new_pinout),
        findings=tuple(kept),
    )


def evaluate_action(design: ElectronicsDesign, action: str, magnitude: float = 1.0) -> dict:
    """Layer electronics pins, PWM pulse widths, and active schematic nets onto ``actuate.actions``.

    Uses the exact CAD part-name mixing computed by ``actuate.actions(model)`` so CAD, CLI, and
    the electronics schematic always agree 100%.
    """
    act = action.strip().lower()
    act = _ACTION_ALIASES.get(act, act)
    mag = max(0.0, min(1.5, float(magnitude)))
    cad_map = dict(design.cad_actions)
    raw = cad_map.get(act, cad_map.get("neutral", {"surfaces": {}, "motors": {}}))

    surfaces = {k: round(float(v) * mag, 1) for k, v in raw.get("surfaces", {}).items()}
    motors = {k: round(min(1.0, max(0.0, float(v) * mag)), 3) for k, v in raw.get("motors", {}).items()}
    ref_part = dict(design.ref_to_part)
    dev_by_ref = {d.ref: d for d in design.devices}
    esc_to_motor = {w.src_ref: w.dst_ref for w in design.wires if w.net.startswith("PHASE_")}

    channels: dict[str, dict] = {}
    active_refs: set[str] = set()
    active_pins: list[str] = []

    for pin in design.pinout:
        dev = dev_by_ref.get(pin.target_ref)
        if dev is None:
            continue
        part_name = ref_part.get(dev.ref, "")
        if dev.category == "servo":
            deg = surfaces.get(part_name, 0.0)
            pwm_us = int(round(1500 + deg * 16.0))
            channels[pin.port] = {
                "ref": dev.ref,
                "part": part_name,
                "name": dev.name,
                "kind": "servo",
                "deg": deg,
                "pwm_us": max(1000, min(2000, pwm_us)),
            }
            if abs(deg) > 0.1:
                active_refs.update({"FC1", "BEC1", dev.ref})
                active_pins.append(pin.port)
        elif dev.category == "esc":
            mot_ref = esc_to_motor.get(dev.ref, dev.ref)
            mot_dev = dev_by_ref.get(mot_ref, dev)
            part_name = ref_part.get(mot_dev.ref, part_name)
            thr = motors.get(part_name, 0.0)
            pwm_us = int(round(1000 + thr * 1000.0))
            channels[pin.port] = {
                "ref": dev.ref,
                "motor_ref": mot_dev.ref,
                "part": part_name,
                "name": mot_dev.name,
                "kind": "motor",
                "throttle": thr,
                "pwm_us": max(1000, min(2000, pwm_us)),
            }
            if thr > 0.01:
                active_refs.update({"BAT1", "PM1", "PDB1", "FC1", dev.ref, mot_dev.ref})
                active_pins.append(pin.port)

    active_nets = [
        w.id for w in design.wires if w.src_ref in active_refs and w.dst_ref in active_refs
    ]
    return {
        "action": act,
        "magnitude": round(mag, 2),
        "surfaces": surfaces,
        "motors": motors,
        "ref_to_part": ref_part,
        "channels": channels,
        "active_refs": sorted(active_refs),
        "active_pins": active_pins,
        "active_nets": active_nets,
    }


def harness_3d(design: ElectronicsDesign) -> dict:
    """Public 3D harness polylines + PCB boxes in ``geometry.py`` body coordinates."""
    kind_color = {
        "power": "#E85D5D",
        "servo": "#E8B86B",
        "bus": "#3B7BFF",
        "rf": "#7DD3A8",
    }
    bundles = [
        {
            "id": w.id,
            "net": w.net,
            "kind": w.kind,
            "awg": w.awg,
            "conductors": w.conductors,
            "a": w.current_a,
            "diameter_m": round(0.0012 * (1.12 ** max(0, 26 - w.awg)) * math.sqrt(w.conductors), 4),
            "color": kind_color.get(w.kind, "#9AA3B2"),
            "waypoints": [list(pt) for pt in w.waypoints],
        }
        for w in design.wires
    ]
    boards = [
        {
            "ref": d.ref,
            "name": d.name,
            "category": d.category,
            "center": [d.x, d.y, d.z],
            "size": list(d.dims_m),
        }
        for d in design.devices
    ]
    return {"bundles": bundles, "boards": boards}


# Backwards-compatible alias for callers already importing _harness_3d_payload
_harness_3d_payload = harness_3d


def harness_paths(model: Model) -> list[dict]:
    """Return routed 3D wire paths in metres (``geometry`` frame) for ``model``."""
    design = generate_electronics(model)
    return [
        {
            "id": w.id,
            "net": w.net,
            "kind": w.kind,
            "awg": w.awg,
            "conductors": w.conductors,
            "a": w.current_a,
            "points": [list(pt) for pt in w.waypoints],
        }
        for w in design.wires
    ]


def _bom_rows(design: ElectronicsDesign) -> list[dict]:
    rows = [
        {
            "ref": d.ref,
            "category": d.category,
            "name": d.name,
            "spec": d.spec,
            "rail": d.rail,
            "qty": 1,
            "mass_g": d.mass_g,
            "peak_w": d.peak_w,
            "connector": d.connector,
        }
        for d in design.devices
    ]
    by_awg: dict[int, float] = {}
    for w in design.wires:
        by_awg[w.awg] = by_awg.get(w.awg, 0.0) + w.length_m * w.conductors
    for idx, (awg, total_m) in enumerate(sorted(by_awg.items()), start=1):
        rows.append(
            {
                "ref": f"HARN{idx}",
                "category": "harness",
                "name": f"Silicone wire {awg} AWG",
                "spec": f"{total_m:.2f} m total conductor length (200 C silicone)",
                "rail": "-",
                "qty": 1,
                "mass_g": _wire_mass_g(awg, total_m, 1),
                "peak_w": 0.0,
                "connector": "-",
            }
        )
    return rows


def render_bom_csv(design: ElectronicsDesign) -> str:
    buf = io.StringIO()
    cols = ["ref", "category", "name", "spec", "rail", "qty", "mass_g", "peak_w", "connector"]
    writer = csv.DictWriter(buf, fieldnames=cols)
    writer.writeheader()
    for row in _bom_rows(design):
        writer.writerow(row)
    return buf.getvalue()


def render_kicad_netlist(design: ElectronicsDesign) -> str:
    """Standard KiCad Eeschema S-expression netlist (``.net``)."""
    lines = [
        '(export (version "E")',
        "  (design",
        f'    (source "{design.codename}-rev{design.revision:03d}-electronics")',
        f'    (tool "SwarmNet Electronics Generator ({design.autopilot})"))',
        "  (components",
    ]
    for d in design.devices:
        val = d.spec.replace('"', "'")
        fp = f"SwarmNet:{d.category.upper()}_{d.ref}"
        lines.append(f'    (comp (ref "{d.ref}") (value "{val}") (footprint "{fp}"))')
    lines.append("  )")
    lines.append("  (nets")
    for idx, w in enumerate(design.wires, start=1):
        lines.append(
            f'    (net (code "{idx}") (name "/{w.net}") '
            f'(node (ref "{w.src_ref}") (pin "1")) '
            f'(node (ref "{w.dst_ref}") (pin "1")))'
        )
    lines.append("  )")
    lines.append(")")
    return "\n".join(lines) + "\n"


def _c_ident(text: str) -> str:
    cleaned = re.sub(r"[^A-Za-z0-9]+", "_", text.strip()).strip("_").upper()
    return cleaned or "CH"


def render_pins_header(design: ElectronicsDesign) -> str:
    """Auto-generated bare-metal C/C++20 header synced to the electronics schematic pins."""
    guard = f"SWARMNET_{_c_ident(design.codename)}_BOARD_PINS_H"
    lines = [
        f"#ifndef {guard}",
        f"#define {guard}",
        "/*",
        f" * AUTO-GENERATED by SwarmNet Electronics for {design.codename} rev {design.revision}",
        f" * ({design.model_name} · {design.aircraft_type} · {design.autopilot.upper()}).",
        " * Reassign pins in Design -> Electronics to update this header automatically.",
        " */",
        "#include <stdint.h>",
        "",
        "/* Battery & power-bus constants */",
        f"#define SWARMNET_PACK_CELLS          {design.pack.cells}",
        f"#define SWARMNET_PACK_NOMINAL_MV     {int(round(design.pack.nominal_v * 1000))}",
        f"#define SWARMNET_PACK_MIN_MV         {int(round(design.pack.min_v * 1000))}",
        f"#define SWARMNET_PACK_CAPACITY_MAH   {int(round(design.pack.capacity_ah * 1000))}",
        "",
        "/* Dynamic FC pin & peripheral assignments */",
    ]
    used_macros: set[str] = set()
    for p in design.pinout:
        m = _PORT_RE.match(p.port)
        port_kind = m.group(1).upper().replace("/", "_") if m else "PORT"
        port_num = int(m.group(2)) if m else 0
        prefix = "PIN" if port_kind == "PWM" else port_kind
        base = f"SWARMNET_{prefix}_{_c_ident(p.target_ref)}_{_c_ident(p.target_name)}"
        macro = base
        suffix = 2
        while macro in used_macros:
            macro = f"{base}_{suffix}"
            suffix += 1
        used_macros.add(macro)
        lines.append(f"#define {macro:<44} {port_num:<3} /* {p.port} · {p.protocol} */")

    action_names = [name for name, _ in design.cad_actions] or ["neutral"]
    lines.extend(["", "/* Dynamic flight actions matching 3D CAD & schematic */", "typedef enum {"])
    for idx, name in enumerate(action_names):
        lines.append(f"    SWARMNET_ACT_{_c_ident(name)} = {idx},")
    lines.extend(
        [
            "} SwarmNetAction;",
            "",
            "static inline uint16_t swarmnet_action_pwm_us(SwarmNetAction act, uint8_t pwm_ch) {",
            "    switch (act) {",
        ]
    )
    for name in action_names:
        ev = evaluate_action(design, name)
        pwm_cases: list[tuple[int, int, str]] = []
        for port, info in ev["channels"].items():
            m = _PORT_RE.match(port)
            if m and m.group(1).upper() == "PWM":
                pwm_cases.append((int(m.group(2)), int(info["pwm_us"]), str(info["name"])))
        lines.append(f"    case SWARMNET_ACT_{_c_ident(name)}:")
        lines.append("        switch (pwm_ch) {")
        for ch, us, label in sorted(pwm_cases):
            lines.append(f"        case {ch}: return {us}; /* {label} */")
        lines.append("        default: return 1500;")
        lines.append("        }")
    lines.extend(
        [
            "    default:",
            "        return 1500;",
            "    }",
            "}",
            "",
            f"#endif /* {guard} */",
        ]
    )
    return "\n".join(lines) + "\n"


def render_python_bindings(design: ElectronicsDesign) -> str:
    """Auto-generated Python hardware pin & dynamic-action module for onboard extensions."""
    pins = {p.target_ref: p.port for p in design.pinout}
    ref_part = dict(design.ref_to_part)
    action_names = [name for name, _ in design.cad_actions] or ["neutral"]
    actions_map = {
        name: {
            "surfaces": evaluate_action(design, name)["surfaces"],
            "motors": evaluate_action(design, name)["motors"],
            "channels": {
                port: info["pwm_us"] for port, info in evaluate_action(design, name)["channels"].items()
            },
        }
        for name in action_names
    }
    lines = [
        f'"""AUTO-GENERATED hardware bindings for {design.codename} rev {design.revision}.',
        "",
        "Reassign pins in Design -> Electronics to regenerate this module automatically.",
        '"""',
        "",
        f"CODENAME = {design.codename!r}",
        f"REVISION = {design.revision}",
        f"AUTOPILOT = {design.autopilot!r}",
        f"PACK_CELLS = {design.pack.cells}",
        f"PACK_NOMINAL_V = {design.pack.nominal_v}",
        f"PACK_MIN_V = {design.pack.min_v}",
        "",
        f"PINS = {json.dumps(pins, indent=4)}",
        "",
        f"REF_TO_PART = {json.dumps(ref_part, indent=4)}",
        "",
        f"ACTIONS = {json.dumps(actions_map, indent=4)}",
    ]
    return "\n".join(lines) + "\n"


def render_ardupilot_params(design: ElectronicsDesign) -> str:
    lines = [
        f"# SwarmNet generated {design.autopilot.upper()} parameters for "
        f"{design.codename} rev {design.revision} ({design.model_name})",
        f"BATT_CAPACITY,{int(round(design.pack.capacity_ah * 1000))}",
        f"BATT_LOW_VOLT,{design.pack.min_v + 0.15 * design.pack.cells:.2f}",
        f"BATT_CRT_VOLT,{design.pack.min_v:.2f}",
    ]
    if design.aircraft_type == "quadplane":
        lines.extend(["Q_ENABLE,1", "Q_FRAME_CLASS,1", "Q_FRAME_TYPE,1"])
    for p in design.pinout:
        if p.ardupilot_param and not p.ardupilot_param.startswith("#"):
            key, _, val = p.ardupilot_param.partition("=")
            lines.append(f"{key},{val}  # {p.port}: {p.target_ref} {p.target_name}")
    return "\n".join(lines) + "\n"


def render_schematic_svg(design: ElectronicsDesign) -> str:
    """Render a crisp dark-theme vector block & bus schematic SVG."""
    cols: list[tuple[str, list[Device]]] = [
        ("POWER SOURCE & BUS", [d for d in design.devices if d.category in ("battery", "power")]),
        ("PROPULSION", [d for d in design.devices if d.category in ("esc", "motor")]),
        ("FLIGHT CONTROL & COMPUTE", [d for d in design.devices if d.category in ("fc", "compute")]),
        (
            "SENSORS, RADIOS & ACTUATORS",
            [d for d in design.devices if d.category in ("sensor", "radio", "camera", "payload", "servo")],
        ),
    ]
    box_w, box_h, gap_y, col_gap = 240, 56, 14, 56
    pad_x, top_y = 32, 92
    max_rows = max((len(items) for _, items in cols), default=1)
    width = pad_x * 2 + len(cols) * box_w + (len(cols) - 1) * col_gap
    height = top_y + max_rows * (box_h + gap_y) + 64

    accent = {
        "battery": "#E85D5D",
        "power": "#E8B86B",
        "esc": "#F08C4B",
        "motor": "#D97757",
        "fc": "#3B7BFF",
        "compute": "#6FA0FF",
        "sensor": "#7DD3A8",
        "radio": "#5BC0EB",
        "camera": "#A78BFA",
        "payload": "#C084FC",
        "servo": "#9AA3B2",
    }

    pos: dict[str, tuple[float, float]] = {}
    out = [
        f'<svg xmlns="http://www.w3.org/2000/svg" width="{width}" height="{height}" '
        f'viewBox="0 0 {width} {height}">',
        '<rect width="100%" height="100%" fill="#0D0E11"/>',
        "<style>"
        "text{font-family:Onest,Inter,Segoe UI,sans-serif;fill:#EAEEF5}"
        ".sub{fill:#8C95A6;font-size:10px}"
        ".hdr{fill:#8C95A6;font-size:11px;font-weight:600;letter-spacing:0.8px}"
        ".ref{font-size:11px;font-weight:600}"
        ".lbl{font-size:11px}"
        "</style>",
        f'<text x="{pad_x}" y="34" font-size="18" font-weight="600">'
        f"{html.escape(design.codename)} · Electronics &amp; Wiring Schematic</text>",
        f'<text x="{pad_x}" y="54" class="sub">'
        f"{design.pack.cells}S {design.pack.capacity_ah:.2f}Ah {design.pack.chemistry.upper()} "
        f"({design.pack.nominal_v:.1f}V nom / {design.pack.min_v:.1f}V empty) · "
        f"Peak {design.pack.peak_current_a:.0f}A ({design.pack.peak_c_rate:.1f}C) · "
        f"Avionics {design.total_avionics_cruise_w:.1f}W · Harness {design.harness_mass_g:.0f}g</text>",
    ]

    for ci, (title, items) in enumerate(cols):
        cx = pad_x + ci * (box_w + col_gap)
        out.append(f'<text x="{cx}" y="{top_y - 16}" class="hdr">{html.escape(title)}</text>')
        for ri, d in enumerate(items):
            cy = top_y + ri * (box_h + gap_y)
            pos[d.ref] = (cx, cy)

    wire_col = {"power": "#E85D5D", "servo": "#E8B86B", "bus": "#3B7BFF", "rf": "#7DD3A8"}
    for w in design.wires:
        if w.src_ref not in pos or w.dst_ref not in pos:
            continue
        sx, sy = pos[w.src_ref]
        dx, dy = pos[w.dst_ref]
        x1 = sx + box_w if dx >= sx else sx
        x2 = dx if dx >= sx else dx + box_w
        y1 = sy + box_h * 0.5
        y2 = dy + box_h * 0.5
        mx = (x1 + x2) * 0.5
        stroke = wire_col.get(w.kind, "#6E7787")
        sw = 2.0 if w.kind == "power" else 1.25
        out.append(
            f'<path d="M{x1:.1f},{y1:.1f} C{mx:.1f},{y1:.1f} {mx:.1f},{y2:.1f} {x2:.1f},{y2:.1f}" '
            f'fill="none" stroke="{stroke}" stroke-opacity="0.55" stroke-width="{sw}"/>'
        )

    for _, items in cols:
        for d in items:
            cx, cy = pos[d.ref]
            col = accent.get(d.category, "#8C95A6")
            out.append(
                f'<rect x="{cx}" y="{cy}" width="{box_w}" height="{box_h}" rx="10" '
                'fill="#161920" stroke="#2B313D" stroke-width="1"/>'
            )
            out.append(
                f'<rect x="{cx}" y="{cy + 8}" width="3.5" height="{box_h - 16}" rx="2" fill="{col}"/>'
            )
            title = f"{d.ref} · {d.name}"
            if len(title) > 31:
                title = title[:29] + "…"
            sub = f"{d.bus} · {d.rail} · {d.mass_g:.0f}g"
            if len(sub) > 38:
                sub = sub[:36] + "…"
            out.append(f'<text x="{cx + 12}" y="{cy + 23}" class="ref">{html.escape(title)}</text>')
            out.append(f'<text x="{cx + 12}" y="{cy + 41}" class="sub">{html.escape(sub)}</text>')

    ly = height - 22
    out.append(
        f'<text x="{pad_x}" y="{ly}" class="sub">'
        "Legend:  ■ Red = VBAT / Power   ■ Blue = UART / I2C / CAN / USB   "
        "■ Amber = Servo / PWM   ■ Green = RF / Sensors</text>"
    )
    out.append("</svg>\n")
    return "\n".join(out)


def format_report(design: ElectronicsDesign) -> str:
    p = design.pack
    lines = [
        f"ELECTRONICS  {design.codename} rev {design.revision} ({design.model_name})",
        f"  architecture : {design.aircraft_type} · autopilot {design.autopilot} · "
        f"redundancy {design.redundancy}",
        f"  battery pack : {p.cells}S {p.capacity_ah:.2f} Ah {p.chemistry.upper()} "
        f"({p.nominal_v:.1f} V nom / {p.min_v:.1f} V empty, {p.wh:.1f} Wh, {p.connector})",
        f"  load         : cruise {p.cruise_current_a:.1f} A · peak {p.peak_current_a:.1f} A "
        f"({p.peak_c_rate:.1f} C) · avionics {design.total_avionics_cruise_w:.1f} W "
        f"(peak {design.total_avionics_peak_w:.1f} W)",
        f"  mass         : electronics {design.electronics_mass_g:.0f} g "
        f"(incl. harness {design.harness_mass_g:.0f} g, excl. battery)",
        "",
        "POWER RAILS",
    ]
    for r in design.rails:
        lines.append(
            f"  {r.name:<12} {r.voltage_v:5.1f} V  cruise {r.cruise_a:5.2f} A  "
            f"peak {r.peak_a:5.1f} A / {r.rated_a:4.0f} A ({r.headroom_pct:4.0f}% margin)  {r.regulator}"
        )
    lines.append("")
    lines.append(f"PINOUT ({len(design.pinout)} channels)")
    for pin in design.pinout:
        lines.append(f"  {pin.port:<10} {pin.protocol:<24} -> {pin.target_ref:<6} {pin.target_name}")
    lines.append("")
    lines.append(f"WIRING HARNESS ({len(design.wires)} runs, {design.harness_mass_g:.1f} g)")
    for w in design.wires:
        lines.append(
            f"  {w.id} {w.net:<20} {w.src_ref:>5}->{w.dst_ref:<6} {w.conductors}x {w.awg} AWG  "
            f"{w.length_m:4.2f} m  {w.current_a:5.1f} A  drop {w.vdrop_pct:4.1f}%  {w.mass_g:5.1f} g"
        )
    lines.append("")
    lines.append("ERC CHECKS")
    for f in design.findings:
        lines.append(f"  [{f.level.upper():<7}] {f.code}: {f.text}")
    return "\n".join(lines)


def _load_target(target: str, fleet_dir: Path, rev: int | None) -> Model:
    p = Path(target)
    if p.is_file():
        return load_model(p)
    fleet = Fleet.load(fleet_dir)
    code = target.upper()
    if code not in fleet.models:
        raise SystemExit(f"unknown model {target!r} (available: {', '.join(sorted(fleet.models))})")
    if rev is None:
        return fleet.latest(code)
    m = fleet.revision(code, rev)
    if m is None:
        raise SystemExit(f"{code} has no revision {rev}")
    return m


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(
        prog="python -m swarmnet.design.electronics",
        description="Generate UAV electronics, power tree, pinout, 3D harness, SVG, BOM & KiCad netlist.",
    )
    ap.add_argument("target", help="Model codename (e.g. FWX, QPX, STX) or path to rev-NNN.toml")
    ap.add_argument("--rev", type=int, default=None, help="Specific model revision")
    ap.add_argument("--fleet", type=Path, default=Path("fleet"), help="Fleet directory (default: fleet)")
    ap.add_argument("--autopilot", default="", help="Target autopilot (ardupilot | px4)")
    ap.add_argument(
        "--redundancy",
        default="auto",
        choices=("auto", "minimal", "standard", "dual"),
        help="Redundancy tier (default: auto)",
    )
    ap.add_argument(
        "--pin",
        action="append",
        default=[],
        metavar="REF=PORT",
        help="Override a device pin assignment (repeatable, e.g. --pin SRV1=PWM9)",
    )
    ap.add_argument(
        "--pins-file",
        type=Path,
        default=None,
        help="Optional JSON file mapping device ref -> FC port overrides",
    )
    ap.add_argument("--json", action="store_true", help="Print full structured JSON to stdout")
    ap.add_argument("--svg", type=Path, default=None, help="Write SVG wiring schematic to path")
    ap.add_argument("--netlist", type=Path, default=None, help="Write KiCad S-expression netlist (.net)")
    ap.add_argument("--bom", type=Path, default=None, help="Write CSV BOM to path")
    ap.add_argument("--params", type=Path, default=None, help="Write ArduPilot .param file to path")
    ap.add_argument("--header", type=Path, default=None, help="Write bare-metal C board_pins.h to path")
    ap.add_argument("--py-bindings", type=Path, default=None, help="Write Python board_bindings.py to path")
    ap.add_argument(
        "--sync-code",
        type=Path,
        default=None,
        help="Write synced board_pins.h, board_bindings.py, and ardupilot.param into this folder",
    )
    ap.add_argument("--export-dir", type=Path, default=None, help="Write all artifacts into this folder")
    ns = ap.parse_args(argv)

    overrides: dict[str, str] = {}
    if ns.pins_file is not None and ns.pins_file.is_file():
        raw_pins = json.loads(ns.pins_file.read_text(encoding="utf-8"))
        if isinstance(raw_pins, dict):
            overrides.update({str(k): str(v) for k, v in raw_pins.items()})
    for item in ns.pin:
        if "=" in item:
            k, v = item.split("=", 1)
            overrides[k.strip()] = v.strip()

    model = _load_target(ns.target, ns.fleet, ns.rev)
    design = generate_electronics(
        model,
        autopilot=ns.autopilot,
        redundancy=ns.redundancy,
        pin_overrides=overrides or None,
    )

    if ns.sync_code is not None:
        ns.sync_code.mkdir(parents=True, exist_ok=True)
        (ns.sync_code / "board_pins.h").write_text(design.to_pins_header(), encoding="utf-8")
        (ns.sync_code / "board_bindings.py").write_text(design.to_python_bindings(), encoding="utf-8")
        (ns.sync_code / "ardupilot.param").write_text(design.to_ardupilot_params(), encoding="utf-8")

    if ns.export_dir is not None:
        ns.export_dir.mkdir(parents=True, exist_ok=True)
        stem = f"{design.codename.lower()}-rev{design.revision:03d}"
        (ns.export_dir / f"{stem}-electronics.json").write_text(
            json.dumps(design.to_dict(), indent=2) + "\n", encoding="utf-8"
        )
        (ns.export_dir / f"{stem}-schematic.svg").write_text(design.to_svg(), encoding="utf-8")
        (ns.export_dir / f"{stem}-netlist.net").write_text(design.to_kicad_netlist(), encoding="utf-8")
        (ns.export_dir / f"{stem}-bom.csv").write_text(design.to_bom_csv(), encoding="utf-8")
        (ns.export_dir / f"{stem}-ardupilot.param").write_text(design.to_ardupilot_params(), encoding="utf-8")
        (ns.export_dir / f"{stem}-board_pins.h").write_text(design.to_pins_header(), encoding="utf-8")
        (ns.export_dir / f"{stem}-board_bindings.py").write_text(design.to_python_bindings(),
                                                                  encoding="utf-8")

    if ns.svg is not None:
        ns.svg.parent.mkdir(parents=True, exist_ok=True)
        ns.svg.write_text(design.to_svg(), encoding="utf-8")
    if ns.netlist is not None:
        ns.netlist.parent.mkdir(parents=True, exist_ok=True)
        ns.netlist.write_text(design.to_kicad_netlist(), encoding="utf-8")
    if ns.bom is not None:
        ns.bom.parent.mkdir(parents=True, exist_ok=True)
        ns.bom.write_text(design.to_bom_csv(), encoding="utf-8")
    if ns.params is not None:
        ns.params.parent.mkdir(parents=True, exist_ok=True)
        ns.params.write_text(design.to_ardupilot_params(), encoding="utf-8")
    if ns.header is not None:
        ns.header.parent.mkdir(parents=True, exist_ok=True)
        ns.header.write_text(design.to_pins_header(), encoding="utf-8")
    if ns.py_bindings is not None:
        ns.py_bindings.parent.mkdir(parents=True, exist_ok=True)
        ns.py_bindings.write_text(design.to_python_bindings(), encoding="utf-8")

    if ns.json:
        print(json.dumps(design.to_dict(), indent=2))
    else:
        print(design.to_text())
    return 0


if __name__ == "__main__":
    raise SystemExit(main(sys.argv[1:]))
