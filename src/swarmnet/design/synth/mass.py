"""Component mass model: what each part of a small electric aircraft weighs, from its size.

Every estimate is a physical scaling with a stated constant, so the optimizer feels the right
trade-offs (more span costs spar, more area costs skin, more power costs motor):

* **Skin and ribs**: areal mass x planform area, by build material.
* **Spar**: carbon caps sized for both strength (ultimate load ``1.5 n W``) and stiffness (tip
  deflection at 1 g under 5 % of the half-span), with an elliptic load. For a load whose root
  bending moment is ``M0 = W b / (3 pi)`` and decays as ``(1 - 2y/b)^2``:

  - strength: cap mass ``m = 2 rho n_ult W b^2 / (9 pi sigma h)``;
  - stiffness: ``EI = 5 M0 b/2`` gives ``m = 10 rho W b^3 / (3 pi E h^2)``;

  with ``h`` the spar depth (85 % of the root thickness). Below about 2 m both are grams, so a
  minimum-gauge tube (``SPAR_MIN_KG_PER_M``) sets the spar of a small drone. That is real:
  small spars are sized by handling and landings, not by flight loads.
* **Fuselage**: areal mass x wetted area of a tube just big enough for the payload bay.
* **Motor + ESC + propeller**: a fixed part plus grams per watt of electrical power.
* **Battery**: Wh divided by pack specific energy.

Honest limits: no torsion or flutter sizing, no landing gear, connectors counted in the
avionics lump, fixed densities. Weigh real parts and put them in the fleet file.
"""

from __future__ import annotations

import math

# areal mass of the wing (skin, ribs, shear web, servo bays), kg/m^2; tails use TAIL_FACTOR of it
WING_AREAL = {"foam": 0.55, "printed": 0.95, "composite": 0.60}
FUSE_AREAL = {"foam": 0.60, "printed": 1.10, "composite": 0.70}
TAIL_FACTOR = 0.6
CARBON_RHO = 1550.0  # kg/m^3
CARBON_SIGMA = 5.0e8  # Pa, allowable cap stress (ultimate, with knock-downs)
CARBON_E = 7.0e10  # Pa, pultruded tube
SPAR_MIN_KG_PER_M = 0.022  # an 8-10 mm carbon tube
BOOM_KG_PER_M = 0.030  # tail boom tube
MOTOR_FIXED_KG = 0.030
MOTOR_KG_PER_W = 0.00042  # motor, ESC, prop: ~2.4 kW/kg for hobby outrunners with their ESC
SERVO_KG = 0.014  # one servo with its linkage and wire
G = 9.81


def spar_kg(weight_n: float, span: float, root_chord: float, thickness: float, n_limit: float) -> float:
    """Carbon spar mass: the heaviest of strength, stiffness and minimum gauge."""
    h = 0.85 * thickness * root_chord
    n_ult = 1.5 * n_limit
    strength = 2 * CARBON_RHO * n_ult * weight_n * span**2 / (9 * math.pi * CARBON_SIGMA * h)
    stiffness = 10 * CARBON_RHO * weight_n * span**3 / (3 * math.pi * CARBON_E * h * h)
    return max(strength, stiffness, SPAR_MIN_KG_PER_M * span)


def wing_kg(area: float, material: str) -> float:
    return WING_AREAL[material] * area


def tail_kg(area: float, material: str) -> float:
    return TAIL_FACTOR * WING_AREAL[material] * area


def fuselage_kg(length: float, diameter: float, material: str) -> float:
    return FUSE_AREAL[material] * 0.8 * math.pi * diameter * length  # tapered tube: 80 % of a cylinder


def motor_kg(p_elec_max_w: float) -> float:
    return MOTOR_FIXED_KG + MOTOR_KG_PER_W * p_elec_max_w


def battery_kg(wh: float, wh_per_kg: float) -> float:
    return wh / wh_per_kg


def bay_size(payload_kg: float, battery_kg_: float, avionics_kg: float) -> tuple[float, float]:
    """(length, diameter) of a payload bay that holds everything with a 4:1 fineness.
    Densities: electronics and payload 400 kg/m^3, battery 2000 kg/m^3, 40 % packing loss."""
    vol = 1.4 * ((payload_kg + avionics_kg) / 400.0 + battery_kg_ / 2000.0)
    d = max(0.06, (vol / (math.pi / 4 * 4.0)) ** (1 / 3))
    return 4.0 * d, d
