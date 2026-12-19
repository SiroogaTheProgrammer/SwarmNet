"""A small airfoil library: the section properties the vortex lattice and performance need.

The lattice models a section as a flat plate set at its zero-lift angle, so camber enters
through ``alpha0_deg``. Profile drag is a parabola around the drag bucket, scaled for
Reynolds number (small drones fly at Re 1e5-5e5, where drag rises fast as Re falls).
``cl_max`` is the section's stall lift at ``re_ref``. These are textbook-level fits,
not wind-tunnel polars: good to a few percent in the linear range, rougher near stall.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from pathlib import Path


@dataclass(frozen=True)
class Airfoil:
    name: str
    alpha0_deg: float  # zero-lift angle of attack
    cl_max: float  # section stall lift coefficient at re_ref
    cm0: float  # pitching moment about the quarter chord (negative = nose-down, cambered)
    cd_min: float  # minimum profile drag at re_ref
    cl_cd_min: float  # lift coefficient of minimum drag (centre of the bucket)
    k: float  # profile drag rise: cd = cd_min + k (cl - cl_cd_min)^2
    thickness: float  # t/c
    re_ref: float = 3e5
    note: str = ""

    def cd(self, cl: float, re: float) -> float:
        # below the reference Reynolds number laminar separation bubbles make drag climb fast
        # (about Re^-0.4 in published low-Re polars); above it, turbulent skin friction (Re^-0.2)
        r = max(re, 2e4) / self.re_ref
        scale = r ** (-0.4 if r < 1 else -0.2)
        return self.cd_min * scale + self.k * (cl - self.cl_cd_min) ** 2

    def cl_max_at(self, re: float) -> float:
        return self.cl_max * min(1.08, max(0.75, (max(re, 2e4) / self.re_ref) ** 0.1))


AIRFOILS: dict[str, Airfoil] = {
    a.name: a
    for a in (
        Airfoil(
            "clark_y", -3.5, 1.30, -0.080, 0.0110, 0.40, 0.0090, 0.117, note="classic flat-bottom trainer"
        ),
        Airfoil("naca2412", -2.1, 1.35, -0.050, 0.0100, 0.25, 0.0080, 0.12),
        Airfoil(
            "naca4412", -4.0, 1.45, -0.095, 0.0115, 0.55, 0.0085, 0.12, note="high lift, more pitching moment"
        ),
        Airfoil("e387", -3.3, 1.25, -0.075, 0.0095, 0.55, 0.0100, 0.091, note="sailplane / low Reynolds"),
        Airfoil(
            "sd7037", -3.0, 1.20, -0.070, 0.0090, 0.50, 0.0095, 0.092, note="low Reynolds, long endurance"
        ),
        Airfoil(
            "mh45", -1.0, 1.00, -0.010, 0.0090, 0.25, 0.0110, 0.098, note="near-zero moment, flying wings"
        ),
        Airfoil("mh60", -0.5, 0.95, 0.008, 0.0095, 0.20, 0.0110, 0.101, note="reflexed, flying wings"),
        Airfoil("naca0009", 0.0, 0.90, 0.0, 0.0085, 0.0, 0.0090, 0.09, note="symmetric, tails"),
        Airfoil("naca0012", 0.0, 1.05, 0.0, 0.0090, 0.0, 0.0085, 0.12, note="symmetric, tails and fins"),
        Airfoil("flat_plate", 0.0, 0.70, 0.0, 0.0200, 0.0, 0.0300, 0.03, note="sheet balsa or foam board"),
    )
}


# designed or measured sections kept as data (``airfoil_design.to_toml``): fleet/airfoils/<name>.toml
FLEET_AIRFOILS = Path(__file__).resolve().parents[3] / "fleet" / "airfoils"


def get(name: str) -> Airfoil:
    try:
        return AIRFOILS[name]
    except KeyError:
        pass
    path = FLEET_AIRFOILS / f"{name}.toml"
    if path.is_file():
        from .airfoil_design import load

        return _cached(str(path), path.stat().st_mtime_ns, load)
    known = sorted(AIRFOILS) + sorted(p.stem for p in FLEET_AIRFOILS.glob("*.toml"))
    raise ValueError(f"unknown airfoil {name!r}; known: {', '.join(known)}")


_CACHE: dict[tuple[str, int], Airfoil] = {}


def _cached(path: str, stamp: int, load) -> Airfoil:
    key = (path, stamp)
    if key not in _CACHE:
        _CACHE[key] = load(Path(path))
    return _CACHE[key]


def reynolds(v_mps: float, chord_m: float, rho: float = 1.225, mu: float = 1.81e-5) -> float:
    return rho * v_mps * chord_m / mu


def isa_density(alt_m: float) -> float:
    """International Standard Atmosphere density (troposphere)."""
    t = 288.15 - 0.0065 * alt_m
    return 1.225 * (t / 288.15) ** 4.2559


DEG = math.pi / 180
