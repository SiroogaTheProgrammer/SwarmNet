"""Aircraft families: a fixed layout with free proportions.

Each family says which surfaces exist, which proportions the optimizer may change (with
bounds), which single quantity trims the aircraft in pitch (a tail incidence or the wing's
washout), and what stability it must have. ``surfaces()`` turns a point of the design space
into lifting surfaces placed relative to the wing's root leading edge (x = 0); ``evaluate``
then slides the whole wing group along the body until the centre of gravity sits where the
static margin needs it.

Axes as in ``design.model``: x aft, y right, z up; metres, degrees.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

from ..model import Surface


@dataclass(frozen=True)
class Var:
    name: str
    lo: float
    hi: float
    log: bool = False  # optimise log(value): for quantities that span decades (battery Wh)
    unit: str = ""
    doc: str = ""

    def value(self, u: float) -> float:
        u = min(1.0, max(0.0, u))
        if self.log:
            return math.exp(math.log(self.lo) + u * (math.log(self.hi) - math.log(self.lo)))
        return self.lo + u * (self.hi - self.lo)

    def unit_of(self, v: float) -> float:
        if self.log:
            return (math.log(v) - math.log(self.lo)) / (math.log(self.hi) - math.log(self.lo))
        return (v - self.lo) / (self.hi - self.lo)


@dataclass(frozen=True)
class Family:
    name: str
    model_type: str  # design.model.MODEL_TYPES
    variables: tuple[Var, ...]
    knob: str  # what trims it: "htail_incidence" | "canard_incidence" | "twist"
    knob_bounds: tuple[float, float]  # degrees
    static_margin: float  # target, fraction of the MAC
    cn_beta_min: float  # per radian
    cl_beta_max: float  # per radian (negative: needs some dihedral effect)
    airfoils: tuple[str, ...]  # wing sections the synthesis tries
    tail_airfoil: str = "naca0009"
    motor: str = "tractor"  # tractor (nose) | pusher (behind the wing or body)
    alpha_max: float = 8.0  # deg: highest trim angle of attack allowed (stall margin, drag)
    mesh: tuple[int, int] = (8, 1)  # optimizer lattice: strips per half-wing, chordwise panels
    doc: str = ""


SPAN = "span"


def _common(span: tuple[float, float], ar: tuple[float, float], taper: tuple[float, float]) -> list[Var]:
    return [
        Var(SPAN, span[0], span[1], unit="m", doc="wing span, tip to tip"),
        Var("aspect_ratio", ar[0], ar[1], doc="span^2 / area"),
        Var("taper", taper[0], taper[1], doc="tip chord / root chord"),
        Var("battery_wh", 5.0, 1500.0, log=True, unit="Wh", doc="battery energy"),
    ]


def families(min_span: float, max_span: float) -> dict[str, Family]:
    s = (min_span, max_span)
    conv_tail = [
        Var("v_h", 0.30, 0.80, doc="horizontal tail volume S_h l_h / (S c)"),
        Var("v_v", 0.020, 0.070, doc="vertical tail volume S_v l_v / (S b)"),
        Var("tail_arm", 2.0, 4.5, unit="MAC", doc="wing to tail quarter-chord distance"),
        Var("dihedral", 0.0, 7.0, unit="deg"),
    ]
    return {
        f.name: f
        for f in (
            Family(
                "conventional",
                "fixed_wing",
                tuple(_common(s, (5.0, 14.0), (0.35, 1.0)) + conv_tail),
                "htail_incidence",
                (-8.0, 4.0),
                0.10,
                0.05,
                -0.03,
                ("clark_y", "naca2412", "naca4412", "e387", "sd7037"),
                doc="tube with the wing ahead and the tail behind: crop duster, trainer, airliner",
            ),
            Family(
                "twin_boom",
                "fixed_wing",
                tuple(_common(s, (5.0, 14.0), (0.35, 1.0)) + conv_tail),
                "htail_incidence",
                (-8.0, 4.0),
                0.10,
                0.05,
                -0.03,
                ("clark_y", "naca2412", "naca4412", "e387", "sd7037"),
                motor="pusher",
                doc="short pod, pusher prop between two booms carrying a tail: survey drones",
            ),
            Family(
                "canard",
                "fixed_wing",
                tuple(
                    _common(s, (5.0, 13.0), (0.35, 1.0))
                    + [
                        Var("v_c", 0.08, 0.35, doc="canard volume S_c l_c / (S c)"),
                        Var("v_v", 0.020, 0.070, doc="fin volume S_v l_v / (S b)"),
                        Var("tail_arm", 1.6, 4.0, unit="MAC", doc="canard to wing quarter-chord distance"),
                        Var("dihedral", 0.0, 7.0, unit="deg"),
                    ]
                ),
                "canard_incidence",
                (-2.0, 8.0),
                0.10,
                0.05,
                -0.03,
                ("clark_y", "naca2412", "e387", "sd7037"),
                motor="pusher",
                doc="foreplane ahead of an aft wing, pusher at the tail",
            ),
            Family(
                "flying_wing",
                "flying_wing",
                tuple(
                    _common(s, (4.0, 11.0), (0.20, 0.80))
                    + [
                        Var("sweep", 5.0, 40.0, unit="deg", doc="leading-edge sweep"),
                        Var("winglet", 0.04, 0.14, unit="span", doc="winglet height / span"),
                        Var("dihedral", 0.0, 5.0, unit="deg"),
                    ]
                ),
                "twist",
                (-10.0, 2.0),
                0.06,
                0.025,
                -0.02,
                ("mh45", "mh60"),
                motor="pusher",
                doc="tailless swept wing, trimmed by washout, winglet fins",
            ),
            Family(
                "delta",
                "flying_wing",
                tuple(
                    _common(s, (1.5, 4.0), (0.03, 0.30))
                    + [
                        Var("sweep", 30.0, 65.0, unit="deg", doc="leading-edge sweep"),
                        Var("fin", 0.08, 0.45, unit="semi-span", doc="centre fin height / half span"),
                        Var("dihedral", 0.0, 4.0, unit="deg"),
                    ]
                ),
                "twist",
                (-10.0, 2.0),
                0.06,
                0.025,
                -0.02,
                ("mh45", "mh60"),
                motor="pusher",
                alpha_max=14.0,  # low aspect ratio: lift slope is low, so deltas fly nose-high
                mesh=(8, 4),  # long root chord: the fin sits on the wing; one panel misses Cn_beta by 50 %
                doc="low-aspect-ratio tailless delta with a centre fin",
            ),
        )
    }


# ------------------------------------------------------------------------------------ geometry
@dataclass(frozen=True)
class Wing:
    span: float
    area: float
    root_chord: float
    tip_chord: float
    sweep: float  # leading edge
    dihedral: float
    mac: float
    mac_x: float  # leading edge of the MAC, from the root leading edge
    thickness: float

    @property
    def quarter_mac(self) -> float:
        return self.mac_x + 0.25 * self.mac


def wing_of(x: dict, sweep: float, thickness: float) -> Wing:
    b, ar, lam = x[SPAN], x["aspect_ratio"], x["taper"]
    area = b * b / ar
    cr = 2 * area / (b * (1 + lam))
    ct = lam * cr
    mac = 2 / 3 * cr * (1 + lam + lam * lam) / (1 + lam)
    mac_y = b / 6 * (1 + 2 * lam) / (1 + lam)
    return Wing(
        b, area, cr, ct, sweep, x.get("dihedral", 0.0), mac, mac_y * math.tan(math.radians(sweep)), thickness
    )


def _trapezoid_mac(cr: float, lam: float) -> float:
    return 2 / 3 * cr * (1 + lam + lam * lam) / (1 + lam)


def tail_planform(area: float, ar: float, taper: float, mirror: bool = True) -> tuple[float, float, float]:
    """(span, root chord, tip chord) of a trapezoid with this area and aspect ratio. For a
    vertical (``mirror=False``) surface ``ar`` is height^2 / area."""
    span = math.sqrt(ar * area)
    cr = 2 * area / (span * (1 + taper))
    return span, cr, taper * cr


def surfaces(
    fam: Family, x: dict, knob: float, airfoil: str, thickness: float
) -> tuple[tuple[Surface, ...], dict]:
    """The lifting surfaces with the wing root leading edge at x = 0, and layout facts
    (tail arm, boom spacing, ...) that the mass model needs."""
    tail_foil = fam.tail_airfoil
    if fam.name in ("conventional", "twin_boom"):
        w = wing_of(x, 0.0, thickness)
        arm = x["tail_arm"] * w.mac
        s_h = x["v_h"] * w.area * w.mac / arm
        s_v = x["v_v"] * w.area * w.span / arm
        hb, hcr, hct = tail_planform(s_h, 4.0, 0.7)
        x_h = w.quarter_mac + arm - 0.25 * _trapezoid_mac(hcr, 0.7)  # htail root LE (unswept)
        wing = Surface(
            "wing",
            "wing",
            0.0,
            w.span,
            w.root_chord,
            w.tip_chord,
            z=0.04,
            dihedral_deg=w.dihedral,
            incidence_deg=2.0,
            twist_deg=-3.0 * (1.0 - x["taper"]),
            airfoil=airfoil,
            controls=("aileron",),
        )
        stab = Surface(
            "stab", "htail", x_h, hb, hcr, hct, incidence_deg=knob, airfoil=tail_foil, controls=("elevator",)
        )
        if fam.name == "conventional":
            vh, vcr, vct = tail_planform(s_v, 1.5, 0.6, mirror=False)
            fin = Surface(
                "fin",
                "fin",
                x_h + 0.02,
                vh,
                vcr,
                vct,
                z=0.02,
                sweep_deg=25.0,
                vertical=True,
                mirror=False,
                airfoil=tail_foil,
                controls=("rudder",),
            )
            return (wing, stab, fin), {"arm": arm, "x_tail_end": x_h + max(hcr, vcr + 0.02), "boom_y": 0.0}
        # twin boom: two fins on the booms at the htail tips
        vh, vcr, vct = tail_planform(s_v / 2, 1.5, 0.6, mirror=False)
        fins = Surface(
            "fins",
            "fin",
            x_h,
            vh,
            vcr,
            vct,
            y=hb / 2,
            sweep_deg=20.0,
            vertical=True,
            mirror=True,
            airfoil=tail_foil,
            controls=("rudder",),
        )
        return (wing, stab, fins), {"arm": arm, "x_tail_end": x_h + max(hcr, vcr), "boom_y": hb / 2}
    if fam.name == "canard":
        w = wing_of(x, 0.0, thickness)
        arm = x["tail_arm"] * w.mac
        s_c = x["v_c"] * w.area * w.mac / arm
        cb, ccr, cct = tail_planform(s_c, 6.0, 0.8)
        x_c = w.quarter_mac - arm - 0.25 * _trapezoid_mac(ccr, 0.8)  # ahead of the wing: negative
        s_v = x["v_v"] * w.area * w.span / (0.6 * w.root_chord + 0.1)  # fin just behind the wing
        vh, vcr, vct = tail_planform(s_v, 1.4, 0.6, mirror=False)
        wing = Surface(
            "wing",
            "wing",
            0.0,
            w.span,
            w.root_chord,
            w.tip_chord,
            z=0.02,
            dihedral_deg=w.dihedral,
            incidence_deg=1.0,
            twist_deg=-3.0 * (1.0 - x["taper"]),
            airfoil=airfoil,
            controls=("aileron",),
        )
        # low on the nose, well below the wing: its wake must pass clear of the wing (a canard
        # wake through the wing's control points is both bad aerodynamics and a mesh artefact)
        gap = max(0.08, 0.05 * w.span)
        canard = Surface(
            "canard",
            "htail",
            x_c,
            cb,
            ccr,
            cct,
            z=0.02 - gap,
            incidence_deg=knob,
            airfoil="naca2412",
            controls=("elevator",),
        )
        fin = Surface(
            "fin",
            "fin",
            0.6 * w.root_chord,
            vh,
            vcr,
            vct,
            z=0.03,
            sweep_deg=30.0,
            vertical=True,
            mirror=False,
            airfoil=tail_foil,
            controls=("rudder",),
        )
        return (canard, wing, fin), {
            "arm": arm,
            "x_nose_surface": x_c,
            "x_tail_end": w.root_chord + 0.05,
            "boom_y": 0.0,
        }
    # tailless
    w = wing_of(x, x["sweep"], thickness)
    x_tip = w.span / 2 * math.tan(math.radians(w.sweep))
    wing = Surface(
        "wing",
        "wing",
        0.0,
        w.span,
        w.root_chord,
        w.tip_chord,
        sweep_deg=w.sweep,
        dihedral_deg=w.dihedral,
        twist_deg=knob,
        incidence_deg=1.0,
        airfoil=airfoil,
        controls=("elevon",),
    )
    if fam.name == "flying_wing":
        h = x["winglet"] * w.span
        wl = Surface(
            "winglets",
            "fin",
            x_tip,
            h,
            w.tip_chord,
            0.6 * w.tip_chord,
            y=w.span / 2,
            z=w.span / 2 * math.tan(math.radians(w.dihedral)),
            sweep_deg=min(w.sweep + 5, 45),
            vertical=True,
            mirror=True,
            airfoil=tail_foil,
        )
        return (wing, wl), {"arm": 0.0, "x_tail_end": w.root_chord, "boom_y": 0.0}
    h = x["fin"] * w.span / 2
    fcr = 0.55 * w.root_chord
    fin = Surface(
        "fin",
        "fin",
        w.root_chord - fcr,
        h,
        fcr,
        0.3 * fcr,
        sweep_deg=max(w.sweep - 10, 20),
        vertical=True,
        mirror=False,
        airfoil=tail_foil,
        controls=("rudder",),
    )
    return (wing, fin), {"arm": 0.0, "x_tail_end": w.root_chord, "boom_y": 0.0}


def shifted(surfs: tuple[Surface, ...], dx: float) -> tuple[Surface, ...]:
    from dataclasses import replace

    return tuple(replace(s, x=s.x + dx) for s in surfs)
