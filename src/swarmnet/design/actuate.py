"""Flight actions as part motions: which control surfaces deflect and which rotors turn for a
roll, a pitch, a yaw, flaps, hover or cruise, keyed by the part names of ``geometry.build``.

This is the mixing a flight controller would do, stated plainly so a CAD view (or anything else)
can play it: it is a picture of what moves and which way, not a flight-dynamics result.

Conventions (the same as the CAD view): a surface's angle is positive with its trailing edge
down, or to the right (+y) for a vertical fin; ``(right)`` parts are on +y. A rotor's value is a
throttle from 0 to 1.
"""

from __future__ import annotations

from .geometry import Part, build
from .model import Model

DEFLECT = 20.0  # deg for roll, pitch and yaw
FLAP = 25.0  # deg for flaps down
CRUISE = 0.7  # throttle for cruise props
HOVER = 0.65  # throttle for lift rotors in a hover
DIFF = 0.25  # throttle split for differential-thrust yaw on twin props

ACTIONS = (
    "neutral",
    "roll_left",
    "roll_right",
    "pitch_up",
    "pitch_down",
    "yaw_left",
    "yaw_right",
    "flaps",
    "hover",
    "cruise",
)


def _side(p: Part) -> int:
    if p.name.endswith("(right)"):
        return 1
    if p.name.endswith("(left)"):
        return -1
    return 0


def _mix(control: str, side: int, action: str) -> float:
    """Degrees for one control surface in one action (0 when it takes no part)."""
    roll = {"roll_right": 1, "roll_left": -1}.get(action, 0)  # +1: right wing down
    pitch = {"pitch_up": 1, "pitch_down": -1}.get(action, 0)  # +1: nose up
    yaw = {"yaw_right": 1, "yaw_left": -1}.get(action, 0)  # +1: nose right
    if control in ("aileron", "flaperon", "elevon") and roll and side:
        # rolling right: the right surface goes trailing edge up, the left one down
        return -roll * side * DEFLECT
    if control in ("elevator", "elevon") and pitch:
        return -pitch * DEFLECT  # nose up: trailing edges up
    if control == "ruddervator":
        if pitch:
            return -pitch * DEFLECT
        if yaw and side:  # a V-tail panel's trailing edge "down" swings it outboard
            return yaw * side * DEFLECT
    if control == "rudder" and yaw:
        return yaw * DEFLECT  # nose right: trailing edge to the right
    if control in ("flap", "flaperon") and action == "flaps":
        return FLAP
    return 0.0


def _motors(props: list[Part], rotors: list[Part], action: str) -> dict[str, float]:
    out = {p.name: 0.0 for p in props + rotors}
    if action == "hover":
        out.update({r.name: HOVER for r in rotors})
    elif action != "neutral":  # in wing-borne flight the cruise props pull
        out.update({p.name: CRUISE for p in props})
        twin = [p for p in props if abs(p.meta.get("hub", [0, 0, 0])[1]) > 1e-6]
        if action in ("yaw_left", "yaw_right") and len(twin) >= 2:
            yaw = 1 if action == "yaw_right" else -1
            for p in twin:  # nose right: the left motor pulls harder
                side = 1 if p.meta["hub"][1] > 0 else -1
                out[p.name] = round(CRUISE - yaw * side * DIFF, 3)
    return out


def actions(model: Model, parts: list[Part] | None = None) -> dict[str, dict]:
    """The actions in ACTIONS that ``model`` can do (neutral and cruise always), each as
    ``{"surfaces": {part: deg}, "motors": {part: 0..1}}``.
    Surfaces and motors that take no part in an action are listed at 0, so playing an action
    also returns everything else to neutral."""
    parts = build(model) if parts is None else parts
    controls = [p for p in parts if p.kind == "control"]
    props = [p for p in parts if p.kind == "prop"]
    rotors = [p for p in parts if p.kind == "rotor"]
    out = {}
    cruise = _motors(props, rotors, "cruise")
    for a in ACTIONS:
        act = {
            "surfaces": {p.name: _mix(p.meta.get("control", ""), _side(p), a) for p in controls},
            "motors": _motors(props, rotors, a),
        }
        # an action this aircraft cannot do (hover with no lift rotors, flaps with none) is left out
        spins = act["motors"] != cruise and any(act["motors"].values())
        if a in ("neutral", "cruise") or any(act["surfaces"].values()) or spins:
            out[a] = act
    return out
