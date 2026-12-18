"""Landing-gear layout and checks, from the airframe's own 3D model.

``layout(model, "tricycle" | "taildragger")`` places a gear by the textbook rules (Raymer,
*Aircraft Design: A Conceptual Approach*, ch. 11), on the skin ``geometry.build`` draws and the
props ``model.prop_discs`` places:

* tricycle: the main wheels TIP_BACK_DEG behind the CG seen from them (so it does not sit on
  its tail), the nose wheel where it carries NOSE_SHARE of the weight (or as far forward as the
  airframe allows), legs long enough for the prop and the belly to clear the ground and the
  tail to clear it TAIL_DOWN_DEG nose-up;
* tail-dragger: the main wheels ahead of the CG, TAILDRAGGER_CG_DEG of it from the vertical in
  the three-point attitude THREE_POINT_DEG, the tail wheel at the tail, the prop clear with
  the tail up;
* both: a track wide enough that it does not roll over on a turn (overturn angle at most
  OVERTURN_DEG), wheels sized by the weight, GEAR_MASS_FRACTION of it in the legs.

``checks(model)`` measures any one-wheel-plus-a-pair gear the same way (attitude at rest, nose
or tail wheel's share, tip-back, tail-strike and overturn angles, prop and belly clearance)
with findings against those limits. ``replace_gear(text, gear)`` swaps the ``[[gear]]`` tables
of a revision file's text. Standard library only.
"""

from __future__ import annotations

import dataclasses
import math
import re

from . import geometry
from .model import GEAR_WHEEL_WIDTH, Gear, Model, prop_discs

TIP_BACK_DEG = 15.0  # tricycle: the CG this far ahead of the mains, from the vertical at them
TIP_BACK_MIN_DEG = 12.0
NOSE_SHARE = 0.12  # tricycle: the nose wheel's share of the weight (8 to 15 %)
NOSE_SHARE_RANGE = (0.06, 0.20)
TAIL_DOWN_DEG = 12.0  # tricycle: rotate this far nose-up on the mains before the tail strikes
TAIL_DOWN_MIN_DEG = 8.0
THREE_POINT_DEG = 12.0  # tail-dragger: attitude at rest, near the wing's stall attitude
TAILDRAGGER_CG_DEG = 20.0  # tail-dragger: the CG behind the mains, from the vertical, three-point
TAILDRAGGER_CG_RANGE = (16.0, 25.0)
OVERTURN_DEG = 50.0  # target; at most 63
OVERTURN_MAX_DEG = 63.0
PROP_CLEAR = 0.15  # of the prop's diameter, at least 3 cm: the tips' gap to the ground
PROP_CLEAR_MIN_M = 0.03  # (the tyres give under the weight, the nose dips under thrust and brakes)
BELLY_CLEAR_M = 0.03
GEAR_MASS_FRACTION = 0.05  # wire legs and wheels of a small airframe
MAIN_WHEEL_M = 0.055  # at 1.5 kg; scales with the cube root of the mass
SKIN_SKIP_GROUPS = ("structure", "internal", "harness")
SKIN_SKIP_KINDS = ("prop", "rotor", "gear")
RIM_POINTS = 16


def _skin(model: Model) -> list[tuple[float, float, float]]:
    """The outside of the airframe as points (model axes): every skin vertex, no gear."""
    bare = dataclasses.replace(model, gear=())
    pts = []
    for p in geometry.build(bare):
        if p.group in SKIN_SKIP_GROUPS or p.kind in SKIN_SKIP_KINDS:
            continue
        pts += [tuple(v) for v in p.vertices]
    return pts


def _prop_rims(model: Model) -> list[tuple[float, float, float]]:
    out = []
    for d in prop_discs(model):
        r = d.diameter / 2
        for i in range(RIM_POINTS):
            a = 2 * math.pi * i / RIM_POINTS
            out.append((d.x, d.y + r * math.sin(a), d.z - r * math.cos(a)))
    return out


def _cg(model: Model) -> tuple[float, float]:
    items = model.mass_items
    m = sum(i.kg for i in items)
    return model.cg_x, sum(i.kg * i.z for i in items) / m


def _prop_clear_m(model: Model) -> float:
    ds = prop_discs(model)
    return max([PROP_CLEAR_MIN_M] + [PROP_CLEAR * d.diameter for d in ds])


def _round(v: float, step: float = 0.005) -> float:
    return round(round(v / step) * step, 4)


def _wheel_sizes(mass: float) -> tuple[float, float]:
    main = max(0.03, _round(MAIN_WHEEL_M * (mass / 1.5) ** (1 / 3)))
    return main, max(0.025, _round(0.85 * main))


def _half_track(model: Model, h: float, a: float, b: float, wheel: float) -> float:
    """Half the main track for an overturn angle of OVERTURN_DEG: the CG at height ``h``, ``a``
    from the single wheel along the axis and the mains ``b`` from it; at least clear of the body."""
    d = h / math.tan(math.radians(OVERTURN_DEG))
    y = d * b / math.sqrt(a * a - d * d) if a > d else 0.35 * model.wing.span
    body = model.fuselage.width if model.fuselage else 0.0
    return _round(max(y, 0.5 * body + GEAR_WHEEL_WIDTH * wheel, 1.5 * wheel))


def layout(model: Model, kind: str = "tricycle") -> tuple[Gear, ...]:
    """A gear for ``model`` (its own ``[[gear]]`` is ignored): "tricycle" or "taildragger". Laid
    out three times over, each time with the last gear's own mass in the CG."""
    if kind not in ("tricycle", "taildragger"):
        raise ValueError(f"gear layout {kind!r}: tricycle or taildragger")
    if model.type == "multirotor":
        raise ValueError("a multirotor stands on its legs: no rolling gear")
    skin = _skin(model)
    props = _prop_rims(model)
    gear: tuple[Gear, ...] = ()
    for _ in range(3):
        cg = _cg(dataclasses.replace(model, gear=gear))
        gear = (_tricycle if kind == "tricycle" else _taildragger)(model, skin, props, cg)
    return gear


def _ceil(v: float, step: float = 0.005) -> float:
    return round(math.ceil(v / step - 1e-9) * step, 4)


def _floor(v: float, step: float = 0.005) -> float:
    return round(math.floor(v / step + 1e-9) * step, 4)


def _tricycle(model: Model, skin: list, props: list, cg: tuple[float, float]) -> tuple[Gear, ...]:
    xc, zc = cg
    main_d, small_d = _wheel_sizes(model.mass_kg * (1 + GEAR_MASS_FRACTION))
    kg = GEAR_MASS_FRACTION * model.mass_kg
    clear = _prop_clear_m(model)
    # level at rest: the ground under the belly and the props
    zg = min(min(p[2] for p in skin) - BELLY_CLEAR_M, min((p[2] for p in props), default=math.inf) - clear)
    tb, td = math.tan(math.radians(TIP_BACK_DEG)), math.tan(math.radians(TAIL_DOWN_DEG))
    xm = xc
    for _ in range(50):  # the mains move aft as the legs grow; the legs grow for the tail
        xm = _ceil(xc + (zc - zg) * tb)
        need = min((z - (x - xm) * td for x, _, z in skin + props if x > xm), default=zg)
        if need >= zg - 1e-6:
            break
        zg = need
    zg = _floor(zg)
    xm = _ceil(xc + (zc - zg) * tb)
    front = min(p[0] for p in skin)
    tractors = [d for d in prop_discs(model) if not d.pusher and abs(d.y) < 0.05]
    if tractors:
        front = max(front, max(d.x for d in tractors))
    xn = _round(max(front + small_d, xm - (xm - xc) / NOSE_SHARE))
    y = _half_track(model, zc - zg, xc - xn, xm - xn, main_d)
    return (
        Gear(
            x=xn,
            z=_round(zg + small_d / 2),
            name="nose gear",
            wheel_m=small_d,
            steer_deg=20.0,
            kg=round(0.35 * kg, 3),
        ),
        Gear(
            x=xm,
            y=y,
            z=_round(zg + main_d / 2),
            name="main gear",
            wheel_m=main_d,
            brake=True,
            kg=round(0.65 * kg, 3),
        ),
    )


def _taildragger(model: Model, skin: list, props: list, cg: tuple[float, float]) -> tuple[Gear, ...]:
    """The mains ahead of the CG, the tail wheel under the tail; at rest three-point, with the
    ground (through the mains' contact, rising aft at THREE_POINT_DEG) under everything."""
    xc, zc = cg
    main_d, small_d = _wheel_sizes(model.mass_kg * (1 + GEAR_MASS_FRACTION))
    tail_d = max(0.02, _round(0.5 * main_d))
    kg = GEAR_MASS_FRACTION * model.mass_kg
    clear = _prop_clear_m(model)
    t3 = math.tan(math.radians(THREE_POINT_DEG))
    # tail up (level on the mains) the props and belly clear; the CG then leans this far aft
    lean = math.tan(math.radians(TAILDRAGGER_CG_DEG - THREE_POINT_DEG))
    zg = min(min(p[2] for p in skin) - BELLY_CLEAR_M, min((p[2] for p in props), default=math.inf) - clear)
    pts = [(x, z, BELLY_CLEAR_M) for x, _, z in skin] + [(x, z, clear) for x, _, z in props]
    xm = xc
    for _ in range(50):  # three-point, nothing behind the mains below the ground
        xm = _floor(xc - (zc - zg) * lean)
        need = min((z - m - (x - xm) * t3 for x, z, m in pts if x > xm), default=zg)
        if need >= zg - 1e-6:
            break
        zg = need
    zg = _floor(zg)
    xm = _floor(xc - (zc - zg) * lean)

    # the tail wheel: under the rearmost skin that hangs lowest over the three-point ground
    # (the tail cone or the tailplane, not the top of the fin)
    def gap(p: tuple) -> float:
        return p[2] - (zg + (p[0] - xm) * t3)

    aft = sorted((p for p in skin if p[0] > xc), key=lambda p: -p[0])
    low = min(gap(p) for p in aft) if aft else 0.0
    rear = next(p for p in aft if gap(p) < low + 0.05) if aft else (xc + 0.5, 0.0, zc)
    xt = _round(rear[0] - tail_d)
    y = _half_track(model, zc - zg, xt - xc, xt - xm, main_d)
    return (
        Gear(
            x=xm,
            y=y,
            z=_round(zg + main_d / 2),
            name="main gear",
            wheel_m=main_d,
            brake=True,
            kg=round(0.8 * kg, 3),
        ),
        Gear(
            x=xt,
            z=_round(zg + (xt - xm) * t3 + tail_d / 2),
            name="tail wheel",
            wheel_m=tail_d,
            steer_deg=30.0,
            kg=round(0.2 * kg, 3),
        ),
    )


@dataclasses.dataclass(frozen=True)
class _Frame:
    """The ground at rest, in model axes: through the mains' contact (xm, zm) at slope s."""

    xm: float
    zm: float
    s: float

    @property
    def pitch(self) -> float:  # nose-up, rad
        return math.atan(self.s)

    def height(self, x: float, z: float) -> float:
        return ((z - self.zm) - self.s * (x - self.xm)) * math.cos(self.pitch)

    def aft(self, x: float, z: float) -> float:
        """Distance along the ground behind the mains' contact."""
        return ((x - self.xm) + self.s * (z - self.zm)) * math.cos(self.pitch)


def checks(model: Model) -> dict | None:
    """The gear measured standing: None unless it is one centreline wheel and one pair."""
    singles = [g for g in model.gear if g.y == 0]
    pairs = [g for g in model.gear if g.y > 0]
    if len(singles) != 1 or len(pairs) != 1:
        return None
    one, main = singles[0], pairs[0]
    xc, zc = _cg(model)
    tricycle = one.x < main.x
    zs, zmn = one.z - one.wheel_m / 2, main.z - main.wheel_m / 2
    fr = _Frame(main.x, zmn, (zs - zmn) / (one.x - main.x))
    h_cg = fr.height(xc, zc)
    d_cg = fr.aft(xc, zc)  # > 0: the CG behind the mains
    d_one = fr.aft(one.x, zs)
    skin = _skin(model)
    props = _prop_rims(model)
    out = {
        "kind": "tricycle" if tricycle else "taildragger",
        "rest_pitch_deg": round(math.degrees(fr.pitch), 2),
        "single_share": round(d_cg / d_one, 4) if d_one else 0.0,  # the nose or tail wheel's load
        "cg_angle_deg": round(math.degrees(math.atan2(-d_cg if tricycle else d_cg, h_cg)), 2),
        "cg_height_m": round(h_cg, 4),
        "half_track_m": main.y,
        "wheelbase_m": round(abs(d_one), 4),
        "belly_clear_m": round(min(fr.height(x, z) for x, _, z in skin), 4),
        "prop_clear_m": round(min((fr.height(x, z) for x, _, z in props), default=math.inf), 4)
        if props
        else None,
    }
    # overturn: the CG's height over its distance to the line from the single wheel to a main
    a, b = abs(d_cg - d_one), abs(d_one)
    d_line = main.y * a / math.hypot(b, main.y)
    out["overturn_deg"] = round(math.degrees(math.atan2(h_cg, d_line)), 2)
    if tricycle:
        # rocked back on the mains until the skin behind them touches
        angles = [math.atan2(fr.height(x, z), fr.aft(x, z)) for x, _, z in skin if fr.aft(x, z) > 1e-6]
        out["tail_strike_deg"] = round(math.degrees(min(angles)), 2) if angles else None
    else:
        # tail up (level on the mains): the prop's tips over the ground
        level = _Frame(main.x, zmn, 0.0)
        out["prop_clear_tail_up_m"] = (
            round(min(level.height(x, z) for x, _, z in props), 4) if props else None
        )
    out["findings"] = _findings(out)
    return out


def _findings(c: dict) -> list[tuple[str, str]]:
    f = []

    def add(level: str, text: str) -> None:
        f.append((level, text))

    share = c["single_share"]
    if c["kind"] == "tricycle":
        if c["cg_angle_deg"] <= 0:
            add(
                "error",
                f"the CG is behind the main wheels ({-c['cg_angle_deg']:.0f} deg): it sits on its tail",
            )
        elif c["cg_angle_deg"] < TIP_BACK_MIN_DEG:
            add(
                "warning",
                f"tip-back angle {c['cg_angle_deg']:.0f} deg: it tips onto its tail on rotation "
                f"(at least {TIP_BACK_MIN_DEG:.0f}; {TIP_BACK_DEG:.0f} is usual)",
            )
        lo, hi = NOSE_SHARE_RANGE
        if not lo <= share <= hi:
            add(
                "warning",
                f"the nose wheel carries {share:.0%} of the weight ({lo:.0%} to {hi:.0%}): "
                + (
                    "it will not steer"
                    if share < lo
                    else "it is hard to rotate and the nose leg takes a beating"
                ),
            )
        ts = c.get("tail_strike_deg")
        if ts is not None and ts < TAIL_DOWN_MIN_DEG:
            add(
                "warning",
                f"the tail strikes {ts:.0f} deg nose-up: too little to rotate (at least "
                f"{TAIL_DOWN_MIN_DEG:.0f})",
            )
    else:
        lo, hi = TAILDRAGGER_CG_RANGE
        if c["cg_angle_deg"] <= 0:
            add("error", "the CG is ahead of the main wheels: it noses over")
        elif not lo <= c["cg_angle_deg"] <= hi:
            add(
                "warning",
                f"the CG is {c['cg_angle_deg']:.0f} deg behind the mains three-point ({lo:.0f} to "
                f"{hi:.0f}): "
                + (
                    "it noses over under braking"
                    if c["cg_angle_deg"] < lo
                    else "the tail is heavy to lift and it ground-loops"
                ),
            )
        pc = c.get("prop_clear_tail_up_m")
        if pc is not None and pc <= 0:
            add("error", f"the prop strikes with the tail up ({pc * 1000:.0f} mm)")
    if c["overturn_deg"] > OVERTURN_MAX_DEG:
        add(
            "warning",
            f"overturn angle {c['overturn_deg']:.0f} deg: it rolls over in a turn on the ground "
            f"(at most {OVERTURN_MAX_DEG:.0f}; widen the track)",
        )
    if c["prop_clear_m"] is not None and c["prop_clear_m"] <= 0:
        add("error", f"the prop touches the ground standing ({c['prop_clear_m'] * 1000:.0f} mm)")
    if c["belly_clear_m"] <= 0:
        add("error", f"the airframe touches the ground standing ({c['belly_clear_m'] * 1000:.0f} mm)")
    return f


# ---------------------------------------------------------------------------- revision text
_TABLE = re.compile(r"^\s*\[\[?([A-Za-z_][\w.]*)\]\]?\s*(#.*)?$")


def gear_toml(gear: tuple[Gear, ...]) -> str:
    """``[[gear]]`` tables for ``gear``, in the order given."""
    out = []
    for g in gear:
        lines = ["[[gear]]", f'name = "{g.name}"', f"x = {g.x:.4g}"]
        if g.y:
            lines.append(f"y = {g.y:.4g}")
        lines += [f"z = {g.z:.4g}", f"wheel_m = {g.wheel_m:.4g}"]
        if g.steer_deg:
            lines.append(f"steer_deg = {g.steer_deg:.4g}")
        if g.brake:
            lines.append("brake = true")
        if g.kg:
            lines.append(f"kg = {g.kg:.4g}")
        out.append("\n".join(lines))
    return "\n\n".join(out)


def replace_gear(text: str, gear: tuple[Gear, ...]) -> str:
    """The revision file ``text`` with its ``[[gear]]`` tables (and the comment block right
    above the first) replaced by ``gear``'s, where the first stood or else before
    ``[propulsion]`` (else at the end). An empty ``gear`` removes them."""
    lines = text.splitlines()
    keep: list[str] = []
    at = None
    i = 0
    while i < len(lines):
        m = _TABLE.match(lines[i])
        if m and lines[i].lstrip().startswith("[[") and m.group(1) == "gear":
            if at is None:
                while keep and (keep[-1].lstrip().startswith("#") or not keep[-1].strip()):
                    keep.pop()
                at = len(keep)
            i += 1
            while i < len(lines) and not _TABLE.match(lines[i]):
                i += 1
            continue
        keep.append(lines[i])
        i += 1
    block = gear_toml(gear)
    if at is None:
        at = next((k for k, s in enumerate(keep) if s.strip().startswith("[propulsion]")), len(keep))
    if not block:
        return "\n".join(keep).rstrip("\n") + "\n"
    head = keep[:at]
    while head and not head[-1].strip():
        head.pop()
    tail = keep[at:]
    while tail and not tail[0].strip():
        tail.pop(0)
    note = "# Landing gear (laid out by `design gear`): axle station x and height z, model axes."
    parts = ["\n".join(head), note + "\n" + block] + (["\n".join(tail)] if tail else [])
    return "\n\n".join(parts).rstrip("\n") + "\n"


def summary_lines(c: dict | None) -> list[str]:
    if c is None:
        return ["  landing gear: none (or not one wheel and a pair)"]
    kind = "tricycle" if c["kind"] == "tricycle" else "tail-dragger"
    which = "nose" if c["kind"] == "tricycle" else "tail"
    angle = "tip-back" if c["kind"] == "tricycle" else "CG behind the mains"
    out = [
        f"  {kind}: sits {c['rest_pitch_deg']:+.1f} deg, {which} wheel {c['single_share']:.0%} of the weight,"
        " "
        f"{angle} {c['cg_angle_deg']:.0f} deg, overturn {c['overturn_deg']:.0f} deg",
        f"  wheelbase {c['wheelbase_m'] * 1000:.0f} mm, track {2 * c['half_track_m'] * 1000:.0f} mm, "
        f"belly clear {c['belly_clear_m'] * 1000:.0f} mm"
        + (f", prop clear {c['prop_clear_m'] * 1000:.0f} mm" if c["prop_clear_m"] is not None else "")
        + (
            f" ({c['prop_clear_tail_up_m'] * 1000:.0f} tail up)"
            if c.get("prop_clear_tail_up_m") is not None
            else ""
        )
        + (
            f", tail strikes at {c['tail_strike_deg']:.0f} deg"
            if c.get("tail_strike_deg") is not None
            else ""
        ),
    ]
    out += [f"  ! {level}: {text}" for level, text in c["findings"]]
    return out
