"""Change an aircraft's configuration in its revision text: add a lifting surface (tail, fin,
V-tail, canard, winglets) sized by the textbook volume coefficients, remove one, or size the
tails, to a volume coefficient or to a static margin flown through the vortex lattice. The
revision's other tables and its comments are kept; an added surface brings an estimated
``[[mass]]`` item (weigh it), a removed or resized one says how much mass to take off.

Volume coefficients (Raymer, *Aircraft Design*, table 6.4, homebuilt and sailplane; small
UAVs sit in the same range): horizontal V_h = S_h l_h / (S c) about 0.45, vertical
V_v = S_v l_v / (S b) about 0.035, canard V_c about 0.12. A V-tail gives both by its
projections (Purser and Campbell, NACA Report 823): S cos^2(Gamma) and S sin^2(Gamma)."""

from __future__ import annotations

import dataclasses
import math
import re

from .model import MassItem, Model, Surface, model_from_toml
from .synth.mass import SERVO_KG, tail_kg

V_H = 0.45
V_V = 0.035
V_C = 0.12
HTAIL_AR, HTAIL_TAPER = 4.0, 0.7
FIN_AR, FIN_TAPER, FIN_SWEEP = 1.5, 0.6, 25.0  # fin AR: height^2 / area
CANARD_AR, CANARD_TAPER = 6.0, 0.8
WINGLET_HEIGHT = 0.12  # of the semi-span
TAIL_FOIL = "naca0009"
MATERIAL = "printed"
KINDS = ("htail", "fin", "vtail", "canard", "winglets")
STATIC_MARGIN = 0.10
_HEAD = re.compile(r"^\s*\[\[?\s*([A-Za-z_][\w.]*)\s*\]\]?\s*(#.*)?$")


# --- measuring ---


def quarter_mac_x(s: Surface) -> float:
    return s.mac_x + 0.25 * s.mac


def _canard(model: Model, s: Surface) -> bool:
    return s.role == "htail" and quarter_mac_x(s) < quarter_mac_x(model.wing)


def volumes(model: Model, digits: int | None = 4) -> dict:
    """Tail volume coefficients from the surfaces: horizontal (tails behind the wing, a
    V-tail's horizontal projection), vertical (fins, a V-tail's vertical projection; winglets
    count), canard. Rounded to ``digits`` (None: exact, for an optimiser's differences)."""
    w = model.wing
    s_w, c, b, xw = w.area, w.mac, w.span, quarter_mac_x(w)
    v_h = v_v = v_c = 0.0
    for s in model.surfaces:
        if s is w or s.role == "wing":
            continue
        arm = quarter_mac_x(s) - xw
        if s.role == "vtail":
            g = math.radians(s.dihedral_deg)
            v_h += s.area * math.cos(g) ** 2 * arm / (s_w * c)
            v_v += s.area * math.sin(g) ** 2 * arm / (s_w * b)
        elif _canard(model, s):
            v_c += s.area * -arm / (s_w * c)
        elif s.role == "htail":
            v_h += s.area * arm / (s_w * c)
        elif s.role == "fin":
            v_v += s.area * arm / (s_w * b)
    out = {"v_h": v_h, "v_v": v_v, "v_c": v_c}
    return out if digits is None else {k: round(v, digits) for k, v in out.items()}


def _tail_end(model: Model) -> float:
    """Where the tail's trailing edge goes: the fuselage's end, else 2.5 MACs behind the wing."""
    w, f = model.wing, model.fuselage
    return f.x + f.length if f else w.x + w.root_chord + 2.5 * w.mac


def _planform(area: float, ar: float, taper: float) -> tuple[float, float, float]:
    span = math.sqrt(ar * area)
    cr = 2 * area / (span * (1 + taper))
    return span, cr, taper * cr


def _behind(model: Model, area_for_arm, ar: float, taper: float, sweep: float, mirror: bool, vertical: bool):
    """A tail whose root trailing edge is at the tail end, its area from its own arm."""
    xw, x_end = quarter_mac_x(model.wing), _tail_end(model)
    s = Surface("", "", x_end - 0.1, 0.1, 0.1, 0.07, sweep_deg=sweep, mirror=mirror, vertical=vertical)
    for _ in range(8):
        arm = max(0.05, quarter_mac_x(s) - xw)
        span, cr, ct = _planform(area_for_arm(arm), ar, taper)
        s = dataclasses.replace(s, span=span, root_chord=cr, tip_chord=ct, x=x_end - cr)
    return s


def new_surface(model: Model, kind: str) -> list[Surface]:
    """The surface(s) ``add`` puts on: sized for the textbook volume coefficient against this
    wing. "vtail" replaces the stab and fin it finds (it returns only the V-tail)."""
    if kind not in KINDS:
        raise ValueError(f"surface kind {kind!r}: one of {', '.join(KINDS)}")
    if model.type == "multirotor" or not any(s.role == "wing" for s in model.surfaces):
        raise ValueError(f"{model.codename} has no wing to size a {kind} against")
    w = model.wing
    have = {
        "htail": [
            x for x in model.surfaces if (x.role == "htail" and not _canard(model, x)) or x.role == "vtail"
        ],
        "fin": [
            x
            for x in model.surfaces
            if x.role == "vtail" or (x.role == "fin" and abs(x.y) < 0.3 * w.semi_span)
        ],
        "canard": [x for x in model.surfaces if _canard(model, x)],
        "winglets": [x for x in model.surfaces if x.role == "fin" and abs(x.y) > 0.8 * w.semi_span],
    }.get(kind, [])
    if have:
        raise ValueError(f"it has {have[0].name!r} already: size or remove it instead")
    s_w, c, b = w.area, w.mac, w.span
    f = model.fuselage
    body_top = (f.width * 0.35) if f else w.z
    names = {s.name for s in model.surfaces}

    def name(base: str) -> str:
        n, k = base, 2
        while n in names:
            n, k = f"{base} {k}", k + 1
        return n

    if kind == "htail":
        s = _behind(model, lambda arm: V_H * s_w * c / arm, HTAIL_AR, HTAIL_TAPER, 0.0, True, False)
        return [
            dataclasses.replace(
                s, name=name("stab"), role="htail", z=0.0, airfoil=TAIL_FOIL, controls=("elevator",)
            )
        ]
    if kind == "fin":
        s = _behind(model, lambda arm: V_V * s_w * b / arm, FIN_AR, FIN_TAPER, FIN_SWEEP, False, True)
        return [
            dataclasses.replace(
                s, name=name("fin"), role="fin", z=body_top, airfoil=TAIL_FOIL, controls=("rudder",)
            )
        ]
    if kind == "vtail":
        # both projections at once: S_h = V_H S c / l, S_v = V_V S b / l; Gamma from their ratio
        def area(arm: float) -> float:
            return (V_H * s_w * c + V_V * s_w * b) / arm

        s = _behind(model, area, HTAIL_AR * 0.8, HTAIL_TAPER, 0.0, True, False)
        arm = quarter_mac_x(s) - quarter_mac_x(w)
        gamma = math.degrees(math.atan(math.sqrt((V_V * s_w * b / arm) / (V_H * s_w * c / arm))))
        return [
            dataclasses.replace(
                s,
                name=name("v-tail"),
                role="vtail",
                z=body_top,
                dihedral_deg=round(gamma, 1),
                airfoil=TAIL_FOIL,
                controls=("ruddervator",),
            )
        ]
    if kind == "canard":
        xw = quarter_mac_x(w)
        x_nose = f.x if f else w.x - 2.0 * c
        s = Surface("", "", x_nose + 0.05, 0.1, 0.05, 0.04)
        for _ in range(8):
            arm = max(0.05, xw - quarter_mac_x(s))
            span, cr, ct = _planform(V_C * s_w * c / arm, CANARD_AR, CANARD_TAPER)
            s = dataclasses.replace(
                s, span=span, root_chord=cr, tip_chord=ct, x=x_nose + 0.08 * (f.length if f else c)
            )
        return [
            dataclasses.replace(
                s,
                name=name("canard"),
                role="htail",
                z=body_top,
                incidence_deg=2.0,
                airfoil="naca2412",
                controls=("elevator",),
            )
        ]
    # winglets: on the tips, swept, toed nowhere (a design choice left to the user)
    h = WINGLET_HEIGHT * w.semi_span
    tip_x = w.x + w.semi_span * math.tan(math.radians(w.sweep_deg))
    tip_z = w.z + w.semi_span * math.tan(math.radians(w.dihedral_deg))
    cr = 0.9 * w.tip_chord
    return [
        Surface(
            name("winglets"),
            "fin",
            round(tip_x + 0.1 * w.tip_chord, 4),
            round(h, 4),
            round(cr, 4),
            round(0.4 * cr, 4),
            y=round(w.semi_span, 4),
            z=round(tip_z, 4),
            sweep_deg=35.0,
            airfoil=TAIL_FOIL,
            mirror=True,
            vertical=True,
        )
    ]


def surface_kg(s: Surface) -> float:
    """Estimated mass of a tail-like surface: printed skin and ribs (``synth.mass``), and a
    servo per control per side."""
    sides = 2 if s.mirror else 1
    return tail_kg(s.area, MATERIAL) + SERVO_KG * len(s.controls) * sides


# --- revision text ---


def _fmt(v) -> str:
    if isinstance(v, bool):
        return "true" if v else "false"
    if isinstance(v, float):
        r = round(v, 4)
        return repr(r) if r != int(r) else f"{int(r)}.0"
    if isinstance(v, (tuple, list)):
        return "[" + ", ".join(_fmt(x) for x in v) + "]"
    if isinstance(v, str):
        return '"' + v.replace("\\", "\\\\").replace('"', '\\"') + '"'
    return str(v)


def surface_toml(s: Surface) -> str:
    """A ``[[surface]]`` table: the fields that differ from the defaults."""
    lines = ["[[surface]]", f"name = {_fmt(s.name)}", f"role = {_fmt(s.role)}"]
    for fld in dataclasses.fields(Surface):
        if fld.name in ("name", "role"):
            continue
        v = getattr(s, fld.name)
        if fld.default is not dataclasses.MISSING and v == fld.default:
            continue
        lines.append(f"{fld.name} = {_fmt(v)}")
    return "\n".join(lines) + "\n"


def mass_toml(m: MassItem) -> str:
    out = ["[[mass]]", f"name = {_fmt(m.name)}", f"kg = {_fmt(round(m.kg, 3))}", f"x = {_fmt(m.x)}"]
    if m.z:
        out.append(f"z = {_fmt(m.z)}")
    return "\n".join(out) + "\n"


def _spans(lines: list[str], header: str) -> list[tuple[int, int]]:
    """Line ranges [start, end) of each ``[[header]]`` table (or the one ``[header]``): from its
    header to the next table, less the blank and comment lines just before that one (they
    belong to it)."""
    heads = [
        (i, m.group(1), line.lstrip().startswith("[["))
        for i, line in enumerate(lines)
        if (m := _HEAD.match(line))
    ]
    out = []
    for k, (i, name, _arr) in enumerate(heads):
        if name != header:
            continue
        end = heads[k + 1][0] if k + 1 < len(heads) else len(lines)
        while end > i + 1 and (not lines[end - 1].strip() or lines[end - 1].lstrip().startswith("#")):
            end -= 1
        out.append((i, end))
    return out


def remove_table(text: str, header: str, occurrence: int) -> str:
    lines = text.splitlines(keepends=True)
    spans = _spans(lines, header)
    if not 0 <= occurrence < len(spans):
        raise ValueError(f"there is no [[{header}]] number {occurrence + 1}")
    a, b = spans[occurrence]
    if b < len(lines) and not lines[b].strip():  # and one blank line after it
        b += 1
    return "".join(lines[:a] + lines[b:])


def append_table(text: str, header: str, table: str) -> str:
    """Insert ``table`` after the last ``[[header]]`` (else at the end)."""
    lines = text.splitlines(keepends=True)
    spans = _spans(lines, header)
    if not spans:
        return text.rstrip("\n") + "\n\n" + table
    end = spans[-1][1]
    return "".join(lines[:end]) + "\n" + table + "".join(lines[end:])


def set_fields(text: str, header: str, occurrence: int, values: dict) -> str:
    """Set ``key = value`` in that table, keeping a trailing comment; adds missing keys."""
    lines = text.splitlines(keepends=True)
    a, b = _spans(lines, header)[occurrence]
    for key, v in values.items():
        pat = re.compile(rf"^(\s*{re.escape(key)}\s*=\s*)(\"[^\"]*\"|[^#\n]*?)(\s*#[^\n]*)?(\n?)$")
        for i in range(a + 1, b):
            m = pat.match(lines[i])
            if m:
                comment = m.group(3) or ""
                lines[i] = f"{m.group(1)}{_fmt(v)}{comment}{m.group(4)}"
                break
        else:
            lines.insert(a + 1, f"{key} = {_fmt(v)}\n")
            b += 1
    return "".join(lines)


# --- the operations ---


def add(text: str, kind: str) -> tuple[str, list[str]]:
    """Add a ``kind`` surface (a V-tail takes the stab and fin's place). Returns the new text
    and what was done."""
    m = model_from_toml(text)
    notes = []
    news = new_surface(m, kind)
    if kind == "vtail":
        gone = [
            i
            for i, s in enumerate(m.surfaces)
            if (s.role == "htail" and not _canard(m, s)) or (s.role == "fin" and s.y == 0)
        ]
        for i in reversed(gone):
            text, said = _take_off(text, m.surfaces[i], i)
            notes += said
    for s in news:
        text = append_table(text, "surface", surface_toml(s))
        kg = surface_kg(s)
        item = MassItem(
            f"{s.name} (added by design configure: estimated, weigh it)",
            kg,
            round(quarter_mac_x(s), 4),
            round(s.z, 4),
        )
        text = append_table(text, "mass", mass_toml(item))
        notes.append(f"added {s.name!r}: {s.area * 1e4:.0f} cm2, {kg * 1000:.0f} g estimated")
    return text, notes


def remove(text: str, index: int) -> tuple[str, list[str]]:
    m = model_from_toml(text)
    if not 0 <= index < len(m.surfaces):
        raise ValueError(f"there is no surface number {index + 1}")
    s = m.surfaces[index]
    if s.role == "wing" and sum(x.role == "wing" for x in m.surfaces) == 1:
        raise ValueError("the wing is the last one: an aircraft needs a wing")
    return _take_off(text, s, index)


def _take_off(text: str, s: Surface, index: int) -> tuple[str, list[str]]:
    """Remove surface ``index`` and its estimated mass: a negative ``[[mass]]`` item, since the
    revision's own mass items lump the surface with others (fold it in when weighing)."""
    kg = surface_kg(s)
    text = remove_table(text, "surface", index)
    item = MassItem(
        f"{s.name} removed (design configure: its estimated mass taken off)",
        -kg,
        round(quarter_mac_x(s), 4),
        round(s.z, 4),
    )
    text = append_table(text, "mass", mass_toml(item))
    return text, [f"removed {s.name!r} and its estimated {kg * 1000:.0f} g"]


def _scaled(s: Surface, k: float) -> Surface:
    """The surface with its area times ``k``: span and chords times sqrt(k), the root
    trailing edge where it was."""
    r = math.sqrt(k)
    cr = s.root_chord * r
    return dataclasses.replace(
        s, span=s.span * r, root_chord=cr, tip_chord=s.tip_chord * r, x=s.x + s.root_chord - cr
    )


def _write(text: str, index: int, s: Surface) -> str:
    vals = {
        "span": round(s.span, 4),
        "root_chord": round(s.root_chord, 4),
        "tip_chord": round(s.tip_chord, 4),
        "x": round(s.x, 4),
    }
    if s.role == "vtail":
        vals["dihedral_deg"] = round(s.dihedral_deg, 2)
    return set_fields(text, "surface", index, vals)


def _sized(model: Model, s: Surface, kh: float, kv: float) -> Surface:
    """``s`` with its horizontal projection times ``kh`` and its vertical one times ``kv``: a
    stab by kh, a fin by kv, a V-tail by both (its area and dihedral solved from them)."""
    if s.role == "vtail":
        g = math.radians(s.dihedral_deg)
        sh, sv = s.area * math.cos(g) ** 2 * kh, s.area * math.sin(g) ** 2 * kv
        out = _scaled(s, (sh + sv) / s.area)
        return dataclasses.replace(
            out, dihedral_deg=math.degrees(math.atan(math.sqrt(sv / sh))) if sh > 0 else 90.0
        )
    if s.role == "fin":
        return _scaled(s, kv)
    if s.role == "htail" and not _canard(model, s):
        return _scaled(s, kh)
    return s


def _apply(text: str, model: Model, kh: float, kv: float) -> str:
    for i, s in enumerate(model.surfaces):
        new = _sized(model, s, kh, kv)
        if new != s:
            text = _write(text, i, new)
    return text


def size_tails(
    text: str, *, v_h: float | None = None, v_v: float | None = None, static_margin: float | None = None
) -> tuple[str, list[str]]:
    """Size the tails: the stab (a V-tail's horizontal projection) for ``static_margin`` (a
    fraction of the MAC, through the vortex lattice), or the tails to the volume coefficients
    ``v_h`` / ``v_v``. Planforms keep their aspect ratio, taper and root trailing edge; a
    V-tail's dihedral moves so the projection not being sized stays as it was."""
    from .performance import analyse

    m = model_from_toml(text)
    notes = []
    vol = volumes(m)
    if (v_h is not None or static_margin is not None) and vol["v_h"] <= 0:
        raise ValueError("there is no stab or V-tail to size")
    if v_v is not None and vol["v_v"] <= 0:
        raise ValueError("there is no fin to size")

    def kg_change(after: Model) -> float:
        return sum(surface_kg(b) - surface_kg(a) for a, b in zip(m.surfaces, after.surfaces, strict=True))

    if static_margin is not None:

        def margin(k: float) -> float:
            return analyse(model_from_toml(_apply(text, m, k, 1.0)))["stability"]["static_margin"]

        k0, k1 = 1.0, 1.3
        f0, f1 = margin(k0) - static_margin, margin(k1) - static_margin
        for _ in range(12):  # secant on the stab's area
            if abs(f1) < 0.002 or f1 == f0:
                break
            k0, k1, f0 = k1, max(0.2, min(4.0, k1 - f1 * (k1 - k0) / (f1 - f0))), f1
            f1 = margin(k1) - static_margin
        if abs(f1) > 0.01:
            raise ValueError(
                f"the stab cannot reach a {static_margin:.0%} static margin by its size alone "
                f"(closest {f1 + static_margin:.1%}): move the CG or the wing"
            )
        new = _apply(text, m, k1, 1.0)
        notes.append(
            f"stab area x{k1:.2f} for a {f1 + static_margin:.1%} static margin "
            f"(about {kg_change(model_from_toml(new)) * 1000:+.0f} g of tail: update its [[mass]])"
        )
        return new, notes
    kh = v_h / vol["v_h"] if v_h is not None else 1.0
    kv = v_v / vol["v_v"] if v_v is not None else 1.0
    for _ in range(10):  # the arms move a little as the chords do
        got = volumes(model_from_toml(_apply(text, m, kh, kv)))
        if v_h is not None:
            kh *= v_h / got["v_h"]
        if v_v is not None:
            kv *= v_v / got["v_v"]
    new = _apply(text, m, kh, kv)
    got = volumes(model_from_toml(new))
    if v_h is not None:
        notes.append(f"stab x{kh:.2f}: V_h {vol['v_h']:.3f} -> {got['v_h']:.3f}")
    if v_v is not None:
        notes.append(f"fins x{kv:.2f}: V_v {vol['v_v']:.3f} -> {got['v_v']:.3f}")
    if notes:
        notes.append(f"about {kg_change(model_from_toml(new)) * 1000:+.0f} g of tail: update its [[mass]]")
    return new, notes
