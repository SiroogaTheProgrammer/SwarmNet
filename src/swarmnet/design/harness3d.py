"""The electrical design (``electronics``) as 3D parts for the CAD view and exports.

Each wire run becomes one tube part along its routed waypoints, drawn at the bundle's
diameter (at least 3 mm across so it reads on screen); each board the electronics adds to
the airframe (power module, distribution board, BECs, ESCs, servos, receivers) becomes a box.
Boards that are already internal parts of the model (battery, flight controller, computer,
cameras...) are not drawn twice. All in the ``harness`` group, which is not wetted area,
not enclosed volume, and is left out of the fit check.
"""

from __future__ import annotations

import math

from . import geometry
from .model import Model

MIN_RADIUS = 0.0015
NEW_HARDWARE = ("power", "esc", "servo", "radio")
# segments of one run stop 10 µm short of each joint: coincident caps would weld into
# non-manifold edges, and a closed part is a set of closed solids
JOINT_GAP = 1e-5


def _trimmed(a: tuple, b: tuple) -> tuple[tuple, tuple]:
    d = math.dist(a, b)
    t = JOINT_GAP / d
    return (
        tuple(a[i] + (b[i] - a[i]) * t for i in range(3)),
        tuple(b[i] - (b[i] - a[i]) * t for i in range(3)),
    )


def harness_parts(model: Model) -> tuple[list[geometry.Part], dict]:
    """(parts, summary): the harness tubes and the added boards, and a short summary."""
    from . import electronics as el

    design = el.generate_electronics(model)
    payload = el.harness_3d(design)
    known = {p.name for p in geometry.build(model) if p.group == "internal"}
    parts: list[geometry.Part] = []
    for b in payload["bundles"]:
        pts = [tuple(p) for p in b["waypoints"]]
        r = max(b["diameter_m"] / 2, MIN_RADIUS)
        segs = [
            geometry.cylinder("", "wire", "harness", *_trimmed(pts[i], pts[i + 1]), r, n=8)
            for i in range(len(pts) - 1)
            if math.dist(pts[i], pts[i + 1]) > 2 * JOINT_GAP
        ]
        if not segs:
            continue
        w = next((w for w in design.wires if w.id == b["id"]), None)
        note = (
            f"{w.conductors} x AWG {w.awg}, {w.length_m * 1000:.0f} mm, {w.current_a:.1f} A, "
            f"drop {w.vdrop_pct:.1f} %, {w.mass_g:.1f} g"
            if w
            else ""
        )
        p = geometry.merge(f"{b['id']} {b['net']}", b["kind"], "harness", segs, note=note)
        p.meta = {"awg": b["awg"], "color": b["color"]}
        parts.append(p)
    for d in payload["boards"]:
        if d["category"] not in NEW_HARDWARE or d["name"] in known:
            continue
        p = geometry.box(f"{d['ref']} {d['name']}", "board", tuple(d["center"]), tuple(d["size"]))
        p.group = "harness"
        p.meta["category"] = d["category"]
        parts.append(p)
    summary = {
        "runs": len(design.wires),
        "harness_g": sum(w.mass_g for w in design.wires),
        "findings": [{"level": f.level, "code": f.code, "text": f.text} for f in design.findings],
    }
    return parts, summary
