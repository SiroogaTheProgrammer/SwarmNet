"""Balance: where the centre of gravity is, where it has to be, and what moves it.

Everything here is first moments about the datum (x aft, metres): the CG is Σ m·x / Σ m. The
neutral point comes from the vortex-lattice analysis (``performance.analyse``), so the static
margin is (x_np − x_cg) / MAC. Two fixes are solved exactly, not searched:

* moving one item:   x_cg' = x_cg + m_i (x_i' − x_i) / M      ⇒  x_i' = x_i + M (x_t − x_cg) / m_i
* adding ballast b at x_b:  x_cg' = (M x_cg + b x_b) / (M + b)  ⇒  b = M (x_t − x_cg) / (x_b − x_t)

Adding mass does not move the neutral point (it is aerodynamic), so the target x_t is fixed.
Limits: the mass items carry x only, so lateral balance is assumed symmetric, and the vertical
CG is not computed (the items have no z).
"""

from __future__ import annotations

import dataclasses
import math

from .model import Model
from .performance import analyse

TARGET_MARGIN = 0.10  # static margin the "fix" aims for: mid-range for small fixed wings


def _cg(items: list[tuple[str, float, float]]) -> tuple[float, float]:
    m = sum(k for _, k, _ in items)
    return m, (sum(k * x for _, k, x in items) / m if m > 0 else 0.0)


def battery_name(model: Model) -> str | None:
    return (model.battery.name or "battery") if model.battery else None


def balance(model: Model, target_margin: float = TARGET_MARGIN, report: dict | None = None) -> dict:
    """The balance sheet of ``model``: items and moments, CG against the neutral point and the
    safe range, exact fixes, the fingertip balance point and what dropping each item does."""
    rep = report or analyse(model)
    st, geo = rep["stability"], rep["geometry"]
    x_np, mac = st["x_np"], geo["c_ref"]
    lo, hi = st["cg_range"]  # forward and aft CG limits, m
    items = [(i.name, i.kg, i.x) for i in model.mass_items]
    mass, cg = _cg(items)
    margin = (x_np - cg) / mac
    target = x_np - target_margin * mac

    rows = [
        {
            "name": n,
            "kg": k,
            "x": x,
            "moment_kgm": k * x,
            "arm_m": x - cg,  # + aft of the CG
            "share": k * (x - cg),  # its pull on the balance (kg·m about the CG); sums to 0
        }
        for n, k, x in items
    ]

    # fix 1: slide the battery (the usual trim weight)
    fixes = []
    bat = battery_name(model)
    f = model.fuselage
    bay = (f.x + 0.03, f.x + f.length - 0.03) if f else None
    if model.battery and model.battery.kg > 0:
        b = model.battery
        x_new = b.x + mass * (target - cg) / b.kg
        inside = bay is None or bay[0] <= x_new <= bay[1]
        fixes.append(
            {
                "kind": "move",
                "item": bat,
                "from_x": b.x,
                "to_x": x_new,
                "delta_m": x_new - b.x,
                "fits": inside,
                "text": (
                    f"move the {bat} {abs(x_new - b.x) * 1000:.0f} mm {'forward' if x_new < b.x else 'aft'}"
                    f" (to x = {x_new * 1000:.0f} mm) for a {target_margin:.0%} margin"
                    + ("" if inside else ": that is outside the fuselage bay")
                ),
            }
        )
    # fix 2: ballast at the nose (CG too far aft) or the tail end (too far forward)
    nose = (f.x + 0.02) if f else (model.wing.x - 0.02)
    tail = (f.x + f.length - 0.02) if f else max(s.x + s.root_chord for s in model.surfaces)
    x_b = nose if target < cg else tail
    if abs(target - cg) > 1e-6 and abs(x_b - target) > 1e-6:
        ballast = mass * (target - cg) / (x_b - target)
        if ballast > 0:
            fixes.append(
                {
                    "kind": "ballast",
                    "kg": ballast,
                    "x": x_b,
                    "text": f"or add {ballast * 1000:.0f} g of ballast at x = {x_b * 1000:.0f} mm "
                    f"({'nose' if x_b == nose else 'tail'}): {ballast / mass:.1%} more mass",
                }
            )

    # what leaving out each removable item (battery, payload, avionics) does to the margin;
    # the airframe's own masses are not removable
    removable = {c.name or c.id for c in model.components} | ({bat} if bat else set())
    drops = []
    for n, k, _x in items:
        if n not in removable:
            continue
        rest = [it for it in items if it[0] != n]
        if not rest or k <= 0:
            continue
        _, c2 = _cg(rest)
        m2 = (x_np - c2) / mac
        drops.append(
            {
                "without": n,
                "cg_x": c2,
                "static_margin": m2,
                "in_range": lo <= c2 <= hi,
                "shift_mm": (c2 - cg) * 1000,
            }
        )
    drops.sort(key=lambda d: -abs(d["shift_mm"]))

    # the fingertip test: where to lift the wing so it balances level
    w = model.wing
    le_quarter = w.x + 0.25 * w.semi_span * math.tan(math.radians(w.sweep_deg))
    status = "ok" if lo <= cg <= hi else ("nose-heavy" if cg < lo else "tail-heavy")
    if margin < 0:
        status = "unstable"
    return {
        "model": {"codename": model.codename, "revision": model.revision, "name": model.name},
        "mass_kg": mass,
        "cg_x": cg,
        "x_np": x_np,
        "mac": mac,
        "mac_x": w.mac_x,
        "cg_percent_mac": (cg - w.mac_x) / w.mac * 100,
        "static_margin": margin,
        "cg_range": [lo, hi],
        "target_margin": target_margin,
        "target_x": target,
        "status": status,
        "items": rows,
        "fixes": fixes,
        "drops": drops,
        "battery": bat,
        "battery_mm_per_10mm": (model.battery.kg / mass * 10) if model.battery and mass else 0.0,
        "balance_point": {
            "behind_root_le_mm": (cg - w.x) * 1000,
            "quarter_span_y_mm": 0.25 * w.semi_span * 1000,
            "behind_le_at_quarter_span_mm": (cg - le_quarter) * 1000,
        },
        "notes": [
            "lateral balance assumed symmetric: the mass items carry x only",
            "vertical CG not computed: the items have no z",
        ],
    }


def with_positions(model: Model, moves: dict[str, float]) -> Model:
    """``model`` with items moved to new x (by name), for what-if balancing."""
    masses = tuple(dataclasses.replace(m, x=moves.get(m.name, m.x)) for m in model.masses)
    comps = tuple(dataclasses.replace(c, x=moves.get(c.name or c.id, c.x)) for c in model.components)
    bat = model.battery
    if bat and (bat.name or "battery") in moves:
        bat = dataclasses.replace(bat, x=moves[bat.name or "battery"])
    return dataclasses.replace(model, masses=masses, components=comps, battery=bat)


def summary_lines(b: dict) -> list[str]:
    m = b["model"]
    lo, hi = b["cg_range"]
    out = [
        f"{m['codename']} rev {m['revision']}: {b['mass_kg']:.3f} kg, CG x = {b['cg_x'] * 1000:.1f} mm "
        f"({b['cg_percent_mac']:.1f} % MAC), neutral point {b['x_np'] * 1000:.1f} mm",
        f"  static margin {b['static_margin']:.1%}; safe CG {lo * 1000:.0f}..{hi * 1000:.0f} mm: "
        f"{b['status']}",
        f"  balance it on your fingertips {b['balance_point']['behind_root_le_mm']:.0f} mm behind the root "
        "leading edge",
    ]
    out += [f"  fix: {f['text']}" for f in b["fixes"]]
    for d in b["drops"][:4]:
        flag = "" if d["in_range"] else "  OUT OF RANGE"
        out.append(
            f"  without {d['without']}: CG {d['shift_mm']:+.0f} mm, margin {d['static_margin']:.1%}{flag}"
        )
    return out
