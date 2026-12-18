"""Ground effect from the vortex lattice: the aircraft's own lift, induced drag and pitching
moment near the ground, by the method of images (``vlm.build(..., ground_z=...)``).

Near the ground the wake cannot sink freely: the image vortices below the ground cut the
downwash at the wing, so the same angle of attack makes more lift, the same lift costs less
induced drag (Wieselsberger's factor ``phi``), and a tail behind the wing sees less downwash,
which pitches the nose down. All three come out of the lattice, so a low wing, a high wing, a
flying wing and a canard each get their own; the tests check ``phi`` against Wieselsberger's
formula and Hoerner's fit for a plain wing.

Heights are of the centre of gravity above the ground, over the span, with the aircraft level
(the plane parallel to its x-y plane). Honest limits: no bank (the low wing tip would see more
ground than the high one), no pitch attitude in the geometry, a flat rigid ground, and the
landing gear and fuselage are not in the lattice.
"""

from __future__ import annotations

import dataclasses
import math

from . import vlm
from .model import Model

# CG height over span at which the table is computed; above the last row the effect is ignored
# (phi there is within 1 % of free air)
HEIGHTS = (0.05, 0.075, 0.1, 0.15, 0.2, 0.3, 0.45, 0.65, 1.0, 1.5)
ALPHAS_DEG = (0.0, 4.0)


def _coeffs(lat: vlm.Lattice, ref: tuple[float, float, float]) -> tuple[float, float, float, float, float]:
    """(CL at 0, CL slope /rad, Cm at 0, Cm slope /rad, CDi / CL^2) from two angles."""
    c0, c1 = (vlm.coefficients(lat, a, 0.0, ref) for a in ALPHAS_DEG)
    da = math.radians(ALPHAS_DEG[1] - ALPHAS_DEG[0])
    return c0.cl, (c1.cl - c0.cl) / da, c0.cm, (c1.cm - c0.cm) / da, c1.cdi / (c1.cl * c1.cl or 1e-12)


def ground_effect(
    model: Model, cg_z: float = 0.0, heights: tuple[float, ...] = HEIGHTS, n_span: int = 12, n_chord: int = 2
) -> dict:
    """Ground-effect table of ``model``: for each CG height over span, the lift at zero alpha
    added (``d_cl0``), the lift-slope ratio and the pitching-moment change (``d_cm0``,
    ``d_cm_alpha``, about the CG) of the whole aircraft, and Wieselsberger's induced-drag factor
    ``phi`` of its wing, all against the same lattice in free air. ``phi`` comes from the wing
    alone: a tailplane in the wing's plane puts its wake on top of the wing's in the Trefftz
    plane, where the whole-aircraft drag does not converge with the mesh. Heights at which the
    ground would cut the aircraft are left out."""
    ref = (model.cg_x, 0.0, cg_z)
    wing = dataclasses.replace(model, surfaces=tuple(s for s in model.surfaces if s.role == "wing"))
    free = _coeffs(vlm.build(model, n_span, n_chord), ref)
    free_w = _coeffs(vlm.build(wing, n_span, 1), ref)
    b = model.wing.span
    rows = []
    for hb in heights:
        try:
            lat = vlm.build(model, n_span, n_chord, ground_z=cg_z - hb * b)
            lat_w = vlm.build(wing, n_span, 1, ground_z=cg_z - hb * b)
        except ValueError:
            continue
        g, g_w = _coeffs(lat, ref), _coeffs(lat_w, ref)
        rows.append(
            {
                "h_over_b": hb,
                "h_m": round(hb * b, 4),
                "d_cl0": g[0] - free[0],
                "cl_alpha_ratio": g[1] / free[1],
                "phi": g_w[4] / free_w[4],
                "d_cm0": g[2] - free[2],
                "d_cm_alpha": g[3] - free[3],
            }
        )
    return {"k_induced": free_w[4], "cl_alpha_free": free[1], "rows": rows}


def wieselsberger(h_over_b: float) -> float:
    """Wieselsberger's induced-drag factor for a wing at height h over span b (valid for about
    0.03 < h/b < 0.25): phi = 1 - (1 - 1.32 h/b) / (1.05 + 7.4 h/b)."""
    return 1.0 - (1.0 - 1.32 * h_over_b) / (1.05 + 7.4 * h_over_b)


def hoerner(h_over_b: float) -> float:
    """Hoerner's fit to the biplane-image result: phi = 1 - exp(-2.48 (2 h/b)^0.768)."""
    return 1.0 - math.exp(-2.48 * (2.0 * h_over_b) ** 0.768)
