"""Re-check a synthesised design with the full report (``performance.analyse``, fine lattice).

The optimizer works on a coarse lattice and closed-form trim; ``analyse`` marches a fine
lattice through angle of attack, finds hands-off trim, first-strip stall and the power curve
on its own. Agreement between the two is the evidence that the optimum is not an artefact of
the fast model. Each comparison has a tolerance; a miss is reported, never hidden.
"""

from __future__ import annotations

import math

from .. import vlm
from ..checks import check_model
from ..model import Model
from ..performance import analyse

# metric name -> (synthesis key, analyse path, relative tolerance)
COMPARE = {
    "stall speed": ("v_stall", ("performance", "v_stall"), 0.08),
    "static margin": ("static_margin", ("stability", "static_margin"), None),  # absolute, below
    "neutral point": ("x_np_m", ("stability", "x_np"), None),
    "trim speed": ("v_op", ("trim", "v"), 0.10),
    "lift slope": ("cl_alpha", ("stability", "cl_alpha"), 0.06),
}
LATERAL_TOL = 0.15  # Cn_beta, Cl_beta: relative, fine lattice at the trim angle
SM_TOL = 0.03  # static margin, absolute (3 % of the MAC)
NP_TOL = 0.04  # neutral point, fraction of the MAC


def verify(model: Model, metrics: dict, alt_m: float = 0.0) -> dict:
    rep = analyse(model, alt_m=alt_m)
    rows = []
    ok = True
    mac = rep["geometry"]["c_ref"]
    canard_first = any(s.role == "htail" and s.x < model.wing.x for s in model.surfaces)
    for label, (key, path, tol) in COMPARE.items():
        fast = metrics.get(key)
        full = rep[path[0]][path[1]]
        if fast is None or full is None:
            rows.append({"what": label, "synth": fast, "analyse": full, "ok": False, "note": "missing"})
            ok = False
            continue
        if label == "static margin":
            good = abs(fast - full) <= SM_TOL
            err = full - fast
        elif label == "neutral point":
            err = (full - fast) / mac
            good = abs(err) <= NP_TOL
        else:
            err = (full - fast) / abs(fast) if fast else float("inf")
            good = abs(err) <= tol
            if label == "stall speed" and canard_first:
                good = err <= tol  # analyse stalls on the wing; the synthesis stops at the canard
        rows.append({"what": label, "synth": fast, "analyse": full, "error": err, "ok": good})
        ok &= good
    # lateral-directional derivatives on the fine lattice, at the trim angle (analyse quotes them at
    # 2 deg, which flatters a swept wing: its Cn_beta falls as lift rises)
    lat = vlm.build(model)
    a = metrics["trim_alpha_deg"]
    ref = (model.cg_x, 0.0, 0.0)
    s0, s5 = vlm.coefficients(lat, a, 0.0, ref), vlm.coefficients(lat, a, 5.0, ref)
    for label, key, full in (
        ("weathercock Cn_beta", "cn_beta", (s5.cn - s0.cn) / math.radians(5)),
        ("dihedral effect Cl_beta", "cl_beta", (s5.croll - s0.croll) / math.radians(5)),
    ):
        fast = metrics[key]
        err = (full - fast) / abs(fast)
        good = (
            abs(err) <= LATERAL_TOL
            or (key == "cn_beta" and full > fast)
            or (key == "cl_beta" and full < fast)
        )
        rows.append({"what": label + " at trim", "synth": fast, "analyse": full, "error": err, "ok": good})
        ok &= good
    findings = [
        f
        for f in check_model(model)
        if f.level == "error" and "folder" not in f.text and "file name" not in f.text
    ]
    for f in findings:
        rows.append({"what": "model check", "synth": None, "analyse": f.text, "ok": False})
        ok = False
    return {"ok": ok, "rows": rows, "warnings": rep["warnings"], "report": rep}
