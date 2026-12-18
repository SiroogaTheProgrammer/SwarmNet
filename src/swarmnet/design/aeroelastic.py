"""Static aeroelasticity of the wing: how far the wing twists under load, and the speeds at
which it diverges or its ailerons reverse.

**The section** (``section``): the 3D model's wing section as a single closed cell, a printed
skin (``SKINS``: wall, moduli) with the spar's two carbon caps as booms at ``SPAR_X``, the
thin-walled idealisation of Megson ch. 19-20. The skin and caps carry direct stress in
proportion to their moduli; the shear flow of a vertical shear force, with the closed cell's
correction for zero twist, gives the **shear centre** (the elastic axis), and Bredt-Batho the
torsion constant ``GJ = 4 A^2 G t / perimeter``. A circle's shear centre is its centre and its
``J`` is ``2 pi r^3 t`` (``tests/test_aeroelastic.py``).

**The wing** (``analyse``): each right-half wing strip twists about the elastic axis by the
torque outboard of it, ``theta(y) = int_0^y T(eta) / GJ(eta) d eta`` (root clamped). The
torque comes from the vortex lattice: a twist of one strip (and its mirror, the same way for a
symmetric load, the opposite for a roll) re-solves the whole lattice, so the induced flow of
the twisted wing is in it. That makes ``theta = q C (t0 + K theta)``:

* **divergence** is the lowest dynamic pressure where ``det(I - q C K) = 0`` (a symmetric
  twist feeding itself); a wing whose elastic axis is ahead of the lift does not diverge;
* **aileron reversal** is the dynamic pressure where the rolling moment of a deflected aileron,
  with the antisymmetric twist its nose-down torque causes, comes to zero (no roll rate:
  the classical clamped-root criterion);
* the **twist at cruise** and the aileron's **effectiveness** there.

CS-23.629 asks freedom from both to 1.2 V_D; V_D is taken as the larger of 1.4 V_C and 1.25
times the top speed. Not modelled: bending-torsion coupling of a swept wing (its bending
washes a swept-back tip out), the fuselage's flexibility, the skin buckling, and flutter
(dynamic: it needs the mass and inertia along the span).
"""

from __future__ import annotations

import math
from dataclasses import dataclass

from . import controls, geometry, vlm
from .model import Model

E_CAP = 120e9  # pultruded carbon cap, Pa (as loads.E_CARBON)
SKINS = {  # wall thickness m, E Pa, G Pa: the skin a build material gives the wing
    # two 0.2 mm perimeters of PLA: 0.95 kg/m^2 of planform (synth/mass.py) over two skins
    "printed": (0.0004, 3.5e9, 1.3e9),
    # two plies of 48 g/m^2 glass in epoxy over foam (the foam's own stiffness left out)
    "composite": (0.0002, 18e9, 3.5e9),
    # a laminated foam shell: 2 mm of EPO with a tape skin, little torsion stiffness
    "foam": (0.002, 0.03e9, 0.01e9),
}
SECTION_POINTS = 60


@dataclass(frozen=True)
class Section:
    """A closed thin-walled wing section at one chord."""

    chord: float
    area_m2: float  # enclosed by the skin's mid-line
    perimeter_m: float
    x_sc_frac: float  # shear centre, fraction of chord from the leading edge
    gj_nm2: float  # torsional stiffness
    ei_nm2: float  # bending stiffness (skin and caps)


def section(
    airfoil: str,
    chord: float,
    skin: tuple[float, float, float] = SKINS["printed"],
    cap_area_m2: float = 0.0,
    x_spar_frac: float = geometry.SPAR_X,
    outline: list[tuple[float, float]] | None = None,
) -> Section:
    """The section's shear centre and stiffness: skin idealised into booms at the outline's
    points (direct-stress area ``t ds E/E_CAP``), the two caps added at the spar line."""
    t, e_skin, g_skin = skin
    pts = outline or geometry.section(airfoil).points(SECTION_POINTS)
    if pts[0] == pts[-1]:
        pts = pts[:-1]
    pts = [(x * chord, z * chord) for x, z in pts]
    n = len(pts)
    ds = [math.dist(pts[i], pts[(i + 1) % n]) for i in range(n)]
    booms = [t * (ds[i - 1] + ds[i]) / 2 * e_skin / E_CAP for i in range(n)]
    if cap_area_m2 > 0:
        xs = x_spar_frac * chord
        le = min(range(n), key=lambda i: pts[i][0])  # the outline runs TE, upper, LE, lower
        for side in (range(0, le + 1), range(le, n)):
            k = min(side, key=lambda i: abs(pts[i][0] - xs))  # nearest the spar line
            booms[k] += cap_area_m2
    total = sum(booms)
    zbar = sum(b * p[1] for b, p in zip(booms, pts, strict=True)) / total
    ixx = sum(b * (p[1] - zbar) ** 2 for b, p in zip(booms, pts, strict=True))
    # open-cell shear flow for a unit vertical shear, cut in the last segment
    q = []
    run = 0.0
    for i in range(n):
        run -= booms[i] * (pts[i][1] - zbar) / ixx
        q.append(run)
    q[-1] = 0.0  # closes by equilibrium (sum of B (z - zbar) is zero)
    # closed cell, uniform G t: no twist when the mean shear flow is removed
    q0 = -sum(qi * d for qi, d in zip(q, ds, strict=True)) / sum(ds)
    q = [qi + q0 for qi in q]
    fz = moment = 0.0
    for i in range(n):
        a, b = pts[i], pts[(i + 1) % n]
        fz += q[i] * (b[1] - a[1])
        moment += q[i] * (a[0] * b[1] - a[1] * b[0])
    area = abs(sum(pts[i][0] * pts[(i + 1) % n][1] - pts[(i + 1) % n][0] * pts[i][1] for i in range(n))) / 2
    perimeter = sum(ds)
    return Section(
        chord=chord,
        area_m2=area,
        perimeter_m=perimeter,
        x_sc_frac=(moment / fz) / chord,
        gj_nm2=4 * area * area * g_skin * t / perimeter,
        ei_nm2=E_CAP * ixx,
    )


def _det(m: list[list[float]]) -> float:
    a = [row[:] for row in m]
    n, d = len(a), 1.0
    for c in range(n):
        p = max(range(c, n), key=lambda r: abs(a[r][c]))
        if abs(a[p][c]) < 1e-300:
            return 0.0
        if p != c:
            a[c], a[p] = a[p], a[c]
            d = -d
        d *= a[c][c]
        for r in range(c + 1, n):
            f = a[r][c] / a[c][c]
            for k in range(c, n):
                a[r][k] -= f * a[c][k]
    return d


def _solve(m: list[list[float]], b: list[float]) -> list[float]:
    lu, piv = vlm._lu(m)
    return vlm._lu_solve(lu, piv, b)


def _first_root(f, hi: float, steps: int = 240) -> float | None:
    """The smallest x in (0, hi] where ``f`` changes sign (f(0+) > 0), by a geometric scan
    then bisection; None if it does not."""
    lo_x, lo_f = hi * 1e-6, f(hi * 1e-6)
    if lo_f <= 0:
        return None
    for k in range(1, steps + 1):
        x = hi * 1e-6 * (1e6) ** (k / steps)
        fx = f(x)
        if fx <= 0:
            a, b = lo_x, x
            for _ in range(60):
                mid = (a + b) / 2
                if f(mid) > 0:
                    a = mid
                else:
                    b = mid
            return (a + b) / 2
        lo_x = x
    return None


def analyse(
    model: Model,
    lat: vlm.Lattice | None = None,
    *,
    material: str = "printed",
    cap_area_m2: float = 0.0,
    v_cruise: float = 15.0,
    v_max: float | None = None,
    rho: float = 1.225,
    alpha_deg: float = 4.0,
    x_ea_frac: float | None = None,
) -> dict:
    """Divergence, aileron reversal and the twist at cruise of the main wing; ``x_ea_frac``
    puts the elastic axis there instead of at the section's shear centre (a what-if)."""
    if material not in SKINS:
        raise ValueError(f"unknown material {material!r}; known: {', '.join(SKINS)}")
    lat = lat or vlm.build(model, 16, 4)
    w = model.wing
    skin = SKINS[material]
    v_free = vlm.freestream(alpha_deg, 0.0)
    right = [k for k, st in enumerate(lat.strips) if st.role == "wing" and not st.vertical and st.side == 1]
    if not right:
        raise ValueError("no wing strips to twist")

    def mirror_of(k: int) -> int | None:
        st = lat.strips[k]
        for j, o in enumerate(lat.strips):
            if o.surface == st.surface and o.side == -1 and abs(o.station - st.station) < 1e-9:
                return j
        return None

    mirrors = [mirror_of(k) for k in right]
    # section, elastic axis and the panels' lever arms per right strip
    secs, x_ea, span_pos = [], [], []
    for k in right:
        st = lat.strips[k]
        sec = section(
            st.airfoil.name if hasattr(st.airfoil, "name") else w.airfoil, st.chord, skin, cap_area_m2
        )
        le = [lat.panels[st.panels[0]].corners[c] for c in (0, 1)]
        secs.append(sec)
        x_ea.append(
            (le[0][0] + le[1][0]) / 2 + (sec.x_sc_frac if x_ea_frac is None else x_ea_frac) * st.chord
        )
        span_pos.append(abs(st.mid[1]) - w.y)
    n = len(right)

    def torque_row(gam: list[float]) -> list[float]:
        """Torque about the elastic axis of each right strip per unit q (nose-up positive)."""
        out = []
        for i, k in enumerate(right):
            st = lat.strips[k]
            out.append(
                sum(
                    2 * gam[j] * st.width * (x_ea[i] - (lat.panels[j].a[0] + lat.panels[j].b[0]) / 2)
                    for j in st.panels
                )
            )
        return out

    def roll(gam: list[float]) -> float:
        """Rolling moment per unit q (right wing up positive)."""
        return -sum(2 * gam[j] * lat.strips[p.strip].width * p.cp[1] for j, p in enumerate(lat.panels))

    def twist_response(sign: int) -> tuple[list[list[float]], list[list[float]]]:
        """Circulation of a unit twist of each right strip (its mirror by ``sign``), per column."""
        cols = []
        for i, k in enumerate(right):
            rhs = [0.0] * len(lat.panels)
            for kk, sgn in ((k, 1), (mirrors[i], sign)):
                if kk is None:
                    continue
                for j in lat.strips[kk].panels:
                    rhs[j] = -vlm._dot(v_free, controls._chord_dir(lat.panels[j])) * sgn
            cols.append(vlm._lu_solve(lat.lu, lat.piv, rhs))
        return cols

    # flexibility: twist at strip a per unit torque at strip b
    stations = sorted(set(span_pos))

    def compliance(y: float) -> float:  # int_0^y d eta / GJ, GJ stepped at the strips
        total, prev = 0.0, 0.0
        for i in sorted(range(n), key=lambda i: span_pos[i]):
            top = min(y, span_pos[i] + lat.strips[right[i]].width / 2)
            if top > prev:
                total += (top - prev) / secs[i].gj_nm2
                prev = top
            if prev >= y:
                break
        return total

    c_mat = [[compliance(min(span_pos[a], span_pos[b])) for b in range(n)] for a in range(n)]
    del stations

    def system(cols: list[list[float]]) -> list[list[float]]:
        """C K: twist per twist, per unit q."""
        k_mat = [[0.0] * n for _ in range(n)]  # K[m][k]: torque at m per twist at k
        for kcol, gam in enumerate(cols):
            for m, val in enumerate(torque_row(gam)):
                k_mat[m][kcol] = val
        return [[sum(c_mat[a][m] * k_mat[m][b] for m in range(n)) for b in range(n)] for a in range(n)]

    sym, anti = twist_response(1), twist_response(-1)
    a_sym, a_anti = system(sym), system(anti)
    q_hi = 0.5 * rho * 400.0**2

    def ident_minus(a: list[list[float]], q: float) -> list[list[float]]:
        return [[(1.0 if r == c else 0.0) - q * a[r][c] for c in range(n)] for r in range(n)]

    q_div = _first_root(lambda q: _det(ident_minus(a_sym, q)), q_hi)

    # the aileron: its circulation per radian, torque and roll; reversal where roll is zero
    reversal = effectiveness = None
    dtheta = controls.deflection_angles(model, lat, "aileron")
    if any(dtheta):
        rhs = [-vlm._dot(v_free, controls._chord_dir(p)) * d for p, d in zip(lat.panels, dtheta, strict=True)]
        g_d = vlm._lu_solve(lat.lu, lat.piv, rhs)
        flap = controls.strip_moments(model, lat, "aileron")  # the aileron's own nose-down moment
        t_d = [
            t + flap[k] * lat.strips[k].chord ** 2 * lat.strips[k].width
            for t, k in zip(torque_row(g_d), right, strict=True)
        ]
        l_d = roll(g_d)
        l_th = [roll(col) for col in anti]
        q_anti_div = _first_root(lambda q: _det(ident_minus(a_anti, q)), q_hi) or q_hi

        def eff(q: float) -> float:
            ct = [q * sum(c_mat[a][m] * t_d[m] for m in range(n)) for a in range(n)]
            th = _solve(ident_minus(a_anti, q), ct)
            return (l_d + sum(lt * x for lt, x in zip(l_th, th, strict=True))) / l_d

        reversal = _first_root(eff, min(q_hi, 0.999 * q_anti_div))
        effectiveness = eff(0.5 * rho * v_cruise**2)

    # twist at cruise, 1 g: the rigid torque (lift about the elastic axis and the camber's
    # moment) through the flexible wing
    weight = model.mass_kg * 9.80665
    q_c = 0.5 * rho * v_cruise**2
    gx, gz = lat.unit_solutions["x"], lat.unit_solutions["z"]

    def lift(gam: list[float]) -> float:
        return sum(
            2 * g * lat.strips[p.strip].width
            for g, p in zip(gam, lat.panels, strict=True)
            if not lat.strips[p.strip].vertical
        )

    g0 = [gx[i] for i in range(len(gx))]
    ga = [gz[i] for i in range(len(gz))]  # per radian of alpha, small angle
    a_rad = (weight / q_c - lift(g0)) / lift(ga)
    gam = [g0[i] + a_rad * ga[i] for i in range(len(gx))]
    t0 = [
        t + lat.strips[k].airfoil.cm0 * lat.strips[k].chord ** 2 * lat.strips[k].width
        for t, k in zip(torque_row(gam), right, strict=True)
    ]
    ct0 = [q_c * sum(c_mat[a][m] * t0[m] for m in range(n)) for a in range(n)]
    theta = _solve(ident_minus(a_sym, q_c), ct0)
    tip = max(range(n), key=lambda i: span_pos[i])

    speed = lambda q: math.sqrt(2 * q / rho) if q else None  # noqa: E731
    v_d = max(1.4 * v_cruise, 1.25 * v_max if v_max else 0.0)
    v_div, v_rev = speed(q_div), speed(reversal)
    need = 1.2 * v_d
    return {
        "material": material,
        "skin_m": skin[0],
        "x_ea_frac": secs[0].x_sc_frac if x_ea_frac is None else x_ea_frac,
        "q_divergence": q_div,
        "q_reversal": reversal,
        "gj_root_nm2": secs[min(range(n), key=lambda i: span_pos[i])].gj_nm2,
        "v_divergence": v_div,
        "v_reversal": v_rev,
        "v_dive": v_d,
        "v_clear": need,
        "ok": (v_div is None or v_div >= need) and (v_rev is None or v_rev >= need),
        "tip_twist_deg": math.degrees(theta[tip]),
        "aileron_effectiveness": effectiveness,
        "v_cruise": v_cruise,
    }


def lines(d: dict) -> list[str]:
    fmt = lambda v: "none below 400 m/s" if v is None else f"{v:.0f} m/s"  # noqa: E731
    out = [
        f"  aeroelastic ({d['material']} skin {d['skin_m'] * 1000:.1f} mm): elastic axis at"
        f" {d['x_ea_frac']:.0%} chord, GJ {d['gj_root_nm2']:.0f} N·m² at the root",
        f"  divergence {fmt(d['v_divergence'])}, aileron reversal {fmt(d['v_reversal'])};"
        f" clear to {d['v_clear']:.0f} m/s (1.2 V_D) {'ok' if d['ok'] else 'NOT MET'}",
        f"  at {d['v_cruise']:.0f} m/s: tip twists {d['tip_twist_deg']:+.2f} deg"
        + (
            f", ailerons {d['aileron_effectiveness']:.0%} effective"
            if d["aileron_effectiveness"] is not None
            else ""
        ),
    ]
    return out
