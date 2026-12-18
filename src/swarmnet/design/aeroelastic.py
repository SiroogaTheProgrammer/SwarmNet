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
torque outboard of it, ``theta(y) = int_0^y T(eta) / GJ(eta) d eta`` (root clamped), and a
swept wing also by its bending (below). The
torque comes from the vortex lattice: a twist of one strip (and its mirror, the same way for a
symmetric load, the opposite for a roll) re-solves the whole lattice, so the induced flow of
the twisted wing is in it. That makes ``theta = q C (t0 + K theta)``:

* **divergence** is the lowest dynamic pressure where ``det(I - q C K) = 0`` (a symmetric
  twist feeding itself); a wing whose elastic axis is ahead of the lift does not diverge;
* **aileron reversal** is the dynamic pressure where the rolling moment of a deflected aileron,
  with the antisymmetric twist its nose-down torque causes, comes to zero (no roll rate:
  the classical clamped-root criterion);
* the **twist at cruise** and the aileron's **effectiveness** there.

A swept elastic axis couples bending into the streamwise twist (``Flexible``): a swept-back
wing's bending washes its tips out (no divergence for a sweep past a few degrees), a
swept-forward one's washes them in. ``loads.py`` flies its load cases on this flexible wing.

CS-23.629 asks freedom from both to 1.2 V_D; V_D is taken as the larger of 1.4 V_C and 1.25
times the top speed. Flutter, the dynamic one, comes from ``flutter.py`` on the same sections.
Not modelled: the fuselage's flexibility, the skin buckling, the axis's
own dihedral, and flutter (dynamic: it needs the mass and inertia along the span).
"""

from __future__ import annotations

import math
from dataclasses import dataclass

from . import controls, flutter, geometry, vlm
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


class Flexible:
    """The main wing as an elastic beam on the vortex lattice.

    Each right-half wing strip (and its mirror) takes an elastic angle of attack ``alpha_e``
    (streamwise, nose up), with ``alpha_e = cos L * theta - sin L * phi`` for an elastic axis
    swept by ``L`` (Bisplinghoff, Ashley & Halfman ch. 8): ``theta`` the twist about the axis
    (torque over GJ) and ``phi`` the bending slope along it (bending moment over EI), both
    integrated from the clamped root along the swept axis (lengths ``y / cos L``). A swept-back
    wing's bending washes its tips out, a swept-forward one's washes them in. The lattice
    gives the torque and lift of every strip for a twist of any other, so the aerodynamic
    coupling across the span is the lattice's own."""

    def __init__(
        self,
        model: Model,
        lat: vlm.Lattice,
        *,
        material: str = "printed",
        cap_area_m2: float = 0.0,
        x_ea_frac: float | None = None,
        alpha_deg: float = 4.0,
        ei_scale: float = 1.0,
    ):
        if material not in SKINS:
            raise ValueError(f"unknown material {material!r}; known: {', '.join(SKINS)}")
        self.model, self.lat, self.material = model, lat, material
        w = model.wing
        self.skin = skin = SKINS[material]
        self.v_free = vlm.freestream(alpha_deg, 0.0)
        right = [
            k for k, st in enumerate(lat.strips) if st.role == "wing" and not st.vertical and st.side == 1
        ]
        if not right:
            raise ValueError("no wing strips to twist")
        self.right = right

        def mirror_of(k: int) -> int | None:
            st = lat.strips[k]
            for j, o in enumerate(lat.strips):
                if o.surface == st.surface and o.side == -1 and abs(o.station - st.station) < 1e-9:
                    return j
            return None

        self.mirrors = [mirror_of(k) for k in right]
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
        self.secs, self.x_ea, self.span_pos = secs, x_ea, span_pos
        n = self.n = len(right)
        self.x_ea_frac = secs[0].x_sc_frac if x_ea_frac is None else x_ea_frac
        self.x_ea_override, self.cap_area_m2 = x_ea_frac, cap_area_m2
        # the elastic axis's sweep: a least-squares line through the strips' axis points
        ym, xm = sum(span_pos) / n, sum(x_ea) / n
        syy = sum((y - ym) ** 2 for y in span_pos)
        slope = (
            sum((y - ym) * (x - xm) for y, x in zip(span_pos, x_ea, strict=True)) / syy if syy > 0 else 0.0
        )
        self.sweep_rad = math.atan(slope)
        cos_l, sin_l = math.cos(self.sweep_rad), math.sin(self.sweep_rad)
        order = sorted(range(n), key=lambda i: span_pos[i])

        def integral(y: float, f) -> float:  # int_0^y f(eta, i) d eta, the section stepped at the strips
            total, prev = 0.0, 0.0
            for i in order:
                top = min(y, span_pos[i] + lat.strips[right[i]].width / 2)
                if top > prev:
                    total += f(prev, top, i)
                    prev = top
                if prev >= y:
                    break
            return total

        # torsion: twist about the axis per torque about it; a streamwise torque T has cos L * T
        # about the swept axis and the path is y / cos L long, so theta = int T / GJ dy
        self.c_mat = [
            [
                integral(min(span_pos[a], span_pos[b]), lambda lo, hi, i: (hi - lo) / secs[i].gj_nm2)
                for b in range(n)
            ]
            for a in range(n)
        ]

        # bending: slope along the axis at a per unit lift at b, int_0^min (y_b - eta) / EI d eta / cos^2 L
        def slope_of(a: int, b: int) -> float:
            yb = span_pos[b]
            return integral(
                min(span_pos[a], yb),
                lambda lo, hi, i: (yb * (hi - lo) - (hi * hi - lo * lo) / 2) / (secs[i].ei_nm2 * ei_scale),
            ) / (cos_l * cos_l)

        self.f_mat = [[slope_of(a, b) for b in range(n)] for a in range(n)]
        self.cos_l, self.sin_l = cos_l, sin_l
        self.cols = {1: self._twist_response(1), -1: self._twist_response(-1)}
        self.a = {sign: self._system(cols) for sign, cols in self.cols.items()}

    # --- loads of a circulation, per unit q -------------------------------------------------
    def torque_row(self, gam: list[float]) -> list[float]:
        """Streamwise torque about the elastic axis of each right strip (nose-up positive)."""
        lat, out = self.lat, []
        for i, k in enumerate(self.right):
            st = lat.strips[k]
            out.append(
                sum(
                    2 * gam[j] * st.width * (self.x_ea[i] - (lat.panels[j].a[0] + lat.panels[j].b[0]) / 2)
                    for j in st.panels
                )
            )
        return out

    def lift_row(self, gam: list[float]) -> list[float]:
        """Normal force of each right strip."""
        lat = self.lat
        return [sum(2 * gam[j] * lat.strips[k].width for j in lat.strips[k].panels) for k in self.right]

    def roll(self, gam: list[float]) -> float:
        """Rolling moment per unit q (right wing up positive)."""
        lat = self.lat
        return -sum(2 * gam[j] * lat.strips[p.strip].width * p.cp[1] for j, p in enumerate(lat.panels))

    def _twist_response(self, sign: int) -> list[list[float]]:
        """Circulation of a unit streamwise twist of each right strip (its mirror by ``sign``)."""
        lat, cols = self.lat, []
        for i, k in enumerate(self.right):
            rhs = [0.0] * len(lat.panels)
            for kk, sgn in ((k, 1), (self.mirrors[i], sign)):
                if kk is None:
                    continue
                for j in lat.strips[kk].panels:
                    rhs[j] = -vlm._dot(self.v_free, controls._chord_dir(lat.panels[j])) * sgn
            cols.append(vlm._lu_solve(lat.lu, lat.piv, rhs))
        return cols

    def flex(self, torque: list[float], lift: list[float]) -> list[float]:
        """Elastic angle of attack of each right strip for strip torques and lifts (N·m, N)."""
        n = self.n
        return [
            self.cos_l * sum(self.c_mat[a][m] * torque[m] for m in range(n))
            - self.sin_l * sum(self.f_mat[a][m] * lift[m] for m in range(n))
            for a in range(n)
        ]

    def _system(self, cols: list[list[float]]) -> list[list[float]]:
        """Elastic angle per elastic angle, per unit q: column k is the flex of twisting strip k."""
        per_col = [self.flex(self.torque_row(g), self.lift_row(g)) for g in cols]
        return [[per_col[b][a] for b in range(self.n)] for a in range(self.n)]

    def ident_minus(self, sign: int, q: float) -> list[list[float]]:
        a = self.a[sign]
        return [[(1.0 if r == c else 0.0) - q * a[r][c] for c in range(self.n)] for r in range(self.n)]

    def solve(self, q: float, torque: list[float], lift: list[float], sign: int = 1) -> list[float]:
        """The elastic angles under ``torque`` and ``lift`` (per unit q, the rigid wing's) at q,
        with the twist's own loads fed back: (I - q A) alpha_e = q flex(T, L)."""
        rhs = [q * v for v in self.flex(torque, lift)]
        return _solve(self.ident_minus(sign, q), rhs)

    def gamma(self, alpha_e: list[float], sign: int = 1) -> list[float]:
        """The circulation the elastic angles add."""
        cols = self.cols[sign]
        out = [0.0] * len(self.lat.panels)
        for a, col in zip(alpha_e, cols, strict=True):
            if a:
                for j, g in enumerate(col):
                    out[j] += a * g
        return out

    def q_divergence(self, q_hi: float, sign: int = 1) -> float | None:
        return _first_root(lambda q: _det(self.ident_minus(sign, q)), q_hi)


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
    flexible: Flexible | None = None,
) -> dict:
    """Divergence, aileron reversal and the twist at cruise of the main wing; ``x_ea_frac``
    puts the elastic axis there instead of at the section's shear centre (a what-if)."""
    lat = lat or (flexible.lat if flexible else vlm.build(model, 16, 4))
    fw = flexible or Flexible(
        model, lat, material=material, cap_area_m2=cap_area_m2, x_ea_frac=x_ea_frac, alpha_deg=alpha_deg
    )
    n, right, secs, span_pos = fw.n, fw.right, fw.secs, fw.span_pos
    q_hi = 0.5 * rho * 400.0**2
    q_div = fw.q_divergence(q_hi)

    # the aileron: its circulation per radian, torque and roll; reversal where roll is zero
    reversal = effectiveness = None
    dtheta = controls.deflection_angles(model, lat, "aileron")
    if any(dtheta):
        rhs = [
            -vlm._dot(fw.v_free, controls._chord_dir(p)) * d for p, d in zip(lat.panels, dtheta, strict=True)
        ]
        g_d = vlm._lu_solve(lat.lu, lat.piv, rhs)
        flap = controls.strip_moments(model, lat, "aileron")  # the aileron's own nose-down moment
        t_d = [
            t + flap[k] * lat.strips[k].chord ** 2 * lat.strips[k].width
            for t, k in zip(fw.torque_row(g_d), right, strict=True)
        ]
        l_d_rows = fw.lift_row(g_d)
        l_d = fw.roll(g_d)
        l_th = [fw.roll(col) for col in fw.cols[-1]]
        q_anti_div = fw.q_divergence(q_hi, -1) or q_hi

        def eff(q: float) -> float:
            th = fw.solve(q, t_d, l_d_rows, -1)
            return (l_d + sum(lt * x for lt, x in zip(l_th, th, strict=True))) / l_d

        reversal = _first_root(eff, min(q_hi, 0.999 * q_anti_div))
        effectiveness = eff(0.5 * rho * v_cruise**2)

    # twist at cruise, 1 g: the rigid torque (lift about the elastic axis and the camber's
    # moment) and lift through the flexible wing
    weight = model.mass_kg * 9.80665
    q_c = 0.5 * rho * v_cruise**2
    gx, gz = lat.unit_solutions["x"], lat.unit_solutions["z"]

    def lift(gam: list[float]) -> float:
        return sum(
            2 * g * lat.strips[p.strip].width
            for g, p in zip(gam, lat.panels, strict=True)
            if not lat.strips[p.strip].vertical
        )

    a_rad = (weight / q_c - lift(gx)) / lift(gz)  # per radian of alpha, small angle
    gam = [gx[i] + a_rad * gz[i] for i in range(len(gx))]
    t0 = [
        t + lat.strips[k].airfoil.cm0 * lat.strips[k].chord ** 2 * lat.strips[k].width
        for t, k in zip(fw.torque_row(gam), right, strict=True)
    ]
    theta = fw.solve(q_c, t0, fw.lift_row(gam))
    tip = max(range(n), key=lambda i: span_pos[i])

    speed = lambda q: math.sqrt(2 * q / rho) if q else None  # noqa: E731
    v_d = max(1.4 * v_cruise, 1.25 * v_max if v_max else 0.0)
    v_div, v_rev = speed(q_div), speed(reversal)
    flut = flutter.analyse(model, fw, rho)  # dynamic: the wing's modes in Theodorsen's flow
    v_fl = flut["v_flutter"]
    need = 1.2 * v_d
    return {
        "material": fw.material,
        "skin_m": fw.skin[0],
        "x_ea_frac": fw.x_ea_frac,
        "sweep_ea_deg": math.degrees(fw.sweep_rad),
        "q_divergence": q_div,
        "q_reversal": reversal,
        "gj_root_nm2": secs[min(range(n), key=lambda i: span_pos[i])].gj_nm2,
        "v_divergence": v_div,
        "v_reversal": v_rev,
        "v_dive": v_d,
        "v_clear": need,
        "v_flutter": v_fl,
        "omega_flutter": flut["omega_flutter"],
        "frequencies": flut["frequencies"][:3],
        "ok": all(v is None or v >= need for v in (v_div, v_rev, v_fl)),
        "tip_twist_deg": math.degrees(theta[tip]),
        "aileron_effectiveness": effectiveness,
        "v_cruise": v_cruise,
    }


def lines(d: dict) -> list[str]:
    fmt = lambda v: "none below 400 m/s" if v is None else f"{v:.0f} m/s"  # noqa: E731
    out = [
        f"  aeroelastic ({d['material']} skin {d['skin_m'] * 1000:.1f} mm): elastic axis at"
        f" {d['x_ea_frac']:.0%} chord, GJ {d['gj_root_nm2']:.0f} N·m² at the root",
        f"  divergence {fmt(d['v_divergence'])}, aileron reversal {fmt(d['v_reversal'])},"
        f" flutter {fmt(d['v_flutter'])}"
        + (f" at {d['omega_flutter'] / (2 * math.pi):.0f} Hz" if d["v_flutter"] else "")
        + ";"
        f" clear to {d['v_clear']:.0f} m/s (1.2 V_D) {'ok' if d['ok'] else 'NOT MET'}",
        f"  at {d['v_cruise']:.0f} m/s: tip twists {d['tip_twist_deg']:+.2f} deg"
        + (
            f", ailerons {d['aileron_effectiveness']:.0%} effective"
            if d["aileron_effectiveness"] is not None
            else ""
        ),
    ]
    if d["frequencies"]:
        out.append(
            "  wing modes (root clamped): "
            + ", ".join(f"{w / (2 * math.pi):.0f}" for w in d["frequencies"])
            + " Hz"
        )
    return out
