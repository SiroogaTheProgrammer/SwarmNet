"""Linearised 6-DoF flight dynamics: inertia buildup, VLM rate derivatives and eigenmodes.

Builds the rigid-body inertia tensor from ``Model.mass_items`` and ``Model.surfaces``, solves the
vortex lattice (``design/vlm.py``) for static and rotary stability derivatives about the centre of
gravity, and extracts the five classical small-perturbation aircraft modes at trimmed level flight:

* **Longitudinal**: short period and phugoid (4x4 stability-axis state matrix in ``[u, w, q, theta]``).
* **Lateral-directional**: dutch roll, roll subsidence and spiral (4x4 in ``[v, p, r, phi]``).

All arithmetic is standard-library only (no numpy/scipy), per the ``design -> contracts`` rule.

Honest limits: linear attached aerodynamics, quasi-steady VLM rotary derivatives plus analytic
wing-to-tail downwash lag (``CL_alpha_dot``, ``Cm_alpha_dot``) for aft tails, constant-thrust
speed derivative (``CT_u = 0``), and inertia estimated from mass-item stations and surface
geometry rather than a CAD solid model.
"""

from __future__ import annotations

import math

from .. import airfoils, vlm
from ..model import Model, Surface
from ..performance import G, fuselage_cm_alpha

Vec = tuple[float, float, float]


# ---------------------------------------------------------------------------- vector & LU helpers
def _add(a: Vec, b: Vec) -> Vec:
    return (a[0] + b[0], a[1] + b[1], a[2] + b[2])


def _sub(a: Vec, b: Vec) -> Vec:
    return (a[0] - b[0], a[1] - b[1], a[2] - b[2])


def _mul(a: Vec, k: float) -> Vec:
    return (a[0] * k, a[1] * k, a[2] * k)


def _dot(a: Vec, b: Vec) -> float:
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def _cross(a: Vec, b: Vec) -> Vec:
    return (
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    )


def _lu_solve(lu: list[list[float]], piv: list[int], rhs: list[float]) -> list[float]:
    n = len(lu)
    y = [rhs[piv[i]] for i in range(n)]
    for i in range(n):
        row = lu[i]
        y[i] -= sum(row[j] * y[j] for j in range(i))
    for i in range(n - 1, -1, -1):
        row = lu[i]
        y[i] = (y[i] - sum(row[j] * y[j] for j in range(i + 1, n))) / row[i]
    return y


# ---------------------------------------------------------------------------- 4x4 eigenvalues
def _det2(a: list[list[float]], i0: int, i1: int) -> float:
    return a[i0][i0] * a[i1][i1] - a[i0][i1] * a[i1][i0]


def _det3(a: list[list[float]], idx: tuple[int, int, int]) -> float:
    i, j, k = idx
    return (
        a[i][i] * (a[j][j] * a[k][k] - a[j][k] * a[k][j])
        - a[i][j] * (a[j][i] * a[k][k] - a[j][k] * a[k][i])
        + a[i][k] * (a[j][i] * a[k][j] - a[j][j] * a[k][i])
    )


def _det4(a: list[list[float]]) -> float:
    # Cofactor expansion along row 0 (exact, 40 flops).
    def minor3(col: int) -> float:
        cs = [c for c in range(4) if c != col]
        return (
            a[1][cs[0]] * (a[2][cs[1]] * a[3][cs[2]] - a[2][cs[2]] * a[3][cs[1]])
            - a[1][cs[1]] * (a[2][cs[0]] * a[3][cs[2]] - a[2][cs[2]] * a[3][cs[0]])
            + a[1][cs[2]] * (a[2][cs[0]] * a[3][cs[1]] - a[2][cs[1]] * a[3][cs[0]])
        )

    return a[0][0] * minor3(0) - a[0][1] * minor3(1) + a[0][2] * minor3(2) - a[0][3] * minor3(3)


def _charpoly4(a: list[list[float]]) -> tuple[float, float, float, float]:
    """Coefficients (c3, c2, c1, c0) of det(lambda*I - A) = lambda^4 + c3*l^3 + c2*l^2 + c1*l + c0
    from exact principal minors (avoids trace-power cancellation)."""
    c3 = -(a[0][0] + a[1][1] + a[2][2] + a[3][3])
    c2 = _det2(a, 0, 1) + _det2(a, 0, 2) + _det2(a, 0, 3) + _det2(a, 1, 2) + _det2(a, 1, 3) + _det2(a, 2, 3)
    c1 = -(_det3(a, (0, 1, 2)) + _det3(a, (0, 1, 3)) + _det3(a, (0, 2, 3)) + _det3(a, (1, 2, 3)))
    c0 = _det4(a)
    return (c3, c2, c1, c0)


def eigenvalues_4x4(a: list[list[float]]) -> list[complex]:
    """All four complex eigenvalues of a real 4x4 matrix via principal-minor characteristic
    polynomial and Aberth-Ehrlich iteration."""
    c3, c2, c1, c0 = _charpoly4(a)

    def poly_and_deriv(z: complex) -> tuple[complex, complex]:
        p = (((z + c3) * z + c2) * z + c1) * z + c0
        dp = ((4.0 * z + 3.0 * c3) * z + 2.0 * c2) * z + c1
        return p, dp

    # Cauchy upper bound for starting circle radius; asymmetric angles break conjugate symmetry.
    radius = 1.0 + max(abs(c3), abs(c2), abs(c1), abs(c0))
    shift = -c3 / 4.0
    roots = [
        shift
        + radius
        * complex(
            math.cos(0.37 + 2.0 * math.pi * k / 4.0),
            math.sin(0.37 + 2.0 * math.pi * k / 4.0),
        )
        for k in range(4)
    ]

    for _ in range(200):
        max_step = 0.0
        for i in range(4):
            zi = roots[i]
            p, dp = poly_and_deriv(zi)
            if abs(p) <= 1e-15 * (1.0 + abs(zi) ** 4):
                continue
            if abs(dp) < 1e-30:
                roots[i] = zi + complex(1e-6, 1e-6)
                continue
            ratio = p / dp
            repel = sum(1.0 / (zi - roots[j]) for j in range(4) if j != i and abs(zi - roots[j]) > 1e-30)
            denom = 1.0 - ratio * repel
            step = ratio / denom if abs(denom) > 1e-30 else ratio
            roots[i] = zi - step
            scale = max(1.0, abs(roots[i]))
            max_step = max(max_step, abs(step) / scale)
        if max_step < 1e-14:
            break

    # Clean tiny imaginary noise on real roots.
    cleaned = []
    for z in roots:
        if abs(z.imag) < 1e-10 * max(1.0, abs(z.real)):
            cleaned.append(complex(z.real, 0.0))
        else:
            cleaned.append(z)
    return cleaned


# ---------------------------------------------------------------------------- inertia tensor
def _surface_central_inertia(
    s: Surface, mass_kg: float, n_strips: int = 24, weight_fn=None
) -> tuple[float, float, float, float]:
    """Central inertia (Ixx, Iyy, Izz, Ixz) of a lifting surface of total mass ``mass_kg`` about
    its own centroid, in standard body axes (x forward, y right, z down)."""
    if mass_kg <= 0.0:
        return (0.0, 0.0, 0.0, 0.0)
    length = s.semi_span
    tan_sw = math.tan(math.radians(s.sweep_deg))
    g = math.radians(s.dihedral_deg)
    sides = (1, -1) if s.mirror else (1,)
    pts: list[tuple[float, float, float, float]] = []  # (x_m, y_m, z_m, raw_weight)
    for side in sides:
        for k in range(n_strips):
            t = (k + 0.5) / n_strips
            chord = s.root_chord + t * (s.tip_chord - s.root_chord)
            w = chord if weight_fn is None else weight_fn(t, chord)
            if s.vertical:
                xm = s.x + t * length * tan_sw + 0.4 * chord
                ym = side * s.y
                zm = s.z + t * length
            else:
                xm = s.x + t * length * tan_sw + 0.4 * chord
                ym = side * (s.y + t * length * math.cos(g))
                zm = s.z + t * length * math.sin(g)
            pts.append((xm, ym, zm, max(w, 0.0)))
    w_tot = sum(p[3] for p in pts)
    if w_tot <= 0.0:
        return (0.0, 0.0, 0.0, 0.0)
    xc = sum(p[0] * p[3] for p in pts) / w_tot
    yc = sum(p[1] * p[3] for p in pts) / w_tot
    zc = sum(p[2] * p[3] for p in pts) / w_tot
    # Add chordwise strip thickness/extent around each strip centroid.
    ixx = iyy = izz = ixz = 0.0
    for xm, ym, zm, w in pts:
        dm = mass_kg * (w / w_tot)
        # Body axes relative to surface centroid: x_b = -(x_m - xc), y_b = y_m - yc, z_b = -(z_m - zc)
        xb = -(xm - xc)
        yb = ym - yc
        zb = -(zm - zc)
        ixx += dm * (yb * yb + zb * zb)
        iyy += dm * (xb * xb + zb * zb)
        izz += dm * (xb * xb + yb * yb)
        ixz += dm * (xb * zb)
    # Small chordwise plate term (c^2 / 12) for pitch/yaw inertia of the surface itself.
    c_bar = 0.5 * (s.root_chord + s.tip_chord)
    iyy += mass_kg * c_bar * c_bar / 12.0
    izz += mass_kg * c_bar * c_bar / 12.0
    return (ixx, iyy, izz, ixz)


def inertia_tensor(model: Model) -> dict[str, float]:
    """Estimate (Ixx, Iyy, Izz, Ixz) about the CG in standard body axes (x fwd, y right, z down).

    Combines parallel-axis terms from every ``MassItem`` / ``Component`` / ``Battery`` with
    distributed self-inertia of wings, spars, tails, fins, booms and fuselage.
    """
    items = model.mass_items
    m_tot = sum(i.kg for i in items)
    if m_tot <= 0.0:
        raise ValueError("model has zero mass")
    x_cg = sum(i.kg * i.x for i in items) / m_tot
    z_cg = sum(i.kg * i.z for i in items) / m_tot

    surf_by_name = {s.name.lower(): s for s in model.surfaces}
    wing = model.wing
    ixx = iyy = izz = ixz = 0.0
    wing_mass_found = False

    for item in items:
        mk = item.kg
        if mk <= 0.0:
            continue
        # Parallel-axis term in body axes: x_b = -(x - x_cg), y_b = 0, z_b = -(z - z_cg)
        xb = -(item.x - x_cg)
        zb = -(item.z - z_cg)
        ixx += mk * (zb * zb)
        iyy += mk * (xb * xb + zb * zb)
        izz += mk * (xb * xb)
        ixz += mk * (xb * zb)

        # Distributed self-inertia for extended structural components.
        lname = item.name.lower()
        if "spar" in lname:
            wing_mass_found = True
            # Spar carries bending load: mass tapers roughly as (1 - t)^2 toward the tip.
            d = _surface_central_inertia(wing, mk, weight_fn=lambda t, _c: (1.0 - 0.85 * t) ** 2)
        elif "wing" in lname and "winglet" not in lname:
            wing_mass_found = True
            d = _surface_central_inertia(wing, mk)
        elif lname in surf_by_name:
            d = _surface_central_inertia(surf_by_name[lname], mk)
        elif "boom" in lname:
            fins = [s for s in model.surfaces if s.role == "fin" and s.mirror and s.y > 0]
            y_boom = fins[0].y if fins else 0.25 * wing.span
            tail_xs = [s.x + s.root_chord for s in model.surfaces if s.role != "wing"]
            l_boom = max(0.2, (max(tail_xs) if tail_xs else wing.x + wing.root_chord) - wing.x)
            d = (
                mk * y_boom * y_boom,
                mk * l_boom * l_boom / 12.0,
                mk * (l_boom * l_boom / 12.0 + y_boom * y_boom),
                0.0,
            )
        elif "fuselage" in lname or "pod" in lname:
            if model.fuselage and model.fuselage.length > 0:
                l_f, r_f = model.fuselage.length, 0.5 * model.fuselage.width
            else:
                xs = [s.x + s.root_chord for s in model.surfaces]
                l_f = max(0.3, max(xs) - min(s.x for s in model.surfaces))
                r_f = 0.05 * l_f
            d = (
                mk * r_f * r_f,
                mk * (l_f * l_f / 12.0 + 0.5 * r_f * r_f),
                mk * (l_f * l_f / 12.0 + 0.5 * r_f * r_f),
                0.0,
            )
        else:
            # Compact lump (battery, payload, motor, avionics): small solid sphere r = 0.03 m.
            r_c = 0.03
            ic = 0.4 * mk * r_c * r_c
            d = (ic, ic, ic, 0.0)
        ixx += d[0]
        iyy += d[1]
        izz += d[2]
        ixz += d[3]

    # Fallback for minimal analytic test models that put all mass in a single generic item:
    # distribute 25% of mass across the wing and 15% along the fuselage/tail length so Ixx/Iyy/Izz
    # reflect the aircraft geometry instead of collapsing to a point sphere.
    if not wing_mass_found:
        dw = _surface_central_inertia(wing, 0.25 * m_tot)
        ixx += dw[0]
        iyy += dw[1]
        izz += dw[2]
        ixz += dw[3]
        for s in model.surfaces:
            if s.role != "wing":
                ms = 0.05 * m_tot
                dx = -(s.mac_x + 0.4 * s.mac - x_cg)
                dz = -(s.z - z_cg)
                ds = _surface_central_inertia(s, ms)
                ixx += ds[0] + ms * dz * dz
                iyy += ds[1] + ms * (dx * dx + dz * dz)
                izz += ds[2] + ms * dx * dx
                ixz += ds[3] + ms * dx * dz

    # Ensure strictly positive-definite rotational inertia even for degenerate geometries.
    eps_i = 1e-6 * m_tot * max(wing.span, wing.mac, 0.1) ** 2
    ixx = max(ixx, eps_i)
    iyy = max(iyy, eps_i)
    izz = max(izz, eps_i)
    if ixz * ixz >= 0.95 * ixx * izz:
        ixz = math.copysign(math.sqrt(0.9 * ixx * izz), ixz)

    return {
        "mass_kg": m_tot,
        "cg_x_m": x_cg,
        "cg_z_m": z_cg,
        "ixx": ixx,
        "iyy": iyy,
        "izz": izz,
        "ixz": ixz,
    }


# ---------------------------------------------------------------------------- VLM rotary derivatives
def _vlm_coeffs_with_rates(
    lat: vlm.Lattice, alpha_deg: float, beta_deg: float, ref: Vec, p_rad: float, q_rad: float, r_rad: float
) -> tuple[float, float, float, float, float]:
    """(CL, CY, Cm, Cl_roll, Cn) at unit airspeed (V = 1) with body rates (p, q, r) in rad/s.

    Body rates (p right-wing-down, q nose-up, r nose-right) correspond to
    ``omega_model = (-p, q, -r)`` in Model axes (x aft, y right, z up). The local air velocity
    relative to a point ``pos`` on the aircraft is ``v_inf - omega_model x (pos - ref)``.
    """
    v_inf = vlm.freestream(alpha_deg, beta_deg)
    omega = (-p_rad, q_rad, -r_rad)
    has_rate = p_rad != 0.0 or q_rad != 0.0 or r_rad != 0.0
    if has_rate:
        rhs = []
        for pan in lat.panels:
            v_loc = _sub(v_inf, _cross(omega, _sub(pan.cp, ref)))
            rhs.append(-_dot(v_loc, pan.n))
        gamma = _lu_solve(lat.lu, lat.piv, rhs)
    else:
        gamma = vlm.circulation(lat, v_inf)

    fx = fy = fz = mx = my = mz = 0.0
    for i, pan in enumerate(lat.panels):
        mid = _mul(_add(pan.a, pan.b), 0.5)
        r_vec = _sub(mid, ref)
        v_loc = _sub(v_inf, _cross(omega, r_vec)) if has_rate else v_inf
        row = lat.w_mid[i]
        ux = uy = uz = 0.0
        for j, gj in enumerate(gamma):
            w = row[j]
            ux += gj * w[0]
            uy += gj * w[1]
            uz += gj * w[2]
        u_ind = (ux, uy, uz)
        bound = _sub(pan.b, pan.a)
        force = _mul(_cross(_add(v_loc, u_ind), bound), gamma[i])
        mom = _cross(r_vec, force)
        fx += force[0]
        fy += force[1]
        fz += force[2]
        mx += mom[0]
        my += mom[1]
        mz += mom[2]

    q_s = 0.5 * lat.s_ref
    a = math.radians(alpha_deg)
    lift_dir = (-math.sin(a), 0.0, math.cos(a))
    f_vec = (fx, fy, fz)
    cl = _dot(f_vec, lift_dir) / q_s
    cy = fy / q_s
    cm = my / (q_s * lat.c_ref)
    croll = -mx / (q_s * lat.b_ref)
    cn = -mz / (q_s * lat.b_ref)
    return (cl, cy, cm, croll, cn)


def _total_drag(model: Model, lat: vlm.Lattice, alpha_deg: float, v_mps: float, rho: float) -> float:
    """Total drag coefficient CD = CDi(Trefftz) + CD_profile(strips) + parasite_cda / S."""
    k = vlm.coefficients(lat, alpha_deg, 0.0, (model.cg_x, 0.0, 0.0))
    gamma = vlm.circulation(lat, vlm.freestream(alpha_deg, 0.0))
    cls = vlm.strip_cl(lat, gamma)
    cdp = 0.0
    for i, st in enumerate(lat.strips):
        re = airfoils.reynolds(v_mps, st.chord, rho)
        cdp += st.airfoil.cd(cls[i], re) * st.chord * st.width
    return k.cdi + cdp / lat.s_ref + model.parasite_cda_m2 / lat.s_ref


def _profile_cn_r(lat: vlm.Lattice, alpha_deg: float, v_mps: float, rho: float) -> float:
    """Profile-drag contribution to yaw damping Cn_r from differential airspeed across the span.

    For positive yaw rate r (nose right), a strip at span station y sees V_loc = V - r*y, so
    dN/dr = -rho * V * sum(cd_i * c_i * w_i * y_i^2), giving
    Delta Cn_r = -4 / (S * b^2) * sum(cd_i * c_i * w_i * y_i^2).
    """
    gamma = vlm.circulation(lat, vlm.freestream(alpha_deg, 0.0))
    cls = vlm.strip_cl(lat, gamma)
    acc = 0.0
    for i, st in enumerate(lat.strips):
        re = airfoils.reynolds(v_mps, st.chord, rho)
        cd_s = st.airfoil.cd(cls[i], re)
        y = st.mid[1]
        acc += cd_s * st.chord * st.width * y * y
    return -4.0 * acc / (lat.s_ref * lat.b_ref * lat.b_ref)


def _downwash_lag(model: Model, cl_alpha_w: float, x_cg: float) -> tuple[float, float]:
    """Analytic wing-to-tail downwash lag derivatives (CL_alpha_dot, Cm_alpha_dot) for aft
    horizontal tails (Etkin & Reid / Nelson): zero for tailless, delta and canard layouts."""
    wing = model.wing
    s_ref, c_ref = wing.area, wing.mac
    ar_w = wing.aspect_ratio
    deps_da = min(0.65, 2.0 * cl_alpha_w / (math.pi * max(ar_w, 1.0)))
    cl_adot = 0.0
    cm_adot = 0.0
    for s in model.surfaces:
        if s.role not in ("htail", "vtail"):
            continue
        x_ac_t = s.mac_x + 0.25 * s.mac
        l_t = x_ac_t - x_cg
        if l_t <= 0.1 * c_ref:
            continue  # canard (ahead of CG): does not fly in wing downwash
        eta_t = 0.9
        ar_t = max(s.aspect_ratio, 1.0)
        cl_a_t = 2.0 * math.pi * ar_t / (2.0 + math.sqrt(ar_t * ar_t + 4.0))
        v_h = (s.area * l_t) / (s_ref * c_ref)
        dcl = 2.0 * eta_t * v_h * cl_a_t * deps_da
        cl_adot += dcl
        cm_adot -= dcl * (l_t / c_ref)
    return (cl_adot, cm_adot)


def stability_derivatives(
    model: Model, lat: vlm.Lattice, alt_m: float, v_mps: float, alpha_deg: float, cg_z: float = 0.0
) -> dict[str, float]:
    """Static and rotary stability derivatives about the CG at (alt_m, v_mps, alpha_deg)."""
    rho = airfoils.isa_density(alt_m)
    ref = (model.cg_x, 0.0, cg_z)
    s, b, c = lat.s_ref, lat.b_ref, lat.c_ref

    # Static longitudinal (central difference around alpha_deg)
    da_deg = 2.0
    da_rad = math.radians(da_deg)
    cp = vlm.coefficients(lat, alpha_deg + da_deg, 0.0, ref)
    cm_ = vlm.coefficients(lat, alpha_deg - da_deg, 0.0, ref)
    cl_alpha = (cp.cl - cm_.cl) / (2.0 * da_rad)
    cm_alpha_fus = fuselage_cm_alpha(model, s, c)
    cm_alpha = (cp.cm - cm_.cm) / (2.0 * da_rad) + cm_alpha_fus

    cd0 = _total_drag(model, lat, alpha_deg, v_mps, rho)
    cd_p = _total_drag(model, lat, alpha_deg + 1.0, v_mps, rho)
    cd_m = _total_drag(model, lat, alpha_deg - 1.0, v_mps, rho)
    cd_alpha = (cd_p - cd_m) / math.radians(2.0)

    # Static lateral-directional (central difference in beta)
    db_deg = 5.0
    db_rad = math.radians(db_deg)
    bp = vlm.coefficients(lat, alpha_deg, db_deg, ref)
    bm = vlm.coefficients(lat, alpha_deg, -db_deg, ref)
    cy_beta = (bp.cy - bm.cy) / (2.0 * db_rad)
    cl_beta = (bp.croll - bm.croll) / (2.0 * db_rad)
    cn_beta = (bp.cn - bm.cn) / (2.0 * db_rad)

    # Pitch-rate derivatives (q_hat = q * c / (2 V); at V = 1, q = 2 * q_hat / c)
    dq_hat = 0.01
    q_rate = 2.0 * dq_hat / c
    qp = _vlm_coeffs_with_rates(lat, alpha_deg, 0.0, ref, 0.0, q_rate, 0.0)
    qm = _vlm_coeffs_with_rates(lat, alpha_deg, 0.0, ref, 0.0, -q_rate, 0.0)
    cl_q = (qp[0] - qm[0]) / (2.0 * dq_hat)
    cm_q = (qp[2] - qm[2]) / (2.0 * dq_hat)

    # Roll-rate derivatives (p_hat = p * b / (2 V); at V = 1, p = 2 * p_hat / b)
    dp_hat = 0.01
    p_rate = 2.0 * dp_hat / b
    pp = _vlm_coeffs_with_rates(lat, alpha_deg, 0.0, ref, p_rate, 0.0, 0.0)
    pm = _vlm_coeffs_with_rates(lat, alpha_deg, 0.0, ref, -p_rate, 0.0, 0.0)
    cy_p = (pp[1] - pm[1]) / (2.0 * dp_hat)
    cl_p = (pp[3] - pm[3]) / (2.0 * dp_hat)
    cn_p = (pp[4] - pm[4]) / (2.0 * dp_hat)

    # Yaw-rate derivatives (r_hat = r * b / (2 V); at V = 1, r = 2 * r_hat / b)
    dr_hat = 0.01
    r_rate = 2.0 * dr_hat / b
    rp = _vlm_coeffs_with_rates(lat, alpha_deg, 0.0, ref, 0.0, 0.0, r_rate)
    rm = _vlm_coeffs_with_rates(lat, alpha_deg, 0.0, ref, 0.0, 0.0, -r_rate)
    cy_r = (rp[1] - rm[1]) / (2.0 * dr_hat)
    cl_r = (rp[3] - rm[3]) / (2.0 * dr_hat)
    cn_r = (rp[4] - rm[4]) / (2.0 * dr_hat) + _profile_cn_r(lat, alpha_deg, v_mps, rho)

    cl_alpha_dot, cm_alpha_dot = _downwash_lag(model, cl_alpha, model.cg_x)

    return {
        "cd0": cd0,
        "cl_alpha": cl_alpha,
        "cd_alpha": cd_alpha,
        "cm_alpha": cm_alpha,
        "cl_q": cl_q,
        "cm_q": cm_q,
        "cl_alpha_dot": cl_alpha_dot,
        "cm_alpha_dot": cm_alpha_dot,
        "cy_beta": cy_beta,
        "cl_beta": cl_beta,
        "cn_beta": cn_beta,
        "cy_p": cy_p,
        "cl_p": cl_p,
        "cn_p": cn_p,
        "cy_r": cy_r,
        "cl_r": cl_r,
        "cn_r": cn_r,
    }


# ---------------------------------------------------------------------------- mode formatting
def _mode_from_complex(z: complex) -> dict:
    sigma = z.real
    wd = abs(z.imag)
    wn = math.hypot(sigma, wd)
    zeta = (-sigma / wn) if wn > 1e-12 else 0.0
    stable = sigma < 0.0
    t_htd = (math.log(2.0) / abs(sigma)) if abs(sigma) > 1e-12 else None
    period = (2.0 * math.pi / wd) if wd > 1e-9 else None
    return {
        "eigenvalue": [sigma, wd],
        "real": sigma,
        "imag": wd,
        "omega_n": wn,
        "zeta": zeta,
        "period_s": period,
        "t_half_or_t_double": t_htd,
        "t_half_s": t_htd if stable else None,
        "t_double_s": t_htd if (t_htd is not None and not stable) else None,
        "stable": stable,
    }


def _mode_from_real_pair(r1: float, r2: float) -> dict:
    """Overdamped or aperiodic second-order pair (two real eigenvalues)."""
    worst = max(r1, r2)  # least negative / most unstable governs time to half or double
    stable = r1 < 0.0 and r2 < 0.0
    if r1 * r2 > 0.0:
        wn = math.sqrt(r1 * r2)
        zeta = -(r1 + r2) / (2.0 * wn)
    else:
        wn = math.sqrt(abs(r1 * r2))
        zeta = -1.0 if worst > 0.0 else 1.0
    t_htd = (math.log(2.0) / abs(worst)) if abs(worst) > 1e-12 else None
    return {
        "eigenvalue": [worst, 0.0],
        "real": worst,
        "imag": 0.0,
        "roots": sorted([r1, r2]),
        "omega_n": wn,
        "zeta": zeta,
        "period_s": None,
        "t_half_or_t_double": t_htd,
        "t_half_s": t_htd if stable else None,
        "t_double_s": t_htd if (t_htd is not None and not stable) else None,
        "stable": stable,
    }


def _group_roots(roots: list[complex]) -> tuple[list[complex], list[float]]:
    """Split 4 roots into unique upper-half-plane complex pairs and real roots."""
    pairs: list[complex] = []
    reals: list[float] = []
    used = [False] * len(roots)
    for i, z in enumerate(roots):
        if used[i]:
            continue
        if abs(z.imag) <= 1e-7:
            reals.append(z.real)
            used[i] = True
        else:
            # Find conjugate partner
            j = min(
                (k for k in range(len(roots)) if k != i and not used[k]),
                key=lambda k: abs(roots[k] - z.conjugate()),
            )
            used[i] = used[j] = True
            avg_re = 0.5 * (z.real + roots[j].real)
            avg_im = 0.5 * (abs(z.imag) + abs(roots[j].imag))
            pairs.append(complex(avg_re, avg_im))
    return pairs, reals


def _classify_longitudinal(roots: list[complex]) -> tuple[dict, dict]:
    pairs, reals = _group_roots(roots)
    if len(pairs) == 2:
        pairs.sort(key=lambda z: abs(z), reverse=True)
        return _mode_from_complex(pairs[0]), _mode_from_complex(pairs[1])
    if len(pairs) == 1 and len(reals) == 2:
        pair_mag = abs(pairs[0])
        real_mag = math.sqrt(max(abs(reals[0] * reals[1]), 1e-12))
        if real_mag >= pair_mag:
            return _mode_from_real_pair(reals[0], reals[1]), _mode_from_complex(pairs[0])
        return _mode_from_complex(pairs[0]), _mode_from_real_pair(reals[0], reals[1])
    # All four real: faster two = short period, slower two = phugoid
    reals.sort(key=abs, reverse=True)
    return _mode_from_real_pair(reals[0], reals[1]), _mode_from_real_pair(reals[2], reals[3])


def _classify_lateral(roots: list[complex]) -> tuple[dict, dict, dict]:
    """Return (dutch_roll, roll_subsidence, spiral)."""
    pairs, reals = _group_roots(roots)
    if len(pairs) == 1 and len(reals) == 2:
        dutch = _mode_from_complex(pairs[0])
        # Roll subsidence is the faster / more-negative real root; spiral is the slow root near 0.
        r_sorted = sorted(reals)  # ascending: r_sorted[0] is most negative
        roll = _mode_from_complex(complex(r_sorted[0], 0.0))
        spiral = _mode_from_complex(complex(r_sorted[1], 0.0))
        return dutch, roll, spiral
    if len(pairs) == 2:
        pairs.sort(key=lambda z: abs(z), reverse=True)
        dutch = _mode_from_complex(pairs[0])
        coupled = _mode_from_complex(pairs[1])
        return dutch, coupled, coupled
    # All four real: most negative = roll, smallest |r| = spiral, middle two = overdamped dutch roll
    r_sorted = sorted(reals)
    roll = _mode_from_complex(complex(r_sorted[0], 0.0))
    rem = r_sorted[1:]
    spiral_r = min(rem, key=abs)
    rem.remove(spiral_r)
    dutch = _mode_from_real_pair(rem[0], rem[1])
    spiral = _mode_from_complex(complex(spiral_r, 0.0))
    return dutch, roll, spiral


# ---------------------------------------------------------------------------- state matrices & entry point
def _state_matrices(
    m: float,
    s: float,
    b: float,
    c: float,
    rho: float,
    v: float,
    cl0: float,
    inertia: dict[str, float],
    d: dict[str, float],
) -> tuple[list[list[float]], list[list[float]]]:
    """Build 4x4 longitudinal [u, w, q, theta] and lateral [v, p, r, phi] state matrices."""
    q_bar = 0.5 * rho * v * v
    q_s = q_bar * s
    ixx, iyy, izz, ixz = inertia["ixx"], inertia["iyy"], inertia["izz"], inertia["ixz"]

    # Longitudinal stability-axis derivatives (constant-thrust trim, level flight theta_0 = 0)
    x_u = -q_s * 2.0 * d["cd0"] / (m * v)
    x_w = q_s * (cl0 - d["cd_alpha"]) / (m * v)
    z_u = -q_s * 2.0 * cl0 / (m * v)
    z_w = -q_s * (d["cl_alpha"] + d["cd0"]) / (m * v)
    z_w_dot = -q_s * c * d["cl_alpha_dot"] / (2.0 * m * v * v)
    z_q = -q_s * c * d["cl_q"] / (2.0 * m * v)
    m_w = q_s * c * d["cm_alpha"] / (iyy * v)
    m_w_dot = q_s * c * c * d["cm_alpha_dot"] / (2.0 * iyy * v * v)
    m_q = q_s * c * c * d["cm_q"] / (2.0 * iyy * v)

    kz = 1.0 / (1.0 - z_w_dot)
    a_lon = [
        [x_u, x_w, 0.0, -G],
        [kz * z_u, kz * z_w, kz * (v + z_q), 0.0],
        [m_w_dot * kz * z_u, m_w + m_w_dot * kz * z_w, m_q + m_w_dot * kz * (v + z_q), 0.0],
        [0.0, 0.0, 1.0, 0.0],
    ]

    # Lateral-directional stability-axis derivatives
    y_v = q_s * d["cy_beta"] / (m * v)
    y_p = q_s * b * d["cy_p"] / (2.0 * m * v)
    y_r = q_s * b * d["cy_r"] / (2.0 * m * v)

    l_v_raw = q_s * b * d["cl_beta"] / v
    l_p_raw = q_s * b * b * d["cl_p"] / (2.0 * v)
    l_r_raw = q_s * b * b * d["cl_r"] / (2.0 * v)
    n_v_raw = q_s * b * d["cn_beta"] / v
    n_p_raw = q_s * b * b * d["cn_p"] / (2.0 * v)
    n_r_raw = q_s * b * b * d["cn_r"] / (2.0 * v)

    denom = ixx * izz - ixz * ixz
    lp_v = (izz * l_v_raw + ixz * n_v_raw) / denom
    lp_p = (izz * l_p_raw + ixz * n_p_raw) / denom
    lp_r = (izz * l_r_raw + ixz * n_r_raw) / denom
    np_v = (ixz * l_v_raw + ixx * n_v_raw) / denom
    np_p = (ixz * l_p_raw + ixx * n_p_raw) / denom
    np_r = (ixz * l_r_raw + ixx * n_r_raw) / denom

    a_lat = [
        [y_v, y_p, y_r - v, G],
        [lp_v, lp_p, lp_r, 0.0],
        [np_v, np_p, np_r, 0.0],
        [0.0, 1.0, 0.0, 0.0],
    ]
    return a_lon, a_lat


def modes(
    model: Model,
    alt_m: float,
    v_mps: float,
    alpha_deg: float,
    *,
    n_span: int = 12,
    n_chord: int = 4,
    lat: vlm.Lattice | None = None,
) -> dict:
    """Compute linearised 6-DoF longitudinal and lateral-directional dynamic modes at trim.

    Returns ``{short_period, phugoid, dutch_roll, spiral, roll, inertia, derivatives, conditions,
    warnings}``.
    """
    if v_mps <= 0.0:
        raise ValueError("v_mps must be positive")
    rho = airfoils.isa_density(alt_m)
    lattice = lat if lat is not None else vlm.build(model, n_span, n_chord)
    iner = inertia_tensor(model)
    m = iner["mass_kg"]
    s, b, c = lattice.s_ref, lattice.b_ref, lattice.c_ref
    q_bar = 0.5 * rho * v_mps * v_mps
    cl0 = m * G / (q_bar * s)

    derivs = stability_derivatives(model, lattice, alt_m, v_mps, alpha_deg, cg_z=iner["cg_z_m"])
    a_lon, a_lat = _state_matrices(m, s, b, c, rho, v_mps, cl0, iner, derivs)

    lon_roots = eigenvalues_4x4(a_lon)
    lat_roots = eigenvalues_4x4(a_lat)
    short_period, phugoid = _classify_longitudinal(lon_roots)
    dutch_roll, roll, spiral = _classify_lateral(lat_roots)

    warnings: list[str] = []
    if not short_period["stable"]:
        warnings.append("short-period mode is unstable")
    elif short_period["zeta"] < 0.25:
        warnings.append(f"short-period damping is low (zeta {short_period['zeta']:.2f} < 0.25)")
    if not phugoid["stable"]:
        warnings.append("phugoid mode is unstable")
    if not dutch_roll["stable"]:
        warnings.append("dutch-roll mode is unstable")
    elif dutch_roll["zeta"] < 0.08:
        warnings.append(f"dutch-roll damping is low (zeta {dutch_roll['zeta']:.2f} < 0.08)")
    if not roll["stable"]:
        warnings.append("roll mode is unstable")
    if not spiral["stable"] and spiral["t_double_s"] is not None and spiral["t_double_s"] < 12.0:
        warnings.append(f"spiral divergence is fast (t2 {spiral['t_double_s']:.1f} s < 12 s)")

    return {
        "short_period": short_period,
        "phugoid": phugoid,
        "dutch_roll": dutch_roll,
        "spiral": spiral,
        "roll": roll,
        "inertia": iner,
        "derivatives": derivs,
        "conditions": {
            "alt_m": alt_m,
            "rho": rho,
            "v_mps": v_mps,
            "alpha_deg": alpha_deg,
            "cl0": cl0,
            "cd0": derivs["cd0"],
            "ld": cl0 / derivs["cd0"] if derivs["cd0"] > 0.0 else 0.0,
        },
        "warnings": warnings,
    }
