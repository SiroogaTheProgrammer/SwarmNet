"""Bending-torsion flutter of the main wing.

**Structure**: the wing half as a beam clamped at the root, its deflection ``h(y)`` (down
positive) and twist ``alpha(y)`` (nose up) in assumed modes (Rayleigh-Ritz): ``(y/L)^2 ..``
for bending, ``(y/L) ..`` for torsion, so the root is clamped. Each spanwise station has its
mass per metre, the offset of its mass centre behind the elastic axis, its moment of inertia
about that axis, and EI and GJ (``aeroelastic.section`` for the aircraft).

**Aerodynamics**: Theodorsen's unsteady thin aerofoil in harmonic motion on every station
(strip theory; Bisplinghoff, Ashley & Halfman 5-6), with the circulatory part scaled by the
station's own lift slope from the vortex lattice (its tip loss) and the lag of Theodorsen's
C(k) from Bessel functions.

**Flutter** by the k-method (V-g): at each reduced frequency ``k = omega b_r / V`` the
eigenvalues of ``K^-1 (M + A(k))`` are ``(1 + i g) / omega^2``; flutter is where a branch's
structural damping ``g`` needed for neutral motion crosses zero upwards. The Goland wing,
the standard check case, flutters at 137 m/s and 70.7 rad/s in this theory
(``tests/test_flutter.py``).

Not modelled: the fuselage's freedom (the root is clamped: symmetric modes couple with
the aircraft's plunge and pitch, antisymmetric ones with its roll), sweep, control-surface
flutter (aileron mass balance and hinge stiffness), engines or nacelles on the wing,
compressibility, and structural damping (``g`` = 0 is conservative).
"""

from __future__ import annotations

import cmath
import math
from dataclasses import dataclass

EULER_GAMMA = 0.5772156649015329


# --------------------------------------------------------------------------- Theodorsen
def _bessel(x: float) -> tuple[float, float, float, float]:
    """J0, J1, Y0, Y1 by their power series (accurate for 0 < x < 20)."""
    q = x * x / 4
    j0 = j1 = s0 = s1 = 0.0
    term0 = 1.0  # (-q)^m / (m!)^2
    term1 = x / 2  # (-1)^m (x/2)^(2m+1) / (m! (m+1)!)
    h = 0.0  # harmonic number H_m
    for m in range(0, 80):
        if m:
            term0 *= -q / (m * m)
            term1 *= -q / (m * (m + 1))
            h += 1.0 / m
        j0 += term0
        j1 += term1
        s0 += h * term0
        s1 += (h + h + 1.0 / (m + 1)) * term1
        if abs(term0) < 1e-18 and abs(term1) < 1e-18 and m > 4:
            break
    lg = math.log(x / 2) + EULER_GAMMA
    y0 = 2 / math.pi * (lg * j0 - s0)
    y1 = 2 / math.pi * lg * j1 - 2 / (math.pi * x) - s1 / math.pi
    return j0, j1, y0, y1


def theodorsen(k: float) -> complex:
    """Theodorsen's lift-deficiency function C(k) = F + iG, for motion as exp(i omega t)."""
    if k <= 0:
        return complex(1.0, 0.0)
    if k > 18:  # its limit: half the quasi-steady lift, no lag
        return complex(0.5, -1.0 / (8 * k))
    j0, j1, y0, y1 = _bessel(k)
    h1, h0 = complex(j1, -y1), complex(j0, -y0)  # Hankel functions of the second kind
    return h1 / (h1 + 1j * h0)


# --------------------------------------------------------------------------- eigenvalues
def eigenvalues(a: list[list[complex]]) -> list[complex]:
    """All eigenvalues of a complex square matrix: Householder reduction to Hessenberg form,
    then the shifted QR algorithm with Givens rotations and deflation."""
    n = len(a)
    a = [[complex(v) for v in row] for row in a]
    for k in range(n - 2):
        x = [a[i][k] for i in range(k + 1, n)]
        alpha = math.sqrt(sum(abs(v) ** 2 for v in x))
        if alpha < 1e-300:
            continue
        phase = x[0] / abs(x[0]) if abs(x[0]) > 0 else 1.0
        v = x[:]
        v[0] += phase * alpha
        vn = math.sqrt(sum(abs(t) ** 2 for t in v))
        v = [t / vn for t in v]
        for j in range(n):
            s = sum(v[i].conjugate() * a[k + 1 + i][j] for i in range(len(v)))
            for i in range(len(v)):
                a[k + 1 + i][j] -= 2 * v[i] * s
        for i in range(n):
            s = sum(a[i][k + 1 + j] * v[j] for j in range(len(v)))
            for j in range(len(v)):
                a[i][k + 1 + j] -= 2 * s * v[j].conjugate()
    out: list[complex] = []
    hi, it = n - 1, 0
    eps = 1e-14
    while hi >= 0:
        if hi == 0:
            out.append(a[0][0])
            break
        lo = hi
        while lo > 0 and abs(a[lo][lo - 1]) > eps * (abs(a[lo][lo]) + abs(a[lo - 1][lo - 1]) + 1e-300):
            lo -= 1
        if lo > 0:
            a[lo][lo - 1] = 0j
        if lo == hi:
            out.append(a[hi][hi])
            hi -= 1
            it = 0
            continue
        it += 1
        if it > 1000:
            raise ArithmeticError("QR iteration did not converge")
        p, q, r, s = a[hi - 1][hi - 1], a[hi - 1][hi], a[hi][hi - 1], a[hi][hi]
        tr, det = p + s, p * s - q * r
        disc = cmath.sqrt(tr * tr / 4 - det)
        mu1, mu2 = tr / 2 + disc, tr / 2 - disc
        mu = mu1 if abs(mu1 - s) < abs(mu2 - s) else mu2
        if it % 11 == 0:  # an exceptional shift breaks a cycle
            mu = s + abs(r)
        for i in range(lo, hi + 1):
            a[i][i] -= mu
        rots = []
        for i in range(lo, hi):
            x, y = a[i][i], a[i + 1][i]
            nrm = math.sqrt(abs(x) ** 2 + abs(y) ** 2)
            c, sn = (1.0 + 0j, 0j) if nrm == 0 else (x / nrm, y / nrm)
            for j in range(i, hi + 1):
                t1, t2 = a[i][j], a[i + 1][j]
                a[i][j] = c.conjugate() * t1 + sn.conjugate() * t2
                a[i + 1][j] = -sn * t1 + c * t2
            rots.append((c, sn))
        for idx, i in enumerate(range(lo, hi)):
            c, sn = rots[idx]
            for row in range(lo, min(i + 2, hi) + 1):
                t1, t2 = a[row][i], a[row][i + 1]
                a[row][i] = t1 * c + t2 * sn
                a[row][i + 1] = -t1 * sn.conjugate() + t2 * c.conjugate()
        for i in range(lo, hi + 1):
            a[i][i] += mu
    return out


def _solve_many(k: list[list[float]], b: list[list[complex]]) -> list[list[complex]]:
    """K^-1 B by Gaussian elimination with partial pivoting."""
    n = len(k)
    a = [[complex(v) for v in k[r]] + list(b[r]) for r in range(n)]
    width = len(a[0])
    for c in range(n):
        p = max(range(c, n), key=lambda r: abs(a[r][c]))
        a[c], a[p] = a[p], a[c]
        piv = a[c][c]
        for r in range(c + 1, n):
            f = a[r][c] / piv
            if f:
                for j in range(c, width):
                    a[r][j] -= f * a[c][j]
    x = [[0j] * (width - n) for _ in range(n)]
    for r in range(n - 1, -1, -1):
        for j in range(width - n):
            s = a[r][n + j] - sum(a[r][m] * x[m][j] for m in range(r + 1, n))
            x[r][j] = s / a[r][r]
    return x


# --------------------------------------------------------------------------- the wing
@dataclass(frozen=True)
class Station:
    """One spanwise strip of the wing half."""

    y: float  # from the root, m
    width: float  # m
    b: float  # half chord, m
    a: float  # elastic axis behind mid-chord, in half chords (-1 the leading edge)
    x_alpha: float  # mass centre behind the elastic axis, in half chords
    m: float  # mass per metre of span, kg/m
    i_alpha: float  # moment of inertia about the elastic axis per metre, kg·m
    ei: float  # bending stiffness, N·m^2
    gj: float  # torsional stiffness, N·m^2
    cla: float = 2 * math.pi  # lift slope per radian (circulatory lift scaled by cla / 2 pi)


class Wing:
    """Assumed-mode matrices of a clamped wing half."""

    def __init__(self, stations: list[Station], n_bend: int = 4, n_tors: int = 3):
        self.st = stations
        self.span = max(s.y + s.width / 2 for s in stations)
        self.nb, self.nt = n_bend, n_tors
        self.n = n_bend + n_tors
        self.b_ref = sum(s.b * s.width for s in stations) / sum(s.width for s in stations)
        L = self.span
        # shapes at each station: bending (y/L)^(i+2), torsion (y/L)^(j+1), and their derivatives
        self.phi = [[(s.y / L) ** (i + 2) for i in range(n_bend)] for s in stations]
        self.phi2 = [[(i + 2) * (i + 1) * (s.y / L) ** i / L**2 for i in range(n_bend)] for s in stations]
        self.psi = [[(s.y / L) ** (j + 1) for j in range(n_tors)] for s in stations]
        self.psi1 = [[(j + 1) * (s.y / L) ** j / L for j in range(n_tors)] for s in stations]
        n = self.n
        self.mass = [[0.0] * n for _ in range(n)]
        self.stiff = [[0.0] * n for _ in range(n)]
        for si, s in enumerate(stations):
            shape = self._shape(si)  # (dof's h, dof's alpha)
            s_alpha = s.m * s.x_alpha * s.b
            for p in range(n):
                hp, ap = shape[p]
                for r in range(n):
                    hr, ar = shape[r]
                    self.mass[p][r] += s.width * (
                        s.m * hp * hr + s_alpha * (hp * ar + ap * hr) + s.i_alpha * ap * ar
                    )
            for i in range(n_bend):
                for j in range(n_bend):
                    self.stiff[i][j] += s.width * s.ei * self.phi2[si][i] * self.phi2[si][j]
            for i in range(n_tors):
                for j in range(n_tors):
                    self.stiff[n_bend + i][n_bend + j] += s.width * s.gj * self.psi1[si][i] * self.psi1[si][j]

    def _shape(self, si: int) -> list[tuple[float, float]]:
        return [(self.phi[si][p], 0.0) for p in range(self.nb)] + [
            (0.0, self.psi[si][q]) for q in range(self.nt)
        ]

    def aero(self, k: float, rho: float) -> list[list[complex]]:
        """The generalised aerodynamic matrix A(k) (over omega^2): Theodorsen on each station,
        h down, alpha nose up, motion exp(i omega t), U / omega = b_ref / k."""
        n, br = self.n, self.b_ref
        out = [[0j] * n for _ in range(n)]
        uo = br / k  # U / omega
        for si, s in enumerate(self.st):
            b, a = s.b, s.a
            c = theodorsen(k * b / br) * (s.cla / (2 * math.pi))
            # per unit h and alpha: L-hat (lift up) and M-hat (nose up about the axis), over
            # omega^2; the circulatory parts act on the 3/4-chord downwash i h + (U/w) alpha + ...
            l_h = math.pi * rho * b * b * (-1) + 2 * math.pi * rho * b * uo * c * 1j
            l_a = math.pi * rho * b * b * (1j * uo + b * a) + 2 * math.pi * rho * b * uo * c * (
                uo + b * (0.5 - a) * 1j
            )
            m_h = math.pi * rho * b * b * (-b * a) + 2 * math.pi * rho * b * b * (a + 0.5) * uo * c * 1j
            m_a = math.pi * rho * b * b * (
                -1j * uo * b * (0.5 - a) + b * b * (1 / 8 + a * a)
            ) + 2 * math.pi * rho * b * b * (a + 0.5) * uo * c * (uo + b * (0.5 - a) * 1j)
            shape = self._shape(si)
            for p in range(n):
                hp, ap = shape[p]
                for r in range(n):
                    hr, ar = shape[r]
                    lift = l_h * hr + l_a * ar
                    moment = m_h * hr + m_a * ar
                    # h equation takes -L (lift is up, h down), alpha equation +M
                    out[p][r] += s.width * (-lift * hp + moment * ap)
        return out

    def frequencies(self) -> list[float]:
        """In-vacuum natural frequencies, rad/s."""
        lam = eigenvalues([[complex(v) for v in row] for row in _solve_many(self.stiff, self.mass)])
        return sorted(1 / math.sqrt(v.real) for v in lam if v.real > 0)

    def branches(self, k: float, rho: float) -> list[tuple[float, float, complex]]:
        """(V, g, eigenvalue) of every mode at reduced frequency k."""
        a = self.aero(k, rho)
        mat = [[self.mass[p][r] + a[p][r] for r in range(self.n)] for p in range(self.n)]
        out = []
        for lam in eigenvalues(_solve_many(self.stiff, mat)):
            if lam.real <= 0:
                out.append((math.inf, math.inf, lam))
                continue
            omega = 1 / math.sqrt(lam.real)
            out.append((omega * self.b_ref / k, lam.imag / lam.real, lam))
        return out


def flutter(
    stations: list[Station],
    rho: float = 1.225,
    n_bend: int = 4,
    n_tors: int = 3,
    k_max: float = 3.0,
    k_min: float = 0.004,
    steps: int = 160,
) -> dict:
    """The lowest flutter speed by the k-method: each mode followed from high k (low speed)
    to low k, flutter where its g crosses zero upwards, refined by bisection in k."""
    wing = Wing(stations, n_bend, n_tors)
    ks = [k_max * (k_min / k_max) ** (i / (steps - 1)) for i in range(steps)]
    prev = wing.branches(ks[0], rho)
    order = sorted(range(len(prev)), key=lambda i: -prev[i][2].real)  # by frequency, low first
    tracks = [[(ks[0], prev[i])] for i in order]
    for k in ks[1:]:
        now = wing.branches(k, rho)
        free = set(range(len(now)))
        for tr in tracks:
            last = tr[-1][1][2]
            j = min(free, key=lambda i: abs(now[i][2] - last) / (abs(last) + 1e-300))
            free.discard(j)
            tr.append((k, now[j]))
    best = None
    for mode, tr in enumerate(tracks):
        for (k0, b0), (k1, b1) in zip(tr, tr[1:], strict=False):
            if not (math.isfinite(b0[1]) and math.isfinite(b1[1])):
                continue
            if b0[1] < 0 <= b1[1] and b1[0] > b0[0] * 0.5:
                lo, hi, lam_lo, lam_hi = k0, k1, b0[2], b1[2]
                for _ in range(50):
                    mid = math.sqrt(lo * hi)
                    t = math.log(mid / lo) / math.log(hi / lo)
                    guess = lam_lo + t * (lam_hi - lam_lo)
                    bm = min(wing.branches(mid, rho), key=lambda b, g=guess: abs(b[2] - g))
                    if bm[1] < 0:
                        lo, lam_lo = mid, bm[2]
                    else:
                        hi, lam_hi = mid, bm[2]
                k_f = math.sqrt(lo * hi)
                lam = lam_lo + (lam_hi - lam_lo) / 2
                omega = 1 / math.sqrt(lam.real)
                v = omega * wing.b_ref / k_f
                if best is None or v < best["v_flutter"]:
                    best = {"v_flutter": v, "omega": omega, "k": k_f, "mode": mode}
                break
    freqs = wing.frequencies()
    return {
        "v_flutter": best["v_flutter"] if best else None,
        "omega_flutter": best["omega"] if best else None,
        "k_flutter": best["k"] if best else None,
        "frequencies": freqs,
        "b_ref": wing.b_ref,
        "tracks": [[(k, b[0], b[1]) for k, b in tr] for tr in tracks],
    }


# --------------------------------------------------------------------------- the aircraft
DENSITY = {"printed": 1240.0, "composite": 1900.0, "foam": 30.0}  # skin material, kg/m^3
CAP_DENSITY = 1600.0  # pultruded carbon


def _shell(airfoil: str) -> tuple[float, float]:
    """Mass centre (fraction of chord) and squared radius of gyration about it (per chord^2) of
    a uniform shell over the section's outline: where a printed or laid-up wing's mass is."""
    from . import geometry

    pts = geometry.section(airfoil).points(60)
    segs = [
        (math.dist(p, q), (p[0] + q[0]) / 2, (p[1] + q[1]) / 2) for p, q in zip(pts, pts[1:], strict=False)
    ]
    total = sum(s for s, _, _ in segs)
    xc = sum(s * x for s, x, _ in segs) / total
    zc = sum(s * z for s, _, z in segs) / total
    r2 = sum(s * ((x - xc) ** 2 + (z - zc) ** 2) for s, x, z in segs) / total
    return xc, r2


def stations_of(model, fw, wing_kg: float | None = None) -> list[Station]:
    """The flexible wing's strips (``aeroelastic.Flexible``) as flutter stations: its
    sections' elastic axis, EI and GJ; the lattice's lift slope per strip; the wing's mass
    (the items named "wing...", else the skin and caps by their density) spread with the
    chord over a shell of the section."""
    lat = fw.lat
    gz = lat.unit_solutions["z"]
    strips = [lat.strips[k] for k in fw.right]
    if wing_kg is None:
        wing_kg = sum(i.kg for i in model.mass_items if i.name.lower().startswith("wing"))
    area = 2 * sum(st.chord * st.width for st in strips)
    out = []
    for i, st in enumerate(strips):
        sec = fw.secs[i]
        foil = st.airfoil.name if hasattr(st.airfoil, "name") else model.wing.airfoil
        xc, r2 = _shell(foil)
        if wing_kg > 0:
            m = wing_kg / area * st.chord
        else:  # no booked wing mass: the skin and the caps themselves
            m = (
                sec.perimeter_m * fw.skin[0] * DENSITY.get(fw.material, 1240.0)
                + 2 * fw.cap_area_m2 * CAP_DENSITY
            )
        x_ea = sec.x_sc_frac if fw.x_ea_override is None else fw.x_ea_override
        b = st.chord / 2
        cla = 2 * sum(gz[j] for j in st.panels) / st.chord
        out.append(
            Station(
                y=fw.span_pos[i],
                width=st.width,
                b=b,
                a=(x_ea - 0.5) / 0.5,
                x_alpha=(xc - x_ea) * st.chord / b,
                m=m,
                i_alpha=m * (r2 + (xc - x_ea) ** 2) * st.chord**2,
                ei=sec.ei_nm2,
                gj=sec.gj_nm2,
                cla=cla,
            )
        )
    return out


def analyse(model, fw, rho: float = 1.225, wing_kg: float | None = None) -> dict:
    """The main wing's flutter speed (clamped root) and its first natural frequencies."""
    st = stations_of(model, fw, wing_kg)
    r = flutter(st, rho, k_max=4.0, k_min=0.002, steps=140)
    r.pop("tracks")
    r["wing_kg_per_half"] = sum(s.m * s.width for s in st)
    return r
