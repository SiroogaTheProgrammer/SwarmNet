"""3D mesh balance & mass-properties engine for uploaded STL and OBJ aircraft models.

Pure standard library (design -> contracts rule). Parses binary STL, ASCII STL, and Wavefront OBJ
meshes, computes exact closed-form volume, surface area, 3D volumetric & shell centroids,
watertightness, and full 3×3 inertia tensors via exact tetrahedral/triangular integration
(Divergence Theorem / Eberly covariance formulas), then combines the shell/solid airframe with
placed point masses (battery, motor, payload, servos) and solves exact component-shift and
nose/tail ballast fixes to hit a target longitudinal CG.

Axes follow SwarmNet convention once scaled to metres (x aft, y right, z up; units auto-detected
between mm and m unless explicitly specified).
"""

from __future__ import annotations

import math
import struct
from collections import Counter
from dataclasses import dataclass
from pathlib import Path

Vec3 = tuple[float, float, float]
Tri = tuple[Vec3, Vec3, Vec3]

# Effective material densities (kg/m^3) for printed, foam, and composite airframes.
MATERIALS: dict[str, float] = {
    "pla": 1240.0,
    "petg": 1270.0,
    "abs": 1040.0,
    "lw_pla": 650.0,
    "foam": 35.0,
    "balsa": 160.0,
    "composite": 1550.0,
}


@dataclass(frozen=True)
class PointMass:
    """A discrete on-board component (battery, motor, ESC, payload, ballast) in metres and kg."""

    name: str
    kg: float
    x: float
    y: float = 0.0
    z: float = 0.0
    movable: bool = False


@dataclass(frozen=True)
class MeshData:
    triangles: tuple[Tri, ...]
    format: str  # "stl_binary" | "stl_ascii" | "obj"
    unit: str  # "m" | "mm"
    scale_to_m: float


# ------------------------------------------------------------------ vector helpers
def _sub(a: Vec3, b: Vec3) -> Vec3:
    return (a[0] - b[0], a[1] - b[1], a[2] - b[2])


def _cross(a: Vec3, b: Vec3) -> Vec3:
    return (
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    )


def _dot(a: Vec3, b: Vec3) -> float:
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def _norm(a: Vec3) -> float:
    return math.sqrt(a[0] * a[0] + a[1] * a[1] + a[2] * a[2])


# ------------------------------------------------------------------ mesh parsers
def _parse_stl_binary(raw: bytes) -> list[Tri] | None:
    if len(raw) < 84:
        return None
    n_tri = struct.unpack_from("<I", raw, 80)[0]
    expected = 84 + 50 * n_tri
    if len(raw) != expected:
        return None
    tris: list[Tri] = []
    off = 84
    unpack = struct.Struct("<12fH").unpack_from
    for _ in range(n_tri):
        vals = unpack(raw, off)
        off += 50
        tris.append(
            (
                (vals[3], vals[4], vals[5]),
                (vals[6], vals[7], vals[8]),
                (vals[9], vals[10], vals[11]),
            )
        )
    return tris


def _parse_stl_ascii(text: str) -> list[Tri]:
    tris: list[Tri] = []
    verts: list[Vec3] = []
    for line in text.splitlines():
        parts = line.strip().split()
        if len(parts) == 4 and parts[0].lower() == "vertex":
            verts.append((float(parts[1]), float(parts[2]), float(parts[3])))
            if len(verts) == 3:
                tris.append((verts[0], verts[1], verts[2]))
                verts.clear()
    return tris


def _parse_obj(text: str) -> list[Tri]:
    verts: list[Vec3] = []
    tris: list[Tri] = []
    for raw_line in text.splitlines():
        line = raw_line.split("#", 1)[0].strip()
        if not line:
            continue
        parts = line.split()
        head = parts[0]
        if head == "v" and len(parts) >= 4:
            verts.append((float(parts[1]), float(parts[2]), float(parts[3])))
        elif head == "f" and len(parts) >= 4:
            idxs: list[int] = []
            for tok in parts[1:]:
                vi_str = tok.split("/", 1)[0]
                if not vi_str:
                    continue
                vi = int(vi_str)
                idxs.append(vi - 1 if vi > 0 else len(verts) + vi)
            # Fan triangulation for quads and n-gons
            for k in range(1, len(idxs) - 1):
                tris.append((verts[idxs[0]], verts[idxs[k]], verts[idxs[k + 1]]))
    return tris


def _bounds(tris: list[Tri] | tuple[Tri, ...]) -> tuple[Vec3, Vec3]:
    xs = [v[0] for tri in tris for v in tri]
    ys = [v[1] for tri in tris for v in tri]
    zs = [v[2] for tri in tris for v in tri]
    return (min(xs), min(ys), min(zs)), (max(xs), max(ys), max(zs))


def load_mesh(path: str | Path, unit: str = "auto") -> MeshData:
    """Load a binary STL, ASCII STL, or Wavefront OBJ mesh scaled into metres."""
    p = Path(path)
    raw = p.read_bytes()
    suffix = p.suffix.lower()

    if suffix == ".obj":
        tris = _parse_obj(raw.decode("utf-8", errors="replace"))
        fmt = "obj"
    else:
        # Binary STL check first: exact byte-length match distinguishes binary files even if
        # their 80-byte header happens to begin with "solid".
        bin_tris = _parse_stl_binary(raw)
        if bin_tris is not None:
            tris = bin_tris
            fmt = "stl_binary"
        else:
            tris = _parse_stl_ascii(raw.decode("utf-8", errors="replace"))
            fmt = "stl_ascii"

    if not tris:
        raise ValueError(f"no triangles found in {p}")

    bmin, bmax = _bounds(tris)
    extent = max(bmax[0] - bmin[0], bmax[1] - bmin[1], bmax[2] - bmin[2])
    if unit == "auto":
        detected = "mm" if extent > 10.0 else "m"
    elif unit in ("mm", "m"):
        detected = unit
    else:
        raise ValueError(f"unsupported unit {unit!r}: expected 'auto', 'mm' or 'm'")

    scale = 0.001 if detected == "mm" else 1.0
    if scale != 1.0:
        tris = [
            (
                (a[0] * scale, a[1] * scale, a[2] * scale),
                (b[0] * scale, b[1] * scale, b[2] * scale),
                (c[0] * scale, c[1] * scale, c[2] * scale),
            )
            for a, b, c in tris
        ]
    return MeshData(triangles=tuple(tris), format=fmt, unit=detected, scale_to_m=scale)


# ------------------------------------------------------------------ exact mass properties
def _quantize(v: Vec3, eps: float = 1e-6) -> tuple[int, int, int]:
    return (round(v[0] / eps), round(v[1] / eps), round(v[2] / eps))


def mesh_properties(triangles: list[Tri] | tuple[Tri, ...]) -> dict:
    """Compute exact geometric volume, surface area, solid/shell centroids, closedness, and
    unit-density inertia tensors about each centroid (all SI: m, m^2, m^3, m^5 / m^4)."""
    if not triangles:
        raise ValueError("empty triangle list")

    vol6_sum = 0.0
    vol_c_num = [0.0, 0.0, 0.0]
    area_sum = 0.0
    shell_c_num = [0.0, 0.0, 0.0]

    # Second-moment covariance accumulators about the origin:
    # Solid (unit density): cov_vol[i][j] = ∫_V x_i x_j dV
    # Shell (unit areal density): cov_sh[i][j] = ∫_A x_i x_j dA
    cov_vol = [[0.0, 0.0, 0.0] for _ in range(3)]
    cov_sh = [[0.0, 0.0, 0.0] for _ in range(3)]

    half_edges: Counter[tuple[tuple[int, int, int], tuple[int, int, int]]] = Counter()
    undirected_edges: Counter[tuple[tuple[int, int, int], tuple[int, int, int]]] = Counter()

    for v0, v1, v2 in triangles:
        # Edge topology check
        q0, q1, q2 = _quantize(v0), _quantize(v1), _quantize(v2)
        for ea, eb in ((q0, q1), (q1, q2), (q2, q0)):
            if ea == eb:
                continue
            half_edges[(ea, eb)] += 1
            undirected_edges[(ea, eb) if ea < eb else (eb, ea)] += 1

        # Area & shell centroid / covariance
        e1 = _sub(v1, v0)
        e2 = _sub(v2, v0)
        cr = _cross(e1, e2)
        area = 0.5 * _norm(cr)
        area_sum += area
        if area > 0.0:
            shell_c_num[0] += area * (v0[0] + v1[0] + v2[0]) / 3.0
            shell_c_num[1] += area * (v0[1] + v1[1] + v2[1]) / 3.0
            shell_c_num[2] += area * (v0[2] + v1[2] + v2[2]) / 3.0
            # Exact triangle second moment:
            # ∫_T x_i x_j dA = (A/12) * (sum_k v_k,i v_k,j + (sum_k v_k,i)(sum_k v_k,j))
            sx = v0[0] + v1[0] + v2[0]
            sy = v0[1] + v1[1] + v2[1]
            sz = v0[2] + v1[2] + v2[2]
            svec = (sx, sy, sz)
            w = area / 12.0
            for i in range(3):
                for j in range(3):
                    cov_sh[i][j] += w * (
                        v0[i] * v0[j] + v1[i] * v1[j] + v2[i] * v2[j] + svec[i] * svec[j]
                    )

        # Signed tetrahedron (origin, v0, v1, v2) volume*6
        v6 = _dot(v0, _cross(v1, v2))
        vol6_sum += v6
        vol_c_num[0] += v6 * (v0[0] + v1[0] + v2[0])
        vol_c_num[1] += v6 * (v0[1] + v1[1] + v2[1])
        vol_c_num[2] += v6 * (v0[2] + v1[2] + v2[2])

        # Exact tetrahedron covariance about origin (Eberly):
        # ∫_tet x_i x_j dV = (v6 / 120) * (sum_{a<=b} (1 if a==b else 1)*...)
        # Specifically: (v6 / 120) * (2*(v0_i v0_j + v1_i v1_j + v2_i v2_j)
        #                             + v0_i v1_j + v1_i v0_j + v0_i v2_j + v2_i v0_j + v1_i v2_j + v2_i v1_j)
        # Which equals (v6 / 120) * (sum_k v_k,i v_k,j + (sum_k v_k,i)(sum_k v_k,j))!
        w_tet = v6 / 120.0
        sx = v0[0] + v1[0] + v2[0]
        sy = v0[1] + v1[1] + v2[1]
        sz = v0[2] + v1[2] + v2[2]
        svec = (sx, sy, sz)
        for i in range(3):
            for j in range(3):
                cov_vol[i][j] += w_tet * (
                    v0[i] * v0[j] + v1[i] * v1[j] + v2[i] * v2[j] + svec[i] * svec[j]
                )

    orientation_flipped = vol6_sum < 0.0
    sign = -1.0 if orientation_flipped else 1.0
    vol = abs(vol6_sum) / 6.0

    shell_c: Vec3 = (
        (shell_c_num[0] / area_sum, shell_c_num[1] / area_sum, shell_c_num[2] / area_sum)
        if area_sum > 0.0
        else (0.0, 0.0, 0.0)
    )
    solid_c: Vec3 = (
        (
            vol_c_num[0] / (4.0 * vol6_sum),
            vol_c_num[1] / (4.0 * vol6_sum),
            vol_c_num[2] / (4.0 * vol6_sum),
        )
        if abs(vol6_sum) > 1e-18
        else shell_c
    )

    def _inertia_from_cov(
        cov_orig: list[list[float]], measure: float, c: Vec3, sgn: float
    ) -> dict[str, float]:
        # Shift covariance from origin to centroid: C_c = C_o - measure * c c^T
        cc = [[sgn * cov_orig[i][j] - measure * c[i] * c[j] for j in range(3)] for i in range(3)]
        ixx = max(0.0, cc[1][1] + cc[2][2])
        iyy = max(0.0, cc[0][0] + cc[2][2])
        izz = max(0.0, cc[0][0] + cc[1][1])
        return {
            "ixx": ixx,
            "iyy": iyy,
            "izz": izz,
            "ixy": -cc[0][1],
            "ixz": -cc[0][2],
            "iyz": -cc[1][2],
        }

    # Check boundary / non-manifold edges
    open_edges = sum(1 for (a, b), cnt in half_edges.items() if half_edges[(b, a)] != cnt)
    non_manifold = sum(1 for cnt in undirected_edges.values() if cnt != 2)
    closed = open_edges == 0 and non_manifold == 0 and vol > 0.0

    bmin, bmax = _bounds(triangles)
    return {
        "triangles": len(triangles),
        "closed": closed,
        "open_edges": open_edges,
        "orientation_flipped": orientation_flipped,
        "volume_m3": vol,
        "surface_area_m2": area_sum,
        "solid_centroid_m": list(solid_c),
        "shell_centroid_m": list(shell_c),
        "bounds_min_m": list(bmin),
        "bounds_max_m": list(bmax),
        "overall_m": [bmax[0] - bmin[0], bmax[1] - bmin[1], bmax[2] - bmin[2]],
        # Unit-density inertia about centroid (multiply by rho for solid, or mass/area for thin shell)
        "unit_solid_inertia": _inertia_from_cov(cov_vol, vol, solid_c, sign),
        "unit_shell_inertia": _inertia_from_cov(cov_sh, area_sum, shell_c, 1.0),
    }


def _parallel_axis(inertia: dict[str, float], mass: float, pos: Vec3, ref: Vec3) -> dict[str, float]:
    """Shift inertia tensor from `pos` to `ref` via the 3D parallel-axis theorem."""
    dx, dy, dz = pos[0] - ref[0], pos[1] - ref[1], pos[2] - ref[2]
    return {
        "ixx": inertia["ixx"] + mass * (dy * dy + dz * dz),
        "iyy": inertia["iyy"] + mass * (dx * dx + dz * dz),
        "izz": inertia["izz"] + mass * (dx * dx + dy * dy),
        "ixy": inertia["ixy"] - mass * dx * dy,
        "ixz": inertia["ixz"] - mass * dx * dz,
        "iyz": inertia["iyz"] - mass * dy * dz,
    }


def _add_inertia(a: dict[str, float], b: dict[str, float]) -> dict[str, float]:
    return {k: a[k] + b[k] for k in ("ixx", "iyy", "izz", "ixy", "ixz", "iyz")}


# ------------------------------------------------------------------ full 3D balance report
def analyse_mesh_balance(
    mesh: MeshData | str | Path,
    *,
    unit: str = "auto",
    material: str = "pla",
    mode: str = "shell",  # "shell" (printed/composite skin+infill) or "solid"
    wall_mm: float = 0.8,
    infill: float = 0.08,
    airframe_mass_kg: float | None = None,
    weights: list[PointMass] | tuple[PointMass, ...] = (),
    target_x_m: float | None = None,
    x_np_m: float | None = None,
    mac_m: float | None = None,
    wing_le_x_m: float | None = None,
    target_margin: float = 0.10,
) -> dict:
    """Compute full 3D CG, inertia tensor, lateral/vertical balance, and exact ballast/shift
    fixes for an uploaded STL/OBJ airframe combined with discrete internal components."""
    mdata = mesh if isinstance(mesh, MeshData) else load_mesh(mesh, unit=unit)
    props = mesh_properties(mdata.triangles)

    if material not in MATERIALS:
        raise ValueError(f"unknown material {material!r}; choose from {', '.join(MATERIALS)}")
    rho = MATERIALS[material]

    vol = props["volume_m3"]
    area = props["surface_area_m2"]
    c_solid: Vec3 = tuple(props["solid_centroid_m"])  # type: ignore[assignment]
    c_shell: Vec3 = tuple(props["shell_centroid_m"])  # type: ignore[assignment]

    # Airframe mass, centroid, and inertia tensor about airframe centroid
    if mode == "solid":
        if vol <= 0.0:
            raise ValueError("mesh has zero enclosed volume; use mode='shell'")
        m_est = rho * vol
        m_air = airframe_mass_kg if airframe_mass_kg is not None else m_est
        scale_i = m_air / vol
        c_air = c_solid
        i_air = {k: v * scale_i for k, v in props["unit_solid_inertia"].items()}
        skin_mass = 0.0
        infill_mass = m_air
    elif mode == "shell":
        wall_m = max(0.0, wall_mm * 0.001)
        infill_f = min(1.0, max(0.0, infill))
        v_skin = min(vol, area * wall_m) if vol > 0.0 else area * wall_m
        v_core = max(0.0, vol - v_skin)
        m_skin_est = rho * v_skin
        m_infill_est = rho * v_core * infill_f
        m_est = m_skin_est + m_infill_est
        if m_est <= 0.0:
            raise ValueError("airframe mass estimate is zero; increase wall_mm or infill")
        m_air = airframe_mass_kg if airframe_mass_kg is not None else m_est
        ratio = m_air / m_est
        skin_mass = m_skin_est * ratio
        infill_mass = m_infill_est * ratio
        c_air = (
            (skin_mass * c_shell[0] + infill_mass * c_solid[0]) / m_air,
            (skin_mass * c_shell[1] + infill_mass * c_solid[1]) / m_air,
            (skin_mass * c_shell[2] + infill_mass * c_solid[2]) / m_air,
        )
        i_skin_c = {
            k: (v * (skin_mass / area) if area > 0 else 0.0)
            for k, v in props["unit_shell_inertia"].items()
        }
        i_core_c = {
            k: (v * (infill_mass / vol) if vol > 0 else 0.0)
            for k, v in props["unit_solid_inertia"].items()
        }
        i_air = _add_inertia(
            _parallel_axis(i_skin_c, skin_mass, c_shell, c_air),
            _parallel_axis(i_core_c, infill_mass, c_solid, c_air),
        )
    else:
        raise ValueError(f"unknown mode {mode!r}: expected 'shell' or 'solid'")

    # Combine airframe + point masses
    total_mass = m_air + sum(w.kg for w in weights)
    if total_mass <= 0.0:
        raise ValueError("total mass must be positive")

    cg: Vec3 = (
        (m_air * c_air[0] + sum(w.kg * w.x for w in weights)) / total_mass,
        (m_air * c_air[1] + sum(w.kg * w.y for w in weights)) / total_mass,
        (m_air * c_air[2] + sum(w.kg * w.z for w in weights)) / total_mass,
    )

    total_inertia = _parallel_axis(i_air, m_air, c_air, cg)
    zero_i = {"ixx": 0.0, "iyy": 0.0, "izz": 0.0, "ixy": 0.0, "ixz": 0.0, "iyz": 0.0}
    for w in weights:
        total_inertia = _add_inertia(total_inertia, _parallel_axis(zero_i, w.kg, (w.x, w.y, w.z), cg))

    # Determine target longitudinal CG if neutral point or explicit target is provided
    resolved_target = target_x_m
    static_margin = None
    if x_np_m is not None and mac_m is not None and mac_m > 0.0:
        static_margin = (x_np_m - cg[0]) / mac_m
        if resolved_target is None:
            resolved_target = x_np_m - target_margin * mac_m

    bmin = props["bounds_min_m"]
    bmax = props["bounds_max_m"]
    length_m = bmax[0] - bmin[0]
    span_m = bmax[1] - bmin[1]

    # Exact balance fixes (movable item shift + nose/tail ballast)
    fixes: list[dict] = []
    if resolved_target is not None:
        delta_cg = resolved_target - cg[0]
        for w in weights:
            if not w.movable or w.kg <= 0.0:
                continue
            x_new = w.x + total_mass * delta_cg / w.kg
            inside = (bmin[0] + 0.015) <= x_new <= (bmax[0] - 0.015)
            fixes.append(
                {
                    "kind": "move",
                    "item": w.name,
                    "from_x_m": w.x,
                    "to_x_m": x_new,
                    "delta_mm": (x_new - w.x) * 1000.0,
                    "fits_in_bounds": inside,
                    "text": (
                        f"move {w.name} {abs(x_new - w.x) * 1000.0:.1f} mm "
                        f"{'forward' if x_new < w.x else 'aft'} (to x = {x_new * 1000.0:.1f} mm)"
                        + ("" if inside else " (exceeds mesh length)")
                    ),
                }
            )
        nose_x = bmin[0] + min(0.025, 0.05 * length_m)
        tail_x = bmax[0] - min(0.025, 0.05 * length_m)
        x_b = nose_x if resolved_target < cg[0] else tail_x
        if abs(delta_cg) > 1e-6 and abs(x_b - resolved_target) > 1e-6:
            ballast_kg = total_mass * delta_cg / (x_b - resolved_target)
            if ballast_kg > 0.0:
                end_label = "nose" if x_b == nose_x else "tail"
                fixes.append(
                    {
                        "kind": "ballast",
                        "where": end_label,
                        "x": x_b,
                        "x_m": x_b,
                        "kg": ballast_kg,
                        "ballast_g": ballast_kg * 1000.0,
                        "text": (
                            f"add {ballast_kg * 1000.0:.1f} g ballast at {end_label} "
                            f"(x = {x_b * 1000.0:.1f} mm)"
                        ),
                    }
                )

    warnings: list[str] = []
    if not props["closed"]:
        warnings.append(
            f"mesh is not watertight ({props['open_edges']} open half-edges): "
            "volume estimate may be approximate"
        )
    if props["orientation_flipped"]:
        warnings.append("mesh triangle winding was inward-facing; volume sign corrected automatically")
    if span_m > 0.0 and abs(cg[1]) > 0.01 * span_m:
        side = "right" if cg[1] > 0 else "left"
        pct = abs(cg[1]) / span_m * 100.0
        warnings.append(
            f"lateral imbalance: CG is {abs(cg[1]) * 1000.0:.1f} mm to the {side} ({pct:.1f}% span)"
        )

    bench = {
        "aft_of_nose_mm": (cg[0] - bmin[0]) * 1000.0,
        "lateral_offset_mm": cg[1] * 1000.0,
        "vertical_offset_mm": cg[2] * 1000.0,
    }
    if wing_le_x_m is not None:
        bench["aft_of_wing_le_mm"] = (cg[0] - wing_le_x_m) * 1000.0
        if mac_m is not None and mac_m > 0.0:
            bench["mac_fraction"] = (cg[0] - wing_le_x_m) / mac_m

    items_out = [
        {
            "name": f"airframe ({material}, {mode})",
            "kg": m_air,
            "x": c_air[0],
            "x_m": c_air[0],
            "y_m": c_air[1],
            "z_m": c_air[2],
            "moment_kgm": m_air * c_air[0],
            "arm_m": c_air[0] - cg[0],
            "share": m_air * (c_air[0] - cg[0]),
            "share_x_kgm": m_air * (c_air[0] - cg[0]),
            "share_y_kgm": m_air * (c_air[1] - cg[1]),
        }
    ]
    for w in weights:
        items_out.append(
            {
                "name": w.name,
                "kg": w.kg,
                "x": w.x,
                "x_m": w.x,
                "y_m": w.y,
                "z_m": w.z,
                "moment_kgm": w.kg * w.x,
                "arm_m": w.x - cg[0],
                "share": w.kg * (w.x - cg[0]),
                "share_x_kgm": w.kg * (w.x - cg[0]),
                "share_y_kgm": w.kg * (w.y - cg[1]),
            }
        )

    return {
        "mesh": {
            "format": mdata.format,
            "unit_detected": mdata.unit,
            "triangles": props["triangles"],
            "closed": props["closed"],
            "open_edges": props["open_edges"],
            "volume_cm3": vol * 1e6,
            "surface_area_cm2": area * 1e4,
            "bounds_min_m": props["bounds_min_m"],
            "bounds_max_m": props["bounds_max_m"],
            "overall_mm": [d * 1000.0 for d in props["overall_m"]],
        },
        "airframe": {
            "material": material,
            "mode": mode,
            "mass_kg": m_air,
            "estimated_mass_kg": m_est,
            "skin_mass_kg": skin_mass,
            "infill_mass_kg": infill_mass,
            "centroid_m": list(c_air),
        },
        # BalanceBench-compatible top-level keys + full 3D properties
        "mass_kg": total_mass,
        "total_mass_kg": total_mass,
        "cg_x": cg[0],
        "cg_m": list(cg),
        "target_x": resolved_target,
        "target_x_m": resolved_target,
        "static_margin": static_margin,
        "inertia_kgm2": total_inertia,
        "balance_point": bench,
        "bench": bench,
        "items": items_out,
        "fixes": fixes,
        "warnings": warnings,
        "notes": warnings,
    }


def balance_mesh(
    path: str | Path,
    *,
    shell_mm: float = 0.8,
    infill: float = 0.08,
    material: str = "pla",
    mode: str = "shell",
    points: list[PointMass] | tuple[PointMass, ...] = (),
    target_x_m: float | None = None,
    unit: str = "auto",
) -> dict:
    """Convenience entry point matching `balance()`'s key layout for BalanceBench STL/OBJ uploads."""
    return analyse_mesh_balance(
        path,
        unit=unit,
        material=material,
        mode=mode,
        wall_mm=shell_mm,
        infill=infill,
        weights=points,
        target_x_m=target_x_m,
    )
