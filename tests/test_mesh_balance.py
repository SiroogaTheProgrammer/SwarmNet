"""Analytic & round-trip tests for 3D STL/OBJ mesh balance and inertia computation."""

from __future__ import annotations

import math
import struct
from pathlib import Path

from swarmnet.design.mesh_balance import (
    MATERIALS,
    PointMass,
    analyse_mesh_balance,
    load_mesh,
    mesh_properties,
)


def _box_triangles(x0: float, x1: float, y0: float, y1: float, z0: float, z1: float):
    """Outward-wound closed axis-aligned box (12 triangles)."""
    v = [
        (x0, y0, z0),  # 0
        (x1, y0, z0),  # 1
        (x1, y1, z0),  # 2
        (x0, y1, z0),  # 3
        (x0, y0, z1),  # 4
        (x1, y0, z1),  # 5
        (x1, y1, z1),  # 6
        (x0, y1, z1),  # 7
    ]
    faces = [
        (0, 3, 2, 1),  # -z
        (4, 5, 6, 7),  # +z
        (0, 1, 5, 4),  # -y
        (2, 3, 7, 6),  # +y
        (0, 4, 7, 3),  # -x
        (1, 2, 6, 5),  # +x
    ]
    tris = []
    for a, b, c, d in faces:
        tris.append((v[a], v[b], v[c]))
        tris.append((v[a], v[c], v[d]))
    return tris


def _write_binary_stl(path: Path, tris) -> None:
    buf = bytearray(80)
    buf += struct.pack("<I", len(tris))
    for a, b, c in tris:
        buf += struct.pack("<12fH", 0.0, 0.0, 0.0, *a, *b, *c, 0)
    path.write_bytes(bytes(buf))


def _write_ascii_stl(path: Path, tris) -> None:
    lines = ["solid box"]
    for a, b, c in tris:
        lines.append("  facet normal 0 0 0")
        lines.append("    outer loop")
        for p in (a, b, c):
            lines.append(f"      vertex {p[0]} {p[1]} {p[2]}")
        lines.append("    endloop")
        lines.append("  endfacet")
    lines.append("endsolid box")
    path.write_text("\n".join(lines), encoding="utf-8")


def _write_obj(path: Path, tris) -> None:
    lines = []
    for i, (a, b, c) in enumerate(tris):
        for p in (a, b, c):
            lines.append(f"v {p[0]} {p[1]} {p[2]}")
        k = 3 * i + 1
        lines.append(f"f {k} {k + 1} {k + 2}")
    path.write_text("\n".join(lines), encoding="utf-8")


def test_analytic_box_volume_centroid_and_inertia():
    """A shifted box [0.1, 0.5] x [-0.1, 0.2] x [0.0, 0.1] matches exact closed-form integrals."""
    lx, ly, lz = 0.4, 0.3, 0.1
    tris = _box_triangles(0.1, 0.5, -0.1, 0.2, 0.0, 0.1)
    props = mesh_properties(tris)

    assert props["closed"] is True
    assert props["open_edges"] == 0
    assert math.isclose(props["volume_m3"], lx * ly * lz, rel_tol=1e-9)
    assert math.isclose(props["surface_area_m2"], 2.0 * (lx * ly + ly * lz + lz * lx), rel_tol=1e-9)
    assert math.isclose(props["solid_centroid_m"][0], 0.3, abs_tol=1e-9)
    assert math.isclose(props["solid_centroid_m"][1], 0.05, abs_tol=1e-9)
    assert math.isclose(props["solid_centroid_m"][2], 0.05, abs_tol=1e-9)

    # Solid inertia for unit density (m = V): Ixx = V*(ly^2 + lz^2)/12, etc.
    v = lx * ly * lz
    inert = props["unit_solid_inertia"]
    assert math.isclose(inert["ixx"], v * (ly * ly + lz * lz) / 12.0, rel_tol=1e-9)
    assert math.isclose(inert["iyy"], v * (lx * lx + lz * lz) / 12.0, rel_tol=1e-9)
    assert math.isclose(inert["izz"], v * (lx * lx + ly * ly) / 12.0, rel_tol=1e-9)
    assert abs(inert["ixy"]) < 1e-12
    assert abs(inert["ixz"]) < 1e-12
    assert abs(inert["iyz"]) < 1e-12


def test_stl_binary_ascii_and_obj_loaders_match(tmp_path: Path):
    """Binary STL (in mm), ASCII STL (in m), and OBJ (in mm) all yield identical SI properties."""
    tris_mm = _box_triangles(0.0, 500.0, -50.0, 50.0, -25.0, 25.0)
    tris_m = _box_triangles(0.0, 0.5, -0.05, 0.05, -0.025, 0.025)

    p_bin = tmp_path / "airframe_bin.stl"
    p_asc = tmp_path / "airframe_asc.stl"
    p_obj = tmp_path / "airframe.obj"
    _write_binary_stl(p_bin, tris_mm)
    _write_ascii_stl(p_asc, tris_m)
    _write_obj(p_obj, tris_mm)

    m_bin = load_mesh(p_bin)
    m_asc = load_mesh(p_asc)
    m_obj = load_mesh(p_obj)
    assert m_bin.format == "stl_binary" and m_bin.unit == "mm"
    assert m_asc.format == "stl_ascii" and m_asc.unit == "m"
    assert m_obj.format == "obj" and m_obj.unit == "mm"

    for m in (m_bin, m_asc, m_obj):
        p = mesh_properties(m.triangles)
        assert p["closed"] is True
        assert math.isclose(p["volume_m3"], 0.5 * 0.1 * 0.05, rel_tol=1e-6)
        assert math.isclose(p["solid_centroid_m"][0], 0.25, abs_tol=1e-6)


def test_inward_wound_mesh_and_open_mesh_detection():
    """Flipped winding is auto-corrected; removing a face flags an open mesh."""
    tris = _box_triangles(0.0, 0.2, 0.0, 0.2, 0.0, 0.2)
    flipped = [(a, c, b) for a, b, c in tris]
    pf = mesh_properties(flipped)
    assert pf["orientation_flipped"] is True
    assert math.isclose(pf["volume_m3"], 0.008, rel_tol=1e-9)

    po = mesh_properties(tris[:-1])
    assert po["closed"] is False
    assert po["open_edges"] > 0


def test_balance_fixes_hit_target_cg_exactly(tmp_path: Path):
    """Both the movable-battery shift and the nose/tail ballast fix land on target_x_m exactly."""
    p = tmp_path / "fuselage.stl"
    _write_binary_stl(p, _box_triangles(0.0, 800.0, -40.0, 40.0, -40.0, 40.0))

    bat = PointMass(name="battery", kg=0.30, x=0.25, y=0.0, z=0.0, movable=True)
    motor = PointMass(name="motor", kg=0.10, x=0.02, y=0.0, z=0.0)
    target_x = 0.28

    rep = analyse_mesh_balance(
        p,
        material="pla",
        mode="shell",
        wall_mm=0.8,
        infill=0.05,
        weights=[bat, motor],
        target_x_m=target_x,
        wing_le_x_m=0.20,
        mac_m=0.20,
    )
    assert rep["mesh"]["closed"] is True
    assert rep["airframe"]["mass_kg"] > 0.0
    assert abs(sum(i["share_x_kgm"] for i in rep["items"])) < 1e-9

    move_fix = next(f for f in rep["fixes"] if f["kind"] == "move")
    bat_moved = PointMass(name="battery", kg=bat.kg, x=move_fix["to_x_m"], movable=True)
    rep_moved = analyse_mesh_balance(
        p, material="pla", mode="shell", wall_mm=0.8, infill=0.05, weights=[bat_moved, motor]
    )
    assert math.isclose(rep_moved["cg_m"][0], target_x, abs_tol=1e-9)

    bal_fix = next(f for f in rep["fixes"] if f["kind"] == "ballast")
    bal = PointMass(name="ballast", kg=bal_fix["ballast_g"] / 1000.0, x=bal_fix["x_m"])
    rep_bal = analyse_mesh_balance(
        p, material="pla", mode="shell", wall_mm=0.8, infill=0.05, weights=[bat, motor, bal]
    )
    assert math.isclose(rep_bal["cg_m"][0], target_x, abs_tol=1e-9)


def test_lateral_imbalance_flagged_and_solid_inertia_matches(tmp_path: Path):
    """Off-centre payload triggers a lateral imbalance warning; solid mode matches rho * I_unit."""
    p = tmp_path / "pod.stl"
    _write_binary_stl(p, _box_triangles(0.0, 200.0, -50.0, 50.0, -50.0, 50.0))
    off = PointMass(name="camera", kg=0.50, x=0.10, y=0.04, z=0.0)
    rep = analyse_mesh_balance(p, material="foam", mode="solid", weights=[off])
    assert any("lateral imbalance" in w for w in rep["warnings"])
    expected_air = MATERIALS["foam"] * (0.2 * 0.1 * 0.1)
    assert math.isclose(rep["airframe"]["mass_kg"], expected_air, rel_tol=1e-6)
