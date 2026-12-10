"""TWX: twin-motor tube-and-wing drone, printed in LW-PLA. CONCEPT MODEL (Blender meshes).

The printable parts are cad/twx/parts.py (build123d), which reads fleet/models/TWX; this
script is the first block-out and is not kept in sync with it.

Parametric Blender build script. Run inside Blender:
    exec(open("cad/twx/build_twx.py").read())
or headless:
    blender -b --python cad/twx/build_twx.py

Conventions: units are metres; station x is measured aft from the nose (x = 0),
so forward is -X in Blender, +Y is the right wing, +Z is up.
Every printed part is its own object, sized to fit PRINT_BED.
"""

import contextlib
import math

import bmesh
import bpy

# ------------------------------------------------------------------ parameters
PRINT_BED = 0.250  # longest printable part, m (check against your printer)

# Fuselage: a 90 mm tube with an ogive nose and a tapered tail cone
FUS_R = 0.045
FUS_PROFILE = [  # (station, radius)
    (0.00, 0.000),
    (0.01, 0.018),
    (0.03, 0.030),
    (0.06, 0.039),
    (0.10, 0.044),
    (0.14, FUS_R),
    (0.70, FUS_R),
    (0.85, 0.037),
    (1.00, 0.027),
    (1.10, 0.020),
    (1.14, 0.000),
]
FUS_CUTS = [0.0, 0.14, 0.34, 0.54, 0.70, 0.90, 1.14]
FUS_WALL = 0.0012  # LW-PLA single-wall-ish shell, foamed

# Wing: rectangular, NACA 2412, shoulder-mounted on top of the tube
SPAN = 1.60
CHORD = 0.22
WING_X_LE = 0.26
WING_Z = 0.050
WING_INCIDENCE = 2.0
DIHEDRAL = 0.0
WING_SEG = 0.20  # print segment span
AILERON_FROM_SEG = 2  # segments 3 and 4 on each side carry ailerons
HINGE_W = 0.75  # aileron hinge line, fraction of chord
GAP = 0.005  # hinge gap, fraction of chord

# Horizontal tail (conventional, not V)
STAB_X_LE = 0.92
STAB_HALF = 0.25
STAB_ROOT, STAB_TIP = 0.14, 0.11
HINGE_T = 0.65
# Vertical fin
FIN_X_LE = 0.94
FIN_Z = 0.02
FIN_H = 0.21
FIN_ROOT, FIN_TIP = 0.19, 0.10

# Propulsion: two 1000 kV motors (2212 class) on wing nacelles, tractor, folding props
MOTOR_Y = 0.30
MOTOR_Z = 0.065
PROP_D = 0.2286  # 9 in
MOTOR_D, MOTOR_L = 0.028, 0.026
NACELLE_R = 0.022


# ------------------------------------------------------------------ helpers
def reset_scene():
    for o in list(bpy.data.objects):
        bpy.data.objects.remove(o, do_unlink=True)
    for c in list(bpy.data.collections):
        bpy.data.collections.remove(c)
    for m in list(bpy.data.meshes):
        bpy.data.meshes.remove(m)
    s = bpy.context.scene.unit_settings
    s.system, s.scale_length, s.length_unit = "METRIC", 1.0, "MILLIMETERS"


def coll(name):
    c = bpy.data.collections.get(name)
    if c is None:
        c = bpy.data.collections.new(name)
        bpy.context.scene.collection.children.link(c)
    return c


def material(name, rgb, rough=0.6):
    m = bpy.data.materials.get(name) or bpy.data.materials.new(name)
    m.use_nodes = True
    b = next(n for n in m.node_tree.nodes if n.type == "BSDF_PRINCIPLED")
    b.inputs[0].default_value = (*rgb, 1)
    b.inputs["Roughness"].default_value = rough
    m.diffuse_color = (*rgb, 1)
    return m


def link(ob, collection, mat):
    collection.objects.link(ob)
    ob.data.materials.append(mat)
    return ob


def naca4(m, p, t, n=40):
    def pts(a, b):
        xs = [a + (b - a) * (1 - math.cos(math.pi * i / n)) / 2 for i in range(n + 1)]
        up, lo = [], []
        for x in xs:
            yt = (
                5
                * t
                * (0.2969 * math.sqrt(max(x, 0)) - 0.1260 * x - 0.3516 * x**2 + 0.2843 * x**3 - 0.1036 * x**4)
            )
            if m == 0:
                yc = dy = 0.0
            elif x < p:
                yc, dy = m / p**2 * (2 * p * x - x * x), 2 * m / p**2 * (p - x)
            else:
                yc = m / (1 - p) ** 2 * ((1 - 2 * p) + 2 * p * x - x * x)
                dy = 2 * m / (1 - p) ** 2 * (p - x)
            th = math.atan(dy)
            up.append((x - yt * math.sin(th), yc + yt * math.cos(th)))
            lo.append((x + yt * math.sin(th), yc - yt * math.cos(th)))
        return up, lo

    return pts


AF_WING = naca4(0.02, 0.4, 0.12)
AF_TAIL = naca4(0.0, 0.4, 0.09)


def surface(name, af, stations, a=0.0, b=1.0, vertical=False):
    """Loft a closed airfoil solid. stations: (span, x_le, chord, z, twist_deg).

    a..b is the chord range kept, so a control surface is the same loft with
    a different range.
    """
    me = bpy.data.meshes.new(name)
    bm = bmesh.new()
    rings = []
    for s, xle, c, z, tw in stations:
        up, lo = af(a, b)
        loop = up[::-1] + lo[1:]
        if b >= 0.999:
            loop = loop[:-1]
        tr = math.radians(tw)
        ring = []
        for xc, zc in loop:
            dx, dz = (xc - 0.25) * c, zc * c
            rx = dx * math.cos(tr) + dz * math.sin(tr)
            rz = -dx * math.sin(tr) + dz * math.cos(tr)
            X = -(xle + 0.25 * c + rx)
            ring.append(bm.verts.new((X, -rz, z + s) if vertical else (X, s, z + rz)))
        rings.append(ring)
    n = len(rings[0])
    for r0, r1 in zip(rings, rings[1:], strict=False):
        for i in range(n):
            bm.faces.new((r0[i], r0[(i + 1) % n], r1[(i + 1) % n], r1[i]))
    bm.faces.new(rings[0])
    bm.faces.new(rings[-1][::-1])
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
    bm.to_mesh(me)
    bm.free()
    return bpy.data.objects.new(name, me)


def fus_radius(x):
    for (x0, r0), (x1, r1) in zip(FUS_PROFILE, FUS_PROFILE[1:], strict=False):
        if x0 <= x <= x1:
            return r0 + (r1 - r0) * (x - x0) / (x1 - x0)
    return 0.0


def lathe(name, x0, x1, seg=48, step=0.01):
    xs = [x0]
    while xs[-1] + step < x1:
        xs.append(xs[-1] + step)
    xs.append(x1)
    me = bpy.data.meshes.new(name)
    bm = bmesh.new()
    rings = []
    for x in xs:
        r = max(fus_radius(x), 1e-4)
        rings.append(
            [
                bm.verts.new((-x, r * math.cos(2 * math.pi * i / seg), r * math.sin(2 * math.pi * i / seg)))
                for i in range(seg)
            ]
        )
    for a, b in zip(rings, rings[1:], strict=False):
        for i in range(seg):
            bm.faces.new((a[i], a[(i + 1) % seg], b[(i + 1) % seg], b[i]))
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
    bm.to_mesh(me)
    bm.free()
    ob = bpy.data.objects.new(name, me)
    for p in ob.data.polygons:
        p.use_smooth = True
    sol = ob.modifiers.new("wall", "SOLIDIFY")
    sol.thickness, sol.offset = FUS_WALL, -1
    return ob


def cylinder(name, r, length, loc, axis="X", verts=32):
    rot = {"X": (0, math.pi / 2, 0), "Y": (math.pi / 2, 0, 0), "Z": (0, 0, 0)}[axis]
    bpy.ops.mesh.primitive_cylinder_add(radius=r, depth=length, vertices=verts, location=loc, rotation=rot)
    o = bpy.context.object
    o.name = name
    for c in list(o.users_collection):
        c.objects.unlink(o)
    return o


# ------------------------------------------------------------------ build
def build():
    reset_scene()
    M = {
        k: material("LWPLA_" + k, v)
        for k, v in {"a": (0.85, 0.85, 0.82), "b": (0.95, 0.55, 0.15), "ctrl": (0.20, 0.45, 0.85)}.items()
    }
    M["motor"] = material("motor", (0.08, 0.08, 0.08), 0.3)
    M["prop"] = material("prop", (0.12, 0.12, 0.12), 0.4)
    M["carbon"] = material("carbon", (0.03, 0.03, 0.03), 0.25)

    def alt(i):
        return M["a"] if i % 2 == 0 else M["b"]

    # fuselage sections
    cf = coll("Fuselage (print)")
    for i, (a, b) in enumerate(zip(FUS_CUTS, FUS_CUTS[1:], strict=False)):
        link(lathe(f"FUS_{i + 1}", a, b), cf, alt(i))

    # wing segments + ailerons
    cw = coll("Wing (print)")
    tdih = math.tan(math.radians(DIHEDRAL))
    nseg = round(SPAN / 2 / WING_SEG)
    for side, t in ((1, "R"), (-1, "L")):
        for k in range(nseg):
            y0, y1 = k * WING_SEG, (k + 1) * WING_SEG
            st = [(side * y, WING_X_LE, CHORD, WING_Z + y * tdih, WING_INCIDENCE) for y in (y0, y1)]
            ail = k >= AILERON_FROM_SEG
            link(surface(f"WING_{t}{k + 1}", AF_WING, st, 0.0, HINGE_W - GAP if ail else 1.0), cw, alt(k))
            if ail:
                link(
                    surface(f"AILERON_{t}{k + 1 - AILERON_FROM_SEG}", AF_WING, st, HINGE_W + GAP, 1.0),
                    cw,
                    M["ctrl"],
                )

    # conventional tail
    ct = coll("Tail (print)")
    for side, t in ((1, "R"), (-1, "L")):
        st = [
            (0.0, STAB_X_LE, STAB_ROOT, 0.0, 0.0),
            (side * STAB_HALF, STAB_X_LE + (STAB_ROOT - STAB_TIP) * 0.6, STAB_TIP, 0.0, 0.0),
        ]
        link(surface(f"STAB_{t}", AF_TAIL, st, 0.0, HINGE_T - GAP), ct, M["a"])
        link(surface(f"ELEVATOR_{t}", AF_TAIL, st, HINGE_T + GAP, 1.0), ct, M["ctrl"])
    st = [
        (0.0, FIN_X_LE, FIN_ROOT, FIN_Z, 0.0),
        (FIN_H, FIN_X_LE + (FIN_ROOT - FIN_TIP) * 0.9, FIN_TIP, FIN_Z, 0.0),
    ]
    link(surface("FIN", AF_TAIL, st, 0.0, HINGE_T - GAP, vertical=True), ct, M["b"])
    link(surface("RUDDER", AF_TAIL, st, HINGE_T + GAP, 1.0, vertical=True), ct, M["ctrl"])

    # motor nacelles (printed) + motors and folding props (bought)
    cn = coll("Nacelles (print)")
    cp = coll("Propulsion (bought)")
    nac_len = 0.16
    for side, t in ((1, "R"), (-1, "L")):
        y = side * MOTOR_Y
        zc = WING_Z + MOTOR_Y * math.tan(math.radians(DIHEDRAL))
        x0 = WING_X_LE - 0.06  # motor mount face, ahead of the LE
        nac = cylinder(f"NACELLE_{t}", NACELLE_R, nac_len, (-(x0 + nac_len / 2), y, MOTOR_Z))
        link(nac, cn, M["b"])
        # fair the nacelle down onto the wing
        pyl = cylinder(
            f"NACELLE_{t}_fairing",
            0.012,
            0.10,
            (-(WING_X_LE + 0.03), y, (MOTOR_Z + zc) / 2),
            axis="X",
            verts=16,
        )
        pyl.scale = (max(1.0, (MOTOR_Z - zc) / 0.012 + 1.0), 1.0, 1.0)  # local X is world Z
        link(pyl, cn, M["b"])
        mot = cylinder(f"MOTOR_{t}_1000kv", MOTOR_D / 2, MOTOR_L, (-(x0 - MOTOR_L / 2), y, MOTOR_Z))
        link(mot, cp, M["motor"])
        hub = cylinder(f"SPINNER_{t}", 0.016, 0.03, (-(x0 - MOTOR_L - 0.015), y, MOTOR_Z))
        link(hub, cp, M["prop"])
        # folding prop blades, shown open
        for bl in (1, -1):
            blade = cylinder(
                f"PROP_{t}_{'a' if bl > 0 else 'b'}",
                0.5,
                1.0,
                (-(x0 - MOTOR_L - 0.012), y, MOTOR_Z + bl * PROP_D / 4),
                axis="Z",
            )
            blade.scale = (0.004, 0.018, PROP_D / 2 - 0.016)
            blade.rotation_euler = (math.radians(bl * 12), 0, 0)
            link(blade, cp, M["prop"])
        # translucent prop disc for clearance checks
        disc = cylinder(f"PROPDISC_{t}", PROP_D / 2, 0.001, (-(x0 - MOTOR_L - 0.012), y, MOTOR_Z), verts=48)
        dm = material("propdisc", (0.6, 0.6, 0.6))
        with contextlib.suppress(AttributeError, TypeError):
            dm.surface_render_method = "BLENDED"
        b = next(n for n in dm.node_tree.nodes if n.type == "BSDF_PRINCIPLED")
        b.inputs["Alpha"].default_value = 0.15
        dm.diffuse_color = (0.6, 0.6, 0.6, 0.15)
        link(disc, cp, dm)

    # carbon spars and couplers (bought)
    cs = coll("Spars (carbon, bought)")
    link(
        cylinder(
            "SPAR_main_10mm",
            0.005,
            1.20,
            (-(WING_X_LE + 0.25 * CHORD), 0, WING_Z + 0.004),
            axis="Y",
            verts=20,
        ),
        cs,
        M["carbon"],
    )
    link(
        cylinder(
            "SPAR_rear_6mm", 0.003, 0.80, (-(WING_X_LE + 0.60 * CHORD), 0, WING_Z + 0.002), axis="Y", verts=16
        ),
        cs,
        M["carbon"],
    )
    link(
        cylinder("SPAR_stab_6mm", 0.003, 0.40, (-(STAB_X_LE + 0.30 * STAB_ROOT), 0, 0.0), axis="Y", verts=16),
        cs,
        M["carbon"],
    )
    link(cylinder("BOOM_fuselage_8mm", 0.004, 0.70, (-0.70, 0, -0.025), axis="X", verts=16), cs, M["carbon"])


def report():
    """Print each printed part's bounding size and whether it fits the bed."""
    deps = bpy.context.evaluated_depsgraph_get()
    rows = []
    for c in bpy.data.collections:
        if "(print)" not in c.name:
            continue
        for o in c.objects:
            d = sorted(o.dimensions, reverse=True)
            vol = 0.0
            me = o.evaluated_get(deps).to_mesh()
            bm = bmesh.new()
            bm.from_mesh(me)
            vol = abs(bm.calc_volume(signed=True))
            bm.free()
            o.evaluated_get(deps).to_mesh_clear()
            rows.append((o.name, d, vol))
    for n, d, v in sorted(rows):
        fit = "ok" if d[0] <= PRINT_BED else "TOO LONG"
        print(
            f"{n:16s} {d[0] * 1000:6.0f} x {d[1] * 1000:4.0f} x {d[2] * 1000:4.0f} mm  "
            f"solid {v * 1e6:7.0f} cm3  {fit}"
        )


build()
report()
