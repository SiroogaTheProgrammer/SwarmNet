"""Load the latest build of a design (cad/<code>/out/rev-NNN) or the balance minis into
Blender. Run inside Blender:
    blender --python cad/load_parts.py -- STX        (TWX by default; "minis" for the minis)
or from the Python console / MCP: exec(open(p).read(), {"__file__": p, "CODE": "STX"}).

Collections (prefixed with the code):
- <CODE>_parts: printed parts, see-through (LW-PLA off-white, PETG orange).
- <CODE>_bought: carbon (black), servos (blue), motors (grey), props (dark grey).
- <CODE>_holes: every hole, slot and pocket, coloured by purpose (features/legend.json).
- <CODE>_legend: what each hole colour means, as text beside the plane.
Hide a collection in the outliner to see the parts plain. Minis load solid, side by side.
"""

import glob
import json
import os
import sys

import bpy

CAD = (
    os.path.dirname(os.path.abspath(__file__))
    if "__file__" in globals()
    else os.path.join(os.getcwd(), "cad")
)
_args = sys.argv[sys.argv.index("--") + 1 :] if "--" in sys.argv else []
CODE = globals().get("CODE") or (_args[0] if _args else "TWX")
MINIS = CODE.lower() == "minis"
if MINIS:
    CODE, REV = "MINIS", os.path.join(CAD, "minis", "out")
else:
    CODE = CODE.upper()
    REV = sorted(glob.glob(os.path.join(CAD, CODE.lower(), "out", "rev-*")))[-1]
PART_ALPHA = 0.35  # printed parts are see-through so the holes inside show

COLOURS = {
    "lwpla": (0.86, 0.84, 0.78),
    "petg": (0.95, 0.45, 0.1),
    "carbon": (0.05, 0.05, 0.05),
    "metal": (0.55, 0.57, 0.6),
    "servo": (0.1, 0.25, 0.7),
    "prop": (0.12, 0.12, 0.12),
    "pla": (0.2, 0.45, 0.8),
}


def material(name, rgb, alpha=1.0):
    m = bpy.data.materials.get("cad_" + name) or bpy.data.materials.new("cad_" + name)
    m.use_nodes = True
    bsdf = next(n for n in m.node_tree.nodes if n.type == "BSDF_PRINCIPLED")
    bsdf.inputs["Base Color"].default_value = (*rgb, 1)
    bsdf.inputs["Roughness"].default_value = 0.5
    bsdf.inputs["Alpha"].default_value = alpha
    if alpha < 1 and hasattr(m, "surface_render_method"):
        m.surface_render_method = "BLENDED"
    elif alpha < 1 and hasattr(m, "blend_method"):
        m.blend_method = "BLEND"
    m.diffuse_color = (*rgb, alpha)  # solid viewport
    return m


def kind(name, folder):
    if folder == "print":
        return "petg" if name.startswith(("HORN", "MOTOR_MOUNT")) else "lwpla"
    if "SERVO" in name:
        return "servo"
    if "MOTOR" in name:
        return "metal"
    if "PROP" in name:
        return "prop"
    return "carbon"


def collection(name):
    coll = bpy.data.collections.get(name)
    if coll:
        for ob in list(coll.objects):
            bpy.data.objects.remove(ob, do_unlink=True)
    else:
        coll = bpy.data.collections.new(name)
        bpy.context.scene.collection.children.link(coll)
    return coll


def load(path, coll, name, mat):
    bpy.ops.wm.stl_import(filepath=path, global_scale=0.001)
    ob = bpy.context.selected_objects[0]
    ob.name = name
    for c in ob.users_collection:
        c.objects.unlink(ob)
    coll.objects.link(ob)
    ob.data.materials.clear()
    ob.data.materials.append(mat)
    return ob


def load_minis():
    minis = collection("MINIS")
    for i, path in enumerate(sorted(glob.glob(os.path.join(REV, "*_mini.stl")))):
        ob = load(path, minis, os.path.splitext(os.path.basename(path))[0], material("pla", COLOURS["pla"]))
        ob.location.x, ob.location.y = 0.35, -0.25 + 0.3 * i  # ahead of the nose, side by side, true size
    print(f"loaded {len(minis.objects)} minis from {REV}")


def load_design():
    parts, bought = collection(CODE + "_parts"), collection(CODE + "_bought")
    holes, legend_c = collection(CODE + "_holes"), collection(CODE + "_legend")
    for folder, coll in (("print", parts), ("ref", bought)):
        for path in sorted(glob.glob(os.path.join(REV, folder, "*.stl"))):
            name = os.path.splitext(os.path.basename(path))[0]
            k = kind(name, folder)
            alpha = PART_ALPHA if folder == "print" else 1.0
            load(path, coll, name, material(k + ("_glass" if alpha < 1 else ""), COLOURS[k], alpha))

    legend_path = os.path.join(REV, "features", "legend.json")
    legend = {}
    if os.path.exists(legend_path):
        with open(legend_path) as fh:
            legend = json.load(fh)
    for i, (purpose, info) in enumerate(legend.items()):
        path = os.path.join(REV, "features", purpose + ".stl")
        if os.path.exists(path):
            load(path, holes, "HOLES_" + purpose, material("hole_" + purpose, tuple(info["rgb"])))
        # legend text ahead of the nose, readable from above (nose points to +X)
        bpy.ops.object.text_add(location=(0.12, 0.75 - 0.07 * i, 0.0))
        t = bpy.context.object
        t.name = "LEGEND_" + purpose
        t.data.body = info["label"]
        t.data.size = 0.045
        for c in t.users_collection:
            c.objects.unlink(t)
        legend_c.objects.link(t)
        t.data.materials.append(material("hole_" + purpose, tuple(info["rgb"])))

    # Material preview shows the see-through parts; solid mode ignores the alpha.
    for window in bpy.context.window_manager.windows:
        for area in window.screen.areas:
            if area.type == "VIEW_3D":
                area.spaces.active.shading.type = "MATERIAL"
    print(
        f"loaded {len(parts.objects)} printed, {len(bought.objects)} bought, "
        f"{len(holes.objects)} hole groups from {REV}"
    )


load_minis() if MINIS else load_design()
