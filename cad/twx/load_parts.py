"""Load the latest cad/twx/out/rev-NNN build into Blender. Run inside Blender:
    blender --python cad/twx/load_parts.py            (or exec() it from the Python console)

Collections:
- TWX_parts: printed parts, see-through (LW-PLA off-white, PETG orange).
- TWX_bought: carbon (black), servos (blue), motors (grey), props (dark grey).
- TWX_holes: every hole, slot and pocket, coloured by purpose (features/legend.json).
- TWX_legend: what each hole colour means, as text beside the plane.
Hide a collection in the outliner to see the parts plain.
"""

import glob
import json
import os

import bpy

HERE = (
    os.path.dirname(os.path.abspath(__file__))
    if "__file__" in globals()
    else os.path.join(os.getcwd(), "cad", "twx")
)
REV = sorted(glob.glob(os.path.join(HERE, "out", "rev-*")))[-1]
PART_ALPHA = 0.35  # printed parts are see-through so the holes inside show

COLOURS = {
    "lwpla": (0.86, 0.84, 0.78),
    "petg": (0.95, 0.45, 0.1),
    "carbon": (0.05, 0.05, 0.05),
    "metal": (0.55, 0.57, 0.6),
    "servo": (0.1, 0.25, 0.7),
    "prop": (0.12, 0.12, 0.12),
}


def material(name, rgb, alpha=1.0):
    m = bpy.data.materials.get("twx_" + name) or bpy.data.materials.new("twx_" + name)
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


parts, bought = collection("TWX_parts"), collection("TWX_bought")
holes, legend_c = collection("TWX_holes"), collection("TWX_legend")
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
