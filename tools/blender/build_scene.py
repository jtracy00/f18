# Build the F/A-18 look-dev workspace in Blender from the procedural model plus the loft-sheet references.
# Usage: blender -b -P tools/blender/build_scene.py -- <blenderDir>
#   <blenderDir> holds f18.obj / f18_parts.json (tools/blender/export_obj.ts) and refs/ (tools/blender/prep_refs.py).
# Frame: X = s metres aft of the radome tip, Y = right, Z = up from the nose waterline. FS = X/0.0254 + 61.3.
# Blender's Front view (numpad 1) is the sheet's side view, Top (7) is the plan, Ctrl+Numpad 1... see README.
import bpy, bmesh, json, os, sys
from mathutils import Vector

argv = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else []
D = os.path.abspath(argv[0] if argv else "blender")
ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))

# ---------------------------------------------------------------- empty scene
bpy.ops.wm.read_factory_settings(use_empty=True)
scene = bpy.context.scene
scene.unit_settings.system = "METRIC"


def coll(name, parent=None):
    c = bpy.data.collections.new(name)
    (parent or scene.collection).children.link(c)
    return c


C_JET, C_REF, C_SEC = coll("F18 model"), coll("Loft sheet refs"), coll("Loft sections")

# ---------------------------------------------------------------- model
bpy.ops.wm.obj_import(filepath=os.path.join(D, "f18.obj"), forward_axis="Y", up_axis="Z")
parts = {p["name"]: p for p in json.load(open(os.path.join(D, "f18_parts.json")))}
imported = list(bpy.context.selected_objects)
for ob in imported:
    for c in ob.users_collection: c.objects.unlink(ob)
    C_JET.objects.link(ob)
    # put each movable part's origin on its hinge, geometry unchanged, so it can be rotated in place
    p = parts.get(ob.name)
    if p and ob.name != "airframe":
        piv = Vector(p["pivot"])
        ob.data.transform(__import__("mathutils").Matrix.Translation(-piv))
        ob.location = piv
        ob["hinge_axis"] = p["axis"]
bpy.context.view_layer.update()   # matrix_world is stale until the depsgraph runs
for ob in imported:   # parent chain (rudder on fin, wheels on legs...)
    p = parts.get(ob.name)
    if p and p["parent"] and p["parent"] in bpy.data.objects:
        par = bpy.data.objects[p["parent"]]
        ob.parent = par; ob.matrix_parent_inverse = par.matrix_world.inverted()

# paint gets a neutral grey with some gloss so curvature reads in renders
for m in bpy.data.materials:
    if not m.use_nodes: continue
    b = m.node_tree.nodes.get("Principled BSDF")
    if b is None: continue
    b.inputs["Roughness"].default_value = 0.35
    if m.name == "glass":
        b.inputs["Alpha"].default_value = 0.25
        try: m.surface_render_method = "BLENDED"
        except Exception: pass

# ---------------------------------------------------------------- reference planes
# Planes sit between each ortho camera and the jet, so the sheet's ink draws over the model (hidden from selection).
refs = json.load(open(os.path.join(D, "refs", "refs.json")))
PX = refs["px_m"]


def ref_plane(name, img_file, corners):
    """corners: world positions of the image's top-left, top-right, bottom-right, bottom-left"""
    me = bpy.data.meshes.new(name)
    me.from_pydata([Vector(c) for c in corners], [], [(3, 2, 1, 0)])
    uv = me.uv_layers.new()
    for li, (u, v) in zip(range(4), [(0, 0), (1, 0), (1, 1), (0, 1)]):
        pass
    loops = me.polygons[0].loop_indices
    for li, vi in zip(loops, me.polygons[0].vertices):
        uv.data[li].uv = [(0, 1), (1, 1), (1, 0), (0, 0)][vi]
    ob = bpy.data.objects.new(name, me)
    C_REF.objects.link(ob)
    mat = bpy.data.materials.new(name)
    mat.use_nodes = True
    nt = mat.node_tree; nt.nodes.clear()
    tex = nt.nodes.new("ShaderNodeTexImage"); tex.image = bpy.data.images.load(os.path.join(D, "refs", img_file))
    tex.interpolation = "Cubic"
    mix = nt.nodes.new("ShaderNodeMixShader"); tr = nt.nodes.new("ShaderNodeBsdfTransparent")
    em = nt.nodes.new("ShaderNodeEmission"); em.inputs["Color"].default_value = (0.9, 0.1, 0.05, 1)
    out = nt.nodes.new("ShaderNodeOutputMaterial")
    nt.links.new(tex.outputs["Alpha"], mix.inputs[0])
    nt.links.new(tr.outputs[0], mix.inputs[1]); nt.links.new(em.outputs[0], mix.inputs[2])
    nt.links.new(mix.outputs[0], out.inputs["Surface"])
    try: mat.surface_render_method = "BLENDED"
    except Exception: pass
    ob.data.materials.append(mat)
    ob.hide_select = True
    return ob


r = refs["side"]; W, H = r["w"] * PX, r["h"] * PX; u0, z0 = r["u0"], r["v0"]
ref_plane("ref_side", r["file"], [(u0, -9, z0), (u0 + W, -9, z0), (u0 + W, -9, z0 - H), (u0, -9, z0 - H)])
r = refs["plan"]; W, H = r["w"] * PX, r["h"] * PX; u0, y0 = r["u0"], r["v0"]
ref_plane("ref_plan", r["file"], [(u0, y0, 5), (u0 + W, y0, 5), (u0 + W, y0 - H, 5), (u0, y0 - H, 5)])
r = refs["front"]; W, H = r["w"] * PX, r["h"] * PX; y0, z0 = r["u0"], r["v0"]
ref_plane("ref_front", r["file"], [(-3, y0, z0), (-3, y0 - W, z0), (-3, y0 - W, z0 - H), (-3, y0, z0 - H)])

# ---------------------------------------------------------------- loft sections as curves (both halves)
secs = json.load(open(os.path.join(ROOT, "tools", "refs", "loft_sections.json")))["sections"]
smat = bpy.data.materials.new("loft_section"); smat.use_nodes = True
smat.node_tree.nodes["Principled BSDF"].inputs["Base Color"].default_value = (1, 0.05, 0.02, 1)
smat.node_tree.nodes["Principled BSDF"].inputs["Emission Color"].default_value = (1, 0.05, 0.02, 1)
smat.node_tree.nodes["Principled BSDF"].inputs["Emission Strength"].default_value = 2
for sec in secs:
    cu = bpy.data.curves.new(f"FS{sec['FS']:.1f}", "CURVE"); cu.dimensions = "3D"
    cu.bevel_depth = 0.004
    for sign in (1, -1):
        sp = cu.splines.new("POLY"); pts = sec["yz"]
        sp.points.add(len(pts) - 1)
        for p, (y, z) in zip(sp.points, pts): p.co = (sec["s"], sign * y, z, 1)
        sp.use_cyclic_u = True
    ob = bpy.data.objects.new(cu.name, cu); ob.data.materials.append(smat)
    ob["FS"] = sec["FS"]; ob["s"] = sec["s"]
    C_SEC.objects.link(ob)

# ---------------------------------------------------------------- cameras + light
def ortho_cam(name, loc, rot, scale):
    cam = bpy.data.cameras.new(name); cam.type = "ORTHO"; cam.ortho_scale = scale; cam.clip_end = 200
    ob = bpy.data.objects.new(name, cam); scene.collection.objects.link(ob)
    ob.location = loc; ob.rotation_euler = rot
    return ob

import math
ortho_cam("cam_side", (8.4, -40, 0.6), (math.radians(90), 0, 0), 18.5)          # looking +Y, nose left
ortho_cam("cam_top", (8.4, 0, 40), (0, 0, 0), 18.5)                              # looking down, nose left
ortho_cam("cam_front", (-40, 0, 0.6), (math.radians(90), 0, math.radians(-90)), 13.5)  # looking aft
persp = bpy.data.cameras.new("cam_3q"); persp.lens = 50
ob = bpy.data.objects.new("cam_3q", persp); scene.collection.objects.link(ob)
ob.location = (-9, -14, 7); ob.rotation_euler = (math.radians(68), 0, math.radians(-38))
scene.camera = bpy.data.objects["cam_side"]

sun = bpy.data.lights.new("sun", "SUN"); sun.energy = 3.5
ob = bpy.data.objects.new("sun", sun); scene.collection.objects.link(ob); ob.rotation_euler = (math.radians(40), math.radians(15), math.radians(-30))
world = bpy.data.worlds.new("world"); scene.world = world; world.use_nodes = True
world.node_tree.nodes["Background"].inputs["Color"].default_value = (0.8, 0.82, 0.85, 1)
world.node_tree.nodes["Background"].inputs["Strength"].default_value = 0.6

scene.render.resolution_x, scene.render.resolution_y = 2400, 900
scene.render.film_transparent = False

# viewport: matcap solid with cavity reads the surface best for fairing work
for scr in bpy.data.screens:
    for area in scr.areas:
        if area.type == "VIEW_3D":
            sh = area.spaces[0].shading
            sh.type = "SOLID"; sh.light = "MATCAP"; sh.show_cavity = True
            area.spaces[0].clip_end = 500

bpy.ops.wm.save_as_mainfile(filepath=os.path.join(D, "f18_workspace.blend"))
print("saved", os.path.join(D, "f18_workspace.blend"))
