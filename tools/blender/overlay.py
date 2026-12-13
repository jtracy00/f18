# Validate a jet .blend against the MDC LS 74-0171 loft sheet views: orthographic renders at exactly the sheet's
# scale and extent, with the sheet's ink drawn over them in red, plus zoomed crops of named regions.
# Usage: blender -b file.blend -P tools/blender/overlay.py -- <outPrefix>
# Out: <prefix>_{front,side,plan}.png (full view) and <prefix>_zoom_<region>.png. Gear, doors and stores are
# hidden (the sheet is the clean airframe). Read the red lines against the grey shape: any grey outside the red,
# or red with no grey edge under it, is a placement / shape error.
import bpy, sys, os, json
import numpy as np

pre = sys.argv[sys.argv.index("--") + 1]
ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
R = json.load(open(os.path.join(ROOT, "blender/refs/refs.json"))); PX = R["px_m"]
HIDE = ("Door", "Leg", "Oleo", "Wheel", "Brace", "Jack", "launchBar", "hook", "probe")
sc = bpy.context.scene
for ob in bpy.data.objects:
    if ob.type == "MESH" and any(k in ob.name for k in HIDE): ob.hide_render = True
    if ob.type == "MESH" and ob.name.startswith("ref_"): ob.hide_render = True
sc.render.engine = "BLENDER_WORKBENCH"
sh = sc.display.shading; sh.light = "STUDIO"; sh.color_type = "SINGLE"; sh.single_color = (0.75, 0.75, 0.75)
sh.show_cavity = False; sh.show_object_outline = False
sc.render.film_transparent = True
cam = bpy.data.cameras.new("ovl"); cam.type = "ORTHO"; cam.clip_end = 500
co = bpy.data.objects.new("ovl", cam); sc.collection.objects.link(co); sc.camera = co

# view: (camera rotation, image->world: centre of the image and its extent)
#   side : looking +Y, image u -> +X (s), v -> -Z     (u0 = s at column 0, v0 = z at row 0)
#   plan : looking -Z, image u -> +X, v -> -Y? (plan rows go +y downward from the centreline at v0)
#   front: looking +X (aft), image u -> -Y, v -> -Z
import math
from mathutils import Vector, Euler
VIEWS = {
    "side": dict(rot=(math.radians(90), 0, 0), loc=lambda cu, cv: (cu, -60, cv)),
    "plan": dict(rot=(0, 0, 0), loc=lambda cu, cv: (cu, cv, 60)),
    "front": dict(rot=(math.radians(90), 0, math.radians(-90)), loc=lambda cu, cv: (-60, cu, cv)),
}
def load(path):
    im = bpy.data.images.load(path); w, h = im.size
    a = np.array(im.pixels[:], np.float32).reshape(h, w, 4)[::-1]; bpy.data.images.remove(im); return a


def save(a, path):
    h, w = a.shape[:2]
    im = bpy.data.images.new("o", w, h, alpha=True)
    rgba = np.ones((h, w, 4), np.float32); rgba[:, :, :a.shape[2]] = a[:, :, :4] if a.shape[2] >= 4 else a
    im.pixels.foreach_set(rgba[::-1].ravel()); im.filepath_raw = path; im.file_format = "PNG"; im.save(); bpy.data.images.remove(im)


out = {}
for name, v in VIEWS.items():
    r = R[name]; W, Hh = r["w"] * PX, r["h"] * PX
    if name == "side": cu, cv = r["u0"] + W / 2, r["v0"] - Hh / 2
    elif name == "plan": cu, cv = r["u0"] + W / 2, r["v0"] - Hh / 2       # plan v0 is y at row 0 (y decreasing down)
    else: cu, cv = r["u0"] - W / 2, r["v0"] - Hh / 2                     # front: column 0 is +y
    cam.ortho_scale = max(W, Hh)
    co.rotation_euler = Euler(v["rot"]); co.location = v["loc"](cu, cv)
    sc.render.resolution_x, sc.render.resolution_y = r["w"], r["h"]
    f = f"{pre}_{name}_raw.png"; sc.render.filepath = f; bpy.ops.render.render(write_still=True)
    base = load(f); al = base[:, :, 3:4]
    o = base[:, :, :3] * al + (1 - al)                                   # over white
    ref = load(os.path.join(ROOT, "blender/refs", r["file"]))
    ink = ref[:, :, 3] > 0.25
    o[ink] = (0.86, 0.08, 0.08)
    save(o, f"{pre}_{name}.png"); os.remove(f); out[name] = o
    np.save(f"{pre}_{name}_sil.npy", base[:, :, 3] > 0.5)          # for overlay_stats.py

# zoomed regions (model metres): view, (u range, v range) in the view's own axes
def crop(name, u, w):
    r = R[name]; o = out[name]
    if name == "front": j0, j1 = int((r["u0"] - u[1]) / PX), int((r["u0"] - u[0]) / PX)
    else: j0, j1 = int((u[0] - r["u0"]) / PX), int((u[1] - r["u0"]) / PX)
    i0, i1 = int((r["v0"] - w[1]) / PX), int((r["v0"] - w[0]) / PX)
    c = o[max(i0, 0):i1, max(j0, 0):j1]
    return np.repeat(np.repeat(c, 3, 0), 3, 1)
save(crop("front", (-1.6, 1.6), (-0.9, 1.0)), f"{pre}_zoom_front_intakes.png")
save(crop("side", (7.6, 11.2), (-0.9, 1.2)), f"{pre}_zoom_side_intake.png")
save(crop("plan", (7.6, 11.2), (-1.8, 0.2)), f"{pre}_zoom_plan_intake.png")
print("overlay written:", pre)
