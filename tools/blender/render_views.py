# Render the workspace's comparison views (model vs loft-sheet ink in red) to <blenderDir>/renders/.
# Usage: blender -b <blenderDir>/f18_workspace.blend -P tools/blender/render_views.py -- [cam ...]
import bpy, os, sys
argv = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else []
scene = bpy.context.scene
out = os.path.join(os.path.dirname(bpy.data.filepath), "renders"); os.makedirs(out, exist_ok=True)
scene.render.engine = "BLENDER_EEVEE"
sizes = {"cam_side": (2400, 900), "cam_top": (2400, 1800), "cam_front": (2000, 1000), "cam_3q": (1800, 1100)}
secs = bpy.data.collections["Loft sections"]
for name in argv or list(sizes):
    cam = bpy.data.objects[name]
    scene.camera = cam
    scene.render.resolution_x, scene.render.resolution_y = sizes.get(name, (1600, 1000))
    secs.hide_render = name != "cam_3q"          # sections clutter the orthographic overlays
    scene.render.filepath = os.path.join(out, name.replace("cam_", "") + ".png")
    bpy.ops.render.render(write_still=True)
    print("wrote", scene.render.filepath)
