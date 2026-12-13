# Export the open .blend (the master) to a .jet for the sim (format: src/aircraft/jetfile.ts).
# Usage: blender -b blender/f18_master.blend -P tools/blender/export_jet.py -- [out.jet]   (default public/aircraft/f18.jet)
# Every mesh object with a "part" property is written in its world-space rest pose: leave hinged parts unrotated.
import bpy, sys, os, time
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import jetio

args = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else []
root = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
out = args[0] if args else os.path.join(root, "public", "aircraft", "f18.jet")
os.makedirs(os.path.dirname(out), exist_ok=True)
for ob in bpy.data.objects:
    if ob.type == "MESH" and "part" in ob and any(abs(r) > 1e-6 for r in ob.rotation_euler):
        print("WARNING: %s is rotated (%s): exported as posed" % (ob.name, tuple(ob.rotation_euler)))
nv, nt = jetio.export_jet(out, extra={"built": time.strftime("%Y-%m-%d %H:%M"), "blend": os.path.basename(bpy.data.filepath)})
print("%s: %d verts, %d tris" % (out, nv, nt))
