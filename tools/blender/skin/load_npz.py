# Load a skin .npz (V, sizes, loops) as a smooth-shaded mesh object and save a .blend.
# Usage: blender -b -P tools/blender/skin/load_npz.py -- <in.npz> <out.blend> [name=fuselage]
import bpy, sys
import numpy as np
a = sys.argv[sys.argv.index("--") + 1:]
src, out, name = a[0], a[1], (a[2] if len(a) > 2 else "fuselage")
bpy.ops.wm.read_factory_settings(use_empty=True)
d = np.load(src)
V, sizes, loops = d["V"].astype(np.float32), d["sizes"].astype(np.int32), d["loops"].astype(np.int32)
me = bpy.data.meshes.new(name)
me.vertices.add(len(V)); me.vertices.foreach_set("co", V.ravel())
me.loops.add(len(loops)); me.loops.foreach_set("vertex_index", loops)
me.polygons.add(len(sizes))
me.polygons.foreach_set("loop_start", np.concatenate([[0], np.cumsum(sizes)[:-1]]).astype(np.int32))
me.polygons.foreach_set("use_smooth", np.ones(len(sizes), bool))
me.update(); me.validate()
ob = bpy.data.objects.new(name, me); bpy.context.scene.collection.objects.link(ob)
bpy.ops.wm.save_as_mainfile(filepath=out)
