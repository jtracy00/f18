# Stage 1 of the fuselage skin rebuild: one closed, non-overlapping body from the procedural shells.
# Usage: blender -b -P tools/blender/skin/voxel.py -- <rest.obj> <voxel_m> <out.npz>
# Takes the fuselage loft (nose to s 16.2) and the nacelle/intake tubes (lip, duct, engine face) from the
# "airframe" object, welds them, caps their open ends (aft rings, cockpit opening) and voxel-remeshes the union.
# The union replaces two skins that cross each other (and crease where they cross) with a single surface.
import bpy, bmesh, sys, time, collections
import numpy as np

src, vox, out = sys.argv[sys.argv.index("--") + 1:][:3]
vox = float(vox)
bpy.ops.wm.read_factory_settings(use_empty=True)
bpy.ops.wm.obj_import(filepath=src, forward_axis="Y", up_axis="Z")
air = bpy.data.objects["airframe"]
mats = [m.name for m in air.data.materials]
bm = bmesh.new(); bm.from_mesh(air.data)
bmesh.ops.remove_doubles(bm, verts=bm.verts, dist=1e-5)
bm.faces.ensure_lookup_table()

seen, shells = set(), []
for f in bm.faces:
    if f in seen: continue
    st, fs = [f], []; seen.add(f)
    while st:
        g = st.pop(); fs.append(g)
        for e in g.edges:
            for h in e.link_faces:
                if h not in seen: seen.add(h); st.append(h)
    shells.append(fs)
def minx(fs): return min(v.co.x for g in fs for v in g.verts)
def has(fs, m): return any(mats[g.material_index] == m for g in fs)
loft = max((s for s in shells if minx(s) < 0.01), key=len)
nac = max((s for s in shells if has(s, "intake")), key=len)
keep = set(loft) | set(nac)
bmesh.ops.delete(bm, geom=[f for f in bm.faces if f not in keep], context="FACES")
bmesh.ops.delete(bm, geom=[v for v in bm.verts if not v.link_faces], context="VERTS")
bnd = [e for e in bm.edges if e.is_boundary]
bmesh.ops.holes_fill(bm, edges=bnd, sides=0)
print("shells: loft %d faces, nacelles %d faces; capped %d boundary edges" % (len(loft), len(nac), len(bnd)))

me = bpy.data.meshes.new("body"); bm.to_mesh(me)
for o in list(bpy.data.objects): bpy.data.objects.remove(o)
ob = bpy.data.objects.new("body", me); bpy.context.scene.collection.objects.link(ob)
bpy.context.view_layer.objects.active = ob; ob.select_set(True)
me.remesh_voxel_size = vox; me.remesh_voxel_adaptivity = 0
t = time.time(); bpy.ops.object.voxel_remesh()
print("voxel %.1f mm: %d verts, %d faces (%.1f s)" % (vox * 1e3, len(me.vertices), len(me.polygons), time.time() - t))
V = np.empty(len(me.vertices) * 3, np.float32); me.vertices.foreach_get("co", V)
sizes = np.empty(len(me.polygons), np.int32); me.polygons.foreach_get("loop_total", sizes)
loops = np.empty(len(me.loops), np.int32); me.loops.foreach_get("vertex_index", loops)
np.savez(out, V=V.reshape(-1, 3), sizes=sizes, loops=loops)
