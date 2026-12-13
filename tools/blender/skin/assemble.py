# Assemble a jet .blend: the procedural parts (rest pose) with the airframe's fuselage shells replaced by a
# rebuilt skin.
# Usage: blender -b -P tools/blender/skin/assemble.py -- <rest.obj> <skin.npz> <out.blend>
# Dropped from "airframe": the fuselage loft, the nacelle/intake tubes and the old splitter box (all now in the
# skin). Everything else (wings, fins, canopy, gear, stores...) is kept as separate objects.
import bpy, bmesh, sys
import numpy as np

src, skin, out = sys.argv[sys.argv.index("--") + 1:][:3]
bpy.ops.wm.read_factory_settings(use_empty=True)
bpy.ops.wm.obj_import(filepath=src, forward_axis="Y", up_axis="Z")
air = bpy.data.objects["airframe"]
mats = [m.name for m in air.data.materials]
bm = bmesh.new(); bm.from_mesh(air.data)
weld = bm.copy(); bmesh.ops.remove_doubles(weld, verts=weld.verts, dist=1e-5)
# shells on the welded copy, mapped back to the original faces through their centres
weld.faces.ensure_lookup_table()
seen, drop_centres = set(), []
for f in weld.faces:
    if f in seen: continue
    st, fs = [f], []; seen.add(f)
    while st:
        g = st.pop(); fs.append(g)
        for e in g.edges:
            for h in e.link_faces:
                if h not in seen: seen.add(h); st.append(h)
    xs = [v.co.x for g in fs for v in g.verts]; yy = [abs(v.co.y) for g in fs for v in g.verts]
    is_loft = min(xs) < 0.01 and len(fs) > 20000
    is_nac = any(mats[g.material_index] == "intake" for g in fs) and len(fs) > 20000
    is_split = 8.0 < min(xs) and max(xs) < 8.9 and 0.64 < min(yy) and max(yy) < 0.69 and len(fs) < 40
    if is_loft or is_nac or is_split:
        drop_centres += [tuple(round(c, 5) for c in g.calc_center_median()) for g in fs]
drop = set(drop_centres)
bm.faces.ensure_lookup_table()
dead = [f for f in bm.faces if tuple(round(c, 5) for c in f.calc_center_median()) in drop]
bmesh.ops.delete(bm, geom=dead, context="FACES")
bmesh.ops.delete(bm, geom=[v for v in bm.verts if not v.link_faces], context="VERTS")
bm.to_mesh(air.data)
print("airframe: dropped %d faces (loft, nacelles, splitter), %d left" % (len(dead), len(air.data.polygons)))

d = np.load(skin)
V, sizes, loops = d["V"].astype(np.float32), d["sizes"].astype(np.int32), d["loops"].astype(np.int32)
me = bpy.data.meshes.new("fuselage")
me.vertices.add(len(V)); me.vertices.foreach_set("co", V.ravel())
me.loops.add(len(loops)); me.loops.foreach_set("vertex_index", loops)
me.polygons.add(len(sizes))
me.polygons.foreach_set("loop_start", np.concatenate([[0], np.cumsum(sizes)[:-1]]).astype(np.int32))
me.polygons.foreach_set("use_smooth", np.ones(len(sizes), bool))
me.update(); me.validate()
me.materials.append(bpy.data.materials["paint"])
ob = bpy.data.objects.new("fuselage", me)
air.users_collection[0].objects.link(ob)
ob["part"] = "airframe"
bpy.ops.wm.save_as_mainfile(filepath=out)
