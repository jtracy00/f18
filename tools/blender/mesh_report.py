# Mesh-health report on the workspace model, from Blender's own topology tools.
# Usage: blender -b blender/f18_workspace.blend -P tools/blender/mesh_report.py [-- --json out.json]
# Per object: shells, open (boundary) edges, non-manifold edges (>2 faces), degenerate faces, faces whose winding
# disagrees with the exported normals, self-intersecting face pairs; then pairs of parts that interpenetrate.
import bpy, bmesh, json, sys
from mathutils.bvhtree import BVHTree

argv = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else []
objs = sorted([o for o in bpy.data.collections["F18 model"].objects if o.type == "MESH"], key=lambda o: o.name)
dg = bpy.context.evaluated_depsgraph_get()
rep, trees = {}, {}


def bm_world(ob, weld=True):
    bm = bmesh.new(); bm.from_mesh(ob.data); bm.transform(ob.matrix_world)
    if weld:   # exported verts are split at hard edges/UV seams: weld coincident ones to see true topology
        bmesh.ops.remove_doubles(bm, verts=bm.verts, dist=1e-5)
    bm.faces.ensure_lookup_table()
    return bm


for ob in objs:
    me = ob.data
    raw = bm_world(ob, weld=False)
    # winding vs exported normal: the face normal should agree with the mean of its corner normals
    me_normals = me.corner_normals if hasattr(me, "corner_normals") else None
    flipped = []
    if me_normals is not None:
        for poly in me.polygons:
            n = sum((me_normals[li].vector for li in poly.loop_indices), poly.normal * 0)
            if n.length > 1e-6 and poly.normal.dot(n.normalized()) < -0.2:
                flipped.append(poly.index)
    raw.free()
    bm = bm_world(ob)
    boundary = [e for e in bm.edges if len(e.link_faces) == 1]
    nonman = [e for e in bm.edges if len(e.link_faces) > 2]
    degen = [f for f in bm.faces if f.calc_area() < 1e-8]
    # shells
    seen, shells = set(), 0
    for f in bm.faces:
        if f.index in seen: continue
        shells += 1; stack = [f]; seen.add(f.index)
        while stack:
            g = stack.pop()
            for e in g.edges:
                for h in e.link_faces:
                    if h.index not in seen: seen.add(h.index); stack.append(h)
    tree = BVHTree.FromBMesh(bm, epsilon=0.0)
    trees[ob.name] = (tree, bm)
    # self-intersection, ignoring face pairs that share a vertex
    selfx = 0
    for a, b in tree.overlap(tree):
        if a >= b: continue
        fa, fb = bm.faces[a], bm.faces[b]
        if set(v.index for v in fa.verts) & set(v.index for v in fb.verts): continue
        selfx += 1
    centre = lambda es: [round(sum(v.co[i] for e in es for v in e.verts) / (2 * len(es)), 2) for i in range(3)] if es else None
    rep[ob.name] = {"faces": len(bm.faces), "shells": shells, "open_edges": len(boundary), "open_at": centre(boundary),
                    "nonmanifold": len(nonman), "nonmanifold_at": centre(nonman), "degenerate": len(degen),
                    "flipped": len(flipped), "self_x": selfx}

# interpenetration between parts (parent/child pairs included: hinge gaps are expected to be clear)
pairs = []
names = list(trees)
for i, a in enumerate(names):
    for b in names[i + 1:]:
        ov = trees[a][0].overlap(trees[b][0])
        if ov:
            bma = trees[a][1]
            c = [round(sum(v.co[k] for (fa, _) in ov[:200] for v in bma.faces[fa].verts) /
                       sum(len(bma.faces[fa].verts) for (fa, _) in ov[:200]), 2) for k in range(3)]
            pairs.append({"a": a, "b": b, "tri_pairs": len(ov), "near": c})
pairs.sort(key=lambda p: -p["tri_pairs"])

print("\n%-14s %6s %6s %7s %7s %6s %6s %7s" % ("object", "faces", "shells", "open_e", "nonman", "degen", "flip", "self_x"))
for k, r in rep.items():
    print("%-14s %6d %6d %7d %7d %6d %6d %7d  %s" % (k, r["faces"], r["shells"], r["open_edges"], r["nonmanifold"],
          r["degenerate"], r["flipped"], r["self_x"], ("open@" + str(r["open_at"])) if r["open_edges"] else ""))
print("\ninterpenetrating parts (triangle pairs, approx location s,y,z):")
for p in pairs: print("  %-14s x %-14s %6d  near %s" % (p["a"], p["b"], p["tri_pairs"], p["near"]))
if "--json" in argv:
    json.dump({"objects": rep, "pairs": pairs}, open(argv[argv.index("--json") + 1], "w"), indent=1)
