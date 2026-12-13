# Build the Blender master (blender/f18_master.blend) from the procedural jet and the rebuilt fuselage skin.
# Usage: blender -b -P tools/blender/skin/master.py -- <procedural.jet> <skin_faired.npz> <comp.npz> <out.blend> [target_tris=160000]
#
#  1. import the procedural jet with every sim attribute (jetio.import_jet: one object per part)
#  2. drop the fuselage loft, the nacelle/intake tubes and the old splitter box from "airframe"
#  3. the faired skin (composite.py + fair.py): cockpit opening re-cut with the geometry.ts rule (header "pit"),
#     OpenVDB adaptive re-mesh (manifold), custom normals transferred from the dense skin (keeps its zebra-checked smoothness)
#  4. material / UV / uvk from the old shells by nearest surface point; the duct walls (comp.npz D hollow) get
#     the intake material and the engine face dark
#  5. object "fuselage" (part 0, parented to airframe) -> saved
import bpy, bmesh, sys, os, json, time, mathutils
import numpy as np
from mathutils.bvhtree import BVHTree
from mathutils import Vector
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
import jetio
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import bays as baysmod

args = sys.argv[sys.argv.index("--") + 1:]
src, skin, comp, out = args[:4]
target = int(args[4]) if len(args) > 4 else 160000
FACE = 10.75                                      # engine face (composite.py)
LIP_TOP, LIP_LOW, LIP_DS = 8.92, -0.50, 0.13      # intake face plane, raked at the foot (composite.py)
LIP_CUT = 0.006                                   # paint / intake boundary: just behind the lip's rounded corner


def s_lip(z):
    return LIP_TOP + LIP_DS * np.clip((z + 0.30) / (LIP_LOW + 0.30), 0, 1) ** 2


def in_inlet(p):
    return 0.25 < abs(p[1]) < 1.35 and -0.85 < p[2] < 0.5 and 8.2 < p[0] < FACE + 0.1
t0 = time.time()
bpy.ops.wm.read_factory_settings(use_empty=True)
coll = bpy.data.collections.new("F18 master"); bpy.context.scene.collection.children.link(coll)
h, objs = jetio.import_jet(src, coll)
air = objs[0]
MAT = h["mat"]

# ---------------------------------------------------------------- 2. old fuselage shells out of the airframe
bm = bmesh.new(); bm.from_mesh(air.data)
weld = bm.copy(); bmesh.ops.remove_doubles(weld, verts=weld.verts, dist=1e-5); weld.faces.ensure_lookup_table()
seen, drop, wingc = set(), set(), set()
for f in weld.faces:
    if f in seen: continue
    st, fs = [f], []; seen.add(f)
    while st:
        g = st.pop(); fs.append(g)
        for e in g.edges:
            for q in e.link_faces:
                if q not in seen: seen.add(q); st.append(q)
    xs = [v.co.x + air.location.x for g in fs for v in g.verts]; yy = [abs(v.co.y) for g in fs for v in g.verts]
    is_loft = min(xs) < 0.01 and len(fs) > 20000
    is_nac = any(g.material_index == MAT["intake"] for g in fs) and len(fs) > 20000
    is_split = 8.0 < min(xs) and max(xs) < 8.9 and 0.64 < min(yy) and max(yy) < 0.69 and len(fs) < 40
    if 9.0 < min(xs) and max(xs) < 12.0 and 0.85 < min(yy) and max(yy) > 3.0:     # inboard wing (each side)
        wingc |= {tuple(round(c, 5) for c in g.calc_center_median()) for g in fs}
    is_blade = 3.0 < min(xs) and max(xs) < 5.1 and 0.3 < min(yy) and max(yy) < 0.9 and len(fs) > 1000   # LEX nose blades (in the skin)
    if is_loft or is_nac or is_split or is_blade:
        drop |= {tuple(round(c, 5) for c in g.calc_center_median()) for g in fs}
bm.faces.ensure_lookup_table()
dead = [f for f in bm.faces if tuple(round(c, 5) for c in f.calc_center_median()) in drop]
# keep the old shells as the attribute source (step 4)
old = bm.copy(); old.faces.ensure_lookup_table()
keep_old = {f.index for f in dead}
bmesh.ops.delete(old, geom=[f for f in old.faces if f.index not in keep_old], context="FACES")
bmesh.ops.delete(bm, geom=dead, context="FACES")
bmesh.ops.delete(bm, geom=[v for v in bm.verts if not v.link_faces], context="VERTS")
# inboard wing trimmed at |y| WING_STUB: inboard of that the skin carries the wing root (composite.py W), with a
# fillet; the skin's stub ends in a cap at the same plane, closing the trimmed wing
WING_STUB = float(os.environ.get("WING_STUB", 1.45))   # 1.0: no skin stub, the wing runs into the body (OML pipeline)
assert air.location.y == 0.0
for sgn in (1, -1):
    bm.faces.ensure_lookup_table()
    wf = [f for f in bm.faces if tuple(round(c, 5) for c in f.calc_center_median()) in wingc and f.calc_center_median().y * sgn > 0]
    ge = list({e for f in wf for e in f.edges}); gv = list({v for f in wf for v in f.verts})
    bmesh.ops.bisect_plane(bm, geom=gv + ge + wf, plane_co=(0, sgn * WING_STUB, 0), plane_no=(0, sgn, 0), clear_inner=True)
bmesh.ops.delete(bm, geom=[v for v in bm.verts if not v.link_faces], context="VERTS")
# cap the trimmed root (hidden inside the skin's stub): the sim culls back faces, so an open root showed sky
# through the wing wherever the skin did not cover it exactly (2026-12-11)
_rb = [e for e in bm.edges if e.is_boundary and all(abs(abs(v.co.y) - WING_STUB) < 2e-3 and 8.8 < v.co.x + air.location.x < 12.6 for v in e.verts)]
_cap = bmesh.ops.holes_fill(bm, edges=_rb, sides=0)["faces"]
bmesh.ops.triangulate(bm, faces=_cap)
print("inboard wing root caps: %d boundary edges, %d faces" % (len(_rb), len(_cap)))
print("inboard wing: %d faces trimmed at |y| %.2f" % (len(wingc), WING_STUB))
bm.to_mesh(air.data); air.data.update()
print("airframe: dropped %d faces (loft, nacelles, splitter), %d left" % (len(dead), len(air.data.polygons)))

# ---------------------------------------------------------------- 3. skin
d = np.load(skin)
V, sizes, loops = d["V"].astype(np.float64), d["sizes"].astype(np.int32), d["loops"].astype(np.int32)
pit = np.array(h["pit"])
# wing-root crease (2026-12-11): along the nacelle wall just above the wing (|y| ~1.1-1.2, z ~0.55-0.62, s 9.6-11.6)
# the faired skin keeps a row of 1-3 mm dimples 5-10 cm apart, which shade as a knobbly line under raking light (the
# circled bumps in air_top34_front). Blurring the loft / wing fields upstream did not remove them, so the dense skin
# is Laplacian-smoothed there, with tapered weights; |y| <= 1.34 keeps the junction with the wing mesh (1.45) fixed.
def _crease_smooth(V, loops, sizes, iters=80):
    _r = lambda x, a, b: np.clip((x - a) / (b - a), 0.0, 1.0)
    s, ay, z = V[:, 0], np.abs(V[:, 1]), V[:, 2]
    w = (_r(s, 9.5, 9.8) * (1 - _r(s, 11.55, 11.80)) * _r(ay, 0.98, 1.05) * (1 - _r(ay, 1.26, 1.34))
         * _r(z, 0.47, 0.52) * (1 - _r(z, 0.68, 0.74)))
    # and the lower junction (nacelle side wall into the wing's underside, z ~0.33-0.37), same idea
    w = np.maximum(w, _r(s, 9.4, 9.7) * (1 - _r(s, 11.9, 12.2)) * _r(ay, 0.98, 1.05) * (1 - _r(ay, 1.26, 1.34))
                   * _r(z, 0.18, 0.24) * (1 - _r(z, 0.42, 0.47)))
    act = np.nonzero(w > 0)[0]
    if not len(act): return 0
    starts = np.concatenate([[0], np.cumsum(sizes)[:-1]])
    nxt = np.arange(len(loops)) + 1
    ends = starts + sizes
    nxt[ends - 1] = starts                              # wrap within each face
    a, b = loops, loops[nxt]
    keep = (w[a] > 0) | (w[b] > 0)
    a, b = np.concatenate([a[keep], b[keep]]), np.concatenate([b[keep], a[keep]])
    deg = np.bincount(a, minlength=len(V)).astype(np.float64)
    wa = 0.5 * w[act][:, None]
    for _ in range(iters):
        acc = np.zeros((len(V), 3)); np.add.at(acc, a, V[b])
        V[act] += wa * (acc[act] / np.maximum(deg[act], 1)[:, None] - V[act])
    return len(act)
if WING_STUB > 1.2: print("wing-root crease smoothing: %d dense vertices" % _crease_smooth(V, loops, sizes))


def pit_cut(V, loops, sizes):
    """cockpit opening: drop faces whose vertices are all inside the pit volume (geometry.ts package rule)"""
    starts = np.concatenate([[0], np.cumsum(sizes)[:-1]])
    s, y, z = V[:, 0], V[:, 1], V[:, 2]
    cw = np.interp(s, pit[:, 0], pit[:, 1]); cs_ = np.interp(s, pit[:, 0], pit[:, 2])
    inp = (s > pit[0, 0]) & (s < pit[-1, 0]) & (np.abs(y) < cw + 0.005) & (z > cs_ - 0.04)
    fin = np.logical_and.reduceat(inp[loops], starts)
    return loops[np.repeat(~fin, sizes)], sizes[~fin], int(fin.sum())


def make_mesh(name, V, loops, sizes):
    me = bpy.data.meshes.new(name)
    me.vertices.add(len(V)); me.vertices.foreach_set("co", V.astype(np.float32).ravel())
    me.loops.add(len(loops)); me.loops.foreach_set("vertex_index", loops.astype(np.int32))
    me.polygons.add(len(sizes)); me.polygons.foreach_set("loop_start", np.concatenate([[0], np.cumsum(sizes)[:-1]]).astype(np.int32))
    me.polygons.foreach_set("use_smooth", np.ones(len(sizes), bool))
    me.update(); me.validate()
    bmd = bmesh.new(); bmd.from_mesh(me)        # drop vertices left loose by the cut, triangulate
    bmesh.ops.delete(bmd, geom=[v for v in bmd.verts if not v.link_faces], context="VERTS")
    bmesh.ops.triangulate(bmd, faces=[f for f in bmd.faces if len(f.verts) > 3])
    bmd.to_mesh(me); bmd.free()
    ob = bpy.data.objects.new(name, me); coll.objects.link(ob)
    return ob


# reduced skin: OpenVDB adaptive re-mesh of the closed (uncut) faired skin. Unlike QEM decimation it is
# watertight and manifold by construction, keeps fine cells where curvature is high (nacelle tops, the engine
# face rim, lips) and needs no edge splitting; then snapped onto the dense skin and the pit cut by the same rule
import openvdb as vdb
VH, ADAPT = float(os.environ.get("SKIN_VH", 0.008)), float(os.environ.get("SKIN_ADAPT", 0.15))
_poly = dict(quads=loops.reshape(-1, 4)) if (sizes == 4).all() else dict(triangles=loops.reshape(-1, 3))   # cage skins are triangles
grid = vdb.FloatGrid.createLevelSetFromPolygons(V.astype(np.float32), **_poly,
                                                transform=vdb.createLinearTransform(voxelSize=VH), halfWidth=3.0)
rp, rt, rq = grid.convertToPolygons(isovalue=0.0, adaptivity=ADAPT)
rloops = np.concatenate([np.asarray(rt, np.int64).ravel(), np.asarray(rq, np.int64).ravel()])
rsizes = np.concatenate([np.full(len(rt), 3), np.full(len(rq), 4)]).astype(np.int32)
rV = np.asarray(rp, np.float64)
dl, ds, nd = pit_cut(V, loops, sizes)
rl, rs, nr = pit_cut(rV, rloops, rsizes)
print("pit cut: %d dense faces, %d reduced faces" % (nd, nr))
dense = make_mesh("fuselage_dense", V, dl, ds)
fus = make_mesh("fuselage", rV, rl, rs)
# VDB's winding: make the reduced skin face the same way as the dense one (outward)
def outward_frac(me):
    c = np.empty(len(me.polygons) * 3); me.polygons.foreach_get("center", c); c = c.reshape(-1, 3)
    n = np.empty(len(me.polygons) * 3); me.polygons.foreach_get("normal", n); n = n.reshape(-1, 3)
    r = c - np.array([c[:, 0].mean(), 0, 0]); r[:, 0] = 0
    return float(((n * r).sum(1) > 0).mean())
fo, do_ = outward_frac(fus.data), outward_frac(dense.data)
if (fo - 0.5) * (do_ - 0.5) < 0:
    bmf = bmesh.new(); bmf.from_mesh(fus.data); bmesh.ops.reverse_faces(bmf, faces=bmf.faces[:]); bmf.to_mesh(fus.data); bmf.free()
print("winding outward: dense %.2f, reduced %.2f%s" % (do_, fo, " (flipped)" if (fo - 0.5) * (do_ - 0.5) < 0 else ""))
# forward LEX (blade, s 3.0-5.6): its 1.0-1.3 cm edge radius and root fillets are about one 8 mm cell, and the
# adaptive mesh shaded them as ripples along the edge and under it (2026-12-11 close-ups). Faces there are split
# twice (2-4 mm edges) where the surface bends before the snap, so the new vertices land on the dense skin's curve.
bmr = bmesh.new(); bmr.from_mesh(fus.data)
for _ in range(2):
    bmr.edges.ensure_lookup_table()
    # only where it bends (edge, root fillets): faces meeting at more than ~7 deg, and their neighbours
    hot = {f for e in bmr.edges if len(e.link_faces) == 2 and e.calc_face_angle(0.0) > 0.12
           and all(3.0 < v.co.x < 5.6 and 0.38 < abs(v.co.y) < 1.0 and 0.52 < v.co.z < 0.80 for v in e.verts) for f in e.link_faces}
    ref = list({e for f in hot for e in f.edges})
    bmesh.ops.subdivide_edges(bmr, edges=ref, cuts=1, use_grid_fill=True)
    bmesh.ops.triangulate(bmr, faces=[f for f in bmr.faces if len(f.verts) > 3])
print("LEX blade refine: %d faces" % len(bmr.faces))
bmr.to_mesh(fus.data); bmr.free(); fus.data.update()
sw = fus.modifiers.new("snap", "SHRINKWRAP"); sw.target = dense; sw.wrap_method = "NEAREST_SURFACEPOINT"
with bpy.context.temp_override(object=fus, active_object=fus):
    bpy.ops.object.modifier_apply(modifier="snap")
print("adaptive skin: %d tris from %d dense quads (%.0f s)" % (len(fus.data.polygons), len(sizes), time.time() - t0))

# gates: edge lengths sane, manifold, boundary only at the pit rim
bmc = bmesh.new(); bmc.from_mesh(fus.data)
el = np.array([e.calc_length() for e in bmc.edges]); nb = sum(1 for e in bmc.edges if e.is_boundary)
nm = sum(1 for e in bmc.edges if len(e.link_faces) > 2)
print("reduced edges: median %.1f mm, p99.9 %.0f mm, max %.0f mm; boundary %d, non-manifold %d" % (
    np.median(el) * 1e3, np.percentile(el, 99.9) * 1e3, el.max() * 1e3, nb, nm))
assert el.max() < 0.25, "re-mesh produced a %.2f m edge" % el.max()
assert nm == 0, "re-mesh has %d non-manifold edges" % nm
# material boundaries as mesh edges: split the reduced skin exactly along the lip line (s = s_lip(z) + LIP_CUT)
# and the engine-face plane, so paint / intake / dark change along a clean curve, not a triangle sawtooth
def cut(bm, g, where):
    bm.verts.ensure_lookup_table()
    val = {v: g(v.co) for v in bm.verts if where(v.co)}
    for v, x in val.items():
        if abs(x) < 1e-5: val[v] = 1e-5            # nothing exactly on the cut
    new = []
    for e in [e for e in bm.edges if e.verts[0] in val and e.verts[1] in val]:
        a, b = val[e.verts[0]], val[e.verts[1]]
        if (a < 0) != (b < 0):
            _, nv = bmesh.utils.edge_split(e, e.verts[0], a / (a - b)); new.append(nv); val[nv] = 0.0
    bmesh.ops.connect_verts(bm, verts=new)
    bmesh.ops.triangulate(bm, faces=[f for f in bm.faces if len(f.verts) > 3])
    return len(new)
inl = lambda c: in_inlet((c.x, c.y, c.z))
n1 = cut(bmc, lambda c: c.x - (s_lip(c.z) + LIP_CUT), inl)
n2 = cut(bmc, lambda c: c.x - (FACE - 0.004), inl)
# wheel bays (2026-12-11): openings cut out of the skin here, before the normals transfer; the cut-out pieces
# become the doors after the re-seat step (bays.py)
bay_patches, bay_rims = baysmod.cut_bays(bmc, h.get("bays", []), cut)
# wing-root stub overhang (composite.py WING_STUB 1.53): cut at the wing trim plane and drop what lies outboard, so
# the skin ends mid-surface exactly where the trimmed wing mesh begins (no rounded end cap / groove at the junction)
def _stubzone(c): return 9.0 < c.x < 12.5 and 1.30 < abs(c.y) < 1.75 and 0.20 < c.z < 0.80
n3 = cut(bmc, lambda c: abs(c.y) - WING_STUB, _stubzone) if WING_STUB > 1.2 else 0
bmc.faces.ensure_lookup_table()
_ov = [] if WING_STUB <= 1.2 else [f for f in bmc.faces if all(_stubzone(v.co) and abs(v.co.y) > WING_STUB - 1e-4 for v in f.verts)]
bmesh.ops.delete(bmc, geom=_ov, context="FACES")
bmesh.ops.delete(bmc, geom=[v for v in bmc.verts if not v.link_faces], context="VERTS")
print("wing stub overhang: %d edge splits, %d faces dropped outboard of |y| %.2f" % (n3, len(_ov), WING_STUB))
bmc.to_mesh(fus.data); fus.data.update()
print("material cuts: lip %d edge splits, engine face %d" % (n1, n2))
bmc.free()
# custom normals from the dense skin
dt = fus.modifiers.new("nrm", "DATA_TRANSFER"); dt.object = dense
dt.use_loop_data = True; dt.data_types_loops = {"CUSTOM_NORMAL"}; dt.loop_mapping = os.environ.get("SKIN_LMAP", "POLYINTERP_NEAREST")   # nearest corner with the best-matching face normal: no bleed across creases
with bpy.context.temp_override(object=fus, active_object=fus):
    bpy.ops.object.modifier_apply(modifier="nrm")
# on thin walls (lips, splitter, duct walls a few voxels thick) the nearest dense corner can be on the far
# side: any transferred normal more than ~60 deg off its own face falls back to the reduced mesh's smooth normal
fm = fus.data
cn = np.empty(len(fm.loops) * 3); fm.corner_normals.foreach_get("vector", cn); cn = cn.reshape(-1, 3)
fn = np.empty(len(fm.polygons) * 3); fm.polygons.foreach_get("normal", fn); fn = fn.reshape(-1, 3)
vn = np.empty(len(fm.vertices) * 3); fm.vertex_normals.foreach_get("vector", vn); vn = vn.reshape(-1, 3)
lv = np.empty(len(fm.loops), np.int32); fm.loops.foreach_get("vertex_index", lv)
lp = np.repeat(np.arange(len(fm.polygons)), [p.loop_total for p in fm.polygons])
NCOS = float(os.environ.get("SKIN_NCOS", 0.5))
bad = (cn * fn[lp]).sum(1) < NCOS
cn[bad] = vn[lv[bad]]
bad2 = (cn * fn[lp]).sum(1) < 0.0
cn[bad2] = fn[lp[bad2]]
fm.normals_split_custom_set([tuple(n) for n in cn])
print("normals: %d of %d transferred corners off their face, replaced" % (bad.sum(), len(cn)))

# ---------------------------------------------------------------- 4. attributes from the old shells
oldme = bpy.data.meshes.new("old"); old.to_mesh(oldme)
# outer skin only: the old duct lining (intake / dark) sits outside the new, smaller nacelle walls and would
# otherwise be the nearest surface for them; the duct gets its material from the rule below instead
bmesh.ops.delete(old, geom=[f for f in old.faces if f.material_index in (MAT["intake"], MAT["dark"])], context="FACES")
bmesh.ops.triangulate(old, faces=old.faces[:]); old.verts.ensure_lookup_table(); old.faces.ensure_lookup_table()
off = Vector(air.location)
tree = BVHTree.FromBMesh(old)
uvl_old = old.loops.layers.uv.get("UVMap"); uvk_old = old.verts.layers.int.get("uvk")
fm = fus.data
for m in air.data.materials: fm.materials.append(m)
uvl = fm.uv_layers.new(name="UVMap")
nv = len(fm.vertices)
uvk = np.zeros(nv, np.int32); flex = np.zeros(nv, np.float32)
P = np.empty(nv * 3, np.float32); fm.vertices.foreach_get("co", P); P = P.reshape(-1, 3)
C = np.load(comp); Dsn, Dst, ys, zs, H = C["D_s"], C["D"], C["ys"], C["zs"], float(C["H"])


def duct_sdf(p):
    """D hollow SDF at a model-frame point (linear in s between stacked stations, bilinear in y,z); +inf outside"""
    if not (Dsn[0] <= p[0] <= Dsn[-1]): return 1e9
    k = int(np.clip(np.searchsorted(Dsn, p[0]) - 1, 0, len(Dsn) - 2)); t = (p[0] - Dsn[k]) / (Dsn[k + 1] - Dsn[k])
    fy = (p[1] - ys[0]) / H; fz = (p[2] - zs[0]) / H
    j0, i0 = int(np.floor(fy)), int(np.floor(fz))
    if not (0 <= j0 < len(ys) - 1 and 0 <= i0 < len(zs) - 1): return 1e9
    a, b = fy - j0, fz - i0
    def at(S): return (S[i0, j0] * (1 - a) * (1 - b) + S[i0, j0 + 1] * a * (1 - b) + S[i0 + 1, j0] * (1 - a) * b + S[i0 + 1, j0 + 1] * a * b)
    return at(Dst[k]) * (1 - t) + at(Dst[k + 1]) * t


pm = np.zeros(len(fm.polygons), np.int32)
uvs = np.zeros((len(fm.loops), 2), np.float32)
nmat = {"intake": 0, "dark": 0}
for f in fm.polygons:
    c = Vector(f.center)
    hit, _, fi, _ = tree.find_nearest(c - off)
    of = old.faces[fi]
    pm[f.index] = of.material_index
    # duct walls and the engine face
    dd = duct_sdf(np.array(c))
    # only faces that look into the duct: with the taller D mouth (2026-12-12 night) the duct's outboard top corner
    # comes within 1.5 cm of the outer nacelle wall, and outer faces there were painted as duct (a jagged dark patch)
    if in_inlet(c) and abs(dd) < 0.015:
        e = 0.01; cc_ = np.array(c)
        gy = duct_sdf(cc_ + [0, e, 0]) - duct_sdf(cc_ - [0, e, 0]); gz = duct_sdf(cc_ + [0, 0, e]) - duct_sdf(cc_ - [0, 0, e])
        if abs(gy) < 1e8 and abs(gz) < 1e8 and f.normal.y * gy + f.normal.z * gz > 0: dd = 1.0
    if in_inlet(c) and s_lip(c.z) + LIP_CUT < c.x < FACE - 0.004 and abs(dd) < 0.015:
        pm[f.index] = MAT["intake"]; nmat["intake"] += 1
    if in_inlet(c) and FACE - 0.004 < c.x < FACE + 0.03 and dd < 0.005:
        pm[f.index] = MAT["dark"]; nmat["dark"] += 1
    for li in f.loop_indices:
        vi = fm.loops[li].vertex_index; p = Vector(P[vi]) - off
        loc, _, fj, _ = tree.find_nearest(p)
        g = old.faces[fj]; a, b, cc = (l.vert.co for l in g.loops)
        # barycentric on the old triangle
        v0, v1, v2 = b - a, cc - a, loc - a
        d00, d01, d11, d20, d21 = v0.dot(v0), v0.dot(v1), v1.dot(v1), v2.dot(v0), v2.dot(v1)
        den = d00 * d11 - d01 * d01 or 1e-12
        wb = (d11 * d20 - d01 * d21) / den; wc = (d00 * d21 - d01 * d20) / den; wa = 1 - wb - wc
        u = [g.loops[k][uvl_old].uv for k in range(3)]
        uvs[li] = (wa * u[0].x + wb * u[1].x + wc * u[2].x, wa * u[0].y + wb * u[1].y + wc * u[2].y)
        k = int(np.argmax([wa, wb, wc]))
        uvk[vi] = g.loops[k].vert[uvk_old]
fm.polygons.foreach_set("material_index", pm)
uvl.data.foreach_set("uv", uvs.ravel())
a = fm.attributes.new("uvk", "INT", "POINT"); a.data.foreach_set("value", uvk)
a = fm.attributes.new("flex", "FLOAT", "POINT"); a.data.foreach_set("value", flex)
a = fm.attributes.new("glass", "BOOLEAN", "FACE")
fm.update()
print("attributes: %s; materials %s (%.0f s)" % (nmat, {n: int((pm == MAT[n]).sum()) for n in ("paint", "intake", "dark", "radome")}, time.time() - t0))

# ---------------------------------------------------------------- 4b. gear doors and wheel-well liners onto the new skin
# They are authored 2-7 mm under the procedural skin (geometry.ts underPanel). The rebuilt skin sits up to ~10 cm
# from it there, so they stood out through it (dark well liners hanging below the nacelles) or z-fought with it
# (blotchy doors), seen in the 2026-12-06 shaded review renders. Each vertex moves by the skin's own displacement:
# from the nearest point on the old shells to the nearest point on the new dense skin, keeping its authored depth.
bpy.context.view_layer.update()
dtree = BVHTree.FromObject(dense, bpy.context.evaluated_depsgraph_get())


def reseat(w):
    p = tree.find_nearest(w - off)[0]                 # old shells are in the airframe's local frame
    q = dtree.find_nearest(p + off)[0]                # dense skin is in the model frame
    return w + (q - (p + off))


moved = []
for ob in (objs.values() if isinstance(objs, dict) else objs):
    nm = ob.name
    is_door = nm.startswith(("mainDoor", "noseDoor")) or nm == "speedbrake"     # flush panels authored on the old skin
    if not (is_door or ob is air): continue
    me = ob.data; mw = ob.matrix_world; mi = mw.inverted()
    if not is_door:
        # airframe: the dark wheel-well liners. The rebuilt skin has no bay openings, so they can never be seen
        # from outside; 2 mm under the dense skin they still broke through the game-resolution skin (which sits a
        # few mm off it) as dark patches under the nacelles. Removed.
        bmw = bmesh.new(); bmw.from_mesh(me); bmw.faces.ensure_lookup_table()
        dead = [f for f in bmw.faces if me.materials[f.material_index].name == "dark"
                and (mw @ f.calc_center_median()).z < -0.25 and not (7.5 <= (mw @ f.calc_center_median()).x <= 10.4)]
        bmesh.ops.delete(bmw, geom=dead, context="FACES")
        bmesh.ops.delete(bmw, geom=[v for v in bmw.verts if not v.link_faces], context="VERTS")
        bmw.to_mesh(me); bmw.free(); me.update(); moved.append("airframe: %d well-liner faces removed" % len(dead))
        # small skin-mounted parts (antennas, vents, scoops, lights, probes: geometry.ts / details.ts) are authored
        # on the procedural skin, which the rebuilt one departs from by up to ~10 cm: each connected piece under
        # 1 m whose foot is within 5 cm of the old shells moves rigidly by the skin's displacement at its foot
        nvx = len(me.vertices)
        co = np.empty(nvx * 3); me.vertices.foreach_get("co", co); co = co.reshape(-1, 3)
        par = np.arange(nvx)
        def find(a):
            r = a
            while par[r] != r: r = par[r]
            while par[a] != r: par[a], a = r, par[a]
            return r
        def union(a, b):
            ra, rb = find(a), find(b)
            if ra != rb: par[ra] = rb
        seen_key = {}
        for k, key in enumerate(map(tuple, np.round(co * 1e5).astype(np.int64))):
            if key in seen_key: union(k, seen_key[key])
            else: seen_key[key] = k
        vmat = np.zeros(nvx, np.int32)
        for f in me.polygons:
            vs_ = list(f.vertices)
            for a in vs_[1:]: union(vs_[0], a)
            for a in vs_: vmat[a] = f.material_index
        roots = np.array([find(k) for k in range(nvx)])
        skipmat = {i for i, m_ in enumerate(me.materials) if m_.name in ("nozzle", "metal", "glass", "pit", "helmet", "strut", "missile", "seeker", "hub", "tyre", "rim")}
        n_mv, dmx = 0, 0.0
        mw3i = mi.to_3x3()
        for rt in np.unique(roots):
            idx = np.nonzero(roots == rt)[0]
            P_ = co[idx]
            if np.linalg.norm(P_.max(0) - P_.min(0)) > 1.0 or any(int(vmat[i]) in skipmat for i in idx): continue
            W_ = [mw @ Vector(p) for p in P_]
            # canopy frames and mirrors belong to the glass (not re-seated), not to the skin
            if min(w.x for w in W_) > 3.2 and max(w.x for w in W_) < 6.9 and min(w.z for w in W_) > 0.6: continue
            if min(w.x for w in W_) > 14.6 and me.materials[int(vmat[idx[0]])].name == "dark": continue   # tailpipe insides
            best = None
            for w in W_:
                loc, _, _, dist = tree.find_nearest(w - off)
                if loc is not None and (best is None or dist < best[1]): best = (loc, dist)
            if best is None or best[1] > 0.12: continue
            q = dtree.find_nearest(best[0] + off)[0]
            disp = q - (best[0] + off)
            if disp.length > 0.25: print("details: piece at %s not moved (%.0f mm)" % (tuple(round(c, 2) for c in W_[0]), disp.length * 1e3)); continue
            dl = mw3i @ disp
            for i in idx: co[i] += np.array(dl)
            n_mv += 1; dmx = max(dmx, disp.length)
        me.vertices.foreach_set("co", co.ravel()); me.update()
        moved.append("airframe: %d small pieces re-seated on the new skin (max %.0f mm)" % (n_mv, dmx * 1e3))
        continue
    vs = list(me.vertices)
    dmax = 0.0
    for v in vs:
        w = mw @ v.co; w2 = reseat(w); dmax = max(dmax, (w2 - w).length); v.co = mi @ w2
    me.update(); moved.append("%s %d verts (max %.0f mm)" % (nm, len(vs), dmax * 1e3))
print("reseated: " + "; ".join(moved))
hdr = json.loads(bpy.context.scene["jet_header"])
baysmod.build_bays(bpy, coll, air, objs, hdr, bay_patches, bay_rims, dtree, MAT, hdr["uvk"])
bpy.context.scene["jet_header"] = json.dumps(hdr)

# ---------------------------------------------------------------- 5. finish
bpy.data.objects.remove(dense); bpy.data.meshes.remove(oldme)
fus["part"] = 0; fus["parent"] = -1; fus["pivot"] = [0.0, 0.0, 0.0]; fus["axis"] = [1.0, 0.0, 0.0]
from mathutils import Matrix
fus.parent = air; fus.matrix_parent_inverse = Matrix.Translation(air.location).inverted()
bpy.context.scene["jet_header"] = json.dumps({**json.loads(bpy.context.scene["jet_header"]),
                                              "source": "Blender master (blender/f18_master.blend)"})
bpy.ops.wm.save_as_mainfile(filepath=out)
print("saved %s (%.0f s)" % (out, time.time() - t0))
