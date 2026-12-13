# Wheel bays for the master (2026-12-11): cut the openings out of the reduced skin, turn the cut-out skin into the
# gear doors (so they close exactly flush), and wall the rims up to a roof. Called from master.py.
# Bay table: geometry.ts BAYS, passed in the procedural .jet header ("bays").
#   cut_bays(bm, bays, cut)            in step 3, before the normals transfer: splits the skin along each opening
#                                       (and the door split lines), removes the inside faces, returns the patches
#   build_bays(...)                    after the re-seat step: door meshes, walls, roof, ribs, hinge pivots
import bmesh
import numpy as np
from mathutils import Vector, Matrix

DOOR_T = 0.012        # door panel thickness (outer skin to inner face)
RIB_D = 0.035         # stiffener ribs: depth below the inner face


def _g(b, side):
    """signed opening function (< 0 inside) for bay b on side (+1 right, -1 left; nose: side ignored)"""
    def g(c):
        y = c.y * side if b["mirror"] else c.y
        return max(b["s0"] - c.x, c.x - b["s1"], b["y0"] - y, y - b["y1"], c.z - b["zGate"])
    def near(c):
        y = c.y * side if b["mirror"] else c.y
        return b["s0"] - 0.15 < c.x < b["s1"] + 0.15 and b["y0"] - 0.15 < y < b["y1"] + 0.15 and c.z < b["zGate"] + 0.15
    return g, near


def _sides(b):
    return (1, -1) if b["mirror"] else (1,)


def door_name(b, d, side, y):
    if b["mirror"]: return d["part"] + ("R" if side > 0 else "L")
    return d["part"] + ("R" if y > 0 else "L")


def cut_bays(bm, bays, cut):
    patches, rims = {}, []
    for b in bays:
        for side in _sides(b):
            g, near = _g(b, side)
            n = cut(bm, g, near)
            inside = lambda c: g(c) < 2e-4
            # door split lines inside the opening: along s at each door's s0, across y at each door's y0/y1 (|y|)
            for s_ in sorted({d["s0"] for d in b["doors"] if d["s0"] > b["s0"] + 1e-3}):
                cut(bm, lambda c, s=s_: c.x - s, lambda c: g(c) < 0.02)
            for y_ in sorted({d[k] for d in b["doors"] for k in ("y0", "y1") if k in d and b["y0"] + 1e-3 < d[k] < b["y1"] - 1e-3}):
                cut(bm, (lambda c, y=y_: c.y * side - y) if b["mirror"] else (lambda c, y=y_: abs(c.y) - y), lambda c: g(c) < 0.02)
            if not b["mirror"]:
                cut(bm, lambda c: c.y, lambda c: g(c) < 0.02)
            bm.faces.ensure_lookup_table()
            dead = [f for f in bm.faces if all(inside(v.co) for v in f.verts)]
            for f in dead:
                c = f.calc_center_median()
                ya = abs(c.y)
                d = next((d for d in b["doors"] if d["s0"] <= c.x <= d["s1"] and d.get("y0", -1) <= ya <= d.get("y1", 9)), b["doors"][-1])
                key = door_name(b, d, side, c.y)
                patches.setdefault(key, {"bay": b, "door": d, "side": side if b["mirror"] else (1 if c.y > 0 else -1), "tris": []})
                vs = [v.co.copy() for v in f.verts]
                for k in range(1, len(vs) - 1):
                    patches[key]["tris"].append((vs[0], vs[k], vs[k + 1]))
            bmesh.ops.delete(bm, geom=dead, context="FACES")
            bmesh.ops.delete(bm, geom=[v for v in bm.verts if not v.link_faces], context="VERTS")
            rim = [(e.verts[0].co.copy(), e.verts[1].co.copy()) for e in bm.edges
                   if e.is_boundary and near(e.verts[0].co) and abs(g(e.verts[0].co)) < 3e-3 and abs(g(e.verts[1].co)) < 3e-3]
            rims.append({"bay": b, "side": side, "edges": rim})
            print("bay %s side %+d: %d edge splits, %d faces cut out, rim %d edges" % (b["name"], side, n, len(dead), len(rim)))
    return patches, rims


def _mesh(bpy, name, verts, faces, mats, fmat, smooth, uvk=0):
    me = bpy.data.meshes.new(name)
    me.from_pydata([tuple(v) for v in verts], [], [tuple(f) for f in faces])
    for m in mats: me.materials.append(m)
    me.polygons.foreach_set("material_index", np.asarray(fmat, np.int32))
    me.polygons.foreach_set("use_smooth", np.asarray(smooth, bool))
    uvl = me.uv_layers.new(name="UVMap")
    lv = np.empty(len(me.loops), np.int32); me.loops.foreach_get("vertex_index", lv)
    V = np.asarray(verts, np.float64)
    uvl.data.foreach_set("uv", V[lv][:, [0, 1]].astype(np.float32).ravel())
    a = me.attributes.new("uvk", "INT", "POINT"); a.data.foreach_set("value", np.full(len(verts), uvk, np.int32))
    a = me.attributes.new("flex", "FLOAT", "POINT"); a.data.foreach_set("value", np.zeros(len(verts), np.float32))
    a = me.attributes.new("glass", "BOOLEAN", "FACE")
    me.update(); me.validate()
    return me


def build_bays(bpy, coll, air, objs, header, patches, rims, dtree, MAT, UVK):
    mats = list(air.data.materials)
    PAINT, BAY, EDGE = MAT["paint"], MAT["bay"], MAT["doorEdge"]
    byname = {ob.name: ob for ob in (objs.values() if isinstance(objs, dict) else objs)}
    parts = header["parts"]; cs, cz = header["cg"]
    log = []
    # ---- doors: the cut-out skin, given thickness, a red edge band and stiffener ribs inside
    for key, P in patches.items():
        ob = byname.get(key)
        if ob is None: log.append("%s: no part object" % key); continue
        b, d, side = P["bay"], P["door"], P["side"]
        # weld the triangle soup
        idx, verts, faces = {}, [], []
        for t in P["tris"]:
            f = []
            for v in t:
                k = tuple(np.round(np.array(v) * 1e5).astype(np.int64))
                if k not in idx: idx[k] = len(verts); verts.append(np.array(v, np.float64))
                f.append(idx[k])
            if len(set(f)) == 3: faces.append(f)
        V = np.array(verts); F = np.array(faces)
        # outward vertex normals of the patch (area weighted), flipped to point away from the bay (down/out)
        fn = np.cross(V[F[:, 1]] - V[F[:, 0]], V[F[:, 2]] - V[F[:, 0]])
        out_dir = np.array([0.0, 0.25 * side if b["mirror"] else 0.0, -1.0])
        if (fn @ out_dir).sum() < 0: F = F[:, ::-1]; fn = -fn
        vn = np.zeros_like(V)
        for k in range(3): np.add.at(vn, F[:, k], fn)
        vn /= np.maximum(np.linalg.norm(vn, axis=1, keepdims=True), 1e-12)
        Vi = V - vn * DOOR_T
        # boundary edges (directed as in the outer faces)
        from collections import Counter
        ec = Counter()
        for f in F:
            for a, c in ((f[0], f[1]), (f[1], f[2]), (f[2], f[0])): ec[(min(a, c), max(a, c))] += 1
        bnd = [(a, c) for f in F for a, c in ((f[0], f[1]), (f[1], f[2]), (f[2], f[0])) if ec[(min(a, c), max(a, c))] == 1]
        n = len(V)
        allv = list(V) + list(Vi)
        allf = [list(f) for f in F] + [[f[0] + n, f[2] + n, f[1] + n] for f in F]
        fmat = [PAINT] * len(F) + [BAY] * len(F)
        smooth = [True] * (2 * len(F))
        for a, c in bnd:   # edge band: own vertices (flat, red)
            k = len(allv); allv += [V[a], V[c], Vi[c], Vi[a]]
            allf.append([k, k + 3, k + 2, k + 1]); fmat.append(EDGE); smooth.append(False)
        # ribs across the door (constant s), sampled on the dense skin from below
        y_in, y_out = (max(b["y0"], d.get("y0", 0)), min(b["y1"], 1.06, d.get("y1", 9))) if b["mirror"] else (0.02, b["y1"] - 0.03)
        s_lo, s_hi = V[:, 0].min() + 0.06, V[:, 0].max() - 0.06
        nr = max(2, int((s_hi - s_lo) / 0.22))
        for r in range(nr + 1):
            s = s_lo + (s_hi - s_lo) * r / nr
            pts = []
            for y in np.linspace(y_in + 0.04, y_out - 0.03, 9):
                yy = y * side
                hit = dtree.ray_cast(Vector((s, yy, -3.0)), Vector((0, 0, 1)))
                if hit[0] is None: continue
                p, nrm = np.array(hit[0]), np.array(hit[1])
                if nrm[2] > -0.5: continue
                pts.append((p, nrm))
            for (p0, n0), (p1, n1) in zip(pts, pts[1:]):
                w = 0.008; ex = np.array([w, 0, 0])
                a0, a1 = p0 - n0 * DOOR_T, p1 - n1 * DOOR_T
                c0, c1 = a0 - n0 * RIB_D, a1 - n1 * RIB_D
                for sgn in (-1, 1):
                    k = len(allv); allv += [a0 + sgn * ex, a1 + sgn * ex, c1 + sgn * ex, c0 + sgn * ex]
                    allf.append([k, k + 1, k + 2, k + 3] if sgn > 0 else [k, k + 3, k + 2, k + 1]); fmat.append(BAY); smooth.append(False)
                k = len(allv); allv += [c0 - ex, c1 - ex, c1 + ex, c0 + ex]
                allf.append([k, k + 1, k + 2, k + 3]); fmat.append(BAY); smooth.append(False)
        # hinge on the skin at hingeY, mid-door
        sm = 0.5 * (d["s0"] + d["s1"]); yh = d["hingeY"] * side
        hit = dtree.ray_cast(Vector((sm, yh, -3.0)), Vector((0, 0, 1)))
        piv = np.array(hit[0]) if hit[0] is not None else np.array(ob.location)
        if d["hingeY"] > b["y1"] - 0.02:
            # hinge on the opening's outer edge (up the nacelle side wall, where a vertical ray misses it): the
            # patch's outermost vertex near mid-door
            nm_ = np.abs(V[:, 0] - sm) < 0.06
            Vn = V[nm_] if nm_.any() else V
            piv = Vn[np.argmax(np.abs(Vn[:, 1]))].copy(); piv[0] = sm
        k = ob["part"]
        loc = np.array(ob.matrix_world.translation)
        me = _mesh(bpy, key, [v - piv for v in allv], allf, mats, fmat, smooth, UVK["ctrl"])
        old = ob.data; ob.data = me; bpy.data.meshes.remove(old)
        # object origin moves to the new pivot (keep the parent's inverse: a pure translation)
        ob.matrix_world = Matrix.Translation(Vector(piv))
        parts[k]["pivot"] = [float(cs - piv[0]), float(piv[1]), float(cz - piv[2])]
        log.append("%s %d tris, pivot moved %.0f mm" % (key, len(allf), np.linalg.norm(piv - loc) * 1e3))
    # ---- walls (rim straight up to the roof, top pulled in off the skin) and roof, per bay side
    allv, allf = [], []
    for R in rims:
        b, side = R["bay"], R["side"]
        roof = b["roof"]
        # optional step: shallower roof forward of roofStep (main bay: under the intake duct)
        rstep = b.get("roofStep", -1e9); rfwd = b.get("roofFwd", roof)
        rz = lambda s: rfwd if s < rstep else roof
        ymax = 1.05 if b["mirror"] else 0.30
        ctr = np.array([0.5 * (b["s0"] + b["s1"]), (0.5 * (b["y0"] + min(b["y1"], ymax))) * (side if b["mirror"] else 0), 0.5 * (roof + b["zGate"])])
        def top(p):
            q = np.array(p, np.float64); q[2] = rz(q[0])
            y = q[1] * side if b["mirror"] else q[1]
            y = min(y, ymax - 0.02) if b["mirror"] else np.clip(y, -ymax, ymax)
            q[1] = y * side if b["mirror"] else y
            return q
        for p0, p1 in R["edges"]:
            a, c = np.array(p0), np.array(p1)
            if a[2] >= rz(a[0]) - 0.005 and c[2] >= rz(c[0]) - 0.005: continue
            ta, tc = top(a), top(c)
            k = len(allv); allv += [a, c, tc, ta]
            nrm = np.cross(c - a, ta - a)
            mid = (a + c + ta + tc) / 4
            allf.append([k, k + 1, k + 2, k + 3] if nrm @ (ctr - mid) > 0 else [k, k + 3, k + 2, k + 1])
        # roof: a grid over the bay plan, slightly oversize, facing down
        y0, y1 = (b["y0"] - 0.03, ymax) if b["mirror"] else (-ymax - 0.02, ymax + 0.02)
        ny = 6
        sa, sb = b["s0"] - 0.03, b["s1"] + 0.03
        spans = [(sa, sb, roof)] if not (sa < rstep < sb) else [(sa, rstep, rfwd), (rstep, sb, roof)]
        for (s_a, s_b, zr) in spans:
            ns = max(2, int(round(14 * (s_b - s_a) / (sb - sa))))
            k0 = len(allv)
            for i in range(ns + 1):
                for j in range(ny + 1):
                    s = s_a + (s_b - s_a) * i / ns
                    y = y0 + (y1 - y0) * j / ny
                    allv.append(np.array([s, y * side if b["mirror"] else y, zr]))
            for i in range(ns):
                for j in range(ny):
                    a = k0 + i * (ny + 1) + j
                    q = [a, a + ny + 1, a + ny + 2, a + 1]
                    # facing down (-z)
                    p = [allv[x] for x in q]
                    if np.cross(p[1] - p[0], p[3] - p[0])[2] > 0: q = q[::-1]
                    allf.append(q)
        if len(spans) == 2:   # step face between the two roofs, facing aft (into the deep part)
            k = len(allv)
            allv += [np.array([rstep, (yy * side if b["mirror"] else yy), zz]) for yy, zz in ((y0, rfwd), (y1, rfwd), (y1, roof), (y0, roof))]
            q = [k, k + 1, k + 2, k + 3]
            p = [allv[x] for x in q]
            if np.cross(p[1] - p[0], p[3] - p[0])[0] < 0: q = q[::-1]
            allf.append(q)
    if allv:
        me = _mesh(bpy, "bays", allv, allf, mats, [BAY] * len(allf), [False] * len(allf))
        ob = bpy.data.objects.new("bays", me); coll.objects.link(ob)
        ob["part"] = 0; ob["parent"] = -1; ob["pivot"] = [0.0, 0.0, 0.0]; ob["axis"] = [1.0, 0.0, 0.0]
        log.append("bays: %d wall/roof faces" % len(allf))
    header["bays_cut"] = True
    print("bays: " + "; ".join(log))
