# .jet <-> Blender (format: src/aircraft/jetfile.ts). Imported by import_jet.py / export_jet.py / skin/master.py.
#
# In Blender the jet is in the model frame (X = metres aft of the radome tip, Y = right, Z = up from WL 93,
# the frame the loft sheet refs and cameras use); the file is in the sim's body frame (x fwd from the CG, y right,
# z down): x_b = CG_STATION - X, z_b = CG_Z - Z, normals (-nx, ny, -nz).
# One object per part, origin at the part's hinge pivot, parented like the parts. Per object:
#   material slots = the MAT table in order (slot index == MAT id), UV map "UVMap", custom (split) normals,
#   point attributes "uvk" (int) and "flex" (float), face attribute "glass" (bool: drawn in the blended pass),
#   custom props part (index), parent, pivot, axis (body frame, as in the file).
# Scene custom props: jet_header (JSON: parts, links, cg, mat, uvk, pit, bounds, source).
import json, struct
import numpy as np
import bpy

STRIDE = 14
MAT_COL = {"paint": (0.42, 0.45, 0.48), "glass": (0.6, 0.7, 0.8), "dark": (0.08, 0.08, 0.09), "nozzle": (0.45, 0.38, 0.33),
           "tyre": (0.05, 0.05, 0.05), "strut": (0.85, 0.85, 0.85), "radome": (0.38, 0.41, 0.44), "pit": (0.15, 0.16, 0.17),
           "missile": (0.8, 0.8, 0.8), "light": (0.9, 0.3, 0.2), "walkway": (0.25, 0.26, 0.27), "frame": (0.3, 0.3, 0.32),
           "hub": (0.6, 0.6, 0.6), "helmet": (0.5, 0.5, 0.45), "flame": (1.0, 0.6, 0.2), "intake": (0.75, 0.75, 0.75),
           "seeker": (0.2, 0.25, 0.3), "mirror": (0.7, 0.7, 0.75),
           "bay": (0.82, 0.82, 0.80), "doorEdge": (0.65, 0.1, 0.12)}


def read_jet(path):
    b = open(path, "rb").read()
    magic, hl = struct.unpack_from("<II", b, 0)
    assert magic == 0x3154454A, "not a .jet file"
    h = json.loads(b[8:8 + hl].decode())
    o = 8 + hl
    V = np.frombuffer(b, np.float32, h["nv"] * STRIDE, o).reshape(-1, STRIDE).copy()
    I = np.frombuffer(b, np.uint32, h["ni"], o + h["nv"] * STRIDE * 4).copy()
    return h, V, I


def write_jet(path, h, V, I):
    h = dict(h); h["nv"] = int(len(V)); h["ni"] = int(len(I))
    hb = json.dumps(h, separators=(",", ":")).encode()
    hb += b" " * ((-len(hb)) % 4)
    with open(path, "wb") as f:
        f.write(struct.pack("<II", 0x3154454A, len(hb))); f.write(hb)
        f.write(np.ascontiguousarray(V, np.float32).tobytes()); f.write(np.ascontiguousarray(I, np.uint32).tobytes())


def to_model(h, P):
    cs, cz = h["cg"]
    return np.stack([cs - P[:, 0], P[:, 1], cz - P[:, 2]], 1)


def materials(h):
    names = sorted(h["mat"], key=lambda k: h["mat"][k])
    out = []
    for n in names:
        m = bpy.data.materials.get(n) or bpy.data.materials.new(n)
        m.diffuse_color = (*MAT_COL.get(n, (0.5, 0.5, 0.5)), 1.0 if n != "glass" else 0.35)
        out.append(m)
    return out


def build_mesh(name, P, N, UV, mat, uvk, flex, tris, glass, mats):
    """P,N (model frame), UV per vertex, mat/uvk/flex per vertex, tris (k,3) local indices, glass per tri"""
    me = bpy.data.meshes.new(name)
    me.vertices.add(len(P)); me.vertices.foreach_set("co", P.astype(np.float32).ravel())
    me.loops.add(tris.size); me.loops.foreach_set("vertex_index", tris.astype(np.int32).ravel())
    me.polygons.add(len(tris)); me.polygons.foreach_set("loop_start", np.arange(len(tris), dtype=np.int32) * 3)
    for m in mats: me.materials.append(m)
    me.polygons.foreach_set("material_index", mat[tris[:, 0]].astype(np.int32))
    me.polygons.foreach_set("use_smooth", np.ones(len(tris), bool))
    uvl = me.uv_layers.new(name="UVMap")
    uvl.data.foreach_set("uv", UV[tris.ravel()].astype(np.float32).ravel())
    a = me.attributes.new("uvk", "INT", "POINT"); a.data.foreach_set("value", uvk.astype(np.int32))
    a = me.attributes.new("flex", "FLOAT", "POINT"); a.data.foreach_set("value", flex.astype(np.float32))
    a = me.attributes.new("glass", "BOOLEAN", "FACE"); a.data.foreach_set("value", glass.astype(bool))
    me.update()
    me.normals_split_custom_set_from_vertices([tuple(n) for n in N.astype(float)])
    return me


def import_jet(path, collection=None):
    h, V, I = read_jet(path)
    coll = collection or bpy.context.scene.collection
    mats = materials(h)
    P = to_model(h, V[:, 0:3]); N = V[:, 3:6] * np.array([-1, 1, -1], np.float32)
    T = I.reshape(-1, 3); glass = np.arange(len(T)) * 3 >= h["glassStart"]
    tpart = V[T[:, 0], 8].astype(int)
    objs = {}
    for k, pd in enumerate(h["parts"]):
        sel = tpart == k
        if not sel.any() and k != 0: pass
        tk = T[sel]
        used, inv = np.unique(tk, return_inverse=True)
        piv = to_model(h, np.array([pd["pivot"]], np.float32))[0]
        me = build_mesh(pd["name"], P[used] - piv, N[used], V[used, 6:8], V[used, 9].astype(int), V[used, 10].astype(int),
                        V[used, 12], inv.reshape(-1, 3), glass[sel], mats)
        ob = bpy.data.objects.new(pd["name"], me)
        ob.location = piv
        ob["part"] = k; ob["parent"] = pd["parent"]; ob["pivot"] = list(pd["pivot"]); ob["axis"] = list(pd["axis"])
        coll.objects.link(ob); objs[k] = ob
    # parent inverse = inverse of the parent's rest transform (a pure translation to its pivot), so the child's
    # world matrix stays Translation(own pivot) whatever order Blender evaluates in
    from mathutils import Matrix
    for k, pd in enumerate(h["parts"]):
        par = pd["parent"] if pd["parent"] >= 0 else (0 if k != 0 else None)
        if par is not None:
            ob = objs[k]
            ob.parent = objs[par]; ob.matrix_parent_inverse = Matrix.Translation(objs[par].location).inverted()
    hh = {k: v for k, v in h.items() if k not in ("nv", "ni", "glassStart")}
    bpy.context.scene["jet_header"] = json.dumps(hh)
    bpy.context.view_layer.update()
    return h, objs


def export_jet(path, objects=None, extra=None):
    """every mesh object with a 'part' prop -> .jet (world-space rest pose; corner-unique vertices)"""
    h = json.loads(bpy.context.scene["jet_header"])
    cs, cz = h["cg"]
    objs = [o for o in (objects or bpy.context.scene.objects) if o.type == "MESH" and "part" in o]
    deps = bpy.context.evaluated_depsgraph_get()
    rows_all, glass_all, tri_all, base = [], [], [], 0
    for ob in sorted(objs, key=lambda o: o["part"]):
        ev = ob.evaluated_get(deps); me = ev.to_mesh()
        me.calc_loop_triangles()
        nl = len(me.loops)
        if nl == 0: ev.to_mesh_clear(); continue
        M = np.array(ob.matrix_world); R = M[:3, :3]; Tt = M[:3, 3]
        Rn = np.linalg.inv(R).T
        co = np.empty(len(me.vertices) * 3, np.float32); me.vertices.foreach_get("co", co); co = co.reshape(-1, 3) @ R.T + Tt
        lv = np.empty(nl, np.int32); me.loops.foreach_get("vertex_index", lv)
        ln = np.empty(nl * 3, np.float32); me.corner_normals.foreach_get("vector", ln); ln = ln.reshape(-1, 3) @ Rn.T
        ln /= np.maximum(np.linalg.norm(ln, axis=1, keepdims=True), 1e-12)
        uv = np.zeros((nl, 2), np.float32)
        if me.uv_layers.active: t = np.empty(nl * 2, np.float32); me.uv_layers.active.data.foreach_get("uv", t); uv = t.reshape(-1, 2)
        def pattr(name, dt):
            a = me.attributes.get(name); out = np.zeros(len(me.vertices), dt)
            if a is not None and a.domain == "POINT": a.data.foreach_get("value", out)
            return out
        uvk = pattr("uvk", np.int32); flex = pattr("flex", np.float32)
        pmat = np.empty(len(me.polygons), np.int32); me.polygons.foreach_get("material_index", pmat)
        slot_mat = np.array([h["mat"].get(s.material.name if s.material else "paint", 0) for s in ob.material_slots] or [0], np.int32)
        ga = me.attributes.get("glass"); pg = np.zeros(len(me.polygons), bool)
        if ga is not None: ga.data.foreach_get("value", pg)
        lt = np.empty(len(me.loop_triangles) * 3, np.int32); me.loop_triangles.foreach_get("loops", lt); lt = lt.reshape(-1, 3)
        tp = np.empty(len(me.loop_triangles), np.int32); me.loop_triangles.foreach_get("polygon_index", tp)
        lmat = np.zeros(nl, np.int32); lpoly = np.repeat(np.arange(len(me.polygons)), [p.loop_total for p in me.polygons])
        lmat = slot_mat[np.clip(pmat[lpoly], 0, len(slot_mat) - 1)]
        part = ob["part"]
        # rows: body frame vertex record per corner
        P = co[lv]
        rows = np.zeros((nl, STRIDE), np.float32)
        rows[:, 0] = cs - P[:, 0]; rows[:, 1] = P[:, 1]; rows[:, 2] = cz - P[:, 2]
        rows[:, 3] = -ln[:, 0]; rows[:, 4] = ln[:, 1]; rows[:, 5] = -ln[:, 2]
        rows[:, 6:8] = uv; rows[:, 8] = part; rows[:, 9] = lmat; rows[:, 10] = uvk[lv]; rows[:, 11] = 1; rows[:, 12] = flex[lv]
        key = np.round(rows[:, :13].astype(np.float64) * 1e5).astype(np.int64)
        _, first, inv = np.unique(key, axis=0, return_index=True, return_inverse=True)
        rows_all.append(rows[first]); tri_all.append(inv.ravel()[lt] + base); glass_all.append(pg[tp]); base += len(first)
        ev.to_mesh_clear()
    V = np.concatenate(rows_all); T = np.concatenate(tri_all); G = np.concatenate(glass_all)
    I = np.concatenate([T[~G].ravel(), T[G].ravel()]).astype(np.uint32)
    out = {k: v for k, v in h.items()}
    out["glassStart"] = int((~G).sum() * 3)
    if extra: out.update(extra)
    write_jet(path, out, V, I)
    return len(V), len(I) // 3
