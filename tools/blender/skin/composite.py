# Stage 1 (v2) of the fuselage skin rebuild: one closed body, with the intakes and nacelles from the factory sheet.
# Usage: blender -b -P tools/blender/skin/composite.py -- <rest.obj> <comp.npz> <out.npz>
#
# Signed-distance compositing over the whole fuselage (7 mm voxels, OpenVDB, in chunks along s):
#   L   fuselage loft from the procedural model (forebody, LEX, crown, spine): kept as is
#   O   sheet sections FS 419..671.9 (composite_prep.py; faired along s): inlet face (front-view lip circle closed
#       by the splitter face), nacelles merged into the lower body, to s 13.0
#   SP  splitter plate, FS 395 / 407.5
#   W   inboard wing root to |y| 1.45 (smooth union: the wing-root fillet; the wing mesh is trimmed to match)
#   D   duct hollow from the intake face to the engine face
#   A   procedural aft nacelle tubes (fitted to the traced sections): the sheet body morphs into them over
#       s 12.55..13.0 (blended distance fields, no seam); they also shape the open nozzle cavity
#   F = max( min(L, O_cut, SP), -D_cut, -cavity ), right half mirrored onto the left
# O_cut is O behind the intake lip (edge rounded with a smooth max), capped at the LEX underside where the loft
# is above it, ending at the nacelle ends. Each closed piece gets its own exact level set and the union is a min()
# of distances (a voxel remesh of joined meshes misjudges inside/outside where skins run millimetres apart).
import bpy, bmesh, sys, time, os
import numpy as np
import openvdb as vdb

OML = bool(os.environ.get("COMP_OML"))   # outer mold line only: no wing stub, duct, intake face, splitter, nozzle cavity
TRIM = os.environ.get("COMP_TRIM")       # smoothed OML grid (oml_smooth.py): cut the intake face, duct, cavity into it
GHOST = OML or bool(TRIM)                 # nacelles carried ahead of the intake face (cut off again by TRIM)
# COMP_NAC_FROM=<s> (with COMP_OML): no nacelle ahead of s. Smoothed with OML_SRANGE, this is the "no-nacelle" OML
# that the trim pass blends to ahead of the intake face (COMP_TRIM_FWD)
NAC_FROM = float(os.environ["COMP_NAC_FROM"]) if os.environ.get("COMP_NAC_FROM") else None
TRIM_FWD = os.environ.get("COMP_TRIM_FWD")    # smoothed no-nacelle OML grid
FWD_S = (7.60, 9.60)                          # s range that grid is read (and was smoothed) over
SP_SIG_IN = 0.015                             # ... and its in-section blur (plate >= 5 cm thick: kept)
SP_END = 9.30                                 # plate carried aft to here (behind the raked face, buried)
SP_SIG = 0.06                                 # lengthwise blur of the splitter plate (as the OML there)
FACE_CAP = float(os.environ.get("FACE_CAP", 0.03))   # cap on the no-nacelle field in that blend (lip nose radius)
FACE_BAND = float(os.environ.get("FACE_BAND", 0.05))  # length of the with-nacelle -> no-nacelle blend at the intake face
src, comp, out = sys.argv[sys.argv.index("--") + 1:][:3]
C = np.load(comp)
H = float(C["H"]); ys = C["ys"]; zs = C["zs"]
S0, S1 = -0.05, 16.30
O_LO = 8.25                                          # sheet sections (intake, nacelles, aft body) from here to the
O_HI = 13.00                                         # ... to here (MORPH end)
NOZ_CAV = 15.25
NOZ_END = 15.735                                     # aft end of the nacelle tubes
LIP_TOP, LIP_LOW, LIP_DS = 8.92, -0.50, 0.13        # intake face: s 8.92, lower corner raked back 13 cm
FACE = 10.75                                         # engine face (end of the visible duct)
A_FROM = 12.30                                       # procedural aft nacelle tube (front capped here)
MORPH = (12.40, 13.00)                               # sheet body -> procedural tube (smoothstep weight)
A_FIT = 12.60                                        # first fitted tube section: held ahead of it inside the morph
# (2026-12-11 pm: was 12.50-12.80 with a linear weight. The sheet body and the tube differ by ~3 cm at the inboard
# lower nacelle (y 0.3), so the kinks at both ends of the ramp showed as a pinch/dimple on each nacelle underside
# at s 12.55 and the start of a crease along it (under_clean photo: smooth nacelle bottoms). Now C1 at both ends,
# twice as long, and the tube's extrapolated front ahead of A_FIT is never used.)
# (2026-12-06: was 12.05-12.45, but the procedural tube is only fitted from FS 557.5 = s 12.60; ahead of that its
# extrapolated front sits ~5 cm low, so the blend dug a trough across the deck and left a ledge at s 12.45 -- the
# "crevice" ahead of the tails in the shaded renders. The sheet body is clean through s 12.8 once FS 544 is dropped.)
ROOT_HOLD = 11.85                                    # last full section of the loft's wing-root fairing
# (2026-12-11: 12.05 -> 11.85: by s 12.0 the fairing is already collapsing inboard of the fin root, and holding
# that section left a 5-9 cm dent at y 0.90-1.0 just aft of the fin leading edge)

# ---------------------------------------------------------------- shells from the procedural model
bpy.ops.wm.read_factory_settings(use_empty=True)
bpy.ops.wm.obj_import(filepath=src, forward_axis="Y", up_axis="Z")
air = bpy.data.objects["airframe"]
mats = [m.name for m in air.data.materials]
base = bmesh.new(); base.from_mesh(air.data)
bmesh.ops.remove_doubles(base, verts=base.verts, dist=1e-5)


def shells(bm):
    bm.faces.ensure_lookup_table(); seen, out_ = set(), []
    for f in bm.faces:
        if f in seen: continue
        st, fs = [f], []; seen.add(f)
        while st:
            g = st.pop(); fs.append(g)
            for e in g.edges:
                for h in e.link_faces:
                    if h not in seen: seen.add(h); st.append(h)
        out_.append(fs)
    return out_


sh = shells(base)
loft = max((s for s in sh if min(v.co.x for g in s for v in g.verts) < 0.01), key=len)
nac = max((s for s in sh if any(mats[g.material_index] == "intake" for g in s)), key=len)   # both nacelles: one shell
loft_ids = {f.index for f in loft}; nac_ids = {f.index for f in nac}
# inboard wing (fixed part of the airframe, right side; the left is mirrored): its root to WING_STUB is blended into
# the skin with a fillet, and master.py trims the separate wing mesh there, so the skin owns the junction instead of
# two meshes crossing at a shallow angle (a ragged intersection line)
# 2026-12-11: the stub now runs 8 cm past the wing trim (1.45): its end cap rounded into a hook that dipped just
# where the wing mesh starts (a dented groove along the root, air_top34_front). master.py cuts the skin at 1.45 and
# drops the overhang, so skin and wing meet mid-surface on one plane.
WING_STUB = 1.53


def bbox(s):
    P = np.array([v.co[:] for g in s for v in g.verts]); return P.min(0), P.max(0)


# LEX nose blades (geometry.ts BLADE_S0..S1): separate closed solids that come to a point at the apex and are
# fused into the loft here with a small smooth union
blades = [s for s in sh if (lambda b: 3.0 < b[0][0] and b[1][0] < 5.1 and 0.25 < abs(b[0][1] + b[1][1]) / 2 and b[0][2] > 0.25 and b[1][2] < 0.85)(bbox(s)) and len(s) > 1000]
for s in blades: print("LEX blade shell: %d faces, bbox %s %s" % ((len(s),) + tuple(np.round(b, 2) for b in bbox(s))))
assert len(blades) == 2, "LEX blade shells: found %d" % len(blades)
blade_ids = {f.index for s in blades for f in s}
wing = [s for s in sh if (lambda b: 9.0 < b[0][0] and b[1][0] < 12.0 and 0.85 < b[0][1] < 1.0 and b[1][1] > 3.0)(bbox(s))]
for s in wing: print("inboard wing shell: %d faces, bbox %s %s" % ((len(s),) + tuple(np.round(b, 2) for b in bbox(s))))
assert 1 <= len(wing) <= 2, "inboard wing shells: found %d" % len(wing)
wing_ids = {f.index for s in wing for f in s}


def piece(ids, lo=None, hi=None):
    """copy of the faces in ids, cut to lo <= s <= hi and capped (closed)"""
    bm = base.copy(); bm.faces.ensure_lookup_table()
    bmesh.ops.delete(bm, geom=[f for f in bm.faces if f.index not in ids], context="FACES")
    for x, keep_hi in ((lo, True), (hi, False)):
        if x is None: continue
        r = bmesh.ops.bisect_plane(bm, geom=bm.verts[:] + bm.edges[:] + bm.faces[:], plane_co=(x, 0, 0),
                                   plane_no=(1, 0, 0), clear_inner=keep_hi, clear_outer=not keep_hi)
    bmesh.ops.delete(bm, geom=[v for v in bm.verts if not v.link_faces], context="VERTS")
    bmesh.ops.holes_fill(bm, edges=[e for e in bm.edges if e.is_boundary], sides=0)
    bmesh.ops.triangulate(bm, faces=bm.faces[:])
    return bm


def piece_y(ids, ymax):
    """copy of the faces in ids (the inboard wing), cut to y <= ymax and capped. The shell is open along its leading
    edge (the LEF is a separate part): bridge the upper and lower edges of that slit first, so the only holes left
    are the root and the cut, each closed by a planar cap"""
    bm = base.copy(); bm.faces.ensure_lookup_table()
    bmesh.ops.delete(bm, geom=[f for f in bm.faces if f.index not in ids], context="FACES")
    bmesh.ops.delete(bm, geom=[v for v in bm.verts if not v.link_faces], context="VERTS")
    y0 = min(v.co.y for v in bm.verts); y1 = max(v.co.y for v in bm.verts)
    slit = [e for e in bm.edges if e.is_boundary and min(v.co.y for v in e.verts) > y0 + 0.005 and max(v.co.y for v in e.verts) < y1 - 0.005]
    def chains(es):
        es = set(es); out_ = []
        while es:
            st = [es.pop()]; c = []
            while st:
                e = st.pop(); c.append(e)
                for v in e.verts:
                    for q in v.link_edges:
                        if q in es: es.remove(q); st.append(q)
            out_.append(c)
        return out_
    mid = lambda c: np.mean([((e.verts[0].co + e.verts[1].co) / 2)[:] for e in c], 0)
    up = chains([e for e in slit if e.link_faces[0].normal.z > 0]); lo = chains([e for e in slit if e.link_faces[0].normal.z <= 0])
    for cu in up:                                   # each open edge (leading / trailing): bridge upper to lower
        mu = mid(cu); cl = min(lo, key=lambda c: np.linalg.norm(mid(c)[:2] - mu[:2]))
        bmesh.ops.bridge_loops(bm, edges=cu + cl)
        print("wing stub: open edge at s %.2f y %.2f: %d upper / %d lower edges bridged" % (mu[0], mu[1], len(cu), len(cl)))
    bmesh.ops.bisect_plane(bm, geom=bm.verts[:] + bm.edges[:] + bm.faces[:], plane_co=(0, ymax, 0), plane_no=(0, 1, 0),
                           clear_outer=True)
    bmesh.ops.delete(bm, geom=[v for v in bm.verts if not v.link_faces], context="VERTS")
    bmesh.ops.holes_fill(bm, edges=[e for e in bm.edges if e.is_boundary], sides=0)
    bmesh.ops.triangulate(bm, faces=bm.faces[:])
    return bm


def to_np(bm):
    P = np.array([v.co[:] for v in bm.verts], np.float32)
    bm.verts.index_update()
    T = np.array([[v.index for v in f.verts] for f in bm.faces], np.int32)
    return P, T


xf = vdb.createLinearTransform(voxelSize=H)


def level_set(bm, band=6.0):
    P, T = to_np(bm)
    return vdb.FloatGrid.createLevelSetFromPolygons(P, triangles=T, transform=xf, halfWidth=band)


t0 = time.time()
# LEX knife edge: the loft's LEX edge is a sharp wedge (faces 124-137 deg apart). A wedge's distance field has a
# crease along its mid-plane that reaches the surface at the tip, so a 7 mm level set meshes it as a scalloped edge
# (whatever is done to the field afterwards). Bevel it on the mesh first: a circular profile of radius ~LEX_R
# (bevel offset along the faces = LEX_R / tan(half the wedge angle)), so the crease starts LEX_R inside
# The radius follows the wedge so the rounded tip always sits LEX_RECEDE inside the loft's sharp edge: a rounded
# wedge's tip recedes r (1/sin(w/2) - 1), so a fixed 1.2 cm radius cut a 15 deg wedge back 9 cm (2026-12-06,
# plan-view LEX outline 6% -> 17% off the ink). 1.7 cm is what the 49 deg wedge at r 1.2 cm gave.
LEX_RECEDE = 0.017
lbm = piece(loft_ids)
crest_e = [e for e in lbm.edges if len(e.link_faces) == 2 and e.calc_face_angle(0.0) > np.radians(90)
           and 2.0 < ((e.verts[0].co + e.verts[1].co) / 2).x < 10.2 and ((e.verts[0].co + e.verts[1].co) / 2).z > 0.3]
wedge = np.pi - np.median([e.calc_face_angle(0.0) for e in crest_e])
LEX_R = LEX_RECEDE / (1 / np.sin(wedge / 2) - 1)
off = LEX_R / np.tan(wedge / 2)
bmesh.ops.bevel(lbm, geom=crest_e + list({v for e in crest_e for v in e.verts}), offset=off, offset_type="OFFSET",
                segments=6, profile=0.5, affect="EDGES", clamp_overlap=False)   # (the clamp cut it to ~4 mm)
bmesh.ops.triangulate(lbm, faces=[f for f in lbm.faces if len(f.verts) > 3])
print("LEX crest: %d edges bevelled, wedge %.0f deg, offset %.1f cm (radius %.1f cm)" % (len(crest_e), np.degrees(wedge), off * 100, LEX_R * 100))
# the blades' crests get the same rounding where they are wider than the bevel (the last ~8 cm to the point stay a
# knife edge, under a voxel or two thick there anyway)
bbm = piece(blade_ids)
rings = {}
for v in bbm.verts: rings.setdefault(round(v.co.x, 4), []).append(abs(v.co.y))
rmax = {x: max(a) for x, a in rings.items()}; rspan = {x: max(a) - min(a) for x, a in rings.items()}
def _crest(e):
    xs = [round(v.co.x, 4) for v in e.verts]
    return (len(e.link_faces) == 2 and xs[0] != xs[1] and e.calc_face_angle(0.0) > np.radians(90)
            and all(abs(abs(v.co.y) - rmax.get(x, 9)) < 1e-4 for v, x in zip(e.verts, xs))
            and min(rspan.get(x, 0) for x in xs) > 0.05 + 2 * off)
bcr = []   # 2026-12-11: the blade's edge is rounded in its own sections now (geometry.ts)
bmesh.ops.bevel(bbm, geom=bcr + list({v for e in bcr for v in e.verts}), offset=off, offset_type="OFFSET",
                segments=6, profile=0.5, affect="EDGES", clamp_overlap=False)
bmesh.ops.triangulate(bbm, faces=[f for f in bbm.faces if len(f.verts) > 3])
print("LEX blade crest: %d edges bevelled" % len(bcr))
gB = level_set(bbm)
gL = level_set(lbm)                                   # whole loft (cockpit and tail capped), LEX edge rounded
gA = level_set(piece(nac_ids, lo=A_FROM - 0.2), band=30.0)   # aft nacelles; wide band: it is blended (MORPH), not just min()ed
# inboard wing root stub: its distance field is built from the wing's own top / bottom heights (below, after the
# window grid), not from a level set of piece_y(): that copy of the shell is not watertight (the LEF slit and root
# leave 17 open edges), so its level set had no inside and the "stub" was a ~2 cm sheet hugging the wing top,
# closed only by its rounded end. Once master.py cut that end off (WING_STUB overhang), the wing mesh's open root
# showed as a see-through slit under the wing root (sim, 2026-12-11).
from mathutils.bvhtree import BVHTree
_wbm = base.copy(); _wbm.faces.ensure_lookup_table()
bmesh.ops.delete(_wbm, geom=[f for f in _wbm.faces if f.index not in wing_ids], context="FACES")
_wtree = BVHTree.FromBMesh(_wbm)
print("level sets %.1f s" % (time.time() - t0))

# ---------------------------------------------------------------- window grid
i0 = int(np.floor(S0 / H)); i1 = int(np.ceil(S1 / H))
j0 = int(round(ys[0] / H)); k0 = int(round(zs[0] / H))
NS, NY, NZ = i1 - i0 + 1, len(ys), len(zs)
s_ax = (np.arange(NS) + i0) * H
Y = ys[None, :]; Z = zs[:, None]                      # 2D (z, y) as stored by composite_prep

# wing stub heightfield: per (s, y) column the wing's upper and lower surface heights (ray casts on the wing shell).
# Signed distance (vertical, which is near-normal on the thin wing) inside the chord, the chord ends and the root /
# stub planes; the left side is mirrored later, so only y > 0 is filled
WM = 30
s_ext = (np.arange(-WM, NS + WM) + i0) * H
ZT = np.full((len(s_ext), NY), np.nan, np.float32); ZB = np.full_like(ZT, np.nan)
_jw = np.nonzero((ys > 0.90) & (ys < WING_STUB + 0.12))[0]
_iw = np.nonzero((s_ext > 8.7) & (s_ext < 12.6))[0]
from mathutils import Vector as _V
for i in _iw:
    for j in _jw:
        ht = _wtree.ray_cast(_V((s_ext[i], ys[j], 2.0)), _V((0, 0, -1)), 4.0)[0]
        hb = _wtree.ray_cast(_V((s_ext[i], ys[j], -1.0)), _V((0, 0, 1)), 4.0)[0]
        if ht is not None and hb is not None and ht.z > hb.z + 0.002:
            ZT[i, j] = ht.z; ZB[i, j] = hb.z
SLE = np.full(NY, np.nan, np.float32); STE = np.full(NY, np.nan, np.float32)
for j in _jw:                                         # chord ends per column; outside them hold the end heights
    ok = np.nonzero(np.isfinite(ZT[:, j]))[0]
    if len(ok) < 3: continue
    SLE[j], STE[j] = s_ext[ok[0]], s_ext[ok[-1]]
    ZT[:, j] = np.interp(np.arange(len(s_ext)), ok, ZT[ok, j]); ZB[:, j] = np.interp(np.arange(len(s_ext)), ok, ZB[ok, j])
_wcol = np.isfinite(SLE)
print("wing stub heightfield: %d columns, root chord s %.2f-%.2f" % (_wcol.sum(), np.nanmin(SLE), np.nanmax(STE)))


def wing_sdf(i):
    """(NY, NZ) signed distance to the wing stub at s_ext[i]"""
    s = s_ext[i]
    d = np.maximum(ZB[i][:, None] - zs[None, :], zs[None, :] - ZT[i][:, None])
    d = np.maximum(d, np.maximum(SLE - s, s - STE)[:, None])
    d = np.maximum(d, np.maximum(ys - WING_STUB, 0.95 - ys)[:, None])
    d[~_wcol] = BIG
    return np.where(np.isfinite(d), d, BIG).astype(np.float32)
SP_LE = 8.36                                          # splitter leading edge at its top; raked aft 6 cm at the foot
s_le = SP_LE + 0.06 * np.clip((0.15 - Z) / 0.50, 0, 1)
s_lip = LIP_TOP + LIP_DS * np.clip((Z - (-0.30)) / (LIP_LOW - (-0.30)), 0, 1) ** 2   # (NZ, 1)


def interp(stack_s, stack, s, hold=(None, None)):
    """Catmull-Rom along s between station SDFs (clamped at the ends); None outside the stack"""
    n = len(stack_s)
    if s < stack_s[0]:
        return stack[0] if hold[0] is not None and s >= hold[0] else None
    if s > stack_s[-1]:
        return stack[-1] if hold[1] is not None and s <= hold[1] else None
    k = int(np.clip(np.searchsorted(stack_s, s) - 1, 0, n - 2))
    t = (s - stack_s[k]) / (stack_s[k + 1] - stack_s[k])
    p = [stack[max(k - 1, 0)], stack[k], stack[k + 1], stack[min(k + 2, n - 1)]]
    a = [-0.5 * t ** 3 + t ** 2 - 0.5 * t, 1.5 * t ** 3 - 2.5 * t ** 2 + 1, -1.5 * t ** 3 + 2 * t ** 2 + 0.5 * t, 0.5 * t ** 3 - 0.5 * t ** 2]
    # monotone guard: Catmull-Rom overshoot can open holes between similar sections, so clamp to the
    # neighbours' range
    v = a[0] * p[0] + a[1] * p[1] + a[2] * p[2] + a[3] * p[3]
    return np.clip(v, np.minimum(p[1], p[2]) - 0.01, np.maximum(p[1], p[2]) + 0.01)


def blur2(a, sig):
    """Gaussian of sig (m) across both axes of a 2D section field: three box filters each way (cumsum), edges clamped"""
    sv = sig / H
    w = int(round(np.sqrt(12.0 * sv ** 2 / 3.0 + 1.0))); w += (w + 1) % 2; r = w // 2
    for ax in (0, 1):
        a = np.moveaxis(a, ax, 0)
        for _ in range(3):
            p = np.concatenate([np.repeat(a[:1], r + 1, 0), a, np.repeat(a[-1:], r, 0)], 0).astype(np.float64)
            c = np.cumsum(p, 0); a = ((c[w:] - c[:-w]) / w).astype(np.float32)
        a = np.moveaxis(a, 0, ax)
    return a


def smooth_win(s, a0, a1, b0, b1):
    """1 between a1 and b0, smooth ramps to 0 at a0 and b1"""
    u = np.clip((s - a0) / (a1 - a0), 0, 1); v = np.clip((b1 - s) / (b1 - b0), 0, 1)
    return u * u * (3 - 2 * u) * v * v * (3 - 2 * v)


def smin(a, b, k):
    h = np.clip(k - np.abs(a - b), 0, None) / k
    return np.minimum(a, b) - h * h * k * 0.25


def smax(a, b, k):
    h = np.clip(k - np.abs(a - b), 0, None) / k
    return np.maximum(a, b) + h * h * k * 0.25


assert np.allclose(ys, -ys[::-1]), "y grid must be symmetric"
YNEG = ys < 0
JC = len(ys) // 2                                     # ys is symmetric, centre column JC
ZI = np.nonzero(zs > 0.30)[0]


_GK = np.exp(-0.5 * (np.arange(-9, 10) / 3.0) ** 2); _GK /= _GK.sum()


def gauss1d(x, sigma):
    return np.convolve(x, _GK, mode="same")   # sigma 3 cells (Blender's Python has no scipy)


def lex_cap(Lt, extend=False, s=0.0):
    """per column: z of the loft's first underside above z 0.30, plus 3 cm of overlap; no cap where there is no
    loft above (aft of the LEX the sheet sections carry their own tops)"""
    ins = Lt[ZI] < 0
    has = ins.any(0)
    k = np.argmax(ins, 0); k0 = np.maximum(k - 1, 0); cols = np.arange(Lt.shape[1])
    a, b = Lt[ZI][k0, cols], Lt[ZI][k, cols]
    zc = zs[ZI][k0] + H * np.clip(a / np.where(a - b == 0, 1, a - b), 0, 1)   # sub-voxel zero crossing
    # smooth across y within the covered span (the per-column crossing still wobbles a little)
    w = gauss1d(has.astype(np.float64), 3); zs_ = gauss1d(np.where(has, zc, 0.0), 3)
    zc = np.where(has, zs_ / np.maximum(w, 1e-6), zc)
    cap = np.where(has, zc + 0.03, 10.0)
    # columns where the loft is already solid at z 0.30 have no LEX underside: the "cap" there is the loft's own
    # floor. Ahead of s 11.75 the loft covers that cut anyway; aft of it the loft tucks in under the deck and the
    # cut body showed as a V trench either side of the spine with a ledge across the deck (2026-12-06 review
    # renders). There the cap rises out of the way (1.2 m per m from s 11.45, clear of the deck by s 11.85), so the measured
    # body top carries the deck with no transverse step.
    floor = has & (k == 0)
    cap = np.where(floor, cap + 1.2 * max(0.0, s - 11.45), cap)
    if extend and has.any():
        # just outboard of the LEX edge there is no loft above, and the uncapped nacelle wall stood up there as a
        # thin fin (to z 0.72 at s 10.1): carry the edge value up to EXT outboard of the last covered column
        EXT = 0.10
        cj = np.nonzero(has)[0]; yy = ys
        near = np.abs(yy[:, None] - yy[cj][None, :]).min(1) <= EXT
        ext = np.interp(yy, yy[cj], cap[cj])
        cap = np.where(~has & near, ext, cap)
    return cap


def top_cap(Lt):
    """per column: z of the loft's top surface (its highest inside cell) less 1.2 cm; 10 where there is no loft
    above z 0.30"""
    ins = Lt[ZI] < 0
    has = ins.any(0)
    k = len(ZI) - 1 - np.argmax(ins[::-1], 0)
    return np.where(has, zs[ZI][k] - 0.012, 10.0)


O_s, O_st = C["O_s"], C["O"]; D_s, D_st = C["D_s"], C["D"]; SP_s, SP_st = C["SP_s"], C["SP"]
LIPO = C["LIPO"] if "LIPO" in C.files else None      # outer D outline of the intake lip (composite_prep, lip v2)
REC_DEP = 0.10                                       # set-back of the face above the lip top
BIG = 1.0
out_grid = vdb.FloatGrid(background=BIG); out_grid.transform = xf
CH = 64
gS = vdb.read(TRIM, "oml") if TRIM else None
gS2 = vdb.read(TRIM_FWD, "oml") if TRIM_FWD else None
A_last = None
_ia = int(np.argmin(np.abs(s_ax - A_FIT)))
A_fit = np.empty((1, NY, NZ), np.float32); gA.copyToArray(A_fit, ijk=(i0 + _ia, j0, k0)); A_fit = A_fit[0].T.copy()
L_root = None
t0 = time.time()
for c0 in range(0, NS, CH):
    n = min(CH, NS - c0)
    L = np.empty((n, NY, NZ), np.float32); A = np.empty_like(L)
    gL.copyToArray(L, ijk=(i0 + c0, j0, k0)); gA.copyToArray(A, ijk=(i0 + c0, j0, k0))
    # wing stub, its distance field low-passed along s (Gaussian, sigma 6 voxels = 4 cm): the inboard wing mesh is
    # faceted chordwise every ~17 cm, and the 9 cm fillet followed each facet edge as a notch along the wing root
    # (2026-12-11, the lumpy line in the shaded close-ups); the wing surface itself moves well under a millimetre
    # (2026-12-11: sigma 6 -> 10 voxels, 7 cm: at 4 cm the fillet still dimpled every facet, ~17 cm apart)
    Wb = np.stack([wing_sdf(c0 + kk) for kk in range(n + 2 * WM)])   # s_ext index c0+kk is s_ax index c0+kk-WM
    gk = np.exp(-0.5 * (np.arange(-WM, WM + 1) / 10.0) ** 2); gk /= gk.sum()
    W = np.zeros_like(L)
    for kk, wgt in enumerate(gk): W += wgt * Wb[kk:kk + n]
    # loft field low-passed along s in the band where the nacelle wall meets the wing root (2026-12-11): the
    # procedural loft's faceted rings showed there as a row of small teeth along the root crease in the raw skin,
    # left as dimples after fairing (the circled bumps in air_top34_front). sigma 8 voxels = 5.6 cm.
    LMg = 24
    Lb = np.empty((n + 2 * LMg, NY, NZ), np.float32); gL.copyToArray(Lb, ijk=(i0 + c0 - LMg, j0, k0))
    lk = np.exp(-0.5 * (np.arange(-LMg, LMg + 1) / 8.0) ** 2); lk /= lk.sum()
    Lsm = np.zeros_like(L)
    for kk, wgt in enumerate(lk): Lsm += wgt * Lb[kk:kk + n]
    _ay = np.abs(ys)[:, None]; _zz = zs[None, :]
    _r = lambda x, a, b: np.clip((x - a) / (b - a), 0.0, 1.0)
    band = (_r(_ay, 0.85, 0.95) * (1 - _r(_ay, 1.35, 1.45)) * _r(_zz, 0.35, 0.42) * (1 - _r(_zz, 0.75, 0.85))).astype(np.float32)
    for q in range(n):
        wq = smooth_win(s_ax[c0 + q], 9.5, 9.8, 12.0, 12.3)
        if wq > 0 and not GHOST: L[q] = L[q] + (wq * band) * (Lsm[q] - L[q])   # legacy only: oml_smooth does this job
    Bl = np.empty_like(L); gB.copyToArray(Bl, ijk=(i0 + c0, j0, k0))
    if TRIM: Sg = np.empty_like(L); gS.copyToArray(Sg, ijk=(i0 + c0, j0, k0))
    if gS2 is not None: Sg2 = np.empty_like(L); gS2.copyToArray(Sg2, ijk=(i0 + c0, j0, k0))
    F = np.empty_like(L)
    for q in range(n):
        s = s_ax[c0 + q]
        f = L[q].T.copy()                               # (NZ, NY)
        if 3.0 <= s <= 5.1:
            # LEX nose blade: plain union. Its root fillet is part of its own section (the full LEX section's sill-to-
            # plate curve), and its root lines lie on the body wall, where a smooth union would swell them into ridges
            f = np.minimum(f, Bl[q].T)
        if s <= NOZ_END - 0.03: A_last = A[q].T         # last tube section clear of its end cap
        lc = None
        o = interp(O_s, O_st, s, hold=((O_LO if GHOST else LIP_TOP - 0.05), NOZ_END)) if O_LO <= s <= O_HI else None
        if NAC_FROM is not None and s < NAC_FROM: o = None
        if o is not None:
            lc = lex_cap(L[q].T, extend=s < 11.8, s=s)[None, :]
            if s < 11.25:
                # under the LEX the nacelle runs straight up into it (front_ground, c_deck_launch, side_ground): the
                # sheet's outer wall turned in under the LEX (a 10-25 cm notch over the lip at s 9.0-9.15, S-wiggles
                # aft of it), a wedge of air that meshed as a jagged line along the nacelle top. Swept up 50 cm, only
                # where the loft is overhead (the cap clips it to the LEX underside); before the duct is cut.
                up = o.copy()
                for kz in range(3, 73, 3):
                    up[kz:] = np.minimum(up[kz:], o[:-kz])
                # where it is raised, the wall stops just under the LEX's top surface rather than at its underside
                # (+3 cm): under the LEX edge's rounded curl that underside cap left a 4-5 cm pocket, a crack along
                # the nacelle top; inside the plate the extra height is hidden
                # 2026-12-11: this raise used to stop dead at s 10.9; the smooth union with a wall 1.2 cm under the
                # top swelled the deck, so the whole top stepped down ~2.5 cm there (the transverse dent wing to wing
                # in air_top34_front). Now the cap sinks 8 cm into the body over s 10.75-11.25 before it ends.
                fade = float(np.clip((s - 10.75) / 0.5, 0.0, 1.0))
                fade = fade * fade * (3 - 2 * fade)
                tc = top_cap(L[q].T)[None, :] - 0.08 * fade
                o = np.where(lc < 9.0, up, o)
                lc = np.where((lc < 9.0) & (tc < 9.0), np.maximum(lc, tc), lc)
            # duct hollow (behind the lip, ahead of the engine face; flat face)
            d = interp(D_s, D_st, s, hold=(LIP_TOP - 0.05, FACE + 0.05))
            if d is not None:
                if not GHOST: o = np.maximum(o, -smax(d, s - FACE, 0.01))   # engine face: a plane in the distance field
            if not GHOST: o = smax(o, s_lip - s, 0.008)               # intake face, edges rounded (1.2 -> 0.8 cm, thinner lip)
            o = smax(o, Z - lc, 0.02)                   # outer wall stops in the LEX underside
        if s >= MORPH[0]:
            # hand-over to the procedural aft nacelles (fitted to the traced sections: 6-11 mm there, against
            # 9-33 mm for the sheet-mask body): the distance fields are blended, so the shape morphs with no seam
            a = (A_fit if s < A_FIT else A[q].T) if s <= NOZ_END - 0.03 else A_last
            w = np.clip((s - MORPH[0]) / (MORPH[1] - MORPH[0]), 0, 1); w = w * w * (3 - 2 * w)
            o = a if o is None else (1 - w) * o + w * a
        # the loft's wing-root fairing (out to |y| 1.1, z 0.65) stops dead at s ~12.1, where the procedural
        # nacelle tops used to hide it: carry its last section aft, sinking 10 cm/m into the nacelle top (the
        # sheet keeps the top at that height through FS 557), so there is no step
        if s <= ROOT_HOLD: L_root = L[q].T.copy()
        # (2026-12-11: level for the first 35 cm: the sheet's nacelle deck is only full height by s 12.15, and a hold
        # sinking from the start sagged 2-3 cm between the collapsing loft and that deck, inboard of the fin root)
        # only over the wing-root band (|y| >= ~0.86): held level across the whole loft it stood above the spine,
        # which drops away aft of 11.85, as a blister ahead of the speed brake
        elif s < ROOT_HOLD + 1.15 and not GHOST:   # legacy only
            f = np.minimum(f, L_root + max(0.0, s - ROOT_HOLD - 0.35) * 0.10
                           + 0.3 * np.clip((0.86 - np.abs(Y)) / 0.06, 0.0, 1.0))
        if o is not None:
            o = smax(o, s - NOZ_END, 0.01)              # aft end of the nacelles (nozzles are separate parts)
            # smooth union around the hand-over: inside corners between loft and body become 4 cm fillets
            # (3 cm elsewhere: where the nacelle top meets the LEX underside at a shallow angle a plain min left
            # a sub-voxel wedge of air with a ragged edge)
            # (k steps were transverse lines across the deck: the base fillet now ramps 3 -> 4 cm over s 11.6-11.8 and
            # the LEX-underside growth fades out over s 11.5-11.8 instead of stopping at 11.8, 2026-12-11)
            k = 0.03 + 0.01 * float(np.clip((s - 11.6) / 0.2, 0.0, 1.0)) * (1.0 - float(np.clip((s - 12.9) / 0.25, 0.0, 1.0)))
            # (2026-12-11 pm: the 4 -> 3 cm drop at s 12.9 was a step; now a 25 cm ramp)
            # lower inboard corner of each nacelle, s 12.2-13.4: the sheet's nacelle bottom shrinks there and the loft's
            # lower body comes out through it; the two surfaces crossed in a 3-4 cm fillet that started as a pinched
            # notch and ran aft as a ragged crease (under_aft close-ups; under_clean photo shows a clean groove).
            # Fillet grows to ~11 cm there, faded in and out along s and across y/z so k stays smooth.
            wl = smooth_win(s, 12.15, 12.45, 13.05, 13.45)
            if wl > 0:
                # (kept inside the concave corner, |y| < 0.42 and above z -0.575: wider, it hung the nacelle bottom
                # line ~1 cm below the sheet at s 12.8-13.1)
                k = k + 0.07 * wl * (np.clip((-0.30 - Z) / 0.10, 0.0, 1.0) * np.clip((Z + 0.575) / 0.03, 0.0, 1.0)
                                     * np.clip((0.42 - np.abs(Y)) / 0.12, 0.0, 1.0))
            if lc is not None and s < 11.8:
                # the nacelle top meets the LEX underside in a concave crease: a 3 cm blend left it ~5 mm wide,
                # finer than any game mesh can follow (the reduced skin shaded it as a ragged line). Within
                # 15 cm of the underside the fillet grows to 8 cm (about 2 cm of corner rounding)
                wz = np.clip(1.0 - np.abs(Z - (lc - 0.03)) / 0.15, 0.0, 1.0) * (lc < 9.0)
                k = k + 0.05 * wz * (1.0 - float(np.clip((s - 11.5) / 0.3, 0.0, 1.0)))
            if GHOST: k = 0.05                         # OML pipeline: one fillet size everywhere, no local ramps
            if os.environ.get("CDBG") and abs(s - 9.15) < H / 2:
                np.savez(os.environ["CDBG"], o=o, f=f, lc=lc, L=L[q].T, Z=zs, Y=ys)
            f = smin(f, o, k)
        if TRIM:
            # the smoothed outer mold line replaces the composite. Ahead of the intake face the skin is the smoothed
            # NO-nacelle OML (same loft and LEX, no ghost nacelle ahead of s 9.30), blended in by a smooth weight of
            # t = s - (face position). Both fields are smooth, so the face, its outer edge and the diverter area ahead
            # of the splitter are smooth by construction. (2026-12-13: replaces max(f, L) clamps against the raw loft
            # in a zone around the nacelle; where two nearly coincident surfaces are intersected the boundary wanders
            # voxel to voxel, which was the ragged S rim ahead of the plate and the jagged LEX underside.)
            f = Sg[q].T.copy()
            if gS2 is not None and FWD_S[0] <= s <= FWD_S[1]:
                t = s - s_lip                                            # (NZ, 1)
                if LIPO is not None:
                    # above the lip top the face is set back REC_DEP (the slot under the LEX, "layered behind the
                    # inlet hole"): only a smooth shift of where the blend happens, outside the lip's outer D, above
                    # the duct centre, outboard of the splitter
                    _ss = lambda x: (lambda u: u * u * (3 - 2 * u))(np.clip(x, 0.0, 1.0))
                    r = _ss(LIPO / 0.04) * _ss((Z + 0.106) / 0.06) * _ss((np.abs(Y) - 0.62) / 0.05)
                    t = t - REC_DEP * r
                w = np.clip(-t / FACE_BAND, 0.0, 1.0); w = w * w * (3 - 2 * w)   # 1 ahead of the band, 0 at the face
                # the no-nacelle field is capped (smoothly) at FACE_CAP: inside the nacelle it is ~30 cm, which made the
                # face turn over in under a voxel (a knife edge that marched as a speckled line, b1). Capped, the face
                # at depth a into the wall sits where w = a / (a + cap): a bull-nose lip of ~cap radius. The zero set
                # of the field is unchanged by the cap.
                # the with-nacelle field's depth is capped the same way (b2 showed terraces on the lip face: the face
                # position follows the interior values, which carry the 3-voxel steps of the upward nacelle sweep).
                # With both capped at +-FACE_CAP the face is a plane (w = 0.5) with a FACE_CAP rounded edge, whatever
                # lies inside. Neither cap moves a zero set.
                f2 = smin(Sg2[q].T, np.full_like(f, FACE_CAP), 0.02)
                f = smax(f, np.full_like(f, -FACE_CAP), 0.02)
                f = f + w * (f2 - f)
        if s >= NOZ_CAV:
            # open nozzle ends: the cavity is inside the procedural tube by 12 mm AND inside the sheet body by
            # 12 mm, so it can never break out through the skin
            a = A[q].T if s <= NOZ_END - 0.03 else A_last
            cav = a + 0.012 if o is None else np.maximum(a + 0.012, o + 0.012)
            if not OML: f = np.maximum(f, -cav)
        # wing root: smooth union (3 cm fillet) with the stub; the stub is the wing's own level set, so outboard
        # of the fillet it lies on the wing surface and is hidden by / continued in the wing mesh
        # 2026-12-11: above the wing, from the LEX root aft to the TE, the fillet grows to 9 cm (about 2.5 cm of
        # corner rounding): at 3 cm the nacelle wall met the wing in a voxel-thin crease that the fairing left wavy,
        # and the top views showed it as a ragged diagonal line. Under the wing it stays 3 cm.
        # (2026-12-11: under the wing 3 -> 6 cm as well: at 3 cm the lower junction shaded as a sawtooth line)
        kw = 0.03 + (0.03 + 0.03 * np.clip((Z - 0.42) / 0.08, 0.0, 1.0)) * smooth_win(s, 9.3, 9.8, 12.2, 12.6)
        if not GHOST: f = smin(f, W[q].T, kw)
        # (TRIM: the plate is carried on aft of the raked face, to SP_END, buried in the body and cut by the duct;
        # ending it at LIP_TOP + 0.02 put its flat end proud of the face at the top corner and short of it at the raked
        # lower corner: two bumps where plate met lip, b5)
        sp = interp(SP_s, SP_st, s, hold=(SP_LE - 0.02, (SP_END if TRIM else LIP_TOP + 0.02))) if O_LO <= s <= O_HI else None
        if sp is not None and TRIM:
            # parts added after the smoothing must be smooth themselves: the plate is interpolated from digitised
            # sheet stations, so it gets the same lengthwise Gaussian as the OML there (sigma SP_SIG); its leading
            # edge is re-made below as a plane, so the blur does not round the plate's front off
            _sv, _sw = [], []
            for _d in np.arange(-3.0, 3.01, 0.5) * SP_SIG:
                _p = interp(SP_s, SP_st, s + _d, hold=(SP_LE - 0.02 - 4 * SP_SIG, SP_END + 4 * SP_SIG))
                if _p is not None: _sv.append(_p); _sw.append(np.exp(-0.5 * (_d / SP_SIG) ** 2))
            sp = sum(w_ * v_ for w_, v_ in zip(_sw, _sv)) / sum(_sw)
            sp = blur2(sp, SP_SIG_IN)                    # and within the section: no corner sharper than ~1.5 cm
            sp = smax(sp, s - SP_END + 0.05, 0.05)        # rounded aft end, inside the body
        if sp is not None:
            sp = smax(sp, s_le - s, 0.02)                    # leading edge: raked plane, edge rounded (1.2 -> 2 cm: ragged)
            # carried up 15 cm (swept upward) so its top runs into the LEX underside, as the photos show it
            # (front_ground, c_deck_launch); the sheet's plate stopped ~5 cm under the lowered LEX (2026-12-11)
            up = sp.copy()
            for kz in range(1, 22):                          # every voxel (steps of 3 left a staircase top edge)
                up[kz:] = np.minimum(up[kz:], sp[:-kz])
            sp = up
            if not OML: f = smin(f, sp, 0.05 if TRIM else 0.02)   # joins with the OML's one fillet size (k 0.05)
        # the duct also cuts whatever of the loft hangs into it
        d = interp(D_s, D_st, s, hold=(LIP_TOP - 0.05, FACE + 0.05))
        if d is not None and not OML:
            # lip v2: inner lip edge rounded ~2 cm near the face (k fades to a plain max by s 9.30, so the duct walls
            # aft, which come close to the skin under the LEX and at the plate, are untouched)
            k_in = 0.035 * float(np.clip((9.30 - s) / 0.25, 0.0, 1.0))
            hol = -smax(smax(d, s_lip - (FACE_BAND + 0.01 if gS2 is not None else 0.0) - s, 0.008), s - FACE, 0.01)
            f = smax(f, hol, k_in) if k_in > 1e-3 else np.maximum(f, hol)
        if c0 + q in (0, NS - 1): f[:] = BIG                  # close the window ends (hidden by the pieces)
        if os.environ.get("CDBG_S"):                     # debug: per-section fields at the listed s (comma list)
            for _s in os.environ["CDBG_S"].split(","):
                if abs(s - float(_s)) < H / 2:
                    np.savez(os.environ["CDBG_DIR"] + "/sec_%s.npz" % _s, f=f, L=L[q].T, W=W[q].T, Z=zs, Y=ys,
                             o=(o if o is not None else np.zeros(0)), A=A[q].T)
        F[q] = f.T
    # mirror the right half (y >= 0) onto the left: the jet is symmetric by definition, and the procedural
    # nacelle shell is not closed on its left tube (its level set read the left aft nacelle as outside)
    F[:, YNEG, :] = F[:, ::-1, :][:, YNEG, :]
    out_grid.copyFromArray(F, ijk=(i0 + c0, j0, k0), tolerance=0.0)
print("composite %.1f s" % (time.time() - t0))
pts, tris, quads = out_grid.convertToPolygons(isovalue=0.0, adaptivity=0.0)
print("window surface: %d verts, %d quads, %d tris" % (len(pts), len(quads), len(tris)))

# ---------------------------------------------------------------- mesh
pts = np.asarray(pts, np.float32); quads = np.asarray(quads, np.int32)
me = bpy.data.meshes.new("body")
me.vertices.add(len(pts)); me.vertices.foreach_set("co", pts.ravel())
me.loops.add(quads.size); me.loops.foreach_set("vertex_index", quads.ravel())
me.polygons.add(len(quads)); me.polygons.foreach_set("loop_start", np.arange(len(quads), dtype=np.int32) * 4)
me.update()
V = np.empty(len(me.vertices) * 3, np.float32); me.vertices.foreach_get("co", V)
sizes = np.empty(len(me.polygons), np.int32); me.polygons.foreach_get("loop_total", sizes)
loops = np.empty(len(me.loops), np.int32); me.loops.foreach_get("vertex_index", loops)
np.savez(out, V=V.reshape(-1, 3), sizes=sizes, loops=loops)
