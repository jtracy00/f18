# Smooth the outer mold line as ONE surface: the lengthwise low-pass that makes the fused body lump-free by construction.
# Usage: blender -b -P tools/blender/skin/oml_smooth.py -- <oml.npz> <comp.npz> <out.npz> <out.vdb>
#
# composite.py (COMP_OML=1) gives the outer mold line: fuselage loft + LEX + nacelles (ghost-extended ahead of the
# intake, no duct, no lip, no wing stub, no splitter). Every lump, dimple and notch that survived the old pipeline was
# shorter along s than the shapes the aircraft is actually lofted with (sections that change over metres), so the
# signed distance field is low-passed along s with a Gaussian of sigma(s) (OML_SIGMA, piecewise linear in s): within a
# section nothing is blurred (corners, LEX edges and the nacelle walls stay as built), along s anything shorter than
# ~2.5 sigma is gone. Short along-s features that are real (nose cap, nozzle ends) get a small sigma there; the intake
# face, duct and splitter are cut in afterwards (composite.py COMP_TRIM), so they are never blurred.
# Writes the smoothed surface (npz, quads) and the smoothed grid (.vdb, for the trim pass).
import bpy, sys, os, time
import numpy as np
import openvdb as vdb

src, comp, out, out_vdb = sys.argv[sys.argv.index("--") + 1:][:4]
C = np.load(comp)
H = float(C["H"]); ys = C["ys"]; zs = C["zs"]
# sigma (m) against s (m): small at the nose cap and the nozzle ends, large over the box-like centre body
SIG = os.environ.get("OML_SIGMA", "0:0.005,1.2:0.01,2.6:0.05,8.4:0.06,9.4:0.16,14.6:0.16,15.2:0.02,16.4:0.02")
sig_s = np.array([[float(v) for v in kv.split(":")] for kv in SIG.split(",")])
SIG_IN = float(os.environ.get("OML_SIGMA_IN", 0.025))
SIG_IN_LOW = float(os.environ.get("OML_SIGMA_IN_LOW", 0.05))
IN_S = np.array([[8.95, 0.0], [9.25, 1.0], [15.0, 1.0], [15.3, 0.0]])    # in-section blur weight along s
IN_ALL = np.array([[11.0, 0.0], [11.4, 1.0]])                            # ... and over the whole section (not only z < 0.2)
# Over-wing shoulder (2026-12-13): aft of the LEX-wing junction (s ~9.2) the LEX's outer edge ran on as a sharp corner
# 5 cm above the wing top to s ~11.4 ("the line on the body over the wing"). The real body side there is a broad
# round shoulder into the wing. Same in-section Gaussian as aft of s 11.4, with a larger sigma, ramped in once the
# LEX blade has merged (s 9.15-9.45, a blur would erode the blade ahead of that) and out into the sigma-IN region.
SIG_SH = float(os.environ.get("OML_SIGMA_SH", 0.06))
SH_S = np.array([[float(v) for v in kv.split(":")] for kv in os.environ.get("OML_SH_S", "9.15:0,9.45:1,11.5:1,12.3:0").split(",")])
# lower body (below z 0, blended in over z 0.10 .. -0.10): the nacelle bottoms, keel and the shoulder lines between
# them are long, nearly straight prisms from behind the intake to the nozzles, so they get a much longer sigma
# (anything that wanders sideways over less than ~1 m is a digitising/compositing error, not the aircraft)
SIG_LO = os.environ.get("OML_SIGMA_LO", "0:0.005,1.2:0.01,2.6:0.05,8.4:0.06,9.1:0.06,9.9:0.40,14.1:0.40,14.7:0.16,15.2:0.02,16.4:0.02")
sig_lo_s = np.array([[float(v) for v in kv.split(":")] for kv in SIG_LO.split(",")])
LEVELS = [0.0, 0.03, 0.08, 0.16, 0.40]                 # blurred copies; per-s blend between the two bracketing levels

# Contour edits: a JSON list of {"name", "s": [s_start, s_end], "ramp": m, "yz": [y, z], "r": m, "d": m}. Inside
# s_start..s_end (raised-cosine ramps of length ramp at both ends) and within r of (|y|, z) in the section (raised-
# cosine falloff), the surface moves outward by d (negative: inward). Every edit is smooth by construction, so a
# photo mismatch is fixed by naming the region and the amount, never by hand-sculpting. Keep edits broad (r >= 10 cm,
# ramps >= 30 cm): a narrow edit is a bump.
EDITS = []
if os.environ.get("OML_EDITS") and os.path.exists(os.environ["OML_EDITS"]):
    import json
    EDITS = json.load(open(os.environ["OML_EDITS"]))
    print("contour edits: %s" % ", ".join(e["name"] for e in EDITS))


def _win(x, se, ramp):
    a0, b1 = se[0] - ramp, se[1] + ramp
    if x <= a0 or x >= b1: return 0.0
    if x < se[0]: u = (x - a0) / ramp; return 0.5 - 0.5 * np.cos(np.pi * u)
    if x > se[1]: u = (b1 - x) / ramp; return 0.5 - 0.5 * np.cos(np.pi * u)
    return 1.0


d = np.load(src)
V = d["V"].astype(np.float32); sizes = d["sizes"]; loops = d["loops"]
assert (sizes == 4).all()
xf = vdb.createLinearTransform(voxelSize=H)
BAND = 40
t0 = time.time()
g = vdb.FloatGrid.createLevelSetFromPolygons(V, quads=loops.reshape(-1, 4).astype(np.int32), transform=xf, halfWidth=BAND)
print("level set %.1f s" % (time.time() - t0))
S0, S1 = float(V[:, 0].min()) - 0.05, float(V[:, 0].max()) + 0.05
i0 = int(np.floor(S0 / H)); i1 = int(np.ceil(S1 / H))
j0 = int(round(ys[0] / H)); k0 = int(round(zs[0] / H))
NS, NY, NZ = i1 - i0 + 1, len(ys), len(zs)
s_ax = (np.arange(NS) + i0) * H


def box3_axis0(a, sigma_vox, axis=0):
    """Gaussian along an axis as three box filters (cumsum); edges clamped"""
    if sigma_vox < 0.3: return a
    if axis: return np.moveaxis(box3_axis0(np.moveaxis(a, axis, 0), sigma_vox), 0, axis)
    w = int(round(np.sqrt(12.0 * sigma_vox ** 2 / 3.0 + 1.0)))
    w += (w + 1) % 2                                   # odd
    r = w // 2
    for _ in range(3):
        p = np.concatenate([np.repeat(a[:1], r + 1, 0), a, np.repeat(a[-1:], r, 0)], 0).astype(np.float64)
        c = np.cumsum(p, 0)
        a = ((c[w:] - c[:-w]) / w).astype(np.float32)
    return a


BG = BAND * H
outg = vdb.FloatGrid(background=BG); outg.transform = xf
halo = int(3 * max(LEVELS) / H) + 4
CH = 128
sig_ax = np.interp(s_ax, sig_s[:, 0], sig_s[:, 1]); sig_lo_ax = np.interp(s_ax, sig_lo_s[:, 0], sig_lo_s[:, 1])
zlo = np.clip((0.10 - zs) / 0.20, 0, 1).astype(np.float32)   # 1 below z -0.10, 0 above z 0.10
# OML_SRANGE "s0,s1": smooth only chunks overlapping s0..s1 (the trim pass reads this grid only there), e.g. the
# no-nacelle OML used ahead of the intake face
SR = [float(v) for v in os.environ["OML_SRANGE"].split(",")] if os.environ.get("OML_SRANGE") else None
for c0 in range(0, NS, CH):
    n = min(CH, NS - c0)
    if SR and (s_ax[c0 + n - 1] < SR[0] or s_ax[c0] > SR[1]): continue
    a0 = max(0, c0 - halo); a1 = min(NS, c0 + n + halo)
    A = np.empty((a1 - a0, NY, NZ), np.float32); g.copyToArray(A, ijk=(i0 + a0, j0, k0))
    # copyToArray leaves voxels outside the narrow band at the background (+BG outside); inactive interior voxels
    # carry -BG once the level set is signed-flood-filled (createLevelSetFromPolygons does that)
    blur = [box3_axis0(A, L / H) for L in LEVELS]
    F = np.empty((n, NY, NZ), np.float32)
    for q in range(n):
        qq = c0 + q - a0
        def at(sg):
            k = int(np.clip(np.searchsorted(LEVELS, sg) - 1, 0, len(LEVELS) - 2))
            t = float(np.clip((sg - LEVELS[k]) / (LEVELS[k + 1] - LEVELS[k]), 0, 1))
            return (1 - t) * blur[k][qq] + t * blur[k + 1][qq]
        up, lo = at(sig_ax[c0 + q]), at(sig_lo_ax[c0 + q])
        F[q] = up + zlo[None, :] * (lo - up)
    # within the section: a Gaussian of SIG_IN across y and z, blended in by w(s, z): the lower body behind the
    # intake face (nacelle bottoms, keel, the diverter groove fairing out) and the whole section aft of the LEX, where
    # there is no thin blade to erode (a blur of sigma removes a plate thinner than ~2 sigma)
    if SIG_IN > 0:
        wq = np.array([np.interp(s_ax[c0 + q], IN_S[:, 0], IN_S[:, 1]) for q in range(n)])
        wl = np.array([np.interp(s_ax[c0 + q], IN_ALL[:, 0], IN_ALL[:, 1]) for q in range(n)])
        sh = np.array([np.interp(s_ax[c0 + q], SH_S[:, 0], SH_S[:, 1]) for q in range(n)]) if SIG_SH > 0 else np.zeros(n)
        zr = np.clip((0.30 - zs) / 0.10, 0, 1)                       # 1 below z 0.20, 0 above z 0.30
        if wq.max() > 0:
            # lower body: SIG_IN_LOW (nacelle bottoms into the keel, the diverter groove fairing out behind the lip);
            # the rest of the section aft of the LEX: SIG_IN
            Wl = wq[:, None] * zr[None, :]
            Wa = wq[:, None] * np.maximum(wl, sh)[:, None] * (1 - zr[None, :])
            Bl = box3_axis0(box3_axis0(F, SIG_IN_LOW / H, 1), SIG_IN_LOW / H, 2)
            Ba = box3_axis0(box3_axis0(F, SIG_IN / H, 1), SIG_IN / H, 2)
            if sh.max() > 0:
                Bs = box3_axis0(box3_axis0(F, SIG_SH / H, 1), SIG_SH / H, 2)
                Ba = Ba + sh[:, None, None] * (Bs - Ba)
            F = F + Wl[:, None, :] * (Bl - F) + Wa[:, None, :] * (Ba - F)
    # contour edits (OML_EDITS): smooth pushes/pulls, mirrored, applied to the smoothed field
    for e in EDITS:
        ws = np.array([_win(s_ax[c0 + q], e["s"], e.get("ramp", 0.5)) for q in range(n)], np.float32)
        if ws.max() <= 0: continue
        cy, cz = e["yz"]; r = e["r"]
        dd = np.sqrt((np.abs(ys)[:, None] - abs(cy)) ** 2 + (zs[None, :] - cz) ** 2) / r
        wyz = np.where(dd < 1, 0.5 * (1 + np.cos(np.pi * np.minimum(dd, 1))), 0).astype(np.float32)
        F = F - float(e["d"]) * ws[:, None, None] * wyz[None]
    outg.copyFromArray(F, ijk=(i0 + c0, j0, k0), tolerance=0.0)
print("smoothed %.1f s (sigma %s)" % (time.time() - t0, SIG))
outg.name = "oml"
vdb.write(out_vdb, grids=[outg])
pts, tris, quads = outg.convertToPolygons(isovalue=0.0, adaptivity=0.0)
pts = np.asarray(pts, np.float32); quads = np.asarray(quads, np.int32)
print("smoothed surface: %d verts, %d quads, %d tris" % (len(pts), len(quads), len(tris)))
np.savez(out, V=pts, sizes=np.full(len(quads), 4, np.int32), loops=quads.ravel())
