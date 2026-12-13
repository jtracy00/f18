# Section signed-distance fields for the intake / nacelle rebuild, straight from the MDC LS 74-0171 scan.
# Usage: /usr/bin/python3 tools/blender/skin/composite_prep.py <out.npz> [preview.png]
#
# Why: the procedural nacelles were superellipse tubes 1.08 m tall at the intake and ~1.28 m out at s 10.6.
# The factory sheet (and NASA TP-3478 Fig. 4, which has the same proportions) draws a near-round D intake
# ~0.70 m tall (front view: centre y 0.85, z -0.15) and, from FS 442 aft, one boxy lower body with vertical
# outer walls at y ~1.08 and a flat bottom at z ~-0.53, the round duct inside it.
# Out: full-width 2D SDFs (metres, negative inside) on a (z, y) grid for
#   O  - outer solid of the intake / nacelle / lower body at sheet stations (FS 419 intake D .. FS 574.5)
#   D  - duct hollow (intake inner face .. engine face)
#   SP - splitter plate (FS 395, 407.5)
import sys, os
import numpy as np
from scipy import ndimage as ndi
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import sheetmask as SM
from loftsheet import refine, section

H = 0.007                                   # grid step (m), same as the Blender composite
YH = 1.50                                   # half width covered
Z0, Z1 = -0.85, 1.65
NY = int(round(YH / H)) + 1
ys = np.arange(-NY + 1, NY) * H             # full width, symmetric
zs = np.arange(Z0, Z1 + 1e-9, H)


def cell_dark(fs):
    x0, y0 = [(x, y) for f, x, y in SM.CELLS if f == fs][0]
    x0, y0 = refine(SM._dark, x0, y0)
    r = section(SM._dark, x0, y0, up=150, lex=fs < 390)
    b = r[2]
    return SM._dark[b[1]:b[3], b[0]:b[2]]


def sdf_on_grid(mask, c):
    """mask: half-section bool in the cell's pixel frame (column 0 at y = c['y0']); returns full-width SDF on
    (zs, ys). The half mask is mirrored about y = 0 first so the centreline is interior, not an edge."""
    px = c["px"]
    jc = int(round(-c["y0"] / px))                       # column of y = 0
    half = mask[:, jc:]
    full = np.concatenate([half[:, :0:-1], half], 1)     # mirrored, centre column shared
    pad = 60
    f = np.pad(full, pad)
    sd = (ndi.distance_transform_edt(~f) - ndi.distance_transform_edt(f)) * px
    # sample: pixel (i, j) centre of f is at z = z0 - (i - pad) * px, y = (j - pad - (half.shape[1] - 1)) * px
    I = (c["z0"] - zs[:, None]) / px + pad
    J = ys[None, :] / px + pad + (half.shape[1] - 1)
    return ndi.map_coordinates(sd, [np.broadcast_to(I, (len(zs), len(ys))), np.broadcast_to(J, (len(zs), len(ys)))],
                               order=1, mode="nearest").astype(np.float32)


def yz(c, mask):
    i, j = np.nonzero(mask)
    return c["y0"] + j * c["px"], c["z0"] - i * c["px"]


def hull_fill(m, c, ymin):
    """union of the mask with the convex hull of its part outboard of ymin and below z 0.25 (right half):
    fills the dents left by label teeth, leader lines and the launcher-fairing cut on the outer wall/bottom"""
    from scipy.spatial import ConvexHull
    from PIL import Image, ImageDraw
    Yp = c["y0"] + np.arange(m.shape[1]) * c["px"]; Zp = c["z0"] - np.arange(m.shape[0]) * c["px"]
    part = m & (Yp[None, :] > ymin) & (Zp[:, None] < 0.25)
    i, j = np.nonzero(part)
    if len(i) < 10: return m
    P = np.stack([j, i], 1).astype(float); hv = P[ConvexHull(P).vertices]
    im = Image.new("1", (m.shape[1], m.shape[0]), 0)
    ImageDraw.Draw(im).polygon([tuple(q) for q in hv], fill=1)
    h = np.array(im, bool) & (Yp[None, :] > ymin) & (Zp[:, None] < 0.25)
    return m | h


PLATE = {}
# inlet lip: circle fitted to the sheet's front view (both sides agree to 2 mm, 91% of a 240 deg arc on the ink;
# tools/blender/README.md "inlet"), and the lip wall thickness
# LIP_T 3 -> 2 cm (2026-12-11): head-on photo front_ground shows a ~5 cm light rim at the lip including its rounding;
# at 3 cm + 1.2 cm rounding ours read as a thick bell around a pinched throat
INLET_C, INLET_R, LIP_T = (0.862, -0.106), 0.330, 0.020


def plate_out(z, fs=407.5):
    """y of the splitter plate's outer face at height z (cell fit at FS 407.5, the station nearest the lip)"""
    cf, ztop, st, ytop, th = PLATE[fs]
    yc = np.where(z <= ztop, np.polyval(cf, z), ytop + st * (z - ztop))
    return yc + th / 2


# D-shaped mouth (2026-12-12 night, user: "the inlets extend pretty much all the way up to the wing ... more of a D
# shape"; side_ground shows the lip's top edge right under the LEX, front_ground the lit duct roof above the round
# throat). The circle above stays for the bottom and the outboard side below its centre (it matches front_ground
# there to a few px); above the centre the outboard wall runs straight up and the top follows the LEX underside,
# measured on the skin just ahead of the face (s 8.88: z 0.355 at |y| 0.80 -> 0.443 at 1.20), less the lip.
MOUTH_YO = 1.192                      # outboard wall of the lip (nacelle outer wall at the face: 1.19-1.20)
MOUTH_R = 0.20                        # outer radius of the upper outboard corner
LEXU = lambda y: 0.355 + 0.22 * (y - 0.80)   # LEX underside ahead of the face
MOUTH_TOPGAP = 0.035                  # outer lip top sits this far under the LEX underside
# Lip v2 (2026-12-12 late, user: "the lip looks too thin and sharp ... round it", photo swiss_port34 + front_ground
# back-projected on the face plane): the outer lip top is 3-3.5 cm under the LEX with a shadowed recess above it (the
# set-back "bridge"), the dark opening's roof is at z 0.25 (not at the LEX), the lip reads ~4.4 cm thick at the
# outboard side and ~9-10 cm across the top (its rounded nose plus the lit roof). So the hollow is the outer D inset
# by LIP_S at the sides and bottom, growing to LIP_S + LIP_TOPX across the top; composite.py rounds both lip edges and
# sets the face back above the lip top (LIPO, the outer outline, is saved for that).
LIP_S, LIP_TOPX = 0.040, 0.045


def lip_inset(Zg):
    u = np.clip((Zg + 0.05) / 0.35, 0, 1)
    return LIP_S + LIP_TOPX * u * u * (3 - 2 * u)


def mouth_outer(Yg, Zg, top_drop=0.0, yo=None):
    """2D signed distance (approx.) to the outer lip outline: circle below, rounded box above its centre"""
    circ = np.hypot(Yg - INLET_C[0], Zg - INLET_C[1]) - INLET_R
    sl = 0.22; nrm = np.sqrt(1 + sl * sl)
    q1 = Yg - ((MOUTH_YO if yo is None else yo) - MOUTH_R)
    q2 = (Zg - (LEXU(Yg) - MOUTH_TOPGAP - top_drop)) / nrm + MOUTH_R
    box = np.hypot(np.maximum(q1, 0), np.maximum(q2, 0)) + np.minimum(np.maximum(q1, q2), 0) - MOUTH_R
    # circle below its centre, box above (the box's outboard wall is the circle's tangent there at MOUTH_YO =
    # 0.862 + 0.330), picked by height rather than a smooth union: the union bulged where the two met, which read as a
    # kink on the lip's outboard inner wall (only the zero contour is used, smoothed by smooth_outline_sdf)
    return np.where(Zg < INLET_C[1], circ, box)


def smooth_outline_sdf(fn, sig=0.04):
    """exact signed distance on (|y|, z) to the zero contour of fn(Y, Z), after smoothing that contour along its
    arc length (periodic Gaussian, sig m): the circle / box pieces of mouth_outer meet with a hard cut above the
    circle centre, which left a kink on the lip's outboard inner wall (lip v2 raw render, 2026-12-12 late)"""
    import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
    from matplotlib.path import Path
    from scipy.spatial import cKDTree
    gy = np.linspace(0.30, 1.50, 1201); gz = np.linspace(-0.70, 0.70, 1401)
    F = fn(gy[None, :], gz[:, None])
    cs = plt.contour(gy, gz, F, [0]); segs = cs.allsegs[0]; plt.close("all")
    P = max(segs, key=len)
    if np.hypot(*(P[0] - P[-1])) > 1e-3: raise RuntimeError("mouth outline not closed")
    P = P[:-1]
    sl = np.r_[0, np.cumsum(np.hypot(*np.diff(np.vstack([P, P[:1]]), axis=0).T))]
    L = sl[-1]; n = int(L / 0.002); u = np.linspace(0, L, n, endpoint=False)
    Q = np.stack([np.interp(u, sl, np.r_[P[:, k], P[0, k]]) for k in (0, 1)], 1)
    k = np.fft.fftfreq(n, d=L / n); g = np.exp(-0.5 * (2 * np.pi * k * sig) ** 2)
    Q = np.real(np.fft.ifft(np.fft.fft(Q, axis=0) * g[:, None], axis=0))
    tree = cKDTree(Q); path = Path(Q)
    def sdf(Yg, Zg):
        Yb, Zb = np.broadcast_arrays(Yg, Zg); G = np.stack([Yb.ravel(), Zb.ravel()], 1)
        d, _ = tree.query(G); ins = path.contains_points(G)
        return np.where(ins, -d, d).reshape(Yb.shape)
    return sdf


def smin_np(a, b, k):
    h = np.clip(k - np.abs(a - b), 0, None) / k
    return np.minimum(a, b) - h * h * k * 0.25


def inlet_sdfs(top_drop=0.0):
    """outer solid and duct hollow of the inlet face (full width): the D mouth, its inboard side closed by
    the splitter's outer face (the real inlet's inner wall is the plate), corners rounded 2 cm"""
    Yg, Zg = np.abs(ys)[None, :], zs[:, None]
    o = smooth_outline_sdf(lambda y, z: np.maximum(mouth_outer(y, z, top_drop), 0.45 - y))(Yg, Zg)
    # inboard: the plate face, corners rounded ~6 cm (k 0.10; at 2 cm the top- and bottom-inboard corners were sharp)
    d = smax_np(o + lip_inset(Zg), plate_out(Zg) - Yg, 0.10)
    return o.astype(np.float32), d.astype(np.float32)


def smax_np(a, b, k):
    h = np.clip(k - np.abs(a - b), 0, None) / k
    return np.maximum(a, b) + h * h * k * 0.25


def splitter_sdf(fs, c):
    """the boundary-layer splitter plate as a smooth constant-thickness plate. The cell is hole-filled (plate,
    diverter gap and fuselage side run together), so the plate is taken from the ink instead: the thin white
    region enclosed by its two outline strokes (below the WL line), centre per row fitted with a cubic y(z),
    thickness the median row width across the plate. Returns the full-width SDF on (zs, ys)."""
    x0, y0 = [(x, y) for f, x, y in SM.CELLS if f == fs][0]
    x0, y0 = refine(SM._dark, x0, y0)
    b = section(SM._dark, x0, y0, up=150, lex=False)[2]
    d = SM._dark[b[1]:b[3], b[0]:b[2]]
    px = c["px"]; Yc = c["y0"] + np.arange(d.shape[1]) * px; Zc = c["z0"] - np.arange(d.shape[0]) * px
    lab, n = ndi.label(~d)
    best = None
    for k in range(1, n + 1):
        i, j = np.nonzero(lab == k)
        if not (15 < len(i) < 3000) or Yc[j].min() < 0.40 or Zc[i].min() > -0.30: continue
        if best is None or Zc[i].min() < best[0]: best = (Zc[i].min(), i, j)
    _, i, j = best
    rows = np.unique(i)
    zr = Zc[rows]; yr = np.array([Yc[j[i == r]].mean() for r in rows]); wr = np.array([(i == r).sum() for r in rows]) * px
    # near the top the strokes open out where the plate meets the diverter roof: plate rows only
    ok = wr <= 1.4 * np.median(wr[zr < np.median(zr)])
    zr, yr, wr = zr[ok], yr[ok], wr[ok]
    cf = np.polyfit(zr, yr, 3)
    slope = np.polyval(np.polyder(cf), zr)
    th = float(np.median(wr / np.sqrt(1 + slope ** 2))) + 2 * px          # + the two ink strokes
    ztop = zr.max(); st = np.polyval(np.polyder(cf), ztop); ytop = np.polyval(cf, ztop)
    zz = np.linspace(zr.min() + th / 2, 0.34, 400)
    yy = np.where(zz <= ztop, np.polyval(cf, zz), ytop + st * (zz - ztop))   # straight on into the LEX underside
    P = np.stack([yy, zz], 1)
    G = np.stack(np.broadcast_arrays(np.abs(ys)[None, :], zs[:, None]), -1).reshape(-1, 2)
    from scipy.spatial import cKDTree
    dd, _ = cKDTree(P).query(G)
    print("splitter FS %.1f: thickness %.1f cm, y %.3f..%.3f, z %.3f..%.3f, fit rms %.1f mm" % (
        fs, th * 100, yy.min(), yy.max(), zz.min(), zz.max(), np.sqrt(((np.polyval(cf, zr) - yr) ** 2).mean()) * 1e3))
    PLATE[fs] = (cf, ztop, st, ytop, th)
    return (dd - th / 2).reshape(len(zs), len(ys)).astype(np.float32)


def keep_largest(m):
    lab, n = ndi.label(m)
    if n <= 1: return m
    s = ndi.sum(m, lab, range(1, n + 1)); return lab == 1 + int(np.argmax(s))


cells = {c["FS"]: c for c in SM.cells(390, 680)}
O, D, SP = [], [], []
for fs, c in sorted(cells.items()):
    # FS 544 (s 12.26): the sheet cell is misread (deck top z 0.33-0.53 against 0.80-0.82 at FS 534 and 557.5).
    # Fairing it in sank the body 22 cm over s 11.85-12.7, which the MORPH hand-over carried into the skin as a
    # 3-5 cm trough then a 5.6 cm ledge across the deck ahead of the tails (seen in the shaded review renders).
    if fs == 544.0: continue
    body = c["body"].copy()
    Y, Zz = np.meshgrid(c["y0"] + np.arange(body.shape[1]) * c["px"], c["z0"] - np.arange(body.shape[0]) * c["px"])
    body &= Zz > -0.597                                  # cell label, leader, launcher fairing tips (outline bottom is -0.588)
    if fs >= 462: body &= ~((Y > 1.10) & (Zz < -0.25))   # missile-launcher fairings on the lower outer corner
    if fs in (395.0, 407.5):
        SP.append((c["s"], splitter_sdf(fs, c), fs)); continue
    if fs == 419.0:
        # the inlet face from the front-view lip circle and the splitter face (the FS 419 cell runs the lobe into
        # the LEX and the fuselage side, and cutting it free there left a flat-topped, flat-sided box)
        o_in, d_in = inlet_sdfs()
        # recess outline: the outer D with its outboard side 2.5 cm outside the nacelle wall (1.194-1.21 over the
        # set-back depth, measured on oml_s), so the set-back never shaves the wall, only the band over the lip top and
        # the rounded upper outboard corner
        LIPO_ = smooth_outline_sdf(lambda y, z: np.maximum(mouth_outer(y, z, yo=1.22), 0.45 - y))(np.abs(ys)[None, :], zs[:, None]).astype(np.float32)
        # outer body: the lip circle as before (the composite sweeps the nacelle wall straight up into the LEX, so
        # the outer mold line is unchanged); only the hollow takes the D mouth
        Yg_, Zg_ = np.abs(ys)[None, :], zs[:, None]
        o_in = (np.hypot(Yg_ - INLET_C[0], Zg_ - INLET_C[1]) - INLET_R).astype(np.float32)
        O.append((c["s"], o_in, fs))
        # the roof steps down from the D mouth to the round duct behind it: half way at this station, so the duct
        # ceiling slopes down over ~0.5 m (a lit, forward-facing roof as in front_ground), not a lip-deep shelf
        _, d_mid = inlet_sdfs(top_drop=0.015)
        LIPO = LIPO_.copy()                                 # outer D outline at the face (for the recess above the lip)
        print("inlet: FS 419 at s %.3f" % c["s"])
        D.append((8.90, d_in, "lip")); D.append((c["s"], d_mid, fs))
        continue
    # FS 431..462: the tops carry the F-18A LEX slot, so these stop at z 0.30 and the outer wall is carried
    # straight up; the composite caps it at the loft's LEX underside (outer wall meets it, no shelf)
    if fs >= 470.0:
        # aft of the LEX slot the drawn tops are real (they match the traced sections): keep them
        disk = np.hypot(*np.mgrid[-3:4, -3:4]) <= 3
        body = keep_largest(ndi.binary_opening(body, structure=disk))
        body = hull_fill(body, c, 0.45)
        O.append((c["s"], sdf_on_grid(body, c), fs))
        if fs in (470.5, 478.5, 488.0):
            du = SM.duct(c, cell_dark(fs))
            if du is not None: D.append((c["s"], sdf_on_grid(du, c), fs))
        continue
    body &= Zz < 0.30
    zc, yc = Zz[:, 0], Y[0]
    # outer wall line fitted over z -0.10..0.27 (it leans in slightly) and carried on upward, so the extrusion
    # continues the wall with no notch where it starts
    band = np.nonzero((zc > -0.10) & (zc < 0.27))[0]
    wz = np.array([zc[r] for r in band if body[r].any()]); wy = np.array([yc[np.nonzero(body[r])[0].max()] for r in band if body[r].any()])
    a1, a0 = np.polyfit(wz, wy, 1)
    a1, a0 = np.polyfit(wz[np.abs(wy - (a1 * wz + a0)) < 0.02], wy[np.abs(wy - (a1 * wz + a0)) < 0.02], 1)   # refit w/o outliers
    up = np.nonzero((zc >= 0.12) & (zc < 0.75))[0]
    for r in up:
        body[r] |= (yc > 0.50) & (yc <= a0 + a1 * min(zc[r], 0.30))
    # strip thin strokes: label teeth along the bottom, wing-root stubs, leader lines (anything < ~5 cm thick)
    disk = np.hypot(*np.mgrid[-3:4, -3:4]) <= 3
    body = keep_largest(ndi.binary_opening(body, structure=disk))
    body = hull_fill(body, c, 0.45)
    O.append((c["s"], sdf_on_grid(body, c), fs))
    if fs in (431.0, 470.5, 478.5, 488.0):
        du = SM.duct(c, cell_dark(fs))
        if du is not None: D.append((c["s"], sdf_on_grid(du, c), fs))

def fair_stack(st_s, st, knot=0.30, lam=0.02, wts=None, sig=0.015, ds=0.035):
    """penalised cubic B-spline fit along s of each grid point's SDF (stations that disagree are faired, not
    interpolated: memory rule 'fair measured keys'), after a 2D Gaussian blur of sigma sig (pixel teeth).
    Returns dense stations every ds and the fitted values there."""
    from scipy.interpolate import BSpline
    st_s = np.asarray(st_s, float)
    st = np.stack([ndi.gaussian_filter(x, sig / H) for x in st]).reshape(len(st), -1)
    a, b = st_s[0], st_s[-1]
    nk = max(int(np.ceil((b - a) / knot)), 1)
    inner = np.linspace(a, b, nk + 1)
    kn = np.r_[[a] * 3, inner, [b] * 3]
    nb = len(kn) - 4
    B = BSpline.design_matrix(st_s, kn, 3).toarray()
    W = np.ones(len(st_s)) if wts is None else np.asarray(wts, float)
    Dm = np.diff(np.eye(nb), 2, axis=0)
    A = B.T @ (W[:, None] * B) + lam * Dm.T @ Dm
    coef = np.linalg.solve(A, B.T @ (W[:, None] * st))
    s_new = np.arange(a, b + 1e-9, ds); s_new[-1] = min(s_new[-1], b)
    F = (BSpline.design_matrix(s_new, kn, 3).toarray() @ coef).reshape(len(s_new), len(zs), len(ys))
    fit = (B @ coef).reshape(len(st_s), len(zs), len(ys)); raw = st.reshape(fit.shape)
    for s_, f_, r_ in zip(st_s, fit, raw):
        m = np.abs(r_) < 0.01
        print("  fair s %5.2f: |fit-raw| near surface  mean %.1f mm  max %.1f mm" % (s_, np.abs(f_ - r_)[m].mean() * 1e3, np.abs(f_ - r_)[m].max() * 1e3))
    return s_new, F.astype(np.float32)


O_w = [6.0 if o[2] == 419.0 else 1.0 for o in O]           # keep the intake D (lip) close to the sheet
print("O fair"); Of_s, Of = fair_stack([o[0] for o in O], [o[1] for o in O], wts=O_w)
Ds = [d for d in D if d[0] > 8.95]                          # lip copy is a hold, not a station
print("D fair"); Df_s, Df = fair_stack([d[0] for d in Ds], [d[1] for d in Ds], knot=0.45, wts=[4.0] + [1.0] * (len(Ds) - 1))
# Diffuser (2026-12-11): the traced duct circles kept the area at 0.25-0.30 m2 from the lip to the engine face, so
# behind the thin lip the duct looked like a throat opening into a chamber. A subsonic inlet diffuses smoothly from the
# lip to the face (F404 face ~0.71 m across, ~0.39 m2): grow the hollow by up to 4.5 cm towards the face, never
# thinning the nacelle wall below 2 cm (the original hollow is never reduced).
FACE_S = 10.75
for k, s_ in enumerate(Df_s):
    if s_ <= 9.10: continue
    u = min(1.0, (s_ - 9.10) / (FACE_S - 9.10)); g = 0.045 * u * u * (3 - 2 * u)
    o_near = Of[int(np.argmin(np.abs(Of_s - s_)))]
    Df[k] = np.minimum(Df[k], np.maximum(Df[k] - g, o_near + 0.02))
for s_, d_ in zip(Df_s[::8], Df[::8]):
    m = (d_ < 0) & (ys[None, :] > 0)
    print("  duct s %.2f area %.3f m2" % (s_, m.sum() * H * H))
np.savez(sys.argv[1], H=H, ys=ys, zs=zs,
                    O_s=Of_s, O=Of, O_raw_s=np.array([o[0] for o in O]),
                    D_s=np.r_[8.90, Df_s], D=np.concatenate([D[0][1][None], Df]),
                    SP_s=np.array([p[0] for p in SP]), SP=np.stack([p[1] for p in SP]), LIPO=LIPO)
for (s_, o, fs) in O:
    m = (np.abs(ys) > 0.3) & (np.abs(ys) < 1.0)
    inside = o[:, m] < 0
    zb = zs[np.argmax(inside.any(1))]
    yo = ys[(o < 0).any(0)].max()
    print("FS %6.1f s %5.2f  bottom z %.3f  max y %.3f" % (fs, s_, zb, yo))
print("O stations", [o[2] for o in O]); print("duct", [d[2] for d in D]); print("splitter", [p[2] for p in SP])

if len(sys.argv) > 2:
    from PIL import Image
    tiles = []
    for (s, o, fs) in O + SP:
        rgb = np.full(o.shape + (3,), 255, np.uint8)
        rgb[o < 0] = (170, 200, 240)
        for (sd_, dd, _) in D:
            if abs(sd_ - s) < 1e-3: rgb[dd < 0] = (240, 140, 60)
        rgb[np.abs(o) < H] = (0, 0, 0)
        rgb[:, len(ys) // 2] = (200, 0, 0); rgb[np.argmin(np.abs(zs - 0.0))] = (200, 0, 0)
        tiles.append(Image.fromarray(rgb[::-1]).resize((len(ys) // 2, len(zs) // 2)))
    W, Ht = tiles[0].size; cols = 6
    S = Image.new("RGB", (W * cols, Ht * ((len(tiles) + cols - 1) // cols)), "white")
    for i, t in enumerate(tiles): S.paste(t, ((i % cols) * W, (i // cols) * Ht))
    S.save(sys.argv[2])
