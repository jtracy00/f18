# Stage 2 of the fuselage skin rebuild: thin-plate fairing along the normal.
# Usage: /usr/bin/python3 tools/blender/skin/fair.py <in.npz> <out.npz> [cutoff_m=0.60] [edge_r_m=0.03] [edge_cutoff_m=0.05]
#
# Each vertex may only move along its normal, by t. We minimise
#     sum_i |(L x)_i|^2  +  sum_i w_i t_i^2,      x = x0 + n t
# where L is the umbrella Laplacian (a discrete curvature), so the solution is a low-pass filter on the shape:
# a bump of wavelength Lambda keeps the fraction w / (w + lam^2), lam = (2 pi h / Lambda)^2 (h = edge length).
# w is set from the cutoff wavelength (half kept). Ripples, the stair noise of the voxel surface and short
# kinks go; the fuselage's own curvature (wavelengths of metres) is kept to well under a millimetre.
# Sharp convex edges (LEX leading edge, intake lips: radius under edge_r) get a short cutoff (edge_cutoff) so they
# stay crisp but lose the voxel staircase; concave creases are left free, which rounds them into small fillets (as the real junctions are).
import sys, time
import numpy as np
import scipy.sparse as sp
from scipy.sparse.linalg import cg

src, dst = sys.argv[1], sys.argv[2]
cutoff = float(sys.argv[3]) if len(sys.argv) > 3 else 0.60
edge_r = float(sys.argv[4]) if len(sys.argv) > 4 else 0.03
edge_cut = float(sys.argv[5]) if len(sys.argv) > 5 else 0.05
d = np.load(src)
V0, sizes, loops = d["V"].astype(np.float64), d["sizes"], d["loops"]
starts = np.concatenate([[0], np.cumsum(sizes)[:-1]])

# keep only the outer skin: where two source skins ran within a few mm of each other (the aft nacelle tube is
# built 2 mm inside the loft), the voxel union leaves thin inner sheets that z-fight with the outside
from scipy.sparse.csgraph import connected_components
_n = np.arange(len(loops)) + 1; _n[starts + sizes - 1] = starts
_, lab = connected_components(sp.coo_matrix((np.ones(len(loops)), (loops, loops[_n])), shape=(len(V0),) * 2), directed=False)
main = np.argmax(np.bincount(lab))
keepf = lab[loops[starts]] == main
if not keepf.all():
    kl = np.repeat(keepf, sizes)
    used = np.unique(loops[kl]); remap = -np.ones(len(V0), np.int64); remap[used] = np.arange(len(used))
    print(f"dropped {int((~keepf).sum())} faces in {len(np.unique(lab)) - 1} inner shells")
    V0, loops, sizes = V0[used], remap[loops[kl]].astype(np.int32), sizes[keepf]
    starts = np.concatenate([[0], np.cumsum(sizes)[:-1]])
n = len(V0)

# ---- edges (each polygon's consecutive loop pairs)
nxt = np.arange(len(loops)) + 1
ends = starts + sizes
nxt[ends - 1] = starts
E = np.stack([loops, loops[nxt]], 1)
E = np.unique(np.sort(E, 1), axis=0)
h = np.linalg.norm(V0[E[:, 0]] - V0[E[:, 1]], axis=1).mean()
A = sp.coo_matrix((np.ones(2 * len(E)), (np.r_[E[:, 0], E[:, 1]], np.r_[E[:, 1], E[:, 0]])), shape=(n, n)).tocsr()
deg = np.asarray(A.sum(1)).ravel()
L = (sp.diags(1 / deg) @ A - sp.eye(n)).tocsr()          # umbrella: mean of neighbours minus self

def normals(V):
    N = np.zeros_like(V)
    # polygon normal by Newell's method, accumulated (area weighted) on its vertices
    P = V[loops]; Pn = P[nxt]
    c = np.stack([(P[:, 1] - Pn[:, 1]) * (P[:, 2] + Pn[:, 2]),
                  (P[:, 2] - Pn[:, 2]) * (P[:, 0] + Pn[:, 0]),
                  (P[:, 0] - Pn[:, 0]) * (P[:, 1] + Pn[:, 1])], 1)
    poly = np.add.reduceat(c, starts, axis=0) * 0.5
    np.add.at(N, loops, np.repeat(poly, sizes, axis=0))
    return N / np.maximum(np.linalg.norm(N, axis=1, keepdims=True), 1e-12)

# tangential relaxation first: even out the voxel mesher's vertex spacing without changing the shape
for _ in range(10):
    Nn = normals(V0); D = L @ V0
    V0 = V0 + 0.5 * (D - Nn * np.einsum("ij,ij->i", D, Nn)[:, None])
N0 = normals(V0)
# curvature from the umbrella along the normal (sphere of radius R: delta.n ~ -h^2/(4R) for a valence-4 grid)
# measured on a lightly pre-smoothed copy so voxel stair noise does not read as curvature
Vs = V0.copy()
# 2026-12-12: FAIR_EDGE_SMOOTH=40 with edge_r 0.06 measures at ~4 cm, so the 2-3 cm knobs between the wing-root
# dimples no longer count as "sharp edges" (they were being pinned, which is why the dimples survived every pass)
import os as _os
for _ in range(int(_os.environ.get("FAIR_EDGE_SMOOTH", 4))): Vs = Vs + 0.5 * (L @ Vs)
dn = np.einsum("ij,ij->i", L @ Vs, normals(Vs))
kappa = -4 * dn / h ** 2                                  # > 0 convex
edge = kappa > 1 / edge_r
for _ in range(2): edge = edge | (A @ edge.astype(np.float64) > 0)   # 2-ring dilation
lam_c = (2 * np.pi * h / cutoff) ** 2
w = np.full(n, lam_c ** 2)
# edges are not frozen (that kept the 7 mm voxel staircase along the LEX edge): they get a short cutoff instead,
# so the stair (wavelengths 1-3 cm) is faired out while the edge itself stays crisp
w[edge] = (2 * np.pi * h / edge_cut) ** 4
# 2026-12-11: the wing-root fillet above the wing and the deck between the wing roots carried short wrinkles and
# lumps parallel to the root (air_top34_front, circled): the stub fillet follows the voxel-faceted wing and the
# loft / nacelle / stub unions meet there. Fair that zone with a 1.4 m cutoff (fading over 15 cm at its edges), kept
# inboard of |y| 1.28 and ahead of the wing TE root so the skin still meets the trimmed wing mesh at 1.45.
def _ramp(x, a, b): return np.clip((x - a) / (b - a), 0.0, 1.0)
_s, _y, _z = V0[:, 0], np.abs(V0[:, 1]), V0[:, 2]
zone = _ramp(_s, 9.6, 9.9) * (1 - _ramp(_s, 11.7, 12.0)) * (1 - _ramp(_y, 1.12, 1.28)) * _ramp(_z, 0.42, 0.50)
# deck between the roots aft of the wing TE (no wing mesh nearby): keep fairing it inboard of the fin roots
zone = np.maximum(zone, _ramp(_s, 11.6, 11.9) * (1 - _ramp(_s, 12.4, 12.7)) * (1 - _ramp(_y, 0.55, 0.70)) * _ramp(_z, 0.60, 0.70))
lam_z = (2 * np.pi * h / 1.40) ** 2
w = np.where(edge, w, np.exp(np.log(w) * (1 - zone) + np.log(lam_z ** 2) * zone))
print(f"wing-root / deck fairing zone: {int((zone > 0.5).sum())} verts at 1.4 m cutoff")
print(f"{n} verts, h {h*1e3:.1f} mm, cutoff {cutoff*100:.0f} cm -> w {lam_c**2:.2e}; pinned edge verts {edge.sum()}")

# ---- solve. Only the normal part of the umbrella measures shape (its tangential part is just uneven vertex
# spacing, which normal moves cannot fix and would fight with bumps), so the energy is on
#     H_i = n_i . (L x)_i = n_i . (L x0)_i + sum_j L_ij (n_i . n_j) t_j     =  h0 + C t
# Two outer passes, re-taking the normals from the faired surface.
Lc = L.tocoo()
import os
MODE = os.environ.get("FAIR_MODE", "thinplate")       # "variation": see the solve below (2026-12-12)
SIGMA = float(os.environ.get("FAIR_SIGMA", 0.25))      # low-pass radius of the curvature field (m)
Avg = (sp.diags(1 / (deg + 1)) @ (A + sp.eye(n))).tocsr()
n_smooth = int(2 * (SIGMA / h) ** 2)                   # neighbour-averaging steps ~ Gaussian of sd SIGMA
if MODE == "variation": print(f"curvature-variation fairing: low-pass sd {SIGMA*100:.0f} cm ({n_smooth} steps)")
V = V0.copy(); ttot = np.zeros(n)
for outer in range(2):
    Nn = normals(V)
    C = sp.coo_matrix((Lc.data * np.einsum("ij,ij->i", Nn[Lc.row], Nn[Lc.col]), (Lc.row, Lc.col)), shape=(n, n)).tocsr()
    h0 = np.einsum("ij,ij->i", Nn, L @ V)
    K = (C.T @ C + sp.diags(w)).tocsr()
    if MODE == "variation":
        # penalise curvature *variation*: H against its own low-pass hs (features left out of the average). The
        # body's curvature then forces nothing, so CG only has the bumps to resolve and converges, where the plain
        # thin plate (H against 0) ran out at 6000 iterations every pass and left the dimples half-faired.
        wt = (~edge).astype(np.float64); num, den = h0 * wt, wt.copy()
        for _ in range(n_smooth): num, den = Avg @ num, Avg @ den
        hs = np.where(den > 1e-6, num / np.maximum(den, 1e-12), h0)
        hs[edge] = h0[edge]
        b = -(C.T @ (h0 - hs)) - w * ttot
    else:
        b = -(C.T @ h0) - w * ttot            # the data term keeps the total move (not this pass's) small
    t0 = time.time(); it = [0]
    def cb(_): it[0] += 1
    t, info = cg(K, b, rtol=1e-8, maxiter=6000, M=sp.diags(1 / K.diagonal()), callback=cb)
    print(f"pass {outer}: cg {it[0]} iterations, info {info}, {time.time() - t0:.1f} s")
    V = V + Nn * t[:, None]; ttot += t
t = ttot
a = np.abs(t)
print(f"normal moves: mean {a.mean()*1e3:.2f} mm, p95 {np.percentile(a,95)*1e3:.2f}, p99.9 {np.percentile(a,99.9)*1e3:.2f}, max {a.max()*1e3:.1f}")
# symmetry check: the skin must be mirror-symmetric about y = 0 (mean distance from each vertex's mirror image to
# the nearest vertex, which is under ~half an edge for a symmetric surface)
from scipy.spatial import cKDTree
_mir = V * np.array([1, -1, 1]); _d, _ = cKDTree(V).query(_mir[::max(len(V) // 200000, 1)])
print(f"symmetry: mirror-to-nearest mean {_d.mean()*1e3:.1f} mm, p99.9 {np.percentile(_d, 99.9)*1e3:.1f} mm")
assert np.percentile(_d, 99.9) < 0.02, "skin is not symmetric about y = 0"
np.savez(dst, V=V.astype(np.float32), sizes=sizes, loops=loops, t=t.astype(np.float32), edge=edge)
