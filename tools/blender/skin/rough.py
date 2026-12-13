# Jaggedness gate for a dense skin (marching-cubes quads, npz with V/sizes/loops), numpy only.
#   /usr/bin/python3 tools/blender/skin/rough.py <skin.npz> [<skin_b.npz>] [--thr 12] [--rings 3]
#
# For every vertex: the angle between its normal and the mean normal of its neighbourhood (`rings` edge rings, about
# 2 cm at H 7 mm). On a smooth surface, including a constant-radius 2 cm rounding, that angle is a few degrees (a
# symmetric average cancels constant curvature to first order). Ragged clip lines, staircases, voxel-thin creases and
# pinholes alternate their normals voxel to voxel and score 15-60 degrees. The count of vertices above `thr` is
# reported for named regions (left/right mirrored with |y|) and for 0.5 m bands along s.
#
# Use it as a gate: a build may be adopted only if no region's count rises, and the region being worked on must reach
# its target (see OML.md). Metrics like loft RMS or the mesh audit do not see this; shaded close-ups and this do.
import sys, numpy as np

REGIONS = {   # name: (s0, s1, |y|0, |y|1, z0, z1)
    "inlet":      (8.00, 9.60, 0.40, 1.50, -0.65, 0.55),   # lip, recess, splitter, diverter, LEX underside over it
    "lex_edge":   (3.00, 9.60, 0.30, 1.60, 0.20, 0.90),
    "wing_root":  (9.20, 12.6, 0.80, 1.50, 0.20, 0.90),
    "fin_root":   (11.8, 14.6, 0.40, 1.20, 0.40, 1.40),
    "underside":  (9.00, 15.0, 0.00, 1.20, -0.90, -0.15),
    "nose_canopy": (0.00, 8.00, 0.00, 0.60, -0.80, 1.40),
}


def vertex_normals(V, Q):
    n = np.cross(V[Q[:, 2]] - V[Q[:, 0]], V[Q[:, 3]] - V[Q[:, 1]])
    N = np.zeros_like(V)
    for k in range(4): np.add.at(N, Q[:, k], n)
    return N / np.maximum(np.linalg.norm(N, axis=1, keepdims=True), 1e-12)


def score(path, thr, rings):
    d = np.load(path)
    V = d["V"].astype(np.float64); loops = d["loops"]; sizes = d["sizes"]
    assert (sizes == 4).all(), "quads only"
    Q = loops.reshape(-1, 4)
    N = vertex_normals(V, Q)
    E = np.concatenate([Q[:, [0, 1]], Q[:, [1, 2]], Q[:, [2, 3]], Q[:, [3, 0]]])
    M = N.copy()
    for _ in range(rings):               # umbrella average of normals over the edge graph
        A = M.copy(); np.add.at(A, E[:, 0], M[E[:, 1]]); np.add.at(A, E[:, 1], M[E[:, 0]])
        M = A / np.maximum(np.linalg.norm(A, axis=1, keepdims=True), 1e-12)
    ang = np.degrees(np.arccos(np.clip((N * M).sum(1), -1, 1)))
    bad = ang > thr
    s, ay, z = V[:, 0], np.abs(V[:, 1]), V[:, 2]
    reg = {}
    for k, (s0, s1, y0, y1, z0, z1) in REGIONS.items():
        m = (s >= s0) & (s <= s1) & (ay >= y0) & (ay <= y1) & (z >= z0) & (z <= z1)
        reg[k] = int((bad & m).sum())
    bands = np.histogram(s[bad], bins=np.arange(0, 17.01, 0.5))[0]
    return reg, bands, int(bad.sum())


if __name__ == "__main__":
    a = [x for x in sys.argv[1:] if not x.startswith("--")]
    opt = dict(zip(sys.argv[1::1], sys.argv[2::1]))
    thr = float(opt.get("--thr", 12)); rings = int(opt.get("--rings", 3))
    res = [(p, *score(p, thr, rings)) for p in a]
    print("jagged vertices (normal off its %d-ring mean by > %g deg)" % (rings, thr))
    print("%-12s" % "region" + "".join("%14s" % p.split("/")[-1][:13] for p, *_ in res))
    for k in REGIONS:
        print("%-12s" % k + "".join("%14d" % r[1][k] for r in res))
    print("%-12s" % "TOTAL" + "".join("%14d" % r[3] for r in res))
    print("by s band (0.5 m):")
    for i in range(34):
        vals = [r[2][i] for r in res]
        if max(vals) > 0: print("  s %4.1f-%4.1f" % (i * 0.5, i * 0.5 + 0.5) + "".join("%14d" % v for v in vals))
