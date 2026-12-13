# Distance from the MDC LS 74-0171 traced sections to a skin mesh, station by station.
# Usage: /usr/bin/python3 tools/blender/skin/sheetdev.py <skin.npz> [more.npz ...] [--fs lo hi]
# For every sheet station the mesh is sliced at x = s and each traced point (right half) gets its distance to
# the slice. Points farther than 6 cm are counted as "off" (tracing artefacts, the F-18A's LEX slot, the centreline
# wall of the cell) and left out of the RMS. Prints RMS (mm) per station for each mesh side by side.
import sys, json, os
import numpy as np

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", ".."))
SECS = json.load(open(os.path.join(ROOT, "tools/refs/loft_sections.json")))["sections"]


def tris_of(d):
    V, sizes, loops = d["V"].astype(np.float64), d["sizes"], d["loops"]
    starts = np.concatenate([[0], np.cumsum(sizes)[:-1]])
    T = []
    for k in range(1, sizes.max() - 1):     # fan triangulation
        m = sizes > k + 1
        T.append(np.stack([loops[starts[m]], loops[starts[m] + k], loops[starts[m] + k + 1]], 1))
    return V, np.concatenate(T)


def slice_segments(V, T, s):
    x = V[T][:, :, 0] - s
    m = (x.min(1) < 0) & (x.max(1) > 0)
    P = V[T[m]]; X = x[m]
    segs = []
    for a, b in ((0, 1), (1, 2), (2, 0)):
        c = (X[:, a] < 0) != (X[:, b] < 0)
        u = X[c, a] / (X[c, a] - X[c, b])
        segs.append((np.nonzero(c)[0], P[c, a, 1:] + (P[c, b, 1:] - P[c, a, 1:]) * u[:, None]))
    pts = {}
    for idx, p in segs:
        for i, q in zip(idx, p): pts.setdefault(i, []).append(q)
    S = np.array([v[:2] for v in pts.values() if len(v) >= 2]).reshape(-1, 2, 2)
    return S


def dist(P, S):
    a, b = S[:, 0][None], S[:, 1][None]; p = P[:, None]
    ab = b - a; t = np.clip(((p - a) * ab).sum(-1) / np.maximum((ab * ab).sum(-1), 1e-12), 0, 1)
    return np.sqrt((((a + ab * t[..., None]) - p) ** 2).sum(-1)).min(1)


def main(args):
  lo, hi = -1e9, 1e9
  if "--fs" in args:
    i = args.index("--fs"); lo, hi = float(args[i + 1]), float(args[i + 2]); args = args[:i] + args[i + 3:]
  secs = [s for s in SECS if lo <= s["FS"] <= hi]
  meshes = [(os.path.basename(f).replace(".npz", ""), tris_of(np.load(f))) for f in args]
  print("%7s %6s " % ("FS", "s") + " ".join("%16s" % n[:16] for n, _ in meshes))
  tot = {n: [] for n, _ in meshes}
  for sec in secs:
      P = np.array(sec["yz"]); P = P[P[:, 0] > 0.03]
      row = []
      for n, (V, T) in meshes:
          S = slice_segments(V, T, sec["s"])
          if len(S) == 0: row.append("%16s" % "-"); continue
          d = dist(P, S); ok = d < 0.06
          rms = np.sqrt((d[ok] ** 2).mean()) * 1e3 if ok.any() else float("nan")
          tot[n].append(d[ok])
          row.append("%9.1f (%3d%%)" % (rms, round(100 * (1 - ok.mean()))))
      print("%7.1f %6.2f " % (sec["FS"], sec["s"]) + " ".join(row))
  print("%14s " % "all, mm RMS" + " ".join("%16.1f" % (np.sqrt((np.concatenate(v) ** 2).mean()) * 1e3) for v in tot.values()))


if __name__ == "__main__":
    main(sys.argv[1:])
