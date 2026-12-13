# Plot sheet sections (red) over mesh slices (one colour per mesh) at chosen stations, right half.
# Usage: /usr/bin/python3 tools/blender/skin/sectplot.py out.png "FS,FS,..." a.npz [b.npz ...]
import sys, os
import numpy as np
from PIL import Image, ImageDraw
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from sheetdev import tris_of, slice_segments, SECS

out, fss, files = sys.argv[1], [float(x) for x in sys.argv[2].split(",")], sys.argv[3:]
meshes = [tris_of(np.load(f)) for f in files]
cols = [(30, 30, 30), (20, 120, 230), (0, 160, 60), (200, 120, 0)]
PPM, W, H = 380, 700, 900
tiles = []
for fs in fss:
    sec = min(SECS, key=lambda s: abs(s["FS"] - fs))
    im = Image.new("RGB", (W, H), "white"); dr = ImageDraw.Draw(im)
    X = lambda y: 40 + y * PPM; Y = lambda z: H - 80 - (z + 0.9) * PPM
    for g in np.arange(-0.8, 1.7, 0.1): dr.line([(0, Y(g)), (W, Y(g))], fill=(235, 235, 235))
    for g in np.arange(0, 1.8, 0.1): dr.line([(X(g), 0), (X(g), H)], fill=(235, 235, 235))
    for (V, T), c in zip(meshes, cols):
        for (a, b) in slice_segments(V, T, sec["s"]):
            if a[0] < -0.01 and b[0] < -0.01: continue
            dr.line([(X(a[0]), Y(a[1])), (X(b[0]), Y(b[1]))], fill=c, width=2)
    for y, z in sec["yz"]: dr.ellipse([X(y) - 2, Y(z) - 2, X(y) + 2, Y(z) + 2], fill=(230, 30, 30))
    dr.text((10, 10), "FS %.1f  s %.2f  (grid 10 cm)" % (sec["FS"], sec["s"]), fill=(0, 0, 0))
    tiles.append(im)
S = Image.new("RGB", (W * len(tiles), H), "white")
for i, t in enumerate(tiles): S.paste(t, (i * W, 0))
S.save(out)
