# Numbers for the overlays (tools/blender/overlay.py): how far the model's silhouette outline lies from the
# nearest loft-sheet ink, per view and per region. Usage: /usr/bin/python3 tools/blender/overlay_stats.py <prefix>
# The outline of a correct model lies on ink (the sheet draws the outer outline in every view); "far" is the share
# of outline pixels more than 2 cm from any ink. Gear and stores are hidden in the renders.
import sys, os, json
import numpy as np
from PIL import Image
from scipy import ndimage as ndi

pre = sys.argv[1]
ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
R = json.load(open(os.path.join(ROOT, "blender/refs/refs.json"))); PX = R["px_m"]
# regions in model metres, per view: (u range, v range) along the view's image axes (front: u = y)
REG = {"side": {"nose": ((-0.1, 4.0), (-1, 2)), "cockpit+LEX": ((4.0, 8.0), (-1, 2)), "intake+nacelle": ((8.0, 13.5), (-1, 0.3)),
                "aft+tail": ((13.5, 17.5), (-1, 4))},
       "plan": {"nose": ((-0.1, 4.0), (-3, 3)), "LEX": ((4.0, 9.0), (-3, 3)), "intake+nacelle": ((8.0, 13.5), (-1.4, 1.4)),
                "aft": ((13.5, 17.5), (-1.4, 1.4))},
       "front": {"fuselage+inlets": ((-1.4, 1.4), (-0.8, 1.6)), "all": ((-7, 7), (-1, 4))}}
for name in ("side", "plan", "front"):
    r = R[name]
    sil = np.load(f"{pre}_{name}_sil.npy")
    ink = np.array(Image.open(os.path.join(ROOT, "blender/refs", r["file"])).convert("RGBA"))[:, :, 3] > 60
    d = ndi.distance_transform_edt(~ink) * PX
    bnd = sil & ~ndi.binary_erosion(sil)
    i, j = np.nonzero(bnd)
    u = (r["u0"] - j * PX) if name == "front" else (r["u0"] + j * PX)
    v = r["v0"] - i * PX
    for reg, (ur, vr) in REG[name].items():
        m = (u >= ur[0]) & (u <= ur[1]) & (v >= vr[0]) & (v <= vr[1])
        if not m.any(): continue
        dv = d[i[m], j[m]]
        print("%-5s %-16s outline->ink: median %5.1f mm  p90 %5.1f mm  far(>2cm) %4.1f%%" % (name, reg, np.median(dv) * 1e3, np.percentile(dv, 90) * 1e3, (dv > 0.02).mean() * 100))
