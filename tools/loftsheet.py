"""Extract fuselage cross-sections from McDonnell Douglas loft sheet LS 74-0171
("F-18A Hornet Station Diagrams and Cross Sections", 1/72 display-model lines, 22 Feb 1978).

Source scan: tools/refs/mdc_ls74-0171_f18a_sections.jpg (6628x4455, via Aviation Archives).

Calibration (measured on the deskewed scan, see README):
  - scan is rotated -0.42 deg; we rotate it back about (1300,1600)
  - the "between targets" pair is 5.00 in at 1/72 = 360 full-scale in over 1057 px -> 0.3406 in/px
  - plan + side views share x: FS 0 line at x 769, radome tip at x 949 -> nose = FS 61.3
  - side view: radome tip lies 20.5 px below WL 100 -> nose = WL 93.0
  - every section cell is drawn with X=0 (aircraft centreline) as its vertical line and WL 100 as its horizontal
Model frame: s = (FS - 61.3)*0.0254, y = BL*0.0254, z = (WL - 93.0)*0.0254.

Usage: python -I tools/loftsheet.py <scan.jpg> <out.json> [contact.png]
"""
import json, math, sys
import numpy as np
from PIL import Image, ImageDraw
from scipy import ndimage as ndi

IN_PX = 360.0 / 1057.0
FS_NOSE, WL_NOSE = 61.3, 93.0
M = 0.0254

# (FS label, X=0 line x, WL100 line y) on the deskewed scan
V12 = [557.5, 733, 908.5, 1085, 1261.5, 1437, 1613, 1789, 1965.5, 2141.5, 2317, 2494]
H4 = [1246.5, 1486.5, 1727.5, 1968]
CELLS = []
for r, row in enumerate([[196.3, 204.3, 211.3, 218.5, 225.3, 233.7],
                         [240.2, 246.7, 253.2, 260.677, None, 269.7],
                         [279.0, 286.3, 296.0, 306.3, 316.0, 326.5]]):
    for c, fs in enumerate(row):
        if fs: CELLS.append((fs, V12[c], H4[r + 1]))
for r, row in enumerate([[383.0, 395.0, 407.5, 419.0, 431.0, 442.0],
                         [453.0, 462.25, 470.5, 478.5, 488.0, 497.0],
                         [508.0, 518.0, 526.0, 534.0, 544.0, 557.5],
                         [566.0, 574.5, 580.5, 590.5, 598.0]]):
    for c, fs in enumerate(row):
        CELLS.append((fs, V12[6 + c], H4[r]))
VA = [905, 1081.5, 1257, 1433, 1609.5, 1785.5]
for c, fs in enumerate([599.6, 607.0, 615.0, 623.0, 633.25, 645.88]): CELLS.append((fs, VA[c], 674.5))
for c, fs in enumerate([657.38, 664.3, 671.9]): CELLS.append((fs, VA[c], 915))


def deskew(path):
    Image.MAX_IMAGE_PIXELS = None
    im = Image.open(path).convert("L")
    return im.rotate(-0.42, resample=Image.BICUBIC, fillcolor=255, center=(1300, 1600))


def refine(dark, x0, y0):
    """snap to the exact grid lines near the nominal origin"""
    f = dark[int(y0) - 150:int(y0) + 60, int(x0) - 6:int(x0) + 7].mean(0)
    x = int(x0) - 6 + float(np.average(np.arange(13), weights=f ** 4 + 1e-9))
    g = dark[int(y0) - 6:int(y0) + 7, int(x0) + 100:int(x0) + 170].mean(1)
    y = int(y0) - 6 + float(np.average(np.arange(13), weights=g ** 4 + 1e-9))
    return x, y


def section(dark, x0, y0, open_wall=False, up=150, lex=False):
    """body mask of one cell (right half, bounded by the X=0 line) -> polar outline in pixels.
    `up`: window height above WL 100. The forebody cells (FS 196-326) carry the canopy up to ~170 px above it,
    so they need a taller window than the 150 px that fits the rest (a clipped canopy leaks the body mask)."""
    X0, Y0 = int(round(x0)), int(round(y0))
    box = (X0 - 4, Y0 - up, X0 + 172, Y0 + 118)             # cell window
    d = dark[box[1]:box[3], box[0]:box[2]].copy()
    cx, cy = X0 - box[0], Y0 - box[1]
    # keep the reference lines: X=0 closes the half-section, the WL line only splits the outside in two
    if open_wall:
        # round nacelles: the gaps beside them stay open; the wall is kept only where the nacelle touches it
        # (centre height, +-0.17 m) so the circle stays closed there
        d[:cy - 25, cx - 2:cx + 3] = False
        d[cy + 25:, cx - 2:cx + 3] = False
    closed = ndi.binary_closing(d, structure=np.ones((3, 3)), iterations=2)
    if not open_wall: closed[:, cx - 1:cx + 2] = True
    else: closed[cy - 25:cy + 25, cx - 1:cx + 2] = True
    # outside = every open region touching the top or right border (shapes never reach those)
    lab, _ = ndi.label(~closed)
    edge = set(np.unique(lab[0, :])) | set(np.unique(lab[:, -1])) | (set(np.unique(lab[:, 0])) if open_wall else set())
    edge.discard(0)
    ext = np.isin(lab, list(edge))
    body = ~ext
    body[:, :cx] = False
    body = ndi.binary_opening(body, structure=np.ones((5, 5)))       # drop leader lines and stray strokes
    lab, n = ndi.label(body)
    if n == 0: return None
    sizes = ndi.sum(body, lab, range(1, n + 1)); body = lab == (1 + int(np.argmax(sizes)))
    body = ndi.binary_fill_holes(body)
    islands = []
    if lex:
        # the LEX outboard of the body: dark strokes above the WL line that aren't the body's own outline
        # (FS 204-326 the early F-18A LEX slot draws it detached or on a thin vane; FS 383 it hangs off the slot)
        lm = d & ~ndi.binary_dilation(body, iterations=4)
        lm[:, :cx + 3] = False; lm[cy - 4:, :] = False; lm[:max(0, cy - 120), :] = False
        lab2, n2 = ndi.label(ndi.binary_closing(lm, iterations=1))
        keep = np.zeros_like(lm)
        for k in range(1, n2 + 1):
            m = lab2 == k
            if m.sum() >= 15: keep |= m
        iy, ix = np.nonzero(keep)
        if len(ix):
            islands.append([(x + box[0], iy[ix == x].min() + box[1], iy[ix == x].max() + box[1])
                            for x in range(ix.min(), ix.max() + 1) if (ix == x).any()])
    ys, xs = np.nonzero(body)
    # centre for the polar march: middle of the bbox, nudged off the wall
    ccx = max(cx + 8, (xs.min() + xs.max()) / 2); ccy = (ys.min() + ys.max()) / 2
    pts = []
    for k in range(360):
        a = math.radians(k)                  # 0 = up, clockwise toward +y (outboard)
        ux, uy = math.sin(a), -math.cos(a)
        r, last = 0.0, None
        while True:
            px, py = ccx + ux * r, ccy + uy * r
            ix, iy = int(round(px)), int(round(py))
            if not (0 <= ix < body.shape[1] and 0 <= iy < body.shape[0]) or not body[iy, ix]: break
            last = (px, py); r += 0.5
        if last is None: continue
        pts.append((last[0] + box[0], last[1] + box[1]))
    cols = []
    for x in range(cx + 2, body.shape[1]):
        c = np.nonzero(body[:, x])[0]
        if len(c): cols.append((x + box[0], c[0] + box[1], c[-1] + box[1]))
    return pts, body, box, cols, islands


def to_model(px, py, x0, y0):
    bl = (px - x0) * IN_PX
    wl = 100.0 + (y0 - py) * IN_PX
    return bl * M, (wl - WL_NOSE) * M


def main():
    src, out = sys.argv[1], sys.argv[2]
    sheet = sys.argv[3] if len(sys.argv) > 3 else None
    im = deskew(src)
    dark = np.array(im) < 140
    res, tiles = [], []
    for fs, x0, y0 in CELLS:
        x0, y0 = refine(dark, x0, y0)
        r = section(dark, x0, y0, open_wall=fs >= 660, up=200 if fs < 330 else 150, lex=fs < 390)
        if r is None or len(r[0]) < 10:
            print('no outline at FS', fs); continue
        pts, body, box, cols, isl = r
        yz = [to_model(px, py, x0, y0) for px, py in pts]
        res.append({"FS": fs, "s": round((fs - FS_NOSE) * M, 4),
                    "yz": [[round(y, 4), round(z, 4)] for y, z in yz],
                    "cols": [[round((px - x0) * IN_PX * M, 4), round(to_model(px, t, x0, y0)[1], 4), round(to_model(px, b, x0, y0)[1], 4)] for px, t, b in cols],
                    "lex": [[[round((px - x0) * IN_PX * M, 4), round(to_model(px, t, x0, y0)[1], 4), round(to_model(px, b, x0, y0)[1], 4)] for px, t, b in ci] for ci in isl]})
        if sheet:
            t = im.crop(box).convert("RGB"); dr = ImageDraw.Draw(t)
            dr.line([(px - box[0], py - box[1]) for px, py in pts] + [(pts[0][0] - box[0], pts[0][1] - box[1])], fill=(255, 0, 0), width=1)
            for px, tp, bt in cols: dr.point([(px - box[0], tp - box[1]), (px - box[0], bt - box[1])], fill=(0, 160, 0))
            for ci in isl:
                for px, tp, bt in ci: dr.point([(px - box[0], tp - box[1]), (px - box[0], bt - box[1])], fill=(255, 0, 255))
            dr.text((60, 4), f"FS {fs}", fill=(0, 0, 255))
            tiles.append(t)
    json.dump({"source": "MDC LS 74-0171 (1978), 1/72", "nose_FS": FS_NOSE, "nose_WL": WL_NOSE, "sections": res}, open(out, "w"))
    print(f"{len(res)} sections -> {out}")
    if sheet and tiles:
        w, h = tiles[0].size; cols = 10; rows = (len(tiles) + cols - 1) // cols
        S = Image.new("RGB", (cols * w, rows * h), "white")
        for i, t in enumerate(tiles): S.paste(t, ((i % cols) * w, (i // cols) * h))
        S.save(sheet)


if __name__ == "__main__":
    main()
