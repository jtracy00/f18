# Filled section masks from the MDC LS 74-0171 scan, in model metres (right half).
# Each cell's body region comes from tools/loftsheet.py section(); holes inside it (the intake duct / engine
# circle) are returned separately. Pixel = 8.65 mm full scale.
import os, sys
import numpy as np
from scipy import ndimage as ndi
ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", ".."))
sys.path.insert(0, os.path.join(ROOT, "tools"))
from loftsheet import deskew, CELLS, refine, section, IN_PX, M, FS_NOSE, WL_NOSE  # noqa

PX = IN_PX * M
_dark = None


def cells(min_fs=380, max_fs=700):
    """yields dict(FS, s, body (bool HxW, filled), hole (bool), y0, z0, px): pixel (i,j) centre is at
    y = y0 + j*px, z = z0 - i*px"""
    global _dark
    if _dark is None:
        _dark = np.array(deskew(os.path.join(ROOT, "tools/refs/mdc_ls74-0171_f18a_sections.jpg"))) < 140
    for fs, x0, y0 in CELLS:
        if not (min_fs <= fs <= max_fs): continue
        x0, y0 = refine(_dark, x0, y0)
        r = section(_dark, x0, y0, open_wall=fs >= 660, up=200 if fs < 330 else 150, lex=fs < 390)
        if r is None: continue
        body, box = r[1], r[2]
        # section() returns the hole-filled body; the duct is the dark ring's interior: re-find it as the
        # enclosed white regions inside the body
        d = _dark[box[1]:box[3], box[0]:box[2]]
        inner = body & ~ndi.binary_dilation(d, iterations=1)
        lab, n = ndi.label(inner)
        hole = np.zeros_like(body)
        if n > 1:
            sizes = ndi.sum(inner, lab, range(1, n + 1)); big = 1 + int(np.argmax(sizes))
            for k in range(1, n + 1):
                if k != big and sizes[k - 1] > 300: hole |= lab == k
            hole = ndi.binary_dilation(hole, iterations=1) & body
        yield {"FS": fs, "s": (fs - FS_NOSE) * M, "body": body, "hole": hole,
               "y0": (box[0] - x0) * PX, "z0": (100 + (y0 - box[1]) * IN_PX - WL_NOSE) * M, "px": PX}


def duct(c, dark_cell):
    """the intake duct / engine circle drawn inside a cell's body: its filled interior (bool), or None.
    The ring is the dark stroke inside the body that is not the outline, the WL line or the centreline."""
    body = c["body"]
    inner = ndi.binary_erosion(body, iterations=4)
    ring = dark_cell & inner
    H, W = ring.shape
    rows = ring.sum(1); cols = ring.sum(0)
    ring[rows > 0.6 * inner.sum(1).clip(1), :] = False          # the WL line crosses the whole body
    ring[:, :8] = False                                         # centreline wall
    ring = ndi.binary_closing(ring, structure=np.ones((3, 3)), iterations=4)
    lab, n = ndi.label(ring)
    if n == 0: return None
    best, area = None, 0
    for k in range(1, n + 1):
        m = lab == k
        f = ndi.binary_fill_holes(m) & ~m
        if f.sum() > area: best, area = f, f.sum()
    return best if area > 400 else None
