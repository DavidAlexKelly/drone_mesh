"""Writes invented survey data on the British National Grid, for testing the map maker.

    python3 practice_town.py FOLDER [size_m] [blocks]     needs numpy, tifffile and pyshp
"""
import sys
from pathlib import Path
import numpy as np, shapefile, tifffile

out, size, blocks = Path(sys.argv[1]), int(sys.argv[2]) if len(sys.argv) > 2 else 300, int(sys.argv[3]) if len(sys.argv) > 3 else 0
E0, N0 = 537548 - size // 2, 180306 - size // 2
rng = np.random.default_rng(1)
north, east = np.mgrid[0:size, 0:size] + 0.5  # row 0 is the south here
ground = 5 + 0.02 * north
surface = ground.copy()
shapes = []


def block(e, n, w, d, h, listed=True):
    surface[n:n + d, e:e + w] = ground[n:n + d, e:e + w] + h
    if listed:
        shapes.append([(e, n), (e, n + d), (e + w, n + d), (e + w, n), (e, n)])


mid = size // 2
if blocks:
    per = int(np.ceil(blocks**0.5))
    gap = size // per
    for i in range(per):
        for j in range(per):
            if abs(i * gap + gap / 2 - mid) < 25 and abs(j * gap + gap / 2 - mid) < 25:
                continue  # room to take off
            w, d = rng.integers(gap // 2, int(gap * 0.8), 2)
            block(i * gap + 2, j * gap + 2, w, d, float(rng.choice([9, 12, 18, 30, 60, 120, 200], p=[.3, .25, .2, .12, .07, .04, .02])))
else:
    block(mid + 40, mid - 20, 30, 40, 12.0)                   # a plain block
    block(mid - 90, mid - 30, 50, 60, 10.0)                   # a wide base...
    surface[mid - 15:mid + 5, mid - 80:mid - 60] = ground[mid - 15:mid + 5, mid - 80:mid - 60] + 80.0  # ...with a tower
    block(mid - 20, mid + 60, 20, 20, 90.0, listed=False)     # too new to be in the outlines
    r = np.hypot(east - (mid + 60), north - (mid + 70))
    surface = np.where(r < 25, ground + 14, surface)          # a wood

out.mkdir(parents=True, exist_ok=True)
for old in out.glob("TQ_Building.*"):
    old.unlink()
for name, z in (("ground", ground), ("surface", surface)):
    tifffile.imwrite(out / f"{name}.tif", np.flipud(z).astype("float32"), compression="zlib", tile=(256, 256) if size >= 256 else None, extratags=[
        (33550, "d", 3, (1.0, 1.0, 0.0), True), (33922, "d", 6, (0.0, 0.0, 0.0, float(E0), float(N0 + size), 0.0), True),
        (34735, "H", 16, (1, 1, 0, 3, 1024, 0, 1, 1, 1025, 0, 1, 1, 3072, 0, 1, 27700), True), (42113, "s", 0, "-3.4028235e+38", True)])
w = shapefile.Writer(str(out / "TQ_Building"), shapeType=5)
w.field("ID", "C")
for i, s in enumerate(shapes):
    w.poly([[(e + E0, n + N0) for e, n in s]])
    w.record(str(i))
w.close()
