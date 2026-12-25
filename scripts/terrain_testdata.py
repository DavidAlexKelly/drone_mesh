"""Makes the small maps used by the Rust tests. Needs numpy and rasterio."""
import json
import numpy as np, rasterio
from rasterio.transform import from_origin

D = "crates/world/testdata/"
f = lambda lat, lon: 100 + 1000 * (lat - 51.5) + 2000 * (lon + 1.5)
step, n = 0.001, 40
lat = 51.525 - step * (np.arange(n) + 0.5)
lon = -1.515 + step * (np.arange(n) + 0.5)
h = f(lat[:, None], lon[None, :]).astype("float32")
# The same settings as Copernicus GLO-30: 32-bit heights, compressed, with prediction.
with rasterio.open(D + "hill.tif", "w", driver="GTiff", height=n, width=n, count=1, dtype="float32", crs="EPSG:4326",
                   transform=from_origin(-1.515, 51.525, step, step), compress="deflate", predictor=3, tiled=True,
                   blockxsize=16, blockysize=16, nodata=-9999) as d:
    d.write(h, 1)
with open(D + "hill.asc", "w") as o:
    o.write(f"ncols {n}\nnrows {n}\nxllcorner -1.515\nyllcorner {51.525 - n * step}\ncellsize {step}\nNODATA_value -9999\n")
    for row in h:
        o.write(" ".join(f"{x:.2f}" for x in row) + "\n")
m = 121
g = f((52 - np.arange(m) / (m - 1))[:, None], (-2 + np.arange(m) / (m - 1))[None, :])
np.round(g).astype(">i2").tofile(D + "N51W002.hgt")
box = lambda a, o: [[[o, a], [o, a + 0.0002], [o + 0.0002, a + 0.0002], [o + 0.0002, a], [o, a]]]
json.dump({"type": "FeatureCollection", "features": [
    {"type": "Feature", "properties": {"height": "12 m"}, "geometry": {"type": "Polygon", "coordinates": box(51.5, -1.5)}},
    {"type": "Feature", "properties": {"building:levels": 3}, "geometry": {"type": "MultiPolygon", "coordinates": [box(51.501, -1.5)]}},
    {"type": "Feature", "properties": {}, "geometry": {"type": "Point", "coordinates": [-1.5, 51.5]}},
]}, open(D + "house.geojson", "w"))
