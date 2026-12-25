"""Makes maps/example-ridge.asc: an invented ridge across the default site. Not a real place's terrain."""
import math
LAT, LON, STEP = -35.363262, 149.165237, 0.0002
ROWS, COLS = 71, 41  # about 1.6 km by 0.7 km
south, west = LAT - 20 * STEP, LON - 20 * STEP
with open("maps/example-ridge.asc", "w") as f:
    f.write(f"ncols {COLS}\nnrows {ROWS}\nxllcenter {west:.6f}\nyllcenter {south:.6f}\ncellsize {STEP}\nNODATA_value -9999\n")
    for r in range(ROWS):
        north = (south + (ROWS - 1 - r) * STEP - LAT) * 111319
        row = []
        for c in range(COLS):
            east = (west + c * STEP - LON) * 111319 * math.cos(math.radians(LAT))
            crest = 350 + 0.2 * east
            row.append(584 + 55 * math.exp(-(((north - crest) / 90) ** 2)) + 3 * math.sin(north / 70) * math.cos(east / 60))
        f.write(" ".join(f"{h:.1f}" for h in row) + "\n")
