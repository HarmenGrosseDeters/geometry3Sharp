#!/usr/bin/env python3
"""Reads an NRW 3D-Messdaten LAZ tile (Geobasis NRW, dl-de/zero-2-0), keeps the ground points (class 2) inside a window
and thins them to about one point per cell. Writes a little-endian float64 file of x,y,z triples (UTM 32N metres).
Usage: lidar_ground_points.py <tile.laz> <out.f64> <window x0 y0 size> <cell metres> [seed]
Needs: pip install laspy lazrs numpy. The tile is downloaded by the caller and never committed."""
import sys
import numpy as np
import laspy

tile, out = sys.argv[1], sys.argv[2]
x0, y0, size, cell = (float(v) for v in sys.argv[3:7])
seed = int(sys.argv[7]) if len(sys.argv) > 7 else 1
las = laspy.read(tile)
x, y, z = np.asarray(las.x), np.asarray(las.y), np.asarray(las.z)
sel = (np.asarray(las.classification) == 2) & (x >= x0) & (x < x0 + size) & (y >= y0) & (y < y0 + size)
x, y, z = x[sel], y[sel], z[sel]
n = max(1, int(round(size / cell)))
if len(x) == 0:
    np.empty((0, 3), dtype='<f8').tofile(out)
    print(f"ground points in window 0, kept 0 of {n*n} cells")
    sys.exit(0)
ix = np.clip(((x - x0) // cell).astype(np.int64), 0, n - 1)
iy = np.clip(((y - y0) // cell).astype(np.int64), 0, n - 1)
key = ix * n + iy
rng = np.random.default_rng(seed)
order = rng.permutation(len(key))            # one random ground point per cell: scattered, like a thinned scan
_, first = np.unique(key[order], return_index=True)
pick = order[first]
pts = np.stack([x[pick], y[pick], z[pick]], axis=1).astype('<f8')
pts.tofile(out)
print(f"ground points in window {sel.sum()}, kept {len(pts)} of {n*n} cells, z {pts[:,2].min():.2f}..{pts[:,2].max():.2f}")
