# Lignite demo: point cloud to surface (pre-registration #2959)

The demo turns scanned ground points into a closed solid and reads volumes from it (`demos/LigniteDesktop/ScanVolume.cs`). The point of the path is to stress `MeshAlphaWrap`, `MeshRobustRepair.NotCleanReason` and frame dependence with real data in real UTM coordinates, not to be a survey method.

## Construction

- Top: the scan points. Real data: ground points (class 2) of an NRW 3D-Messdaten tile (Geobasis NRW, dl-de/zero-2-0), thinned to one random point per cell by `demos/LigniteDesktop/tools/lidar_ground_points.py` (needs `laspy` and `lazrs`). The tile is downloaded at run time and never committed.
- An empty cell (water, removed buildings) gets one point at the height of the nearest filled cells. Without it the wrap enters the block through the hole and returns a thin closed shell.
- Base: a lattice on the datum plane. Walls: a point every cell from the datum up to the cell height at the rim.
- `Alpha` = 2.5 cells, `Offset` = 0.001 cells. The offset surface lies outside the points, so the volume is high by about offset times the surface area (with the default relative offset of 1/600 of the diagonal the canary was 5.6 % high).
- Volume: signed tetrahedra summed about the block centre; the world origin carries the cancellation of E 3e5 and N 5.6e6.
- Reference: the cell-mean height grid of the same points above the datum, independent of the wrap.

## Results (run on commit 6ca9e1d, Hambach tile 324_5642, 4 cores)

| input | points | triangles | seconds | volume vs grid |
|---|---|---|---|---|
| real, 250 m, 2 m | 40,041 | 68,270 | 3.3 | +0.36 % |
| real, 500 m, 2 m | 149,597 | 96,220 | 3.0 | +0.33 % |
| real, 1000 m, 4 m | 148,227 | 97,448 | 3.6 | +0.34 % |
| canary heap, 250 m, 4 m (exact volume) | 8,317 | 7,992 | 0.8 | +0.24 % |
| pit canary, 1000 m, 4 m | 168,160 | 297,594 | 14.3 | +0.03 % |
| pit canary, 1000 m, 2 m | 671,303 | 1,207,076 | 51.5, 2.2 GB peak | +0.01 % |

Every run: status Success, closed, manifold, no self-intersections.

## Findings

- H1 (watertight) and H3 (volume within 1 %) hold for every real window tried (250 m to 1 km, 1 to 4 m spacing). The canary stays within its 0.5 % bound.
- H2 (frames equal to 1e-9) does not hold as pre-registered: scaling by 2 is bit-identical, but a translation changes the volume by 1e-6 to 3e-3 and in some frames flips the result size (2.4x triangles, 3x time): #2965. The library promises only 2^k invariance.
- H4 (20 s) fails for a 1 km pit block at 2 m spacing (51.5 s, 2.2 GB): #2965.
- An unsampled hole larger than `Alpha` lets the wrap carve the block interior: status Success, clean, volume -99 %. This is the wrap's contract (it encloses the input points), so the demo fills empty cells and a caller must check the volume against an independent reference.

## Limits

One tile and one pit-like terrain; ground-class filtering is the provider's; datum and walls are the demo's construction. The simulated scan (`ScanVolume.SimulateScan`) is for tests, with uniform noise.
