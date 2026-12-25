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
- H4 (20 s) fails for a 1 km pit block at 2 m spacing (51.5 s, 2.2 GB on commit 6ca9e1d; 32.6 s on the build with `CenterInput`): #2965.
- With `CenterInput` (default, #2897) the mode switch is not gone: ten random translations of the real 250 m window gave 28,000 triangles (+0.65 %) six times and 68,000 (+0.36 %) four times. The UTM frame now lands in the 28k mode; before it was the 68k mode. At 1 km / 4 m both frames give 252k triangles.
- An unsampled hole larger than `Alpha` lets the wrap carve the block interior: status Success, clean, volume -99 %. This is the wrap's contract (it encloses the input points), so the demo fills empty cells and a caller must check the volume against an independent reference.

## Height-field paths on the same scans (#2969)

Dual contouring (`TerrainDualContouring`, straight from the points) and the error-bounded TINs (`TerrainGreedyTIN` with vertex removal, `TerrainGridTin`) need no solid: they rebuild the top surface only. The grid paths get the cell-mean grid with a node at every cell centre and an error bound of 0.2 m. `rawP99` is the 99th percentile of the vertical distance of the raw points from the mesh. Commit 6ca9e1d, 4 cores.

| input | path | triangles | seconds | rawP99 (m) | volume vs grid (inner area) |
|---|---|---|---|---|---|
| real 500 m, 2 m | wrap (solid) | 96,220 | 3.0 | | +0.33 % |
| real 500 m, 2 m | greedy + removal | 38,517 | 1.4 | 0.63 | +1e-5 |
| real 500 m, 2 m | grid TIN | 69,638 | 1.2 | 0.58 | -1e-6 |
| real 500 m, 2 m | dual contouring, tol 0.15 | 36,403 | 0.3 | 0.45 | -5e-4 (321 m2 not covered) |
| benched pit 500 m, 2 m (known surface) | greedy + removal | 18,380 | 0.7 | 1.42 | +6e-6 |
| benched pit 500 m, 2 m | dual contouring, tol 0.15 | 30,521 | 0.3 | 0.69 | -7e-6 |
| benched pit 1000 m, 1 m, 1M points | greedy / grid TIN / dual contouring | 205,872 / 341,778 / 148,072 | 7.0 / 4.5 / 1.9 | 0.72 / 0.67 / 0.27 | within 3e-5 |

- Volumes agree to 5e-4 or better on the inner area (all paths), the wrap is 0.3 % high by its offset.
- All three give the same triangle counts after a translation of the input (UTM versus origin), unlike the wrap (#2965). All are under 7 s on 1M points, where the wrap takes 51 s on 671k.
- The grid paths guarantee 0.2 m against the snapped grid, but the points are not at the cell centres: on a 65 degree bench face half a cell is 2 m of height, so they are 2x less accurate against the points than dual contouring at the same triangle count (1.35 vs 0.69 m on the pit, 0.58 vs 0.45 m on real data). Gap: a TIN with an error bound against scattered points (#2973).
- Dual contouring covers the footprint only where there are points: on the real 500 m window 314 to 321 m2 stay uncovered, one patch on flat ground without ground points (a building or water that the provider leaves out), not a fold (the fold fix of PR 2984 changes 7 of 321 samples; #2974). The demo reports the gap area (`ScanVolume.FillGaps`, `Result.GapAreaM2`) and fills empty cells before contouring, until the library reports uncovered area.

## Winding-number path (`PointCloudSurface`) on the same blocks

The winding-number iso-surface of the block points (cube size = cell) succeeds but is not a volume path: real 250 m / 2 m: 94,940 triangles, 10.2 s, volume -2.2 % vs grid; real 500 m / 2 m: 346,052 triangles, 51.3 s, -1.4 %, 5 small components removed; benched pit 256 m / 4 m: 28,980 triangles, 2.8 s, -3.2 %. The bias is always negative (rounded crests and block edges, iso level 0.5), so a cube size or iso level sweep could tune it; not done. The time is above the 20 s rule at 500 m.

## The demo

Button "Scan to surface" and MCP tool `scan_surface` (`MainWindow.Scan.cs`, `ScanSurvey` in `ScanVolume.cs`): a drone scan of the current ground is simulated in UTM (store frame plus its UTM origin, one point per cell, +/-0.05 m noise), or a thinned NRW file is read, and the four surface paths run on it; each row has triangles, seconds, volume against an independent volume of the ground (the ground function on a 1 m lattice), vertical error against the points, and the gap area. At most 250,000 cells; Stop and `stop_simulation` cancel a run (between and inside the paths). With a file the reference is the grid of the points themselves (`referenceKind` in the result), so the ratios are not a validation against the ground. The whole demo project builds on Linux with `-p:EnableWindowsTargeting=true`; the UI itself was not run (no Windows device).

## Blind counter-review

A fresh session saw only the numbers and the pre-registered expectations (the data pack was a project file, not part of the repository). Points it made that stand: the raw-point error favours dual contouring (the grid paths snap points to cell centres; the tolerances 0.15 and 0.2 are not equal; triangle counts are not matched); the 5x size expectation is not met anywhere (greedy 2.2 to 5.4x, grid TIN 1.0 to 1.4x); the translation dependence is only moved, not fixed; the winding result rests on three rows and a sign that suggests a tunable bias; the 573 filled empty cells put invented heights into the reference; the TIN volumes are scaled to the window area while the wrap is not. Open: error against the exact surface at matched triangle counts, a translation sweep on the canary, and a winding sweep over cube size and iso level.

## Limits

One tile and one pit-like terrain; ground-class filtering is the provider's; datum and walls are the demo's construction. The simulated scan (`ScanVolume.SimulateScan`) is for tests, with uniform noise.
