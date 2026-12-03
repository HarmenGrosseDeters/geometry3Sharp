# PolyhedralCutCellMesher Benchmark

Standalone Release benchmark for [`PolyhedralCutCellMesher`](../../mesh_ops/PolyhedralCutCellMesher.cs) and [`PolyhedralMesh3`](../../mesh_ops/PolyhedralMesh3.cs).

Measures conformity, exact per-material volume conservation, cut-cell volume ratios, planarity error, convexity/star-shapedness, hanging/collinear vertices, rounded-double vertex collisions (`DoubleCol`), and wall time across procedural multi-material and high-cell-count fixtures.

## Command

```bash
dotnet run --project benchmarks/PolyhedralCutCellMesherBenchmark -c Release -m:1 -p:BuildInParallel=false --disable-build-servers
```

## Before / After (`d30cc003` -> current head)

Measured on the 2-vCPU Linux VM (.NET 10.0.15, Release):

| Case | Before (`d30cc003`) | After | Speedup |
|---|---:|---:|---:|
| `UnitBox` `Octree5..5` (32,768 cells) | 78,000 ms | 3,370.1 ms | 23.1× |
| `UnitBox` `32x32x32` (32,768 cells) | 7,900 ms | 4,293.0 ms | 1.8× |
| `Icosphere1` `Octree0..4` (1,408 cells) | 1,800 ms | 576.8 ms | 3.1× |
| `Icosphere1` `Octree0..5` (6,952 cells) | 13,500 ms | 2,455.1 ms | 5.5× |
| `UnitBox` `1024x976x1` (default `MaxCells=50000`) | > 300,000 ms (unfinished) | 2,687.7 ms (`BudgetExceeded`) | > 111× |

Key optimizations:
- Incremental `CellToFaces` and multiplicative-hashed `EdgeKey` `EdgeToFaces` indices inside `SliceState` (eliminating $O(F)$ face scans and .NET `long.GetHashCode()` hash collisions on sequential vertex pairs).
- 1D axis-grouped octree midpoint planes (at most $2^d$ planes per axis instead of $8^d$ 3D boxes) and binary interval splitting in `SliceUniformAxisSweep`.
- Default cell budget `MaxCells = 50,000` with clean `PolyhedralMesherStatus.BudgetExceeded` exit.

## Full Output (Release)

```text
| Fixture | Mode | Cells (Hex/Cut) | Faces | Conf | TotalVolErr | MaxRelVolErr | MinVol/Med | MinVol/Grid | MaxPlanarErr | Convex/Star | Hang/Collin | DoubleCol | WallMs |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| `SingleBox` | `DirectBRep` | 1 (1/0) | 6 | 1.0000 | 7.11E-015 | 8.88E-016 | 1.00E+000 | 1.00E+000 | 0.00E+000 | 1/1 | 0/0 | 0 | 0.6 |
| `SingleBox` | `4x4x4` | 64 (64/0) | 240 | 1.0000 | 7.11E-015 | 8.88E-016 | 1.00E+000 | 1.00E+000 | 0.00E+000 | 64/64 | 0/0 | 0 | 18.8 |
| `MultiMatSandwich` | `DirectBRep` | 3 (3/0) | 16 | 1.0000 | 8.88E-015 | 8.88E-016 | 1.00E+000 | 1.00E+000 | 0.00E+000 | 3/3 | 0/0 | 0 | 1.2 |
| `MultiMatSandwich` | `4x4x4` | 96 (96/0) | 352 | 1.0000 | 8.88E-015 | 8.88E-016 | 5.00E-001 | 3.33E-001 | 0.00E+000 | 96/96 | 0/0 | 0 | 24.2 |
| `TwoBoxOverlap` | `DirectBRep` | 2 (0/2) | 15 | 1.0000 | 7.11E-015 | 8.88E-016 | 9.33E-001 | 9.33E-001 | 0.00E+000 | 1/1 | 0/0 | 0 | 2.2 |
| `TwoBoxOverlap` | `4x4x4` | 53 (43/10) | 219 | 1.0000 | 7.11E-015 | 8.88E-016 | 2.22E-001 | 1.48E-001 | 0.00E+000 | 49/49 | 0/6 | 0 | 14.1 |
| `AcuteWedge1Deg` | `DirectBRep` | 3 (0/3) | 30 | 1.0000 | 2.56E-015 | 2.09E-015 | 3.18E-002 | 3.18E-002 | 1.73E-018 | 0/2 | 0/23 | 0 | 5.4 |
| `AcuteWedge1Deg` | `3x3x3` | 48 (19/29) | 223 | 1.0000 | 2.56E-015 | 2.09E-015 | 8.81E-003 | 4.28E-003 | 2.06E-018 | 24/45 | 0/23 | 0 | 45.7 |
| `AcuteWedge1Deg` | `4x4x4` | 104 (38/66) | 425 | 1.0000 | 2.56E-015 | 2.09E-015 | 1.61E-003 | 1.57E-003 | 1.95E-018 | 64/104 | 0/19 | 2 | 150.9 |
| `AcuteWedge1Deg` | `6x6x6` | 306 (187/119) | 1123 | 1.0000 | 2.56E-015 | 2.09E-015 | 7.04E-004 | 6.98E-004 | 2.45E-018 | 241/306 | 0/19 | 2 | 258.8 |
| `AcuteWedge1Deg` | `Octree1..2` | 104 (38/66) | 425 | 1.0000 | 2.56E-015 | 2.09E-015 | 1.61E-003 | 1.57E-003 | 1.95E-018 | 64/104 | 0/19 | 2 | 98.7 |
| `NestedHollowShell` | `DirectBRep` | 2 (0/2) | 960 | 1.0000 | 1.07E-014 | 3.93E-016 | 5.96E-001 | 5.96E-001 | 8.33E-017 | 0/0 | 0/0 | 0 | 56.0 |
| `NestedHollowShell` | `4x4x4` | 96 (0/96) | 1740 | 1.0000 | 1.07E-014 | 3.93E-016 | 4.97E-002 | 1.07E-002 | 1.11E-016 | 56/56 | 0/0 | 0 | 366.7 |
| `ThreeMatJunction` | `DirectBRep` | 3 (0/3) | 25 | 1.0000 | 7.55E-015 | 8.88E-016 | 7.75E-001 | 7.75E-001 | 0.00E+000 | 1/1 | 0/46 | 0 | 2.6 |
| `ThreeMatJunction` | `4x4x4` | 106 (56/50) | 422 | 1.0000 | 7.55E-015 | 8.88E-016 | 6.67E-002 | 2.22E-002 | 0.00E+000 | 94/96 | 0/58 | 0 | 98.8 |
| `ThreeMatJunction` | `6x6x6` | 177 (147/30) | 641 | 1.0000 | 7.55E-015 | 8.88E-016 | 2.00E-001 | 2.00E-001 | 0.00E+000 | 177/177 | 0/38 | 0 | 58.6 |
| `ThreeMatJunction` | `Octree1..2` | 106 (56/50) | 422 | 1.0000 | 7.55E-015 | 8.88E-016 | 6.67E-002 | 2.22E-002 | 0.00E+000 | 94/96 | 0/58 | 0 | 35.4 |
| `UnitBox` | `32x32x32` | 32768 (32768/0) | 101376 | 1.0000 | 8.88E-016 | 8.88E-016 | 1.00E+000 | 1.00E+000 | 0.00E+000 | 32768/32768 | 0/0 | 0 | 4293.0 |
| `UnitBox` | `Octree5..5` | 32768 (32768/0) | 101376 | 1.0000 | 8.88E-016 | 8.88E-016 | 1.00E+000 | 1.00E+000 | 0.00E+000 | 32768/32768 | 0/0 | 0 | 3370.1 |
| `Icosphere1` | `Octree0..4` | 1408 (288/1120) | 5672 | 1.0000 | 4.44E-016 | 1.21E-016 | 2.60E-005 | 1.97E-005 | 9.71E-017 | 1408/1408 | 0/288 | 0 | 576.8 |
| `Icosphere1` | `Octree0..5` | 6952 (2712/4240) | 25940 | 1.0000 | 4.44E-016 | 1.21E-016 | 4.76E-006 | 4.26E-006 | 9.37E-017 | 6952/6952 | 0/1416 | 0 | 2455.1 |

BudgetExceeded guard: `UnitBox` `1024x976x1` (default `MaxCells=50000`) -> `BudgetExceeded` in 2687.7 ms

Total failures: 0
```
