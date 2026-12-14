# 2D Operations on Real Data (Thingi10K)

Real-data evaluation and hardening of the standalone 2D geometry modules (`DelaunayMesh2`, `ConstrainedDelaunayMesh2`, `Clipper2`, and `SnapRounding2`) against Thingi10K slices, silhouettes, and polygon offsets (#2743). Quality mesh refinement (`QualityMesh2`) and 3D callers are out of scope.

## How it was measured

- **Canary & self-test:** procedural `SteppedHollowTower` with exact integer-coordinate slices and analytical expected areas, built with `dotnet build benchmarks/RealData2DBenchmark/RealData2DBenchmark.csproj -c Release -f net10.0` and run via `dotnet benchmarks/RealData2DBenchmark/bin/Release/net10.0/RealData2DBenchmark.dll canary` and `selftest`.
- **Thingi10K stratified A/B:** interleaved comparison on 350 stratified Thingi10K models (`benchmarks/RealData2DBenchmark/run_corpus.py`) against `origin/master` (`8b92a2e`) on the same machine, 2 concurrent model pairs, 120 s per-model budget.
- **Inputs per model:** 5 fractional + 1 vertex-level Z-slice, +Z and tilted `(1,2,3)` silhouettes, `+`/`-` offsets at `0.002`, `0.01`, `0.05` of diagonal (`Round`, `Miter`, `Bevel`), pairwise slice booleans, and CDT/SnapRounding on normalized, UTM-shifted, binary-scaled, and wedge inputs.
- **Exact oracles:** `ExactOracles` checks CDT (constraint edges, empty Delaunay circumcircles via adaptive predicates, no overlaps, area parity), Clipper2 (CCW outers, CW holes, non-crossing, nesting, area parity), SnapRounding2 (exact snapped segment topology), and `2^k` scale bit identity (`2^-10` and `2^10`).

## Canary

`SteppedHollowTower` passes 34/34 exact oracle, area, offset, boolean, silhouette, CDT, SnapRounding2, and `2^k` bit-identity checks with `0` failures. `selftest` passes with `0` failures.

## 350-Model Thingi10K A/B Results

All 350 models loaded and finished within budget on both sides (`timed_out_budget: 0`, `regressions: 0`). The 6,300 non-Clipper2 subcases (`DelaunayMesh2`, `ConstrainedDelaunayMesh2`, `SnapRounding2`) matched `origin/master` with `0` status/result mismatches.

| Module | Side | Cases | Ok | Empty | Refused | Defect | Exc | >20s | 2k Fail | MedMs | P95Ms | MaxMs | SumSec |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| CDT | Before | 6156 | 6156 | 0 | 0 | 0 | 0 | 0 | 0/700 | 13.1 | 67.9 | 1817.6 | 119.5 |
| CDT | After | 6156 | 6156 | 0 | 0 | 0 | 0 | 0 | 0/700 | 12.9 | 67.9 | 1597.0 | 118.8 |
| Clipper2 | Before | 10440 | 9785 | 549 | 0 | 106 | 0 | 2 | 0/3418 | 5.5 | 851.5 | 23953.3 | 877.8 |
| Clipper2 | After | 10440 | 9891 | 549 | 0 | 0 | 0 | 0 | 0/3500 | 11.1 | 526.1 | 8553.2 | 581.3 |
| DelaunayMesh2 | Before | 700 | 700 | 0 | 0 | 0 | 0 | 0 | 0/1368 | 41.1 | 211.8 | 406.7 | 36.2 |
| DelaunayMesh2 | After | 700 | 700 | 0 | 0 | 0 | 0 | 0 | 0/1368 | 41.5 | 212.0 | 380.3 | 36.0 |
| SnapRounding2 | Before | 3500 | 3500 | 0 | 0 | 0 | 0 | 0 | 0/2796 | 49.9 | 222.6 | 1096.2 | 252.6 |
| SnapRounding2 | After | 3500 | 3500 | 0 | 0 | 0 | 0 | 0 | 0/2796 | 49.8 | 231.5 | 1008.1 | 253.3 |

Baseline `origin/master` exhibited 106 invalid `Clipper2` results across 10,440 calls: `VertexPinchCrossing` (58), `ProperCrossing` (43), `VertexOnSegmentInterior` (11), `OuterNotCCW` (5), `CollinearOverlap` (5), `OverlappingHoles` (2), and `OverlappingResultPolygons` (2) (some cases fail multiple checks). All 106 are eliminated (`0` defects after). Total `Clipper2` corpus runtime dropped from `877.8 s` to `581.3 s` (-34%), with zero calls over 20 s (`2 -> 0`).

### Per-Subcase Breakdown

| Subcase | Before Ok/Def | After Ok/Def | Before Med/P95/Max (ms) | After Med/P95/Max (ms) |
|---|---:|---:|---:|---:|
| `Clipper2:clip_slice_resolve` | 2040 / 0 | 2040 / 0 | 0.9 / 19.8 / 199.8 | 3.7 / 29.2 / 309.1 |
| `Clipper2:clip_silhouette_z` | 350 / 0 | 350 / 0 | 118.2 / 3043.8 / 23953.3 | 123.7 / 1515.4 / 2612.2 |
| `Clipper2:clip_silhouette_tilted` | 346 / 4 | 350 / 0 | 259.4 / 4479.7 / 21578.1 | 170.4 / 1115.8 / 2085.6 |
| `Clipper2:clip_offset_bevel` | 1938 / 0 | 1938 / 0 | 4.7 / 60.9 / 7892.8 | 10.4 / 83.2 / 7429.3 |
| `Clipper2:clip_offset_miter` | 1926 / 0 | 1926 / 0 | 4.9 / 58.6 / 7141.6 | 9.3 / 86.9 / 8363.5 |
| `Clipper2:clip_offset_round` | 1930 / 0 | 1930 / 0 | 13.3 / 111.4 / 7950.8 | 18.3 / 123.6 / 8553.2 |
| `Clipper2:clip_boolean_union` | 349 / 1 | 350 / 0 | 3.8 / 26.3 / 146.8 | 7.0 / 39.6 / 151.9 |
| `Clipper2:clip_boolean_intersection` | 331 / 1 | 332 / 0 | 1.5 / 17.5 / 206.9 | 3.7 / 31.1 / 167.2 |
| `Clipper2:clip_boolean_difference` | 293 / 41 | 334 / 0 | 2.3 / 30.2 / 179.3 | 5.8 / 108.5 / 406.9 |
| `Clipper2:clip_boolean_xor` | 282 / 59 | 341 / 0 | 2.1 / 20.3 / 258.7 | 8.3 / 96.6 / 554.9 |
| `CDT` (6 subcases combined) | 6156 / 0 | 6156 / 0 | 13.1 / 67.9 / 1817.6 | 12.9 / 67.9 / 1597.0 |
| `DelaunayMesh2` (`dt_slice_mid`, `dt_xy`) | 700 / 0 | 700 / 0 | 41.1 / 211.8 / 406.7 | 41.5 / 212.0 / 380.3 |
| `SnapRounding2` (10 subcases combined) | 3500 / 0 | 3500 / 0 | 49.9 / 222.6 / 1096.2 | 49.8 / 231.5 / 1008.1 |

## Root Causes & Procedural Fixtures

All failures occurred in `Clipper2`. Every fix has procedural unit tests in `tests/geometry3Sharp.Clipper2.Tests/Clipper2RealDataRegressionTests.cs`:

- **Exact 192-bit area, slope, and intersection predicates (`Clipper.Core.cs`, `Clipper.Engine.cs`, `ClipperFrame.cs`, `Clipper2Polygons.cs`):** Replaced `double` shoelace areas, slope `TopX` products, `GetLineIntersectPt`, and `SegsIntersect` with `Int192` / `BigInteger` exact evaluation guarded by proved error-bounded IEEE `double` fast filters (and `UInt128.DivRem` on `.NET 7+`). Added `[long.MinValue, long.MaxValue]` saturation in `RoundAddMulDivToEven` so extrapolated `DoHorizontal` slope queries never overflow.
- **Exact planar post-repair (`Clipper.PlanarRepair.cs`, `Clipper.Engine.cs`):** Added `ClipperPlanarRepair.HasDefect`, `RepairPaths`, and `RepairTree` after `Clipper64.Execute`. When downstream scanbeam rounding leaves proper crossings, T-junctions, collinear overlaps, inverted/degenerate rings, or vertex-pinch crossings, exact iterated unit-pixel snap-rounding and DCEL extraction with per-vertex `useExactPairAtVert` bijection checks restore valid planar nesting (`106 -> 0` defects).
- **Generalized Morton spatial tree union (`Clipper2Polygons.cs`):** Extended `TryExecuteSpatialTreeUnion` (`SpatialTreeUnionThreshold = 2048`, `SpatialTreeMaxOtherPaths = 256`) to isolate touching convex-positive triangles alongside negative/non-convex slivers and merge non-touching Morton-ordered leaves hierarchically, cutting silhouette union P95/Max latencies up to 10x.

## Weakest Point

- Every non-reverse `Clipper64.Execute` call runs `ClipperPlanarRepair.HasDefect` to certify planar validity, raising small-input median `Clipper2` time (`5.5 ms -> 11.1 ms`) while total time across the 350-model suite drops by 34% (`877.8 s -> 581.3 s`).
- Complex intersecting inputs that trigger `ClipperPlanarRepair` run up to 20 snap-rounding passes (failing closed if non-convergent) and increase P95 latency on binary booleans (e.g., `clip_boolean_difference` P95 `30.2 ms -> 108.5 ms`).
- Peak `clip_offset_round` max on dense ~9k-vertex slices is ~1.08x `origin/master` (`8.55 s` vs `7.95 s`).
- Scope covers standalone `DelaunayMesh2`, `ConstrainedDelaunayMesh2`, `Clipper2`, and `SnapRounding2` only; `QualityMesh2` refinement and 3D callers were not modified or benchmarked.
