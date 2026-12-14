# 2D Operations on Real Data (Thingi10K)

Real-data evaluation and hardening of the standalone 2D geometry modules (`DelaunayMesh2`, `ConstrainedDelaunayMesh2`, `Clipper2`, and `SnapRounding2`) against Thingi10K slices, silhouettes, and polygon offsets (#2743). Quality mesh refinement (`QualityMesh2`) and 3D callers are out of scope.

## How it was measured

- **Canary & self-test:** procedural `SteppedHollowTower` with exact integer-coordinate slices and analytical expected areas, built with `dotnet build benchmarks/RealData2DBenchmark/RealData2DBenchmark.csproj -c Release -f net10.0` and run via `dotnet benchmarks/RealData2DBenchmark/bin/Release/net10.0/RealData2DBenchmark.dll canary` and `selftest`.
- **Thingi10K stratified A/B:** interleaved comparison on 350 stratified Thingi10K models against `origin/master` (`99a6d45`) on the same machine, 2 concurrent model pairs, 120 s per-model budget.
- **Inputs per model:** 5 fractional + 1 vertex-level Z-slice, +Z and tilted `(1,2,3)` silhouettes, `+`/`-` offsets at `0.002`, `0.01`, `0.05` of diagonal (`Round`, `Miter`, `Bevel`), pairwise slice booleans, and CDT/SnapRounding on normalized, UTM-shifted, binary-scaled, and wedge inputs.
- **Exact oracles & area telemetry:** `ExactOracles` checks CDT (constraint edges, empty Delaunay circumcircles via adaptive predicates, no overlaps, area parity), Clipper2 (planar validity: CCW outers, CW holes, non-crossing, no vertex pinches or collinear overlaps, proper nesting — not area parity), SnapRounding2 (exact snapped segment topology), and `2^k` scale bit identity (`2^-10` and `2^10`). Pre- vs post-repair exact shoelace area deltas are recorded per operation via `ClipperPlanarRepair.RepairEventLog`.
- **Microbenchmark & CPU profile:** BenchmarkDotNet v0.14.0 (`[MemoryDiagnoser]`) on 20 fixed real-data P25–P75 calls (`7` Difference, `7` Offset, `6` Union) plus 1 `Canary` across 4 variants (`Master`, `ExactOnly`, `PlusDefectCheck`, `PlusRepair`), paired with `dotnet-trace` CPU stacks across 20 calls (`RunTraceBatch`).

## Canary

`SteppedHollowTower` passes 34/34 exact oracle, area, offset, boolean, silhouette, CDT, SnapRounding2, and `2^k` bit-identity checks with `0` failures. `selftest` passes with `0` failures.

## 350-Model Thingi10K A/B Results

All 350 models loaded and finished within budget on both sides (`timed_out_budget: 0`, `regressions: 0`). All 6,300 non-Clipper2 subcases (`DelaunayMesh2`, `ConstrainedDelaunayMesh2`, `SnapRounding2`) matched `origin/master` with `0` status/result mismatches.

| Module | Side | Cases | Ok | Empty | Refused | Defect | Exc | >20s | 2k Fail | MedMs | P95Ms | MaxMs | SumSec |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| CDT | Before | 6156 | 6156 | 0 | 0 | 0 | 0 | 0 | 0/700 | 12.9 | 65.9 | 1681.4 | 119.8 |
| CDT | After | 6156 | 6156 | 0 | 0 | 0 | 0 | 0 | 0/700 | 13.1 | 64.7 | 1519.2 | 119.9 |
| Clipper2 | Before | 10440 | 9785 | 549 | 0 | 106 | 0 | 2 | 0/3418 | 5.6 | 852.4 | 27712.8 | 893.8 |
| Clipper2 | After | 10440 | 9891 | 549 | 0 | 0 | 0 | 0 | 0/3500 | 9.6 | 544.0 | 9563.6 | 569.5 |
| DelaunayMesh2 | Before | 700 | 700 | 0 | 0 | 0 | 0 | 0 | 0/1368 | 41.7 | 224.8 | 400.5 | 36.7 |
| DelaunayMesh2 | After | 700 | 700 | 0 | 0 | 0 | 0 | 0 | 0/1368 | 40.8 | 211.9 | 440.9 | 36.1 |
| SnapRounding2 | Before | 3500 | 3500 | 0 | 0 | 0 | 0 | 0 | 0/2796 | 49.9 | 236.7 | 1042.0 | 255.9 |
| SnapRounding2 | After | 3500 | 3500 | 0 | 0 | 0 | 0 | 0 | 0/2796 | 50.5 | 233.1 | 996.0 | 257.1 |

Baseline `origin/master` exhibited 106 invalid `Clipper2` results across 10,440 calls: `VertexPinchCrossing` (58), `ProperCrossing` (43), `VertexOnSegmentInterior` (11), `OuterNotCCW` (5), `CollinearOverlap` (5), `OverlappingHoles` (2), and `OverlappingResultPolygons` (2) (some cases fail multiple checks). All 106 are eliminated (`0` defects after). Total `Clipper2` corpus runtime dropped from `893.8 s` to `569.5 s` (-36.3%), with P95 falling `852.4 -> 544.0 ms` and zero calls over 20 s (`2 -> 0`).

### Per-Subcase Breakdown

| Subcase | Before Ok/Def | After Ok/Def | Before Med/P95/Max (ms) | After Med/P95/Max (ms) | SumSec (Before → After) | Baseline Defect Kinds |
|---|---:|---:|---:|---:|---:|---|
| `Clipper2:clip_slice_resolve` | 2040 / 0 | 2040 / 0 | 0.9 / 22.3 / 190.4 | 1.6 / 27.3 / 222.7 | 9.91 → 14.89 | `—` |
| `Clipper2:clip_silhouette_z` | 350 / 0 | 350 / 0 | 122.5 / 3130.7 / 27712.8 | 115.0 / 1734.0 / 2947.4 | 289.34 → 129.49 | `—` |
| `Clipper2:clip_silhouette_tilted` | 346 / 4 | 350 / 0 | 266.2 / 4611.9 / 24368.2 | 157.1 / 1094.0 / 1964.9 | 345.67 → 116.49 | CollinearOverlap (2), VertexPinch (2), OverlapPolys (2) |
| `Clipper2:clip_offset_bevel` | 1938 / 0 | 1938 / 0 | 5.4 / 70.4 / 8581.3 | 8.7 / 70.5 / 7887.7 | 69.60 → 82.04 | `—` |
| `Clipper2:clip_offset_miter` | 1926 / 0 | 1926 / 0 | 5.0 / 64.5 / 8257.1 | 7.9 / 74.9 / 8508.5 | 67.44 → 79.23 | `—` |
| `Clipper2:clip_offset_round` | 1930 / 0 | 1930 / 0 | 12.5 / 94.8 / 8881.6 | 16.8 / 113.9 / 9563.6 | 102.22 → 119.15 | `—` |
| `Clipper2:clip_boolean_union` | 349 / 1 | 350 / 0 | 3.7 / 19.1 / 151.2 | 5.0 / 32.5 / 158.5 | 2.84 → 3.23 | VertexOnSeg (1), CollinearOverlap (1) |
| `Clipper2:clip_boolean_intersection` | 331 / 1 | 332 / 0 | 1.6 / 17.1 / 235.6 | 2.4 / 29.7 / 276.2 | 1.82 → 2.79 | ProperCrossing (1) |
| `Clipper2:clip_boolean_difference` | 293 / 41 | 334 / 0 | 2.2 / 26.2 / 106.4 | 3.8 / 123.0 / 587.1 | 2.66 → 9.80 | Pinch (23), Crossing (17), SegInt (3), Col/Hole/Outer (3) |
| `Clipper2:clip_boolean_xor` | 282 / 59 | 341 / 0 | 2.2 / 23.2 / 282.5 | 7.0 / 176.8 / 441.6 | 2.27 → 12.38 | Pinch (33), Crossing (25), SegInt (7), Outer (4), Col/Hole (2) |
| `CDT` (6 subcases combined) | 6156 / 0 | 6156 / 0 | 12.9 / 65.9 / 1681.4 | 13.1 / 64.7 / 1519.2 | 119.8 → 119.9 | `—` |
| `DelaunayMesh2` (2 subcases combined) | 700 / 0 | 700 / 0 | 41.7 / 224.8 / 400.5 | 40.8 / 211.9 / 440.9 | 36.7 → 36.1 | `—` |
| `SnapRounding2` (10 subcases combined) | 3500 / 0 | 3500 / 0 | 49.9 / 236.7 / 1042.0 | 50.5 / 233.1 / 996.0 | 255.9 → 257.1 | `—` |

### Per-Operation Repair Area Change

Exact pre- vs post-repair area delta telemetry from `ClipperPlanarRepair.RepairEventLog` across all 350 Thingi10K models (`10,440` calls; `359` repaired calls / `844` internal `Execute` repair events because Morton-tree silhouettes run hierarchical `Execute` stages):

| Operation | Repaired Calls | Events | Med \|ΔGrid²\| | Max \|ΔGrid²\| | Med \|ΔWorld\| | Max \|ΔWorld\| | Max Rel \|Δ\| | Sum Signed ΔGrid² |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| `Clipper2:clip_boolean_difference` | 82 | 82 | 2.238e+11 | 2.663e+12 | 2.931e-10 | 3.609e-08 | 9.281e-01 | -2.835e+13 |
| `Clipper2:clip_boolean_intersection` | 1 | 1 | 1.672e+10 | 1.672e+10 | 5.666e-11 | 5.666e-11 | 1.451e-13 | -1.672e+10 |
| `Clipper2:clip_boolean_union` | 1 | 1 | 0.000 | 0.000 | 0.000e+00 | 0.000e+00 | 0.000e+00 | 0.000 |
| `Clipper2:clip_boolean_xor` | 101 | 101 | 3.661e+11 | 5.274e+12 | 3.400e-10 | 7.148e-08 | 9.864e-01 | -5.986e+13 |
| `Clipper2:clip_offset_*` (`bevel`/`miter`/`round`) | 0 | 0 | 0.000 | 0.000 | 0.000e+00 | 0.000e+00 | 0.000e+00 | 0.000 |
| `Clipper2:clip_silhouette_tilted` | 68 | 136 | 7.870e+07 | 4.849e+10 | 1.077e-13 | 2.213e-10 | 1.394e-12 | +1.176e+11 |
| `Clipper2:clip_silhouette_z` | 106 | 523 | 7.123e+06 | 1.172e+11 | 6.501e-15 | 5.377e-10 | 7.965e-12 | +4.614e+11 |
| `Clipper2:clip_slice_resolve` | 0 | 0 | 0.000 | 0.000 | 0.000e+00 | 0.000e+00 | 0.000e+00 | 0.000 |
| **Clipper2 Total** | **359** | **844** | **1.837e+08** | **5.274e+12** | **3.010e-13** | **7.148e-08** | **9.864e-01** | **-8.765e+13** |

- Most events (`816/844`) have relative area change `<= 1.99e-4`, including `clip_silhouette_*` (`<= 7.97e-12`) and `clip_boolean_intersection`/`union` (`<= 1.45e-13`).
- All `28` events with higher relative delta (`0.613`–`0.986`) occur exclusively on `clip_boolean_difference` / `clip_boolean_xor` between nearly identical cross-sections (e.g., models `548870`, `250042`, `97660`, `43868`), where true symmetric-difference area is zero modulo 1-grid-unit discretization ribbons (`1.09e-11` to `7.29e-9` world² on input slices of `36` to `5546` world²). Maximum absolute world-area delta across all 10,440 calls is `7.148e-08` world².

### Median Slowdown Investigation (BenchmarkDotNet + `dotnet-trace`)

Profiling 20 fixed real-data P25–P75 calls (`Difference_7`, `Offset_7`, `Union_6`) plus 1 analytical `Canary` isolated why overall median rose from `5.6 ms` to `13.1 ms` at `0afb89e`:

- **Before (`0afb89e`):** `dotnet-trace` (`9,978.39 ms` across `RunTraceBatch`) showed `ClipperPlanarRepair.HasDefectInternal` alone consumed `46.17%` (`4,607.30 ms`) of total inclusive time (`HasEdgePairDefect` `27.28%`, `ComputeRingNestingBySweep` `14.88%`, `HasHierarchyOrOverlapDefect` `14.01%`), driven by per-call array/sort/hash allocations (`1.92x` BDN alloc ratio on clean calls), running two full segment-level AVL sweeps, and omitting a fast path for clean convex single rings.
- **Fixes applied:** `[ThreadStatic] DefectScratch` pooled flat buffers, exact O(V) `IsCleanConvexSingleRing` pre-filter (behind `SafeCrossCoord` IEEE-754 double error bounds + `Int192` fallback), and a single fused threaded Y-monotone-chain sweep (`HasEdgePairAndNestingDefect`) combining crossings, overlaps, T-junctions, exterior winding, and nesting in one pass.
- **After (`HEAD`):** In `dotnet-trace` (`8,983.19 ms` across `RunTraceBatch`), `HasDefectInternal` dropped `46.17% -> 12.24%` (`4,607.30 -> 1,099.18 ms`), and BDN `PlusDefectCheck` dropped `2.72x -> 1.44x` (`61,217.48 -> 25,386.91 us`) with `Alloc Ratio` falling from `1.92x -> 1.00x` (`15,462.64 -> 8,093.02 KB` vs `8,074.80 KB` baseline). Adding symmetric 35-iteration Tier-1 PGO warmup in the final BDN harness moved `All20 Master` from `22.77 ms` (Cold Tier-0 outlier) to `17.59 ms`, while individual buckets stayed closely matched (`Canary 15.79 vs 15.79 us`, `Difference_7 6.76 vs 6.74 ms`, `Offset_7 8.41 vs 8.61 ms`, `Union_6 2.24 vs 2.24 ms`).

| Bucket | Variant | Before Mean (us) | Before Ratio / Alloc | After Mean (us) | After Ratio / Alloc |
|---|---|---:|---:|---:|---:|
| `All20` | `Master` | 22,772.56 | 1.01x / 1.00x (8074.23 KB) | 17,590.63 | 1.00x / 1.00x (8074.80 KB) |
| `All20` | `ExactOnly` | 19,416.11 | 0.86x / 1.00x (8087.23 KB) | 20,036.86 | 1.14x / 1.00x (8087.23 KB) |
| `All20` | `PlusDefectCheck` | 61,217.48 | 2.72x / 1.92x (15462.64 KB) | 25,386.91 | 1.44x / 1.00x (8093.02 KB) |
| `All20` | `PlusRepair` | 59,444.18 | 2.64x / 2.18x (17622.13 KB) | 32,012.32 | 1.82x / 1.29x (10431.85 KB) |
| `Canary` | `Master / Exact / +Def / +Rep` | 15.79 / 16.77 / 28.98 / 28.42 | 1.84x / 1.68x alloc (+Def) | 15.79 / 16.20 / 21.54 / 22.08 | 1.36x / 1.00x alloc (+Def) |
| `Difference_7` | `Master / Exact / +Def / +Rep` | 6,764.48 / 8,029.16 / 19,515.95 / 25,074.59 | 2.89x / 1.88x alloc (+Def) | 6,742.89 / 7,922.40 / 9,824.30 / 15,366.30 | 1.46x / 1.01x alloc (+Def), 2.28x (+Rep) |
| `Offset_7` | `Master / Exact / +Def / +Rep` | 8,405.78 / 9,453.30 / 27,512.64 / 26,060.30 | 3.27x / 1.93x alloc (+Def) | 8,607.92 / 9,707.78 / 12,308.25 / 12,067.81 | 1.43x / 1.00x alloc (+Def), 1.40x (+Rep) |
| `Union_6` | `Master / Exact / +Def / +Rep` | 2,238.58 / 2,607.91 / 6,804.62 / 7,052.24 | 3.04x / 1.97x alloc (+Def) | 2,241.73 / 2,569.44 / 3,603.31 / 3,470.78 | 1.61x / 1.00x alloc (+Def), 1.55x (+Rep) |

**Top-5 inclusive methods (`dotnet-trace`, excluding harness entrypoint frames):**
- **Before (`total_ms = 9,978.39 ms`):** `Clipper2Polygons.Run` (98.98%, 9,876.37 ms), `Clipper64.Execute(..., Paths64, Paths64)` (47.96%, 4,785.27 ms), `ClipperPlanarRepair.HasDefectInternal` (46.17%, 4,607.30 ms), `Clipper64.Execute(..., PolyTree64, Paths64)` (41.13%, 4,104.56 ms), `Clipper2Polygons.Boolean` (40.78%, 4,069.31 ms).
- **After (`total_ms = 8,983.19 ms`):** `Clipper2Polygons.Run` (98.60%, 8,857.36 ms), `Clipper2Polygons.<Boolean>b__0` (65.87%, 5,917.24 ms), `Clipper64.Execute(..., PolyTree64, Paths64)` (54.20%, 4,868.79 ms), `Clipper2Polygons.Boolean` (49.56%, 4,452.40 ms), `System.Buffer.MemmoveInternal` (30.45%, 2,735.02 ms); `ClipperPlanarRepair.HasDefectInternal` dropped to #14 in Clipper2 (`12.24%`, `1,099.18 ms`).

### Algorithmic Scaling Pins

Measured in Release (`net10.0`) via `dotnet run --project benchmarks/RealData2DBenchmark/RealData2DBenchmark.csproj -c Release -f net10.0 --no-build -- scaling` (paired with deterministic operation-count assertions in `Clipper2RealDataRegressionTests`):

| Routine | Workload | Scale Series | Elapsed (ms) | Exact Sweep Ops | Pre-Sweep Baseline Note |
|---|---|---|---:|---:|---|
| `ExtractBoundaryCyclesDcel` (via `RepairPaths`) | `C` disjoint 4x4 squares + 1 bowtie | `C = 2k / 4k / 8k / 16k / 32k` | `488.41 / 456.24 / 380.18 / 664.52 / 1106.90` | `67,929 / 147,791 / 319,509 / 686,939 / 1,469,793` | Quadratic `O(C*E)`: `8k` `1.2 s`, `16k` `3.8 s`, `32k` `15.4 s` |
| `HasDefect(PolyTree64)` | Regular outer + `m` interior CW holes | `(n, m) = (5k,1k) / (10k,2k) / (20k,4k) / (40k,8k)` | `5.52 / 9.05 / 24.51 / 47.60` | `52,663 / 105,321 / 210,626 / 421,227` | Quadratic `O(n*m)`: `(20k, 4k)` took `+735 ms` |
| `HasEdgePairDefect` (via `HasDefect(Paths64)`) | `m` parallel diagonal strips (`1e7`) | `m = 1k / 2k / 4k / 8k` | `3.81 / 7.45 / 13.79 / 24.04` | `44,885 / 96,755 / 207,493 / 442,967` | BVH `O(E²)`: `8k` strips `14.2 s`; `Execute` on/off: `1735.44 / 1647.33 ms` at `m=8k` |
| `RepairPaths` Phase 2a+2b sweeps | `m` parallel diagonal strips (`1e7`) + bowtie | `m = 1k / 2k / 4k / 8k` | `18.24 / 37.58 / 75.94 / 181.07` | P2a: `154k / 330k / 704k / 1.50M`; P2b: `78k / 169k / 358k / 771k` | Pre-sweep `O(E²)` BVH took `8.7 s` at `m = 4k` |
| `Clipper64.Execute(Xor, NonZero)` Phase 2a+2b | `m` parallel diagonal strips (`1e7`) + Xor defect | `m = 1k / 2k / 4k / 8k` | On `39.39 / 80.60 / 323.53 / 1871.25` vs Off `13.52 / 101.25 / 279.29 / 1724.23` | P2a: `78k / 167k / 356k / 756k`; P2b: `78k / 168k / 359k / 776k` | Pre-sweep BVH took `26.8 s vs 1.0 s` at `m = 8k` |

## Root Causes & Procedural Fixtures

All failures occurred in `Clipper2`. Every fix has procedural unit tests in `tests/geometry3Sharp.Clipper2.Tests/Clipper2RealDataRegressionTests.cs`:

- **Exact 192-bit area, slope, and intersection predicates (`Clipper.Core.cs`, `Clipper.Engine.cs`, `ClipperFrame.cs`, `Clipper2Polygons.cs`):** Replaced `double` shoelace areas, slope `TopX` products, `GetLineIntersectPt`, and `SegsIntersect` with `Int192` / `BigInteger` exact evaluation guarded by proved error-bounded IEEE `double` fast filters (and `UInt128.DivRem` on `.NET 7+`). Added `[long.MinValue, long.MaxValue]` saturation in `RoundAddMulDivToEven` and horizontal `TopX` (`topY == botY`).
- **Exact planar validation & threaded sweep repair (`Clipper.PlanarRepair.cs`, `Clipper.Engine.cs`):** Added `ClipperPlanarRepair.HasDefect`, `RepairPaths`, and `RepairTree` after `Clipper64.Execute`. `HasDefect` uses `[ThreadStatic]` flat pooled buffers, an exact O(V) `IsCleanConvexSingleRing` fast path, and a fused O((C+H) log C + E) threaded monotone-chain AVL sweep (`HasEdgePairAndNestingDefect`). Repair uses exact Bentley-Ottmann Phase 2a splitting, directed hot-pixel Phase 2b splitting, and DCEL Phase 3 extraction with AVL nesting (`O((E+C) log E)`), eliminating all 106 Thingi10K defects.
- **Generalized Morton spatial tree union (`Clipper2Polygons.cs`):** Extended `TryExecuteSpatialTreeUnion` (`SpatialTreeUnionThreshold = 2048`, `SpatialTreeMaxOtherPaths = 256`) to isolate touching convex-positive triangles alongside negative/non-convex slivers and merge non-touching Morton-ordered leaves hierarchically, cutting silhouette union P95/Max latencies up to 10x.

## Weakest Point

- Every non-reverse `Clipper64.Execute` call runs `ClipperPlanarRepair.HasDefect` to certify planar validity, raising overall median `Clipper2` time (`5.6 ms -> 9.6 ms`, `1.44x` BDN mean on clean P25–P75 calls with `1.00x` heap allocations) while cutting total corpus runtime by 36.3% (`893.8 s -> 569.5 s`).
- Complex intersecting inputs that trigger `ClipperPlanarRepair` run up to 20 snap-rounding passes (failing closed if non-convergent) and increase P95 latency on binary booleans (e.g., `clip_boolean_difference` P95 `26.2 ms -> 123.0 ms`).
- Peak `clip_offset_round` max on dense ~9k-vertex slices is ~1.08x `origin/master` (`9.56 s` vs `8.88 s`).
- Scope covers standalone `DelaunayMesh2`, `ConstrainedDelaunayMesh2`, `Clipper2`, and `SnapRounding2` only; `QualityMesh2` refinement and 3D callers were not modified or benchmarked.
