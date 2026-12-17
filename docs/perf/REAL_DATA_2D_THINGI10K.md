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
| CDT | Before | 6156 | 6156 | 0 | 0 | 0 | 0 | 0 | 0/700 | 12.8 | 67.4 | 1592.7 | 119.2 |
| CDT | After | 6156 | 6156 | 0 | 0 | 0 | 0 | 0 | 0/700 | 13.0 | 64.7 | 1692.9 | 119.7 |
| Clipper2 | Before | 10440 | 9785 | 549 | 0 | 106 | 0 | 2 | 0/3418 | 5.4 | 832.4 | 23202.5 | 882.5 |
| Clipper2 | After | 10440 | 9891 | 549 | 0 | 0 | 0 | 0 | 0/3500 | 9.9 | 526.5 | 9103.6 | 561.2 |
| DelaunayMesh2 | Before | 700 | 700 | 0 | 0 | 0 | 0 | 0 | 0/1368 | 41.8 | 208.4 | 421.9 | 37.2 |
| DelaunayMesh2 | After | 700 | 700 | 0 | 0 | 0 | 0 | 0 | 0/1368 | 41.3 | 211.0 | 406.7 | 36.1 |
| SnapRounding2 | Before | 3500 | 3500 | 0 | 0 | 0 | 0 | 0 | 0/2796 | 49.9 | 225.8 | 1064.8 | 254.5 |
| SnapRounding2 | After | 3500 | 3500 | 0 | 0 | 0 | 0 | 0 | 0/2796 | 50.1 | 231.8 | 1041.3 | 256.7 |

Baseline `origin/master` exhibited 106 invalid `Clipper2` results across 10,440 calls: `VertexPinchCrossing` (58), `ProperCrossing` (43), `VertexOnSegmentInterior` (11), `OuterNotCCW` (5), `CollinearOverlap` (5), `OverlappingHoles` (2), and `OverlappingResultPolygons` (2) (some cases fail multiple checks). All 106 are eliminated (`0` defects after). Total `Clipper2` corpus runtime dropped from `882.5 s` to `561.2 s` (-36.4%), with P95 falling `832.4 -> 526.5 ms` and zero calls over 20 s (`2 -> 0`).

### Per-Subcase Breakdown

| Subcase | Before Ok/Def | After Ok/Def | Before Med/P95/Max (ms) | After Med/P95/Max (ms) | SumSec (Before → After) | Baseline Defect Kinds |
|---|---:|---:|---:|---:|---:|---|
| `Clipper2:clip_slice_resolve` | 2040 / 0 | 2040 / 0 | 0.9 / 22.3 / 191.0 | 1.4 / 28.2 / 311.9 | 9.63 → 14.77 | `—` |
| `Clipper2:clip_silhouette_z` | 350 / 0 | 350 / 0 | 129.3 / 3379.3 / 23202.5 | 122.2 / 1614.5 / 3106.8 | 284.05 → 125.49 | `—` |
| `Clipper2:clip_silhouette_tilted` | 346 / 4 | 350 / 0 | 242.2 / 4606.3 / 21298.6 | 164.8 / 1045.8 / 2211.4 | 341.24 → 115.98 | CollinearOverlap (2), VertexPinch (2), OverlapPolys (2) |
| `Clipper2:clip_offset_bevel` | 1938 / 0 | 1938 / 0 | 5.4 / 70.0 / 7873.0 | 8.8 / 70.2 / 7932.5 | 69.53 → 81.62 | `—` |
| `Clipper2:clip_offset_miter` | 1926 / 0 | 1926 / 0 | 4.8 / 64.0 / 7423.8 | 8.0 / 78.0 / 8632.1 | 66.29 → 81.41 | `—` |
| `Clipper2:clip_offset_round` | 1930 / 0 | 1930 / 0 | 13.1 / 100.8 / 7938.3 | 16.6 / 104.9 / 9103.6 | 101.96 → 118.00 | `—` |
| `Clipper2:clip_boolean_union` | 349 / 1 | 350 / 0 | 3.7 / 15.6 / 201.2 | 5.1 / 30.5 / 114.0 | 2.69 → 3.19 | VertexOnSeg (1), CollinearOverlap (1) |
| `Clipper2:clip_boolean_intersection` | 331 / 1 | 332 / 0 | 1.5 / 20.1 / 119.1 | 2.5 / 24.7 / 144.0 | 1.78 → 2.44 | ProperCrossing (1) |
| `Clipper2:clip_boolean_difference` | 293 / 41 | 334 / 0 | 2.2 / 27.2 / 154.0 | 4.2 / 104.9 / 487.8 | 2.78 → 8.79 | Pinch (23), Crossing (17), SegInt (3), Col/Hole/Outer (3) |
| `Clipper2:clip_boolean_xor` | 282 / 59 | 341 / 0 | 2.2 / 23.5 / 310.1 | 6.3 / 142.2 / 334.5 | 2.58 → 9.52 | Pinch (33), Crossing (25), SegInt (7), Outer (4), Col/Hole (2) |
| `CDT` (6 subcases combined) | 6156 / 0 | 6156 / 0 | 12.8 / 67.4 / 1592.7 | 13.0 / 64.7 / 1692.9 | 119.2 → 119.7 | `—` |
| `DelaunayMesh2` (2 subcases combined) | 700 / 0 | 700 / 0 | 41.8 / 208.4 / 421.9 | 41.3 / 211.0 / 406.7 | 37.2 → 36.1 | `—` |
| `SnapRounding2` (10 subcases combined) | 3500 / 0 | 3500 / 0 | 49.9 / 225.8 / 1064.8 | 50.1 / 231.8 / 1041.3 | 254.5 → 256.7 | `—` |

### Per-Operation Repair Area Change

Exact pre- vs post-repair area delta telemetry from `ClipperPlanarRepair.RepairEventLog` across all 350 Thingi10K models (`10,440` calls; `359` repaired calls / `844` internal `Execute` repair events because Morton-tree silhouettes run hierarchical `Execute` stages; every event converges in 1 Hobby snap-rounding pass with `L_inf <= 0.5` grid-unit vertex drift):

| Operation | Repaired Calls | Events | Med \|ΔGrid²\| | Max \|ΔGrid²\| | Med \|ΔWorld\| | Max \|ΔWorld\| | Max Rel \|Δ\| | Sum Signed ΔGrid² |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| `Clipper2:clip_boolean_difference` | 82 | 82 | 2.238e+11 | 2.663e+12 | 2.885e-10 | 3.609e-08 | 9.556e-01 | -2.840e+13 |
| `Clipper2:clip_boolean_intersection` | 1 | 1 | 1.537e+10 | 1.537e+10 | 5.206e-11 | 5.206e-11 | 1.333e-13 | -1.537e+10 |
| `Clipper2:clip_boolean_union` | 1 | 1 | 0.000 | 0.000 | 0.000e+00 | 0.000e+00 | 0.000e+00 | 0.000 |
| `Clipper2:clip_boolean_xor` | 101 | 101 | 3.648e+11 | 5.274e+12 | 3.400e-10 | 7.148e-08 | 9.864e-01 | -6.017e+13 |
| `Clipper2:clip_offset_*` (`bevel`/`miter`/`round`) | 0 | 0 | 0.000 | 0.000 | 0.000e+00 | 0.000e+00 | 0.000e+00 | 0.000 |
| `Clipper2:clip_silhouette_tilted` | 68 | 136 | 7.870e+07 | 4.849e+10 | 1.077e-13 | 2.213e-10 | 1.394e-12 | +1.176e+11 |
| `Clipper2:clip_silhouette_z` | 106 | 523 | 7.123e+06 | 1.172e+11 | 6.501e-15 | 5.377e-10 | 7.965e-12 | +4.614e+11 |
| `Clipper2:clip_slice_resolve` | 0 | 0 | 0.000 | 0.000 | 0.000e+00 | 0.000e+00 | 0.000e+00 | 0.000 |
| **Clipper2 Total** | **359** | **844** | **1.837e+08** | **5.274e+12** | **3.010e-13** | **7.148e-08** | **9.864e-01** | **-8.801e+13** |

- Most events (`816/844`) have relative area change `<= 1.99e-4`, including `clip_silhouette_*` (`<= 7.97e-12`) and `clip_boolean_intersection`/`union` (`<= 1.33e-13`).
- High relative deltas (`0.784`–`0.986`, e.g., models `548870`, `97660`, `250042`, `1095207`, `39158`, `43868`) occur exclusively on `clip_boolean_difference` / `clip_boolean_xor` between nearly identical cross-sections whose true symmetric-difference area is zero modulo 1-grid-unit discretization ribbons (`2.60e-11` to `7.29e-9` world² on full slices). Maximum absolute world-area delta across all 10,440 calls is `7.148e-08` world².

### Median Slowdown Investigation (BenchmarkDotNet + `dotnet-trace`)

Profiling 20 fixed real-data P25–P75 calls (`Difference_7`, `Offset_7`, `Union_6`) plus 1 analytical `Canary` isolated why overall median rose from `5.6 ms` to `13.1 ms` at `0afb89e`:

- **Before (`0afb89e`):** `dotnet-trace` (`9,978.39 ms` across `RunTraceBatch`) showed `ClipperPlanarRepair.HasDefectInternal` alone consumed `46.17%` (`4,607.30 ms`) of total inclusive time (`HasEdgePairDefect` `27.28%`, `ComputeRingNestingBySweep` `14.88%`, `HasHierarchyOrOverlapDefect` `14.01%`), driven by per-call array/sort/hash allocations (`1.92x` BDN alloc ratio on clean calls), running two full segment-level AVL sweeps, and omitting a fast path for clean convex single rings.
- **Fixes applied:** `[ThreadStatic] DefectScratch` pooled flat buffers, exact O(V) `IsCleanConvexSingleRing` pre-filter (behind `SafeCrossCoord` IEEE-754 double error bounds + `Int192` fallback), and a single fused threaded Y-monotone-chain sweep (`HasEdgePairAndNestingDefect`) combining crossings, overlaps, T-junctions, exterior winding, and nesting in one pass.
- **After (`859e231`):** In `dotnet-trace` (`8,983.19 ms` across `RunTraceBatch`), `HasDefectInternal` dropped `46.17% -> 12.24%` (`4,607.30 -> 1,099.18 ms`), and BDN `PlusDefectCheck` dropped `2.72x -> 1.44x` (`61,217.48 -> 25,386.91 us`) with `Alloc Ratio` falling from `1.92x -> 1.00x` (`15,462.64 -> 8,093.02 KB` vs `8,074.80 KB` baseline). Adding symmetric 35-iteration Tier-1 PGO warmup in the final BDN harness moved `All20 Master` from `22.77 ms` (Cold Tier-0 outlier) to `17.59 ms`, while individual buckets stayed closely matched (`Canary 15.79 vs 15.79 us`, `Difference_7 6.76 vs 6.74 ms`, `Offset_7 8.41 vs 8.61 ms`, `Union_6 2.24 vs 2.24 ms`).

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

Measured in Release (`net10.0`) via `dotnet run --project benchmarks/RealData2DBenchmark/RealData2DBenchmark.csproj -c Release -f net10.0 --no-build -- scaling` (paired with deterministic operation-count assertions in `Clipper2RealDataRegressionTests`, including the crossing-rich K-term scaling pin `RepairPaths_CrossingRichPairs_SubQuadraticKTermScaling`):

| Routine | Workload | Scale Series | Elapsed (ms) | Exact Sweep Ops | Pre-Sweep Baseline Note |
|---|---|---|---:|---:|---|
| `ExtractBoundaryCyclesDcel` (via `RepairPaths`) | `C` disjoint 4x4 squares + 1 bowtie | `C = 2k / 4k / 8k / 16k / 32k` | `327.49 / 268.46 / 209.80 / 235.80 / 537.35` | `67,929 / 147,791 / 319,509 / 686,939 / 1,469,793` | Quadratic `O(C*E)`: `8k` `1.2 s`, `16k` `3.8 s`, `32k` `15.4 s` |
| `HasDefect(PolyTree64)` | Regular outer + `m` interior CW holes | `(n, m) = (5k,1k) / (10k,2k) / (20k,4k) / (40k,8k)` | `3.20 / 6.03 / 13.71 / 30.16` | `52,663 / 105,321 / 210,626 / 421,227` | Quadratic `O(n*m)`: `(20k, 4k)` took `+735 ms` |
| `HasEdgePairDefect` (via `HasDefect(Paths64)`) | `m` parallel diagonal strips (`1e7`) | `m = 1k / 2k / 4k / 8k` | `3.06 / 5.52 / 9.81 / 20.28` | `44,885 / 96,755 / 207,493 / 442,967` | BVH `O(E²)`: `8k` strips `14.2 s`; `Execute` on/off: `1738.18 / 1652.29 ms` at `m=8k` |
| `RepairPaths` Phase 2a+2b sweeps | `m` parallel diagonal strips (`1e7`) + bowtie | `m = 1k / 2k / 4k / 8k` | `11.11 / 22.62 / 82.16 / 109.78` | P2a: `59k / 129k / 280k / 604k`; P2b: `71k / 153k / 328k / 700k` | Pre-sweep `O(E²)` BVH took `8.7 s` at `m = 4k` |
| `Clipper64.Execute(Xor, NonZero)` Phase 2a+2b | `m` parallel diagonal strips (`1e7`) + Xor defect | `m = 1k / 2k / 4k / 8k` | On `39.37 / 72.35 / 315.20 / 1873.79` vs Off `12.78 / 77.36 / 271.07 / 1662.86` | P2a: `61k / 133k / 288k / 620k`; P2b: `73k / 157k / 336k / 716k` | Pre-sweep BVH took `26.8 s vs 1.0 s` at `m = 8k` |

## Root Causes & Procedural Fixtures

All failures occurred in `Clipper2`. Every fix has procedural unit tests in `tests/geometry3Sharp.Clipper2.Tests/Clipper2RealDataRegressionTests.cs`:

- **Exact 192-bit area, slope, and intersection predicates (`Clipper.Core.cs`, `Clipper.Engine.cs`, `ClipperFrame.cs`, `Clipper2Polygons.cs`):** Replaced `double` shoelace areas, slope `TopX` products, `GetLineIntersectPt`, and `SegsIntersect` with `Int192` / `BigInteger` exact evaluation guarded by proved error-bounded IEEE `double` fast filters (and `UInt128.DivRem` on `.NET 7+`). Added `[long.MinValue, long.MaxValue]` saturation in `RoundAddMulDivToEven` and horizontal `TopX` (`topY == botY`).
- **Exact planar validation & single-pass Hobby snap-rounding repair (`Clipper.PlanarRepair.cs`, `Clipper.Engine.cs`):** Added `ClipperPlanarRepair.HasDefect`, `RepairPaths`, and `RepairTree` after `Clipper64.Execute`. `HasDefect` uses `[ThreadStatic]` flat pooled buffers, an exact O(V) `IsCleanConvexSingleRing` fast path, and a fused O((C+H) log C + E) threaded monotone-chain AVL sweep (`HasEdgePairAndNestingDefect`). Repair uses exact single-pass Hobby (1999) integer-grid snap rounding: Phase 2a Bentley-Ottmann collects half-open Hobby hot pixels `P(h) = [h.X - 1/2, h.X + 1/2) x [h.Y - 1/2, h.Y + 1/2)` of all original segment crossings, Phase 2b directed Bentley-Ottmann sweeps route each original segment once through met hot pixels in exact monotone staircase order (`L_inf <= 0.5` grid-unit vertex drift, guaranteed 1-pass planarity), and DCEL Phase 3 extracts `winding > 0` boundaries with AVL nesting (`O((E+C) log E)`), eliminating all 106 Thingi10K defects.
- **Generalized Morton spatial tree union (`Clipper2Polygons.cs`):** Extended `TryExecuteSpatialTreeUnion` (`SpatialTreeUnionThreshold = 2048`, `SpatialTreeMaxOtherPaths = 256`) to isolate touching convex-positive triangles alongside negative/non-convex slivers and merge non-touching Morton-ordered leaves hierarchically, cutting silhouette union P95/Max latencies up to 10x.

## Final Post-Merge 350-Model Audit & `SnapRounding2` Milestone (#2743)

After PRs #2771, #2849 (`[ThreadStatic]` `Clipper64` reuse), #2859 (`SnapRounding2` incremental SRR rounds), and #2885 (`SnapRounding2` `DecomposeLong` + `SnapGrid.Pixel` ctor, shared-endpoint guard, and 2D segment BVH in `AddCrossings`) merged into `origin/master` (`ae860b86`), a final #2743 pass added:
- **`SnapRounding2` Round-1 endpoint-only fast paths in `RouteAll` (`comp_geom/SnapRounding2.cs`):** early exit for same-pixel segments (`ka == kb`, which lie wholly in convex half-open $P(k_a)$ and meet no other pixel in any round), direct `[ka, kb]` chain emission when `ka != kb` and `queryHits.Count == 2` or `metPixels.Count == 2` (proved strictly ordered by half-open `(entry, exit)`), and guaranteed-endpoint `Meets`/`MeetsFilter`/`MeetsContactLong` skips.
- **`SnapRounding2` $O(H \log H)$ integer midpoint partition in `BuildPixelNode` (`comp_geom/SnapRounding2.cs`):** replaces per-level $O(H \log^2 H)$ `MergeSortPixels` in `IndexHot`, `IndexDeltaHot`, and `Restore` with in-place overflow-free integer midpoint partitioning (`PartitionPixels`) and a `depth >= 32` `MergeSortPixels` fallback (bounding max tree depth to `<= 59 < queryStack.Length == 128`).

### 350-Model Interleaved 4-Module Audit (`origin/master` `ae860b86` vs Final Branch)

Measured with `benchmarks/RealData2DBenchmark` (`dotnet benchmarks/RealData2DBenchmark/bin/Release/net10.0/RealData2DBenchmark.dll run <mesh> <id> <stratum> 120`, interleaved on the same 350 stratified Thingi10K models, 2 concurrent model pairs). All 350 models loaded and finished within budget on both sides (`timed_out_budget: 0`, `regressions: 0`, `6,300/6,300` non-Clipper2 parity, `0` defects, `0` refusals, `0` exceptions, `0` `2^k` failures):

| Module | Side | Cases | Ok | Empty | Refused | Defect | Exc | >20s | 2k Fail | MedMs | P95Ms | MaxMs | SumSec |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| CDT | `ae860b86` | 6156 | 6156 | 0 | 0 | 0 | 0 | 0 | 0/700 | 13.4 | 67.4 | 1627.7 | 122.3 |
| CDT | Final | 6156 | 6156 | 0 | 0 | 0 | 0 | 0 | 0/700 | 13.4 | 69.5 | 2080.3 | 124.3 |
| Clipper2 | `ae860b86` | 10440 | 9891 | 549 | 0 | 0 | 0 | 0 | 0/3500 | 9.7 | 515.5 | 8727.5 | 562.1 |
| Clipper2 | Final | 10440 | 9891 | 549 | 0 | 0 | 0 | 0 | 0/3500 | 9.9 | 543.4 | 8652.1 | 574.9 |
| DelaunayMesh2 | `ae860b86` | 700 | 700 | 0 | 0 | 0 | 0 | 0 | 0/1368 | 44.0 | 220.0 | 482.2 | 37.8 |
| DelaunayMesh2 | Final | 700 | 700 | 0 | 0 | 0 | 0 | 0 | 0/1368 | 44.4 | 220.9 | 471.5 | 37.7 |
| SnapRounding2 | `ae860b86` | 3500 | 3500 | 0 | 0 | 0 | 0 | 0 | 0/2796 | 46.6 | 199.9 | 649.7 | 231.4 |
| SnapRounding2 | Final | 3500 | 3500 | 0 | 0 | 0 | 0 | 0 | 0/2796 | **40.3** | **194.7** | **581.1** | **211.6** |

In a separate external local two-assembly Thingi10K harness running `SnapRounding2.Apply` alone (`5,530` calls against `origin/master` `ae860b86`, excluding oracle overhead):
- **Total wall time:** `43.844 s -> 38.319 s` (**`-12.60%`**), `5,530 / 5,530` bit-identical (`0` mismatches, `0` exceptions).
- **Percentiles:** median `1.655 -> 1.352 ms` (**`-18.3%`**), P90 `14.251 -> 11.806 ms` (**`-17.2%`**), P99 `112.596 -> 89.573 ms` (**`-20.4%`**).
- **Idle BenchmarkDotNet `[MemoryDiagnoser]` (`ae860b86` -> Final, external local two-assembly Thingi10K harness):** `RealSlices_6` `938.64 -> 708.92 ms` (**`-24.5%`**, `Alloc Ratio 0.92`), `RealSilhouettes_7` `1,646.41 -> 1,480.72 ms` (**`-10.1%`**), `RealSuite_13` `2,549.27 -> 2,242.69 ms` (**`-12.0%`**, `Alloc Ratio 0.96`), `Proc_StackedRings_12k` `78.55 -> 64.20 ms` (**`-18.3%`**), `Proc_CrossingGrid_4k` `70.08 -> 59.39 ms` (**`-15.3%`**), `Canary` `274.2 -> 286.0 us` (`Alloc Ratio 0.98`). See [SnapRoundingRouteEndpointBenchmark](../../benchmarks/SnapRoundingRouteEndpointBenchmark/README.md).
- Across the full #2743 sequence (#2859 + #2885 + final pass), `RealData2DBenchmark` `SnapRounding2` total time fell from `254.5 s` (`49.9 ms` median, `1,064.8 ms` max) to `211.6 s` (`40.3 ms` median, `581.1 ms` max), with `snap_slice_bin_fine` median dropping `44.6 -> 26.1 ms` (`-41.5%`) in the final pass alone.

### Evaluated and Killed `Clipper2` Levers (Pre-Registered Kill Rules Honored)

Two further `Clipper2` optimization levers were pre-registered on #2743, measured in idle BenchmarkDotNet against `origin/master` (`ae860b86`), and cleanly dropped without shipping:
1. **`ExecuteOffset` intermediate `HasDefect` skip (`A1`):** Stopped, cause understood. Known-gain procedural probe `Proc_Offset_Round_100_Gentle` improved `-13.4%` (`949.63 -> 822.61 us`, `22/22` bit-identical), but real-data `Offset_7` improved only `-4.7%` (`11,278.88 -> 10,752.18 us`, `All20` `-3.3%`), below the pre-registered `>= 5%` kill rule because `ExecuteOffset` runs two full Vatti sweeps plus `DoGroupOffset` and the intermediate `HasDefect` pass accounts for ~4.7% of total offset time. Reverted; no vendored `Clipper.Engine.cs`/`Clipper.Offset.cs` changes shipped.
2. **`SoleAdvance` batching in `ClipperPlanarRepair.HasEdgePairAndNestingDefect` (`A2`):** Stopped, cause understood. Opposing left/right polygon monotone chains interleave in Y so batched run length averages ~1; extra `nextEventY` and X-bound setup regressed `All20` by `+1.2%` and `Offset_7` by `+1.8%` (failing the `>= 3%` kill rule). Reverted.

## Weakest Point

- All timings come from one local machine.
- Every non-reverse `Clipper64.Execute` call runs `ClipperPlanarRepair.HasDefect` to certify planar validity, raising overall median `Clipper2` time (`5.4 ms -> 9.9 ms`, `1.44x` BDN mean on clean P25–P75 calls with `1.00x` heap allocations) while cutting total corpus runtime by 36.4% (`882.5 s -> 561.2 s`).
- Binary booleans that trigger `ClipperPlanarRepair` increase P95 latency (e.g., `clip_boolean_difference` P95 `27.2 ms -> 104.9 ms`, `clip_boolean_xor` P95 `23.5 ms -> 142.2 ms`), though single-pass Hobby snap rounding reduced both relative to the prior iterated loop (`123.0 -> 104.9 ms` and `176.8 -> 142.2 ms`).
- Peak `clip_offset_round` max on dense ~9k-vertex slices is ~1.15x `origin/master` (`9.10 s` vs `7.94 s`).
- Scope covers standalone `DelaunayMesh2`, `ConstrainedDelaunayMesh2`, `Clipper2`, and `SnapRounding2` only; `QualityMesh2` refinement and 3D callers were not modified or benchmarked.
