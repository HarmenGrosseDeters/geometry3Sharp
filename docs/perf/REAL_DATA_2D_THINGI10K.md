# 2D Operations on Real Data (Thingi10K)

Real-data evaluation and hardening of the standalone 2D geometry modules (`DelaunayMesh2`, `ConstrainedDelaunayMesh2`, `Clipper2`, and `SnapRounding2`) against Thingi10K slices, silhouettes, and polygon offsets (#2743). Quality mesh refinement (`QualityMesh2`) and 3D callers are out of scope.

## How it was measured

- **Canary & self-test:** procedural `SteppedHollowTower` with exact integer-coordinate slices and analytical expected areas, built with `dotnet build benchmarks/RealData2DBenchmark/RealData2DBenchmark.csproj -c Release -f net10.0` and run via `dotnet benchmarks/RealData2DBenchmark/bin/Release/net10.0/RealData2DBenchmark.dll canary` and `selftest`.
- **Thingi10K stratified A/B:** interleaved comparison on 350 stratified Thingi10K models (`benchmarks/RealData2DBenchmark/run_corpus.py`) against `origin/master` (`99a6d45`) on the same machine, 2 concurrent model pairs, 120 s per-model budget (full 350-model A/B measured at `a10934c7`, prior to replacing `HasEdgePairDefect`'s BVH scan with the `O(E log E)` Shamos-Hoey sweep + degree-2 foldback guard).
- **Inputs per model:** 5 fractional + 1 vertex-level Z-slice, +Z and tilted `(1,2,3)` silhouettes, `+`/`-` offsets at `0.002`, `0.01`, `0.05` of diagonal (`Round`, `Miter`, `Bevel`), pairwise slice booleans, and CDT/SnapRounding on normalized, UTM-shifted, binary-scaled, and wedge inputs.
- **Exact oracles & area telemetry:** `ExactOracles` checks CDT (constraint edges, empty Delaunay circumcircles via adaptive predicates, no overlaps, area parity), Clipper2 (planar validity: CCW outers, CW holes, non-crossing, no vertex pinches or collinear overlaps, proper nesting — not area parity), SnapRounding2 (exact snapped segment topology), and `2^k` scale bit identity (`2^-10` and `2^10`). Because `VerifyClipper2` checks planar validity rather than area parity, pre- vs post-repair exact shoelace area deltas are recorded separately per operation via `ClipperPlanarRepair.RepairEventLog`.

## Canary

`SteppedHollowTower` passes 34/34 exact oracle, area, offset, boolean, silhouette, CDT, SnapRounding2, and `2^k` bit-identity checks with `0` failures. `selftest` passes with `0` failures.

## 350-Model Thingi10K A/B Results

Measured at `a10934c7` vs `origin/master` (`99a6d45`; subsequent `HasEdgePairDefect` Shamos-Hoey sweep + degree-2 foldback changes are pinned in `### Algorithmic Scaling Pins`, `canary`, `selftest`, `351/351` unit tests, 1,000-trial exact `BigInteger` differential checks, and 50-variant hand mutation kills): all 350 models loaded and finished within budget on both sides (`timed_out_budget: 0`, `regressions: 0`). The 6,300 non-Clipper2 subcases (`DelaunayMesh2`, `ConstrainedDelaunayMesh2`, `SnapRounding2`) matched `origin/master` with `0` status/result mismatches.

| Module | Side | Cases | Ok | Empty | Refused | Defect | Exc | >20s | 2k Fail | MedMs | P95Ms | MaxMs | SumSec |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| CDT | Before | 6156 | 6156 | 0 | 0 | 0 | 0 | 0 | 0/700 | 13.5 | 68.9 | 1578.1 | 126.4 |
| CDT | After | 6156 | 6156 | 0 | 0 | 0 | 0 | 0 | 0/700 | 13.7 | 71.2 | 2226.4 | 130.3 |
| Clipper2 | Before | 10440 | 9785 | 549 | 0 | 106 | 0 | 2 | 0/3418 | 5.6 | 887.3 | 24393.0 | 925.4 |
| Clipper2 | After | 10440 | 9891 | 549 | 0 | 0 | 0 | 0 | 0/3500 | 13.1 | 592.2 | 8771.1 | 643.5 |
| DelaunayMesh2 | Before | 700 | 700 | 0 | 0 | 0 | 0 | 0 | 0/1368 | 41.7 | 219.6 | 421.9 | 38.1 |
| DelaunayMesh2 | After | 700 | 700 | 0 | 0 | 0 | 0 | 0 | 0/1368 | 43.3 | 220.3 | 491.4 | 39.2 |
| SnapRounding2 | Before | 3500 | 3500 | 0 | 0 | 0 | 0 | 0 | 0/2796 | 52.5 | 249.4 | 1069.5 | 270.3 |
| SnapRounding2 | After | 3500 | 3500 | 0 | 0 | 0 | 0 | 0 | 0/2796 | 52.2 | 250.3 | 1655.2 | 275.8 |

Baseline `origin/master` exhibited 106 invalid `Clipper2` results across 10,440 calls: `VertexPinchCrossing` (58), `ProperCrossing` (43), `VertexOnSegmentInterior` (11), `OuterNotCCW` (5), `CollinearOverlap` (5), `OverlappingHoles` (2), and `OverlappingResultPolygons` (2) (some cases fail multiple checks). All 106 are eliminated (`0` defects after). Total `Clipper2` corpus runtime dropped from `925.4 s` to `643.5 s` (-30.5%), with zero calls over 20 s (`2 -> 0`).

### Per-Subcase Breakdown

| Subcase | Before Ok/Def | After Ok/Def | Before Med/P95/Max (ms) | After Med/P95/Max (ms) | SumSec (Before → After) | Baseline Defect Kinds |
|---|---:|---:|---:|---:|---:|---|
| `Clipper2:clip_slice_resolve` | 2040 / 0 | 2040 / 0 | 1.0 / 24.6 / 233.3 | 3.8 / 36.5 / 323.6 | 10.53 → 20.85 | `—` |
| `Clipper2:clip_silhouette_z` | 350 / 0 | 350 / 0 | 126.8 / 3608.7 / 24393.0 | 137.9 / 1702.3 / 4776.0 | 294.95 → 146.03 | `—` |
| `Clipper2:clip_silhouette_tilted` | 346 / 4 | 350 / 0 | 253.3 / 4957.5 / 21924.9 | 179.6 / 1174.7 / 2313.8 | 360.68 → 128.02 | CollinearOverlap (2), VertexPinch (2), OverlapPolys (2) |
| `Clipper2:clip_offset_bevel` | 1938 / 0 | 1938 / 0 | 5.3 / 79.5 / 9049.0 | 12.3 / 88.4 / 8460.5 | 73.60 → 95.17 | `—` |
| `Clipper2:clip_offset_miter` | 1926 / 0 | 1926 / 0 | 4.5 / 64.1 / 7841.2 | 10.9 / 95.6 / 8771.1 | 69.80 → 91.77 | `—` |
| `Clipper2:clip_offset_round` | 1930 / 0 | 1930 / 0 | 12.6 / 105.3 / 8544.0 | 21.9 / 145.6 / 8451.5 | 105.56 → 136.25 | `—` |
| `Clipper2:clip_boolean_union` | 349 / 1 | 350 / 0 | 3.9 / 19.9 / 132.5 | 7.0 / 37.8 / 231.9 | 2.83 → 4.48 | VertexOnSeg (1), CollinearOverlap (1) |
| `Clipper2:clip_boolean_intersection` | 331 / 1 | 332 / 0 | 1.7 / 23.0 / 125.7 | 3.8 / 39.4 / 229.1 | 2.19 → 3.66 | ProperCrossing (1) |
| `Clipper2:clip_boolean_difference` | 293 / 41 | 334 / 0 | 2.3 / 26.6 / 143.6 | 6.8 / 90.3 / 328.1 | 2.78 → 8.29 | Pinch (23), Crossing (17), SegInt (3), Col/Hole/Outer (3) |
| `Clipper2:clip_boolean_xor` | 282 / 59 | 341 / 0 | 2.2 / 31.3 / 248.5 | 9.2 / 110.0 / 471.3 | 2.44 → 9.03 | Pinch (33), Crossing (25), SegInt (7), Outer (4), Col/Hole (2) |
| `CDT` (6 subcases combined) | 6156 / 0 | 6156 / 0 | 13.5 / 68.9 / 1578.1 | 13.7 / 71.2 / 2226.4 | 126.4 → 130.3 | `—` |
| `DelaunayMesh2` (2 subcases combined) | 700 / 0 | 700 / 0 | 41.7 / 219.6 / 421.9 | 43.3 / 220.3 / 491.4 | 38.1 → 39.2 | `—` |
| `SnapRounding2` (10 subcases combined) | 3500 / 0 | 3500 / 0 | 52.5 / 249.4 / 1069.5 | 52.2 / 250.3 / 1655.2 | 270.3 → 275.8 | `—` |

### Per-Operation Repair Area Change

Exact pre- vs post-repair area delta telemetry from `ClipperPlanarRepair.RepairEventLog` across all 350 Thingi10K models (`10,440` calls; `359` repaired calls / `844` internal `Execute` repair events because Morton-tree silhouettes run hierarchical `Execute` stages):

| Operation | Repaired Calls | Events | Med \|ΔGrid²\| | Max \|ΔGrid²\| | Med \|ΔWorld\| | Max \|ΔWorld\| | Max Rel \|Δ\| | Sum Signed ΔGrid² |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| `Clipper2:clip_boolean_difference` | 82 | 82 | 2.238e+11 | 2.663e+12 | 2.972e-10 | 3.609e-08 | 9.281e-01 | -2.836e+13 |
| `Clipper2:clip_boolean_intersection` | 1 | 1 | 1.672e+10 | 1.672e+10 | 5.666e-11 | 5.666e-11 | 1.451e-13 | -1.672e+10 |
| `Clipper2:clip_boolean_union` | 1 | 1 | 0.000 | 0.000 | 0.000e+00 | 0.000e+00 | 0.000e+00 | 0.000 |
| `Clipper2:clip_boolean_xor` | 101 | 101 | 3.661e+11 | 5.274e+12 | 3.400e-10 | 7.148e-08 | 9.864e-01 | -5.991e+13 |
| `Clipper2:clip_offset_*` (`bevel`/`miter`/`round`) | 0 | 0 | 0.000 | 0.000 | 0.000e+00 | 0.000e+00 | 0.000e+00 | 0.000 |
| `Clipper2:clip_silhouette_tilted` | 68 | 136 | 7.870e+07 | 4.849e+10 | 1.077e-13 | 2.213e-10 | 1.394e-12 | +1.176e+11 |
| `Clipper2:clip_silhouette_z` | 106 | 523 | 7.123e+06 | 1.172e+11 | 6.501e-15 | 5.377e-10 | 7.965e-12 | +4.614e+11 |
| `Clipper2:clip_slice_resolve` | 0 | 0 | 0.000 | 0.000 | 0.000e+00 | 0.000e+00 | 0.000e+00 | 0.000 |
| **Clipper2 Total** | **359** | **844** | **1.837e+08** | **5.274e+12** | **3.010e-13** | **7.148e-08** | **9.864e-01** | **-8.771e+13** |

- Across `816/844` events (`96.7%`), relative area change is `<= 1.99e-4` (`< 0.02%`), including `clip_silhouette_*` (`<= 7.97e-12`) and `clip_boolean_intersection`/`union` (`<= 1.45e-13`).
- All `28` events with higher relative delta (`0.613`–`0.986`) occur exclusively on `clip_boolean_difference` / `clip_boolean_xor` between nearly identical cross-sections (e.g., models `548870`, `250042`, `97660`, `43868`), where the true symmetric-difference area is zero modulo 1-grid-unit discretization ribbons (`1.09e-11` to `7.29e-9` world² on input slices of `36` to `5546` world², or `<= 8.2e-12` relative to the input slice). The single largest absolute world-area delta in all 10,440 calls is `7.148e-08` world².

### Algorithmic Scaling Pins

Measured in Release (`net10.0`) via `dotnet run --project benchmarks/RealData2DBenchmark/RealData2DBenchmark.csproj -c Release -f net10.0 -- scaling` (with operation-count pins up to `16k` / `(20k, 4k)` / `8k` strips in `Clipper2RealDataRegressionTests`):

| Routine | Workload | Scale Series | Elapsed (ms) | Exact Sweep Ops (`O((E+C) log E)`) | Pre-Sweep Baseline Note |
|---|---|---|---:|---:|---|
| `ExtractBoundaryCyclesDcel` (via `RepairPaths`) | `C` disjoint 4x4 squares + 1 bowtie | `C = 2k / 4k / 8k / 16k / 32k` | `264.0 / 436.4 / 544.5 / 511.1 / 1857.8` | `67,929 / 147,791 / 319,509 / 686,939 / 1,469,793` | Quadratic `O(C*E)`: `8k` `1.2 s`, `16k` `3.8 s`, `32k` `15.4 s` |
| `HasDefect(PolyTree64)` | Regular outer + `m` interior CW holes | `(n, m) = (5k,1k) / (10k,2k) / (20k,4k) / (40k,8k)` | `24.2 / 44.2 / 49.7 / 138.7` | `35,212 / 72,078 / 147,510 / 304,729` | Quadratic `O(n*m)`: `(20k, 4k)` took `+735 ms` |
| `HasEdgePairDefect` (via `HasDefect(Paths64)`) | `m` parallel diagonal strips (`4m` overlapping boxes) | `m = 1k / 2k / 4k / 8k` | `7.7 / 7.6 / 15.6 / 46.9` | `41,061 / 89,121 / 192,241 / 412,481` | BVH `O(E²)` box overlap: `8k` thin strips took `14.2 s` (`1.3 s` master); `Clipper64.Execute` repair on vs off at `m = 1k..8k`: `41.1 / 108.3 / 539.5 / 1639.3` vs `23.3 / 162.0 / 224.2 / 1572.6 ms` |

## Root Causes & Procedural Fixtures

All failures occurred in `Clipper2`. Every fix has procedural unit tests in `tests/geometry3Sharp.Clipper2.Tests/Clipper2RealDataRegressionTests.cs`:

- **Exact 192-bit area, slope, and intersection predicates (`Clipper.Core.cs`, `Clipper.Engine.cs`, `ClipperFrame.cs`, `Clipper2Polygons.cs`):** Replaced `double` shoelace areas, slope `TopX` products, `GetLineIntersectPt`, and `SegsIntersect` with `Int192` / `BigInteger` exact evaluation guarded by proved error-bounded IEEE `double` fast filters (and `UInt128.DivRem` on `.NET 7+`). Added `[long.MinValue, long.MaxValue]` saturation in `RoundAddMulDivToEven` and horizontal `TopX` (`topY == botY`).
- **Exact planar post-repair & AVL sweep hierarchy (`Clipper.PlanarRepair.cs`, `Clipper.Engine.cs`):** Added `ClipperPlanarRepair.HasDefect`, `RepairPaths`, and `RepairTree` after `Clipper64.Execute`. When downstream scanbeam rounding leaves proper crossings, T-junctions, collinear overlaps, inverted/degenerate rings, or vertex-pinch crossings, exact iterated unit-pixel snap-rounding and DCEL extraction with per-vertex `useExactPairAtVert` bijection checks restore valid planar nesting (`106 -> 0` defects). Edge-pair defect detection (`HasEdgePairDefect`), exterior-face winding, and hole/outer hierarchy all use exact `O(E log E)` / `O((E+C) log E)` flat-array AVL Y-sweeps.
- **Generalized Morton spatial tree union (`Clipper2Polygons.cs`):** Extended `TryExecuteSpatialTreeUnion` (`SpatialTreeUnionThreshold = 2048`, `SpatialTreeMaxOtherPaths = 256`) to isolate touching convex-positive triangles alongside negative/non-convex slivers and merge non-touching Morton-ordered leaves hierarchically, cutting silhouette union P95/Max latencies up to 10x.

## Weakest Point

- Every non-reverse `Clipper64.Execute` call runs `ClipperPlanarRepair.HasDefect` to certify planar validity, raising small-input median `Clipper2` time (`5.6 ms -> 13.1 ms`) while total time across the 350-model suite drops by 30.5% (`925.4 s -> 643.5 s`).
- Complex intersecting inputs that trigger `ClipperPlanarRepair` run up to 20 snap-rounding passes (failing closed if non-convergent) and increase P95 latency on binary booleans (e.g., `clip_boolean_difference` P95 `26.6 ms -> 90.3 ms`).
- Peak `clip_offset_miter` max on dense ~9k-vertex slices is ~1.12x `origin/master` (`8.77 s` vs `7.84 s`).
- Scope covers standalone `DelaunayMesh2`, `ConstrainedDelaunayMesh2`, `Clipper2`, and `SnapRounding2` only; `QualityMesh2` refinement and 3D callers were not modified or benchmarked.
