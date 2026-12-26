# BugHuntG5 Task B (Invariance & Determinism) — Final Report

- **Branch:** `bughunt-g5-same` (base `origin/master` `11700e6b049a09d46e9b1aca0f75d570b22a23c7`)
- **Excluded:** `MeshMiteredOffset` and `QuadRemesher` (per user instructions).
- **Forms tested across every core feature:**
  1. Permuted vertices & triangles (random vertex/triangle permutation + cyclic vertex rotation within triangles)
  2. Rotated by exact 90° and by odd angles (`12.5°..355°`, `37.3°`, `71.9°`, etc.)
  3. Scaled by `2.0` and by `0.1`
  4. Translated to `x = 500000`
  5. 1 thread vs 4 threads (`DOTNET_PROCESSOR_COUNT=1` vs `4`, bit-for-bit SHA-256 of IEEE-754 vertex bits, triangle indices, groups, and status/report fields)
  6. Twice in a row on the same object (plus reuse after refusal/failure)

## Per-Group Summary

| Group | Cases Run | Right | Marked | Refused | Timed Out | 1T vs 4T Bit-Identical | Confirmed Causes | OpenContract | Disproved |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| 1. Booleans, Imprint, Plane Cuts, Hole Fill, Loop Closure | 1,093 | 1,015 | 14 | 7 | 0 | 104 / 104 | 1 | 1 | 1 |
| 2. Repair, AutoRepair, Offset, WN Solidify/Boolean | 2,589 | 2,472 | 35 | 37 | 1 | 231 / 231 | 0 | 1 | 1 |
| 3. Remesh, GuardedRemesh, Reduce, ConvexDecomp, Minkowski, Winding/Batch | 1,613 | 1,521 | 0 | 23 | 0 | 69 / 69 | 1 | 0 | 0 |
| **Total** | **5,295** | **5,008** | **49** | **67** | **1** | **404 / 404** | **2** | **2** | **2** |

### Refusals by Reason & Timeouts
- **Group 1 (Refused 7):** `ExactMeshBoolean:SheetRefused:SidesInconsistent` (7 — documented nested-cavity refusal, consistent across all 7 forms). **Timeouts:** 0.
- **Group 2 (Refused 37):** `MeshOffset:NotResolved` (21), `MeshOffset:Empty` (10), `MeshWindingNumberSolidify:EmptyResult` (6). **Timeouts:** 1 (Wave 1 `MeshOffset` Form-5 batch hit 10 min batch cap; individually verified in Waves 2–3).
- **Group 3 (Refused 23):** `ExactMeshMinkowskiSum:RoundingNotClean` (13 — **unjustified rotation regressions**, Finding #1 below), `ExactMeshMinkowskiSum:NonConvexOperands` (3 — documented 1-ULP bent quad diagonals), `MeshConvexDecomposition:CutFailed` (2 — documented `MaxVerticesPerHull` overlap), plus 5 initial inverted-tet harness skips fixed in Wave 2. **Timeouts:** 0.

## Confirmed Findings (2 Distinct Causes, Blind-Doubter Verified)

1. **`ExactMeshMinkowskiSum` regresses from clean `Success` to `RoundingNotClean` (`StrictRounding = true`) / `"self-intersections"` (`StrictRounding = false`) under ordinary odd rotations** (`mesh_ops/ExactMeshMinkowskiSum.PatchSweep.cs:343,663-678`)
   - **Input:** Clean, strictly simplicial 16-tri hollow octahedron (`r_out = 3.0, r_in = 1.5`, wall `> 1.5`, zero quad diagonals) ⊕ 4-tri regular tetrahedron (`s = 0.22`).
   - **Expected vs Actual:** Base (`0°`), `Permuted`, `Rot90`, `Scale2`, `Scale01`, and `FarX = 500000` all succeed cleanly (`Status = Success, RoundingClean = true, NotCleanReason = ""`, `vol = 51.76722`). Under arbitrary odd rotations (`71.9°` and **20 / 72 = 27.8%** of `5°`-stepped angles; **9 / 24 = 37.5%** for dyadic `tet(0.25)`), `StrictRounding = true` refuses with `MinkowskiStatus.RoundingNotClean` (even at `RoundingMaxDisplacement = 0.01`, `1000x` default), and default `StrictRounding = false` returns `RoundingClean = false, NotCleanReason = "self-intersections"` (27 touch-only pairs at 1 duplicate vertex `v10 == v54`).
   - **Root cause:** `ExactMeshBoolean` runs `MeshRoundingRepair` with `SharedPositionsTouch = true` (preserving a 1-ULP notch pinch `Contacts = 1` as `RoundingClean = true`), which `ExactMeshMinkowskiSum.IsRoundedMeshClean` (`NotCleanReason(mesh, true)`) immediately rejects as `"self-intersections"` — even though `MeshRoundingRepair(SharedPositionsTouch = false)` cures **14 / 14 (100%)** of mismatch angles in 2 edits with drift `4.0e-15..9.6e-8` (and secondary `RoundingConflictSearch = false` on `PatchSweep.cs:670` causes the remaining `6 / 20` failures).
   - **Red test:** `BugHuntG5TaskBMinkowskiConfirmedTests.ExactMeshMinkowskiSum_HollowOctahedronPlusTetrahedron_OddRotationMatchesBaseSuccess`.

2. **`MeshLoopClosure.Close()` without triangle groups leaves `uncover_corners()` dead, inflating cap-plane area by +9.84% and leaving folded self-intersecting wall triangles** (`mesh_ops/MeshLoopClosure.cs:159,226-227,538`)
   - **Input:** Ordinary open cap of a unit sphere (`r = 1.0`, `EdgeVertices = 8`, `z <= 0.6`) with `DiscardTriangleGroups()`, closed to `z = 1.25` with `TargetEdgeLen = 0.15`.
   - **Expected vs Actual (unmarked):** Verbatim `MeshLoopClosure.cs:8-9,74-75` promises `"the cap has the outline of the opening"` and returns `false` on crossing triangles. Identical mesh with `EnableTriangleGroups(0)` gives `capArea / openingArea = 1.000000` and `NotCleanReason = ""`. Without triangle groups, `allocate_wall_group()` returns `0` (`>= 0`) while `GetTriangleGroup` returns `-1`, making both `uncover_corners()` calls no-ops; `Close()` returns unmarked `true` (`TargetEdgeLenUnused = None`) with `capArea / openingArea = 1.098411` (+9.84%, 20 wall triangles outside opening) and folded wall triangle `tid = 744` (`NotCleanReason = "self-intersections"`).
   - **Red test:** `BugHuntG5TaskBBoolCutConfirmedTests.MeshLoopClosure_Close_WithoutTriangleGroups_CapAreaMatchesOpeningOutline`.

## OpenContract Notes (2 Red Tests in `OpenContract/`, Not Counted Above)
- **`MeshOffset` (`FallbackToFinerCell` on `Rot90`):** `BugHuntG5TaskBMeshOffsetFallbackTests.MeshOffset_ThinWallHousingInset_FallbackToFinerCell_Rot90MatchesBaseCertified` — `Base` certifies (`BandCertified = true, parts = 2, vol = 0.16807`) while `Rot90` hits `RefineRejectReason = "work limit"` (`BandCertified = false, SurfaceComplete = false, parts = 1, vol = 0.11917`) with `FinerCellTried = false` because `MeshOffset.cs:319` gates on `UncertifiedTriangles > 0` instead of `!BandCertified`, contradicting 4 doc sites (`MeshOffset.cs:195,211,221`, `contouring-and-offsets.md:88`) vs guide `:85`.
- **`MeshPlaneCut` (reuse instance):** `BugHuntG5TaskBMeshPlaneCutReuseTests.MeshPlaneCut_ReuseInstance_CutResetsStaleCapNotCleanAndLoopFillTriangles` — calling `Cut()` on a reused instance resets `CutDefects` but leaves stale `CapNotClean = true` and stale `LoopFillTriangles` from a prior `FillHoles()` call until `FillHoles()` runs again.
