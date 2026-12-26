# BugHuntG5 Core Features Real-Model Hunt — Final Report

- **Branch:** `bughunt-g5-core` (base `origin/master` `ab3c3fafbdb4a5491dd280bb1cd09f515c7fe2df`)
- **Environment:** Remote Linux sandbox (4 cores; capped at 2 threads via `DOTNET_PROCESSOR_COUNT=2` and `-m:2`), 10 random Thingi10K models per topic (seed `20261226`, kept in a temporary folder outside the repo during runs and deleted afterwards) plus procedural everyday-defect shapes (holes, doubled same/opposite faces, flipped parts/soups, thin walls, needle triangles, self-intersections, nested outward/inward shells).
- **Checker:** `IndependentChecker.cs` (zero `g3`/`gs` dependencies: own centroid-split BVH with mixed 64-bit edge hash, signed ray-crossing count with 3+ clean irrational rays, direct van Oosterom–Strackee solid-angle winding, bidirectional Voronoi surface distance, per-part volume & area, closed/manifold/orientation topology, brute-force crossings on small meshes `<= 2500` tris and BVH pair crossings above, Brunn–Minkowski + support checks).
- **Review discipline:** Every candidate finding was independently audited by a fresh blind Doubter (given only the zero-comment red test, library code/docs, and open issues list excluding `#3898`). Disproved candidates were deleted; unsettled-contract findings were placed in `OpenContract/`.

## Independent Checker Validation Gate

- **20 known-good cases** (4 per topic across all 5 topics): **20 / 20 PASS, 0 false alarms**.
- **5 planted faults in 5 different library files** (private copy, deleted immediately after validation):
  - Clean baseline: `0 / 5` flagged.
  - Planted copy (all 5 returned unmarked library success and changed the output): **`5 / 5` caught** by `IndependentChecker`:
    1. `ExactMeshBoolean.Classification.cs` (`Difference` ignores `B`): vol `0.664 -> 1.0`, caught (`ray occupancy mismatches=64/398`).
    2. `MeshRobustRepair.cs` (clean result shifted by `+0.08` along X): center `(0,0,0) -> (0.08,0,0)`, caught (`repair occupancy mismatches=17/114`).
    3. `SolidPlaneCut.cs` (cut plane shifted `+0.08` along normal): vol `2.21673 -> 2.46093`, caught (`Kept vertex on positive side`, `plane-cut ray occupancy mismatches=9/400`).
    4. `MeshOffset.cs` (`Distance` scaled by `0.75` internally with `BandCertified=true`): vol `2.2199 -> 1.86382`, caught (`offset surface signed distance error=0.04024 > tol=0.0165`, `offset ray occupancy mismatches=14/365`).
    5. `ExactMeshMinkowskiSum.cs` (`MeshB` scaled by `0.8` internally): vol `2.197 -> 1.90662`, caught (`Brunn-Minkowski violated`, `support mismatch`, `vertex sums outside result=82/128`).

## Per-Topic Summary (Pass 1 Thingi10K + Defect Suite, Plus Deep Adversarial Pass & Blind Doubting)

| Topic | Pass 1 Cases | Right | Marked | Refused | Timed out | Blind-Doubter Confirmed Causes (Silently Wrong) | OpenContract | Disproved Candidates |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| 1. Exact booleans | 134 | 122 | 6 | 6 | 0 | 1 | 0 | 1 (marked `SolidNotClean`) |
| 2. MeshRobustRepair -> boolean -> plane cut | 21 | 19 | 2 | 0 | 0 | 3 | 0 | 0 |
| 3. Plane cuts with caps -> boolean halves | 75 | 62 | 4 | 9 | 0 | 1 | 1 (`MeshLoopClosure`) | 5 (all 1 `zeroTol` cause) |
| 4. MeshOffset out/in -> boolean with original | 52 | 37 | 1 | 14 | 0 | 1 | 1 (`thin_open` 1/32-cell) | 0 |
| 5. Convex decomposition, winding numbers, Minkowski | 75 | 61 | 0 | 12 | 2 | 3 (4 red tests; 2 merged same cause) | 0 | 0 |
| **Total** | **357** | **301** | **13** | **41** | **2** | **9 (10 red tests)** | **2 (2 red tests)** | **6** |

### Refusal Counts by Reason & Timeouts (Pass 1)
- **Topic 1 (Refused 6):** `OpenInput` (4), `InconsistentOrientation` (2). **Timeouts:** 0.
- **Topic 2 (Refused 0):** none. **Timeouts:** 0.
- **Topic 3 (Refused 9):** `SolidPlaneCut:OpenInput` (6), `SolidPlaneCut:InconsistentOrientation` (2), `MeshPlaneCut:openSpans=True` (1). **Timeouts:** 0.
- **Topic 4 (Refused 14):** `MeshOffset:InvalidInput` (8), `MeshOffset:NotClosed` (6). **Timeouts:** 0.
- **Topic 5 (Refused 12):** `MeshConvexDecomposition:NotCleanInput` (8), `ExactMeshMinkowskiSum:OpenInput` (2), `ExactMeshMinkowskiSum:InvalidInput` (1), `ExactMeshMinkowskiSum:InconsistentOrientation` (1). **Timeouts (2, 25 s limit):**
  - `T5_Minkowski_Thingi10K_1_67992` (Thingi10K ID `67992`, 25014 ms)
  - `T5_Minkowski_Thingi10K_5_932612` (Thingi10K ID `932612`, 24998 ms)

## Confirmed Findings (9 Distinct Causes, Ordered by How Easily Ordinary Input Meets Them)

1. **`MeshWindingNumberGrid` (`NarrowBand` default) & `MeshWindingNumberSolidify` (default Grid mode) gate on `Mesh.IsClosed()` ignoring flipped-face orientation seams** (Topic 5; 2 independent call sites: `spatial/MeshWindingNumberGrid.cs:586` and `mesh_ops/MeshWindingNumberSolidify.cs:626`)
   - **Input:** Ordinary 12-triangle closed box `[0,2]^3` with its `-X` face flipped (rotated `12°` for grid test; axis-aligned for solidify).
   - **Expected vs Actual (unmarked):**
     - `MeshWindingNumberGrid` (`NarrowBand` default) disagrees with `FullGrid` on the side of `WindingIsoValue = 0.5f` across **199 / 18,816 voxels** (up to `Full = 0.7865 > 0.5` vs `NarrowBand = 0.0 < 0.5`; `error_over_size = 0.7865`, ratio to `change_per_ulp` `3.5e15`), violating `MeshWindingNumberGrid.cs:28-30`.
     - `MeshWindingNumberSolidify` (`Adaptive = false`, `GridResolution = 64`) returns unmarked `Compute() == true, ResultReason == ""` while truncating the exterior `w > 0.5` bulge flat at `minX = -0.1272` (`vol = 6.7278`) vs true `-0.6436` (`Adaptive = true` gives `-0.6446`, `vol = 7.9752`, `15.6%` volume lost; `error_over_size = 0.149`, ratio `1.2e15`), violating `MeshWindingNumberSolidify.cs:97,101-102`.
   - **Red tests:** `BugHuntG5Topic5ConfirmedTests.MeshWindingNumberGrid_NarrowBand_MatchesFullGridSideOnClosedMeshWithFlippedFace` and `MeshWindingNumberSolidify_DefaultGridMode_DoesNotTruncateExteriorBulgeOfClosedFlippedFaceMesh`.

2. **`ExactMeshMinkowskiSum` (`PrepareOperand`) checks only aggregate total volume sign, accepting disjoint inverted components and inventing a hollow shell** (Topic 5; `mesh_ops/ExactMeshMinkowskiSum.cs:628-640`)
   - **Input:** `MeshA` = outward `[0,1]^3` (`+1.0`) + disjoint inverted `[3,3.8]^3` (`-0.512`, net `+0.488 > 0`); `MeshB` = `[0,0.5]^3`; 100% default options.
   - **Expected vs Actual (unmarked):** Expected `InconsistentOrientation` refusal (as returned when the inverted box is passed alone; `ExactMeshMinkowskiSum.cs:12,50-51,84-87`). Actual: unmarked `Compute() == true, Status = Success, RoundingClean = true, HasSingleExactVolume = true, ExactVolume = 5.545`, inventing a spurious positive hollow box (`+2.197` outer with `-0.027` interior cavity where `W = 0`; wrong under both `W > 0` (`3.375`, `err = 2.170`) and `W != 0` (`5.572`, `err = -0.027`); ratio to `change_per_ulp >= 1.8e13`).
   - **Red test:** `BugHuntG5Topic5ConfirmedTests.ExactMeshMinkowskiSum_DisjointInvertedComponent_RefusesWithInconsistentOrientation`.

3. **`MeshRobustRepair` silently fills an inward hollow cavity spanning two touching/overlapping outer solids** (Topic 2; `mesh_ops/MeshPostRepairCleanup.cs:830-862` & `mesh_ops/MeshRobustRepairHollows.cs:955-982`)
   - **Input:** Two touching outward boxes `[-1,0]x[-1,1]^2` and `[0,1]x[-1,1]^2` plus an inward cavity `[-0.7,0.7]x[-0.6,0.6]^2` (exact winding `0` inside cavity, true volume `5.984`); 100% default options.
   - **Expected vs Actual (unmarked):** Returns unmarked `Apply() == true` (`ExactResolve`, `ResultLosses = None`, `HollowSpacesFilled = 0`, `BodiesLost = 0`) with `vol = 8.0` (`33.7%` error, `w = 1.0` inside cavity; propagates into follow-up boolean and plane cut), violating `MeshRobustRepair.cs:3540-3545` and `docs/guides/repair-and-wrapping.md:121,125`. Invariant across 1-ULP shifts, overlaps, and rotation.
   - **Red test:** `BugHuntG5Topic2ConfirmedTests.MeshRobustRepair_HollowSpanningTwoTouchingOuterSolids_DoesNotSilentlyFillCavity`.

4. **`MeshRobustRepair` silently flips and fills an inward hollow cavity situated under a planar hole in the outer shell** (Topic 2; `mesh_ops/MeshPostRepairCleanup.cs:1630` & `mesh_ops/MeshRobustRepairHollows.cs:149-152`)
   - **Input:** Outer `[-1,1]^3` with a planar top hole (`9.38%` of area, `|x|,|y| < 0.75`) plus closed inward cavity `[-0.5,0.5]^2 x [0.54,0.94]` (true volume `7.6`); 100% default options.
   - **Expected vs Actual (unmarked):** Returns unmarked `Apply() == true` (`Repair`, `ResultLosses = None`, `HollowSpacesFilled = 0`) with 2 outward nested shells (`vol = 8.4`, `10.5%` error, `w = +2` inside cavity; follow-up boolean/cut merges it into solid `8.0`), because `OpenBodies.Encloses` requires `minWinding = 0.75` and `MeshRobustRepairHollows.judge` counts `rest in [0.5678, 0.75)` as `outside` (contradicting its own doc comment). Fails 5/5 under 1-ULP perturbations and rotation.
   - **Red test:** `BugHuntG5Topic2ConfirmedTests.MeshRobustRepair_HollowUnderPlanarHoleInOuterShell_DoesNotSilentlyFlipAndFillCavity`.

5. **`PlanarHoleFiller.Fill()` with `MergeFillBoundary = false` flips cap orientation 180° when `PlaneNormal` is reversed** (Topic 3; `mesh_ops/PlanarHoleFiller.cs:232,255`)
   - **Input:** Clean box `[-5,5]^3` cut at `z = 0` by `MeshPlaneCut`, filled by `PlanarHoleFiller` with `MergeFillBoundary = false` and `SetPlane(0, -AxisZ)`.
   - **Expected vs Actual (unmarked):** Verbatim XML (`PlanarHoleFiller.cs:27-28`): *"The sign of PlaneNormal does not matter: the fill of each outer loop is oriented like the triangles at its rim."* Actual: returns unmarked `Fill() == true` (`OutputHasCracks = false, FailedInsertions = 0, FailedMerges = 0, DroppedHoleLoops = 0`) with all 6 cap triangles facing `(0,0,-1)` instead of `(0,0,+1)` (`error_over_size = 2.0`, ratio to `change_per_ulp = 9.0e15`), because `orient_like_rim` relies on `mergeMapV`, which stays empty when `MergeFillBoundary == false`.
   - **Red test:** `BugHuntG5Topic3ConfirmedTests.PlanarHoleFiller_Fill_MergeFillBoundaryFalse_FlippedPlaneNormal_MustOrientLikeRim`.

6. **`DoubledParts.Beside` fixed-step overshoot silently drops a valid double-sided solid under default `ReadOneSide = true`** (Topic 1; `mesh_ops/DoubledParts.cs:598-622`)
   - **Input:** Closed double-sided octahedron (`r = 10, rz = 2e-4`, exact volume `0.026667`) sitting cleanly in an empty `8e-4` gap (`2e-4` clearance on both sides) between two plates, intersected with a probe box; 100% default options on both `ExactMeshBoolean` and `SolidBooleanPipeline`.
   - **Expected vs Actual (unmarked):** Single-sided control returns exact `0.026667`. Double-sided input returns unmarked `Status = Success, RoundingClean = true, ResultKind = EmptyExact, DoubledInputs = []`, `T = 0, vol = 0` (**100% silently dropped**; `error_over_size = 1.0`, `change_per_ulp = 0`), violating `ExactMeshBoolean.cs:336-338` and `docs/guides/booleans-and-imprint.md:701-703`, because `Beside` steps `1e-4 * sqrt(2A) ~= 1e-3` straight through the octahedron and air gap into the neighboring plates.
   - **Red test:** `BugHuntG5Topic1ConfirmedTests.ExactMeshBoolean_ThinDoubledSolidBetweenPlates_IsNotSilentlyDroppedByReadOneSide`.

7. **`MeshRobustRepair` order-dependent sweep-line tie-break in `inside_another` silently fills a cavity sharing the outer shell's X-extent** (Topic 2; `mesh_ops/MeshRobustRepairHollows.cs:961-974`)
   - **Input:** Open outer box `[-1,1]^3` plus inward octahedron cavity (`rx = 1.0, ry = rz = 0.008`, thickness `800x` above `MaxThin = 1e-5`) sharing exact `[Min.x, Max.x] = [-1, 1]`, appended *before* the outer shell; 100% default options.
   - **Expected vs Actual (unmarked):** Appending outer before cavity honestly refuses (`Apply() == false, HollowFilled, HollowSpacesFilled = 1`). Appending the exact same cavity *before* outer returns unmarked `Apply() == true` (`Solidify`, `ResultLosses = None`, `HollowSpacesFilled = 0`, `w = 1.0` inside cavity) because `inside_another` breaks equal `(Min.x, Max.x)` ties by index and queries `active` before inserting the outer box.
   - **Red test:** `BugHuntG5Topic2ConfirmedTests.MeshRobustRepair_HollowSharingXExtentBeforeOuterShell_DoesNotSilentlyFillCavity`.

8. **`MeshConvexDecomposition` (`PreventHullOverlap = true` default) returns unmarked `Success` with deeply overlapping convex hulls** (Topic 5; `mesh_ops/MeshConvexDecomposition.Merge.cs:275-301`)
   - **Input:** Clean (`NotCleanReason == ""`), ordinary 2-component closed solid (`minTriAngle = 4.68°`, `ReferenceScale = 2.9065`) with a subdivided straight ridge edge; 100% default options (`PreventHullOverlap = true`).
   - **Expected vs Actual (unmarked):** Returns unmarked `Compute() == true, Status = Success, AllPartsClean = true, AllHullsConvexAndClean = true`, yet its 2 output convex hulls overlap in 3D with intersection volume `3.6679e-4` and penetration depth `6.6615e-3` (`229,000x contactTol`, `error_over_size = 2.29e-3`, ratio to `change_per_ulp > 1.6e13`; survives 13/18 `±1 ULP` perturbations), violating `MeshConvexDecomposition.cs:165-169` and `docs/guides/remeshing-and-deformation.md:404`. `HasSeparatingFacetTol` accepts a `ConvexHull3` sliver facet normal (`sinTheta > 1e-15`, tilted `3.56°`) and never verifies `src <= d + contactTol`.
   - **Red test:** `BugHuntG5Topic5ConfirmedTests.MeshConvexDecomposition_PreventHullOverlap_DoesNotReturnSuccessWithOverlappingHulls`.

9. **`MeshOffset` (`wound_outward` / `faces_inward`) inverts a mixed-winding solid and silently drops a `0.5*h`-thick tab while certifying `BandCertified == true && SurfaceComplete == true`** (Topic 4; `mesh_ops/MeshOffset.cs:535-551, 1862-1908`)
   - **Input:** Strictly ordinary clean solid (`extent = 256`, `minEdge = 2.304e-5 >= 1e-6`, `minAngle = 1.8e-6 rad > 1e-6`, `NotCleanReason == ""`) with a `0.5*h`-thick surviving tab and a narrow gap/flap (`2.304e-5 < SideStep * extent = 2.56e-5`) whose underside holds the largest triangles, with 1 smallest triangle reversed; 100% default `MeshOffset(mixed, -2.56)`.
   - **Expected vs Actual (unmarked):** Clean control succeeds (`BandCertified = true, MRF = 2, tabInside = true, dist = 0.16 <= MB = 0.32`). Mixed input has `faces_inward` vote 9–0 to invert the entire outward solid (`+0.156 -> -0.156`), causing `CheckMissingSurface` to probe outward into empty space and return unmarked `Status = Success, BandCertified = true, SurfaceComplete = true, MissingPoints = 0, MissingBound = 0.32` while silently dropping the entire tab (`tabInside = false`, `distToResult` `34x MissingBound`; `error_over_size = 0.0349`, ratio to `change_per_ulp ~ 1.8e14`), violating `docs/guides/contouring-and-offsets.md:108` and `MeshOffset.cs:28-29,51-52`.
   - **Red test:** `BugHuntG5Topic4ConfirmedTests.MeshOffset_MixedWindingWithThinFlap_DoesNotInvertAndSilentlyDropThickTab`.

## OpenContract Notes (2 Red Tests in `OpenContract/`, Not Counted Above)

- **Topic 3 (`MeshLoopClosure`):** `MeshLoopClosure_Close_OpenFrustumToPlaneBehindBase_MustNotReturnTrueInsideOut` — closing an outward open frustum to a `FlatClosePlane` behind its base returns unmarked `Close() == true` with a completely inside-out solid (`vol = -264.00`, `NotCleanReason = "inside-out components"`). Placed in `OpenContract/` because `MeshLoopClosure` XML (`L8, L73-76`) does not state a plane-side precondition.
- **Topic 4 (`MeshOffset`):** `MeshOffset_DisconnectedThinSurvivingComponent_DoesNotClaimBandCertifiedWhenDropped` — a disconnected 3D speck narrower than `~0.0183 * h` in all 3 axes is dropped while `BandCertified == true && SurfaceComplete == true` (`96x MissingBound`). Placed in `OpenContract/` because `PatchSearch.thin_open` (`MeshOffsetMissing.cs:251`) has an internal helper comment (`// (the last: narrower than about a 32nd of a cell)`) not disclosed in the public XML or guide.
