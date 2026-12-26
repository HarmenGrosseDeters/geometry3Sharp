# BugHuntG5 Task A (Long Chains on Everyday Parts) — Final Report

- **Branch:** `bughunt-g5-chains` (base `origin/master` `ab3c3fafbdb4a5491dd280bb1cd09f515c7fe2df`)
- **Environment:** Remote Linux sandbox (4 cores; capped at 2 threads via `DOTNET_PROCESSOR_COUNT=2`, `-m:2`). Temporary Thingi10K folder (10 models, seed `20261227`) and private planted-fault copy were deleted after use.

## Pre-Task A Finer Checker Validation Gate

- **Checker:** `IndependentChecker.cs` + `FineCheckerExtensions.cs` (zero `g3`/`gs` dependencies; per-method tolerances from the guides: `1e-4` relative volume and `1e-4 * diag` surface distance on exact booleans/plane cuts/Minkowski, `5e-4` on exact repair, `MissingBound` on certified offsets, exact analytical inside/outside + SDF oracle checks, and per-triangle `SourceMeshIndex`/`GroupID` provenance checks).
- **20 known-good cases** across booleans (incl. `0.1%` disjoint part & provenance), repair, plane cuts (incl. thin wall), offsets, remeshing, reducing, convex decomposition, winding numbers, and Minkowski sums: **`20 / 20 PASS, 0 false alarms`**.
- **5 small planted faults in 5 different library files** (clean baseline `0 / 5` flagged; private copy deleted immediately afterwards): **`5 / 5` caught**:
  1. `mesh_ops/ExactMeshBoolean.cs` — lost part of `0.1%` of volume (`vol 1.001 -> 1.0`, `tris 24 -> 12`): caught (`BooleanFine ray occupancy mismatches=2/308`).
  2. `mesh_ops/MeshRobustRepair.cs` — hole of a single triangle (`tris 192 -> 191`): caught (`Not closed: BoundaryEdges=3`, volume & surface distance).
  3. `mesh_ops/SolidPlaneCut.cs` — thin wall vanishes (`keptTris 46 -> 35`): caught (`Kept:open boundary edges=9`, `PlaneCutFine volume sum error=0.08532`, `missing kept surface maxDist=0.16667`).
  4. `mesh_ops/ExactMeshMinkowskiSum.cs` — one face moved by `0.1%` of size (`maxX 1.5 -> 1.5015`): caught (`Minkowski support mismatch max=0.0005772*diag`).
  5. `mesh_ops/ExactMeshBoolean.Sources.cs` — one wrong triangle source ID (`src0 0 -> 1` on 1/36 tris): caught (`Wrong SourceMeshIndex count=1/36`).

## Task A Chain Sweep Summary (332 Chains / 4,942 Steps)

- **Designer parts (322 chains = 46/family across all 7 families, 10–20 steps each, judged after every step against composable exact analytical inside/outside + SDF oracles):**
  - Brackets with 4–12 holes & counterbores (`46` chains, `683` steps)
  - Housings with 3–6 internal ribs & bosses (`46` chains, `687` steps)
  - Helical V-threads + hex head (`46` chains, `691` steps)
  - 8–16 tooth spur gears + bore + keyway (`46` chains, `695` steps)
  - 3D strut lattices (`46` chains, `688` steps)
  - Engraved/raised CAD text `"G3S"`, `"CAD"`, `"2026"` (`46` chains, `692` steps)
  - Exact face/edge touching assemblies (`46` chains, `685` steps)
- **Fresh Thingi10K models (10 models, seed `20261227`: `814657, 40550, 269123, 1129076, 200968, 1681115, 77940, 70838, 109459, 118921`, 10–15 steps each = `121` steps):** `120` right, `1` refused (`PlanarHoleFiller` non-planar loop), `0` marked, `0` timed out, `0` silently wrong.

| Scope | Total | Right | Marked | Refused | Timed Out | Silently Wrong (Sweep Triage) | Adversarial Blind-Doubter Confirmed |
|---|---:|---:|---:|---:|---:|---:|---:|
| **Chains (sweep)** | 332 | 270 | 29 | 19 | 14 | 0 (17 raw triaged) | — |
| **Steps (sweep)** | 4,942 | 4,870 | 35 | 22 | 15 | 0 (18 raw triaged) | — |
| **Adversarial targeted chains** | — | — | — | — | — | — | **7 distinct causes (8 red tests)** |

### Refusal Audit (22 Refusals — 0 Suspicious Refusals on Clean Parts)
- `PlanarHoleFiller` (`Fill() == false, OutputHasCracks = true, FailedMerges = 1`): **18** — all on slightly non-planar remeshed loops (`maxPlaneDist = 1.6e-5..6.1e-5`); honest refusals.
- `MeshOffset` (`InvalidInput`): **3** — all on genuinely unclean inputs (2 with subtle self-intersections from unguarded `Remesher` with `PreventSelfIntersections = false`; 1 with a cavity flipped outward by upstream `MeshAutoRepair(PostRepairCleanup = false)`).
- `MeshOffset` (`NotResolved`): **1** — thin engraved text under `-0.0468 * diag` inward offset; honest refusal.

### Timeouts (15 Steps at 15 s Cap)
- `MeshOffset_In`: **13** (`15.0–19.1 s` on thin-walled housings/brackets/gears/engraved text; known `#3147`/`#3201`).
- `MeshOffset_Out`: **1** (`D_Housing_045#s0`, `15.3 s`; known `#3201`).
- `Reducer_TriCount_2Sided`: **1** (`D_EngravedText_044#s2`, `10,330 -> 6,485 tris`, `15.0 s`; known `#4171`).

## Confirmed Findings (7 Distinct Causes, 8 Red Tests, Ordered by How Easily Ordinary Input Meets Them)

1. **`Reducer` (`PreserveBoundaryShape = true` default) + `SetProjectionTarget` (`AfterRefinement` default) moves every boundary vertex** (`mesh/Reducer.Collapse.cs:605`)
   - **Input:** Ordinary open hemisphere (`r = 10`, `52` boundary vertices) reduced to 50% with `PreserveBoundaryShape = true` and `SetProjectionTarget(MeshProjectionTarget.Auto(sphere(11)))`.
   - **Expected vs Actual (unmarked):** Verbatim `Reducer.cs:19-20,284` promises boundary vertices are never moved. `FullProjectionPass()` omits `PreserveBoundaryShape && IsBoundaryV(vID)`, moving all `52/52` boundary vertices by `0.9897` (`3.29%` diag; `NoProjection` and `Inline` move `0.0`).
   - **Red test:** `BugHuntG5TaskARemeshTests.Reducer_PreserveBoundaryShape_WithAfterRefinementProjection_DoesNotMoveBoundaryVertices`.

2. **`Reducer` (`PreventSelfIntersections = true`) + `SetProjectionTarget` (`AfterRefinement` default) creates direct single-component self-intersections** (`mesh/Reducer.Collapse.cs:602-613`)
   - **Input:** Clean hollow cylinder (`rOut = 10, rIn = 9.7, h = 15`, 1 component, `NotCleanReason == ""`) reduced to 52 tris with `PreventSelfIntersections = true` and `SetProjectionTarget(Auto(cyl))`.
   - **Expected vs Actual (unmarked):** Verbatim `Reducer.cs:151-153` and `docs/guides/remeshing-and-deformation.md:183` promise no self-intersections (`NoProjection` and `Inline` give `0`). `FullProjectionPass()` skips SI/flip checks, producing `6` direct self-intersections (up to `58..132` on finer/thinner meshes, breaking downstream `MeshOffset` with `InvalidInput`; distinct from multi-part nesting `#4200`).
   - **Red test:** `BugHuntG5TaskARemeshTests.Reducer_PreventSelfIntersections_WithAfterRefinementProjection_StaysIntersectionFree`.

3. **`GuardedRemesh` unguarded fast path skips `ShellNesting`, letting cavities escape outside or separate solids be swallowed into walls** (`mesh/GuardedRemesh.cs:218`)
   - **Input:** (A) Clean sphere (`r = 10`) minus near-surface cavity (`[9.85,9.95]x[-0.05,0.05]^2`), `GuardedRemesh.Remesh(mesh, 5.0)`. (B) Clean hollow block (sphere cavity `r = 10`) + separate small solid `[9.92,9.97]x[-0.025,0.025]^2` inside cavity, `GuardedRemesh.Remesh(mesh, 4.0)`.
   - **Expected vs Actual (unmarked):** Verbatim `GuardedRemesh.cs:58` and `docs/guides/remeshing-and-deformation.md:100-101` promise closed parts stay on the right side of other shells. Fast path checks only `!HasSelfIntersections` and returns unmarked `Status = Unguarded, SurfaceLost = false, PartsLost = 0`, yet `NestingPreserved = false` in both cases: (A) `NotCleanReason = "inside-out components"`, `w: 0 -> -1`, breaking `SolidPlaneCut`; (B) `NotCleanReason = ""`, `w: 1 -> 2`, breaking `MeshOffset`.
   - **Red tests:** `BugHuntG5TaskARemeshTests.GuardedRemesh_UnguardedFastPath_PreservesCavityNesting`, `GuardedRemesh_UnguardedFastPath_DoesNotSwallowSeparateSolidIntoWall`.

4. **`PlanarHoleFiller.Fill()` returns `true` (`OutputHasCracks = false, FailedInsertions = 0, FailedMerges = 0`) while leaving open cracks on a pinched contact loop** (`mesh_ops/PlanarHoleFiller.cs:522-524`)
   - **Input:** Clean box `[0,20]x[0,20]x[0,10]` minus 45°-rotated corner-touching box, cut at `z = 5` by `MeshPlaneCut`, capped by `PlanarHoleFiller`.
   - **Expected vs Actual (unmarked):** Verbatim `PlanarHoleFiller.cs:18-19,55,59` promises pinched/self-touching loops return `false` / set `OutputHasCracks` / `FailedMerges`. `build_merge_map_simple` silently overwrites `mergeMapV[v]` when both coincident pinch vertices collapse to one `FillMesh` vertex, returning unmarked `Fill() == true, OutputHasCracks = false, FailedMerges = 0` while leaving `4` open boundary edges (perimeter `22.0`), breaking downstream `SolidPlaneCut`, `MeshOffset`, and `ExactMeshBoolean`.
   - **Red test:** `BugHuntG5TaskARemeshTests.PlanarHoleFiller_PinchedContactLoop_DoesNotReportSuccessWithOpenCracks`.

5. **`SolidBooleanPipeline` (`BatchUnion = Auto` / `ForceBatched`) + `PreserveTriangleGroups = true` violates lowest-input-index coplanar group precedence** (`mesh_ops/SolidBooleanPipeline.Batch.cs:690-801`)
   - **Input:** 24 coplanar CAD plates (`[x0,x0+6]x[y0,y0+6]x[0,2]`) with distinct `GroupOffsets`, unioned with `PreserveTriangleGroups = true` and `BatchUnion = Auto`.
   - **Expected vs Actual (unmarked):** Verbatim `docs/guides/booleans-and-imprint.md:906-909` promises coplanar same-orientation overlaps take the group of the lowest input index (Input 0 group `11` exact hand-calculated area `96.0`). `BatchUnion = Auto` returns unmarked `Status = Success, Report.Clean = true` with group `11` reduced from `96.0` to `2.5` sq units (`97.4%` lost; `BatchUnion = Off` gives exact `96.0`).
   - **Red test:** `BugHuntG5TaskACadTests.SolidBooleanPipeline_BatchUnionAuto_CoplanarPlates_PreservesLowestInputGroupPrecedence`.

6. **`SourceTracker.Trace` attributes a flush-touching CAD face to reversed Input 1 instead of forward Input 0** (`mesh_ops/SourceMatcher.cs:65-73`)
   - **Input:** Clean CAD plate `[0,10]x[0,10]x[0,4]` (Input 0, `+Z`) imprinted by a flush rib `[2,4]x[2,4]x[4,8]` (Input 1, `-Z`), traced with `new SourceTracker(plate, rib).Trace(imprintedPlate)` and composed downstream through `ExactMeshBoolean.Difference`.
   - **Expected vs Actual (unmarked):** Verbatim `SourceTracker.cs:115-117` prefers a same-orientation match and lowest input index. `SourceMatcher.Find` skips `near()` whenever `sameCorners()` adds any match even if all matches are reversed, attributing 2 top-face triangles to `MeshIndex = 1, Reversed = true` and leaking 2 false rib entries through `SourceMap.Compose`.
   - **Red test:** `BugHuntG5TaskACadTests.SourceTracker_FlushTouchingPlateAndRib_PicksForwardInput0OverReversedInput1`.

7. **`SolidBooleanPipeline` (`TrackSources = true`) labels a reduced `SourceKind.On` triangle with an opposite-facing source and `Reversed = false`** (`mesh_ops/ExactMeshBoolean.Sources.cs:367-370`, `mesh_ops/SolidBooleanPipeline.Sources.cs:129-133`)
   - **Input:** Clean rotated thin plate (`0.019` thick) + block unioned with `TrackSources = true, InputGrid = 1/32, TargetTriangleCount = 24`.
   - **Expected vs Actual (unmarked):** Verbatim `ExactMeshBoolean.cs:20-21` promises `Reversed == true` when output orientation opposes its source triangle. Returns unmarked `Status = Success, Report.Clean = true` while tagging a `49.76`-sq-unit top-face triangle (`+N`) as `SourceKind.On` with the opposite bottom face (`-N`) and `Reversed = false` (`dot = -0.999992`).
   - **Red test:** `BugHuntG5TaskACadTests.SolidBooleanPipeline_TrackSources_InputGridAndReduce_OnTriangleOrientationMatchesSource`.
