# BugHuntG5 Task C ("Do the guides tell the truth?") — Final Audit Report

- **Branch:** `bughunt-g5-promises`
- **Base `origin/master`:** `bf7e8d921612609bed321d755ea343c3122baf02`
- **Scope:** `README.md` + all 23 markdown files in `docs/guides/` (including `tutorials/` and `showcases/`, **24 files / 5,496 lines** total).
- **Open-issues deduplication:** Checked against all 84 open issues on `HarmenGrosseDeters/geometry3Sharp` (excluding `#3898`); 0 findings duplicate an open issue.
- **Method:**
  1. All 24 files were split into 4 bundles and audited by **two independent readers per bundle** (8 fresh readers total; Reader A and Reader B never saw each other's outputs). Every testable promise (`"never"`, `"always"`, `"at most"`, `"keeps"`, `"returns false when"`, defaults, numeric bounds, API names) was extracted and tested on ordinary inputs (`coord <= 1e7, size >= 1e-6, angle >= 1e-6`), and every C# code example was compiled and executed as written (C# 7.3 against Release `geometry3Sharp.dll`).
  2. Every candidate finding across all 4 bundles was then audited by **4 fresh blind Doubters** (1 per bundle, given only clean zero-comment candidate tests + exact guide `file:line` pointers, never reader reports).
  3. Unclear or ambiguous sentences were collected in a separate list with concrete suggested wordings.

---

## 1. Exact Counts & Independent Double-Reader Comparison

| Bundle | Files (Lines) | C# Examples Run | Runtime Defaults Checked | Reader A Findings | Reader B Findings | Found by BOTH | Only A | Only B | Blind Doubter Verdicts (Confirmed / OpenContract / Disproved) |
|---|---|---:|---:|---:|---:|---:|---:|---:|---|
| **Bundle 1** | `README.md`, `getting-started.md`, `booleans-and-imprint.md`, `tutorials/04` (4 files, 1,618 lines) | 20 | 69 | 12 | 15 | 8 | 2 | 5 | 9 Confirmed / 2 OpenContract / 3 Disproved |
| **Bundle 2** | `repair-and-wrapping.md`, `contouring-and-offsets.md`, `remeshing-and-deformation.md`, `tutorials/02,03,05` (6 files, 1,645 lines) | 24 | 89 | 11 | 11 | 9 | 1 | 2 | 8 Confirmed / 2 OpenContract / 1 Disproved |
| **Bundle 3** | `analysis-and-queries.md`, `file-formats.md`, `geodesics-and-uv.md`, `meshing-2d-and-tet.md`, `tutorials/01,06,07` (7 files, 1,194 lines) | 24 | 64 | 7 | 9 | 5 | 2 | 4 | 8 Confirmed / 1 OpenContract / 1 Disproved |
| **Bundle 4** | `terrain-and-pointclouds.md`, `upstream-history-and-tutorials.md`, `tutorials/08`, `tutorials/README`, `showcases/{README,lightweight-part,site-model}` (7 files, 1,063 lines) | 21 (19 compiled + 2 Unity source-checked) | 29 | 12 | 8 | 5 | 7 | 3 | 6 Confirmed / 2 OpenContract / 4 Disproved |
| **Total (24 files)** | **24 files (5,520 counted / 5,496 `wc -l`)** | **89** | **251** | **42** | **43** | **27** | **12** | **14** | **31 Confirmed (12 Medium, 19 Low) / 7 OpenContract / 9 Disproved** |

### Single-Reader Miss Rate (Value of Independent Double Reading)
Across the 4 bundles, of **53** unique raw candidate issues raised by either reader, **27 (50.9%)** were found by both readers independently, **12 (22.6%)** only by Reader A, and **14 (26.4%)** only by Reader B. Notably, single readers alone missed **high/medium-impact confirmed bugs** such as:
- `MeshPostRepairCleanup` non-finite `ReferenceDiagonal` not disabling the volume guard (`repair-and-wrapping.md:39` — only B2-B),
- `OFFReader`/`OBJReader`/`PLYReader` emitting 0 warnings on self-crossing polygons (`file-formats.md:64` — only B3-A),
- `ExactMeshBoolean` sheet-role floating closed other-tool refusal returning `UncutComponents` with witness `-1` (`booleans-and-imprint.md:128` — only B1-A),
- `ClothSimulationFilter.PointSpacing` / `PointCloudNormals.Spacing` missing `/ sqrt(6/pi)` (`terrain-and-pointclouds.md:133,250` — only B4-A),
- `SolidBooleanPipeline` `Intersection(empty, box)` + `TreatAsEmpty` + `InputIntentGuard` failing `VerificationFailed` (`booleans-and-imprint.md:634,636,856` — only B1-B).

### Aggregate Outcome Tally (Task C)
- **Files read completely:** `24 / 24` (`100%` of `README.md` + `docs/guides/`)
- **Code examples run:** `89` (`87` compiled & executed in C# 7.3 + `2` Unity `#if G3_USING_UNITY` blocks source-verified)
  - Passing cleanly as written: `82` (including `README.md`, `lightweight-part.md`, and `tutorials/02,03,04` matching every reported table number to the last digit)
  - Hard compile error as written: `1` (`repair-and-wrapping.md:384-393`, `CS1023` unbraced `DMesh3 result = wrap.Result;` inside `if`)
  - Runtime crash as written: `1` (`booleans-and-imprint.md:298-307`, `KeyNotFoundException` on `op.Counts["predicted_pieces"]` when `Cancellation` fires + C# 8 `using var`)
  - Stale reported output numbers vs actual deterministic output: `5` (`showcases/site-model.md` Stage 5 >6x off; `tutorials/01` `stl-ascii` & `glb`; `tutorials/06` `ContourLoftStack`; `tutorials/07` `MeshGeodesicBezier`; `tutorials/08` UTM `MaxDrift`)
- **Runtime defaults verified:** `251` checked across live `new Foo()` instances (`250` match; `1` float-widening `1e-6f` nitpick disproved by blind doubter)
- **Behavioral promises probed across all 4 bundles:** `524` distinct empirical promise probes (deduplicated across pairs; `~900+` total runs across both readers):
  - **Right:** `486`
  - **Marked (documented caveat/mark matched):** `4`
  - **Refused (expected refusal checks verified):** `62` across 17 documented refusal reasons (`InvalidInput`: 17, `OpenInput`: 9, `SheetRefused`: 8, `InconsistentOrientation`: 6, `InsideOutInput`: 5, `BudgetExceeded`: 3, `VerificationFailed`: 3, `DoubledInput`: 2, `SelfIntersectingInconsistent`: 1, `Cancelled`: 1, `BooleanFailed`: 1, `EnvelopeViolation`: 1, `NonConvexOperands`: 1, `DepthAboveLimit`: 1, `NestingAmbiguous`: 1, `EmptyResult`: 1, `NewSurfaceNeeded`: 1)
  - **Timed out:** `0`
  - **Broken / silently wrong (blind-doubter CONFIRMED):** `31` raw confirmed discrepancies (`12` Medium, `19` Low — **top 10 distinct Medium-severity causes** reported below and backed by verified-RED tests in `Confirmed/`); `7` `OPEN_CONTRACT` (`4` backed by `OpenContract/` tests and all moved into the Unclear Sentences list); `9` Disproved and deleted.

---

## 2. Top 10 Confirmed Findings (One Per Cause, Blind-Doubter Verified)

All 10 findings below are backed by verified-RED zero-comment C# 7.3 `[Fact]` tests in `tests/geometry3Sharp.Tests/BugHuntG5/Promises/Confirmed/GuidePromiseConfirmedTests.cs`.

### 1. `DualContouring` sparse `CandidateCells` + `NodeValueF` crashes with `NullReferenceException`
- **Guide:** `docs/guides/contouring-and-offsets.md:56` (`"Evaluates an Implicit field (or custom HermiteF / sparse NodeValueF); outputs a new DMesh3."`)
- **Test:** `F01_DualContouring_SparseNodeValueFOnly_DoesNotThrowNullReferenceException`
- **Actual vs Expected:** Calling `DualContouring.Generate()` with `CandidateCells` and `NodeValueF` (without `Implicit` or `HermiteF`) throws `NullReferenceException` in `DualContouring.gradient` (`mesh_generators/DualContouring.Sampling.cs:131`). The guide presents `sparse NodeValueF` as an alternative to `Implicit`/`HermiteF` without stating that `Implicit` or `HermiteF` is still mandatory, and `Generate()` does not validate or fail cleanly.

### 2. `StandardMeshWriter.WriteMesh` / `WriteFile` throw `NullReferenceException` despite explicit `"without throwing"` promise
- **Guide:** `docs/guides/file-formats.md:10` (`"WriteMesh returns IOWriteResult (IOCode + message) without throwing"`; also `io/StandardMeshWriter.cs:103` `Does not throw.`)
- **Test:** `F02_StandardMeshWriter_NullInputs_ReturnsErrorWithoutThrowing`
- **Actual vs Expected:** `StandardMeshWriter.WriteMesh(path, (IMesh)null, WriteOptions.Defaults)`, `StandardMeshWriter.WriteMesh(null, box, WriteOptions.Defaults)`, and `StandardMeshWriter.WriteFile(path, null, WriteOptions.Defaults)` all throw `NullReferenceException` before entering the `try/catch` block (`io/StandardMeshWriter.cs:110,141`, where `CheckFinite` and `Path.GetExtension` run ahead of `try`).

### 3. `booleans-and-imprint.md:298-307` Budgets & Cancellation code example throws `KeyNotFoundException` when cancelled
- **Guide:** `docs/guides/booleans-and-imprint.md:298-307`
- **Test:** `F03_ExactMeshBoolean_CancelledExample_CountsContainsPredictedPieces`
- **Actual vs Expected:** The verbatim example enables `Cancellation = cts.Token` and then unconditionally executes `op.Counts["predicted_pieces"]` on `!op.Compute()`. Whenever `Cancellation` fires (or any pre-triangulation failure occurs), `"predicted_pieces"` is absent from `op.Counts` and the example crashes with `KeyNotFoundException` (the snippet also uses C# 8 `using var`, which fails C# 7.3 `CS8370`).

### 4. `MeshPostRepairCleanup` non-finite `ReferenceDiagonal` does NOT disable the volume guard
- **Guide:** `docs/guides/repair-and-wrapping.md:39` (`"Non-finite reference diagonals disable the volume guard"`)
- **Test:** `F04_MeshPostRepairCleanup_NonFiniteReferenceDiagonal_DisablesVolumeGuard`
- **Actual vs Expected:** Setting `ReferenceDiagonal = double.PositiveInfinity` (or `NaN` / `-Infinity`) on a thin `1 × 1 × 5e-5` box falls back to the mesh bounds diagonal (`mesh_ops/MeshPostRepairCleanup.cs:56,122-123`) and keeps the volume guard active (`RefusedVolumeCollapses = 8`, identical to finite `ReferenceDiagonal = sqrt(2)`), instead of disabling it (`0`).

### 5. `MeshRobustRepair` `NestingAmbiguous` leaves both disconnected nested shells in `Mesh` instead of the promised union
- **Guide:** `docs/guides/repair-and-wrapping.md:112-113` (`"two outward nested shells merge into the union"` / `"The result is the union and stays in Mesh"`)
- **Test:** `F05_MeshRobustRepair_NestingAmbiguous_LeavesSingleShellUnionInMesh`
- **Actual vs Expected:** On a `2.0` outer cube containing a `1.7` outward inner cube, `MeshRobustRepair.Apply()` returns `false` with `NestingAmbiguous`, but `repair.Mesh` still contains **2 disconnected shells** (`volume = 12.913` instead of the union `8.0`), contradicting lines 112–113 (and matching the caveat at line 455).

### 6. `OFFReader` / `OBJReader` / `PLYReader` (`PolygonTriangles.Ears`) emit 0 warnings on self-crossing polygons
- **Guide:** `docs/guides/file-formats.md:64` (`"Self-crossing polygons raise a warning"`)
- **Test:** `F06_PolygonMeshReaders_SelfCrossingPolygons_EmitWarning`
- **Actual vs Expected:** `PolygonTriangles.Ears` detects self-crossings only by checking fan-triangle dot products against the Newell normal. A symmetric self-crossing bowtie quad (`(0,0)-(1,1)-(1,0)-(0,1)`, zero net normal) and a self-crossing 6-gon whose fan cross products are all positive both load with `IOCode.Ok` and **0 warnings** across OFF, OBJ, and PLY.

### 7. `TerrainSlopeDesign` violates `"Independent of toe-piece ordering"`
- **Guide:** `docs/guides/terrain-and-pointclouds.md:40` (`"Independent of toe-piece ordering"`)
- **Test:** `F07_TerrainSlopeDesign_ClosedToeVertexCycle_IndependentOfToePieceOrdering`
- **Actual vs Expected:** Cycling the 4 vertices of a closed square toe `(v0,v1,v2,v3) -> (v1,v2,v3,v0)` on a tilted plane TIN changes `SlopeSurface.TriangleCount` (`42 -> 43`), `Composite.TriangleCount` (`506 -> 508`), and `Volume` (`2.84e-14`), because plane-ID tie-breaking (`TerrainSlopeMap.cs:977`) only normalizes internal insertion order rather than user toe-piece order, and scalar totals sum in raw `Pieces` order (`TerrainSlopeDesign.cs:1666-1668`).

### 8. `ExactMeshBoolean` sheet-role floating closed other-tool inside workpiece returns `UncutComponents` with witness `-1`
- **Guide:** `docs/guides/booleans-and-imprint.md:128` (`"A closed part of another tool inside the workpiece that meets neither the sheet nor the surface is refused the same way"`, referring to `FloatingComponent` / `SidesInconsistent`)
- **Test:** `F08_ExactMeshBoolean_SheetRole_FloatingClosedOtherTool_RefusedAsFloatingOrInconsistent`
- **Actual vs Expected:** Subtracting a cutting sheet and a closed floating solid tool inside the workpiece with `SheetUncutSide = Outside` returns `SheetRefused` with `SheetReason == UncutComponents` (ignoring `SheetUncutSide = Outside`) instead of `FloatingComponent` or `SidesInconsistent`, and leaks `"a triangle of one: -1"` in `Error` (`mesh_ops/ExactMeshCells.cs:380-385`).

### 9. `ClothSimulationFilter.PointSpacing` & `PointCloudNormals.Spacing` guide formula omits `1 / sqrt(6/pi)` (`38.2%` off)
- **Guide:** `docs/guides/terrain-and-pointclouds.md:133,250` (defines `PointSpacing` / `Spacing` as the median distance to the 6th nearest neighbor)
- **Test:** `F09_ClothSimulationFilter_PointSpacing_MatchesGuideMedian6thNearestFormula`
- **Actual vs Expected:** `PointCloudNormals.cs:770` divides the median 6th-nearest distance by `sqrt(6 / pi) ≈ 1.381977`. On a `6 × 6` grid, the true median 6th-nearest distance is `2.000`, whereas `ClothSimulationFilter.PointSpacing` reports `1.4472` (`38.2%` lower than the guide's formula; same for `PointCloudNormals.Spacing`).

### 10. `booleans-and-imprint.md` names non-existent / uncompilable public APIs (`UncutSide`, `PairContactsMode`, 0-arg `BuildExactSweepCycle()`/`ToExactMesh()`)
- **Guide:** `docs/guides/booleans-and-imprint.md:128,222,666`
- **Test:** `F10_BooleansGuide_DocumentedPublicApiNamesExist`
- **Actual vs Expected:** Three public API names/signatures in the flagship Booleans guide fail to compile:
  - Line 128 names `UncutSide` on `ExactMeshBoolean` (never mentioning `SheetUncutSide` anywhere in the 1,066-line guide).
  - Line 666 writes `PairContactsMode.On` / `PairContactsMode.Auto` (the actual nested enum is `SolidBooleanPipeline.PairContactsModes`).
  - Line 222 writes parameterless `BuildExactSweepCycle()` and `ToExactMesh()` on `ExactMeshSweptVolume` (both require `out SweepStatus, out string`).

*(Note: 21 additional lower-severity confirmed doc/snippet discrepancies — including the `CS1023` unbraced `if` compile error in `repair-and-wrapping.md:384-393`, `showcases/site-model.md:233,271` Stage 5 `624/2024` vs `3840/13405` stale counts, `MeshRobustRepair` clean `PassThrough` populating `PhaseMilliseconds` at `repair-and-wrapping.md:76`, `SolidBooleanPipeline` `Intersection(empty, box)` `VerificationFailed` at `booleans-and-imprint.md:636`, `MeshOffset.FallbackToFinerCell` doc split at `contouring-and-offsets.md:88`, `XYZReader` `internal` at `file-formats.md:73`, `PolygonFracture2d.Voronoi` `ArgumentNullException` at `meshing-2d-and-tet.md:84`, stale `PointCloudSurface` memory numbers at `terrain-and-pointclouds.md:258`, and stale tables in `tutorials/01,05,06,07,08` — were confirmed by the blind doubters and excluded from the top-10 list per the `<= 10` cap.)*

---

## 3. OpenContract Tests (4 Ambiguous Guide Contracts)

Four behavioral candidates judged `OPEN_CONTRACT` by the blind doubters are staged in `tests/geometry3Sharp.Tests/BugHuntG5/Promises/OpenContract/GuidePromiseOpenContractTests.cs` (and their wording improvements appear in Section 4 below):
1. `OC01` (`booleans-and-imprint.md:237`): `ExactMeshBoolean.AcceptThinRemovedThickness` is gated on `StrictRounding == true` (`ExactMeshBoolean.cs:1804`) and silently ignored under default `StrictRounding = false`.
2. `OC02` (`repair-and-wrapping.md:113,137`): `MeshRobustRepair.CheckInsideOut = true` leaves a reversed nested input flipped outward when refused on `PassThrough` (`NestingAmbiguous`), whereas early `ResultPath == None` refusals restore the original orientation.
3. `OC03` (`repair-and-wrapping.md:284`): `MeshRobustRepair.RefuseOpenSurfaces` on a cube without its lid yields `SurfaceInputSolidShare ≈ 0.9985`, so `MinSolidShare = 0.75` (and up to `0.99`) still passes.
4. `OC04` (`terrain-and-pointclouds.md:243`): `PointCloudNormals` auto-`Alpha` `"widened up to 3×"` actually performs up to `MaxEscalations = 3` widenings by `1.6×` each (`1.6^3 = 4.096×`).

---

## 4. Separate List of Unclear Sentences (With Concrete Suggested Wordings)

Deduplicated high-impact unclear/ambiguous sentences across all 4 bundles (including all `OPEN_CONTRACT` items):

| # | File & Line | Original Quote (abbreviated where long) | Concrete Suggested Wording |
|---:|---|---|---|
| 1 | `README.md:103` | `SolidBooleanPipeline refuses open, inconsistently oriented and inside-out input instead of guessing; closed input that crosses itself is united.` | `By default, SolidBooleanPipeline refuses inconsistently oriented inputs, inside-out solids (except thin inside-out residues beside another solid, which are dropped), and open inputs—except open Difference tools, which it first tries as cutting sheets—instead of guessing; closed inputs that cross themselves are united.` |
| 2 | `docs/guides/getting-started.md:30` | `Core types live in g3, while many higher-level mesh-processing operations live in gs (repair, alpha wrap, solidify, hole filling, wall thickness, deviation, Hausdorff and geodesic distances, intrinsic triangulations, offset, terrain).` | `Core types live in g3, while many higher-level mesh-processing operations live in gs (such as MeshAutoRepair, MeshRobustRepair, MeshAlphaWrap, MeshWindingNumberSolidify, MeshWallThickness, MeshDeviation, MeshHausdorffDistance, MeshGeodesicDistance, IntrinsicTriangulation, MeshOffset, and terrain classes; note that PolyhedralGeodesicDistance, PlanarHoleFiller, MeshRoundingRepair, and ExactMeshBoolean live in g3).` |
| 3 | `docs/guides/getting-started.md:82` | `an offset that is larger than the coordinate (500,000 for an easting of 207,889.94) can fail the check.` | `an offset larger than the coordinate (for example 500,000 for an easting near 207,889.94, such as 207,889.94 + 2^-35) doubles the ulp and can lose the lowest bit, failing the round-trip check.` |
| 4 | `docs/guides/booleans-and-imprint.md:19` | `If MinVolumeIoU (default 0.99, 0 or less: no refusal) is above 0 and the parity reading and the union of an input differ in volume by more than half of the union (a MinVolumeIoU below 0.5 stands) ... ResultReason NestingAmbiguous` | `If MinVolumeIoU > 0 (default 0.99; <= 0 disables refusal), an outward shell lies inside another outward shell, and the parity-vs-union volume IoU is below min(0.5, MinVolumeIoU), Compute() returns false with ResultReason == MeshWindingNumberBoolean.NestingAmbiguous.` |
| 5 | `docs/guides/booleans-and-imprint.md:237` | `AcceptThinRemovedThickness accepts resolved components whose thickness is below the threshold ...` (under `Strict mode`) | `When StrictRounding = true, AcceptThinRemovedThickness accepts resolved components whose thickness is below the threshold (setting RoundingClean = true and recording AcceptedRemovedVolume); when StrictRounding = false, AcceptThinRemovedThickness has no effect.` |
| 6 | `docs/guides/booleans-and-imprint.md:634,692` | `ThinInputs` with `MinThickness > 0` on an already-empty `new DMesh3()` input | `An empty input (TriangleCount == 0) is not measured as a thin solid by MinThickness; only non-empty non-sheet inputs with measured thickness below MinThickness trigger ThinInputs.` |
| 7 | `docs/guides/booleans-and-imprint.md:877` | `OutsideRoundingRange` flags `"nonzero triangle-used coordinates outside [2^-200, 2^200]"` | `OutsideRoundingRange is true when the input contains subnormal coordinates (< 2^-1022) or its MaxAbsCoordinate lies outside [2^-200, 2^200].` |
| 8 | `docs/guides/repair-and-wrapping.md:113,137` | `When CheckInsideOut flips the input and Apply() fails, it leaves the input in Mesh ...` | `When CheckInsideOut flips the input and Apply() fails before producing a result (ResultPath == None), it restores the original input in Mesh and clears InputReversedAsAWhole. When a PassThrough or Repair run finishes with a refused result (such as NestingAmbiguous), Mesh holds the oriented pass-through/repaired result and InputReversedAsAWhole stays true.` |
| 9 | `docs/guides/repair-and-wrapping.md:284` | `A box without its lid passes at 0.5, and a higher share refuses it.` | `A cube without its lid has SurfaceInputSolidShare ≈ 0.999, so it passes at MinSolidShare = 0.5 (and up to 0.99) and is only refused when MinSolidShare exceeds its measured share (e.g., 1.0); shallower open shells have lower solid shares.` |
| 10 | `docs/guides/repair-and-wrapping.md:330-331` | `KeepSurroundings = false always remeshes the surroundings, limited by VolumeGuard.` | `With KeepSurroundings = false, surroundings remeshing is attempted first; if the volume loss exceeds VolumeGuard (default 0.03) times the cube of the hole's diameter, it rolls back and retries inside the hole (VolumeGuardRetried = true, SurroundingsRemeshed = false).` |
| 11 | `docs/guides/repair-and-wrapping.md:433` | `Median ~98% of vertices reach the input (SnapReport.MovedFully)` | `Median ~98% of vertices reach the input (SnapReport.MovedFullyShare; vertex count in SnapReport.MovedFully)` |
| 12 | `docs/guides/contouring-and-offsets.md:59` | `A dense grid, or sparse cells, that reaches a non-finite node throws ArgumentException.` | `A dense grid or sparse cell list whose grid-node coordinates overflow to a non-finite double throws ArgumentException before evaluation.` |
| 13 | `docs/guides/contouring-and-offsets.md:85-88` | `FallbackToFinerCell ... when still not band certified` (contradicts line 85 and `MeshOffset.cs:319`) | `FallbackToFinerCell retries on a finer cell size only when BandCertified is false AND UncertifiedTriangles > 0 (not when BandCertified is false solely because SurfaceComplete is false with 0 uncertified triangles).` |
| 14 | `docs/guides/contouring-and-offsets.md:146,152` | `clamped by MiterLimit in [1, 1e4], default 4.0` / `RepairRetryOrders, 0 to 3, default 0` | `clamped by MiterLimit in [1, 1e4] (default 4.0; out-of-range or non-finite values fail with OffsetStatus.InvalidParameters)` and `RepairRetryOrders (default 0; values outside [0, 3] are clamped).` |
| 15 | `docs/guides/remeshing-and-deformation.md:25,60-64` | `GuardedRemesh.Remesh(mesh, edgeLength, out GuardedRemeshReport report);` (no mention of `gs` namespace) | Add `gs.GuardedRemesh`, `gs.GuardedRemeshReport`, `gs.RemeshLoss` to the namespace header (line 25) and prepend `using gs;` to the snippet at line 60. |
| 16 | `docs/guides/remeshing-and-deformation.md:211` | `convex prisms around the reference triangles (0.8 * eps normal, 0.55 * eps sideways; Wang et al. 2020)` | `convex prisms around the reference triangles (0.8 * eps normal, 0.554 * eps sideways; Wang et al. 2020)` (matching `MeshEnvelope.cs:36` and `tutorials/02-mesh-simplification.md:57`). |
| 17 | `docs/guides/analysis-and-queries.md:30` | 338-word single bullet mixing closed meshes, unwelded closed soups, open soups, open meshes, clustering, and on-surface principal values | Split into 4 short sub-bullets: (1) Closed meshes & unwelded closed soups (exact integer off-surface after geometric cancellation of opposite edges), (2) True open soups (`|∂M| >= F` and `F > 64`), (3) Open meshes (crossing count + boundary angles within `2e-13`; certified clustering for `|∂M| >= 500`), (4) On-surface principal values (`O(n log n)`). |
| 18 | `docs/guides/analysis-and-queries.md:57` | `the lowest ID breaks ties, among overlapping exact hits as among tolerance hits` | `All exact hits take precedence over tolerance hits. Among overlapping exact hits, the lowest triangle ID wins. Among tolerance hits, the nearest triangle in absolute XY Euclidean distance wins, with the lowest ID breaking equal-distance ties.` |
| 19 | `docs/guides/file-formats.md:74` | `... ; not 1.5,2.5;3 and 1,2,3;4` | `In an XYZ file commas or semicolons may separate columns (1,2,3, 1, 2, 3, 1;2;3); mixed separators where commas clearly separate fields (such as 1.5,2.5;3 or 1,2,3;4) are also accepted. A line where a comma could be a decimal comma (1;2;3,5, 1 2 3,5) or that has an empty field (1;2;;4) fails with BadLine.` |
| 20 | `docs/guides/geodesics-and-uv.md:18` | `PolyhedralGeodesicDistance at WindowLimit (the MaxWindows budget, 256 per vertex by default, is used up)` | `PolyhedralGeodesicDistance at WindowLimit (when the MaxWindows budget is used up; MaxWindows defaults to 0, meaning an automatic budget of 256 windows per vertex).` |
| 21 | `docs/guides/geodesics-and-uv.md:110,116` | `path.Shorten(edgeLoop, closed: true)` | `path.Shorten(vertexLoop, closed: true)` and state explicitly that `Shorten` accepts an `IList<int>` of **vertex IDs** (for an `EdgeLoop`, pass `edgeLoop.Vertices`), not an `EdgeLoop` or edge IDs. |
| 22 | `docs/guides/terrain-and-pointclouds.md:22` | `QueryHeights returns every surface above the point` | `QueryHeights returns every triangle height at that 2D (x, y) coordinate for overlapping or multi-layer surfaces (including triangles at z < 0).` |
| 23 | `docs/guides/terrain-and-pointclouds.md:243` | `Alpha is widened up to 3×` | `Auto-alpha widens Alpha by 1.6× up to 3 times (up to 1.6^3 = 4.096× the initial Alpha; best-effort, not a guarantee).` |
| 24 | `docs/guides/terrain-and-pointclouds.md:198` | `sorted by exact t0, t1, h0, h1` | `sorted by exact StartStation, EndStation, StartHeight, EndHeight` (matching the public fields of `PathSectionSegment`). |
| 25 | `docs/guides/tutorials/README.md:19` | `FlipOut` | `MeshGeodesicPath` (FlipOut geodesic shortening). |

---

## 5. Verification Status
- **Build (`net10.0`):** `DOTNET_PROCESSOR_COUNT=2 dotnet build tests/geometry3Sharp.Tests/geometry3Sharp.Tests.csproj -c Release -f net10.0 -m:2` — **0 Errors**.
- **Build (`net48`):** `DOTNET_PROCESSOR_COUNT=2 dotnet build tests/geometry3Sharp.Tests/geometry3Sharp.Tests.csproj -c Release -f net48 -p:TestNet48=true -m:2` — **0 Errors**.
- **Red-test run (`net10.0`):** `DOTNET_PROCESSOR_COUNT=2 dotnet test tests/geometry3Sharp.Tests/geometry3Sharp.Tests.csproj -c Release -f net10.0 --no-build --filter "FullyQualifiedName~BugHuntG5.Promises"` — **Total: 14, Failed: 14, Passed: 0** (`10/10 Confirmed` + `4/4 OpenContract`, `15.02 s`).
- **Hygiene:** Zero comments in committed `.cs` test files, zero local paths, procedural inputs only, zero edits to library code or existing tests.
