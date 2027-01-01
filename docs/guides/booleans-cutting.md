# Booleans: cutting with surfaces, sweeps and imprinting

Cutting a solid with an open surface, sweeping a tool along a path, and imprinting intersection curves.

[Back to the boolean tasks](booleans-and-imprint.md).

---

## Open Cutting Surface (Sheet Role)

An open cutting surface used as the tool of a Difference is stated, not repaired: `InputRoles` gives it the role `Sheet` (`ExactMeshBoolean.Roles` for the boolean alone). The first input must be closed; the part of it behind the sheet (the side the normals point away from) is inside the tool and removed, the part in front stays, decided exactly (no threshold, no repair, no reorientation of the sheet).

It is refused where the sheet does not define the sides. `BooleanStatus` is then `SheetRefused`, with `SheetReason`, a witness in `Error` and the `SheetWitness*` fields of the boolean. The reasons are:

- In a Union or Intersection, or as the first input, the sheet is not an oriented manifold surface (`NotSurface`, `OrientationInconsistent`).
- A free edge of the sheet lies inside the first input (`RimInsideWorkpiece`). A rim exactly on its surface is a cut.
- A part of the first input is in front of one piece and behind another (`SidesInconsistent`): a ring, a spiral.

  Also refused: two shells of the first input whose boxes nest, with a mark of each label on them. Two cells of different shells are joined by no edge and may be one region of material. So a cut through a hollow body is refused, also where it is consistent, as the nesting of the shells is not looked at. Shells with disjoint boxes are independent.
- The sheet only touches the first input's surface: every piece of it that meets the first input lies on the surface (a patch or a full sheet on a face, no piece inside). It separates nothing and is refused as `UncutComponents`, whatever `UncutSide` (`ExactMeshBoolean.SheetUncutSide`) says. Its contact would mark the whole input, which would then be removed or left as it is, with `Success`.
- No piece of the sheet touches a part of the first input (`UncutComponents`). With one shell you can state the side with `UncutSide` / `SheetUncutSide`. With several shells, whether the part is a cavity of a cut part needs the nesting of the shells and is not decided.

  Such a part is only decided when every part of the sheet shares an edge with the first input's surface or with a part that does. A closed bubble or any other part that floats inside the first input is refused as `FloatingComponent`, also where it would be right, because its cell may be the same region as a cell with the other label.

A free edge of a piece that belongs to another tool or sheet shows as `SidesInconsistent`, not `RimInsideWorkpiece`. A part of another tool inside the first input that touches neither the sheet nor its surface is refused too, as `UncutComponents`; the triangle that the message then names can be `-1`. The cells are those of `mesh_ops/ExactMeshCells.cs`.

`Orientation` (`Refuse`, `AreaMajority`, `ByNesting`) and the inside-out count apply to the solid inputs only: a sheet is never reoriented, oriented by nesting or counted as inside-out.

### A Sheet That Ends Short of the Surface

A sheet meant as a through cut can end a little short of the workpiece's surface (by about 0.1 % to 1 % of its size); the sheet role then refuses it with `RimInsideWorkpiece`, because a free edge inside the workpiece leaves "the side behind the sheet" undefined. `gs.MeshSheetExtension` ([SheetExtensionExample](../examples/SheetExtensionExample.cs)) continues the rim straight up to the surface, so that the sheet role can cut. It is opt-in: no operation of the library calls it, and without a call nothing changes.

**Experimental:** the class, its results and `SolidBooleanPipeline.SheetExtension` may change. Measured 2026-12-26 on ten real surfaces trimmed short by a plane, against made workpiece faces (most at shallow angles), 5,425 trials with one rim in the workpiece ([#4136](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/4136#issuecomment-8084117734)):

- **It often refuses:** 4,476 trials (83 %) ended as `GrazingExit`, also where the straight extension would have been right; noise in the rim's triangles is enough. A cleanly meshed rim is probably refused less often.
- **A success can be wrong:** of 744 accepted extensions, 14 ran somewhere else than the real surface, which was curved or turned beyond the rim. The warning `CurvedExitMayGraze` marked 2 of the 14, a small sample.

Look at the extended sheet (`Report.Candidate`; the pipeline reports only the added area) before you rely on a cut along it.

**The diagnosis first.** `Diagnose()` builds nothing (no strip, no imprint, no cut) and says, per run of rim edges inside the workpiece: the largest and the mean depth of the rim (`MaxDepth`, `MeanDepth`, absolute and relative to the sheet's bounding box diagonal), the length of the rim that is inside (`InsideLength`, measured per rim edge: an edge can be inside while both its ends are outside; `InsideLengthRelative`, `InsideLengthShareOfRim`), `NoExitWithinLimit` where the rim is deeper than the limit (5 % of the diagonal by default, `MaxExtension`), `GrazingExit`, and the estimate `U`.

A caller can report "the rim is N % of the diagonal inside the workpiece, at most M % deep" for a refused cut without trying the extension. The depths are sampled (`DiagnosisSamples` points per inside stretch): a lower bound of the largest depth. Where shells of the workpiece overlap or nest, a depth goes to where the ray leaves the solid.

The diagnosis alone is often the answer: a rim 30 % of the diagonal deep is a sheet that ends inside, not one that ends short (use the swept cut below, or fix the input); a rim 1 % deep is the helper's case.

**What the extension builds.** For each free edge that meets the interior (chosen per edge, not per end: a straight rim across a round workpiece has both ends outside) every rim vertex is continued along the mean of the two outward normals in the planes of its rim triangles up to the first exit of that ray plus a small overshoot; one quad per rim edge, subdivided along the edge where its outer edge would pass back through the workpiece, oriented like the triangle it continues.

`Compute()` returns the sheet with the strip added: a copy with the original vertex and triangle ids, positions and corners unchanged; the ids of the added vertices and triangles are not part of the contract. New triangles take the triangle group of the rim triangle they continue and new vertices copy the normal, colour and uv of the rim vertex they come from.

A sheet with no rim edge inside the workpiece is returned unchanged (`Report.Extended` is `false`). Which rim edges meet the interior is decided exactly (exact winding number and an exact "on a triangle" test for the rim vertices and for the midpoint of each stretch of an edge), so a rim 1e-14 short of the surface is found as well as one 1 % short.

Pass the other tools of the Difference in `OtherTools`: the strip may meet none of them.

**What is exact.** The construction is in doubles; what accepts it is exact: every new point is strictly outside the workpiece (the exact winding number is 0 and no triangle contains the point),

the strip meets the workpiece's surface in exactly one connected curve per run and has no coplanar contact (`ExactMeshImprint` with `LabelCurves`; this refuses a thin free pin in a slot, which the sheet role alone would accept and cut through),

the strip meets neither the sheet, nor itself, nor another tool (exact triangle intersection), and the sheet role of the exact boolean accepts the extended sheet (`VerifyWithSheetRole`, on by default; `Report.Cut` is that cut; with `false` Success means only that the helper's own checks hold, the sheet role was not asked).

In doubles are the choice of the candidate points, the depth limit, the exit angle limit (`DeltaMin`, `AngleMargin`) and the test that no strip triangle is turned against the sheet triangle it continues; they refuse earlier than the exact checks would. A ray through an edge or a vertex of the workpiece, or a grazing exit, can only cause a refusal, never a wrong cut.

| Status of `Compute()` | Meaning |
|---|---|
| `Success` | `Result` is the extended sheet (`Report.Extended`), or the sheet unchanged where no rim edge meets the workpiece's interior |
| `DepthAboveLimit`, `NoExit`, `GrazingExit` | the rim is deeper than the limit, at a point of the strip or at a sampled point between them (`Report.MaxDepthRelative` and the witness give the depth), a ray has no exit, or an exit is at a grazing angle |
| `NewPointNotOutside`, `OuterEdgeInside`, `InvertedQuad` | the continuation cannot be built: a ray runs on a face or through material after its exit, the outer edge cannot be got out of the workpiece, a notch narrower than the depth folds the quad over |
| `CurveRule`, `CoplanarContact`, `MeetsSheet`, `MeetsItself`, `MeetsOtherTool` | the exact checks of the strip: it pierces a pin or wall between two rim vertices, lies in a face's plane, or meets the sheet, itself or another tool |
| `BowtieVertex`, `NoDirection`, `SheetNotSurface`, `WorkpieceNotClosed`, `InvalidInput` | the input: a rim vertex with more than two rim edges (no per-wedge points are built), cancelling normals, an edge used by more than two triangles or a seam at a rim edge, an open workpiece, empty or non-finite input |
| `SheetRoleRefused`, `CutFailed`, `CutNotClean`, `UncertaintyAboveLimit` | the last check: the sheet role refuses the extended sheet (`Report.SheetReason`), the cut failed or is not clean, or `U` relative to the smaller part is above `MaxUOverSmallerPart` (off by default) |
| `GapBelowResolution` | the next surface behind an exit (a triangle the ray hits, or an edge it passes within the tolerance `tolOn`) is closer than twice the least overshoot (a very narrow slot): the new point could not be kept short of it |

`NoExit`, `ImprintFailed`, `ConstructionFailed` and `CutFailed` are defensive: no input is known that produces them (a point inside a closed workpiece has an exit; the imprint, the append and the cut of finite inputs do not fail), and they are never Success.

Every refusal has a witness: `Report.Witness` (text), `WitnessPoint`, and the free edge and the rim vertex of the sheet it is about (`WitnessEdge`, `WitnessVertex`). The run it comes from has it too (`Report.Runs[i].Refusal` and `Witness`); a refusal of the whole sheet, the cut's, is in every run, and one from before the runs are found (the input) has none.

**A curved sheet.** The strip is straight and the refusals do not follow the sheet's curvature. The report says where that matters: `Runs[i].CurvedDelta` is the tilt the curvature behind the rim gives over the depth, and `CurvedExitMayGraze` warns that with it an exit would be grazing. Treat such a cut as uncertain. The curvature is fitted and counts only above the noise, so it is under-read or 0 on coarse noisy sheets; on very rough ones it can read high.

**What it does not guarantee.** That the sheet was meant to go through: that is intent, not geometry, and no rule can decide it (a body with a missing face used as a sheet would be continued into the pocket its caller probably meant; the helper takes the role you state and has no convention for a shell). That a curved sheet continues with its curvature: each rim triangle is continued in its plane.

`Report.U` (and `Runs[i].U`, `URelative` to the smaller part of the cut once a cut exists, `URelativeToWorkpiece`) is a first-order ESTIMATE of how much the cut would differ for a continuation tilted by the sheet's own turning, not a bound; volumes are those of the solid, space that two shells share counts once; on the spike's curved sheets (a cylinder segment, a dome, a tray) the cut differed from the smooth surface by 24 % to 57 % of `U`.

The measure of the sheet's size is the diagonal of its bounding box, which a rotation changes, so a rim close to the limit can be continued in one frame and refused in another; the strip at a corner of a curved rim depends on the frame by rounding (scalings by powers of two and repeated runs give the same sheet bit for bit).

A rib on the wall that the strip cannot go round is refused (`InvertedQuad`) in some frames and cut correctly in others.

What the rules enforce is weaker than "nothing but the band up to the first surface": a pin that stands beyond the first exit on a thin neck that attaches it to the exit wall is cut through (the strip's curve stays one component, and no continuation that ends outside could avoid the neck); the curve rule is topological.

The helper's cut is checked for cleanliness too (`CutNotClean`: a workpiece with touching shells gave a cut with self-intersections), and a gap behind an exit below twice the least overshoot is refused (`GapBelowResolution`).

Cost, one machine (Windows, .NET 10), medians of runs after a warm-up, a planar sheet whose far edge crosses a sphere ([benchmarks/SheetExtensionProbe](../../benchmarks/SheetExtensionProbe/README.md), `results/cost.md`); the cut is the sheet role's Difference of the extended sheet, run as the last check.

The diagnosis and the construction are linear in the sheet and dominated by the workpiece's box tree and exact winding cache plus the per-rim-edge queries; at 80,000 sheet triangles the diagnosis is a fifth of the cut. (A quadratic check of the sheet's edges, found in review, made it 3.3 s at 80,000 triangles before it was fixed.) The small rows are dominated by fixed costs and vary by a factor of two between runs:

| workpiece / sheet triangles | diagnosis ms | construct ms | verify ms | imprint (curve rule) ms | cut ms |
|---|---|---|---|---|---|
| 2,028 / 288 | 6.7 | 6.3 | 0.7 | 3.9 | 32.6 |
| 10,092 / 1,152 | 16.2 | 15.7 | 2.2 | 16.1 | 103.4 |
| 41,772 / 4,608 | 34.5 | 34.6 | 4.5 | 21.3 | 169.9 |
| 49,152 / 20,000 | 39.4 | 33.2 | 11.3 | 20.2 | 206.0 |
| 49,152 / 80,000 | 61.0 | 62.8 | 35.2 | 20.6 | 304.3 |

### A Short Sheet in the Pipeline (`SheetExtension`)

`SolidBooleanPipeline.SheetExtension` (experimental, as [the helper](#a-sheet-that-ends-short-of-the-surface); opt-in, default `Off`: the run is the run without the option, bit for bit, and nothing extra is computed) lets the pipeline call `MeshSheetExtension` for a sheet that the sheet role refused with `RimInsideWorkpiece`, and cut again. The helper's limit (5 % of the sheet's bounding box diagonal) and all its refusals apply.

| `SheetExtension` | Which sheets |
|---|---|
| `Off` | none (the default) |
| `StatedSheets` | only a sheet the caller stated in `InputRoles` (the caller's word that the tool is a cutting surface) |

- **Stated sheets only:** an open tool that the pipeline routes to the sheet role by itself is never extended. It may be a closed body that lost a face near the surface, which shape cannot tell from a sheet, and cutting it as a sheet would give a wrong result with `Success`. To have a short sheet extended, state it in `InputRoles`.
- **The order of a run:** the direct sheet cut; then the grid retry (`AutomaticSteps`: it answers a rim that is meant to lie in a face, exactly, with no convention); then the extension, on the inputs as given (not the snapped copies of the grid retry). A routed tool goes from the grid retry to the fallback to solids.

  A flush rim is therefore cured by the grid and never extended. When `InputRepair = ThickenOpenSheet` is set, unstated open Difference tools bypass the sheet route altogether (explicit `InputRole.Sheet` tools still use the sheet route and `StatedSheets`).
- **Several sheets:** the sheet role names one refused sheet. Only that sheet is continued, then the cut is tried again; each sheet at most once per `Compute` (n short sheets: at most n + 1 cuts). A sheet that cuts is not touched.

  The strip is checked by the helper against the other tools of the Difference (a solid or a sheet that is fine); another short sheet is left out of that check and is checked when it is extended in its turn, with the first strip among its tools.

  After the run with all extended sheets has cut, every strip is checked once more, exactly, against all the other tools (a sheet in full, with its own strip): a strip that meets one refuses the whole extension, so that the decision does not depend on the order of the inputs (the check runs whenever a sheet was extended, with one extended sheet too, and on the meshes as the run's boolean gets them from the inputs: snapped, with `InputGrid`; the thin inside-out components that the run drops from closed inputs are not seen).
- **A refusal changes nothing:** if the helper refuses (a rim deeper than the limit, a strip that meets another tool, `CutNotClean`, `GapBelowResolution`, any status of `ExtensionStatus`), or the run with the extended sheet fails, the run goes on exactly as without the option, the hole-fill fallback of `InputRepair` included. The route step `SheetExtension` and `Report.SheetExtensions` say what the helper answered.
- **Measured on the inputs as given:** `MinThickness` and the thin-input checks see the sheet without the strip. `UncutSide` is passed to the helper's cut and to the run. The helper's `VerifyWithSheetRole` stays on.
- **The report:** `Report.Route` gets a step `SheetExtension` (`Reason`: which sheet, stated or routed, and that the sheet role refused it; `Change`: the strip that was added, its depth and added area, or the helper's refusal and that the run goes on without it).

  `Report.SheetExtensions` lists one `SolidBooleanSheetExtension` per try, also a refused one: `Input`, `Stated`, the helper's `Status` and `Reason`, `Applied` (the strip was added and a run got the extended sheet), `InResult` (the run that is the result used it), the sheet's `Diagonal` and the `Depth` of its rim inside the workpiece (absolute and `DepthRelative` to the diagonal), `AddedTriangles` and `AddedArea` (the strip's area inside the workpiece: the surface that the cut has and the caller's sheet did not).

  `Report.SheetExtensionMilliseconds` is the time of the helper. `ResultKind` is not changed by the extension except through the result.
- **`NoInventedSurface`:** the extended sheet is a reference surface of the check, so the strip is not invented surface of a repair; the `Verification` step says so and gives the added area. A result that is on the strip is on a surface the caller did not give: `AddedArea` is the number to look at.
- **Frame dependence:** the depth limit is a share of the sheet's bounding box diagonal, which a rotation changes.

  A rim between about 3 % and 9 % of the diagonal (the limit of 5 % against a diagonal that a rotation changes by up to a factor sqrt(3)) can be continued in one orientation of the inputs and refused in another: the same absolute depth is a smaller share of the larger diagonal of a rotated flat sheet (measured: a rim at 5.5 % is refused in the frame of the axes and continued in a rotated one), and a sheet whose rotated box is smaller (a tilted, bent or curved one) goes the other way.

  A caller must not promise the same answer for a rotated input near the limit; far from it (below about 3 %, or above about 9 %) the outcome is the same in every frame. Scalings by powers of two give the same result bit for bit, translations and other scalings the same outcome and the same volume within the rounding of the frame.

  Where the sheet is continued, the cut is the continuation's in every frame; no wrong cut was seen in any.
- **What a failed run does:** a run with an extended sheet that the boolean refuses, or that ends in `RoundingNotClean` (there is no grid retry on extended inputs), is dropped and the run goes on as without the option. A result that was cut with an extended sheet and that `Verification` then refuses stays that refusal (`VerificationFailed`): there is no fallback after a result.
- **Cost:** none without a refused sheet, none for a run that cuts directly or on the grid. A refused sheet costs the helper's diagnosis, construction and own cut, plus one more run of the pipeline (`ConfigureBoolean` runs once more for it). A refused extension costs the helper and nothing more. Another short sheet is probed once per Compute (a diagnosis of the sheet as given, cached) before the first extension; with two or more extended sheets the strips are checked against the tools once more (exact triangle intersection, an AABB tree per tool).

```csharp
var pipeline = new SolidBooleanPipeline(new[] { workpiece, sheet }, ExactMeshBoolean.Operations.Difference) {
    InputRoles = new List<ExactMeshBoolean.InputRole> { ExactMeshBoolean.InputRole.Solid, ExactMeshBoolean.InputRole.Sheet },
    SheetExtension = SolidBooleanPipeline.SheetExtensionModes.StatedSheets
};
bool ok = pipeline.Compute();
foreach (SolidBooleanSheetExtension e in pipeline.Report.SheetExtensions)
    Console.WriteLine($"input {e.Input}: {e.Status}, depth {e.DepthRelative:P2} of the diagonal, added {e.AddedArea} of area, in result {e.InResult}");
```

### Extruded Cut With an Open Sheet (Recipe)

The role `Sheet` needs a sheet that crosses the workpiece fully and refuses one that ends inside it (`RimInsideWorkpiece`). Where the cut is meant along a direction (a step, a slot, a pocket under the sheet), sweep the sheet to a closed tool and subtract that: [SweptCutExample.cs](../examples/SweptCutExample.cs). There is no class for it; the recipe is `MeshExtrudeMesh` and the closed `ExactMeshBoolean`:

1. State the direction `d`: where the removed material is, seen from the sheet (the side its normals point away from).
2. Check that every triangle of the sheet faces away from `d` (`normal · d < 0`); otherwise the swept tool folds over. The example refuses such a sheet. The test is in doubles: a triangle nearly parallel to `d` can pass or fail by rounding.
3. `MeshExtrudeMesh` on a copy of the sheet, with `ExtrudedPositionF = p + length * d` and `IsPositiveOffset = false`; `length` longer than the common box of both meshes is along `d`.
4. `ExactMeshBoolean` Difference with `AllowOpenMeshes = false` (the default, stated in the example), so a tool that did not close is refused (`OpenInput`), not guessed.

What it removes is everything under the sheet along `d`, exactly for the tool as built (its far vertices are rounded doubles, so the walls are parallel to `d` up to rounding):

| sheet (cube `[0,4]^3`, `d` down) | result |
|---|---|
| crosses fully at z = 2 | the upper half (32), as with the role `Sheet` |
| ends inside (x up to 2) | a step (48) |
| has a hole inside the cube | the pillar under the hole stays (40) |
| wholly inside (a disc) | a blind pocket from the bottom (56) |

Limits: the facing test is necessary, not sufficient. Parts of the sheet that lie above each other along `d` pass it, and the result is then the Difference with the union of their swept prisms; `SelfIntersectingPairs > 0` of the boolean shows it. A sheet that folds back along `d` (a bucket) is refused; use the role `Sheet` for it. Background and measurements: [OPEN_CUTTING_SURFACE_2026-11.md][o2], candidate D.

## Swept Volumes (`ExactMeshSweptVolume`)

With waypoints, `ExactMeshSweptVolume` computes the exact polyhedral translational swept volume of a closed, outward-oriented tool mesh along a piecewise-linear polyline (`M ⊕ polyline`). It builds the boundary cycle directly from the tool's front triangles and the walls on their contour, then resolves it with `ExactMeshBoolean` (`w > 0`). Example: [SweptVolumeExample.cs](../examples/SweptVolumeExample.cs). Design and proof: [SWEPT_VOLUME.md](../internal/design/SWEPT_VOLUME.md).

- **Self-intersections and internal voids:** Arbitrary overlapping passes, reversals, and closed loops resolve in the exact winding arrangement without grid aliasing, preserving both through-holes and internal cavities of hollow tools. Self-overlapping positive tools (`w >= 2`) are resolved once via `ExactMeshBoolean` before sweeping.
- **Direct unrounded subtraction:** Call `BuildExactSweepCycle(out status, out error)` (or `ToExactMesh(out status, out error)`) to obtain the closed world-space 2-cycle and subtract it directly from a workpiece or chunk in a single `ExactMeshBoolean` (or `ExactMesh`) with one final rounding.
- **Options:** `SafeRounding` and `SimplifyFlatRegions` default to `true`; `BatchSegments` (default `16`, `0` = single arrangement) selects the chunked balanced merge tree; `TrackSegmentGroups` tags output triangles by start pose (`0`) or segment (`k + 1`); `MaxPieces` bounds the arrangement; `RepairRetryOrders` (`0..3`) retries rounding repair edit orders; `Cancellation` stops cooperatively between stages.

### A tool that turns (`Poses`, experimental)

Give a list of positions (`Frame3d`) instead of waypoints. Between two of them the tool turns about one axis and moves along it, at constant speed. The result covers the whole way and is larger by at most `Tolerance` (default 0.01) times the diagonal of the tool's bounding box, plus the rounding drift. Its success rate on a random sample of real tools is not known yet. How it works: [SWEPT_VOLUME_ALGORITHM.md](../algorithms/SWEPT_VOLUME_ALGORITHM.md).

```csharp
var poses = new List<Frame3d>();
for (int i = 0; i <= 3; ++i)       // a full turn about the z axis
    poses.Add(new Frame3d(Vector3d.Zero, new Quaterniond(Vector3d.AxisZ, 120 * i)));
var sweep = new ExactMeshSweptVolume(tool, poses);
if (sweep.Compute())
    Use(sweep.Result, sweep.MaxExcess);
```

- **Poses:** a pose maps a point `v` of the tool to `pose.FromFrameP(v)`. The turn goes the short way, so a half turn between two poses is refused; give a pose in between. A curved path is as good as the poses you give.
- **Which side the result errs on:** `MaxExcess` bounds how far it reaches beyond the true sweep. `MaxRoundingDrift` bounds how far rounding can have moved the surface, and so how far a part of the true sweep can stick out. Compare a clearance with `MaxExcess`, not with `Tolerance`. Subtracting the result removes too much rather than too little.
- **Poses that all have the same rotation** give the exact sweep of above; `MaxExcess` is then the rounding drift alone, as for waypoints.
- **The drift is a worst case:** it adds up the largest moves of all unions, so it grows with the length of the way, and on a way of hundreds of tool sizes it can reach the size of the tolerance. The real error is usually far smaller.
- **Time:** the work grows with the triangles of the tool, the way, and the inverse of the tolerance. For a quarter turn, tools below 6,000 triangles take up to about 15 s, those up to 20,000 mostly 10 to 25 s (one with many small parts 35 to 104 s), and one of 36,000 took one to two minutes. Use `Progress` and `Cancellation`, a tool with fewer triangles, or a larger tolerance. A sweep of more than 200,000 pieces is refused at once (`BudgetExceeded`).
- **Check `Contacts`:** above 0, the result touches itself in a corner or an edge. The status is still `Success`, and `RoundingClean` is true.
- **Not available with turning poses:** `BuildExactSweepCycle`, `ToExactMesh` and `TrackSegmentGroups` (refused); `BatchSegments` has no effect.

## Exact Surface Imprinting (`ExactMeshImprint`)

- **Namespace & class:** `g3.ExactMeshImprint`
- **Input / mutability:** Read-only target and cutter; writes split target into `Result` while preserving target vertex IDs, orientation, and topology.
- **Guarantees & limits:** Computes exact intersection curves (including contact and coplanar overlaps) without classifying or deleting triangles. Rounds new vertices with `SafeRounding` (target vertices fixed, curve edges locked, verified by `RoundingClean`). Handles open targets and cutters; does not repair pre-existing self-intersections in the target.
- **Example:** [SolidBooleanPipelineExample.cs](../examples/SolidBooleanPipelineExample.cs)
- **Further reading:** [EXACT_IMPRINT.md](../internal/design/EXACT_IMPRINT.md)

Key outputs: `Result`, `SourceTriangle` (maps output triangles back to input target triangles), and `CurveEdges` (with optional `LabelCurves` numbering each curve).

A degenerate triangle of the target that is in `Result` as it was is not counted against the rounding: `RoundingClean` stays true and `StrictRounding` accepts the result, with `Counts["rounding_given_degenerate"]` such triangles (`Rounding.IsClean` still counts them). Where the cut leaves a crack at such a triangle (`HasCracks`), nothing is excused. Without a cutter, or with a target that has no triangles, nothing is rounded: `RoundingClean` is false, and `ResultExactVertices` and `Counts["target_self_intersections"]` are filled as asked.

<!-- Removed documents, at an earlier commit -->
[o2]: https://github.com/HarmenGrosseDeters/geometry3Sharp/blob/f30fc4b172493fbbe0a9ee4e6cbbd556a96aa0eb/docs/research/OPEN_CUTTING_SURFACE_2026-11.md
