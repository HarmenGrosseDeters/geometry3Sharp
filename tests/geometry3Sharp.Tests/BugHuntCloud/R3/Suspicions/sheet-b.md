# Reader B: mesh_ops/MeshSheetExtension.cs

## Suspicions (written before any test)

- S1 A refusal raised at a point of subdivision (`quiet` in `Refine`) skips `Rep.MaxDepth`: a chord whose middle is too deep gives DepthAboveLimit with `Report.MaxDepth == 0`, `MaxDepthRelative == 0`.
- S2 `Runs[i].Refusal` is set for CoplanarContact and CurveRule only, `Runs[i].Witness` never in Compute(): other refusals of a run (InvertedQuad, OuterEdgeInside, DepthAboveLimit at a subdivision, ...) leave the run at Success.
- S3 The depth limit is checked at rim vertices and points of subdivision only: a rim that is deeper than MaxExtension between two vertices is accepted, while Report.MaxDepthRelative > MaxExtension and Diagnose() says NoExitWithinLimit.
- S4 `RayCore` takes the first hit as the exit without asking whether the ray leaves the workpiece: overlapping shells of one workpiece (inner surface) and a reflex edge touched by the ray give a too small depth in Diagnose(), silently.
- S5 Inside-out workpiece (negative volume): `SmallerPart = min(vk, vw - vk)` with vw < 0.
- S6 Workpiece with overlapping shells: Volume(W) counts the overlap twice, so SmallerPart, URelative and the limit on U are off.
- S7 `RayGroups` fallback `d . (centroid - o)` where IntrRay3Triangle3 misses a triangle the tree reports.
- S8 U is 0 where alpha <= delta (UnitU).
- S9 OtherTools: SmallerPart counts what the other tools remove.
- S10 One rim edge through both legs of a U is one run with two curves.
- S11 A sheet flush with the workpiece's sides and short at one side: OuterEdgeInside.
- S12 Non-compact sheet, colours, groups, reversed sheet, second call: ids, attributes, areas, U, mean depth.

## Lines read

`mesh_ops/MeshSheetExtension.cs` 1-1481 (all). Callers: `SolidBooleanPipeline.Route.cs` (ExtendSheet), `tools/g3cli/SolidBooleanCommand.cs`. Guide: `docs/guides/booleans-and-imprint.md` 128-195; `docs/design/SHEET_EXTENSION.md` (first part, to "Under automatic use"). Helpers: IntrRay3Triangle3, FindAllHitTriangles, IsWindingClosed, GetVertexAll / AppendVertex, SelfIntersectionPairs. "Tested" below: seen in the exploratory runs or pinned by an existing test of the library whose name says so; the rest was checked by reading.

## Methods and outputs

- [x] Compute() return value, Status, Error, Result (null after a refusal): kept, except the depth limit (F3)
- [x] Diagnose() return value, Result null, Diagnosed: kept
- [x] UBeyondLimit: kept; Volume: counts overlaps of shells by their multiplicity (F5)
- [ ] Report.MaxDepth, MaxDepthRelative: 0 after DepthAboveLimit at a point of subdivision (F1); too small in Diagnose() where the first hit is no exit (F4)
- [ ] Runs[].Refusal, Witness: F2
- [ ] Runs[].MaxDepth, MeanDepth, NoExitWithinLimit, DepthAboveLimit: F3, F4; NoExit (defensive), GrazingExit: kept in Diagnose()
- [ ] Report.SmallerPart, URelative, URelativeToWorkpiece, Runs[].URelative, Runs[].URelativeToWorkpiece: F5
- [x] U, Runs[].U: formula of the comment
- [x] Diagonal, RimLength, ChosenEdges, InsideLength, InsideLengthRelative, InsideLengthShareOfRim, Runs[].Id, Edges, EdgeIds, Length, InsideLength(Relative)
- [x] NewVertices, NewTriangles, SubdivisionPoints, Extended, Candidate, Cut, CutStatus, SheetReason
- [x] StripAreaInside (2.5 = 10 x 0.25 on the cube), CurveComponents, CurveIds, CurveCount, CurveIdCount, MinAlpha, MaxDelta (of the polyline points after Compute(), as the comment says)
- [x] WitnessPoint, WitnessEdge, WitnessVertex, HasWitnessPoint, the times
- [x] Groups, normals, colours, uv, original ids, freed ids

## Red tests

### F1 DepthAboveLimitOfARimEdgeWithBothEndsOutside_ReportsTheDepth
- Method: Compute() -> Refine -> Ray with `quiet` (line 767: `if (!quiet) Rep.MaxDepth = ...`); the later `Fail(pendRefusal, ...)` does not catch up. Called by SolidBooleanPipeline.ExtendSheet, which copies it to `SolidBooleanSheetExtension.Depth` / `DepthRelative`, and by g3cli sheet_extend.
- Input: bar [0,1] x [0,10] x [0,1], sheet z = 0.5 whose far edge y = 3.5 runs from x = -4 to 4 as one edge.
- Exact: the rays run along +y from y = 3.5 to the face y = 10: 6.5; diagonal sqrt(16^2 + 11.5^2) = 19.704, share 0.3299.
- Returned: Status DepthAboveLimit, MaxDepth 0, MaxDepthRelative 0 (the witness text has 6.5). Error 100 %.
- Promise: MeshSheetExtension.cs:180 "the first exit is farther than MaxExtension times the sheet's diagonal: Report.MaxDepth(Relative) and the witness give the depth"; guide booleans-and-imprint.md:143 "(`Report.MaxDepthRelative` and the witness give the depth)".
- Siblings: the run's MaxDepth and DepthAboveLimit stay 0 / false in the same case.

### F2 ARefusedRun_CarriesItsRefusalAndItsWitness
- Method: Compute(); only CoplanarContact and CurveRule set `runs[r].Refusal`; no path of Compute() sets `runs[r].Witness`. Serialized by g3cli (`refusal`, `witness`).
- Input: cube [0,10]^3, sheet z = 5 ending at x = 9.9 with a notch 0.2 wide (the library's own InvertedQuad case). One run.
- Exact: Status InvertedQuad about a rim edge of run 0, so Refusal InvertedQuad and a text.
- Returned: Refusal Success, Witness "". Silent: a loop over the runs finds no refused run.
- Promise: MeshSheetExtension.cs:61 "the status that refused this run, or Success"; :63 "in words: why this run is refused"; guide :150 "Every refusal has a witness: ... and the run (`Report.Runs[i].Refusal`)".
- Siblings: OuterEdgeInside, DepthAboveLimit / GrazingExit / GapBelowResolution / NewPointNotOutside at a point of subdivision, ConstructionFailed, ImprintFailed, MeetsSheet, MeetsItself, MeetsOtherTool (read, not each tested). After a refusal in Prepare there are no runs at all.

### F3 ARimDeeperThanTheLimitBetweenItsVertices_IsRefused
- Method: Compute(); the limit is tested in `Ray` for rim vertices and points of subdivision only; RunStats / SampleRuns(diagnosis: false) then measures the larger depth and does not compare it. Used by SolidBooleanPipeline.SheetExtension.
- Input: a block [0,10]^2 with a flat ridge (top z = 10 at the sides, 10.125 at x = 5), sheet y = 5 with its top rim at z = 9.275, rim vertices at x = 1 and 9.
- Exact: depth under the ridge 10.125 - 9.275 = 0.85; limit 0.05 x sqrt(12^2 + 10.275^2) = 0.78988; ratio 1.076.
- Returned: true, Success, Extended, with Report.MaxDepthRelative = 0.0530 > MaxExtension = 0.05 and Runs[0].DepthAboveLimit false. By the code, the excess is bounded by about the overshoot cap (1 % of the diagonal), so the damage is small at the default limit; with a small MaxExtension (say 0.001) a rim about ten times the limit could pass (derived, not run).
- Promise: MeshSheetExtension.cs:225 "the limit of the depth of the rim, as a share of the sheet's diagonal ...; a deeper rim is refused"; :43 "a depth of the run is above the limit". The library's own ThroughCuts test asserts MaxDepth <= 0.05 x Diagonal on success.
- Siblings: the grazing rule is tested at the same points only (read).

### F4 TheDiagnosedDepth_GoesToWhereTheRayLeavesTheWorkpiece
- Method: Diagnose() -> SampleRuns -> RayCore: `groups[0]` (the first surface hit) is taken as the exit; whether the ray is outside behind it is never asked. Called by g3cli sheet_extend_diagnose; the documented example decides on NoExitWithinLimit.
- Inputs: (a) one workpiece of two overlapping boxes [0,10]^3 and [9,14] x [-3,13]^2, sheet z = 5 ending at x = 8.75: the first hit is the inner face x = 9. (b) a simple closed prism with a reflex edge at (5, z = 5), sheet in the plane x + z = 10 ending at x = 4.875: the ray touches the reflex edge and goes on through material.
- Exact: (a) 14 - 8.75 = 5.25 (23 % of the diagonal); (b) (10 - 4.875) sqrt(2) = 7.2478 (47 %). Both above the limit.
- Returned: true, Success, MaxDepth 0.259 and 0.217 (1.1 % and 1.4 %), NoExitWithinLimit false. Factor 20 to 33 too small, silent. (These depths are above the perpendicular 0.25 and 0.177 because the corner rays are slanted.)
- Compute() on the same inputs refuses with NewPointNotOutside instead of DepthAboveLimit: no wrong cut.
- Promise: MeshSheetExtension.cs:29 "the distance to the first exit of the ray of a rim point"; :41 "the ray of some rim point has no exit within the limit (the rim is too deep to be continued)". MaxDepth is documented as a lower bound because it is sampled; the flag NoExitWithinLimit has no such reservation. Overlapping shells are valid input (ExactMeshBoolean.cs:60) and Compute() cuts such workpieces elsewhere.
- Siblings: MeanDepth, U, MinAlpha come from the same exit.

### F5 TheSmallerPart_OfAWorkpieceWithOverlappingShells_IsTheVolumeCutOff
- Method: Cut(): `SmallerPart = min(vk, vw - vk)`, vw = Volume(W), the signed sum over the shells, while vk is the volume of the resolved result. Feeds URelative and the limit MaxUOverSmallerPart; g3cli prints URelative.
- Input: one workpiece of [0,10]^3 and [1,9]^2 x [1,10.5], cut at z = 9.5, lower part kept.
- Exact: union 1000 + 64 x 0.5 = 1032, kept 950 (the test checks the cut's volume), cut off 100 x 0.5 + 64 x 0.5 = 82.
- Returned: true, Success, SmallerPart 658 (1608 - 950). Factor 8 too large, so URelative is 8 times too small and a finite MaxUOverSmallerPart accepts cuts it should refuse.
- Promise: MeshSheetExtension.cs:86 "after a cut the smaller part of it and U relative to that part"; :57 "relative to the smaller of the two parts of the cut".
- Siblings: URelativeToWorkpiece (Report and runs) divides by the same Volume(W), 1608 instead of 1032 (read).

## Dropped suspicions

- S5 inside-out workpiece: Compute() refuses (CutNotClean, "empty"); no wrong number is returned.
- S7 centroid fallback in RayGroups: the tree and IntrRay3Triangle3 make the same exact decision, so it is not reached.
- S8 U = 0 for a grazing ray: the formula has no value there and GrazingExit is set.
- S9 SmallerPart with OtherTools: "the two parts of the cut" can be read as kept and removed of the whole Difference.
- S10 one rim edge through both legs of a U: refused with CurveRule, which is documented.
- S11 sheet flush with the sides: extended, kept volume 500 as it must be.
- S12 non-compact sheet, attributes, reversed sheet, second call: the reversed sheet and Diagnose() followed by Compute() gave right values; the rest is covered by the library's own tests, no difference found by reading.

## Extreme numbers

- InsideIntervals skips a whole rim edge shorter than 64 rounding units of the largest coordinate (tolOn), while the class comment names 16 units for a stretch (read, not run).
