# mesh_ops/MeshSheetExtension.cs, reader A

Lines read: 1-1481 (all). Also: guide `docs/guides/booleans-and-imprint.md` 125-200, `docs/design/SHEET_EXTENSION.md`, the caller `SolidBooleanPipeline.Route.cs` 340-390, `IntrRay3Triangle3.cs`. `DMeshAABBTree3`, `ExactMeshImprint` and `ExactMeshBoolean` were trusted, not read.

## Methods and outputs
- `Compute()`: Result, Status, Error ok; Report: see red 1, 2, 4, 5, 6.
- `Diagnose()`: Status, Result null, Diagnosed ok; depths: red 3; U: red 4 and 6.
- Report: Diagonal, RimLength, ChosenEdges, InsideLength(+Relative, ShareOfRim), NewVertices, NewTriangles, SubdivisionPoints, Extended, Candidate, Cut, CurveCount ok. MaxDepth(Relative): red 1, 3. SmallerPart, URelative, URelativeToWorkpiece: red 5. U: red 4, 6. Witness, WitnessEdge, WitnessVertex, WitnessPoint ok (by reading).
- Run: Edges, EdgeIds, Length, InsideLength, StripAreaInside, CurveComponents ok. MaxDepth, MeanDepth, DepthAboveLimit, NoExitWithinLimit: red 3. Refusal: red 2. MaxDelta: red 6. U: red 4, 6.

## Suspicions
Written before testing:
1. DepthAboveLimit found while subdividing (quiet) leaves Report.MaxDepth at 0.
2. Report.Runs[i].Refusal is set only for CurveRule and CoplanarContact.
3. The first hit of a ray is taken as the first exit: depth too small.
4. U is 0 where alpha <= delta.
5. SmallerPart uses the raw signed volume of the workpiece (overlapping shells, inside-out workpiece).
6. InsideLength, MeanDepth, StripAreaInside against a hand calculation, also at size 1e-6 and at offset 1e6.
7. Attributes and ids of the strip on a non-compact sheet.
8. MaxDepth is 0 after GrazingExit / InvertedQuad.
9. A strip wholly inside a solid other tool is not seen as MeetsOtherTool.
10. One rim edge through two arms of the workpiece is refused by the curve rule.
11. A bowtie vertex outside the workpiece is refused.
12. Missed hits for rays through mesh edges (NoExit).

Added after the first probe run:
13. KappaAt sees only the neighbours of the rim triangle: on a quad grid never the bend towards the rim.
14. MinAlpha after Compute() differs from Diagnose().
15. A rim vertex exactly on a side face of the workpiece makes Compute() refuse.

## Red tests

### 1. DepthAboveLimit_ReportsTheDepth_WhenBothEndsOfTheRimEdgeAreOutside
- Method: `Compute()`, `Ray` line 767 (`if (!quiet)`), called by `Refine`. Library caller: `SolidBooleanPipeline` (SheetExtension), which copies it to `Report.SheetExtensions[i].Depth`.
- Input: cube [0,10]^3, sheet of 2 triangles x -2..8, y -2..12, z 5.
- Exact: the rim point (8, 5, 5) has the direction +x and is 2 from the face x = 10, so the largest depth is at least 2 (11.6 % of the diagonal).
- Returned: Status DepthAboveLimit, MaxDepth 0, MaxDepthRelative 0. The pipeline reports Depth 0 too (run).
- Promise: line 180 "Report.MaxDepth(Relative) and the witness give the depth"; `SolidBooleanPipeline.cs` 177-178, Depth is "Also set for a refusal".
- The witness text has the depth (2.01). GrazingExit also leaves MaxDepth 0 (seen in a probe); InvertedQuad and OuterEdgeInside should too (by reading: RunStats comes later).

### 2. ARefusedRun_CarriesTheRefusingStatus
- Method: `Compute()`, `Fail` line 410 ff.: writes the report, never the run. Only lines 1161 and 1186 set Refusal. No library code reads it.
- Input: as 1. Exact: one run, refused with DepthAboveLimit.
- Returned: `Runs[0].Refusal` = Success, `Runs[0].Witness` empty, `Runs[0].DepthAboveLimit` false.
- Promise: line 61 "the status that refused this run, or Success"; guide line 150: every refusal has "the run (`Report.Runs[i].Refusal`)".
- Same by reading: GrazingExit, GapBelowResolution, NewPointNotOutside and OuterEdgeInside in `Refine`, and InvertedQuad.

### 3. Diagnose_DepthIsTheDistanceToTheFirstExit_NotToTheFirstTouchedTriangle
- Method: `Diagnose()`, `RayCore` line 626: group 0 of the hits is the exit; nobody checks that the ray leaves the solid there.
- Library caller: the pipeline calls Diagnose() only for ChosenEdges, which is right. Users: the diagnosis itself and `SheetExtensionExample`.
- Input a: cube with a V-groove from the top down to the line x = 9, z = 5; sheet z = 5 ending at x = 8.9. The ray touches the groove's bottom line and stays in the material up to x = 10. Exact depth 1.1; returned 0.1.
- Input b: workpiece of two overlapping boxes, x 0..6 and 4..10; sheet ending at x = 3.9. The first hit at x = 4 is the entry of the second box. Exact depth 6.1; returned 0.1.
- In both NoExitWithinLimit is false where it must be true (limit 0.88 and 0.77). So a rim 61 times deeper is called shallow.
- Promise: line 29 "the distance to the first exit of the ray of a rim point"; line 41 "the ray of some rim point has no exit within the limit". That MaxDepth is a lower bound (sampling) does not cover MeanDepth or the flag.
- Compute() on the same inputs refuses (NewPointNotOutside): no wrong sheet.

### 4. U_IsNotZero_WhereTheExitAngleIsBelowTheTilt
- Method: `Diagnose()`, `UnitU` line 1368-1371 returns 0 for alpha <= delta. Compute() refuses such an exit before.
- Input: prism whose top falls by 1/32 (1.79 degrees), sheet z = 5 ending 0.1 before the exit at x = 10, y range 0..10.
- Expected: a continuation tilted by only alpha / 2, less than delta, already cuts off the wedge 0.5 g^2 sin(alpha) x 10 = 1.56e-3 (triangle by hand), so U is at least that. Slope 0.052 gives 0.066.
- Returned: U = 0, URelativeToWorkpiece = 0.
- Promise: line 52 "how much the cut would change if the true continuation differed". GrazingExit is true, so the caller has a warning; the number says "no uncertainty" where it is largest.

### 5. SmallerPart_IsTheSmallerPartOfTheSolid_WhenTheWorkpieceHasOverlappingShells
- Method: `Compute()`, `Cut` line 1404 and `FinishRuns` line 1353: the workpiece's volume is the signed sum of its triangles, which counts an overlap twice; the cut's volume does not.
- Input: the two boxes of 3b, sheet z = 3 with the rim at x = 9.9.
- Exact by hand: 6 x 10 x 3 + 4 x 8 x 2 = 244 below, 612 above, solid 856. Returned: SmallerPart 372 (984 - 612), 52 % too large, Status Success.
- Consequence: URelative is too small by the same factor, URelativeToWorkpiece by 984 / 856, and `MaxUOverSmallerPart` lets a cut pass: with the limit U / 300 Compute() is Success (run) where U / 244 is above the limit.
- Promise: line 86 "after a cut the smaller part of it". Overlapping shells are valid input of the boolean (`ExactMeshBoolean.cs` line 60).

### 6. Delta_OfASheetCurvedTowardsItsRim_IsItsTurningTimesTheDepth
- Method: `KappaAt` line 544: only the neighbours of the triangle at the rim edge. In a grid of quads these are the partner in the same flat quad and the next quad along the rim. The bend to the row behind is on the partner's edge and is never seen, so kappa is 0. A grid with a centre vertex per quad gives the same (run).
- Input: cylinder sheet, radius 5, steps of 0.1 rad, 10 x 28 quads, ending 0.6 before the face of a box.
- Expected: turning per length 1 / R = 0.2, depth 0.60, delta 0.120. Returned: MaxDelta 0.05 (the flat sheet's value), Status Success.
- Consequence: by the class's formula U is 0.0905 instead of about 0.22 (2.4 times too small), and the grazing limit is 0.07 rad too low.
- Promise: line 231 "a curved sheet gets more (its turning per unit length times the depth)"; design lines 118-120 "the sheet's turning per unit length over its last rows of triangles at the rim".
- `benchmarks/SheetExtensionProbe/README.md` line 53 describes kappa as built (neighbours of the rim triangle), without the consequence.

Siblings: no other class with these helpers was searched for beyond `SolidBooleanPipeline`.

## Dropped
- 5, inside-out workpiece: Compute() refuses it (CutNotClean, "empty"), no wrong number returned.
- 6: 300 seeded boxes, sizes 1, 1e-7 and offset 1e6: InsideLength, MeanDepth, MaxDepth, SmallerPart, strip area all right.
- 7: normals, colours, UVs, groups right on a sheet with a removed triangle.
- 8: same cause as 1, merged.
- 9: documented as triangle intersection tests (line 122); by reading.
- 10: refusal documented (one curve per run); by reading.
- 11: refusal documented (line 143); by reading.
- 12: the hit test is exact and closed on edges (`IntrRay3Triangle3` class comment); by reading.
- 14: the comment of RunStats says the angle is that of the strip's polyline points.
- 15: refused with OuterEdgeInside when a rim vertex lies on a side face (grid line at y = 0): a loud, documented status, but a common input. Worth a look by the owner.

## Extreme numbers
- none
