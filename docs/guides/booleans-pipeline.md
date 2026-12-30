# Booleans: the soup-to-solid pipeline

`SolidBooleanPipeline` runs an exact boolean on imperfect inputs, checks the result, repairs the inputs only if it has to, and can reduce the triangle count.

[Back to the boolean tasks](booleans-and-imprint.md).

---

## Soup-to-Solid Pipeline (`SolidBooleanPipeline`)

- **Namespace & classes:** `gs.SolidBooleanPipeline`, `gs.SolidBooleanReport`
- **Input / mutability:** Read-only inputs (repaired on copies if requested); writes new `DMesh3` to `Result`.
- **Guarantees & limits:** Combines exact boolean (`AllowOpenMeshes = false`, `StrictRounding = true`) with a guarded `Reducer` pass (`PreventSelfIntersections = true`, `MinTriangleQuality = 0.02`, optional certified `MaxDeviation`).
- **Example:** [SolidBooleanPipelineExample.cs](../examples/SolidBooleanPipelineExample.cs)
- **Further reading:** [SolidBooleanBenchmark README](../../benchmarks/SolidBooleanBenchmark/README.md), [Tutorial 4 — Booleans, Contouring & Offsets](tutorials/04-booleans-and-offsets.md)

```csharp
using g3;
using gs;

var pipeline = new SolidBooleanPipeline(new[] { soupA, soupB }, ExactMeshBoolean.Operations.Union) {
    TargetFraction = 0.25
};
if (pipeline.Compute()) {
    SolidBooleanReport report = pipeline.Report;   // stage timings, NotCleanReason, StopReason
    switch (report.ResultKind) {
        case SolidBooleanResultKind.Solid:                // non-empty and clean
        case SolidBooleanResultKind.SolidWithContacts:    // the solids touch: valid, with duplicated vertices (report.OnlyContacts)
            DMesh3 solid = pipeline.Result;
            break;
        case SolidBooleanResultKind.SolidNotClean:        // another defect: report.NotCleanReason says which
            break;
        case SolidBooleanResultKind.EmptyExact:           // the exact result is empty: the solids do not overlap (after an InputGrid snap: see InputSnappedVertices)
            break;
        case SolidBooleanResultKind.EmptyAfterRounding:   // they overlap, but too thinly to keep: report.RoundingRemoved lists what was removed
            foreach (var removed in report.RoundingRemoved)
                Console.WriteLine($"removed {removed.Volume} of volume, thickness {removed.Thickness}");
            break;
    }
    if (report.InputsWithWindingOutsideZeroOne.Count > 0)
        Console.WriteLine("an input overlaps itself or is inside out: " + string.Join(", ", report.InputsWithWindingOutsideZeroOne));
} else {
    Console.WriteLine($"{pipeline.Status}: {pipeline.Error}");   // report.ResultKind is None
}
```

Do not read `Compute() && Report.Clean` as "the answer is right": an empty result and a result with contacts are `Success` with `Clean` false, and both can be correct. Read `Report.ResultKind` first. A compiled version of this check: `SolidBooleanPipelineExample.ReadTheResultKind`.

### The Kind of the Result (`Report.ResultKind`)

`SolidBooleanReport.ResultKind` (#1576) says what the last `Compute()` returned, as a fact next to `Status`. It judges nothing: `Status`, `Report.Clean`, `NotCleanReason` and `OnlyContacts` keep their meaning, and the kind is derived from them and from what the run removed.

| `ResultKind` | Meaning |
|---|---|
| `None` | no result: `Compute()` is false (`Status` says why), or it has not run |
| `Solid` | non-empty and clean (`Report.Clean`). A clean result from which the rounding removed some parts stays `Solid`: `Report.RoundingRemoved` (`Rounding.RemovedComponents`) lists them |
| `SolidWithContacts` | non-empty, and the only defects are contacts of the exact solid (`Report.OnlyContacts`; `NotCleanReason` says "self-intersections" at the touching points). That holds for any number of contacts. Above 20,000 meeting triangle pairs crossings are not counted: `SelfIntersectingTriangles` is -1 if there is one, and the result is `SolidNotClean` |
| `SolidNotClean` | non-empty with another defect: `NotCleanReason` says which, and with "self-intersections" `OnlyContacts` is false (a real crossing) |
| `EmptyExact` | empty, and nothing was removed: the exact result is empty (disjoint solids, or two boxes that touch in a plane, whose intersection has no volume). "Exact" means exact for the inputs as fed to the exact stage: with an `InputGrid` snap (or the Grid step) a thin overlap may have been closed by the snap, and the snapped solids only touch; `Report.InputSnappedVertices > 0` is the hint. `NotCleanReason` is "empty" as for any empty mesh |
| `EmptyAfterRounding` | empty, but the exact result had volume (or, for `ThinInputs = TreatAsEmpty`, possibly had volume) and the pipeline removed all of it: the rounding repair removed a component that its coordinates cannot resolve (`RoundingRemoved`: eg a 1e-12 thick overlap at coordinates of 0.5), or `MinThickness` removed it (`RemovedThinSolids`), or a thin input was treated as empty (`ThinInputs`; see below) |

Per route: the kind is read from the result that `Compute()` returns and from the report of that run. The Grid step (a retry that is the result), the fallback of the sheet role and an input repair give the kind of their own final result; a retry that was rejected leaves the first failure (`None`). An empty result of a Difference with a sheet is `EmptyExact` (nothing was removed).

The rounding repair lists every closed component it removed (`RoundingRemoved`); an inside-out residue (`RemovalReasons.InsideOutResidue`, not a solid) does not make an empty result `EmptyAfterRounding`.

With `ThinInputs = TreatAsEmpty` the exact stage never sees an input that is left out, so it cannot tell whether the result would have been empty: an empty result there is `EmptyAfterRounding` (the pipeline removed an input) if the result can shrink without that input (any operand of a Union, the first operand of a Difference, any input of an Intersection).

The exact result may then have been empty too (an Intersection of a thin plate with a disjoint box is `EmptyAfterRounding`). A thin tool of a Difference cannot shrink the result when left out, so the exact result is a subset of the empty one: `EmptyExact`.

### Inputs With a Winding Number Outside {0, 1} (`Report.InputsWithWindingOutsideZeroOne`)

`Report.InputsWithWindingOutsideZeroOne` (#1576) lists the indices, as passed and ascending, of the closed inputs whose winding number is outside {0, 1} on some side of a piece of the exact arrangement: 2 or more where the input overlaps itself (two overlapping copies of a box in one input, a cavity wall given outward: the winding number inside the cavity is 2), -1 where it is inside out.

It is read from the winding numbers that the classification computes anyway, so it costs nothing, and it is empty if none, for an open input or a sheet, if the exact stage did not run, and for pieces that the early-out of an Intersection or a Difference culled (outside the first input, or outside an input of an Intersection).

It is also set for a run that fails after the classification (`InsideOutInput`, a `Verification` refusal, a `Cancelled` after the boolean), where `ResultKind` is `None`; it is empty for a failure of the boolean itself (`RoundingNotClean`, `OpenInput`, `BudgetExceeded`, `Cancelled` during the boolean).

It is computed on the pieces the exact stage classified, with the early-out cull on (a stale winding value of an input could, in theory, flag a well-formed one with 3 or more inputs; no case found, and the results are not affected).

It flags self-overlapping or inside-out inputs, **not wrong results**: the result is the exact result for the inputs as given, in winding number semantics, and a flagged input is one whose meaning may differ from what the caller meant (an outward cavity wall is a union, not a cavity). Two overlapping boxes given on purpose in one input are flagged too.

In the certification spike (research note `PIPELINE_CERTIFICATE_SPIKE_2026-11`, branch `research/pipeline-certificate-spike`) the same signal, measured with the spike's own witness (early-out cull off, before the drop of thin inside-out components), flagged all 20 silently wrong runs of its procedural corpus (a cavity wall given outward, a self-overlapping operand with a cavity given outward) and 31 correct ones, a precision of 39 %.

A part that the pipeline drops before the boolean (eg the plate of #1567, see `DroppedInsideOutComponents`) is not flagged. `Status`, `Clean`, `NotCleanReason` and `OnlyContacts` are not changed by it.

**Hollow spaces filled by copies (`Report.InputsWithFilledHollows`, #1786).** Where a solid is stored more often than the walls of a hollow space in it, eg a box twice and its hollow once, the winding number in the hollow is 2 - 1 = 1 and the result has it filled. A full box and a hollow one in one file are the same triangles, so the file does not say which is meant.

- **What the pipeline does:** the result stays as it is; `InputsWithFilledHollows` names the input and `RepairVolumeNotConfirmed` is set, with or without a repair, where the operation gives another volume with every triangle of these inputs stored once.
- **What to do:** store each solid once if the hollow is meant.
- **Limit:** only exact copies are seen (the same corners in the same orientation). A copy that is moved by a rounding, or has other triangles, still fills the hollow without this mark; `InputsWithWindingOutsideZeroOne` lists it.
- **Cost:** about 2 % for an input without repeated triangles. One that has such a space takes about three times as long, since the operation runs again to compare. If that comparison is refused, the input is named as well.

### Key Options

- **Open tool of a Difference (sheet route, the default):** an open input of a Difference that is not the first and has no entry in `InputRoles` is tried as a sheet first (unless `InputRepair = ThickenOpenSheet`; see the [sheet role](booleans-cutting.md#open-cutting-surface-sheet-role)): the first input is cut along it exactly and nothing is repaired.

  If the sheet role refuses, the run is done again with the inputs as solids, so `InputRepair` decides as before; with `Refuse` that run ends with `OpenInput`, which [`RepairOnRefusal`](#defective-solids-repair-only-on-a-refusal-repaironrefusal) can still answer, else it is the status and `Error` ends with the sheet's refusal. Details: [the route and its report](#the-route-of-an-open-input-reportroute).
- **`InputRepair`** (before the first run): Default `Refuse` fails with `OpenInput` if an input fails `ExactMeshBoolean.IsWindingClosed` and is not used as a sheet; [`RepairOnRefusal`](#defective-solids-repair-only-on-a-refusal-repaironrefusal), on by default, then repairs it exactly and runs once more.

  Opt-in `AutoRepair` repairs small holes on a copy (use only for solids, not open cutting sheets); `AutoRepairThenRobust` adds `MeshRobustRepair` as fallback (`Report.RepairedInputs`).

  Its result is used only if `Apply()` is true: a refused one (false: eg an unclean solidify or wrap such as `self-intersections`, `ThinShellWrap`, `NestingAmbiguous`, `ScaleDisparity` (components far apart compared with their size, a mesh clean but for the degenerate-area diagnostic), a lost part, even if the mesh is closed) is not a clean repair of the input and is not used, the run fails with `OpenInput` and `Error` names the `ResultReason`.

  `Report.RepairedInputs[].ResultReason` is empty for every accepted clean repair (and for `MeshAutoRepair` and `MeshMiteredOffset`).

  A `MeshAutoRepair` copy that self-intersects where the input as given does not (its fill crosses the input, eg the fill of an open sheet's rim) is refused with `OpenInput`, also with `AutoRepairThenRobust` (no fallback to `MeshRobustRepair`); an input that self-intersects as given is used as before.

  Opt-in `ThickenOpenSheet` thickens open components on a copy using `MeshMiteredOffset` (`DoubleSided`, `Report.RepairedInputs[].Method = "MeshMiteredOffset"`) with half-thickness `OpenSheetHalfThickness` (when `0`, `RelativeOpenSheetHalfThickness` times the open part's diagonal; default `0.01`) and `OpenSheetMiterLimit` (default `4.0`), keeping planar faces and sharp creases crisp in Union, Intersection, or Difference while leaving closed inputs, separate closed components inside a mixed open input (a closed body sharing an edge/T-junction with an open fin forms one open edge-connected component and is thickened as a whole), and explicit `InputRole.Sheet` tools untouched.

  Use `ThickenOpenSheet` only for intentional open sheets/shells, not broken solids missing a face: a nearly closed solid with one missing face is thickened into a hollow shell rather than filled (use `AutoRepair` or `AutoRepairThenRobust` to close broken solids).

  Because `ThickenOpenSheet` bypasses the auto sheet route for unstated open Difference tools, the sheet route and its `SheetExtension` do not trigger when `ThickenOpenSheet` is active (explicit `InputRole.Sheet` tools still use the sheet route and `SheetExtension = StatedSheets`).

  Note: `MinThickness` inspects the original unthickened inputs before repair (open sheets have thickness 0), and `VerificationModes.NoInventedSurface` compares against the unthickened inputs (flagging thickened sheet faces as invented surface).
- **A closed input with flipped triangles is not open:** no mode of `InputRepair` touches it, also beside an open input; `Orientation` decides about it (`Refuse`, the default, fails with `InconsistentOrientation`). The same holds for a closed body with flipped triangles beside open parts in one mesh under `ThickenOpenSheet`: the body stays solid, only the open parts are thickened.

  With `ByNesting` the bodies are oriented among themselves first. A hollow body that a thickened sheet of the same mesh crosses is refused with `ByNesting`, with flipped triangles or without; a sheet that lies wholly inside a body of the same mesh is cut out of it as a hollow space.
- **A sheet stored twice the same way round** is open, although it closes when one copy is turned: beside another open input or part, `InputRepair` gets it. `ThickenOpenSheet` refuses it (`OpenInput`), or thickens both copies together, a little wider at the rim, and marks the result with `Report.RepairVolumeNotConfirmed`. Two copies that differ in shape (eg a bent sheet with the other diagonal) enclose a thin solid and are read as one.
- **`ThickenOpenSheet` marks a shell around a hollow space:** where the thickened surface encloses a space (eg a body joined to a plate along an edge, or a body with a crack narrower than the thickness), the input may be meant as a solid. The result then has `Report.RepairVolumeNotConfirmed`, and the step `InputRepair` in `Report.Route` counts the spaces.
- **Hollow spaces under `InputRepair`:** `MeshAutoRepair` keeps a hollow space: its wall stays turned inward where the wall runs against the solid around it in the input as given. A shell that runs the same way as that solid is a second solid (nonzero rule). A space that reaches the outside, eg a drilled hole, counts as in the solid if most of the area of its wall is; one with most of its wall outside is filled without a mark.
- **Unclear hollow spaces:** if the repair kept half of a wall or less, the input does not say what it was. It is filled, counted in `Report.RepairedInputs[].UnclearHollowSpaces`, and the result is marked with `Report.RepairVolumeNotConfirmed`. `MeshRobustRepair`, the second step of `AutoRepairThenRobust`, has its own rules for hollow spaces.
- **Copies that lost the solid:** every closed copy of `MeshAutoRepair` is compared with the input as given by sample points. If more than 1 % of the solid is clearly missing or added, or the copy is still open, the repair runs again with a weld distance of 1e-7 and 1e-6 of the diagonal (cracks).
- **No good copy:** the operation runs with the best copy, because the lost part may lie where it does not look. The result then always has `Report.RepairVolumeNotConfirmed`.
- **The result of every repaired input** is compared with the inputs as given too: a part too small to show in the copy can be all that the operation takes. More than 1 % clearly wrong: `OpenInput` with the reason. Different in an unclear way, or a small part missing: `Report.RepairVolumeNotConfirmed`. If that run fails, `AutoRepairThenRobust` runs again with `MeshRobustRepair` under the same rule. Where that is the only closed copy, a clearly wrong result is refused only if a part is missing, else marked: it is a new surface, which may differ by more.
- **The volume the rounding moved (`Report.RoundingVolumeBefore`, `RoundingVolumeAfter`):** the signed volume of the boolean's result before and after its rounding repair (`MeshRoundingRepair.VolumeBefore`, `VolumeAfter`, also on `ExactMeshBoolean.Rounding`). Equal when the repair changed nothing; both 0 when no rounding repair ran.

  The repair bounds the distance the surface moves, not the volume: on a thin solid the difference can be of the order of 1 % while the run is a clean success, see [ROUNDING_THIN_VOLUME_2026-11.md][o7]. Compare the difference with the volume that matters to you (the result's, or the thin part's).
- **Verification of the result (`Verification`, opt-in):** `NoInventedSurface` refuses a result with surface that lies on none of the inputs as passed (a repair made it up), `RoundingVolume` refuses a rounding that moved the volume of a thin result; status `VerificationFailed`. Off by default, and then it costs nothing. See [Verification](#verification-of-the-result-verification).
- **Reduction targets:** Set one of `TargetTriangleCount`, `TargetFraction`, `MinEdgeLength`, or `MaxQuadricError`. `Report.StopReason` and `StopDetail` explain why reduction stopped if the target was not reached.
- **Contact-line pairing (`PairContactsMode`):** Touching solids limit reduction along contact lines. Opt-in `PairContactsMode = PairContactsModes.On` collapses twin edges along contact lines together (`Reducer.PairCoincidentVertices`) while preserving all guards (`Report.PairedCollapses`; cannot combine with `MaxDeviationTwoSided`). `PairContactsModes.Auto` retries with pairing only when the first pass leaves contacts and is not clean (`Report.PairPassRan`, `PairPassKept`).
- **Self-contacts of one solid (`SeparateSelfContacts`, opt-in, a length; default 0 = off, the result is then bit for bit the one without it):** where one solid of the result touches itself at coincident vertices (two or more vertices of one solid at one position; a solid is an outer shell with the cavities inside it, so a cavity that touches its outer shell or another cavity counts; eg a difference whose tools touch each other at an edge or corner inside the body), every vertex there moves back into its own fan of triangles by up to the distance (at most a quarter of its shortest edge; a move at or below 16 ulp of its largest coordinate is skipped).

  The result is still a closed, manifold mesh, but a boundary representation that merges coincident vertices (a mesh-to-solid conversion of a CAD system) no longer sees a non-manifold vertex there.

  A move is put back if a triangle of the vertex then crosses another beyond what they share (exact), is degenerate (exact) or turns over (floating point), repeated until a check finds nothing; a vertex put back stays put back, so a contact can be left (`Report.SelfContactsLeft`).

  A contact of another solid at the same position is separated as well (this solid moves away from it); contacts elsewhere between different solids are not touched. `Verification` does not see the moves (they are bounded by the distance). Only contacts at coincident vertices are found (a vertex on an edge or face of the same solid is not).

  The volume changes by about the distance times the area around the moved vertices. The final check is made again if a vertex moved: a result whose self-contacts are all separated and that is otherwise clean is `Solid`, one with contacts left stays `SolidWithContacts`.

  If the check made again after the moves is worse than before (`Solid` > `SolidWithContacts` > `SolidNotClean`, eg a triangle that a move shrank below the tolerance of `NotCleanReason`), all moves are put back and the result is the one without the option (`Report.SelfContactMovesRevertedAsWorse`).

  Report: `SelfContactsFound`, `SelfContactsLeft`, `SelfContactVerticesMoved`, `SelfContactMaxMove`, `SelfContactVerticesSkipped`, `SelfContactMovesUndoneCrossing`, `SelfContactMovesUndoneFlipped`. Negative or not finite: `InvalidInput`.
- **Batched dense union (`BatchUnion`, opt-in; default `BatchUnionModes.Off`):** for a closed `Union` of many heavily overlapping bodies, single-arrangement classification grows superlinearly while a batched tree discards interior surfaces at every level ([Union of many overlapping bodies](booleans-options.md#union-of-many-overlapping-bodies-one-call-or-a-tree)).

  With `Off` (default) the run is bit-identical to single-pass and computes no predictor.

  With `Auto`, inputs with fewer than 24 non-empty bodies stay single-pass; for 24 or more, the pipeline computes the mean pairwise overlap degree using a deterministic Sweep-and-Prune broad phase followed by Bounding Sphere ∧ PCA-OBB (`ContOrientedBox3` + 15-axis SAT in a power-of-two-normalized, per-mesh-centered frame) and routes to Morton-ordered batches of 16 + balanced binary merge tree only when `meanDegree >= 11.0` (with `PreserveTriangleGroups` the batches keep the input order, so that a coplanar overlap takes the group of the lowest input), leaving sparse chains, helices, 3D lattices, and thin diagonal rods single-pass.

  `ForceBatched` always runs the batched tree for 3 or more closed union inputs.

  Multi-pass rounding is performed (once per leaf and once per merge), so triangle count and triangulation can differ from single-pass while volume agrees; `TrackFaceProvenance = true` stays single-pass because face provenance requires a single arrangement, and non-`Solid` `InputRoles` stay single-pass so normal role validation runs unchanged.

  `ConfigureBoolean` runs on every leaf and every binary merge; on every leaf and merge the pipeline re-applies its own `GroupOffsets`, `Roles`, and `TrackFaceProvenance` after the callback so per-input arrays sized for `Inputs` do not clobber leaves or break subtree merges.

  `Report.ThinComponentsKept` sums kept thin components per level across all leaves and merges (a thin component kept across more than one level is counted per level).

  Under `Verification`, `NoInventedSurface` checks against all original caller inputs using the summed per-level rounding bound, `RoundingVolume` aggregates the net signed rounding volume delta across levels, and `ExactQuantities` / `TopologyPreservation` check every leaf and every merge op (refusing with `VerificationFailed` on any mismatch, while the report's exact quantity/topology fields hold the final root binary merge).

  Every `2^k` scaling gives the exact same predictor degree, route, and result mesh bit for bit. See [SolidBooleanBatchUnion](../../benchmarks/SolidBooleanBatchUnion/README.md).

### The Route of an Open Input (`Report.Route`)

`Report.Route` lists what the pipeline did with open inputs, as steps in the order taken. Each `SolidBooleanRouteStep` has a `Name`, the `Input` it is about (or `-1`), a `Reason` and a `Change` (what the step changed), for a fallback the sheet's `SheetReason`, and for a grid step the cell `Grid`. The list is empty when no input was tried as a sheet, repaired or refused as open and no grid step ran.

| Step | Taken when | What it changes |
|---|---|---|
| `SheetRole` | An input of a Difference is not closed (`IsWindingClosed`; this includes a closed surface with flipped triangles, which the sheet role then refuses), is not the first, `InputRoles` has no entry for it, and `InputRepair` is not `ThickenOpenSheet`. | The input is handed to the boolean with the role `Sheet`: not repaired, the first input is cut along it. |
| `Grid` | By default: the sheet role refused an open tool it had routed itself with `RimInsideWorkpiece`, or a run ended with `RoundingNotClean` (the failure is in `Reason`); with `AutomaticSteps = Grid` also a sheet stated in `InputRoles` that refused. | The inputs are snapped to the cell in `Grid` and the run is done again; see [the Grid step](#the-grid-step-automaticsteps). |
| `SheetExtension` | `SheetExtension` is on and the sheet role refused a sheet with `RimInsideWorkpiece` (one stated in `InputRoles`) that the grid retry did not cure. | The rim of that sheet is continued to the first input's surface (`MeshSheetExtension`) and the run is done again, or the helper's refusal and that the run goes on without it; see [the extension in the pipeline](booleans-cutting.md#a-short-sheet-in-the-pipeline-sheetextension). |
| `Fallback` | The sheet role refused (`SheetReason`, the boolean's text in `Reason`), eg `RimInsideWorkpiece`, `NotSurface`, `OrientationInconsistent`, `SidesInconsistent`, `UncutComponents`, `FloatingComponent`, or `WorkpieceNotClosed` for an open first input. | The run is done again with the inputs as solids, as without the route. |
| `InputRepair` | An open input was closed on a copy (`InputRepair` is `AutoRepair`, `AutoRepairThenRobust`, or `ThickenOpenSheet`). | The repair method and the triangle counts, as in `Report.RepairedInputs` (`ResultReason` is empty for every accepted clean repair). |
| `BatchUnion` | `BatchUnion` is `Auto` (with `N >= 24`) or `ForceBatched` (with `N >= 3`) on a closed `Union`. | Either routes to Morton-ordered batches + balanced binary merge tree (multi-pass rounding), or records why the run stayed single-pass (`meanDegree < 11.0` or `TrackFaceProvenance`). |
| `Verification` | `Verification` is not `None` and a result exists. | Nothing: it says which checks ran with their numbers, and "refused" when a limit was exceeded; see [Verification](#verification-of-the-result-verification). |
| `Refused` | An open input is left: `InputRepair` is `Refuse`, or no allowed repair closed it (also `MeshRobustRepair` did not repair it: `Apply()` false), or `MeshAutoRepair` closed it into a self-intersecting copy (the input as given has none). | No result, status `OpenInput`, unless the step `RepairOnRefusal` after it gives one. |

- **Stated roles are used as stated.** An entry in `InputRoles` (`Solid` or `Sheet`) switches the route off for that input: `Solid` gives the behaviour without the route (refused or repaired as an open input), `Sheet` gives the sheet role with its own refusal (`BooleanFailed`, `SheetReason`) and no fallback.
- **A sheet that ends short of the surface:** with `SheetExtension` on, a refused rim (`RimInsideWorkpiece`) is continued up to the surface and cut again, after the grid retry and before the fallback; see [the extension in the pipeline](booleans-cutting.md#a-short-sheet-in-the-pipeline-sheetextension).
- **Several open tools** are all tried as sheets; one refusal sends the run to the fallback for all of them. That also holds where the refused sheet is a stated one: if the fallback then ends with `OpenInput`, `Error` names the open tool first and the refused sheet, by its input number, at its end.
- **The orientation of the sheet is taken as given.** The part of the first input behind the sheet is removed. An open tool whose normals point inward (a bucket turned inside out) therefore removes the other part than its repaired, reoriented copy would, with `Success`. The `SheetRole` step shows it: after a cut its `Change` ends with the share of the first input's volume that the Difference removed ("removed 81.25 %" where 18.75 % was meant). State the role `Solid` for a tool that is a solid with a hole and may be oriented either way.
- **Why the orientation is followed:** every system found that gives "solid minus open surface" a side takes it from the surface's orientation or from an explicit side switch, and none reorients the cutter by a rule: SolidWorks Cut With Surface (a flip flag), Onshape Split (keep one side, an opposite-direction arrow), NX Trim Body (reverse the trim direction), MCUT (fragments above or below by the cut mesh's winding order), and the plane trims of CGAL (`clip` keeps the negative side) and Manifold (`TrimByPlane` keeps the side the normal points to).

  The others refuse an open tool or split without a side (CGAL `split`, OpenCASCADE Splitter); see [the study][o2], section 3.
- **Only a refusal of the sheet falls back.** Any other failure of the boolean with the sheet (`BudgetExceeded`, a strict rounding refusal) is the result of the run.
- **`MinThickness`** passes over an input without triangles: it is the empty solid, not a thin one.
- **`MinThickness`:** an open tool without a stated role is measured as before (a flat sheet has no volume, so it is thin), and `ThinInputs` decides as before; a tool left out as thin is not routed. Only a stated sheet is not measured.
- **`ConfigureBoolean`** runs once more for the run after a refused sheet.
- **Unchanged:** inputs that pass `IsWindingClosed`, Union and Intersection, and an open first input with closed tools.
- **Cost of a refusal:** the sheet attempt is one more arrangement of the inputs before the run without the route; its time is part of `Report.BooleanMilliseconds`.

### Solids Stored With Both Sides (`DoubledPartsMode`)

Files made for renderers that draw front faces only store a surface twice: every triangle once for each side, with the same corners. The winding numbers of the two sides add up to 0, so such a solid is **empty for a boolean**: it is missing from a Union, and an Intersection with it is empty (#3729).

- **How to see it:** `Report.DoubledInputs` lists the inputs with such parts in every mode, with the number of parts and triangles and their volume, and whether one side was read. The step `ReadOneSide` in `Report.Route` says so too. `Diagnose()` fills the list too and checks the inputs as the run reads them.
- **`ReadOneSide` (default):** the run uses a copy with the side that faces out of each part. The caller's mesh is not changed, and triangle ids stay valid. `Refuse`: the call fails with the status `DoubledInput`. `Report`: the input is used as given, so the parts are nothing. With `RepairOnRefusal`, a repair can still read them as solids; the result is then marked.
- **What counts as such a part:** triangles with the same corner positions, as often one way as the other, that make a closed surface or one with a small opening (`OpenShare` up to 0.45). A leaf seen from both sides, a flat sheet and the face where two solids touch enclose nothing and stay. So does a part that is solid in the file as given: a bolt that fills its hole exactly cancels with the wall of the hole, and nothing is missing. One side of a part with an opening is an open input afterwards: refused, or repaired.
- **Filled hollow spaces:** a solid with both sides that fills a hollow space exactly, alone or with others like it, is not read, and `UnclearSides` is set: a hollow space that is stored three times consists of the same triangles.
- **Solids that touch:** a wall between two such solids keeps both sides, so the two make one body, and the face between one and a solid stored once goes.
- **Solid or room?** For a closed space between walls, its walls decide. For a solid speak walls with both sides that look out of the body, walls that are there three times (a solid stored once is behind them) and walls stored once that face out of the space; walls stored once that face into it speak for a room. More than half has to speak for a solid. From a tenth to a half it can be a pocket with a lid: it is left empty and `UnclearSides` is set (also with `Parts` 0).
- **A guess changes nothing:** where some walls speak for a solid and others for a room, the space stays as the file gives it, empty, and `UnclearSides` is set. So a hollow cell that is right as given stays right, and a solid of this kind stays missing, as with `Report`. Clear parts of the same file are read.
- **Partitions:** walls with both sides between two closed spaces say nothing, because hollow cells side by side have them too. Such cells inside a body stay hollow. A space with partitions only that stands in one room is a solid. So is one whose partitions are all there four times: hollow cells never share such a wall.

  `UnclearSides` is set for a space that is left empty with such a wall, or with less than four rooms around it (a solid that goes through a wall without thickness). Cells right behind the skin of a body, with walls that lie in the skin, consist of the same triangles as solids with both sides: that is such a guess, and they stay hollow.
- **`UnclearSides`** is also set if a body with an opening has walls that meet in edges of more than two triangles: the side of each wall is a guess then. Where one side is read, a result with `UnclearSides` is marked with `RepairVolumeNotConfirmed`.
- **Walls split at some corners only:** a triangle without area can close the gap where one wall of an edge is split and the next one is not. It is no wall, and the blocks around it are read. Two cases can't be read. A wall with the solid on one side below the corner and on the other side above it would have to be split: the input is refused as open, and `UnclearSides` is set.

  A block whose floor ends at the middle of such a wall is left out if its opening is too large, and `UnclearSides` is set. In a layer thinner than a millionth of its width such walls are as flat as that triangle: it can be refused or, below 2e-7, be missing.
- **A part inside another one**, shut in between others or in a hollow space can be a solid or the wall of a hollow space; the file does not say. It is read as a solid, and `NestedParts` counts it. The volume of the result is a guess then, but `RepairVolumeNotConfirmed` stays false: look at `NestedParts` too.
- **A room cut out in two pieces**, a block and the rest around it, is such a case: it has the same triangles as a room with a solid in it that is stored with both sides. The block comes back as a solid, and `NestedParts` is 1, also where the room reaches the skin of the body or the rest is in several pieces. If the file means a room, use `Report` or `Refuse`.
- **Other operations:** `SolidPlaneCut`, `MeshOffset`, `ExactMeshMinkowskiSum` and `SolidFracture` read one side too, by default (`ReadOneSide`; `DoubledInput` names the parts, `DoubledInputA` and `DoubledInputB` in the Minkowski sum). They set no mark: look at `UnclearSides` (a solid may be missing) and `NestedParts` (a hollow space may be filled) there. So does `ExactMeshBoolean` (`DoubledInputs`), but not its `Resolve`. `MeshRobustRepair` reads such parts as solids.

### Defective Solids: Repair Only on a Refusal (`RepairOnRefusal`)

`RepairOnRefusal` (on by default; #1786) is for inputs that are meant to be solids but may have holes, flipped or doubled triangles or wrong orientation, eg downloaded meshes. The pipeline runs on the inputs as given. Only if it refuses, the inputs are repaired on copies with `MeshRobustRepair` and the pipeline runs once more. By default the repair is exact, and a result that the check cannot confirm is refused.

```csharp
var pipeline = new SolidBooleanPipeline(a, b, ExactMeshBoolean.Operations.Union);
if (!pipeline.Compute())
    Console.WriteLine(pipeline.Error);   // the defect of the input, what the repair did, and the setting that returns an unconfirmed result
else
    foreach (SolidBooleanInputRepair r in pipeline.Report.RepairedInputs)
        Console.WriteLine($"input {r.Index}: {r.RepairPath}, volume {r.VolumeBefore} -> {r.VolumeAfter}, triangles {r.TrianglesBefore} -> {r.TrianglesAfter}");
```

- **When it gives no answer:** `Status` is that of the first refusal. `Error` starts with its text and goes on with what the repair did, why its result was not taken, and the option that returns it.
- **Switch it off:** `RepairOnRefusal = false` refuses every defective input, and nothing is repaired or turned. `AutomaticSteps = None` does not switch it off, and `InputRepair = Refuse` does not either: that option is about the repair before the first run. `Diagnose()` judges the inputs as given, so it can say `false` where `Compute()` answers.
- **Solids that touch:** parts of a repaired file that touch along an edge or at a corner still touch in the result, as in a file that needs no repair, and `Report.OnlyContacts` says so. `MeshRobustRepair` by itself moves them apart by a ten-thousandth of the edge length, because its result must not touch itself.
- **More answers, with marks:** `RepairOnRefusalRefuseNotConfirmed = false` returns an unconfirmed result with `Report.RepairVolumeNotConfirmed` set, and `RepairOnRefusalNewSurface = true` also lets the repair close openings by a guess. Check the mark then.
- **Time:** a call that was refused at once can now take seconds, because the inputs are repaired. On 210 random pairs of web models the median went from 0.2 to 3.2 s, and 10 of 630 calls took more than 20 s. A call that gives a clean solid costs the same, also for solids with hollow spaces. Only where an inside-out part may cross another part of its input does the search for it follow.
- **Why not repair first:** a repair can change a solid that the boolean takes as it is. A call that gives a clean solid (or one with only contacts) without the option returns the same mesh with it, bit for bit. The exception is a closed inside-out part that lies beside the solid or partly in another such part: without the option it can be lost or cut a dent, with it the part is turned, and the changed result is marked (**Inside-out parts** below).
- **What it answers:** `OpenInput`, `InconsistentOrientation`, `InsideOutInput`, `RoundingNotClean`, and an open first input under a sheet. Not a cancelled run, a spent budget, invalid or thin inputs, or a failed `Verification`.
- **A result with a defect:** where a call succeeds but `Report.ResultKind` is `SolidNotClean` (eg a sliver that the rounding turned inside out), it is done once more with repaired inputs. The new result is taken only if it is clean and not marked; otherwise the first one stays.
- **What it reports:** the step `RepairOnRefusal` in `Report.Route` holds the first refusal and what was done; `Report.RepairedInputs` holds the stage that gave each copy (`RepairPath`) and its volume, area and triangle count before and after. `Solidify` and `AlphaWrap` remesh the whole surface.
- **Inside-out parts:** a closed part that is inside out beside others that are not, eg a mirrored copy of a foot under a body, is turned on a copy (step `TurnParts`, `Report.TurnedInputs`), and the operation runs with it. If the inputs as given have another result, `Report.RepairVolumeNotConfirmed` is set and the step says so. As given, a boolean loses such a part, and the space where it overlaps the body. The wall of a hollow space stays. A file that is inside out as a whole is left to the repair. Not with `AllowInsideOutInputs` or `Orientation = ByNesting`.
- **Where the file does not say what an inside-out part is** (`UnclearParts`: it is mostly in the body, holds another part, or lies over the wall of a hollow space), nothing in that input is turned. A refusal repairs the input. A result is marked if the part lies partly in the others or the input was not repaired: the part can be missing, with a dent in the body. A part that lies in the others but for a short end (less than a tenth) does not keep clear parts from being turned, but the result is marked. One that lies wholly in them is the wall of a hollow space.
- **Inner shells:** `RepairedInputs[i].UnclearShellsFilled` counts shells inside the solid that run the same way as it, eg the wall of a hollow space with the wrong orientation. They are taken for solid.
- **When such a shell marks the result:** if it may be a hollow space that was meant. That is so if the input has positive and negative winding numbers, and they do not both speak for a solid at that shell (a point inside with the other sign, or a triangle of the other sign beside it). Then every shell in which the result is solid is asked, not only the counted ones.
- **Other hollow spaces of a repaired input:** `HollowSpacesPutBack` says that the repair had filled a hollow space and its wall was put back. `WallsAcrossBodies` counts walls that lie in several bodies together, `WallsUnderAHole` closed walls that run inward under a hole of the surface around them: hollow spaces, or bodies inside out. `DoubtfulHollowSpaces` counts hollow spaces of the copy that the input does not clearly have, eg an open cockpit that got a lid.
- **Loose sheets:** open parts beside the solid that enclose nothing, eg a flat leaf, add nothing to a boolean of solids. Where the repair refuses a copy only because such sheets are missing in it (`LostFarOpenPart`), the copy is used and the result is always marked. `RepairedInputs[i].OpenPartsLost` counts them, `OpenPartsLostAreaShare` is their share of the input's area. The repair is still refused if a lost part is a hollow space, or if the input has solid beside a lost part, eg in a box stored as separate walls or in a deep bowl.
- **Several operations on the same inputs:** every input is repaired once, as long as the pipelines get the same mesh objects (`RepairOnRefusalRemember`, on by default). The results are the same. A mesh that was changed since, also through its raw buffers, is repaired again. A repaired copy is kept for the last 8 defective inputs at most and goes with its input; set the option to `false` to keep nothing.
- **More inputs than that:** set one `SolidBooleanRepairCache` of the capacity you need as `RepairOnRefusalCache` on each pipeline. It holds the meshes until it is cleared and compares the mesh object and its `Timestamp`; call `Clear()` after a change through the raw buffers.
- **What the repair knows that it lost:** `RepairedInputs[i].RepairLosses` holds the flags of `MeshRobustRepair.ResultLosses` for the repaired copy, eg a lost thin wall, a sheet that became a plate, a wrap that left the solid out, or a closed space that it filled partly. The shares behind them are in `LostSurfaceShare`, `LostOpenSurfaceShare`, `ThickenedSurfaceShare`, `WrapMissingVolumeShare` and `DividedSpaceShare`. A single small piece that is gone or filled is not named here (`repair` names it). They also hold with `InputRepair`, where `MeshRobustRepair` made the copy.
  - A flag is a hint about the copy, not about the result: the operation may not need what is gone, and a loose sheet beside a solid sets `OpenSurface` although the solid is right. It changes neither the result nor a refusal.
- **Check `Report.RepairVolumeNotConfirmed`:** it means "look at this result", not a refusal, and it can also mark a right result. A repair may have lost a wall or filled a gap. The mark is set in these cases.
  - The result differs from the operation on the inputs **as given** by more than 1 % of the solid that the operation should give, or differs and 1 % cannot be excluded. `Report.RepairResultError` is that share. It is estimated from up to 65,536 sample points, the same ones in every run; the inputs are read by their winding number.
  - An open surface whose triangles contradict each other in orientation is read both ways: oriented consistently, and as the file gives it where its winding number is clear (at least a third of the solid). If the file as given contradicts the result by more than 1 %, it is marked too, and `RepairResultError` is the larger share.
  - No error is seen, but too few sample points lie in that solid to exclude 1 % (it is empty, or far thinner than its box), also after new points only in the small cubes that the solid can reach. Then the volumes of the repaired copies decide (`VolumeIoU`, at least 0.99). With no point at all `RepairResultError` is NaN, not measured.
  - The result lost a part of an input as given (`Report.RepairLostParts` counts them): more than a quarter of what shows of a small solid is missing, or a hollow space is filled, so a cut does not open it. Every connected surface is looked at by itself, copies of it with the same box together. A part inside other solid material or cut away (less than 2 % of it shows) and dust do not count. A shell that faces outward inside a body is no hollow space (nonzero rule).
  - The repair left out loose sheets of an input (`OpenPartsLost`).
  - An input was open by more than a quarter (0.25, `OpenShare` per input), because nobody can know a large missing part, or it encloses nothing.
  - **Separate walls:** a small solid stored as flat walls that do not touch counts as one part, as long as less than about a quarter of its surface is missing in the gaps. With wider gaps its loss stays unmarked.
  - **Limits of the mark:** a thin bar across its box gets almost no point in either comparison, so a loss there (up to a quarter was seen) can stay unmarked, and so can a lost part whose wall is thinner than about 0.5 % of its size. For a file of loose triangles the check can take longer than the boolean, because it uses all its points.
  - A tool may be a cutting surface (below). Where one stays a surface there is no solid to compare with, and the volumes of the repaired copies decide (`VolumeIoU`, at least 0.99).
- **Only confirmed results (default):** two options trade answers for certainty.
  - `RepairOnRefusalNewSurface = false`: only the exact stages of the repair are used, never `Solidify` or `AlphaWrap`, which close openings by a guess and move the whole surface. An input that needs them is refused. `MeshRobustRepair.NewSurfaceFallback = false` is the same for a repair alone; its `ResultReason` then starts with `NewSurfaceNeeded`.
  - `RepairOnRefusalRefuseNotConfirmed = true`: a result of the repair that would be marked is refused, and an input that is open by more than 0.25 is not repaired at all. `Status` is that of the first refusal, and `Report.RepairResultRefused` is set. The refused result is in `Report.UnconfirmedResult`, if one was made. A result that needed no repair is not refused, also where it is marked.
  - The same goes for the open tool of a Difference that is open by more than that and is no surface either (an edge with three triangles, or two triangles that face opposite ways): the other inputs are not repaired then, because no repair of them could give an answer.
  - **What the result was made without:** `Report.LeftOutParts` lists the pieces of the inputs that are neither at the surface nor in the solid of the mesh that the boolean used: open sheets that a repair leaves out, and triangles stored with both sides, which cancel in every boolean (also without a repair). Each entry has the input, the first triangle, the number of triangles, the area and the box.
  - **How much that can matter:** `Report.LeftOutVolumeShare` is an estimate from above, relative to the volume of the result: the convex hull of the pieces, their area times their distance from the surface that they lie on, or the space that the piece shuts off: a lid over a pit, or the two lids of a tunnel, which count it once each. In an Intersection, or as the tool of a Difference, a piece counts only where it can reach the solid of the other input. Above 1 % the result is marked with `RepairVolumeNotConfirmed`, and the strict mode refuses a repaired one.
  - **Flat sheets apart from the solid get no mark, however large:** a flat sheet that closes nothing off with the solid encloses nothing, so the solid is right without it. It is only named in `LeftOutParts` (`AreaShare` says how much of the input it is). The limit: a sheet much closer to a face than its own width can look like a lid, and counts then. Look there if the file may hold surfaces that you need. With `InputRepair = ThickenOpenSheet`, which asks for a solid from each sheet, a repaired result without one is marked, and refused in the strict mode.
  - **A wall between hollow cells gets no mark:** a sheet stored with both sides whose whole rim runs along edges of the solid, with surface of the solid in front of both sides. It is only named in `LeftOutParts`. If one side looks into the open, it is a lid (eg the top face of a block with a pit) and counts as one.
  - **Closed openings:** `SolidBooleanInputRepair.AddedSurfaceShare` is the share of the copy's area that is new. Whether the missing surface was flat or curved nobody knows: `Report.ClosedOpeningVolumeShare` says what a half ball over each opening would add, as wide as the opening (4 times its area divided by the length of its rim, so a narrow slit counts little). Above the same 1 % `Report.ClosedOpeningNotConfirmed` is set. This is a mark and never a refusal: a box without its lid comes back as a full block.
  - **Divided spaces:** where a repaired copy fills a part of a space that the input closes on all sides (a notch with its own walls and the faces of the whole block over it), `Report.DividedSpaceVolumeShare` says how much of the result is wrong at least. Only a cut that lies on the result counts: where another input covers the space, or cuts it off, the result is the same. Above 1 % the result is marked (`RepairVolumeNotConfirmed`), and refused with `RepairOnRefusalRefuseNotConfirmed`. See `DividedSpace` in the [repair guide](repair-and-wrapping.md).
- **The last run (step `Residue`):** where a run still ends in `RoundingNotClean`, it is done once more and accepts two leftovers that no edit of the rounding can clean. Every other defect is still refused.
  - A splinter of the exact result thinner than 1e-6 of the inputs' diagonal that the rounding had to remove. It is listed in `Report.RoundingRemoved`. A part of an input as given is never given up this way, also where the tool cuts it into several thin pieces: the run is refused where the pieces inside the box of a part have more than 1 % of its volume. Only dust, a part so small that the rounding may move all its vertices to one point, does not stop the result; it is marked (`RepairVolumeNotConfirmed`).
  - A tiny triangle of an input that is unchanged in the result and counts as degenerate only because the result is larger than that input. `Report.InputDegenerateKept` counts them, and `Clean` is false because of them; the result is closed and has no crossing.
- **If the repair does not help,** `Status` is that of the first refusal, and `Error` and the route step say why.
- **Open tools of a Difference:** closing one can make a solid that nobody meant, so its `OpenShare` (caps over its boundary relative to its area) decides. A box without one face has 0.2, an open half sphere 0.5, a flat sheet 1.
  - Up to an open share of 0.25 it is repaired like the other inputs.
  - Up to an open share of 0.45 it is tried as a cutting surface first. If that is refused as open or as inconsistently oriented, it is closed, `ClosedSurface` is set for it, and the result is always marked with `RepairVolumeNotConfirmed`.
  - Above that, or with the role `Sheet`, it is never closed.
- **It is a guess about the input.** The share of a deep open channel can be below the limit. State the role `Sheet` where you know it, or add `Verification = NoInventedSurface`, which compares the result with the inputs as given, not with the repaired copies.

### The Grid Step (`AutomaticSteps`)

`AutomaticSteps` takes flags: `None` (no step), `GridBeforeFallback` (2), `GridAfterRoundingNotClean` (4) and `Grid` (1, which includes both and adds the retry of a stated sheet). **The default is `GridBeforeFallback | GridAfterRoundingNotClean`**. A failure is answered with one retry on a snapping grid:

- the sheet refusal `RimInsideWorkpiece` of an open tool that the pipeline routed to the sheet role itself (no entry in `InputRoles`): typically a rim that is meant to lie in a face of the first input but sits a few rounding units inside it, far from the origin; the capture distance is about one cell (see the known risk below). This is `GridBeforeFallback`, on by default.

  Its limit, measured: it helps where the rim lies in a face parallel to a coordinate plane, or where every rim vertex coincides with a vertex of the workpiece (the snap makes them identical in any orientation, also in a rotated frame); a rim with a vertex in the interior of a slanted face or on an edge of the workpiece (not at a vertex) keeps its refusal, because the snap rounds each coordinate on its own, so a face that is not parallel to a coordinate plane is not a plane of the grid.

  The retry comes before the `Fallback`, whatever `InputRepair` is, so the open tool is not closed by the repair when the grid cuts it exactly. `AutomaticSteps = None` gives the old behaviour (straight to the fallback; with `InputRepair = Refuse`, status `OpenInput`).
- the boolean's `RoundingNotClean` (`GridAfterRoundingNotClean`, on by default), on any route and also after the fallback: the strict rounding refused the result, and the run is done again on the snapped inputs. Where the first failure is the refusal of a stated sheet, this bit does not answer it.
- with `Grid` (opt-in; it includes both) also a sheet role that the caller stated in `InputRoles`. The default does not retry it, so a caller who states roles keeps the refusal of a stated sheet as before (the decision of the first review of this step, kept when `RoundingNotClean` was added to the default).

**What a result of the grid retry is.** A default `Success` can now come with `Report.Clean == false` and `Report.OnlyContacts == true` (a valid solid whose parts touch along contacts): a caller who needs a clean solid must check `Report.Clean`, not only `Status`.

The result is within about one cell of the Boolean of the given inputs; a wall about 64 cells thick (the limit of the guard) can change its thickness by up to about 1.6 %.

It is the Boolean of the SNAPPED inputs, not of the given ones: every vertex moved by up to half a cell per coordinate (within one cell of the given geometry), and the result can differ from the exact one by about that much (a volume by about the area times the cell). The route says so: the `Grid` step names the cell, the vertices moved and the largest relative size change.

`Report.RoundingVolumeBefore` and `RoundingVolumeAfter` are those of the run that is the result (the retry), and the result can be reported as only contacts (`Report.OnlyContacts`, a valid solid whose parts touch along contacts). `AutomaticSteps = None` gives the exact run and its refusal; `GridBeforeFallback` keeps the sheet retry alone.

A run without a refused sheet is the run without the option, bit for bit.

The retry is the same run with the inputs snapped as `InputGrid` snaps them. The cell is taken from the data: a power of two, 2^12 times the rounding unit (ulp) of the largest absolute coordinate of the vertices that triangles use (a vertex that no triangle uses does not count) in all inputs. It scales with the inputs and moves a vertex by at most 4.5e-13 of that coordinate. [PIPELINE_GRID_STEP.md](../internal/design/PIPELINE_GRID_STEP.md) derives it.

```csharp
var pipeline = new SolidBooleanPipeline(new[] { workpiece, openTool }, ExactMeshBoolean.Operations.Difference) {
    AutomaticSteps = SolidBooleanPipeline.AutomaticStepModes.Grid     // the default, GridBeforeFallback | GridAfterRoundingNotClean, leaves a stated sheet refused
};
bool ok = pipeline.Compute();
foreach (SolidBooleanRouteStep step in pipeline.Report.Route)   // "SheetRole", "Grid", "SheetRole"
    Console.WriteLine($"{step.Name}: {step.Reason} -> {step.Change}");
```

- **Only after a failure, once.** A run that succeeds is never retried. There is one retry per `Compute` with one cell.
- **The report:** `Report.Route` gets a step `Grid`: `Reason` is the failure it answers, `Change` the cell, the number of vertices the snap moved (`Report.InputSnappedVertices`) and the largest relative change of an input's size, `SheetReason` the refusal it answers (after a refused sheet), and `Grid` the cell as a number.
- **The result is checked like any other** (`Report.NotCleanReason`, `Report.Clean`).
- **If the retry fails too, the first failure is the result** (status, error and report of the run without the grid); the `Grid` step says that the retry failed and how. A cancelled retry is `Cancelled`.
- **Before the fallback:** a tool that the sheet route tried and that was refused with `RimInsideWorkpiece` is retried on the grid first, as a sheet. If the sheet is refused there too, the retry ends: the inputs are not tried as solids on the grid. The run then goes on as without the step, with the `Fallback` to solids off the grid, and a failure of that fallback is not retried (the step ran once).
- **Inputs on the cell already** (the snap would move no vertex) are not run again: the `Grid` step says so and the first failure is the result.
- **`InputGrid` set:** the step does not run; the caller's grid is used as stated.
- **Limit:** a snap makes coordinates equal. It cures a rim on a face parallel to a coordinate plane and vertices meant to coincide, not a rim a little inside a slanted face. As with `InputGrid`, features thinner than the cell can collapse; the cell follows the largest coordinate of all inputs, so a small input near the origin next to one far from it gets the coarse cell of the far one.
- **The default's cost:** a run that succeeds, with or without a sheet, costs nothing extra (the retry is reached only from a failure: the code path of a success does not touch it). A refused sheet costs at most one more boolean, and a run that ends with `RoundingNotClean` costs one more boolean on the snapped inputs (plus the measure of each input's size for the guard). A refusal other than `RimInsideWorkpiece` and `RoundingNotClean`, and a stated sheet, is not retried by the default.
- **Known risk of the default: a result on the grid is not the exact one, and the capture distance is about one cell, not a few ulps.** The snap moves the first input's faces by up to half a cell too, so a rim, gap or skin of up to about one cell (`2^12 ulp` of the largest coordinate: 3.8e-6 at coordinates of 5.7e6, 7.6e-6 at 1.2e7, 0.5 at 1e12) between a tool and a face is closed, also where it was meant.

  That can change the topology of the result.

  Pinned by tests, with `None` next to it: on a block of 0.1 far from the origin (coordinates about 6e5, 5.7e6, 1e2; cell 3.8e-6), a horizontal sheet that ends 1 or 1.5 micro-units short of the faces by design cuts the block in half by default (`None` with `Refuse`: `OpenInput`; with `AutoRepair`: nothing is cut); an open bucket that leaves a skin of 1e-6 under the top face gives an open pocket (one shell) by default and an enclosed cavity (two shells) with `None` and `AutoRepair`.

  The way out is `AutomaticSteps = None`. `Report.Route` shows the `Grid` step with its cell (`Grid`), the vertices moved and the largest relative size change (`Change`), so a result that went through the grid can be told from one that did not.
- **Guards:** the step is not run where the cell is more than 1/64 of the size of any input, so that the snap does not distort a small tool or a thin first input: the size is the thickness `2V/A` of a closed input (what `MinThickness` measures) and the width `2A/L` of an input that is not winding-closed (`L` the length of its boundary edges by position: the width of a strip; about 2.5 times the edge of an open box; half the side of a square sheet).

  The `Grid` step says which input stopped it and the first failure is the result. For scale: a block of 10 at 1.2e6 is at about 4e-7 of the share, a block of 0.1 at 5.7e6 at 2e-4, a plate of 1e-3 at 5.7e6 to 1.2e7 at 4e-3 to 8e-3 (the share 1/64 = 1.6e-2 is a judgement).

  A retry whose result is empty although the first input is not is rejected the same way (a cut that removes the whole first input is therefore not taken on the grid). Both guards apply to every retry, that after `RoundingNotClean` (default) as well as the sheet retry.

  The guard sees an open first input by its width; the default trigger cannot reach one (the sheet role refuses it with `WorkpieceNotClosed`), the opt-in `Grid` can.
- **Stated roles:** only a refusal of a sheet that the pipeline routed itself is answered by the default; the boolean names the refused sheet, and a sheet stated in `InputRoles` keeps its refusal (`Grid` retries it). The `RoundingNotClean` retry does not depend on the roles.
- **Cost:** the retry is one more run (`ConfigureBoolean` runs again for it: three booleans for a refused rim that the grid does not cure, the sheet, the grid and the fallback). The stage times of both runs (input check, repair, boolean) are in the report of the one that is the result. An undefined value of `AutomaticSteps` (a bit other than `Grid`, `GridBeforeFallback` and `GridAfterRoundingNotClean`) is `InvalidInput`.

### The Input Grid (`InputGrid`) in Rotated Frames and Chains

`InputGrid` snaps every coordinate of every input, on its own, to the nearest multiple of the grid. Faces parallel to a coordinate plane stay planes, and vertices meant to coincide become one point in any frame. A face that is not parallel to a coordinate plane does not stay a plane: an axis-aligned grid has no points on most slanted planes, so its vertices move off it by up to half a cell, each in its own direction.

- **Where it matters: a result fed into the next step.** The result of a Boolean has new vertices, the rounded intersection points, which are not on the grid. In a rotated part the snap of such a result can fold its thin triangles (at the foot of a rib, for example), and the boolean then keeps the folds as contacts; in a chain they pile up until the rounding fails (`RoundingNotClean`) (#1805). A finer grid does not cure it: any grid coarser than the result's thinnest triangles can fold them.
- **What the pipeline does:** where the snapped copy of an input has a pair of triangles that intersects or touches and does not in the input as given (the exact test of `MeshRobustRepair.NotCleanReason`; vertices at one position count as one, so a soup that the snap welds is still snapped), the run uses every input as given, unsnapped: it is the run without `InputGrid`, except that the Grid step of `AutomaticSteps` does not run either.
- **What the report shows:** all inputs then are in `Report.InputsUsedUnsnapped`, and `Report.InputSnappedVertices` is 0. It is all or nothing because a snapped tool next to an unsnapped first input would be off its faces by up to half a cell (a pocket meant to be flush with a slanted top face left a contact in a rotated frame).
- **Recommended for a chain:** snap the original parts once, or set `InputGrid` and read `InputsUsedUnsnapped`. Snapping the results of earlier steps gains nothing in a frame that is not axis-aligned.
- **Limits:** a feature thinner than the grid that the snap collapses makes faces touch, or a triangle degenerate (a component that collapses to a point or a segment), so it is used as given. The snap of an extended sheet's strip (`SheetExtension`) has no such check.
- **Cost:** once per run, for each input with a moved vertex, a box-tree self-join of its snapped copy with an exact test of the pairs with a moved vertex. It stops at the first new pair and polls the cancellation token; a scan of the triangles with a moved vertex for new degenerate ones comes first. On the 65-step chain of `ScenarioS2BooleanChainTests` with a grid of 2^-13, the test takes about 7 % of the pipeline's time in the frame of the axes and about 4 % in a rotated frame.

### Verification of the Result (`Verification`)

The pipeline can return `Success` with a result that is wrong in a way its own report does not show.

`Verification` (a flags value, default `None`) runs opt-in checks on the finished result, reports the numbers in `Report` also when the result passes, and refuses the result (`PipelineStatus.VerificationFailed`, `Result` null, `Error` naming the check, the measured value and the limit, `Report` and its route kept) when a check fails.

With `None` nothing is built or measured and the run is the run without the option, bit for bit. The checks run on the run that is the result (after a Grid retry or the fallback); a value with unknown bits, or a negative or NaN limit, is `InvalidInput`.

| Check | What it measures | Limit (default) | Report |
|---|---|---|---|
| `NoInventedSurface` | The share of the boolean result's area in triangles with a sample farther than a tolerance from every input as the caller passed it. | `MaxInventedSurfaceShare` (0: any invented triangle refuses; `PositiveInfinity` reports only) | `InventedSurfaceShare`, `InventedSurfaceArea`, `InventedTriangles`, `InventedSurfaceMaxDistance`, `InventedSurfaceTolerance` |
| `RoundingVolume` | The volume the rounding repair moved, relative to the volume before it: `RoundingVolumeChange` = abs(After - Before) / abs(Before) (+infinity for a Before of 0 and a change). | `MaxRoundingVolumeChange` (1e-3), with a floor (a share of the inputs, and the parts thinner than the rounding length) | `RoundingVolumeChange`, next to `RoundingVolumeBefore` and `RoundingVolumeAfter` |
| `ExactQuantities` | Certified `ExactInterval` bounds on exact unrounded volume and area of $E_s$, checked against per-component shifted post-rounding volume. | `MaxRoundingVolumeChange` (1e-3), with the same floor and thin-part adjustment | `ExactVolumeMin`, `ExactVolumeMax`, `ExactAreaMin`, `ExactAreaMax` |
| `TopologyPreservation` | Connected components, Euler characteristic ($\chi = V - E + F$), closedness, and per-component `ExactPredicates.VolumeSign` across $E_s$, post-rounding, post-`MinThickness`, and post-reduction. | Exact match (sub-multiset match for documented `RoundingRemoved` and `RemovedThinSolids` shells) | `ExactComponents`, `ExactEulerCharacteristic`, `RoundedComponents`, `RoundedEulerCharacteristic`, `ReducedComponents`, `ReducedEulerCharacteristic` |
| `InputIntentGuard` | Fails closed when a closed input has winding outside `{0, 1}` (e.g., outward cavity wall) or a non-empty exact result becomes `EmptyAfterRounding`. | Fail-closed (no tolerance) | `InputsWithWindingOutsideZeroOne`, `ResultKind` |
| `Standard` | Convenience preset: `NoInventedSurface \| RoundingVolume \| ExactQuantities \| TopologyPreservation`. | Limits of the combined flags | Report fields of the combined flags |

```csharp
var pipeline = new SolidBooleanPipeline(new[] { workpiece, openTool }, ExactMeshBoolean.Operations.Difference) {
    InputRepair = SolidBooleanPipeline.InputRepairModes.AutoRepair,
    Verification = SolidBooleanPipeline.VerificationModes.NoInventedSurface | SolidBooleanPipeline.VerificationModes.RoundingVolume
};
if (!pipeline.Compute() && pipeline.Status == SolidBooleanPipeline.PipelineStatus.VerificationFailed)
    Console.WriteLine(pipeline.Error);      // eg "NoInventedSurface: 0.033 of the result's area (2 triangles, area 4) lies farther than 2.1e-4 from every input as passed ..."
```

**`NoInventedSurface`.** A Boolean only keeps pieces of the surfaces of its inputs, so surface that lies on none of them was made up. The typical case: an open tool of a Difference that the sheet role refuses is closed by `InputRepair` (`MeshAutoRepair` fills its holes), and the result contains the lid that the repair invented (a bucket inside a block: the cavity has a lid that no input has).

The check samples every triangle of the result at its three vertices, its centroid and its three edge midpoints; the triangle counts as invented when any sample is farther than the tolerance from every input, sheets and open inputs included, taken as the caller passed them (before the input repair, the grid snap and any reorientation).

`InventedSurfaceShare` is the area of the invented triangles over the area of the result, `InventedSurfaceArea` that area and `InventedTriangles` their number (the step's text has both too), `InventedSurfaceMaxDistance` the largest distance of a sample to an input (for a sample that the fast path accepted, see The distance below, the exact distance to the triangle it accepted: an upper bound of the nearest distance, at most the tolerance; for a far sample the exact nearest distance).

- **The default limit is 0.** The tolerance is a real bound times 3, so a correct result has share exactly 0 and any invented triangle is evidence; a share limit such as 1e-3 mainly hides small patches (a lid of 1 on a workpiece of 1000). Set `MaxInventedSurfaceShare` above 0 to accept a share, to `PositiveInfinity` to measure and report only.
- **The tolerance** is what the pipeline itself may legitimately move a point by, times a safety factor of 3: the bound the rounding repair applied (`MeshRoundingRepair.MaxLength`: `RoundingMaxDisplacement` times the diagonal of the largest component of the mesh before the repair, the same for all components, so it is not the diagonal of the result after `MinThickness` or the repair removed that component),

  or 256 ulp (the repair's own ulp term, for rounding the exact points to doubles) of the largest used coordinate of the result and of the inputs if that is more (the distance to a reference triangle is computed at the magnitude of the reference's coordinates),

  plus the diagonal of the grid cell when `InputGrid` or the Grid step snapped the inputs (the result lies on the snapped surfaces; the snap moves a vertex by at most half that diagonal).

  It scales with the inputs: the share and the scaled tolerance are the same bit for bit under scaling by 2^k. `Report.InventedSurfaceTolerance` has the value; one that is NaN or infinite is a failed verification, never a pass.
- **The distance** to the inputs is the exact distance to the nearest reference triangle. A search of the AABB tree bounded by the tolerance decides the usual sample, one on an input, and a sample that it finds within the tolerance is within it for certain.

  The tree ranks triangles by a squared distance whose absolute error is about `eps E^2` for a triangle of size `E`, so for a triangle much larger than the tolerance (a big face with a tiny cube on it) the bounded search can return a wrong triangle; every sample that the fast path does not show to be within the tolerance is therefore decided by a second search that ranks by the exact closest point, over all inputs.

  Only far samples pay for it (on the ordinary test inputs none does).
- **What is measured.** The boolean's result after `MinThickness` and before the reduction. The reduction is guarded by its own `MaxDeviation` and repairs nothing; without `MaxDeviation` it has no bound that a tolerance could state. So when a reduction ran, `Result` itself is not checked: the check is of the Boolean result that the reduction started from. `MinThickness` removes whole solids and moves nothing.
- **A correct result is not flagged,** because every point of it lies on a surface of an input up to three moves, each bounded by what the tolerance holds: the rounding repair (its applied bound `MaxLength`), rounding exact points to doubles (256 ulp at the magnitude of the inputs) and the snap (the diagonal of the cell).

  Measured: boxes, spheres, coplanar, touching and contained solids, a sheet cut, a sheet cut through the Grid step far from the origin, `MinThickness`, the thin plates whose rounding moves vertices, and a tiny cube on the face of a box of 1e4 to 1e5 (also rotated) all have share 0.
- **What it can miss** (a sampled, one-sided check, not a proof): an invented region whose samples all lie within the tolerance of some input surface (the spacing of the samples is the size of a result triangle: a point inside a triangle can be farther from the inputs than the tolerance, by up to about a quarter of the longest edge, while all 7 samples pass, and the share counts whole triangles, so a triangle that is invented only in part is counted whole or not at all).

  Invented surface that happens to coincide with another input's surface (a lid that lies in a face of the workpiece); and LOST surface: the check goes from the result to the inputs, so a repair or the rounding that removes surface, or a lost component, is invisible to it.

  A tolerance that includes the grid cell is wide: with the Grid step it is 3 x (max(`MaxLength`, 256 ulp) + sqrt(3) x cell) with a cell of 2^12 ulp of the largest coordinate, so at least about 22,000 ulp of it (3 x (256 + 7,094)); with `InputGrid` it is 3 x sqrt(3) times the caller's cell and more. Invented surface closer than that to an input is not seen on a snapped run.
- **A repaired hole counts as invented surface.** With `Verification = NoInventedSurface` the result is compared with the inputs as given. If the input repair closed a hole, the closing surface is not input surface, so the part of it that ends up in the result is counted, and the default limit `MaxInventedSurfaceShare = 0` refuses the run (`VerificationFailed`).

  That is intended for a cutting sheet that the fallback closed with a cap (the result is then usually wrong), but it also refuses a body with a pinhole (for example one missing triangle) whose repair is the obvious one: the result is then the right Boolean of the repaired body. The share cannot tell the two apart.

  A caller who accepts small hole repairs sets `MaxInventedSurfaceShare` to the share they accept and reads `Report.InventedSurfaceArea`, `InventedTriangles` and `InventedSurfaceMaxDistance` to see what was added, or repairs the inputs first and passes the repaired meshes. Without `Verification` nothing is measured or refused. Pinned in `SolidBooleanPipelineInventedSurfaceHoleTests`.
- **Cost:** one AABB tree per input and seven nearest-triangle queries per result triangle, serial: O(result triangles x log input triangles), about 6 microseconds per result triangle on ordinary inputs (measured on a machine loaded by other work). The numbers are in [the benchmark README](../../benchmarks/SolidBooleanBenchmark/README.md).

**`RoundingVolume`.** The rounding repair bounds how far the surface moves, not the volume: on a thin result a contraction across a thin strip can change the volume by about 1 % while the run is a clean success ([the study][o7]).

The check takes dV = abs(`RoundingVolumeAfter` - `RoundingVolumeBefore`) of the run that is the result and fails when both hold: dV is more than `MaxRoundingVolumeChange` times abs(`RoundingVolumeBefore`) (a Before of 0 and any dV: the change is reported as `PositiveInfinity` and the step says "Before = 0"), and dV is more than a floor, after the change of the thin parts is taken out of dV (below).

**The floor** is the share: 1e-6 of the smallest abs(volume) of the winding-closed inputs as passed (without such an input, 1e-9 of the cubed diagonal of the inputs; the sizes are those of the vertices that triangles use). It says that a change that is immaterial against the inputs is not refused however large its share of a tiny result; it is not a bound on slivers.

**The thin parts, each by its own change.** The rounding repair records the closed components of the boolean's result as it found them, with their volume and area, and the pipeline matches the components after the repair to them by their vertices (the repair adds no vertex and edits within a component).

A part is thin when 2 abs(volume) / area is at most its own rounding length ell = max(`RoundingMaxDisplacement` x the diagonal of the part, 256 ulp of its largest coordinate), both before and after the repair (a part that the repair removed is thin when it was thin before): the length that the repair's bound would have if the part were alone.

A rounding that moves every vertex by at most ell changes the volume of a closed component of area A by at most ell x A, so such a part may lose or gain all of its volume legitimately (the repair removes a face-wide slab of 1e-9 to 1.5e-8, and a result slab of 1e-12 grows to 3e-12 by the rounding).

The signed change of each thin part is taken out of dV; the rest, the change of the parts that are not thin, is compared with the limit and the floor, so **a thin part never hides a loss of a thick one**: the thin plates beside a separate 1 x 1 x 1e-6 or 10 x 10 x 1e-6 slab, near or far from the origin, are refused like the plates alone (an earlier version added length x area of every thin part to one floor: 100 times the plates' loss for the small slab, 0.029 of volume for the large one).

The length is the part's own, not the largest component's: what is said of a part does not depend on the other parts. The step prints the number of thin parts, their change and the change of the rest. A part whose vertices name no single part before (a part that touches another one at a vertex only, a part that is open) takes nothing out, so the answer errs towards refusing.

**What the check still catches:** a part that is thicker than its own length and whose volume the rounding moves by more than `MaxRoundingVolumeChange` (of the whole result) and more than the share floor (the thin plates: 0.7 %), a thick part that disappears, and a volume that is not finite (overflowing coordinates: the run fails as `VerificationFailed`, never passes; in practice the exact boolean refuses such coordinates first, `BooleanFailed`).

What it can no longer catch: a loss inside a part that is itself thinner than its own length, however large its share.

`RoundingVolumeChange` is not exactly 0 whenever a repair ran: a repair that contracts an edge (in a rotated frame, where the rotation split edges of the exact result) leaves another triangulation of the same surface whose signed volume differs in the last bits (about 2e-16 relative for two cubes), so read it against the limit, not against 0.

If no rounding repair ran (`SafeRounding` off in `ConfigureBoolean`, or an early exit) the check passes with change 0 and the step says "no rounding".

- **Backed by:** the thin plates of `RoundingThinVolumeTests` (a union of two plates, one 2e-5 thick): the rounding moves 0.71 % of the volume, so the default limit refuses the result; a limit of 0.01 or `PositiveInfinity` passes it.
- **Before and After are of the whole boolean result,** the solids that `MinThickness` removes afterwards included, and a large solid in the result hides the relative loss of a thin part: in the plates the thin plate loses 1.85 % of its own volume, the whole result 0.7 %. The check is not a per-solid check.
- **By design it refuses a legitimate thin result whose rounding moved a visible share.** The loss of a contraction is about the bound times the area of the fan it pulls over, divided by 3, so relative to a solid of thickness t it is about the move over 3 t: a Difference that leaves a slab of 1e-3 whose rounding contracts an edge by 1e-5 loses about 0.3 % of it and is refused at the default limit although it is not wrong in any other sense. Raise `MaxRoundingVolumeChange` for such results, or read `RoundingVolumeChange` with `PositiveInfinity`.
- **Not covered:** the volume that `MinThickness` and the reduction change after the rounding (`RoundingVolumeBefore` and `After` describe the rounding only).
- **Cost:** passes that are not free: the floor asks each input for its winding closure as passed and measures its volume and area, the repair records its components before the first edit, and the thin parts are found by labelling the components of the boolean's result and measuring each one.

  Measured (two spheres, union, a machine loaded by other work): the whole check is 35 to 41 ms for 150,000 input and 98,000 result triangles (17 to 41 ms for 36,500 input and 24,700 result triangles), against a boolean of 470 to 690 ms: about 6 to 8 percent. `Report.VerificationMilliseconds` has the time of the run that is the result (not that of a retry or fallback run that was replaced).

  With `Verification = None` none of it runs (no pass, no allocation, no report field).

**`ExactQuantities`.** Computes sound `double` interval enclosures `[Report.ExactVolumeMin, ExactVolumeMax]` and `[Report.ExactAreaMin, ExactAreaMax]` directly from the exact unrounded boolean surface $E_s$ (before rounding and before reduction) in caller input units, using `ExactInterval` with local-origin shifting (immune to catastrophic cancellation on UTM / `1e7`-offset and distant multi-component coordinates; falls back to per-component `ExactPoint3` rational enclosures if the fast interval width exceeds `1e-11` or coordinates overflow double range in grid units).

Compares the per-component shifted post-rounding volume (adjusted by thin-part rounding changes, with the same `MaxRoundingVolumeChange` and floor contract as `RoundingVolume`) against `[ExactVolumeMin, ExactVolumeMax]` and refuses (`VerificationFailed`) on non-finite quantities or excess drift.

Under `BatchUnion` (`Auto` routed to batched or `ForceBatched`), `ExactQuantities` runs at every leaf and every merge op, refusing with `VerificationFailed` if any level drifts beyond the limit and floor (`Report.ExactVolumeMin/Max` and `ExactAreaMin/Max` hold the final root binary merge).

**`TopologyPreservation`.** Compares connected-component counts, Euler characteristics ($\chi = V - E + F$), closedness, and per-component `ExactPredicates.VolumeSign` across snapshots.

The snapshots are the pre-rounding assembled mesh $E_s$ (exact topology $(V, E, F, \chi)$ with double-rounded vertex coordinates for `VolumeSign`; `Report.ExactComponents`, `ExactEulerCharacteristic`),

post-rounding (`Report.RoundedComponents`, `RoundedEulerCharacteristic`, accounting for documented `Report.RoundingRemoved` drops via sub-multiset matching), post-`MinThickness` (accounting for total removed shells `s.Shells` in `Report.RemovedThinSolids`), and final post-reduction (`Report.ReducedComponents`, `ReducedEulerCharacteristic`).

Catches silent genus/Euler changes, undocumented component loss, opening, or volume-sign flips across rounding and reduction.

**Non-guarantee:** reports topological invariants honestly and does *not* claim ambient isotopy for features thinner than the rounding bound; under `BatchUnion`, every leaf and every merge op is checked against its own exact surface and documented `RoundingRemoved` count (refusing with `VerificationFailed` on any mismatch, while `Report.ExactComponents` and `ExactEulerCharacteristic` hold the final root binary merge).

**`InputIntentGuard`.** Turns soft advisory signals into a fail-closed `VerificationFailed` gate when `Report.InputsWithWindingOutsideZeroOne` is non-empty (e.g., an outward-pointing cavity wall or self-overlapping closed input) or when a non-empty exact solid becomes `SolidBooleanResultKind.EmptyAfterRounding` (via rounding, thin-solid removal, or `ThinInputs.TreatAsEmpty`). Legitimate `EmptyExact` results (e.g., disjoint intersection) pass.

**`Standard` preset.** `NoInventedSurface | RoundingVolume | ExactQuantities | TopologyPreservation`. With `Verification = None`, none of these checks run and the output is bit-identical to `None`.

**Cost of `ExactQuantities` and `TopologyPreservation`.** Either flag makes the pipeline set `RecordCertificate` on its boolean, so the boolean records its exact result (the pieces, their points and labels) and keeps the arrangement alive until the checks have run: the peak memory holds the arrangement next to the result, and the recording is paid on every run with the flag, also when the checks pass.

The checks themselves are one pass over the kept pieces (interval volume and area, serial) and a union-find over the exact mesh for the components and the Euler characteristic, once for the exact result and once per later snapshot.

When the fast interval is not tight (width above `1e-11` of the value, as on a thin result far from the origin), the quantities are recomputed in `BigInteger` per component, which costs more the longer the exact points are.

Measured once, on a machine loaded by other work (medians of six runs, `SolidBooleanPipeline` union of two spheres of 192 to 588 triangles each, results of 404 to 1014 triangles): `None` 12 to 24 ms, `ExactQuantities | TopologyPreservation` 21 to 33 ms, `Standard` 29 to 42 ms (the two older checks add the rest), and 15 to 25 % more allocated memory with the two new flags.

These are small inputs and a noisy machine, so read them as the order of magnitude (the new flags cost about as much as the boolean itself on a small input), not as a benchmark; the cost grows with the number of kept pieces and the size of the exact points, like the boolean.

### Pre-Flight Diagnosis, Structured Remediations & Non-Finite Refusal

Before committing to an exact boolean, call `SolidBooleanPipeline.Diagnose()` to inspect the configured options and `Inputs` without mutating any mesh or running `ExactMeshBoolean`. Both `Diagnose()` and `Compute()` populate typed, deterministic remediation suggestions in `Report.Remediations`.

- **Example:** [SolidBooleanDiagnoseExample.cs](../examples/SolidBooleanDiagnoseExample.cs)
- **Benchmark:** `dotnet run --project benchmarks/SolidBooleanBenchmark -c Release -- diagnose` ([SolidBooleanBenchmark README](../../benchmarks/SolidBooleanBenchmark/README.md))

#### Upfront non-finite refusal

Both `Compute()` and `Diagnose()` scan every vertex of every input (`VertexIndices()`, including isolated vertices) for `NaN` or `Infinity` before snapping, dropping thin components, or early-exiting via `ThinInputs = TreatAsEmpty`.

Any non-finite vertex fails immediately with `PipelineStatus.InvalidInput` (`Result == null`), names the input index and vertex ID in `Error`, and emits an `InspectOnly` remediation (`fix_non_finite_coordinates` with `TargetInput` and `Metrics["vertex_id"]`).

Note that this intentionally refuses runs that previously exited early as empty when a thin operand was paired with a non-finite operand under `ThinInputs = TreatAsEmpty`.

#### Pre-flight `Diagnose()` and `SolidBooleanInputDiagnosis`

`Diagnose()` runs an $O(V + T)$ non-mutating pass over `Inputs` (fast direct edge loop for clean closed manifold meshes; open-addressing welded-vertex and welded-edge scan plus degree-2 orientation BFS for unwelded soups, holes, sheets, and flipped faces) and fills `Report.InputDiagnostics` (one `SolidBooleanInputDiagnosis` per input, reflecting the effective input after any `InputGrid` snap and `DropThinInsideOut` drop), `Report.InputTriangles`, `Report.InputClosed`, `Report.InputSnappedVertices` (when `InputGrid > 0`), `Report.DroppedInsideOutComponents` (when thin inside-out residues are dropped), `Report.ThinInputs` (when `MinThickness > 0`), and `Report.Remediations`.

`Result` stays `null`.

- **Per-input fields (`SolidBooleanInputDiagnosis`):** `Index`, `IsNull`, `VertexCount`, `TriangleCount`, `Finite`, `NonFiniteVertexId`, `HasSubnormalCoordinates`, `OutsideRoundingRange` (a subnormal coordinate, or a largest absolute coordinate outside `SafeRounding`'s range `[2^-200, 2^200]`), `MaxAbsCoordinate`, `MinPositiveCoordinate`, `Closed` (matches `ExactMeshBoolean.IsWindingClosed`), `ClosedIgnoringOrientation`, `BoundaryEdgeCount`, `BoundaryLoopCount`, `BoundaryLength`, 

  `BoundaryLengthRatio` (`BoundaryLength / sqrt(SurfaceArea)`), `SurfaceArea`, `InconsistentOrientationFlipCount`, `HasInconsistentOrientation`, `SignedVolume`, `IsInsideOut` (decided via `ExactPredicates.VolumeSign`'s certified filter + exact fallback), `BoundingExtent`, `EstimatedThickness` (`2|V|/A` closed, `2A/L` open), `HasWitnessPoint`, and deterministic 3D `WitnessPoint`.
- **Parity with `Compute()`:** `Diagnose()` validates options, checks non-finite coordinates first, applies `InputGrid` snapping on copies (without mutating `Inputs`), runs `DropThinInsideOut` on every closed non-sheet input (matching `Compute()`'s `Report.DroppedInsideOutComponents` and updating `Report.InputDiagnostics[i]` to the post-drop diagnosis when components are dropped),

  applies `MinThickness` / `ThinInputs` (including `TreatAsEmpty` early success), then checks `InconsistentOrientation`, `OpenInput` (skipping unstated open `Difference` tools when `InputRepair != ThickenOpenSheet`, matching `Compute()`'s automatic sheet route and emitting an advisory `set_input_role_sheet` remediation), and `InsideOutInput`.

  Because `Diagnose()` does not run `ExactMeshBoolean`, it does not perform per-cell winding checks on self-overlapping multi-component meshes or test whether an open cutting sheet's rim ends inside the workpiece.

  `Diagnose()` is therefore optimistic for an open tool with no stated role: an open box tool whose rim ends inside the workpiece passes `Diagnose()` (with the advisory `set_input_role_sheet`), while `Compute()` refuses it as `OpenInput` after the sheet role refuses it. `Report.InputClosed` keeps the value before the drop, as in `Compute()`.
- **Inside-out lock on `ConfigureBoolean`:** When `!AllowInsideOutInputs`, `SolidBooleanPipeline` forces `CountInsideOutCells = true` after the caller's `ConfigureBoolean` callback (both single-pass and `BatchUnion` merge nodes) while leaving `SafeRounding` configurable.

#### Structured remediations (`Report.Remediations` and `RemediationRiskClass`)

`Report.Remediations` is a list of `SolidBooleanRemediation` records emitted on every refusal (`Status != PipelineStatus.Success`) and on actionable `Success` warnings (`InputsWithWindingOutsideZeroOne`, `EmptyAfterRounding`, `SolidWithContacts`, `SolidNotClean`, `ThinComponentsKept > 0`, reduction `StopReason` other than `NotReduced`/`TargetReached`/`EmptyResult`, `OutsideRoundingRange` advisory diagnostics, and advisory `set_input_role_sheet` when `Diagnose()` accepts an unstated open `Difference` tool via the automatic sheet route).

Each record carries `ActionId`, `Risk` (`RemediationRiskClass`), `RequiresIntentConfirmation`, `TargetInput` (`-1` for pipeline-wide actions), `ParameterDelta` (suggested `SolidBooleanPipeline` option settings), `Assumption`, `Metrics`, and optional `HasWitnessPoint` / `WitnessPoint`. All `Refuse` defaults and `Report.Clean` (`NotCleanReason.Length == 0`) remain unchanged.

| `RemediationRiskClass` | Meaning | Typical examples |
|---|---|---|
| `GeometryPreserving` | Keeps exact input geometry; adjusts configuration, budgets, or retries | `use_single_reduction_criterion`, `disable_pair_contacts`, `increase_max_pieces`, `disable_min_thickness`, `retry_without_cancellation` |
| `BoundedGeometryChange` | Modifies input or output geometry within an explicit tolerance | `enable_grid_after_rounding`, `snap_inputs_to_grid`, `enable_sheet_extension`, `separate_self_contacts`, `enable_pair_contacts_auto`, `filter_thin_solids`, `relax_max_deviation` |
| `IntentDependent` | Geometry alone cannot decide intent; requires caller confirmation (`RequiresIntentConfirmation = true`) | `set_input_role_sheet`, `set_input_repair_auto`, `set_input_repair_robust`, `thicken_open_sheet`, `orient_by_nesting`, `orient_by_area_majority`, `allow_inside_out_inputs`, `set_uncut_side_outside`, `treat_thin_inputs_as_empty` |
| `InspectOnly` | Diagnostic / witness only; caller must inspect or fix the input geometry | `fix_non_finite_coordinates`, `rescale_inputs_into_rounding_range`, `inspect_open_boundary`, `inspect_sheet_rim`, `inspect_rounding_defect`, `inspect_invented_surface`, `inspect_rounding_volume_change`, `inspect_topology_change` |

```csharp
var pipeline = new SolidBooleanPipeline(solid, openBox, ExactMeshBoolean.Operations.Union);
if (!pipeline.Diagnose()) {
    SolidBooleanInputDiagnosis d = pipeline.Report.InputDiagnostics[1];
    Console.WriteLine($"Input 1: closed={d.Closed}, boundaryEdges={d.BoundaryEdgeCount}, loops={d.BoundaryLoopCount}");
    foreach (SolidBooleanRemediation r in pipeline.Report.Remediations)
        Console.WriteLine($"  {r.ActionId} [{r.Risk}] confirm={r.RequiresIntentConfirmation} target={r.TargetInput}: {r.Assumption}");
}
```

<!-- Removed documents, at an earlier commit -->
[o2]: https://github.com/HarmenGrosseDeters/geometry3Sharp/blob/f30fc4b172493fbbe0a9ee4e6cbbd556a96aa0eb/docs/research/OPEN_CUTTING_SURFACE_2026-11.md
[o7]: https://github.com/HarmenGrosseDeters/geometry3Sharp/blob/f30fc4b172493fbbe0a9ee4e6cbbd556a96aa0eb/docs/research/ROUNDING_THIN_VOLUME_2026-11.md
