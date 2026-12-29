# Mesh Repair, Hole Filling & Wrapping

Make a broken mesh usable. Find your task, copy the sample, then read the section behind it if you need more.

The samples assume `using g3; using gs;` and a `DMesh3 mesh` of your own.

| I want to | Go to |
|---|---|
| Turn a broken file into a clean solid | [Repair a broken file](#repair-a-broken-file) |
| Keep the good triangles and fix small faults | [Small faults](#fix-small-faults-keep-the-triangles) |
| Close holes only | [Fill holes](#fill-holes) |
| Know whether a mesh is clean | [Check a mesh](#check-a-mesh) |
| Rebuild overlapping shells or loose triangles | [Rebuild](#rebuild-a-triangle-soup) |
| Put a closed skin around a mesh or point cloud | [Wrap](#wrap-a-mesh-or-point-cloud) |
| Wrap but keep a bore or channel open | [Keep a bore open](#wrap-but-keep-a-bore-open) |

---

## Repair a broken file

Start here. `MeshRobustRepair` returns `true` only for a closed mesh without self-intersections.

```csharp
var repair = new MeshRobustRepair(mesh);
if (repair.Apply()) {
    DMesh3 clean = repair.Mesh;
} else {
    Console.WriteLine(repair.ResultReason);
}
```

Clean does not always mean the right shape: look at `repair.ResultLosses` and at the result. On 100 broken Thingi10K models, picked towards hard defects, it got 94 right and refused 3. `MeshAutoRepair` with default settings got 27 right.

More: [`MeshRobustRepair`](#meshrobustrepair).

## Fix small faults, keep the triangles

For a mesh that is mostly good. The result can still be open or cross itself, so check it.

```csharp
var repair = new MeshAutoRepair(new DMesh3(mesh)) { PostRepairCleanup = true };
repair.Apply();
DMesh3 repaired = repair.Mesh;
```

More: [`MeshAutoRepair`](#meshautorepair--meshpostrepaircleanup).

## Fill holes

```csharp
foreach (EdgeLoop loop in new MeshBoundaryLoops(mesh).Loops.ToArray()) {
    var fill = new AutoHoleFill(mesh, loop);
    if (!fill.Apply())
        Console.WriteLine("hole left open");
}
```

This changes `mesh`. More: [which filler for which hole](#hole-filling).

## Check a mesh

```csharp
string problem = MeshRobustRepair.NotCleanReason(mesh);   // "" means closed, manifold, no crossing
```

More: [validating cleanliness](#validating--checking-mesh-cleanliness).

## Rebuild a triangle soup

Makes a new closed surface from overlapping or loose parts. Details smaller than a grid cell are lost.

```csharp
var solidify = new MeshWindingNumberSolidify(mesh) { GridResolution = 96 };
if (solidify.Compute()) {
    DMesh3 solid = solidify.Result;
}
```

More: [`MeshWindingNumberSolidify`](#meshwindingnumbersolidify).

## Wrap a mesh or point cloud

A closed surface that encloses the input. A larger `RelativeAlpha` follows narrower gaps.

```csharp
var wrap = new MeshAlphaWrap(mesh) { RelativeAlpha = 50, RelativeOffset = 1000 };
if (wrap.Compute()) {
    DMesh3 shell = wrap.Result;
}
```

More: [`MeshAlphaWrap`](#meshalphawrap).

## Wrap but keep a bore open

State the bore by its axis and radius.

```csharp
var pin = new PassagePin(new[] { new Vector3d(0, 0, -2.5), new Vector3d(0, 0, 2.5) }, radius: 0.35);
var passage = new PassageWrap(mesh) { Pins = { pin } };
if (passage.Compute()) {
    DMesh3 shell = passage.Result;
}
```

More: [`PassageWrap`](#passagewrap-clearance-certified-wrapping).

---

## `MeshAutoRepair` & `MeshPostRepairCleanup`

- **Namespace & classes:** `gs.MeshAutoRepair`, `gs.MeshPostRepairCleanup`
- **Input / mutability:** Operates on the mesh and produces a compacted mesh in `repair.Mesh` (pass `new DMesh3(mesh)` to keep the original intact; always read `repair.Mesh`).
- **Tolerances:** Defaults to relative mode (`ToleranceMode = Relative`) based on the bounding-box diagonal so results scale across units and UTM coordinates.
- **What it repairs:** Welds coincident cracks, removes duplicate triangles, resolves bowties, fills holes, and with `PostRepairCleanup = true` removes remaining degenerate triangles, folds, and inside-out components.
- **Needle collapse & degenerate-flip rules:** Collapses interior needles (`MaxAspectRatio > 1000`) onto a corner/crease vertex (`CreaseAngleDeg`) or the endpoint that preserves volume best, skipping moves exceeding `MaxCollapseDisplacement * diagonal` (default `1e-4`). An edge with one boundary vertex keeps that vertex; a boundary edge collapses to its midpoint. Degenerate-triangle flips (`#2889`) also require the new diagonal's midpoint to stay within `MaxCollapseDisplacement * diagonal` of the old triangle pair (coplanar flips have distance 0 and stay allowed).
- **Volume of closed parts:** `MeshAutoRepair` changes it by at most `1e-4` in its final short-edge collapse and in its cleanup step, so a thin plate keeps its volume. Specks up to 100 times the minimum edge length are not held by the first; `MeshPostRepairCleanup` used on its own and `MeshRobustRepair` have no such limit in the cleanup.
- **Volume guard:** Interior needle collapses and degenerate-triangle flips share a per-component volume budget of `0.5 * area * sqrt(1e-12) * diagonal` across an `Apply()` (Lindstrom–Turk tetrahedral fan / flip tetrahedron sum), protecting thin plates from flattening and curved needle strips from chaining far chords. Refused needle collapses stay in the output (`RefusedVolumeCollapses`).
- **NaN or infinite coordinates:** triangles with such a corner are dropped and the holes filled like any other.
- **Limits:** Degenerate components thinner than the degenerate length can still lose their volume; a thin fin or small curved feature welded into a larger component is budgeted against the whole component's area. A `ReferenceDiagonal` that is not finite and positive is ignored: the diagonal of the mesh's bounds is used.
- **`true` means that the repair ran, not that the result is right:** the result can still be open (`Mesh.IsClosed()`), cross itself, or lack parts of the input.
- **Reports:** two say so, without effect on the result. `ResultSelfIntersects` (`CheckSelfIntersections`, on by default, mostly 5 to 20 % of the repair's time) is true for a result that crosses itself, also where the input already did. With many layers closer together than their triangles are long it takes several times the repair, and a cancel has no effect while it runs.

  `ResultVolumeSamples = 100000` (off by default) sets `ResultVolumeMissing`, `ResultVolumeExtra` and `MeasuredVolumeIoU`, usually more time than the repair itself; for a file that joins triangles of different bodies a good result can show a difference there. Use `MeshRobustRepair` where the result has to be clean.
- **How far to rely on it (usable with stated limits):** on 100 broken Thingi10K models of up to 30,000 triangles, picked towards hard defects, 27 results were right and 73 wrong: 54 keep zero-area triangles, 15 gain self-intersections, 4 have the wrong topology. `ResultSelfIntersects` was true on 72 of the 73 wrong results and on 5 of the 27 right ones. With `PostRepairCleanup = true` 61 were right. `MeshRobustRepair` got 94 of the same files right and refused 3.
- **Hollow spaces:** the wall of a hollow space stays a wall (`KeepHollowSpaces`, on by default): a part that runs against the solid around it in the mesh as given runs against it in the result too. `KeptHollowSpaces` counts them. `false` turns every part outward, so that a boolean counts the space as filled.
- **Doubtful and unclear hollow spaces:** a small solid inside another one that is only turned wrong in the file has the same triangles as the wall of a hollow space. Where parts that lie in no other part run both ways, the directions of the file are not reliable, and `DoubtfulHollowSpaces` counts all kept walls.

  Else it counts those that reach out of the solid around them: a hole modelled as a part of its own, or a solid turned wrong that sticks out. If such a solid lies wholly inside, nothing in the file tells it from a hollow space: check a file with `KeptHollowSpaces > 0` if its directions are in doubt.
- **Hollow spaces that are filled:** where the repair kept half of a wall or less, it stays outward: the space is filled, and `UnclearHollowSpaces` counts it.
- **Limit, a hollow space across two bodies:** a hollow space that lies across the joint of two bodies that touch is often still filled, without a mark, since neither body has all of it inside.
- **Failed steps:** `Errors` holds the exceptions of single steps that the repair went on from. `UnsmoothedFillCount` counts the fills of `HoleFillModes.Smoothed` whose smoothing failed. Both are empty or 0 as a rule.
- **Example:** [MeshRepairExample.cs](../examples/MeshRepairExample.cs)

```csharp
using g3;
using gs;

var repair = new MeshAutoRepair(new DMesh3(mesh)) { PostRepairCleanup = true };
repair.Apply();
DMesh3 repaired = repair.Mesh;
bool crosses = repair.ResultSelfIntersects == true;   // then use MeshRobustRepair
```

---

## `MeshRobustRepair`

- **Namespace & class:** `gs.MeshRobustRepair`
- **Input / mutability:** Produces the repaired solid in `robust.Mesh`, working in a power-of-two normalized frame for scale invariance and scaling back on return.
- **Guarantees & limits:** Returns `true` only when `ResultReason` and `NotCleanReason(Mesh, CheckSelfIntersections)` are empty (a closed, manifold, self-intersection-free mesh); returns `false` if cancelled, all fallbacks fail or stay unclean (e.g. an unclean solidify when the alpha wrap is off, failed, or rejected), or a scale disparity, nesting ambiguity, coarse-stage, thin-shell, or lost-component guard triggers.
- **Example:** [MeshRepairExample.cs](../examples/MeshRepairExample.cs), [Tutorial03RemeshingAndRepairExample.cs](../examples/Tutorial03RemeshingAndRepairExample.cs) ([Tutorial 3 — Then and Now](tutorials/03-remeshing-and-repair.md))

```csharp
using g3;
using gs;

var robust = new MeshRobustRepair(mesh);
if (robust.Apply()) {
    DMesh3 clean = robust.Mesh;   // guaranteed NotCleanReason(clean, robust.CheckSelfIntersections) == ""
} else {
    Console.WriteLine($"{robust.ResultReason} (fallback: {robust.FallbackReason})");
}
```

### Known limits where `Apply()` is `true`

Both can give a wrong shape; look at results that matter.

- **A narrow gap filled, or a lid on an open shell, without any mark.** The grid of the solidify step closes what is narrower than a cell, eg slots of 0.14 % of the diagonal, and a bowl of one sheet comes back as a solid with a flat top. `AddedSurfaceShare` (with `MeasureAddedSurface = true`) shows a lid as new surface. A filled gap has no sure sign ([#3719](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/3719)).
- **Only a thin skin, with most of the solid missing** (up to 98 % on a built case, 73 to 89 % on two web files). The alpha wrap got in through openings wider than alpha. The result is marked `EnclosedSpace` in `ResultLosses`; the mark also appears on usable results around enclosed air, eg a lampshade (all 5 marks among 16 wraps of random web models). Check marked results, or set `RefuseWrapMissingVolume = true` to refuse them ([#3494](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/3494)).

### Progressive Fallback Ladder

1. **Clean pass-through (`PassThroughCleanParts`, default `true`):** Clean isolated closed components (up to 64, non-touching boxes) pass through untouched (`PassedThroughTriangles`). An input that is clean as a whole (including cavities) returns immediately (`ResultPath = PassThrough`, `RepairVolumeIoU` NaN) unless `ConfigureRepair` is set (e.g., to enforce a custom `MinEdgeLengthTol`): then every part is repaired.

   Clean parts beside a broken one pass through either way. Where all that is left beside the clean parts is loose triangles that enclose nothing, the clean parts are the result, and `LooseTrianglesLeftOut` counts the triangles.
   - With such a tolerance set, look at `ResultPath`: only `Repair` has applied it.
2. **Topology-preserving repair:** Runs `MeshAutoRepair` + `MeshPostRepairCleanup`. Accepted if clean and within `MinVolumeIoU`.
3. **Exact self-intersection resolve (`UsedExactResolve`):** Runs `ExactMeshBoolean.Resolve` with `SafeRounding` (`RoundingMaxDisplacement`, `RoundingAbsoluteTolerance`, `RoundingMaxPairTests`, `StrictRounding`). Separates touching vertices if needed.
4. **Winding-number solidification (`UsedSolidify`):** Rebuilds the solid via `MeshWindingNumberSolidify` when exact resolve cannot produce a clean result or loses volume (`UsedInput` reverts to the input, using its oriented welded copy for soups/flipped meshes). Post-processing reduces the contour via localized self-intersection replay (unchecked Pass 1, then replaying from the contour with `PreventSelfIntersections` only around Pass-1 SI neighborhoods, falling back to a full checked pass if needed).
5. **Alpha wrap (`UsedAlphaWrap`):** Wraps the input via `MeshAlphaWrap` and simplifies within half the offset while keeping triangle quality `>= 0.3` (optional `AlphaWrapQualityPass`, off by default).

   Simplification partitions the wrap into 8 slabs, uses localized self-intersection replay per slab (`KeepClearOf` active on Pass 1, localized SI replay only if Pass 1 leaves SI pairs), and certifies the result globally via one-sided `MeshHausdorffDistance`; when pass 1 exceeds the bound on a subset of slabs, the deviation-bounded retry re-reduces only the failing slabs and their seam neighborhoods (falling back to full-mesh retry if needed) before re-certifying globally.

#### Hole Fill & Thin-Shell Guard on the Alpha Wrap Stage

- **Pre-wrap hole fill:** Short boundary loops on the welded surface are filled (`SimpleHoleFiller` for triangles, `MinimalHoleFill` for larger loops) before wrapping so the alpha ball does not leak inside and wrap both sides of a sheet.
- **Loop filter:** Fills loops with length `<= max(64 * Alpha, 8 * medianEdge)` and `<= 0.25 * diagonal`, and fill area `<= 0.5 * componentArea` (open sheet/bowl rims are left untouched). Inputs without qualifying loops are unchanged bit for bit. Cracks and long rims are still wrapped on both sides.
- **Thin-shell refusal (`ResultReason = ThinShellWrap`):** Refuses a wrap (`Apply()` returns `false`, keeping the clean shell in `Mesh`) if the wrapped input has a boundary, the wrap volume is `<= 2 * area * offset`, and the input's solid (points with `|winding number| > 0.6` on a `32^3` grid) has more than twice the wrap volume.
- **Missing volume (`RefuseWrapMissingVolume`, off by default):** openings wider than alpha let the wrap into the body: it then covers both sides of the surface, and the solid is gone. The thin-shell check misses that if a solid part lies beside the skin. By default such a result is a success with the mark `EnclosedSpace` ([known losses](#known-losses-of-a-result-resultlosses-marklostsurface)). With the option a wrap that leaves out more than 5 % of the input's solid is refused (`ResultReason = WrapMissingVolume`).
  - Before that it is tried with alpha and offset x2, then x4 (`WrapAlphaEscalation`). A wrap that passes at the default alpha is the same bit for bit. The larger alpha can also save an input that is refused as `ThinShellWrap` without the option.
  - `WrapMissingVolumeShare` is the measured share, with the option or with `MarkLostSurface`. It is measured along 2,304 lines per axis through the bounding box, so thin walls count with their volume. A body smaller than 5 % of all solid can still be lost, and NaN means that the input has no solid.
  - Where parts are repaired one by one (`ClusterCount`) it is the largest share of theirs with the option, and the share of the whole without it. Sheets inside a solid make the share a little too small.
  - An open cup of one sheet counts as solid inside. A wrap that covers the sheet on both sides is then refused, also where it is right: the option refuses usable results of lampshades, roofs on walls and scanned terrain.
  - Between walls that run in mixed directions the input does not say what is solid. Such points do not count.
- **Scope & limits:** Flat/slightly curved sheets and small solids pass; holed shells and deep bowls are refused. Long open tubes and half-cylinder panels enclose enough winding to trigger this guard if they reach the wrap stage (at defaults, panels are solidified first).

### Sharp Features on the Wrap (`AlphaWrapSharpFeatures`, `AlphaWrapSharpFeaturesOnSoups`)

Both options are experimental (#4500): the pass was last measured on real models in November 2026, before the corner step was added, and the soup mode has no run on real models. When repair ends in the alpha wrap, `AlphaWrapSharpFeatures = true` (off by default) snaps wrap vertices onto offset planes, creases, and 3+ plane corners before simplification (with one bounded retry round), preserving every wrap guarantee (closed, manifold, self-intersection-free, strictly enclosing; [ALPHA_WRAP_FEATURE_VALIDITY.md](../internal/design/ALPHA_WRAP_FEATURE_VALIDITY.md)).

- **Soup mode (`AlphaWrapSharpFeaturesOnSoups = true`):** Dihedral edge angles find nothing on unwelded/flipped triangle soups. Enabling soup mode extracts creases from an unoriented varifold (no connectivity needed; [VARIFOLD_CREASE_INPUT.md](../internal/design/VARIFOLD_CREASE_INPUT.md), ~7–21% extra wrap time, raising 100k-triangle CAD soup crease recall from 0.84–0.90 to 0.98–1.00). Example: `MeshRepairExample.RobustRepairKeepingCreases`.
- **Noisy soups:** On jittered soups, vertices automatically use denoised varifold planes (decided by measured noise vs. curvature, zero cost on clean meshes).
- **Limits:** 3+ plane corners snap within `CornerRadius` alphas, but acute corners (`< 60°`) or creases within `~3.5 * alpha` of a third plane can be partly missed when safety checks refuse a move. Gapped faces are found within three offsets (not placed within one). Holes wider than `Alpha` still let the wrap enter.
- **Scope:** Only affects opt-in `AlphaWrapSharpFeatures = true` (and `MeshTetrahedralization` with `CreaseAngleDegrees > 0`); defaults are bit-identical.

### Input Orientation, Nesting & Open-Sheet Handling

- **Unwelded or flipped inputs:** When an input has boundary cracks or inconsistent orientation, `Apply()` builds an oriented welded copy once (`MeshRepairOrientation.OrientComponents` + `WindingContouring.OrientedCopy`) as the reference for volume checks (`RepairVolumeIoU`, `ResultVolumeIoU`) and fallback stages (`UsedInput`). Welded, consistently oriented inputs pay only a scan.
  - Inputs whose triangles do not fit together (stored more than once, or three or more at an edge) can be read a second time. This happens only if the first result is refused or lacks more than 1 % of the input, and the second result is taken only if it is clearly better (`UsedFullReading`). A loose sheet closer than 1/10,000 of the size to a surface that is still there does not count as lacking; a thin wall that is gone does.
  - Triangles stored more than once that are the only fault of a file are dropped before any repair, also the copies that face the other way: the surface comes back as it is. If more than half of a connected surface is stored again, it can be a body stored twice, and all of it stays. The two points below are about the second reading.
  - Triangles that the file stores more than once are dropped first, to one copy (`RepeatedTrianglesDropped` counts them). Copies that face opposite ways stay where they are a sheet without thickness or the face at which two solids touch.
  - Where three or more triangles meet at an edge, eg solids that touch, no triangle is left out, and patches are turned only where that closes the surface better than the directions in the file do. If both sides of a seam fit equally well, the smaller one is turned, which can be the wrong one. If a part stays inside out and the result does not have it, `Apply()` returns `false` with `ResultReason = InsideOutPartLost`.
- **Whole-mesh orientation (`WindingContouring.OrientedCopy`):** Reverses the whole mesh when its boundary-capped signed volume (each boundary loop capped from its centroid, power-of-two frame) is negative, making orientation frame- and offset-independent even with far-apart open parts. A closed part that the open parts do not wind around keeps its direction: it is oriented for its nesting already. Flat sheets (volume zero within rounding) keep their given orientation. `MeshFidelityMetrics` turns its reference by the same rule; closed parts the open ones do not wind around keep their direction there if their volume is positive.
- **Nested closed shells (`NestingAmbiguous`, nonzero rule):** The orientation follows the nonzero winding number of the shells as given (`MeshPostRepairCleanup.OrientationFlips`, #2609): an outward shell inside another outward shell, and an inward shell inside an inward one, merge into the union; an inward shell inside an outward one is a cavity. `ComponentsFlippedByNesting` counts the shells that the old parity reading (`MeshPostRepairCleanup.FindInvertedComponents`: a shell inside an odd number of others is a cavity) treats differently (`0` for genuine inward cavities).
  - `Apply()` returns `false` with `ResultReason = NestingAmbiguous` only for an outward shell inside an outward one, if the parity reading and the union differ in volume by more than half of the union (`MeshRepairMetrics.NestingMinIoU` 0.5; a `MinVolumeIoU` below it stands, 0 or less: no check): an inner shell of more than half of the volume around it, a hollow body whose inner wall has the wrong orientation.

    The result reads as the union and stays in `Mesh`, with the inner shell still in it. The reason reads `"nesting ambiguous: an outward inner shell fills more than half of the shell around it"`.
  - Shells whose surfaces meet or overlap: a shell of the same orientation that crosses another's wall stands alone (two overlapping parts). A shell of the other orientation encloses it, as a cavity (an inward shell in an outward body, an outward shell in an inside-out body), if more than half of its surface by area lies inside, unless that holds both ways (then neither encloses the other and each stands alone). The box of the frame does not matter.
  - A shell that is cut into open pieces, eg two halves with a crack between them or the six loose faces of a box, encloses what lies in it as a whole one does: where no open piece encloses a closed part by itself, all of them together are asked. They must run outward around it, and it must lie wholly inside. The wall of a hollow in such a shell does not count for the orientation of the whole mesh either.
  - Limits of that rule: a flagged shell that touches, dents or crosses the wall of a container keeps its orientation, so an outward cavity that touches the wall of an inside-out body is reversed with the body and its scene is not the mirror of the inward one. Identical outward and inward shells with a small shell inside (the same part modelled twice) are refused, as before. Points on a wall can be decided differently in a rotated frame.
- **Nesting limits:** Where the shells of an input disagree with their own nesting (a cavity modelled with outward orientation and below half of the volume) the repair returns the solid, not the void; reverse such a shell explicitly. On unwelded soups, per-component orientation follows the larger patch, so a mostly-reversed cavity can trigger `NestingAmbiguous`.
- **Small bodies that the grid loses (`BodiesPutBack`, `BodiesLost`):** `Solidify` and the alpha wrap see nothing thinner than about a cell, so a small body with thin walls in the hollow of another part, or between other parts, can lose walls or vanish. After these stages `Apply()` samples points in the solid of each closed body of the input (the 1000 largest).
  - A body of which the result lacks more than 5 % goes back as the input has it, with its own hollow spaces, in the place of what the grid had left of it. Bodies that the grid has joined to it go back with it. The result keeps this only if it stays clean and closed.
  - `BodiesLost` counts the bodies of which more than half is missing and that could not go back, eg one that crosses itself. They also set `Losses.Body` in `ResultLosses`; `Apply()` still returns `true`.
  - Limits: open parts and thin walls of a larger connected part are not covered (see `ResultLosses`), and `MinVolumeIoU = 0` switches the step off with the other loss checks.
- **Separate parts that are not as they were (`PartsChanged`):** the lengths of a repair go by the largest part of a file, so a far smaller part with wider cracks can come out flat or cut in half. `PartsChanged` counts such parts, each once, and `Apply()` still returns `true`. A part of which less than three quarters are left (`ShrunkPartShare`) sets `Losses.Body` in `ResultLosses`, unless lost surface is named there; a very thin part or gap is described below. Repair such a part by itself. Only with `MarkLostSurface` (on by default). Sheets, open bowls and parts whose box meets another part of the result are not asked for remnants. `0`: none found; `-1`: not measured.
  - Not found, although much of it is missing: a body inside a hollow space whose wall is there, a part with some triangles turned the wrong way, and a part whose shattered remnant has as much volume as before.
- **Hollow spaces (`HollowSpacesPutBack`, `RefuseFilledHollows`, default `true`):** A hollow space is a shell inside the solid that runs against it, closed or with holes, read from the input as given and from its welded, oriented copy. After the stages, `Apply()` checks at sampled points whether the result fills one.
  - The wall of a filled space goes back into the result as the input has it: a clean closed wall unchanged, another one repaired on its own. The bodies of the input inside the space go back too. The result keeps this only if it stays clean and closed, otherwise the walls are tried in smaller groups (at most 128 tries). A solid part of the input that goes through the wall, eg a pillar from floor to ceiling, stays in the space.
  - A try that loses a body in the space is not taken, also if the body is stored twice, with two sides, crosses another one or has a thin wall. In doubt the space stays filled, and is refused.
  - A wall that meets the surface around it in the input too, eg a dent whose top lies in the plane of the face, is cut out by an exact boolean. The faces of the wall in that plane are moved out by about 1e-9 of the size first, so that rounded coordinates leave no thin films there.
  - A space that stays filled (its wall crosses the result of a coarse fallback, or cannot be closed) makes `Apply()` return `false` with `ResultReason = HollowFilled`; the result stays in `Mesh`. `HollowSpacesFilled` counts them.
  - Under a hole of the body around it the winding number does not say clearly whether a wall belongs to a hollow space. If the wall runs inward, it is that of a hollow space or a body that is inside out in front of an open surface. The result has one of the two, `WallsUnderAHole` counts it, and `ResultLosses` has `UnclearHollowSpace`. Not in an alpha wrap, which has solid around every wall.
  - A gap that is nowhere thicker than 1/100,000 of the body around it (0.001 mm in a body of 100 mm) is at rounding level: it is counted (also in `ThinHollowSpacesFilled`), but does not refuse the result. The thickness is measured at sample points, so a gap that comes to a point can be up to about twice as thick at its thickest place. The body is the connected part of the result that fills the gap, so a separate part far away changes nothing.
  - `RefuseFilledHollows = false` only reports the count. Use it where the outside alone matters, eg for a print.
  - An inner shell that runs the same way as the solid around it is no hollow space (the nonzero rule above). If the result fills one, `UnclearShellsFilled` counts it, without a refusal. The same holds where the file as given is solid twice (winding number 1.5 or more) and only its welded, oriented copy is empty.
  - A wall in several bodies together, eg across the joint of two that touch, is that of a hollow space or a body that is inside out; the file does not say which. Mostly the result is solid there. `WallsAcrossBodies` counts such walls, and `ResultLosses` has `UnclearHollowSpace`. If you know that one is a hollow space, unite the bodies around it first.
  - *Limits:* where the wall itself is cut into open pieces and also runs the wrong way (outward), its space can be filled without a count.
  - *Limits:* a wall whose triangles fall into many loose pieces has no shell to judge, so its space can be filled without a count. A space that is open through two walls of a body (a drilled hole) is part of the outside, not a hollow space.
  - *Limits of the reading:* a body stored with two sides (a second shell on its surface that runs against it) is no hollow space. The winding numbers of two hollow spaces that cross each other, or of one stored twice, are not 0 inside, so they can stay filled without a count.
  - A cancel during this step returns `false`, as in every stage.
- **Completion of a refused result (`SolidifyResolved`, `LostPartsPutBack`):** Before `Apply()` returns `false`, it completes a result that only lacks separate parts, or whose only defect is that the grid contour of the solidify crosses itself. A result that is accepted without this step is not touched by it.
  - The crossings are resolved exactly (with `ExactResolve` and `CheckSelfIntersections` on), and sheets that only touch are moved apart by `1e-4` of the size. The volume may change by 1 % at most; the rest of the surface keeps its triangles. `SolidifyResolved` says that it ran.
  - An input with triangles stored twice, or with three or more at an edge, is read in two ways. If both results are refused, both are completed and the better one is returned. It is refused when it lacks or adds more than 5 % of the input's solid.
  - A missing part that is a solid is repaired by itself and put back; `LostPartsPutBack` counts these. Its triangles that are too small for the check of the whole model are collapsed, within `MinVolumeIoU` of its own volume. A part with a hole of more than a quarter of its area, a sheet or the wall of a hollow space is not put back.
  - The completed mesh passes every final check again. If one refuses it, the first refusal stands. The exception is a result that still lacks only open parts: `Apply()` is `false` (`LostFarOpenPart`), but the more complete mesh stays in `Mesh`.
- **Inside-out inputs (`CheckInsideOut`, default `false`):** The nonzero rule reads the shells as given, so an outward cavity that dents the wall of an inside-out body is reversed with the body and lost, where the mirror keeps it (one that lies in the body and only touches its wall is cut out again, see above).

  With `CheckInsideOut = true`, `Apply()` first reverses an input that is inside out as a whole (the signed volume with open loops capped is negative, as `OrientedCopy` decides; a tie does not count), so the repair is that of the mirror and the result is outward. `InputReversedAsAWhole` reports it. A failed `Apply()` that leaves the input in `Mesh` leaves it as given.
- **Zero-volume pseudo-solids before exact resolve (`ThinComponentsRemoved`, `ThinComponentsArea`):** Closed resolve-input components with mean thickness `2|V|/A < 1 ulp` of their largest coordinate are removed unless they retain an exclusive vertex from a qualifying input component (closed, or open with non-zero capped volume / unwalkable boundary). Nothing is removed if all triangles would vanish. Set only when exact resolve produces the result.
- **Flat crossing sheets in the volume reference:** Flat open sheets (numerically zero capped volume) with vertices both inside (`winding > 0.75`) and outside (`winding < 0.25`) another component's solid—and fewer than half their boundary vertices on another component—are excluded from the volume reference so crossing flat sheets do not reject a clean exact resolve. *Limit:* a flat face of a gapped soup crossing another solid is excluded too; two crossing flat sheets crossing no solid keep their wedge.
- **Curved open sheets on a solid:** Qualifying open components crossing a closed solid (`winding > 0.75` and `< 0.25`) are deterministically capped from each loop's centroid before repair when the cap passes exact degeneracy and intersection checks (skipped for standalone open parts, 3-vertex loops, detached solid patches / unwelded seams, or when `RepairF` / `ConfigureRepair` is set). Volume checks read the capped input; `LostArea` reads the original input; caps remain in `Mesh` on refusal/cancel.

### Multi-Part Scenes, Clusters & Diagnostics

- **Small inputs:** Inputs below 64 triangles derive wrap `Alpha` from `max(diag / WrapRelativeAlpha, medianEdge / 4)` to avoid huge wraps on simple shapes.
- **Input as given:** the volume checks compare a result with the library's reading of the input (welded, re-oriented, copies of triangles dropped). Where every exact attempt is refused only for that, the first that passes the same checks against the input as given is accepted before `Solidify` and the wrap. Its closed parts are oriented by the input as given as well, which keeps a cavity that the library's reading would fill.
  - A result the reading accepts comes first and is the same with the option off.
  - It stays refused if it lacks a connected part, fills a cavity of the reading, or lacks a part that is inside out in the input.
  - `AcceptedAsGiven` marks such a result. `RepairVolumeIoU` is then the IoU with the input as given; `ResultVolumeIoU` stays the one with the reading, so it can be low.
  - An outward shell inside another one is solid in both readings: a cavity whose wall has the wrong orientation is filled. `false`: only the reading counts.
- **Exact result kept (`KeepExactOnLoss`, off by default):** the volume of an open input depends on how its holes are closed, so the volume check can refuse the right exact result, and `Solidify` then loses walls thinner than its cells. After `Solidify` or the wrap, the refused exact results are measured against the input. The one that lacks least is the result if it lacks at most 1 %, or at most half as much as the other.
  - **Not every filled space is reported:** the exact result can close an opening in the wrong place, eg with a sheet across half of a slot, and `ResultLosses` names it only where the file closes that space on all sides (`DividedSpace`, below). Of 33 real models whose result the option changed, 2 had this (#3248). `ExactKeptOnLoss` says that the exact result was taken: look at such a result before you use it.
  - It must not have more surface that is not the input's (caps of holes), keep fewer walls inside the solid, lack a separate part, fill a hollow space, or leave the loop of a part that crosses itself empty where the other is solid.
  - Nor may it have solid where the other result has none and the input's winding number is below 0: a hollow space whose wall has holes and repeated triangles. Such a space with a winding number below about -3/4 cannot be told from a part that is inside out. And it may not lack more than a fifth of the solid of one part of the other result where the input has solid, too.
  - `ExactKeptOnLoss` marks such a result; what it still lacks is in `LostSurfaceShare` and `ResultLosses`. Behind a badly damaged wall thinner than about two cells of the grid a hollow space can still be filled; if it is large, `ResultLosses` has `OpenSpaceFilled` (below). `false`: the result of `Solidify` or the wrap stays.
- **Very many crossing triangles (`ExactResolveMaxPieces`, off by default):** above `ExactResolveMaxPairs` (200,000) crossing pairs the exact resolve is skipped, and `Solidify` can lose walls thinner than its cells. With a budget such as 2,000,000 the resolve runs after all if its arrangement has at most that many pieces.
  - Of 9 web models within that budget, thin walls came back on 4, on one of them only with `KeepExactOnLoss = true`: the volume check can still refuse the exact result of an open input. No result got worse. The repair took about twice as long, on the largest one 11 minutes and 14 GB.
  - Where the budget is exceeded the result is the one without the option.
- **Open inputs and parts that cross themselves (`ResolveOpenInputs`, off by default):** where every exact attempt is refused, the exact resolve runs once more before `Solidify` and the wrap, with two other rules.
  - Nonzero winding rule: a strip twisted like a figure eight encloses one region the right way round and another inside out. Both are solid; without the option only one is kept. Cavities stay empty. Where it is not certain whether a part that crosses itself is the wall of a cavity or a body (it lies in a cavity, or sticks out of a body), the attempt is refused and the result without the option stands.
  - The volume check judges a point only where the input decides: solid from a winding number of 3/4 on, empty up to 1/4. Near a hole the input does not say what is inside, and the hole fill does.
  - The result is refused if it differs by more than `1 - MinVolumeIoU` elsewhere, cuts more than 3 % from the solid of winding number 1/2 (a hole fill that caves in), lacks a connected part or fills a cavity.
  - It also runs where an earlier exact result was accepted but lacks more than 0.1 % of the input's surface on the outside, and replaces it only if it lacks at most half as much. Every other earlier result is unchanged.
  - `ResolvedOpenInput` marks such a result. `ResultVolumeIoU` still counts all points and positive winding numbers only, so it can be low.
- **Bodies with an inside-out part joined to them:** the resolve keeps only the part that runs the right way round, eg half a body, and the result is marked (`Losses.OuterSurface` in `ResultLosses`). Such an exact result is repaired once more by the nonzero winding rule of `ResolveOpenInputs`.
  - The new result is taken if it passes the same checks and lacks at most half as much surface; `ResolvedOpenInput` marks it. It costs about the time of the repair again, for the marked exact results only; every other result stays bit for bit.
- **Raw input reference (`RawInputReference`, off by default):** the volume checks judge the result against the input itself (its oriented copy, flat open sheets left out), not against the library's reading of it (welded within a hundredth of the shortest edge, nested shells merged by the nonzero rule). Where the reading drops duplicate or collapsing triangles that the exact result keeps, the default check can refuse an exact result as lost volume: on 154 Thingi10K fallbacks to `Solidify`, 64 then end as a clean `ExactResolve` (#2919).
  - Each attempt is judged against its own input copy: the repaired rest of a pass-through of clean parts against the rest, not the whole input.
  - An unwelded soup is judged by its own winding number, which cancels at flipped faces (#1548): the option suits welded inputs. `ResultVolumeIoU` is still measured against the welded solid.
  - A result that keeps an inside-out shell of the input is not refused by it.
- **Lost components (`MinVolumeIoU > 0`):** Returns `false` (result kept in `Mesh`) if a separable part is dropped (`LostFarPart`, `LostFarOpenPart`, `LostSeparatePart`, `LostHollowSpace`). `LostParts` then lists these parts: triangles in the input, box, share of the area, and if it is open or a hollow space. Remove or thicken those that you don't need as solids.
  - It is filled after any `false` that leaves a result, if the input has separate parts (`LostPartsSearched`). It is not a list of all losses: pieces of fewer than 4 triangles, pieces close to the result (a quarter of their own diagonal) and pieces whose box touches another component's box can be gone without being listed.
  - **Retry at a coarser alpha (`WrapLostPartRetry`, off by default):** when the final check refuses an alpha wrap as `LostFarPart` (a part covered by less than half of its solid: holes wider than alpha let the wrap into it), the stages run again with alpha and offset x2, then x4; the first result that passes the check is returned (`WrapAlphaEscalation` = 2 or 4), otherwise the outcome of the default alpha stands (a failed or cancelled retry leaves the instance as without the option).
    - A retried result is coarser (offset and alpha x2 or x4, larger Hausdorff distance to the input; 170991: 0.0142 of the diagonal); only `WrapAlphaEscalation` tells it from a default result. A wrap that passes at the default alpha is untouched ([ALPHA_WRAP_LOST_PART_RETRY.md](../internal/design/ALPHA_WRAP_LOST_PART_RETRY.md)).
- **Scale disparity (`ScaleDisparity`):** Returns `false` when tiny far-apart parts cause the global degenerate-area threshold (`1e-12 * diag^2`) to engulf real triangles.
- **Coarse wrap guard (`WrapTooCoarse`):** For 2–64 components whose combined AABB diagonal is `> 13×` the largest component's diagonal (with `MinVolumeIoU > 0`), a wrap is accepted only if `UsedAlpha + UsedOffset <= 0.05 * largestComponentDiag`; otherwise `WrapReason = WrapTooCoarse` and solidify is judged instead (including small-input wraps). Raise `WrapRelativeAlpha`, leave `ExactResolve` on, or rely on cluster repair below.
- **Per-part solidify/wrap guard (`SolidifyTooCoarse`, `WrapPartNotKept`):** With `MinVolumeIoU > 0` (2–4096 components), separable parts smaller than `16` coarse cells (`UsedCellSize * RefineFactor`, or `UsedAlpha` for wrap) are checked individually. Merging two parts or deviating in volume by `> 25%` plus open-part cone-cap uncertainty refuses the stage (`SolidifyReason = SolidifyTooCoarse` / `WrapReason = WrapPartNotKept`).
  - `SolidifyTooCoarse`: the wrap then runs; if it is not taken either, `Apply()` is `false` with `ResultReason = SolidifyTooCoarse` and the solidify result in `Mesh`. `WrapPartNotKept`: the wrap is not taken and the solidify result is judged as when the wrap fails (`Apply()` is `true` only if the finished solidify is clean and not coarse; otherwise `false` with `ResultReason = SolidifyReason`).
- **Cluster-by-cluster repair (`ClusterCount`, `Clusters`, `ClusterStop`):** If whole-scene repair fails (e.g., `ExactResolve = false` on far-apart parts) and the input splits into 2–64 padded-AABB clusters, each cluster is repaired independently in the scene's working frame and joined. Aborts (keeping the whole-scene outcome and setting `ClusterStop`) if any cluster fails, overlaps another cluster's box, creates whole-scene degenerate triangles, produces an unclean union, or exceeds the deterministic counted-work budget (~6 s + one cluster).
  - The wrap of a cluster stops early once it needs more Steiner points than the counted-work budget left allows (about 18 units per point; the simplification is not run): the attempt ends with `ClusterStop = WorkCap`, and that cluster's `Clusters[i].ResultReason` is `wrap stopped: its result is above the counted work bound of the per-cluster repair`. A wrap whose raw result fits the budget is not stopped as long as it has at least 1.8 result triangles per Steiner point (1.95 to 2.0 measured).
  - Cluster boxes are padded by 1e-3 of their diagonals, so a rotation can merge or split clusters near that padding. When the attempt stops, `ClusterCount` is 0. With clusters, `ResultPath` is the most demanding stage over them and `UsedSolidify` / `UsedAlphaWrap` / `UsedExactResolve` / `UsedInput` are set if any cluster used them, while `Solidify`, `AlphaWrap`, `SolidifyReason` and `WrapReason` stay those of the whole attempt: `Solidify.Result` is then not the result.
- **Certified empty-rest volume cover:** `MeshRepairMetrics` builds an outward-rounded solid-angle empty-rest certificate (`VolumeEmptyRestCertificate`, [VOLUME_EMPTY_REST_CERTIFICATE.md](../internal/design/VOLUME_EMPTY_REST_CERTIFICATE.md)): winding-closed components keep their exact triangle AABB (`r = 0`), while open components receive outward-rounded solid-angle halos (tightened by Stokes boundary-cap cones when smaller than surface area) keeping `|w(p)| <= 0.40 < 0.50` outside the cover.
  - Sparse scenes above 64 components sample the certified cover directly via `O(log C)` component-box CDF sampling (or certified `SampleStrata` with exact zero rest weight when boxes overlap heavily), enabling early stops on sparse scenes while keeping `SampleStrata` ([VOLUME_CHECK_SAMPLING.md](../internal/design/VOLUME_CHECK_SAMPLING.md) §6) as fallback when the cover fills most of the scene box.
- **Lost and added volume in one run:** with `ResultVolumeSamples` above 0 (100,000: to about 0.001), a successful `Apply()` returns `MeasuredVolumeIoU`, `ResultVolumeMissing` and `ResultVolumeExtra`: the figures of `MeshRepairMetrics.VolumeIoU` for input and result, from the search trees the repair has built already. `ResultVolumeIoU` stops as soon as the result is clearly close to the input, so it says less. Off by default; it changes no result.
- **Closed-component volume reference:** If the oriented copy still has no solid but the input contains non-zero-volume closed components, `MeshRepairMetrics.VolumeIoU` / `VolumeIoUAtLeast` and `RepairVolumeIoU` / `ResultVolumeIoU` report `1 - missingShare` on those closed components (excluding cavities enclosed by open shells with `|winding| > 0.5`; `MeshFidelityMetrics` leaves IoU `NaN` and reports `VolumeMissing`).
- **Distance of the result to the input (`MeshFidelityMetrics`):** The certified Hausdorff distance result -> input is no tight fidelity bound. It includes the hole caps over open inputs (a closed result must cap them), the fills of `CutOrientationSeams` (an input with orientation seams is cut open and the cut sides are filled) and the fixes of degenerate triangles in `MeshPostRepairCleanup` (a needle flip or collapse can span the needle's neighbourhood). The exact resolve adds no surface far from the input.
- **Measured distance on closed inputs (Thingi10K, 3103 models):** median `5.6e-6` of the diagonal, above `1e-3` on 38 models (21 of them Solidify, approximate by design), maximum `1.4e-2` (`888456`); the 16 ExactResolve ones above `1e-3` keep a volume IoU of at least `0.992` where it is measured.
- **Stage reporting:** Inspect `ResultPath`, `FallbackReason`, `ResultReason`, `ResultVolumeIoU` (opt-in `MeasureResultVolumeIoU`), `PhaseMilliseconds`, `ExactResolveRoundsUsed`, and `NotCleanReason(mesh)`.

### Lost-area report (`MeasureLostArea`)

Because `MeshRobustRepair` outputs a clean solid, it intentionally drops interior walls, contact faces, contained parts, and protruding open sheets. Setting `MeasureLostArea = true` (off by default) measures how much input surface is absent from the result without changing `Apply()`, `ResultReason`, `Mesh`, or any other output bit for bit.

- **Sampling & metrics:** Samples each non-degenerate input triangle at 1–16 sub-triangle centroids (~500k base budget, scaled up to 1024 for oversized triangles) and queries nearest distance to the result (`MeshBatchQueries.NearestPointBatch`, deterministic across threads). Reports `LostArea` (caller units²), `LostAreaShare`, `LostTriangleIds` (>50% samples lost; copy input first because `Mesh` is modified), `LostAreaMaxDistance`, and `UsedLostAreaTolerance` (`NaN` / empty if off, empty, or cancelled).
- **Derived tolerance (`LostAreaTolerance`, `0` = derived):** `max(stageTerm, roundingBound) + 64 ulp` of the largest coordinate (query error floor, keeping identical results at 0 loss; scales bit-for-bit under `2^k`):
  - **Solidify:** `2 * Solidify.UsedCellSize * RefineFactor` (coarsest contour cell).
  - **AlphaWrap:** `2 * AlphaWrap.UsedOffset` (or `max(2, 1 + WrapTargetMaxDistance) * UsedOffset` with `WrapTargetTriangles`).
  - **Rounding bound (all paths, `MeshRoundingRepair`):** `max(RoundingMaxDisplacement * largestCompDiag, 256 * ulp(maxCoord), RoundingAbsoluteTolerance)`. Non-finite/negative rounding settings count as `0`.
- **Blind band (lower bound):** Surface within the tolerance counts as present (~`1.6%` of `D` at `SolidifyResolution = 128`, ~`0.067%` of `D` at `WrapRelativeOffset = 3000`, `1e-5 * D` otherwise). Treat `LostArea` as a lower bound on removed surface.
- **Lost outside the solid (`LostOutsideArea`, `LostOutsideShare`):** Subset of `LostArea` where the result's generalized winding number (`DMeshAABBTree3.WindingNumber`) is `<= 0.5`. Separates intentionally dropped interior walls (typically `<= 1.3%` outside share) from lost exterior geometry or protruding sheets ([ROBUST_REPAIR_AREA_LOSS_2026-11.md][o1]).
- **Interpreting & cost:** A large `LostArea` alone does not imply damage (an interior wall removed by design reads as lost area); combine `LostOutsideShare`, `LostTriangleIds`, and `ResultVolumeIoU`. Off by default because it adds an input copy, AABB tree, and batch queries (~14–110% overhead in `benchmarks/LostAreaBenchmark`; slow on non-closed results because winding cannot shortcut).
- **Example:** [MeshRepairExample.cs](../examples/MeshRepairExample.cs) (`LostAreaShare`).

### Known losses of a result (`ResultLosses`, `MarkLostSurface`)

`ResultLosses` is a set of flags that says what the result in `Mesh` is known to have lost of the input. It is set after a successful `Apply()` and after a false one that leaves a result; the reason of a false `Apply()` stays in `ResultReason`.

`OuterSurface` and `OpenSurface` come from `MarkLostSurface` (on by default; `false` saves its time) and are set where more than 1 % of the input's area (`LostSurfaceMarkShare`) is gone: outside the result's solid and farther from it than 0.1 % of the diagonal of the input's largest part (`LostSurfaceMarkTolerance`). `LostSurfaceShare` is the share of both together, `NaN` if not measured.

- **`OuterSurface`:** the surface bounded a solid, and that solid is gone too. The typical case is a thin wall that the grid of the solidify fallback does not resolve. Surface that the grid only moved is not counted.
- **`OpenSurface`:** the surface bounded no solid, eg an open sheet or a fin (`LostOpenSurfaceShare`). No closed result can keep it as it is; give it a thickness first if it is needed.
- **One piece that is long enough:** both are also set where a single connected piece that one can see from outside is gone and 5 % of the input's diagonal long or more (`LostPieceMarkLength`), eg the flap of a pocket, however small its share of the area. `LostPieceLength` is the length of the longest one, as a share of the diagonal. It counts what lies farther than 0.2 % of the diagonal from the result, and 0.75 % at its deepest. Where a sheet and a piece of a solid are both gone, only the longest piece is named; a shorter one shows only in the shares.
- **`NarrowSpace`:** the same for a piece of the surface that is now inside the solid, because the space in front of it was filled, eg a ring that became a plug (`FilledPieceLength`). Also what one saw through an opening that the repair closed. Only surface with solid on one side and empty space on the other counts, and only in results that keep the triangles of the file (not after the grid step or the alpha wrap); `LostSurfaceShare` does not include it.
- **Smaller pieces of a solid:** in a result of any step but the alpha wrap, `OuterSurface` is also set where a piece of the solid's surface is gone that is one grid cell long or deep (the diagonal / `SolidifyResolution`, 0.8 %), eg a corner that a hole fill cut off or a bar that passed between the nodes of the grid step. `LostSolidLength` is the longest one, as a share of the diagonal (`NaN` if not measured, eg in a refused result). Where the file is open, only surface counts that clearly has solid on one side and none on the other. A part that is stored inside out counts as a solid.
  - An open sheet close to a hole or to turned triangles of a body can read like that body's wall. A sheet that is no part of a body sets `OpenSurface` instead.
- **Thin parts:** a closed part thinner than 1 % of its size that lost more than 5 % sets `OuterSurface`, a thin gap that was filled so far `NarrowSpace`, however small it is (`PartsChanged` counts them too; not asked after the grid step or the wrap). Usually a pin so thin that its ends are too small for a clean mesh of the size of the whole: they come out pointed. Repair such a part by itself.
- **`ThickenedSurface`:** more than 1 % of the input's area was surface without a solid on either side, eg a flat sheet beside a solid, and the grid step or the alpha wrap made thin plates of it (`ThickenedSurfaceShare`, `NaN` if not measured). The plates are thinner than most uses need: remove such surface or give it a thickness before the repair. Smaller shares are only in the number. The same mark is set where `WrapInput` wrapped the file as it is.
- **`DividedSpace`:** a space that the file closes on all sides is partly solid in the result, a shape that the file has under no reading. The typical case is a block with a notch that has its own walls and, over it, the faces of the whole block: nothing in the file says whether the notch is solid, and the result fills a part of it.
  - `DividedSpaceShare` is the smaller part of such spaces relative to the volume of the result (`NaN` if not measured, eg for an input that was closed, or where `WrapInput` wrapped the file as it is). So much is wrong at least, whether the space is meant solid or empty. Above 1 % the mark is set.
  - A lid counts as joined to the walls of its notch up to a gap of 2e-4 of the model's size. With a wider gap the file does not close the space, and a notch that is filled partly has no mark.
  - Also marked: a pipe without its lower end that stands in a closed cup above the floor. The file closes the space around it on all sides, though closing the pipe is a right reading.
  - Decide what the file means: remove the walls of the notch, or the faces over it, and repair again.
  - A surface that closes an opening of the file is none of this, also where the opening is in the wall of a hollow space. An opening counts as such where most of the rim of the new surface runs along free edges of the file.
- **`EnclosedSpace`:** more than 5 % of the space that the input's surface encloses is empty in an alpha wrap (`WrapMissingVolumeShare`). The file does not say which of two cases it is, so look at the result. In 16 wraps of random web models it was the second case each time the mark was set (5 of 16).
  - The space was solid: the wrap went in through openings wider than alpha and left only a skin of the body. A smaller `WrapRelativeAlpha` (a larger alpha) closes wider openings, and `RefuseWrapMissingVolume` tries that and else refuses the result.
  - The space was air, eg in a lampshade or under a roof on walls: the result is right.
  - Not seen in a file with many turned triangles: the surface then does not say reliably what is inside, so a hollowed-out body can stay without the mark, and its share reads too low.
  - Only the number is set where the wrap of the file as given took the place of the repair (`InputWrapReason`): such a result is a skin around the surfaces in any case.
  - Where more than half of the input is surface without a solid (`ThickenedSurfaceShare`), eg a scanned terrain, the large sheets do not count for the mark: what their relief encloses was no body. An emptied building that stands on the terrain as a part of its own is still marked; one that is joined to its ground is not, so look at the number there.
- **`OpenSpaceFilled`** (only with `ExactKeptOnLoss`, not part of `MarkLostSurface`): more than a tenth of the result's solid (`OpenSpaceMarkShare`) lies where the winding number of the input decides nothing (between -1/2 and 1/2), and the result of `Solidify` or the wrap was empty there. Mostly the exact result closes an opening in another way; it can also be a filled hollow space with a badly damaged wall. Look at such a result where hollow spaces matter.
- **`UnclearHollowSpace`** (not part of `MarkLostSurface`): the input has a closed wall that is that of a hollow space or a body stored inside out, and does not say which: one that lies in several bodies together (`WallsAcrossBodies`), or one that runs inward under a hole of the surface around it (`WallsUnderAHole`). The result has one of the two: look at it where that matters.
- **Difference to `MeasureLostArea`:** the derived tolerance there is two grid cells after a solidify, so a thin wall next to kept surface reads as present. The mark uses one tolerance for every path. The two switches do not affect each other.
- **No mark does not mean that nothing is lost.** Not seen are: losses below 1 % of the area whose longest piece is below 5 % of the diagonal, even if they are whole small parts or many of them; relief on a thick body that is lower than two cells of the grid (or the offset of the wrap) after such a stage; walls closer than the distance above to other kept surface; dropped interior walls; filled hollows and added volume; and a solid of less than 5 % of all solid that an alpha wrap hollowed out while its surface is still there. Compare volumes (`MeasureResultVolumeIoU`) where that matters.
- **It does not change success, unless much is gone** (`MaxLostSurfaceShare`, next section). `Apply()` stays true, so look at `ResultLosses` where a missing wall matters. A finer grid (`SolidifyResolution`) or a thicker wall can keep it. `SolidBooleanPipeline` does not measure it when it repairs its inputs.
- **It does not say which result would be right.** In a file whose triangles disagree in orientation, a wall can count as an open sheet; so can a wall thinner than about 2e-9 of the scene's diagonal, beside a very far part.
- **Cost:** about 5 % of the repair's time (median of 120 real files; one in ten above 15 %, and a clean input that is passed through takes about a quarter longer, a few ms), a copy of the input and one lost-area report for the triangles that are not in the result unchanged. `Mesh` and the other outputs are bit for bit the same with and without it, and `ResultReason` where nothing is refused. A cancel during this report ends only the report: `Apply()` keeps its value and `LostSurfaceShare` is `NaN`.
- **Example:** [MeshRepairExample.cs](../examples/MeshRepairExample.cs) (`RepairAndCheckWalls`).

### Refused where much surface is gone (`MaxLostSurfaceShare`)

A result that lacks more than 10 % of the input's surface is no repair of it: `Apply()` returns `false` with `ResultReason = SurfaceLost`. The result is clean and stays in `Mesh`, with its marks, so you can look at it. `MaxLostSurfaceShare` (default 0.1) is the limit; `1` accepts every loss.

- **What counts as gone (`GoneSurfaceShare`):** surface outside the result's solid and farther from it than 1 % of the diagonal of the input's largest part (`GoneSurfaceTolerance`), or than a cell of the grid if that is more. Surface that the repair moved a little is not gone, although `LostSurfaceShare` can count it.
- **Of what it is a share:** of the input's surface that the result could show. Triangles with the same three corners count once, because many files store a sheet with both sides or a body several times. Surface deep in the result's solid, eg a body inside another one, does not count.
- **When it is asked:** last, for a result that would be a success, after every attempt that may replace it. `GoneSurfaceShare` is only measured where `LostSurfaceShare` is above 1 % (or above the limit, if that is less), and `NaN` otherwise. It needs `MarkLostSurface`; a cancel during the question ends it, and the result is accepted.
- **Typical cases:** a file of sheets of which the grid keeps the few places that lie close together, a box with a large fin that no solid can keep, and a file that contradicts itself so much that a whole body is missing.
- **What to do:** give the sheets a thickness or remove them, repair with a finer grid (`SolidifyResolution`), or take the wrap of the file as it is (`WrapInput = SurfaceFilesAndFailures`; `NextStep` names it where it can help).
- **Not covered:** filled spaces, added volume, and `SolidBooleanPipeline`, which checks its repaired inputs in its own way.

### How much surface is new (`MeasureAddedSurface`)

`MeasureAddedSurface = true` (off by default) sets `AddedSurfaceShare`: the share of the result's area that lies farther than 0.5 % of the diagonal (`AddedSurfaceTolerance`) from the input, eg the lid over an opening. It changes no result. The number describes and does not judge: a closed solid needs new surface wherever the input is open, and whether a lid belongs there depends on the object.

### How much was closed with a guess (`LargestHoleFillShare`)

`HoleFillCount` and `LargestHoleFillShare` say how many hole fills are behind a result and how large the largest one is, as a share of the surface. A wide hole has many possible fills, so a large share is worth a look. They cover the fills of the repair step, also in a solidify made from its mesh, and the lids put on curved open sheets. What the solidify or the wrap close by themselves is not counted; where the result is made that way from the input, the share is NaN and a count of 0 means "not known". `MeshAutoRepair` has the same as `HoleFillCount` and `LargestHoleFillArea`.

### Was a large open space filled (`MeasureFilledSpace`)

`MeasureFilledSpace = true` (off by default) sets `FilledSpaceShare`: the share of the input's area in front of which a large space, open to the outside in the input, is solid in the result, although its opening was no hole in the surface. It changes no result.

- **What it finds:** eg an attic of thin roof sheets, open between the beams, that came back as a solid block; a door or a cup that was closed.
- **What does not count:** a hole that was closed from open edge to open edge, as in a scan without a base: at least 75 % of the rim of the new surface (counted in mesh edges) lies at open edges. A false floor that ends partly in the middle of walls counts, also where the rest of its rim runs along the edges of other sheets.
- **What it cannot tell apart:** a roof over walls, whose attic is air, and a body stored without its underside that stands on legs or a wide post, which should be solid. Both have the same shape, so a right solid of the second kind counts as filled too.
- **What it cannot see:** gaps narrower than 1.5 % of the diagonal, rooms without any opening, and a body that was emptied.
- **Single sheets:** a space whose opening ends in open edges counts as a closed hole, also when all of the space behind it was filled, eg a cup of single sheets. For such models 0 means little.
- **Many bodies:** all lengths and the share refer to the whole file. Among many bodies, or beside one stray triangle far away, a filled body gives a small number or 0; then measure the bodies one by one.
- **How to read it:** 0 for most results. From about 0.001 on, look at the result; the finer the opening, the smaller the number. It is a hint and no proof.
- **Cost:** about 0.1 to 1.5 s on files of up to 50,000 triangles: little beside a grid or wrap, a good part of a quick repair.

### Try again where surface was lost (`RepairLostSurface`)

`RepairLostSurface = true` (off by default) acts on a successful result that `ResultLosses` marks; it measures the mark itself. Every other result stays bit for bit as it is. Two more attempts are made, and `LostSurfaceAttempt` says which one gave the result:

- **`WithoutVolumeCheck`:** the repaired or exactly resolved mesh that the volume check had refused. It keeps the triangles of the file.
- **`WrapOfInput`:** the alpha wrap of the input as given, not of its repaired copy, which can lack triangles already. Needs `AlphaWrapFallback`. A wrap that leaves out more than 5 % of the solid is made again with alpha x2 and x4.

An attempt replaces the result only if all of these hold; if both attempts pass, the one with the smaller sum of the shares wins:

- **It is clean and loses at most half as much surface.** Inner walls that end up inside the solid, eg of a room or a bore that was filled, count as lost.
- **It is at most 1 point worse** in each of four shares of the whole input: missing solid, filled empty space, buried inner walls, added surface.
- **What the first result has right stays.** Its surface that lies on the input with empty space in front must be within 3 alphas (1 % of the diagonal by default) of the new surface, at every sample. No part of it may be emptied, and no gap, hole or hollow beside it filled. This protects small parts beside large ones.

A result that was taken can carry `NarrowSpace` for one more reason: gaps of the input narrower than alpha, eg between two walls or ribs, are filled. It is set where more than 1 % of the input's surface (`LostSurfaceMarkShare`) is buried deeper than 0.2 % of the diagonal.

- **How often it helps (12-2026, few models):** of 10 new web models that ended in the grid fallback, 8 had lost surface. The option replaced 4: 3 became right and 1 better but in doubt, none worse (blind judge, with cross-sections). The other 4 kept their marked result, so check `ResultLosses` also with the option on.
- **Not protected:** holes narrower than alpha in a plate thinner than about 1 % of the diagonal can be filled without a flag.
- **Limits:** a wrap has many more triangles (about 10,000 to 200,000) and rounds edges by its offset. A closed room behind single sheets, eg windows, is filled by a wrap, so there the first result stays. A part that is inside out and overlaps another part reads as a hollow; that also keeps the first result.
- **Cost:** one to three times the time of the repair again, only for the marked results.
- **Example:** [MeshRepairExample.cs](../examples/MeshRepairExample.cs) (`RepairKeepingWalls`).

### A solid around the file where no repair works (`WrapInput`)

About a quarter of web models are no solids but surfaces without thickness: stage sets, rooms, scans of terrain. No repair can restore a solid that was never there; the grid fallback keeps a few places and loses the rest. Other files have openings too wide for any repair. `WrapInput` takes the alpha wrap of the file as it is instead, by default only where the grid step filled a large open space, eg the attic of a house:

| Setting | Wrapped |
|---|---|
| `None` | never |
| `GridFilledSpaces` (default) | only files where the grid step (`Solidify`) filled a large open space: `FilledSpaceShare` above 0.001 (`FilledSpaceLimit`) |
| `SurfaceFiles` | these, and open files where less than half of the visible surface bounds a solid (`SurfaceInputSolidShare`), before any repair, also where the normal repair would close the file exactly |
| `SurfaceFilesAndFailures` | these, and every file that the repair refuses, or whose result has lost surface or a body (`ResultLosses`), after the repair (not for a part that only `PartsChanged` names) |

- **The repair names it (`NextStep`):** where a repair is refused, or its result has lost surface or a body, and the file has wide openings, open sheets (wider than 5 % of the diagonal) or parts that do not join exactly, `NextStep` holds a sentence that names `SurfaceFilesAndFailures` as the next step: an outer shape that follows the file, closes narrow gaps and can fill rooms with small doors. It is empty after refusals with another cause (eg coordinates out of range, a filled hollow space), where parts lie too far apart for the wrap, and where the option is on or no wrap is allowed (eg `None`). It is text only.

- **Without wraps:** `None` or `AlphaWrapFallback = false` keeps the filled result of the grid. `SolidBooleanPipeline` always does so for the inputs it repairs, because a wrap is no solid to calculate with.
- **The result is marked:** `ResultLosses` has `ThickenedSurface`, and `InputWrapReason` says why the wrap was taken; for a refused repair it is the reason of the refusal. Do not take the result for the original solid, eg for its volume or in an exact boolean.
- **It adds thickness.** The result reaches about 0.033 % of the diagonal beyond the surfaces on every side (`UsedSurfaceThickness`, in the units of the input), more where surfaces meet or lie close. A single sheet becomes a plate of about twice that: 0.07 mm on a model of 100 mm, too thin to print.
- **It closes openings and gaps** up to about 0.7 % of the diagonal (twice alpha, which is a radius), eg between the bars of a railing. Separate parts closer than that become one part, and edges are slightly rounded.
- **It encloses.** A room or hollow without an opening wider than that becomes solid. A body with a wider gap in its skin can become hollow. No mark says so.
- **Time:** the wrap takes 4 to 15 s on web files of 455,000 to 870,000 triangles (4 cores), up to 23 s on a busy machine, and the simplification 3 to 9 s more. Files of surfaces often end sooner than without the option, as no repair runs first.
- **Filled spaces:** the grid step reads a roof of single sheets as an open surface and closes it with a floor of its own, so the attic becomes solid. The wrap takes its place only if it has no such filled space, fills no room or hollow space that the repair kept (rooms up to 1 % of the solid are not seen), and leaves out at most 1 % of what is closed in on all sides. A smaller cracked body can come back hollow, without a mark.
- **Single open sheets:** a bowl or a half pipe that the grid closes from edge to edge stays the solid that the grid made. A flatter sheet, eg a quarter pipe or a tilted plate, which the grid fills only part of the way, comes back as a thin shell in its own shape.
- **Bodies without an underside:** a flat body (a dome, a plate, a shed without front and floor) that is stored without one side becomes a skin too where legs, a post or a bar lie across the opening and only the grid step can repair it: its shape is that of a roof over walls. A deep box stays solid. `WrapInput = InputWraps.None` keeps the solid of all of them.
- **A quick try first:** a wrap that goes in through a crack and empties a body is not taken. A wrap with three times the alpha shows that in most such files in about a fifth of the time, so the fine one is not made there.
- **How often (12-2026, when half of the rim was enough for a closed hole; with 75 % about 4 % more of the grid results are wrapped):** of 1,000 web files the grid filled a space in 99, and the wrap replaced 82; of 4,476 Thingi10K files 12 and 11. A blind judge found all 27 pairs shown better, 13 of them right and 14 with small flaws. All files together took up to 9 % longer. A file where the wrap is made took typically 1.3 times as long, at most 3.3 times; small built scenes reach 4 times. For a file of a few hundred triangles the wrap is nearly all of the time: 4 to 17 s instead of 0.3 to 4 s.
- **What stays as it is:** a repair that ends clean and unmarked stays bit for bit, unless it filled a large space. So does the outcome where the wrap is not clean, or where the parts lie far apart (the largest part is under about 7 % of the scene's diagonal). A cancelled repair is not wrapped. After a wrap, `ResultVolumeIoU` is NaN.
- **Example:** [MeshRepairExample.cs](../examples/MeshRepairExample.cs) (`RepairSurfaces`).

### Refusing surfaces without thickness (`RefuseOpenSurfaces`)

For callers that need the solid of a real body, `RefuseOpenSurfaces = true` (off by default) refuses a file of surfaces instead of making a solid of it. Cracks and missing patches are repaired as without it.

- **Before the repair:** a file that is not closed, and of whose visible surface less than half bounds a solid, is refused with `OpenSurfaceInput`; the mesh is not repaired. The share is an area measure: a cube without its lid still has a share of about 0.999 and passes.
- **After the repair:** a result that lacks open surfaces of the file or holds them as plates (`OpenSurface` or `ThickenedSurface` in `ResultLosses`, more than 1 % of the area), or has a part without thickness, is refused with `OpenSurfaceLost`; the result stays in `Mesh`. One small sheet beside a solid is enough.
- **No wraps of the file:** `WrapInput` is taken as `None`, and `MarkLostSurface` as on.
- **Not seen:** open surfaces below 1 % of the area that the repair drops, and a closed file (it is not asked for its share): a box of height 0 beside solids can come back as a flat fin on one and is accepted.

---

## Hole Filling

- **Namespace & classes:** `gs.MinimalHoleFill`, `gs.SmoothedHoleFill`, `gs.LiepaHoleFill`, `gs.BiharmonicHoleFill`, `gs.AutoHoleFill`, `g3.PlanarHoleFiller`, `g3.SimpleHoleFiller`, `g3.MeshBoundaryLoops`
- **Input / mutability:** In-place modification of `DMesh3`.
- **Example:** [HoleFillExample.cs](../examples/HoleFillExample.cs)

| Class | Best for |
|---|---|
| `gs.MinimalHoleFill` | Sharp/creased or developable holes; flips diagonals that would collide with existing outer edges. Checked exactly (`CheckFill`): a fill that cuts the mesh is removed and `Apply()` returns false |
| `gs.SmoothedHoleFill` | Smooth organic surfaces with approximate boundary tangent continuity (solved relative to bounds center). The fill inside the hole (default, below) is checked for folds over the seam and intersections and retried with other edge lengths, then from the `LiepaHoleFill` triangulation (kept if nothing smoother is sound; `FillVertices` is empty then); with `ConstrainToHoleInterior`, `Apply()` else returns false and the mesh is unchanged |
| `gs.LiepaHoleFill` | No new vertices: Liepa 2003 O(n^3) dihedral-and-area dynamic programme (exact for planar/area, per-chord heuristic for 3D minimax dihedral). Loops up to `MaxLoopVertices` (500). Checked exactly (`CheckFill`, O(M) mesh scan per hole): intersecting or folded fills are removed and `Apply()` returns false |
| `gs.BiharmonicHoleFill` | Curved holes needing C^1 tangent continuity (sphere caps, fillets, paraboloids, saddles): `2^k`-normalized isotropic interior remeshing plus re-weighted cotangent bilaplacian fairing (`SparseCholesky`, boundary loop and 1-ring fixed), capped by `MaxFillTriangles` (4096) and exact `CheckFill` rollback |
| `gs.AutoHoleFill` | General-purpose: `MinimalHoleFill`, then `LiepaHoleFill`, then `SmoothedHoleFill` where one declines; `UsedFill` names the filler. A true result does not intersect the mesh |
| `g3.PlanarHoleFiller` | Planar holes (including nested holes, e.g., from a plane cut through a torus) |
| `g3.SimpleHoleFiller` | Fast topological triangulation of a single `EdgeLoop` without shape smoothing |

A filler that checks its result (`CheckFill`, `SmoothedHoleFill` inside the hole) does not bring the first triangle below the degenerate area of `MeshRobustRepair.NotCleanReason` (1e-12 of the squared diagonal of the mesh bounds) into a mesh; where every triangulation of the loop has one, `Apply()` returns false. A mesh that has such triangles already is filled without this rule. With a `TargetEdgeLength` below the loop's mean edge, `BiharmonicHoleFill` allows them among its refined triangles.

With the default `Minimal`, `MeshAutoRepair` closes every hole it can, also where the minimal fill cuts through the surface. All minimal fills of a pass are then checked in one pass over the mesh, and one that meets another triangle is replaced by the `LiepaHoleFill` fill where there is one.

`MeshRobustRepair` keeps the minimal fills first. Where the repaired mesh crosses itself and the input does not, it repairs once more with the replaced fills and takes that result if it is clean and has the volume of the input. Otherwise the exact step resolves the crossing, as before. The surface around the hole then stays as it was, without the step or dent that an exact cut or the grid leaves there.

`MeshAutoRepair.HoleFillMode = HoleFillModes.Liepa` (opt-in; the default stays `Minimal`) fills loops of 4 or more vertices with `LiepaHoleFill` and falls back to `MinimalHoleFill` where it refuses. Note: `CheckFill` scans all mesh triangles per hole (`O(H * M)` across `H` holes on an `M`-triangle mesh). On the 35 procedural holes of [HoleFillBenchmark](../../benchmarks/HoleFillBenchmark/README.md) the worst seam dihedral of `LiepaHoleFill` is 90 degrees against 173 for `MinimalHoleFill`, at 1.3 against 3.3 ms median; it refuses 2 holes that run over a cylinder rim.

`LiepaHoleFill` never picks a triangle that meets the mesh (`AvoidMeshIntersections`; a bound on its work, `MaxAvoidanceWork` (150M units), ends it for large loops, then only the check of the finished fill decides; on 3,855 holes cut into 320 Thingi10K models, with loops of up to about 500 vertices, that happened twice). `CheckFill` of `MinimalHoleFill` and `LiepaHoleFill` scans the mesh once per hole; `MeshAutoRepair`, `BiharmonicHoleFill`, `MeshRobustRepair`'s wrap step and `WindingContouring` call `MinimalHoleFill` with `CheckFill` off (they check or resolve the result themselves).

Bulk use: the check of `MinimalHoleFill` scans the mesh once per hole, `O(M)` per hole (387 holes of 10 triangles in a 356k-triangle mesh took 0.56 s without the check and 1.77 s with it, on 4 cores); to fill many holes set `CheckFill = false` and test the mesh once at the end (`MeshRepairMetrics.HasSelfIntersections`).

`MeshAutoRepair` with `HoleFillMode.Liepa` does change: `LiepaHoleFill` there now avoids the surround and checks its fill.

`SmoothedHoleFill` (it adds vertices) stays the closest to a removed curved surface: median deviation 0.39 % of the diagonal against 0.68 % for `LiepaHoleFill` and 0.66 % for `MinimalHoleFill`. Choose `LiepaHoleFill` when the loop vertices must stay the only vertices.

The `TargetEdgeLength` of `SmoothedHoleFill` and `AutoHoleFill` is 0 by default: the fill gets the mean edge length of the hole's boundary, so it is the same at every size of the model. Set a length for a finer or coarser fill. Where the edges of a rim differ widely, that mean can be too long or too short for a smooth fill; look at `FillVertices` and `FillEdgeLength`. A finely meshed rim gets a fine fill: the triangle count grows with the square of the number of rim edges (about 150,000 triangles for a square hole with 1,000 rim edges). Set a longer length where that is too much.

At the default settings, a smooth fill that sticks out as a horn is replaced by the faired one of `RefineAndFair` if that stays within 0.25 of the hole's size beyond the rim (`RefinedAndFaired` is then true). A horn is a fill rising more than 0.25 where the surface beside the rim runs nearly flat into the hole, or more than 1 where it does not lean into the hole (the open end of a tube). Otherwise the smooth fill stays. With a `TargetEdgeLength` of your own nothing is replaced.

A hole of 400 or more rim edges inside a flat face is meshed in the plane of its rim at once (`FilledInPlane`): under a second for 1,000 rim edges, where remeshing takes half a minute. This needs the default settings, a rim flat to a tenth of its mean edge, no vertex colours or texture coordinates and at most 2 million triangles (about 3,000 rim edges around a round hole).

For a hole in a flat face, or a missing flat lid, set `SmoothedHoleFill.EnableLaplacianSmooth = false`: the fill then stays in the plane of the rim and still gets triangles of `TargetEdgeLength`. The smoothing can bend a fill out of a flat face. On 929 holes cut into flat faces of 118 real models, 199 fills were more than 5 % of the hole's diameter off, and 2 without smoothing.

- The setting is for holes that you know to be flat. Where the rim is flat but the missing part was not (a cut-off cap or dome), the smooth fill came closer more often: without smoothing 46 of 227 such fills got worse and 19 better.
- `MinimalHoleFill` is the choice for a flat hole that needs no new vertices.

`SmoothedHoleFill.KeepSurroundings` (on by default) keeps every triangle and vertex around the hole.

- Where no sound fill inside the hole is possible (without folds, intersections and triangles of area 0), two rings of triangles around the hole are remeshed. `SurroundingsRemeshed` is then true, and corners and edges next to the hole can be cut off. The rim of another opening near the hole does not change: its vertices keep their places and ids, its edges get new ids.
- With `ConstrainToHoleInterior` such a hole is refused.
- Where no fill inside the hole is possible (eg the hole touches another body) and the one that remeshes the surroundings loses more than a quarter of the part's volume (or 3 % of the cube of the hole's diameter), `Apply()` is false and the mesh is as before; `VolumeChange` tells the loss.
- The same where the fill would pull the mesh around the hole through itself and no other one is possible, as at the sharp edge of a thin wedge: `Apply()` is false, the mesh is as before and `FillCrossedMesh` is true. A crossing from before the fill is no reason to refuse: where the mesh crossed itself there already and it is not sure that the fill added one, `Apply()` is true and `FillCrossedMesh` too, so look at that result.
- `KeepSurroundings = false` always remeshes the surroundings, limited by the same volume guard. On 17 holes of 10 real models this moved the old surface by up to 13 % of the hole's diameter, and the fill was farther from the removed surface on all 17. Neither way was smoother in general (the old one on 8 of 17).
- With `KeepSurroundings = false`, a short `TargetEdgeLength` and large triangles around the hole (more than 10,000 triangles needed with the surroundings, and an edge more than 8 times as long as asked), the fill is made as in the default setting: inside the hole (`ConstrainedFallbackUsed`), and with the surroundings only where that is not possible. Smoothing such large triangles widens the gap, so the fill would lie farther from the lost surface, and it took minutes. Not with `FallBackToConstrained = false`.
- With `OffsetDistance` the surroundings are remeshed, and only where that gives no sound fill is the fill made inside the hole (`FallBackToConstrained`).
- The smoothing undoes most of an offset: with the default settings the fill of a flat hole ends at about the same height for every `OffsetDistance`. To keep the offset, set `EnableLaplacianSmooth = false` and `SmoothAlpha = 0`, and a `TargetEdgeLength` of at most about a quarter of the hole's width. With longer edges the offset can still be lost partly or completely, and `Apply()` returns true.
- `SmoothingFailed` is true if the fill was made without its smoothing, because the solve failed (a vertex near the hole that is not finite, for example). `AutoHoleFill` passes it on.
- A hole of three vertices gets its one triangle, also with `OffsetDistance`. In every mode, `Apply()` returns false and leaves the hole open where that triangle cuts the mesh or has no area.
- Where the slopes around the hole would make the smooth surface swell far beyond the hole (more than 10 times its area and into the mesh, or more than 50 times, and more than 10,000 triangles; a coarse trial fill tells it early for large ones), the fill is the bare `LiepaHoleFill` triangulation where that one is sound.
- With a `TargetEdgeLength` clearly shorter than the edges of the rim, a fill of more than about 1,000 triangles is made with edges about as long as those of the rim and then remeshed to `TargetEdgeLength`, on its own surface: the short edges make the triangles finer, not the shape. A smaller fill is made so only if the short edges fail directly. Beside a rim edge far longer than `TargetEdgeLength` the edges stay longer, because short ones would only give flat triangles there; a narrow slot beside such an edge gets the short edges all the same.
- `FillEdgeLength` is the mean length of the edges inside the fill. If it is well above `TargetEdgeLength` (at the default 0: above the mean edge of the rim), no sound fill with edges that short was found and you got a coarser one. It says nothing about the shape of the triangles: in a narrow hole the asked length can be reached with mostly thin ones. `AutoHoleFill` passes it on.
- `FillRise` tells how far the fill rises beyond its rim, relative to the hole's size: 0 between the lowest and the highest point of the rim, 0.5 half a hole size beyond them. The fill continues the slopes around the hole, so it can bulge where the missing part was flat, and it cannot know. `AutoHoleFill` passes it on; it is NaN with `SurroundingsRemeshed`.
- Look at fills with a `FillRise` above about 0.25: on 1,900 holes of 160 real models 3 % had one, and nine of ten of these were off by more than a fifth of the hole's size. Of the fills that were off by less than a tenth, 1 in 1,000 did. A dome that really stood there gets a high value too.
- A low `FillRise` does not mean that the fill is right: it says nothing about a missing part that stuck out and is now filled flat, or about a bulge to the side, or one between the lowest and the highest point of a strongly curved rim. More than eight of ten fills that were off by more than a fifth of the hole's size had a value of at most 0.25.
- After a smooth fill of 5,000 triangles or more that is not sound, only clearly longer edges are tried, then the bare triangulation; after a smaller one all other edge lengths. Above 500 vertices the bare triangulation is one in the plane of the loop, for a loop that is flat to 1 % of its extent.

`SmoothedHoleFill.RefineAndFair` (opt-in, for a fill inside the hole) replaces a remeshed inner fill by the `LiepaHoleFill` triangulation, refined to the edge length of the loop and faired to continue the mesh tangentially. If that is not possible, or the inner fill has no new vertices, the fill is the same as without it, bit for bit (the next hole filled in the same mesh can then differ, because free ids are reused in another order); `RefinedAndFaired` tells which one was made. `TargetEdgeLength` does not act on it.

- What it gains: on 57 holes of 160 random 3D-print models (52 of 200 triangles, 5 of 2,000) it was closer to the removed surface than the remeshed fill on 39 and farther on 9; the median distance fell from 1.4 % to 0.6 % of the hole's diameter.
- What it does not: about one hole in six gets worse, and nothing measured on the real models tells beforehand which. On generated shapes the gain is on curved surfaces, while across sharp edges it is about even; on plain ellipsoids the remeshed fill can be closer. For holes of about 2,000 triangles 5 cases are too few for a claim.

`gs.BiharmonicHoleFill` preserves existing vertex normals and attributes (setting unit normals on new interior vertices when `HasVertexNormals` is enabled) and falls back to C^0 continuity at loop vertices that also lie on another open boundary. On failure, all added triangles and vertices are removed cleanly (allocation counters such as `MaxVertexID`/`MaxTriangleID`/`Timestamp` may still advance).

```csharp
using g3;
using gs;

foreach (EdgeLoop loop in new MeshBoundaryLoops(mesh).Loops.ToList()) {
    var fill = new BiharmonicHoleFill(mesh, loop);
    if (!fill.Apply())
        Console.WriteLine(fill.FailureReason);
}
```

- **Limits (`BiharmonicHoleFill`):** The initial triangulation uses `MinimalHoleFill` (not `LiepaHoleFill`, so there is no `MaxLoopVertices = 500` cap; loops are bounded by `n - 2 <= MaxFillTriangles` and `DMesh3`'s vertex valence limit of 32,766). With the default `TargetEdgeLength = 0` (mean loop edge length), a roughly circular loop of more than ~150 vertices exceeds `MaxFillTriangles = 4096` (`area / (sqrt(3)/4 * L^2) ≈ n^2 / 5.44`); set a larger explicit `TargetEdgeLength`, raise `MaxFillTriangles`, or set `RemeshRounds = 0` to keep the initial `n - 2`-triangle triangulation.

---

## `MeshWindingNumberSolidify`

- **Namespace & class:** `gs.MeshWindingNumberSolidify`
- **Input / mutability:** Read-only input; writes a new closed `DMesh3` to `Result`.
- **Guarantees & limits:** Reconstructs a closed solid from soups, overlapping parts, or large holes by contouring the generalized winding number. Features smaller than the grid cell size are lost. Contour post-processing simplifies with localized self-intersection replay (falling back to a full checked pass if needed) so outputs remain closed, manifold, and self-intersection-free.
- **Self-intersecting contours:** A contour that still self-intersects after that (walls thinner than about a cell) is computed once more at half the cell; if that one self-intersects too, `Compute()` returns `false` with `ResultReason = SelfIntersectingResult`. With coordinates beyond a million cells, crossing corners are first moved by at most 1/1000 of the cell; without a crossing left, the result is returned. `RetryOnSelfIntersections = false` skips the check.
- **Local-refinement grow-round retention (default on, `#2546`):** In `WindingContouring.ContourRefined`, when the initial local region fits within `MaxLocalFraction` and a neighbor-grow round pushes it past the cap, the local refinement (and following non-manifold rounds) is kept instead of rebuilding globally; a later new refinement level above `MaxLocalFraction` still falls back globally.

  Survey across 23 grow-triggering models (4 Thingi10K + 19 procedural): median time `0.614×` (`22/23` faster, `0` regressions, `23/23` clean), median Hausdorff `0.565%` of diagonal (max `4.1%` on Thingi10K `147736`).
- **Nested closed shells (`NestingAmbiguous`):** Reads the input via `WindingContouring.OrientedCopy` by the nonzero rule: nested shells of equal orientation merge. `ComponentsFlippedByNesting` counts the shells that the parity reading would treat differently (`WindingContouring.OrientedCopy(mesh, out int)`, `MeshRepairMetrics.ComponentsFlippedByNesting` / `NestingReadingsIoU`).

  If an outward shell lies inside an outward one, `MinVolumeIoU > 0` and the readings differ by more than half, `Compute()` returns `false` with `ResultReason = NestingAmbiguous` and `Result = null`. An inward shell inside an inward one is never refused.
- **Example:** [WindingNumberSolidifyExample.cs](../examples/WindingNumberSolidifyExample.cs)

---

## `MeshAlphaWrap`

- **Namespace & class:** `gs.MeshAlphaWrap`
- **Input / mutability:** Accepts a `DMesh3` (triangles and/or vertices) or `IEnumerable<Vector3d>` (point cloud); writes a new `DMesh3` to `Result`.
- **Guarantees & limits:** Produces a closed, oriented, 2-manifold, self-intersection-free surface strictly enclosing the input at approximately `Offset`, capturing concavities down to `Alpha` (Portaneri et al. 2022, built on exact `Delaunay3`). Supports custom spatially varying `AlphaField` (clamped to `[3 * offset, alpha]`).
- **How far the result lies from the input (`ResultDistanceBound`):** usually at most about `UsedOffset + UsedAlpha`. The step that makes the wrap manifold can leave triangles larger than alpha, so this is not guaranteed: a soup of random triangles reached 1.45 times that, and `Compute()` still returned `true`.
  - The property is an upper bound, up to rounding: the largest distance of a result vertex to the input plus the largest radius of a triangle's smallest enclosing circle.
  - Above 1.1 times `UsedOffset + UsedAlpha` (with `PullPinchPoints`, 1.1 times `2 UsedOffset + UsedAlpha`), set `PullPinchPoints` or a smaller alpha and read it again. A smaller alpha lowers the distance in absolute terms, not always relative to that sum.
- **Example:** [AlphaWrapExample.cs](../examples/AlphaWrapExample.cs), [Tutorial03RemeshingAndRepairExample.cs](../examples/Tutorial03RemeshingAndRepairExample.cs) ([Tutorial 3 — Then and Now](tutorials/03-remeshing-and-repair.md))
- **Further reading:** [OpenSoupWrapBenchmark README](../../benchmarks/OpenSoupWrapBenchmark/README.md)

```csharp
using g3;
using gs;

var wrap = new MeshAlphaWrap(mesh) { RelativeAlpha = 50, RelativeOffset = 1000 };
if (wrap.Compute()) {
    DMesh3 result = wrap.Result;
} else
    Console.WriteLine($"{wrap.Status}: {wrap.Error}");
```

### Narrow gaps (`GuardNarrowPassages`, default `true`)

The wrap enters an opening only if a ball of radius `Alpha` fits through it. Without this guard the carving can slip through a narrower gap that carries no wrap vertex yet, and the size of the wrap can jump by up to 2.4 times with the last bit of `Alpha`.

- **What is entered:** a space with room for the ball is never entered through an opening whose centre line keeps less than `Alpha` from the input, and always through one that keeps more than `Alpha + Offset`. In between it depends on the wrap's vertices. For a hole of width `w` that is `w < 2 * Alpha` and `w > 2 * (Alpha + Offset)`.
- **Other wraps:** most are bit-identical to those without the guard (2,078 of 2,235 on 149 Thingi10K models), the others differ by about 1 % at most. It costs about 8 % more time.
- **Limit:** a space behind a narrow gap that is itself thinner than `2 * Alpha` is not guarded.
- **Counts:** `Counts["steiner_passage"]` is the number of points that closed a gap, `0` on most models.
- **Off:** `GuardNarrowPassages = false` (`MeshRobustRepair.WrapGuardNarrowPassages = false`). It has no effect where `Alpha` is at most `2 * Offset`.
- **Why it holds:** [ALPHA_WRAP_PAPER_NOTES.md](../internal/design/ALPHA_WRAP_PAPER_NOTES.md) section 9.

### Position independence (`CenterInput`, default `true`)

The Steiner points of the wrap are computed in doubles, so a model at map coordinates (UTM, 350000 m) gave another wrap than the same model near the origin.

With `CenterInput = true` the wrap moves its input by the multiple of a power-of-two lattice (at least the bounding box diagonal) nearest to the centre of its bounding box, wraps, and moves `Result` back; a translate by a lattice multiple gives the same wrap in the centred frame.

In the world frames the two results are identical up to one ulp at a few vertices: the move back rounds in each frame (on 93 Thingi10K models at an offset of 350000 m: 76 bit-identical, 17 with 1 to 3 vertices one ulp apart).

- **Other translations are not promised to give the same wrap:** after any other move the centred coordinates differ, and so can the refinement's choices. The volume then differs by up to about 1e-4 of itself and the triangle count by about 1 % (#3684); each wrap still has the guarantees above.
- **Not moved:** an input near the origin, an input where the subtraction would round for any coordinate, and an input whose own or moved coordinates are outside the supported range (2^-128 to 2^128, extent at least 2^-40 of the largest coordinate) are wrapped as before, bit for bit.
- **Rounding of the move back:** `Result` is moved back by rounding, so for an input far from the origin the exact guarantees (eg no contact with the input) hold for the centred frame and up to that rounding in the world frame. `FitToInput` runs after the move back, so its checks hold for `Result` as returned.
- **`ExtractTetMesh`:** moves its vertices back by rounding too; if that flips or flattens a tet (a near-flat sliver tet whose volume is within the rounding of the move back, seen for symmetric inputs of mm to cm size at UTM coordinates), or if a coordinate of the tet is outside the exact predicate's range (magnitude 0 or 2^-100 to 2^100, eg a model near 2^110), it returns `null`. Set `CenterInput = false` for such a model. `MeshTetrahedralization` keeps `CenterInput = false`.

### Triangle Count & Budget on Open Surfaces

- **Scaling on open inputs:** Wrap triangle count scales with `surface area / Alpha^2`, not input triangle count. Open sheets and holes wider than `~2 * Alpha` allow the alpha ball to enter and wrap **both sides** (~2× area at ~2.2× density, costing ~4–5× the time of a closed shell; ~5.6–8.2× with additional soup defects).
- **Sealing holes first:** Unlike `MeshRobustRepair`, direct `MeshAlphaWrap` does not auto-fill holes. Weld and fill short boundary loops (`MeshBoundaryLoops` + `MinimalHoleFill`, see [Hole Filling](#hole-filling)) before wrapping if you want a solid rather than a two-sided shell.
- **Triangle estimate (`EstimatedTriangles`, `EstimatedRimTriangles`):** Always counts open components twice (boundary chain diagonal `> 4 * Alpha`) and adds an offset-band term for open sheets, thin plates (`< 0.2 * Alpha` on consistently oriented components), and sharp edges (`> 45°` dihedral). Tuning constants: `MeshAlphaWrap.RimDensity`, `SharpDensity`, `SheetOffsetDensity`, `SheetOffsetRatio`, `MaxOffsetRatio`.
- **Estimate accuracy & limits:** Typically `0.5–1.3×` actual triangles on closed solids and `0.79–0.96×` on calibrated sheets/plates; thin rods/wires count as plates (conservative overestimate). Narrow holes between `~2 * Alpha` and `~2.7 * Alpha` are not doubled in the estimate, so set `MaxEstimatedTriangles` to ~half your acceptable raw count when such holes are expected.
  - `MaxEstimatedTriangles` caps the estimate (`3 * area / Alpha^2`), not the result: a budget of twice the closed shape's wrap coarsens `Alpha` by only about 1.0-1.1, and the result can stay up to about twice the budget (about the budget with holes alone, about twice it with other soup defects).
- **Budget & safety caps:** `MaxEstimatedTriangles` (`MeshRobustRepair.WrapMaxEstimatedTriangles`, off by default) coarsens `Alpha` and `Offset` together up to `MaxAlphaCoarsening` (`WrapMaxAlphaCoarsening`) until `EstimatedTriangles` fits (`AlphaCoarsening` may be `+Infinity` on tiny requests; inspect `UsedAlpha`/`UsedOffset`). Note that coarser `Alpha` closes holes/cavities narrower than `~2 * UsedAlpha`. Bound runtime with `MaxSteinerPoints` (`Status = PointLimitReached`). `PassageWrap.MaxTriangles` uses its own bulk+open estimate without the offset band.
  - `TwoPassBudget` (`WrapTwoPassBudget`, off by default; needs a budget) corrects the estimate with the real count: the coarsened wrap is a pilot, and a second wrap runs at the alpha its count and `AlphaCoarsening` predict for the budget (the requested alpha if within 1.3 times the budget: the unbudgeted wrap bit for bit).

    A second wrap that is stopped or above that tolerance is rejected; one retry at the geometric mean of the pilot's and the predicted coarsening runs, and if that is rejected too the first wrap is kept (`Counts["budget_pass2"]`, `Counts["budget_pass3"]` 1 or 0). Costs up to the sum of the wraps; see the design note [ALPHA_WRAP_BUDGET_CORRECTION.md][o3].

---

### A shell around the model, or the model itself (`FitToInput`)

| You want | Setting | Result |
|---|---|---|
| a shell that encloses the input: clearance, mould, envelope, safety distance | `FitToInput = false` (default) | the input is strictly inside, `Offset` away; inner corners are rounded by up to about `Alpha` |
| the model itself as a clean solid: volume, simulation or tetrahedral mesh, 3D print, replacement of a defective file | `FitToInput = true` | the surface lies on the input and follows inner corners and curves |

On 50 closed Thingi10K models (`Alpha = diagonal / 40`, `Offset = diagonal / 600`) the median volume error is 13 % as a shell and 0.6 % with `FitToInput`, in about twice the time and with about 1.4 times the triangles (#4474). 18 of the 50 stay off by more than 1 %, nearly all where the wrap closed an opening.

- **How it works:** after the wrap every vertex moves to its nearest point on the input triangles. Then edges are split and flipped and vertices inserted where the surface is still farther than half of `UsedOffset` from the input.
- **What it does not do:** open what the wrap closed. A gap narrower than about `2 * Alpha` and a hollow not reached from outside stay closed; use a smaller `Alpha` for those.
- **For tetrahedra** use a smaller `Alpha`, `diagonal / 100` or `/ 200`: on 10 models the tet mesh of the fitted wrap was right for 8 at that size and for 3 at `diagonal / 40`.
- **What it gives up:** the input is no longer strictly inside (the surface touches it), and the wrap's angle and distance guarantees do not hold. A few very thin triangles appear along sharp edges; remesh afterwards if that matters.
- **Validity:** a step is made only if no new triangle is degenerate (the threshold of `MeshRobustRepair.NotCleanReason`), none folds over and none crosses another (exact test). The result stays closed, 2-manifold, consistently oriented and free of self-intersections, with the wrap's parts and handles, and is the same for every `MaxThreads`.
- **Never worse:** the result is compared with the plain wrap in both directions. If its mean distance is larger, or its largest distance is larger by more than one `Offset`, the plain wrap is returned and `FitReport.KeptPlainWrap` is set. `FitReport` has the distances before and after; they are measured at samples and are no bounds. For a certified bound run `MeshHausdorffDistance` on the result and the input with `CertifiedUpper = true`, `Tolerance = 0.1 * UsedOffset` and `MaxSubdivisions = 1 << 19`; the limit keeps large thin parts to seconds, and `UpperBound` holds also when it is reached.
- **Limit:** `FitReport.LimitReached` says that the refinement stopped at 5 times the wrap's triangles or 20 rounds, with places left that are farther away.
- **Input points:** `Points` given beside the triangles are not followed and could end up outside the fitted surface. The comparison counts their distances, so the plain wrap is returned in such a case. An input of points only has nothing to follow and is unchanged (`FitReport` is `null`).
- **Lifecycle:** it runs only on `Success`; `CancelF` returns `Cancelled` with no result. `ExtractTetMesh()` returns the tetrahedra of the plain wrap.
- **Example:** [AlphaWrapExample.cs](../examples/AlphaWrapExample.cs) (`WrapAndFit`).

## `PassageWrap` (Clearance-Certified Wrapping)

- **Namespace & classes:** `gs.PassageWrap`, `gs.PassagePin`
- **Input / mutability:** Read-only input; writes new `DMesh3` to `Result`.
- **Guarantees & limits:** Wraps an input while guaranteeing specified bores, channels, or blind holes (`Pins`: polyline axis + radius) stay open. Computes the coarsest `Alpha` satisfying the analytical carving bound `sqrt((r - offset)^2 - alpha^2) >= pinRadius` from the certified input clearance `r`, wraps, simplifies, and verifies each pin's clearance interval `[ClearanceLow, ClearanceHigh]` and winding number (`PinResults`).
- **Example:** [AlphaWrapExample.cs](../examples/AlphaWrapExample.cs)
- **Further reading:** [PASSAGE_WRAP.md](../internal/design/PASSAGE_WRAP.md)

If verification fails, `PassageWrap` tightens `Alpha` (`×0.8`, up to 3 retries) and returns `PassageNotKept` rather than falsely claiming success. Other statuses: `PinBlockedByInput` (pin wider than input clearance), `BudgetExceeded` (exceeds `MaxTriangles`; never coarsens past the pin constraint), and `BoundPremisesHeld = false` (analytical premises did not apply; measurement still decides).

---

## Validating & Checking Mesh Cleanliness

- **Namespace & classes:** `gs.MeshRepairMetrics`, `gs.MeshRobustRepair.NotCleanReason` / `NotCleanReasons` / `FindDefects`, `DMesh3.CheckValidity`, `g3.MeshValidation`
- **Example:** [RepairMetricsExample.cs](../examples/RepairMetricsExample.cs)

`MeshRobustRepair.NotCleanReason(mesh)` returns `""` when the mesh is closed, manifold (no bowties), has no degenerate triangles, is consistently oriented with no inside-out components (by the nonzero rule: an outward shell inside an outward one is no defect, and a result may keep it as a redundant nested shell), and passes the exact self-intersection check.

Call `NotCleanReasons(mesh)` or `FindDefects(mesh)` to inspect all failed checks at once. For a boolean result, what the check says and does not say (the point set, removed components, contacts) is in [Booleans & Imprint](booleans-options.md#what-notcleanreasonresult-covers).

<!-- Removed documents, at an earlier commit -->
[o1]: https://github.com/HarmenGrosseDeters/geometry3Sharp/blob/f30fc4b172493fbbe0a9ee4e6cbbd556a96aa0eb/docs/research/ROBUST_REPAIR_AREA_LOSS_2026-11.md

[o2]: https://github.com/HarmenGrosseDeters/geometry3Sharp/blob/f30fc4b172493fbbe0a9ee4e6cbbd556a96aa0eb/docs/research/ALPHA_WRAP_ACCURACY_2026-11.md

[o3]: https://github.com/HarmenGrosseDeters/geometry3Sharp/blob/f30fc4b172493fbbe0a9ee4e6cbbd556a96aa0eb/docs/design/ALPHA_WRAP_BUDGET_CORRECTION.md
