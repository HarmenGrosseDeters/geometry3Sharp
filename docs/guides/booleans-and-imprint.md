# Booleans & Surface Imprinting

This guide covers exact mesh booleans (`ExactMeshBoolean`), lazy boolean chains (`ExactMesh`), soup-to-solid boolean pipelines (`SolidBooleanPipeline`), exact surface imprinting (`ExactMeshImprint`), and result validation for downstream solid workflows.

---

## Start Here

Two closed meshes in, one mesh out:

```csharp
using g3;

var op = new ExactMeshBoolean(cube, bar, ExactMeshBoolean.Operations.Difference);
if (op.Compute() && op.RoundingClean)
    Console.WriteLine($"{op.Result.TriangleCount} triangles");
else
    Console.WriteLine($"{op.Status}: {op.Error}");
```

- **Inputs are triangle soups or may be defective** (downloaded files): use [`SolidBooleanPipeline`](#soup-to-solid-pipeline-solidbooleanpipeline).
- **One input is an open cutting surface:** give it the [sheet role](#open-cutting-surface-sheet-role).
- **Before you rely on a result:** follow [Validating Boolean Results](#validating-boolean-results-solid-workflows).

The other sections are reference; read the one you need.

---

## Choosing a Boolean or Cut Class

| Goal | Use | Output & key properties |
|---|---|---|
| Exact union, intersection, difference, XOR, or n-ary winding predicate on meshes | `g3.ExactMeshBoolean` | New `DMesh3` in `Result`; exact arrangement, `SafeRounding` on by default |
| Resolve self-intersections, nested shells, and duplicate faces in one mesh | `ExactMeshBoolean.Resolve(mesh)` | New `DMesh3`, rarely with defects left: `Resolve(mesh, out run)` tells (`run.RoundingClean`, `run.Error`), `MeshRobustRepair.NotCleanReason` also finds an open or empty one; reorients inconsistent components by area majority |
| Chain several booleans with a single final rounding pass | `g3.ExactMesh` | Lazy expression evaluated in one exact n-ary pass (`Round`, `ToBoolean`) |
| Exact boolean of closed triangle soups → small clean solid without manual pre-repair | `gs.SolidBooleanPipeline` | Closed solid + `SolidBooleanReport` (boolean + guarded `Reducer` pass) |
| One body against many (`A ∩ Bi` or `A − Bi` per body) | `ExactMeshBoolean.IntersectEach` / `DifferenceEach` | Parallel per-body array; bit-identical to individual runs |
| Cut intersection curves of a cutter into a target without removing anything | `g3.ExactMeshImprint` | Target mesh with split triangles, kept vertex IDs, `CurveEdges`, `SourceTriangle` |
| Approximate boolean of heavily broken/open meshes | `gs.MeshWindingNumberBoolean` | Remeshed closed surface via adaptive octree winding numbers |

> **Deprecated upstream classes:** `MeshBoolean` and `MeshMeshCut` are marked `[Obsolete]`. They use floating-point snap tolerances (`VertexSnapTol = 1e-5` absolute) and are not robust across scales or coplanar contacts. Use `ExactMeshBoolean` and `ExactMeshImprint` instead.

---

## `ExactMeshBoolean`

- **Namespace & class:** `g3.ExactMeshBoolean`
- **Input / mutability:** Read-only inputs; writes a new `DMesh3` to `Result`.
- **Guarantees & limits:** Exact predicate and arrangement decisions; coplanar, touching, and nearly coincident faces are handled exactly. Only output coordinates are rounded to `double` (unless `ComputeExactVertices = true` is enabled for exact rational coordinates in `ResultExactVertices`). New vertices inside flat coplanar regions and on straight edges are simplified exactly so repeated booleans do not fragment faces.
- **Example:** [ExactMeshBooleanExample.cs](../examples/ExactMeshBooleanExample.cs)
- **Further reading:** [SAFE_ROUNDING.md](../internal/design/SAFE_ROUNDING.md), [BooleanComparison README](../../benchmarks/BooleanComparison/README.md), [Tutorial 4 — Booleans, Contouring & Offsets](tutorials/04-booleans-and-offsets.md)

### Basic Binary & N-ary Operations

```csharp
using g3;

// Binary difference: A minus B
var op = new ExactMeshBoolean(cube, bar, ExactMeshBoolean.Operations.Difference);
if (op.Compute() && op.RoundingClean) {
    DMesh3 result = op.Result;
} else {
    Console.WriteLine($"{op.Status}: {op.Error}");
}

// N-ary union, intersection, difference (first minus all others), or winding predicate
var unionAll = new ExactMeshBoolean(meshes, ExactMeshBoolean.Operations.Union);
var atLeast2 = new ExactMeshBoolean(meshes, ExactMeshBoolean.AtLeast(2));
var xorOdd = new ExactMeshBoolean(meshes, w => w.Count(x => x > 0) % 2 == 1);
```

`ExactMeshArrangement` (the arrangement under the booleans): the point ids in its `Output` and `ConstraintEdges` are labels of one run (ids of input vertices, all of `VertexPoints`, are deterministic; ids of new points depend on the thread schedule; the geometry is deterministic); compare or sort through `Exact(id)` or `Canonical(id)`, never by id. After a Boolean, `Arrangement.PointCount` counts arrangement vertices only: classification evaluates piece centroids indirectly without adding them to the arrangement.

Putting multiple operands into a single n-ary operation (`A − (B1 ∪ … ∪ Bn)`) runs one arrangement and rounds only once. In the measured ball packings it never returned more triangles than chaining binary booleans (equal on a lattice, up to 21 % fewer on dense packings), and it is faster for sparse or chain-like inputs. For a union of many bodies that overlap each other densely it is slower than a tree of pairwise unions: see [Union of many overlapping bodies](#union-of-many-overlapping-bodies-one-call-or-a-tree).

For closed first meshes, `Difference` and `Intersection` automatically cull operand triangles wholly outside the relevant solid (`Counts["t3a_culled"]`). Diagnostic counts (`IntersectingPairs`, `SelfIntersectingPairs`, `Patches`) describe the arrangement after culling; use `Union` or `MeshRobustRepair` to inspect self-intersections across an entire operand.

### Union of many overlapping bodies: one call or a tree

Two ways to unite many closed bodies: all of them in one `ExactMeshBoolean` (one arrangement), or a balanced binary tree of pairwise unions ([UnionTreeExample](../examples/UnionTreeExample.cs)). The tree must be built from eager calls, `new ExactMeshBoolean(a, b, Union)` and `Compute()` per pair, as the example does: the lazy `ExactMesh.Union` composition (see the table above) is evaluated as one n-ary arrangement again and gives no tree. In `SolidBooleanPipeline`, set `BatchUnion = BatchUnionModes.Auto` to apply this decision automatically via the `Sphere ∧ PCA-OBB` overlap-degree predictor (`N >= 24 && meanDegree >= 11.0`, Morton-ordered batches of 16 + balanced merge tree; see [Key Options](#key-options) and [SolidBooleanBatchUnion](../../benchmarks/SolidBooleanBatchUnion/README.md)).

Rule of thumb, measured on procedural ball packings with `StrictRounding = true`, net10.0 Release, on one Windows desktop with 12 logical cores that other sessions used only lightly (times +-20 %). The shape matters, not the absolute times:

- Sparse or chain-like inputs (each body overlaps a few others: helices, lattices, branching tubes): one call. It was 2.9 to 3.8 times faster than the tree in the measured cases (lattice of 216 balls 443 ms against 1305 ms; helix of 192 balls 288 ms against 1088 ms) and grows about linearly with the body count.
- Dense packings (a body overlaps many others): one call is measured to grow faster than linearly (about quadratically in the body count from 48 to 192 balls), and the tree is faster above a mean overlap degree (the number of other bodies a body overlaps) of about 12 to 14 on this machine.

| Dense packing, balls | mean overlap degree | one call | tree |
|---|---|---|---|
| 48 | 14.3 | 263 ms | 245 ms |
| 96 | 23.3 | 1124 ms | 545 ms |
| 192 | 34.0 | 4606 ms | 1229 ms |

The threshold depends on the machine: with fewer free cores, one call was favoured. Time both on your own input when it matters (`UnionOneCall` and `UnionTree` in the example).

The results differ. Checked with the probe's `scaling` mode on dense (two packings, seeds 104 and 103, 3 to 6 sizes of 12 to 192 balls), helix (24 to 192) and lattice (27 to 216) inputs, 17 sizes in all: both routes returned a closed mesh with an empty `MeshRobustRepair.NotCleanReason(mesh, checkSelfIntersections: true)`, and the volumes agreed to the 1e-9 the probe prints (rounded to 1e-9). The tree returns up to 21 % more triangles on dense packings and a different triangulation (the meshes are bit-identical only on the lattice), so choose by speed and do not expect the same mesh.

To estimate the overlap degree of your own input, count for each body the other bodies whose bounding box intersects its box and take the mean (`UnionTreeExample.MeanBoxOverlapDegree`). The threshold above is for balls and their true overlaps; box overlaps over-count (the 8 balls of the example overlap 6 others each, their boxes 7), so the box figure at which to switch is somewhat higher. It was not measured for boxes.

Measurements and why one call grows faster on dense packings: [the study][o1] and the probe [ProceduralSphereUnionProbe](../../benchmarks/ProceduralSphereUnionProbe/README.md).

### Batch One-Against-Many (`IntersectEach` / `DifferenceEach`)

```csharp
var statuses = new ExactMeshBoolean.BooleanStatus[tools.Count];
DMesh3[] intersections = ExactMeshBoolean.IntersectEach(terrain, tools, b => b.SafeRounding = true, statuses);
DMesh3[] differences = ExactMeshBoolean.DifferenceEach(part, tools);
```

`terrain` and the tools are closed solids here: an open one is refused (`statuses[i]` is `OpenInput`) unless the lambda also sets `b.AllowOpenMeshes = true`.

Each entry is bit-identical to running an independent boolean against `terrain` / `part`, while validating and orienting the base mesh only once and running bodies in parallel.

### Input Orientation & Open Meshes

- **Solids stored with both sides (`ReadOneSide`, default `true`):** files made for renderers can store every triangle of a solid once for each side. The two cancel in the winding number, so the solid would be missing. The boolean uses a copy with the side that faces out and names the input in `DoubledInputs`; look at the result if `UnclearSides` is set there. Set `ReadOneSide = false` for meshes in which opposite triangles have to cancel. Sheets are used as given. Rules: [Solids Stored With Both Sides](#solids-stored-with-both-sides-doubledpartsmode).
- **Inconsistent orientation (`Orientation`):** Closed inputs with flipped triangles are refused by default (`Orientation = Refuse`, `Status = InconsistentOrientation`) because inside vs. outside is ambiguous. Set `Orientation = AreaMajority` to reorient each component by its larger area part (`ReorientedTriangles`). `ExactMeshBoolean.Resolve(mesh)` always reorients as a repair operation.
- **Orientation by nesting (`Orientation = ByNesting`):** an input that is closed modulo 2 and embedded is oriented by the parity of the crossings of one exact ray per component (the solid is the odd-depth region: nested shells and consistently inside-out inputs come out right). An input that self-intersects and is inconsistently oriented is refused with `SelfIntersectingInconsistent`; in such a mesh a consistently oriented component that encloses a negative volume is refused with `InconsistentOrientation`.
- **Inside-out inputs (`CountInsideOutCells`):** `InsideOutCells` counts the closed components that are inside-out (the solid is empty or reversed) when `CountInsideOutCells` is set (off by default and then free; on, up to about 10 percent on 800k-triangle inputs, within noise below 200k). `SolidBooleanPipeline` sets it and refuses such an input by default (`InsideOutInput`, `AllowInsideOutInputs`). It asks one triangle per component, and a thin one (height below a tenth of its longest edge) only if all are thin, because rounding can turn it over. One exception: thin inside-out components are dropped, see [below](#thin-inside-out-components-droppedinsideoutcomponents). `Orientation = ByNesting` derives the enclosed solid only for an embedded input: a closed input that self-intersects keeps its given orientation, and the refusal then names its self-intersections instead of recommending `ByNesting`, and in every mode names an input that is a closed copy made by the input repair (`Report.RepairedInputs`). `MeshAutoRepair` closes an open, non-planar sheet with a fill of its boundary loop that the sheet crosses, so the copy self-intersects (and can be inside-out in part): the pipeline checks every `MeshAutoRepair` copy exactly and refuses one that self-intersects where the input did not (`OpenInput`; an open cutting surface is not a solid).
- **Open inputs (`AllowOpenMeshes`):** Off by default: an open input without the role `Sheet` fails with `Status = OpenInput`, and the error names the inputs. Set `AllowOpenMeshes = true` to state the generalized winding number rule. Open inputs are then classified by generalized winding number (`> 0.5`; `ExactWinding[i]` is `false`), using the exact Antipodal Method below 20,000 boundary segments (hierarchical above 1,000 segments) and fast winding numbers above that cap. On the Antipodal path a piece whose value is undecided is never read as outside: it is evaluated again with a wider error bound that is taken only where it decides the threshold, and a piece that nothing decides (a rim piece whose centroid lies within the rounding distance of a boundary edge, where the winding number takes every value between its two sides) gets the fast winding number, counted in `Counts["antipodal_unresolved"]` and `Counts["antipodal_fast_winding"]`. That value has no error bound, as on the fast-winding route, and it is a sum of `Math.Atan2` terms (through `MathUtil.TriSolidAngle`), each of which can differ by 1 ulp between runtimes, so a value near 1/2 can be classified differently on another runtime; on one runtime it is the same in every run, serial or parallel. Which pieces reach that branch depends on the rays (the `Seed`) and on the evaluation levers (per patch, traced), as for every value near a tie. Where an open boundary meets other sheets along an edge with conflicting orientations, pieces are left unjoined (`ConflictEdges`, always `0` for closed inputs).

### Thin Inside-Out Components (`DroppedInsideOutComponents`)

`SolidBooleanPipeline` drops a thin inside-out component of a closed input before the boolean instead of refusing the run with `InsideOutInput`. Typical case: two nearly coincident sheets of the wrong orientation, a residue that the rounding cannot resolve.

- **What is dropped:** a component (by edges) of a closed input that is not a sheet, closed and consistently oriented by its edges, with an exactly negative volume and a thickness `2|V|/A` below its bound (see **The bound**), where the rest of its input has a winding number of 0 or less at one of its vertices (exact; it lies outside the solid there). It is dropped from a copy (the caller's mesh is not changed) and listed in `Report.DroppedInsideOutComponents` (input, triangles, volume, area, thickness, bound, extent, centre).
- **The bound:** `1e-5` (the default `RoundingMaxDisplacement`) times the extent of the component itself (`Extent`; `Bound` = `1e-5 * Extent`). The extent is the largest distance from the component's first vertex (lowest vertex index) to its other vertices, between half its diameter and its diameter; it scales exactly with 2^k and moves only by rounding under a rotation or a translation, so the decision does not depend on the orientation (the axis-aligned box diagonal did, by up to sqrt(3) for a flat plate). A residue is two nearly coincident sheets, thin by its own extent; a part that is not (a real 10 x 10 x 0.01 plate: 1e-3 of its extent) is refused with `InsideOutInput`, whatever the other components of its input or the other inputs are. It is fixed (`ConfigureBoolean` does not change it), and the magnitude is compared in doubles, the sign decided exactly. A rule in units in the last place of the coordinates was not used: a residue of a chain of booleans is as thick as that repair's drift whatever its ulps (see [SAFE_ROUNDING](../internal/design/SAFE_ROUNDING.md), #1216), and a placement-dependent rule would decide by the position of the part.
- **Stored several times:** a residue that is there more than once at the same place, or as loose triangles, has open edges and is no component by edges. Its parts are then joined by the positions of their corners, and the same rule decides.
- **What stays:** a cavity (every vertex inside the rest, also of a shell closed only by position, and also a thin one or one that touches the wall: vertices on the rest or within the touch distance of it are skipped); a component that is not thin (turned by the default `RepairOnRefusal`, refused without it); every component of an input that has nothing else. Not with `AllowInsideOutInputs` or `Orientation = ByNesting`.
- **Runs that succeeded can change:** a thin inside-out lens that crosses a face of the solid used to give `Success` with a sliver of the lens cut out of the solid; it is now dropped and the solid stays whole. A thin lens inside an empty cavity is outside the solid (the winding number there is 0) and is dropped too.
- **Limits:** a thin component that crosses the rest with every vertex inside it stays and is handled as before. (a) A residue more compact than about 1e5:1 (thickness 1e-5 or more of its own extent) is refused with `InsideOutInput` even when it lies within the rounding drift, which is bounded by 1e-5 of the model diagonal ([SAFE_ROUNDING](../internal/design/SAFE_ROUNDING.md)), not of the residue's extent (example: in an input of diagonal 1000, a flipped lens 0.01 x 0.01 x 1e-6). Observed residues are about 6.5e-13 of the diagonal, so in practice only tiny compact ones are affected, and a refusal is the safe failure. (b) Any inside-out component, a real one too, is dropped when it is thinner than 1e-5 of its own extent (eg a flipped foil 100 x 100 x 0.0005: dropped with `Success` and `Clean`, as on master): check `Report.DroppedInsideOutComponents`, as `Status` and `Report.Clean` do not show a drop.
- **Cost:** one pass over the connected components of every closed input on every default run (about 140 ms on a closed sphere of 1.6M triangles, against about 30 ms for `IsWindingClosed`); the exact work runs only for thin candidates.

### Open Inputs That Enclose Nothing (`OpenInputsWithoutEffect`)

An open input without a role is classified by the generalized winding number above 1/2. A flat or shallow sheet usually stays below 1/2, so as the tool of a Difference it cuts nothing: the result is the first mesh, with `Success` (#1211). `ExactMeshBoolean.OpenInputsWithoutEffect` lists such inputs after a successful `Compute()` (indices as in `Meshes`, ascending; empty otherwise):

- **Listed:** an open input (not a `Sheet`) at one of whose pieces the result would depend on it (for a Difference: a piece of a tool inside the first mesh and outside the other tools), while no decision of the classification changes when its winding number is taken as 0: the result is the one of an input that encloses nothing. For the tool of a Difference or an operand of a Union that is the result without it; for an operand of an Intersection or the first mesh of a Difference it is the empty result. Decided with the integers of the classification; no tolerance.
- **Not listed:** closed inputs; a sheet with the role `Sheet`; an open tool that does cut (a deep cup); in a Difference, a sheet that does not reach the first mesh or a tool hidden inside another tool (a closed one would vanish there too).
- **Each by itself:** every listed input could be taken as empty alone. Two listed inputs can still have an effect together (the same open tool given twice: either could be left out, not both).
- **Limit:** the list says that the result is the one of an input that encloses nothing, not that the result is right. An open input that changes the result is not listed, also where the change is wrong (pieces kept where its winding number crosses 1/2, eg a flat sheet that is not planar in doubles after a rotation far from the origin). The result is then usually not closed: check it (`MeshRobustRepair.NotCleanReason`). Not evaluated with a `WindingPredicate`.
- **What to do:** give a cutting surface the role `Sheet` (next section), or use the swept tool (the recipe below) for a sheet that ends inside. With the default `AllowOpenMeshes = false` an open input without a role is refused, so the list can only be non-empty where the caller set `AllowOpenMeshes = true`; the `OpenInput` error names the inputs by index and these ways out. `SolidBooleanPipeline` sets it, and tries an open Difference tool without a stated role as a sheet first (its sheet route).

### Open Cutting Surface (Sheet Role)

An open cutting surface used as the tool of a Difference is stated, not repaired: `InputRoles` gives it the role `Sheet` (`ExactMeshBoolean.Roles` for the boolean alone). The first input must be closed; the part of it behind the sheet (the side the normals point away from) is inside the tool and removed, the part in front stays, decided exactly (no threshold, no repair, no reorientation of the sheet). It is refused, with `BooleanStatus` `SheetRefused`, `SheetReason` and a witness in `Error` (and the `SheetWitness*` fields of the boolean), where the sheet does not define the sides: in a Union or Intersection or as the first input, not an oriented manifold surface (`NotSurface`, `OrientationInconsistent`), a free edge of the sheet inside the first input (`RimInsideWorkpiece`; a rim exactly on its surface is a cut), a part of the first input in front of one piece and behind another (`SidesInconsistent`: a ring, a spiral; also two shells of the first input whose boxes nest, with a mark of each label on them: two cells of different shells are joined by no edge and may be one region of material, so a cut through a hollow body is refused, also where it is consistent, as the nesting of the shells is not looked at; shells with disjoint boxes are independent), a sheet that only touches the first input's surface (every piece of it that meets the first input lies on the surface: a patch or a full sheet on a face, no piece inside) separates nothing and is refused as `UncutComponents`, whatever `UncutSide` (`ExactMeshBoolean.SheetUncutSide`) says (its contact would mark the whole input, which would then be removed or left as it is, with `Success`), and a part of it that no piece touches (`UncutComponents`, or the side stated with `UncutSide` / `SheetUncutSide` when the first input has one shell; with several, whether the part is a cavity of a cut part needs the nesting of the shells and is not decided; and only when every part of the sheet shares an edge with the first input's surface or with a part that does: a closed bubble or any other part that floats inside the first input is refused as `FloatingComponent`, also where it would be right, because its cell may be the same region as a cell with the other label). A free edge of a piece that belongs to another tool or sheet shows as `SidesInconsistent`, not `RimInsideWorkpiece`. A part of another tool inside the first input that touches neither the sheet nor its surface is refused too, as `UncutComponents`; the triangle that the message then names can be `-1`. The cells are those of `mesh_ops/ExactMeshCells.cs`. `Orientation` (`Refuse`, `AreaMajority`, `ByNesting`) and the inside-out count apply to the solid inputs only: a sheet is never reoriented, oriented by nesting or counted as inside-out.

### A Sheet That Ends Short of the Surface

A sheet meant as a through cut can end a little short of the workpiece's surface (by about 0.1 % to 1 % of its size); the sheet role then refuses it with `RimInsideWorkpiece`, because a free edge inside the workpiece leaves "the side behind the sheet" undefined. `gs.MeshSheetExtension` ([SheetExtensionExample](../examples/SheetExtensionExample.cs)) continues the rim straight up to the surface, so that the sheet role can cut. It is opt-in: no operation of the library calls it, and without a call nothing changes.

**Experimental:** the class, its results and `SolidBooleanPipeline.SheetExtension` may change. Measured 2026-12-26 on ten real surfaces trimmed short by a plane, against made workpiece faces (most at shallow angles), 5,425 trials with one rim in the workpiece ([#4136](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/4136#issuecomment-8084117734)):

- **It often refuses:** 4,476 trials (83 %) ended as `GrazingExit`, also where the straight extension would have been right; noise in the rim's triangles is enough. A cleanly meshed rim is probably refused less often.
- **A success can be wrong:** of 744 accepted extensions, 14 ran somewhere else than the real surface, which was curved or turned beyond the rim. The warning `CurvedExitMayGraze` marked 2 of the 14, a small sample.

Look at the extended sheet (`Report.Candidate`; the pipeline reports only the added area) before you rely on a cut along it.

**The diagnosis first.** `Diagnose()` builds nothing (no strip, no imprint, no cut) and says, per run of rim edges inside the workpiece: the largest and the mean depth of the rim (`MaxDepth`, `MeanDepth`, absolute and relative to the sheet's bounding box diagonal), the length of the rim that is inside (`InsideLength`, measured per rim edge: an edge can be inside while both its ends are outside; `InsideLengthRelative`, `InsideLengthShareOfRim`), `NoExitWithinLimit` where the rim is deeper than the limit (5 % of the diagonal by default, `MaxExtension`), `GrazingExit`, and the estimate `U`. A caller can report "the rim is N % of the diagonal inside the workpiece, at most M % deep" for a refused cut without trying the extension. The depths are sampled (`DiagnosisSamples` points per inside stretch): a lower bound of the largest depth. Where shells of the workpiece overlap or nest, a depth goes to where the ray leaves the solid. The diagnosis alone is often the answer: a rim 30 % of the diagonal deep is a sheet that ends inside, not one that ends short (use the swept cut below, or fix the input); a rim 1 % deep is the helper's case.

**What the extension builds.** For each free edge that meets the interior (chosen per edge, not per end: a straight rim across a round workpiece has both ends outside) every rim vertex is continued along the mean of the two outward normals in the planes of its rim triangles up to the first exit of that ray plus a small overshoot; one quad per rim edge, subdivided along the edge where its outer edge would pass back through the workpiece, oriented like the triangle it continues. `Compute()` returns the sheet with the strip added: a copy with the original vertex and triangle ids, positions and corners unchanged; the ids of the added vertices and triangles are not part of the contract. New triangles take the triangle group of the rim triangle they continue and new vertices copy the normal, colour and uv of the rim vertex they come from. A sheet with no rim edge inside the workpiece is returned unchanged (`Report.Extended` is `false`). Which rim edges meet the interior is decided exactly (exact winding number and an exact "on a triangle" test for the rim vertices and for the midpoint of each stretch of an edge), so a rim 1e-14 short of the surface is found as well as one 1 % short. Pass the other tools of the Difference in `OtherTools`: the strip may meet none of them.

**What is exact.** The construction is in doubles; what accepts it is exact: every new point is strictly outside the workpiece (the exact winding number is 0 and no triangle contains the point), the strip meets the workpiece's surface in exactly one connected curve per run and has no coplanar contact (`ExactMeshImprint` with `LabelCurves`; this refuses a thin free pin in a slot, which the sheet role alone would accept and cut through), the strip meets neither the sheet, nor itself, nor another tool (exact triangle intersection), and the sheet role of the exact boolean accepts the extended sheet (`VerifyWithSheetRole`, on by default; `Report.Cut` is that cut; with `false` Success means only that the helper's own checks hold, the sheet role was not asked). In doubles are the choice of the candidate points, the depth limit, the exit angle limit (`DeltaMin`, `AngleMargin`) and the test that no strip triangle is turned against the sheet triangle it continues; they refuse earlier than the exact checks would. A ray through an edge or a vertex of the workpiece, or a grazing exit, can only cause a refusal, never a wrong cut.

| Status of `Compute()` | Meaning |
|---|---|
| `Success` | `Result` is the extended sheet (`Report.Extended`), or the sheet unchanged where no rim edge meets the workpiece's interior |
| `DepthAboveLimit`, `NoExit`, `GrazingExit` | the rim is deeper than the limit, at a point of the strip or at a sampled point between them (`Report.MaxDepthRelative` and the witness give the depth), a ray has no exit, or an exit is at a grazing angle |
| `NewPointNotOutside`, `OuterEdgeInside`, `InvertedQuad` | the continuation cannot be built: a ray runs on a face or through material after its exit, the outer edge cannot be got out of the workpiece, a notch narrower than the depth folds the quad over |
| `CurveRule`, `CoplanarContact`, `MeetsSheet`, `MeetsItself`, `MeetsOtherTool` | the exact checks of the strip: it pierces a pin or wall between two rim vertices, lies in a face's plane, or meets the sheet, itself or another tool |
| `BowtieVertex`, `NoDirection`, `SheetNotSurface`, `WorkpieceNotClosed`, `InvalidInput` | the input: a rim vertex with more than two rim edges (no per-wedge points are built), cancelling normals, an edge used by more than two triangles or a seam at a rim edge, an open workpiece, empty or non-finite input |
| `SheetRoleRefused`, `CutFailed`, `CutNotClean`, `UncertaintyAboveLimit` | the last check: the sheet role refuses the extended sheet (`Report.SheetReason`), the cut failed or is not clean, or `U` relative to the smaller part is above `MaxUOverSmallerPart` (off by default) |
| `GapBelowResolution` | the next surface behind an exit (a triangle the ray hits, or an edge it passes within the tolerance `tolOn`) is closer than twice the least overshoot (a very narrow slot): the new point could not be kept short of it |

`NoExit`, `ImprintFailed`, `ConstructionFailed` and `CutFailed` are defensive: no input is known that produces them (a point inside a closed workpiece has an exit; the imprint, the append and the cut of finite inputs do not fail), and they are never Success. Every refusal has a witness: `Report.Witness` (text), `WitnessPoint`, and the free edge and the rim vertex of the sheet it is about (`WitnessEdge`, `WitnessVertex`). The run it comes from has it too (`Report.Runs[i].Refusal` and `Witness`); a refusal of the whole sheet, the cut's, is in every run, and one from before the runs are found (the input) has none.

**A curved sheet.** The strip is straight and the refusals do not follow the sheet's curvature. The report says where that matters: `Runs[i].CurvedDelta` is the tilt the curvature behind the rim gives over the depth, and `CurvedExitMayGraze` warns that with it an exit would be grazing. Treat such a cut as uncertain. The curvature is fitted and counts only above the noise, so it is under-read or 0 on coarse noisy sheets; on very rough ones it can read high.

**What it does not guarantee.** That the sheet was meant to go through: that is intent, not geometry, and no rule can decide it (a body with a missing face used as a sheet would be continued into the pocket its caller probably meant; the helper takes the role you state and has no convention for a shell). That a curved sheet continues with its curvature: each rim triangle is continued in its plane. `Report.U` (and `Runs[i].U`, `URelative` to the smaller part of the cut once a cut exists, `URelativeToWorkpiece`) is a first-order ESTIMATE of how much the cut would differ for a continuation tilted by the sheet's own turning, not a bound; volumes are those of the solid, space that two shells share counts once; on the spike's curved sheets (a cylinder segment, a dome, a tray) the cut differed from the smooth surface by 24 % to 57 % of `U`. The measure of the sheet's size is the diagonal of its bounding box, which a rotation changes, so a rim close to the limit can be continued in one frame and refused in another; the strip at a corner of a curved rim depends on the frame by rounding (scalings by powers of two and repeated runs give the same sheet bit for bit). A rib on the wall that the strip cannot go round is refused (`InvertedQuad`) in some frames and cut correctly in others. What the rules enforce is weaker than "nothing but the band up to the first surface": a pin that stands beyond the first exit on a thin neck that attaches it to the exit wall is cut through (the strip's curve stays one component, and no continuation that ends outside could avoid the neck); the curve rule is topological. The helper's cut is checked for cleanliness too (`CutNotClean`: a workpiece with touching shells gave a cut with self-intersections), and a gap behind an exit below twice the least overshoot is refused (`GapBelowResolution`).

Cost, one machine (Windows, .NET 10), medians of runs after a warm-up, a planar sheet whose far edge crosses a sphere ([benchmarks/SheetExtensionProbe](../../benchmarks/SheetExtensionProbe/README.md), `results/cost.md`); the cut is the sheet role's Difference of the extended sheet, run as the last check. The diagnosis and the construction are linear in the sheet and dominated by the workpiece's box tree and exact winding cache plus the per-rim-edge queries; at 80,000 sheet triangles the diagnosis is a fifth of the cut. (A quadratic check of the sheet's edges, found in review, made it 3.3 s at 80,000 triangles before it was fixed.) The small rows are dominated by fixed costs and vary by a factor of two between runs:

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
| `AlsoAutoRoutedTools` | also an open tool that the pipeline routed to the sheet role by itself (no entry in `InputRoles`); read the warning below |

- **Warning for `AlsoAutoRoutedTools`:** a routed tool may be a closed body that lost a face near the surface, which shape cannot tell from a sheet; it is then continued and cut as an open surface, with `Success`, instead of being repaired by `InputRepair`. Example: a box tool [3,7]^2 x [2,9.95] without its lid in the cube [0,10]^3: `AutoRepair` without the option gives a closed cavity (volume 872.8); this mode gives an open pocket (872.0), a clean `Solid`, and nothing in `Status` or `ResultKind` says so. The only signals are in `Report.SheetExtensions`: `Stated == false` and `AddedArea`. Use `StatedSheets` where a tool may be such a body.
- **The order of a run:** the direct sheet cut; then the grid retry (`AutomaticSteps`: it answers a rim that is meant to lie in a face, exactly, with no convention); then the extension, on the inputs as given (not the snapped copies of the grid retry); then, for a routed tool, the fallback to solids. A flush rim is therefore cured by the grid and never extended. When `InputRepair = ThickenOpenSheet` is set, unstated open Difference tools bypass the sheet route altogether (so `AlsoAutoRoutedTools` does not run on them; explicit `InputRole.Sheet` tools still use the sheet route and `StatedSheets`).
- **Several sheets:** the sheet role names one refused sheet. Only that sheet is continued, then the cut is tried again; each sheet at most once per `Compute` (n short sheets: at most n + 1 cuts). A sheet that cuts is not touched. The strip is checked by the helper against the other tools of the Difference (a solid or a sheet that is fine); another short sheet is left out of that check and is checked when it is extended in its turn, with the first strip among its tools. After the run with all extended sheets has cut, every strip is checked once more, exactly, against all the other tools (a sheet in full, with its own strip): a strip that meets one refuses the whole extension, so that the decision does not depend on the order of the inputs (the check runs whenever a sheet was extended, with one extended sheet too, and on the meshes as the run's boolean gets them from the inputs: snapped, with `InputGrid`; the thin inside-out components that the run drops from closed inputs are not seen).
- **A refusal changes nothing:** if the helper refuses (a rim deeper than the limit, a strip that meets another tool, `CutNotClean`, `GapBelowResolution`, any status of `ExtensionStatus`), or the run with the extended sheet fails, the run goes on exactly as without the option, the hole-fill fallback of `InputRepair` included. The route step `SheetExtension` and `Report.SheetExtensions` say what the helper answered.
- **Measured on the inputs as given:** `MinThickness` and the thin-input checks see the sheet without the strip. `UncutSide` is passed to the helper's cut and to the run. The helper's `VerifyWithSheetRole` stays on.
- **The report:** `Report.Route` gets a step `SheetExtension` (`Reason`: which sheet, stated or routed, and that the sheet role refused it; `Change`: the strip that was added, its depth and added area, or the helper's refusal and that the run goes on without it). `Report.SheetExtensions` lists one `SolidBooleanSheetExtension` per try, also a refused one: `Input`, `Stated`, the helper's `Status` and `Reason`, `Applied` (the strip was added and a run got the extended sheet), `InResult` (the run that is the result used it), the sheet's `Diagonal` and the `Depth` of its rim inside the workpiece (absolute and `DepthRelative` to the diagonal), `AddedTriangles` and `AddedArea` (the strip's area inside the workpiece: the surface that the cut has and the caller's sheet did not). `Report.SheetExtensionMilliseconds` is the time of the helper. `ResultKind` is not changed by the extension except through the result.
- **`NoInventedSurface`:** the extended sheet is a reference surface of the check, so the strip is not invented surface of a repair; the `Verification` step says so and gives the added area. A result that is on the strip is on a surface the caller did not give: `AddedArea` is the number to look at.
- **Frame dependence:** the depth limit is a share of the sheet's bounding box diagonal, which a rotation changes. A rim between about 3 % and 9 % of the diagonal (the limit of 5 % against a diagonal that a rotation changes by up to a factor sqrt(3)) can be continued in one orientation of the inputs and refused in another: the same absolute depth is a smaller share of the larger diagonal of a rotated flat sheet (measured: a rim at 5.5 % is refused in the frame of the axes and continued in a rotated one), and a sheet whose rotated box is smaller (a tilted, bent or curved one) goes the other way. A caller must not promise the same answer for a rotated input near the limit; far from it (below about 3 %, or above about 9 %) the outcome is the same in every frame. Scalings by powers of two give the same result bit for bit, translations and other scalings the same outcome and the same volume within the rounding of the frame. Where the sheet is continued, the cut is the continuation's in every frame; no wrong cut was seen in any.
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

### Exact Translational Swept Volumes (`ExactMeshSweptVolume`)

`ExactMeshSweptVolume` computes the exact polyhedral translational swept volume of a closed, outward-oriented tool mesh along a piecewise-linear polyline (`M ⊕ polyline`). It builds the boundary cycle directly from the tool's front triangles and the walls on their contour, then resolves it with `ExactMeshBoolean` (`w > 0`). Example: [SweptVolumeExample.cs](../examples/SweptVolumeExample.cs). Design and proof: [SWEPT_VOLUME.md](../internal/design/SWEPT_VOLUME.md).

- **Self-intersections and internal voids:** Arbitrary overlapping passes, reversals, and closed loops resolve in the exact winding arrangement without grid aliasing, preserving both through-holes and internal cavities of hollow tools. Self-overlapping positive tools (`w >= 2`) are resolved once via `ExactMeshBoolean` before sweeping.
- **Direct unrounded subtraction:** Call `BuildExactSweepCycle(out status, out error)` (or `ToExactMesh(out status, out error)`) to obtain the closed world-space 2-cycle and subtract it directly from a workpiece or chunk in a single `ExactMeshBoolean` (or `ExactMesh`) with one final rounding.
- **Options:** `SafeRounding` and `SimplifyFlatRegions` default to `true`; `BatchSegments` (default `16`, `0` = single arrangement) selects the chunked balanced merge tree; `TrackSegmentGroups` tags output triangles by start pose (`0`) or segment (`k + 1`); `MaxPieces` bounds the arrangement; `RepairRetryOrders` (`0..3`) retries rounding repair edit orders; `Cancellation` stops cooperatively between stages.
- **Scope:** Rigid rotations are not implemented in this version (they remain gated in [SWEPT_VOLUME.md](../internal/design/SWEPT_VOLUME.md#6-open--gated-design--6-dof-rigid-rotation-pr-2-unproven)).

### `SafeRounding` & `StrictRounding`

Nearly coincident inputs can create exact vertices that round to colliding `double` positions, leaving slivers or self-intersections. `SafeRounding` (on by default) runs `MeshRoundingRepair` after rounding and verifies the output exactly (`RoundingClean`):

- **Displacement bound:** Every untouched triangle is the exact rounded output. Repaired edits stay within `Rounding.MaxDrift <= RoundingMaxDisplacement * diagonal` (default `1e-5` of the largest connected component's diagonal, plus a few ULPs far from the origin controlled by `RoundingUlpFactor` or `RoundingAbsoluteTolerance`). Edits exceeding the bound are rejected.
- **A result that stops at the bound (#2757):** The bound covers all edits around a defect together. If removing tiny exact faces (edges about 1e-8 to 3e-6 of the diagonal, area below `1e-12 * diagonal^2`) needs more, the repair uses the whole bound and returns with `RemainingDegenerate > 0`, `RoundingClean == false` (`StrictRounding`: `RoundingNotClean`). Seen once in 1800 results of 600 ABC pairs (a model against its mirror image). `RoundingMaxDisplacement` ten times the default made it clean (volume change 1e-6 relative). The default stays; a larger bound is the caller's choice.
- **A larger bound does not always help (#1047):** On two large Thingi10K models, ten times the default bound still left defects and the repair used the whole bound each time, so another cause is at play there. Do not read `RoundingMaxDisplacement` as a general fix.
- **Volume change:** The bound is on the distance, not on the volume: a repair that moves the surface by `MaxDrift` changes the volume by up to that distance times the area (seen: 6.5e-9 on a body of volume 44 after a cut that starts on the face of the previous cut, #2571), so `V(A - B)` can differ from `V(A) - V(A n B)` by far more than rounding (1e-15). `ExactMeshBoolean.Rounding.VolumeChange` (`VolumeAfter - VolumeBefore`) is that change (including minus the volume of any component the repair removed as tiny or thin, `Rounding.RemovedComponents`); it is 0 when the repair changed nothing. Callers that need the volume of the exact solid use `SafeRounding = false` or `ResultExactVertices`.
- **Effort budget:** Controlled by `RoundingMaxPairTests` (default 5M, scaling with initial defects via `RoundingPairTestsDefectScale` and `RoundingPairTestsMaxGrowth`, and summed over the parts of the mesh that hold defects, up to 8, weighted by their size and at most `RoundingMaxPairTests` times `RoundingPairTestsMaxGrowth`, #2763). The repair's evaluations are charged the exact triangle pair tests they make plus 1/16 of the box neighbours they count (#2380), so that fan caps of thousands of slices finish clean while the time of the enumeration stays bounded.
- **What the neighbours count (#2478):** The neighbours counted are those the edit does not remove and the star filter does not take; the hub index lists little more than these, so a repair at a vertex of thousands of edges stops later or not at all.
- **The scan charge (#2478 lever B):** A query that the hub index or the batch answers is also charged the vertex-star size of its hub, at 1/1024 pair test per triangle, so that the effort follows the mesh and not the structure that lists the star. The contract and the pinned ledger tests: [ROUNDING_EFFORT_CHARGE.md](../internal/design/ROUNDING_EFFORT_CHARGE.md).
- **Strict mode:** Set `StrictRounding = true` so an unclean result fails with `Status = RoundingNotClean` (no `Result`) rather than returning remaining defects (`Rounding.RemainingIntersections`, `RemainingDegenerate`, `RemainingFalseContacts`, `RemainingCrossedContacts`, `ScaleDisparity`). `AcceptThinRemovedThickness` (default 0, off; no effect without `StrictRounding`) accepts a rounding whose only blemish is removed solids (`RemovedResolvable`) that were measured before the edits, have a positive area and are at most that thick (2 |V| / A) and at most `Rounding.MaxLength` thick; `AcceptedRemovedVolume` is their summed volume and `RoundingClean` stays true.
- **`RoundingClean` is not `NotCleanReason(Result) == ""` where the exact solid touches itself:** `RoundingClean` exempts a position where the exact result touches itself (the duplicated vertices of one exact point, counted by `Contacts`) and requires that the rounding made none (vertices of different exact points at one position, `RemainingFalseContacts`) and that nothing else touches or crosses. `NotCleanReason` counts every touching pair, so it says `"self-intersections"` at such a position while `RoundingClean` is true (see "Touching solids" under "What `NotCleanReason(result)` covers"). Examples with exact coordinates: two unit boxes united along an edge (`Contacts == 2`) or at a corner (`Contacts == 1`), and the procedural plate case of #1431; both are pinned in `ExactBooleanInputContactsTests`.
- **Sheets that cross in a contact edge:** Where the exact solid touches itself along an edge, the rounding can turn two nearly coplanar triangles past each other. The repair moves one or several points near it within the displacement bound; if that is not enough, it is done again without the edits that cross sheets, which on a mesh of 500,000 triangles can take 10 s more. What is left is counted (`Rounding.RemainingCrossedContacts`; 0 where crossings or contacts of the rounding are left, then nothing was looked at), and `RoundingClean` is `false`. An edge at an open part is not changed. `RoundingConflictSearch = false` leaves out all but the moves of one point.
- **Crossings on thin sheets:** Where two inputs are nearly coplanar, a crossing or a contact made by the rounding can be left that no single move removes. The repair then moves two vertices together, or up to eight around the defect, by at most the displacement bound (`ExactMeshBoolean.RoundingConflictSearch`; by default with `StrictRounding` only, set it to `true` to have it without; design: `docs/internal/design/SAFE_ROUNDING.md` sections 9.2, 9.5). `SolidBooleanPipeline` does so only in one last run after all its steps failed (route step `ConflictSearch`). A result that is clean without it is the same bit for bit.
- **Defects left on open surfaces: `RoundingLeftoverCure` (opt-in, #3913):** the repair keeps every vertex at an open edge, so an open result can stay unclean although a small move would help. With the option the repair moves whole points, those at open edges and seams too, within the displacement bound; all copies of a point move together, so no seam opens. Triangles and vertices stay the same, only positions change. A result that is clean without it is the same bit for bit; with `RoundingRetryOrders` too, the cure runs before the retries, so a result that a retry would have cleaned can be another clean one.
  - What it gives: a clean mark, and a next cut that starts from a clean mesh. Of 42 results left unclean, 12 had a new defect after the next cut. On 163 random real leftovers it cleaned 107 (82 of 104 open results, 25 of 59 closed ones). The surface is not nearer to the exact one than without the option.
  - What moves: rims of an open mesh by up to the bound, and walls that only touched can part. Do not use it where a rim must match a neighbour exactly.
  - What it costs: nothing for a clean result. On these a cure added about 2 s at most, a failed one about 2 s in the median and up to 9 s; `RoundingLeftoverCureMaxPairTests` (default 12.5 million) limits it. More than 1,000 defects are not tried.
  - What can stay: tangles, and triangles with two corners at one point. `RoundingClean` is then false as before; there can be fewer defects.
- **Fixed corners of the last resort:** For a degenerate triangle that no other edit removes, the repair's joint stage moves two corners together (`MeshRoundingRepair.JointMoves`); where the free corners alone cannot, it also moves a corner that is an input vertex of the Boolean (`FixedVertexF` is a preference there, `JointMovesWithFixedCorner` counts it), by at most the displacement bound, and tries free pairs with two step sizes. The work of its searches that make no move is capped for the stage (about 32 triangles it cannot repair: a mesh with hundreds of them does not add seconds per triangle). A result that was clean before is unchanged bit for bit; one that was `RoundingNotClean` for such a triangle can now succeed with an input vertex moved (design: `docs/internal/design/SAFE_ROUNDING.md` section 9.1.1). `FixedHard = true` on a `MeshRoundingRepair` used directly keeps those vertices where they are.
- **Seam-locked repair: `AllowZeroAreaLockedFlips` (opt-in, #2904):** a `MeshRoundingRepair` used directly with locked edges (`LockedEdgeF`) leaves the exactly zero-area triangle that the rounding of an exact sliver on a locked seam can produce. With the option the repair flips its longest edge when no `LockedEdges`/`RuleLockedEdges` entry holds it and both new triangles have a positive area (decided with exact predicates). No vertex moves and the covered set is the same, but the edge a-b disappears and the chain a-c-b takes its place, so a `LockedEdgeF` rule for (a, b) no longer applies to it. Default off: the output is unchanged.
- **Coincident twins on a locked seam: `AllowZeroVolumePocketRemoval` (opt-in, #2904):** rounding can leave two vertex ids at one position joined by a zero-length edge with a zero-thickness fold between their stars; the plain contraction is refused there. With the option the repair merges the twin into its partner, drops the triangles with a repeated vertex and removes the back-to-back pair together. Nothing moves and the volume is unchanged; it is only done where the vertex keeps one closed ring of triangles (no bowtie, no rim vertex) and, with `FixedHard`, never gives up a fixed vertex for a free one; otherwise the plain contraction is tried as without the option. Default off.
  - The fold's distance to the rest of the surface counts in `MaxDrift`; a fold larger than the bound (`MaxDisplacement`) stays.
  - A seam vertex the fold alone used can vanish: let neighbouring chunks agree.
- **Folded pair at coincident twins (same option):** two triangles on the same three positions, one in each direction, that share an edge while their third corners are two vertices at one position (not joined by an edge) count as a crossing. The repair drops both and merges the two vertices, also where they are fixed.
- **Speed / exact output:** Set `SafeRounding = false` for plain rounding (faster, or when consuming `ResultExactVertices` directly).
- **Slow case, thousands of points on one near-circle in a flat face (#2230):** a box that cuts a cylinder of 32,000 sides can take 30 s to about 70 s on 4 cores, 10 to 25 times the expected 3 s; many positions of the box take only a few seconds. The time goes into the flips that shape the flat face and into the rounding repair's search for crossing pairs, both growing with the square of the point count. At 8,000 sides it takes 3 s. Some such cuts end with `RoundingClean == false` (degenerate triangles). Coarsen such circles where the application allows it.
- **`ResultExactVertices` entries that are not points:** `ExactMeshImprint.ResultExactVertices` has one entry per vertex id of `Result`, taken before the repair: a vertex that the repair removes keeps its point, and the entry of a free id (an id of the target that is not in use and that no new vertex took) is `default(ExactPoint3)`, whose `W` is 0; every point made by the library has `W > 0` (there is no other public test: `W` is a public field), so a caller recognises such an entry by `entry.W.IsZero` and must not convert it: `ExactPoint3.ToVector3d()` and `ExactPoint3.ToDouble` throw `DivideByZeroException` for it (on purpose: a zero from 0/0 would hide a caller's bug). `ExactMeshBoolean.ResultExactVertices` holds a point in every entry.
- **Rounding is to nearest:** an exact vertex is converted to the nearest `double` (`ExactPoint3.ToDouble`). A chain such as `A - (A n B)` can show duplicated vertices of one exact point (`Contacts`): the exact solid touches itself there, and `RoundingClean` stays true.

### Input Order: What the Result Depends On

For one input the result is deterministic (repeated runs, any number of threads). It also does not depend on how
the input is numbered: the same triangles in another order, with their corners rotated, and the same vertices with other ids
give **the same mesh bit for bit, vertex, triangle and edge ids included, and the same status**, for `ExactMeshBoolean` (with and
without `SafeRounding`, with and without `SimplifyFlatRegions`) and for `SolidBooleanPipeline` where it uses its inputs as given
(no input repair, no reduction target). The kept pieces of the arrangement are put into an order that only their geometry gives
(an exact comparison of their points) before the vertices are numbered, so the rounding repair, which works through its defects
by id, always sees the same mesh. Tested on closed inputs in general position, on coplanar overlapping faces, on solids that
touch along an edge or at a vertex, on near-coincident and tangent inputs, on three inputs and on an open input that is consistently oriented. The
inside-out check (`CountInsideOutCells`) shoots its ray at a triangle chosen by position, not by input order, so its count is the same too.

A canonical order makes the outcome deterministic, not better: the repair can still end unclean on an input, for every order alike.

What this does not cover:

- **Another input.** Another triangulation of the same surface, a translation, a rotation or a scale that is not a power of two
  is another input. The exact result is the same solid; the mesh after the repair can differ within the rounding bound, and
  with it the volume of a result that is about as thin as that bound (`RoundingMaxDisplacement`) and, rarely, whether the
  repair ends clean. A scale by a power of two gives the same mesh, scaled, bit for bit.
- **Inputs that are reoriented.** A component whose triangles are not consistently oriented is oriented by the larger part of its
  area (open inputs, `Orientation = AreaMajority`); where the two parts are equal within 1e-9 the first triangle decides, and the
  areas are sums in the order of the triangles. Such an input can come out the other way round for another order.
- **The order of the operands.** `A ∪ B` and `B ∪ A` are the same solid; the same mesh is not promised.
- **`MeshRoundingRepair` used directly.** Its result depends on the ids of the mesh it is given (the order of its work lists and
  ties, the end of a contracted edge it keeps).
- **The undecided inside-out count.** `front_of_triangle` seeds the random direction of its ray with the id of the triangle it was given, so the retries (and the rare `InsideOutUndecided` outcome after 200 failed attempts) can still differ between orders. The winding number it reads, when a ray is found, is exact and the same.
- **The stages of the pipeline around the boolean**: the input repair and the reduction to a target triangle count were not
  made independent of the order.

A face of an input mesh that is cut at more than 64 points is re-triangulated with its points inserted in a biased randomized order along a Hilbert curve (BRIO, Amenta, Choi, Rote 2003) instead of the sorted order, which made the work grow quadratically on a wall crossed by thousands of nearly collinear points (a rotated box wall cut by a fan cylinder of 128k triangles: the triangulation phase 5.3 s to 0.85 s, edge flips 4.9 million to 0.13 million). The points, the constraint edges and the topology do not change; flat regions whose points lie on a common circle can have other diagonals, and the triangle order of such a face can differ (#2451). Faces with 64 points or fewer are unchanged.

### Budgets & Cancellation

```csharp
var cts = new CancellationTokenSource(TimeSpan.FromMinutes(2));
var op = new ExactMeshBoolean(a, b, ExactMeshBoolean.Operations.Difference) {
    MaxPieces = 5_000_000,   // checked before triangulation against Counts["predicted_pieces"]
    Cancellation = cts.Token
};
if (!op.Compute()) {
    // (the count is not there if the run stopped before the pieces were counted, eg when cancelled early)
    op.Counts.TryGetValue("predicted_pieces", out var predicted);
    Console.WriteLine($"{op.Status}: {op.Error} (predicted pieces: {predicted})");
}
```

`MaxPieces` aborts early with `Status = BudgetExceeded` once exact intersection counts exceed the limit. Pieces of open-input regions culled early before triangulation (`#2409` R1) are excluded from `MaxPieces`, `Counts["predicted_pieces"]`, and `Counts["piece_lower_bound"]`, so a run whose unculled count would exceed `MaxPieces` succeeds when the post-cull count fits, and `Counts["pieces"]`, `Counts["predicted_pieces"]`, and `Patches` reflect the post-cull arrangement.

Opt-in `EnableEarlyPieceBudgetCheck` (default `false`) allows earlier refusal with `Counts["piece_lower_bound"]` before crossing preparation, both with `RegionClipping` on (default; excluding flat-edge ghost segments of embedded regions) and off. Cancelled runs return `Status = Cancelled` and the instance can be reused.

### Volume Gradient (`BooleanVolumeGradient`)

`BooleanVolumeGradient` gives the derivative of the volume of the exact result (before the rounding) with respect to
every input vertex position, for shape and topology optimization.

First run the boolean with `RetainClassification = true`. The option is off by default. It keeps, for each piece of the
arrangement, whether the piece was kept or flipped, its coplanar stack, and the winding numbers in front of the pieces
that are stacked. The memory is linear in the number of pieces, and the result does not change. In an optimization loop
that does not need a rounded output mesh on every iteration, also set `SkipMeshOutput = true` (default `false`; requires
`RetainClassification = true`, otherwise `Compute()` fails with `InvalidInput`): `Compute()` stops after exact
classification with `Status == Success` and `Result == null`, skipping planar simplification, mesh assembly, and
`SafeRounding` while keeping bit-identical classification and `BooleanVolumeGradient` outputs. Then:

```csharp
var boolean = new ExactMeshBoolean(a, b, ExactMeshBoolean.Operations.Union) {
    RetainClassification = true,
    SkipMeshOutput = true,                       // optional: skip mesh assembly & rounding in optimization loops
};
boolean.Compute();
var g = new BooleanVolumeGradient(boolean);
if (g.Compute()) {
    Vector3d dVdx = g.Gradient[1][vid];          // input 1 (MeshB), vertex vid
    Vector3d err = g.GradientBound[1][vid];      // |exact - dVdx| <= err per component
}
```

Example: [BooleanVolumeGradientExample](../examples/BooleanVolumeGradientExample.cs). An optimizer that moves the vertices
of input 1 along the gradient until the result's volume hits a target (projected step `x += (Vtarget - V) g / |g|^2`,
capped, the realized branch at a flush contact, each iteration's contacts reported):
[BooleanVolumeOptimizerExample](../examples/BooleanVolumeOptimizerExample.cs). From the command line:
`g3cli boolean ... --volume-gradient out.json` ([mesh commands](../../tools/g3cli/docs/mesh-commands.md#volume-gradient---volume-gradient)). Method and measurements:
[EXACT_BOOLEAN_GRADIENTS_2026-11.md][o4].

**Contract.**
- `Compute()` returns false and sets `Error` in four cases:
  - the boolean did not succeed;
  - it was not run with `RetainClassification`;
  - one of its inputs is not closed, so the result has no volume;
  - a value or its bound is beyond the double range. The volume (size cubed) overflows from coordinates of about
    2^341, the gradient (size squared) from about 2^512. The arrays are still filled in this case. At the small end
    nothing fails: below coordinates of about 2^-341 for the volume (2^-511 for the gradient), the values are subnormal
    and their bounds absolute, of about 2^-1074.
- `Gradient[m]` has `MaxVertexID` entries for input `m`. The input index is 0 for `MeshA` and 1 for `MeshB`, or the index
  in the list of an n-ary boolean. A vertex that belongs to no kept piece has the entry 0.
- `Volume` is the volume of the exact result, and `VolumeBound` is its error bound.
- The output is bit-identical on every run: the computation is serial and uses no FMA.
- If the inputs are scaled by 2^k, the gradient and its bound scale by exactly 2^2k and the volume by exactly 2^3k, as
  long as no result underflows or overflows. The evaluation itself uses local frames (proof, step 1), so it is the same
  at every scale.
- The bounds are relative to each entry's own magnitude, also when the inputs span many orders of magnitude (tested
  with boxes of size 1 and 2^-400 in one boolean).
- The cost is linear in the number of kept pieces (16–30 % of the boolean's own time on spheres and flush boxes;
  2.7–7.8× faster than the all-`BigInteger` local-frame baseline, see
  [benchmarks/BooleanVolumeGradient](../../benchmarks/BooleanVolumeGradient/README.md)).

**Formula.**
A kept piece P of an input triangle T moves with T. So, by the Hadamard formula, the volume changes by the integral of
the normal velocity over the surface:

  dV/dx_i = Σ over the kept pieces P of a triangle T with corner i of s_P λ_i^T(centroid P) N_P

Here N_P is the area vector of P, oriented like T. s_P is -1 for a piece that the result reverses, and +1 otherwise.
λ^T are the barycentric coordinates in T.

The intersection curves have no area, so they do not contribute. This means no intersection point has to be
differentiated.

**The error bound (proof).**
1. *Corners, in a local frame per triangle.*
   - The exact points are the arrangement's, in grid units: the input is 2^e times (grid point + center). Every input
     vertex also has its exact binary64 input coordinates stored by the arrangement.
   - Each term of input triangle T is evaluated in T's local frame, with coordinates taken relative to T's first corner
     and scaled by 2^-E_T (in input units), where 2^E_T bounds T's edge coordinates, so T's edges have length at most
     about 1.
   - When both endpoints of a difference (q − p) 2^-E are input vertices whose coordinates satisfy |a|, |b| ≤ 2^1020 and
     whose rounded difference d = fl(a − b) is either 0 or strictly normal (|d| > 2^-1022), the code forms the exact
     error-free transformation a − b = d + err via Knuth's TwoDiff (exact with IEEE 754 gradual underflow when no
     intermediate overflows; Boldo & Melquiond 2005). Because d is the nearest double to a − b, err = 0 gives the exact
     point [d, d], err > 0 gives [d, Up(d)], and err < 0 gives [Down(d), d], which is then scaled by 2^-E (step 4).
   - For constructed intersection points, or outside the TwoDiff normal range, each difference (q − p) 2^-E is formed
     exactly in integers, (X_q W_p − X_p W_q) / (W_p W_q) · 2^(e − E). When den = 1 and |num| < 2^53, `(double)num` is
     exact and is scaled by step 4; otherwise `ExactPoint3.ToDouble` rounds once to nearest x and the code widens to
     [Down(x), Up(x)].
   - For an uncut kept piece (P = T in cyclic corner order), the centroid's exact barycentric coordinates are (1/3, 1/3,
     1/3) and its area vector is (1/2)(V_1 − V_0) × (V_2 − V_0), so each corner directly receives s_P (1/6)(V_1 − V_0) ×
     (V_2 − V_0) in T's local frame without forming a `Tri` or dividing by |N|^2.
   - For the volume, V = Σ s_P N_P · (p_0 − O) / 3 (invariant under any fixed shift O for a closed surface, since
     Σ s_P N_P = 0), Pass 1 picks an actual input vertex O of a kept piece and bounds E_vol over every kept piece's
     vertex (V_0 for uncut pieces, ot.A for cut pieces) relative to O, falling back to the arrangement's center if any
     vertex is outside the TwoDiff normal range or no kept piece has an input vertex at ot.A. Because every kept piece's
     vertex lies in the plane of T and within the result itself, N_P · (V_0 − O) = N_P · (p_0 − O) for uncut pieces,
     far-from-origin offsets such as UTM cancel, and a large clipping triangle does not inflate E_vol. Its N_P comes from
     the local frame, scaled by 2^(2(E_T − E_vol)) (step 4).
   - So no product is formed of quantities much larger or smaller than 1. The evaluation neither overflows nor loses a
     small triangle far from the center, however far apart the magnitudes of the inputs are.
2. *Terms and sums.*
   - Every operation of `ExactInterval` (+, −, ×, ÷) rounds to nearest and then widens the result by one spacing on both
     sides. So it encloses the exact result of the operation for all operand values in the operand intervals. The proof
     is in `math/ExactIntervals.cs`. A divisor interval that contains 0 gives the whole line.
   - Four exact identities are kept exact instead of widened: x + 0 = x, x · 0 = 0, x − x = 0 for a single point x,
     and 0 / b = 0 for a b that excludes 0. Otherwise an exact zero, such as a component of the normal of an
     axis-aligned face, would become ±2^-1074 and underflow when it is scaled.
   - By induction over the evaluation, each per-vertex sum interval [Lo, Hi] contains the exact derivative. These sums
     add the terms of the formula in piece order.
   - The same holds for the volume, Σ s_P N_P · (p_0 − O) / 3, and for the alternatives of the contact regions. No new
     error constant is involved.
3. *Value and bound.*
   - The value is m = fl(Lo/2 + Hi/2), and the bound is b = Up(fl(max(Hi − m, m − Lo))).
   - For d ≥ 0, fl(d) ≥ d − ulp(d)/2. `Up` then adds one spacing of fl(d), which is at least ulp(d)/2. The spacing of
     fl(d) is smaller than that only when fl(d) is a power of two 2^j and d is just above it. In that case the spacing of
     2^j upwards equals ulp(d), which is enough. So b ≥ d.
   - Every z in [Lo, Hi] therefore satisfies |z − m| ≤ max(Hi − m, m − Lo) ≤ b.
   - For a single point, Lo = Hi, the bound is 0.
   - A NaN or infinite end gives b = +∞.
4. *Scaling to the input's units.*
   - Each term interval is scaled by 2^(2 E_T) into the input's units before it is added to its vertex. The volume is
     scaled by 2^(3 E_vol) at the end.
   - A scaling by 2^k (−1022 ≤ k ≤ 1023) via multiplication by the exact power of two 2^k is exact whenever each nonzero
     product is finite and strictly above MinNormal (2^-1022): by monotonicity of rounding, |fl(v · 2^k)| > 2^-1022
     excludes subnormal products that could tie-to-even up to 2^-1022, so the 53-bit product is exact. All other cases
     (k outside [−1022, 1023], |fl(v · 2^k)| ≤ 2^-1022, or overflow) use `ExactPoint3.ScaleB` and check exactness by
     scaling back.
   - Where it is not exact, the interval's ends are widened by one spacing: ScaleB rounds once, by less than one spacing
     of its result. An end that overflows to infinity is at least as far out as the exact value.
   - For the volume's value and bound, the same check applies. If the result is subnormal, each of the two scalings
     rounds once, by at most 2^-1075, and the bound becomes Up(b · 2^k + 2^-1074).
   - An infinite bound means that the entry itself is beyond the double range: for the volume from coordinates of about
     2^341, for the gradient from about 2^512. Then `Compute()` fails with `Error`. Small coordinates fail nothing:
     subnormal results only make the bound absolute, at about 2^-1074.

**Kinks (contacts of positive area).**
- V is not differentiable only where faces of different inputs lie in one plane and overlap with positive area.
- An edge or a vertex on a face, or two edges crossing, change the overlap by o(t). V is differentiable there.
- At a contact, `Gradient` is the one-sided derivative of the branch that the exact result realizes:
  - a union merges touching solids, so it gives the overlapping side;
  - an intersection and a difference separate them, so they give the separated side;
  - for flush faces (same orientation), the result keeps the face of the first input, by input order. So A ∪ B and B ∪ A
    give the two different one-sided derivatives.
- `Contacts` lists each contact region, in a fixed order. For each region it gives the inputs involved, the number of
  stacked faces, the area, and `Alternatives`.
- Each alternative is a sparse change to `Gradient`. It belongs to another order of the faces along the plane's normal,
  and gives another one-sided derivative.
- For two faces there is exactly one alternative. The realized gradient and the gradient plus the alternative are then
  the two extremes of the Clarke generalized gradient.
- `Alternatives` stays empty in two cases: more than 4 stacked faces, or two faces of one input with the same
  orientation.
- With a `WindingPredicate`, the predicate is also called with the winding vectors of the other face orders. These are
  vectors that the classification itself does not produce, so the predicate must be defined for any vector of integers.

The area of the result is not covered:
- its gradient is not rational;
- it grows like 1/sin θ at nearly tangential seams;
- it also has kinks at edge-on-face contacts.

**Volumetric moments and pullbacks (opt-in).**
By the Reynolds transport theorem, any smooth volumetric integral $\int_\Omega f(x)\,dx$ also has no intersection-curve
term in exact arithmetic: only kept faces contribute. `BooleanVolumeGradient` exposes additive opt-in switches (all
`false` by default; with all off, the volume-only path is unchanged and bit-identical):

- `ComputeFirstMoment = true`: computes `FirstMoment` ($M_1 = \int_\Omega x\,dx$), `ShiftedFirstMoment` (relative to
  `MomentOrigin`, UTM-cancellation-free), `CenterOfMass` ($M_1 / V$), their certified `*Bound` fields, per-vertex
  gradients `FirstMomentGradient[0..2]` and `ShiftedFirstMomentGradient[0..2]`, and the UTM-safe helper
  `CenterOfMassGradient(axis, out bound)`.
- `ComputeSecondMoment = true`: also enables first-moment outputs and computes `SecondMoment`
  ($M_2 = \int_\Omega x x^T\,dx$, `Symmetric3`), `ShiftedSecondMoment`, `CentralSecondMoment` (about `CenterOfMass`),
  `InertiaTensor` (unit density about `CenterOfMass`, $I = \mathrm{tr}(M_{2,\mathrm{cm}}) I_3 - M_{2,\mathrm{cm}}$),
  their certified `*Bound` fields, per-vertex gradients `SecondMomentGradient[0..5]` / `ShiftedSecondMomentGradient[0..5]`,
  and UTM-safe helpers `CentralSecondMomentGradient(component, out bound)` and `InertiaTensorGradient(component, out bound)`.
- `ComputeWeightedIntegral = true` with `WeightConstant` ($c_0$) and `WeightLinear` ($c_1$): evaluates
  `WeightedIntegral` $= \int_\Omega (c_0 + c_1 \cdot x)\,dx$ and `WeightedGradient` (e.g., hydrostatic buoyancy or
  cut-fill volume weighted by depth). Non-finite weights fail `Compute()` with `Error`.
- `BooleanVolumeGradient.PullbackSE3(vertexGradients, inputMesh, pivot, vertexBounds = null)`: certified $SE(3)$ rigid-body
  pullback (`RigidBodyGradient`: `Translation` $= \sum_v g_v$, `Rotation` $= \sum_v (x_v - \mathrm{pivot}) \times g_v$,
  plus certified `TranslationBound` / `RotationBound` via Knuth's `TwoDiff` + `ExactInterval`).
- `BooleanVolumeGradient.PullbackParameters(vertexGradients, dVertex_dParams, paramCount)`: chain-rule pullback
  (plain `double` accumulation, no interval bounds) to arbitrary parameter vectors $\theta$.
- **Zero-straddling volume (slivers):** if the certified volume interval straddles $0$ without being exact $[0, 0]$
  (for example a $\sim 10^{-16}$ sliver), `Compute()` still returns `true` with `Volume` and `VolumeBound` unchanged,
  while `CenterOfMass`, `CentralSecondMoment`, `InertiaTensor` (and active-vertex outputs of their gradient helpers)
  report `0` with `+∞` bounds rather than failing the run.
- **Memory footprint:** volume-only uses about `100 B` per input vertex; enabling `ComputeSecondMoment = true` allocates
  normalized `IV3` accumulators plus shifted/world gradient arrays totaling about `1.3 KB` per input vertex (e.g.,
  `~1.3 GB` for a 1M-vertex input). The normalized accumulators (about `480 B` per vertex, the cached ones behind
  `CenterOfMassGradient`, `CentralSecondMomentGradient` and `InertiaTensorGradient`) stay alive after `Compute()` for
  as long as the `BooleanVolumeGradient` instance does; drop the instance to free them. The helpers are 2^k
  bit-identical down to about `2^-511`, where the volume accumulator turns subnormal (as the volume gradient does).
- **Unrounded optimization loops (`ExactMeshBoolean.SkipMeshOutput = true`):** stops `Compute()` after exact classification, skipping planar simplification, mesh assembly, and `SafeRounding`. `Result` (and `Rounding` / provenance) stay `null` with `Status == Success`, while the retained arrangement feeds `BooleanVolumeGradient` directly. Requires `RetainClassification = true` (otherwise `Status == InvalidInput`).
- Command line & MCP: `g3cli boolean ... --moments-gradient out.json [--se3-pivot "x,y,z"]`
  ([mesh commands](../../tools/g3cli/docs/mesh-commands.md#volumetric-moments--se3-gradients---moments-gradient---se3-pivot)).

### By-Design Behavior (Not Defects)

- **Open inputs yield open results:** The region where generalized winding number `> 0.5` is generally not closed; boundary edges remain where pieces of the open input survive. Open inputs are refused by default; this applies with `AllowOpenMeshes = true`. Close inputs first (`MeshRobustRepair`, `MeshAlphaWrap`) if a closed solid is required.
- **Edge-touching solids duplicate shared vertices:** Two solids sharing only an edge (e.g., two boxes meeting along an edge) are represented in memory as a closed, manifold `DMesh3` with separate vertex copies along the contact (`NonManifoldEdges`, `Contacts`). Welding by position (e.g., writing STL) creates a 4-triangle edge. Call `MeshRobustRepair.SeparateTouchingVertices(mesh, fraction)` if a strictly manifold welded mesh is required. By contrast, *false contacts* (distinct exact vertices that rounded onto the same `double`) are separated automatically by `SafeRounding` (`Rounding.RemainingFalseContacts == 0`).
- **A result vertex with more than 32,766 triangles is split (a `DMesh3` limit):** the count of a vertex is a `short` (`RefCountVector`, part of the 1.0.324 API), so no `DMesh3` vertex has more triangles than that; an input cannot have such a vertex, a result can (a fan or cone apex that the operation keeps from two inputs, or a result of many pieces at one point). The assembly then takes the one-go builder out (`FromEdgeStructure` gives `null`) and appends the triangles one by one; the triangles that do not fit go to one copy of the vertex at the same position (the next one when that is full too), so the result is a valid `DMesh3` that is **open along the seam of the copy**, not closed, and no triangle is lost. It shows in `NonManifoldTriangles` (the triangles that took a copy, expected 0 for closed inputs without such a vertex), in `Contacts` (the copies are vertices at one position) and in `NotCleanReason` (boundary edges; its meaning is unchanged). `DroppedTriangles` counts triangles that could not be added at all (expected 0). A caller who needs a closed result there has to split the input, or weld by position and accept a vertex that `DMesh3` cannot hold. Pinned by `ExactBooleanVertexLimitTests` and `ExactBooleanVertexCopyTests` (the builder and `append_triangle` directly: a Boolean with such a vertex takes about a minute, 79 s for a cone of 65,532 triangles).

---

## Validating Boolean Results (Solid Workflows)

For workflows that feed boolean outputs into downstream solid tools, check results in this order:

1. **Validate or repair inputs first:** Run `MeshRobustRepair` (or verify `MeshRobustRepair.NotCleanReason(mesh) == ""`) and keep the default `AllowOpenMeshes = false`, so open inputs fail explicitly (`OpenInput`).
2. **Check status and rounding:** Require `Status == Success` and `RoundingClean == true` (or set `StrictRounding = true`). `RoundingClean` allows contacts of the exact solid (`Contacts`); `NotCleanReason` reports those as `"self-intersections"` (see the `SafeRounding` bullets above).
3. **Check `Contacts` and `NonManifoldEdges` before position-welding formats:** Face contacts merge cleanly; edge/vertex contacts carry duplicated vertices. Use `MeshRobustRepair.SeparateTouchingVertices` when strictly manifold welded output is needed.
4. **Negative-volume components are voids:** An inner cavity shell is oriented inward and has negative signed volume. Sum signed volumes across connected components rather than taking absolute volumes per component.
5. **Thin slabs are valid pieces of the exact solid:** A thin solid that the rounding repair leaves as it was is kept, down to a few units in the last place of its coordinates. `SafeRounding` removes a closed component that is tiny or thinner than `RoundingMaxDisplacement` only if it was thinner than 4 ulps of its largest coordinate, keeps a defect, or had its volume changed by more than a factor 2 by the repair (`Rounding.RemovedComponents`, listed in `Rounding.RemovedComponentInfos` with volume, thickness and reason). When every component of the result is sub-resolution (every closed component is thinner than 4 ulps with initial degenerates, or untouched with numerically zero volume below 1 ulp), at least one has an initial degenerate triangle, and the input was not itself thin or tiny (`KeepWhenEmptied`), the result is empty, independent of repair edits. A removal of a solid that did not survive the repair and was at least 256 ulps and 1e-3 of the rounding bound thick (about 1e-8 of the diagonal) sets `Rounding.RemovedResolvable` and `RoundingClean = false` (with `StrictRounding`: `RoundingNotClean`, unless `AcceptThinRemovedThickness` accepts it); thinner removals, such as the slivers between copies a few ulps apart or the residues of an earlier rounding in a chain of booleans, are listed and leave the result clean. Thin components holding real volume for their area are kept (`Rounding.ScaleDisparity`, `RoundingClean = false`). Filter thin pieces yourself if they are unwanted (`SolidBooleanPipeline.MinThickness`).
   - A part thinner than 4 ulps that the rounding of the coordinates alone turned over or put on the wrong side of the surface is removed as well (reason `WrongSide`), and the result stays clean.
   - If the outer wall of a very thin hollow solid is removed, the wall of its hollow space goes too (reason `EnclosingPartRemoved`). If that solid is all of the result, it is kept and the result is not clean.
   - A plate kept this way can report many times its exact volume; `Rounding.VolumeChange` gives the difference. Use `SafeRounding = false` where the volume matters (within about 1 % on such plates, mostly far closer; `ResultExactVertices` give the exact one).
   - `Rounding.NotCleanReason` says why `RoundingClean` is false. `MeshRobustRepair.NotCleanReason(Result)` sees the mesh alone and can be empty for a kept plate.
6. **Do not repair an open boolean result and validate volume against the open mesh:** An open mesh has no exact interior volume (its signed volume depends on the coordinate origin). Close inputs before the boolean rather than wrapping an open boolean result.
7. **Unreferenced or unwelded vertices do not affect the geometry:** Closed triangle soups give the same boolean solid as welded meshes.
8. **Move far from the origin last, and check again:** Compute near the origin. A result is clean at its own coordinates; moving it rounds every vertex again. At 5,000,000 m doubles are about 1e-9 apart, so shorter edges or gaps can turn into triangles that cross or have no area. After the move run `MeshRobustRepair.NotCleanReason(mesh)` again.
9. **Check the result itself with `MeshRobustRepair.NotCleanReason(result)`:** it is cheap, about 0.1-0.6 times the boolean (`NotCleanReasons` / `FindDefects` list every failed check). See "What `NotCleanReason(result)` covers" below for what it says and what it does not.

### What `NotCleanReason(result)` covers

`NotCleanReason(result) == ""` says that the result mesh, as stored, is:

- not empty, closed, and manifold (no bowtie vertices);
- free of degenerate triangles (area below `1e-12` of the squared diagonal of the triangle bounds);
- consistently oriented, with no inside-out components;
- free of self-intersections: an **exact** search (`ExactTriangleIntersection`) on the doubles of the result, so it holds for the coordinates you will write or hand on, not only up to a tolerance.

What it does **not** say:

- **Nothing about the point set.** It looks at the result alone, not at the inputs. It does not say that the result is the union, intersection or difference of the inputs, nor that it lies within the rounding bound of the exact result. A solid that is missing (see the next point), moved, or wrongly selected still gives `""` if what is left is a clean mesh.
- **A removed component is not reported by it.** `SafeRounding` removes closed components that are tiny or thin and that it could not leave as they were (point 5 above). `NotCleanReason` sees the result alone, so it says `""` for a result that misses such a part. `RoundingClean` does report it: it is false when a removed component was a solid of at least 256 ulps and 1e-8 of the diagonal that the repair could not keep (`Rounding.RemovedResolvable`; true where `AcceptThinRemovedThickness` accepted it), and `Rounding.RemovedComponentInfos` lists every removed component (the audit case: a cube of edge 2^-11 next to a box of edge 1024).
- **Touching solids (edge or vertex contact) report "self-intersections".** The result stores the contact as manifold pairs of vertices that coincide in position (`Contacts`, `NonManifoldEdges`; see above), and the exact search counts those as intersections. A contact is not a defect of the boolean; compare with `Contacts` before you read it as one. Face contacts merge and do not show this. `ExactMeshBoolean.RoundingClean` exempts these contacts (see the `SafeRounding` bullets above).
- **Open inputs:** with `AllowOpenMeshes` the result is not a solid, and "closed" can fail by design.

`NotCleanReason` is a check of the result, not a certificate of the boolean. A test-only checker that recomputes the claim from the inputs exists for the test suite (`tests/geometry3Sharp.Tests/Harness/BooleanCertificate.cs`, [QA 2.4a](../internal/qa/testing-and-invariance.md)); it costs several times the boolean and is not part of the library. Measurements: [BOOLEAN_CERTIFIED_MODE_2026-11.md][o5] sections 4.1-4.4.

---

## Lazy Boolean Chains (`ExactMesh`)

- **Namespace & class:** `g3.ExactMesh` (`FromDMesh`, `Union`, `Difference`, `Intersection`, `Round`, `ToBoolean`)
- **Input / mutability:** Immutable lazy expression tree; evaluates into a new `DMesh3` on `Round()`.
- **Guarantees & limits:** Keeps intermediate faces in their exact original planes and runs a single n-ary exact boolean with one rounding pass at the end, avoiding cumulative rounding drift across chained operations.
- **One rounding can be worse than many:** the exact result keeps near-coincident sources apart by a fraction of an ulp until the single final rounding. Rounding then puts two distinct exact points on one double, which can leave a degenerate triangle or a contact that the rounding repair cannot remove within its bound. A chain of eager booleans does not hit this, because each rounded intermediate makes such sources coincide, and the next exact step resolves them.
  - Typical case: faces meant to be coplanar that are not exactly coplanar in doubles, eg the coplanar faces of a CAD part in a rotated frame. In one procedural scene (a plate, a rib, a hole and a boss, rotated), 6 of 90 rotations gave an unclean result. In the case of the report, a degenerate triangle and a contact remained, while the sequential chain was clean (#1804).
  - With the default `StrictRounding = false` such a run is `Success` with `RoundingClean == false`. Check `RoundingClean` (or `MeshRobustRepair.NotCleanReason(Result)`), set `StrictRounding` to get `RoundingNotClean` instead, or round an intermediate result explicitly where it matters (`ExactMesh.FromDMesh(x.Round())`).
- **Example:** [LazyExactMeshExample.cs](../examples/LazyExactMeshExample.cs)
- **Further reading:** [EXACT_BOOLEAN_40_DESIGN.md][o6]

```csharp
using g3;

ExactMesh expr = ExactMesh.FromDMesh(cube).Difference(ExactMesh.FromDMesh(hole));
ExactMeshBoolean op = expr.ToBoolean();   // or DMesh3 result = expr.Round();
```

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

Per route: the kind is read from the result that `Compute()` returns and from the report of that run. The Grid step (a retry that is the result), the fallback of the sheet role and an input repair give the kind of their own final result; a retry that was rejected leaves the first failure (`None`). An empty result of a Difference with a sheet is `EmptyExact` (nothing was removed). The rounding repair lists every closed component it removed (`RoundingRemoved`); an inside-out residue (`RemovalReasons.InsideOutResidue`, not a solid) does not make an empty result `EmptyAfterRounding`. With `ThinInputs = TreatAsEmpty` the exact stage never sees an input that is left out, so it cannot tell whether the result would have been empty: an empty result there is `EmptyAfterRounding` (the pipeline removed an input) if the result can shrink without that input (any operand of a Union, the first operand of a Difference, any input of an Intersection). The exact result may then have been empty too (an Intersection of a thin plate with a disjoint box is `EmptyAfterRounding`). A thin tool of a Difference cannot shrink the result when left out, so the exact result is a subset of the empty one: `EmptyExact`.

### Inputs With a Winding Number Outside {0, 1} (`Report.InputsWithWindingOutsideZeroOne`)

`Report.InputsWithWindingOutsideZeroOne` (#1576) lists the indices, as passed and ascending, of the closed inputs whose winding number is outside {0, 1} on some side of a piece of the exact arrangement: 2 or more where the input overlaps itself (two overlapping copies of a box in one input, a cavity wall given outward: the winding number inside the cavity is 2), -1 where it is inside out. It is read from the winding numbers that the classification computes anyway, so it costs nothing, and it is empty if none, for an open input or a sheet, if the exact stage did not run, and for pieces that the early-out of an Intersection or a Difference culled (outside the first input, or outside an input of an Intersection). It is also set for a run that fails after the classification (`InsideOutInput`, a `Verification` refusal, a `Cancelled` after the boolean), where `ResultKind` is `None`; it is empty for a failure of the boolean itself (`RoundingNotClean`, `OpenInput`, `BudgetExceeded`, `Cancelled` during the boolean). It is computed on the pieces the exact stage classified, with the early-out cull on (a stale winding value of an input could, in theory, flag a well-formed one with 3 or more inputs; no case found, and the results are not affected).

It flags self-overlapping or inside-out inputs, **not wrong results**: the result is the exact result for the inputs as given, in winding number semantics, and a flagged input is one whose meaning may differ from what the caller meant (an outward cavity wall is a union, not a cavity). Two overlapping boxes given on purpose in one input are flagged too. In the certification spike (research note `PIPELINE_CERTIFICATE_SPIKE_2026-11`, branch `research/pipeline-certificate-spike`) the same signal, measured with the spike's own witness (early-out cull off, before the drop of thin inside-out components), flagged all 20 silently wrong runs of its procedural corpus (a cavity wall given outward, a self-overlapping operand with a cavity given outward) and 31 correct ones, a precision of 39 %. A part that the pipeline drops before the boolean (eg the plate of #1567, see `DroppedInsideOutComponents`) is not flagged. `Status`, `Clean`, `NotCleanReason` and `OnlyContacts` are not changed by it.

**Hollow spaces filled by copies (`Report.InputsWithFilledHollows`, #1786).** Where a solid is stored more often than the walls of a hollow space in it, eg a box twice and its hollow once, the winding number in the hollow is 2 - 1 = 1 and the result has it filled. A full box and a hollow one in one file are the same triangles, so the file does not say which is meant.

- **What the pipeline does:** the result stays as it is; `InputsWithFilledHollows` names the input and `RepairVolumeNotConfirmed` is set, with or without a repair, where the operation gives another volume with every triangle of these inputs stored once.
- **What to do:** store each solid once if the hollow is meant.
- **Limit:** only exact copies are seen (the same corners in the same orientation). A copy that is moved by a rounding, or has other triangles, still fills the hollow without this mark; `InputsWithWindingOutsideZeroOne` lists it.
- **Cost:** about 2 % for an input without repeated triangles. One that has such a space takes about three times as long, since the operation runs again to compare. If that comparison is refused, the input is named as well.

### Key Options

- **Open tool of a Difference (sheet route, the default):** an open input of a Difference that is not the first and has no entry in `InputRoles` is tried as a sheet first (unless `InputRepair = ThickenOpenSheet`; see the [sheet role](#open-cutting-surface-sheet-role)): the first input is cut along it exactly and nothing is repaired. If the sheet role refuses, the run is done again with the inputs as solids, so `InputRepair` decides as before; with `Refuse` that run ends with `OpenInput`, which [`RepairOnRefusal`](#defective-solids-repair-only-on-a-refusal-repaironrefusal) can still answer, else it is the status and `Error` ends with the sheet's refusal. Details: [the route and its report](#the-route-of-an-open-input-reportroute).
- **`InputRepair`** (before the first run): Default `Refuse` fails with `OpenInput` if an input fails `ExactMeshBoolean.IsWindingClosed` and is not used as a sheet; [`RepairOnRefusal`](#defective-solids-repair-only-on-a-refusal-repaironrefusal), on by default, then repairs it exactly and runs once more. Opt-in `AutoRepair` repairs small holes on a copy (use only for solids, not open cutting sheets); `AutoRepairThenRobust` adds `MeshRobustRepair` as fallback (`Report.RepairedInputs`); its result is used only if `Apply()` is true: a refused one (false: eg an unclean solidify or wrap such as `self-intersections`, `ThinShellWrap`, `NestingAmbiguous`, `ScaleDisparity` (components far apart compared with their size, a mesh clean but for the degenerate-area diagnostic), a lost part, even if the mesh is closed) is not a clean repair of the input and is not used, the run fails with `OpenInput` and `Error` names the `ResultReason`. `Report.RepairedInputs[].ResultReason` is empty for every accepted clean repair (and for `MeshAutoRepair` and `MeshMiteredOffset`). A `MeshAutoRepair` copy that self-intersects where the input as given does not (its fill crosses the input, eg the fill of an open sheet's rim) is refused with `OpenInput`, also with `AutoRepairThenRobust` (no fallback to `MeshRobustRepair`); an input that self-intersects as given is used as before. Opt-in `ThickenOpenSheet` thickens open components on a copy using `MeshMiteredOffset` (`DoubleSided`, `Report.RepairedInputs[].Method = "MeshMiteredOffset"`) with half-thickness `OpenSheetHalfThickness` (when `0`, `RelativeOpenSheetHalfThickness` times the open part's diagonal; default `0.01`) and `OpenSheetMiterLimit` (default `4.0`), keeping planar faces and sharp creases crisp in Union, Intersection, or Difference while leaving closed inputs, separate closed components inside a mixed open input (a closed body sharing an edge/T-junction with an open fin forms one open edge-connected component and is thickened as a whole), and explicit `InputRole.Sheet` tools untouched. Use `ThickenOpenSheet` only for intentional open sheets/shells, not broken solids missing a face: a nearly closed solid with one missing face is thickened into a hollow shell rather than filled (use `AutoRepair` or `AutoRepairThenRobust` to close broken solids). Because `ThickenOpenSheet` bypasses the auto sheet route for unstated open Difference tools, `SheetExtension` (`AlsoAutoRoutedTools`) does not trigger when `ThickenOpenSheet` is active (explicit `InputRole.Sheet` tools still use the sheet route and `SheetExtension = StatedSheets`). Note: `MinThickness` inspects the original unthickened inputs before repair (open sheets have thickness 0), and `VerificationModes.NoInventedSurface` compares against the unthickened inputs (flagging thickened sheet faces as invented surface).
- **A closed input with flipped triangles is not open:** no mode of `InputRepair` touches it, also beside an open input; `Orientation` decides about it (`Refuse`, the default, fails with `InconsistentOrientation`). The same holds for a closed body with flipped triangles beside open parts in one mesh under `ThickenOpenSheet`: the body stays solid, only the open parts are thickened. With `ByNesting` the bodies are oriented among themselves first. A hollow body that a thickened sheet of the same mesh crosses is refused with `ByNesting`, with flipped triangles or without; a sheet that lies wholly inside a body of the same mesh is cut out of it as a hollow space.
- **A sheet stored twice the same way round** is open, although it closes when one copy is turned: beside another open input or part, `InputRepair` gets it. `ThickenOpenSheet` refuses it (`OpenInput`), or thickens both copies together, a little wider at the rim, and marks the result with `Report.RepairVolumeNotConfirmed`. Two copies that differ in shape (eg a bent sheet with the other diagonal) enclose a thin solid and are read as one.
- **`ThickenOpenSheet` marks a shell around a hollow space:** where the thickened surface encloses a space (eg a body joined to a plate along an edge, or a body with a crack narrower than the thickness), the input may be meant as a solid. The result then has `Report.RepairVolumeNotConfirmed`, and the step `InputRepair` in `Report.Route` counts the spaces.
- **Hollow spaces under `InputRepair`:** `MeshAutoRepair` keeps a hollow space: its wall stays turned inward where the wall runs against the solid around it in the input as given. A shell that runs the same way as that solid is a second solid (nonzero rule). A space that reaches the outside, eg a drilled hole, counts as in the solid if most of the area of its wall is; one with most of its wall outside is filled without a mark.
- **Unclear hollow spaces:** if the repair kept half of a wall or less, the input does not say what it was. It is filled, counted in `Report.RepairedInputs[].UnclearHollowSpaces`, and the result is marked with `Report.RepairVolumeNotConfirmed`. `MeshRobustRepair`, the second step of `AutoRepairThenRobust`, has its own rules for hollow spaces.
- **Copies that lost the solid:** every closed copy of `MeshAutoRepair` is compared with the input as given by sample points. If more than 1 % of the solid is clearly missing or added, or the copy is still open, the repair runs again with a weld distance of 1e-7 and 1e-6 of the diagonal (cracks).
- **No good copy:** the operation runs with the best copy, because the lost part may lie where it does not look. The result then always has `Report.RepairVolumeNotConfirmed`.
- **The result of every repaired input** is compared with the inputs as given too: a part too small to show in the copy can be all that the operation takes. More than 1 % clearly wrong: `OpenInput` with the reason. Different in an unclear way, or a small part missing: `Report.RepairVolumeNotConfirmed`. If that run fails, `AutoRepairThenRobust` runs again with `MeshRobustRepair` under the same rule. Where that is the only closed copy, a clearly wrong result is refused only if a part is missing, else marked: it is a new surface, which may differ by more.
- **The volume the rounding moved (`Report.RoundingVolumeBefore`, `RoundingVolumeAfter`):** the signed volume of the boolean's result before and after its rounding repair (`MeshRoundingRepair.VolumeBefore`, `VolumeAfter`, also on `ExactMeshBoolean.Rounding`). Equal when the repair changed nothing; both 0 when no rounding repair ran. The repair bounds the distance the surface moves, not the volume: on a thin solid the difference can be of the order of 1 % while the run is a clean success, see [ROUNDING_THIN_VOLUME_2026-11.md][o7]. Compare the difference with the volume that matters to you (the result's, or the thin part's).
- **Verification of the result (`Verification`, opt-in):** `NoInventedSurface` refuses a result with surface that lies on none of the inputs as passed (a repair made it up), `RoundingVolume` refuses a rounding that moved the volume of a thin result; status `VerificationFailed`. Off by default, and then it costs nothing. See [Verification](#verification-of-the-result-verification).
- **Reduction targets:** Set one of `TargetTriangleCount`, `TargetFraction`, `MinEdgeLength`, or `MaxQuadricError`. `Report.StopReason` and `StopDetail` explain why reduction stopped if the target was not reached.
- **Contact-line pairing (`PairContactsMode`):** Touching solids limit reduction along contact lines. Opt-in `PairContactsMode = PairContactsModes.On` collapses twin edges along contact lines together (`Reducer.PairCoincidentVertices`) while preserving all guards (`Report.PairedCollapses`; cannot combine with `MaxDeviationTwoSided`). `PairContactsModes.Auto` retries with pairing only when the first pass leaves contacts and is not clean (`Report.PairPassRan`, `PairPassKept`).
- **Self-contacts of one solid (`SeparateSelfContacts`, opt-in, a length; default 0 = off, the result is then bit for bit the one without it):** where one solid of the result touches itself at coincident vertices (two or more vertices of one solid at one position; a solid is an outer shell with the cavities inside it, so a cavity that touches its outer shell or another cavity counts; eg a difference whose tools touch each other at an edge or corner inside the body), every vertex there moves back into its own fan of triangles by up to the distance (at most a quarter of its shortest edge; a move at or below 16 ulp of its largest coordinate is skipped). The result is still a closed, manifold mesh, but a boundary representation that merges coincident vertices (a mesh-to-solid conversion of a CAD system) no longer sees a non-manifold vertex there. A move is put back if a triangle of the vertex then crosses another beyond what they share (exact), is degenerate (exact) or turns over (floating point), repeated until a check finds nothing; a vertex put back stays put back, so a contact can be left (`Report.SelfContactsLeft`). A contact of another solid at the same position is separated as well (this solid moves away from it); contacts elsewhere between different solids are not touched. `Verification` does not see the moves (they are bounded by the distance). Only contacts at coincident vertices are found (a vertex on an edge or face of the same solid is not). The volume changes by about the distance times the area around the moved vertices. The final check is made again if a vertex moved: a result whose self-contacts are all separated and that is otherwise clean is `Solid`, one with contacts left stays `SolidWithContacts`. If the check made again after the moves is worse than before (`Solid` > `SolidWithContacts` > `SolidNotClean`, eg a triangle that a move shrank below the tolerance of `NotCleanReason`), all moves are put back and the result is the one without the option (`Report.SelfContactMovesRevertedAsWorse`). Report: `SelfContactsFound`, `SelfContactsLeft`, `SelfContactVerticesMoved`, `SelfContactMaxMove`, `SelfContactVerticesSkipped`, `SelfContactMovesUndoneCrossing`, `SelfContactMovesUndoneFlipped`. Negative or not finite: `InvalidInput`.
- **Batched dense union (`BatchUnion`, opt-in; default `BatchUnionModes.Off`):** for a closed `Union` of many heavily overlapping bodies, single-arrangement classification grows superlinearly while a batched tree discards interior surfaces at every level ([Union of many overlapping bodies](#union-of-many-overlapping-bodies-one-call-or-a-tree)). With `Off` (default) the run is bit-identical to single-pass and computes no predictor. With `Auto`, inputs with fewer than 24 non-empty bodies stay single-pass; for 24 or more, the pipeline computes the mean pairwise overlap degree using a deterministic Sweep-and-Prune broad phase followed by Bounding Sphere ∧ PCA-OBB (`ContOrientedBox3` + 15-axis SAT in a power-of-two-normalized, per-mesh-centered frame) and routes to Morton-ordered batches of 16 + balanced binary merge tree only when `meanDegree >= 11.0` (with `PreserveTriangleGroups` the batches keep the input order, so that a coplanar overlap takes the group of the lowest input), leaving sparse chains, helices, 3D lattices, and thin diagonal rods single-pass. `ForceBatched` always runs the batched tree for 3 or more closed union inputs. Multi-pass rounding is performed (once per leaf and once per merge), so triangle count and triangulation can differ from single-pass while volume agrees; `TrackFaceProvenance = true` stays single-pass because face provenance requires a single arrangement, and non-`Solid` `InputRoles` stay single-pass so normal role validation runs unchanged. `ConfigureBoolean` runs on every leaf and every binary merge; on every leaf and merge the pipeline re-applies its own `GroupOffsets`, `Roles`, and `TrackFaceProvenance` after the callback so per-input arrays sized for `Inputs` do not clobber leaves or break subtree merges. `Report.ThinComponentsKept` sums kept thin components per level across all leaves and merges (a thin component kept across more than one level is counted per level). Under `Verification`, `NoInventedSurface` checks against all original caller inputs using the summed per-level rounding bound, `RoundingVolume` aggregates the net signed rounding volume delta across levels, and `ExactQuantities` / `TopologyPreservation` check every leaf and every merge op (refusing with `VerificationFailed` on any mismatch, while the report's exact quantity/topology fields hold the final root binary merge). Every `2^k` scaling gives the exact same predictor degree, route, and result mesh bit for bit. See [SolidBooleanBatchUnion](../../benchmarks/SolidBooleanBatchUnion/README.md).


### The Route of an Open Input (`Report.Route`)

`Report.Route` lists what the pipeline did with open inputs, as steps in the order taken. Each `SolidBooleanRouteStep` has a `Name`, the `Input` it is about (or `-1`), a `Reason` and a `Change` (what the step changed), for a fallback the sheet's `SheetReason`, and for a grid step the cell `Grid`. The list is empty when no input was tried as a sheet, repaired or refused as open and no grid step ran.

| Step | Taken when | What it changes |
|---|---|---|
| `SheetRole` | An input of a Difference is not closed (`IsWindingClosed`; this includes a closed surface with flipped triangles, which the sheet role then refuses), is not the first, `InputRoles` has no entry for it, and `InputRepair` is not `ThickenOpenSheet`. | The input is handed to the boolean with the role `Sheet`: not repaired, the first input is cut along it. |
| `Grid` | By default: the sheet role refused an open tool it had routed itself with `RimInsideWorkpiece`, or a run ended with `RoundingNotClean` (the failure is in `Reason`); with `AutomaticSteps = Grid` also a sheet stated in `InputRoles` that refused. | The inputs are snapped to the cell in `Grid` and the run is done again; see [the Grid step](#the-grid-step-automaticsteps). |
| `SheetExtension` | `SheetExtension` is on and the sheet role refused a sheet with `RimInsideWorkpiece` (the caller's stated one, or with `AlsoAutoRoutedTools` a routed tool) that the grid retry did not cure. | The rim of that sheet is continued to the first input's surface (`MeshSheetExtension`) and the run is done again, or the helper's refusal and that the run goes on without it; see [the extension in the pipeline](#a-short-sheet-in-the-pipeline-sheetextension). |
| `Fallback` | The sheet role refused (`SheetReason`, the boolean's text in `Reason`), eg `RimInsideWorkpiece`, `NotSurface`, `OrientationInconsistent`, `SidesInconsistent`, `UncutComponents`, `FloatingComponent`, or `WorkpieceNotClosed` for an open first input. | The run is done again with the inputs as solids, as without the route. |
| `InputRepair` | An open input was closed on a copy (`InputRepair` is `AutoRepair`, `AutoRepairThenRobust`, or `ThickenOpenSheet`). | The repair method and the triangle counts, as in `Report.RepairedInputs` (`ResultReason` is empty for every accepted clean repair). |
| `BatchUnion` | `BatchUnion` is `Auto` (with `N >= 24`) or `ForceBatched` (with `N >= 3`) on a closed `Union`. | Either routes to Morton-ordered batches + balanced binary merge tree (multi-pass rounding), or records why the run stayed single-pass (`meanDegree < 11.0` or `TrackFaceProvenance`). |
| `Verification` | `Verification` is not `None` and a result exists. | Nothing: it says which checks ran with their numbers, and "refused" when a limit was exceeded; see [Verification](#verification-of-the-result-verification). |
| `Refused` | An open input is left: `InputRepair` is `Refuse`, or no allowed repair closed it (also `MeshRobustRepair` did not repair it: `Apply()` false), or `MeshAutoRepair` closed it into a self-intersecting copy (the input as given has none). | No result, status `OpenInput`, unless the step `RepairOnRefusal` after it gives one. |

- **Stated roles are used as stated.** An entry in `InputRoles` (`Solid` or `Sheet`) switches the route off for that input: `Solid` gives the behaviour without the route (refused or repaired as an open input), `Sheet` gives the sheet role with its own refusal (`BooleanFailed`, `SheetReason`) and no fallback.
- **A sheet that ends short of the surface:** with `SheetExtension` on, a refused rim (`RimInsideWorkpiece`) is continued up to the surface and cut again, after the grid retry and before the fallback; see [the extension in the pipeline](#a-short-sheet-in-the-pipeline-sheetextension).
- **Several open tools** are all tried as sheets; one refusal sends the run to the fallback for all of them. That also holds where the refused sheet is a stated one: if the fallback then ends with `OpenInput`, `Error` names the open tool first and the refused sheet, by its input number, at its end.
- **The orientation of the sheet is taken as given.** The part of the first input behind the sheet is removed. An open tool whose normals point inward (a bucket turned inside out) therefore removes the other part than its repaired, reoriented copy would, with `Success`. The `SheetRole` step shows it: after a cut its `Change` ends with the share of the first input's volume that the Difference removed ("removed 81.25 %" where 18.75 % was meant). State the role `Solid` for a tool that is a solid with a hole and may be oriented either way.
- **Why the orientation is followed:** every system found that gives "solid minus open surface" a side takes it from the surface's orientation or from an explicit side switch, and none reorients the cutter by a rule: SolidWorks Cut With Surface (a flip flag), Onshape Split (keep one side, an opposite-direction arrow), NX Trim Body (reverse the trim direction), MCUT (fragments above or below by the cut mesh's winding order), and the plane trims of CGAL (`clip` keeps the negative side) and Manifold (`TrimByPlane` keeps the side the normal points to). The others refuse an open tool or split without a side (CGAL `split`, OpenCASCADE Splitter); see [the study][o2], section 3.
- **Only a refusal of the sheet falls back.** Any other failure of the boolean with the sheet (`BudgetExceeded`, a strict rounding refusal) is the result of the run.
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
- **Partitions:** walls with both sides between two closed spaces say nothing, because hollow cells side by side have them too. Such cells inside a body stay hollow. A space with partitions only that stands in one room is a solid. So is one whose partitions are all there four times: hollow cells never share such a wall. `UnclearSides` is set for a space that is left empty with such a wall, or with less than four rooms around it (a solid that goes through a wall without thickness). Cells right behind the skin of a body, with walls that lie in the skin, consist of the same triangles as solids with both sides: that is such a guess, and they stay hollow.
- **`UnclearSides`** is also set if a body with an opening has walls that meet in edges of more than two triangles: the side of each wall is a guess then. Where one side is read, a result with `UnclearSides` is marked with `RepairVolumeNotConfirmed`.
- **Walls split at some corners only:** a triangle without area can close the gap where one wall of an edge is split and the next one is not. It is no wall, and the blocks around it are read. Two cases can't be read. A wall with the solid on one side below the corner and on the other side above it would have to be split: the input is refused as open, and `UnclearSides` is set. A block whose floor ends at the middle of such a wall is left out if its opening is too large, and `UnclearSides` is set. In a layer thinner than a millionth of its width such walls are as flat as that triangle: it can be refused or, below 2e-7, be missing.
- **A part inside another one**, shut in between others or in a hollow space can be a solid or the wall of a hollow space; the file does not say. It is read as a solid, and `NestedParts` counts it. The volume of the result is a guess then, but `RepairVolumeNotConfirmed` stays false: look at `NestedParts` too.
- **A room cut out in two pieces**, a block and the rest around it, is such a case: it has the same triangles as a room with a solid in it that is stored with both sides. The block comes back as a solid, and `NestedParts` is 1, also where the room reaches the skin of the body or the rest is in several pieces. If the file means a room, use `Report` or `Refuse`.
- **Other operations:** `SolidPlaneCut`, `MeshOffset`, `ExactMeshMinkowskiSum` and `SolidFracture` read one side too, by default (`ReadOneSide`; `DoubledInput` names the parts, `DoubledInputA` and `DoubledInputB` in the Minkowski sum). They set no mark: look at `UnclearSides` (a solid may be missing) and `NestedParts` (a hollow space may be filled) there. So does `ExactMeshBoolean` (`DoubledInputs`), but not its `Resolve`. `MeshRobustRepair` reads such parts as solids.

### Defective Solids: Repair Only on a Refusal (`RepairOnRefusal`)

`RepairOnRefusal` (on by default; #1786) is for inputs that are meant to be solids but may have holes, flipped or doubled triangles or wrong orientation, eg downloaded meshes. The pipeline runs on the inputs as given. Only if it refuses, the inputs are repaired on copies with `MeshRobustRepair` and the pipeline runs once more. By default the repair is exact, and a result that the check cannot confirm is refused.

```csharp
var pipeline = new SolidBooleanPipeline(a, b, ExactMeshBoolean.Operations.Union);
if (!pipeline.Compute())
    Console.WriteLine(pipeline.Error + (pipeline.Report.UnconfirmedResult != null ? " (Report.UnconfirmedResult holds an unconfirmed result)" : ""));
else
    foreach (SolidBooleanInputRepair r in pipeline.Report.RepairedInputs)
        Console.WriteLine($"input {r.Index}: {r.RepairPath}, volume {r.VolumeBefore} -> {r.VolumeAfter}, triangles {r.TrianglesBefore} -> {r.TrianglesAfter}");
```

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
- **Other hollow spaces of a repaired input:** `HollowSpacesPutBack` says that the repair had filled a hollow space and its wall was put back. `WallsAcrossBodies` counts walls that lie in several bodies together, `WallsUnderAHole` closed walls that run inward under a hole of the surface around them: hollow spaces, or bodies inside out.
- **Loose sheets:** open parts beside the solid that enclose nothing, eg a flat leaf, add nothing to a boolean of solids. Where the repair refuses a copy only because such sheets are missing in it (`LostFarOpenPart`), the copy is used and the result is always marked. `RepairedInputs[i].OpenPartsLost` counts them, `OpenPartsLostAreaShare` is their share of the input's area. The repair is still refused if a lost part is a hollow space, or if the input has solid beside a lost part, eg in a box stored as separate walls or in a deep bowl.
- **Several operations on the same inputs:** every input is repaired once, as long as the pipelines get the same mesh objects (`RepairOnRefusalRemember`, on by default). The results are the same. A mesh that was changed since, also through its raw buffers, is repaired again. A repaired copy is kept for the last 8 defective inputs at most and goes with its input; set the option to `false` to keep nothing.
- **More inputs than that:** set one `SolidBooleanRepairCache` of the capacity you need as `RepairOnRefusalCache` on each pipeline. It holds the meshes until it is cleared and compares the mesh object and its `Timestamp`; call `Clear()` after a change through the raw buffers.
- **What the repair knows that it lost:** `RepairedInputs[i].RepairLosses` holds the flags of `MeshRobustRepair.ResultLosses` for the repaired copy, eg a lost thin wall, a sheet that became a plate, a wrap that left the solid out, or a closed space that it filled partly. The shares behind them are in `LostSurfaceShare`, `LostOpenSurfaceShare`, `ThickenedSurfaceShare`, `WrapMissingVolumeShare` and `DividedSpaceShare`. A single small piece that is gone or filled is not named here (`repair` names it). They also hold with `InputRepair`, where `MeshRobustRepair` made the copy.
  - A flag is a hint about the copy, not about the result: the operation may not need what is gone, and a loose sheet beside a solid sets `OpenSurface` although the solid is right. It changes neither the result nor a refusal.
- **Check `Report.RepairVolumeNotConfirmed`:** it means "look at this result", not a refusal, and it can also mark a right result. A repair may have lost a wall or filled a gap. The mark is set in these cases.
  - The result differs from the operation on the inputs **as given** by more than `RepairOnRefusalMaxResultError` (1 %) of the solid that the operation should give, or differs and 1 % cannot be excluded. `Report.RepairResultError` is that share. It is estimated from up to 65,536 sample points, the same ones in every run; the inputs are read by their winding number.
  - An open surface whose triangles contradict each other in orientation is read both ways: oriented consistently, and as the file gives it where its winding number is clear (at least a third of the solid). If the file as given contradicts the result by more than 1 %, it is marked too, and `RepairResultError` is the larger share.
  - No error is seen, but too few sample points lie in that solid to exclude 1 % (it is empty, or far thinner than its box), also after new points only in the small cubes that the solid can reach. Then the volumes of the repaired copies decide (`VolumeIoU`, `RepairOnRefusalMinVolumeIoU`). With no point at all `RepairResultError` is NaN, not measured.
  - The result lost a part of an input as given (`Report.RepairLostParts` counts them): more than a quarter of what shows of a small solid is missing, or a hollow space is filled, so a cut does not open it. Every connected surface is looked at by itself, copies of it with the same box together. A part inside other solid material or cut away (less than 2 % of it shows) and dust do not count. A shell that faces outward inside a body is no hollow space (nonzero rule).
  - The repair left out loose sheets of an input (`OpenPartsLost`).
  - An input was open by more than `RepairOnRefusalMarkOpenShare` (0.25, `OpenShare` per input), because nobody can know a large missing part, or it encloses nothing.
  - **Separate walls:** a small solid stored as flat walls that do not touch counts as one part, as long as less than about a quarter of its surface is missing in the gaps. With wider gaps its loss stays unmarked.
  - **Limits of the mark:** a thin bar across its box gets almost no point in either comparison, so a loss there (up to a quarter was seen) can stay unmarked, and so can a lost part whose wall is thinner than about 0.5 % of its size. For a file of loose triangles the check can take longer than the boolean, because it uses all its points.
  - A tool may be a cutting surface (below). Where one stays a surface there is no solid to compare with, and the volumes of the repaired copies decide (`VolumeIoU`, `RepairOnRefusalMinVolumeIoU`).
- **Only confirmed results (default):** two options trade answers for certainty.
  - `RepairOnRefusalNewSurface = false`: only the exact stages of the repair are used, never `Solidify` or `AlphaWrap`, which close openings by a guess and move the whole surface. An input that needs them is refused. `MeshRobustRepair.NewSurfaceFallback = false` is the same for a repair alone; its `ResultReason` then starts with `NewSurfaceNeeded`.
  - `RepairOnRefusalRefuseNotConfirmed = true`: a result of the repair that would be marked is refused, and an input that is open by more than `RepairOnRefusalMarkOpenShare` is not repaired at all. `Status` and `Error` are those of the first refusal, `Report.RepairResultRefused` is set, and the step `RepairOnRefusal` says what was not confirmed. The refused result is in `Report.UnconfirmedResult`, if one was made. A result that needed no repair is not refused, also where it is marked.
  - The same goes for the open tool of a Difference that is open by more than that and is no surface either (an edge with three triangles, or two triangles that face opposite ways): the other inputs are not repaired then, because no repair of them could give an answer.
  - **What the result was made without:** `Report.LeftOutParts` lists the pieces of the inputs that are neither at the surface nor in the solid of the mesh that the boolean used: open sheets that a repair leaves out, and triangles stored with both sides, which cancel in every boolean (also without a repair). Each entry has the input, the first triangle, the number of triangles, the area and the box.
  - **How much that can matter:** `Report.LeftOutVolumeShare` is an estimate from above, relative to the volume of the result: the convex hull of the pieces, their area times their distance from the surface that they lie on, or the space that the piece shuts off: a lid over a pit, or the two lids of a tunnel, which count it once each. In an Intersection, or as the tool of a Difference, a piece counts only where it can reach the solid of the other input. Above `RepairOnRefusalMaxResultError` (1 %) the result is marked with `RepairVolumeNotConfirmed`, and the strict mode refuses a repaired one.
  - **Flat sheets apart from the solid get no mark, however large:** a flat sheet that closes nothing off with the solid encloses nothing, so the solid is right without it. It is only named in `LeftOutParts` (`AreaShare` says how much of the input it is). The limit: a sheet much closer to a face than its own width can look like a lid, and counts then. Look there if the file may hold surfaces that you need. With `InputRepair = ThickenOpenSheet`, which asks for a solid from each sheet, a repaired result without one is marked, and refused in the strict mode.
  - **A wall between hollow cells gets no mark:** a sheet stored with both sides whose whole rim runs along edges of the solid, with surface of the solid in front of both sides. It is only named in `LeftOutParts`. If one side looks into the open, it is a lid (eg the top face of a block with a pit) and counts as one.
  - **Closed openings:** `SolidBooleanInputRepair.AddedSurfaceShare` is the share of the copy's area that is new. Whether the missing surface was flat or curved nobody knows: `Report.ClosedOpeningVolumeShare` says what a half ball over each opening would add, as wide as the opening (4 times its area divided by the length of its rim, so a narrow slit counts little). Above the same 1 % `Report.ClosedOpeningNotConfirmed` is set. This is a mark and never a refusal: a box without its lid comes back as a full block.
  - **Divided spaces:** where a repaired copy fills a part of a space that the input closes on all sides (a notch with its own walls and the faces of the whole block over it), `Report.DividedSpaceVolumeShare` says how much of the result is wrong at least. Only a cut that lies on the result counts: where another input covers the space, or cuts it off, the result is the same. Above `RepairOnRefusalMaxResultError` the result is marked (`RepairVolumeNotConfirmed`), and refused with `RepairOnRefusalRefuseNotConfirmed`. See `DividedSpace` in the [repair guide](repair-and-wrapping.md).
- **The last run (step `Residue`):** where a run still ends in `RoundingNotClean`, it is done once more and accepts two leftovers that no edit of the rounding can clean. Every other defect is still refused.
  - A splinter of the exact result thinner than 1e-6 of the inputs' diagonal that the rounding had to remove. It is listed in `Report.RoundingRemoved`. A part of an input as given is never given up this way, also where the tool cuts it into several thin pieces: the run is refused where the pieces inside the box of a part have more than 1 % of its volume. Only dust, a part so small that the rounding may move all its vertices to one point, does not stop the result; it is marked (`RepairVolumeNotConfirmed`).
  - A tiny triangle of an input that is unchanged in the result and counts as degenerate only because the result is larger than that input. `Report.InputDegenerateKept` counts them, and `Clean` is false because of them; the result is closed and has no crossing.
- **If the repair does not help,** `Status` and `Error` are those of the first refusal, and the route step says why.
- **Open tools of a Difference:** closing one can make a solid that nobody meant, so its `OpenShare` (caps over its boundary relative to its area) decides. A box without one face has 0.2, an open half sphere 0.5, a flat sheet 1.
  - Up to `RepairOnRefusalMarkOpenShare` (0.25) it is repaired like the other inputs.
  - Up to `RepairOnRefusalMaxOpenShare` (0.45) it is tried as a cutting surface first. If that is refused as open or as inconsistently oriented, it is closed, `ClosedSurface` is set for it, and the result is always marked with `RepairVolumeNotConfirmed`.
  - Above that, or with the role `Sheet`, it is never closed.
- **It is a guess about the input.** The share of a deep open channel can be below the limit. State the role `Sheet` where you know it, or add `Verification = NoInventedSurface`, which compares the result with the inputs as given, not with the repaired copies.

### The Grid Step (`AutomaticSteps`)

`AutomaticSteps` takes flags: `None` (no step), `GridBeforeFallback` (2), `GridAfterRoundingNotClean` (4) and `Grid` (1, which includes both and adds the retry of a stated sheet). **The default is `GridBeforeFallback | GridAfterRoundingNotClean`**. A failure is answered with one retry on a snapping grid:

- the sheet refusal `RimInsideWorkpiece` of an open tool that the pipeline routed to the sheet role itself (no entry in `InputRoles`): typically a rim that is meant to lie in a face of the first input but sits a few rounding units inside it, far from the origin; the capture distance is about one cell (see the known risk below). This is `GridBeforeFallback`, on by default. Its limit, measured: it helps where the rim lies in a face parallel to a coordinate plane, or where every rim vertex coincides with a vertex of the workpiece (the snap makes them identical in any orientation, also in a rotated frame); a rim with a vertex in the interior of a slanted face or on an edge of the workpiece (not at a vertex) keeps its refusal, because the snap rounds each coordinate on its own, so a face that is not parallel to a coordinate plane is not a plane of the grid. The retry comes before the `Fallback`, whatever `InputRepair` is, so the open tool is not closed by the repair when the grid cuts it exactly. `AutomaticSteps = None` gives the old behaviour (straight to the fallback; with `InputRepair = Refuse`, status `OpenInput`).
- the boolean's `RoundingNotClean` (`GridAfterRoundingNotClean`, on by default), on any route and also after the fallback: the strict rounding refused the result, and the run is done again on the snapped inputs. Where the first failure is the refusal of a stated sheet, this bit does not answer it.
- with `Grid` (opt-in; it includes both) also a sheet role that the caller stated in `InputRoles`. The default does not retry it, so a caller who states roles keeps the refusal of a stated sheet as before (the decision of the first review of this step, kept when `RoundingNotClean` was added to the default).

**What a result of the grid retry is.** A default `Success` can now come with `Report.Clean == false` and `Report.OnlyContacts == true` (a valid solid whose parts touch along contacts): a caller who needs a clean solid must check `Report.Clean`, not only `Status`. The result is within about one cell of the Boolean of the given inputs; a wall about 64 cells thick (the limit of the guard) can change its thickness by up to about 1.6 %. It is the Boolean of the SNAPPED inputs, not of the given ones: every vertex moved by up to half a cell per coordinate (within one cell of the given geometry), and the result can differ from the exact one by about that much (a volume by about the area times the cell). The route says so: the `Grid` step names the cell, the vertices moved and the largest relative size change. `Report.RoundingVolumeBefore` and `RoundingVolumeAfter` are those of the run that is the result (the retry), and the result can be reported as only contacts (`Report.OnlyContacts`, a valid solid whose parts touch along contacts). `AutomaticSteps = None` gives the exact run and its refusal; `GridBeforeFallback` keeps the sheet retry alone.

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
- **Known risk of the default: a result on the grid is not the exact one, and the capture distance is about one cell, not a few ulps.** The snap moves the first input's faces by up to half a cell too, so a rim, gap or skin of up to about one cell (`2^12 ulp` of the largest coordinate: 3.8e-6 at coordinates of 5.7e6, 7.6e-6 at 1.2e7, 0.5 at 1e12) between a tool and a face is closed, also where it was meant. That can change the topology of the result. Pinned by tests, with `None` next to it: on a block of 0.1 far from the origin (coordinates about 6e5, 5.7e6, 1e2; cell 3.8e-6), a horizontal sheet that ends 1 or 1.5 micro-units short of the faces by design cuts the block in half by default (`None` with `Refuse`: `OpenInput`; with `AutoRepair`: nothing is cut); an open bucket that leaves a skin of 1e-6 under the top face gives an open pocket (one shell) by default and an enclosed cavity (two shells) with `None` and `AutoRepair`. The way out is `AutomaticSteps = None`. `Report.Route` shows the `Grid` step with its cell (`Grid`), the vertices moved and the largest relative size change (`Change`), so a result that went through the grid can be told from one that did not.
- **Guards:** the step is not run where the cell is more than 1/64 of the size of any input, so that the snap does not distort a small tool or a thin first input: the size is the thickness `2V/A` of a closed input (what `MinThickness` measures) and the width `2A/L` of an input that is not winding-closed (`L` the length of its boundary edges by position: the width of a strip; about 2.5 times the edge of an open box; half the side of a square sheet). The `Grid` step says which input stopped it and the first failure is the result. For scale: a block of 10 at 1.2e6 is at about 4e-7 of the share, a block of 0.1 at 5.7e6 at 2e-4, a plate of 1e-3 at 5.7e6 to 1.2e7 at 4e-3 to 8e-3 (the share 1/64 = 1.6e-2 is a judgement). A retry whose result is empty although the first input is not is rejected the same way (a cut that removes the whole first input is therefore not taken on the grid). Both guards apply to every retry, that after `RoundingNotClean` (default) as well as the sheet retry. The guard sees an open first input by its width; the default trigger cannot reach one (the sheet role refuses it with `WorkpieceNotClosed`), the opt-in `Grid` can.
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

The pipeline can return `Success` with a result that is wrong in a way its own report does not show. `Verification` (a flags value, default `None`) runs opt-in checks on the finished result, reports the numbers in `Report` also when the result passes, and refuses the result (`PipelineStatus.VerificationFailed`, `Result` null, `Error` naming the check, the measured value and the limit, `Report` and its route kept) when a check fails. With `None` nothing is built or measured and the run is the run without the option, bit for bit. The checks run on the run that is the result (after a Grid retry or the fallback); a value with unknown bits, or a negative or NaN limit, is `InvalidInput`.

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

**`NoInventedSurface`.** A Boolean only keeps pieces of the surfaces of its inputs, so surface that lies on none of them was made up. The typical case: an open tool of a Difference that the sheet role refuses is closed by `InputRepair` (`MeshAutoRepair` fills its holes), and the result contains the lid that the repair invented (a bucket inside a block: the cavity has a lid that no input has). The check samples every triangle of the result at its three vertices, its centroid and its three edge midpoints; the triangle counts as invented when any sample is farther than the tolerance from every input, sheets and open inputs included, taken as the caller passed them (before the input repair, the grid snap and any reorientation). `InventedSurfaceShare` is the area of the invented triangles over the area of the result, `InventedSurfaceArea` that area and `InventedTriangles` their number (the step's text has both too), `InventedSurfaceMaxDistance` the largest distance of a sample to an input (for a sample that the fast path accepted, see The distance below, the exact distance to the triangle it accepted: an upper bound of the nearest distance, at most the tolerance; for a far sample the exact nearest distance).

- **The default limit is 0.** The tolerance is a real bound times 3, so a correct result has share exactly 0 and any invented triangle is evidence; a share limit such as 1e-3 mainly hides small patches (a lid of 1 on a workpiece of 1000). Set `MaxInventedSurfaceShare` above 0 to accept a share, to `PositiveInfinity` to measure and report only.
- **The tolerance** is what the pipeline itself may legitimately move a point by, times a safety factor of 3: the bound the rounding repair applied (`MeshRoundingRepair.MaxLength`: `RoundingMaxDisplacement` times the diagonal of the largest component of the mesh before the repair, the same for all components, so it is not the diagonal of the result after `MinThickness` or the repair removed that component), or 256 ulp (the repair's own ulp term, for rounding the exact points to doubles) of the largest used coordinate of the result and of the inputs if that is more (the distance to a reference triangle is computed at the magnitude of the reference's coordinates), plus the diagonal of the grid cell when `InputGrid` or the Grid step snapped the inputs (the result lies on the snapped surfaces; the snap moves a vertex by at most half that diagonal). It scales with the inputs: the share and the scaled tolerance are the same bit for bit under scaling by 2^k. `Report.InventedSurfaceTolerance` has the value; one that is NaN or infinite is a failed verification, never a pass.
- **The distance** to the inputs is the exact distance to the nearest reference triangle. A search of the AABB tree bounded by the tolerance decides the usual sample, one on an input, and a sample that it finds within the tolerance is within it for certain. The tree ranks triangles by a squared distance whose absolute error is about `eps E^2` for a triangle of size `E`, so for a triangle much larger than the tolerance (a big face with a tiny cube on it) the bounded search can return a wrong triangle; every sample that the fast path does not show to be within the tolerance is therefore decided by a second search that ranks by the exact closest point, over all inputs. Only far samples pay for it (on the ordinary test inputs none does).
- **What is measured.** The boolean's result after `MinThickness` and before the reduction. The reduction is guarded by its own `MaxDeviation` and repairs nothing; without `MaxDeviation` it has no bound that a tolerance could state. So when a reduction ran, `Result` itself is not checked: the check is of the Boolean result that the reduction started from. `MinThickness` removes whole solids and moves nothing.
- **A correct result is not flagged,** because every point of it lies on a surface of an input up to three moves, each bounded by what the tolerance holds: the rounding repair (its applied bound `MaxLength`), rounding exact points to doubles (256 ulp at the magnitude of the inputs) and the snap (the diagonal of the cell). Measured: boxes, spheres, coplanar, touching and contained solids, a sheet cut, a sheet cut through the Grid step far from the origin, `MinThickness`, the thin plates whose rounding moves vertices, and a tiny cube on the face of a box of 1e4 to 1e5 (also rotated) all have share 0.
- **What it can miss** (a sampled, one-sided check, not a proof): an invented region whose samples all lie within the tolerance of some input surface (the spacing of the samples is the size of a result triangle: a point inside a triangle can be farther from the inputs than the tolerance, by up to about a quarter of the longest edge, while all 7 samples pass, and the share counts whole triangles, so a triangle that is invented only in part is counted whole or not at all); invented surface that happens to coincide with another input's surface (a lid that lies in a face of the workpiece); and LOST surface: the check goes from the result to the inputs, so a repair or the rounding that removes surface, or a lost component, is invisible to it. A tolerance that includes the grid cell is wide: with the Grid step it is 3 x (max(`MaxLength`, 256 ulp) + sqrt(3) x cell) with a cell of 2^12 ulp of the largest coordinate, so at least about 22,000 ulp of it (3 x (256 + 7,094)); with `InputGrid` it is 3 x sqrt(3) times the caller's cell and more. Invented surface closer than that to an input is not seen on a snapped run.
- **A repaired hole counts as invented surface.** With `Verification = NoInventedSurface` the result is compared with the inputs as given. If the input repair closed a hole, the closing surface is not input surface, so the part of it that ends up in the result is counted, and the default limit `MaxInventedSurfaceShare = 0` refuses the run (`VerificationFailed`). That is intended for a cutting sheet that the fallback closed with a cap (the result is then usually wrong), but it also refuses a body with a pinhole (for example one missing triangle) whose repair is the obvious one: the result is then the right Boolean of the repaired body. The share cannot tell the two apart. A caller who accepts small hole repairs sets `MaxInventedSurfaceShare` to the share they accept and reads `Report.InventedSurfaceArea`, `InventedTriangles` and `InventedSurfaceMaxDistance` to see what was added, or repairs the inputs first and passes the repaired meshes. Without `Verification` nothing is measured or refused. Pinned in `SolidBooleanPipelineInventedSurfaceHoleTests`.
- **Cost:** one AABB tree per input and seven nearest-triangle queries per result triangle, serial: O(result triangles x log input triangles), about 6 microseconds per result triangle on ordinary inputs (measured on a machine loaded by other work). The numbers are in [the benchmark README](../../benchmarks/SolidBooleanBenchmark/README.md).

**`RoundingVolume`.** The rounding repair bounds how far the surface moves, not the volume: on a thin result a contraction across a thin strip can change the volume by about 1 % while the run is a clean success ([the study][o7]). The check takes dV = abs(`RoundingVolumeAfter` - `RoundingVolumeBefore`) of the run that is the result and fails when both hold: dV is more than `MaxRoundingVolumeChange` times abs(`RoundingVolumeBefore`) (a Before of 0 and any dV: the change is reported as `PositiveInfinity` and the step says "Before = 0"), and dV is more than a floor, after the change of the thin parts is taken out of dV (below). **The floor** is the share: 1e-6 of the smallest abs(volume) of the winding-closed inputs as passed (without such an input, 1e-9 of the cubed diagonal of the inputs; the sizes are those of the vertices that triangles use). It says that a change that is immaterial against the inputs is not refused however large its share of a tiny result; it is not a bound on slivers. **The thin parts, each by its own change.** The rounding repair records the closed components of the boolean's result as it found them, with their volume and area, and the pipeline matches the components after the repair to them by their vertices (the repair adds no vertex and edits within a component). A part is thin when 2 abs(volume) / area is at most its own rounding length ell = max(`RoundingMaxDisplacement` x the diagonal of the part, 256 ulp of its largest coordinate), both before and after the repair (a part that the repair removed is thin when it was thin before): the length that the repair's bound would have if the part were alone. A rounding that moves every vertex by at most ell changes the volume of a closed component of area A by at most ell x A, so such a part may lose or gain all of its volume legitimately (the repair removes a face-wide slab of 1e-9 to 1.5e-8, and a result slab of 1e-12 grows to 3e-12 by the rounding). The signed change of each thin part is taken out of dV; the rest, the change of the parts that are not thin, is compared with the limit and the floor, so **a thin part never hides a loss of a thick one**: the thin plates beside a separate 1 x 1 x 1e-6 or 10 x 10 x 1e-6 slab, near or far from the origin, are refused like the plates alone (an earlier version added length x area of every thin part to one floor: 100 times the plates' loss for the small slab, 0.029 of volume for the large one). The length is the part's own, not the largest component's: what is said of a part does not depend on the other parts. The step prints the number of thin parts, their change and the change of the rest. A part whose vertices name no single part before (a part that touches another one at a vertex only, a part that is open) takes nothing out, so the answer errs towards refusing. **What the check still catches:** a part that is thicker than its own length and whose volume the rounding moves by more than `MaxRoundingVolumeChange` (of the whole result) and more than the share floor (the thin plates: 0.7 %), a thick part that disappears, and a volume that is not finite (overflowing coordinates: the run fails as `VerificationFailed`, never passes; in practice the exact boolean refuses such coordinates first, `BooleanFailed`). What it can no longer catch: a loss inside a part that is itself thinner than its own length, however large its share. `RoundingVolumeChange` is not exactly 0 whenever a repair ran: a repair that contracts an edge (in a rotated frame, where the rotation split edges of the exact result) leaves another triangulation of the same surface whose signed volume differs in the last bits (about 2e-16 relative for two cubes), so read it against the limit, not against 0. If no rounding repair ran (`SafeRounding` off in `ConfigureBoolean`, or an early exit) the check passes with change 0 and the step says "no rounding".

- **Backed by:** the thin plates of `RoundingThinVolumeTests` (a union of two plates, one 2e-5 thick): the rounding moves 0.71 % of the volume, so the default limit refuses the result; a limit of 0.01 or `PositiveInfinity` passes it.
- **Before and After are of the whole boolean result,** the solids that `MinThickness` removes afterwards included, and a large solid in the result hides the relative loss of a thin part: in the plates the thin plate loses 1.85 % of its own volume, the whole result 0.7 %. The check is not a per-solid check.
- **By design it refuses a legitimate thin result whose rounding moved a visible share.** The loss of a contraction is about the bound times the area of the fan it pulls over, divided by 3, so relative to a solid of thickness t it is about the move over 3 t: a Difference that leaves a slab of 1e-3 whose rounding contracts an edge by 1e-5 loses about 0.3 % of it and is refused at the default limit although it is not wrong in any other sense. Raise `MaxRoundingVolumeChange` for such results, or read `RoundingVolumeChange` with `PositiveInfinity`.
- **Not covered:** the volume that `MinThickness` and the reduction change after the rounding (`RoundingVolumeBefore` and `After` describe the rounding only).
- **Cost:** passes that are not free: the floor asks each input for its winding closure as passed and measures its volume and area, the repair records its components before the first edit, and the thin parts are found by labelling the components of the boolean's result and measuring each one. Measured (two spheres, union, a machine loaded by other work): the whole check is 35 to 41 ms for 150,000 input and 98,000 result triangles (17 to 41 ms for 36,500 input and 24,700 result triangles), against a boolean of 470 to 690 ms: about 6 to 8 percent. `Report.VerificationMilliseconds` has the time of the run that is the result (not that of a retry or fallback run that was replaced). With `Verification = None` none of it runs (no pass, no allocation, no report field).

**`ExactQuantities`.** Computes sound `double` interval enclosures `[Report.ExactVolumeMin, ExactVolumeMax]` and `[Report.ExactAreaMin, ExactAreaMax]` directly from the exact unrounded boolean surface $E_s$ (before rounding and before reduction) in caller input units, using `ExactInterval` with local-origin shifting (immune to catastrophic cancellation on UTM / `1e7`-offset and distant multi-component coordinates; falls back to per-component `ExactPoint3` rational enclosures if the fast interval width exceeds `1e-11` or coordinates overflow double range in grid units). Compares the per-component shifted post-rounding volume (adjusted by thin-part rounding changes, with the same `MaxRoundingVolumeChange` and floor contract as `RoundingVolume`) against `[ExactVolumeMin, ExactVolumeMax]` and refuses (`VerificationFailed`) on non-finite quantities or excess drift. Under `BatchUnion` (`Auto` routed to batched or `ForceBatched`), `ExactQuantities` runs at every leaf and every merge op, refusing with `VerificationFailed` if any level drifts beyond the limit and floor (`Report.ExactVolumeMin/Max` and `ExactAreaMin/Max` hold the final root binary merge).

**`TopologyPreservation`.** Compares connected-component counts, Euler characteristics ($\chi = V - E + F$), closedness, and per-component `ExactPredicates.VolumeSign` across snapshots: the pre-rounding assembled mesh $E_s$ (exact topology $(V, E, F, \chi)$ with double-rounded vertex coordinates for `VolumeSign`; `Report.ExactComponents`, `ExactEulerCharacteristic`), post-rounding (`Report.RoundedComponents`, `RoundedEulerCharacteristic`, accounting for documented `Report.RoundingRemoved` drops via sub-multiset matching), post-`MinThickness` (accounting for total removed shells `s.Shells` in `Report.RemovedThinSolids`), and final post-reduction (`Report.ReducedComponents`, `ReducedEulerCharacteristic`). Catches silent genus/Euler changes, undocumented component loss, opening, or volume-sign flips across rounding and reduction. **Non-guarantee:** reports topological invariants honestly and does *not* claim ambient isotopy for features thinner than the rounding bound; under `BatchUnion`, every leaf and every merge op is checked against its own exact surface and documented `RoundingRemoved` count (refusing with `VerificationFailed` on any mismatch, while `Report.ExactComponents` and `ExactEulerCharacteristic` hold the final root binary merge).

**`InputIntentGuard`.** Turns soft advisory signals into a fail-closed `VerificationFailed` gate when `Report.InputsWithWindingOutsideZeroOne` is non-empty (e.g., an outward-pointing cavity wall or self-overlapping closed input) or when a non-empty exact solid becomes `SolidBooleanResultKind.EmptyAfterRounding` (via rounding, thin-solid removal, or `ThinInputs.TreatAsEmpty`). Legitimate `EmptyExact` results (e.g., disjoint intersection) pass.

**`Standard` preset.** `NoInventedSurface | RoundingVolume | ExactQuantities | TopologyPreservation`. With `Verification = None`, none of these checks run and the output is bit-identical to `None`.

**Cost of `ExactQuantities` and `TopologyPreservation`.** Either flag makes the pipeline set `RecordCertificate` on its boolean, so the boolean records its exact result (the pieces, their points and labels) and keeps the arrangement alive until the checks have run: the peak memory holds the arrangement next to the result, and the recording is paid on every run with the flag, also when the checks pass. The checks themselves are one pass over the kept pieces (interval volume and area, serial) and a union-find over the exact mesh for the components and the Euler characteristic, once for the exact result and once per later snapshot. When the fast interval is not tight (width above `1e-11` of the value, as on a thin result far from the origin), the quantities are recomputed in `BigInteger` per component, which costs more the longer the exact points are. Measured once, on a machine loaded by other work (medians of six runs, `SolidBooleanPipeline` union of two spheres of 192 to 588 triangles each, results of 404 to 1014 triangles): `None` 12 to 24 ms, `ExactQuantities | TopologyPreservation` 21 to 33 ms, `Standard` 29 to 42 ms (the two older checks add the rest), and 15 to 25 % more allocated memory with the two new flags. These are small inputs and a noisy machine, so read them as the order of magnitude (the new flags cost about as much as the boolean itself on a small input), not as a benchmark; the cost grows with the number of kept pieces and the size of the exact points, like the boolean.

### Pre-Flight Diagnosis, Structured Remediations & Non-Finite Refusal

Before committing to an exact boolean, call `SolidBooleanPipeline.Diagnose()` to inspect the configured options and `Inputs` without mutating any mesh or running `ExactMeshBoolean`. Both `Diagnose()` and `Compute()` populate typed, deterministic remediation suggestions in `Report.Remediations`.

- **Example:** [SolidBooleanDiagnoseExample.cs](../examples/SolidBooleanDiagnoseExample.cs)
- **Benchmark:** `dotnet run --project benchmarks/SolidBooleanBenchmark -c Release -- diagnose` ([SolidBooleanBenchmark README](../../benchmarks/SolidBooleanBenchmark/README.md))

#### Upfront non-finite refusal

Both `Compute()` and `Diagnose()` scan every vertex of every input (`VertexIndices()`, including isolated vertices) for `NaN` or `Infinity` before snapping, dropping thin components, or early-exiting via `ThinInputs = TreatAsEmpty`. Any non-finite vertex fails immediately with `PipelineStatus.InvalidInput` (`Result == null`), names the input index and vertex ID in `Error`, and emits an `InspectOnly` remediation (`fix_non_finite_coordinates` with `TargetInput` and `Metrics["vertex_id"]`). Note that this intentionally refuses runs that previously exited early as empty when a thin operand was paired with a non-finite operand under `ThinInputs = TreatAsEmpty`.

#### Pre-flight `Diagnose()` and `SolidBooleanInputDiagnosis`

`Diagnose()` runs an $O(V + T)$ non-mutating pass over `Inputs` (fast direct edge loop for clean closed manifold meshes; open-addressing welded-vertex and welded-edge scan plus degree-2 orientation BFS for unwelded soups, holes, sheets, and flipped faces) and fills `Report.InputDiagnostics` (one `SolidBooleanInputDiagnosis` per input, reflecting the effective input after any `InputGrid` snap and `DropThinInsideOut` drop), `Report.InputTriangles`, `Report.InputClosed`, `Report.InputSnappedVertices` (when `InputGrid > 0`), `Report.DroppedInsideOutComponents` (when thin inside-out residues are dropped), `Report.ThinInputs` (when `MinThickness > 0`), and `Report.Remediations`. `Result` stays `null`.

- **Per-input fields (`SolidBooleanInputDiagnosis`):** `Index`, `IsNull`, `VertexCount`, `TriangleCount`, `Finite`, `NonFiniteVertexId`, `HasSubnormalCoordinates`, `OutsideRoundingRange` (a subnormal coordinate, or a largest absolute coordinate outside `SafeRounding`'s range `[2^-200, 2^200]`), `MaxAbsCoordinate`, `MinPositiveCoordinate`, `Closed` (matches `ExactMeshBoolean.IsWindingClosed`), `ClosedIgnoringOrientation`, `BoundaryEdgeCount`, `BoundaryLoopCount`, `BoundaryLength`, `BoundaryLengthRatio` (`BoundaryLength / sqrt(SurfaceArea)`), `SurfaceArea`, `InconsistentOrientationFlipCount`, `HasInconsistentOrientation`, `SignedVolume`, `IsInsideOut` (decided via `ExactPredicates.VolumeSign`'s certified filter + exact fallback), `BoundingExtent`, `EstimatedThickness` (`2|V|/A` closed, `2A/L` open), `HasWitnessPoint`, and deterministic 3D `WitnessPoint`.
- **Parity with `Compute()`:** `Diagnose()` validates options, checks non-finite coordinates first, applies `InputGrid` snapping on copies (without mutating `Inputs`), runs `DropThinInsideOut` on every closed non-sheet input (matching `Compute()`'s `Report.DroppedInsideOutComponents` and updating `Report.InputDiagnostics[i]` to the post-drop diagnosis when components are dropped), applies `MinThickness` / `ThinInputs` (including `TreatAsEmpty` early success), then checks `InconsistentOrientation`, `OpenInput` (skipping unstated open `Difference` tools when `InputRepair != ThickenOpenSheet`, matching `Compute()`'s automatic sheet route and emitting an advisory `set_input_role_sheet` remediation), and `InsideOutInput`. Because `Diagnose()` does not run `ExactMeshBoolean`, it does not perform per-cell winding checks on self-overlapping multi-component meshes or test whether an open cutting sheet's rim ends inside the workpiece. `Diagnose()` is therefore optimistic for an open tool with no stated role: an open box tool whose rim ends inside the workpiece passes `Diagnose()` (with the advisory `set_input_role_sheet`), while `Compute()` refuses it as `OpenInput` after the sheet role refuses it. `Report.InputClosed` keeps the value before the drop, as in `Compute()`.
- **Inside-out lock on `ConfigureBoolean`:** When `!AllowInsideOutInputs`, `SolidBooleanPipeline` forces `CountInsideOutCells = true` after the caller's `ConfigureBoolean` callback (both single-pass and `BatchUnion` merge nodes) while leaving `SafeRounding` configurable.

#### Structured remediations (`Report.Remediations` and `RemediationRiskClass`)

`Report.Remediations` is a list of `SolidBooleanRemediation` records emitted on every refusal (`Status != PipelineStatus.Success`) and on actionable `Success` warnings (`InputsWithWindingOutsideZeroOne`, `EmptyAfterRounding`, `SolidWithContacts`, `SolidNotClean`, `ThinComponentsKept > 0`, reduction `StopReason` other than `NotReduced`/`TargetReached`/`EmptyResult`, `OutsideRoundingRange` advisory diagnostics, and advisory `set_input_role_sheet` when `Diagnose()` accepts an unstated open `Difference` tool via the automatic sheet route). Each record carries `ActionId`, `Risk` (`RemediationRiskClass`), `RequiresIntentConfirmation`, `TargetInput` (`-1` for pipeline-wide actions), `ParameterDelta` (suggested `SolidBooleanPipeline` option settings), `Assumption`, `Metrics`, and optional `HasWitnessPoint` / `WitnessPoint`. All `Refuse` defaults and `Report.Clean` (`NotCleanReason.Length == 0`) remain unchanged.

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

---

## Face Provenance, Triangle Groups & Attribute Transfer

Both `ExactMeshBoolean` and `SolidBooleanPipeline` keep triangle groups and face provenance off by default (bit-identical output and zero overhead). Enable them opt-in when CAD face IDs, material tags, or rendering attributes must survive booleans:

- **`PreserveTriangleGroups = true`** (and optional per-input `GroupOffsets`): enables `DMesh3.TriangleGroups` on `Result`, preserving each supporting face's input group ID (plus `GroupOffsets[meshIndex]` when set; `0` for ungrouped inputs). Both coplanar region clipping (`ExactMeshArrangement`) and `ExactPlanarSimplify` keep boundaries between different output groups intact. On `SolidBooleanPipeline`, group boundary edges are pinned via `MeshConstraints` during optional reduction (note: `Reducer` does not combine `PairCoincidentVertices` with `MeshConstraints`, so `PairCoincidentVertices` is disabled whenever group boundary edges exist).
- **Coplanar overlap of same-orientation faces:** where two inputs cover the same plane with the same orientation, the output has one face there and it takes the group (and provenance) of the lowest input index, with `SafeRounding` on or off, in any translated or scaled frame; `ExactMeshPartition` follows the same rule for its sheet provenance. A triangle that `SafeRounding` edited takes the lowest input among the source triangles within the rounding drift of the nearest one. After a rotation the planes are no longer exactly coplanar and no tie exists.
- **`TrackFaceProvenance = true`**: populates `ResultProvenance` (`TriangleProvenance[]`, indexed by output triangle ID, with `MeshIndex`, `SourceTriangle`, and `Reversed`). `ExactPlanarSimplify` keeps each input triangle in its own simplification group so every output triangle's vertices lie on its cited source triangle (up to rounding drift), and triangles locally edited by `SafeRounding` are re-derived to their nearest consistently oriented pre-rounding source triangle. On `SolidBooleanPipeline`, `MeshIndex` maps back to the caller's `Inputs` order; `ResultProvenance` is `null` if reduction runs.
- **`TriangleProvenance.None` on `SolidBooleanPipeline`:** triangles of an input that required repair (which remeshes its copy), and of the strip that `SheetExtension` adds. `Reversed` is about the triangle as the caller passed it.
- **`TrackSources = true`** (experimental: `ExactMeshBoolean`, `SolidBooleanPipeline`, `SolidPlaneCut`): fills `Sources`, a `SourceMap` with the input triangles of each result triangle. The result is the same mesh as without it, unlike with `TrackFaceProvenance`, which gives more triangles where flat regions would merge across input triangles. A merged triangle lists every input triangle it shares area with, however little.
- **What a `SourceKind` says:** `On` lies on the union of the listed triangles within `Sources.Tolerance`. Where `SafeRounding` replaced triangles, one that no single input triangle holds within the rounding bound is `Carried` (the nearest is listed, no distance claimed) or `Unknown`. Example: [SourceMapExample.cs](../examples/SourceMapExample.cs).
- **Other operations** (hole fills, repairs, `MeshPlaneCut`, removed or appended parts, compact copies): make a `SourceTracker(mesh, ...)` before, then `Trace(result, newTriangles)`. It matches by position: `On` where one input triangle holds the triangle or part, else `Unknown`; pass the fill's ids to have them `New`. After `MeshAutoRepair` or `MeshRobustRepair`, trace the repair's `Mesh`: a rebuilt surface is mostly `Unknown`. So are triangles that `Reducer` or `Remesher` move off the input.
- **Chains:** `later.Compose(map1, map2)` speaks of the first inputs, where `map1` is the map of the mesh that was input 0 of the later step (`SourceMap.Identity(mesh, i)` for a first input). `SolidPlaneCut` fills `KeptSources` and `RemovedSources`; its cut face is `New`.
- **Sources on `SolidBooleanPipeline`:** they name the triangles of `Inputs` as passed, also after snapping or repair. A triangle that reduction or contact separation changed is `On` only if one input triangle holds it, else `Carried`. A repair's fill or moved triangles are `Unknown`, as is every triangle of a batched union.
- **`MeshAttributeTransfer`**: evaluates or transfers vertex UVs, normals (flipped when `Reversed` is true), and colors using local-frame barycentric coordinates shifted to each source triangle's first corner and scaled by exact powers of two (avoiding catastrophic cancellation at UTM coordinates and extreme scales). Set `AttributeTransferOptions.SplitAttributeSeams = true` to split shared vertices along UV, normal, color, or triangle-group seams at identical 3D positions so attributes do not bleed across sharp creases or material interfaces; because splitting duplicates vertices along seams, it opens seam edges (and can create bowtie vertices at multi-seam corners) and should be run as a rendering/export post-pass rather than before further solid booleans.

- **Example:** [BooleanAttributeTransferExample.cs](../examples/BooleanAttributeTransferExample.cs): a difference with group offsets and provenance, then `MeshAttributeTransfer.Transfer` with seam splitting. The overloads with `out int refusedCorners` (`Transfer`, `ApplyCornerAttributes`) report the corners that `DMesh3.SetTriangle` refused to move to their split vertex (such a corner keeps the original vertex and so the attributes of the first cluster); it is 0 on a valid manifold mesh.

---

## Exact Multi-Material Partition (`ExactMeshPartition`)

- **Namespace & class:** `g3.ExactMeshPartition` (with `g3.PartitionMaterialRule`, `g3.PartitionStatus`, `g3.MaterialVolumeInterval`, `g3.MaterialInterface`, `g3.SharedThreeWitness`)
- **Input / mutability:** Read-only `IReadOnlyList<DMesh3>` of closed solid meshes; outputs a conformal shared-vertex non-manifold complex (`Complex` as `NTMesh3`), per-triangle `InterfaceMaterials` (`(BackMaterial, FrontMaterial)` with `BackMaterial > FrontMaterial >= 0`), certified outward-rounded exact unrounded per-material volume intervals (`ExactMaterialVolumes`), and closed 2-manifold per-material `DMesh3` extractions via `ExtractMaterial(int materialId)`.
- **Example:** [ExactMeshPartitionExample.cs](../examples/ExactMeshPartitionExample.cs)
- **Design & proof note:** [EXACT_MESH_PARTITION.md](../internal/design/EXACT_MESH_PARTITION.md), [EXACT_PARTITION_COUPLED_ROUNDING.md](../internal/design/EXACT_PARTITION_COUPLED_ROUNDING.md)

`ExactMeshPartition` evaluates all $N$ closed inputs in a **single** `ExactMeshArrangement` and classifies every 3D cell once using patch-level cell-graph DFS, avoiding the non-conformal gaps and intermediate rounding drift of chained pairwise booleans.

- **Material rules (`Rule`):**
  - `LowestIndexWins` *(default)*: smallest 1-based input index with `w[i] > 0` (`0` = void when all `w[i] <= 0`).
  - `HighestIndexWins`: largest 1-based input index with `w[i] > 0`.
  - `ExactOccupancyMask`: assigns deterministic lexicographic IDs `1..K` to every distinct non-empty boolean occupancy tuple `(w[0] > 0, ..., w[N-1] > 0)`, recorded in `OccupancyMaskOfMaterial`.
  - `Custom`: evaluates caller-supplied `Func<int[], int> MaterialOf` (validated upfront to return `0` on the all-zero winding vector and `>= 0` on every cell).
- **Sheet-Decomposed Coupled Rounding (Policy R2), exact orientation audit & thin-cell absorption:**
  - Each distinct `(BackMaterial, FrontMaterial)` interface sheet is simplified independently (`ExactPlanarSimplify`, preserving all junction curves and optional `TrackFaceProvenance`), rounded per `(sheet, component)` with junction/seam vertices pinned (`MeshRoundingRepair` with `FixedHard = true`, `SharedPositionsTouch = true`, relative drift aligned to that connected component's `compDiag`), audited globally with `TriangleBoxTree` + `ExactTriangleIntersection` **plus an exact post-rounding orientation audit** (`ExactPredicates.VolumeSign` + `ExactRayTriangle` nesting parity per material shell so inverted or zero-volume rounded cells are never reported clean), and repaired at multi-sheet junctions via coupled 26-direction power-of-two seam-vertex moves and coupled short-edge collapses (enforcing the per-component hard cap `max(RoundingMaxDisplacement * compDiag, 256 * ulp(compMaxAbs))` via exact intervals so unrelated disjoint components never alter each other's rounded vertices).
  - **Supported coordinate range (`SafeRounding = true`):** Stage 1 (`MeshRoundingRepair`) supports coordinates in `[2^-200, 2^200]`. Outside this range Stage 1 does not run, `RoundingClean` is set to `false`, and `StrictRounding = true` refuses with `PartitionStatus.RoundingNotClean`. When `SafeRounding = false`, Stage 1 and its range gate are skipped while the exact global and orientation audits still run on the raw rounded vertices.
  - **Diagnostics & counted Policy R2 work cap:** `PhaseMilliseconds` reports rounding phase wall times (`stage1`, `audit`, `policy_r2`, `absorption`, and `coupled_escalation` and `tiny_spots` when they run) alongside the arrangement and classification phases; `Counts` reports `partition_r2_candidates` and `partition_r2_work_cap_hits`. Set `MaxRoundingCandidatesPerVertex > 0` for an optional deterministic counted cap on Policy R2 candidate evaluations per defect vertex per pass (`0` = unlimited, default).
  - When rounding collapses a sub-resolution cell so two distinct sheets share the exact same 3 vertices (`shared = 3`), inverts a thin rounded shell, or (with `SafeRounding = true`) leaves degenerate/crossing triangles on a bounding sheet, `AbsorbThinCells = true` *(default)* absorbs that bounded positive-volume cell into a deterministic adjacent material **only** when its certified exact unrounded thickness (`2 * |V_exact| / A_exact`, with `V_exact` summed in exact `BigInteger` rationals) is `<= 4 * ulp(cellMaxAbs)`.
  - Absorption records each absorbed cell ID in `AbsorbedCells`, recomputes `ExactMaterialVolumes`, and re-runs rounding. Because every `<= 4 * ulp(cellMaxAbs)` cell follows the sub-resolution rule, absorption can remove an entire thin input material (even leaving an empty partition if all materials are absorbed into void) or fill a thin enclosed cavity. Real layers thicker than `4 * ulp(cellMaxAbs)` are never silently absorbed; `SafeRounding = false` skips degenerate/crossing defect-sheet absorption; unresolvable `shared = 3` faces are reported with 3D coordinates and sheet keys in `SharedThreeWitnesses`.
  - **Cavities that `ExtractMaterial` cannot give cleanly (#2203):** the orientation audit also treats a correctly nested cavity shell as a defect when `NotCleanReason`'s own nesting test cannot see it nested (a void thinner than the ulp of its coordinates, reported as "inside-out components"). The material filling it is a candidate for thin-cell absorption; otherwise `RoundingClean` is false (`RoundingNotClean` under `StrictRounding`).
    - A cavity that touches its encloser at a vertex is valid exact output, like a pinch (#2205): with `AbsorbThinCells` a thin one is absorbed when the result is otherwise clean (if the rounding after that is not clean, the clean result from before is returned); otherwise it stays and `RoundingClean` is unchanged.
    - Known gap: the nesting test runs in floating point, so a cavity whose samples all lie within the rounding of its encloser's surface may not be seen nested, and is not caught.
    - A material that touches itself along an edge is tested on a copy separated there, as `ExtractMaterial` gives it.
  - **Pinches that the rounding makes (#2205):** a pinch is a vertex where a material's triangles form more than one fan (two of its cells, or one cell with itself, meeting at a vertex or along an edge). The pinch is exact when one vertex of the exact complex (the vertex itself, or one the rounding merged into it) gives each rounded fan its own exact fan: the rounded fan has a vertex id that only that exact fan has there (ids mapped to the survivors of merges), and none that only another one has, or it has the same vertices as an exact fan (cells that meet along several edges there). In the last step below, a fan with a vertex that lies on one cell alone also comes from that cell's only fan there. Otherwise the rounding or its repair made the contact, a defect like the voids of #2203.
    - The materials at that vertex are candidates for thin-cell absorption, and the coupled escalation can remove the pinch; otherwise `RoundingClean` is false (`RoundingNotClean` under `StrictRounding`), and `Counts["partition_rounding_pinches"]` gives the number of such vertices.
    - The exact complex is paired at non-manifold edges by the radial order of its exact points. With `SafeRounding = false` the complex is the exact one, so there is nothing to compare. Fans from two exact vertices that the rounding merged count as a contact the rounding made.
  - **Complex-aware coupled escalation (`EnableCoupledEscalation = true`, default):** Runs only when the baseline Policy R2 pass (plus optional thin-cell absorption) is not `RoundingClean` and `SafeRounding = true`, using complex-aware edge collapses, 1-vertex/2-vertex discrete moves, swept-tetrahedron anti-tunneling, and exact shell-volume/nesting certification. Baseline outputs are replaced only with a certified clean result; set `EnableCoupledEscalation = false` to disable escalation (and the last step below) and recover the baseline-only output bit-for-bit.
  - **Last step for flat layers and tiny places:** runs if the escalation did not give a clean result either. Faces of different inputs in one plane (two rotated boxes that touch) leave layers thinner than the last digit, which the rounding makes flat or cuts off, and places where many walls meet within the displacement bound.
    - A flat part that the rounding parted from its material goes to a neighbour, if it is at most 4 ulp thick on average at the exact places of its vertices. No vertex moves for it.
    - A tiny place is drawn together into one of its vertices. Both stay within the displacement bound of every vertex.
    - If that does not make the result clean, more steps are tried from the start: edges of walls that cross are flipped, a side is led through a corner that lies on it, a contact that the rounding made is taken apart, and a cell that was turned over goes back. A wall moves by the displacement bound at most.
    - These steps also run for a clean result in which a material touches itself along a side that the exact partition does not have: a slit thinner than the last digit that the rounding closed. If they do not open it, the result stays clean with this contact. That happens where faces of two solids lie in one plane. A result of the coupled escalation is not checked for such a side.
    - A cell that only stays in the way because it is thinner than 4 ulp goes to `AbsorbThinCells` and its list (`AbsorbedCells`), and the rounding runs once more.
    - A result is taken only if every cell and every hollow of the exact partition is still there, as a cell of its own with at least half of its wall area (a cell that goes as a whole is for `AbsorbThinCells` and its list). Less than a quarter of a cell's walls may go to another cell. A layer thinner than the displacement bound can still lose a part or change its volume, as in the rounding before; `ExactMaterialVolumes` has the exact volumes.
    - The search for tiny places is limited by the number of triangle pairs it compares, so a place with hundreds of defects and no cure stays marked. The audits between the rounds are not limited; they take about as long as those of the rounding before. Cancellation is read between them; the status is then `Cancelled`, also where the rounding before was clean.
    - Only a result that passes all audits is taken; every other result stays as it is, bit for bit. `Counts["partition_spot_steps"]` and `Counts["partition_filled_pieces"]` say how often it acted, `PhaseMilliseconds["tiny_spots"]` how long it took.
- **Status contract & `StrictRounding` warning:**
  - **Warning:** `StrictRounding` defaults to `false` (matching `ExactMeshBoolean`). In non-strict mode, `Compute()` can return `true` (`PartitionStatus.Success`) with `RoundingClean == false` when degeneracies, crossings, inverted shells, out-of-range coordinates, or unabsorbed `shared = 3` faces remain. Callers requiring certified clean output should either set `StrictRounding = true` or check `RoundingClean`.
  - Status values: `NotComputed` (initial), `Success`, `InvalidInput` (null/empty `Inputs`, null mesh, non-finite vertex, invalid `Rule` / `MaxPieces` / `RoundingMaxDisplacement`, missing or invalid `MaterialOf` / `MaterialOf(zeros) != 0` / negative return), `OpenInput` (any input mesh is not closed), `InconsistentOrientation` (`OrientationModes.Refuse` flipped triangles or `ByNesting` negative-volume non-embedded component), `SelfIntersectingInconsistent` (`ByNesting` self-intersecting inconsistent shells), `BudgetExceeded` (`MaxPieces > 0` exceeded), `RoundingNotClean` (`StrictRounding = true` with remaining rounding defects, inverted shells, or out-of-range coordinates; `Complex = null`, `SharedThreeWitnesses` populated), `Cancelled` (`Cancellation` requested).
- **How often it works on real models:** in random scenes of 2 to 24 closed solids (files of up to 100,000 triangles) that no rule was tuned on (2026-12-28), the result is clean and right in 97 % of 438 scenes from Thingi10K, 92 % of 272 from web models (Objaverse, CC BY and CC0) and 94 % of 81 from parts of the FreeCAD library (CC BY 3.0). The others were reported as not clean, ran out of time, or hit a fault of the test program; none was wrong and reported as clean. The class stays experimental until more of the hard inputs come out clean.
  - The hardest inputs are files of many parts that nearly coincide: with 24 such parts from web models, about half of the results are clean. Inputs that do not cross themselves do better than ones that do.
  - In a quarter of the scenes, inputs that were meant to meet do not. Without those scenes the rate for web models is about 89 %.
  - Half of the results took less than 0.7 s, and one in ten more than 2 to 5 s, depending on the source. Where the rounding has much to repair it can take minutes, so set `Cancellation` for models that you do not know.
  - The scenes and the judge are in [benchmarks/PartitionRealData](../../benchmarks/PartitionRealData/README.md).
- **Inputs that are partly inside out (`InsideOutVolumes`):** a region that an input goes round the wrong way (winding number below 0) counts as outside of that input, so a part that is inside out is not in the result, nor is a hollow where it sticks out of its solid (with `Rule = Custom`, `MaterialOf` gets the negative number and can give it a material). `Status` is `Success` all the same. `InsideOutVolumes` names these inputs (index in `Inputs`) with the exact volume of such regions, summed where the winding number is below 0, once each. It is empty if there are none; a hollow inside its solid is none.
  - Compare the volume with that of the input: files that cross themselves often have small folds of this kind, a part stored inside out has its whole volume there. Where such a part overlaps one of the same input that is the right way round, the two cancel out: the overlap is missing in the result and does not count here, for it cannot be told from a hollow.
  - To turn such parts, set `Orientation = ByNesting` (for inputs whose parts neither cross nor touch at a face; a part inside another one then counts as a hollow, whichever way it faced, and nothing is named), or repair the input before (`MeshRobustRepair`, [Repair and Wrapping](repair-and-wrapping.md)).
- **Conformal extraction (`ExtractMaterial(int materialId)`):** Copies bit-identical coordinates from `Complex`, reversing triangles where `FrontMaterial == materialId`, and deterministically splits any same-material non-manifold self-contact edges (via exact `Orient3d` radial pairing and midpoint splitting when both ends reconnect) and pinch vertices so every extracted material is closed and 2-manifold.
  - Two cells of one material that touch at a vertex or an edge (a pinch), and a cavity that touches its encloser at a vertex or along an edge, stay touching: the extracted mesh has vertices of equal position there, which `NotCleanReason` reports as "self-intersections" although every component alone is clean. Both are valid output when the exact partition has them (#2205); a caller that needs a manifold mesh separates the contact, for example with the self-contact separation of `SolidBooleanPipeline`. A pinch at a vertex that the rounding made is never returned with `RoundingClean` (above); one along a side only can be (#4397).
- **Walls between materials:** `Interfaces()` lists every pair of materials with a common wall once, with its area and number of triangles; `Other == 0` is the outside. The areas are those of the rounded `Complex`. `NeighborsOf(id)` gives the materials next to one (contact only along an edge or at a corner does not count), and for 0 those next to the outside.
  - `ExtractInterface(a, b)` gives the wall as a mesh with normals from `a` to `b`, with the triangles of `Complex`. It is open where the wall ends at a third material. Where the wall touches itself along an edge it is separated, if necessary by splitting its triangles at the middle of that edge.
- **Saving all materials in one file:** `new MaterialComplex(p.Complex, p.InterfaceMaterials)` holds the walls with the materials on both sides, and `MaterialComplexIO` writes it to a PLY file and reads it back ([File Formats](file-formats.md#several-materials-in-one-file-materialcomplexio)). `MaterialComplex` answers `ExtractMaterial`, `ExtractInterface`, `Interfaces` and `NeighborsOf` as the partition does.

---

## Breaking a solid into pieces (`SolidFracture`)

- **What it does:** breaks a closed solid into one piece per seed: the part of the solid nearer to that seed than to any other (its Voronoi cell). A cell that cuts the solid in several parts gives several pieces.
- **Fit:** pieces do not overlap and leave no gap. Two neighbouring pieces have the same triangles, reversed, on their common surface, bit for bit. Coordinates are rounded to `double` by `ExactMeshPartition`, which moves a vertex by at most its `RoundingMaxDisplacement` (`1e-5` of the diagonal).
- **Seeds:** any points you give, up to `1e6` diagonals from the centre of the solid. `SolidFracture.RandomSeeds` spreads them evenly, `SolidFracture.ImpactSeeds` puts many near a point, so the pieces are small where the solid was hit. Both give the same seeds on every platform.
- **Small pieces:** a piece below `MinPieceFraction` (default `0.01`) of the mean piece volume is joined with its largest neighbour. `0` keeps every piece.
- **Rough break faces:** `Roughness` (default `0`, flat) makes the new surfaces uneven, like broken stone. `RoughnessSize` sets the size of the bumps and `RoughnessSeed` picks them. Both pieces at a face still have the same triangles, and the surface of the solid and the borders of its triangle groups stay where they were. The outline of a break gets jagged where the surface is flat. Thin parts stay flatter, and so do places where rough faces would cross. Half the bump size gives about four times the triangles and takes about as much longer, so keep `RoughnessSize` near `0.2`.
- **Materials:** the new surfaces get the triangle group `InteriorGroupID`; the solid's surface keeps its groups. `Contacts` lists the pieces that share a surface, with its area.
- **Refusals:** an open solid gives `OpenInput`; a repeated or non-finite seed gives `InvalidInput`; a solid with an inside-out part gives `InvalidInput`.
- **Retry:** if the pieces would not be clean, eg where a cut only touches a cavity, `Compute()` tries again with every seed moved by up to `1e-7` of the diagonal per axis and sets `SeedsMoved`. Seeds close to each other for their distance from the solid move less, and all cells are shifted together instead, so no cut lands in another place. If that does not help either, the status is `PartitionFailed` and there are no pieces.
- **Seeds on a circle:** the cells then meet on one line. Where cell corners lie on cell edges they are joined before the split, so such seeds are used as given. Seeds only close to a circle can be moved as above, and some give `PartitionFailed`.
- **Example:** [SolidFractureExample.cs](../examples/SolidFractureExample.cs); design: [SOLID_FRACTURE.md](../internal/design/SOLID_FRACTURE.md).

## Tolerance-Band / Interval-Solid Booleans (`ToleranceBandBoolean`)

- **Namespace & classes:** `g3.ToleranceBandBoolean`, `g3.ToleranceSolid`, `g3.ToleranceBooleanExpr`, `g3.ToleranceEvaluationMode`, `g3.ToleranceBandStatus`
- **Example:** [ToleranceBandBooleanExample.cs](../examples/ToleranceBandBooleanExample.cs)
- **Design & benchmarks:** [TOLERANCE_BAND_BOOLEAN.md](../internal/design/TOLERANCE_BAND_BOOLEAN.md)
- **What it does:** Evaluates an arbitrary boolean expression over $N$ interval solids $[S_i^-, S_i^+]$ ($S_i^- \subseteq S_i^+$, caller-supplied envelopes, exact datums, or padded `MeshMiteredOffset` surface-profile envelopes via `ToleranceSolid.FromNominal` / `TryBuildMiteredEnvelopes`, padded by the exact dyadic factor $9/8 = 1.125$ so two $0.05\,d_{\text{pad}}$ safe-rounding passes consume at most $0.1125\,\tau$, leaving $0.0125\,\tau$ empirical headroom for plane-intersection error) in a single `ExactMeshPartition`. Exact set containment ($C \subseteq F(S) \subseteq P$) and outward-rounded volume enclosures (`CertainVolume`, `UncertainVolume`, `PossibleVolume`, `VolumeInterval`) hold for the **exact unrounded arrangement cells**; the extracted meshes (`CertainMesh`, `UncertainBandMesh`, `PossibleMesh`) are rounded to `double` within `MaxRoundingBound` (bounded by `RoundingMaxDisplacement`, default `1e-5 * diag`) and are guaranteed closed and 2-manifold when `RoundingClean == true` (with default `StrictRounding = false`, `Status` can be `Success` even when `RoundingClean == false`).
- **Evaluation modes & work bounds:** AST traversal (`EvalConcrete`, `EvalKleene`, reference collection, and walk-size validation) is strictly iterative (stack-overflow free on deep chains up to the `1,000,000`-node walk-size limit, beyond which `Compute` returns `InvalidInput`). Default `Supervaluation` memoizes by the 3-valued cell state vector, short-circuits whenever Kleene $K_3$ is already definite, probes extreme assignments first, and enforces per-cell (`MaxSupervaluationUncertainInputs`, default `10`, range `[0, 20]`), supervaluation evaluation-count (`MaxSupervaluationEvaluations`, default `1,000,000`; `0` removes only the evaluation-count cap), and finite total AST node-visit (`MaxTotalExpressionNodeVisits`, default `50,000,000`, must be `>= 1`; half is reserved for supervaluation before Kleene fallback) budgets. Plain unions of $N$ disjoint toleranced solids cost roughly $8N^2$ visits, so the default `50,000,000` refuses unions above roughly `2,500` toleranced inputs; raise `MaxTotalExpressionNodeVisits` when larger unions are needed. Reaching the supervaluation cap falls back soundly to `Kleene3`—which can widen the uncertainty band (for example, an always-false expression such as `x XOR x` widens to its Kleene envelope instead of zero volume) while keeping $C \subseteq F(S) \subseteq P$—and reaching `MaxTotalExpressionNodeVisits` during definite or Kleene evaluation aborts cleanly with `BudgetExceeded`. Each `Custom` predicate call receives a defensive copy of all input states, so both the copy cost and the predicate's own runtime scale with the input count and are the caller's responsibility.
- **Scope & limits:** Exact for independent surface-profile tolerances ($\pm\tau$ normal to the boundary; `SafeRounding = true` required for verified `FromNominal` ±τ distance bounds). For rigid-body $L_\infty$ per-axis shifts $|\delta_x|, |\delta_y|, |\delta_z| \le \tau$ on oblique/curved surfaces, inflate envelopes by $\sqrt{3}\,\tau$ in 3D ($\sqrt{2}\,\tau$ in 2D); volume uncertainty is conservatively overestimated for pure rigid shifts. `AbsorbThinCells` defaults to `false` so sub-4-ulp absorption never relaxes containment or volume bounds. Inside-out closed inputs are refused with `InconsistentOrientation` under default `Orientation = Refuse`, and envelope violations ($S_i^- \not\subseteq S_i^+$) fail with `EnvelopeViolation` when `VerifyEnvelopeContainment = true` (or classify violating cells conservatively as `Uncertain` when `false`).

---

## Exact 3D Minkowski Sum (`ExactMeshMinkowskiSum`)

- **Namespace & class:** `g3.ExactMeshMinkowskiSum` (`ExactMeshMinkowskiSum.MinkowskiStatus`, `ExactMeshMinkowskiSum.ExecutionPaths`, `ExactMeshMinkowskiSum.UnionModes`)
- **Purpose:** Computes exact 3D Minkowski sums $A \oplus B$ for closed, outward-oriented polyhedra on a shared power-of-two exact integer grid, using `ConvexHull3.ComputeExactGrid` for convex operands and one convex hull per convex piece of the boundary plus `ExactMeshBoolean` for general-closed ⊕ convex pairs (swapped automatically by commutativity).
- **Volumes & guarantees:** Exposes pre-rounding exact rational volume (`ExactVolume`, `ExactVolumeNumerator`/`ExactVolumeDenominator`) separately from post-rounding mesh volume (`RoundedVolume`, `RoundedVolumeNumerator`/`RoundedVolumeDenominator`), plus `HasSingleExactVolume`, `MaxRoundingDrift`, and `SafeRounding`/`StrictRounding`. Refuses neither-convex inputs with `NonConvexOperands` and exceeded budgets with `BudgetExceeded`.
- **Cost of the exact fraction:** the fraction is reduced when it is first read, and for a large sum of turned operands that takes longer than the sum (half a minute for 74,000 triangles). `ExactVolume` is ready at once, correctly rounded as before.
- **Parts that are inside out:** a closed part that faces inward beside others is turned on a copy (`TurnInsideOutParts`, default `true`; `TurnedInputA` and `TurnedInputB` count the parts). The walls of hollow spaces stay. An operand that is inside out as a whole is refused with `InconsistentOrientation`. So is a sum with a hollow in such a part that could not be turned, because it is not clear what it is; where the part is smaller than the tool the sum fills it, and is returned. Walls of hollow spaces that overlap or lie in each other are swept too, so the sum has thin walls there.
- **Work & time limits:** Path 2b runtime is driven by cumulative union arrangement work, not patch count (`MaxPatchHulls`). Default `MaxArrangementPieces = 4000000` is a deterministic **work budget** across all union calls except a repeated last one (`0` = unlimited), **not** a 20 s wall-clock time bound (a sum just below the limits takes up to about 30 s on 4 cores and over 2 GB of memory). Pass `Cancellation` (`CancellationToken`) for strict wall-clock limits.
- **Clean means that the sum does not touch itself:** Rounding can bring two corners of the surface to one position. The union alone would accept that (`ExactMeshBoolean.RoundingClean`); the sum moves the corners apart within `RoundingMaxDisplacement` (`Counts["contacts_separated"] == 1`), or `RoundingClean` is false. A place where the exact sum touches itself is treated the same way.
- **Strict rounding:** `StrictRounding` judges the sum, not the unions on the way to it. If one of those lost a part that is not a sliver, the sum is not clean.
- **Rounding defects:** If the rounded result is not clean, the sum is computed once more from smaller pieces with its own work budget, and that result is returned if it is clean (`Counts["single_patch_retry"] == 1`). Such a case takes at least twice as long; `SafeRounding = false` turns it off.
- **Example:** [MinkowskiSumExample.cs](../examples/MinkowskiSumExample.cs)
- **Further reading:** [EXACT_MINKOWSKI_SUM.md](../internal/design/EXACT_MINKOWSKI_SUM.md)

---

## Exact Surface Imprinting (`ExactMeshImprint`)

- **Namespace & class:** `g3.ExactMeshImprint`
- **Input / mutability:** Read-only target and cutter; writes split target into `Result` while preserving target vertex IDs, orientation, and topology.
- **Guarantees & limits:** Computes exact intersection curves (including contact and coplanar overlaps) without classifying or deleting triangles. Rounds new vertices with `SafeRounding` (target vertices fixed, curve edges locked, verified by `RoundingClean`). Handles open targets and cutters; does not repair pre-existing self-intersections in the target.
- **Example:** [SolidBooleanPipelineExample.cs](../examples/SolidBooleanPipelineExample.cs)
- **Further reading:** [EXACT_IMPRINT.md](../internal/design/EXACT_IMPRINT.md)

Key outputs: `Result`, `SourceTriangle` (maps output triangles back to input target triangles), and `CurveEdges` (with optional `LabelCurves` numbering each curve).

A degenerate triangle of the target that is in `Result` as it was is not counted against the rounding: `RoundingClean` stays true and `StrictRounding` accepts the result, with `Counts["rounding_given_degenerate"]` such triangles (`Rounding.IsClean` still counts them). Where the cut leaves a crack at such a triangle (`HasCracks`), nothing is excused. Without a cutter, or with a target that has no triangles, nothing is rounded: `RoundingClean` is false, and `ResultExactVertices` and `Counts["target_self_intersections"]` are filled as asked.

---

## `MeshWindingNumberBoolean`: nested shells and empty results

**`MeshWindingNumberBoolean` and the nesting of closed shells:** each input is read as its oriented copy (`WindingContouring.OrientedCopy`), which follows the nonzero winding number of the shells as given: an outward shell inside another (an insert in a housing) merges into the union, an inward shell inside an outward one is a cavity. `ComponentsFlippedByNestingA` / `ComponentsFlippedByNestingB` count the shells that the parity reading treats differently, per input (0 for an input without one, and for a real cavity). If `MinVolumeIoU` (default 0.99, 0 or less: no refusal) is above 0 and the parity reading and the union of an input differ in volume by more than half of the union (a `MinVolumeIoU` below 0.5 stands) and an outward shell lies inside an outward one, `Compute()` is false with `ResultReason` `NestingAmbiguous` (an inward shell inside an inward one of the same orientation merges and is never refused); below that it only sets the counts. The judgement is per input, not per result, and one ambiguous input refuses the whole operation. An input the operation does not read is not checked; an input without a nested shell is unchanged bit for bit.

**Empty results of `MeshWindingNumberBoolean`:** `Compute()` is true with an empty `Result` when the operation is empty (the Intersection of disjoint solids) and also when the grid is too coarse for the result (a thin overlap, a thin input: features below `CellSize` are lost); the two cannot be told apart, so a caller that expects a non-empty result checks `Result.TriangleCount` and retries with a smaller `CellSize`. `MeshWindingNumberSolidify` differs: a closed input with a volume and an empty result is false with `ResultReason` `EmptyResult`.

---

## First Call in a Process (Warm-Up)

The first exact boolean in a process pays for the JIT compilation of the boolean code: about 0.4 to 0.6 s for two boxes, against 1.6 ms for the second call (net10.0, #2701). The cost is the size of the code, not of the input. For an interactive application, run the boolean once at start-up, on a loading screen or a background thread.

- `ExactMeshBooleanExample.WarmUp()` in `docs/examples/` is the recipe: every operation, with and without face provenance, on two boxes and two small spheres, with `SafeRounding` on. It takes about 0.6 s once.
- The first real edit of a 588-triangle pair then takes 19 ms instead of 485 to 585 ms. Boxes alone leave about 100 ms for it, because axis-aligned inputs do not reach the code paths of general ones.
- The warm-up result is a normal boolean result; the library keeps no state between calls.

Runtime settings do not replace it. Measured on the same first call (median of 3 processes, 12-triangle boxes):

- `DOTNET_TieredPGO=0` changes nothing.
- `DOTNET_TieredCompilation=0` and `DOTNET_TC_QuickJitForLoops=0` make it 17 to 20 % slower.
- Publishing the library ReadyToRun saves about 8 %: the hot loops are compiled fully optimized at their first call, which ReadyToRun code does not replace.

---

## Host GC Tuning for Very Large Booleans

Large exact booleans allocate heavily during classification. Workstation GC (the default for console/desktop .NET apps) can spend a substantial share of wall time in GC pauses on very large inputs. Applications running large booleans can enable Server GC in their host configuration (this is a host setting, not a library setting):

- Project file: `<ServerGarbageCollection>true</ServerGarbageCollection>`
- `runtimeconfig.json`: `"System.GC.Server": true`
- Environment variable: `DOTNET_gcServer=1`

Measured on a dense multi-body union (#2189: 96 overlapping balls, about 423 MB allocated per run, 4 cores, median of 7 runs):

- The default GC pause stays at about 150 ms per run whatever the thread count, so its share of the wall time grows as the rest gets faster: 9 % at 1 thread, 15 % at 2, 20 % at 4.
- Server GC cuts the pause to about 40 ms and the wall time by 9 % at 2 threads and 17 % at 4 threads (791 to 655 ms). At 1 thread it has no effect.
- A larger gen0 budget (`DOTNET_GCgen0size`) gives no gain.
- The result is bit-identical under every GC setting and thread count.

So callers that run large booleans on several threads gain most from Server GC. Note that Server GC increases peak memory usage and can be slightly slower on small inputs. See [EXTREME_RUNTIME_BOOLEANS.md][o8] for measured trade-offs.

<!-- Removed documents, at an earlier commit -->
[o1]: https://github.com/HarmenGrosseDeters/geometry3Sharp/blob/f30fc4b172493fbbe0a9ee4e6cbbd556a96aa0eb/docs/research/NARY_UNION_DENSE_2026-11.md

[o2]: https://github.com/HarmenGrosseDeters/geometry3Sharp/blob/f30fc4b172493fbbe0a9ee4e6cbbd556a96aa0eb/docs/research/OPEN_CUTTING_SURFACE_2026-11.md

[o3]: https://github.com/HarmenGrosseDeters/geometry3Sharp/blob/f30fc4b172493fbbe0a9ee4e6cbbd556a96aa0eb/docs/research/BOOLEAN_INPUT_ORDER_2026-11.md

[o4]: https://github.com/HarmenGrosseDeters/geometry3Sharp/blob/f30fc4b172493fbbe0a9ee4e6cbbd556a96aa0eb/docs/research/EXACT_BOOLEAN_GRADIENTS_2026-11.md

[o5]: https://github.com/HarmenGrosseDeters/geometry3Sharp/blob/f30fc4b172493fbbe0a9ee4e6cbbd556a96aa0eb/docs/research/BOOLEAN_CERTIFIED_MODE_2026-11.md

[o6]: https://github.com/HarmenGrosseDeters/geometry3Sharp/blob/f30fc4b172493fbbe0a9ee4e6cbbd556a96aa0eb/docs/design/EXACT_BOOLEAN_40_DESIGN.md

[o7]: https://github.com/HarmenGrosseDeters/geometry3Sharp/blob/f30fc4b172493fbbe0a9ee4e6cbbd556a96aa0eb/docs/research/ROUNDING_THIN_VOLUME_2026-11.md

[o8]: https://github.com/HarmenGrosseDeters/geometry3Sharp/blob/f30fc4b172493fbbe0a9ee4e6cbbd556a96aa0eb/docs/perf/EXTREME_RUNTIME_BOOLEANS.md
