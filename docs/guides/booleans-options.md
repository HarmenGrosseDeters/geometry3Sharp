# Booleans: inputs, rounding and limits

Reference for `ExactMeshBoolean` and `ExactMesh`: what the inputs may be, what rounding does, and how to check a result.

[Back to the boolean tasks](booleans-and-imprint.md).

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

Two ways to unite many closed bodies: all of them in one `ExactMeshBoolean` (one arrangement), or a balanced binary tree of pairwise unions ([UnionTreeExample](../examples/UnionTreeExample.cs)).

The tree must be built from eager calls, `new ExactMeshBoolean(a, b, Union)` and `Compute()` per pair, as the example does: the lazy `ExactMesh.Union` composition (see the table above) is evaluated as one n-ary arrangement again and gives no tree.

In `SolidBooleanPipeline`, set `BatchUnion = BatchUnionModes.Auto` to apply this decision automatically via the `Sphere ∧ PCA-OBB` overlap-degree predictor (`N >= 24 && meanDegree >= 11.0`, Morton-ordered batches of 16 + balanced merge tree; see [Key Options](booleans-pipeline.md#key-options) and [SolidBooleanBatchUnion](../../benchmarks/SolidBooleanBatchUnion/README.md)).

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

- **Solids stored with both sides (`ReadOneSide`, default `true`):** files made for renderers can store every triangle of a solid once for each side. The two cancel in the winding number, so the solid would be missing. The boolean uses a copy with the side that faces out and names the input in `DoubledInputs`; look at the result if `UnclearSides` is set there. Set `ReadOneSide = false` for meshes in which opposite triangles have to cancel. Sheets are used as given. Rules: [Solids Stored With Both Sides](booleans-pipeline.md#solids-stored-with-both-sides-doubledpartsmode).
- **Inconsistent orientation (`Orientation`):** Closed inputs with flipped triangles are refused by default (`Orientation = Refuse`, `Status = InconsistentOrientation`) because inside vs. outside is ambiguous. Set `Orientation = AreaMajority` to reorient each component by its larger area part (`ReorientedTriangles`). `ExactMeshBoolean.Resolve(mesh)` always reorients as a repair operation.
- **Orientation by nesting (`Orientation = ByNesting`):** an input that is closed modulo 2 and embedded is oriented by the parity of the crossings of one exact ray per component (the solid is the odd-depth region: nested shells and consistently inside-out inputs come out right). An input that self-intersects and is inconsistently oriented is refused with `SelfIntersectingInconsistent`; in such a mesh a consistently oriented component that encloses a negative volume is refused with `InconsistentOrientation`.
- **Models stored inside out (`RefuseInsideOutInputs`, default `true`):** a closed part whose triangles all face inward encloses nothing, so the result would lack it. Where that changes the result, `ExactMeshBoolean` fails with `Status = InsideOutInput`, and `Error` names the input. Turn the part (`DMesh3.ReverseOrientation` for a whole mesh) or use `SolidBooleanPipeline`, which repairs such inputs. `RefuseInsideOutInputs = false` takes the inputs as given. The question costs no measurable time (0.2 percent over 2,000 real models), and up to 3 percent for a model that crosses itself strongly and has a hollow.
  - **Not refused:** the wall of a hollow (also of a pocket that opens to the outside), a part that has no effect on the result (eg outside the other solid of an `Intersection`), a surface that crosses itself but encloses a positive volume, a part thinner than `RoundingMaxDisplacement` beside larger solids of its input, one thinner than its coordinates resolve, and a crumb that hangs on the surface by an edge, below a millionth of the volume and a 256th of the length of its input.
  - **Not asked:** open inputs (`AllowOpenMeshes`), a `WindingPredicate` (also `AtLeast`), and `ExactMeshBoolean.Resolve`. An `ExactMesh` expression of one kind of operation is asked; one that mixes operations runs with a `WindingPredicate` and is not. A turned part that lies for the most part in another part of its input counts as a hollow. One stored as loose triangles that has a whole face in common with a right part of its input is not noticed. Where turned parts, right parts or hollows of one input overlap each other, the answer can be wrong: a loss can go unnoticed, or a right result be refused.
- **Counting them (`CountInsideOutCells`):** `InsideOutCells` counts the closed components that are inside-out (the solid is empty or reversed) when `CountInsideOutCells` is set (off by default and then free; on, up to about 10 percent on 800k-triangle inputs, within noise below 200k). `SolidBooleanPipeline` sets it and refuses such an input by default (`InsideOutInput`, `AllowInsideOutInputs`). It asks one triangle per component, and a thin one (height below a tenth of its longest edge) only if all are thin, because rounding can turn it over. One exception: thin inside-out components are dropped, see [below](#thin-inside-out-components-droppedinsideoutcomponents).

  `Orientation = ByNesting` derives the enclosed solid only for an embedded input: a closed input that self-intersects keeps its given orientation, and the refusal then names its self-intersections instead of recommending `ByNesting`, and in every mode names an input that is a closed copy made by the input repair (`Report.RepairedInputs`). `MeshAutoRepair` closes an open, non-planar sheet with a fill of its boundary loop that the sheet crosses, so the copy self-intersects (and can be inside-out in part): the pipeline checks every `MeshAutoRepair` copy exactly and refuses one that self-intersects where the input did not (`OpenInput`; an open cutting surface is not a solid).
- **Open inputs (`AllowOpenMeshes`):** Off by default: an open input without the role `Sheet` fails with `Status = OpenInput`, and the error names the inputs. Set `AllowOpenMeshes = true` to state the generalized winding number rule.

  Open inputs are then classified by generalized winding number (`> 0.5`; `ExactWinding[i]` is `false`), using the exact Antipodal Method below 20,000 boundary segments (hierarchical above 1,000 segments) and fast winding numbers above that cap.

  On the Antipodal path a piece whose value is undecided is never read as outside: it is evaluated again with a wider error bound that is taken only where it decides the threshold, and a piece that nothing decides (a rim piece whose centroid lies within the rounding distance of a boundary edge, where the winding number takes every value between its two sides) gets the fast winding number, counted in `Counts["antipodal_unresolved"]` and `Counts["antipodal_fast_winding"]`.

  That value has no error bound, as on the fast-winding route, and it is a sum of `Math.Atan2` terms (through `MathUtil.TriSolidAngle`), each of which can differ by 1 ulp between runtimes, so a value near 1/2 can be classified differently on another runtime; on one runtime it is the same in every run, serial or parallel.

  Which pieces reach that branch depends on the rays (the `Seed`) and on the evaluation levers (per patch, traced), as for every value near a tie. Where an open boundary meets other sheets along an edge with conflicting orientations, pieces are left unjoined (`ConflictEdges`, always `0` for closed inputs).

### Thin Inside-Out Components (`DroppedInsideOutComponents`)

`SolidBooleanPipeline` drops a thin inside-out component of a closed input before the boolean instead of refusing the run with `InsideOutInput`. Typical case: two nearly coincident sheets of the wrong orientation, a residue that the rounding cannot resolve.

- **What is dropped:** a component (by edges) of a closed input that is not a sheet, closed and consistently oriented by its edges, with an exactly negative volume and a thickness `2|V|/A` below its bound (see **The bound**), where the rest of its input has a winding number of 0 or less at one of its vertices (exact; it lies outside the solid there). It is dropped from a copy (the caller's mesh is not changed) and listed in `Report.DroppedInsideOutComponents` (input, triangles, volume, area, thickness, bound, extent, centre).
- **The bound:** `1e-5` (the default `RoundingMaxDisplacement`) times the extent of the component itself (`Extent`; `Bound` = `1e-5 * Extent`).

  The extent is the largest distance from the component's first vertex (lowest vertex index) to its other vertices, between half its diameter and its diameter; it scales exactly with 2^k and moves only by rounding under a rotation or a translation, so the decision does not depend on the orientation (the axis-aligned box diagonal did, by up to sqrt(3) for a flat plate).

  A residue is two nearly coincident sheets, thin by its own extent; a part that is not (a real 10 x 10 x 0.01 plate: 1e-3 of its extent) is refused with `InsideOutInput`, whatever the other components of its input or the other inputs are. It is fixed (`ConfigureBoolean` does not change it), and the magnitude is compared in doubles, the sign decided exactly.

  A rule in units in the last place of the coordinates was not used: a residue of a chain of booleans is as thick as that repair's drift whatever its ulps (see [SAFE_ROUNDING](../internal/design/SAFE_ROUNDING.md), #1216), and a placement-dependent rule would decide by the position of the part.
- **Stored several times:** a residue that is there more than once at the same place, or as loose triangles, has open edges and is no component by edges. Its parts are then joined by the positions of their corners, and the same rule decides.
- **What stays:** a cavity (every vertex inside the rest, also of a shell closed only by position, and also a thin one or one that touches the wall: vertices on the rest or within the touch distance of it are skipped); a component that is not thin (turned by the default `RepairOnRefusal`, refused without it); every component of an input that has nothing else. Not with `AllowInsideOutInputs` or `Orientation = ByNesting`.
- **What is dropped:** a thin inside-out lens that crosses a face of the solid is dropped, and the solid stays whole. A thin lens inside an empty cavity is outside the solid (the winding number there is 0) and is dropped too.
- **Limits:** a thin component that crosses the rest with every vertex inside it stays and is handled as before.

  (a) A residue more compact than about 1e5:1 (thickness 1e-5 or more of its own extent) is refused with `InsideOutInput` even when it lies within the rounding drift, which is bounded by 1e-5 of the model diagonal ([SAFE_ROUNDING](../internal/design/SAFE_ROUNDING.md)), not of the residue's extent (example: in an input of diagonal 1000, a flipped lens 0.01 x 0.01 x 1e-6).

  Observed residues are about 6.5e-13 of the diagonal, so in practice only tiny compact ones are affected, and a refusal is the safe failure.

  (b) Any inside-out component, a real one too, is dropped when it is thinner than 1e-5 of its own extent (eg a flipped foil 100 x 100 x 0.0005: dropped with `Success` and `Clean`, as on master): check `Report.DroppedInsideOutComponents`, as `Status` and `Report.Clean` do not show a drop.
- **Cost:** one pass over the connected components of every closed input on every default run (about 140 ms on a closed sphere of 1.6M triangles, against about 30 ms for `IsWindingClosed`); the exact work runs only for thin candidates.

### Open Inputs That Enclose Nothing (`OpenInputsWithoutEffect`)

An open input without a role is classified by the generalized winding number above 1/2. A flat or shallow sheet usually stays below 1/2, so as the tool of a Difference it cuts nothing: the result is the first mesh, with `Success` (#1211). `ExactMeshBoolean.OpenInputsWithoutEffect` lists such inputs after a successful `Compute()` (indices as in `Meshes`, ascending; empty otherwise):

- **Listed:** an open input (not a `Sheet`) at one of whose pieces the result would depend on it (for a Difference: a piece of a tool inside the first mesh and outside the other tools), while no decision of the classification changes when its winding number is taken as 0: the result is the one of an input that encloses nothing. For the tool of a Difference or an operand of a Union that is the result without it; for an operand of an Intersection or the first mesh of a Difference it is the empty result. Decided with the integers of the classification; no tolerance.
- **Not listed:** closed inputs; a sheet with the role `Sheet`; an open tool that does cut (a deep cup); in a Difference, a sheet that does not reach the first mesh or a tool hidden inside another tool (a closed one would vanish there too).
- **Each by itself:** every listed input could be taken as empty alone. Two listed inputs can still have an effect together (the same open tool given twice: either could be left out, not both).
- **Limit:** the list says that the result is the one of an input that encloses nothing, not that the result is right. An open input that changes the result is not listed, also where the change is wrong (pieces kept where its winding number crosses 1/2, eg a flat sheet that is not planar in doubles after a rotation far from the origin). The result is then usually not closed: check it (`MeshRobustRepair.NotCleanReason`). Not evaluated with a `WindingPredicate`.
- **What to do:** give a cutting surface the role `Sheet` (next section), or use the swept tool (the recipe below) for a sheet that ends inside. With the default `AllowOpenMeshes = false` an open input without a role is refused, so the list can only be non-empty where the caller set `AllowOpenMeshes = true`; the `OpenInput` error names the inputs by index and these ways out. `SolidBooleanPipeline` sets it, and tries an open Difference tool without a stated role as a sheet first (its sheet route).

### `SafeRounding` & `StrictRounding`

Nearly coincident inputs can create exact vertices that round to colliding `double` positions, leaving slivers or self-intersections. `SafeRounding` (on by default) runs `MeshRoundingRepair` after rounding and verifies the output exactly (`RoundingClean`):

- **Displacement bound:** Every untouched triangle is the exact rounded output. Repaired edits stay within `Rounding.MaxDrift <= RoundingMaxDisplacement * diagonal` (default `1e-5` of the largest connected component's diagonal, plus a few ULPs far from the origin, or `RoundingAbsoluteTolerance`). Edits exceeding the bound are rejected.
- **A result that stops at the bound (#2757):** The bound covers all edits around a defect together. If removing tiny exact faces (edges about 1e-8 to 3e-6 of the diagonal, area below `1e-12 * diagonal^2`) needs more, the repair uses the whole bound and returns with `RemainingDegenerate > 0`, `RoundingClean == false` (`StrictRounding`: `RoundingNotClean`). Seen once in 1800 results of 600 ABC pairs (a model against its mirror image). `RoundingMaxDisplacement` ten times the default made it clean (volume change 1e-6 relative). The default stays; a larger bound is the caller's choice.
- **A larger bound does not always help (#1047):** On two large Thingi10K models, ten times the default bound still left defects and the repair used the whole bound each time, so another cause is at play there. Do not read `RoundingMaxDisplacement` as a general fix.
- **Volume change:** The bound is on the distance, not on the volume: a repair that moves the surface by `MaxDrift` changes the volume by up to that distance times the area (seen: 6.5e-9 on a body of volume 44 after a cut that starts on the face of the previous cut, #2571), so `V(A - B)` can differ from `V(A) - V(A n B)` by far more than rounding (1e-15).

  `ExactMeshBoolean.Rounding.VolumeChange` (`VolumeAfter - VolumeBefore`) is that change (including minus the volume of any component the repair removed as tiny or thin, `Rounding.RemovedComponents`); it is 0 when the repair changed nothing. Callers that need the volume of the exact solid use `SafeRounding = false` or `ResultExactVertices`.
- **Tiny features and chains (#4682, #4688):** Below a size of about `2e-6` of the diagonal of the result (2 micrometres on a part of 1 m; with several parts in one result, the box around all of them counts) don't expect a feature to survive: triangles with less than `1e-12 * diagonal^2` of area count as degenerate and are collapsed.

  A tiny body beside the part can then lose its shape, or vanish; `RoundingClean` is `false` only where a body vanished. A tiny box on a large face vanishes into it: the face stays flat, because its points stay and those of the box move (#4682). Where the feature sweeps less than `1e-10 * diagonal^3`, or both sides are about as large, the input corner stays and the face can bend by up to the bound. In practice this matters where one part is about 1,000 times smaller than the other, or more.

  A feature that is turned against the face can cut it into thin triangles and bend it a little at larger sizes too, within the bound (0.01 mm on a part of 1 m). In made unions and differences with tiny turned boxes the volume error is about a thirteenth of what it was when the input corner always stayed.

  The bound holds for one operation, against its own inputs. Many such features in one operation do not add up at one place. In a chain they can, by up to one bound per step, where a new feature is placed on a surface that an earlier step has bent (seen: 3 bounds after 60 steps). The volume errors of all steps add up.

  `SafeRounding = false` returned the exact mesh in the example with the unit cube. It gives up the repair and the check: the result can hold slivers and triangles that touch or cross after rounding, and `RoundingClean` is always `false`. A smaller `RoundingMaxDisplacement` (`1e-7` in this example) also leaves the face flat and keeps the check, but the thin triangles then stay and `RoundingClean` is `false`.
- **Effort budget:** Controlled by `RoundingMaxPairTests` (default 5M, scaling with the initial defects up to 4 times, and summed over the parts of the mesh that hold defects, up to 8, weighted by their size and at most `RoundingMaxPairTests` times 4, #2763). The repair's evaluations are charged the exact triangle pair tests they make plus 1/16 of the box neighbours they count (#2380), so that fan caps of thousands of slices finish clean while the time of the enumeration stays bounded.
- **Strict mode:** Set `StrictRounding = true` so an unclean result fails with `Status = RoundingNotClean` (no `Result`) rather than returning remaining defects (`Rounding.RemainingIntersections`, `RemainingDegenerate`, `RemainingFalseContacts`, `RemainingCrossedContacts`, `ScaleDisparity`).

  `AcceptThinRemovedThickness` (default 0, off; no effect without `StrictRounding`) accepts a rounding whose only blemish is removed solids (`RemovedResolvable`) that were measured before the edits, have a positive area and are at most that thick (2 |V| / A) and at most `Rounding.MaxLength` thick; `AcceptedRemovedVolume` is their summed volume and `RoundingClean` stays true.
- **`RoundingClean` is not `NotCleanReason(Result) == ""` where the exact solid touches itself:** `RoundingClean` exempts a position where the exact result touches itself (the duplicated vertices of one exact point, counted by `Contacts`) and requires that the rounding made none (vertices of different exact points at one position, `RemainingFalseContacts`) and that nothing else touches or crosses.

  `NotCleanReason` counts every touching pair, so it says `"self-intersections"` at such a position while `RoundingClean` is true (see "Touching solids" under "What `NotCleanReason(result)` covers"). Examples with exact coordinates: two unit boxes united along an edge (`Contacts == 2`) or at a corner (`Contacts == 1`), and the procedural plate case of #1431; both are pinned in `ExactBooleanInputContactsTests`.
- **Sheets that cross in a contact edge:** Where the exact solid touches itself along an edge, the rounding can turn two nearly coplanar triangles past each other. The repair moves one or several points near it within the displacement bound; if that is not enough, it is done again without the edits that cross sheets, which on a mesh of 500,000 triangles can take 10 s more.

  What is left is counted (`Rounding.RemainingCrossedContacts`; 0 where crossings or contacts of the rounding are left, then nothing was looked at), and `RoundingClean` is `false`. An edge at an open part is not changed. `RoundingConflictSearch = false` leaves out all but the moves of one point.
- **Crossings on thin sheets:** Where two inputs are nearly coplanar, a crossing or a contact made by the rounding can be left that no single move removes.

  The repair then moves two vertices together, or up to eight around the defect, by at most the displacement bound (`ExactMeshBoolean.RoundingConflictSearch`; by default with `StrictRounding` only, set it to `true` to have it without; design: `docs/internal/design/SAFE_ROUNDING.md` sections 9.2, 9.5). `SolidBooleanPipeline` does so only in one last run after all its steps failed (route step `ConflictSearch`).

  A result that is clean without it is the same bit for bit.
- **Defects left on open surfaces: `RoundingLeftoverCure` (on by default, #4491):** where everything else leaves an unclean result, mostly one with open edges, the repair moves whole points, those at open edges and seams too, within the displacement bound; all copies of a point move together, so no seam opens. Triangles with two corners at one exact point, which no move cures, are taken out and their neighbours joined; the surface is the same without them. The cure comes after every other step, `RoundingRetryOrders` too, so a result that is clean without it is the same bit for bit.
  - What it gives: a clean mark, and a next cut that starts from a clean mesh. On 53 web models it cleaned 85 of 96 unclean results; none of 199 clean ones changed. The surface is not nearer to the exact one than without the option.
  - What moves: as few points as possible, each as little as a search along its way back allows: mostly far less than the bound, but in about a third of the cured results one point keeps a long move. The default bound is 0.01 mm for a model with a diagonal of 1 m. A triangle that is smaller than the bound needs a move of its own size, so rims of an open mesh can move by up to the bound, and walls that only touched can part. Set it to `false` where a rim must match a neighbour exactly: the repair then keeps every vertex at an open edge. `RoundingConflictSearch = false` switches it off too.
  - What it costs: nothing where the rounding leaves no defect, about 3 % for a copy where the ordinary repair cleans the result. For the rest it depends on how many results are unclean: on those web models (a third unclean) 13 % of all time, on 10 small ones with 4 of 10 unclean 21 to 32 %; 0.2 s for a typical unclean result and 3 s in the slowest case; `RoundingLeftoverCureMaxPairTests` (default 300,000) limits it, and a higher limit cures a few more dense tangles for more time. `Counts["rounding_leftover_pair_tests"]` tells the work. More than 1,000 defects are not tried, nor results whose parts are all thinner than the rounding.
  - Cancelling: the repair does not stop in the middle, so a cancelled boolean first ends the repair under way with its cure (seen: up to 1 s).
  - What can stay: tangles, mostly in closed results, and a triangle with two corners at one point whose neighbours can't be joined. `RoundingClean` is then false as before; there can be fewer defects.
- **Fixed corners of the last resort:** For a degenerate triangle that no other edit removes, the repair's joint stage moves two corners together (`MeshRoundingRepair.JointMoves`); where the free corners alone cannot, it also moves a corner that is an input vertex of the Boolean (`FixedVertexF` is a preference there, `JointMovesWithFixedCorner` counts it), by at most the displacement bound, and tries free pairs with two step sizes.

  The work of its searches that make no move is capped for the stage (about 32 triangles it cannot repair: a mesh with hundreds of them does not add seconds per triangle). A result that was clean before is unchanged bit for bit; one that was `RoundingNotClean` for such a triangle can now succeed with an input vertex moved (design: `docs/internal/design/SAFE_ROUNDING.md` section 9.1.1).

  `FixedHard = true` on a `MeshRoundingRepair` used directly keeps those vertices where they are.
- **Seam-locked repair: `AllowZeroAreaLockedFlips` (opt-in, #2904):** a `MeshRoundingRepair` used directly with locked edges (`LockedEdgeF`) leaves the exactly zero-area triangle that the rounding of an exact sliver on a locked seam can produce.

  With the option the repair flips its longest edge when no `LockedEdges`/`RuleLockedEdges` entry holds it and both new triangles have a positive area (decided with exact predicates). No vertex moves and the covered set is the same, but the edge a-b disappears and the chain a-c-b takes its place, so a `LockedEdgeF` rule for (a, b) no longer applies to it. Default off: the output is unchanged.
- **Coincident twins on a locked seam: `AllowZeroVolumePocketRemoval` (opt-in, #2904):** rounding can leave two vertex ids at one position joined by a zero-length edge with a zero-thickness fold between their stars; the plain contraction is refused there. With the option the repair merges the twin into its partner, drops the triangles with a repeated vertex and removes the back-to-back pair together.

  Nothing moves and the volume is unchanged; it is only done where the vertex keeps one closed ring of triangles (no bowtie, no rim vertex) and, with `FixedHard`, never gives up a fixed vertex for a free one; otherwise the plain contraction is tried as without the option. Default off.
  - The fold's distance to the rest of the surface counts in `MaxDrift`; a fold larger than the bound (`MaxDisplacement`) stays.
  - A seam vertex the fold alone used can vanish: let neighbouring chunks agree.
- **Folded pair at coincident twins (same option):** two triangles on the same three positions, one in each direction, that share an edge while their third corners are two vertices at one position (not joined by an edge) count as a crossing. The repair drops both and merges the two vertices, also where they are fixed.
- **Speed / exact output:** Set `SafeRounding = false` for plain rounding (faster, or when consuming `ResultExactVertices` directly).
- **Slow case, thousands of points on one near-circle in a flat face (#2230):** a box that cuts a cylinder of 32,000 sides can take 30 s to about 70 s on 4 cores, 10 to 25 times the expected 3 s; many positions of the box take only a few seconds. The time goes into the flips that shape the flat face and into the rounding repair's search for crossing pairs, both growing with the square of the point count. At 8,000 sides it takes 3 s. Some such cuts end with `RoundingClean == false` (degenerate triangles). Coarsen such circles where the application allows it.
- **`ResultExactVertices` entries that are not points:** `ExactMeshImprint.ResultExactVertices` has one entry per vertex id of `Result`, taken before the repair: a vertex that the repair removes keeps its point, and the entry of a free id (an id of the target that is not in use and that no new vertex took) is `default(ExactPoint3)`, whose `W` is 0.

  Every point made by the library has `W > 0` (there is no other public test: `W` is a public field), so a caller recognises such an entry by `entry.W.IsZero` and must not convert it: `ExactPoint3.ToVector3d()` and `ExactPoint3.ToDouble` throw `DivideByZeroException` for it (on purpose: a zero from 0/0 would hide a caller's bug). `ExactMeshBoolean.ResultExactVertices` holds a point in every entry.
- **Rounding is to nearest:** an exact vertex is converted to the nearest `double` (`ExactPoint3.ToDouble`). A chain such as `A - (A n B)` can show duplicated vertices of one exact point (`Contacts`): the exact solid touches itself there, and `RoundingClean` stays true.

### Input Order: What the Result Depends On

For one input the result is deterministic (repeated runs, any number of threads).

It also does not depend on how the input is numbered: the same triangles in another order, with their corners rotated, and the same vertices with other ids give **the same mesh bit for bit, vertex, triangle and edge ids included, and the same status**, for `ExactMeshBoolean` (with and without `SafeRounding`, with and without `SimplifyFlatRegions`) and for `SolidBooleanPipeline` where it uses its inputs as given (no input repair, no reduction target).

The kept pieces of the arrangement are put into an order that only their geometry gives (an exact comparison of their points) before the vertices are numbered, so the rounding repair, which works through its defects by id, always sees the same mesh.

Tested on closed inputs in general position, on coplanar overlapping faces, on solids that touch along an edge or at a vertex, on near-coincident and tangent inputs, on three inputs and on an open input that is consistently oriented. The inside-out check (`CountInsideOutCells`) shoots its ray at a triangle chosen by position, not by input order, so its count is the same too.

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

### By-Design Behavior (Not Defects)

- **Open inputs yield open results:** The region where generalized winding number `> 0.5` is generally not closed; boundary edges remain where pieces of the open input survive. Open inputs are refused by default; this applies with `AllowOpenMeshes = true`. Close inputs first (`MeshRobustRepair`, `MeshAlphaWrap`) if a closed solid is required.
- **Edge-touching solids duplicate shared vertices:** Two solids sharing only an edge (e.g., two boxes meeting along an edge) are represented in memory as a closed, manifold `DMesh3` with separate vertex copies along the contact (`NonManifoldEdges`, `Contacts`). Welding by position (e.g., writing STL) creates a 4-triangle edge.

  Call `MeshRobustRepair.SeparateTouchingVertices(mesh, fraction)` if a strictly manifold welded mesh is required. By contrast, *false contacts* (distinct exact vertices that rounded onto the same `double`) are separated automatically by `SafeRounding` (`Rounding.RemainingFalseContacts == 0`).
- **A result vertex with more than 32,766 triangles is split (a `DMesh3` limit):** the count of a vertex is a `short` (`RefCountVector`, part of the 1.0.324 API), so no `DMesh3` vertex has more triangles than that; an input cannot have such a vertex, a result can (a fan or cone apex that the operation keeps from two inputs, or a result of many pieces at one point).

  The assembly then takes the one-go builder out (`FromEdgeStructure` gives `null`) and appends the triangles one by one; the triangles that do not fit go to one copy of the vertex at the same position (the next one when that is full too), so the result is a valid `DMesh3` that is **open along the seam of the copy**, not closed, and no triangle is lost.

  It shows in `NonManifoldTriangles` (the triangles that took a copy, expected 0 for closed inputs without such a vertex), in `Contacts` (the copies are vertices at one position) and in `NotCleanReason` (boundary edges; its meaning is unchanged). `DroppedTriangles` counts triangles that could not be added at all (expected 0).

  A caller who needs a closed result there has to split the input, or weld by position and accept a vertex that `DMesh3` cannot hold. Pinned by `ExactBooleanVertexLimitTests` and `ExactBooleanVertexCopyTests` (the builder and `append_triangle` directly: a Boolean with such a vertex takes about a minute, 79 s for a cone of 65,532 triangles).

## Validating Boolean Results (Solid Workflows)

For workflows that feed boolean outputs into downstream solid tools, check results in this order:

1. **Validate or repair inputs first:** Run `MeshRobustRepair` (or verify `MeshRobustRepair.NotCleanReason(mesh) == ""`) and keep the default `AllowOpenMeshes = false`, so open inputs fail explicitly (`OpenInput`).
2. **Check status and rounding:** Require `Status == Success` and `RoundingClean == true` (or set `StrictRounding = true`). `RoundingClean` allows contacts of the exact solid (`Contacts`); `NotCleanReason` reports those as `"self-intersections"` (see the `SafeRounding` bullets above).
3. **Check `Contacts` and `NonManifoldEdges` before position-welding formats:** Face contacts merge cleanly; edge/vertex contacts carry duplicated vertices. Use `MeshRobustRepair.SeparateTouchingVertices` when strictly manifold welded output is needed.
4. **Negative-volume components are voids:** An inner cavity shell is oriented inward and has negative signed volume. Sum signed volumes across connected components rather than taking absolute volumes per component.
5. **Thin slabs are valid pieces of the exact solid:** A thin solid that the rounding repair leaves as it was is kept, down to a few units in the last place of its coordinates.

   `SafeRounding` removes a closed component that is tiny or thinner than `RoundingMaxDisplacement` only if it was thinner than 4 ulps of its largest coordinate, keeps a defect, or had its volume changed by more than a factor 2 by the repair (`Rounding.RemovedComponents`, listed in `Rounding.RemovedComponentInfos` with volume, thickness and reason).

   When every component of the result is sub-resolution (every closed component is thinner than 4 ulps with initial degenerates, or untouched with numerically zero volume below 1 ulp), at least one has an initial degenerate triangle, and the input was not itself thin or tiny (`KeepWhenEmptied`), the result is empty, independent of repair edits.

   A removal of a solid that did not survive the repair and was at least 256 ulps and 1e-3 of the rounding bound thick (about 1e-8 of the diagonal) sets `Rounding.RemovedResolvable` and `RoundingClean = false` (with `StrictRounding`: `RoundingNotClean`, unless `AcceptThinRemovedThickness` accepts it); thinner removals, such as the slivers between copies a few ulps apart or the residues of an earlier rounding in a chain of booleans, are listed and leave the result clean.

   Thin components holding real volume for their area are kept (`Rounding.ScaleDisparity`, `RoundingClean = false`). Filter thin pieces yourself if they are unwanted (`SolidBooleanPipeline.MinThickness`).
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
- **A removed component is not reported by it.** `SafeRounding` removes closed components that are tiny or thin and that it could not leave as they were (point 5 above). `NotCleanReason` sees the result alone, so it says `""` for a result that misses such a part.

  `RoundingClean` does report it: it is false when a removed component was a solid of at least 256 ulps and 1e-8 of the diagonal that the repair could not keep (`Rounding.RemovedResolvable`; true where `AcceptThinRemovedThickness` accepted it), and `Rounding.RemovedComponentInfos` lists every removed component (the audit case: a cube of edge 2^-11 next to a box of edge 1024).
- **Touching solids (edge or vertex contact) report "self-intersections".** The result stores the contact as manifold pairs of vertices that coincide in position (`Contacts`, `NonManifoldEdges`; see above), and the exact search counts those as intersections. A contact is not a defect of the boolean; compare with `Contacts` before you read it as one. Face contacts merge and do not show this. `ExactMeshBoolean.RoundingClean` exempts these contacts (see the `SafeRounding` bullets above).
- **Open inputs:** with `AllowOpenMeshes` the result is not a solid, and "closed" can fail by design.

`NotCleanReason` is a check of the result, not a certificate of the boolean. A test-only checker that recomputes the claim from the inputs exists for the test suite (`tests/geometry3Sharp.Tests/Harness/BooleanCertificate.cs`, [QA 2.4a](../internal/qa/testing-and-invariance.md)); it costs several times the boolean and is not part of the library. Measurements: [BOOLEAN_CERTIFIED_MODE_2026-11.md][o5] sections 4.1-4.4.

## Lazy Boolean Chains (`ExactMesh`)

- **Namespace & class:** `g3.ExactMesh` (`FromDMesh`, `Union`, `Difference`, `Intersection`, `Round`, `ToBoolean`)
- **Input / mutability:** Immutable lazy expression tree; evaluates into a new `DMesh3` on `Round()`.
- **Guarantees & limits:** Keeps intermediate faces in their exact original planes and runs a single n-ary exact boolean with one rounding pass at the end, avoiding cumulative rounding drift across chained operations.
- **One rounding can be worse than many:** the exact result keeps near-coincident sources apart by a fraction of an ulp until the single final rounding. Rounding then puts two distinct exact points on one double, which can leave a degenerate triangle or a contact that the rounding repair cannot remove within its bound. A chain of eager booleans does not hit this, because each rounded intermediate makes such sources coincide, and the next exact step resolves them.
  - Typical case: faces meant to be coplanar that are not exactly coplanar in doubles, eg the coplanar faces of a CAD part in a rotated frame. In one procedural scene (a plate, a rib, a hole and a boss, rotated), 6 of 90 rotations gave an unclean result. In the case of the report, a degenerate triangle and a contact remained, while the sequential chain was clean (#1804).
  - With the default `StrictRounding = false` such a run is `Success` with `RoundingClean == false`. Check `RoundingClean` (or `MeshRobustRepair.NotCleanReason(Result)`), set `StrictRounding` to get `RoundingNotClean` instead, or round an intermediate result explicitly where it matters (`ExactMesh.FromDMesh(x.Round())`).
- **Inputs stored inside out:** refused (`InsideOutInput`) only where the expression is one kind of operation; an expression that mixes them takes the inputs as given ([Input Orientation](#input-orientation--open-meshes)).
- **Example:** [LazyExactMeshExample.cs](../examples/LazyExactMeshExample.cs)
- **Further reading:** [EXACT_BOOLEAN_40_DESIGN.md][o6]

```csharp
using g3;

ExactMesh expr = ExactMesh.FromDMesh(cube).Difference(ExactMesh.FromDMesh(hole));
ExactMeshBoolean op = expr.ToBoolean();   // or DMesh3 result = expr.Round();
```

## `MeshWindingNumberBoolean`: nested shells and empty results

**`MeshWindingNumberBoolean` and the nesting of closed shells:** each input is read as its oriented copy (`WindingContouring.OrientedCopy`), which follows the nonzero winding number of the shells as given: an outward shell inside another (an insert in a housing) merges into the union, an inward shell inside an outward one is a cavity.

`ComponentsFlippedByNestingA` / `ComponentsFlippedByNestingB` count the shells that the parity reading treats differently, per input (0 for an input without one, and for a real cavity).

If `MinVolumeIoU` (default 0.99, 0 or less: no refusal) is above 0 and the parity reading and the union of an input differ in volume by more than half of the union (a `MinVolumeIoU` below 0.5 stands) and an outward shell lies inside an outward one, `Compute()` is false with `ResultReason` `NestingAmbiguous` (an inward shell inside an inward one of the same orientation merges and is never refused); below that it only sets the counts.

The judgement is per input, not per result, and one ambiguous input refuses the whole operation. An input the operation does not read is not checked; an input without a nested shell is unchanged bit for bit.

**Empty results of `MeshWindingNumberBoolean`:** `Compute()` is true with an empty `Result` when the operation is empty (the Intersection of disjoint solids) and also when the grid is too coarse for the result (a thin overlap, a thin input: features below `CellSize` are lost); the two cannot be told apart, so a caller that expects a non-empty result checks `Result.TriangleCount` and retries with a smaller `CellSize`. `MeshWindingNumberSolidify` differs: a closed input with a volume and an empty result is false with `ResultReason` `EmptyResult`.

## First Call in a Process (Warm-Up)

The first exact boolean in a process pays for the JIT compilation of the boolean code: about 0.4 to 0.6 s for two boxes, against 1.6 ms for the second call (net10.0, #2701). The cost is the size of the code, not of the input. For an interactive application, run the boolean once at start-up, on a loading screen or a background thread.

- `ExactMeshBooleanExample.WarmUp()` in `docs/examples/` is the recipe: every operation, with and without face provenance, on two boxes and two small spheres, with `SafeRounding` on. It takes about 0.6 s once.
- The first real edit of a 588-triangle pair then takes 19 ms instead of 485 to 585 ms. Boxes alone leave about 100 ms for it, because axis-aligned inputs do not reach the code paths of general ones.
- The warm-up result is a normal boolean result; the library keeps no state between calls.

Runtime settings do not replace it. Measured on the same first call (median of 3 processes, 12-triangle boxes):

- `DOTNET_TieredPGO=0` changes nothing.
- `DOTNET_TieredCompilation=0` and `DOTNET_TC_QuickJitForLoops=0` make it 17 to 20 % slower.
- Publishing the library ReadyToRun saves about 8 %: the hot loops are compiled fully optimized at their first call, which ReadyToRun code does not replace.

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
[o5]: https://github.com/HarmenGrosseDeters/geometry3Sharp/blob/f30fc4b172493fbbe0a9ee4e6cbbd556a96aa0eb/docs/research/BOOLEAN_CERTIFIED_MODE_2026-11.md
[o6]: https://github.com/HarmenGrosseDeters/geometry3Sharp/blob/f30fc4b172493fbbe0a9ee4e6cbbd556a96aa0eb/docs/design/EXACT_BOOLEAN_40_DESIGN.md
[o8]: https://github.com/HarmenGrosseDeters/geometry3Sharp/blob/f30fc4b172493fbbe0a9ee4e6cbbd556a96aa0eb/docs/perf/EXTREME_RUNTIME_BOOLEANS.md
