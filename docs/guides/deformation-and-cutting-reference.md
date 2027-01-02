# Deformation, cutting and splines reference

Settings, statuses and measured limits. Back to the [task page](remeshing-and-deformation.md).

---

## Surface Smoothing

- **Namespace & classes:** `g3.MeshIterativeSmooth`, `g3.LaplacianMeshSmoother`
- **Input / mutability:** Modifies `DMesh3` in place.
- **Guarantees & limits:** `MeshIterativeSmooth` applies iterative Laplacian smoothing with uniform, cotangent, or mean-value weights. `LaplacianMeshSmoother` solves a global soft-constrained sparse system centered at the mesh bounding box (so results are translation-invariant even at UTM coordinates).
- **Example:** [SmoothingExample.cs](../examples/SmoothingExample.cs)


---

## Handle-Based Deformation

- **Example:** [DeformationExample.cs](../examples/DeformationExample.cs)

| Class | Energy / properties | Rotation invariance | Further reading |
|---|---|---|---|
| `g3.ArapMeshDeformer` | As-rigid-as-possible local/global iteration, nonnegative cotan weights, Anderson acceleration with energy safeguard, exact handle positions | **Yes** (compatible with rotations of mesh and targets) | [ARAP_DEFORMATION.md](../internal/design/ARAP_DEFORMATION.md) |
| `g3.BiharmonicMeshDeformer` | Minimizes squared cotangent Laplacian, exact handle positions, equivariant under similarity transforms, bounded by `MaxMatrixContributions` | No (use `ArapMeshDeformer` for large rotations) | [BIHARMONIC_DEFORMATION.md](../internal/design/BIHARMONIC_DEFORMATION.md) |
| `g3.LaplacianMeshDeformer` | Basic Laplacian deformation with soft constraints; edge weights from the valences (nearly uniform). To drag a handle, keep the instance: with the same constrained vertices and weights a further solve is cheaper on up to about 100,000 vertices | No | — |

Both `ArapMeshDeformer` and `BiharmonicMeshDeformer` report an explicit `Status` and a `Residual` in their `ResultInfo` (ARAP: the largest normalized vertex motion of the last iteration, a stopping heuristic; biharmonic: the largest free-vertex gradient over an absolute contribution bound, a backward-error check). For ill-conditioned sliver meshes, `BiharmonicMeshDeformer` escalates from normal equations to an un-squared Schur / sparse QR solve gated by forward-error checks, or returns `LinearSolveFailed` cleanly instead of silent inaccuracy.

An ARAP `Success` means that a stopping rule was met. `ResultInfo.StoppedOnEnergy` is true when it was the energy rule (`EnergyTolerance`, on by default), which is weaker than the motion rule: on hard motions the surface can still be several edge lengths away from where a solve with `EnergyTolerance = 0` ends. Check `Converged` and `StoppedOnEnergy` where the pose matters.

`ArapMeshDeformer` has no contact term: a deformation of a few edge lengths often makes the surface cross itself, also when the solve converged (about half of the one-step motions on a Thingi10K sample; [measurement][o7]).

`Options.CheckSelfIntersections = true` on both `ArapMeshDeformer` and `BiharmonicMeshDeformer` runs the exact check on the returned mesh and reports `ResultInfo.SelfIntersections` (`NotChecked`, `Clean`, `Intersects`, or `InputIntersects` when the input already intersects; default `false`, bit-identical when off).

Repeated calls on the same instance (or `ArapMeshDeformer.Prepare` + `Solve`) reuse the box tree and rest-pose verdict.

`Options.BacktrackToClean = true` goes one step further: if the result intersects and the input does not, the handle displacement is scaled by a fraction found by `BacktrackSteps` bisections (default 6) and the clean solve replaces the result. `ResultInfo.HandleFraction` is that fraction (below 1 the handles are NOT at the requested positions and `Success` means converged at the scaled handles; 0 means a copy of the input). Intersection is not monotone in the fraction, so it is a clean fraction, not the largest one.

`BacktrackTrialIterations` (default 0: the trials use `MaxIterations`) limits the iterations of each trial; 20 halves the cost on real meshes (about 3.5x instead of 7x a plain solve) while the check still guarantees the returned mesh, but the returned pose is then less converged and its `Status` is `MaxIterations` unless the trial converged earlier. A positive value replaces `MaxIterations` for the trials, also upwards.

The mesh a backtrack returns is certified clean, not always the converged ARAP pose at its fraction: on Thingi10K the converged pose at the returned fraction is itself clean in 79.5 % of the cases with 50 iterations per trial and in 63.7 % with 20 (#2708). Raise `MaxIterations` if the pose quality matters more than the time.

`Options.EnergyTolerance` (default 1e-6; 0 turns it off and gives the strict motion test alone) is an energy-based stop, together with `MaxIterations` (default 200): the solve ends with `Success` when the energy fell by at most that fraction over the last `EnergyWindow` (default 5) iterations. With the defaults (tolerance 1e-6, `MaxIterations = 200`) a solve reaches on real meshes the accuracy of 200 fixed iterations at about 1.2x the time of the former default of 50 (the strict motion test leaves 84 % of 50-iteration solves at `MaxIterations`). It judges the energy only, not the pose.

`Options.QuasiNewtonHistory` (default 0, off; 1 to 32, 5 measured) replaces the Anderson acceleration by a preconditioned L-BFGS step with `QuasiNewtonHalvings` (default 4) step halvings; the energy never rises.

On 56 slow-tail motions (32 Thingi10K models where the default was still more than 1 % above the best energy after 200 iterations) it reached 1e-4 of the best energy in a median 2.2 times less time (95 % CI 1.9 to 2.6; a lower bound, the default did not reach it on 27 of 56 within 2000 iterations); on easy motions the result is equal and the time was up to 1.22 times at the 90th percentile.

Thingi10K only, no drag or warm start measured. [Details](../internal/design/ARAP_DEFORMATION.md).

Large bends and twists often do not finish within the default 200 iterations and end with `Status` `MaxIterations`. On 100 Thingi10K models this was 33 % of such solves (handles moved by 10 % or 30 % of the diagonal, or a 90 degree twist), and 21 % with `QuasiNewtonHistory = 5`.

To finish more, set `QuasiNewtonHistory = 5`, raise `MaxIterations`, or both: of 18 unfinished solves, `MaxIterations = 1000` finished 9, 3000 finished 16, and 1000 with the quasi-Newton step finished 17. This costs time (up to about a minute per 1000 iterations at 58k triangles), and the quasi-Newton step flips slightly more triangles.

`Options.VerifyContinuousPath` (default `false`; bit-identical when off) checks the linear vertex path with `MeshSweepCollision` (`MinSeparation == 0`, `ContinuousPathParallel = true`), catching tunneling missed by discrete checks (`PathIntersects` + `FirstContactTime`; `IterationLimit` is conservatively treated as contact, coordinates beyond `2^1000` return `NumericalRange`). With single-step `BacktrackToClean`, `FirstContactTime` stays `+infinity` because the returned pose is clean.

`ComputePath` and `SolvePath` require `steps >= 1`, return `Status.StoppedAtContact` on intersecting input or blocked steps, and map `FirstContactTime` into `[HandleFraction, 1]` (an estimate from the failed trial sweep after backtracking, not a certified global lower bound).


---

## Skin Weights for Bones (`MeshSkinWeights`)

- **Experimental:** needs `#pragma warning disable G3EXP003` (see the README).
- **Namespace & class:** `g3.MeshSkinWeights`
- **Input / mutability:** A mesh and its bones as segments (`Segment3d`) with the joints inside the body. The mesh is not modified; it can be open, in many pieces and self-intersecting. Bones are not searched for or moved.
- **Result:** Four bones per vertex id in `BoneIndex` (strongest first, -1 for unused) and their shares in `Weight` (sum 1), as game engines take them. `Compute()` returns false with a `ResultStatus` otherwise.
- **Method:** Heat (Baran and Popović 2007): each point of a closed surface is warmed by the nearest bone it sees through the inside, and the heat spreads over the surface. That surface is a remeshed solid of the mesh with `SolidResolution` cells along the longest side (default 160). Set `ClosedMesh = mesh` if the mesh is closed, free of inner walls and finely enough divided around the joints.
- **Example:** [SkinWeightsExample.cs](../examples/SkinWeightsExample.cs)

Three settings carry what the segments alone do not say:

| Setting | Meaning | Without it |
|---|---|---|
| `BoneGroups` | One number per bone: 0 for the trunk, one number per limb. No vertex follows two limbs, and a separate piece of the mesh follows only the limbs that run through it, or, if only the trunk does (a jacket, a vest), the bones that start in it | Derived from `Bones` when the skeleton shows a trunk with two separated pairs of limbs; otherwise all 0 (legs that touch pull each other, a hand pulls the robe it rests on) |
| `BoneAreas` | Triangles that stand for a bone besides its segment, eg the flat area between shoulders and hips for the trunk | Derived between the two limb pairs when recognised; otherwise none (the sides of a wide trunk follow the arms and legs) |
| `AllowedBones` | Which vertex may follow which bone | Long hair that lies on the shoulders follows the arms |

**Derived defaults from `Bones`:** when `BoneGroups` or `BoneAreas` is `null`, `Compute()` derives limb groups and trunk-width triangles from the bone segments alone (without bone names or axis assumptions) whenever the skeleton has a clear central backbone and two separated pairs of limbs. Caller-supplied hints always win. After a successful `Compute()`, `DerivedBoneGroups` holds the derived group per bone (`null` if supplied or not derived), `DerivedBoneAreaIndices` lists the bone indices that received derived trunk width, and `DerivedHintsReason` says why nothing was derived (empty when groups or width were derived).

**Keeping the plain (non-derived) weights:** pass an all-zero `BoneGroups` (`new int[bones.Count]`). Because all bones are explicitly placed in one group with no limbs, both derived groups and derived trunk areas are skipped and the weights match the non-derived heat solve bit for bit. To supply your own groups or suppress only derived trunk width, pass `BoneGroups` or an array of `null` entries for `BoneAreas`.

**Limits of bone-only derivation:**
- **One pair of limbs:** skeletons with only one pair of limbs, a single chain (snake, fish), or a star from one hub (hand) abstain and keep all bones in group 0 with no derived areas.
- **Sloping shoulder bones:** collar or shoulder bones that slope steeply along the spine rather than running laterally away from it may not be recognised as bridges, leaving the derived trunk narrower or missing shoulders.
- **Straight clavicles longer than the upper arm:** in a straight T-pose, a clavicle longer than the upper arm is indistinguishable from an upper arm without names, so it stays part of the arm instead of widening the trunk.

`Deform(rotations, translations)` moves a copy of the mesh by one rigid motion per bone. `Blending.DualQuaternion` (default; Kavan et al. 2008) keeps the thickness of a joint, `Blending.Linear` is what most game engines do. On six free figures a forearm twisted by 120 degrees keeps 100 % of its thickness at the elbow with dual quaternions and 65 to 71 % with linear blending; an elbow bent by 130 degrees keeps 92 to 99 % and 76 to 82 % (mean distance of the shared vertices from the nearer bone).

**Experimental:** the class may change. The weights can put a vertex on the wrong limb without saying so; look at the bent mesh. Known cases and what to do:

| Case | What happens | What to do |
|---|---|---|
| A vest or jacket and a limb split into several bones | A short bone of the limb can run through the garment, which then follows the whole limb, also a hand in front of it | One bone per upper arm and thigh, or `AllowedBones` for the garment |
| Limbs that touch (inner thighs) | A vertex on the line of contact can follow the other limb | Set `BoneGroups`; a few vertices on that line can still go to the wrong side. `AllowedBones` decides them |
| Held or worn objects (sword, bag) | No bone runs through a sword, so its tip follows the body part it comes near | Keep the object a separate piece and allow it only the bone that holds it (`AllowedBones`) |
| Loose plates (armour, thigh plates) | A plate beside another limb can follow that limb | The same: `AllowedBones` with the bone the plate is fixed to |
| A large body around thin limbs | The body near the limbs follows them | `AllowedBones` with the trunk bones for the body |
| Gaps and limbs thinner than a cell of the solid | They are not seen | Raise `SolidResolution` (time and memory grow with its square) |
| Two parts buried in each other | A hidden vertex can take the weights of the other part | Mostly invisible; otherwise `AllowedBones` |

`Deform` has no contact term: the inside of a sharp bend crosses itself. Measured on 20 figures from six makers, posed over a recorded walk with their own bones: on 18 of them 95 % of the vertices end within 4 % of the figure's height of where its own weights put them. The other two are a fruit with thin limbs (13 %) and a robot in a fighting pose (4.3 %). Six of the 20 have some vertices on a wrong limb ([#3714](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/3714)).


---

## Plane Cutting (`MeshPlaneCut`)

- **Namespace & class:** `g3.MeshPlaneCut`
- **Input / mutability:** Modifies `DMesh3` in place, removing the positive half-space (`planeNormal` side) and returning `CutLoops` and `CutSpans`.
- **Guarantees & limits:** Uses a scale-relative collapse tolerance (`RelativeDegenerateEdgeTol = 1e-6 * diagonal` when `DegenerateEdgeTol` is at its default) and avoids overflow up to `2^1020`, keeping cuts scale-invariant. `FillHoles()` optionally caps the closed `CutLoops` (see Caps); open `CutSpans` are not filled.
- **Caps (`FillHoles`):** A loop gets a `SimpleHoleFiller` cap (one triangle for 3 vertices, else a fan around a new centroid vertex) where the fan cannot cross itself. Nested loops (torus, tube) and loops that are not star-shaped are triangulated in the plane, without new vertices; a section that crosses itself still gets fans.
- **Bad caps:** `FillHoles()` returns `false` and sets `CapNotClean` when a cap is degenerate or crosses the mesh or another cap (e.g. nested shells that face the same way). The caps stay in the mesh. Caps that only touch other parts do not count.
- **Marked defects (`CutDefects`):** `FillHoles()` can return `true` for a half that is not clean at the cut. `CutDefects` says why, with the flags of `MeshRobustRepair.FindDefects`: `DegenerateTriangles` (mostly from a plane a tiny distance beside a vertex or a face; on real solids with mostly difficult planes the common case), `Bowties` (two sheets meet in one vertex on the plane), `SelfIntersections` (a cap crosses or touches a triangle, or collapsing a very short cut edge moved a wall into another one).
- **Not reported:** defects that the input already has, and open `CutSpans`. For a clean closed input, where `FillHoles()` returns `true`, `CutDefects == None` says the same as `MeshRobustRepair.NotCleanReason(mesh) == ""`, up to the rounding of the new cut points and inside-out crumbs below about 1e-8 of the size; the full check costs about as much as the cut.
- **Which one to use:** `SolidPlaneCut` for closed solids that go on to a boolean, offset or tet mesher; `MeshPlaneCut` for open meshes, for edits in place, or where tiny triangles do no harm.
- **Example:** [PlaneCutExample.cs](../examples/PlaneCutExample.cs)

### Cutting a solid (`SolidPlaneCut`)

- **Namespace & class:** `gs.SolidPlaneCut`
- **Input / mutability:** A closed, consistently oriented mesh, not changed. `PlaneNormal` may have any length and points to the side of `Removed`.
- **Output:** `Kept` and `Removed`, both new compact meshes; `ComputeRemoved = false` leaves out the second. `KeptKind` / `RemovedKind` say `Empty`, `Solid`, or `SolidWithContacts` (the half touches itself in the plane, at points or along edges).
- **Guarantees:** `Compute()` returns `true` only when each half passed the checks of `MeshRobustRepair.NotCleanReason` (closed, manifold, no degenerate triangles, no crossings), contacts of the exact half excepted. Hollow spaces stay hollow.
- **Method:** The halves of `MeshPlaneCut` are checked, their volume too. If one fails, both come from the exact boolean against a half space (`IsExact`). Then shells that cross, or lie inside each other facing the same way, become one solid.
- **Matching cut faces (`CutFacesMatch`):** when `true`, the cut faces of both halves are the same triangles, reversed, with the same corners bit for bit, so the exact union of the halves is the solid again, without a wall inside. This is so for most planes. It is `false` where `IsExact` is `true` (a plane in a face, or a check that fails), where a thin layer counts as `Empty`, and rarely for coordinates near their rounding: the faces can then differ by a rounding, and a union can keep both inside the solid. With `IsExact` most triangles of the two faces are the same all the same.
- **Moved corners (`LargestMove`):** 0 for nearly all planes: every corner of the halves is at its place, up to rounding. A plane less than about 1e-6 of the diagonal beside a corner can leave parts too narrow for a clean solid. The points of the cut there are then joined, and `LargestMove` gives the largest distance (an upper bound for the corners). Pieces of an earlier cut then no longer fit there exactly: put the plane through the corner, or farther away. `NaN` where `IsExact` is `true`: those coordinates are rounded once more, by up to about 1e-5 of the diagonal.
- **Planes across an axis:** where the normal has one component only, every corner of the cut face has the coordinate of the plane exactly, unless moving a corner of the solid onto it would fold a triangle. The face also stays flat when a half is cut again, so the pieces of several such cuts join too.
- **Several oblique planes:** corners on an oblique plane are rounded, so a second cut that divides both halves at different places leaves hair-thin gaps between the first cut faces.
- **Limits:** Parts thinner than about 1e-6 of the diagonal beside larger ones (a plane just beside a face) may be dropped or deformed, and such a cut can also be refused. A layer below 1e-10 of the diagonal, as beside a large face, usually counts as `Empty`: where its walls (the parts of the input triangles there) are partly degenerate. Then the other half needs the exact way only if its own checks fail or a shell lies inside another that faces the same way. The exact way needs coordinates between about 2^-200 and 2^200.
- **Too thin or too far:** `Failed` also for a solid with a mean thickness (twice the volume over the area) below 1e-8 of the diagonal, or below a thousand roundings of its coordinates. `InvalidInput` also for a `PlaneOrigin` so far away that its rounding leaves the plane open; give a point near the mesh.
- **Refusals:** `Status` and `Error` say why: `InvalidInput`, `OpenInput`, `InconsistentOrientation` (also an inside-out component that is no hollow; a hollow that breaks through the surface may count as one), or `Failed`. Repair the mesh first with `MeshRobustRepair`.
- **Solids stored with both sides of every triangle** cancel to nothing in the winding number. By default (`ReadOneSide`) the cut uses a copy with the side that faces out; `DoubledInput` names such parts and says with `UnclearSides` that the side was a guess. See [booleans-and-imprint.md](booleans-and-imprint.md).
- **Many planes:** `SolidPlaneCut.CutEach(mesh, origins, normals)` cuts one mesh with each plane on its own (in parallel from as many planes as cores) and returns one object per plane with its `Status` and the `HalfKind` of both halves. The results are those of single cuts, bit for bit. Single objects are also safe on several threads: one object per plane, the mesh shared and unchanged.
- **Attributes:** With triangle groups the cut faces of both halves get `CutGroupID`; all other triangles keep their group. A mesh without groups gives halves without groups and `CutGroupID` = -1; set `TagCutFaces = true` to get group 1 on the cut faces and 0 elsewhere. `CutEach` has no such setting: call `EnableTriangleGroups()` on the mesh first. Vertex normals, colors and UVs are kept only while `IsExact` is `false`.
- **2D cut-face polygons with holes (`g3.PlanarFacePolygons`):** **Experimental:** the class may change. Extracts 2D `GeneralPolygon2d` regions (CCW outer rings, CW holes, plus `PlaneFrame`) from planar triangle groups (`CutGroupID`) or explicit triangle lists (`PlanarFacePolygons.FindPlanarTriangles`).
- **Example:** [SolidPlaneCutExample.cs](../examples/SolidPlaneCutExample.cs)

```csharp
using g3;
using gs;

var copy = new DMesh3(solid, bCompact: true);
if (!copy.HasTriangleGroups)
    copy.EnableTriangleGroups(0);                 // for CutEach; a single cut can set TagCutFaces instead

var cut = new SolidPlaneCut(copy, origin, normal) { ComputeRemoved = true };
if (cut.Compute() && cut.Status == SolidPlaneCut.CutStatus.Success) {
    // cut.KeptKind / cut.RemovedKind are SolidPlaneCut.HalfKind (Empty, Solid, SolidWithContacts)
    int cutGroup = cut.CutGroupID;
}
SolidPlaneCut[] batch = SolidPlaneCut.CutEach(copy, origins, normals);
```

### Cutting a solid with several planes at once

To cut a solid into pieces that fit together, or that are joined again later, cut with all planes in one `ExactMeshPartition` instead of cutting the pieces of one `SolidPlaneCut` again with the next plane.

- **Why:** each cut rounds its new corners to `double`. On an oblique plane the next cut then divides the two sides of the first cut face at slightly different places, which leaves hair-thin gaps or overlaps. An exact union keeps them, and with them a part of the cut faces inside the solid. Only pieces of cuts across the coordinate axes can be cut one after the other without this.
- **How:** the inputs are the solid and, for each plane, a box with one face in the plane that reaches over the solid. `Rule = PartitionMaterialRule.Custom` with a `MaterialOf` that returns 0 outside the solid (`w[0] <= 0`) and otherwise the number of the piece, chosen by the sides of the planes (`w[i + 1] > 0`). `ExtractMaterial` gives each piece as a closed mesh.
- **Result:** two neighbouring pieces have the same triangles, reversed, on their common face, with the same corners bit for bit, for planes in any direction.
- **A plane for some pieces only:** give the parts on both sides of the plane the same number where it does not count, eg a second cut at another height in each half of the first.
- **Check:** set `StrictRounding = true`, or look at `RoundingClean`, as for every partition.
- **Planes that meet or coincide:** two planes with the same place but rounded differently leave a third piece of almost no volume between them; give each plane once. Planes that meet in one line or point can leave pieces of almost no volume there, or be refused with `RoundingNotClean`. Parts with the same number that only touch along an edge give one piece that touches itself there.
- **Cost:** about 1.5 to 3 times the time of single cuts one after the other for three planes (10 models of Thingi10K). It grows faster than the number of planes: for many parallel planes, cutting `SolidPlaneCut` halves again one after the other is faster (40 planes through a box: 2.4 s against 0.2 s).
- **Example:** [CutSolidByPlanesExample.cs](../examples/CutSolidByPlanesExample.cs)


---

## Approximate Convex Decomposition (`MeshConvexDecomposition`)

- **Namespace & class:** `gs.MeshConvexDecomposition` (`ConvexDecompositionPiece`, `ConvexDecompositionStatus`, `ConvexSearchStrategy`, `ConvexPlaneSearchMode`).
- **Input contract:** Clean, closed, consistently oriented, self-intersection-free solid (`MeshRobustRepair.NotCleanReason(mesh, checkSelfIntersections: true) == ""`). Non-clean inputs are refused with `NotCleanInput` without silent auto-repair; call `MeshRobustRepair` explicitly beforehand.
- **Algorithm & guarantees:** Centered exact power-of-two working frame (`2^k` bit-identical), deterministic area-weighted PCA (3-regime spectral symmetry + skewness sign) plus top concave-edge planes, fast uncapped Tier-1 plane probing inside CoACD-style MCTS, direct exact Tier-2 general-plane cutting (`ExactPlaneCut`), certified `MeshHausdorffDistance` leaf/merge acceptance, overlap-free greedy merge (`PreventHullOverlap`), and outward-conservative `MaxVerticesPerHull` simplification. Exceeding `MaxHulls` or `MaxDepth` returns `BudgetExceeded` with clean best-effort pieces.
- **`MaxHulls` and hull triangles:** `MaxHulls` limits the merged result; while splitting there may be up to twice as many pieces. Hulls are closed and convex by an exact test. Where a vertex lies on a hull edge between two others up to rounding, the hull is made larger by a few 1e-8 of its diagonal instead of keeping a triangle without area there; the part stays inside, and the exact hull is kept where the larger one would reach into a neighbour. A few triangles can still have almost no area; skip them where a normal per triangle is needed.
- **Parts with several shells:** `MergeHulls` also joins pieces of the same solid across a gap within the threshold, so one `Part` can have several shells under one hull. Separate solids of the input are joined only where they touch.
- **Scale-only frame fallback:** If centering breaks cleanliness or caller-frame checks fail after the centered run fails, a second run without centering (exact power-of-two scaling only) is tried. Solved models and UTM inputs do not change, but a model that still fails can take two to three times as long as before because of the second run.
- **Small parts far from the origin:** a part of a few millimetres at UTM coordinates (in metres) is only resolved to about 1e-6 of its size there. Its hulls can overlap by more than the contact tolerance (1e-8 of the size), which returns `CutFailed`. Move such a part to the origin first.
- **Overlap & failure contract:** With `PreventHullOverlap = true` (default), sibling overlaps are resolved before merging and pairwise interior disjointness is re-verified in the caller frame; unresolved overlap (or overlap introduced by `MaxVerticesPerHull`) counts as a failure of the strict run. Each cut half is repaired independently, so output parts are individually clean watertight solids but need not conform across cut seams.
- **Overlap fallback:** With `AllowOverlapFallback = true` (default) such a failure is followed by a second run with overlap allowed. If it succeeds, `Compute` returns `true` and `UsedOverlapFallback` is set: the hulls may overlap. If it fails too, the strict result stays (`CutFailed`, or `BudgetExceeded` if budget caps stopped resolution, with best-effort `Pieces`). Set it to `false` where hulls must never overlap. The second run can cost more than the first: together two to four times the time of the first run were measured.
- **Other failure statuses:** A split whose ranked planes and offset nudges use up the cap of 64 exact-cut attempts returns `CutFailed`. The final concavity guard returns `BudgetExceeded` when `MaxConcavity` is non-finite or above the threshold, also without a cap hit.
- **Example:** [ConvexDecompositionExample.cs](../examples/ConvexDecompositionExample.cs)
- **Design & pre-registration:** [CONVEX_DECOMPOSITION.md](../internal/design/CONVEX_DECOMPOSITION.md), issue [#3084](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/3084).


---

## 3D Parametric Splines and Rail Sweeps

- **Namespace & classes:** `g3.NURBSCurve3`, `g3.CatmullRomCurve3` (`CatmullRomParameterization`), `g3.RailSweepGenerator` (`RailFrameMode`, `RailSweepStatus`, `RailSweepResult`, `RailFrame`).
- **3D NURBS (`NURBSCurve3`):** Arbitrary degree >= 1, positive weights, explicit knots, clamped open uniform (`CreateOpenUniform`), C^(p-1) periodic closed loops (`CreatePeriodicClosed`), exact rational circular arcs and circles (`CreateCircularArc`, `CreateCircle`), Boehm knot insertion (`InsertKnot`; sets `IsPeriodic = false` while keeping `IsClosed = true` on periodic loops), adaptive chord/angle tessellation (`SampleAdaptive`), and closest-point projection (`ClosestParameter`).
- **`SampleAdaptive` margin:** Because `SampleAdaptive` checks three interior points per span (midpoint and quarter points), the true curve can exceed `maxChordError` slightly (up to ~5 %).
- **Scale & precision:** Evaluation uses shifted, power-of-two scaled homogeneous 4D coordinates (Cox-de Boor / Piegl & Tiller) with per-span active weight scaling; positions, derivatives up to third order, tangents, curvature, and torsion remain finite across `2^-540`, `2^540`, and `1e8`. Read-only evaluation is thread-safe. `ArcLength` and `SampleArcLength` use adaptive 8-point Gauss-Legendre quadrature per span, subdividing until the two halves agree with the whole so strongly weighted rational curves stay accurate.
- **3D Catmull-Rom (`CatmullRomCurve3`):** Supports `Uniform`, `Centripetal` (default, cusp-free), and `Chordal` knot spacing over open curves and closed loops (including 2-point loops). Uses Barry-Goldman pyramidal evaluation in local relative edge deltas with exponent tracking (no absolute phantom-point synthesis), avoiding overflow at `1e308` and chord ratios of `1e-160:1e160`.
- **Rail sweeps (`RailSweepGenerator`):** Sweeps any `GeneralPolygon2d` (non-convex outer ring and optional holes) or `Polygon2d` along a `PolyLine3d`, `NURBSCurve3`, `CatmullRomCurve3`, or `IReadOnlyList<Vector3d>` rail. Default framing uses double-reflection Rotation Minimizing Frames (Wang et al. 2008) with zero 180-degree Frenet flips through inflection points.
- **Modes & laws:** Supports `RotationMinimizing`, `FixedUpVector`, and `GuideCurve` modes, closed-loop twist closure (`CloseLoopTwist`), `InitialNormal` (overrides station 0 across all modes), and callbacks `TwistRadiansF`, `ScaleF`, and `Scale2DF`. On a closed loop (`ClosedLoop = true`), `TwistRadiansF(1) - TwistRadiansF(0)` must be an integer multiple of `2 * Math.PI` and combined scale at `s = 1` must match `s = 0` so the closing segment does not unwind or pinch (otherwise `Compute()` returns `InvalidInput`).
- **Corner mitering:** `MiterLimit` (default `2.0`, at least `1`; `1.0` disables widening) matches `TubeGenerator.MiterLimit`: corner rings widen by `1 / cos(turn/2)` in the bend plane, capped by `MiterLimit` and half the shorter adjacent segment, falling back to unwidened bisector or chord rings where a segment would fold. Corners that could not be widened to `1 / cos(turn/2)` (locally narrowing the cross-section) are counted in `RailSweepResult.ClampedMiterCornerCount`.
- **Caps & groups:** Open rails receive watertight locked-boundary end caps via `ConstrainedDelaunayMesh2` with exact 1-to-1 wall-to-cap vertex matching and no Steiner points. Face groups are `WallGroupId = 1`, `HoleWallGroupId = 2`, `StartCapGroupId = 3`, and `EndCapGroupId = 4`. Normalized `[0, 1]` UVs avoid `float` overflow; closed rings/loops share seam vertices without duplication, wrapping back to 0 across the closing quad.
- **Verification & limits:** `SmoothNormals = false` omits vertex normals rather than splitting seams, preserving watertight topology.

  `VerifyClean` defaults to `true`: closed sweeps (`ClosedLoop` or `Capped`) run `MeshRobustRepair.NotCleanReason`, while uncapped open sweeps (`!ClosedLoop && !Capped`) run `MeshRobustRepair.FindDefects` excluding `NotClosed` so clean open tubes return `Success` while self-intersections, degenerates, bowties, and orientation defects return `NotClean`.

  Setting `VerifyClean = false` returns `SuccessUnverified` (`CleanlinessVerified = false`). Supports `ProgressCancel` and instance reuse.
- **Sharp corners on finely sampled rails:** Where rail segments near a sharp corner are short relative to the profile radius (for example, a right angle with segments of `0.25` and a profile of radius `1`), the swept wall self-intersects and `Compute()` refuses it with `RailSweepStatus.NotClean`. Use fewer points around the corner or a smaller profile.
- **Example:** [RailSweepExample.cs](../examples/RailSweepExample.cs)

### `RailSweepGenerator` vs `TubeGenerator`

| Feature | `TubeGenerator` (upstream `MeshGenerator`) | `RailSweepGenerator` |
|---|---|---|
| Profile | Single `Polygon2d` outer ring | `GeneralPolygon2d` (non-convex outer ring + optional holes) or `Polygon2d` |
| End caps | Fan around `CapCenter` (foldovers on non-convex profiles) | Locked-boundary `ConstrainedDelaunayMesh2` (watertight, no Steiner points) |
| Frames & laws | `Frame3f` parallel alignment (float); loop twist spread | Double-precision double-reflection RMF, `FixedUpVector`, `GuideCurve`, `TwistRadiansF`, `ScaleF`, `Scale2DF` |
| Corner mitering | `MiterLimit` (default `2.0`, `>= 1`) | Same `MiterLimit` rule and default (`2.0`, `>= 1`), scaled in `2^-railExp` space, reporting `ClampedMiterCornerCount` |
| Errors & checks | Throws on bad count/limit; no self-intersection check | Typed `RailSweepResult`; `VerifyClean = true` default (`NotClean` / `SuccessUnverified`), `ProgressCancel` |
| Precision & seam | Float `Frame3f` (`ROBUSTNESS_SWEEP` S10); duplicates seam by default (`NoSharedVertices = true`) | Shifted double precision (`2^-540`, `2^540`, `1e8`); shared seam vertices, `[0, 1]` UVs |
| When to pick | Simple convex tube on moderate coordinates using `MeshGenerator` API | Non-convex/hole profiles, spline rails, twist/scale laws, extreme scales, or verified-clean solids |

<!-- Removed documents, at an earlier commit -->
[o7]: https://github.com/HarmenGrosseDeters/geometry3Sharp/blob/f30fc4b172493fbbe0a9ee4e6cbbd556a96aa0eb/docs/research/ARAP_CLEARANCE_GUARD_SPIKE_2026-12.md
