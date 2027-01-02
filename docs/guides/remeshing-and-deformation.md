# Remeshing, Simplification, Smoothing, Deformation & Cutting

This guide covers isotropic triangle remeshing (`Remesher`, `RemesherPro`), certified remeshing (`CertifiedRemesher`), QEM simplification (`Reducer`, `PartitionedReducer`, `MeshEnvelope`), quad-dominant and pure-quad remeshing (`QuadRemesher`), smoothing, handle-based deformation (`ArapMeshDeformer`, `BiharmonicMeshDeformer`), skin weights for bones (`MeshSkinWeights`), and plane cutting (`MeshPlaneCut`).


---

## Common tasks

The samples assume `using g3; using gs;` and a `DMesh3 mesh` of your own.

| I want to | Go to |
|---|---|
| Even triangles of a chosen size | [Remesh](#even-triangles-of-one-size) |
| Fewer triangles | [Simplify](#fewer-triangles) |
| Quads instead of triangles | [Quads](#quads) |
| A smoother surface | [Smooth](#smooth-or-subdivide) |
| Move some vertices and let the rest follow | [Deform](#deform-by-handles) |
| Cut with a plane | [Cut](#cut-with-a-plane) |
| Split into convex parts, eg for physics | [Convex parts](#convex-parts) |

### Even triangles of one size

```csharp
double edge = 0.02 * mesh.CachedBounds.DiagonalLength;   // from the size of the model
GuardedRemesh.Remesh(mesh, edge, out GuardedRemeshReport report);   // changes mesh
if (report.Loss.SurfaceLost)
    Console.WriteLine("parts of the surface were lost");
```

More: [isotropic remeshing](#isotropic-remeshing-remesher-remesherpro), with the settings of `Remesher` itself.

### Fewer triangles

```csharp
var reducer = new Reducer(mesh) { PreventSelfIntersections = true };
reducer.ReduceToTriangleCount(1000);   // changes mesh
Console.WriteLine($"{mesh.TriangleCount} tris (target 1000)");
```

It can stop above the target, so check `mesh.TriangleCount`. More: [simplification](#mesh-simplification-reducer-partitionedreducer-meshenvelope).

### Quads

Experimental: it needs `#pragma warning disable G3EXP004`.

```csharp
#pragma warning disable G3EXP004
var quads = new QuadRemesher(mesh) { TargetEdgeLength = 0.3 };
if (quads.Compute() != QuadRemeshStatus.Success)
    Console.WriteLine(quads.Error);
```

More: [quad remeshing](#quad-remeshing-quadremesher-dpolymesh).

### Smooth or subdivide

```csharp
new MeshIterativeSmooth(mesh, mesh.VertexIndices().ToArray()) { Alpha = 0.5, Rounds = 20 }.Smooth();
```

This shrinks the shape a little. More: [smoothing](#surface-smoothing) and
[subdivision](#subdivision-surfaces-catmullclarksubdivision-loopsubdivision).

### Deform by handles

`handles` maps a vertex id to its new position. Give the fixed vertices their old position.

```csharp
var deformed = new ArapMeshDeformer(mesh).Compute(handles);
```

More: [handle-based deformation](#handle-based-deformation).

### Cut with a plane

`SolidPlaneCut` keeps a closed solid closed. It refuses an open mesh, as
[GLB files often load](file-formats.md#glb-meshes-are-often-open): repair it first.

```csharp
var cut = new SolidPlaneCut(mesh, Vector3d.Zero, Vector3d.AxisZ);
if (cut.Compute())
    Console.WriteLine($"{cut.Status}");
```

More: [cutting a solid](deformation-and-cutting-reference.md#cutting-a-solid-solidplanecut).

### Convex parts

```csharp
var parts = new MeshConvexDecomposition(mesh) { ConcavityThreshold = 0.01 };
parts.Compute();
```

More: [convex decomposition](#approximate-convex-decomposition-meshconvexdecomposition).


---

## Overview

| Task | Classes | Mutability | Example |
|---|---|---|---|
| Isotropic triangle remeshing | `g3.Remesher`, `gs.RemesherPro`, `g3.RegionRemesher`, `g3.EdgeLoopRemesher` | In-place | [RemeshExample.cs](../examples/RemeshExample.cs) |
| Certified remeshing (homeomorphic, two-sided distance bound) | `g3.CertifiedRemesher` | New mesh | [CertifiedRemeshExample.cs](../examples/CertifiedRemeshExample.cs) |
| QEM simplification & certified deviation | `g3.Reducer`, `gs.PartitionedReducer`, `gs.MeshEnvelope` | In-place (`PartitionedReducer`: new mesh) | [SimplificationExample.cs](../examples/SimplificationExample.cs) |
| Quad-dominant & pure-quad remeshing | `gs.QuadRemesher`, `g3.DPolyMesh`, `g3.PolyMeshIO` | New `DPolyMesh` | [QuadRemeshExample.cs](../examples/QuadRemeshExample.cs) |
| Subdivision surfaces (Catmull-Clark, Loop) | `gs.CatmullClarkSubdivision`, `gs.LoopSubdivision`, `gs.SubdivisionBoundaryMode` | New mesh | [SubdivisionExample.cs](../examples/SubdivisionExample.cs) |
| Surface smoothing | `g3.MeshIterativeSmooth`, `g3.LaplacianMeshSmoother` | In-place | [SmoothingExample.cs](../examples/SmoothingExample.cs) |
| Handle-based deformation | `g3.ArapMeshDeformer`, `g3.BiharmonicMeshDeformer`, `g3.LaplacianMeshDeformer` | New (`ArapMeshDeformer`, `BiharmonicMeshDeformer`: `Compute(...).Mesh`) / in-place (`LaplacianMeshDeformer.SolveAndUpdateMesh`) | [DeformationExample.cs](../examples/DeformationExample.cs) |
| Skin weights for given bones, bending by them | `g3.MeshSkinWeights` | New (`BoneIndex`, `Weight`; `Deform`: new mesh) | [SkinWeightsExample.cs](../examples/SkinWeightsExample.cs) |
| Plane cut & cap | `g3.MeshPlaneCut` | In-place | [PlaneCutExample.cs](../examples/PlaneCutExample.cs) |
| Plane cut of a solid into two closed solids | `gs.SolidPlaneCut` | New meshes | [SolidPlaneCutExample.cs](../examples/SolidPlaneCutExample.cs) |


---

## Isotropic Remeshing (`Remesher`, `RemesherPro`)

Makes triangles of one size. It changes the mesh in place.

- Start with `GuardedRemesh`. On 3129 clean Thingi10K models it gave a clean result on 97.5 %, the plain defaults on 56.8 %.
- No setting repairs a broken input or promises a clean result. Check with `MeshRobustRepair.NotCleanReason`.
- Thin parts can be eaten away. Read `report.Loss.SurfaceLost`; it is set only above 25 % loss, so look at `VolumeRatio` too.
- On large open models the guarded call can take over 20 s ([#4171](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/4171)).

With `Remesher` itself, hold borders and creases and loop until few edges change:

```csharp
using g3;

var remesher = new Remesher(mesh);
remesher.SetTargetEdgeLength(0.02 * mesh.CachedBounds.DiagonalLength);
remesher.SetProjectionTarget(MeshProjectionTarget.Auto(mesh));
MeshConstraintUtil.PreserveBoundaryAndFeatures(remesher, creaseAngle: 40);
MeshConstraintUtil.PinSharpVertices(remesher, minAngleDeficit: 75);
remesher.PreventNormalFlips = true;
remesher.ApplySafePreset();
for (int i = 0; i < 50; ++i) {
    remesher.BasicRemeshPass();
    if (remesher.ModifiedEdgesLastPass < 0.15 * mesh.EdgeCount)
        break;      // also stop for good if InvertingPassesRejected > 0
}
```

`RemeshQualityPass` is an optional step afterwards that raises the smallest angles. It promises no quality floor.

```csharp
using gs;

var pass = new RemeshQualityPass(remeshed, input) { MaxDeviation = 0.005 * input.CachedBounds.DiagonalLength };
RemeshQualityResult r = pass.Compute();
```

Full text: [Remeshing reference](remeshing-reference.md#isotropic-remeshing-remesher-remesherpro).

---

## Certified Remeshing (`CertifiedRemesher`)

For a clean closed input it returns a new mesh with a proven shape: same topology and within `MaxBallRadius` both ways.

- Only the status `Certified` carries this guarantee. Creases below about 45 degrees end `Uncertified`.
- Cost: about 160 to 210 µs per output vertex on smooth inputs.

```csharp
using g3;

var remesher = new CertifiedRemesher { MaxBallRadius = 0.1 };
remesher.Compute(mesh);
DMesh3 result = remesher.Status == CertifiedRemesher.ResultStatus.Certified ? remesher.Result : null;
```

Full text: [Remeshing reference](remeshing-reference.md#certified-remeshing-certifiedremesher).

---

## Mesh Simplification (`Reducer`, `PartitionedReducer`, `MeshEnvelope`)

`Reducer` removes triangles in place.

- For a clean result from a clean input set `PreventSelfIntersections = true`.
- `MaxDeviation` bounds the distance from the result to the input. Add `MaxDeviationTwoSided` to keep thin walls from losing pieces; the reduction then stops above the target.
- Without a bound, strong reductions of thin walls can lose large pieces (over 5 % of the diagonal on 34 of 180 models at a tenth of the triangles).
- With a two-sided bound, expect over 20 s from about 200,000 triangles on some models.

```csharp
using g3;

var reducer = new Reducer(mesh) {
    MaxDeviation = 0.01,
    PreventSelfIntersections = true
};
reducer.ReduceToTriangleCount(1000);
```

`MeshEnvelope` answers exactly whether a triangle stays within a distance of a reference mesh:

```csharp
var envelope = new MeshEnvelope(reference, 0.01);
bool inside = envelope.Status == EnvelopeStatus.Ready
    && envelope.ContainsTriangle(a, b, c);
```

Full text: [Simplification, quads and subdivision reference](simplification-and-quads-reference.md#mesh-simplification-reducer-partitionedreducer-meshenvelope).

---

## Quad Remeshing (`QuadRemesher`, `DPolyMesh`)

**Experimental** (`G3EXP004`). Turns a manifold triangle mesh into a new `DPolyMesh`, mostly quads with some other faces.

- `TargetEdgeLength` is required.
- Check the status: `NoFaces` means no usable result, eg a closed input whose result stays open.
- The faces depend on the vertex and triangle numbering of the input.

Full text: [Simplification, quads and subdivision reference](simplification-and-quads-reference.md#quad-remeshing-quadremesher-dpolymesh).

---

## Subdivision Surfaces (`CatmullClarkSubdivision`, `LoopSubdivision`)

Returns a new, finer mesh; creases can be marked with `SetCrease`.

- Subdivision does not check for crossings. On thin walls or narrow gaps even one step can return `Success` with a surface that crosses itself.
- Non-manifold edges and bowtie vertices are refused.

Full text: [Simplification, quads and subdivision reference](simplification-and-quads-reference.md#subdivision-surfaces-catmullclarksubdivision-loopsubdivision).

---

## Surface Smoothing

`MeshIterativeSmooth` smooths in place step by step. `LaplacianMeshSmoother` solves one global system with soft constraints.

Full text: [Deformation, cutting and splines reference](deformation-and-cutting-reference.md#surface-smoothing).

---

## Handle-Based Deformation

Move some vertices, the rest follows. Use `ArapMeshDeformer` for bends and twists, `BiharmonicMeshDeformer` for small smooth changes.

- Read `Status`: large bends often end with `MaxIterations` (33 % of such solves on 100 Thingi10K models).
- There is no contact term. The surface often crosses itself (about half of the one-step motions on a Thingi10K sample). Set `Options.CheckSelfIntersections`, or `BacktrackToClean` to get a clean smaller motion.

Full text: [Deformation, cutting and splines reference](deformation-and-cutting-reference.md#handle-based-deformation).

---

## Skin Weights for Bones (`MeshSkinWeights`)

**Experimental** (`G3EXP003`). Gives each vertex up to four bone weights, for game engines.

- A vertex can end up on the wrong limb without any warning (6 of 20 test figures). Look at the bent mesh.
- Missing `BoneGroups` and trunk `BoneAreas` are derived from `Bones` when the skeleton shows a trunk with two separated limb pairs (`DerivedBoneGroups`, `DerivedBoneAreaIndices`, `DerivedHintsReason`); pass your own hints (or an all-zero `BoneGroups` to opt out) when needed.

Full text: [Deformation, cutting and splines reference](deformation-and-cutting-reference.md#skin-weights-for-bones-meshskinweights).

---

## Plane Cutting (`MeshPlaneCut`)

For a closed solid use `SolidPlaneCut`; it returns two closed halves. `MeshPlaneCut` is for open meshes and edits in place.

- After `MeshPlaneCut.FillHoles()` read `CutDefects`: `true` does not mean the half is clean.
- To cut with several planes into pieces that fit, use one `ExactMeshPartition`, not one cut after the other.
- Parts thinner than about 1e-6 of the diagonal may be dropped or refused.

Full text: [Deformation, cutting and splines reference](deformation-and-cutting-reference.md#plane-cutting-meshplanecut).

---

## Approximate Convex Decomposition (`MeshConvexDecomposition`)

Splits a clean closed solid into convex hulls. A broken input is refused with `NotCleanInput`; repair it first. `BudgetExceeded` means the pieces are a best effort.

Full text: [Deformation, cutting and splines reference](deformation-and-cutting-reference.md#approximate-convex-decomposition-meshconvexdecomposition).

---

## 3D Parametric Splines and Rail Sweeps

`NURBSCurve3` and `CatmullRomCurve3` are the curves. `RailSweepGenerator` sweeps a profile along one.

Full text: [Deformation, cutting and splines reference](deformation-and-cutting-reference.md#3d-parametric-splines-and-rail-sweeps).

---

## End-to-End Showcase

- [Showcase B: Lightweight Bracket with Gyroid Infill & Certified LOD](showcases/lightweight-part.md) combines parametric `ExactMesh` CSG, inward `MeshMiteredOffset` shell construction, Gyroid `TpmsLattice` infill, `MeshTetrahedralization`, crease-preserving `QuadRemesher` (`PolyMeshIO` OBJ/PLY), and `Reducer` decimation certified with `MeshHausdorffDistance` and `MeshEnvelope`.
