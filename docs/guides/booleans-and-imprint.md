# Booleans & Surface Imprinting

Combine, cut and split solids exactly. Find your task, copy the sample, then check the result.

The samples assume `using g3; using gs;` and meshes of your own, for example `a` and `b` (closed solids) and `sheet` (an open
cutting surface).

| I want to | Go to |
|---|---|
| Unite, subtract or intersect two solids | [Two solids](#unite-subtract-or-intersect-two-solids) |
| Do it with downloaded or damaged files | [Imperfect files](#imperfect-or-downloaded-files) |
| Combine many bodies at once | [Many bodies](#many-bodies-at-once) |
| Know whether I can trust the result | [Check the result](#check-the-result) |
| Cut with a surface that is not closed | [Cutting sheet](#cut-with-an-open-surface) |
| Chain several operations | [Chains](#chain-several-operations) |
| Keep face ids or find the input of each triangle | [Face ids](#keep-face-ids) |
| Only cut the lines into a surface | [Imprint](#imprint-without-removing-anything) |
| Split a solid with planes, or into materials | [Materials and pieces](#split-into-materials-or-pieces) |
| Sum two shapes, or sweep a tool along a path | [Sum and sweep](#minkowski-sum-and-swept-volume) |

---

## Unite, subtract or intersect two solids

```csharp
var op = new ExactMeshBoolean(a, b, ExactMeshBoolean.Operations.Difference);   // a minus b
if (op.Compute() && op.RoundingClean) {
    DMesh3 result = op.Result;
} else {
    Console.WriteLine($"{op.Status}: {op.Error}");
}
```

`Union` and `Intersection` work the same way. Both inputs must be closed, with triangles that face outward. An open input is
refused (`OpenInput`). A part stored inside out that would be lost is refused too
(`InsideOutInput`, [details](booleans-options.md#input-orientation--open-meshes)). The inputs are not changed.

More: [inputs, rounding, budgets and limits](booleans-options.md).

## Imperfect or downloaded files

`SolidBooleanPipeline` takes files with holes or flipped triangles, repairs them only if it has to, and can reduce the result.

```csharp
var pipeline = new SolidBooleanPipeline(a, b, ExactMeshBoolean.Operations.Union);
if (pipeline.Compute() && pipeline.Report.ResultKind == SolidBooleanResultKind.Solid) {
    DMesh3 solid = pipeline.Result;
} else {
    Console.WriteLine($"{pipeline.Status}: {pipeline.Error} ({pipeline.Report.ResultKind})");
}
```

If `pipeline.Report.RepairVolumeNotConfirmed` is set, look at the result before you use it.

To see what is wrong with the inputs without computing, call `pipeline.Diagnose()`.

More: [the pipeline guide](booleans-pipeline.md).

## Many bodies at once

```csharp
var union = new ExactMeshBoolean(meshes, ExactMeshBoolean.Operations.Union);
var atLeastTwo = new ExactMeshBoolean(meshes, ExactMeshBoolean.AtLeast(2));

// one body against many, each on its own
DMesh3[] pockets = ExactMeshBoolean.DifferenceEach(part, tools);
```

For many bodies that overlap each other heavily, a tree of pairwise unions can be faster:
[one call or a tree](booleans-options.md#union-of-many-overlapping-bodies-one-call-or-a-tree).

## Check the result

`Status` says whether there is a result, `RoundingClean` whether rounding left a defect. For a full check of the mesh:

```csharp
string problem = MeshRobustRepair.NotCleanReason(op.Result);   // "" means closed, manifold, no crossing
```

Solids that only touch at an edge or a corner give a valid result with vertices at one position; `op.Contacts` counts them.
`NotCleanReason` then says "self-intersections".

More: [how to validate results](booleans-options.md#validating-boolean-results-solid-workflows).

## Cut with an open surface

Give the surface the role `Sheet`. The part of the solid behind it (away from its normals) is removed.

```csharp
var cut = new ExactMeshBoolean(a, sheet, ExactMeshBoolean.Operations.Difference) {
    Roles = new List<ExactMeshBoolean.InputRole> { ExactMeshBoolean.InputRole.Solid, ExactMeshBoolean.InputRole.Sheet }
};
if (!cut.Compute())
    Console.WriteLine($"{cut.Status}: {cut.Error}");
```

The sheet must reach all the way through. If it ends inside the solid or just short of the surface, see
[cutting with surfaces](booleans-cutting.md).

## Chain several operations

`ExactMesh` rounds only once, at the end.

```csharp
DMesh3 result = ExactMesh.FromDMesh(a)
    .Difference(ExactMesh.FromDMesh(b))
    .Union(ExactMesh.FromDMesh(c))
    .Round();
```

More: [lazy chains and when eager calls are better](booleans-options.md#lazy-boolean-chains-exactmesh).

## Keep face ids

```csharp
var op = new ExactMeshBoolean(a, b, ExactMeshBoolean.Operations.Union) {
    PreserveTriangleGroups = true,   // triangle groups survive
    TrackFaceProvenance = true       // which input triangle each result triangle comes from
};
if (op.Compute()) {
    TriangleProvenance[] from = op.ResultProvenance;
}
```

More: [provenance and attribute transfer](booleans-more.md#face-provenance-triangle-groups--attribute-transfer).

## Imprint without removing anything

```csharp
var imprint = new ExactMeshImprint { Target = a, Cutter = b };   // cut the lines of b into a
if (imprint.Compute()) {
    DMesh3 split = imprint.Result;
}
```

More: [imprinting](booleans-cutting.md#exact-surface-imprinting-exactmeshimprint).

## Split into materials or pieces

```csharp
// overlapping solids -> one closed mesh per material, with shared walls (experimental)
var partition = new ExactMeshPartition(new[] { a, b });
if (partition.Compute() && partition.RoundingClean) {
    foreach (int id in partition.MaterialIds) {
        DMesh3 material = partition.ExtractMaterial(id);
    }
}

// one solid -> irregular pieces that fit together
var fracture = new SolidFracture(a, SolidFracture.RandomSeeds(a, 10, 1));
fracture.Compute();
```

More: [materials and pieces](booleans-more.md). To cut with planes, see
[`SolidPlaneCut`](deformation-and-cutting-reference.md#cutting-a-solid-solidplanecut).

## Minkowski sum and swept volume

```csharp
var sum = new ExactMeshMinkowskiSum(a, tool);   // one of the two must be convex
sum.Compute();

var sweep = new ExactMeshSweptVolume(tool, path);   // path: a list of Vector3d, or of Frame3d for a tool that turns (experimental)
sweep.Compute();
```

More: [Minkowski sum](booleans-more.md#exact-3d-minkowski-sum-exactmeshminkowskisum) and
[swept volumes](booleans-cutting.md#swept-volumes-exactmeshsweptvolume).

---

## Which class

| Goal | Use | Output |
|---|---|---|
| Union, intersection, difference, or your own rule on winding numbers | `ExactMeshBoolean` | New `DMesh3` in `Result` |
| Remove self-intersections and nested shells of one mesh | `ExactMeshBoolean.Resolve(mesh, out run)` | New `DMesh3`; `run.RoundingClean` says whether defects are left; parts that face the wrong way are turned |
| How the result's volume changes as the inputs move | [`BooleanVolumeGradient`](booleans-more.md#volume-gradient-booleanvolumegradient) | One vector per input vertex |
| Several operations with one rounding | `ExactMesh` | `Round()` |
| Imperfect inputs, a checked solid, optionally reduced | `SolidBooleanPipeline` | Solid and a `Report` |
| Cut curves into a surface, keep everything | `ExactMeshImprint` | Split target mesh |
| Very broken or open meshes, approximate result | `MeshWindingNumberBoolean` | Remeshed closed surface |

`MeshBoolean` and `MeshMeshCut` of upstream are marked `[Obsolete]`: they use fixed snap distances and are not robust. Use
`ExactMeshBoolean` and `ExactMeshImprint`.
