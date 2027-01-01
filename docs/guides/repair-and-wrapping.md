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

---

## Fix small faults, keep the triangles

For a mesh that is mostly good. The result can still be open or cross itself, so check it.

```csharp
var repair = new MeshAutoRepair(new DMesh3(mesh)) { PostRepairCleanup = true };
repair.Apply();
DMesh3 repaired = repair.Mesh;
```

More: [`MeshAutoRepair`](#meshautorepair--meshpostrepaircleanup).

---

## Fill holes

```csharp
foreach (EdgeLoop loop in new MeshBoundaryLoops(mesh).Loops.ToArray()) {
    var fill = new AutoHoleFill(mesh, loop);
    if (!fill.Apply())
        Console.WriteLine($"hole left open: {fill.FailureReason}");
}
```

This changes `mesh`. `AutoHoleFill` already tries the three fillers; if it returns `false`, use `MeshRobustRepair` ([Repair a broken file](#repair-a-broken-file)). More: [which filler for which hole](#hole-filling).

---

## Check a mesh

```csharp
string problem = MeshRobustRepair.NotCleanReason(mesh);   // "" means closed, manifold, no crossing
```

More: [validating cleanliness](#validating--checking-mesh-cleanliness).

---

## Rebuild a triangle soup

Makes a new closed surface from overlapping or loose parts. Details smaller than a grid cell are lost.

```csharp
var solidify = new MeshWindingNumberSolidify(mesh) { GridResolution = 96 };
if (solidify.Compute()) {
    DMesh3 solid = solidify.Result;
}
```

More: [`MeshWindingNumberSolidify`](#meshwindingnumbersolidify).

---

## Wrap a mesh or point cloud

A closed surface that encloses the input. The default follows the shape down to about a fiftieth of the diagonal. For a solid block around a body with openings set `RelativeAlpha = 20, RelativeOffset = 600`.

```csharp
var wrap = new MeshAlphaWrap(mesh);
if (wrap.Compute()) {
    DMesh3 shell = wrap.Result;
}
```

More: [`MeshAlphaWrap`](#meshalphawrap).

---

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

`MeshAutoRepair` fixes small faults and keeps your triangles. The cleanup step after it is optional and off by default.

Full text: [Repair reference](robust-repair-reference.md#meshautorepair--meshpostrepaircleanup).

---

## `MeshRobustRepair`

Rebuilds a broken mesh into a clean solid. `Apply()` returns `true` only for a mesh that passes the clean check.

- Clean does not mean the right shape. Read `ResultLosses`, and use `MarkLostSurface` or `MeasureFilledSpace` if shape matters.
- It refuses when more than the allowed share of the surface would be lost (`MaxLostSurfaceShare`).
- For files with wide openings, `WrapInput` returns a solid around the file instead.

### Known limits where `Apply()` is `true`

Both can give a wrong shape; look at results that matter.

- **A narrow gap filled, or a lid on an open shell, without any mark.** The grid of the solidify step closes what is narrower than a cell, eg slots of 0.14 % of the diagonal, and a bowl of one sheet comes back as a solid with a flat top. `AddedSurfaceShare` (with `MeasureAddedSurface = true`) shows a lid as new surface. A filled gap has no sure sign ([#3719](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/3719)).
- **Only a thin skin, with most of the solid missing** (up to 98 % on a built case, 73 to 89 % on two web files). The alpha wrap got in through openings wider than alpha. The result is marked `EnclosedSpace` in `ResultLosses`; the mark also appears on usable results around enclosed air, eg a lampshade (all 5 marks among 16 wraps of random web models). Check marked results, or set `RefuseWrapMissingVolume = true` to refuse them ([#3494](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/3494)).

Full text: [Repair reference](robust-repair-reference.md#meshrobustrepair).

---

## Hole Filling

Fills one hole or all holes of an open mesh. Check the result: a fill can cross the mesh beside the hole.

Full text: [Hole filling and wrapping reference](filling-and-wrapping-reference.md#hole-filling).

---

## `MeshWindingNumberSolidify`

Builds a closed solid from a broken mesh by asking for each point how often the surface winds around it.

Full text: [Hole filling and wrapping reference](filling-and-wrapping-reference.md#meshwindingnumbersolidify).

---

## `MeshAlphaWrap`

Wraps a mesh or point cloud in a closed surface from outside. Gaps narrower than about twice alpha are closed; the offset adds volume.
With `MeasureLostSurface = true`, `LostSurfaceShare` says how much of the visible shape was closed over and `LostSurface` whether that is worth a look. Which alpha is right depends on the purpose, see [Choosing alpha](filling-and-wrapping-reference.md#choosing-alpha).

Full text: [Hole filling and wrapping reference](filling-and-wrapping-reference.md#meshalphawrap).

---

## `PassageWrap` (Clearance-Certified Wrapping)

A wrap that keeps a bore or passage open and checks that it is.

Full text: [Hole filling and wrapping reference](filling-and-wrapping-reference.md#passagewrap-clearance-certified-wrapping).

---

## Validating & Checking Mesh Cleanliness

`MeshRobustRepair.NotCleanReason(mesh)` returns `""` for a closed, manifold mesh without crossings or degenerate triangles. `FindDefects(mesh)` lists all faults.

Full text: [Hole filling and wrapping reference](filling-and-wrapping-reference.md#validating--checking-mesh-cleanliness).
