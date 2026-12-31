# Contouring, Offset Surfaces, Lofting & TPMS Lattices

This guide covers implicit iso-surface extraction (`MarchingCubes`, `DualContouring`, `MarchingCubesPro`), certified Euclidean mesh offsetting (`MeshOffset`), feature-preserving mitered offsetting and open-sheet thickening (`MeshMiteredOffset`), contour lofting (`ContourLoft`, `ContourLoftStack`), and triply periodic minimal surface lattices (`TpmsLattice`).


---

## Common tasks

The samples assume `using g3; using gs;` and a closed `DMesh3 mesh` of your own.

| I want to | Go to |
|---|---|
| Make a shell or inset at a fixed distance | [Offset a solid](#offset-a-solid) |
| Hollow a closed solid | [Hollow a part](#hollow-a-part) |
| Offset and keep flat faces and sharp corners, or thicken a sheet | [Mitered offset](#mitered-offset-and-thickening) |
| Turn a distance function into a mesh | [Iso-surface](#mesh-a-distance-function) |
| Fill a part with a gyroid or another lattice | [Lattice](#lattice) |
| Make a surface from stacked outlines | [Loft](#loft-between-two-outlines) |
| Cut a part into layers, or find overhangs | [Slice](#slice-and-find-overhangs) |

### Offset a solid

A positive distance grows the solid, a negative one shrinks it.
The mesh must be closed, and [GLB files often load open](file-formats.md#glb-meshes-are-often-open).

```csharp
var offset = new MeshOffset(mesh, 0.1) { RelativeCellSize = 0.35 };
if (offset.Compute())
    Console.WriteLine($"{offset.Result.TriangleCount} triangles");
else
    Console.WriteLine($"offset failed: {offset.Error}");
```

After a false `Compute()`, `Error` says why, and `ResultStatus` (`MeshOffset.Status`) is the same as a value. On `NotClosed`, or an `InvalidInput` for an overlap, repair the mesh first ([Repair a broken file](repair-and-wrapping.md#repair-a-broken-file)). Repair changes nothing for a shell inside another of the same orientation: remove the inner shell, or reverse it (`ReverseOrientation`) if it is meant as a hollow space. More: [certified mesh offset](#certified-mesh-offset-meshoffset).

### Hollow a part

Subtract a certified inward offset from the closed solid. Check `Compute()` and `BandCertified` separately before taking the difference (and check `ExactMeshBoolean.Error` if the boolean refuses):

```csharp
double w = 0.1;   // wall thickness
var inner = new MeshOffset(mesh, -w) { RelativeCellSize = 0.35 };
if (!inner.Compute()) {
    Console.WriteLine($"offset failed: {inner.Error}");
} else if (!inner.BandCertified) {
    Console.WriteLine($"inner wall is not certified (deviation {inner.BandDeviation}); try a smaller RelativeCellSize");
} else {
    var hollow = new ExactMeshBoolean(mesh, inner.Result, ExactMeshBoolean.Operations.Difference);
    if (!hollow.Compute()) {
        Console.WriteLine($"difference failed: {hollow.Status}: {hollow.Error}");
    } else if (!hollow.RoundingClean) {
        Console.WriteLine("not clean after rounding");
    } else {
        Console.WriteLine($"{hollow.Result.TriangleCount} triangles");
    }
}
```

For flat faces and sharp corners, see [Mitered offset](#mitered-offset-and-thickening) and use `Mode = MeshMiteredOffset.OffsetModes.Inward` with a positive `Distance`.

### Mitered offset and thickening

Experimental: it needs `#pragma warning disable G3EXP005`. For an open sheet use `Mode = ...DoubleSided`.

```csharp
#pragma warning disable G3EXP005
var mitered = new MeshMiteredOffset {
    Mesh = mesh, Mode = MeshMiteredOffset.OffsetModes.Outward, Distance = 0.1
};
mitered.Compute();
```

More: [mitered offset](#feature-preserving-mitered-offset-meshmiteredoffset).

### Mesh a distance function

`DualContouring` keeps sharp edges. `MarchingCubes` is the plain choice.

```csharp
var dc = new DualContouring {
    Implicit = shape,                 // your BoundedImplicitFunction3d, negative inside
    Bounds = shape.Bounds(),
    CellSize = 0.25,
    InsideIsLess = true
};
dc.Generate();
DMesh3 surface = dc.Mesh;
```

More: [`DualContouring`](#dualcontouring), [`MarchingCubes`](#marchingcubes--marchingcubespro).

### Lattice

```csharp
var lattice = new TpmsLattice {
    Type = TpmsType.Gyroid, Style = TpmsStyle.Sheet, CellSize = 1.0, VolumeFraction = 0.3,
    Box = new AxisAlignedBox3d(Vector3d.Zero, new Vector3d(2, 2, 2))
};
lattice.Compute();
```

More: [TPMS lattices](#tpms-lattices-tpmslattice).

### Loft between two outlines

`lower` and `upper` are closed outlines as lists of points, in parallel planes.

```csharp
var loft = new ContourLoft { Caps = true };
var lofted = loft.Compute(lower, upper);
```

More: [contour lofting](#contour-lofting-contourloft-contourloftstack).

### Slice and find overhangs

```csharp
var slicer = new MeshSlicer(mesh) { SliceDirection = Vector3d.AxisZ, SliceCount = 8 };
slicer.Compute();

var overhangs = new OverhangAnalysis(mesh) { BuildDirection = Vector3d.AxisZ, MaxOverhangDegrees = 45 };
overhangs.Compute();
```

More: [slicing and overhangs](#multi-plane-slicing-and-overhang-analysis-meshslicer-overhanganalysis).


---

## Choosing a Contouring or Offset Class

| Goal | Recommended class | Key characteristics |
|---|---|---|
| Closed iso-surface with vertices on grid edges, deterministic in parallel | `g3.MarchingCubes` | Ordered slab batching (parallel matches serial bit-for-bit); no dense-array limit |
| Iso-surface preserving sharp edges and corners (QEF vertices), sparse or adaptive | `g3.DualContouring` | Exact Hermite bisection by default, intersection-free face fans, exact self-intersection resolution |
| Surface-following iso-surface from seed points only | `gs.MarchingCubesPro` | `GenerateContinuation` visits only cells near the surface (maintained for bug fixes only) |
| Certified Euclidean offset or inset of a closed, clean mesh | `gs.MeshOffset` | Dual contouring of exact distance field, proven band (`BandCertified`), sharp creases, exact self-intersection check |
| Sharp-feature mitered offset / inset or double-sided open CAD sheet thickening | `gs.MeshMiteredOffset` | Exact arrangement/winding union of per-face prisms, miter/bevel wedges and clipped corner polyhedra; keeps planar faces planar with low triangle count |
| Simple voxelized SDF offset of a mesh | `g3.MeshSignedDistanceGrid` + `g3.MarchingCubes` | Regular-grid offset ([OffsetSurfaceExample.cs](../examples/OffsetSurfaceExample.cs)); no certified enclosure |
| Triangulated loft between two or more planar slice contours | `g3.ContourLoft`, `g3.ContourLoftStack` | Optimal triangulated bands, optional slope admissibility, branching/merging stacks, exact self-intersection check |
| Wall around a level set, thinner than a grid cell (shell, sheet) | `g3.TwoLevelMarchingTetrahedra` | Both sides kept at any thickness, no self-intersections by construction, node values only; about 2.5x the triangles of marching cubes |
| TPMS lattice (gyroid, Schwarz P/D, Neovius, I-WP, Lidinoid) | `g3.TpmsLattice` | Sheet or skeletal solid in a box or closed mesh domain, graded/hybrid cells, certified clean |


---

## `MarchingCubes` & `MarchingCubesPro`

Meshes a function (`BoundedImplicitFunction3d`). Parallel and serial runs give the same output.

- A surface through grid corners leaves very thin triangles, so a plain sphere can report `degenerate triangles`. Check with `NotCleanReason` and repair if you need a clean mesh.
- `MarchingCubesPro` only visits cells near the surface and is maintained for bug fixes only.

Full text: [Contouring, lofting and lattices reference](contouring-reference.md#marchingcubes--marchingcubespro).

---

## `DualContouring`

Like marching cubes, but keeps sharp edges and corners on a coarser grid.

- For a distance field set `InsideIsLess`, else the solid comes out inside out.
- `ResolveSelfIntersections` is on by default; read `SelfIntersectionFree`.

Full text: [Contouring, lofting and lattices reference](contouring-reference.md#dualcontouring).

---

## Certified Mesh Offset (`MeshOffset`)

Offsets or insets a closed, clean mesh. Every output point is proven within a band of the asked distance.

- Read `BandCertified`, not only the status.
- Half the cell costs up to about 4 times the time. A million triangles and more take a long time.
- Parts of the offset thinner than about a cell can be missing; `SurfaceComplete` and `MissingBound` say so. If one is farther than the distance from the result, `Compute()` returns false (`LargePartMissing`). Below about 0.02 cells check `MissingThinPoints == 0`.
- `NotResolved` does not mean the part is gone; use `SuggestedCellSize`.
- Overlapping or nested solids are refused. Resolve them with `ExactMeshBoolean.Resolve`, and repair broken or open meshes first.
- A closing (dilate, then erode) loses sharp acute edges by about `h / (2 tan θ)`, with `h` the cell of the erosion and θ the half angle.

Full text: [Offset reference](offset-reference.md#certified-mesh-offset-meshoffset).

---

## Feature-Preserving Mitered Offset (`MeshMiteredOffset`)

**Experimental** (`G3EXP005`). Keeps flat faces flat and edges sharp, with few triangles. `Outward` and `Inward` need a closed solid; `DoubleSided` thickens an open sheet.

- `MiterLimit` (default 4) clips long sharp corners.
- Degenerate or sliver input triangles are refused.
- Very small distances, about 1e-9 to 3e-5 of the diagonal depending on the shape, can be refused.
- An inset that eats the whole solid is a success with status `Empty`.
- A sharp part with a distance above its local size can take very long; `MaxPieces` turns that into a refusal.
- It does not close holes. Use `MeshRobustRepair` or `MeshAlphaWrap` for that.

Full text: [Offset reference](offset-reference.md#feature-preserving-mitered-offset-meshmiteredoffset).

---

## Contour Lofting (`ContourLoft`, `ContourLoftStack`)

Builds a surface between outlines in parallel planes. `ContourLoft` joins two outlines, `ContourLoftStack` a whole stack with holes and branches. Set `CapEnds = true` for a closed solid.

Full text: [Contouring, lofting and lattices reference](contouring-reference.md#contour-lofting-contourloft-contourloftstack).

---

## TPMS Lattices (`TpmsLattice`)

Fills a box or a closed mesh with a gyroid or another periodic lattice. `Ok` means closed, manifold and free of crossings.

- A sheet wall needs about two cells. For thinner walls, plain constant-fraction sheets fall back automatically to `TwoLevelMarchingTetrahedra` when marching cubes fails acceptance; set `TwoLevelSheet = true` to force it directly.
- `NotResolved` means: raise `Divisions` (or use a thicker wall / smaller `CellSize` when more than `512` divisions would be needed).

Full text: [Contouring, lofting and lattices reference](contouring-reference.md#tpms-lattices-tpmslattice).

---

## Walls Thinner Than a Cell (`TwoLevelMarchingTetrahedra`)

For walls and shells thinner than about two grid cells. Gives about 2.5 times the triangles of marching cubes.

Full text: [Contouring, lofting and lattices reference](contouring-reference.md#walls-thinner-than-a-cell-twolevelmarchingtetrahedra).

---

## Multi-Plane Slicing and Overhang Analysis (`MeshSlicer`, `OverhangAnalysis`)

Cuts a mesh into outlines at many heights, and finds the faces a printer would need supports for.

Full text: [Contouring, lofting and lattices reference](contouring-reference.md#multi-plane-slicing-and-overhang-analysis-meshslicer-overhanganalysis).
