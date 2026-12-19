# Tutorial 5 — Voxels, Winding Numbers, and Solidify

*Part 5 of 8 · Previous: [Tutorial 4](04-booleans-and-offsets.md) · Next: [Tutorial 6](06-implicit-modeling-and-lattices.md) · [Tutorials Index](README.md) · Compiled Example: [Tutorial05VoxelsWindingAndSolidifyExample.cs](../../examples/Tutorial05VoxelsWindingAndSolidifyExample.cs)*

This tutorial revisits [3D Bitmaps & Winding Numbers (2017)](http://www.gradientspace.com/tutorials/2017/12/14/3d-bitmaps-and-minecraft-meshes) and compares manual `Bitmap3` voxel meshing against adaptive exact dual contouring with `MeshWindingNumberSolidify` and `MeshRobustRepair.CheckInsideOut`.

**Audience:** Users converting cracked, self-intersecting, nested, or inverted meshes into closed solids without losing sharp corners or swallowing cavities.

**Outcomes:**
- Replace stair-stepped `Bitmap3` + `VoxelSurfaceGenerator` quad soups with closed, Hermite-snapped solids via `MeshWindingNumberSolidify`.
- Understand Nonzero nesting vs. `NestingAmbiguous` refusal (`MinVolumeIoU`), and `InputNotClean` when inputs are broken soups.
- Handle `EmptyResult` thin-feature refusals and flip inside-out hollow bodies safely with `MeshRobustRepair.CheckInsideOut`.

---

## 1. Cracked & Overlapping Shells (`Bitmap3` vs. `MeshWindingNumberSolidify`)

### Then: Winding-Number Bitmaps and Block Surfaces

In `1.0.324`, turning an open self-intersecting soup into a watertight volume meant probing `DMeshAABBTree3.WindingNumber(p)` at every voxel center in a dense `Bitmap3` and emitting exposed quad faces with `VoxelSurfaceGenerator`.

Because box faces rarely align with the voxel grid (`CellSize = 0.1`), `CreateCrackedOverlappingBlocks` (`118` triangles, `4` open boundary edges, exact union volume `2.4375`) stair-steps into `2,296` triangles with volume `2.3400` (`4.00 %` error, Hausdorff `0.070986`) and `'not closed'` status:

<!-- snippet: Tutorial05VoxelsWindingAndSolidifyExample.cs#t05_classic_bitmap_voxel -->
```csharp
var brokenTree = new DMeshAABBTree3(broken, autoBuild: true);
AxisAlignedBox3d bounds = broken.CachedBounds;
bounds.Expand(cellSize);
Vector3d gridOrigin = bounds.Min + 0.5 * cellSize * Vector3d.One;
int nx = (int)Math.Ceiling(bounds.Width / cellSize);
int ny = (int)Math.Ceiling(bounds.Height / cellSize);
int nz = (int)Math.Ceiling(bounds.Depth / cellSize);

var bitmap = new Bitmap3(new Vector3i(nx, ny, nz));
for (int k = 0; k < nz; ++k) {
    for (int j = 0; j < ny; ++j) {
        for (int i = 0; i < nx; ++i) {
            Vector3d p = gridOrigin + cellSize * new Vector3d(i, j, k);
            if (brokenTree.WindingNumber(p) > 0.5)
                bitmap.Set(new Vector3i(i, j, k), true);
        }
    }
}

var voxGen = new VoxelSurfaceGenerator {
    Voxels = bitmap,
    SkipInteriorFaces = true,
    CapAtBoundary = true
};
voxGen.Generate();
DMesh3 voxelMesh = voxGen.Meshes[0];
MeshTransforms.Scale(voxelMesh, cellSize);
MeshTransforms.Translate(voxelMesh, gridOrigin);
```
<!-- /snippet -->

### Now: Adaptive Exact Dual Contouring (`MeshWindingNumberSolidify`)

`MeshWindingNumberSolidify` evaluates the winding field adaptively near the surface (`Adaptive = true`, `UseExactWinding = true`) instead of probing a dense voxel grid, solving dual-contouring QEFs on projected surface normals:

<!-- snippet: Tutorial05VoxelsWindingAndSolidifyExample.cs#t05_modern_solidify -->
```csharp
var solidify = new MeshWindingNumberSolidify(broken) {
    CellSize = cellSize,
    Adaptive = true,
    UseExactWinding = true,
    CleanupResult = true,
    ComputeTopologyCertificate = true
};
if (!solidify.Compute() || solidify.Result == null)
    throw new InvalidOperationException("Solidify failed: " + solidify.ResultReason);
DMesh3 solidMesh = solidify.Result;
```
<!-- /snippet -->

At the same `CellSize = 0.1`, `CleanupResult = true` simplifies the exact contour to `28` closed clean triangles (`0` self-intersections), volume `2.437500` (`5.429e-12 %` error), and Hausdorff `2.730e-04`. Because the input itself is cracked and overlapping, `TopologyCertificateStatus` honestly reports `InputNotClean` (and post-processing disables `TopologyCertified`; turn off `CleanupResult` and `ReduceTolerance` for a `Certified` contour on clean inputs).

| Route on Cracked Overlapping Union (`V = 2.4375`) | Triangles | Clean & Closed | Volume (Error) | Hausdorff to Exact |
|---|---|---|---|---|
| `Bitmap3` + `VoxelSurfaceGenerator` (`h = 0.1`) | `2,296` | `'not closed'` | `2.3400` (`4.00 %`) | `0.070986` |
| `MeshWindingNumberSolidify` (`Adaptive`, `UseExactWinding`) | `28` | `""`, `0` SI (`CertStatus = InputNotClean`) | `2.437500` (`5.429e-12 %`) | `2.730e-04` |

---

## 2. Nested Shells and `NestingAmbiguous` Refusal

`MeshWindingNumberSolidify` follows the Nonzero winding rule: an inward cavity shell inside an outward shell subtracts volume cleanly (`OuterVol = 8.0000`, `InnerVol = 4.291016`, hollow `3.708984`, error `4.514e-12 %`, `ProperFlipped = 0`).

When an *outward* inner shell fills more than half (`53.64 %`) of its outward outer enclosure, the nonzero rule merges both into a solid (`V = 8.0000`), whereas the parity reading flips the inner shell into a cavity (`Flipped = 1`, `V = 3.708984`). Because their volume IoU drops below `min(MinVolumeIoU, 0.5) = 0.5` (default `MinVolumeIoU = 0.99`), `MeshWindingNumberSolidify` fails closed with `NestingAmbiguous`:

<!-- snippet: Tutorial05VoxelsWindingAndSolidifyExample.cs#t05_nested_shells -->
```csharp
var properSolidify = new MeshWindingNumberSolidify(properInput) {
    CellSize = cellSize,
    Adaptive = true,
    UseExactWinding = true
};
bool properOk = properSolidify.Compute();

var ambiguousSolidify = new MeshWindingNumberSolidify(ambiguousInput) {
    CellSize = cellSize,
    Adaptive = true,
    UseExactWinding = true
};
bool ambiguousOk = ambiguousSolidify.Compute();
```
<!-- /snippet -->

---

## 3. Thin-Plate Refusal and Inside-Out Hollow Repair

### EmptyResult on Sub-Cell Thin Foils

Solidifying a closed box thinner than the grid (`z = 0.005` at `CellSize = 0.25`) cannot resolve the sheet and fails closed with `EmptyResult` (`"result empty: input thinner than the cell size"`).

### Preserving Cavities on Inverted Bodies (`CheckInsideOut`)

If an entire hollow body has inverted triangle orientation, default `MeshRobustRepair` treats the body as `InputReversedAsAWhole = false` (`64.2500` solid volume, absorbing the inverted cavity). Setting `CheckInsideOut = true` detects the negative total winding, flips the whole assembly cleanly (`InputReversedAsAWhole = true`), and preserves the exact hollow volume `63.2500`:

<!-- snippet: Tutorial05VoxelsWindingAndSolidifyExample.cs#t05_refusal_and_insideout -->
```csharp
var coarseSolidify = new MeshWindingNumberSolidify(foil) { CellSize = 0.25 };
bool foilOk = coarseSolidify.Compute();
string foilReason = coarseSolidify.ResultReason;

var repairDefault = new MeshRobustRepair(defaultInputCopy);
bool defaultOk = repairDefault.Apply();

var repairChecked = new MeshRobustRepair(checkedInputCopy) { CheckInsideOut = true };
bool checkedOk = repairChecked.Apply();
```
<!-- /snippet -->

![Comparison of Bitmap3 voxelization, MeshWindingNumberSolidify exact dual contouring, and nested cavity cutaway](assets/t05-voxels-vs-solidify.png)

---

## See Also

- [Repair, Solidification & Wrapping Guide](../repair-and-wrapping.md)
- [Contouring, Offset Surfaces, Lofting & TPMS Guide](../contouring-and-offsets.md)
- [Operations Guide & Master Index](../../OPERATIONS.md)
- ["Then and Now" Tutorials Index](README.md)
