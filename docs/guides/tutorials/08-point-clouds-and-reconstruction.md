# Tutorial 8 — Point Clouds, Ground Filtering, and Surface Reconstruction

*Part 8 of 8 · Previous: [Tutorial 7](07-dmesh3-provenance-and-geodesics.md) · [Tutorials Index](README.md) · Compiled Example: [Tutorial08PointCloudsAndReconstructionExample.cs](../../examples/Tutorial08PointCloudsAndReconstructionExample.cs)*

This tutorial revisits [Surfacing Point Sets with Fast Winding Numbers (2018)](http://www.gradientspace.com/tutorials/2018/9/14/point-set-fast-winding) and compares `1.0.324` point-set Fast Winding with automated unoriented reconstruction, ground classification, and UTM-safe point wrapping.

**Audience:** Developers processing LiDAR, photogrammetry, or unoriented sample clouds into watertight meshes or terrain/obstacle masks.

**Outcomes:**
- Estimate consistent outward normals from unoriented coordinates via `PointCloudNormals` and reconstruct closed surfaces (with gap bridging) via `PointCloudSurface`.
- Classify ground vs. building roof/tower points cleanly using `ClothSimulationFilter`.
- Build tightly wrapping point hulls at real-world UTM coordinates with `MeshAlphaWrap.CenterInput = true`.

---

## 1. Point Cloud Normals & Surface (`FastWindingNumber` vs. `PointCloudSurface`)

### Then: Oriented Normals & `PointAABBTree3.FastWindingNumber`

In `1.0.324`, surfacing points required vertex normals and per-point area estimates to evaluate `PointAABBTree3.FastWindingNumber`. Without normals, `emptyMc` yields `0` triangles; only when external normals are provided does classic `MarchingCubes` produce `2,792` triangles (`volume = 4.514`):

<!-- snippet: Tutorial08PointCloudsAndReconstructionExample.cs#t08_classic_fwn -->
```csharp
var orientedCloud = new DMesh3(MeshComponents.VertexNormals);
for (int i = 0; i < pts.Count; ++i)
    orientedCloud.AppendVertex(new NewVertexInfo(pts[i], (Vector3f)trueNormals[i]));

var pointTree = new PointAABBTree3(orientedCloud, autoBuild: true) {
    FWNAreaEstimateF = _ => avgArea
};
var mc = new MarchingCubes {
    Implicit = new FuncImplicit(p => 0.5 - pointTree.FastWindingNumber(p)),
    IsoValue = 0.0,
    Bounds = mcBounds,
    CubeSize = 0.12
};
mc.Generate();
DMesh3 classicMesh = mc.Mesh;
```
<!-- /snippet -->

`FuncImplicit` is the example's local `ImplicitFunction3d` delegate adapter:

<!-- snippet: Tutorial08PointCloudsAndReconstructionExample.cs#t08_func_implicit -->
```csharp
sealed class FuncImplicit : ImplicitFunction3d
{
    readonly Func<Vector3d, double> fn;
    public FuncImplicit(Func<Vector3d, double> fn) { this.fn = fn; }
    public double Value(ref Vector3d pt) { return fn(pt); }
}
```
<!-- /snippet -->

### Now: `PointCloudNormals` + `PointCloudSurface` (with Gap Bridging)

`PointCloudNormals` estimates and propagates consistent outward orientation directly from `(x, y, z)` positions (`ConfidentFraction = 1.000`, `MeanNormalDot = 0.99962` against true ellipsoid normals). `PointCloudSurface` reconstructs a closed, self-intersection-free solid — and automatically bridges open holes where points are missing (`z > 0.72`) via an alpha-wrap patch:

Experimental: `PointCloudNormals` and `PointCloudSurface` need `#pragma warning disable G3EXP001` (see the README).

<!-- snippet: Tutorial08PointCloudsAndReconstructionExample.cs#t08_modern_normals_and_surface -->
```csharp
var normalEst = new PointCloudNormals(pts) { Orient = true };
if (!normalEst.Compute() || normalEst.Normals == null)
    throw new InvalidOperationException("PointCloudNormals failed: " + normalEst.Status + " " + normalEst.Error);

var surfaceComplete = new PointCloudSurface(pts) { CubeSize = 0.12 };
if (!surfaceComplete.Compute() || surfaceComplete.Result == null)
    throw new InvalidOperationException("PointCloudSurface failed: " + surfaceComplete.Status + " " + surfaceComplete.Error);

var surfaceGapped = new PointCloudSurface(gappedPts) {
    CubeSize = 0.12,
    Alpha = 0.80,
    Offset = 0.08
};
if (!surfaceGapped.Compute() || surfaceGapped.Result == null)
    throw new InvalidOperationException("Gapped PointCloudSurface failed: " + surfaceGapped.Status + " " + surfaceGapped.Error);
```
<!-- /snippet -->

| Point Cloud Route (`400` Ellipsoid Points, `V = 4.5239`) | Triangles | Closed & Clean | Key Metric |
|---|---|---|---|
| Classic `FastWindingNumber` (unoriented input) | `0` | Empty | Fails without normals |
| Classic `FastWindingNumber` (external true normals) | `2,792` | `""` | Volume `4.514` (`expected = 4.5239`) |
| `PointCloudSurface` (complete unoriented cloud) | `2,728` | `""`, `0` SI | Volume `4.4788` (`1.00 %` err), `NormalDot = 0.99962` |
| `PointCloudSurface` (top cap omitted, `z <= 0.72`) | `2,724` | `""`, `0` SI | Bridges hole (`WrapAreaFraction = 0.034`) |

---

## 2. Terrain Ground Filtering (`ClothSimulationFilter`)

For raw scans mixing bare earth and buildings, `ClothSimulationFilter` drapes an inverted rigid cloth (`ClothResolution = 1.0`, `Rigidness = 2`, `ClassThreshold = 0.5`) underneath the cloud to extract ground indices:

<!-- snippet: Tutorial08PointCloudsAndReconstructionExample.cs#t08_cloth_simulation_filter -->
```csharp
var csf = new ClothSimulationFilter(points) {
    ClothResolution = 1.0,
    ClassThreshold = 0.5,
    Rigidness = 2
};
if (!csf.Compute())
    throw new InvalidOperationException("ClothSimulationFilter failed: " + csf.Error);
bool[] isGround = csf.IsGround;
```
<!-- /snippet -->

On the procedural test scene (`225` rolling terrain samples plus `34` roof and tower points), `ClothSimulationFilter` terminates in `11` iterations with `Ground = 225/225`, `0` false positives, `0` false negatives (`Accuracy = 100.00%`, `Precision = 100.00%`, `Recall = 100.00%`).

---

## 3. UTM-Safe Alpha Wrapping (`MeshAlphaWrap.CenterInput`)

When wrapping raw points directly at UTM magnitudes (`+(632000, 5712000, 96)`), enabling `CenterInput = true` centers the input before internal predicates and grid snapping, eliminating coordinate-scale asymmetry:

<!-- snippet: Tutorial08PointCloudsAndReconstructionExample.cs#t08_alphawrap_pointcloud_utm -->
```csharp
var wrapOrigin = new MeshAlphaWrap(originPts) {
    Alpha = alpha,
    Offset = offset,
    CenterInput = true
};
if (!wrapOrigin.Compute() || wrapOrigin.Result == null)
    throw new InvalidOperationException("Origin MeshAlphaWrap failed: " + wrapOrigin.Status + " " + wrapOrigin.Error);

var wrapUtmCenterOn = new MeshAlphaWrap(utmPts) {
    Alpha = alpha,
    Offset = offset,
    CenterInput = true
};
if (!wrapUtmCenterOn.Compute() || wrapUtmCenterOn.Result == null)
    throw new InvalidOperationException("UTM CenterInput MeshAlphaWrap failed: " + wrapUtmCenterOn.Status + " " + wrapUtmCenterOn.Error);

var wrapUtmCenterOff = new MeshAlphaWrap(utmPts) {
    Alpha = alpha,
    Offset = offset,
    CenterInput = false
};
DMesh3 utmOffMesh = wrapUtmCenterOff.Compute() ? wrapUtmCenterOff.Result : null;
```
<!-- /snippet -->

| `MeshAlphaWrap(points)` Run (`Alpha = 0.45`, `Offset = 0.08`) | Triangles | Volume | Outside Input Pts | Max Drift vs. Origin Wrap |
|---|---|---|---|---|
| Origin (`CenterInput = true`) | `234` | `16.4845` | `0` | Reference |
| UTM + `(632000, 5712000, 96)` (`CenterInput = true`) | `234` | `16.4845` | `0` | below `1e-9` |
| UTM + `(632000, 5712000, 96)` (`CenterInput = false`) | `234` | `—` | `—` | Not guaranteed without centering |

![PointCloudSurface reconstruction, alpha-wrap gap bridge, ClothSimulationFilter ground separation, and UTM-centered MeshAlphaWrap](assets/t08-point-clouds-and-reconstruction.png)

---

## See Also

- [Terrain & Point Clouds Guide](../terrain-and-pointclouds.md)
- [Repair, Solidification & Wrapping Guide](../repair-and-wrapping.md)
- [Operations Guide & Master Index](../../OPERATIONS.md)
- ["Then and Now" Tutorials Index](README.md)
