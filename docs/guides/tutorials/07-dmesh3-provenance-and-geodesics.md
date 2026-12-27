# Tutorial 7 — `DMesh3` Internals, Provenance, Intrinsic Triangulations, and Geodesics

*Part 7 of 8 · Previous: [Tutorial 6](06-implicit-modeling-and-lattices.md) · Next: [Tutorial 8](08-point-clouds-and-reconstruction.md) · [Tutorials Index](README.md) · Compiled Example: [Tutorial07DMesh3ProvenanceAndGeodesicsExample.cs](../../examples/Tutorial07DMesh3ProvenanceAndGeodesicsExample.cs)*

This tutorial builds on [`DMesh3`: A Dynamic Indexed Triangle Mesh](http://www.gradientspace.com/tutorials/dmesh3), showing how sparse IDs, face provenance, intrinsic triangulations, and exact polyhedral geodesics work today.

**Audience:** Users writing mesh algorithms, tracking face origins across booleans, or computing PDEs and surface shortest paths without mesh refinement artifacts.

**Outcomes:**
- Compact sparse `DMesh3` ID gaps cleanly and inspect `ExactMeshBoolean.TrackFaceProvenance` results.
- Eliminate obtuse cotangent weights via `IntrinsicTriangulation.EnableIntegerCoordinates()` and recover an embedded overlay via `ExtractCommonSubdivision()`.
- Compare edge Dijkstra, `MeshGeodesicDistance` (heat method), `PolyhedralGeodesicDistance`, `MeshGeodesicPath` (FlipOut), and `MeshGeodesicBezier`.

---

## 1. Sparse `DMesh3` Compaction and Exact Face Provenance

### Then vs. Now: Dense Loops and Traceable Booleans

Deleting elements from a `DMesh3` leaves holes (`IsCompact == false`), so indexing arrays up to `TriangleCount` fails or reads invalid IDs unless `TriangleIndices()` is used or a compacted copy is made. In parallel, classic boolean outputs lost which input triangle produced each output face.

In `InspectInternalsAndProvenance`, removing `4` triangles leaves `104` active triangles with `MaxTriangleID = 108`. Compacting restores `IsCompact = true` (`MaxTriangleID = 104`), and `ExactMeshBoolean` with `TrackFaceProvenance = true` populates `ResultProvenance` (`MeshIndex`, `SourceTriangle`, `Reversed`):

<!-- snippet: Tutorial07DMesh3ProvenanceAndGeodesicsExample.cs#t07_dmesh3_compact_and_provenance -->
```csharp
var sparse = new DMesh3(block);
for (int tid = 0; tid < 4; ++tid)
    sparse.RemoveTriangle(tid);
bool beforeCompact = sparse.IsCompact;
int beforeMaxTid = sparse.MaxTriangleID;
var compacted = new DMesh3(sparse, bCompact: true, bWantNormals: false, bWantColors: false, bWantUVs: false);

var boolean = new ExactMeshBoolean(block, cutter, ExactMeshBoolean.Operations.Difference) {
    SafeRounding = true,
    TrackFaceProvenance = true
};
if (!boolean.Compute() || !boolean.RoundingClean || boolean.Result == null)
    throw new InvalidOperationException("Boolean failed: " + boolean.Error);
DMesh3 result = boolean.Result;
TriangleProvenance[] prov = boolean.ResultProvenance;
```
<!-- /snippet -->

- The difference result has `156` clean closed triangles (`BooleanVolume = 1.4375`) and `156` valid `TriangleProvenance` records: `122` non-reversed faces from `block` (`MeshIndex = 0`) and `34` orientation-reversed cutter walls (`MeshIndex = 1`, `Reversed = true`).
- Projecting each output triangle centroid onto its `SourceTriangle` plane confirms maximum source-plane distance `0.000e+00`.

---

## 2. Intrinsic Triangulations (`EnableIntegerCoordinates`)

Badly sheared triangles create negative cotangent weights and distort PDE solves without adding geometric detail. `IntrinsicTriangulation` flips internal edges intrinsically on edge-length coordinates — preserving the exact polyhedral metric — while `EnableIntegerCoordinates()` tracks exact curve crossings for `ExtractCommonSubdivision()`:

<!-- snippet: Tutorial07DMesh3ProvenanceAndGeodesicsExample.cs#t07_intrinsic_integer_coords -->
```csharp
var intrinsic = new IntrinsicTriangulation(grid);
bool integersEnabled = intrinsic.EnableIntegerCoordinates();
IntrinsicRefinementResult refRes = intrinsic.DelaunayRefine(minAngleDegrees: 0);
IntrinsicCommonSubdivision overlay = intrinsic.ExtractCommonSubdivision();
DMesh3 overlayMesh = overlay.ToMesh();
```
<!-- /snippet -->

| Planar Sheared Strip (`4 x 4` quads) | Triangles | Negative Cotan Edges | Min Angle | Max Area Error vs. Input |
|---|---|---|---|---|
| Input extrinsic triangulation | `32` | `16` | `16.31°` | Reference |
| Intrinsic Delaunay (`DelaunayRefine(0)`) | `32` (`16` flips) | `0` | `36.87°` | Exact intrinsic metric |
| `ExtractCommonSubdivision()` overlay | `64` | `—` | `—` | `1.480e-16` (`Status = Success`) |

---

## 3. Geodesic Distances, Shortest Paths, and Bezier Curves

On a subdivided unit cube (`sqrt(5) = 2.236068` analytic across two orthogonal faces), vertex-edge Dijkstra is restricted to mesh edges (`2.414214`, `+7.97 %`), and the heat method approximates distances smoothly (`2.154146`, `-3.66 %`). `PolyhedralGeodesicDistance` and `MeshGeodesicPath` (FlipOut) compute exact piecewise-straight geodesics across faces (`2.236068`, `0.000e+00 %` error):

<!-- snippet: Tutorial07DMesh3ProvenanceAndGeodesicsExample.cs#t07_geodesics_and_bezier -->
```csharp
var heat = new MeshGeodesicDistance(cube) { IntrinsicRefine = true };
heat.Compute(new[] { vStart });
double heatDist = heat.Distance[vEnd];

var exactPoly = new PolyhedralGeodesicDistance(cube);
PolyhedralGeodesicStatus exactStatus = exactPoly.Compute(new[] { vStart });
PolyhedralGeodesicPath exactPath = exactPoly.TracePath(vEnd);

var flipOut = new MeshGeodesicPath(cube);
GeodesicPathStatus flipStatus = flipOut.Compute(vStart, vEnd);
```
<!-- /snippet -->

| Method (`Cube Corners`, Analytic `sqrt(5) = 2.236068`) | Measured Distance | Relative Error | Output Path |
|---|---|---|---|
| Extrinsic Dijkstra (mesh edges) | `2.414214` | `7.97 %` | Mesh edge polyline |
| `MeshGeodesicDistance` (Heat, `IntrinsicRefine = true`) | `2.154146` | `3.66 %` | Vertex distance field |
| `PolyhedralGeodesicDistance` (`TracePath`) | `2.236068` | `0.000e+00 %` | Exact unfolded polyline |
| `MeshGeodesicPath` (FlipOut) | `2.236068` | `0.000e+00 %` | Exact intrinsic shortest path |

For smooth curves directly inside an intrinsic manifold, `MeshGeodesicBezier` runs De Casteljau subdivision along exact surface geodesics (`4.207933` curve length, max surface deviation below `1e-8` on the procedural parabolic dome):

<!-- snippet: Tutorial07DMesh3ProvenanceAndGeodesicsExample.cs#t07_geodesic_bezier -->
```csharp
int[] ctrlVids = new[] { c0, c1, c2, c3 };
var bezier = new MeshGeodesicBezier(dome);
GeodesicPathStatus bezStatus = bezier.Compute(ctrlVids, 12);
```
<!-- /snippet -->

![Face provenance colors, intrinsic integer overlay, exact cube geodesics vs Dijkstra, and geodesic Bezier curve](assets/t07-provenance-intrinsic-and-geodesics.png)

---

## See Also

- [Geodesics, Intrinsic Triangulations & UV Guide](../geodesics-and-uv.md)
- [Booleans & Surface Imprinting Guide](../booleans-and-imprint.md)
- [Operations Guide & Master Index](../../OPERATIONS.md)
- ["Then and Now" Tutorials Index](README.md)
