# Tutorial 1 — Then and Now: Mesh Creation, File I/O, and Spatial Queries

- **Original Gradientspace post (2017):** [Creating meshes, Mesh File I/O, Ray/Mesh Intersection and Nearest-Point](http://www.gradientspace.com/tutorials/2017/7/20/basic-mesh-creation-with-g3sharp)
- **Compiled example:** [Tutorial01MeshCreationAndQueriesExample.cs](../../examples/Tutorial01MeshCreationAndQueriesExample.cs) (tested by `DocExamplesTests.Tutorial01MeshCreationAndQueriesExample_RunsOldAndNewRoutesAndVerifiesDifferences`)
- **Related guides:** [Getting Started](../getting-started.md), [File Formats & I/O](../file-formats.md), [Analysis & Spatial Queries](../analysis-and-queries.md), [UPSTREAM_CHANGES.md](../../UPSTREAM_CHANGES.md)

The 2017 Gradientspace tutorial introduced three foundational workflows: building a `DMesh3`, reading and writing mesh files with `StandardMeshReader` / `StandardMeshWriter`, and querying rays, nearest points, inside tests, and custom traversals with `DMeshAABBTree3`. This fork keeps that public API intact, so the original call patterns still compile.

Under the hood, however, float-precision tolerances, rounding, winding numbers, and spatial throughput have changed significantly. Running the exact same procedural geometry through the 1.0.324 usage pattern and the current fork route highlights four concrete differences in robustness, accuracy, and speed.

---

## 1. Building and Checking a Mesh (Then vs. Now)

Both routes start identically: you either assemble triangles manually via `AppendVertex` / `AppendTriangle` (outward counter-clockwise winding) or evaluate a generator from `g3` and call `.Generate().MakeDMesh()`. Vertex coordinates and normal accumulations remain `double`, while `DMesh3` stores indexed vertex/triangle/edge incidence lists on the fly.

```csharp
DMesh3 sphere = Tutorial01MeshCreationAndQueriesExample.CreateUtmSphere(edgeVertices: 16);
var report = Tutorial01MeshCreationAndQueriesExample.InspectMesh(sphere);
// report.IsClosed == true, report.CheckValidity == true, report.NotCleanReason == ""
```

### What Changed Since 1.0.324

- **Scale-free normal weighting:** In `MeshNormals.QuickCompute`, upstream skipped triangles below an absolute area cutoff, dropping normals on tiny meshes. The fork removes those fixed cutoffs so normals stay valid across scales.
- **No one-argument volume helper:** `MeshMeasurements.VolumeArea(mesh, mesh.TriangleIndices(), mesh.GetVertex)` remains the standard call; `.x` holds signed volume and `.y` holds surface area.
- **Solid-pipeline readiness (`gs.MeshRobustRepair.NotCleanReason`):** `DMesh3.CheckValidity` and `IsClosed()` verify edge/triangle incidence and closure, whereas `NotCleanReason(mesh)` additionally checks for empty meshes, bowties, degenerate triangles, inconsistent orientation, inside-out components, and self-intersections before exact booleans (`SolidBooleanPipeline` checks non-finite coordinates pre-flight).

| Procedural Mesh | Vertices | Triangles | `IsClosed` | `CheckValidity` | `NotCleanReason` | Signed Volume | Area |
|---|---|---|---|---|---|---|---|
| `BuildUnitTetrahedron()` | `4` | `4` | `true` | `true` | `""` | `0.166667` | `2.366025` |
| `CreateUtmSphere(16)` | `1,352` | `2,700` | `true` | `true` | `""` | `4.168703` | `12.536585` |

---

## 2. Mesh File I/O at UTM Coordinates (Then vs. Now)

Upstream 1.0.324 workflows commonly defaulted to STL for quick geometry interchange. At origin-centered coordinates (`[0, 1]`) that worked well enough, but real civil/terrain coordinates often sit near `(500000, 5000000, 30)` (UTM meters), where `float32` carries only 24 mantissa bits (`0.25–0.5 m` rounding step).

In [Tutorial01MeshCreationAndQueriesExample.cs](../../examples/Tutorial01MeshCreationAndQueriesExample.cs), `CompareFileIo` shifts a closed radius-`1 m` sphere (`EdgeVertices = 16`, `2,700` triangles) to `(500000, 5000000, 30)`, exports it through both routes, reads each file back with `StandardMeshReader.ReadFile`, and measures the maximum surface distance of every reloaded vertex:

```csharp
var ioMetrics = Tutorial01MeshCreationAndQueriesExample.CompareFileIo(tempDir, sphere);
```

### Measured UTM Round-Trip Comparison

| Route & Format | How Coordinates Are Stored / Read | File Size (bytes) | Max Vertex Error (m) | Reloaded `IsClosed()` |
|---|---|---|---|---|
| **Then:** `stl-binary` | Raw `float32` positions | `135,084` | `0.198762` | `false` |
| **Now:** `stl-ascii` | Fixed decimal, parsed/welded in `double` (#1803) | `870,687` | `0` | `true` |
| **Now:** `ply-binary` | `double` positions by default | `84,038` | `0` | `true` |
| **Now:** `glb` | Box-center offset in `double` node transform + `float32` local | `65,600` | `3.41936e-8` | `true` |
| **Now:** `3mf` | XML text decimals; reproducible zip timestamp | `27,872` | `0` | `true` |

At `(500000, 5000000, 30)`, binary STL quantization exceeds the edge length of the `1 m` sphere (`~0.16 m`), collapsing vertices onto shared coordinates so `STLReader` cannot even weld back a closed mesh (`IsClosed() == false`, `0.199 m` max error). By contrast, `ply-binary` (`84 KB`, `0 m`), `3mf` (`27.9 KB`, `0 m`), `glb` (`65.6 KB`, `3.4e-8 m`), and `#1803` `double`-parsed `stl-ascii` all round-trip as closed watertight solids. (If binary STL is required externally, translate to the centroid before writing and shift back after reading; see [File Formats & I/O](../file-formats.md).)

---

## 3. Spatial Queries: Exactness and Batches (Then vs. Now)

Building `new DMeshAABBTree3(mesh, autoBuild: true)` uses the exact same class as in 2017, yet both the internal boxes and every query predicate were upgraded for UTM coordinates, exact shared-edge watertightness, exact winding numbers, and multi-core throughput.

```csharp
var watertight = Tutorial01MeshCreationAndQueriesExample.VerifyWatertightQueries(sphere);
var batch = Tutorial01MeshCreationAndQueriesExample.CompareSingleVsBatchQueries(sphere, 20000);
```

### Key Behavioral Changes (`DMeshAABBTree3`)

- **`double` tree boxes and scale-free padding:** Internal tree nodes store `AxisAlignedBox3d` instead of float boxes, and pad boxes by `2^-40 * max(meshSize, originDist)` rather than a fixed `6e-6`. In custom `TreeTraversal`, setting `NextBoxDF` gives exact `double` boxes (vs. float-rounded `NextBoxF`).
- **Watertight exact ray hits (`Orient3d`):** Rays striking shared edges or vertices never leak through rounded gaps, and tied ray hits deterministically return the lowest triangle ID (matching linear search and `2^k` scaling).
- **Exact parity `IsInside` & exact `WindingNumber`:** `IsInside` uses Simulation of Simplicity so rays grazing edges or vertices count each crossing cleanly. `WindingNumber` uses an exact `+x` ray-plus-boundary sum, returning exact integers off the surface and deterministic principal values on faces (`0.5`), edges (`0.25`), and corners (`0.125`).
- **Batch queries (`MeshBatchQueries`):** `IntersectBatch`, `NearestPointBatch`, and `IsInsideBatch` sort independent queries in Morton order for cache locality and run across cores via `gParallel`, while producing bit-for-bit identical results to single `DMeshAABBTree3` calls.

### Measured Query Correctness (UTM Coordinates)

| Check on `(500000, 5000000, 30)` | Input Setup | Measured Output |
|---|---|---|
| Watertight edge/vertex rays (`GridBox3` `EdgeVertices=5`) | Rays aimed directly at all vertices and edge midpoints | `386 / 386` hit (`0` leaked rays) |
| Exact `IsInside` & `WindingNumber` inside / outside cube | Points `1 m` inside (`[500001, 5000001, 31]`) vs. outside | `Inside=(true, false)`, `Winding=(1, 0)` |
| Exact `WindingNumber` principal values on boundary | Face center, edge midpoint, cube corner | `face=0.5`, `edge=0.25`, `corner=0.125` |
| `TreeTraversal` with `NextBoxDF` around north pole (`r = 0.35 m`) | Compared visited cap triangles vs. brute-force bounds scan | `162 / 162` matched (`2,700` total tris; `94.0%` culled) |

### Measured Throughput: Serial Loop vs. `MeshBatchQueries` (`20,000` Queries)

Measured in `Release` via `dotnet run -c Release --no-build` calling `Tutorial01MeshCreationAndQueriesExample.CompareSingleVsBatchQueries(CreateUtmSphere(16), 20000)` on `.NET 10.0.12`, Windows (`12` logical cores), `1,352` vertices / `2,700` triangles, `1` warmup + median of `5` runs (`18,000` ray hits, `10,000` interior points):

| Operation (`20,000` queries) | Old Route (serial loop) | New Route (`MeshBatchQueries`) | Median Speedup | Bit Mismatches vs. Serial |
|---|---|---|---|---|
| Ray intersections | `51.04 ms` | `10.69 ms` (`IntersectBatch`) | `4.77x` | `0` |
| Nearest surface point | `209.00 ms` | `42.07 ms` (`NearestPointBatch`) | `4.97x` | `0` |
| Inside test (`Crossings`) | `37.34 ms` | `11.18 ms` (`IsInsideBatch`) | `3.34x` | `0` |
| Inside test (`ExactWindingNumber`) | `37.34 ms` (`IsInside`) | `7.91 ms` (`IsInsideBatch`) | `4.72x` | `0` |

---

## 4. When to Use Which Route

| Task | Classic 1.0.324 Route | Preferred Route Today |
|---|---|---|
| Constructing / editing manifold meshes | `DMesh3` / generators + `CheckValidity` | Same construction API; also check `MeshRobustRepair.NotCleanReason` before booleans |
| Exporting coordinates above `1e4` | Direct binary `.stl` (loses precision / closure) | Binary `.ply` (`double`), `.3mf`, `.glb` (auto-recentred node), or recentred binary `.stl` |
| A few ad-hoc ray or nearest-point queries | `DMeshAABBTree3` single calls | Same single calls (now exact `Orient3d` and `double` boxes); use `NextBoxDF` in custom traversals |
| Hundreds or thousands of rays / points | Loop over `DMeshAABBTree3` | `MeshBatchQueries` (`IntersectBatch`, `NearestPointBatch`, `IsInsideBatch`) |
| Inside test on open or unwelded meshes | `FastWindingNumber` | `tree.WindingNumber(p)` / `ExactWindingNumber` (exact on closed & unwelded closed soups; `2e-13` edge bound on open; float fallback on large true soups) |
