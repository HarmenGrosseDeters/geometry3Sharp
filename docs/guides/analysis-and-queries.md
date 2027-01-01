# Analysis, Metrics, Spatial Queries & Collision Detection

This guide covers mesh measurements, 3D spatial trees and batch queries (`DMeshAABBTree3`, `MeshBatchQueries`), 2D loose quadtrees (`LooseQuadtree2d` and typed adapters), distance/deviation/fidelity/curvature metrics, wall thickness, primitive fitting, and continuous collision detection.

---

## Common tasks

The samples assume `using g3; using gs;`, a `DMesh3 mesh` of your own and a `Vector3d point`.

| I want to | Go to |
|---|---|
| Volume and area | [Measure](#volume-and-area) |
| Nearest point, ray hit, inside test | [Queries](#nearest-triangle-ray-hit-inside) |
| Wall thickness | [Thickness](#wall-thickness) |
| The height of a surface over a plan point | [Heights](#all-levels-of-a-surface-over-a-plan-point-meshsheetquery2d-experimental) |
| Convex hull and tight box | [Hull](#hull-and-oriented-box) |
| Compare two meshes | [Comparison](#comparison-quality--shape-analysis) |
| Fingerprint a mesh (stored order) | [Fingerprint](#mesh-fingerprint-meshfingerprint) |
| Find when two moving meshes touch | [Collision](#continuous-collision-detection-ccd) |

### Volume and area

```csharp
Vector2d volumeArea = MeshMeasurements.VolumeArea(mesh, mesh.TriangleIndices(), mesh.GetVertex);
```

`x` is the volume (for a closed mesh), `y` the area.

### Wall thickness

```csharp
var wt = new MeshWallThickness(mesh) { Method = MeshWallThickness.Methods.Ray };
if (wt.Compute()) {
    DeviationStatistics s = wt.Statistics;   // over the triangle values, weighted by area
    Console.WriteLine($"min {s.Min} median {s.Median} mean {s.Mean} max {s.Max}");
}
```

The single values are in `wt.TriangleThickness` (by triangle id) and `wt.VertexThickness` (by vertex id), `NaN` where no ray gave one. `wt.ThinTriangles(1.0)` lists the triangles thinner than 1.

### Nearest triangle, ray hit, inside

```csharp
var tree = new DMeshAABBTree3(mesh, autoBuild: true);
int nearest = tree.FindNearestTriangle(point);
int hit = tree.FindNearestHitTriangle(new Ray3d(point, Vector3d.AxisZ));
bool inside = tree.IsInside(point);   // closed meshes without self-intersections
```

`FindNearestHitTriangle` returns `DMesh3.InvalidID` for no hit. More:
[guarantees of the queries](#important-spatial-query-guarantees).

### Hull and oriented box

```csharp
var hull = new ConvexHull3(mesh.Vertices().ToList());
if (hull.Compute()) {
    DMesh3 result = hull.Result;
}
var box = new ContOrientedBox3(mesh.Vertices());
```

More: [convex hull and oriented box](#exact-3d-convex-hull-convexhull3--oriented-bounding-box-contorientedbox3).

---

## Core Measurements & 3D Spatial Queries

- **Namespace & classes:** `g3.MeshMeasurements`, `g3.MeshQueries`, `g3.DMeshAABBTree3`, `g3.PointHashGrid3d<T>`, `g3.PointAABBTree3`, `g3.MeshBatchQueries`
- **Examples:** [MeasurementsExample.cs](../examples/MeasurementsExample.cs), [SpatialQueriesExample.cs](../examples/SpatialQueriesExample.cs), [PointQueriesExample.cs](../examples/PointQueriesExample.cs), [BatchQueriesAndCcdExample.cs](../examples/BatchQueriesAndCcdExample.cs)
- **Further reading:** [BATCH_QUERIES.md](../internal/design/BATCH_QUERIES.md)
- **Volume and area:** there is no one-argument `Volume(mesh)`; `MeshMeasurements.VolumeArea(mesh, mesh.TriangleIndices(), mesh.GetVertex)` returns the signed volume in `.x` (positive for a closed mesh with outward normals, meaningless for an open or inconsistently oriented one) and the area in `.y`.

```csharp
using g3;

Vector2d volumeArea = MeshMeasurements.VolumeArea(mesh, mesh.TriangleIndices(), mesh.GetVertex);

var tree = new DMeshAABBTree3(mesh, autoBuild: true);
int nearestTid = tree.FindNearestTriangle(point);
int hitTid = tree.FindNearestHitTriangle(new Ray3d(origin, dir));
bool inside = tree.IsInside(point);            // exact parity for closed meshes without self-intersections
double winding = tree.WindingNumber(point);    // ~1 inside, ~0 outside (works on open meshes too)
```

### Important Spatial-Query Guarantees

- **Watertight exact ray hits (`IntrRay3Triangle3` / `FindNearestHitTriangle`):** Hit/miss decisions use exact `Orient3d` predicates with no parallel epsilon; rays hitting shared edges or vertices never leak through cracks, and ties return the lowest triangle ID (matching linear search and invariant under power-of-two scaling).
- **Exact parity `IsInside`:** Uses symbolic perturbation (Simulation of Simplicity) so rays passing through edges or vertices count each crossing once. Valid for closed meshes without self-intersections; use `WindingNumber` or `FastWindingNumber` on open or broken meshes.
- **Exact ray-plus-boundary `WindingNumber` & `MeshWindingNumberGrid`:** Uses an exact symbolically perturbed `+x` ray plus the coupled Antipodal/FEWN exterior-edge boundary sum (`ExactPredicates.Orient2d`/`Orient3d`), returning exact integers in `O(log F)` on closed meshes (including unwelded closed STL soups) for points off the surface, reusing one `+x` line traversal per row in `MeshWindingNumberGrid`, and remaining `2^k` scale-invariant across extreme/mixed exponents.

- **Exact winding elsewhere (opt-in):** `UseExactWinding = true` on `WindingNumberOctree`, `MeshWindingNumberSolidify` and `MeshWindingNumberBoolean`; `InsideMethod.ExactWindingNumber` for `MeshBatchQueries.IsInsideBatch`; `Signs.ExactWindingNumber` for `MeshDeviation`.
- **Where the value is not exact:**
  - On a true triangle soup (at least as many boundary edges as triangles, and more than 64 triangles) it is a floating-point solid-angle sum.
  - On an open mesh it is the crossing count plus the boundary angles, each within 2e-13. A decision `> 0.5` is exact except within about `2e-13 * |∂M| / 2π` of 0.5.
- **A point exactly on a triangle:** you get the mean of the two sides, the same at every power-of-two scale.
  - On a flat face of a closed mesh it is exactly n + 1/2, so `> 0.5` says outside and `>= 0.5` inside.
  - It is 0.25 on a cube edge, 0.125 at its corner and 0 on a single triangle or flat sheet. Reflex edges are above one half, convex ones below.
  - On a crease, a corner or an open mesh an exact tie is not guaranteed.
  - The order of triangles and corners does not change the value, except on a disconnected soup.
- **Cost:** O(n log n) for n triangles through the point. On open meshes with `|∂M| >= 500`, threshold queries cluster the boundary, with an exact fallback.
- **Scale-free `DMeshAABBTree3` & `FastWindingNumber`:** Bounding boxes are stored in `double` (accurate at UTM coordinates) with scale-relative padding (`2^-40`), and `FastWindingNumber` is scale-free across `2^-200..2^200`. Rebuild trees after modifying their mesh. A `TriangleFilterF` holds for every query; the winding numbers then add up the passing triangles one by one, so for many of them build a tree of the submesh.
- **Batch queries (`MeshBatchQueries`):** Evaluates large sets of rays (of any origins, eg the rays of a pinhole camera for a depth image, which the caller generates), nearest-point queries, and inside tests (`Crossings`, `WindingNumber`, `ExactWindingNumber`) in parallel with deterministic order-independent output.

---

## 2D Loose Quadtrees (`LooseQuadtree2d` & Adapters)

- **Namespace & classes:** `g3.LooseQuadtree2d`, `g3.PointQuadtree2d`, `g3.SegmentQuadtree2d`, `g3.TriangleQuadtree2d`, `IQuadtreeVisitor2d`, `IQuadtreeDistance2d`
- **Input / mutability:** Stores immutable geometry snapshots with stable integer IDs (does not track later edits to source meshes or lists). `TriangleQuadtree2d.Over(array)` reads a caller-owned array without copying (the array must remain immutable while the tree is used).
- **Example:** [QuadtreeQueriesExample.cs](../examples/QuadtreeQueriesExample.cs)
- **Further reading:** [QUADTREE2D_SPEC.md](../internal/design/QUADTREE2D_SPEC.md), [QuadtreeBenchmark README](../../benchmarks/QuadtreeBenchmark/README.md)

```csharp
using g3;

var tree = new TriangleQuadtree2d(triangles);
var ids = new List<int>(128);
tree.QueryRectangle(new AxisAlignedBox2d(0, 0, 20, 20), ids);
tree.FindNearestK(new Vector2d(10, 10), 4, ids);
bool found = tree.TryGetHeight(new Vector2d(10, 10), out double height, tolerance: 0.01);
```

### Key Semantics

- **IDs & mutation:** Bulk IDs match input positions; `Insert` returns a new ID and expands bounds; `Remove` never renumbers IDs or shrinks bounds. Failed validation consumes no ID.
- **Rectangle & segment queries:** Rectangle queries return exact inclusive AABB hits. Core segment queries test AABBs padded by `0.0002` (candidate filter); `SegmentQuadtree2d.QueryIntersections` tests exact closed-segment intersections including collinear overlaps and touches. Build `SegmentQuadtree2d` from vertices/edges or `Insert(a, b)` when exact endpoint hits matter (`Segment3d` rounds endpoints).
- **Height interpolation (`TriangleQuadtree2d.TryGetHeight`):** Containment uses exact 2D orientation signs.

  All exact hits take precedence over tolerance hits; the lowest ID breaks ties, among overlapping exact hits as among tolerance hits (whatever the order of building and inserting); tolerance hits use absolute XY Euclidean distance and clamp to the nearest boundary point so interpolated height stays inside the triangle's `z` range. Zero-area triangles produce no height.

  A height outside the finite range would throw `ArithmeticException`; it is a guard: the height stays within the triangle's `z` range (up to rounding), so it is finite for finite input.
- **Zero-allocation & concurrency:** Buffer-taking queries clear the output buffer first; pre-size buffers or use struct visitors (`IQuadtreeVisitor2d`) for zero-allocation traversal. Concurrent read-only queries with separate caller-owned buffers are safe; inserts/removals must not overlap queries.
- **Validation:** Coordinates must be finite, boxes ordered, and tolerances finite and non-negative (`maxDistance` on nearest queries may be `+Infinity`). `parallelBuild` affects build speed only, not query semantics.

### All Levels of a Surface Over a Plan Point (`MeshSheetQuery2d`, experimental)

- **Class:** `g3.MeshSheetQuery2d`. **Example:** [SheetQueryExample.cs](../examples/SheetQueryExample.cs).
- **For:** surfaces with several heights over one plan point (faults, overhangs, walls, cliffs), z up. It copies a `DMesh3` and returns each height with its sheet, triangle and barycentric weights.
- **Sheets:** triangles joined through edges without a change of plan orientation, so walls (vertical triangles) and fold lines end a sheet; `splitAtGroups` also ends it at a change of triangle group. A spiral ramp is one sheet with two heights. Joining is by vertex id: weld unwelded copies first.
- **One hit per sheet:** a shared edge or vertex counts once per sheet, not once per triangle; both sheets report a fold line. Containment is exact, without tolerance.
- **Walls:** the status is `OnVertical` on the plan line of a wall, and the walls' z ranges are returned. A wall that is vertical only up to rounding (a rotated model) has thin triangles that can join the sheets above and below: set `wallNormalZ`.
- **Wall threshold:** at least twice the rounding step of the coordinates divided by the smallest altitude of a wall triangle. That is `2e-2` for millimetre coordinates and altitudes of 0.1 m, and `1e-6` only for coordinates that were never rounded. Slopes this close to vertical become walls too.
- **Winding:** the mesh must be wound consistently, or a turned triangle becomes its own sheet and a fold can go unseen. Orient it first (`gs.MeshRepairOrientation.OrientComponents`).

```csharp
var query = new MeshSheetQuery2d(mesh);
var hits = new List<SheetHit>();
var walls = new List<VerticalHit>();
SheetQueryStatus status = query.Query(new Vector2d(3, 1), hits, walls);
```

---

## Comparison, Quality & Shape Analysis

| Task | Classes | Output & key guarantees | Example |
|---|---|---|---|
| Certified Hausdorff distance | `gs.MeshHausdorffDistance` | Proven `LowerBound` and `UpperBound` within `Tolerance`; scale-free power-of-two internal frame | [DistancesExample.cs](../examples/DistancesExample.cs) |
| Signed/unsigned deviation map | `gs.MeshDeviation`, `gs.DeviationStatistics` | Per-vertex signed distance (pseudo-normal or winding sign), area-weighted stats, optional certified Hausdorff bound | [AnalysisBuildingBlocksExample.cs](../examples/AnalysisBuildingBlocksExample.cs) |
| Multi-metric mesh fidelity comparison | `gs.MeshFidelityMetrics` | F-score, Chamfer, normal consistency & reversed share, sharp-edge Chamfer/recall, outer volume IoU, curvature fidelity, topology changes | [FidelityMetricsExample.cs](../examples/FidelityMetricsExample.cs) |
| Discrete vertex curvature | `gs.MeshCurvature` | Mean (`H`) and Gaussian (`K`) curvature per vertex (Meyer et al. 2003: mixed Voronoi areas, cotan normal, angle deficit); no NaN/Inf output | — |
| Triangle quality & topology summary | `gs.TriangleQualityStatistics`, `gs.MeshTopologySummary` | Verdict quality percentiles (min/max angle, aspect ratio, scaled Jacobian, condition), genus, Euler characteristic, components | [FidelityMetricsExample.cs](../examples/FidelityMetricsExample.cs) |
| Wall thickness | `gs.MeshWallThickness` | Per-vertex / per-triangle thickness via inward watertight ray, shape diameter function (SDF), or largest inscribed ball | [AnalysisBuildingBlocksExample.cs](../examples/AnalysisBuildingBlocksExample.cs) |
| Geometric primitive fitting | `g3.PrimitiveFit3` | Fits plane, sphere, cylinder, or cone to 3D points (optional normals) via deterministic RANSAC + Levenberg-Marquardt. Cylinders and cones run RANSAC twice and keep the closer shape; if the other one fits nearly as well, the `Success` has `Ambiguous` set and it in `Alternative` (often two shapes) | [AnalysisBuildingBlocksExample.cs](../examples/AnalysisBuildingBlocksExample.cs) |

### Notes on Key Metrics

- **`MeshWallThickness` and the nesting of closed shells (#1609):** `OrientInvertedParts` (default true) reads the nesting by parity (`MeshPostRepairCleanup.FindInvertedComponents`): a closed shell inside an odd number of others is a cavity and its wall normals are reversed.

  An outward shell inside another (an insert in a housing) is taken as a cavity too; both readings are legitimate, so nothing is refused and the thicknesses follow the parity one.

  `ComponentsFlippedByNesting` counts the shells that are outward by their own volume and are reversed (0 for a real cavity, a mesh without a nested shell, and with `OrientInvertedParts` false), so a caller can tell; an insert in a housing with both shells inside-out is not seen (only the housing is flagged, count 0; the limit of `MeshRobustRepair`, #1566).

  The same count for the references of `MeshRepairMetrics` (`VolumeIoU`, which keeps the parity reading) is `MeshRepairMetrics.ComponentsFlippedByNesting`, and the IoU of the parity reading and the plain union of the shells `MeshRepairMetrics.NestingReadingsIoU`.
- **`InscribedSphere` near sharp edges (#4647):** with the default `SeparationAngle` of 30, thick material near a sharp edge is reported as thin: the ball tangent beside a right-angle edge already touches the other face. A thin-wall check at this setting errs on the side of too many reports, on some models on a large part of the surface.

  A larger angle, eg 100 or 135, gives fewer such reports but misses thin places: the end face of a thin plate or the top of a rib can read its long dimension, and at 135 a wedge above 45 degrees reads too thick. Keep 30 where a thin spot must not be missed.
- **Cost of `InscribedSphere` (#1939):** on a surface that is nearly spherical around the ball's centre, eg a sphere or a ball-like part, no triangle can be pruned. The first ball sits almost at the centre, and every triangle lies close to its surface. Each query then costs O(N) and the whole mesh O(N²): a ball of 17k triangles takes tens of seconds, while `Ray` takes well under a second. Use `CancelF` for a time limit, or `Ray` where a ray thickness suffices. Thin parts (plates, bars, walls) stay local and fast.

- **`MeshFidelityMetrics`:** Catches defects that Hausdorff distance and raw volume IoU miss—such as reversed normal patches, smoothed-away sharp edges, or lost components. Outer volume IoU compares against the solid bounded by the input's outer faces (ignoring interior faces, nested shells, and double-sided sheets).
- **`MeshCurvature`:** Handles degenerate triangles, boundaries, and bowtie vertices gracefully (marking affected vertices `Valid == false` rather than producing NaN or infinite values).
- **`MeshHausdorffDistance`:** Automatically normalizes extreme scales (`< 2^-32` or `>= 2^65`) and far-from-origin coordinates (`> 2^24 * extent`) via exact power-of-two shifts/scales, and splits `MaxSubdivisions` fairly across both directions when `Symmetric = true`.
- **`MeshHausdorffDistance` trees:** `SpatialA` / `SpatialB` are used only while they belong to the current `MeshA` / `MeshB` and are valid; a stale or foreign tree of the caller is ignored (left in the field) and one is built. Trees built by the class are replaced when their mesh is replaced. Isolated vertices are ignored.
- **3D segment-segment distance (`g3.DistSegment3Segment3`):** **Experimental:** the class may change. Computes the minimum Euclidean distance and closest points between two `Segment3d` values, handling crossing, touching, parallel, zero-length, nearly parallel, and large map/UTM coordinate pairs without quadratic-form cancellation.

---

## Continuous Collision Detection (CCD)

- **Namespace & classes:** `g3.ContinuousCollision`, `g3.ExactContinuousCollision`, `g3.MeshSweepCollision`
- **Purpose:** Conservative (`ContinuousCollision`, supports `MinSeparation >= 0`) and exact-predicate (`ExactContinuousCollision`, zero false positives at `MinSeparation == 0`, exact algebraic `ExactCcdTime`) continuous collision queries for linearly moving triangles, edges, and meshes (`MeshSweepCollision.ExactCertification`).
- **Example:** [BatchQueriesAndCcdExample.cs](../examples/BatchQueriesAndCcdExample.cs)
- **Mesh sweep setup (`MeshSweepCollision`):** Pass two start meshes and per-vertex end-position arrays indexed by vertex ID (`Vector3d[mesh.MaxVertexID]`), configure `ExactCertification`, `SolidParts`, `CollectAll`, `Parallel`, or `Options.MinSeparation` (`Options.MinSeparation > 0` requires `ExactCertification = false`, else `Compute()` returns `MeshSweepStatus.InvalidInput`), then call `Compute()`. Inspect `EarliestTimeOfImpact`, `Contacts`, and `CandidatePairCount`.
- **Sweep result (`MeshSweepStatus`):** only `NoCollision` proves the motion clear. `Collision`: some pair may touch. `IterationLimit` (without `ExactCertification`): undecided, a contact is possible from `EarliestTimeOfImpact` on. `InvalidInput`: nothing was checked, eg an open mesh with `SolidParts = true`, or an end-position array that is too short.
- **Overlapping start (`MeshSweepCollision`):** surfaces that cross at `t = 0` are a `Collision` at time 0, decided exactly. `Contacts` lists the crossing edges as `SweepContactKind.EdgeTriangle`, in a self sweep too. A part wholly inside the other mesh's solid touches no surface: set `SolidParts = true` (closed, oriented meshes) to report it as `VertexInSolid`.
- **First contact or all pairs:** the default (`CollectAll = false`) stops at the first contact and stays fast for motions of many times the mesh size. `CollectAll = true` returns every candidate pair of the whole step, and their number can grow with the product of the triangle counts. `SubSteps` applies to `CollectAll = true` only.
- **Straight-line translation, diagnostics, and cancellation (`MeshSweepCollision`):** **Experimental:** these members may change. Use `new MeshSweepCollision(movingMesh, translation, stationaryMesh)` (and `SetTranslation`) to sweep one rigidly translating mesh against a stationary mesh without allocating per-vertex end-position arrays, `Error` for the reason behind `InvalidInput` or `Cancelled`, and `CancelF` to stop long sweeps early (`MeshSweepStatus.Cancelled`).
- **Contact only at the end (`MeshSweepCollision`):** **Experimental.** With `ExactCertification` and `AllowTerminalContact = true`, a sweep whose first contact is exactly at `t = 1` (a part seated flush against its mate) returns `MeshSweepStatus.TerminalContactOnly` instead of `Collision`; `Contacts` holds the touching pairs (with `CollectAll` all candidates; see `ExactTime`).

  With `SolidParts` it also proves that the solids overlap at no time, `t = 1` included. It needs `Options.TimeLimit == 1`. The answer is for the stored end positions: where `v + translation` is rounded, a flush face can arrive slightly early (`Collision`) or stop short (`NoCollision`).
- **Which one:** on the benchmarks ([CcdBenchmark](../../benchmarks/CcdBenchmark)), exact certification removed no false positive on synthetic sweeps and cost about 4 to 9 times as much. On one real-data sample the conservative test had one false positive in 41,036 queries and the exact one none. Use it where a single false positive matters.
- **Further reading:** [CCD.md](../internal/design/CCD.md), [EXACT_CCD.md](../internal/design/EXACT_CCD.md)

```csharp
using g3;

var endA = new Vector3d[meshA.MaxVertexID];
foreach (int vid in meshA.VertexIndices()) endA[vid] = meshA.GetVertex(vid);
var endB = new Vector3d[meshB.MaxVertexID];
foreach (int vid in meshB.VertexIndices()) endB[vid] = meshB.GetVertex(vid) + delta;

var sweep = new MeshSweepCollision(meshA, endA, meshB, endB) {
    ExactCertification = true,
    SolidParts = true
};
MeshSweepStatus status = sweep.Compute();
if (status == MeshSweepStatus.Collision)
    Console.WriteLine($"hit at t={sweep.EarliestTimeOfImpact:F4}, contacts={sweep.Contacts.Count}");
else if (status != MeshSweepStatus.NoCollision)
    Console.WriteLine($"not decided: {status}");      // InvalidInput, eg an open mesh with SolidParts; IterationLimit
```

---

## Exact 3D Convex Hull (`ConvexHull3`) & Oriented Bounding Box (`ContOrientedBox3`)

- **Namespace & classes:** `g3.ConvexHull3` (`ConvexHull3.HullStatus`), `g3.ContOrientedBox3`
- **Purpose (`ConvexHull3`):** Deterministic exact 3D Quickhull with optional coplanar facet merging (`MergeCoplanarFaces = true` by default), exact reduced rational volume (`ComputeExactVolume`), exact point-in-hull classification (`PointLocation`: `-1`/`0`/`+1`), directional support queries (`SupportIndex` / `Support`), and exact closed-mesh convexity testing (`IsClosedMeshConvex`).
- **Purpose (`ContOrientedBox3`):** Computes a PCA-oriented bounding box (`Box3d Box`, `bool ResultValid`) enclosing an `IEnumerable<Vector3d>` point set. The axes come from the spread of the points, so the box is not the smallest one, and vertices crowded in one place can turn it and make it much larger. Optional `IEnumerable<double>` weights (one per point) change the axes only; the box encloses just the points passed in, so pass the mesh vertices, not triangle centroids. `ResultValid` is `false` without points.
- **Examples:** [ConvexHull3Example.cs](../examples/ConvexHull3Example.cs), [AnalysisBuildingBlocksExample.cs](../examples/AnalysisBuildingBlocksExample.cs)
- **Further reading:** [CONVEX_HULL_3D.md](../internal/design/CONVEX_HULL_3D.md)

```csharp
using g3;

var hull = new ConvexHull3(points);
if (hull.Compute())
{
    hull.ComputeExactVolume(out var num, out var den);
    int loc = hull.PointLocation(query);
    Vector3d far = hull.Support(new Vector3d(1, 1, 1));
    bool isConvex = ConvexHull3.IsClosedMeshConvex(hull.Result);
}

var obb = new ContOrientedBox3(mesh.Vertices());   // or new ContOrientedBox3(points, weights), one weight per point
if (obb.ResultValid)
    Console.WriteLine($"OBB center={obb.Box.Center}, extent={obb.Box.Extent}");
```

---

## Mesh Fingerprint (`MeshFingerprint`)

- **Namespace & class:** `g3.MeshFingerprint` (`Sha256`, `Short64`).
- **Example:** [MeshFingerprintExample.cs](../examples/MeshFingerprintExample.cs).
- **Format:** SHA-256 over little-endian bytes written with explicit shifts: `VertexCount` and `TriangleCount` (`int32`), then each live vertex's raw IEEE-754 bit patterns for `x`, `y`, `z` (`int64`) in `VertexIndices()` order, then each live triangle's three vertex indices renumbered to `0..n-1` (`int32`) in `TriangleIndices()` order. `Short64` reads the first 8 bytes of `Sha256` little-endian.
- **What is included and excluded:** Positions and triangles only; normals, colours, UVs and triangle groups are ignored. Free slots (gaps in vertex or triangle IDs) do not affect the value, so a mesh and `new DMesh3(mesh, true)` produce the same fingerprint. Stored vertex and triangle order *does* count: two meshes with the same shape but a different numbering get different fingerprints.
- **Special values & safety:** `-0.0` and `+0.0` have distinct bit patterns and give different fingerprints. `NaN` values are hashed by their raw bits. Nothing is refused except `null` (`ArgumentNullException`). The input mesh is never mutated, and concurrent calls on an unchanged mesh return the same value.
- **`Short64` vs `Sha256`:** `Short64` is for quick comparison and log lines. It is 64 bit: someone can build two meshes with the same value on purpose (about 2^32 tries), so do not use it for security, for untrusted input, or as the only proof that two stored models are equal. Use `Sha256` there.
- **Platforms:** Equal `double` values give the same value on every platform. Meshes computed on different platforms can differ in the last bit, and then the values differ.
- **Same shape, different value:** These change the value although the shape is the same: another vertex or triangle order, another starting corner within a triangle, `CompactInPlace()` (it moves entries; `new DMesh3(mesh, true)` keeps the order), and a round trip through binary STL (`float` positions).
- **Stability:** The definition will not change. A different one would get a new method name.

```csharp
using g3;

byte[] digest = MeshFingerprint.Sha256(mesh);     // 32 bytes
ulong shortId = MeshFingerprint.Short64(mesh);    // first 8 bytes, little-endian
```

