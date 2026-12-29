# 2D Meshing, 2D Polygons (Clipper2) & 3D Tetrahedralization

This guide covers exact 2D Delaunay and quality meshing (`DelaunayMesh2`, `ConstrainedDelaunayMesh2`, `QualityMesh2`), 2D polygon booleans/offsets via the optional `geometry3Sharp.Clipper2` add-on (`Clipper2Polygons`), loop nesting (`PlanarComplex`), 2D convex hulls (`ConvexHull2`), and 3D tetrahedral meshing (`MeshTetrahedralization`).

---

## Common tasks

The samples assume `using g3; using gs;`. `outline` is a `GeneralPolygon2d` and `mesh` a closed `DMesh3` of your own.

| I want to | Go to |
|---|---|
| Triangulate points and edges | [Triangulate](#triangulate-an-outline) |
| Get well-shaped triangles for simulation | [Quality mesh](#a-mesh-with-well-shaped-triangles) |
| Union, difference or offset of polygons | [Polygon booleans](#2d-polygon-booleans--offsets-geometry3sharpclipper2) (add-on) |
| Split a polygon into convex pieces | [Convex pieces](#convex-pieces) |
| Build a roof over a footprint | [Roof](#roof-over-a-footprint) |
| Fill a solid with tetrahedra | [Tetrahedra](#tetrahedra-in-a-solid) |

### Triangulate an outline

```csharp
var input = new ConstrainedMesh2Input {
    Points = { new Vector2d(0, 0), new Vector2d(10, 0), new Vector2d(10, 6), new Vector2d(0, 6) }
};
input.Rings.Add(new Mesh2Ring(new[] { 0, 1, 2, 3 }));
ConstrainedTriangulation2Result cdt = new ConstrainedDelaunayMesh2().Compute(input);
if (cdt.Status == Triangulation2Status.Success)
    Console.WriteLine("triangulated");
```

More: [constrained Delaunay](#2d-delaunay--constrained-delaunay-triangulation).

### A mesh with well-shaped triangles

```csharp
var input = new ConstrainedMesh2Input {
    Points = { new Vector2d(0, 0), new Vector2d(10, 0), new Vector2d(10, 6), new Vector2d(0, 6) }
};
input.Rings.Add(new Mesh2Ring(new[] { 0, 1, 2, 3 }));
var quality = new QualityMesh2 { MinAngle = 25, MaxArea = 0.5 }.Compute(input);
```

More: [quality meshing](#2d-quality-meshing-qualitymesh2).

### Convex pieces

```csharp
ConvexPartition2dResult pieces = ConvexPartition2d.HertelMehlhorn(outline);
```

More: [convex partition](#2d-convex-partition-convexpartition2d). See also
[visibility](#2d-visibility-polygon-visibility2d) and [shortest paths](#2d-shortest-paths-in-a-walkable-area-navmeshpath2d).

### Roof over a footprint

```csharp
PolygonRoofResult roof = PolygonRoofGenerator.GenerateFullRoof(outline, slope: 1.0);
```

More: [straight skeleton and roofs](#2d-straight-skeleton-and-roof-generation-straightskeleton2d-polygonroofgenerator).

### Tetrahedra in a solid

```csharp
var tet = new MeshTetrahedralization(mesh) { RelativeAlpha = 10, RelativeOffset = 200 };
if (!tet.Compute())
    Console.WriteLine(tet.Error);   // eg the result does not follow the input closely enough
```

More: [tetrahedral meshing](#3d-tetrahedral-meshing-meshtetrahedralization).

---

## 2D Delaunay & Constrained Delaunay Triangulation

- **Namespace & classes:** `g3.DelaunayMesh2`, `g3.ConstrainedDelaunayMesh2`, `g3.TriangulationMesh2`, `g3.ConstrainedMesh2`
- **Example:** [Meshing2DExample.cs](../examples/Meshing2DExample.cs)
- **Input / mutability:** Read-only points, segments, rings, holes, and regions; produces a `TriangulationMesh2` / `ConstrainedMesh2` (and `ConstrainedMesh2.ToDMesh3()` for a 2.5D `DMesh3`).
- **Guarantees & limits:** Uses exact orientation and in-circle predicates (`ExactPredicates`), producing a valid triangulation on the output `double` coordinates. Coordinates up to `1e70` are supported.

  Crossing segments are split (noding); intersection points are rounded to nearest `double` (so pieces can sit a few ULPs off the exact line), vertices within `2^-41 * max(|coord|, extent)` of a segment are snapped onto it (unless splitting the segment there would not shorten it), and `ConstrainedDelaunayMesh2` merges input points within that tolerance of each other into one vertex (`ConstrainedMesh2.InputToVertex` maps the others to it); `DelaunayMesh2` merges only exact duplicates.

  `ConstrainedDelaunayMesh2.TryGetInteriorPoint` finds a double-precision point certified strictly inside an arbitrary closed ring (under exact even-odd parity); every `true` result is strictly inside, and it returns `false` when no interior exists or when only isolated sub-ULP diagonal lattice points exist off the probed scanlines.
  - **Parallel divide-and-conquer (`DelaunayMesh2` and `ConstrainedDelaunayMesh2`, from `16,384` points up):** Below `16,384` points, both run Bowyer–Watson (`ConstrainedDelaunayMesh2` still canonicalizes cocircular ties).

    Above `16,384` (all thread counts, including `MaxThreads == 1`), both use deterministic alternating x/y median cuts into fixed `K(N)` leaves (`4`/`8`/`16`), leaf builds, and a Dwyer seam merge (`ExactPredicates` only); `DelaunayMesh2` runs `CanonicalizeTies` ([DELAUNAY2_DWYER_MERGE.md](../internal/design/DELAUNAY2_DWYER_MERGE.md)), and `ConstrainedDelaunayMesh2` runs `VerifyAndCanonicalizeConstrainedTies`.

    `QualityMesh2` stays on the serial kernel.
  - **Determinism & triangle order above `16,384` (`DelaunayMesh2`):** Because `1T` and multi-threaded runs take the same partition and merge tree, `Vertices`, `InputToVertex`, oriented triangle set, `Status`, and `serial == parallel` across all thread counts remain bit-identical; only the triangle order vs. single-tree Bowyer–Watson (`Mesh.Triangles`, `Mesh.Neighbours`, and `TryLocate` IDs for every triangle plus shared edges/vertices) changes above `16,384` points.
  - **Determinism & order contract above `16,384` (`ConstrainedDelaunayMesh2`):** `1T` and multi-threaded runs are bit-identical (`serial == parallel`), and unconstrained cocircular quad diagonals match between the serial (`N < 16,384`) and the parallel (`N >= 16,384`) path via constraint-aware lex-`(x, y)` tie canonicalization for every `N`. Above `16,384` vs. single-tree Bowyer–Watson, `Vertices[0..n-1]`, `Heights[0..n-1]`, `InputToVertex`, `Status`, `Diagnostics` set, domain/region/subsegment geometry, and unconstrained cocircular tie diagonals stay identical.
    - Above `16,384`, slot-ordered `Triangles`, `Neighbours`, `TriangleLabels`, `TryLocate` IDs, `Subsegments` order/interior orientation, `SubsegmentSources`, `SavedSources`/`SubsegmentSourceIds`, crossing vertices (`Vertices[n..]`, `Heights[n..]`), and multi-overlap `Diagnostics` order change (the `QualityMesh2` refinement loop is unchanged).
- **How it works:** [MESHING2D_ALGORITHM.md](../algorithms/MESHING2D_ALGORITHM.md)

---

## 2D Quality Meshing (`QualityMesh2`)

- **Namespace & classes:** `g3.QualityMesh2`, `g3.ConstrainedMesh2Input`, `g3.Mesh2Region`
- **Input / mutability:** Produces a refined `ConstrainedMesh2` from points, segments, rings, holes, and labeled regions.
- **Guarantees & limits:** Performs Ruppert / Shewchuk Delaunay refinement to meet a minimum angle, global or per-region maximum area, and optional sizing function, with off-centers (Üngör 2004) for poor-angle triangles and locked-segment / locked-ring support (`Mesh2Segment.Locked`, `Mesh2Ring.Locked`).

  Near locked constraints, interior triangles continue to meet angle and area bounds via bounded fallback placement; triangles resting on a locked edge of length `L` with an angle bound `θ` keep at most the angle-consistent area floor `(L^2 / 4) * tan(θ)` (zero floor when `MinAngle = 0`), and triangles whose circumcenter lies behind a locked edge are exempt from the angle bound.
  - **Off-centre placement:** Under constrained diametral lenses (`Conforming = false`, `MinAngle <= 25.65°`) off the snap grid, poor-angle splits cap `cot(θ / 2)` at `cot(45° / 2) = 1 + sqrt(2)` (insertion radius `>= 1.3066 L`, clearing the `2 / sqrt(3) L ~= 1.1547 L` lens margin) and pull petal arc samples toward the upper cap of the `MinAngle` petal.

    Everywhere else (`Conforming = true`, `MinAngle > 25.65°`, or snap-grid runs with `SnapTolerance` / `OutputDecimalPlaces`), `cot(θ / 2)` stays uncapped, so constrained `<= 25.65°` inputs mesh differently with and without snapping ([MESHING2D_GRADING.md](../internal/design/MESHING2D_GRADING.md), section 6).
  - **Graded refinement (`GradedMinAreaFirst`, opt-in, default `false`):** For pure angle-bound grading off the snap grid (`MinAngle > 0`, no size bound, `MaxAngle < 180`, or snap grid), splits poor-angle triangles smallest-area first (normalized exponent key) and expands `PetalCandidates` to 5 arc points/side plus Voronoi-edge/petal-circle intersections while keeping the `BestCandidate` floor ([MESHING2D_GRADING.md](../internal/design/MESHING2D_GRADING.md), §7). Cuts triangles 21 % on `angles` and 4.5–11.7 % across 83 corpus inputs (some rows grow slightly, e.g. `f-37` 100 001 → 100 005; +4–16 % corpus time); default `false` is bit-identical to worst-angle-first.
  - **Constrained vs. Conforming:** Default `Conforming = false` produces a constrained Delaunay mesh (for `MinAngle <= 25.65°`, segments are encroached only inside their diametral lens; above that, their diametral circle). `Conforming = true` makes every triangle Delaunay across constraint segments as well, except across locked segments (they are never split).
  - **Maximum angle (`MaxAngle`):** `double? MaxAngle`, valid in (60, 180] (180 is a no-op; anything else throws `ArgumentException`), null by default. Combined with `MinAngle`, `MaxArea` and `SizeFunction`; it also starts refinement on its own and applies in `Refine`. **Best effort:** the minimum-angle termination proofs do not cover splitting for the maximum angle, so a run is bounded by `SteinerLimit` and the work cap, and below 90° (all angles acute) there is no guarantee at all. With `MaxAngle` near 90° and small input angles (about 3°) the run goes on to the Steiner limit and ends with `SteinerLimitReached = true`; that fits "best effort". A triangle bad only by its largest angle is split at a point on the Voronoi edges near it whose whole cavity meets both bounds (after Erten and Üngör, ISVD 2009), else at its circumcentre. Refinement for the maximum angle starts once refinement for the other bounds has drained its queues (on the snap grid that phase's retries of refused points then run inside the second one), and the free Steiner vertices are first relocated to lower their stars' largest angles (input points and points on segments never move; not on the snap grid, not after the Steiner limit stopped the first phase, not in stars of more than 32 triangles): on graded inputs 100° costs about 1.4× the triangles of no maximum angle (6.6× with circumcentres alone), 95° finishes, and 90° finishes for `MinAngle` up to 20°; with `MinAngle` 30° or more and `MaxAngle` 90° the run usually stops at the Steiner limit. **`BadTriangles` changes when `MaxAngle` is set:** it then lists the union of the triangles below `MinAngle` and those above `MaxAngle`, so every triangle that still violates either bound is in it. On a locked edge of length `L` the area floor becomes the joint one of both bounds (`docs/internal/design/Q3_MAX_ANGLE.md`, section 3). The predicate is exact (floating-point filter with a proved bound, `BigInteger` fallback). Details and proofs: [Q3_MAX_ANGLE.md](../internal/design/Q3_MAX_ANGLE.md).
  - **Closed slices as rings:** Pass closed outlines and 3D-mesh slices as `Mesh2Ring` rather than plain `Points` + `Segments`. Without rings, `QualityMesh2` triangulates the full convex hull and can create tiny slivers between hull edges and non-touching sides that force hundreds of thousands of triangles.
  - **Small input angles & Steiner limits:** Small angles forced by input constraints remain and are counted in `BadTriangles`; their subset is identified by `InputAngleExemptedTriangles`, so callers can distinguish an input-forced angle from an unmet bound or limit. The exemption covers the minimum angle only: a triangle above `MaxAngle` that a locked boundary forces stays in `BadTriangles` without a separate marking. Reaching the Steiner-point budget returns a valid mesh with `Status == Triangulation2Status.Success`, `SteinerLimitReached = true`, and a `"steiner limit reached: ..."` entry in `Diagnostics` (quality bounds not guaranteed).
  - **Grid snapping:** With `SnapTolerance`, every vertex (including Steiner points) lies on the snap grid with exact `2^k` scale invariance. Setting `OutputDecimalPlaces` (`0..15`) places every output vertex on an exact decimal grid centre `k / 10^d`: correctly rounded decimal rounding (and `Math.Round` on .NET 10 and .NET 11 within `|coord| * 10^d < 2^40`) leaves every vertex unchanged and flips no triangle. Inputs snap to a neighbouring cell of `fl(10^-d)`, which can differ from decimal rounding of the input by one `10^-d` step near a midpoint. Inherits `|coord| * 10^d < 2^40` and rejects a conflicting non-zero `SnapTolerance`.
  - **Refining an existing mesh (`QualityMesh2.Refine`):** Accepts an existing `TriangulationMesh2` or `ConstrainedMesh2` with optional per-triangle maximum areas (`triangleMaxAreas`), preserving domain boundaries, holes, islands, region labels, subsegment markers, locks, heights, input vertex mapping, and original constraint endpoints (zero drift across chained refinements) without mutating the input mesh.
  - **Steiner post-processing (opt-in):** `ReduceSteiner = true` removes redundant free interior Steiner points when the exact Delaunay retriangulation of their star still satisfies all active angle, area, and Delaunay constraints (disabled when `SizeFunction` is set). `SmoothingPasses > 0` relocates free interior Steiner points in deterministic order using offset coordinates (safe at `2^20` and UTM offsets), accepting only moves that strictly improve the star's minimum angle while preserving orientation, Delaunay/conforming invariants, area/size bounds, and the snap grid. Measured on the grading cases ([MESHING2D_GRADED_SEEDING.md][o1]): `ReduceSteiner` gives 0.86x the triangles on f-11/a, 0.76x on f-11/b and 0.99x on f-40 at 33.75° (1.71x, 1.34x and 1.40x the reference mesher instead of 1.99x, 1.77x and 1.42x), at several times the mesher time on those small cases; use it when fewer triangles matter more than time.
  - **Coarsening (`CoarseningRounds`, opt-in, default `0`):** after refinement, at most that many rounds of: the `ReduceSteiner` removal; the (2,1) move, which replaces two adjacent free Steiner points by one point of their cavity when the retriangulation from it meets every bound (Delaunay sifting, Abdelkader, Mitchell and Ebeida 2014; not on the snap grid); and one optimal-Delaunay-triangulation smoothing pass (Chen and Xu 2004).

    Stops when a round neither removes nor moves a vertex, or after two idle rounds in a row: the rounds stop on small relative progress (a round is idle when it removes fewer than one in a thousand of the live Steiner vertices, at least one; below 1000 Steiner vertices that is a round without a removal); a (2,1) move whose made triangulation differs from the checked one stops the coarsening with a diagnostic (never seen in the tests), and a size function, per-triangle areas or a reached Steiner limit skip it with a diagnostic.

    Every step keeps every bound refinement met (angle, maximum angle, area, Delaunay, the snap grid) and is deterministic and scale-free. On inputs that grade over many octaves, 100 rounds give 113 / 209 / 321 triangles on f-11/a at 20 / 30 / 33° (215 / 697 / 1673 without; reference 108 at 20°), 159 on f-11/b and 140 on f-40 at 33.75° (reference 205 and 130).

    The 200k `p/area-130000` case takes 7.4 to 7.7 s at 20 / 30 / 33° with 100 requested rounds; each round visits every vertex in the global path.

    **Opt-in `CoarseningLocalSmoothing`** (default `false`): after the first round the smoothing runs only near removals and (2,1) moves, and each pass tries only vertices whose neighbourhood changed: on 200k triangles about 30 to 40 % less time (5.4 to 5.8 s instead of 8.1 to 9.0 s in one run) for 0.7 to 0.8 % more triangles; on small meshes 2 % more triangles and no gain; ignored on the snap grid.

    **Speculative parallel passes (`CoarseningMaxThreads`, default `0`: up to `min(8, ProcessorCount)`, `1` on thread-pool threads or inside `gParallel.SerialOnThisThread`, `1`: serial):** from 4 000 Steiner vertices on (not on the snap grid), all three passes evaluate blocks of 256 vertices in parallel on a snapshot and commit serially in the serial order, re-evaluating any try whose read set was touched by an earlier commit in the block; the mesh is bit-identical to serial for every thread count.

    Measured on a 2-core net10.0 runner (`benchmarks/Meshing2Benchmark/perf/coarsen-parallel-2026-12-05-net10.txt`): 1.36–1.40× faster total mesher time on `p/area-130000` (13.1–13.8 s → 9.4–10.2 s; with local smoothing 7.4–8.6 s → 6.1–7.0 s, 1.21–1.22×) and 1.27–1.41× on large corpus cases (`water-huge3` 2942 → 2092 ms, `issue44` 1576 → 1142 ms), with 0 mismatches across 166 corpus runs.

   
    - **(2,1) placement push & general Delaunay pocket:** after the five fixed fan candidates fail on angle/orientation, a 5-step worst-triangle push searches the local `2^-ex` frame; on inner-edge Delaunay failures, an exact general Delaunay pocket (ear-clipping + Lawson flips) is checked. Cuts triangles by another 5.9 % on `angles` (f-11/a 20°: 113; f-11/b 20°: 159) and 5.3 % on 83 corpus inputs at 30° ([MESHING2D_GRADED_SEEDING.md][o1]).
  - **Thin-wedge collapse (`WedgeTolerance`, opt-in, default `0`):** Available on both `ConstrainedDelaunayMesh2` and `QualityMesh2` (typical production value: `3 * SnapTolerance`).

    Non-locked segments leaving a host segment at `< 10°` with their far end within `WedgeTolerance` are collapsed into the host—projecting free drifting-polyline vertices onto the host or rerouting corner walls via a perpendicular foot while keeping corner vertices present. Short features at `>= 10°` and segments beyond `WedgeTolerance` are untouched, and host segments never move.

    A projected vertex lies on its host within rounding (a few ulp of the coordinates), not exactly; a move or a corner reroute that would make an edge meet a constraint it did not meet before is not made, and a host replaced by a corner reroute is no host of a later edge.
  - **2.5D export (`ConstrainedMesh2.ToDMesh3()`):** Copies vertex and triangle IDs, writes the vertex heights into `z` (or `0` without heights), and writes region labels as triangle groups.
- **Profile to solid:** [ProfileToSolidExample.cs](../examples/ProfileToSolidExample.cs) meshes a profile with a hole, extrudes it to a closed solid (`MeshExtrudeMesh`), cuts it with a box and joins one to it (`ExactMeshBoolean`), and improves the result with `RemeshQualityPass`; each 3D step's result is a clean solid. Its `CertifiedRemesh` gives a certified remesh of the result.
- **CLI:** `g3cli mesh2d` (JSON, or Triangle `.poly` / `.node` input; an output name ending in `.node`, `.ele` or `.poly` writes all three Triangle files; see [g3cli README](../../tools/g3cli/README.md)).
- **Example:** [Meshing2DExample.cs](../examples/Meshing2DExample.cs)

---

## 2D Polygon Booleans & Offsets (`geometry3Sharp.Clipper2`)

- **Namespace & classes:** `g3.Clipper2.Clipper2Polygons`, `ClipperFrame`, `Clipper2Options`, `Clipper2Result` (optional package `addons/geometry3Sharp.Clipper2`, vendoring Clipper2 2.0.0 under Boost-1.0; core library stays dependency-free)
- **Input / mutability:** Read-only `GeneralPolygon2d`, `Polygon2d`, or `PolyLine2d` inputs; returns `Clipper2Result` with `Polygons` (CCW outer rings, CW holes, separate islands) or `PolyLines`.
- **Guarantees & limits:** Single-threaded and deterministic; never throws on bad input (`Status`: `Success`, `InvalidInput`, `InvalidParameter`, `Failed`). Each call maps inputs onto an auto-fitted integer grid (`ClipperFrame`, centered at bounds center, power-of-two scale with `PrecisionBits = 40`, about `1e-12 * extent` resolution—under 10 nm on a 10 km UTM footprint).

  Power-of-two input scaling produces bit-identical scaled results; features smaller than one grid spacing vanish. Non-reverse outputs are validated and, if a planar defect is detected, snap-repaired on the integer grid (at most 0.5 grid unit of vertex drift; sub-grid slivers or near-degenerate outputs can vanish, and `Status == Failed` is returned if repair cannot produce a clean result).

  Pass `Clipper2Options.Frame` for a fixed grid (e.g., `Scale = 1000` for mm on meter coordinates).
- **Example:** [Clipper2Example.cs](../examples/Clipper2/Clipper2Example.cs)
- **Further reading:** [addons/geometry3Sharp.Clipper2/README.md](../../addons/geometry3Sharp.Clipper2/README.md)

```csharp
using g3;
using g3.Clipper2;

Clipper2Result merged = Clipper2Polygons.Union(footprints);
Clipper2Result zone = Clipper2Polygons.Offset(merged.Polygons, 3.0,
    new Clipper2Options { JoinType = JoinType.Miter, MiterLimit = 2 });
Clipper2Result free = Clipper2Polygons.Difference(new[] { parcel }, zone.Polygons);
if (!free.Ok)
    Console.WriteLine($"{free.Status}: {free.Error}");
```

**Textures after a cut:** a boolean returns positions only. For a picture that lies flat on the shape the texture position of every result vertex is an affine formula of its point; [TexturedCutExample.cs](../examples/Clipper2/TexturedCutExample.cs) shows this and says when it is not enough.

### Supported Operations

| Method | Input & behavior | Output field |
|---|---|---|
| `Union`, `Intersection`, `Difference`, `Xor`, `Boolean` | Sets of `GeneralPolygon2d` (outer minus holes per polygon, then combined via `FillRule`: `NonZero` default or `EvenOdd`) | `Polygons` |
| `BooleanPaths` | Raw `Polygon2d` rings with orientation preserved (self-intersecting rings, fill rules) | `Polygons` |
| `ClipPolyLines` | Open `PolyLine2d`s clipped against polygons (`Intersection` = inside, `Difference` = outside) | `PolyLines` |
| `Offset` | Polygon inflation (`delta > 0`) / deflation (`delta < 0`); `JoinType` (`Round`, `Miter`, `Square`, `Bevel`), `ArcTolerance` | `Polygons` |
| `OffsetPolyLines` | Band around open/closed polylines (`delta >= 0`); `EndType` (`Round`, `Butt`, `Square`, `Joined`) | `Polygons` |
| `MinkowskiSum`, `MinkowskiDifference` | Pattern polygon around `(0, 0)` swept along a closed polygon or open path | `Polygons` |
| `Simplify`, `SimplifyPolyLines` | Removes vertices within `epsilon` of their neighbor chord; polygons are re-unioned | `Polygons` / `PolyLines` |

---

## 2D Voronoi Fracture (`PolygonFracture2d`)

- **Example:** [PolygonFracture2dExample.cs](../examples/Clipper2/PolygonFracture2dExample.cs)
- **What it does:** `PolygonFracture2d.Voronoi(polygon, sites)` (package `geometry3Sharp.Clipper2`) cuts a `GeneralPolygon2d` along the Voronoi cells of the sites, eg for destructible 2D objects. Each shard names its site. A cell that misses the polygon gives no shard; a cell can give several.
- **Guarantees & limits:** Sites and Voronoi vertices lie on the integer grid of the computation and each vertex is computed once, so neighbouring shards share their cell vertices. Sites on the same grid point are merged and listed in `MergedSites`. Areas add up to the polygon area within the grid rounding. Bad input gets a status; a null polygon or site list throws `ArgumentNullException`. The grid covers polygon and sites, so a very far site makes it coarser and a polygon thinner than a grid unit can give no shard. The time grows with the number of sites times the polygon size.

---

## 2D Convex Partition (`ConvexPartition2d`)

- **Example:** [ConvexPartition2dExample.cs](../examples/ConvexPartition2dExample.cs)
- **What it does:** `ConvexPartition2d.HertelMehlhorn` splits a `GeneralPolygon2d` (holes allowed) or the domain of a `ConstrainedMesh2` into convex pieces: it triangulates, then drops every diagonal whose removal leaves an angle of at most 180 degrees at both ends (exact orientation tests). The pieces are unions of triangles, so no point is constructed and they tile the polygon exactly.
- **Guarantees & limits:** Pieces are counter-clockwise and strictly convex; `KeepCollinearVertices` keeps collinear corners so the pieces share all end points (default drops them, which can leave T junctions between pieces). For a polygon the count is at most `2r - h + 1` for `r` reflex vertices and `h` holes (interior vertices of a mesh are not covered). The partition is not minimal and depends on the triangulation and the point order of the input. Constraint segments inside the domain are never removed. Not the 3D `MeshConvexDecomposition`.

---

## 2D Visibility Polygon (`Visibility2d`)

- **Example:** [Visibility2dExample.cs](../examples/Visibility2dExample.cs)
- **What it does:** `new Visibility2d(mesh).Compute(eye)` returns what the point sees among the walls of a `ConstrainedMesh2` (domain boundary, holes and constraint segments) by triangular expansion: the sight cone moves from triangle to triangle and narrows at their vertices, with exact orientation tests and no angle computation.
- **Guarantees & limits:** The result is a counter-clockwise polygon, star-shaped around the eye. Where a sight ray hits a wall the point is computed in floating point. Parts of zero width from exactly collinear walls are omitted. Walls that are only nearly collinear (rotated input, for example) can leave slivers and very short edges, and the polygon can cross itself within the rounding of the hit points.

  An eye outside the domain or on a wall gets a status. Worst case time grows with the square of the number of triangles (many holes in a row); usually only the visible triangles are visited. No range limit: intersect with a disc afterwards.

---

## 2D Shortest Paths in a Walkable Area (`NavMeshPath2d`)

- **Example:** [NavMeshPath2dExample.cs](../examples/NavMeshPath2dExample.cs)
- **What it does:** `new NavMeshPath2d(mesh).Find(from, to)` finds a corridor of triangles of a `ConstrainedMesh2` (walls and holes are its boundary and constraint edges) by A* over the triangle neighbours, then pulls a string through the corridor with the funnel algorithm and exact orientation tests. `StringPull` does the second step for a corridor from elsewhere.
- **Guarantees & limits:** The path is the shortest path inside the corridor found, not necessarily the globally shortest one; corners are mesh vertices and none lies on the straight segment between its neighbours. A query point on a wall or on a pinch vertex can start to any side. Statuses name a start or end outside the domain, no way across constraints, and an invalid corridor. An agent with a radius: offset the walkable area inward (`Clipper2Polygons.Offset`) and mesh that. One instance answers many queries and is not thread safe.

---

## 2D Straight Skeleton and Roof Generation (`StraightSkeleton2d`, `PolygonRoofGenerator`)

- **Namespace & classes:** `g3.StraightSkeleton2d`, `g3.StraightSkeleton2dOptions`, `g3.StraightSkeleton2dResult`, `g3.PolygonRoofGenerator`, `g3.PolygonRoofResult`
- **Example & design:** [StraightSkeletonExample.cs](../examples/StraightSkeletonExample.cs), [STRAIGHT_SKELETON_2D.md](../internal/design/STRAIGHT_SKELETON_2D.md)
- **What it does:** `StraightSkeleton2d` computes the unweighted 2D straight skeleton of a simple `GeneralPolygon2d` with arbitrary holes via corrected wavefront propagation (SLAV). `PolygonRoofGenerator` builds a closed, outward-oriented `DMesh3` either as a full hipped roof (`FullRoof`) or truncated at `BevelWidth` with a flat top (`Bevel`).
- **Exactness & invariants:** Event ordering, simultaneous multi-way clustering, CCW cyclic fan pairing, and antiparallel collapses use certified `ExactInterval` filters and exact Besicovitch radical-sum arithmetic with zero epsilon guesses. Power-of-two scaling (`2^k`) produces bit-identical topology and scaled outputs.
- **Triangle groups (`PolygonRoofGenerator`):** Bottom cap at `z = 0` uses group `BottomCapGroupId` (`0`), flat bevel top cap uses `FlatTopGroupId` (`1`), and each sloped face uses `RoofFaceGroupBase + InputEdgeId` (`2 + e`) with vertex height `z = Slope * d` to its supporting edge line.
- **Limits & refusals:** Rejects null, non-finite, self-intersecting, zero-length, or 180-degree foldback rings and misplaced/crossing holes (`InvalidInput`). Refuses with a concrete reason when exact radical precision (`MaxRadicalBits`, default `4096`) or the global work budget (`MaxWorkSteps`, counting event pops, split-cache probes, and collinear-cut boundary steps) is exceeded, or when double rounding or an invariant fails. Never reports an unverified skeleton or dirty mesh as `Success`.
- **Exact-time bevels & sensitivity:** A bevel depth set exactly to a rounded skeleton event `Time` may be refused (for example with `RoundingFailed` or an invariant refusal) because exact arithmetic resolves the truncation right on a degenerate event; ordinary depths rarely hit this. Where two reflex corners meet exactly, a small coordinate perturbation can change the resulting roof visibly, which is an intrinsic property of the straight skeleton rather than a solver error.
- **Cleanliness gate (`PolygonRoofGenerator`):** Prefers full `MeshRobustRepair.NotCleanReason == ""` (trying direct assembly and certified `<= 4 * Slope * ulp + 2 * ulp` internal micro-edge contraction for 1-ULP near-simultaneous clusters). For genuine sub-threshold ridges that cannot be collapsed within 4 ULP, accepts only meshes with zero closed, manifold, orientation, or exact self-intersection defects and strictly positive exact 3D area on every triangle.

---

## Loop Nesting & 2D Convex Hull (Core Library)

- **Solid regions from arbitrary loops (`g3.PlanarComplex.FindSolidRegions`):** Groups outer rings and nested holes purely by containment regardless of input winding. Note that default simplification tolerance is `0.1` (absolute); set it smaller or `0` for closely spaced loops. A hole that crosses or touches another hole, or lies in it, is left out and listed in `DroppedHoles`. With `TrustOrientations`, a hole that crosses or touches its outer loop, or lies inside two, becomes a polygon of its own and is listed in `HolesAsSolids`; without it that is not listed. Check both lists before using the result.
- **2D convex hull (`g3.ConvexHull2`):** Construct `new ConvexHull2(IList<Vector2d> vertices, double epsilon, QueryNumberType queryType)` with `QueryNumberType.QT_DOUBLE` (exact side tests) or `QT_INT64` (2^20 rounded grid); `QT_RATIONAL`, `QT_INTEGER` and `QT_FILTERED` are not implemented (`NotImplementedException` on a two-dimensional point set). `epsilon` only decides whether the points count as one point or one line; a point that is not finite throws `ArgumentException`. Coordinates are scaled by an exact power of two internally so small extents behave consistently.
- **`ConvexHull2` ring:** with `QT_DOUBLE` it is counterclockwise, has every corner of the hull, and can also have input points on an edge between two corners; remove those with `ExactPredicates.Orient2d(previous, point, next) == 0`.
- **Hull result:** Read `Dimension` (`0`, `1`, or `2`), `NumSimplices`, `HullIndices`, and `GetHullPolygon()`; the last two are `null` below dimension 2 ([Meshing2DExample.cs](../examples/Meshing2DExample.cs)).

```csharp
using System.Collections.Generic;
using g3;

var hull = new ConvexHull2(points, 0.0, QueryNumberType.QT_DOUBLE);
if (hull.Dimension == 2) {
    Polygon2d poly = hull.GetHullPolygon();
    int[] indices = hull.HullIndices;
}
```

---

## 3D Tetrahedral Meshing (`MeshTetrahedralization`)

- **Namespace & classes:** `gs.MeshTetrahedralization`, `gs.TetMeshMarkers`, `gs.TetMeshWriter`
- **Input / mutability:** Takes any triangle mesh (including soups, open or self-intersecting meshes) and builds a valid volumetric tetrahedral mesh; the input is not changed.
- **Two ways, chosen by itself (`Method`, default `Automatic`):**

| Input and options | How the tets are made |
|---|---|
| closed, no size or wrap option set | without a wrap, by [`MeshEnvelopeTetrahedralization`](#tets-inside-a-closed-surface-without-a-wrap-meshenvelopetetrahedralization): the border lies within 0.1 % of the diagonal of the input, on both sides of it; few, large tets; hollow spaces stay empty |
| the same, but that way refuses it | alpha wrap; `EnvelopeRefusal` says why, `Counts["envelope_fallback"]` is 1 |
| open, or any size, wrap, crease or improvement option set, or all limits on the shape off, or `Method = AlphaWrap` | alpha wrap: the tets fill a surface around the input and enclose it; smaller tets near the surface |

- **How often it is right:** on 176 closed Thingi10K models it had never seen the default gave a right result for 96 % (95 % interval 92 to 98 %), the wrap alone for 73 %. At the median a tenth of the tets, 0.2 instead of 2.5 % volume difference. On 49 further models it was 98 against 76 %. Numbers: [issue 4466](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/4466#issuecomment-8172038152), [second run](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/4466#issuecomment-8177553576).
- **Time:** 1.4 times that of the wrap at the median, 2.7 times in total (49 models, 4 cores). Most models take seconds, a few take minutes where the wrap needs seconds. Memory: at most 3.5 GB in that run, 1.6 GB with the wrap.
- **When to ask for the wrap (`Method = AlphaWrap`):** the tets have to enclose the input, every model has to be done in seconds, or many tets of about the same size are wanted. For smaller tets set a size (`TargetEdgeLength`, `TargetTetCount`), which selects the wrap too. An option set to its default value does not count as set.
- **With a time limit (`CancelF`):** a cancel ends the call, also while it works without a wrap; the wrap is not tried then and `Result` is null. A limit that was enough for the wrap can now give no tets, so ask for the wrap where a limit counts.
- **Which way it was:** `Counts["envelope"]` is 1 without the wrap; `Wrap` is null then and `UsedAlpha` is 0. `SmallPartsKept` is `false` if tiny parts or hollow spaces (below 1 % of the diagonal) were lost, added or joined to others; it is `null` for the wrap, which often loses them too.
- **What follows from here to the next heading is about the wrap,** except the limits (`MaxVolumeError`, `RequireSameTopology`, `RequireSameSolid`, `MaxWholeDistance`), `Fidelity` and `Targets`, which are the same for both.
- **Guarantees & limits:** The result is a valid tetrahedral mesh; `TetMeshQuality.NotValidReason` checks it exactly (null when every tet is exactly positively oriented, every facet is matched or on the boundary, and the boundary is a closed 2-manifold). Reports target compliance (a measurement of the output, not a promise) (`Targets`) against `SliverDihedralDegrees` (default `10°`) and `MaxRadiusEdgeRatio` (default `2.0`). Boundary triangles receive a marker (nearest input triangle's group ID if present, else triangle ID) and tets receive a connected-component region ID.
- **Default compound rescue (`RescueCompoundMaxBadTets = 4`):** On by default when `1..4` bad tets below `SliverDihedralDegrees` (or failing `MaxDihedralDegrees` when active) remain after the improvement and rescue passes.

  Tries transactional seed splits/contractions with temporary quality dips and `O(cavity)` rollback (Klingner & Shewchuk 2007), adding zero work when `0` or `> 4` bad tets remain (`Counts["improve_rescue_compound_passes"]`, `_attempts`, `_accepted`). Details: [TET_MESHING.md](../algorithms/TET_MESHING.md) 17.21.
- **Fidelity to the input:** the tets fill the alpha wrap, which fills everything narrower than alpha (2.5 % of the diagonal at the first try) and adds an offset on every side.

  So `Success` also needs a volume within `MaxVolumeError` (default `0.05`, 5 %) of the input's, the same through holes and parts (`RequireSameTopology` and `RequireSameSolid`, default `true`), and surfaces at most 2 % of the diagonal apart (`MaxWholeDistance`, default `0.02`).

  If the first try misses one, `Compute()` tries up to three finer wraps (`FidelityRetries`; 100 / 2400 and 200 / 5000 from the defaults, about 6 and 23 times the tets; the third below).
- **Thin walls:** the offset lies on both sides of a wall, so it adds about `UsedOffset * area / volume` to the volume error. If the second finer wrap misses only the volume limit, and without that part the error is below 80 % of the limit, a third one keeps its size and makes the offset as fine as needed, at most 20 times. `FidelityRetries = 2` leaves it out.
- **Tries that are not meshed:** the first two wraps are not meshed or checked if their volume alone proves that they are above `MaxVolumeError`. The result is the same as with them, for about 7 % less time on usual models and up to half on slow ones. This is done for limits up to 0.2 and sizes from the defaults on. `Counts["fidelity_retries"]` counts these tries too. It needs a closed, consistently oriented input and no crease, size or `MaxSurfaceDeviation` option; a run with a `CancelF` of its own meshes every try, so that a cancelled one has the best try so far.
- **If no try is within the limits,** `Compute()` returns false with `TetStatus.InputNotFollowed`; `Result` is the best try, a valid mesh, and `Error` says what it misses.
- **To accept more:** set the limit that `Error` names higher, eg `MaxWholeDistance = 0.05` for 5 % of the diagonal; `0` turns a distance or volume limit off, `RequireSameSolid = false` only reports other parts and holes of an input whose faces cross. `MaxVolumeError = 0` with `RequireSameTopology = false` turns all of them off, unless `MaxWholeDistance` or `RequireSameSolid` is set by hand, and gives the first try as it is.
- **Limits that depend on others:** `RequireSameTopology = false` alone turns `RequireSameSolid` off too. `MaxRelativeDistance` looks at the vertices only and does not raise `MaxWholeDistance`: to accept 10 %, set both to `0.1`. With a `SurfaceTolerance` above `0.01` tets within that tolerance are accepted up to twice the tolerance, unless you set `MaxWholeDistance`.
- **What the limits refuse:** on 200 random real models they refused 23 results that had another shape than the input and three that were right (surfaces 2.1, 2.4 and 3.7 % apart). The checks and finer tries took about 22 % more time in total, for half of the models less than 10 %.
- **Cancel and tet counts:** with the wrap, a cancel during the check or a finer try returns `Cancelled` with the best try so far in `Result`; without it a cancel leaves no tets. With `TargetTetCount` the limit is checked, but no finer try runs.
- **Open inputs:** a finer wrap can go through an opening and follow the surface from both sides, a thin shell in place of the solid. Such a try stops before it is meshed, and so does one whose wrap has more than 400,000 triangles; `Error` says so. A finer try keeps the smallest tet size of the first and ends at 400,000 added points. Close the opening first (`MeshRobustRepair`), or accept the default try with `MaxVolumeError = 0` (an open input has no holes to compare, and its distance is measured from the input to the tets only).
- **Numbers of a result (`Fidelity`):** `VolumeError` is the number judged: volume outside the input plus volume of the input without tets. One closed part that does not cross itself is measured by its exact signed volume (`VolumeDrift`, `NaN` for an open input); every other input by samples against the winding number (`ExcessVolume`, `MissingVolume`). `NaN` means that it cannot be measured, eg an open part that fills less than about 0.3 % of its bounding box; `Error` says so and the result is no `Success`. The largest vertex distances both ways are measured too.
- **Exact where samples are not enough:** samples scatter, and triangles that are turned over mislead them. So near the limit (from about 3.7 % for a limit of 5 %) up to 16 times as many samples are taken, and exact booleans measure a closed input before samples refuse it, or if they still leave a doubt. An input that is not closed keeps the best estimate.
- **Triangles that are turned over:** the exact measure takes each part the way the larger share of its surface is oriented. So a hollow with more than half of its surface turned over counts as solid.
- **Small holes:** the volume does not see a filled hole that is small against the part. `RequireSameTopology` does: no through hole filled, no parts joined, no narrow gap bridged in places. It compares the numbers of shells and holes, so one lost and one added hole cancel out; inputs that are open or cross themselves are not compared (next point). For filled pockets there are `MaxRelativeDistance` (off by default, at the vertices) and the limit that is on, `MaxWholeDistance` (below).
- **Inputs of several bodies, or that cross themselves:** a result with other parts, through holes or hollow spaces is no `Success` (`RequireSameSolid`), and `Fidelity.SolidTopology` says how it compares (`Same`, `Different`, `NotComparable`). It compares with the solid of the input, from an exact boolean (`InputShape`, `ResultShape`).

  `ShapeNote` says what differs, or why it could not be checked: the input is open, or its counts are not certain, because parts of it touch or leave slits narrower than about 0.01 % of the diagonal. Such a result passes. `RequireSameSolid = false` with `CheckCrossingInput = false` leaves this out.
- **Limits of that check:** where parts touch anywhere, another number of through holes is `NotComparable`, also if the filled holes are elsewhere. The holes of all bodies are counted together. A body stored inside out counts as a body, but where it overlaps another one the solid has a gap.
- **How far the surfaces are apart:** `Fidelity.WholeSurfaceDistance`, an upper bound that is at most 0.05 % of the diagonal too large, between vertices too. `SurfaceDistance` and `MaxRelativeDistance` look at the vertices only and miss eg a filled groove. Faces inside the input and in slits narrower than 0.01 % of the diagonal do not count. For an open input it is measured from the input to the tets only.

  `MaxWholeDistance` (default `0.02`) refuses a result above 2 % of the diagonal, after finer tries. A value below the limit can count such faces, which makes it larger but not above the limit. Without the limit `MeasureDistance = true` reports it.
- **Not counted by `RequireSameSolid`:** pieces and hollow spaces below 1 % of the diagonal, pieces thinner than 0.01 % and hollow spaces thinner than 0.2 %.
- **Bodies that touch:** they may be joined in the tets, but none may be missing. More than half of each body has to be in the tets, or within 0.2 % of the diagonal of them. So a sheet up to 0.4 % of the diagonal thick that lies on another body can be missing without being noticed, between two bodies one up to 0.9 %.
- **Following a CAD part closely:** for less than 5 %, set the wrap yourself: alpha bridges narrow concave detail, so a smaller offset alone is not enough. `RelativeAlpha = 400` with `RelativeOffset = 10000` kept volume drift within 1 %, surface distance within 0.5 % of the diagonal and every dihedral angle above 5° on 58 of 73 closed CAD parts with at most 400 vertices (median drift 0.5 %, worst 3.3 %; 3 to 48 s, median 10 s).
- **The cost of 400 / 10000** on five of them against the defaults: 59 to 105 times the tets and 12 to 25 times the time. `RelativeAlpha = 300` met it on 53, with about 40 % fewer tets. Check `Fidelity` on your own input. Measurements: [issue 2736](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/2736).
- **Example:** [TetMeshExample.cs](../examples/TetMeshExample.cs)
- **Further reading:** [TET_MESHING.md](../algorithms/TET_MESHING.md), [TetMeshBenchmark README](../../benchmarks/TetMeshBenchmark/README.md)

### Tets that fill the input itself (`KeepInputSurface`)

The tets of the wrap fill a surface around the input, those without a wrap one within a tolerance of it. `KeepInputSurface = true` fills the input itself: the boundary of the tets lies on the input faces (within about 1e-6 of the diagonal), sharp edges and thin parts stay, and small parts need far fewer tets than a fine wrap. Example: [TetKeepSurfaceExample.cs](../examples/TetKeepSurfaceExample.cs), design: [TET_KEEP_SURFACE.md](../internal/design/TET_KEEP_SURFACE.md).

- **Input:** closed, consistently oriented, no triangle without area, no faces that cross or touch, at most `KeepSurfaceMaxVertices` vertices (default `400`, after merging equal positions). Anything else is refused with `TetStatus.InputNotSupported`, and `Error` says why. Repair first with `MeshRobustRepair` if the input is defective.
- **Hollow solids** are meshed with the space inside empty, unlike with the wrap, which refuses them.
- **Guarantee:** every result passes `TetMeshQuality.NotValidReason`. The mesher never falls back to the wrap: if it cannot keep the surface, `Status` is `WorkLimitReached` or `SurfaceNotKept` and `Result` is null.
- **Checks of the default mesher:** `MaxVolumeError`, `RequireSameTopology`, `RequireSameSolid`, `MaxWholeDistance` and `MaxRelativeDistance` apply here too. There are no finer tries (`FidelityRetries`), because there is no wrap to refine.
- **Angles are not guaranteed:** the improvement stops once at most 1 % of the tets are below 5°. Check `Targets`. A sharp edge or a thin wall of the input limits what is possible, and long thin parts are the usual reason for a miss.
- **Changed triangles:** triangles inside a flat face may be cut differently (the volume of a part changes by at most 0.001 % by that), and points are added on edges and faces. All input vertices stay.
- **Other options:** wrap, size and crease options are not used; the options of the improvement (`Improve`, `SliverDihedralDegrees`, `MaxImproveVisitsPerVertex`, ...) are. `CancelF` works in every stage.
- **Time:** seconds for most small CAD parts, up to a few minutes for a part near 400 vertices. With a higher `KeepSurfaceMaxVertices` the number of split points the edges need decides, not the size: some larger parts work in minutes, others end with `WorkLimitReached`. The work is limited by counts, not by a clock, so a result is the same on every machine.

### Tets within a tolerance of the input (`SurfaceTolerance`)

`SurfaceTolerance = 0.001` first tries to mesh a simplified copy of the input that stays within 0.1 % of the bounding box diagonal, and uses the alpha wrap only if that is refused. It suits detailed models: about 8 times fewer tets than the wrap at the median, narrow gaps and hollow spaces stay open. It is no way to mesh what the wrap cannot: it solved 88 of 100 random models, the wrap 86. Example: [TetSurfaceToleranceExample.cs](../examples/TetSurfaceToleranceExample.cs)

- **Which one was used:** `SurfaceToleranceRefusal` is null and `Counts["surface_tolerance"]` is 1 if the result is within the tolerance. Otherwise `SurfaceToleranceRefusal` says why the wrap ran, `Counts["surface_tolerance_fallback"]` is 1, and the result is the same as without the option.
- **Reasons for the wrap:** the input is open, has more than `SurfaceToleranceMaxTriangles` triangles (default `250000`), stays too detailed after simplifying, needs too much work, loses a part on the way, has more than 1 % of its tets below 5°, or misses one of the limits of the default mesher. A wall about as thin as 40 times the tolerance or less can miss the volume limit.
- **Guarantee:** every result passes `TetMeshQuality.NotValidReason`. The boundary of the tets is nowhere farther from the input than the tolerance; the other way, from the vertices on the outside of the input to the tets, it is at most twice the tolerance, else the wrap runs. `Fidelity.SurfaceDistance` measures both.
- **Volume:** `Fidelity.VolumeError` is measured by exact booleans here: the volume of the tets outside the input plus that of the input without tets. Do not call `Fidelity.Judge` again on such a result: it takes a closed input as covered, and its number is too low.
- **Defective input:** parts that cross each other or themselves are joined exactly first. A part stored inside out that crosses another part would be lost by that, so such an input goes to the wrap, and so does an open one.
- **Hollow solids** keep the space inside empty; with `FillEnclosedCavities` it is filled.
- **Fewer flat tets (`FinishSurfaceTolerance`, default off):** improves the finished tets once more, without stopping once at most 1 % are below 5°. The new tets are used only if they pass every check above, their smallest angle is not smaller and no more of them are below 5°; `Counts["surface_tolerance_finish"]` is `1` then, else `0`. On 100 random real models it took 19 % more time and 9 % more tets where the input was meshed within the tolerance; 24 of those 76 results still had tets below 5°, 44 without the option.
- **Edges** of the input can move by the tolerance too, so sharp edges are not kept exactly. Use `KeepInputSurface` for that; if both are set, `KeepInputSurface` counts.
- **Other options:** size, wrap and crease options act on the wrap only. `CancelF` ends the call without starting the wrap.
- **Time:** about three times that of the wrap at the median, from seconds to several minutes; a try that ends in the wrap costs its time on top. The work is limited by counts, not by a clock, so a result is the same on every machine.

### Tets inside a closed surface without a wrap (`MeshEnvelopeTetrahedralization`)

**Usable with stated limits, closed inputs only.** A class of its own that fills a closed surface directly. The border of the tets stays within `Tolerance` (default `0.001`, 0.1 % of the bounding box diagonal) of the input. Example: [EnvelopeTetExample.cs](../examples/EnvelopeTetExample.cs). How it works: [ENVELOPE_TET_MESHING.md](../algorithms/ENVELOPE_TET_MESHING.md)

| You want | Use |
|---|---|
| tets from any input, also open or damaged | `MeshTetrahedralization` with its defaults: this class for closed inputs, the wrap for the others |
| the same in the shortest time, or tets that enclose the input | `MeshTetrahedralization` with `Method = AlphaWrap` |
| fewer tets near the input's surface, with the wrap as fallback | `SurfaceTolerance` |
| another tolerance or edge length, or no fallback to the wrap | `MeshEnvelopeTetrahedralization` |
| the input's own triangles as the border, small parts | `KeepInputSurface` |

- **How often it works:** on 212 closed Thingi10K models it had never seen it gave a right result for 97 % (95 % interval 94 to 99 %), `SurfaceTolerance` for 86 % and the wrap for 81 %. On 100 closed CAD parts of one library it was 94 % (88 to 97 %) against 85 and 75 %. On 204 closed web models it was 78 % (72 to 83 %) against 67 % for `SurfaceTolerance`; models that cross themselves are the hard ones (88 of 130, the others 71 of 74). Scans are not measured yet. Numbers: [Measured](../algorithms/ENVELOPE_TET_MESHING.md#measured).
- **Input:** closed. Parts may cross or touch and become one solid; hollow spaces stay empty; a closed shell with some faces wound the wrong way is turned. An open surface is refused with `InputNotSupported`: close it first, eg with `MeshRobustRepair`.
- **`Success`:** the tets are valid (`TetMeshQuality.NotValidReason`), no dihedral angle is below 1° and at most 1 % of the tets are below 5°. The limits on volume, parts, holes and distance are those of `MeshTetrahedralization` with the same names and defaults (`MaxVolumeError`, `RequireSameTopology`, `RequireSameSolid`, `MaxWholeDistance`).
- **The tolerance holds one way:** no point of the tets' border is farther than `UsedTolerance` from the input. The other way, from the input to the border, is only measured and limited by `MaxWholeDistance` (2 %); read `Fidelity.WholeSurfaceDistance`. Sharp edges can move by the tolerance.
- **What a `Success` does not promise:** parts and hollow spaces below 1 % of the diagonal (hollow spaces also if thinner than 0.2 %) can be lost or added, or joined to a part that they touch. `SmallPartsKept` is `false` then (`null` if not compared, eg with `RequireSameSolid = false`), and `Counts` has their numbers (`small_parts_input`, `small_parts`, `small_hollows_input`, `small_hollows`).

  One right at the limit can count as small on one side only, so compare the sums with `Fidelity.InputShape` and `ResultShape`. Where parts touch, the number of parts and holes can be uncertain: that is a success with `Fidelity.SolidTopology == NotComparable`, and `Fidelity.ShapeNote` says why.
- **Volume error:** `Fidelity.VolumeError` is the space that only one of input and tets fills, over the input's volume. On 206 right results on Thingi10K it is 0.5 % at the median, above 1 % for 56 of them and at most 4.9 %. With `MaxVolumeError = 0.01` a result above 1 % is no `Success`; one between 1 and 2 % is tried once more with half the tolerance.
- **No success:** `Status` and `Error` say why. With `InputNotFollowed` and `TetsTooFlat` the tets are still in `Result`. The class has no fallback; `MeshTetrahedralization` goes on with the wrap then.
- **Thin walls:** if a limit on the shape is missed, it runs once more with half the tolerance (`RetryFiner`). For walls near or below twice the tolerance set a smaller `Tolerance`.
- **Sharp edges:** an input with edges sharper than about 5° is mostly refused with `TetsTooFlat`, as the tets there are as flat as the edge.
- **Size:** `EdgeLength` (default 5 % of the diagonal) is the length aimed at inside; tets get smaller where the shape needs it.
- **Time:** at the median about twice that of the wrap (275 real models; three times above 10,000 triangles), seconds for most models, minutes for some. The work is limited by counts (`MaxWork`, a work limit per input triangle, `MaxTets`), not by a clock: the result is the same on every machine and with any `MaxThreads`. `MaxThreads = 1` keeps everything on the calling thread; 0 (default) uses all cores. `CancelF` ends the call.

### Limit of the wrap: enclosed cavities are refused (#2081)

Without the wrap a hollow space stays empty, so this concerns inputs that go to the wrap. The alpha wrap sees the outer surface only, so the tets of a hollow solid (a closed inward shell nested inside an outward one, eg a box minus an inner box, a hollow sphere) would fill the cavity: one boundary shell, more volume. Such an input is refused: `Compute()` returns false with `Status` `TetStatus.CavityInput`, `Result` null, and `Error` naming the cavity and its encloser (triangle counts, first triangle, box).

The nesting is the one `MeshPostRepairCleanup` uses for inverted components (interior samples, winding numbers, surfaces that do not meet; open components are not shells): a shell inside another with the *same* orientation (an insert in a housing, overlapping solids) is not a cavity and is meshed as the outer solid; disjoint solids are meshed as usual; an inside-out hollow solid is a cavity too, and so is a flipped insert (a closed inside-out part nested once in an outward one): the geometry cannot tell it from a cavity, so it is refused as one (mesh it with `FillEnclosedCavities`, or repair its orientation first).

The nesting is by parity, so a stack of shells A outward, B outward inside it, C inward inside B, D inward inside C is not reported (C is nested twice, D three times with the orientation of C) and is meshed filled. A component of zero volume (a flat closed sliver) has no orientation and is never a cavity.

Not found (meshed filled): a cavity whose surface touches its encloser's, or one that a third shell crosses (crossing shells have no nesting). The check runs before the wrap on a finite input (non-finite coordinates stay the wrap's `InvalidInput`), so it takes precedence over the wrap's other refusals (eg coordinates outside its range); `CancelF` is checked after it (`Cancelled`).

`FillEnclosedCavities = true` (g3cli: `--fill-enclosed-cavities`) meshes the input with the cavity filled. Meshing the cavity as a hole is a roadmap item ([alpha wrap and repair](../internal/roadmap/alpha-wrap-and-repair.md#open-for-the-future-2026-11-15)).

### Limit: radius-edge next to the fixed boundary

The boundary is the alpha wrap's surface, and the refinement never splits a boundary triangle. Delaunay refinement reaches its radius-edge bound only if it may split boundary triangles that a bad tet encroaches (Shewchuk 1998; TetGen with a preserved boundary, `-Y`, makes no promise either).

So `MaxRadiusEdgeRatio` (default `2`) is **not reached next to the boundary** in general: tets there whose circumcentre lies beyond the surface stay (`Counts["unrefined_bad_tets"]`, `Targets.TetsAboveRadiusEdge`, `Targets.RadiusEdgeMet`; all within half an alpha of the surface). Measured with the defaults: 0 on a sphere, 24-65 of 3.5k-11k tets on a torus, a box with a hole and a twisted bar.

The smallest dihedral angle is not affected (stage 2 works on it; it has no radius-edge objective).

It gets much worse when the interior size (`TargetEdgeLength`, `SizeFunction`) is finer than the wrap's surface spacing: the interior tets shrink, the boundary triangles do not (sphere at `h` = diagonal / 40: 419 of 76k tets; at / 60: 3729 of 255k). Remedies: a finer wrap (`RelativeAlpha`), or the opt-in `BoundaryFollowsSize` below. Details and measurements: [TET_RADIUS_EDGE_AT_SURFACE_2026-11.md][o2].

### Opt-In Controls

- **Interior size control:** `TargetEdgeLength`, `SizeFunction`, and `GradingFactor` refine interior tets independently of the boundary wrap spacing (`RelativeAlpha`); sizes below `alpha / 4` are clamped (`Counts["size_clamped_tets"]`).
- **Curvature size field (`CurvatureSizingFactor`, off by default):** Targets `CurvatureSizingFactor / k_max` at valid wrap vertices (`MeshPrincipalCurvature`, 1 smoothing round), graded into the interior with slope `GradingFactor` (or `0.5` when unset) and clamped below by `0.25 * UsedAlpha`. Combines with other size options by minimum.
- **Target element count (`TargetTetCount`, off by default):** Estimates `h` and `RelativeAlpha` from volume via the `1.43 * V / (0.12 * h^3)` fit on box, sphere, cylinder, and torus (closed solids land within `1.01x-1.42x` on attempt 1, including `thin_plate`/`thin_torus`).

  Scales all active size fields globally without mutating caller options, with at most one retry outside `[0.5x, 2x]` (`Counts["target_tet_count_retry"]`, `target_tet_count_retry_kept`). Clamps `RelativeAlpha` to `[min(2, maxRA), maxRA]` (`maxRA = min(200, RelativeOffset / 4)`), interior sizes to `0.25 * UsedAlpha`, and never exceeds `MaxSteinerPoints`. See [TET_MESHING.md](../algorithms/TET_MESHING.md) 17.19.
- **Boundary follows the size (`BoundaryFollowsSize`, off by default):** With `TargetEdgeLength`, `SizeFunction`, or `CurvatureSizingFactor`, re-wraps with a graded local alpha `0.6 * h` at the input surface (floored at `max(alpha / 4, 3 * offset)`, with angle refinement and half-gradation dihedral retry).

  Cuts most `r-e > 2` boundary tets; costs ~2–4× time on small/curvature meshes (~1.1–2.2× on dense uniform `h`). `Counts["boundary_size_fine_samples"]`, `Counts["boundary_size_wrap_failed"]`; numbers in [TET_MESHING.md](../algorithms/TET_MESHING.md) 17.20.
- **Surface fidelity (`MaxSurfaceDeviation`, `LocalAlphaPasses`):** Experimental (measured on 39 real models only, #4500). Locally refines wrap `Alpha` down to `alpha / 4` (graded with slope `0.25`) where the wrap deviates from the input by more than `MaxSurfaceDeviation` (raised to at least `2 * offset`), capturing concave detail and narrow gaps with roughly half the tets of a uniform finer alpha. Requires triangle inputs; `LocalAlphaPasses` accepts `1..3` (default `1`; any other value is taken as `1`).
- **Better angles (`FinalDihedralDegrees`, default `0` = off):** Improves the finished tets once more until no dihedral angle is below this many degrees. `15` suits most inputs; it takes about 10 % more time and gives about 1 % fewer tets. The new tets are used only if their smallest angle is not smaller and they meet the limits on the input, so this option never turns a success into a failure. `Counts["final_angle"]` is `1` if they are used and `0` if not. Details: [TET_MESHING.md](../algorithms/TET_MESHING.md) 17.22.
  - It does not run where the first improvement missed `SliverDihedralDegrees`, with `Improve = false`, with `KeepInputSurface`, or on a result of `SurfaceTolerance`.
  - **Price:** the improver works for the dihedral angles only. More tets miss `MaxRadiusEdgeRatio` (about 30 % more on generated solids), and an input that met it before may miss it now. Check `Targets.TetsAboveRadiusEdge` if you need that ratio.
  - **Large values:** above about 25 degrees the time grows steeply; at 36 degrees some small meshes ran 200 times as long. Set `MaxImproveVisitsPerVertex` there.
  - Prefer it to a larger `SliverDihedralDegrees`, which also changes the refinement and every finer try and costs more time.
- **Improvement work cap (`MaxImproveVisitsPerVertex`):** Caps bad-tet improvement visits per stage-1 vertex deterministically (counted, not timed) to bound worst-case runtime (`Counts["improve_work_cap_reached"]`).
- **Stall stop (`StallStopPasses`, off by default):** Ends the improvement passes when that many passes in a row neither remove 1 % of the tets below `SliverDihedralDegrees` nor raise the worst angle by 0.1 degrees (counted, not timed). Only floors above the default `10` need it.

  On a thin plate (10 x 10 x 0.1, floor 30), `10` takes the improver from 130 s to 48 s, with the same worst angle and 6 % more tets below the floor; `20` takes 55 s with 5 % more. Small inputs barely gain, and they can lose a little of the worst angle (0.01 degrees on a box). On Thingi10K meshes at floor 20-30, `10` leaves 1-36 % more tets below the floor.

  So it stays opt-in: use it for slow plate-like inputs where time matters more than the last slivers. Details: [TET_MESHING.md](../algorithms/TET_MESHING.md) 17.17.
- **Compound rescue above 4 bad tets (`RescueCompoundMaxBadTets`, default `4`):** By default compound rescue skips meshes with more than `4` bad tets remaining after standard rescue (as without it). Raise `RescueCompoundMaxBadTets` or set it to `0` or less (no cap) to opt in on larger bad clusters (respects `MaxImproveVisitsPerVertex`, `MaxDihedralGuard`, `MaxDihedralStaged`; runs independently of `StallStopPasses`). Details: [TET_MESHING.md](../algorithms/TET_MESHING.md) 17.21.
- **Crease and corner preservation (`CreaseAngleDegrees`, default `0` = off):** Experimental (measured on 24 real models only, before the corner step was added, #4500). When positive, runs the sharp-feature pass (`AlphaWrapFeaturePass`: planes, creases, 3+ plane corners, and bounded retry) on the boundary wrap before tetrahedralization ([TET_MESHING.md](../algorithms/TET_MESHING.md) 17.14).
- **Export formats (`TetMeshWriter`):** Writes Medit `.mesh`, Gmsh `.msh` (4.1 or 2.2), and legacy ASCII VTK `.vtk` (`TetMeshReader` reads them back). Refs store `marker + 1` and `region + 1` (`0` = unmarked).

### Size Control: Curvature, Target Element Count, and Boundary Sizing

All size-control options on `MeshTetrahedralization` are opt-in and off by default. Setting one selects the alpha wrap, also for a closed input. See [TetMeshSizeControlExample.cs](../examples/TetMeshSizeControlExample.cs) for a compiled walkthrough and [TET_MESHING.md](../algorithms/TET_MESHING.md) §17.18–17.20 for design details and benchmarks.

| Option | Default | Effect | Key limits & counts |
|---|---|---|---|
| `CurvatureSizingFactor` | `0` (off) | Sets local target edge length `factor / k_max` from smoothed principal curvature on the wrap, graded into the interior (`GradingFactor`, else `0.5`) and clamped below by `0.25 * UsedAlpha`. | Combines by minimum with `TargetEdgeLength`, `SizeFunction`, `GradingFactor`. `Counts["size_clamped_tets"]`. |
| `TargetTetCount` | `0` (off) | Estimates `h` and `RelativeAlpha` from volume (`1.43 * V / (0.12 * h^3)`) and scales all active size fields globally without mutating caller options; at most one retry outside `[0.5x, 2x]`. | Never exceeds `MaxSteinerPoints`; `RelativeAlpha` clamped to `[min(2, maxRA), maxRA]`. `Counts["target_tet_count_retry"]`, `target_tet_count_retry_kept`. |
| `BoundaryFollowsSize` | `false` | Re-wraps with graded local alpha `0.6 * h` for `TargetEdgeLength`, `SizeFunction`, or `CurvatureSizingFactor` (floored at `max(alpha / 4, 3 * offset)`). | Cuts most `r-e > 2` boundary tets; ~2–4× time on small/curvature meshes (~1.1–2.2× on dense uniform `h`). `Counts["boundary_size_fine_samples"]`, `boundary_size_wrap_failed`. |

In `g3cli tetmesh`, pass `--curvature-sizing-factor`, `--target-tet-count`, and `--boundary-follows-size` (see [mesh-commands.md](../../tools/g3cli/docs/mesh-commands.md#tetmesh)).

---

## Polyhedral and Cut-Cell Volumetric Meshing (`PolyhedralCutCellMesher`)

- **Namespace & classes:** `g3.PolyhedralCutCellMesher`, `g3.PolyhedralMesh3`, `g3.PolyhedralCutMode`, `g3.RationalPlane`, `g3.PolyhedralMeshMetrics`
- **Design & benchmarks:** [POLYHEDRAL_CUT_CELL_MESHING.md](../internal/design/POLYHEDRAL_CUT_CELL_MESHING.md), [PolyhedralCutCellMesherBenchmark README](../../benchmarks/PolyhedralCutCellMesherBenchmark/README.md)
- **Example:** [PolyhedralCutCellMesherExample.cs](../examples/PolyhedralCutCellMesherExample.cs)
- **What it does:** Converts closed multi-material solids (or a precomputed clean `ExactMeshPartition`) into a zero-offset conformal volumetric polyhedral cell complex (`DirectBRep`, `UniformGrid`, `AdaptiveOctree`, or `CustomPlanes`) using exact rational edge-plane intersections and direct polygon-with-holes slicing.
- **Guarantees:** Adjacent cells share bit-identical polygonal faces (`HangingNodeCount == 0`, `DanglingEdgeCount == 0`, `ExactNonPlanarFaceCount == 0`, `InvalidFaceLoopCount == 0`, `NonManifoldCellEdgeCount == 0`), exact per-cell and per-material `6*V` volumes are verified independently on the common power-of-two grid, enclosed cavities and weakly-simple pinched face loops (such as a box resting on a prism along a shared boundary edge) are preserved, separable non-manifold cell edges are radially split into edge-manifold cells, and power-of-two scaling is bit-for-bit invariant.
- **Limits:**
  - *Input & pinched edges:* requires closed, clean solids (`ExactMeshPartition.RoundingClean == true`); fails honestly (`PartitionFailed`, `BudgetExceeded`, or `TopologyError`) otherwise. A single connected material region pinched around a non-manifold cell edge that cannot be disconnected by radial pairing (e.g. a box minus an internal prism whose ridge lies on a box face in `DirectBRep` mode) is refused with `PolyhedralMesherStatus.TopologyError`; cutting across the pinched edge with a grid or custom plane disconnects it into conformal edge-manifold cells.
  - *Cell shape & rounded vertices:* arbitrary cut planes can create non-convex cells and arbitrarily small cut-cell volume ratios near sharp interfaces (`MinCutCellVolumeRatio` reports the worst ratio). Distinct exact vertices in `ExactVertices` can round to identical IEEE-754 `double` coordinates in `Vertices` on extreme slivers (`Metrics.CollidingDoubleVertexCount` reports the count).
  - *Touching solids:* after a rotation, rounded coordinates generally leave two touching faces not exactly coplanar. Where that leaves a gap, even of one unit in the last place, the cells of the two solids share no face there. Where the solids overlap, the common volume goes to one of them (`Rule`) and they do share the face; a grid mode can refuse such an input with `TopologyError`. Rotated solids that touch can so share all, a part or nothing of their common face.
  - *Budgets:* `MaxCells` defaults to `50,000` and `MaxFaces` defaults to `120,000` (returning `PolyhedralMesherStatus.BudgetExceeded` if exceeded), `GridResolution` is capped at `1024` per axis (`<= 1,000,000` grid cells), `OctreeMaxDepth` at `10`, and all slicing modes (`UniformGrid`, `AdaptiveOctree`, `CustomPlanes`) share a `2,000,000` bit-weighted slice face-visit budget.
  - *CustomPlanes caps:* capped at `4,096` planes, a `4,096`-bit raw numerator/denominator cap checked *before* grid shifting and bounds filtering (refusing out-of-bounds planes above `4,096` raw bits rather than skipping them), and a `256`-bit cap on in-bounds plane coordinates shifted onto the mesh's common power-of-two grid (`2^ScaleExponent`, so the effective world-space bit limit depends on `ScaleExponent`); within those caps, duplicate and on/outside-bounds planes are skipped.

---

## Volumetric Mesh Untangling and Hex Quality (`VolumetricMeshUntangler`, `HexMeshQuality`)

- **Experimental:** needs `#pragma warning disable G3EXP002` (see the README).
- **Namespace & classes:** `gs.VolumetricMeshUntangler`, `gs.VolumetricUntangleResult`, `gs.VolumetricUntangleStatus`, `gs.HexMeshQuality`, `gs.HexQualityStatistics`
- **Example:** [VolumetricUntanglerExample.cs](../examples/VolumetricUntanglerExample.cs)
- **What it does:** Untangles inverted tetrahedral (`TetMesh3` or `(vertices, Index4i[])`) and hexahedral (`(vertices, int[][])`) meshes using a 3D Garanzha et al. (2021) regularized barrier solver with deterministic greedy vertex coloring, parallel per-color `3x3` Gauss-Newton steps, and a globally positive-semidefinite Hessian.
- **Inputs & options:** Caller inputs are never modified. Boundary vertices are pinned automatically when `PinnedVertices` is null. Optional `RestVertices` defines per-element reference shapes for deformation untangling, and `TargetPositions` / `TargetWeight` adds soft vertex attraction. Phase 1 work is capped at `MaxStages * SweepsPerStage <= 4,096` (`MaxTotalPhase1Sweeps`, `SweepsPerStage` in `[1, 4,096]`), and `PolishSweeps` is capped at `256` (`MaxPolishSweeps`); exceeding a cap returns `InvalidOptions`.
- **Guarantees & limits:** Uses exact power-of-two working normalization and cross-platform `CoreMath` arithmetic (`Pow2Small`/`Pow2Large` scale invariance and `EnableParallel` vs serial are bit-identical).

  `Success` is returned only when every restored vertex is finite and every element passes exact `ExactPredicates.Orient3d` checks (plus Verdict's 9th principal-axes subtet via filter + `BigInteger` fallback and `ScaledJacobian > 0` for hexahedra); otherwise returns `InvertedElements`, `NonFiniteResult`, `InvalidInput`, `InvalidOptions`, or `Cancelled`.

  `IsHexValid` conservatively requires float `ScaledJacobian > 0`, so extreme slivers or overflowing-edge hexes report invalid.

<!-- Removed documents, at an earlier commit -->
[o1]: ../internal/design/MESHING2D_GRADED_SEEDING.md

[o2]: https://github.com/HarmenGrosseDeters/geometry3Sharp/blob/f30fc4b172493fbbe0a9ee4e6cbbd556a96aa0eb/docs/research/TET_RADIUS_EDGE_AT_SURFACE_2026-11.md
