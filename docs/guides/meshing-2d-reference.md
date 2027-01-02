# 2D meshing reference

Settings, statuses and limits of the 2D classes. Back to the [task page](meshing-2d-and-tet.md).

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
  - **Maximum angle (`MaxAngle`):** `double? MaxAngle`, valid in (60, 180] (180 is a no-op; anything else throws `ArgumentException`), null by default. Combined with `MinAngle`, `MaxArea` and `SizeFunction`; it also starts refinement on its own and applies in `Refine`. **Best effort:** the minimum-angle termination proofs do not cover splitting for the maximum angle, so a run is bounded by `SteinerLimit` and the work cap, and below 90° (all angles acute) there is no guarantee at all.

    With `MaxAngle` near 90° and small input angles (about 3°) the run goes on to the Steiner limit and ends with `SteinerLimitReached = true`; that fits "best effort". A triangle bad only by its largest angle is split at a point on the Voronoi edges near it whose whole cavity meets both bounds (after Erten and Üngör, ISVD 2009), else at its circumcentre.

    Refinement for the maximum angle starts once refinement for the other bounds has drained its queues (on the snap grid that phase's retries of refused points then run inside the second one), and the free Steiner vertices are first relocated to lower their stars' largest angles (input points and points on segments never move; not on the snap grid, not after the Steiner limit stopped the first phase, not in stars of more than 32 triangles): on graded inputs 100° costs about 1.4× the triangles of no maximum angle (6.6× with circumcentres alone), 95° finishes, and 90° finishes for `MinAngle` up to 20°; with `MinAngle` 30° or more and `MaxAngle` 90° the run usually stops at the Steiner limit.

    **`BadTriangles` changes when `MaxAngle` is set:** it then lists the union of the triangles below `MinAngle` and those above `MaxAngle`, so every triangle that still violates either bound is in it. On a locked edge of length `L` the area floor becomes the joint one of both bounds (`docs/internal/design/Q3_MAX_ANGLE.md`, section 3). The predicate is exact (floating-point filter with a proved bound, `BigInteger` fallback). Details and proofs: [Q3_MAX_ANGLE.md](../internal/design/Q3_MAX_ANGLE.md).
  - **Closed slices as rings:** Pass closed outlines and 3D-mesh slices as `Mesh2Ring` rather than plain `Points` + `Segments`. Without outer rings, `QualityMesh2` triangulates the convex hull and bridges recessed sides with thin exterior strips that can exhaust the Steiner limit.
  - **Exterior hull-sliver peeling (fallback on `PointLimit`):** Off the snap grid (`SnapTolerance == 0` and no `OutputDecimalPlaces`), when a hull-domain `Compute` or `Refine` run hits `PointLimit` and exterior slivers exist, `QualityMesh2` retries once after peeling exterior triangles reachable from the hull without crossing an input segment, losing an input point, or unattaching an input segment. Only triangles with `length / height >= 2,000` (exact, `2^k`-scale-invariant) whose apex stays within `length / 2,000` of their original hull edge are peeled.

    Inputs that succeed without hitting `PointLimit` are unchanged bit for bit, and if the retry still hits `PointLimit`, the first result is returned unchanged. Peeled runs report `ConstrainedMesh2.PeeledHullTriangleCount`, `ConstrainedMesh2.PeeledHullArea`, and a `"hull slivers peeled: ..."` diagnostic. Closed outlines are still better passed as `Mesh2Ring` so the domain matches the shape directly.

    A peeled mesh does not fill the convex hull: the count and the area of what is missing are in those two members, in the diagnostic and, for `mesh2d`, in `peeled_hull_triangles` and `peeled_hull_area`. `Refine` of such a mesh carries both over and adds what its own run peels.

    Small angles that the input forces lie between two constrained edges. These are input segments, hull edges and the chords of peeled strips, so the smallest ones are often between an input segment and a hull edge or a chord, not between two input segments.

    Limit: a segment that ends inside a strip keeps one triangle next to it in the domain. If the strip is a recess only about 1e-6 deep, that triangle is a sliver and refinement leaves angles down to 1e-8 degrees, some not between two constrained edges. The status is still `Success`, but `BadTriangles` lists them and they are not in `InputAngleExemptedTriangles`, so the caller sees them as the bad triangles that are not exempt; as a `Mesh2Ring` the outline has no such triangle.
  - **Small input angles & Steiner limits:** Small angles forced by input constraints remain and are counted in `BadTriangles`; their subset is identified by `InputAngleExemptedTriangles`, so callers can distinguish an input-forced angle from an unmet bound or limit. The exemption covers the minimum angle only: a triangle above `MaxAngle` that a locked boundary forces stays in `BadTriangles` without a separate marking. Reaching the Steiner-point budget with a split still to make returns a valid mesh with `Status == Triangulation2Status.PointLimit`, `SteinerLimitReached = true`, and a `"steiner limit reached: ..."` entry in `Diagnostics` (quality bounds not guaranteed).
  - **Grid snapping:** With `SnapTolerance`, every vertex (including Steiner points) lies on the snap grid with exact `2^k` scale invariance. Setting `OutputDecimalPlaces` (`0..15`) places every output vertex on an exact decimal grid centre `k / 10^d`: correctly rounded decimal rounding (and `Math.Round` on .NET 10 and .NET 11 within `|coord| * 10^d < 2^40`) leaves every vertex unchanged and flips no triangle. Inputs snap to a neighbouring cell of `fl(10^-d)`, which can differ from decimal rounding of the input by one `10^-d` step near a midpoint. Inherits `|coord| * 10^d < 2^40` and rejects a conflicting non-zero `SnapTolerance`.
  - **Refining an existing mesh (`QualityMesh2.Refine`):** Accepts an existing `TriangulationMesh2` or `ConstrainedMesh2` with optional per-triangle maximum areas (`triangleMaxAreas`), preserving domain boundaries, holes, islands, region labels, subsegment markers, locks, heights, input vertex mapping, and original constraint endpoints (zero drift across chained refinements) without mutating the input mesh.
  - **Steiner post-processing (opt-in):** `ReduceSteiner = true` removes redundant free interior Steiner points when the exact Delaunay retriangulation of their star still satisfies all active angle, area, and Delaunay constraints (disabled when `SizeFunction` is set). `SmoothingPasses > 0` relocates free interior Steiner points in deterministic order using offset coordinates (safe at `2^20` and UTM offsets), accepting only moves that strictly improve the star's minimum angle while preserving orientation, Delaunay/conforming invariants, area/size bounds, and the snap grid.

    Measured on the grading cases ([MESHING2D_GRADED_SEEDING.md][o1]): `ReduceSteiner` gives 0.86x the triangles on f-11/a, 0.76x on f-11/b and 0.99x on f-40 at 33.75° (1.71x, 1.34x and 1.40x the reference mesher instead of 1.99x, 1.77x and 1.42x), at several times the mesher time on those small cases; use it when fewer triangles matter more than time.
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

<!-- Removed documents, at an earlier commit -->
[o1]: ../internal/design/MESHING2D_GRADED_SEEDING.md
