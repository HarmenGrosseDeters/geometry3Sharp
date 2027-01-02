# Geodesics, Intrinsic Triangulations & UV Parameterization

This guide covers intrinsic Delaunay triangulations (`IntrinsicTriangulation`), heat and exact polyhedral geodesic distances (`MeshGeodesicDistance`, `PolyhedralGeodesicDistance`), vector heat transport (`VectorHeatMethod`), geodesic paths and Bezier curves (`MeshGeodesicPath`, `MeshGeodesicBezier`), UV atlases (`UVAtlasGenerator`), and single-chart parameterizations & UV untangling.

---

## Common tasks

The samples assume `using g3; using gs;`, a `DMesh3 mesh` of your own and vertex ids `source` and `target`.

| I want to | Go to |
|---|---|
| Distance along the surface from a point | [Distances](#distance-along-the-surface) |
| The shortest path between two vertices | [Path](#shortest-path) |
| UV coordinates for texturing | [UV atlas](#uv-coordinates) |
| Better triangles for solving on a poor mesh | [Intrinsic triangulation](#intrinsic-triangulations-intrinsictriangulation) |
| Flatten one disc-like patch | [Single chart](#single-chart-parameterization--fixed-boundary-untangling) |
| Tangents, vertex cache, texture baking | [PBR helpers](#real-time-pbr-helpers-meshtangents-meshlayoutoptimizer-meshattributebaker) |

### Distance along the surface

```csharp
var geodesic = new MeshGeodesicDistance(mesh) { IntrinsicRefine = true };
geodesic.Compute(new[] { source });
```

More: [geodesic distances](#geodesic-distances--vector-heat).

### Shortest path

```csharp
var path = new MeshGeodesicPath(mesh);
path.Compute(source, target);
```

More: [geodesic paths](#geodesic-paths--bezier-curves).

### UV coordinates

The atlas cuts the mesh into charts and packs them.

```csharp
var atlas = new UVAtlasGenerator(mesh);
if (atlas.Compute()) {
    DMesh3 textured = atlas.AtlasMesh;   // a new mesh, split along the seams
} else {
    Console.WriteLine(atlas.Error);
}
```

More: [UV atlases](#uv-atlases--seams-uvatlasgenerator).

---

## Geodesic Distances & Vector Heat

| Goal | Classes | Method & accuracy | Example |
|---|---|---|---|
| Fast geodesic distance from source vertices | `gs.MeshGeodesicDistance` | Heat method on intrinsic Delaunay mesh (default on, with obtuse boundary edges split: `SplitObtuseBoundaryEdges`; opt-in `IntrinsicRefine`) | [DistancesExample.cs](../examples/DistancesExample.cs) |
| Exact polyhedral shortest distance & globally shortest surface path | `g3.PolyhedralGeodesicDistance`, `g3.PolyhedralGeodesicPath` | Window propagation in `double` (measured, not certified: within `5e-15` relative plus `5e-16` of the extent on the tested families, `1e-8` on slivers); `TracePath` to vertex or triangle point | — |
| Parallel transport, scalar extension, geodesic log map | `gs.VectorHeatMethod` | Vector heat method on intrinsic triangulation (opt-in `IntrinsicRefine`) | — |
| Intrinsic Delaunay flips, refinement & common subdivision | `gs.IntrinsicTriangulation`, `gs.IntrinsicCommonSubdivision` | Signpost intrinsic mesh; non-negative cotan Laplacian | [IntrinsicTriangulationExample.cs](../examples/IntrinsicTriangulationExample.cs) |
| Straighten edge path / closed loop into an intrinsic geodesic | `gs.MeshGeodesicPath` | FlipOut edge flips (Sharp & Crane 2020); locally shortest in homotopy class | [IntrinsicTriangulationExample.cs](../examples/IntrinsicTriangulationExample.cs) |
| Geodesic Bezier curves on a surface | `gs.MeshGeodesicBezier` | De Casteljau via geodesic subdivisions on a shared `IntrinsicTriangulation` | — |

`PolyhedralGeodesicDistance` at `WindowLimit` (the `MaxWindows` budget, 256 per vertex by default, is used up) keeps a reached distance where the keep test of [GEODESICS_PROOFS.md A.11](../internal/design/GEODESICS_PROOFS.md#a11-final-distances-at-windowlimit-1966-2026-12-06-for-review) holds and the value's error bound is within 1e-4 of the extent, and leaves NaN elsewhere.

Its lower bound holds; the upper bound has one known gap, for `Ok` runs and kept values alike: a covering candidate that reaches a vertex after a lower value and is rejected (#2244; the measured accuracy above is unchanged). On grids cut at 10 to 90 % of the needed budget it keeps 75 to 96 % of the reached vertices.

It also keeps a reached distance that is at most 16 Eps of the extent above the straight distance to the nearest source (the chord rule of A.11, #2208; up to 64 sources). The straight distance is a lower bound of the geodesic, so such a value is not too long, without the coverage argument and its gap #2244. It is kept only where its bound for too short, lowered by the traced path to it, is within 1e-4 of the extent too (#3540).

On flat thin strips (aspect ratio beyond about 1e5) the keep test holds almost nowhere, since the windows' error bounds grow to the strip's length. The chord rule keeps every reached vertex there (2016 on the strip family; the keep test alone about 1 %). On curved strips it keeps those whose geodesic is the straight distance. The run still ends in `WindowLimit` there. Where two sources lie within that tolerance of a kept vertex, its `NearestSource` can differ from the one a complete run reports, as at any tie.

**Touching parts.** Where parts of the surface meet in a single vertex (a bowtie vertex), a path may run through it. The parts count as connected, and a source on that vertex reaches all of them. `PolyhedralGeodesicDistance`, its second attempt and `MeshGeodesicDistance` follow this rule. Vertices with different ids stay separate even at the same position: weld them first if a path should pass. To keep the parts apart, split the vertex.

**Triangles without area.** `PolyhedralGeodesicDistance` accepts them where the third corner lies exactly on the longest edge, as in many STL files: the surface is the same without them, and distances and paths refer to the mesh as given ([details](../internal/design/GEODESICS_PROOFS.md#a21-triangles-without-area-3930)).

It still refuses a mesh (`DegenerateTriangles`) with a triangle that has two corners at one place, is only nearly on one line, or can't be taken out without changing the surface. Run `MeshRobustRepair` first then. Don't just delete such triangles: one can join its neighbours, and without it a slit is left that every path has to go around.

**Second attempt.** Where a run would end `DegenerateTriangles` (narrow triangles, not those without area), `WindowLimit` or `PartiallyReached`, or gets slow around a thin part, `PolyhedralGeodesicDistance` computes the distances again in about 106 bits and proves them: `Status` is `Ok`, `Proven` is true, and every distance lies between the true one and `MaxErrorBound` above it (at most 1e-6 of the extent). Without a proof the first result stays.

It answers 99.8 % of 16,170 such runs on generated sheets with gaps of 1e-12 to 1e-3 of the extent. It takes up to 13 s on a mesh of 27,000 vertices, and a work limit ends it after about 20 s (44 s at most on 490,000 vertices); an explicit `MaxWindows` lowers that limit in proportion. It needs about 8 kB of memory per vertex and is not tried above 1,000,000 vertices. `TracePath` works after it too. `SecondAttempt = false` keeps the first result ([derivation](../internal/design/GEODESICS_PROOFS.md#a13-a-second-attempt-with-proven-bounds-3387)).

On meshes with a triangle height of at most 1e-9 of the extent, a finished run can in rare cases be far too long, so it is compared with proven distances. On every mesh, a run in which two distances differ by more than the edge between them allows is refused and computed again ([details](../internal/design/GEODESICS_PROOFS.md#a14-finished-runs-checked-with-the-proven-bounds-3424)).

`Ok` means a `MaxErrorBound` of at most 1e-4 of the extent. A run that cannot state that ends `DegenerateTriangles`, on every mesh, unless the second attempt has proven distances for it ([details](../internal/design/GEODESICS_PROOFS.md#a15-two-errors-two-bounds-3492)).

How to see it: `Proven` is true where the reported distances come from the second attempt, because the first run had no answer, was slow, was contradicted or stated a large error; `TracePath` then gives the path that proves the distance. `DegenerateTriangles` means that no answer could be trusted, and every distance is NaN. `Proven` false with `Ok` is the first run, unchanged; on such meshes nothing contradicted it.

`MaxErrorBound` says how far any distance can be off: about 1e-8 of the extent or less on ordinary meshes (1e-8 on a model of 27,000 vertices), up to about 1e-5 next to needle triangles. It is never above 1e-4 of the extent. Exactly 1e-4 means that the run could not show a smaller error; this happens only next to needle triangles, mostly with `SecondAttempt = false` ([details](../internal/design/GEODESICS_PROOFS.md#a18-the-bound-that-a-rejected-window-takes-with-it-3626-2244)).

**Thin parts.** Around a thin tongue, one more lap makes a path longer by less than the first run can tell, so it keeps thousands of windows on one edge. A run with more than 50 comparisons per window, and at least 2,000,000 in all, pauses for the second attempt and usually ends there. Its distances can then differ from those of a run without the second attempt, within `MaxErrorBound` ([details](../internal/design/GEODESICS_PROOFS.md#a20-a-pause-for-the-second-attempt-and-its-paths-3930)).

**Needle triangles.** Meshes with edges far below their size, such as `MarchingCubes` output, need more time; a few runs take several seconds before the second attempt starts ([details](../internal/design/GEODESICS_PROOFS.md#a16-copies-of-one-window-above-the-cap-3346)).

`PolyhedralGeodesicDistance.MergeShortEdges(mesh, maxLength, out map, out shift)` returns a copy with such edges collapsed and flat triangles flipped where that is safe (try `1e-6` of the extent); compute on the copy and read vertex `v` at `map[v]`. The surface moves by at most `shift` (up to twice `maxLength`); a distance can change by more, one merged spot after another.

It is an approximation, and the caller's choice.

`MeshGeodesicDistance` achieves about `2 % + 0.5 * meanEdge` on smooth, nearly uniform meshes away from sources and cut loci. Two CAD regimes fall outside that envelope (#2750): on strongly graded meshes with tiny fillets next to coarse flat faces, `heat` can fall well below the straight-line distance (enable `IntrinsicRefine = true`); on thin walls, coils, sharp creases, or high-genus shapes, fixed-time diffusion oversmooths (`5–40 %`, possibly above Dijkstra). Use `PolyhedralGeodesicDistance` when guaranteed metric bounds are required.

`VectorHeatMethod.ComputeLogMap` needs a nearly even mesh for its directions. Against exact shortest paths on ten closed Thingi10K models (#3930) half of the directions were off by more than 34 degrees on the models as they are (long, thin triangles), 16 with `IntrinsicRefine = true`, and 4 after `Remesher` with an edge of 1.5 % of the diagonal; on a sphere and a cube it is 1 to 3. The lengths are right to a few per cent in all cases. Remesh first when the directions matter.

All intrinsic and geodesic math uses correctly rounded `CoreMath` elementary functions, so results are meant to be bit-identical across operating systems, CPUs, and .NET runtimes; the cross-platform determinism harness (`tools/DeterminismHarness`) checks the geodesic cases, no test method pins it.

---

## Intrinsic Triangulations (`IntrinsicTriangulation`)

- **Namespace & classes:** `gs.IntrinsicTriangulation`, `gs.IntrinsicRefinementResult`, `gs.IntrinsicCommonSubdivision`
- **Input / mutability:** Read-only `DMesh3`; builds an intrinsic signpost triangulation leaving the input mesh unchanged.
- **Guarantees & limits:** Keeps the original surface geometry while replacing edges with intrinsic geodesics. `FlipToDelaunay()` eliminates negative interior cotangent weights; `DelaunayRefine(minAngle, maxInsertions)` also splits obtuse boundary edges and inserts circumcenters (Chew/Ruppert refinement, Sharp, Soliman & Crane 2019). `minAngle` is clamped to `[0, 30]` degrees (`0` splits obtuse boundary edges only); default insertion limit is `10 * V + 1000`.
- **Example:** [IntrinsicTriangulationExample.cs](../examples/IntrinsicTriangulationExample.cs)
- **Further reading:** [GEODESICS.md](../algorithms/GEODESICS.md), [IntrinsicBenchmark README](../../benchmarks/IntrinsicBenchmark/README.md)

```csharp
using g3;
using gs;

IntrinsicRefinementResult result;
var T = IntrinsicTriangulation.BuildDelaunay(mesh, refine: true, out result, minAngleDegrees: 25);
SymmetricSparseMatrix L = T.CotanLaplacian();   // T.VertexID(i) = input vid, or -1 if inserted

var geodesic = new MeshGeodesicDistance(mesh) { IntrinsicRefine = true };
geodesic.Compute(new[] { source });             // distances reported at input mesh vertices

IntrinsicCommonSubdivision overlay = T.ExtractCommonSubdivision();

// opt-in: integer coordinates, for a common subdivision without tracing (before the first flip)
var Ti = new IntrinsicTriangulation(mesh);
Ti.EnableIntegerCoordinates();
Ti.DelaunayRefine(0);                           // flips and boundary splits keep them
IntrinsicCommonSubdivision exact = Ti.ExtractCommonSubdivision();
```

### Refinement Status & Common Subdivision

- **`IntrinsicRefinementResult.Status`:**
  - `Success` — Delaunay, all cotan weights non-negative, angle bound met (input corners with angle sum `< 60°` cannot be improved and are reported in `SkippedTriangles`; concentric shells at powers of two of mean edge length ensure termination).
  - `InsertionLimitReached` — valid and Delaunay, though some triangles remain below `minAngle` (and, where the boundary splits were capped too, negative weights can remain).
  - `Incomplete` — bad triangles or negative weights remain without the limit being reached: an insertion failed (eg a circumcenter on an existing vertex).
  - `NonManifoldInput` — set only by `MeshGeodesicDistance` (with `IntrinsicDelaunay`, the default, and `IntrinsicRefine` or `SplitObtuseBoundaryEdges`) when its intrinsic triangulation cannot be built (it then uses the mesh triangles). It splits bowtie vertices first, so a bowtie mesh is refined; `IntrinsicTriangulation` and `VectorHeatMethod` throw `ArgumentException` on bowties.
- **Common subdivision (`ExtractCommonSubdivision`):** Traces every intrinsic edge across input triangles and validates that output polygons tile both meshes (area checked to `1e-6`). Reports `Status = Inconsistent` with `Error` rather than emitting corrupt faces if floating-point tracing disagrees.

  That includes a false crossing, which the areas do not show: a trace that crosses an input edge of its own tail or head vertex just outside the snap tolerance (it would add a subdivision vertex with three edges; #1313), and faces lost where crossings coincide up to rounding (edges of the result with a face on one side only; #1326: the boundary of every input triangle must be a cycle of the arrangement of the traces on its own).

  An intrinsic triangle left without a face is reported too (#1335: the zero-area sliver between a vertex inserted within the snap tolerance, a barycentric 1e-9, of an input boundary edge and that edge passes the area check with none). `Faces` is empty unless `Status` is `Success`.

  A `Success` is checked by the areas and by these rules, not proven: the connectivity comes from floating-point traces (see the [integer coordinates study][o1]).
- **Integer coordinates (`EnableIntegerCoordinates`, opt-in):** see [Integer coordinates](#integer-coordinates) below.

### Integer coordinates

`IntrinsicTriangulation.EnableIntegerCoordinates()` switches on the normal coordinates and roundabouts of Gillespie, Sharp and Crane 2021: two integers per halfedge that count how the input edges cross the intrinsic edges. `ExtractCommonSubdivision` then takes the connectivity of the subdivision from these integers and does not trace.

- **When to call:** before the first flip or insertion. Later it returns `false` and changes nothing; once on, it returns `true`.
- **What keeps them:** `FlipEdge`, `FlipToDelaunay`, a `SplitEdge` of a boundary edge, and `DelaunayRefine(0)` (flips plus the splits of boundary edges opposite obtuse angles).
- **Known limit:** `InsertVertex`, a `SplitEdge` of an interior edge and the circumcenter insertions of `DelaunayRefine(minAngle > 0)` are not covered. They switch the integers off for good (`HasIntegerCoordinates` is `false`), and the extraction traces as without them. A flip whose new edge would be crossed more than `int.MaxValue` times does the same.
- **What is exact:** the connectivity (which input edge crosses which intrinsic edge, in which order) for the triangulation at hand. The Delaunay test, the edge lengths and the positions of the crossings stay floating point.
- **Positions:** a crossing lies on its input edge at the parameter the unfolded edge gives, clamped to the order of the crossings along that edge. Where rounding puts two crossings at the same place, a face can have the area 0.
- **Status:** `Success` means the integers are consistent (every input edge ends at the vertex its roundabouts name, every crossing is used once) and the faces tile every input triangle (to `1e-6`; `Face.Area` is never negative). On `Inconsistent`, `Faces` is empty and `Points` is not complete.

  `MaxIntrinsicAreaError` is reported but does not fail the result unless it is not finite (lengths whose squares leave the double range): relative to the area of a needle triangle the rounding of the lengths can exceed `1e-6` (measured `1.1e-5` on a ring sphere with vertices `2.6e-7` apart and `6.1e-5` on a grid stretched by `10^6`, both meshes on which tracing reports `Inconsistent`).

  So with the integers on, the intrinsic area error is reported and not gated; without them it is gated at `1e-6` as before. A caller that needs the positions and not only the connectivity should require `MaxIntrinsicAreaError <= 1e-6` itself.
- **Size limit:** more than 2^27 crossings (about 134 million) are reported as `Inconsistent` ("too many crossings"), not attempted.
- **Cost and gain** (`benchmarks/IntrinsicIntegerCoordinates`, stage `library`): 8 bytes per halfedge; flips 5 to 30 % slower with the layer on (20 and 24 % on the two meshes of 32 000 vertices); the extraction 6 to 28 times faster than tracing. On 27 adversarial meshes in 4 placements the result is valid in 108 of 108 runs, after flips and after `DelaunayRefine(0)`; tracing succeeds in 101, with the same subdivision.

---

## Geodesic Paths & Bezier Curves

### `MeshGeodesicPath` (FlipOut)

- **Namespace & class:** `gs.MeshGeodesicPath`
- **Input / mutability:** Read-only `DMesh3`; outputs `Status`, `Length`, `Path` (3D polyline), and `PathVertices`.
- **Guarantees & limits:** Starts from a Dijkstra or caller-supplied edge path and straightens wedges with angle `< π` by intrinsic flips. Returns an exact intrinsic geodesic in the homotopy class of the initial path (locally shortest; globally shortest is not guaranteed—use `PolyhedralGeodesicDistance.TracePath` for globally shortest paths). Boundaries are supported.
- **Statuses:** `Success`, `Collapsed` (contractible closed loop shrank to a point or fixed vertex), `NotConverged` (`MaxIterations` reached; valid and shorter), `Stuck` (self-overlapping path wedge; valid), `NoPath`, `InvalidInput` (bad IDs, non-adjacent edges, bowties), `TraceFailed` (`Length` valid, polyline trace incomplete).

```csharp
var path = new MeshGeodesicPath(mesh);
path.Compute(source, target);
path.ComputeThrough(new[] { a, b, c }, closed: true);
path.Shorten(vertexLoop, closed: true);   // vertex IDs, eg edgeLoop.Vertices
```

### `MeshGeodesicBezier`

- **Namespace & class:** `gs.MeshGeodesicBezier`
- **Guarantees & limits:** Evaluates surface Bezier curves via geodesic de Casteljau subdivision on one shared `IntrinsicTriangulation` (Morera, Carvalho & Velho 2008). Reproduces Euclidean Bezier curves on planes and unfolded Bezier curves on developable cylinders. Cost is `degree * (degree + 1) / 2` geodesics per parameter value (`O(N log N)` each).

```csharp
var curve = new MeshGeodesicBezier(mesh);
curve.Compute(new[] { a, b, c, d }, 32);   // curve.Points, curve.Path, curve.Length
```

---

## UV Atlases & Seams (`UVAtlasGenerator`)

- **Namespace & classes:** `g3.UVAtlasGenerator`, `g3.MeshDiscCut`, `g3.MeshChartSegmentation`, `g3.ConeFlattening`, `g3.UVOverlap`, `g3.UVPacker`
- **Input / mutability:** Read-only `DMesh3` (closed or open, any genus, multiple components); outputs a new seam-split `DMesh3` in `AtlasMesh` with vertex UVs packed into `[0, 1]^2` (with `Pack`, the default; a `Padding` outside `[0, UVPacker.MaxPadding)`, 0.25, is `InvalidInput` before any work; N charts fit a gap only below `1 / (ceil(sqrt(N)) + 1)`; from there on the packer lowers it to half that value, so the charts keep room, and reports `PaddingLowered` and `AchievedPadding`, #2085, #3930; a packer refusal, eg `Padding` 0 with every chart of zero size, is `Failed` with the packer's error, #2075) and mappings `AtlasToInputVertex`, `AtlasToInputTriangle`, `TriangleChart`.
- **Chart limit:** `MaxCharts` is a limit, not a target: charts are added only where the normals or the distortion limits ask for them. More charts mean longer seams and less coverage. Where the limit stops the splits with little of the surface over the distortion limits, a second pass keeps part of it for the worst charts and replaces the first only if less surface is over the limits. Only that is compared: charts over the limits, mean distortion, coverage, seams and normal angles can be worse. Large meshes that need many charts take minutes.
- **Many sharp creases:** such a mesh can need several thousand charts. At the default `MaxCharts`, an atlas that fails at the limit with at most a quarter of its charts over the distortion limits is computed once more with 4096 (unless the mesh already has 4,096 or more components, where every component would still get a budget of one chart); `ChartLimit` says which limit the result used. Set `MaxCharts` to any other value to keep it as a hard budget.
- **Long charts (#4508):** In `Charts` mode with `Pack = true`, charts whose minimum-area bounding rectangle exceeds `1.0 * sqrt(total surface area)` are split along a shortest interior 3D edge path between boundary arcs near the midpoint of their long UV axis (up to 5 extra charts, respecting `MaxCharts`, without re-flattening or exceeding distortion limits) and kept only when coverage increases by at least `0.02` without padding, overlap or inversion regressions.
- **`Auto` mode (default, #4727):** Flat faces stay whole (holes allowed). Curved rest runs both `Charts` and `20°` cone-growth starts, keeping cone growth when seam score drops `>= 3 %` without more over-limit area or exceeding an explicit `ChartLimit`. Gluing runs in two rounds (`< 30°` / `0.2`, then `< 75°` / `0.05`, `p99 <= 1.5` stretch, early rigid outline check), holdback pieces split by exact min-cut (`>= 1.25x` gain), and `Methods.Charts` runs as a fallback if `Auto` does not reach `Success`. Pieces in `Auto` can have holes and can touch themselves in a point, so `AtlasMesh` can have bowtie vertices.
- **Outline packing (#4508):** After rectangle skyline packing (`UVPacker`), `UVAtlasGenerator` also tries placing rasterized chart outlines with proper 0/90/180/270 degree rotations on a coarse bitmask grid and keeps the result only when coverage strictly improves with full padding and zero exact overlaps, inversions or collapsed triangles. Bounding boxes of charts may overlap in the packed atlas, while the exact Euclidean distance between distinct charts stays at least `AchievedPadding`.
- **Guarantees & limits:** Validates final double UVs with exact predicates (`UVOverlap`) and also checks the stored `float` UVs (`FloatRoundingDefects` reports defects caused purely by float rounding on tiny/sliver triangles). Inconsistently wound interior edges are split into seams before component and chart splitting (`InconsistentWindingEdges`); turned triangles keep their input orientation in `AtlasMesh`, so `g3cli uv` warns when that count is above 0. In `Auto` and `Charts` modes, a chart that cannot be cut into a disc, cannot be flattened injectively, or whose last-resort `slim`/`tutte` embedding stays squeezed above `1e6` mean conformal distortion is unfolded triangle by triangle (`UVGreedyUnfolder`, `ChartInfo.Method == "unfold"`, counted in `UnfoldedChartCount`) while all other charts stay untouched. Double-precision overlaps, flips or collapsed non-degenerate triangles are repaired in up to 4 passes (with single triangles on the final pass). Optional stored-float rounding repair runs in up to 2 passes only while `ChartCount < Max(MaxCharts, ComponentCount)` and is accepted only when `MaxCharts` holds, distortion and padding do not regress, `FloatRoundingDefects` strictly decreases, coverage stays at least 95 % of pre-repair coverage, and the summed 3D chart boundary outline stays within 1.10 times the pre-repair outline (skipped on a speculative 4096 retry that still exceeds distortion limits). If fallback unfolding needs more charts than `Max(MaxCharts, ComponentCount)`, status is `ChartLimitExceeded` (or `DistortionLimitExceeded` if charts also exceed the distortion limits) and never `Success`. Any leftover `FloatRoundingDefects > 0` are named with their count in `Error` (and warned by `g3cli uv`). Returns `DistortionLimitExceeded` (and `Compute()` returns `false`) when charts exceed the distortion limits, because `MaxCharts` (default 1024) was reached or a chart cannot be split (eg every `SingleChart` sphere); `AtlasMesh` is still set and overlap-free. Computed at unit scale (the input times a power of two): the same packed UVs for every power-of-two scale of the input, also near the ends of the double range (unpacked ones scale with it; #2084).
- **How it works:** [UV_ATLAS_ALGORITHM.md](../algorithms/UV_ATLAS_ALGORITHM.md)
- **Example:** [UVAtlasExample.cs](../examples/UVAtlasExample.cs); UVs carried onto a remeshed, decimated copy (provenance from the nearest source triangle): [RemeshedUVTransferExample.cs](../examples/RemeshedUVTransferExample.cs)

```csharp
using g3;

var atlas = new UVAtlasGenerator(mesh);
if (atlas.Compute()) {
    DMesh3 textured = atlas.AtlasMesh;
}

// Manual cut + parameterization for closed surfaces:
var cut = new MeshDiscCut(mesh);
if (cut.Compute())
    new BoundaryFirstFlattening(cut.CutMesh).Compute();
```

### Atlas Methods

| `UVAtlasGenerator` Method | Charts produced | Best for |
|---|---|---|
| `Auto` (default) | Whole flat faces (holes allowed) plus curved charts greedily glued along visible seams, holdback min-cuts, 512-cell outline packing from 500 charts, rounding peel, and `Charts` fallback (#4727) | General texture atlases |
| `Cones` | Greedy cone singularities (`ConeFlattening`), falling back to charts if overlapping | Few seams, low area distortion |
| `Charts` | Normal-based `MeshChartSegmentation`, recursively split until overlap-free and within distortion bounds | Complex / high-genus geometry |
| `SingleChart` | Cut to a single disc (`MeshDiscCut`) and flattened with BFF | Mandatory single chart (higher distortion on closed surfaces) |

**Atlas or whole-part flattening:** use `UVAtlasGenerator` for a texture of an arbitrary mesh. `ConeFlattening` cuts a connected part into one disc (`BoundaryFirstFlattening` needs a disc already), and on scanned or CAD-like parts that map often overlaps itself or stretches the area far: neither splits the part into charts.

Call them where one piece is required, or on parts known to open flat (disc-like patches, terrain), and check the result with `UVOverlap`. `FloatRoundingDefects` counts defects of the stored `float` UVs only; the double `UV` array is free of them, and any remaining count is named in `Error` (and warned by `g3cli uv`). The ones measured were under 0.001 texel at 4096 pixels.

`Auto` abandons the cone attempt of a component once 12 cones are placed and the largest log scale factor is still above 6 * `MaxConeScaleFactor`, because the cones would not reach the limits within `MaxCones`; set `ConeEarlyStop = false` to run every attempt to its end. `ConeAttempts` lists each attempt (cones, trace of the scale factor, accepted, stopped early).

**Large parts (50,000 triangles or more):** `Auto` computes the first segmentation beside the cone attempt, on one more processor, with the same atlas. A part of 370,000 triangles whose cone attempt is rejected takes about 35 s on 4 cores (57 s one after the other). Most of it is the segmentation; the cone placement solves a new sparse system for every cone, and whether it is rejected is only known from those solves. Set `Method = Charts` to skip the attempt where the surface is known not to flatten with a few cones. Parts that end over the distortion limits can take minutes.

---

## Single-Chart Parameterization & Fixed-Boundary Untangling

For meshes that are already topological discs (or cut with `MeshDiscCut`), all parameterizers return a `ParameterizationResult` containing `Status`, `UV`, and `Distortion` (a `ParameterizationDistortion`):

| Class | Formulation & best use |
|---|---|
| `g3.BoundaryFirstFlattening` | Conformal flattening with prescribed boundary lengths or angles (`BoundaryModes`: minimal area distortion, disk, target scale factors, target angles, eg a rectangle) |
| `g3.LSCMParameterization` | Least-squares conformal map (fast, free boundary) |
| `g3.SpectralConformalParameterization` | Opt-in pin-free conformal map (discs only; refuses non-discs or nearly double smallest eigenvalues—fall back to LSCM) |
| `g3.ARAPParameterization` | As-rigid-as-possible local/global solver balancing angle and area preservation |
| `g3.SLIMParameterization` | Symmetric Dirichlet energy minimization, guaranteed free of flipped triangles on a disc |
| `g3.TutteEmbedding` | Convex-combination fixed-boundary embedding |
| `g3.FoldoverFreeParameterization` | Untangles inverted/degenerate triangles in supplied UVs while keeping every boundary vertex fixed bit-for-bit |

A successful `SLIMParameterization`, `TutteEmbedding` (on a disc) or `FoldoverFreeParameterization` has no flipped triangle. Tutte's map is a bijection only in exact arithmetic: triangles that rounding flips or collapses (long boundaries) are untangled, boundary kept, and where that fails its status is `FlippedTriangles`. The others, `ConeFlattening` included, can fold: with flipped, zero-area or nearly collapsed UV triangles the status is `FlippedTriangles` instead of `Success`, and `UV` and `Distortion` still hold the map, so a caller that accepts a few flipped triangles can use it. `UVAtlasGenerator` tests each chart itself and replaces a folded one.

`Success` says the map has no fold, not that it is good: check `StronglyDistorted` (with its message in `Warning`), true where a typical triangle is stretched about 50 to 1 or more, as a `TutteEmbedding` or a hard `SLIMParameterization` can be.

### `FoldoverFreeParameterization` Contract

- **Input:** One connected open manifold mesh (including annuli) without degenerate surface triangles, plus finite starting UVs indexed by vertex ID. Input mesh and UV array are left unchanged.
- **Options:** `MaxIterations` (default `200`), `InitialEpsilon` (`1`), `MinimumEpsilon` (`1e-12`), `EnergyDecreaseTolerance` (`1e-3`).
- **Guarantees & limits:** `Status == Success` guarantees finite UVs, zero flipped or near-collapsed triangles (UV shape ratio `>= 1e-8` of surface triangle), and finite symmetric Dirichlet distortion. It does **not** guarantee global injectivity (run `UVOverlap.Compute(mesh, result.UV)` separately) or feasible fixed boundaries. If iterations exhaust with remaining invalid triangles, returns `FlippedTriangles` with the best finite iterate (`Converged = false`).
- **Further reading:** [FOLDOVER_FREE.md](../../benchmarks/ParameterizationBenchmark/FOLDOVER_FREE.md)

## Range and edge-length disparity

The intrinsic and geodesic classes (`IntrinsicTriangulation`, `MeshGeodesicDistance`, `MeshGeodesicPath`, `VectorHeatMethod`, `PolyhedralGeodesicDistance`, `QuadRemesher`) process the lengths in a unit scale (a power of two from the longest edge), so a mesh scaled by any power of two gives the same result, scaled, bit for bit.

Edge lengths more than 2^200 apart (the shortest non-zero edge below 2^-200 of the longest) are outside the range: `MeshGeodesicDistance.Compute` returns false, `PolyhedralGeodesicDistance` returns `DegenerateTriangles`, `QuadRemesher` returns `InvalidInput`.

`IntrinsicTriangulation`, `FlipToDelaunay` and `VectorHeatMethod` have no failure status; they run and the result is not reliable (nor do `MeshGeodesicPath` and `MeshGeodesicBezier` check it). Check `IntrinsicTriangulation.HasLengthDisparity` (`VectorHeatMethod.Triangulation.HasLengthDisparity`) first.

`PolyhedralGeodesicDistance` also moves the mesh to a frame centred on its bounding box, on each axis whose coordinates share one sign within a factor of two (the shift is exact by Sterbenz's lemma), so a mesh far from the origin, at map coordinates for example, keeps its precision; such a mesh can differ from earlier versions in the last bits of its distances.

---

## Real-Time PBR Helpers (`MeshTangents`, `MeshLayoutOptimizer`, `MeshAttributeBaker`)

Three deterministic helpers prepare meshes and baked texture maps for real-time engines (Godot, glTF, OpenGL, DirectX), sharing `DMesh3Buffers` (`CompactMeshBuffersDouble` / `CompactMeshBuffersFloat`) for flat buffer extraction and reconstruction. See [MeshPbrHelpersExample.cs](../examples/MeshPbrHelpersExample.cs).

- **`g3.MeshTangents`:** Computes per-corner MikkTSpace tangents `(tx, ty, tz, sign)` (Mortensen 2008) on `DMesh3`, `CompactMeshBuffersDouble`, or `CompactMeshBuffersFloat`, where shaders reconstruct `B = sign * cross(N, T)`. Handedness follows the UV determinant sign (`det >= 0` for `UvOrigin.BottomLeft`, negated for `UvOrigin.TopLeft` so glTF 2.0 / Godot top-down UVs align `B` with image-up `-V`).

  Corners weld by exact 3D position into opposite-half-edge 4-rule fans matching UV, normal, and handedness (triangle soups match indexed meshes). Collinear zero-3D-area triangles with valid UV basis are included; degenerate corners inherit from compatible valid neighbors at the same 3D position.
- **`BuildRenderReadyLayout`:** Splits shared vertices along UV, normal, tangent, or handedness seams and returns compact `Positions` (`Vector3d[]`), `PositionsF` (`Vector3f[]`, may overflow to `±Infinity` at scales like `2^540`), `Normals`, `UVs`, packed `float[4 * V]` `Tangents`, and `Indices`, with `ToCompactBuffersDouble()` / `ToCompactBuffersFloat()` exports. Power-of-two scaling (with half-scaling near `double.MaxValue`) keeps tangents bit-identical across `2^k` scales (`2^-540`..`2^540`) and accurate at `1e8`. Throws if `Mesh` changed since `Compute()`.
- **`g3.MeshLayoutOptimizer`:** Runs Forsyth (2006) post-transform LRU vertex cache optimization (`CacheSize` default `32`, range `4..128`) plus optional sequential first-use vertex-fetch remapping on raw index buffers, `CompactMeshBuffersDouble`, `CompactMeshBuffersFloat`, or `DMesh3` (preserving positions, normals, UVs, colors, and triangle groups via `DMesh3Buffers`). Tie-breaking uses strictly ascending IDs. `EvaluateVertexCache` reports LRU and FIFO ACMR/ATVR.
- **`g3.MeshAttributeBaker`:** Bakes high-poly `DMesh3` attributes onto a UV-mapped low-poly `DMesh3` using `DMesh3Buffers`, `DMeshAABBTree3`, `MeshAttributeTransfer.LocalBarycentric`, and `MeshTangents`. Channels: `TangentSpaceNormal`, `ObjectSpaceNormal`, `AmbientOcclusion` (deterministic Fibonacci hemisphere rays, zero RNG), `SignedHeight`, and mean `Curvature` scaled by `sqrt(area / pi)` (convex `> 0`, concave `< 0`, bit-identical across `2^k`).
- **UV seams, origin, wrapping & overlaps:** Supports `LowPolyCornerUVs` / `LowPolyCornerNormals` for welded seams, and groups synthesized normals by 3D position. `UvOrigin` defaults to `BottomLeft` (set `TopLeft` for glTF 2.0 / Godot V-down UVs); `NormalConvention` defaults to `OpenGL` (`+Y` image-up; `DirectX` flips to image-down); `FlipV = false` maps row `0` to `v = 0`.

  UVs clip to `[0, 1]^2` by default (`WrapUVs = true` wraps tiled UVs; `OutOfUnitUvTriangleCount` reports out-of-range triangles). Overlapping UVs break ties by lowest `tid` and report `OverlappingUvTexelCount` / `OverlappingUvSampleCount`. Zero coverage returns `Success` with neutral buffers.
- **Limits, range & diagnostics:** `MaxResolution = 8192` (`W * H <= 8192^2`), `SuperSampling` is `1` or `2` (inline), `AoSampleCount` is `1..1024`, `DilationPixels` is `0..256` (or `-1` for automatic gutter dilation `max(4, EffectiveWidth / 128)` when baking PBR texture channels; multi-pass BFS skips non-finite texels, and never fills `UnmatchedMask` when PBR channels are baked). Non-finite scaled distances and tiny `AoMaxDistance <= 1e-9 * workDiag` fail with `InvalidInput`. `SignedHeight` and `Curvature` clamp to `[-float.MaxValue, float.MaxValue]` in float32 outputs. Parallel tiles are bit-identical to serial; all classes support `ProgressCancel` and clean reuse.
- **Experimental PBR texture baking (`G3EXP007`, #4634):** Adds `BakeChannels.BaseColor`, `MetallicRoughness`, and `Emissive` (`BakeChannels.All` and legacy defaults stay unchanged), backed by plain-array types `TextureWrapMode`, `BakeTexture`, and `BakeMaterial` (zero external dependencies, no image decoding in core). Pass `SourceMaterials`, optional `HighPolyCornerUVs`, and optional `HighPolyTriangleMaterialIds`, then encode via `EncodeBaseColorRgba8()` (sRGB RGB + linear alpha), `EncodeMetallicRoughnessRgba8()` (glTF G=roughness, B=metallic), or `EncodeEmissiveRgba8()` (sRGB RGB).

  Source textures and UVs are read top-down (glTF convention); bottom-up sources (such as OBJ) produce vertically mirrored textures unless flipped beforehand. `AlphaCutoff` is validated (finite, non-negative) for forward compatibility and is not currently applied to discard cutout texels during baking. Any textured source material used by a requested PBR channel requires `HighPolyCornerUVs` or vertex UVs on `HighPoly`, otherwise `Compute` returns `InvalidInput`.

  Without a cage (`CageOffset == 0`), PBR channels use closest-point matching (preferring same-facing triangles within a small distance tie tolerance and falling back when source winding is inverted), while geometric channels (`TangentSpaceNormal`, `ObjectSpaceNormal`, `AmbientOcclusion`, `SignedHeight`, `Curvature`) keep `±N` ray matching and the ray distance limit so adding PBR channels does not alter geometric maps. The closest-point orientation tie-break uses the low-poly geometric face normal when normals are synthesized, and orients it by the caller's supplied normals when vertex or corner normals are provided.

  Setting `Width = 0` or `Height = 0` picks a power-of-two size from source texel density up to `MaxAutoResolution = 2048`. Leaving `MaxRayDistance = 0` derives `EffectiveMaxMatchDistance` from triangle-centroid distances scaled by an area-based mesh size (clamped by the box diagonal) so a distant small speck cannot inflate the limit. Exact-overlay repairs stay tight, while moved meshes use the max of count-weighted and area-weighted fenced upper tails.

  With `MaxRayDistance == 0`, PBR closest-point matching and no cage, any rasterized texel where no sample hits in the first search runs a second search with limit `0.2 * matchScale` (setting `MaxRayDistance > 0` disables it). Filled texels are recorded in `FilledMask` / `FilledTexelCount`, always flagged in `UncertainMask` (never `CoverageMask`), and seed gutter dilation like other uncertain texels. Texels still without a hit stay empty in `UnmatchedMask`. `HitCount`, `MissCount`, and `UnhitSourceTriangleCount` describe the first search only.

  Matched PBR texels are flagged in `UncertainMask` / `UncertainTexelCount` (keeping their baked colour, excluded from `CoverageMask` / `CoveredTexelCount`) if the hit falls beyond `EffectiveCertainMatchDistance` (the count-only limit), if it hits a back-facing source triangle while a same-facing triangle exists within `min(EffectiveMaxMatchDistance, 0.05 * matchScale)`, if it was filled by the second search (`FilledMask`), if the closest source hit is skipped as invisible (`Mask` below cutoff or `Blend` alpha `<= 0.01`) while at least one visible layer exists on the normal line, or if overlapping same-facing source layers within `0.015 * matchScale` along the low-mesh normal (capped by explicit `MaxRayDistance`) disagree by more than `2/255` and cannot be ordered (coplanar within `1e-5 * matchScale`, or semi-transparent `Blend` top layer). A separated source layer is ignored when the low-poly mesh already carries its own separate same-facing surface at that layer's position, so multi-layer or unchanged low meshes keep each layer's own colour without false uncertainty. When an opaque (or cutout-passing) layer lies strictly in front of differing layers without an intervening opposite-facing surface, that outer layer's colour is chosen, and whenever the picked triangle differs in value from the closest hit the texel is always marked uncertain (never counted certain, even within `EffectiveCertainMatchDistance`; this tightens the pre-registered #4733 rule). Layers with matching colour (within `2/255`) do not raise uncertainty. Inverted single-sided sources stay certain, and wrong-side hits where the right side lies beyond the search limit are not detected. Unmatched rasterized texels (`UnmatchedMask` / `UnmatchedTexelCount`) are never filled by PBR gutter dilation.

  When PBR channels are requested and at least 5% of rasterized texels (`CoveredTexelCount + UncertainTexelCount + UnmatchedTexelCount`, including a bake with no source hit at all) had no first-search source match (`UnmatchedTexelCount + FilledTexelCount`), `Compute` returns `true` with `Status == MeshAttributeBakerStatus.PartialSuccess` and an `Error` message reporting both the unmatched and filled counts. All output buffers remain filled and the PBR encoders accept both `Success` and `PartialSuccess`; other uncertain texels are not counted as missing.

  The geometric channels follow the same 5% rule with their own rays: at least 5% of rasterized texels without a ray hit give `PartialSuccess`, with or without PBR channels, and `Error` names the count.

  Known limits: source meshes with two different materials on identical triangle vertices (ignoring winding order) have no unambiguous answer and are counted in `ConflictingMaterialTriangleCount`. Overlapping source layers further apart than `0.015 * matchScale` (or explicit `MaxRayDistance` if smaller) and layers separated by an intervening opposite-facing surface are not detected (#4733). On inside-out (inverted-winding) multi-layer sources, inner/outer order along the normal is reversed so the hidden layer may be picked, and any texel whose picked value differs from the closest hit is marked uncertain (never counted certain). On heavily simplified meshes that lie far from the original surface, baked colours cannot match the original even where texels count as certain, and bilinear filtering across narrow charts or sharp seams still leaves pixel-edge differences at typical resolutions. Normal map transfer, non-disc `MeshDiscCut` failures, and very-high-triangle UV timeouts remain open.

<!-- Removed documents, at an earlier commit -->
[o1]: https://github.com/HarmenGrosseDeters/geometry3Sharp/blob/f30fc4b172493fbbe0a9ee4e6cbbd556a96aa0eb/docs/research/INTRINSIC_INTEGER_COORDINATES_2026-11.md
