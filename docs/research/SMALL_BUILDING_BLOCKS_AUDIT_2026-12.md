# Small speed-up building blocks: audit of 2026-12-10

Question (owner): are there more "small" building blocks like today's wins that we can still optimise? Today's wins: `ExactTriangulation2` insertion order (#2551), UV chart segmentation heap (#2549), AlphaWrap `GateQueue` (#2530), `WithoutFlatSheets` winding cache (#2527), `remove_tiny_components` (G1), `BoxGrid2` segment search (noted in #2551). Those and every open PR are excluded.

**Status: read audit only. Nothing here is measured.** The container of this audit has no .NET SDK (the SDK host is not reachable), so no benchmark ran. Gains are estimates, anchored on the one measured number of the same recipe, 3x for #2549. Each item needs a benchmark on a runner before its PR claims a number (CLAUDE.md, performance claims). No library code is changed.

**Update 2026-12-11:** items 1-5 are implemented output-identically in #2555 (merged 2026-12-11, reuses the heap of #2549, new `IdBitSet` in `core/`); the gains in the table stay estimates until a benchmark on a runner measures them.

Master 3aa99c5. Searched: `SortedSet` / `SortedDictionary` as priority queues, `List.Remove/Contains/IndexOf` in loops, `RemoveAt(0)`, all-pairs loops (`j = i + 1`), LINQ in hot loops, `Dictionary` keyed by structs without a hash, repeated full-mesh passes, text "quadratic" / "brute force" in comments.

## Ranked table

| # | Building block | File | Pattern | Estimated gain | Output identical | Size | Features that benefit |
|---|---|---|---|---|---|---|---|
| 1 | Gradation of the sizing field, `CurvatureLengths` | `mesh_ops/RemeshSizing.cs:265` | `SortedSet<(double,int)>` over every vertex, `Remove` + `Add` per relaxation | 2-4x of that phase (same recipe as #2549) | yes: lazy-delete heap ordered by (length, vertex id) pops the same sequence | S | `RemeshSizing.FromCurvature`, curvature-adaptive remeshing |
| 2 | Shortest-path tree of the disc cut | `parameterization/MeshDiscCut.cs:348` | `SortedSet<KeyValuePair>` with a delegate comparer, whole mesh from all roots | 2-4x of the cut step | yes: ties by (distance, vertex id) stay | S | `MeshDiscCut`, `ConeFlattening`, UV atlas charts that are not discs |
| 3 | Edge Dijkstra between two vertices | `mesh_ops/MeshGeodesicPath.cs:330` | `SortedSet` plus two `new` arrays of size N per call (also for a short leg) | 2-4x on the heap; the per-call O(N) allocation goes with epoch-stamped scratch arrays, which matters for many legs | yes | S | `MeshGeodesicPath` (start of every path), `MeshGeodesicBezier` (one call per leg), `g3cli` geodesic queries |
| 4 | Surface vector search | `mesh_ops/QuadRemesher.cs:845` | `SortedSet<(double,int)>` plus three dictionaries / sets per call | 2-3x of `SurfaceVector`; the call count is bounded by `SurfaceMaxCrossingVertices`, so small in total | yes | S | `QuadRemesher` crossing removal |
| 5 | Dirty / revert sets of the deviation band | `mesh/Remesher.cs:340,362,1847,1851,1952` | `SortedSet<int>` used only for ordered iteration and `Contains` | 3-5x of the band pass; the band pass is a small part of a remesh | yes: a bit array scanned in id order gives the same order | S | `Remesher` with a deviation band (`ApplySafePreset`) |
| 6 | Crossing pairs of charted links | `mesh_ops/QuadRemesher.cs:988` | all-pairs over the links (m^2) with a chord-distance filter after the cheap tests | bounded by `SurfaceMaxCrossingVertices`; only worth it if that cap is raised | yes if the pairs are sorted by (i, j) after a grid lookup | M | `QuadRemesher` |
| 7 | `check_graph` | `mesh_ops/TerrainSlopeComposite.cs:1500` | segments x points and segments x segments with exact `Orient2d` | none worth it: the graph is one terrain triangle's region boundary | yes | M | `TerrainSlope*` (skip) |
| 8 | Ordered `SortedSet<int>` as a set | `mesh_ops/MeshRobustRepairClusters.cs:56`, `TerrainSafety.cs:706`, `RemeshQualityCoverage.cs:98` and others | `SortedSet<int>` where a sorted `List` or bit array would do | small, off the hot path | yes | S | none measurable (skip) |

Items 1-3 are the same recipe as #2549 and are the part that is worth doing now. Item 5 is the same idea on a different structure.

## Recipe for items 1-4 (output-identical)

A `SortedSet` with a `Remove` of the old key before each `Add` holds exactly the current (key, id) pair of each queued vertex. A binary heap that keeps stale entries and skips an entry whose key differs from the current key (or whose vertex is settled) pops the same sequence when its order is the same total order (key, then id). The test is the one #2549 used: the old implementation kept as a test oracle, equal results bit for bit on procedural meshes (sphere, torus, jittered grid), over `Similarity.All()`. Reuse the heap of #2549 once it is merged (a second heap type in the same PR round is what to avoid).

## Looked at, not worth a PR

- `Dictionary` / `HashSet` with `Vector3d`, `Vector2d`, `Index3i` keys: all have a hash; the long-key analyzer covers the pair-key cases.
- All-pairs loops over a vertex star (`ExactMeshArrangement:3718`, `MeshRepairMetrics:646`, `MeshRoundingRepair:2825`), over `added` triangles with a counted budget, `AlphaWrapVertexRounds:235` (a star): local and bounded.
- `Remesher` ring checks: capped by `RingMaxTriangles`. `SolidBooleanPipeline:2739` rounds: documented as linear in practice. `DMesh3.CollapseEdge` shared-neighbour check: needs the edge lists of two vertices, small.
- `RemoveAt(0)` in `MeshGeodesicPath:525,538`, `QuadHoleFill:167`, `ArapMeshDeformer:554`: path-size or history-size lists.
- LINQ: appears in set-up code (`QuadRemesher.SurfaceCrossings`, `MeshBoolean:109`), not in per-element loops of the files read.

## What this audit did not cover

The exact code (`math/Exact*`, `mesh_ops/ExactMesh*`) is tuned and reviewed under its own rules (`docs/perf/`, `docs/research/EXACT_BOOLEAN_SPEED_LEVERS_2026-11.md`); it was not searched for these patterns. The tests, tools and benchmarks directories were not either. Only the patterns above were searched, so a hot spot of another kind (memory traffic, a missing cache) is not excluded. A profile of the public features on procedural inputs would find those; this audit cannot.
