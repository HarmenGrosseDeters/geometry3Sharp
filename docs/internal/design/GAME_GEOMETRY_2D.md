# 2D game geometry package: design and plan

Status: four features are built (see "As built" below). The sections after it are the plan of 2026-12-21 as written before the code; where they differ, "As built" holds. Request: owner, 2026-12-21 ("let one thread implement it, plan it carefully first").
Gap list: five library features that a 2D game with cutting, shattering and enemies needs and that the library lacks (checked on master by class names).

1. Attribute (UV) carrying polygon booleans.
2. 2D Voronoi fracture.
3. Navmesh funnel (string pulling).
4. Visibility polygon.
5. 2D convex decomposition (Hertel-Mehlhorn on the CDT).

Out of scope: 2D cage or mean-value deformation, planar ARAP, 2D continuous collision, polygon SDF, morphing.

Why these are library work and not game code: each has an exact oracle that the library can run on real data (areas sum, pieces are convex and tile, path stays in the corridor, visibility equals brute force).

**Names**: `ConstrainedMesh2`, `Clipper2Polygons`, `Clipper2Result`, `ClipperFrame`, `ConstrainedDelaunayMesh2`, `TriangulationMesh2`, `DelaunayMesh2`, `Triangulation2Result`, `Polygon2d`, `GeneralPolygon2d`, `Arrangement2d`, `ExactPredicates`, `Similarity`, `MeshConvexDecomposition`.

---

## As built (2026-12-21)

| Feature | API | Where it differs from the plan |
|---|---|---|
| Convex partition | `ConvexPartition2d.HertelMehlhorn(GeneralPolygon2d or ConstrainedMesh2, options)` | The result depends on the point order of the input. |
| Shortest paths | `new NavMeshPath2d(mesh).Find(from, to)`, `StringPull(corridor, from, to)` | No `NavPathOptions`. A* costs are floating-point distances between triangle centroids, ties by triangle id. |
| Visibility | `new Visibility2d(mesh).Compute(eye)` | No segment-soup entry point. Ray hit points are floating point. |
| Voronoi fracture | `PolygonFracture2d.Voronoi(polygon, sites, Clipper2Options)` | No per-shard UV. Four far auxiliary points close the outer cells (no box, no strip fallback). |
| Attribute booleans | none | Dropped (below); a texture example replaces them, in the Voronoi change. |

Patent check as done: no formal patent database search. For convex partition, funnel and visibility the check rests on the age of the methods and a web search; for the fracture no search was done. The details are in `docs/sources/meshing-and-repair.md`.

## Scope change of 2026-12-21 (owner)

Item 1 (attribute-carrying booleans) is dropped, and with it every USINGZ option: no change to the vendored Clipper2 and no second copy. 2D games rarely need it: ground and wall textures are usually laid over the world by position; for a flat picture that is cut or shattered the texture position of a new point is an affine formula of the point, so an ordinary boolean is enough; only bent or stretched pictures differ, and there the position is looked up in the old triangle mesh. A short example (`docs/examples/Clipper2/TexturedCutExample.cs`, added with the Voronoi change) replaces the feature. This rests on how such games are usually built, not on a survey. Sections 0, 2.1 and 7.1 below are kept as the record of what was examined (pilot of 7.1: identical areas and vertex counts (coordinates and offsets were not compared), allocations 12 to 19 % higher with Z).

---

## 0. Decision for the owner: how attributes cross the vendored Clipper2

Item 1 needs to know, for every output vertex, where it came from. Clipper2 has a hook for this (`ZCallback`, compiled only with `USINGZ`), switched off in our vendored copy. Measured on 2026-12-21 (cloud container, net10.0):

- With the 10 files of `Clipper2Lib/` changed in one mechanical way (the `namespace` line under `#if USINGZ` is `Clipper2ZLib`; it must be the one vendored namespace), the library builds with `USINGZ`, 0 errors.
- The Clipper2 test project passes 378 of 378 tests (filter `Category!=Slow&Category!=Nightly`) with and without `USINGZ`. Not measured: time and memory (`Point64` grows by one `long`, 16 to 24 bytes), bit-identity of existing outputs on the real-data corpus.

| Option | What changes | Cost | Risk |
|---|---|---|---|
| A. `USINGZ` for the whole vendored copy | 10-file namespace edit, `Point64.Z` | `Point64` 24 B; time and memory unmeasured | every existing 2D path carries Z; needs the A/B below |
| B. Wrapper only, no vendor change | after the boolean, find the source edge of each output vertex by exact integer match (input vertices) or nearest source edge (crossings) | none on existing paths | a crossing within one grid unit of two edges is ambiguous; policy and tolerance needed |
| D. Second copy with `USINGZ` | generated copy (sed) of the 10 files in a second internal namespace, used only by the attribute API | about 10k lines of generated code in the assembly | existing paths untouched; two copies to keep in step (the sed is the contract) |

Recommendation (long-term first): A, if the pre-registered A/B (section 7.1) shows at most 10 % more time and memory on the 350-model corpus bit-identical existing outputs and correct Z provenance on outputs where repair fired; else D. B stays the fallback if the owner wants no vendored change. Short-term arguments: B ships soonest. Prior art: Clipper2's own documentation uses the Z callback for exactly this (attribute interpolation at new vertices); Clipper2 (C++, Boost) does the same behind `USINGZ`. Reading of the Clipper2 documentation is part of step 0.

Important: Z provenance alone is not enough for UV. A vertex that is an input vertex of the clip operand but lies inside the subject has no subject edge to interpolate along. Its UV must come from a field over the subject (section 2.1). So the field design is independent of the A/B/D choice, and the decision only changes how crossings are identified.

---

## Review of 2026-12-21 (Opus cross-check of head d30fcc0): changes in this revision

- Mesh type: `TriangulationMesh2` comes from `DelaunayMesh2` only (convex hull, no constraints or holes). The CDT returns `ConstrainedMesh2` (`Neighbours` is -1 on the domain boundary, `Subsegments`, domain-aware `TryLocate`). Items 3, 4, 5 and the UV field use `ConstrainedMesh2`. Triangular expansion and A* stop at interior constraint `Subsegments`, not only at -1.
- USINGZ: the engine has post-passes that create or move vertices without setting Z (`ClipperPlanarRepair` after a defect, the spatial-tree union that feeds outputs back as inputs, 7 local engine patches). A passing test suite shows only that the build works. Section 7.1 now checks Z provenance on outputs where repair fired, and option B must handle repaired vertices too. Pooled clippers keep a Z callback between calls: option A or D resets it.
- Voronoi fracture: all cell clips share one explicit `Clipper2Options.Frame` (else each call picks its own grid). Every cell is clipped to the box in doubles first (far circumcentres of near-collinear sites would leave the frame). Collinear and two-site inputs have no Delaunay triangle: a strip-cell fallback with its own canary. Tolerance corrected to the sum of the shard perimeters times the grid. Primary oracle, exact on the shared frame: twice the integer area of the shards sums to twice the integer area of the snapped polygon, plus a twin-edge check (every interior shard edge has a reversed partner).
- UV: the affine oracle cannot tell a wrong triangulation from a right one, so a piecewise-linear field with a hole is a second canary. One UV per vertex cannot serve union or xor boundaries between faces of different fields: the API supports intersection and difference only, others get a refusal status. A clip-edge by clip-edge crossing (self-intersecting clip) and a subject and a clip vertex on the same grid point: the subject wins, documented and tested. Atlas seams are not expressible with per-vertex UV (stated).
- Oracles: the funnel adds "no collinear interior vertex in the path" (the length test does not kill the strict versus non-strict mutant). Visibility defines the exclusion band as 8 ulp of the coordinate range, not a grid, and its canary eye is not inside the pillar. The Hertel-Mehlhorn comb canary asserts at most `2r + 1` pieces, not `k + 1`; the removal order is fixed (diagonals by lowest vertex ids) because the result depends on it.
- Tests: the CDT snap tolerance is relative to the largest coordinate, so UTM results may move; 2^k stays bit for bit, the other similarities get a tolerance. `ExactRegionArea` exists only in the Clipper2 test project, so the item 5 area oracle lives there or the helper moves.
- Placement: items 1 and 2 are in the addon `geometry3Sharp.Clipper2`; items 3 to 5 are in the core library (additive API, checked by `dotnet pack` against 1.0.324). The Hertel-Mehlhorn bound `2r + 1` for polygons with holes follows from Euler (pieces = kept diagonals - h + 1) and the lemma of two essential diagonals per reflex vertex, both from memory; step 0 confirms them from the paper.
- Lantern lane code (read 2026-12-21): its `VisibilityPolygon2d` casts rays with an absolute perturbation of 1e-7 and sorts by `atan2`. That breaks the scale-invariance and no-epsilon rules, so the library version is written from the papers (triangular expansion), and the lane's tests are reused as extra known inputs.

---

## 1. Root-cause class map across the 2D modules

The faults seen so far in the existing 2D modules (`docs/internal/perf/REAL_DATA_2D_THINGI10K.md`: 106 invalid Clipper2 results on 10,440 real-data calls on master before `#2849`-era fixes; CDT and `SnapRounding2` clean) fall into classes. Every feature below is mapped to the classes it can hit.

| Class | Where it lives | Hits |
|---|---|---|
| C1 frame and snapping: Clipper2 works on a `ClipperFrame` grid (power of two), CDT and the predicates on doubles | `ClipperFrame`, `Clipper2Polygons` | 1, 2, 4 (clip to radius) |
| C2 vertex provenance: output vertex is an input vertex, a crossing, or a snapped near-vertex | `Clipper2Polygons` | 1, 2 |
| C3 degenerate input: collinear overlap, pinches, zero area, touching holes, duplicate sites | all | 1, 2, 3, 4, 5 |
| C4 ring semantics: outer CCW, holes CW, `GeneralPolygon2d` nesting after a boolean | `Clipper2Polygons`, `GeneralPolygon2d` | 1, 2, 5 |
| C5 order and determinism: output order must not depend on hash order, threads or input frame | all | 1 to 5 |
| C6 failure contract: a status and a reason, no exception for bad input | `Clipper2Status`, `Triangulation2Status` | 1 to 5 |

Rules that follow from the map: no absolute epsilon anywhere (C1, scale invariance); decisions (left/right, in-circle, convexity) through `ExactPredicates` (existing, not edited); every new result type carries a status; every ordering is fixed by the input (geometry and input indices), never by a hash.

---

## 2. Features: API, method, oracle, canary, mutants

All APIs are additive (no break of 1.0.324, no entry in `CompatibilitySuppressions.xml`). New files only, plus the option-A or D change of section 0 in item 1. None of the code is exact code (`.editorconfig` list); it calls the existing exact predicates. Parallel loops: none planned; if one is added it gets the review of `CLAUDE.md`.

### 2.1 Item 1: attribute-carrying polygon booleans

- API (package `geometry3Sharp.Clipper2`): `Clipper2Polygons.BooleanWithUv(ClipType, UvPolygon subject, UvPolygon clip, Clipper2Options)` returning `Clipper2UvResult` (the `Clipper2Result` data, a `Vector2d` UV per output vertex, and a per-vertex `Clipper2VertexOrigin`: subject vertex, clip vertex, crossing). `UvPolygon` = a `GeneralPolygon2d` plus a `UvField2` (an interface `Vector2d Evaluate(Vector2d p)`, with one implementation from a `ConstrainedMesh2` (the CDT result, domain aware: no interpolation across holes) and per-vertex UV, built with its `TryLocate` and barycentric weights).
- Rules: output vertex = subject vertex: its UV. Crossing: interpolation along the subject edge with the parameter of the output point (exact integer arithmetic on the frame grid, converted once). Clip vertex inside the subject: subject field. Clip vertex outside the subject (union, xor): the clip operand's own field. Collinear overlap: the subject wins; documented.
- Oracle (linear precision): for an affine UV field `uv = A p + b`, every output UV equals `A p + b` within `|A| * Resolution` (the frame grid). Plus: UV-space area of the result equals `|det A|` times the area for every operation.
- Canary: unit square with `uv = p`, difference with a rotated square; the result UVs are the positions, to grid precision. A second canary: non-affine field (bilinear) where the result is only checked for continuity along shared edges.
- Mutants (hand): subject and clip roles swapped in the crossing interpolation; parameter measured from the wrong end of the edge; field evaluated for crossings instead of interpolating along the edge; collinear overlap takes the clip UV. Each is killed by the linear-precision test on a rotated, scaled, UTM-shifted case.
- Invariance: `Similarity.All2D()`: result vertices equal the transformed result of the identity frame bit for bit for the 2^k scales; the UVs equal too. Reuse: n/a (static). Determinism: repeated runs equal.

### 2.2 Item 2: 2D Voronoi fracture

- API: `PolygonFracture2d.Voronoi(GeneralPolygon2d, IReadOnlyList<Vector2d> sites, FractureOptions)` returning shards with an index of the site each came from, and `Fracture2dResult` (status, shards, optional per-shard UV when an item 1 field is given).
- Method: Delaunay of the sites (`DelaunayMesh2`, exact predicates); the circumcentre of each Delaunay triangle is one Voronoi vertex, computed once, rounded once to the frame grid and shared by the three cells that meet there (a watertight partition on the grid). Unbounded cells are closed on a box around the polygon, the ray end points computed once per hull edge. Each cell is intersected with the polygon by `Clipper2Polygons.Intersection`.
- Oracle: shard areas sum to the polygon area (to the grid: tolerance `perimeter * Resolution`, reported as the measured maximum, not assumed); shards pairwise interior-disjoint (area of the union equals the sum); every shard is inside the polygon (difference empty); each shard contains its site when the site is inside the polygon.
- Canary: four sites at the corners of a centred square in a square (four equal shards, areas exact, a degree-4 Voronoi vertex, which also exercises the cocircular case). Second: one site, one shard equal to the polygon.
- Hand mutants: circumcentre of the wrong triangle; unbounded cells closed on a box smaller than the polygon; shared vertex rounded per cell; duplicate sites kept. Killed by the area, disjointness and canary tests.
- Policy: duplicate sites are merged (first index wins) and reported; a site outside the polygon is allowed (its cell may produce no shard).

### 2.3 Item 3: navmesh funnel

- API: `NavMeshPath2d.Find(ConstrainedMesh2 walkable, Vector2d from, Vector2d to, NavPathOptions)` returning `NavPathResult` (status, corridor triangles, path points). Also `NavMeshPath2d.StringPull(ConstrainedMesh2 mesh, corridor, from, to)` for a corridor from elsewhere.
- Method: locate both points (`TryLocate`), A* over the triangle dual graph (cost between edge midpoints, tie-break by triangle id), then the funnel algorithm over the portals with `ExactPredicates.Orient2d`. Agent radius is not part of the funnel: the walkable area is shrunk first with `Clipper2Polygons.Offset` and re-triangulated (documented in the API summary).
- Oracle: every path segment crosses the portals of the corridor in order, so it lies in the union of the corridor triangles; the path is no longer than the polyline through the portal midpoints; on small cases the path length equals the shortest path inside the corridor computed by a brute-force visibility graph over the corridor's vertices.
- Canary: L-shaped room, path with one bend at the reflex corner, exact length. Second: from and to on the same triangle gives a two-point path.
- Hand mutants: left and right portal points swapped; funnel not restarted at the apex after a collapse; strict instead of non-strict test at a collinear portal vertex; path starts at the corridor centre. Killed by the brute-force comparison on random corridors and the canary.

### 2.4 Item 4: visibility polygon

- API: `VisibilityPolygon2d.Compute(Vector2d eye, ConstrainedMesh2 walls)` returning `Visibility2dResult` (status, `Polygon2d`, status for eye on a boundary, in a hole, outside). A second entry point for segment soup (walls without a triangulation) if the lane code is handed over (below).
- Method (to choose after reading, step 0): triangular expansion on the CDT (every decision is an exact orientation test, no angular sort, no `atan2`) versus an angular sweep over the wall segments. Recommendation: triangular expansion for the polygon-with-holes case, because it reuses the CDT and needs no trigonometry (C1, C5); sweep for the segment-soup entry point only.
- Source: the game's own `VisibilityPolygon2d` lives in the lantern lane repo, which this thread cannot see. It is the owner's code; to move it into the library the owner hands it over (a file or a PR), and it gets the oracle below. Until then the library version is written from the papers.
- Oracle: for sampled points `q` (fixed seed, inside the polygon), `q` is in the result if and only if the open segment `eye q` crosses no wall edge (exact test), with points within one grid unit of the result boundary excluded and counted; the result is star-shaped around the eye; its area is at most the polygon area.
- Canary: square room with a square pillar, eye at the centre: shadow area known in closed form. Second: eye in a convex polygon: result equals the polygon.
- Hand mutants: ray hits the near edge of a pillar instead of the far one at a collinear vertex; eye on an edge treated as inside a hole; last wedge not closed; wedge order reversed. Killed by the brute-force sample test and the canary.

### 2.5 Item 5: 2D convex decomposition

- API: `ConvexPartition2d.HertelMehlhorn(GeneralPolygon2d, ConvexPartition2dOptions)` and an overload on `ConstrainedMesh2` returning `ConvexPartition2dResult` (status, convex `Polygon2d` pieces, diagonal count). The name avoids the 3D `MeshConvexDecomposition`.
- Method: triangulate with `ConstrainedDelaunayMesh2` (holes included), then remove every diagonal whose removal keeps both end vertices convex (exact orientation test), merging pieces. Output pieces are strictly convex (collinear vertices dropped, option to keep).
- Oracle: pieces are convex by exact test; their areas sum to the polygon area (exact rational in the test, `ExactRegionArea`); pieces are interior-disjoint and cover the polygon (area of the union of the pieces via `Clipper2Polygons.Union` equals the polygon area); piece count is at most `2r + 1` for a simple polygon with `r` reflex vertices (to be checked against the paper in step 0; for polygons with holes the data decides the bound the test uses).
- Canary: an L shape gives two pieces; a convex polygon gives one; a comb with `k` teeth gives `k + 1` pieces.
- Hand mutants: merge without the convexity test at one end vertex; test at only one end; collinear vertex treated as reflex; diagonal list not updated after a merge. Killed by the convexity and count tests.

---

## 3. Exactness, invariance, determinism (all features)

- Predicates: `ExactPredicates.Orient2d` and `InCircle`, existing and not edited. New code is not exact code, so no `.editorconfig` entry; if a feature needs a new predicate it comes as a separate exact-reviewed step.
- Frame: items 1 and 2 pass through `ClipperFrame`, so scale invariance holds for 2^k exactly (the frame is a power of two); items 3 to 5 decide with orientation tests and incidence (only the A* corridor search of the paths uses floating-point distances) and construct no new point except the visibility polygon's ray hit points (computed from two input segments, scale covariant: tested bit for bit over 2^k).
- Tests per feature: invariance over `Similarity.All2D()` (2^k bit for bit, others to a stated tolerance); a reuse test where an operation has `Compute()`; determinism (repeated runs equal, serial equals parallel if a parallel path is ever added); a success-path result check (valid, finite, oracle), not only the status; `ReaderFuzzTests` is not touched (no new reader).
- Test time: at most 5 s each, procedural inputs of at most a few thousand vertices; the real-data runs live in the benchmark, not in tests.

## 4. Real data

- Dataset: the Thingi10K slice and silhouette polygons already produced by `benchmarks/RealData2DBenchmark` (350 stratified models; slices, silhouettes, offsets, with exact oracles; `docs/internal/perf/REAL_DATA_2D_THINGI10K.md`), run on GitHub runners only. A new manually dispatched workflow (standing OK 2026-12-21) extends that benchmark with one subcase per feature, using the same inputs and the usage parameters the module will see (slice outlines with holes at game-like vertex counts; cut tools as random convex quads and discs; site counts 8 to 256; nav start and end pairs; eyes at random interior points).
- Verdict rule: no feature is accepted on procedural cases alone. A feature is accepted when the oracle of its section 2 holds on the whole corpus run with zero defects, and every defect is explained.
- Canary of each run: the procedural `SteppedHollowTower` of the benchmark with known areas, plus the feature canaries of section 2; the run logs the checked-out commit and is invalid if a canary fails. `ref` is set explicitly.

## 5. Licences and patents

- Clipper2: Boost 1.0, already vendored with its notices; item 1 option A or D only enables an existing compile switch of that code.
- Algorithms are implemented from papers, not from code: no copyleft or non-free source is read (CGAL: GPL; GEOS: LGPL; Triangle: its own non-commercial licence). Permissive sources (Recast and Detour, zlib; Mononen's funnel notes) may be read, ported code keeps the notice. Everything adopted is listed in `docs/SOURCES.md` (domain file in `docs/sources/`).
- Candidate literature, to be read fully in step 0 and cited only after that: Hertel and Mehlhorn (convex partition, 1983); Lee and Preparata (funnel, 1984); Asano and Bungiu et al. (visibility, angular sweep and triangular expansion); Fortune and the Delaunay dual (Voronoi). Rough dates are from memory; each is to be confirmed when read.
- Patent check: the methods date from 1983 to 2014 (triangular expansion is a 2014 paper). The plan asked for a patent database search per algorithm before its code; that was not done (see "As built").

## 6. Plan, order and PRs

1. Step 0 (no code): read the papers, patent check, prior-art line per feature, hand-over of the lantern lane's `VisibilityPolygon2d` (owner), decision A/B/D (owner). Pre-registration of each feature on the package issue (hypothesis, kill rule, validation).
2. PR 1: item 5 convex partition (smallest, uses only the CDT; proves the harness, the real-data subcase and the oracle pattern).
3. PR 2: item 3 navmesh funnel.
4. PR 3: item 4 visibility polygon (after the lane code and decision on method).
5. PR 4: item 1 attribute booleans (after the owner's A/B/D decision and its A/B run).
6. PR 5: item 2 Voronoi fracture (needs item 1 for shard UVs; the area oracle stands alone and ships first if item 1 waits).

One session per PR (Sonnet; Opus for the design cross-check of this note and for the A/B/D review). Each PR: tests that fail on the old code, hand mutants, invariance and determinism tests, the docs (`docs/guides/meshing-2d-and-tet.md` or a new `docs/guides/` page, `docs/OPERATIONS.md` row, compiled example in `docs/examples/`, `docs/UPSTREAM_CHANGES.md` if a behaviour changes), the review of `docs/internal/REVIEW_CHECKLIST.md`, and push once per finished step.

## 7. Pre-registration

### 7.1 USINGZ A/B (before option A is chosen)

- Hypothesis: with `USINGZ` and the namespace edit, existing `Clipper2Polygons` calls produce bit-identical results and cost at most 10 % more median and P95 time and at most 10 % more allocated bytes on the 350-model corpus.
- Kill rule: any result difference, or either bound exceeded, rules out A for the whole copy; D is then the choice.
- Validation: canary `SteppedHollowTower` bit-identical; Z provenance checked (every output vertex that is an input vertex carries its Z, every other has a crossing Z) with the count of calls where `ClipperPlanarRepair` fired reported; same machine, interleaved, 2 runs; commit logged; the weakest point is the net48 and netstandard builds of the copy, which the PR builds.

### 7.2 Per feature (details on the issue)

- Hypothesis for each: the oracle of its section 2 holds with zero defects on the corpus run, and the 20 s rule holds (no call above 20 s).
- Kill rule: any oracle defect that is not a correct refusal, or a call above 20 s, stops the feature until explained; a kill counts only with the checks of the project rules (matches master, cause explained, known-gain case, blind counter-review).
- Weak points, stated now: shard area sum is exact only to the grid (item 2); visibility on the CDT needs a triangulated level (item 4); funnel gives the shortest path inside one corridor, not the global shortest (item 3); HM is at most four times the optimum, not minimal (item 5).
