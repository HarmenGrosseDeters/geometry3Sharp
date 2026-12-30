# SelfIntersectionBenchmark

Cost of the exact self-intersection checks, `Reducer.PreventSelfIntersections` and
`Remesher.PreventSelfIntersections`, on generic, tilted and axis-flat meshes. Every case prints the time and a
fingerprint of the result (FNV-1a over every vertex coordinate bit and every triangle), so two builds can be checked
for bit-identical results.

```
dotnet run -c Release --project benchmarks/SelfIntersectionBenchmark -- [reducer] [remesher] [boolean] [metric] [runs=3] [only=<regex>]
    [metric_runs=1] [thingi=<file>] [thingi_passes=5] [thingi_runs=1] [thingi_factor=1]
```

`boolean`: three serial `ExactMeshBoolean` cases on procedural solids (two bumpy spheres, a box grid minus a sphere,
two tilted slabs with coplanar faces), for the probe of section (f).

`metric`: the self-intersection join of `MeshRepairMetrics` (`HasSelfIntersections`, `NotCleanReason`) on vertex stars (#2230), with
`HubDegree` off (the plain box join) and at its default, see "Vertex stars" below.

Build with `-p:G3PredicateStats=true` to also print the Orient2d / Orient3d calls and the share that reaches their
exact stage (slower: the counters are interlocked).

To compare two commits, build the benchmark in a `git worktree` of each (copy this directory and the
`InternalsVisibleTo` line of `geometry3Sharp_netstandard.csproj` into an older one) and run them one after another,
alone on the machine.

## Cases

Generated in the code (no mesh files):
- **reducer_harness_\***: the four cases of the review harness of #239, constructed exactly as given there: a plate of
  n x n unit cells in z = 0 (`HarnessPlate`, jitter = the full width, boundary vertices not moved across the
  boundary), optionally rotated by 37 degrees about (1, 2, 3) (`HarnessTilt`), reduced to a tenth of its triangles.
- **reducer_jitter_plate_z0**: 50 x 50 unit cells in z = 0, interior vertices moved by up to +-0.3 in x and y, reduced
  5000 -> 500 (`_to50`: -> 50).
- **reducer_jitter_plate_tilted**: the same plate rotated out of every axis plane (37 degrees about (1, 2, 3)).
- **reducer_integer_plate**: 100 x 100 unit cells with integer coordinates in z = 0, 20000 -> 2000.
- **reducer_bumpy_sphere**: a generic curved mesh (`Sphere3Generator_NormalizedCube`, 40 vertices per edge, bumps),
  18252 -> 1000.
- **reducer_box_grid**: a closed box with regular face grids (`GridBox3Generator`, 30 vertices per edge), every triangle
  in an axis plane, 10092 -> 600.
- **remesher_\***: the Remesher with the settings of `g3cli remesh` (smoothing 0.5, projection onto the input, boundary
  and 30 degree creases kept), target edge length = the mean edge length of the input, 10 passes, without and with
  (`_si`) `PreventSelfIntersections`, on the bumpy sphere, the z = 0 and tilted plates (40 x 40) and the box grid.
- **thingi=\<file\>**: a mesh read at run time, the Remesher as above for `thingi_passes` passes, target edge
  `thingi_factor` x the mean edge. Thingi10K 135363, for
  example, is fetched with

  ```
  curl -L -o <dir>/135363.stl https://huggingface.co/datasets/Thingi10K/Thingi10K/resolve/main/raw_meshes/135363.stl
  ```

  (Thingi10K models carry their own licenses: never commit them.)

## Where the time goes (before the filter)

Reducer, `-p:G3PredicateStats=true` and `dotnet-trace` (cpu sampling), branch `fix/reducer-closed-box` before
`TriangleTriangleFilter`:

| case | Orient3d calls | of them exact stage | Orient2d calls | of them exact stage | profile |
|---|---:|---:|---:|---:|---|
| jitter plate z = 0 | 1442280 | 1442280 (100 %) | 12226245 | 969802 | about 40 % of the check in the exact Orient3d stage (all results exactly 0), about 40 % in the grid query |
| jitter plate tilted | 99653263 | 72009245 (72 %) | 38147713 | 5138 | about 70 % of the check in the exact Orient3d stage (nearly coplanar neighbours), 12 % in the grid query |
| integer plate | 7183921 | 7183921 (100 %) | 62034218 | 8019232 | as z = 0 |
| box grid | 39729382 | 9597152 (24 %) | 58445612 | 14422708 | exact Orient3d and the 3D tests of axis-flat pairs |
| bumpy sphere | 3324432 | 0 | 1031696 | 0 | the filters of the predicates decide everything |

So the hypothesis "an exact orientation of 0 takes the slow path" holds for the axis-flat meshes (every Orient3d of
two triangles in one axis plane is exactly 0 and goes to the exact stage). The tilted plate is the more expensive
case: its Orient3d values are not 0 but within the filter's error bound.

With the filter (`intersection/TriangleTriangleFilter.cs`), the same runs: z = 0 plate 0 Orient3d calls (1793433
Orient2d, 1220 exact), tilted plate 799 Orient3d calls (135059530 Orient2d, 157685 exact), integer plate 0 Orient3d
calls. What is left on the tilted plate is the number of candidate pairs: 7.7 million pairs from the grid for 2372
checked collapses, 40 times the z = 0 plate (190363 for 2323), as the reduction of the tilted plate (quadric errors
of rounding noise, not exactly 0) makes long thin triangles with large boxes.

## Results

Linux container (4 cores), `net10.0`, Release, alone on the machine, minimum of 3 runs (all runs in the last column of
the raw output). master = 62f0f2b; box fix = `fix/reducer-closed-box` before the filter; filter = with
`TriangleTriangleFilter` in the Reducer. The fingerprints are identical in all three builds for every case.

| case | triangles | master | box fix | filter | filter / master |
|---|---|---:|---:|---:|---:|
| jitter plate z = 0 | 5000 -> 500 | 272 ms | 748 ms | 155 ms | 0.57 |
| jitter plate z = 0 | 5000 -> 50 | 270 ms | 783 ms | 188 ms | 0.70 |
| jitter plate tilted | 5000 -> 500 | 49636 ms | 52695 ms | 5271 ms | 0.11 |
| jitter plate tilted | 5000 -> 50 | 50608 ms | 51356 ms | 5783 ms | 0.11 |
| integer plate | 20000 -> 2000 | 1099 ms | 4014 ms | 591 ms | 0.54 |
| bumpy sphere | 18252 -> 1000 | 540 ms | 785 ms | 509 ms | 0.94 |
| box grid | 10092 -> 600 | 4944 ms | 8237 ms | 3165 ms | 0.64 |

### The cases of the review harness of #239

Same setup, `reducer runs=3 only=harness`. Fingerprints identical in all three builds.

| case | triangles | master | box fix | filter | filter / master | harness of #239 (other machine, not alone): master / box fix |
|---|---|---:|---:|---:|---:|---|
| `HarnessPlate(50, 0.5)` | 5000 -> 500 | 13743 ms | 94749 ms | 7451 ms | 0.54 | 10.372 s / 77.262 s |
| `HarnessTilt(HarnessPlate(50, 0.5))` | 5000 -> 499 | 20023 ms | 20914 ms | 2356 ms | 0.12 | 12.754 s / 14.384 s |
| `HarnessTilt(HarnessPlate(50))` | 5000 -> 499 | 49180 ms | 47294 ms | 6289 ms | 0.13 | 33.151 s / 37.544 s |
| `HarnessPlate(100)` | 20000 -> 1999 | 1316 ms | 3563 ms | 554 ms | 0.42 | 0.872 s / 3.211 s |

Exact stages with the filter (`-p:G3PredicateStats=true`, one run): `HarnessPlate(50, 0.5)` 0 Orient3d calls,
191058999 Orient2d (0.2 % exact); the tilted plates 7071 and 2239 Orient3d calls, 60.9 and 140.3 million Orient2d
(0.0 and 0.1 % exact); `HarnessPlate(100)` 0 Orient3d calls. What remains is the number of candidate pairs from the
grid (dotnet-trace on `HarnessPlate(50, 0.5)`: the filter about half of the check's samples, the grid query most of the rest): the box fix sends every
pair with touching or overlapping closed boxes to the tests, and the reductions make long thin triangles. Not
addressed here.

### Remesher

`remesher runs=3` and `thingi=<dir>/135363.stl thingi_passes=5 thingi_factor=0.05 thingi_runs=3 only=thingi` (target
edge 0.05 x the mean edge of 135363, so the coarse OpenSCAD input of 2612 triangles is refined to about 90k: the
regime where the check was slowest), "master" = the branch of #261 (master e93258b merged in) with `Remesher.pair_intersects` as on master,
against `TriangleTriangleFilter` first in `pair_intersects`. Run one after the other, alone on the machine, minimum of 3
runs; the fingerprints are identical.

| case | triangles out | without check | check, master | check, filter | filter / master |
|---|---:|---:|---:|---:|---:|
| bumpy sphere | 18190 | 502 ms | 2547 ms | 2038 ms | 0.80 |
| jitter plate z = 0 (40 x 40) | 3035 | 68 ms | 1443 ms | 356 ms | 0.25 |
| jitter plate tilted | 3016 | 65 ms | 808 ms | 348 ms | 0.43 |
| box grid | 10100 | 143 ms | 2336 ms | 737 ms | 0.32 |
| Thingi10K 135363, target 0.05 x mean edge, 5 passes | 93632 | 659 ms | 47896 ms | 14613 ms | 0.31 |

On 135363 (G3PredicateStats, one run) the exact Orient3d stages go from 77673035 of 109066355 calls (71 %) to 964465 of
6002259, the Orient2d calls from 598665409 to 138371532. What is left is mostly the grid query: the cells are sized from
the edges of the coarse input (`Math.Max(MaxEdgeLength, mean edge)` when the grid is built), so after the refinement a
cell holds many small triangles. (Measured later and wrong as a cause, see "Where the time goes with the filter".)

An earlier interleaved check (one run each, a busier machine) put the filter after the shared-vertex shortcut of
`pair_intersects` instead: 135363 17.4 to 18.6 s, between master (48.5 to 53.2 s) and the filter first (14.9 to 16.2 s),
so the filter goes first.

## Where the time goes with the filter (1 November 2026)

After #261 the exact stages are almost gone, and the remaining time is the number of candidate pairs times the cost
per pair. Measured on master f46ce55 (the filter in the Reducer, the Remesher and `IntrTriangle3Triangle3`).

**Breakdown.** `dotnet-trace` (cpu sampling) with `DOTNET_JitNoInline=1`, so that the samples are attributed to the
right methods (the absolute times are higher without inlining; the shares are of the wall time):

| | Reducer, `HarnessPlate(50, 0.5)` (7.5 s) | Remesher, 135363, 0.05 x mean edge, 5 passes (14 s) |
|---|---:|---:|
| the self-intersection checks | 95 % | 65 % (per edge operation) + 14 % (`first_round_reverts`, box tree, after the smoothing) |
| grid traversal (cells, box comparisons) | 15 % | ~30 % |
| `TriangleTriangleFilter` | 33 % | 14 % |
| exact test of the undecided pairs | under 1 % | 4 % |
| `ExactTriangleIntersection.IsDegenerate(C)` per candidate | 12 % | 6 % |
| callback bookkeeping (ring exclusion `HashSet.Contains`, `GetTriangle`, `GetVertex`) | ~23 % | ~10 % |
| GC pauses | under 1 % | ~4 % (708 MB allocated) |
| the operation itself (reduction / remeshing) | 5 % | ~9 % (1.3 s without the check) |

**Candidate counts** (instrumented, not committed):
- Reducer, `HarnessPlate(50, 0.5)`: 123k queries, 32 M unique candidates (about 260 per query); 96 % of the scanned grid
  entries really overlap the query box. The reduction makes long thin triangles whose boxes cover many neighbours.
- Remesher, 135363: 431k queries, 15 M unique candidates (about 36 per query): the neighbours in the fine mesh.

**Grid prototypes** (all with the same fingerprints; 135363 with the filter is 13.8 to 14.5 s, one run each):

| prototype | 135363 | note |
|---|---:|---|
| rebuild the grid when the triangle count grows 4 times | no change | the grid is already rebuilt every pass (the mesh timestamp changes); the cell follows the mean edge 11.6 -> 1.14 over the passes |
| cell = target edge (`MaxEdgeLength`, 0.77) | 16.7 s | scanned entries 195 M -> 134 M |
| cell = 0.5 / 1 / 3 x median edge | 15.7 / 14.6 / 14.9 s | scanned entries 112 M / 142 M / 385 M, unique candidates 14.9 / 15.2 / 15.5 M: the time does not follow the scan |
| boxes stored inline in the cell lists (sequential scan, same results in the same order) | 13.2 to 13.4 s | about 5 %; Reducer within noise |
| query only the cells the triangle touches (conservative SAT in cell units) | 14.0 s | 66k of 1.4 M cells skipped |

So no grid change clears the noise: the grid returns exactly the pairs with overlapping boxes, and there are many.

**`IsDegenerate` prefilter.** `Math.Pow(s, 2)` in its floating-point prefilter costs about 4 times `s * s`
(15 M calls: 475 to 651 ms against 104 to 155 ms, a microbenchmark with warm caches). With `s * s` (the same
decisions: near the threshold the exact path also says not degenerate), alternating A/B rounds, minimum of 3: Reducer
`HarnessPlate(50, 0.5)` 6924 -> 6325 ms (-9 %), 135363 14273 -> 13674 ms (-4 %), the tilted plate within noise. Not
changed yet (`intersection/ExactTriangleIntersection.cs` has another owner).

**Open ideas** (no upper bound measured yet):
- (b) Reducer: a cheap conservative pre-test of a candidate against the query triangle (not only its box) before the
  filter, to drop the sliver candidates early. A new floating-point bound, so it needs its own review.
- (c) Remesher: do not test again the pairs whose triangles have not changed since they were last checked (an
  incremental check). Measured below: not material, closed.
- Caching `IsDegenerate` per grid triangle (instead of computing it per candidate): at most the 6 to 12 % above.

## Remesher: where the time goes after the filter, and the axis-plane case (2 November 2026)

Master b7fbc52 (after #261), 4 cores, alone on the machine. **The cost today:** `RemeshQualityBenchmark` (q 0.2, `si=1`,
`fidelity=0`, without / with the check): primitives 6.5 / 41.8 s (6.4x), gears 0.4 / 2.9 s (7x), tubes 0.3 / 2.5 s,
Thingi10K (20) 10.5 / 106.7 s (10x); the 17x of the ROADMAP was measured before #261. Here: bumpy sphere 241 / 1106 ms,
z = 0 plate 49 / 191, tilted plate 89 / 201, box grid 82 / 414, 135363 (0.05 x mean edge, 5 passes) 271 / 7632 ms.

**Profile** (`dotnet-trace`, sampled thread time, `DOTNET_JitNoInline=1`, 135363): the edge-operation checks 56 % of the
samples (split 27 %, collapse 15 %, flip 11 %), the parallel move check (`first_round_reverts`) 26 % of the CPU samples.
Inside: grid traversal and query overhead 10-20 %, the pair tests 22 % (`TriangleTriangleFilter` 13 %, the exact test
5 %), `IsDegenerate` per candidate 6 %.

**Counts** (scratch build, instrumentation not committed): 135363 21.7 M pair tests (14.1 M without a shared vertex,
6.1 M with one, 1.4 M with an edge), 855 k exact calls; the gears (18 cases) 9.5 M pair tests, 866 k exact calls, none
of them coplanar, none intersecting.

**Upper bounds** (a lever's work done twice in a scratch build, the time difference is its cost, given against the
check's own time, with minus without; and counts. The doubled runs are noisy, about +-5 %, and the instrumented counts
of 135363 put the exact test at 0.7 s, so the 135363 entry of lever 3 is 4-9 %):

| lever | what it could remove | primitives | gears | Thingi10K (20) | 135363 |
|---|---|---:|---:|---:|---:|
| 1. 2D shortcut for coplanar neighbours (`IntersectsBeyondSharedCoplanar`) | the exact tests of coplanar pairs | 8126 calls, 1.8 ms | 0 calls | | 41581 calls, 11 ms |
| 2. clearance filter | the tests of pairs without a shared vertex, if provably farther apart than the move | 1.6 of 34.5 s (5 %) | 0.3 of 2.5 s (12 %) | 13 of 99 s (13 %) | 1.0-1.3 of 7.5 s (14 %) |
| 3. axis-plane case in the filter | the exact tests of pairs with a triangle in an axis plane | 1.7 of 34.5 s (5 %) | 0.3-0.5 of 2.5 s (12-20 %) | 1.3 of 99 s (1 %) | 0.3-0.7 of 7.5 s (4-9 %) |

- Lever 1 is gone: #261's projection filter already decides the coplanar neighbours. Closed (below).
- Lever 2: the column is the whole cost of the pairs without a shared vertex. Of those, the share farther apart than
  the move (floating-point triangle distance to the old triangles against the move: the collapse's vertex
  displacement, half of the flipped diagonal, the smoothing displacement) is 40-67 % in the edge operations and 60-99 %
  in the move check; the pairs with a shared vertex (two thirds of all) are untouched. So at most 5-10 %, before the
  cost of a conservative distance bound per pair (a new floating-point bound, more expensive than the filter). Skipping
  a whole query (every candidate clear) applies to 3 % of the operations on 135363 (0.2 % of the query time). Closed.
- Lever 3, found in the profile: 94 % (gears) and 86 % (135363) of the exact-test time is pairs where one triangle
  lies in an axis plane and an `Orient3d` is exactly 0 (a cap and a wall that touch at the rim, without a shared
  vertex), so `Orient3d` runs its exact stage. Built.

**The axis-plane case.** For a triangle P in the plane x_k = h, `Orient3d(p0, p1, p2, x)` = sign(x_k - h) times
`Orient2d` of P's projection along k (the cross product of two edge vectors with a 0 in coordinate k has only its
component k): the side of the other triangle's corners is an exact comparison, no error bound. If no two corners lie
strictly on opposite sides, the other triangle meets the plane in a point or a segment (or at the shared vertex or
edge), and Orient2d decides how that meets P, both ways (`TriangleTriangleFilter.in_axis_plane_of`, after the
projection; a triangle crossing the plane stays with the exact test). Same answers as
`ExactTriangleIntersection.IntersectsBeyondShared` (`TriangleTriangleFilterTests`); it also serves the Reducer and
`IntrTriangle3Triangle3`, which use the filter.

**Results**, master b7fbc52 against the branch of #298, run alternately, alone on the machine. `reducer remesher runs=3
thingi=<dir>/135363.stl thingi_passes=5 thingi_factor=0.05 thingi_runs=3`, three rounds, the minimum; every fingerprint
identical:

| case | master | branch | branch / master |
|---|---:|---:|---:|
| reducer box grid | 1670 ms | 1534 ms | 0.92 |
| reducer, the other 10 cases | | | 0.95 to 1.08 (noise) |
| remesher bumpy sphere / plates / box grid, `_si` | 1068 / 174 / 187 / 379 ms | 1053 / 189 / 184 / 377 ms | 0.98 to 1.09 (noise) |
| 135363 `_si` | 6790 ms | 6614 ms | 0.97 |

`RemeshQualityBenchmark runs=1 base=0.2 quality=0.2 si=1 fidelity=0 thingi=...`, two rounds each (the on time; the
JSON of all 212 cases, without the times, identical in all four runs):

| group | master | branch | branch / master |
|---|---:|---:|---:|
| primitives (150) | 37.2 / 35.9 s | 34.1 / 35.2 s | 0.95 |
| gears (18) | 2.6 / 2.5 s | 2.1 / 2.2 s | 0.85 |
| tubes (24) | 2.0 / 2.1 s | 2.0 / 2.1 s | 1.00 |
| Thingi10K (20) | 101.7 / 101.8 s | 99.5 / 101.6 s | 0.99 |

What is left after this is the number of candidate pairs (grid traversal, the filter, bookkeeping), see the section
above; none of the measured levers takes a material share of it.

## Reducer: one grid query per collapse (2 November 2026)

`Reducer.collapse_creates_intersection` used to query `TriangleHashGrid` once per new triangle of a collapse, about 14
per collapse. All of them share the kept vertex, so their boxes overlap, and the same cells and candidates were visited
again and again. The check now queries the grid once, with the union of the new triangles' boxes. For each candidate
it then tests the new triangles whose query would have returned that candidate. `TriangleHashGrid.QueryMatches` gives
the grid's own test: the closed stored boxes overlap, or the triangle is unplaced with a box that is not finite. Each
box lies in the union, so these are exactly the pairs the queries per triangle tested, and the answers are the same.

Upper bound, counted on scratch instrumentation (18 alpha wraps of the 400 set, `SimplifyWithin`):
- the queries per triangle return each candidate 2.69 times;
- the union box returns 1.22 times the distinct candidates, and the box filter leaves exactly the distinct ones;
- grid entries visited: 3.57× fewer;
- the grid traversal is 29 % of `SimplifyWithin`, so at most about 21 % there. The bound holds for this set only: on
  the synthetic tilted plates below, the grid takes a larger share, and the change saves more.

Measured with `reducer runs=5`, minimum ms, master b860629 against this change:

| case | master | one query | | fingerprint |
|---|---:|---:|---:|---|
| harness plate50 jitter0.5 | 4179 | 2711 | -35 % | same |
| harness tilt plate50 jitter0.5 | 1516 | 1040 | -31 % | same |
| harness tilt plate50 | 3868 | 2561 | -34 % | same |
| harness plate100 | 372 | 327 | -12 % | same |
| jitter plate z0 | 82 | 79 | -4 % | same |
| jitter plate z0 to 50 | 91 | 80 | -12 % | same |
| jitter plate tilted to 50 | 3475 | 2380 | -32 % | same |
| jitter plate tilted | 3479 | 2205 | -37 % | same |
| integer plate | 363 | 317 | -13 % | same |
| bumpy sphere | 288 | 255 | -11 % | same |
| box grid | 1709 | 1753 | +3 % (noise) | same |

On the 18 alpha wraps, `SimplifyWithin` takes 96.9 s in total on master and 86.6 s with the change (-10.6 %; per mesh
-2 % to -20 %). The result is bit-identical on all 18. The rest of the upper bound goes to the box tests per candidate
and to the extra candidates of the union box. The query per triangle stays as an internal reference
(`Reducer.SelfIntersectionUnionQuery = false`) for the tests. The same lever in `Remesher.PreventSelfIntersections` was
measured too, with an upper bound of 4-6 % of the remesh time: not built (ROADMAP, owner decision 2026-11-02).

## Measured and closed (1 November 2026)

Upper bounds counted on a scratch build of master c878e27 (instrumentation not committed), so that nobody measures
them again.

**(c) Remesher, repeated pair tests.** `Remesher.pair_intersects` instrumented: each call hashed (vertex ids and the 18
coordinates bit for bit, pair order normalized); a repeat is a pair tested earlier in the same run with exactly the
same geometry, the upper bound of what a cache of pair results could skip. Time per call inside `pair_intersects`
(instrumented, so higher than without). `remesher runs=1 only=remesher` and `thingi=<dir>/135363.stl thingi_passes=5
thingi_factor=0.05 thingi_runs=1 only=thingi`:

| case | pair tests | repeats | time in the tests | of it repeats |
|---|---:|---:|---:|---:|
| bumpy sphere | 3977709 | 0 (0.0 %) | 956 ms | 0 ms |
| jitter plate z = 0 | 778810 | 205 (0.03 %) | 205 ms | 0 ms |
| jitter plate tilted | 775079 | 305 (0.04 %) | 172 ms | 0 ms |
| box grid | 1964427 | 905766 (46.1 %) | 545 ms | 265 ms |
| Thingi10K 135363, 0.05 x mean edge, 5 passes | 21719045 | 126584 (0.6 %) | 5297 ms | 45 ms |

On 135363 (calls by site: edge operations over the grid 13536107, new triangles among themselves 836482,
`first_round_reverts` 7346456; repeats 120396 / 6177 / 11) a cache could save at most about 45 ms of 13.2 s. The
repeats of the box grid are all in `first_round_reverts`: the smoothing flags vertices as moved whose new position
equals the old one (18679 flags over the 10 passes), so unchanged pairs are tested again in later passes. Skipping
those flags (moved only if `vBufferV` differs from the position), alone on the machine, minimum of 3 runs, without ->
with: box grid 708 -> 790 ms, bumpy sphere 2104 -> 2207 ms, tilted plate 345 -> 389 ms, z = 0 plate 297 -> 335 ms,
135363 13205 -> 13553 ms, all within noise, identical fingerprints. `first_round_reverts` already skips the pairs
without a moved vertex; what is left is fresh pairs times the cost per pair.

**(d) Remesher, the 2D shortcut for coplanar neighbours (2 November 2026).** Measured about -30 % on CAD meshes before
#261; since #261 the filter's projection decides those pairs. Coplanar pairs that still reach the exact test: gears 0,
primitives 8126 (1.8 ms in all), 135363 41581 (11 ms), the plates and the sphere under 50. Upper bound 0.2 %. Not built.

**(e) Remesher, a clearance filter (2 November 2026).** Skip the pair tests of triangles provably farther apart than
the move. Only pairs without a shared vertex qualify; their whole cost (their tests run twice in a scratch build) is 5 %
(primitives), 12 % (gears), 13 % (Thingi10K 20), 14 % (135363) of the check time, and 40-99 % of them are clear. At most
5-10 % before paying for a conservative distance bound per pair or a per-vertex clearance kept up to date; a skip of the
whole grid query applies to 3 % of the operations on 135363. Not built. (The literature review,
`docs/design/RESEARCH_REDUCER_REMESHER.md`, has the per-vertex clearance lemma; the measurement above bounds what it can
give here.)

**(f) A shared-plane filter in front of the exact triangle-triangle test (24 November 2026).** Upper bound of computing
each triangle's normal once and deciding the plane-side signs of `ExactTriangleIntersection.Intersects` by dot
products: an ideal filter (no bound, no fallback) saves at most 0.02 % of the reducer and remesher cases and 1.1-8.0 %
of the three boolean cases; the exact tri-tri test is at most 5.3 % (reducer box grid), while
`TriangleTriangleFilter` itself is 13-40 %. Stop; details, the table and the method in
[docs/research/TRI_TRI_FILTER_UPPER_BOUND_2026-11.md](https://github.com/HarmenGrosseDeters/geometry3Sharp/blob/f30fc4b172493fbbe0a9ee4e6cbbd556a96aa0eb/docs/research/TRI_TRI_FILTER_UPPER_BOUND_2026-11.md). To
re-run (master ecd6f8e; the probe is a patch, never merged):

```
git apply benchmarks/SelfIntersectionBenchmark/probe/tritri_probe.patch
dotnet build benchmarks/SelfIntersectionBenchmark -c Release -p:TriTriProbe=true -p:G3PredicateStats=true -p:RunAnalyzers=false -o <dir>
DOTNET_TieredCompilation=0 dotnet <dir>/SelfIntersectionBenchmark.dll reducer remesher boolean runs=1
git apply -R benchmarks/SelfIntersectionBenchmark/probe/tritri_probe.patch
```

(`RunAnalyzers=false`: the determinism analyzer rejects the probe's timers in the exact files.) Raw output in
`probe/results/`.

**(h) Remesher, Verlet-style candidate lists and a per-vertex skin (13 December 2026, #2669).** Idea from molecular dynamics: keep
per-triangle neighbour lists across passes, valid while no vertex moved farther than a skin, and run the exact check only
when the skin is used up. Upper bound measured on master 972e317 (4 cores, `remesher only=_si runs=3`, 2 rounds, noisy
+-15 %): the grid query of the edge-operation checks and the AABB traversal of `first_round_reverts` done twice with a trivial
callback (the cost of a perfect, free candidate list). Time with the check minus without: bumpy sphere about 850 ms, the
doubled traversal adds 200-300 ms (25-30 % of the check); plates 10-12 %; box grid 17-20 %. A real list still has to be
walked, box-tested per candidate and rebuilt once the skin is used up, and it does not reduce the pair tests (the remaining
cost, see (c) and (e): no repeated pairs, clearance filter at most 5-10 %). Realistic saving below 10 % of the check, at the
price of list maintenance and a second candidate path that must stay bit-identical. Not built (kill rule: small saving);
Thingi10K runs not started, the procedural bound is already below the threshold. To re-run: wrap the two traversals in a scratch
`if (probe) { trivial traversal }` and compare `remesher only=_si`.

**(g) The candidate pairs: where `TriangleTriangleFilter`'s time goes (24 November 2026).** Probe and in-place upper
bounds of fewer candidate pairs, a plane pretest of neighbours and a cheaper filter call, in
[docs/research/TRI_TRI_CANDIDATE_PAIRS_2026-11.md](https://github.com/HarmenGrosseDeters/geometry3Sharp/blob/f30fc4b172493fbbe0a9ee4e6cbbd556a96aa0eb/docs/research/TRI_TRI_CANDIDATE_PAIRS_2026-11.md):
- Built: the pretest (`TriangleTriangleFilter.BeyondSharedNeighbours`). Reducer box grid 1793 -> 1491 ms (-17 %), bumpy
  sphere 247 -> 240 ms (-3 %), the rest within the ±10 % noise of the machine, fingerprints the same. Before/after
  table in the note.
- Stopped: the cheaper call, below 10 % in place.
- Built in a follow-up: the cull of the pairs without shared corners (`TriangleTriangleFilter.ProjectedEdges`, the
  filter stage of `Orient2d` on the edges of each new triangle). Harness plate 50 with jitter 2910 -> 1417 ms (-51 %),
  harness tilted plate 50 -17 %, jitter plate tilted -13 % and -10 %, tilted jitter harness -10.5 %, the rest within
  noise, fingerprints the same.

To re-run the probe (against master fa06338) and the comparison:

```
git apply benchmarks/SelfIntersectionBenchmark/probe/candidate_probe.patch
dotnet build benchmarks/SelfIntersectionBenchmark -c Release -p:CandidateProbe=true -p:RunAnalyzers=false -o <dir>
DOTNET_TieredCompilation=0 dotnet <dir>/SelfIntersectionBenchmark.dll reducer remesher runs=1 > probe.txt
python3 benchmarks/SelfIntersectionBenchmark/probe/sum_candidates.py probe.txt
git apply -R benchmarks/SelfIntersectionBenchmark/probe/candidate_probe.patch
# before/after: build master and this branch (-o <a>, -o <b>), run "reducer remesher runs=3" of each twice, interleaved
python3 benchmarks/SelfIntersectionBenchmark/probe/ab_compare.py <a runs...> -- <b runs...>
```

**MeshRobustRepair volume IoU, a tighter sample region (parked).** The question: can the region the IoU estimator
samples (component boxes expanded by `sqrt(n * area / (1.6 pi))`) provably shrink while still containing the union of
both solids? Measured on Thingi10K 61765 (`BENCH_REPAIR=robust` in `MeshRepairBenchmark`), a 32^3 grid of cells over
the region, 20000 samples:
- The bound `|WN| <= sum area / (4 pi d^2)` per BVH node excludes 0 of 32768 cells: the expansion is already the limit
  of that bound.
- Adding, for cells that touch no triangle, `|WN(p) - WN(centre)| <= half diagonal x sum over the net boundary edges of
  len / (4 pi d^2)` (the gradient of the winding number is the Biot-Savart integral over the boundary edges whose
  directed counts do not cancel, 0 for closed meshes): 16956 of 32768 cells kept, 52.4 % of the samples in them, and
  the union entirely inside (2679 of 2679 union samples). The unoptimized cell classification took about 11 s, so the
  time trade-off is open. Not on the other meshes yet; parked.

## Vertex stars (`metric`, #2230)

`MeshRepairMetrics.SelfIntersectionPairs` on procedural meshes, rotated by 37 degrees about (1, 2, 3), 4 cores, Release, net10.0. "hubs off"
is the plain box join (`HubDegree = int.MaxValue`: what the metric did before); the result is the same set of pairs in every row. Times are
the minimum of 3 runs (`metric_runs=3`), except the 128k row (one run: the plain join takes about a minute). `work` counts the box pairs
of the tree join, the hits of the cross queries and the candidates of the stars.

| case | triangles | hubs off, ms | with hubs, ms | speed-up | work off | work with hubs |
|---|---:|---:|---:|---:|---:|---:|
| fan_disk_8000 | 8000 | 1176 | 8 | 147 | 31996000 | 8000 |
| fan_disk_20000 | 20000 | 6070 | 13 | 467 | 199990000 | 20000 |
| cylinder_fan_caps_32k | 32000 | 3501 | 697 | 5.0 | 80338148 | 16362148 |
| cylinder_fan_caps_64k | 64000 | 16410 | 2520 | 6.5 | 321184988 | 65232988 |
| cylinder_fan_caps_128k | 128000 | 65771 | 9781 | 6.7 | 1284381353 | 260477353 |
| cylinder_zigzag_caps_32k (control: no hub) | 31996 | 3043 | 2585 | 1.2 | 93344325 | 93344325 |
| uv_sphere_65k_poles_256 (ordinary, two hubs of 256) | 65024 | 24 | 28 | 0.9 | 530465 | 465697 |
| bumpy_sphere_18k (ordinary, no hub) | 18252 | 7 | 7 | 1.0 | 114251 | 114251 |
| grid_80k_every_vertex_hub (HubDegree 6, 39601 hubs) | 80000 | 55 | 310 | 0.2 | 476805 | 672816 |

- The grid row is the worst case for the hub bookkeeping, not a use case: `HubDegree` 6 (the default is 64) makes every interior vertex of a flat grid a hub (39601 hubs, each with a star of 6 triangles and a group of its own). The join of the groups themselves is a tree self-join over their boxes (before, all pairs of groups: 2.5 s on a similar grid in the review); the remaining 310 ms against 55 ms is the per-hub work (stars, trees).
- What is left in the cylinder rows is the pairs of the cap triangles with the wall (20 % of the pairs of the plain join): long thin
  triangles, the held second step of #2230. The zigzag control has no hub and takes the plain path in both columns, so its 1.2 is the noise
  of the machine (about 15 %); the sphere with two hubs of 256 is within it as well.
- Step 2 of #2230 (boxes aligned to the mesh, [SELF_JOIN_STARS.md](../../docs/internal/design/SELF_JOIN_STARS.md) section 9), one run on the same rows, "with hubs": `cylinder_fan_caps_32k` 780 to 109 ms, `_64k` 2291 to 57 ms, `_128k` 9230 to 84 ms (work 260477353 to 602772); the zigzag row, the spheres and the grid are unchanged.
- `HubDegree` 16, 64 and 256 gave the same time and result on all of these (the default is 64).

## ScenarioS2 chain with certificates (`s2chain`, #2273)

The CAD chain of `ScenarioS2BooleanChainTests` (a 100 x 60 x 8 plate, then 65 steps: ribs, 24 holes, bosses, boss holes, random boxes and cylinders,
near-coincident re-drills, a chamfer, cross holes; about 2 400 triangles per step) through `SolidBooleanPipeline`, each step taking the previous
step's result as its first operand. A clean result of a pipeline step carries a certificate (`SelfIntersectionCertificate`: bound to the mesh object
and its contents), so that the next boolean does not look for the pairs of that operand with itself. `s2chain=1 runs=5 only=none`: the chain five
times with and five times without certificates, order-balanced, after a warm-up, the median of the total time around the pipeline calls; the hash
covers the vertices and triangles of the result of every step (equal with and without); 4 cores, and `gParallel.SerialOnThisThread` for 1 thread.

| threads | certificates | median ms | change | chain hash | self-joins skipped |
|---|---|---:|---:|---|---:|
| 4 | off | 2612 |  | 9586b8d42578ae58 | 0 |
| 4 | on | 1729 | -34 % | 9586b8d42578ae58 | 64 |
| 1 | off | 3101 |  | 9586b8d42578ae58 | 0 |
| 1 | on | 2161 | -30 % | 9586b8d42578ae58 | 64 |

The pair-finding phase of this chain is about 70 % of its time (the pairs come from the linear coplanar path, not from `self_pairs`), and about half
of that is the operand's own join; the first step has no certificate (the plate is the caller's), the tool operands (raw boxes and cylinders) have
none. One chain of small meshes: the share falls where classification and assembly dominate; ABC chains and 12 threads are not measured.

## Fan caps (`fancap`, #2257)

`ExactMeshBoolean` (serial) of a closed cylinder (radius 50, height 10, n slices, a fan on each cap: 4 n triangles, a hub of degree n per cap)
with a sphere of radius 6 on the top hub: `fancap=1 runs=1 only=fancap`, 4 cores (the boolean itself runs serial), Release, net10.0. The
planar simplification of the cap clips link polygons that grow with n (up to about n / 13 points); `ExactPlanarSimplify.ear_clip` tested every
ear against all points of its polygon (about m^2 / 2 tests for m points, so O(n^3) in all). The box and half-plane prefilters in front of the
closed-triangle test skip the points that cannot be inside the ear; the ears chosen, and so the result, are the same (the fingerprints are).

| case | triangles | before, ms | after, ms | speed-up | fingerprint |
|---|---:|---:|---:|---:|---|
| fancap_union_hub_8k | 8000 | 1236 | 1341 | 0.9 (noise) | e1cc979537cb5871 |
| fancap_union_hub_16k | 16000 | 1917 | 1142 | 1.7 | 91f6febaaa6760ce |
| fancap_union_hub_32k | 32000 | 8868 | 2417 | 3.7 | a151b957020ba5da |
| fancap_union_hub_64k | 64000 | 66716 | 11223 | 5.9 | 67eda1dfa447385d |

The growth is still about 5x per doubling above 32k triangles (the polygons are still tested against every point by a cheap box test): 64k is
under the 20 s rule, 128k would not be. A test that is sublinear per ear needs a spatial index over the polygon or the reflex-point test,
which is not identical to the plain test for convex points on the diagonal (a spike touching it from outside); see #2257.

## Whole-mesh search of the rounding and of the metrics (`rounding`, #4018)

`rounding runs=5 only=none`: `MeshRoundingRepair` without a repair (`MaxPasses = 0`) and `MeshRepairMetrics.SelfIntersections` on the same mesh, with the
number of crossing pairs of both; `file=<mesh>` takes a mesh from a file. The numbers before and after both use one search are in
`docs/internal/design/SELF_JOIN_STARS.md`, section 11.
