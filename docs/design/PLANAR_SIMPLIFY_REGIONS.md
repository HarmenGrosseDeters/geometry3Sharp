# Planar simplify per region instead of per point (lever S2, design note)

Status: design note, no code (owner 2026-12-07: "GO for a design note"). Lever S2 of
[BOOLEAN_PHASE_BOUNDS.md](../perf/BOOLEAN_PHASE_BOUNDS.md) section 3. The owner asked that the note show S2 is no worse
than master on:

- the minimum angle and the triangle count per flat region;
- the clean criteria;
- determinism and 2^k invariance;

and that it state how exactness is kept, the measured bound on the fan cap and on p0084, and the pinned hashes that
would change.

**Short answer.** Two variants were probed.

- **V1, the region-wide constrained Delaunay triangulation,** is provably no worse in triangle count and in the
  projected minimum angle, and measured better on every operation of the reference set. But its cost grows with the
  region, not with the removals, it re-pins output tests, and one chain test in a rotated UTM frame is no longer clean
  with it.
- **V2, the cavity of the removed points triangulated once, then master's local flip pass,** gave master's triangle
  counts and sliver counts on 27 of 27 reference operations and changed none of the pinned outputs. It keeps the
  rotated UTM chain clean. It is not bit-identical: the volume bits differ on 13 of 27 operations.

The recommendation is V2 (section 8).

## 1. What master does

`ExactPlanarSimplify` (inside the assembly of `ExactMeshBoolean`) removes the new points of a boolean result that the
shape does not need: points inside a flat region, or on a straight edge between two flat regions. Per point, in the
order `ComparePoints`:

1. The point's triangles form one closed fan (its star). The point goes; the star's boundary is a star-shaped polygon.
2. The polygon is triangulated by ear clipping (`ear_clip`; from 256 points `ear_clip_indexed`, the doubly linked
   list and loose quadtree of #2298).

After all removals, one Lawson pass (`delaunay`) is seeded with the edges of the new triangles. An edge is flipped
when:

- both of its triangles are in the same group (plane and orientation);
- the exact incircle test in the plane's coordinate projection is strictly positive;
- the quad is strictly convex.

Flipped quads queue their four outer edges, so the pass can leave the stars.

**Two properties hold already.** The set of removable points does not depend on the order of removal (class comment of
`ExactPlanarSimplify`). The result is a triangulation of the same flat regions with the same vertex set.

**Cost.** Every removal pays one ear clip of its link polygon. On a fan the link polygons sum to far more than the
region: the 64k-triangle fan cap costs 3.45M ears, 2.4 s after #2298 (BOOLEAN_PHASE_BOUNDS 3.2). On the reference
set simplify is 8.3 s, of which p0084's three operations take most.

## 2. The two variants

| | V1: region CDT | V2: cavity at once |
|---|---|---|
| what is retriangulated | every flat region (plane group) that had a removal, whole | the cavity: the union of the stars of the removable points, per edge-connected component |
| how | the constrained Delaunay triangulation of the region's remaining vertices, the region boundary as constraints | one triangulation of the cavity polygon (with its kept interior points), then master's local Lawson pass |
| output vs master | the CDT, unique up to cocircular ties | another start for the same local pass: measured equal counts and slivers on 27 of 27, bitwise different on 13 (likely cocircular ties) |
| cost | O(r log r) per touched region of r triangles (a sweep), plus nothing for the removals | O(c log c) per cavity of c triangles, plus master's local pass |

**Triangulating at once.** A sweep-line CDT (Domiter & Žalik 2008) or a divide-and-conquer CDT (Chew 1989) triangulates
a polygon with holes and interior points in O(n log n). Ear clipping the merged cavity polygon once is the simpler
alternative: O(n^2) in the worst case, but on one polygon, not one per removed point.

**Prior art in the repository.** The vendored Clipper2 2.0 carries a beta `Clipper.Triangulation.cs`: a sweep CDT whose
flip stack is seeded with every non-constraint edge, which is V1's global pass. It is not used:

- its incircle test is evaluated in `double` on int64 differences, so it is not exact;
- it does not flip at a tie, so with cocircular points its result depends on the processing order;
- it is Boost-1.0 licensed, which CLAUDE.md does not list for the core library.

An implementation would follow the papers. Clipper2 counts as prior art only.

## 3. Exactness

Neither variant creates a point. Every vertex of the result is an existing exact point of the arrangement, and every
constraint is an existing edge between two of them:

- the region boundary;
- the line where two flat regions meet, after its collinear points are removed.

The predicates are the two master uses, in the same projection:

- the exact orientation (`orient`);
- the exact incircle (`ExactMeshArrangement.InCircle`), both in the plane's coordinate projection of the group's input
  triangle.

So the surface covers the same set, stays closed, and keeps its exact volume, as master's does.

## 4. Quality: triangle count and minimum angle

**Triangle count.** Every triangulation of a polygonal domain with h holes, n_b boundary vertices and n_i interior
vertices, all used, has n_b + 2 n_i + 2 h - 2 triangles (Euler's formula). Both variants keep master's vertex set
(the removable set is order independent) and its domain. So the count per flat region is the same as master's,
exactly. Measured: equal on 27 of 27 reference operations (section 5).

**Minimum angle.** Among all triangulations of a planar straight-line graph, the constrained Delaunay triangulation
maximizes the sorted vector of angles lexicographically (Lawson 1977; Lee & Lin 1986). So V1's minimum angle per region
is at least master's, with two limits:

- **The theorem holds in the projected metric**, the coordinate projection the predicates use, not in 3D. A projection
  distorts angles by up to the factor of the plane's tilt to the axis.
- **V2 has no such theorem.** Master's local pass may leave the cavity, so master's result is no triangulation of the
  cavity alone.

The 3D angles are measured, below.

## 5. Measured

**Hosted runs, the reference set (9 Thingi pairs, 27 operations).**

- **Runs:** b2-s2-on 47758240642 (probe 0886e2f7) against b2-s2-off 47758254081 (probe 269251f8, master 5f0866cb plus
  counters).
- **The ON side** runs V1 as a global Lawson pass over every flat region after master's own pass. That is a superset of
  V1 (it also re-flips regions without a removal), and it runs serially: the probe turns the parallel path off.
- **Counts:** output triangles under 1, 5 and 10 degrees, in 3D, on the result.

| op | triangles (both) | global flips | under 1° off / on | under 5° off / on | under 10° off / on |
|---|---:|---:|---:|---:|---:|
| p0084 union | 952,316 | 346,295 | 14,437 / 11,937 | 25,595 / 23,790 | 28,123 / 26,367 |
| p0084 difference | 731,234 | 345,164 | 14,035 / 11,535 | 23,829 / 22,034 | 24,998 / 23,276 |
| p0988 union | 42,294 | 53,580 | 25,152 / 24,045 | 40,327 / 40,314 | 41,235 / 41,226 |
| p0988 difference | 40,486 | 53,361 | 24,469 / 23,360 | 39,453 / 39,439 | 40,085 / 40,076 |
| p0096 union | 332,978 | 11,337 | 666 / 648 | 7,111 / 7,042 | 35,134 / 35,055 |
| p0010 union | 560,560 | 2,382 | 729 / 703 | 28,422 / 28,378 | 102,875 / 102,805 |

The other 21 operations move by fewer triangles in the same direction or not at all.

**What the runs show:**

- **Quality:** no operation has more slivers with the global pass, on any of the three thresholds.
- **Triangle counts:** equal on 27 of 27.
- **Volume bits:** differ on 22, because the reported volume is a floating-point sum over other triangles.
- **Clean criteria:** 27 of 27 ok and rounding-clean in both runs (`clean_reason`, self-intersections, degenerate and
  manifold fields all empty).
- **Minimum angle:** the counter (in millidegrees) is 0 on most operations in both runs, so it does not separate them.

**V1 as such (the pass only over the plane groups that had a removal).** Run b2-s2-on 47759565600 (probe 456c4ee4),
against the same OFF run.

- **Clean and counts:** 27 of 27 ok and rounding-clean; triangle counts equal on 27 of 27.
- **Volume bits:** equal on 8 of 27. On those 8 the pass flips 0 to 2 edges; there master's local pass already ends in
  the CDT.
- **Quality:** the same gains where it matters: p0084 union under 1° 14,437 → 11,937, under 10° 28,123 → 26,411 (343,929
  flips); p0988 union under 1° 25,152 → 24,686. No operation has more slivers on any threshold.
- **Simplify time:** 8.4 → 24.7 s. On p0051 and p0191 the pass flips 0 or 1 edges and simplify still goes from 4-45 ms
  to 0.6-3.9 s. That is the probe's serial path and its full scan, not flips: the probe's time says nothing about a V1
  built at once.

**Cost of the global pass (upper bound, not V1's cost).**

- **Simplify, in total:** 8.4 s → 24.4 s. p0084 union: 2.1 → 5.0 s with 346k global flips.
- **Why it is only an upper bound:** this is serial, after master's pass, over every region. A V1 built at once would
  replace master's ear clips rather than add to them.
- **The algorithmic bound** of a region-at-once triangulation on the 64k fan cap is about 50 ms against master's
  2.4 s (BOOLEAN_PHASE_BOUNDS 3.1).

**The tests, with the global pass on.** Local, linux, net10.0. The probe was narrowed to the plane groups that had a
removal (456c4ee4), and the classes that pin simplify outputs were run:
`ExactMeshBooleanTestsLever4`, `ExactPlanarSimplify*`, `ScenarioS2BooleanChainTests`,
`ExactBooleanPropertyFindings`, `ExactBooleanRadialOrderTests` and `ReferencePartsTests`.

- **Pinned hashes that change:** `ExactBooleanRadialOrderTests.BooleanResults_AroundNonManifoldEdges_AreFrozen` only.
  The Lever4 `CrossSteps` pins and both fan-cap pins (`ExactPlanarSimplifyFanCapPinTests`, n = 1600 and 4000) are
  unchanged: on those inputs master's local pass already ends in the CDT.
- **With the broad probe (every region),** 21 tests fail: the 6 parallel-path artifacts below, the 2 chain failures
  below, `LongHoleGrid_StaysClean_AndStepTimeDoesNotGrow` (load: it fails in that parallel run with the pass on and
  off, and passes alone with either), and 12 output pins:
  - the seven Lever4 `CrossSteps` pins and the two fan-cap pins;
  - the radial-order frozen hashes;
  - `ExactBooleanPropertyFindings.SafeRounding_ContractsTheSmallPieces_WithinItsDisplacementBound`;
  - `ReferencePartsTests.Screw_AtRatio5e6_PinnedFailure_TheBooleanDropsTheScrew_AndReportsIt`.

  Those 12 are the upper bound of what V1 would re-pin.
- **Probe artifacts, not S2:** the `ExactPlanarSimplifyTests` that assert the parallel path fail because the probe turns
  that path off.
- **A clean-criteria failure.** `ScenarioS2BooleanChainTests`, Exact and Pipeline chain, rotated UTM-millimetre frame,
  step `boss3`: rounding leaves 4 intersections, at about (632117, 5712043, 114). Master is clean there. The two chains
  diverge from `boss0` on (5,390 against 5,410 triangles), and the pass flips only 0 to 6 edges per step. So this is
  another valid triangulation that meets a fragile rounding case, not a systematic loss. It is still a counterexample
  to "no worse on the clean criteria".

**V2 (the cavity's CDT, then master's local pass).** Run b2-s2-cavity 47760513273 (probe cff5d87d), against the same OFF
run. The probe runs master's ear clips, then flips only between two new triangles (so the cavity ends as its CDT,
whatever the ear clips gave), then master's local pass.

- **Clean:** 27 of 27 ok and rounding-clean.
- **Triangle counts and slivers:** equal to master's on 27 of 27, on all three thresholds (under 1°, 5° and 10°), to
  the triangle.
- **Volume bits:** equal on 14 of 27, different on 13. So the triangulations differ there, with the same counts and the
  same sliver counts. The likely cause is cocircular ties: four points on a circle (eg the corners of a rectangle) give
  incircle 0, neither pass flips at 0, and the start decides the diagonal. The run records no mesh hash, so the cause is
  not confirmed per operation.
- **The tests, local:** with V2, none of the 528 tests of the classes above changes a pinned hash or expectation. Only
  the 6 parallel-path tests fail, because the probe turns that path off.
- **The rotated UTM-millimetre chain** (`ScenarioS2BooleanChainTests`, Exact chain): clean through every `boss` and
  `bossHole` step. At each step the triangle count and the sliver counts equal master's (`boss3`: 6,868 triangles, 0
  remaining intersections).
- **Simplify time:** 8.4 → 6.0 s in total, p0084 union 2.1 → 1.4 s. The probe adds work to master's (it still ear clips
  every point), so this is not a measured speed-up of V2. It is runner noise or the cost of master's parallel path,
  which the probe skips, and needs a same-job comparison before any claim.

## 6. Determinism and 2^k invariance

- **Exact predicates:** both variants decide everything by exact orientation and incircle signs of existing points. A
  scale by 2^k maps the exact points to exact points and keeps every sign, and the projection axis (the largest
  component of the plane's normal) is the same. So the 2^k frames give the same triangulation, bit for bit after mapping back, as master's
  does.
- **V1 is canonical up to ties.** The CDT is unique where no four points of a region are cocircular. With a tie,
  master's rule (no flip at incircle 0) keeps whatever the start gives. The start is deterministic, so V1 is
  deterministic, but not order free: a canonical tie rule (eg a symbolic perturbation by point id order) would be
  needed for a result independent of the start.
- **V2 is as deterministic as master:** the cavities are order independent, and the triangulation and the local pass
  run in a fixed order.
- **Parallel = serial:** regions (V1) and cavities (V2) are independent pieces. Done per piece and written in piece
  order, the parallel result equals the serial one by construction, without master's cross-component conflict
  fallback.
- **Tests a PR would need:** a determinism test (serial orders 0, -1 and 7 against parallel), reuse, and
  `Similarity.All` invariance.

## 7. Cost model per variant

| | per boolean | grows with | fan cap 64k (bound) | LongHoleGrid chain |
|---|---|---|---|---|
| master | one ear clip per removed point, plus the local pass | the sum of the link sizes | 2.4 s measured | passes the test's step-time check |
| V1 | one CDT per touched region | the region, also where one point is removed | about 50 ms | O(plate) per step in theory; the narrowed probe still passed the step-time check alone, so not a measured regression |
| V2 | one triangulation per cavity, plus the local pass | the cavity | about 50 ms (the cavity is the cap) | O(cavity) per step, like master |

## 8. Recommendation

**V1 should not be built.** It is the best on quality, and provably so in projection, but:

- its cost grows with the region, so a chain that removes one point per step from a large plate pays the whole plate
  every step (in theory; not yet a measured regression, section 7);
- it re-pins 1 to 12 output tests (1 if it touches only regions with a removal, 12 if it re-flips every region);
- it has a clean-criteria counterexample.

**V2 is the lever.** Built as an implementation, not a probe:

1. the cavities from the removable set (order independent);
2. one triangulation per cavity, as its CDT: a sweep (Domiter & Žalik 2008) or ear clip of the merged polygon followed
   by Lawson flips confined to the cavity;
3. master's local pass, seeded as today.

**What a theorem covers, and what only the measurement covers.**

- **Covered by theorem:** the triangle count per flat region (Euler, section 4); exactness (no new points, exact
  predicates, section 3); determinism and the 2^k invariance (section 6). Within the cavity, before the local pass, the
  max-min angle property of the CDT against any triangulation of the cavity, in projection.
- **Covered only by measurement:** that the result after the local pass has master's sliver counts (27 of 27 reference
  operations, the rotated chain) and master's pinned outputs (528 tests). There is no theorem that V2's result equals
  master's, and on 13 of 27 operations it does not, bitwise.
- **Unknown:** whether the 13 differences are all cocircular ties. A PR must find out (below).

**What a V2 PR needs** (coordinator 2026-12-07):

- the pinned hashes of the procedural cases (the fan caps, the Lever4 steps, the radial-order and chain cases),
  unchanged where V2 equals master, and re-pinned with a listed reason where not;
- a differential test against the ear-clip path on random flat regions: the same vertex set, triangle count and
  covered area, the min angle no worse than master's minus the tie cases, and every difference explained by an
  incircle-zero quad;
- the determinism (parallel against serial orders), reuse and `Similarity.All` tests of CLAUDE.md;
- before and after numbers of simplify in one job (the same-job A/B mode), on the fan cap and the reference set.

**Owner decision after the PR's data.** V2 is another triangulation wherever ties are broken differently. If every
difference is a tie, the shape quality is the same and the lever is a speed lever with a documented tie change; if
not, the note is reopened.

## Sources

- C. L. Lawson, *Software for C^1 surface interpolation*, in J. R. Rice (ed.), Mathematical Software III, Academic
  Press 1977 (the edge-flip algorithm and the max-min angle property).
- D. T. Lee, A. K. Lin, *Generalized Delaunay triangulation for planar graphs*, Discrete & Computational Geometry 1,
  1986 (the constrained Delaunay triangulation and its optimality).
- L. P. Chew, *Constrained Delaunay triangulations*, Algorithmica 4, 1989 (O(n log n) divide and conquer).
- V. Domiter, B. Žalik, *Sweep-line algorithm for constrained Delaunay triangulation*, International Journal of
  Geographical Information Science 22(4), 2008.
- A. Johnson, Clipper2 2.0, `Clipper.Triangulation.cs` (Boost-1.0, beta, vendored in `addons/geometry3Sharp.Clipper2`
  but unused): prior art only, no code taken.
