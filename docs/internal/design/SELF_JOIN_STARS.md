# Self-intersection join of vertex stars (#2230)

`MeshRepairMetrics.SelfIntersections` and its relatives (`HasSelfIntersections`, `SelfIntersectionsAtMost`, `HasNewSelfIntersections`, and so `MeshRobustRepair.NotCleanReason` and the final check of `SolidBooleanPipeline`) find the intersecting triangle pairs of a mesh with a box-tree self-join and the exact pair test. A **vertex of high degree** made that join quadratic. This note is the design of the fix of the vertex-sharing pairs; long thin triangles tilted against the axes are section 9.

## 1. The problem

All triangles of a vertex star contain the vertex, so their boxes overlap pairwise, in any tree, with any bounding volume that contains them: a join that reports all overlapping pairs enumerates the d (d - 1) / 2 pairs of each star of degree d. A fan cap of a cylinder with 32 000 slices has two stars of that degree: 80 % of the 1.28 billion candidate pairs of the 128k-triangle cylinder share a vertex, and the exact test on them took about 80 % of the 59.1 s of `HasSelfIntersections`.

## 2. Measured (rotated fan-capped cylinder, 4 cores, Release)

| triangles | before | after | candidate pairs before | work after |
|---|---|---|---|---|
| 32k | 3.4 s | 0.60 s | 80 M | 16 M |
| 64k | 13.8 s | 2.4 s | 321 M | 65 M |
| 128k | 59.1 s | 9.5 to 10.3 s (`NotCleanReason` 9.3 s) | 1284 M | 260 M |
| fan disk, 8000 triangles | 962 ms | 9 ms | 32 M | 8000 |

The rows of the benchmark (`benchmarks/SelfIntersectionBenchmark`, `metric`, [README](../../../benchmarks/SelfIntersectionBenchmark/README.md)) are within noise of these. What is left is the pairs of the cap triangles with the wall triangles (boxes of long thin triangles that overlap: section 8), 20 % of the pairs of the cylinder.

## 3. The join with hubs

A **hub** is a raw vertex id with at least `HubDegree` (64) non-degenerate triangles. Every non-degenerate triangle goes to its smallest hub (or to none). Every pair of triangles is decided exactly once, by the test that decides it everywhere else:

- both without a hub: the existing `SelfPairs` join over the tree of those triangles;
- one without a hub, one with: a `Query` of the second's box into the tree of the first;
- both with a hub and sharing a hub vertex: the star of the smallest hub they share (section 4);
- both with a hub and sharing none: the `Query` of the smaller group's boxes into the tree of the other (only groups whose boxes touch: found by a self-join of the group boxes in a `TriangleBoxTree`, not by testing all pairs of groups, which would be nh^2 / 2 box tests where every vertex is a hub, as in a grid).

A hub group is never joined with itself. Hubs are raw `DMesh3` vertex ids, as `IntersectsBeyondShared` compares ids: two triangles that meet at distinct vertices with the same position share no id, so they are never left to a star.

## 4. The star test

For a hub v with link vertices a_i, b_i of its triangles (v, a_i, b_i), two triangles that meet beyond v have a ray from v in common, so the azimuth ranges of their wedges overlap. `MeshStarIntersections.Candidates` computes the azimuth interval of each wedge around the area-weighted axis of the star, sorts the intervals and sweeps them: the pairs of overlapping intervals are the candidates, O(d log d) plus their number (about 2 d for a clean star: each triangle with its two neighbours). Every candidate gets the exact pair test the join uses everywhere (`Remesher.pair_intersects`, or the `pairOf` of `HasNewSelfIntersections`), so there is no false positive, and the result is the plain join's result provided there is **no false negative**.

## 5. Why there is no false negative

- **Projection.** e1 and e2 are fixed double vectors, used as the exact real vectors they are; P(q) = (q . e1, q . e2) is linear. A wedge maps to the planar cone spanned by P(a) and P(b), the sector between them (angle below pi) if they are not antiparallel and not zero. A direction in two wedges lies in both sectors, so its azimuth is in both ranges.
- **Wide triangles.** If P(a) or P(b) is zero, or the two are antiparallel or nearly (the wedge may contain the axis, where the azimuth is undefined), or the direction of a link vertex is not determined (below), the triangle is **wide** and is paired with every other triangle of the star. More than 64 wide triangles, or more candidates than 64 per triangle: the star is **tested as all pairs**, as before the change.
- **Error of an azimuth.** q = fl(p - v) has a relative error of at most u = 2^-53 per component. x = fl(q . e1) is a sum of three products: |x - x_true| <= gamma_4 Sx with gamma_4 = 4 u / (1 - 4 u) and Sx = sum |q_k e1_k| (the four roundings: q, the products, the sums), and the same for y. Let E = 1.001 gamma_4 (Sx + Sy), at least the 2-norm of the error of (x, y).
- **From the error to an angle.** With r = E / hypot(x, y) at most 1/4, the angle between the computed and the true direction is at most arcsin(r) (the tangent from the origin to the disk of radius E around the computed vector), below 1.5 r. `atan2` adds at most 4e-15 rad (about 4 ulp at pi; libm are below 2 ulp). So the true azimuth of p is within delta_p = 1.5 E / hypot(x, y) + 4e-15 of the computed one. A link vertex with r above 1/4, with hypot 0, with a component that is not finite or outside [1e-100, 1e100], or with delta_p above 0.1 makes the triangle wide.
- **The interval.** The wedge's true azimuth range is the arc of length below pi between the true azimuths of its two link vertices. The computed arc, widened at both ends by delta = the larger delta_p of its two link vertices, contains it; where its length is within 2 delta + 1e-12 of pi, the shorter arc is not determined: wide. The interval's ends are the computed azimuths of the two link vertices, widened by delta and, for the end that lies across the cut, shifted by 2 pi (two or three roundings of a value up to 2 pi + 0.1, about 1.8e-15 in the worst case); with a 2 ulp `atan2` that is about 2.7e-15, inside the `AtanError` slack of 4e-15 that is part of every delta_p. An interval that crosses the cut at +-pi is entered twice, shifted by 2 pi.
- **Overlap.** Two intervals that overlap cyclically overlap as entered, in at least one of the shifted copies; the sweep reports every such pair (the keys are sorted and made unique).

The constants (u, gamma_4, 1.001, 1.5, 4e-15, 1/4, 0.1, 1e-12, 64) are in the code with the same names; `Bound_FollowsTheDerivation` pins the bound to this derivation, the margin tests put wedges just inside and just outside it.

## 6. Determinism

The work items are in a fixed order (the tasks of the join of the triangles without a hub, then the cross queries by group and chunk, then the candidates of the stars by hub id), each into a list of its own, concatenated in that order; the pairs are sorted at the end as before. Whether the pair set has a member does not depend on threads. With `maxPairs` below int.MaxValue (`HasSelfIntersections`) only *which* pair is kept first depends on the threads, as before.

## 7. Tests

`MeshRepairMetricsStarTests`: the set of pairs equal to an all-pairs reference on random soups (shared and unwelded coincident vertices, duplicated and degenerate triangles) in every frame of `Similarity.All()`, on defective and rotated fans, cones, bowties, a UTM-like offset and an unwelded copy of the hub, for `HubDegree` 2, 3, 4, 6, 64 and off; the size series of the work on a fan (2 per doubling, 4 before); the order of the emission, parallel against serial; the exact frames; the prefilter by its margins, the cut at +-pi, wide triangles, the collinear rays, a random star property, and a star that falls back to all pairs.

## 8. Not in this step

- **Long thin triangles in general** (done for one common direction: section 9). A cylinder with the caps in a zigzag (every vertex of degree at most 6) is as quadratic: 0.2 % of its 93 M box pairs share a vertex. Splitting each triangle in 16 slabs cuts the exact tests 16 times and keeps the traversal quadratic. A tighter volume or a second-level filter is the open question of #2230.
- **The arrangement's join** (`ExactMeshArrangement.self_pairs`, `touch_only`) and the rounding's per-triangle `Query` (`MeshRoundingRepair`) enumerate the same pairs. Both have the grouping since (`self_pairs_hubs`, `intersecting_pairs_all_hubs`), and the aligned boxes of section 9; section 11 says when the rounding uses the join of the metrics itself.
- **An exact sweep** (Shamos and Hoey 1976, with exact predicates of degree 3 or 4 on the sphere around the hub) would certify a clean star without the double prefilter; it is only worth it if the prefilter's candidate count becomes the cost.

## 9. Boxes aligned to the mesh (step 2)

With the stars gone, a fan-capped cylinder that is tilted against the axes is still quadratic: the box of a long thin triangle on the world axes is fat, so cap overlaps cap and wall. The tests missed it because their "37 degrees" was passed in radians, a tilt of 0.65 degrees. `ExactMeshAlignedBoxes` gives the joins boxes on the axes of the solid instead, in the arrangement, the metrics and the rounding.

- **Same pairs.** The frame is three fixed double vectors. The map to its coordinates is linear, so a common point of two triangles stays common, and boxes that contain the exact image of the corners overlap. The candidates are a superset of the meeting pairs, and the exact pair test decides them as before. The frame need not be orthonormal, and how it is chosen affects speed only.
- **Margin.** The coordinate and the magnitude s are those of `TriangleSeparatingAxes` (error at most 8 u s + Tiny). The box adds twice that, 16 u s + 2 Tiny, which also covers the rounding of its ends. A value that is not finite gives no boxes: the world boxes are used.
- **Choice.** From 1024 triangles up. The cost of the join is estimated by counting the overlapping boxes in a sample of 512 triangles, without the pairs that share a corner. World boxes with fewer than about 16 such pairs per triangle stay. The third axis is the direction with the most triangle area, the first that of the long edges of the triangles facing it. The frame is used if it saves a quarter of the sampled pairs. (The area of the boxes is no measure: in a flat disc the box of a cap triangle stays large in every frame, and is flat only in that of the disc.)
- **Not used** with the partition of outliers (`OutlierBoxPartition`), whose trees and axes are those of the world boxes, nor in the rounding's searches for some triangles only (`intersecting_pairs_local`, `intersecting_pairs_of_changed`). These ask the tree of world boxes, which is fast for few triangles; where every fifth triangle of a tilted pipe of 160k triangles changed, the search takes 12 s against 0.25 s for all of them.

Measured (128k triangles, tilted by 37 degrees, 4 cores; results bit-identical):

| case | before | after |
|---|---|---|
| `ExactMeshBoolean`, tall fan-capped cylinder minus a box | 19.3 s | 1.6 s |
| `NotCleanReason` of that cylinder | 15.4 s | 0.42 s |
| `SolidBooleanPipeline`, the same boolean | 23.7 s | 7.4 s |
| self-intersection pairs, flat cylinder (`SelfIntersectionBenchmark`) | 9.2 s, 260 M box pairs | 0.08 s, 0.6 M |

Spheres of 84k to 1.6M triangles take the same time as before. What is left of the pipeline is another quadratic step, `DMesh3.CompactCopy`, whose edge search scans the list of the hub.

Limits: one frame fits one direction. The union of two cylinders with different tilts is as slow as before (64k triangles: 24 s, half of it rounding). Where the outlier partition is active it decides, so the zigzag cylinder of the benchmark, whose partition activates, does not gain (3 s), while a tall one takes 0.03 s. Tests: `AlignedBoxesTests`, `TiltedFanSelfJoinTests`.

## 10. A fan over a face with straight sides (#4050)

A cut face with many corners on straight sides is filled with one fan. A triangle of it runs diagonally across the face, so no frame makes its box flat: the box meets all walls up to the triangle's far end, and the queries of the fan's group were quadratic (32 k triangles, cut across: 48 M box pairs per check).

- **Queries of a group.** A triangle that is thin and slanted in the frame of the boxes (`OutlierBoxPartition.IsSlantedThin`) asks with its own four axes (`TriangleBoxTree.QueryAgainstAxes`), built in that frame (`ExactMeshAlignedBoxes.ThinAxes`): each corner is a box that holds its exact image, and each interval is that of the three boxes with the margin of `TriangleSeparatingAxes`. A node or box is left out only if an axis separates it from the triangle, so the candidates stay a superset of the meeting pairs. A run of queries starts with the boxes alone and takes the axes only once it has found more than 8 boxes per triangle done and the fan has at least 128 triangles (`ExactMeshAlignedBoxes.Query`): on the round caps of a cylinder with 16,000 slices, where the boxes find few, the axes made the check slower (25 ms to 38 ms). Used in `MeshRepairMetrics.hub_join`, `ExactMeshArrangement.self_pairs_hubs` and `MeshRoundingRepair.intersecting_pairs_all_hubs`.
- **A face taken as a whole** (`find_intersections_linear`). There the walls ask which triangles of the face they meet, and a small wall box lies in the boxes of all fan triangles that run past it. Once these queries have found 32 boxes per triangle of the face, the other walls are put off, and the face's triangles ask a tree of them (`needed_leaves_put_off`). Only for walls of the same mesh: there the test is exact (`touch_only`), so the answer does not depend on the candidates. Between two meshes the test is `separated`, which may be false for two triangles that do not meet.

Measured (a bar with k corners per long side, turned by 30 degrees, 4 cores; results bit-identical):

| k | `SolidPlaneCut` across the bar | `ExactMeshBoolean`, the cut bar minus a box | `MeshRoundingRepair` of the cut bar |
|---|---|---|---|
| 1,000 | 1.5 s to 0.6 s | 1.7 s to 0.5 s | |
| 2,000 | 3.6 s to 0.7 s | 5.4 s to 0.8 s | |
| 4,000 | 12.7 s to 1.3 s | 21 s to 1.3 s | 1.2 s to 0.2 s |

Limits: thin fins in two directions (250 fins, 98,500 triangles) still take 1.1 s per check instead of 1.8 s, as one frame fits one direction. A long thin face split into many fans (100 triangles each) stays quadratic, as before: 0.2 s per check with 2,000 corners per side, 0.7 s with 4,000. Tests: `StraightRimFanTests`, `StraightRimFanSamePairsTests`.

## 11. One search for the metrics and the rounding (#4018)

`MeshRoundingRepair` looks for the crossing pairs of the whole mesh in two situations.

- **The caller knows exact triangles** (`ExactVertexF`, as after a boolean): only the triangles that moved ask, against all others. That search stays its own.
- **Nothing is known** (Minkowski sums, sweeps, mitered offsets, convex pieces, partition walls): this is the join of `MeshRepairMetrics` with another pair test. It now calls `self_intersection_pairs` with its own test, which knows corners at one position (`SharedPositionsTouch`). So it also gets the join for close layers, which only the metrics had.

The separating axes, which the rounding computed for all triangles and tested before each pair, are now computed only for a triangle that was asked about more than 32 others (`axes_if_often_asked`). Balls, terrains and pipes stay below that or lose no time, and there the filter of the pair test alone is cheaper. A flat ring of thin triangles needs the axes: many boxes meet in one plane and no two triangles do. Without them a ring of 48,000 triangles took 567 ms instead of 194 ms.

**Work side by side.** The work items of the join are in the order of the tree, so where two bundles of long triangles cross, the costly items are neighbours. `ForRange` gives a thread up to an eighth of all items at once, and one thread got nearly all of the work (2.4 s of time for 2.6 s of processor time on 4 cores). `gParallel.ForRangeLargestFirst` hands them out one at a time. This also helps the metrics (`HasSelfIntersections`, `SelfIntersections`).

Measured (4 cores, least of 2 times 4 runs, both versions in turn, `SelfIntersectionBenchmark -- rounding`; the same pairs in all cases):

| Mesh | Triangles | `MeshRoundingRepair` | `MeshRepairMetrics.SelfIntersections` |
|---|---:|---|---|
| ball | 303,372 | 229 to 160 ms | 95 to 88 ms |
| two crossing balls | 149,784 | 128 to 95 ms | 65 to 64 ms |
| turned pipe | 40,000 | 67 to 52 ms | 49 to 39 ms |
| turned pipe beside a ball | 30,252 | 1,136 to 51 ms | 38 to 39 ms |
| two crossing turned pipes | 48,000 | 773 to 644 ms | 1,764 to 583 ms |
| 24 close layers | 152,352 | 314 to 218 ms | 147 to 161 ms |
| 24 close layers, one turned | 103,968 | 264 to 224 ms | 185 to 172 ms |
| washer | 4,096 | 7 to 10 ms | 6 to 6 ms |
| large washer | 48,000 | 201 to 262 ms | 341 to 303 ms |
| large washer, turned | 48,000 | 189 to 186 ms | 183 to 184 ms |
| open flat disk of four rings | 48,000 | 195 to 315 ms | 391 to 356 ms |
| the same disk, turned | 48,000 | 184 to 224 ms | 229 to 219 ms |

The pipe beside a ball shows why one search is better than two: the metrics had learned this case (#2230) and the rounding had not. With a longer pipe of 32,000 triangles the rounding took 46 s, now 0.14 s.

Limit: flat rings of thin triangles, small or large, take the rounding up to 1.6 times as long as before (up to 1.4 times the work on one processor); large turned ones hardly more. The rest is the join itself (large washer: 163 ms with a pair test that does nothing), which was always this slow in the metrics: it leaves 13.6 million pairs there and 3.9 million on the turned ring.

Ten web models of 24,000 to 250,000 triangles with 3 to 1.15 million pairs: 3,640 to 3,230 ms for all full searches of the rounding, the same pairs.

Tests: `RoundingSharedPairSearchTests` (the pairs of the plain search in every frame of `Similarity.All()`, on every path and on flat rings), `GParallelLargestFirstTests`.
