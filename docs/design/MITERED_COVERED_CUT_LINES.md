# Mitered offset: leaving out the covered parts of the cut lines

Status: design, cross-checked by a separate Opus session on 2026-12-21 (sound with changes, all worked in below), not built. Tracking issue [#2363](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/2363) (memory and time class), [#1806](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/1806).
Companion of [MITERED_OFFSET_ALGORITHM.md](MITERED_OFFSET_ALGORITHM.md).

## 1. Problem

`MeshMiteredOffset` puts one convex polyhedron per face, edge and vertex into one exact arrangement. Where features are closer together than the distance `d` (thin parts `Inward`, bores and gaps `Outward`),
`k` polyhedra overlap in one place, every face is cut by about `k` others, and the arrangement has about `k^3` pieces. Almost all of them are inside other polyhedra and are thrown away by the classification.

Wave A (500 real cases, runs 50638980770 and 50638977920): 65 cases stop with out of memory at 5 GiB or a timeout, 48 are refused. The predicted pieces of known cases at `Outward` 0.05 of the diagonal are 51 to 95 million.

## 2. Idea

Every host triangle `T` is cut by the lines `T ∩ T'`. Only the parts of these lines that can be on the result's boundary are needed. A part that lies strictly inside another offset polyhedron, or strictly inside the input solid (`Outward`)
or strictly outside it (`Inward`), cannot be, so it is left out **before** the crossings of the lines are computed. The polyhedra themselves do not change: the cancellation of shared walls and every coordinate stay as they are.

## 3. Definitions

- `P_1..P_n`: the offset polyhedra as built (closed, oriented triangle meshes with `double` vertices). `M`: the work mesh, closed, with winding number 0 or 1 everywhere (checked before, see 6).
- `w_j(x)`: the winding number of `P_j`; `w(x)`: the sum of all `w_j`. Precondition: `w_j >= 0` everywhere. It holds when every triangle of `P_j` is strictly positive as seen from one interior point: a ray that leads away from that point only leaves `P_j`. This is today's `nonPositivePolyhedron` check, which only `Outward` reads. The new path runs only when the flag is false, in all three modes, and never in the two-mesh fallbacks of `Outward`.
- `K_j`: the set of points strictly on the inner side of the plane of **every** non-degenerate triangle of `P_j`. An open convex set, possibly empty.
- `C`: `Outward` the union of all `K_j` and `{w_M >= 1}` off the surface of `M`; `Inward` the union of all `K_j` and `{w_M = 0}` off the surface of `M`; `DoubleSided` the union of all `K_j`. `C` is open. `N` is its complement (closed).
- `A`: the arrangement with all segments as constraints. Today's arrangement differs from it only in flat regions (`RegionClipping`): there an edge between coplanar neighbours is a ghost, not a constraint. No status changes across such an edge. Ghosts, and the segments of the linear coplanar path, are not clipped. `A'`: the arrangement in which every segment `s = T ∩ T'` (and every clipped edge of a coplanar triangle) is replaced by `s \ C`: closed intervals, and single points where two open intervals meet. The intervals become constraints, the single points and the ends of the intervals become points of the host.
- `C` may be replaced for each segment by any smaller open subset of it. Keeping more is always allowed, and every lemma holds.

## 4. Proof

**Lemma 1 (no convexity needed).** `x` in `K_j` implies `w_j(x) >= 1`. *Proof.* Every non-degenerate triangle of `P_j` is seen from `x` with a solid angle of the same sign, and `P_j` has at least one. The sum divided by `4 pi` is a positive integer. ∎
So rounding that makes a polygon of `P_j` slightly non-planar, or `P_j` slightly non-convex, only makes `K_j` smaller. It never makes the statement wrong.

**Lemma 2.** No point of `C` is on the boundary of the result. *Proof.* `C` is open and the membership of a point in the result is constant on it: for `K_j`, `w >= w_j >= 1` (Lemma 1 and the precondition), so it is inside the union (`Outward`, `DoubleSided`) or removed (`Inward`). For the part from `M` the same holds with `w_M`. ∎

**Lemma 3 (homogeneous faces).** Every open face `f` of `A'` in a host `T` is either completely on the boundary of the result or not at all. *Proof.* The pair of winding numbers above and below `T` changes only where another sheet meets `T`, that is on the segments and coplanar edges of `A`. Suppose the status changes inside `f`. The set of change points contains an arc of some `s = T ∩ T'` (the relative boundary of a finite union of polygons has no isolated parts), and each of its points is a limit of boundary points of the result, so by Lemma 2 it is in `N`. Then the arc is part of `s \ C`, a constraint of `A'`, and not inside `f`. ∎

**Lemma 4 (same vertices and edges in `N`).** A point of `N` that is a vertex of `A` in a host `T` is a vertex of `A'` in `T`. A vertex of `A'` in `T` is a vertex of `A` in `T`, or it has a neighbourhood that is not on the result's boundary.

*Proof, first part.* Such a vertex is an input corner, an end or a contact point of a segment, or the crossing of two segments of `T`. It lies in `N`, so each of these segments keeps it: inside an interval, as its end, or as a single point. In every case it is inserted into `T`.

*Proof, second part.* The only new vertices are ends `x` of intervals where the line continues in `C`. Let `A` have no vertex at `x` in `T`. Then every sheet that contains `x` contains the line near `x`: a sheet that meets `T` at `x` in any other way gives a contact point or a crossing there. So near `x` these sheets cut space into sectors around the line, and every sector reaches the line on both sides of `x`. On the side in `C` the points of the line have neighbourhoods that are off the result's boundary, so all sectors have the same membership in the result. The same sectors surround `x`, so `x` has such a neighbourhood too. ∎

This argument does not use where the cover's own triangle is. So it also holds when the triangle was cancelled against its opposite, when the cover is `M`, and when `K_j` is smaller than `P_j` because of rounding.

**Theorem.** The faces of `A'` that are on the result's boundary are the faces of `A` that are, with the same vertices, the same edges and the same constraints. *Proof.* Lemma 3 and Lemma 4: a face of the result lies in `N` (Lemma 2), and everything of `A` in `N` is in `A'`. ∎
The constrained Delaunay triangulation of a face depends only on its boundary and its points, up to the choice between equally good diagonals of points on one circle. So the result is the same solid with the same vertices before rounding. The diagonals of cocircular points can differ (seen on 4 of 268 real cases in December).

**Lemma 5 (patches).** Two pieces joined across an edge `g` that has exactly two pieces have the same status.

*Proof.* Inside one host `g` is no constraint, so both are in one face (Lemma 3). Otherwise `g` is part of an edge of two triangles of one mesh. If a point of the open edge `g` is in `C`, both pieces have points near it that are off the result, so both are off it (Lemma 3). Otherwise `g` is in `N`. A change of status across `g` then needs another sheet that contains an arc of `g` (a sheet that meets `g` in single points changes nothing at the other points). By Lemma 4 that sheet has the same vertices on `g` as the two triangles, so it has a piece at `g`, and `g` has more than two pieces. (A new vertex on `g` that only one of the sheets has is off the result with a neighbourhood, by the second part of Lemma 4.) ∎

So the per-patch classification of today, one exact winding number per patch, stays right.

**What is not allowed.** The cell graph (`classify_cell_graph`) reads winding numbers across *cells*. Its cells need every wall, and `A'` has left walls out. That was the defect of the December experiment (41154 `Outward` 0.05: a pocket at 0.085 `d` was kept). With covered lines left out, the cell graph is off and every patch gets its own winding number.

## 5. Signs that are needed, all exact

1. Ends of a segment against the plane of a triangle of `P_j`: the sign of an implicit point (corner, edge and plane, or three planes) against an input plane.
2. Order of two interval ends on one line: the exact order of the arrangement (`ComparePoints`) is strictly monotonic along every line, so it is used as it is.
3. The new points are points of three input planes or of an input edge and an input plane, the kinds that crossings and segment ends have today. A segment can also end where two edges cross in one plane (`SegmentsPointImplicit`), so the sign in 1 is needed for this kind too. No new kind of point, and no rounding.
4. `M`: the segment is cut at its proper crossings with `M`'s triangles; one exact winding number of `M` decides the first interval. If the segment runs in the surface of `M` or meets a corner or an edge of it, nothing is left out for `M` on that part. Keeping more is always allowed: every lemma holds for any open subset of `C` that is a union of such parts.

A tolerance is not allowed at these places. Faces that are coplanar only up to rounding (every flat face of a rotated part) lie in an order of about 1e-16, and only the exact order says which one is on top. With plain double precision a rotated plate with one bore keeps 657,543 of 1,061,614 pieces. With the exact order it keeps 17,420.

## 6. Where it is switched on, and what the code must keep

- **Switch.** The arrangement of today runs first and stops as soon as the running count of proper crossings passes `X`, or when the predicted pieces pass `B`. Then the second path runs. The final count does not depend on the thread order, so "more than `X`" is the same in every run and in every `2^k` frame.
  A limit on the predicted pieces alone is not enough: they are known only after all crossing points are made, and that already costs about 2.4 KB per piece (measured by the cross-check: 6.6 GB allocated for 2.7 million pieces). `X` and `B` lie above every case that finishes in 5 GiB today. Below them the output is bit-identical.
- **`MaxPieces` of the user** applies to the pieces that are built. If it is below `B`, the first path stops there and the second path runs with the same limit.
- **Input check.** `Inward` counts inside-out cells of `M` in its own boolean today. The second path checks `M` alone before, with all of today's outcomes: inside-out cells, undecided cells, and winding outside 0 and 1 (which leads to the self-overlap path).
- **Coplanar pairs.** Whether two coplanar triangles overlap is recorded from the clips **before** anything is left out (`AddCoplanar`, `regionClipped`). Otherwise a pair whose overlap has only its outline covered would lose its stack.
- **Covers are passed in uncancelled.** `CancelExactOppositeTriangles` removes shared walls, but `K_j` needs their planes. The polyhedra and `M` go in as cover-only triangles: they count for the integer grid and have plane keys, but take part in no pair, tree or winding number.
- **Cancelled walls.** The relative interior of a wall cancelled between `P_i` and `P_j` counts as covered where all other planes of both are strictly satisfied. The membership is constant there. Without this rule a long line keeps one point per wall.
- **Centroids.** A piece that is off the result can have its centroid on a left-out line. For a crossing sheet the winding number is still right for the side the ray takes. For coplanar sheets, a zero on an edge that is not a ghost proves that the piece is off the result, and it is dropped.
- **Off in the second path:** the cell graph and `coplanar_walk`. The test harness checks winding numbers of kept pieces only.

## 7. Cost

- Pairs of triangles: unchanged, about `k^2` per place (up to 46 million in the pilot). They are read one by one; the points of a segment are made only if something of it is left.
- Covers: for a segment, the polyhedra whose box meets the host, so up to `k^3` sign tests per place in the worst case. Memory does not grow with them. The last one that covered a whole segment is tried first.
- What is left: about the size of the result. The table counts lines that coincide every time, so it is an upper bound.

| procedural case | pieces today | pieces with uncovered lines only |
|---|---:|---:|
| through bore, 24 sides, `Outward` 0.15 | 1,551,026 | 2,508 |
| the same, rotated | 1,061,614 | 17,420 |
| pin, 16 sides, `Inward` 0.05, rotated | 379,220 | 42,741 |

Real data (run 50908619603, probe commit 5691f682, count only, no result; canonical input order; lines that coincide are counted every time). "Today" is the predicted or measured piece count where one is known.

| model | mode, distance | today | uncovered lines only | pairs | count time |
|---|---|---:|---:|---:|---:|
| 77917 | `Outward` 0.05 | 95 M | 73,898 | 4.6 M | 8 s |
| 118302 | `Outward` 0.02 | above 28 M | 733,411 | 18.4 M | 37 s |
| 118302 | `Outward` 0.05 | 89 M | 564,323 | 46.0 M | 80 s |
| 1146188 | `Outward` 0.05 | 68 M | 471,680 | 13.8 M | 24 s |
| 472055 | `Outward` 0.05 | 51 M | 1,157,825 | 14.4 M | 25 s |
| 472055 | `Inward` 0.02 | out of memory | 1,337,487 | 34.9 M | 77 s |
| 472055 | `Inward` 0.05 | out of memory | 392,706 | 11.3 M | 17 s |
| 62286 | `Inward` 0.02 | out of memory | 432,967 | 43.4 M | 72 s |
| 1517909 | `Outward` 0.05 (finishes today) | 485,780 | 39,634 | 0.3 M | 1 s |

The largest of all 21 counted cases has 1.50 million pieces. The limit set before the run was 4 million. The count says nothing yet about finishing or about refusals.

## 8. Prior art and patents

- December's `Idea5Clip` (branch `tmp/clip-cellgraph-2363`) clipped the same lines against a certified octree at 0.992 `d`. The band between 0.992 `d` and the surface stayed, with 17 to 141 million pieces on 7 of 8 models. This design clips against the polyhedra themselves, so no band stays.
- Campen and Kobbelt, *Polygonal Boundary Evaluation of Minkowski Sums and Swept Volumes* (SGP 2010), and Bernstein and Fussell, *Fast, Exact, Linear Booleans* (SGP 2009) are named in the December notes for removing covered parts before the arrangement. The first could not be read yet (the publisher's host is not reachable from this container), so nothing here is taken from it and no claim about it is made.
- Cao et al., *Robust and Feature-Preserving Offset Meshing* ([arXiv 2412.15564](https://arxiv.org/abs/2412.15564), read): sorts triangles by the number of polyhedra they meet, splits those that meet five or more, and resolves each only against four polyhedra picked by sampling points. Sampling can miss a polyhedron. Here a part is left out only with an exact proof that it is covered.
- Patent search of 2026-12-21 (web, not a legal opinion): no patent or application found on mesh offsets or on unions of offset polyhedra by the authors of Cao et al. The lists of two co-inventors at Tencent America (Kui Wu, Xifeng Gao) hold low-poly meshes, iso-surfaces, occluders, mesh repair and texture baking.
  EP 0405106 A2 (Minkowski sums of polyhedra by unions of sweeps, filed 1990) is past its term. Applications that are not published yet cannot be seen.

## 9. Tests and acceptance

1. Same solid (compared before the rounding and before the simplification of flat regions): on every procedural case that finishes today, the second path forced on gives the same vertices and the same faces before rounding (the triangles may differ only in diagonals of cocircular points).
2. Known gain: rotated bore, rotated pin, plate with bores.
3. `Similarity.All()` with `2^k` frames bit for bit, reuse, parallel equals serial.
4. Mutants: a cover that uses a closed `K_j`; a dropped single point; the cell graph left on; the order of two interval ends swapped; the winding number of `M` taken at a contact point; the coplanar overlap recorded after the clipping.
5. From the cross-check: peak memory of the first path on a case over the limit; `Inward` with a forced non-positive polyhedron; two coplanar triangles whose overlap has only its outline covered (same and opposite orientation, one mesh and two); grid-aligned boxes with a centroid on a left-out edge; a chain of prisms with cancelled walls.
6. Real data: 8 `Outward` and 8 `Inward` cases that run out of memory or time today. "Finishes" and "refused afterwards" are counted separately. Fewer than 6 that finish: wrong lever.

## 10. Weak points

- **Refusals after finishing (open, measured in 9.6).** The rounding repair gets the same solid as today's path would give. Cases that finish can still be refused for one degenerate triangle. That is the separate refusals package.
- **Time of the covers (open until the prototype).** The count itself takes up to 80 s on a runner with 28-digit arithmetic and a simple filter. The prototype measures it before the switch is on by default.
- **Pairs (accepted).** `k^2` pairs stay. The list needs 8 bytes per pair, at most 370 MB in the pilot.
