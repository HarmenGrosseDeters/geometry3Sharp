# Mitered offset: leaving out the covered parts of the cut lines

Status: built (`mesh_ops/ExactMeshArrangement.CoveredLines.cs`, `ExactMeshArrangement.CoveredCells.cs`, `MeshMiteredOffset.LeaveOutCoveredLines`). Sections 1 to 5 are the design, cross-checked by a separate Opus session on 2026-12-21; section 6 says what the code does, also where it differs. Tracking issue [#2363](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/2363) (memory and time class), [#1806](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/1806).
Companion of [MITERED_OFFSET_ALGORITHM.md](../../algorithms/MITERED_OFFSET_ALGORITHM.md).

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

**`DoubleSided` of closed solids (#3278).** There the shell is not one union: it is `X - Y` with `X = M + C_out + S` and `Y = M - C_in - S` ([MITERED_OFFSET_ALGORITHM.md](../../algorithms/MITERED_OFFSET_ALGORITHM.md), P4). The union of all `K_j` is no valid `C` for it: a corner of `C_out` whose tip runs through `M` contains a part of the surface of `Y`. So where covers are used, the two surfaces come from two booleans: `X >= 1` with the covers `C_out` and `S` (the case `Outward`), and `M` without `C_in` and `S` with these as covers (the case `Inward`). The first surface lies outside `M`, the second inside, each about `d` away from it, so they do not meet and the shell is both together.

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

## 4a. Lines in an outer plane of a polyhedron

A line in the plane of a triangle of `P_c` is on the boundary of `P_c`, so it is never in `K_c`. Around a hole in a flat face the prisms, wedges and corners all have the same outer plane: `n` of them overlap there, and their lines cut the plane into about `n^2` cells with up to `n` triangles on top of each other.

**Facet.** `F` is a facet of `P_c` in the plane `Q`: the union of the triangles of `P_c` in `Q` with one side in front, without its rim. An edge between two of these triangles that run in opposite directions (a *flat edge*) is inside `F`.

**What holds at a point `p` of `F`.** Just behind `p` the winding number of `P_c` is at least 1: it is 0 or more in front and one higher behind. So the points just behind `p` are inside the union (`Outward`, `DoubleSided`) or removed (`Inward`), whatever other sheets do there. A piece in `Q` stands for the result only if its triangle is the first of all triangles in `Q` over `p`; the triangles are in the order of the polyhedra.

**Rule.** Let `x` and `y` be two triangles that meet at `p`. They need no cut at `p` in these cases:

1. *`x` in `Q`, facing as `F`, with `c` before the polyhedron of `x`; `y` not in `Q`.* The triangle of `P_c` at `p` comes before `x`, so `x` stands for nothing on `F`. On `y`, the line is kept from the first triangle in `Q` over `p`, which no facet covers.
2. *`x` and `y` in `Q`, the line is an edge of `y`, and `y` faces as `F` with `c` before the polyhedron of `y`.* The edge changes neither the side in front nor the side behind; it only ends a triangle that stands for nothing on `F`.
3. *`x` not in `Q` and not reaching in front of `Q`.* Near `p` it lies in the region just behind, so it is off the result, and crossing it changes nothing in front of `Q`. If `y` reaches in front of `Q`, it keeps the line from the first triangle in `Q` over `p`, as in 1.

So the faces stay homogeneous (Lemma 3 with this rule), and the vertices in `N` stay except those where only such lines meet: these are collinear on an edge or inside a flat face of the result. The result is the same solid. It can have fewer or other vertices in flat faces, and the repair before the rounding can then move other vertices.

**Every triangle has to decide the same.** A line that one triangle in `Q` keeps and another leaves out would be a T-junction. So the facets of all polyhedra near the line are asked, exactly, and the answer depends on the order of the polyhedra only. The facets are the triangles themselves with their exact edge planes. (A first version took the facet from `K_c`; the walls of `P_c` are plane only up to rounding, so that facet was smaller by a few units in the last place, and gave T-junctions.)

**Ends on a facet.** A part that stays can end at a facet because `K_c` misses a sliver next to it. Its end is moved to the first crossing with another plane of `P_c`. Otherwise it would put a vertex on the triangles that go on in front of the facet.

**The input's own faces.** On `Inward` the input `M` is an operand of its own, and its faces lie in the outer planes of the prisms, often with the same corners. `M` has no place in the order of the polyhedra: its triangles come before all of them, so no facet leaves anything out for them by rule 1 or 2. Rule 3 holds as it is. If the triangles of `M` are taken for those of a prism, the order is wrong and the rule cannot be used.

**Flat edges.** The arrangement cuts no triangle along a flat edge of another face, but it keeps the points where this edge meets a line that stays. The other triangles of that line have the point from their own pair with the face. If a facet leaves it out there, it has to be left out here too, so the same question is asked for the same two triangles. Without this, 43 of 4,000 random sets of boxes had a crack.

## 5. Signs that are needed, all exact

1. Ends of a segment against the plane of a triangle of `P_j`: the sign of an implicit point (corner, edge and plane, or three planes) against an input plane.
2. Order of two interval ends on one line: the exact order of the arrangement (`ComparePoints`) is strictly monotonic along every line, so it is used as it is.
3. The new points are points of three input planes or of an input edge and an input plane, the kinds that crossings and segment ends have today. A segment can also end where two edges cross in one plane (`SegmentsPointImplicit`), so the sign in 1 is needed for this kind too. No new kind of point, and no rounding.
4. `M`: the segment is cut at its proper crossings with `M`'s triangles; one exact winding number of `M` decides the first interval. If the segment runs in the surface of `M` or meets a corner or an edge of it, nothing is left out for `M` on that part. Keeping more is always allowed: every lemma holds for any open subset of `C` that is a union of such parts.

A tolerance is not allowed at these places. Faces that are coplanar only up to rounding (every flat face of a rotated part) lie in an order of about 1e-16, and only the exact order says which one is on top. With plain double precision a rotated plate with one bore keeps 657,543 of 1,061,614 pieces. With the exact order it keeps 17,420.

## 6. What the code does

- **Switch.** The covers are used where two counts are large enough. The first is the mean of `h^3` over the polyhedra: at least `25^3` (`MeshMiteredOffset.MinBoxOverlaps`). For one polyhedron, `h` is the largest number so that `h` others meet it (by their boxes) and meet at least `h` others themselves. It is known before the arrangement is built, and `2^k` frames give the same number.
  Below the limit the complete arrangement runs as before, bit for bit.
- **Second count.** Boxes overlap far more often than triangles meet, above all on narrow triangles around an axis. So the arrangement counts the pairs `m` of each triangle and adds `m (m - 1) / 2`, the most crossings that `m` lines can have. This sum per pair has to be at least 25 (`MinCrossings`). A pair costs the same whether its line is covered or not; the saving comes from the pieces, so from the crossings. Below the limit nothing has been cut yet: the boolean starts again without covers and gives the complete arrangement, bit for bit. That costs reading the input and finding the pairs twice, up to 6 % of the time on the real models.
- **Sums.** A mean hides one narrow bore in a large part. So the covers are also used where the deep places alone are too much: the sum of `h^3` over the polyhedra with `h >= 50` is at least 1e8, and the crossings in the triangles with at least 50 pairs are at least 1e7. Cases that run out of 5 GB have 2e8 crossings and more.
- **No attempt with pieces.** The first design counted the crossings of a first run and started again; that costs the memory of the first run.
- **Open inputs.** With an input that is not closed the covers are ignored and every line is cut: the paths for open inputs (the early cull of regions, the winding numbers carried across an edge) take the recorded lines as every contact of two meshes. The offset has closed operands only.
- **Which polyhedra cover.** Those that are closed by their vertex ids. A cell of the bisector caps is built from parts with their own vertices; each part is open, and its planes alone bound a larger region.
- **A polyhedron not shown positive** (the `nonPositivePolyhedron` flag): only polyhedra that are star-shaped from their vertex centroid cover, and only if their box meets the box of no other polyhedron that is not. Outside that box the winding number of the other one is 0.
- **`M` is not used as a cover.** Its parts inside the polyhedra are left out like all others.
- **Input check.** `M` is checked alone first, with the outcomes of the complete arrangement: inside-out cells, undecided cells, and winding outside 0 and 1 (which leads to the self-overlap path). If `M` alone is above `MaxPieces`, the offset is refused there.
- **Triangles inside one cover** (all corners certainly strictly inside) take no part in any pair.
- **Open cells.** Every other triangle that is in a pair is halved along its longest edge, up to 8 times and only as far as its pairs pay for it (in `n` pairs: up to `8 n` cells; a cell costs about a fifth of a pair). A half asks only the planes that its parent was not certainly behind. A cell that is certainly strictly inside one cover, or on a facet of case 1 or 3, is left out. A pair of triangles that are not in one plane is dropped if no open cell of one meets an open cell of the other. All of this is in doubles with error bounds, so a wrong answer can only keep a pair.
- **Exact step.** For the pairs that stay, the parts of the line outside all covers are computed with exact signs. The ends of the line in a cover are compared as fractions, without making a point.
- **Coplanar pairs** are recorded before anything is left out. Their lines are cut afterwards, when the flat edges are known; the parts of each edge are computed once per plane.
- **Two covers that touch in one wall.** The point between them is dropped if it is strictly inside all other planes of both.
- **Side of a point to a plane.** Up to 255 planes pass near a point along a slightly bent face, so the first filter matters. The plane is taken through a corner of its triangle, which doubles hold exactly, and the point as two doubles `Hi + Lo` with an error `Err`. With `u = 2^-53` and `d = (Hi - corner) + Lo`, the value `A dx + B dy + C dz` is wrong by at most
  `8 u (|A dx| + |B dy| + |C dz|) + (|A| + |B| + |C|) Err`: `2 u` for `d`, `u` for the coefficient, `u` for the product and `2 u` for the two sums, rounded up. The error is relative to the distance from the corner and not to the coordinates. What this cannot decide goes to 107-bit arithmetic and then to integers.
- **Centroids.** The centroid of a piece can lie on a line that was left out. The piece is then judged by a point next to the centroid, towards one of its corners, and the rays start on the same side. Flat edges count for this too: a centroid on the corner of a face is in only one of the face's triangles, or in none.
- **Which side a ray takes.** With `q = p + e (A - p) + e^2 (B - p)` for a tiny `e`, `q` is the point next to the centroid `p` that stands for the piece (`A`, `B` its corners). Every plane of a mesh triangle through `p` must have the ray's end on the side of `q`: the side of `A`, or of `B` if `A` is on the plane.
  Then the ray crosses no triangle at `p`, and the winding numbers in front and behind belong to one place. Random rays come first. Once one has left on the wrong side, the next ones go towards `A`, plus `2^-s` towards `B`, plus `4^-s` of the normal, and get into narrow sectors when `s` grows; random rays miss them (4 % hit where nine edges meet). They are not for every retry: they run along the surface and meet about 200 times as many triangles (314587: classification 202 s instead of 0.6 s).
  A sector thinner than about `2^-200` is not reached; `Compute` then throws and gives no solid. No such input is known except parts moved by about `1e-62`; nothing proves that ordinary coordinates cannot give one.
- **The order rule counts per plane.** That a facet must belong to an earlier polyhedron holds for facets in the common plane of two coplanar triangles only. A facet of the same polyhedron in another plane still covers. The line and the points on it must use the same rule, else one copy of an edge is cut and the other is not.
- **Same pieces in every run.** Which of two covers that end at the same place is taken depends on the approximation of the point, so the approximation is always made from the same exact form of the point. The form that another thread may have stored is reduced and gives other last bits; with it, the number of pieces (not the mesh) changed from run to run.
- **Off with covers:** the cell graph, the linear coplanar path and the walk of the coplanar stacks (#3085). All three need every cut line.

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

Real data, both paths one after the other on the same runner (run 50983028852, 4 cores, .NET limit 5 GB; every result passes the sampling oracle). "Crossings" is the second count of section 6 per pair.

| model | mode, distance | crossings | all lines | covers | pieces, all lines | pieces, covers |
|---|---|---:|---:|---:|---:|---:|
| 82378 | `Outward` 0.05 | 1033 | out of memory | 19.5 s | - | 234,904 |
| 77927 | `Outward` 0.05 | 405 | out of memory | 6.4 s | 24,423,228 | 73,811 |
| 77927 | `Inward` 0.05 | 402 | out of memory | 7.4 s | 37,714,816 | 109,617 |
| 472055 | `Outward` 0.05 | 370 | out of memory | 42.0 s | 52,390,062 | 1,095,940 |
| 55448 | `Inward` 0.02 | 245 | out of memory | 34.0 s | 29,918,725 | 527,673 |
| 472055 | `Inward` 0.05 | 241 | out of memory | 18.9 s | 24,020,721 | 350,976 |
| 55448 | `Outward` 0.05 | 237 | out of memory | 25.8 s | 21,727,626 | 380,502 |
| 472055 | `Inward` 0.02 | 188 | out of memory | 33.2 s | - | 726,892 |
| 77927 | `Inward` 0.02 | 48 | 7.4 s | 6.4 s | 537,865 | 133,577 |
| 77927 | `Outward` 0.02 | 39 | 6.2 s | 4.5 s | 532,344 | 66,735 |
| 472055 | `Outward` 0.02 (refused) | 36 | 37.2 s | 39.6 s | 3,466,056 | 1,185,950 |
| 1517909 | `Outward` 0.05 | 29 | 4.2 s | 2.1 s | 485,780 | 67,193 |
| 55448 | `Outward` 0.02 | 22 | 6.5 s | 13.5 s | 474,926 | 166,182 |
| 82378 | `Outward` 0.02 | 22 | 12.6 s | 10.5 s | 1,232,834 | 253,233 |

The limit of 25 crossings per pair comes from this table: the last two rows take the path with all lines.

Full set with the limits of section 6 (run 51065478232, 15 models, both paths on the same runner; results and rules on #2363): 23 cases run out of memory with all lines. All 23 finish with covers, 19 succeed (5.3 to 120 s) and 4 are refused: 1482990 `Outward` 0.02 and 79861 `Outward` 0.05 by the rounding check, 1482990 `Inward` 0.02 and `Outward` 0.05 by the distance check (a vertex at 0.3 d and 0 d; both succeed since PR 3261 and PR 3344 fixed the corner gaps). No case that succeeded before fails.

Time against the achievable time (`docs/internal/qa/benchmark-rules.md`): input plus output triangles times 55 us (one winding number near the surface 41 us, two nearest triangles 6 us, one exact union 6 us) gives 0.1 to 3.4 s for the 36 cases that succeed with covers. The measured time is 7 to 62 times that, 24 times in the median. The covers solve the memory, not the time: about half of it (32 to 74 %) is the pairs of triangles and the search for the uncovered parts of their lines.

The largest of all 21 counted cases has 1.50 million pieces. The limit set before the run was 4 million. The count says nothing yet about finishing or about refusals.

## 7a. What is nearer than the distance (the core)

Sections 2 to 6 leave out what one polyhedron covers. In a thin part most of the space is covered by many polyhedra together, and a triangle that crosses from one into the next is in no single one, so it stays.
But almost every point nearer to the input than `d` lies in the offset. `DistanceCore` is that part of space, a little smaller: an octree whose cells count as inside if all of them is nearer than 0.992 `d`.

**What it does.** After the pairs are found and the switch of section 6 has decided for the covers (from all pairs, as without the core):

1. A triangle that lies in the core, in halves of halves down to the depth of the open cells, is taken out with its pairs.
2. The open cells of the other triangles leave out what lies in the core, as they do for a kernel.

**What it rests on.** The proof of section 4 needs one property of the set that is left out: no point of the result's boundary is in it. For a kernel that is proven. For the core it is only expected: it holds if the polyhedra leave no gap there. So the finished mesh is checked, before the rounding, which could zip a narrow gap shut. If one answer is no, `ExactMeshBoolean` starts again without the core, bit for bit the path of section 6:

1. The mesh is closed. (An empty one is right if 3 and 4 say so.)
2. No triangle of it meets a cell of the core.
3. Every cell of the core is on the right side: winding number 1 (`Inward`: 0).
4. Every other cell that no triangle meets has at its center the winding number that the input and the polyhedra give: 1 in the solid, 0 outside.

`DistanceCore.Agrees` asks 2 to 4 and builds the whole octree for it. The winding number of the result is the same in all cells that are joined by faces without a triangle in them, so it is asked once for such a group. The input lies in the core, so what the input decides alone is asked once per group too.
What the polyhedra give is asked at every cell: `PolyhedraWinding` looks only at the polyhedra whose box holds the point, a convex one by its planes. The fast sum over all of them is no use here: its error bound adds up to more than 1 where hundreds overlap, and once it lay within 0.1 of a wrong integer.

**Why that is enough.** By 2 and 3 all of the core is in the result (`Inward`: outside it). All of it is nearer than `d`, so that is right for the offset, also where the polyhedra have a gap. Outside the core the result is compared with the input and the polyhedra in every cell that no triangle meets. An error can only hide where it reaches no center of such a cell: within about one cell of a face of the result, `d / 8` to `d / 4` next to the core, where such an error would begin.
The faces there are cut and classified as without the core, and the checks of the offset on the vertices follow.

**What can still differ from the path without the core.** Only with a gap in the polyhedra. A gap in the core is filled where that path refuses the offset, because the vertices of the gap are too near to the input. The result is right there. A part of the gap that lies outside the core's cells stays, between about 0.78 `d` (cells of `d / 8`) and `d`, as without the core. The distance check of the offset judges it, with its limit of 0.95 `d`.
Known case: with one of 26 polyhedra taken away by hand, `Inward`, a lump of 0.08 by 0.13 by 0.09 `d` stays, its nearest vertex at 0.963 `d`. Its faces are faces that the polyhedra give.
The widest dents found: an ellipsoid with four inside polyhedra taken away, `DoubleSided`, keeps dents of up to 1.2 by 0.5 by 0.25 `d`, nearest point at 0.965 `d`, volume 4e-4 `d`³, where the path without the core refuses (0.53 `d`).
The largest by volume: tips of miters of up to 0.23 `d`³, at up to 1.96 `d`, `DoubleSided`, that the complete offset does not have. They come from the missing polyhedra: the path without the core has the two largest (0.21 and 0.23 `d`³) too.

**What the exact review found.** Four rounds took polyhedra away by hand, and each found a wrong `Success` that the check of that time let through:

| check | wrong result |
|---|---|
| none | a shell without polyhedra is gone |
| points at `d / 2` over every face, edge and vertex are covered | a cavity 0.45 `d` inside its outer shell is filled |
| these points at 0.992 `d` too | a hollow bar is filled: what bounds its void lies in the core, the void reaches beyond it (16 of 450 shapes) |
| the finished result, one point per connected region without a face | a cavity 12 `d` wide with a small box in it is filled: the region has a face, the box's |

With the check above none of these is left, nor one in about 900 further runs with polyhedra taken away. With every polyhedron present the core never changed a result, and was given up once in 786 offsets: the center of a cell lay in the common face of two polyhedra. Points on a face count as in the polyhedron since then.

**Where it is off.**

- The input has an open or odd edge: a sheet ends flat at its rim, so points beyond the rim are nearer than `d` and outside.
- Few pairs, or too much memory. The nodes of the octree are counted where the surface at the distance is, down to cells of about `d`, and predicted from there: at most 25 per pair and 3 million, with cells of `d / 8` or `d / 4`, or no core. The area of the input does not bound them: around a wire far thinner than `d` the surface is a tube. A needle cone with a small distance took 1.9 times as long without the limit per pair.
- `d` below 1e-5 of the input's size: the nearest triangle is found with an error of up to about 1.5e-8 of the size, and 0.8 % of `d` must stay far above it.

`DoubleSided` of a closed solid takes its two surfaces from two booleans where covers are used (#3278): the outer one is `Outward`, the inner one `Inward`, each with its own core and its own check. An inner surface that vanishes, as in a plate thinner than `2 d`, is empty and right.

A cancelled offset stops while the octree is built and in the check of the result too.

**Doubles suffice** for the core, with that margin. The state of a cell depends on the cell alone and the cell size on the mesh and the limits, so the answers do not depend on the threads.

**Measured** (cloud machine, 4 cores, after a warm-up, one run each, registered on #2363; preliminary until the runner set of 15 models):

| model | mode, distance | without (s) | with (s) | factor | pieces without | pieces with |
|---|---|---:|---:|---:|---:|---:|
| 129920 | `Outward` 0.05 | 3.4 | 2.8 | 1.2 | 121,593 | 79,704 |
| 560534 | `Outward` 0.05 | 20.7 | 16.1 | 1.3 | 490,956 | 288,904 |
| 560534 | `Inward` 0.02 | 10.4 | 5.9 | 1.8 | 365,773 | 127,275 |
| 472093 | `Outward` 0.05 | 72.1 | 42.2 | 1.7 | 1,454,033 | 555,292 |
| 314587 | `Outward` 0.02 | 27.9 | 27.6 | 1.0 | 488,780 | 456,665 |
| 1559370 | `Outward` 0.02 | 91.2 | 37.7 | 2.4 | 511,796 | 447,460 |

In these six every vertex is the same, in the same order, and the core was never given up. The check of the result takes 0.1 to 0.6 s of it. 314587 gains nothing: only 4 % of its triangles lie in the core (23 to 32 % in the first four rows, 17 % for 1559370).

**On runners** (run 51284998461, registered on #2363, the 15 models of section 7, three modes, distances 0.02 and 0.05, 90 pairs without and with the core on the same machine):

- 68 succeed, 10 are refused and 12 are empty, the same with and without the core. No violation of the sampling oracle, and the check never sent a boolean back.
- Of the 68 meshes 62 are the same bit for bit. The other 6 have the same vertices, numbered in another order; in one of them two triangles share the other diagonal of a flat quad.
- 1.3 times faster in the median of the 58 successes that take 5 s or more, 5.3 times at best (55448 `Inward` 0.02), 2,820 instead of 3,762 s in the sum. `Inward` 1.5, `DoubleSided` 1.35, `Outward` 1.05 (medians).
- `Outward` 0.02 can lose: at most 1.1 s, where few triangles lie in the core (196196: 10.7 instead of 9.6 s).

## 8. Prior art and patents

- December's `Idea5Clip` (branch `tmp/clip-cellgraph-2363`) clipped the same lines against a certified octree at 0.992 `d`. The band between 0.992 `d` and the surface stayed, with 17 to 141 million pieces on 7 of 8 models. This design clips against the polyhedra themselves, so no band stays. The core of section 7a is the same set, but beside the polyhedra, which take the band.
- Campen and Kobbelt, *Polygonal Boundary Evaluation of Minkowski Sums and Swept Volumes* (SGP 2010), and Bernstein and Fussell, *Fast, Exact, Linear Booleans* (SGP 2009) are named in the December notes for removing covered parts before the arrangement. The first is read since 2026-12-23. It refines an octree only where the outer boundary runs, resolves each cell with a local BSP tree and goes on into the neighbours that the boundary meets, so covered parts are never cut. It misses hollow spaces that the walk does not reach. This design was made without it and takes nothing from it; what a later method could take is in [#1806](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/1806#issuecomment-7997202111).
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

- **Wrong solids found by the exact review of #3238 (fixed).** 9 of 2,800 random unions and differences of slanted, dented and thin parts were wrong, two of the causes without a report. The boxes in the tests could not show them: they have no acute angles. `CoveredCutLinesRandomTests` keeps the inputs; with the fixes, 2,820 random cases and 500 offsets agree with the path with all lines.
- **Different vertices after the rounding repair (accepted).** Before the repair both paths give the same solid bit for bit, with other triangles in flat faces. The repair can then move other vertices; the largest difference seen is 2.6e-6 at coordinates of 6e6.

- **Refusals after finishing (open, measured in 9.6).** The rounding repair gets the same solid as today's path would give. Cases that finish can still be refused for one degenerate triangle. That is the separate refusals package.
- **Time of the covers (open, #2363).** The search along a line costs about 0.1 to 0.2 ms of one core on a finely divided part, where about 100 polyhedra are near each line. One known case loses: 314587 `Outward` 0.02 takes 35.3 s instead of 20.8 s (1.7 times, run 51065478232), with the same solid.
  It needs 54 million exact signs for points where three planes meet; the planes pass by within the last digit of a double, almost never through the point. The next step is a tighter error of such points. The limits are not moved for this case.
  The plane farthest in front by the doubles is asked first, because one exact sign in front of a plane of a convex polyhedron shows that the point is outside; that took the case from 1.9 to 1.6 times.
- **Pairs (accepted).** `k^2` pairs stay. The list needs 8 bytes per pair, at most 370 MB in the pilot.
