# Geodesic distance on triangle meshes

How `PolyhedralGeodesicDistance` computes the length of the shortest path on a mesh, from one or more vertices to every vertex, and how far the numbers can be trusted. Usage is in the [geodesics guide](../guides/geodesics-and-uv.md); the arguments behind the error bounds are in [GEODESICS_PROOFS.md](../internal/design/GEODESICS_PROOFS.md); dead ends and traps are in [GEODESICS_NOTES.md](../internal/design/GEODESICS_NOTES.md).

## The problem

The surface of a triangle mesh is flat inside each triangle. The distance between two points on it is the length of the shortest path that stays on the surface (the *polyhedral* distance). On a sphere-like mesh it differs from the distance on the true sphere; that is the mesh's error, not the algorithm's.

A path along edges is too long, because it zigzags. The straight line in space is too short, because it leaves the surface. Inside the triangles a shortest path is straight, and across an edge it stays straight when the two triangles are unfolded into one plane. It can only bend at a vertex, and only at a boundary vertex, a *saddle* vertex (angles around it add up to more than 360 degrees) or a vertex where parts touch. So the task is to find, for every vertex, which chain of unfolded triangles gives the shortest straight line.

The class is public and sealed. It takes a `DMesh3` with boundaries allowed. A triangle without area whose third corner lies exactly on its longest edge is allowed too: the run works on a copy where that edge is flipped, which is the same surface ([A.21](../internal/design/GEODESICS_PROOFS.md#a21-triangles-without-area-3930)). Any other triangle without area is refused (`DegenerateTriangles`). Parts of the surface may touch at a vertex (a bowtie vertex): a path can run through it from one part to the other. It only reads the mesh.

## The idea

Paths that cross the same chain of triangles differ only in where they end. So they are not followed one by one. A **window** is a stretch of an edge that is reached through one chain: it stores the unfolded position of the last bend point (the *origin*, which is a source, a saddle, a boundary vertex or a vertex where parts touch), the distance of that origin from the source, and the stretch. The distance of any point x of the stretch is then `origin distance + |x - origin|`.

Windows are processed in order of distance, like Dijkstra's algorithm on a graph. This is the method of Mitchell, Mount and Papadimitriou (1987) in the form of Surazhsky et al. (2005), in ordinary `double` arithmetic.

## The steps

1. **Prepare.** Lengths are scaled by a power of two so that 2^k copies of a mesh run bit for bit alike. Each vertex is classified: a certainly convex or exactly flat interior vertex starts no windows; saddles, boundary vertices, vertices where parts touch, sources, vertices of extremely thin triangles and anything undecided do.
2. **Start.** Each source puts windows on the opposite edges of its triangles and offers distances to its neighbours.
3. **Propagate.** Take the nearest waiting window or vertex. A window is carried across the next triangle: it splits at the ray to the third corner into at most two windows on the other two edges. A vertex that bends paths starts new windows with itself as origin.
4. **Trim.** A new window is compared with the windows already on its edge. Where one is worse than the other by more than the error either could have, that part is cut off. Windows that are the same within 1e-12 of the mesh size are merged.
5. **Judge.** After the run: bounds are tightened with the traced paths; if the error bound of some vertex exceeds 1e-4 of the mesh size, or two neighbouring distances differ by more than the edge between them allows, the run is refused. With up to 64 sources, a value below the straight line to the nearest one is raised to it.
6. **Second attempt**, on by default. Where the run is refused, stopped or suspicious (see below), the distances are computed again in about 106 bits and checked by a method that does not depend on how they were computed.

## The error bounds

Each window carries two numbers: how much its distances can be **too short** (a ray may have been assumed that does not exist) and how much they can be **too long** (the window that realises a shortest path may be off). Each operation adds to them; [GEODESICS_PROOFS.md A.7](../internal/design/GEODESICS_PROOFS.md#a7-the-plain-double-class-2026-11-19-second-version-after-the-independent-review-for-review) derives the terms. `MaxErrorBound` is the largest over the vertices, plus what can be lost when a vertex rejects a window and forgets that window's "too long" bound ([A.18](../internal/design/GEODESICS_PROOFS.md#a18-the-bound-that-a-rejected-window-takes-with-it-3626-2244)).

These bounds are **not a proof**. They are an argument about rounding, tested against closed forms and against proven distances. The class says so itself (`AccuracyNote`).

## The second attempt

A port of D. Kirsanov's MIT-licensed code computes a candidate: on every edge, a distance function made of intervals. Where parts touch at a vertex, its value is handed to the edges of all of them, which the original does not do. A separate check then derives two bounds for every vertex, in interval arithmetic with outward rounding:

- **Lower bound.** If the candidate never rises faster than the surface allows, across each triangle and up to a measured slack, no vertex is closer than its value minus the total slack.
- **Upper bound.** The check builds a path from the vertex to a source out of points on edges. Its length is a distance that really exists.

The result is accepted only if the two bounds are within 1e-6 of the mesh size at every vertex. Then `Proven` is true, `Distance` is the upper bound, and `MaxErrorBound` is proven. An error in the candidate can cost an answer, not make a wrong one. `TracePath` returns the path that the upper bound was measured on.

It runs when the first run ends `DegenerateTriangles`, `WindowLimit` or `PartiallyReached`. It also runs in the middle of a first run that compares each new window with many others on its edge, as happens around thin tongues: there one more lap is longer by less than rounding can tell, so the first run keeps every lap, while the intervals of the second attempt don't overlap ([A.20](../internal/design/GEODESICS_PROOFS.md#a20-a-pause-for-the-second-attempt-and-its-paths-3930)). It also checks a finished run on meshes with a triangle height of at most 1e-9 of the mesh size, or where lost bounds could matter; a run that agrees with the proven bounds stays as it is, bit for bit. Its work is limited by counting, and it is not tried above a million vertices.

## What is guaranteed and what is not

| Claim | Status |
|---|---|
| `Ok` with `Proven`: the true distance is in `[Distance - MaxErrorBound, Distance]` | proven (interval arithmetic) |
| `Ok` without `Proven`: error at most `MaxErrorBound`, which is at most 1e-4 of the mesh size | argued and tested, not proven; a stated value of exactly 1e-4 means nothing smaller could be shown |
| Typical accuracy on the tested families | within 5e-15 relative plus 5e-16 of the mesh size; 1e-8 on slivers |
| Same bits for the same input on every platform, and for 2^k scalings | by construction (no FMA, correctly rounded functions), checked by tests and the determinism harness; not at overflow or subnormal range |
| Parallel runs | none: one `Compute` at a time per instance |

Outcomes other than `Ok` leave `Distance` as NaN, except `PartiallyReached` (reached values are kept) and `WindowLimit` (values that can no longer change are kept, [A.11](../internal/design/GEODESICS_PROOFS.md#a11-final-distances-at-windowlimit-1966-2026-12-06-for-review)). That last rule has a known gap: it does not count bounds lost at rejected windows.

`PolyhedralGeodesicDistance.MergeShortEdges` returns a copy of a mesh with very short edges collapsed. It is a preparation for marching-cubes-like input and it is an approximation: the surface moves, and distances on the copy have no bound against the original.

## Limits

- **Window count.** Memory and time grow with the windows. The budget is for the whole run, by default 256 times the number of vertices (`MaxWindows`), so a single vertex may create more; beyond it the run ends `WindowLimit`. On meshes with many saddles the count per vertex grows with the grid width, about 0.8 to 0.9 times the vertices per side on the saddle `0.3 (x^2 - y^2)`.
- **Needle triangles** (aspect beyond about 1e5) cost windows and accuracy; the first run often refuses and the second attempt answers.
- **Distances from vertices only.** A source must be a vertex; `TracePath` can end at a point inside a triangle.
- After a first run, `TracePath` fails (`TraceFailed`) on a few percent of targets next to triangles narrower than about 1e-5 of the mesh size. A path that is found there can be longer than the distance by up to 1e-6 of the mesh size; `Length` says so.

## Measured

| What | Result | Source |
|---|---|---|
| Time, one source, 100,489 vertices, Xeon 2.30 GHz with 2 CPUs, run serially, 2026-11-26 | terrain 4.0 s, flat plane 3.5 s, ridges 3.3 to 3.5 s; a saddle stops at the former limit of 64 windows per vertex after 24 s | [GeodesicOracleBenchmark](../../benchmarks/GeodesicOracleBenchmark/README.md) |
| 91 real models (Thingi10K), 526 runs, 2026-12-23 | 510 finish `Ok`; of those, 2 (one model) state an error above 1e-4 and get proven distances | run 51311328116, proofs A.15 |
| Second attempt on generated sheets with gaps of 1e-12 to 1e-3, 2026-12-22 | 14,377 of 14,396 refused runs answered; no distance outside its bounds | proofs A.13 |
| Second attempt on 7 real models and their marching cubes surfaces | all 14 proven within 2e-8 of the mesh size, at most 13 s | proofs A.13 |

The runs above are not all from one version of the code; each date says which.

## The other geodesic tools

| Class | What it does | Guarantee |
|---|---|---|
| `MeshGeodesicDistance` | heat method (Crane et al. 2013) on an intrinsic Delaunay triangulation; fast, reusable for many sources | none; about 2 % plus half an edge length on smooth, even meshes |
| `MeshGeodesicPath` | shortens a path by flipping edges (Sharp and Crane 2020) | a real path, locally shortest; its length is an upper bound of the distance |
| `MeshGeodesicBezier` | Bezier curves drawn with geodesics | measured |
| `ExactMeshGeodesicDistance` (internal) | window propagation entirely in intervals; a certified `[lower, upper]` used as a test reference | proven, assuming `CoreMath.Atan2` rounds correctly (tested bit for bit, not proven); for up to about 10^4 vertices |
| `PolyhedralGeodesicDistance.TracePath` | walks back from a vertex or point to the source through the unfoldings | the length matches the distance to about 1e-14 relative on the tested families |

## Prior art

- V. Surazhsky, T. Surazhsky, D. Kirsanov, S. J. Gortler, H. Hoppe, *Fast exact and approximate geodesics on meshes*, ACM TOG 24(3), 2005: the practical window method (read).
- Y. Qin et al., *Fast and exact discrete geodesic computation based on triangle-oriented wavefront propagation*, ACM TOG 35(4), 2016: stronger pruning; not adopted (read).
- J. S. B. Mitchell, D. M. Mount, C. H. Papadimitriou, *The discrete geodesic problem*, SIAM J. Comput. 16(4), 1987: the origin of the method (not read; known through Surazhsky et al.).
- D. Kirsanov, *Exact geodesic for triangular meshes*, MIT license: ported for the second attempt.

Two web searches on 2026-12-22 found no earlier description of a check like the one in the second attempt. Full source list: [geodesics-and-parameterization.md](../sources/geodesics-and-parameterization.md).
