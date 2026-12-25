# Breaking a solid into pieces that fit (`SolidFracture`)

Owner request 2026-12-23. Checks registered before the first measurement on issue #3565.

## Construction

1. `Delaunay3` of the seeds in a box 32 times the size of the input. The box corners are sites too; they are far enough that their cells do not reach the solid.
2. One vertex per tetrahedron: its circumcentre, computed exactly with integers and rounded once. In floating point it is arbitrary for the flat tetrahedra of seeds on a common sphere (a rotated grid) or far apart; the pieces still fit, but they are not the seeds' cells. Vertices nearer than `1e-10` of the solid's diagonal (at least 8 ulps of the largest coordinate) are one vertex.
3. One face per Delaunay edge: the circumcentres of the tetrahedra around it, in rotation order. The order comes from the tetrahedra's orientation, not from coordinates. The face is triangulated once and used by both cells with opposite orientation.
4. `ExactMeshPartition` of the solid and the cells. The material of a point inside the solid is the first cell with a positive winding number there.
5. Each material's connected parts are the pieces; a cavity shell goes with the part around it. Small pieces are joined with a neighbour by dropping their common triangles.

## Why there are no gaps and no overlaps

Every inner face is in two cell surfaces with opposite orientation, so the sum of the cell surfaces is the surface between the seeds' cells and the far corner cells. So inside the solid the winding numbers of the cells add up to 1 at every point, whatever rounding did to the circumcentres, also where a tiny face is inverted: at least one of them is positive. The partition then assigns every point to exactly one material. A point with no cell would get a material of its own, and `Compute()` fails on it; so does a point inside an inside-out part of the solid (negative winding number).

The pieces are checked with `MeshRobustRepair.NotCleanReason`. A union of small pieces that is not clean is not made. If a piece is still not clean, or the partition refuses to round, the computation is repeated with the seeds moved by up to `1e-7` of the diagonal per axis (`SeedsMoved`).

Moving two seeds by `m` moves their cut by about `m` times their distance from the solid over their distance from each other. Where that factor is large (seeds close together, or far away side by side) the seeds move less, and all cell vertices are shifted together by up to `1e-7` of the diagonal, which moves every cut by the same small amount. A nearly repeated pair (factor below `1e-3`) holds back only its own two seeds: held back with them, all cells would stay as degenerate as before.

## Results (linux, net10.0, 30 seeds, one cloud machine)

| Input | Triangles | Pieces | Time |
|---|---|---|---|
| procedural pillar | 2,000 | 30 | 0.13 to 0.3 s |
| 10 Thingi10K models (closed, PWN, random sample), uniform and impact seeds | 384 to 10,276 | 14 to 47 | 0.07 to 1.3 s |

9 of the 10 models pass all registered checks in both seed modes: rounding clean, every piece closed and `NotCleanReason` empty, volumes adding up within `1e-9` relative, every inner triangle reversed in another piece, no overlap between neighbours. One model misses the volume bound (`6e-9` relative) and has outer triangles up to `2.5e-6` of the diagonal off the input surface: coupled rounding moved vertices, within the partition's bound of `1e-5`. All its other checks pass.

## Rough break faces (#3739)

The pieces are cut with flat faces first, so the cut is the same as without roughness. Then the break faces, the
triangles that another piece has turned over, are split at their longest edges and moved by a value noise of the
position. Positions decide everything, so both pieces at a face stay alike.

- A vertex inside the solid moves at most half its distance from the surface, so it cannot cross it.
- A vertex on the surface moves only if its surface triangles lie in one plane, and only within that plane.
- Where faces of a piece cross, or a surface triangle turns over, their vertices stay where they were.
- A face can pass a hollow smaller than its triangles without crossing anything (the first rule holds for vertices,
  not for the middle of a triangle). So every hollow of a piece is tested to still lie inside it; where one does not,
  the vertices near it stay where they were.
- A vertex that stays is flat again, and the flat pieces are clean, so this ends with clean pieces.

Tried first and dropped: moving the cell faces before the partition. It fits as well, but the many small triangles
leave slivers, and rounding them moved cut points up to 3e-6 of the diagonal off the surface (1e-8 for flat faces).

Measured with `benchmarks/SolidFractureRough` (8 and 20 seeds): all 20 rough runs on generated solids and 36 rough runs on
9 Thingi10K models succeed; volume within 3e-10, outer surface as with flat faces; at most 1.1 s. Thin models stay
almost flat, because of the first rule.

## Limits and open points

- The inner faces are flat unless `Roughness` is set (below, "Rough break faces").
- Many seeds on one circle make all cells meet on its axis. The faces there are slivers and cell corners lie on other cell edges, which the partition could not round, or only very slowly (issue #3586). Where a corner lies within `1e-9` of the diagonal on an edge, nearly equal corners (within `1e-7`) are one and every edge takes in the corners on it, in every face that has the edge, so the cell surfaces stay closed and cancel as before. A face that falls back onto a line disappears from both cells; a face with three corners on a line is triangulated from its middle. Joining moves the cuts by at most `2e-7` of the diagonal; rounding can add up to about `1e-5`, as for moved seeds. If the joined cells are refused, eg where a cut touches the tip of a cavity, the seeds are moved and their cells are tried as computed, and then joined.
- Circle seeds with noise around `1e-8` of the diagonal give slivers with a width: corners within the solid's box are left between `1e-7` and `1e-6` of an edge. They are not joined; the first attempt is given up before the split and the seeds are moved (`SeedsMoved`). Where no moved attempt rounds, the status is `PartitionFailed` after a few seconds, with a seed nearly repeated on a circle within a few seconds.
- Seeds farther than `1e6` diagonals are refused: a cell vertex is rounded to double, so a cut with only far vertices would be in the wrong place (error about `1e-16` times the distance).
- Seeds are sites of an ordinary Voronoi diagram; the size of a piece is set only by the seed density. A weighted (power) diagram would set sizes directly.
- The cells are built for all seeds at once; the cost of the partition grows with the number of cell triangles.
