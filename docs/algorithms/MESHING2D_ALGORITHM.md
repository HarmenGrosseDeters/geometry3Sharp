# 2D meshing: constrained Delaunay and quality meshes

How `DelaunayMesh2`, `ConstrainedDelaunayMesh2` and `QualityMesh2` turn points and outlines into triangles, and what the result promises. Usage is in the [2D meshing guide](../guides/meshing-2d-and-tet.md); dead ends and traps are in [MESHING2D_NOTES.md](../internal/design/MESHING2D_NOTES.md).

## The problem

Given points, line segments and rings (outlines and holes) in the plane, cover the region with triangles. The segments must appear as triangle edges. For simulation, the triangles should also not be too thin or too large, using as few extra points as possible.

Two things make it hard in practice. Real input crosses and nearly touches itself. And doubles cannot store the crossing point of two segments exactly, so a naive mesher makes turned-over triangles or fails.

## The idea

A **Delaunay** triangulation is the one where no point lies inside the circle through the corners of any triangle. Among all triangulations of the same points it avoids thin triangles best. A **constrained** Delaunay triangulation keeps given segments as edges and asks the circle property only as far as the segments allow.

To get quality, add points (**Steiner points**) where triangles are bad. Ruppert (1995) showed that putting them at the centres of the circumcircles of bad triangles, and halving segments that such a point would crowd, ends with good angles.

All decisions about which side of a line or circle a point is on use exact predicates, so a rounding error never changes the structure of the mesh.

## The steps

```
points, segments, rings, holes, regions
  -> [snap rounding]        only with an explicit SnapTolerance
  -> [wedge collapse]       only with WedgeTolerance
  -> Delaunay of the points
  -> insert the segments    (split at crossings)
  -> mark the domain        (outer rings, holes, regions)
  -> [refine]               QualityMesh2
  -> [coarsen, smooth]      opt-in
```

**Points only.** `DelaunayMesh2` inserts points one by one (Bowyer and Watson), in a spatially coherent random-looking order that is the same every run, finding each place by walking through the triangles. From 16,384 points it splits the set into fixed parts, triangulates them in parallel and stitches the seams (Dwyer; Guibas and Stolfi); the result is the same for any number of threads. Where four or more points lie on one circle, the cell is triangulated as a fan from the smallest index, so the answer does not depend on insertion order. The finished mesh is checked once; a defect gives `Failed`, not a bad mesh.

**Snap rounding** (opt-in) moves every input point to the centre of a pixel of the chosen width and routes each segment through the pixels it touches (Hobby 1999), then repairs edges that pass too close to a vertex (Belussi et al. 2016). Afterwards vertices and edges keep at least half a pixel apart.

**Constraints.** Each segment is found or forced into the triangulation by walking along it and flipping edges (Lawson; Sloan 1993). Segments go in in input order; if they cross far more edges than ordinary inputs do (long parallel sides, eg a sheared comb), the remaining ones go in in a fixed random order, which keeps the time near n log n instead of n^2 if the segments do not cross (Shewchuk and Brown 2015). A segment that crosses many others stays expensive in any order. Where segments cross, the crossing is computed exactly, rounded to the nearest double, and both pieces run through it. A vertex closer to a segment than the automatic tolerance, 2^-41 of the larger of the largest coordinate and the extent, becomes a vertex of it. Input points that close are merged.

**Domain.** A point is inside if the innermost ring around it is an outer ring; without outer rings, if it is in the convex hull and in no hole. So an island in a lake is meshed. Hole seeds and region labels are applied to the triangles.

**Refinement** (`QualityMesh2`). Until every triangle meets the minimum angle (default 20 degrees), maximum area and size function:

1. A segment with a point inside its protected area is split first.
2. Otherwise a bad triangle gets a new point near its circumcentre (an *off-centre*, Üngör 2004, chosen among a few candidates by how many bad triangles it removes). If that point would crowd a segment, the segment is split instead.
3. Next to sharp input corners, segments are split at powers of two from the corner, so the splits cannot chase each other.

By default a segment's protected area is a narrow lens up to an angle bound of 25.65 degrees and the full circle above it. With `Conforming`, it is always the circle, and every triangle is Delaunay, also across segments.

**After refinement** (opt-in): remove free points where the mesh stays within bounds (`ReduceSteiner`), move them to improve angles (`SmoothingPasses`), or run rounds of removal, two-into-one moves and smoothing (`CoarseningRounds`).

## What is guaranteed and what is not

| Claim | Status |
|---|---|
| The output is a valid triangulation on its double coordinates (counter-clockwise, consistent neighbours) | guaranteed by exact predicates; `DelaunayMesh2` checks its result before returning |
| Same bits for the same input, for any thread count and, for points alone, for 2^k scalings | guaranteed and tested |
| Input segments stay edges, at most a few units in the last place off (noding) | by construction; with `SnapTolerance` up to about two pixels |
| All triangles meet the angle bound | **not** guaranteed: angles forced by the input remain; runs stop at the Steiner limit; they are listed in `BadTriangles` |
| Refinement terminates | for angle bounds up to about 33 degrees on ordinary input it does; the classical proof does not cover off-centres, snap grids and small input angles, so this is measured. Every run is bounded by `SteinerLimit` (default 10 x (points + segments) + 100,000) |
| `MaxAngle` | best effort only |
| Bad input | invalid arguments throw; otherwise the status is `Empty` or `Failed` (with a failure kind such as `CrossingConstraints`), never an invalid mesh |

## Limits

- Coordinates beyond 1e70 are rejected. Wide ratios of scale (around 2^41 in aspect) can give `Empty`.
- Where the input has a very small angle, the triangles in that corner keep it.
- Refining near a locked segment (never split) can leave bad triangles whose circumcentre lies behind it. Off the grid a
  refinement point within rounding of a locked segment counts as on it: a vertex there would leave a triangle without area.
- On strongly graded domains this mesher makes more triangles than the best known reference.

## Measured

| What | Result | Source |
|---|---|---|
| Triangles on three strongly graded cases, against a reference mesher as a black box | 1.4 to 2.0 times as many; with `ReduceSteiner` 1.34 to 1.71 | [MESHING2D_GRADING.md](../internal/design/MESHING2D_GRADING.md), [guide](../guides/meshing-2d-and-tet.md) |
| `DelaunayMesh2`, 1,000,000 points, divide-and-conquer against the single-tree build, 2 threads | 1.1 to 1.5 times faster | [Meshing2Benchmark](../../benchmarks/Meshing2Benchmark/README.md) |

Correctness is judged by an independent oracle with exact integer arithmetic that shares no code with the library ([Meshing2Benchmark](../../benchmarks/Meshing2Benchmark/README.md)).

## Prior art

Refinement follows J. Ruppert (J. Algorithms 1995) and J. R. Shewchuk, *Delaunay refinement algorithms for triangular mesh generation* (2002), with A. Üngör's off-centres (2004); the point insertion follows the book of S.-W. Cheng, T. K. Dey and J. R. Shewchuk, *Delaunay Mesh Generation* (2012); snap rounding follows J. D. Hobby (1999) with the restore step of Belussi et al. (2016). The mesher was written clean-room from [a behaviour specification](../internal/design/MESHING2D_SPEC.md) and the literature; [MESHING2D_PROVENANCE.md](../internal/design/MESHING2D_PROVENANCE.md) names the source of each routine and says what was read.
