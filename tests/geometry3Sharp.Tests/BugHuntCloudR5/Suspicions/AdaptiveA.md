# AdaptiveDualContouring (reader AdaptiveA)

Read: mesh_generators/AdaptiveDualContouring.cs (all), DC_ADAPTIVE_SIMPLIFICATION.md, the existing tests, the benchmark README;
of DualContouring: Generate, generate_simplified, solve_qef, sampling, patches, quad split, resolve.
Check by calculation: `calc/dc.py`, a Python port of the method written from the source (grid, bisection, patches, QEF, quads, clustering,
degenerate / turned / manifold checks, caps). Not ported: the exact intersection check, face fans, the edge vertices and forced diagonals of the envelope criterion.
No C# was run.

## Public members
- [x] Implicit, IsoValue, InsideIsLess, Bounds, CellSize: passed on unchanged
- [x] Tolerance: 0, 0.1, 0.15, 0.25, 0.5; negative / NaN gives the uniform contour -> S1, S2
- [x] MaxLevel: 0 and negative give the uniform contour; above 30 is cut to 30 consistently
- [x] QEFEigenTolerance, QEFCellMargin: passed on; the margin of a block is relative to one fine cell, as documented
- [x] ParallelCompute: per-slot writes, sorted culprits
- [x] CancelF: Mesh null
- [x] Mesh -> S1; UniformTriangles / UniformVertices, Clusters, MergedVertices, ClustersByLevel, CheckRounds, RejectedClusters, BaseRepairs, NonManifoldTriangles: right
- [x] BaseSelfIntersectionFree, SelfIntersectionFree -> S2
- [x] PhaseMilliseconds, BasePhaseMilliseconds -> S9
- [x] Second Generate on one instance: outputs reset (but BasePhaseMilliseconds, S10)

## Suspicions
S1 KEPT  a tube (rod, bar on a body, through hole) or a whole small part within Tolerance of its axis / center vanishes without a report
S2 KEPT  SelfIntersectionFree and BaseSelfIntersectionFree are false for an empty contour with Tolerance > 0
S3 dropped  wrong diagonal of a fine quad on a crease grows with the block: 10 tilted / chamfered / ridged boxes, tolerance 0.25: error inside the triangles at most 0.29 cells
S4 dropped  Key(mlev, Root) of an inherited component could name another root: same vertex set, so the same smallest id
S5 dropped  a triangle left out by AppendTriangle could be missed: its edges stay boundary edges at a checked vertex
S6 dropped  two coincident triangles (a pillow) could pass: IntersectsBeyondShared gives true for three shared corners on one side
S7 dropped  attempt 2 checks only triangles at merged vertices: the other pairs were checked in the repaired uniform contour
S8 moved to OpenContract  thin plates lose volume at the rim
S9 dropped  "simplify" time holds only the last attempt while "contour" is the sum: a time, no promise
S10 dropped  BasePhaseMilliseconds is not reset if the contour throws: no result is given then

### S1 a tube or part thinner than twice the tolerance vanishes
- Method: Simplifier.evaluate / assemble (lines 269-294, 415-459). Callers: DualContouring.generate_simplified, so the default of DualContouring
  for a dense Implicit; ContourDemo.
- Cause: a component merges if all its Hermite planes are within Tolerance of one vertex. Nothing asks whether the component is a disc.
  A ring around a rod, or a closed part, also becomes one vertex. All triangles between two such vertices have two equal corners and are skipped
  (line 418); an isolated vertex counts as fine (line 249). The remaining mesh is closed and manifold, so every check passes.
- Simplest input: box center (7.5, 5, 5), half extents (5, 0.2, 0.2), CellSize 1, Bounds 0..16, default Tolerance 0.25.
- Expected: a rod of 10 x 0.4 x 0.4, volume 1.6 (uniform contour: 84 triangles, volume 1.6).
- Got: 0 triangles and 2 isolated vertices, (2.5, 5, 5) and (12.5, 5, 5). By hand: all planes y = 5 +- 0.2, z = 5 +- 0.2 are 0.2 <= 0.25 from the axis; blocks
  of 8 cells merge (x 0..7 and 8..15); the block of 16 does not (planes x = 2.5 and 12.5). CheckRounds 1, RejectedClusters 0, SelfIntersectionFree true.
- Also: the same rod on a cube is gone (6.3 cells of it). A hole of 0.4 x 0.4 cells through 8.4 cells is closed (Euler characteristic 0 becomes 2).
  A ball of radius 0.24 cells at a node is gone. With Tolerance 0.5 (documented range "About 0.1 to 0.5", line 41) a rod of 0.8 x 0.8 cells is gone.
  At Tolerance 0.15 the rod stays.
- Broken promise: DC_ADAPTIVE_SIMPLIFICATION.md section 4: "The topology of the base is kept, not improved."; section 3: "every vertex link one cycle";
  AdaptiveDualContouring.cs:9-10 "flat regions get large triangles and fine cells stay at edges, corners and curved parts".
- Siblings: none in the folder; DualContouring has it through Simplify = true.
- Test: TubeThinnerThanTwiceTheTolerance_StaysInTheResult

### S2 an empty contour is reported as not free of self-intersections
- Method: Generate, lines 111-115. The first contour runs with ResolveSelfIntersections false, so its flag is false (nothing checked). For 0 triangles
  Generate returns with that flag. With Tolerance 0 the check runs on 0 triangles and gives true.
- Callers: DualContouring.generate_simplified copies the flag (Simplify true: false; Simplify false: true).
- Simplest input: field 1 + x on Bounds 0..16, InsideIsLess: no surface.
- Expected: true (no triangle, so no pair). Got: false.
- Broken promise: AdaptiveDualContouring.cs:74 "true if the last Generate found no intersecting pair"; line 70 "whether the uniform contour had no
  self-intersections left".
- Test: EmptyContour_IsSelfIntersectionFree (the row with Tolerance 0 passes today)

## OpenContract
- Thin plates lose volume: where top and bottom are joined inside a block at the rim, both merge into one vertex at mid thickness. A plate of 9.5 x 6.2 x 0.35 cells
  keeps 57 % of its volume at Tolerance 0.25 (port). Every point stays within the tolerance, and the documents say nothing about volume.

## Extreme numbers
- none found

## DualContouring (for another hunt)
- DualContouring.cs:415 the crossings of the last uniform run are kept: a second Generate on one instance after a change of Implicit, IsoValue, Bounds or CellSize uses the old ones (only SetRefinement, line 231, or a call of FindCrossings renews them)
- DualContouring.cs:367 for the same reason, setting Simplify = true after a uniform run has no effect (crossings != null)
- DualContouring.cs:386 SelfIntersectionFree is copied, so S1 and S2 show there with default options
- DualContouring.cs:375-400 ResultReversed is not copied from the inner contour, and ReverseResult is not passed on (both internal)
