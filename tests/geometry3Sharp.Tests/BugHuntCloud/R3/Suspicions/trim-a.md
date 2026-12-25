# Reader A: MeshTrimLoop, MeshLocalParam

No guide under `docs/guides` covers either class. No code of the library itself calls them (only tests, `tools/MeshFuzzPilot` and a benchmark).
All red tests are silent faults: the call returns true or a plausible number.

## mesh_ops/MeshTrimLoop.cs (lines 1-327 read; helpers MeshFacesFromLoop, MeshFaceSelection, RegionRemesher, projection targets, Remesher moves)

Methods and outputs
- both constructors (tSeedTID, vSeedPt): NOT kept, a seed inside the loop can remove the other side
- Validate: always Ok, marked TODO; no finding
- Trim, return value and Mesh: closed single mesh, seed away from the line: kept (0.7500 of the sphere left, exact 0.75; one loop; groups kept; also non-compact). NOT kept: see the six tests
- Trim false leaves Mesh unchanged: kept in every false case seen
- RemeshBorderRings, RemeshRounds: only read, passed on unchanged
- TargetEdgeLength: kept (mean border edge 0.048 for 0.05, 0.41 for 0.4)
- SmoothingAlpha: NOT kept at 0
- Spatial, TrimLine: Spatial is cached and goes stale (second Trim)

Suspicions: T1 other components deleted; T2 old border moved on an open mesh; T3 selection empty after LocalOptimize; T4 second Trim; T5 sparse curve points; T6 border off the curve; T7 groups, colours, UVs, normals; T8 non-compact mesh, reversed curve; T9 result of BackPropropagate ignored; T10 TargetEdgeLength, SmoothingAlpha 0; T11 (found with T5) seed on a triangle the curve crosses.

### SeedPointInsideTheLoopOnACutTriangle_RemovesTheEnclosedSide (T11)
- Method: Trim, constructor with vSeedPt (the tSeedTID constructor passes the same id on).
- Input: box [-1,1]^3, 0.1 grid; square with half side 0.55 on the top face, 60 points per side; seed (0.53, 0.01, 1), strictly inside the square.
- Exact removed area 1.1^2 = 1.21 (hand). Returned: true, 22.80 of 24 removed: the outside is deleted, the square stays. Seed (-0.53, 0.01, 1) removes 1.207, correct.
- On a unit sphere (12 edge vertices, cap above y = 0.5), seeds at y = 0.51 to 0.53: 12 of 40 seeds around the ring remove the wrong side.
- Cause: the seed triangle is on the path; the flood fill leaves it through its only free edge, which can lead outside (MeshFacesFromLoop.find_interior_from_seed, line 120).
- Broken promise: MeshTrimLoop.cs:59 "Remove the region of mesh enclosed by the closed curve trimline. vSeedPt is a point on the mesh inside that region."
- Sibling: MeshFacesFromLoop with a seed (same cause, read by somebody else).

### LoopWithLongSegmentsOnAFlatFace_RemovesTheEnclosedArea (T5)
- Method: Trim. Input: same box, triangle (0,0.6), (0.6,-0.5), (-0.6,-0.5) on the top face, only its 3 corners as curve points, seed near the centroid.
- Exact removed area 1.2 * 1.1 / 2 = 0.66, nothing folded over (hand). Returned: true, 0.529 removed and 0.054 of the top face lies upside down.
- The same triangle with 60 points per side: 0.649 removed, nothing folded. With the 3 points and a 0.05 grid: all 24 of 24 removed, true.
- Cause: two curve points are joined by the shortest chain of triangles, not along the segment; the chain is up to 0.32 off the line here (MeshFacesFromLoop.find_path, line 192).
- Broken promise: MeshTrimLoop.cs:82 "Remove the triangles enclosed by TrimLine and remesh the resulting boundary loop to conform to it."; MeshFacesFromLoop.cs:9 "Find mesh triangles enclosed by a curve embedded in the mesh". No comment asks for a point spacing.
- Sibling: MeshFacesFromLoop, both constructors.

### SecondTrim_KeepsTheMeshOutsideTheLoop (T4)
- Method: Trim, called twice on one object. Input: unit sphere, 8 edge vertices, 64-point circle at y = 0.5, seed (0,1,0), TargetEdgeLength 0.08.
- Exact: the cap is a quarter of the sphere, 0.75 stays (2 pi r h); after the first call nothing enclosed is left, so it must stay 0.75. First call 0.7495, second call true and 0.029 left.
- Cause: Trim keeps the Spatial and seed_tri of the old mesh; the remesh reuses the freed triangle ids, so old ids name other triangles. With the default edge length the ids are not all reused, and the call throws ArgumentOutOfRangeException with the mesh unchanged (all 16 cases tried). The test accepts that exception.
- Broken promise: MeshTrimLoop.cs:82 as above; a caller who gave no Spatial is not told that the object is for one use.

### OtherComponentNotTouchedByTheLoop_IsKept (T1)
- Method: Trim. Input: unit sphere plus a second closed sphere of radius 0.5 at x = 5; cap cut from the first.
- Exact: the second sphere keeps its area 3.10767 (measured before the call). Returned: true, 0 left.
- Cause: lines 121-127 keep only the component with most triangles, whether the cut made the others or not. The code does this on purpose, but no public comment says so.
- Broken promise: MeshTrimLoop.cs:43 "Remove the region of mesh enclosed by the closed curve trimline."
- Cutting the smaller sphere gives false with the mesh unchanged; an existing test fixes that, so it is not reported.

### OpenMeshCutAlongItsBorder_KeepsTheOldBorderInPlaceWhenTrimSucceeds (T2)
- Method: Trim. Input: flat 2 x 2 sheet, 0.1 grid; the curve is the outline of the right half, seed (1.5, 1, 0).
- Exact: left half, area 2, x from 0 (hand). Returned: true, area 0.961, x from 0.3: the three uncut sides were pulled towards the curve. A false would pass the test.
- Cause: the one loop left holds the cut and the old border, and all of it is tied to the curve (line 172).
- Broken promise: MeshTrimLoop.cs:11 "adapt the new boundary loop to conform to the loop"; line 84 covers open inputs ("On open or more complex inputs, the cut runs twice ... to confirm a single valid boundary loop").
- Weak point: line 26 lists "handle cases where input mesh has open borders" as a TODO. That says it is unsupported, not that true comes back with a damaged mesh.

### SmoothingAlphaZero_BoundaryLiesOnTheLoop (T10)
- Method: Trim with SmoothingAlpha = 0. Input: unit sphere, 16 edge vertices, 64-point circle at y = 0.5.
- Exact: every border vertex at y = 0.5 (all curve points have it). Returned: true, up to 0.091 off; with alpha 0.001 the distance to the curve is at most 0.0007.
- Cause: constrained vertices are projected only in the smoothing pass, which is skipped at 0 (Remesher.Pass.cs:231); the projection pass skips them (Remesher.Moves.cs:437).
- Broken promise: MeshTrimLoop.cs:35 "valid range is [0,1]" with line 82 "conform to it".
- Siblings (read, not tested): any Remesher or RegionRemesher use with SmoothSpeedT = 0 and vertices tied to a target.

Dropped
- T3: selection empty after LocalOptimize: not reached; a tiny loop gives false, mesh unchanged.
- T6: border off the curve with alpha above 0: at most the gap between the circle and the faceted sphere.
- T7: colours and UVs lag behind the smoothed vertices (0.09 and 0.16), but that is how Remesher moves vertices; groups are right.
- T8: non-compact mesh and reversed curve: right.
- T9: BackPropropagate ignored: no input found where it fails.

Seen, not tested: on a coarse box (0.25 grid) more area goes than enclosed, because the remeshed rings reach the box edges and round them off. No comment promises to keep creases.

## mesh_ops/MeshLocalParam.cs (lines 1-320 read; helpers DynamicPriorityQueue, SparseObjectList, MemoryPool, Frame3f, Quaternionf, Matrix2f)

Methods and outputs
- constructor, TransformUV, ApplyUVs: kept (TransformUV only read)
- ComputeToMaxDistance: UVs right on flat grids in all three modes, except the error in P4
- Reset: NOT kept for MaxUVDistance
- MaxGraphDistance: kept as "encountered"
- MaxUVDistance: NOT kept
- GetUV: NOT kept for reached, not computed vertices

Suspicions: P1 MaxUVDistance squared after the early return; P2 Reset leaves it; P3 GetUV gives (0,0); P4 sine from a float cosine; P5 MaxGraphDistance above the limit; P6 Reset leaves queue or pool state; P7 seeds beyond the limit are applied; P8 rotation sign, opposite normals.

All tests use an 11 x 11 flat grid with spacing 1 unless noted; on a plane the exponential map is the plane itself, so the exact UV is the grid position (hand).

### MaxUVDistance_WhenTheRadiusStopsTheSearch_IsTheLargestUVLength (P1)
- Input: seed at a corner, radius 3.5. Exact sqrt(10) = 3.1623 (vertex (3,1) or (1,3) is the farthest computed one). Returned 10.
- Cause: the early return (line 105) skips the square root at line 129. Happens whenever the radius is smaller than the mesh, the normal use.
- Broken promise: the name MaxUVDistance (line 152), and the full run, which returns the distance.

### MaxUVDistance_AfterReset_BelongsToTheNewSeed (P2)
- Input: spacing 0.05; full run from a corner, Reset, full run from the centre. Exact sqrt(2) * 0.25 = 0.35355. Returned 0.8409.
- Cause: Reset (line 73) sets max_graph_distance back but not max_uv_distance; the old distance is then compared with new squares.
- Broken promise: line 146 "maximum distance encountered during the Compute()" for the sister property; Reset restores the constructor state for everything else.

### GetUV_OfAVertexBeyondTheRadius_IsInvalidUV (P3)
- Input: as P1, vertex 4 at distance 4. Expected InvalidUV. Returned (0,0), which is the UV of the seed. 9 vertices are affected in this grid.
- Cause: neighbours are created with uv zero before they are computed; GetUV does not look at frozen, ApplyUVs does.
- Broken promise: line 157 "Get the computed uv at node id"; line 16 InvalidUV.

### ExponentialMap_OfATiltedPlane_IsThePlaneItself (P4)
- Input: the grid in the plane with normal (1,2,3), mode ExponentialMap, seed at a corner. Exact: grid position. Returned: up to 0.0044 off at distance 14. The default mode is 0.0046 off.
- Not rounding of the input: 1 ulp of a position or of the normal moves the exact UV by about 1e-6, so the error is about 4000 times that.
- Cause: line 206 takes the sine as sqrt(1 - cos^2) in float; a cosine 1 ulp below 1 gives an angle of 3.5e-4. The cross product at line 207 holds the sine directly. Shows when both frames have nearly the same X axis, the usual case.
- Broken promise: line 10 "Local parameterization of a mesh around a seed (exponential map)".

Siblings: DijkstraGraphDistance has the same shape, but resets its maximum and keeps no squared value. No other float sine from a cosine near 1 was found in the library by grep.

Dropped
- P5: MaxGraphDistance is 3.83 for radius 3.5: the comment says "encountered".
- P6: UVs after Reset are right.
- P7: seeds beyond the radius: the radius is measured from the seeds.
- P8: signs are right for six normals, also (0,0,-1).

## Extreme numbers
None found.
