# mesh_ops/MeshLoopClosure.cs (reader B)

Lines read: 1-747 (all), plus MeshExtrudeLoop, MeshLoopSmooth, SimpleHoleFiller, FaceGroupUtil.SetGroupToGroup, MeshQueries.EdgeLengthStats, parts of MeshFaceSelection / MeshConstraintUtil / DMesh3.Copy, the three existing closure test classes and the rows of docs/UPSTREAM_CHANGES.md. No guide covers the class. No caller in the library, only tests: users call it directly.

## Methods and outputs
- Close: broken (findings 1, 2, 3, 4). "Mesh unchanged" on false: kept in all sweeps.
- Close_Flat: same code, so findings 1, 2, 4; the throw is documented.
- TargetEdgeLen = 0 (automatic): broken with id gaps (4). TargetEdgeLenUnused: ok.
- ExtrudeGroup, FillGroup: broken (2).
- FlatClosePlane, Mesh, InitialBorderLoop: ok (tilted planes and reversed loops tried).
- Validate: ok, passes on the two helper checks.
- smooth_region, smooth_loop, cleanup_boundary (public static): no broken promise found.
- internal CloseStraight: false refusal (3). internal IsAcceptable: too weak (1).

## Suspicions (written before testing)
S1 FillGroup equal to the next free id collides with the id allocated for the walls. S2 ExtrudeGroup equal to a group in use wipes that group. S3 the wall check refuses slanted loop edges. S4 IsAcceptable accepts a result off the plane. S5 sampled mean edge length with id gaps. S6 corner triangles at the loop are clipped and their edges not tracked. S7 plane through the loop. S8 second Close on a closed mesh. S9 true with an open, crossing or inside-out result. S10 false but mesh changed. S11 smooth_loop / cleanup_boundary results. S12 rows and cap points of a long wall.

## Red tests

### 1. Close_FlatSheet_TrueMeansTheCapIsInThePlane (S4) - severe, silent
- Method: Close (and Close_Flat). Input: flat n x n sheet of unit squares, plane at depth d below, all defaults.
- Exact, by hand: a box, volume n*n*d, bottom area n*n. The test only asks for a vertex in the plane and half of that area, to leave room for the documented smoothing.
- n = 12, d = 4: returns true; nearest vertex 0.966 from the plane, cap area 0 of 144, volume 6.09 of 576.
- n = 20, d = 1: returns true; the plane is touched, cap area 0 of 400, volume 91.7 of 400.
- Common, not special: in a sweep of sheets 12 to 30 wide, most remeshed results had under half of the volume. A tube of radius 1 with 48 sides and depth 0.2 also ends in a point (cap area 0.000 of 3.13), while depth 0.01 gives the full cap.
- Cause, two parts read from the code, not isolated by a changed build: 100 rounds of MeshLoopSmooth shrink the new loop (line 171), then the remesh collapses it; IsAcceptable only asks that the nearest changed vertex is within a quarter of the depth (line 370).
- Broken promise: "Returns false, with the mesh unchanged, when the only result found changes other boundaries, misses the plane, ..." (line 64) and the class summary "Extrudes a boundary loop to a plane and closes it" (line 8).
- Siblings: none found; no other class uses MeshLoopSmooth.

### 2. Close_LeavesTheGroupsOfTheInputAndOfTheCap (S1, S2) - medium, silent
- Input: tube with 4 sides, 6 rows. (a) all triangles in group 0, FillGroup = 1 (= MaxGroupID); (b) triangles 24-47 in group 1, ExtrudeGroup = 1.
- Exact, by counting: (a) the square cap has 2 triangles, both in group 1; (b) the 24 input triangles keep group 1.
- Returned: (a) 0 in group 1; (b) 0 left in group 1, all became 0. Close returns true both times.
- Cause: the walls are cleared by group id over the whole mesh (SetGroupToGroup, lines 192 and 509), and AllocateTriangleGroup can give the walls the id the caller chose for the cap. The remeshed path does the same (checked with 32 and 48 sides).
- Broken promise: the public field FillGroup; "get rid of extrude group" (line 191) is about the walls only. An existing test expects FillGroup = 5 to be kept. No comment says ExtrudeGroup may touch other triangles, but none describes the field either, so (b) rests on that.
- Siblings: none; no other library call of SetGroupToGroup.

### 3. Close_SquareTubeCutAtASlant_IsClosed (S3) - medium, visible (false)
- Input: unit square tube, bottom cut from y = 3 to y = 4, top at 6, 6 rows, plane y = 0. Close_Flat does not throw on it, so it keeps a result that Close refuses.
- Exact, by hand: the new walls lie below the line y = 3 + x, the tube above it, the plane is below everything, the outline is the unit square. So the straight closure is clean.
- Returned: false. With a slope of 0.2 instead of 1 it closes. A hexagonal tube fails the same way.
- Cause: the third vertex of a triangle at the loop is compared with the higher end of its edge (`height = Math.Max(...)`, line 487), not with the edge line at that place. Vertex (0, 3.5) is above its edge but below 4.
- Broken promise: line 64 as above, CloseStraight "Returns false ... unless the plane is beyond the whole mesh, the outline does not cross itself and no wall crosses or folds onto the mesh", and docs/UPSTREAM_CHANGES.md:344.
- Siblings: none found.

### 4. Close_AutomaticEdgeLength_WithGapsInTheIds_IsTheMeanEdgeLength (S5) - medium, silent
- Input: sheet of 105 x 105 squares and a tube (32 sides, 12 rows), then the sheet is removed; plane 200 below.
- Exact, brute force over all edges: mean 0.253, so rows of at most 0.506.
- Returned: true, longest edge 54.3 (the test allows 4 x the mean).
- Cause: EdgeLengthStats(Mesh, ..., 1000) (line 102) samples ids; none of the 1001 sampled ids is a live edge (1184 of 34469 are live), so the mean is 0/0 = NaN and every length test is false. Sheet 132 gives NaN too; 155 and 158 are off by over 10 %.
- Broken promise: "0: the mean edge length of the mesh; a large or very long wall is then built straight" (line 34).
- Siblings: the fault is in MeshQueries.EdgeLengthStats with samples > 0; this is the only library caller that passes samples.

## Dropped
- S6, S11: cleanup_boundary returns only part of the loop's edges (9 of 16 on an 8 x 8 sheet); comments in the class say the remesh can replace loop edges, and the ones returned are on the boundary.
- S7: plane through the loop: false on coarse meshes, as documented for degenerate walls. Where it returns true the cap is wrong for the reason in finding 1.
- S8: second Close on a closed coarse sheet returns false, mesh unchanged. Not tried after a remeshed closure; the loop is no longer valid there (Validate).
- S9: no open, crossing or inside-out result in 352 closures of tubes and sheets (crossings checked between triangles without a shared vertex).
- S10: triangle and vertex counts unchanged after every false; Copy also restores groups, colours and UVs (read, not tested).
- S12: rows at 100 and 300 are within two edge lengths; one row above 500000 triangles is documented.

## Extreme numbers
None found.
