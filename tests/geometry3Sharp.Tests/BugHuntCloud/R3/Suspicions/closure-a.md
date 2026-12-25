# mesh_ops/MeshLoopClosure.cs, reader A

Lines read: 1-747 (all), plus MeshExtrudeLoop, MeshLoopSmooth, SimpleHoleFiller, RegionRemesher, MeshValidation, FaceGroupUtil.SetGroupToGroup, Remesher.EdgeLoop (collapse), the existing tests, docs/UPSTREAM_CHANGES.md 344-355. No guide under docs/guides covers the class. No library code calls Close; users call it directly.

## Methods and outputs
- Validate(): ok (IsBoundaryLoop, HasDuplicateTriangles keep what they say).
- Close(): FAULTS 1-4. "Mesh unchanged" on false: ok by reading (every path copies back).
- Close_Flat(): same body, same faults; the throw is documented.
- TargetEdgeLenUnused: ok on every path read.
- FillGroup, ExtrudeGroup: FAULT 1.
- FlatClosePlane: FAULT 3.
- smooth_region, smooth_loop: ok (see dropped S8).
- cleanup_boundary(out result_edges): FAULT 5.
- internal CloseStraight: FAULT 2; rows, inner cap points, volume, closedness ok (U, square, circle; turned and not; up to 3000 edge lengths; volume equals the prism to the rounding of the plane's float normal).
- internal IsAcceptable: passes fault 3 (looks at the nearest vertex only).

## Suspicions, written before testing
S1 FillGroup equal to the next free group id gets lost
S2 ExtrudeGroup in use by old triangles: these are relabelled to 0; the walls never carry ExtrudeGroup
S3 accepted remeshed result: cap not in FlatClosePlane
S4 extruded loop shrinks by the 100 smoothing rounds
S5 U-shaped outline, turned: cap folded onto itself and not found
S6 CloseStraight line 487: slanted loop edge refused
S7 cleanup_boundary.result_edges incomplete
S8 smooth_region(nRings) moves ring nRings + 1
S9 collinear outline vertices in a turned frame: refused
S10 mesh changed after false; non-compact mesh
S11 rows > 1 with a concave outline
S12 TargetEdgeLenUnused wrong
S13 another boundary moved though Close is true
S14 parts that touch are refused
S15 colours / UVs of the new wall

## Red tests

### 1. Close_KeepsTheGroupsOfTheCapAndOfOldTriangles (S1, S2; one cause)
- Close / Close_Flat, lines 142-143, 192, 495, 509. The temporary extrude group is removed with SetGroupToGroup(Mesh, extrude_group, 0) over the whole mesh, not over the new wall.
- a) Square tube, all triangles in group 0, FillGroup = 1. The automatic extrude group is also 1 (the next free id), so the cap goes to 0. Expected 2 cap triangles in group 1 (a square is 2 triangles), returned 0. FillGroup = 2 works.
- b) 24 old triangles in group 3, ExtrudeGroup = 3: all 24 become group 0. Expected 24, returned 0.
- Broken promise: the options themselves, `public int ExtrudeGroup = -1; public int FillGroup = -1;` (37-38); line 191 only says "get rid of extrude group". Return value is true.
- Same on the remeshed path (96-gon tube). Siblings: no other library caller of SetGroupToGroup.

### 2. Close_SlantedSquareTube_IsClosed (S6)
- CloseStraight 487-489, called by Close and Close_Flat. Square tube 2 x 2, rings 0.5 apart, cut y = 0.5 x, plane y = -1: Close returns false (Close_Flat has the same fallback and throws by its documentation).
- Expected true: the walls lie in the four side planes of the tube, all below the slanted loop, and all old triangles lie above it, so nothing overlaps; the cap is a 2 x 2 square. With rings 1.0 apart the same loop and plane give true.
- Cause: `height` is the larger distance of the two loop vertices. The third vertex of the wall triangle, 0.5 above the lower one, is nearer to the plane than the higher one, but above the loop edge. It has to be compared with the edge at its own place.
- Broken promise: line 63 "Returns false ... when the only result found changes other boundaries, misses the plane, or has degenerate or crossing triangles"; line 478 "reaches toward the plane is covered by it": it is not covered.
- Refused in 18 of 48 tested slopes / sizes, exactly those where one loop edge rises by more than the ring distance. Not silent. Siblings: none.

### 3. Close_ShortWall_CapLiesInThePlane (S3)
- Close / Close_Flat line 244. Tube of radius 1, 96 vertices around, 14 rings, plane 0.1 below the loop: Close returns true, cap vertices are up to 0.0343 off the plane (34 % of the depth). Exact 0: every cap vertex must have y = -0.1.
- Stage by stage (same calls outside the class): after the remesh passes 5.6e-17 off, after `smooth_region(Mesh, r.Region.BaseBorderV, 3)` 0.0346. The smoothing reaches 4 rings from the region border, over the short wall into the rim of the cap. The check (355-370) takes the vertex nearest to the plane, so it does not see it.
- Other cases: U outline, edges 0.125, depth 0.2: 0.094 off (47 %); 24-gon, depth 0.5: 0.346 off (69 %). Walls of 1 and 2 on the finer meshes are exact.
- Broken promise: line 8 "Extrudes a boundary loop to a plane and closes it", line 63 (false when it "misses the plane").

### 4. Close_ExtrudedLoopKeepsItsSize (S4)
- Close / Close_Flat 166-172 (100 rounds with Alpha 0.5). Tube of radius 1, 48 vertices around, plane 2 below the loop: Close returns true, cap area 0.251. Exact 24 sin(7.5 deg) = 3.1326 for an extrusion: 92 % lost, the wall is a cone.
- Stages: loop 3.133, after the cleanup 2.988, extruded 2.988, after the loop smoothing 0.283, final 0.254. Volume of the tube with the closure 7.51 instead of 12.00. At depth 0.2 the volume is 5.19, less than the 5.74 of the tube before closing.
- It depends on the number of vertices, not on the shape, and jumps against the straight path, which gives the exact prism for the same tube.
- Broken promise: line 8 "Extrudes a boundary loop to a plane and closes it. Where the remeshed wall cannot be used, the wall is built straight".
- Caveat: line 165 says "smooth the extrude loop", so some smoothing is intended; that the outline goes away is not written anywhere.
- A separate cause from 3: here the cap is exactly in the plane.

### 5. CleanupBoundary_ResultEdgesAreTheWholeLoop (S7)
- public static cleanup_boundary, called by close_flat. Tube with 48 vertices around, target = mean edge length: the loop on the result has about 28 edges, result_edges only about 6. The expected list is that of MeshBoundaryLoops on the result.
- Cause: where the collapse of an inner edge removes a tagged loop edge, the inner edge that takes its place as boundary does not get the tag (Remesher.EdgeLoop.cs 206-209 only clears).
- Broken promise: comment above the method, "The result_edges list is the mapped edges of loop on the resulting mesh, but it is *not* in-order".
- Inside the class only the first edge is used, so the effect there is the needless fallback when all tags are lost. Caveat: the comment at 123 knows that every edge can be "replaced".
- Sibling: every user of AddTrackedEdges / FindConstrainedEdgesBySetID, and the same clearing in Reducer.Collapse.cs 466-469 (not tested).

## Dropped
- S2, second half: walls end in group 0 even with ExtrudeGroup set: allowed by "get rid of extrude group" (191).
- S5: no folded cap in the sweep of U outlines, turned or not.
- S8: smooth_region(nRings) does move ring nRings + 1 (measured 1, 2, 3, 4 for 0, 1, 2, 3), but the vertices of the N rings are all smoothed, as written, and the class counts this way everywhere.
- S9: 300 random frames and scales 1e-5 to 1e3, none refused.
- S10: meshes with id gaps close the same way; false leaves the mesh as it was (by reading).
- S11: volumes equal the exact prism, one boundary left, longest edge as stated.
- S12: all paths read, correct.
- S13: IsAcceptable compares all other boundary edges exactly.
- S14: refusing contact is conservative; not tested.
- S15: nothing is promised.

## Extreme numbers
- None found.
