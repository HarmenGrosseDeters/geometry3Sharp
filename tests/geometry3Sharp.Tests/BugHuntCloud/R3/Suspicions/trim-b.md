# Reader B: MeshTrimLoop.cs, MeshLocalParam.cs

Read whole: MeshTrimLoop.cs (327 lines), MeshLocalParam.cs (320 lines), the callee MeshFacesFromLoop.cs (230 lines). In part: RegionRemesher, MeshEditor.ReinsertSubmesh,
DSubmesh3, the remesher's pass, smoothing and projection, ConstrainVtxLoopTo, DCurveProjectionTarget, DynamicPriorityQueue, SparseObjectList, MemoryPool, DijkstraGraphDistance, Frame3f, Quaternionf.
No guide covers either class (grep). Neither class is called by library code (grep outside tests, benchmarks, tools): users call them directly.

## Methods and outputs
MeshTrimLoop: constructors (seed triangle, seed point) ok; Validate() always Ok (marked TODO, not counted); Trim() return value NOT ok (T1, T2, T3, T5); Mesh after Trim NOT ok (same, and T6);
fields RemeshBorderRings, TargetEdgeLength, RemeshRounds ok, SmoothingAlpha NOT ok at 0 (T6); Mesh unchanged after false: ok on the open grid.
MeshLocalParam: ComputeToMaxDistance: vertex set ok, UVs of PlanarProjection ok, UVs of the two exponential modes NOT ok (P6); Reset() NOT ok (P2); TransformUV ok; MaxGraphDistance ok
("encountered"); MaxUVDistance NOT ok (P1, P2); GetUV NOT ok (P3); ApplyUVs ok; InvalidUV ok.

## Suspicions, written before testing
### MeshLocalParam.cs
P1 MaxUVDistance is the squared distance when the walk stops at fMaxGraphDistance (early return skips the sqrt, line 105).
P2 Reset() does not reset max_uv_distance: the second run reports the maximum of the first (line 78).
P3 GetUV of a vertex that was reached but not computed is (0,0), not InvalidUV; ApplyUVs skips it.
P4 MaxGraphDistance is larger than fMaxGraphDistance after a stopped walk.
P5 Seeds beyond fMaxGraphDistance are output (frozen before their distance is checked).
P6 sin from sqrt(1 - cos^2) in float loses half the digits when the frames agree: rotation error up to 3e-4 on a flat mesh.
P7 Sign or matrix order of the frame rotation in propagate_uv.
P8 Second run after Reset() gives other UVs (pooled nodes).
P9 TransformUV leaves reached nodes at other values, MaxUVDistance unchanged.
### MeshTrimLoop.cs
T1 A mesh of two parts: the part without the curve is deleted, Trim() returns true.
T2 Open mesh, curve in the border triangles: the old border becomes part of the loop and is pulled onto the curve, Trim() returns true.
T3 Trim() a second time uses triangle ids of the original mesh.
T4 The result of BackPropropagate() is ignored.
T5 Folded triangles / wrong area on a flat face (circle, square, few curve points, large targets).
T6 The boundary is not on the curve after Trim() (SmoothingAlpha 0, TargetEdgeLength set).
T7 Non-compact mesh, reversed orientation: other result.
T8 Attributes lost at the border region.
T9 Default TargetEdgeLength is not the average border edge length.
T10 (found while testing T5) A curve with few points: the selected region does not follow the curve.

## Red tests: MeshLocalParam_B_Tests.cs (all red, 5 cases)
Common: flat square grid, seed in the centre vertex, no library caller.

1. MaxUVDistance_StoppedAtMaxGraphDistance_IsTheLargestUVLength (P1)
   Input: grid in z = 0, spacing 1/8, fMaxGraphDistance 0.5. Exact 0.5 (hand: the vertex (0.5, 0) is reached along the axis with distance 0.5; no vertex within graph distance 0.5 is farther).
   Returned 0.25 = 0.5^2. Cause: `return` in line 105 skips the square root in line 129. Any walk that stops at the limit is hit; error unbounded (d^2 instead of d).
   Broken: name and getter `MaxUVDistance` (152); line 129 itself takes the root. Siblings: none found.
2. MaxUVDistance_SameRunAfterReset_IsTheSame (P2)
   Input: grid spacing 1/16, 8 x 8 cells, limit 100, run, Reset(), same run. Exact 0.25 * sqrt(2) = 0.353553 (corner). First run right, second 0.594604 = sqrt(0.353553).
   Cause: Reset() (73-79) resets max_graph_distance but not max_uv_distance; the old value, already a root, is compared with squares and rooted again.
   Broken: Reset() and the constructor, which sets both (68-69). Sibling DijkstraGraphDistance.Reset resets its maximum (right).
3. GetUV_VertexBeyondMaxGraphDistance_IsInvalidUV (P3)
   Input: as 1, vertex (0.625, 0), graph distance 0.625 > 0.5. Expected InvalidUV, returned (0, 0), the UV of the seed. About 80 of 1681 vertices around the region in a 41 x 41 grid with limit 0.6.
   Cause: GetUV tests only `g == null`, not `g.frozen`. The control in the test, the far corner that was never reached, returns InvalidUV.
   Broken: "Get the computed uv at node id" (157), "Compute distances that are less/equal to fMaxDistance" (84). ApplyUVs (173) and TransformUV (138) test frozen, and the sibling DijkstraGraphDistance.GetDistance (493) does too.
4. ExponentialMap_FlatMesh_IsThePlaneCoordinates, 2 cases: ExponentialMap, ExponentialMap_UpwindAvg (P6)
   Input: grid 2 x 2, spacing 0.05, plane turned by 10 to 80 degrees about (1, 2, 3), the exact normal at each vertex, seed frame `new Frame3f(origin, normal)`.
   Exact: on a plane the exponential map is the pair of plane coordinates (dot products with the frame axes in double). Error 4.9e-4 at distance 1.41 (turn of 10 degrees); bound in the test 2e-5.
   PlanarProjection, same float inputs: at most 3e-7. 1 ulp of the normal or frame moves the answer by about 1.7e-7, so the error is about 3000 times that.
   Cause: propagate_uv, lines 203-206: sin = sqrt(1 - cos^2) in float; cos one ulp below 1 gives sin 3.5e-4 instead of 0, a turn at every step. The cross product computed in line 207 holds the right sine.
   Hits any seed frame nearly aligned with the vertex frames (1e-3 rad: 3e-5 to 2e-4 error; 0.7 rad: below 1e-6), and `new Frame3f(p, n)` is the usual one. Some orientations are lucky (cos exactly 1).
   Broken: "Local parameterization of a mesh around a seed (exponential map)" (10). No comment allows it; line 205 only guards against a negative root. Siblings: no other float sqrt(1 - cos^2) of this kind found (Quaternionf.cs:263 is used only where w is small).

## Red tests: MeshTrimLoop_B_Tests.cs (all red, 5 tests). Box = cube [-1, 1]^3, area 24; circle = 48 points, radius 0.5, polygon area 0.7832, on the face z = 1.

5. Trim_MeshOfTwoParts_KeepsThePartWithoutTheCurve (T1)
   Input: box (12 vertices per edge) and a second box at x = 5; circle on the first. Exact: second box unchanged, area 24. Returned true, area 0: the box is gone.
   Cause: lines 119-127 delete every component but the largest one by triangle count, also those the cut did not create.
   Broken: "Remove the region of mesh enclosed by the closed curve trimline" (43, 59). The Trim() comment (82-86) speaks of multi-component input and does not mention it. With the curve on the smaller part Trim() returns false (known, PartialEditRollbackTests), so the outcome depends on which part has more triangles.
6. Trim_OpenMeshCurveNearTheBorder_RemovesOnlyTheEnclosedRegionOrFails (T2)
   Input: flat grid [-1, 1]^2, spacing 0.1, circle around (0.45, 0): inside the mesh, 0.05 from the border. Exact area left 4 - 0.7832 = 3.217, or false with 4. Returned true, area 1.14, x from -0.7 to 0.1.
   Cause: the border triangles are removed too, so hole and old border form one loop; the check `loops.Count != 1` passes and the whole old border is constrained to the curve (172).
   Broken: "On open or more complex inputs, the cut runs twice (first on a copy to confirm a single valid boundary loop ...) so failed calls leave Mesh unchanged" (84-86).
   Caveat: the class has "TODO: handle cases where input mesh has open borders" (26) and "[TODO] to support trimming mesh w/ existing holes" (140). I count it because the refusal these lead to does not happen: the call reports success. Least certain of the list.
7. Trim_SmoothingAlphaZero_BoundaryIsOnTheCurve (T6)
   Input: box, 20 vertices per edge (edge 0.105), circle, SmoothingAlpha = 0. Expected: boundary vertices on the curve, distance 0. Returned true, distance up to 0.137, more than an edge length. Control: with 0.01 and 1.0 the same check passes at 1e-6.
   Cause: the remesher moves constrained vertices to their curve only in the smoothing pass, which it skips at speed 0 (Remesher.Pass.cs:231; FullProjectionPass skips constrained vertices).
   Broken: "valid range is [0,1]" (35), "adapt the new boundary loop to conform to the loop" (11-12), "remesh the resulting boundary loop to conform to it" (82).
   Siblings to check, not tested: other users of ConstrainVtxLoopTo / ConstrainVtxSpanTo with smoothing off (MeshLoopClosure.cs:204, MeshTopology.cs:74 and 79).
8. Trim_SecondCall_RemovesNothingOutsideTheCurve (T3)
   Input: box, 12 vertices per edge, circle, TargetEdgeLength 0.03, Trim() twice. Expected: the second call finds the region gone, area stays near 23.17 (or false, or an exception). Returned true, area 1.08: 95 % of the box deleted.
   Cause: Spatial (built in the first call) and seed_tri hold ids of the original mesh; the first call changed Mesh, so the ids name other triangles.
   Broken: "Remove the region of mesh enclosed by the closed curve" (43). In 16 runs (12 to 40 vertices per edge, 4 edge lengths): 5 threw ArgumentOutOfRangeException, 1 returned false, 9 returned true with little further loss (at most 0.14), 1 lost the box. Rare use.
9. Trim_TriangleCurveOfThreePointsOnAFlatFace_RemovesTheInsideOnly (T10)
   Input: box, 20 vertices per edge, curve = triangle (-0.6, -0.6), (0.6, -0.6), (0, 0.6) on z = 1, seed (0.01, 0.02, 1), which is 0.25 inside the curve. Exact 0.72 (1.2 * 1.2 / 2). Returned true, removed 23.33 of 24.
   Control: the same curve with 30 points per side removes 0.718.
   Cause is in MeshFacesFromLoop.find_path (192), read by somebody else: between two curve points it takes the path with the fewest triangles, not the one along the segment; here it strays up to 0.36 (3 edges), the seed ends up outside, and the flood takes the rest of the box. May be the same cause as a finding of that reader; merge if so.
   Broken: "Remove the region of mesh enclosed by the closed curve" (43, 59). The comments ask for a closed curve on or near the surface, not for one point per triangle. With other shapes the seed stays inside, but up to 0.12 of area is folded over on the flat face.

## Dropped suspicions
P4 MaxGraphDistance above the limit (0.6036 at 0.6): the comment says "maximum distance encountered".
P5 seed vertices beyond the limit get UVs: the caller names them and their UVs are right.
P7 sign and order of the rotation: right, a cylinder unrolls with error 3e-4 at spacing 0.05 for three frame angles.
P8 pooled nodes after Reset(): the largest UV of the second run is right; the maximum is finding 2.
P9 TransformUV skips reached vertices: their UV is not valid anyway (finding 3); MaxUVDistance is documented for Compute only.
T4 ignored result of BackPropropagate: no input found where it is false; every result was valid with one loop. Not proven impossible.
T5 folded triangles with a dense curve and a set TargetEdgeLength (1 to 3 triangles): PreventNormalFlips is documented as off by default. Areas right to about 1 % at 40 vertices per edge; on coarse boxes the region reaches the cube edges and rounds them, no promise.
T7 a non-compact mesh removes 0.7761 like the compact one; the reversed box 0.7762.
T8 attributes at the border: nothing promised, not tested.
T9 default edge length: read only, the average is taken over the right edges.

## Extreme numbers
None tested. MeshLocalParam takes float positions, so far from the origin the UVs lose digits (known, ROBUSTNESS_SWEEP S10).
