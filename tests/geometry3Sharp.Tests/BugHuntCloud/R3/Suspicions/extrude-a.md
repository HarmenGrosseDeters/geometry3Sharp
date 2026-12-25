# Reader A: MeshExtrudeMesh, MeshExtrudeLoop, MeshStitchLoops, MeshFacesFromLoop

Red: 6 tests (4 `MeshFacesFromLoop_A_Tests`, 2 `MeshStitchLoops_A_Tests`). `MeshExtrudeMesh` and `MeshExtrudeLoop`: nothing found.
Helpers read: `MeshEditor` (StitchLoop, DuplicateTriangles, ReverseTriangles, remove_triangles), `IndexMap`, `SetGroupBehavior`, `EdgeLoop`,
`MeshBoundaryLoops` (closed walk), `MeshNormals`, `MeshFaceSelection`, `MeshConnectedComponents`, `DMesh3.AppendVertex/AppendTriangle`; callers `MeshTrimLoop`, `MeshLoopClosure`.

Suspicions written before testing: E1-E4, L1-L3, S1-S3, F1-F4 (each is listed below, as red or as dropped).

## mesh_ops/MeshExtrudeMesh.cs (132 lines, all read)
- [x] `Validate` always Ok (says so); [x] `Extrude` return value; [x] `ExtrudedPositionF`, `IsPositiveOffset`; [x] `OffsetGroup`, `StitchGroups`
- [x] `InitialLoops`, `InitialTriangles`, `InitialVertices`, `InitialToOffsetMapV`, `OffsetGroupID`, `NewLoops`, `StitchTriangles`, `StitchGroupIDs`

No red test. Checked against hand values: 4x4 grid less 2 cells (id gaps, isolated vertex, hole), height 2: volume 28, both offset signs; copies of colour, UV, normal; groups; loop pairs. Capped sphere at radius 1e-6 and 1e6: closed, consistent, positive volume.

## mesh_ops/MeshExtrudeLoop.cs (115 lines, all read)
- [x] `Validate`; [x] `Extrude` return value and rollback; [x] `NewTriangles`; [x] `NewLoop` (vertices and edges); [x] `PositionF`

No red test.

## mesh_ops/MeshStitchLoops.cs (222 lines, all read)
- [x] constructor; [ ] `AddKnownCorrespondences`; [ ] `Stitch` return value; [ ] `TrustLoopOrientations = false`; [x] `TrustLoopOrientations = true`, `Group`

### Red: LoopsInBoundaryOrder_WithoutTrust_GiveConsistentOrientation (S2)
- Method: `Stitch` / `add_triangle` (lines 199-216). No library caller.
- Input: two coaxial 8-gon tubes (z 0..1 and 2..3), their facing loops as `MeshBoundaryLoops` gives them, 2 correspondences (angle 0 and 180 degrees), `TrustLoopOrientations = false`.
- Exact: 0 edges whose two triangles run along the edge in the same direction (definition of a consistent orientation; both tubes have 0 before).
- Returned: `true`, 16 such edges. Raw boundary loops run opposite ways round the axis. Each triangle is turned to fit its own loop edge, but the loop index still runs forward on both sides, so the band is also twisted (area 9.01 against 6.12 for the straight band).
- Promise, MeshStitchLoops.cs:28-30: "if you are not sure that loops have correct order relative to existing boundary edges, set this to false and we will figure out ourselves".
- Limits: with 4 correspondences the same input returns `false` and the mesh is unchanged. The class TODO (lines 18-20) admits self-intersection for loops in the wrong order; it does not mention wrong orientation.
- Siblings: `MeshEditor.StitchLoop` has the same gap but says so ("[TODO] check and fail on bad orientation").

### Red: TwoCorrespondencesWithOneSharedVertex_TrueMeansBothLoopsAreClosed (S1)
- Method: `AddKnownCorrespondences` (lines 84-95) and `Stitch`. No library caller.
- Input: the same tubes, neighbours 0 and 1 of loop 0 both matched to vertex 0 of loop 1 (as a nearest-vertex match can give).
- Exact: a stitched pair has 0 open edges on the two loops. Returned: `true`, all 8 edges of loop 1 open.
- Cause: a span from an index to itself is read as empty. All spans of loop 1 are empty, and nothing checks that the spans go once round each loop.
- Promise, line 12: "Stitch together two edge loops". One correspondence throws "blind stitching not supported"; this case is just as blind and says `true`.
- Limits: contrived input. Zero correspondences also return `true`, but an existing test pins that, so it is not counted.

## mesh_selection/MeshFacesFromLoop.cs (230 lines, all read)
- [ ] constructor without seed; [ ] constructor with seed; [ ] `InteriorTriangles` / `ToArray` / `ToSelection` (same list); [ ] `PathTriangles` (F2)
- Library caller: `MeshTrimLoop.Trim` (line 99), always with a seed.

### Red: EverySeedPointInsideTheCurve_GivesTheEnclosedRegion (F3)
- Method: `find_interior_from_seed` (lines 120-128).
- Input: 8x8 unit grid, densely sampled square curve [2.001, 5.999]^2, seed = triangle under a point inside the curve. All 32 triangles with their centre inside are tried; each centre is at least 0.33 inside.
- Exact: the 32 triangles inside, never the grid corner. Returned: 16 of 32 seeds wrong. 14 give 120 triangles (the outside plus the path, the 8 inner ones missing), 2 give 24 (the path only).
- Cause: the seed is itself a path triangle. The flood fill starts there without a filter and goes to whichever neighbour is not on the path, in or out.
- Promise, lines 9-11: "Find mesh triangles enclosed by a curve embedded in the mesh. If a seed triangle in the enclosed region is not provided, ..."; MeshTrimLoop.cs: "Remove the region of mesh enclosed by the closed curve trimline. vSeedPt is a point on the mesh inside that region."
- Effect in `MeshTrimLoop` (measured in a probe, not in the handed-over tests): closed 12x12x6 box, curve [3,9]^2 on its top. Seed in the middle: area 576 -> 531. Seed next to the curve at (5.67, 3.33): `true`, and only the patch inside the curve is left (area 34), the rest of the box is deleted.

### Red: CurveBetweenTwoHoles_ReturnsTheSmallerRegion (F1)
- Method: `find_interior_from_tris` (lines 78-115), constructor without seed. No library caller; public API.
- Input: 21x15 grid with two 4x1 slots, 4x4 square curve between them whose path touches both slots.
- Exact: the mesh without the path has two parts, under 20 triangles inside (round the curve centre) and 565 outside (up to the mesh corners); the smaller is wanted. Returned: 565 of 614 triangles, the outside.
- Cause: the slots cut the ring of neighbours outside the path in two. Both halves are longer than the inner ring, so both of the "2 largest" flood the same outside region.
- Promise, lines 10-11: "the smaller of the two largest connected-components is chosen as the \"inside\"". The comment at lines 93-94 notices extra outside components but does not allow this result.

### Red: LongCurveSegments_NoTriangleOutsideTheCurveIsReturned (F2)
- Method: `find_path` (lines 131-164, 192-226), both constructors.
- Input: 24x24 grid, diamond with 4 vertices and half diagonal 8, lying exactly in the grid plane.
- Exact: no returned triangle has all vertices outside one side of the diamond (|x-12.3| + |y-12.4| > 8). Returned: 72 of 337 do, up to 3.7 edge lengths outside.
- Cause: only the curve vertices are used. Between them the path is any shortest triangle path, here an L instead of the diagonal. The same diamond with 80 samples per side gives a path that follows the curve.
- Promise, line 9: "Find mesh triangles enclosed by a curve embedded in the mesh". Nothing asks for a dense curve. If dense sampling is meant, the comment should say so.

### Red: SameCurve_WithAndWithoutSeed_GiveTheSameTriangles (F4)
- Methods: `find_interior_from_tris` against `find_interior_from_seed`.
- Input: the square of F3, seed in the middle or no seed.
- Exact: 32 triangles have their centre inside. With seed: these 32. Without: 8, because the path triangles are left out.
- Promise, lines 9-11: the seed only decides which side is the inside, so the two constructors should agree.
- Limits: the weakest of the six. `PathTriangles` is public, so "interior without path" may be meant for one constructor; no comment says which is right.

## Dropped suspicions
- E1 gaps, isolated vertices, attributes, groups in `MeshExtrudeMesh`: all right.
- E2 `IsPositiveOffset = false` gives a wrong shell: closed, consistent, volume right.
- E3 loop pairs, strips and group ids mixed up with a hole: match.
- E4 open spans reported as success: cannot happen without an edge filter; a mesh with two flipped triangles is closed whenever `true` is returned.
- L1 ring of `MeshExtrudeLoop` against the mesh orientation, attributes lost: right, also with gaps.
- L2 figure-eight loop: `Extrude` gives a consistent ring.
- L3 `Validate` accepts a reversed loop: it does not.
- S3 one loop vertex matched to two, in swapped order: `Stitch` returns false and leaves the mesh, no silent fault.

## Extreme numbers
None.
