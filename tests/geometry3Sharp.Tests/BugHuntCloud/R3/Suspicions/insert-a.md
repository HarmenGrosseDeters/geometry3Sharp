> The readers worked on a copy with three planted faults (colour of new vertices in MeshInsertPolygon, sign in MeshSkinWeights.Deform, vertex id in MeshIterativeSmooth.ProjectF). Findings about these three are not faults of the library.

# MeshInsertPolygon.cs, reader A

Suspicions (written before testing):
S1 colour of a new vertex: weights of corners b and c are swapped in at() (line ~691).
S2 Simplify takes away a vertex of the mesh border (reflex corner of the mesh on a side of the ring): the mesh changes shape, Insert() true.
S3 A ring without area that leaves the mesh between its corners: chain < 3, so the "ring leaves the mesh" check is skipped, Insert() true.
S4 A spike of a hole ends on the outer ring: its tip is in no loop, so it is not in KeepVertices, the outer ring's Simplify removes it; HoleInserts[0].CurveVertices has a dead id.
S5 Simplify removes a vertex on the border of a triangle group: a group's area changes.
S6 Large offset / tiny size: false for a valid polygon (area check 1e-8, tolerance).
S7 Second Insert() on the same object / mesh with id gaps / isolated vertices / reversed / mixed orientation.
S8 Polygon equal to an opening of the mesh, or hole equal to the outline: false for a right, empty result.
S9 Heights: the tidy-up middle vertex does not lie on the surface.
S10 InsertedPolygonEdges not equal to the edges between selected and not selected; loop misses a corner.
S11 A spike of the outer ring that leaves the mesh between its ends (as S3, chain >= 3).

## Lines read
mesh_ops/MeshInsertPolygon.cs 1-846 (all). Helpers: MeshInsertUVPolyCurve.cs (all), DMesh3.CollapseEdge (part), MeshUtil.CheckIfCollapseCreatesFlip, MathUtil.BarycentricCoords (2D). Callers: MeshInsertProjectedPolygon.cs 1-200, TriangulatedPolygonGenerator.cs (part; it only fills the result object, it does not call Insert()). No page under docs/guides covers the class; rows 285-287, 316, 317 of docs/UPSTREAM_CHANGES.md do.

## Methods and outputs
- Insert() returns true/false: NOT kept for a spike off the mesh (red test 3). Kept for rings that leave the mesh with area (random runs, meshes with removed triangles).
- Mesh, positions of the corners: kept. Heights: kept without the tidy-up. Normals, UVs: read, weights right. Colours: NOT kept (1). Groups: kept without the tidy-up, NOT with it (4). Shape of the mesh: NOT kept with the tidy-up (2).
- OuterInsert / HoleInserts: Loops kept; CurveVertices NOT kept for a spike that ends on another ring (5).
- InsertedPolygonEdges: kept (every edge between selected and not selected is in it, all ids alive).
- InteriorTriangles: kept (compared with point samples and with the area by hand formula).
- Second call, other polygon on the same object, id gaps, unused vertices, reversed meshes: kept.
- internal reaches(), containing(): kept.
Random check: about 9000 insertions (polygons with 0-3 holes, touching and overlapping holes, corners on grid vertices, sizes 1e-6 to 1e7, offset 1e7).

## Red tests (MeshInsertPolygon_A_Tests.cs)

1. NewVertexInsideATriangle_HasTheColourOfThatPoint
   - Method: Insert() -> at(), line 682: `bary.x * a.c + bary.y * c.c + bary.z * b.c`; the weights of corners b and c are swapped. Normal and UV beside it are right.
   - Callers: gs.MeshInsertProjectedPolygon.Insert (checked: same wrong colour there).
   - Input: triangle (0,0),(8,0),(0,8) red, green, blue; ring corner (4,1).
   - Exact: weights (1-5/8, 4/8, 1/8) = (0.375, 0.5, 0.125) by hand. Returned (0.375, 0.125, 0.5). Error 0.375 of the full range, for every new vertex whose weights of b and c differ, with or without the tidy-up.
   - Promise: MeshInsertPolygon.cs, class remarks: "New vertices take height, normal, color and UV from the triangle they lie in".
   - Siblings: none found (NTMesh3 and the others have the right order).

2. RingSideThroughAReflexCornerOfTheMesh_LeavesTheAreaOfTheMesh
   - Method: Insert() with SimplifyInsertion (the default) -> MeshInsertUVPolyCurve.simplify: a vertex on the ring is collapsed without a look at whether the border of the mesh bends there.
   - Callers: gs.MeshInsertProjectedPolygon.Insert (checked: also 3.25), its rim test leaves out edges on the border of the mesh.
   - Input: L-shaped mesh of 6 triangles, area 3; ring (0.5,0.25),(1.5,0.25),(1.5,1),(0.5,1), whose top side runs through the reflex corner (1,1).
   - Exact: 3 (three unit squares). Returned 3.25, Insert() true, the selected area is right (0.75). The corner (1,1) of the mesh is gone and the triangle (1,1),(1.5,1),(1,2) is new surface where the mesh had none. Without the tidy-up: 3.
   - Promise: class summary "The triangles that the rings cross are retriangulated"; Simplify(): "collapse the unnecessary edges/vertices along the inserted loops". The corner of the mesh is not unnecessary. In the plane nothing documents a change; the note in MeshInsertProjectedPolygon speaks of curved surfaces only.
   - Sibling: MeshInsertUVPolyCurve.Simplify() called directly is the same code.

3. RingWithASpikeOffTheMesh_ReturnsFalse
   - Method: Insert() -> cut_rings, line 285: remove_spikes(chain) runs before the check "the ring leaves the mesh" (line 288), and a chain below 3 vertices is not checked at all.
   - Input: two unit squares with a gap from x=1 to x=2; a square ring in the first with a spike along y=0.5 to (2.5,0.5) in the second.
   - Exact: the spike crosses the gap, so false and the mesh as it was. Returned true, the mesh is changed.
   - Same cause: an outline without area, (0.5,0.5),(2.5,0.5),(2.25,0.5), also gives true.
   - Promise: class remarks: "Insert() returns false and leaves the mesh as it is where the rings leave the mesh". The selected triangles are right; only the status and the cut are wrong. Low severity.

4. RingAcrossTheBorderOfTwoGroups_LeavesTheAreaOfEachGroup
   - Method: as 2, but the vertex taken away is where the ring crosses the border between two triangle groups.
   - Input: rectangle 2 x 1, left half group 1, right half group 2, ring [0.75,1.5] x [0.25,0.75].
   - Exact: group 1 has area 1. Returned 1.09375 (9 %). Without the tidy-up: 1. 227 of 300 random polygons across a group border show it.
   - Promise: class remarks: new vertices take ... "and new triangles its group" (of the triangle they lie in). Afterwards a new triangle of group 1 lies partly in the old group 2.
   - Caveat: a comment in tests/.../MeshInsertPolygonCdtTests.cs ("the tidy-up can collapse one of them") shows that the author knows it; no comment in the library or guide says so. Needs its own check in simplify, so it is listed apart from 2.

5. SpikeOfAHoleThatEndsOnTheOutline_KeepsItsCornerVertex
   - Method: Insert(), line 68: the vertices kept for the other rings are those of the loop, or the corners if there is no loop. The corners on a spike are in no loop, so the tidy-up of the outer ring removes the tip.
   - Input: square 10, outer ring [1,9]^2, hole [3,6]^2 with a spike from (5,6) to (5,9) on the outer ring.
   - Exact: CurveVertices[4] is a vertex at (5,9). Returned: the id of a deleted vertex (Mesh.IsVertex false), Insert() true. Without the tidy-up it is right.
   - Promise: OuterInsert "The loop (or none ...) and corner vertices of the outer ring", HoleInserts "The same for each hole"; MeshInsertUVPolyCurve.CurveVertices "(ordered) vertex ids of Curve vertices after insertion into mesh".
   - Callers: MeshInsertProjectedPolygon has no holes and is not hit. Rare input.

## Dropped
- S6 large offset, tiny size: right for size 1 at 1e7, 0.01 at 1e6, polygon 1e-5 of the mesh.
- S7 second call, id gaps, unused vertices, reversed mesh: right.
- S8 hole equal to the outline: false instead of true with an empty selection; line 83 asks for a selected triangle on purpose, and the refusal is loud.
- S9 height of a vertex moved to the middle of an edge: MeshInsertProjectedPolygon documents that the tidy-up leaves a curved surface; the class assumes (u,v,0).
- S10 inserted edges and loops: right in all random runs.
- S11 merged into red test 3.

## Extreme numbers
- Polygon of size 0.01 at 1e7 in a mesh of size 1e7: false after the cut in 12 of 600 random cases (the mesher's automatic tolerance, 2^-41 of the largest coordinate, is about 4e-6 there).
- Mesh of size 0.01 at 1e6: a group's area off by 3e-6 of the mesh area in 1 of 600, the same tolerance.
