> The readers worked on a copy with three planted faults (colour of new vertices in MeshInsertPolygon, sign in MeshSkinWeights.Deform, vertex id in MeshIterativeSmooth.ProjectF). Findings about these three are not faults of the library.

# mesh_ops/MeshInsertPolygon.cs (reader B)

## Suspicions, before any test
1. `at()`: the colour of a new vertex is weighted `bary.y * c.c + bary.z * b.c`: second and third corner swapped (normal, UV and height are not).
2. SimplifyInsertion (default): a mesh vertex on a side of the ring that is also on the mesh border (corner of an L, opening) is collapsed away: the outline of the mesh changes, Insert() returns true.
3. A ring round an opening (or a hole that covers the outline): nothing selected, Insert() returns false after changing the mesh, although the remark says that parts without triangles are not judged.
4. Simplify: collapse near another ring leaves ids of removed edges in InsertedPolygonEdges / Loops of that ring.
5. Simplify: triangles without area or turned over.
6. False refusal for ordinary rings at 1e7, small sizes, corners on a slanted mesh border.
7. Second Insert() on the same object; gaps in the ids; clockwise mesh; reversed ring.
8. Groups of new triangles, UV / normal / height of new vertices (SimplifyInsertion = false).
9. CurveVertices not at the ring's corners after Simplify; loops not in ring order.
10. select_inside: slivers flooded from the wrong side.
11. (added while probing) The corners of a ring that has a loop and a spike are not protected (`others` takes the loop's vertices only): simplifying another ring removes the tip.

## Read
MeshInsertPolygon.cs 1-846 (all), MeshInsertUVPolyCurve.cs 1-560 and `Simplify` / `simplify`, MeshInsertProjectedPolygon.cs 1-300, `MeshUtil.CheckIfCollapseCreatesFlip`, part of `DMesh3.CollapseEdge`, the head of TriangulatedPolygonGenerator.cs, the existing tests MeshInsertPolygonCdtTests and MeshInsertPolygonResultTests. No page in docs/guides covers the class.
Callers of `Insert()` in the library: `gs.MeshInsertProjectedPolygon.Insert()`. TriangulatedPolygonGenerator fills an instance, but does not call `Insert()`.

## Outputs
Probe: 12000 seeded runs (random simple rings, one hole in a third of them; whole mesh / L / opening / missing corner, gaps in the ids, both turns, sizes 1e-5 to 1e3, offsets to 1e6), and 5267 more for the refusals.
- [x] `Insert()` false + mesh unchanged where the ring leaves the mesh: right in all 5267 runs, against a clip of the ring with the missing cells
- [ ] `Insert()` true: outline of the mesh changed (test 2); false for right cuts (tests 3 and 4)
- [x] `InteriorTriangles`: area and side of each triangle right
- [x] `InsertedPolygonEdges`: live edges
- [ ] `OuterInsert` / `HoleInserts`: loops closed, in ring order, right area; `CurveVertices` at the corners, except test 3
- [x] height, UV, group (group with SimplifyInsertion = false); normal by reading only
- [ ] colour of new vertices (test 1)
- [x] `SimplifyInsertion` = false: no fault but the colour and test 4
- [x] second `Insert()` on the same object, `Mesh`, `Polygon` as given

## Red tests

### 1. NewVertex_HasTheColorOfTheTriangleAtItsPlace
- Method: `at()`, line 682: `bary.x * a.c + bary.y * c.c + bary.z * b.c`; second and third corner swapped. Reached by every `Insert()` on a mesh with vertex colours. Silent, Insert() returns true.
- Input: one triangle (0,0) (8,0) (0,8), colours (1,0,0) (0,1,0) (0,0,1), ring (1,2) (4,1) (2,4).
- Exact: at (4,1) the weights are 1-5/8, 4/8, 1/8, so the colour is (0.375, 0.5, 0.125). Returned: (0.375, 0.125, 0.5). Error 0.375 of a full range of 1.
- Broken: MeshInsertPolygon.cs:13-14 "New vertices take height, normal, color and UV from the triangle they lie in"; MathUtil.cs:703 "vPoint = a.x*V0 + a.y*V1 + a.z*V2".
- Siblings: normal, UV and height in the same method are right. MeshInsertProjectedPolygon gets its colours from here.

### 2. RingThroughAnInnerCornerOfTheMeshBorder_LeavesTheOutlineOfTheMesh
- Method: `Insert()` with SimplifyInsertion (the default), through `MeshInsertUVPolyCurve.simplify`: it collapses a loop vertex that is no ring corner, without asking whether it is a corner of the mesh border. Silent, Insert() returns true.
- Input: L of three unit squares, ring = the upper two squares (0,1)-(2,2). Mesh vertex (1,1), the inner corner of the L, is on the lower side.
- Exact: mesh area 3 before and after (three squares). Returned: 3.5; the notch is partly filled with surface. InteriorTriangles is right (2). With SimplifyInsertion = false the area stays (probe on the 4 x 4 L: 12; with it 13).
- In the probe 110 of 1615 successful runs on meshes with an inner corner changed the outline.
- Broken: MeshInsertPolygon.cs:7-8 "Insert Polygon into Mesh ... The triangles that the rings cross are retriangulated"; Simplify's comment "collapse the unnecessary edges/vertices along the inserted loops": this vertex is not unnecessary. The nearest allowance (MeshInsertProjectedPolygon: "straightens a curved surface there") is about height, not the outline.
- Siblings: `gs.MeshInsertProjectedPolygon` (run: area 12 becomes 13, returns true). `MeshInsertUVPolyCurve.Apply()` + `Simplify()` uses the same method (read, not run).

### 3. HoleThroughTheTipOfASpikeOfTheOutline_IsCutAndKeepsTheTip
- Method: `Insert()`, line 68: the vertices to keep are those of the other ring's loop, or its corners only if it has no loop. `remove_spikes` takes the spike out of the loop, so its tip is unprotected.
- Input: square 1..9 with a spike (5,1)-(5,4)-(5,1), hole 4..6, whose lower side runs through (5,4); mesh of two triangles, 10 x 10.
- Exact: 64 - 4 = 60, all of it cut. Returned: false, the mesh is changed, and `OuterInsert.CurveVertices[2]` is the id of a removed vertex. With SimplifyInsertion = false: true and 60.
- Broken: line 28 "The loop ... and corner vertices of the outer ring"; MeshInsertUVPolyCurve.cs:612 "vertices of other inserted curves, which Simplify() leaves where they are".
- Rare input; not silent.

### 4. RingRoundAnOpeningOfTheMesh_Succeeds_WithNothingSelected
- Method: `Insert()`, line 83, `InteriorTriangles.Count > 0`.
- Input: 3 x 3 unit cells without the middle one, ring = the border of the opening.
- Exact: the four sides are edges of the mesh (InsertedPolygonEdges has 4), nothing lies inside, so the right result is true with an empty selection. Returned: false. The same for a hole that covers the whole outline (probe).
- Broken: line 18 "Parts of the polygon where the mesh has no triangles are not judged"; no refusal in lines 14-18 covers it. An outline without area does succeed with nothing selected.
- A refusal, not a wrong mesh. The check looks deliberate, so the owner may prefer to document it.

## Dropped suspicions
- 4 dead edge ids in the other ring: none in the probe; KeepVertices covers it.
- 5 triangles without area after Simplify: they do occur (392 of 5267 runs, area about 1e-16, collinear corners on a ring side; the exact zero is blocked, the rounded one is not). None is turned over and all areas are right; the class allows slivers along a ring (lines 87-88, 740), so no promise is broken.
- 6 false refusals: none for sizes 1e-2 to 1e6 at offsets to 1e7.
- 7 second call, gaps, clockwise mesh, reversed ring: right.
- 8 height, UV, group: right. Simplify moves group borders and heights; the existing tests and the comments of the sibling allow it.
- 9 corners and loop order: right, apart from test 3.
- 10 slivers on the wrong side: none; a hole of 5e-5 in an outline of 8 is right too.

## Extreme numbers
- Triangles of 1e-3 at coordinates of 1e6 to 1e7: 1 to 3 of about 90 rings are refused (false), no wrong result.
