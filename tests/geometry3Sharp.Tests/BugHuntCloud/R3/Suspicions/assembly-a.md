# Suspicions, written before the tests

MeshAssembly
- A1 the duplicate removal of an open source takes a triangle from a closed solid that shares a whole face with another one
- A2 the combined solid loses normals, colours or UVs
- A3 a second Decompose or a source with gaps in the ids gives other parts
- A4 a tiny closed solid in a large open assembly is destroyed by the relative tolerance (1e-6 of the diagonal)
- A5 an unwelded cube is not recognized as a solid

MeshSpatialSort
- S1 Contains walks the ids 0..VertexCount-1: wrong with deleted vertices (reads stale ones, misses the last ones)
- S2 FastWindingIso is never read
- S3 Contains tests the vertices only: a bar whose ends lie in both legs of a U counts as contained
- S4 the solids and cavities of deep or branched nesting are wrong
- S5 AllowOpenContainers set after AddMesh has no effect
- S6 one vertex outside is missed at a block limit of the parallel loop
- S7 two identical meshes contain each other and lose a solid

PolyhedraWinding
- P1 a flat closed part passes as convex; its planes bound nothing sideways
- P2 the tolerance is 1e-9 of the largest coordinate: at 1e7 it is 0.01, and a dent of a small part is filled
- P3 a point in a gap of rounding size between two boxes is in none (the box query has no tolerance)

MeshCanonicalOrder
- C1 permuted ids, or gaps in them, give another copy
- C2 groups and vertex attributes are dropped

MeshScaleTolerance
- T1 a mesh at one point away from the origin does not get factor
- T2 scaling by 2^k is not exact; T3 an unused vertex counts

# Results per file

No guide under `docs/guides` covers these files. Severity: "public" = reachable through the public API, "internal" = only a direct call of the internal class shows it.

## mesh_ops/MeshAssembly.cs (135 of 135 lines read)
Methods and outputs: constructor ok; `HasNoVoids` ok (a separate mesh per shell); `Decompose` RED (A1); `ClosedSolids` RED (A1), its normals, colours and UVs, ids with gaps and second call ok; `OpenMeshes` RED (A1). No caller in the library.

### `Decompose_ClosedSolidsThatShareAFace_StaySolidsBesideAnOpenMesh` (A1, public, silent)
- Input: tetrahedra (0,0,0) (1,0,0) (0,1,0) with the apex (0,0,1) and (0,0,2), and one separate triangle at x = 5. HasNoVoids = true.
- Exact (from the input): both tetrahedra have no boundary edge, so 2 solids of 4 triangles, 1 open mesh of 1 triangle. Without the separate triangle the class returns the 2 solids.
- Returned: 1 solid; the second tetrahedron is in OpenMeshes with 3 triangles (its base is deleted).
- Cause: lines 56-67. If anything in the source is open, the duplicate removal and the welding run over the closed components too.
- Promise: MeshAssembly.cs:14 "decompose it's connected components into parts with some semantics - solids, open meshes"; line 55 "try to do simple mesh repairs".
- Caveat: line 60 has "[TODO] should remove duplicate triangles here?", so the author was not sure about this step.
- Same cause, seen in a separate run, not in the test because the 1e-6 relative tolerance is documented in RemoveDuplicateTriangles: a cube of edge 0.001 beside an open triangle of size 1000 at x = 5000 comes back as a "closed solid" of 6 triangles and volume 3.33e-10 instead of 1e-9. A sphere of radius 0.01 (588 triangles) beside the same triangle comes back as flat two-triangle "solids" and open pieces.
- Siblings: none; no other class calls RemoveDuplicateTriangles.

## mesh_ops/MeshSpatialSort.cs (290 of 290 lines read)
Methods and outputs: `AddMesh` ok; `Components` order ok; `ComponentMesh.IsClosed`, `Bounds` ok; `ComponentMesh.Contains` RED (S1, S3); `InsideOf`, `InsideSet` RED (S1, S2, S3); `Solids`, `Outer`, `Cavities` right when the containment is right (20 random nestings up to depth 5, against the known tree), RED through S1, S3; `AllowOpenContainers` ok if set before AddMesh; `FastWindingIso` RED (S2); second `Sort` ok. No caller in the library.

### `Sort_MeshWithDeletedVertices_SameContainmentAsItsCompactCopy` (S1, public, silent, both directions)
- Input 1: cube [-1,1]^3 and a cube [-0.5,0.5]^3 whose mesh had a cube [-9,9]^3 that was removed. Input 2: a U (3 x 3 x 1 cells without the two at x 1..2, y 1..3) and a box in its gap, whose mesh had a box in the left leg that was removed.
- Exact (from the coordinates): contained in 1 mesh, contained in 0. The compact copies of the same meshes give exactly that.
- Returned: 0 and 1, both wrong.
- Cause: lines 76-82 walk the ids 0..VertexCount-1 without IsVertex; deleted vertices are read with their old position, the live ones above VertexCount are never tested.
- Promise: MeshSpatialSort.cs:53 "meshes that contain this one", line 56 "meshes that are inside of this one".
- Siblings: none found (grep of the loops over VertexCount and TriangleCount of a DMesh3).

### `Sort_BarAcrossTheGapOfAU_IsNotInsideOfIt` (S3, public, silent)
- Input: the U above and a bar x 0.5..2.5, y 2..2.5, z 0.3..0.7. Its 8 corners lie in the two legs, its middle half in the gap.
- Exact: the point (1.5, 2.25, 0.5) of the bar is outside the U, so the bar is not inside. Returned: InsideOf has the U, and the bar becomes a cavity of it.
- Cause: Contains tests vertices only, no intersection of the surfaces.
- Promise: line 53 as above. The only comment on such input, line 187, expects "weird leftovers like intersecting polys" to stay solids of their own.
- Caveat: only input whose meshes cross each other is hit. For meshes that do not cross, the vertex test is enough.
- Sibling that does it right: Polygon2d.Contains(Polygon2d) (curve/Polygon2d.cs:340) also checks Intersects.

### `Sort_FastWindingIso_IsTheLimitOfTheContainment` (S2, public, silent)
- Input: cube [-1,1]^3 without its top, a cube of half size 0.01 at the center, AllowOpenContainers = true, FastWindingIso = 0.9.
- Exact: the winding number at the center is 5/6 = 0.833 (five of six equal solid angles), below 0.9, so not contained. Returned: contained.
- Cause: line 151 calls Contains(compj) without the limit, so 0.5 is always used; no code reads FastWindingIso.
- Promise: only the name of the public field (line 22) and the parameter fIso of Contains. No comment describes it.

## mesh_ops/PolyhedraWinding.cs (105 of 105 lines read)
Methods and outputs: constructor ok; `Contains` RED (P1, P2). Only caller: MeshMiteredOffset.use_core, as a check of a result (a wrong answer makes the boolean run again, or lets a fault pass). It moves its input to a centered frame of size about 1, so P2 as tested cannot come from the public API. For P1 I did not find a flat polyhedron that reaches the class.

### `Contains_FlatClosedPart_NotBesideItInItsPlane` (P1, internal)
- Input: the triangle (0,0,0) (1,0,0) (0,1,0) with both sides, point (0.9, 0.9, 0).
- Exact: winding number 0 (the two triangles cancel; the point is 0.57 outside the edge x + y = 1). Returned: true.
- Cause: all planes are the plane of the triangle, nothing bounds the part sideways except its box. By the same reasoning (not run), a very thin sliver would do it too.
- Promise: line 74 "whether the winding number of all of them is above 0".

### `Contains_NotchOfASmallLFarFromTheOrigin_IsOutside` (P2, internal)
- Input: an L of three cubes of edge 2^-7 at x = 1e7, point in the middle of the missing fourth cube. At x = 0 the same case is right.
- Exact: winding number 0. Returned: true. The point is 0.0039 outside, 1 ulp at 1e7 is 1.9e-9.
- Cause: line 44, the tolerance is 1e-9 of the largest coordinate = 0.01, larger than the notch, so the L counts as convex.
- Promise: line 89 "A point on a face, within the rounding, counts as in the part". 0.0039 is about 2 million ulps.

## mesh_ops/MeshCanonicalOrder.cs (55 of 55 lines read)
Methods and outputs: `Copy` ok (10 permutations with rotated triangles and gaps in the ids: same bits, compact, closed, idempotent). Caller: MeshTetrahedralization with CreaseAngleDegrees. No red test.

## mesh_ops/MeshScaleTolerance.cs (31 of 31 lines read)
Methods and outputs: `Relative` ok for normal meshes (hand value, unused vertex ignored, 2^-30 to 2^30 exact, limit far from the origin), RED for a mesh at one point. Callers: MergeCoincidentEdges, RemoveDuplicateTriangles, RemoveOccludedTriangles.

### `Relative_MeshAtOnePoint_GetsFactorWhereverThePointLies` (T1, low)
- Input: one triangle with all corners at (5,5,5), factor 1e-6.
- Exact: 1e-6, from the comment. Returned: 1.78e-14 (16 rounding units of 5). At (0,0,0) it returns 1e-6.
- Promise: MeshScaleTolerance.cs:15 "A mesh without triangles, without a finite size or of zero size (all at one point) gets factor".
- Effect: small; I found no wrong mesh from it. The comment may be what is wrong.

# Dropped suspicions
- A2, A3 green: normals, colours, UVs, gaps in the ids and a second call are right.
- A4 merged into A1 (same cause; the tolerance is documented).
- A5 green: a cube of separate triangles becomes one solid of volume 1.
- S4 green: random nestings match the known tree.
- S5 really has no effect after AddMesh, but nothing says when the option may be set.
- S6 green: one vertex outside is found at every position for 1 to 250 vertices.
- S7 green: two identical spheres are both kept.
- P3 returns false in the gap, but the exact winding number there is 0, so by line 74 that is right.
- C1 green.
- C2 true, but the comment promises geometry only, and MeshTetrahedralization reads no groups.
- T2, T3 green.

# Extreme numbers
- None looked at beyond the ranges of the rules.
