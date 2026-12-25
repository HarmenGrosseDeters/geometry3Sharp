# SimpleMeshB: mesh/SimpleMesh.cs (SimpleMesh, SimpleMeshBuilder)

Compared with mesh/IMesh.cs, mesh/DMesh3.cs, mesh/DMesh3Builder.cs, core/DVector.cs, core/VectorArray.cs. No guide or design note names SimpleMesh.
Nothing was compiled or run; all "code gives" values are traced by hand.

## Public members ticked
- [x] ctor(), Initialize(bool x4): S3
- [x] ctor(IMesh): attributes, gaps in the ids ok; group -1: O1; ids are compacted without a map: O3
- [x] Initialize(arrays): block lengths 0, 2048, 2049 ok; S3
- [x] Components, Timestamp (S3)
- [x] AppendVertex(x,y,z), AppendVertex(info): defaults +Y, white, zero as in DMesh3
- [x] AppendVertices: flags read before the append, ok (second call too)
- [x] AppendTriangle: ok (O1, O4); AppendTriangles(int[], int[], g): ok; AppendTriangles(IndexArray3i, groups): S1
- [x] Translate, Scale(3), Scale(1): positions ok, normals not updated: O6
- [x] VertexCount, TriangleCount, MaxVertexID, MaxTriangleID (max + 1, no gaps)
- [x] IsVertex, IsTriangle: S4
- [x] HasVertexColors / Normals / UVs, HasTriangleGroups: ok if arrays have matching lengths
- [x] GetVertex, GetVertexAll, GetTriangle; GetVertexNormal / Color / UV: O2; GetTriangleGroup: S2
- [x] VerticesItr, NormalsItr, ColorsItr, UVsItr, TrianglesItr, TriangleGroupsItr, VertexIndices, TriangleIndices
- [x] SetVertex, SetVertexNormal, SetVertexColor, SetVertexUV (O2)
- [x] Get*Array, GetVertexArrayFloat (copies, right length); Get*Buffer (right offsets over blocks): O5
- [x] Builder: Meshes, Materials, MaterialAssignment, AppendNewMesh x2 (O3), SetActiveMesh, AppendTriangle x2, AppendVertex x2,
  SupportsMetaData / AppendMetaData (3MF and glTF readers ask SupportsMetaData first), BuildMaterial, AssignMaterial

## Kept

### S1 AppendTriangles(IndexArray3i, int[] groups) drops the groups
- Callers: MeshGenerator.MakeMesh(SimpleMesh) / MakeSimpleMesh() (mesh_generators/MeshGenerators.cs:57), so every generator.
- Input: empty SimpleMesh, 4 vertices, triangles (0,1,2) (0,2,3), groups {7, 9}.
- Expected: HasTriangleGroups true, groups 7 and 9.
- Code: line 208 adds 6 indices, then line 209 asks HasTriangleGroups = (FaceGroups.Length 0 == 6/3) = false, so nothing is added. HasTriangleGroups
  stays false for good (later AppendTriangle(.., g) lose their group too), while Components still says FaceGroups; GetTriangleGroup(0) reads an
  unused slot and gives 0, from triangle 2048 on it throws.
- Promise: SimpleMesh.cs:195 "compares lengths with Triangles, so check before appending" (the sibling overload does it right); the parameter `groups`.
- Note: tests/geometry3Sharp.Tests/MeshFixesTests.cs:320-334 (SimpleMesh_AppendKeepsAttributes) asserts HasTriangleGroups after this very call. By
  this trace it must be red on this copy already. Check that first: if it is green, the copy differs from the tested source or the trace is wrong.
- Siblings: none (AppendVertices and the int[] overload read the flag first).
- Test: AppendTriangles_IndexArray_KeepsGivenGroups

### S2 GetTriangleGroup throws on a mesh without groups; MeshEditor.AppendMesh / Combine call it unconditionally
- Callers: MeshEditor.AppendMesh(IMesh, ..) both overloads (mesh/MeshEditor.cs:921, 972), MeshEditor.Combine(params IMesh[]).
- Input: SimpleMesh copied from a DMesh3 tetrahedron without groups (the DMesh3 default), Combine(s, s).
- Expected: 8 vertices, 8 triangles. Code: FaceGroups is null, so NullReferenceException at SimpleMesh.cs:350; the vertices are already in the
  target when AppendMesh throws, so the caller's mesh is left with loose vertices.
- Promise: MeshEditor.cs:896 "Append all vertices and triangles of appendMesh (with its vertex attributes)"; Combine: "new mesh containing all the given
  meshes (not welded)". IMesh says nothing about GetTriangleGroup without groups; DMesh3.cs:667 answers -1. The fix can be in either class.
- Test: Combine_SimpleMeshesWithoutGroups

### S3 Initialize() does not change Timestamp
- Callers of Timestamp on an IPointSet: PointAABBTree3 (spatial/PointAABBTree3.cs:87, 169, 248) refuses a changed point set by it. After Initialize with
  other arrays it answers from the old boxes instead of throwing.
- Input: one AppendVertex (Timestamp 1), then Initialize(arrays with 4 vertices). Expected: Timestamp != 1. Code: 1. Initialize() likewise.
- Promise: SimpleMesh.cs:106 "Timestamp is incremented any time any change is made to the mesh". DMesh3.Copy increments it.
- Test: Initialize_ChangesTimestamp

### S4 IsVertex(-1) and IsTriangle(-1) are true
- Callers: MeshTransforms.PerVertexTransform with a vertex map (mesh/MeshTransforms.cs, two overloads) skips unmapped vertices by IsVertex(map_vid); with a
  SimpleMesh target and -1 in the map it goes on to GetVertex(-1), which throws.
- Input: any SimpleMesh, id DMesh3.InvalidID. Expected false (DMesh3: RefCountVector.isValid tests index >= 0). Code: -1 * 3 = -3 < Length, true
  (also for an empty mesh).
- Promise: the definition of the name only (IMesh.cs:21, 46 have no comment).
- Siblings: SimpleQuadMesh.IsVertex, IsQuad (mesh/SimpleQuadMesh.cs:122-129).
- Test: InvalidID_IsNoVertexAndNoTriangle

## Dropped
- AppendVertices reads the flags too late: no, line 163 reads them first.
- AppendVertex tests the lengths while attributes are being added: Vertices is extended last and each flag uses only its own vector.
- AppendTriangles(int[], map, g) group count: one per triangle, flag read first.
- Copy constructor with gaps in the ids: mapV has MaxVertexID entries and is filled for each valid vertex.
- Initialize(arrays) at 2048 elements: the full last block gives Length 2048, the next Add opens a block.
- Get*Buffer over several blocks: offsets are block size * element size, unused blocks are not copied.
- Scale(s) counts Timestamp twice: harmless, only a change is promised.
- AssignMaterial with a negative mesh id: the list throws; material -1 means "no material", same as DMesh3Builder.

## OpenContract
- O1 Group -1 becomes 0 (lines 186, 201, and through them the copy constructor and AppendNewMesh(DMesh3)): "no group" and group 0 merge in a copy, DMesh3.Copy
  keeps -1; AppendTriangles(IndexArray3i, groups) would store -1 as it is. No sentence says which. Test: Copy_KeepsGroupMinusOne. Sibling: SimpleQuadMesh.AppendQuad.
- O2 GetVertexNormal / Color / UV and the setters throw without that attribute; DMesh3 answers +Y / white / zero and ignores the set.
- O3 AppendNewMesh(DMesh3) copies and renumbers a mesh with gaps, with no map; DMesh3Builder keeps the object and its ids.
- O4 AppendTriangle accepts missing or repeated vertices; DMesh3 returns InvalidID.
- O5 Get*Buffer of an empty mesh with a null pointer (what `fixed` gives for a zero-length array): Marshal.Copy throws ArgumentNullException.
- O6 Scale leaves normals and orientation as they are; MeshTransforms.Scale documents that, SimpleMesh.Scale says nothing.
- O7 Arrays of unequal counts (eg fewer normals than vertices) switch the attribute off (Has* false) while Components still lists it.

## Extreme numbers
- IsVertex / IsTriangle: vID * 3 overflows from 715,827,883 on and can answer true.
