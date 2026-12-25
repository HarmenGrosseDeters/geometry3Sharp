# SimpleMeshA: mesh/SimpleMesh.cs (SimpleMesh, SimpleMeshBuilder) and the SimpleMesh side of mesh/MeshTransforms.cs

All results by reading and hand calculation; nothing was run.

## Public members checked
SimpleMesh
- [x] ctor (), ctor (IMesh): gaps in ids, attributes (ok), groups (S3)
- [x] Initialize(flags), Initialize(arrays): S4
- [x] Components, Timestamp (S4), HasVertexNormals/Colors/UVs, HasTriangleGroups
- [x] AppendVertex x2, AppendVertices, AppendTriangle, AppendTriangles(int[], map, g), AppendTriangles(IndexArray3i, groups) (S1)
- [x] Translate, Scale x2
- [x] VertexCount, TriangleCount, MaxVertexID, MaxTriangleID, IsVertex / IsTriangle (S2)
- [x] GetVertex, GetVertexNormal/Color/UV, GetVertexAll, GetTriangle, GetTriangleGroup, all iterators, VertexIndices, TriangleIndices
- [x] SetVertex, SetVertexNormal, SetVertexColor, SetVertexUV
- [x] Get*Array, GetVertexArrayFloat, Get*Buffer (with DVector.FastGetBuffer, also at a full last block)

SimpleMeshBuilder
- [x] AppendNewMesh x2 (S3), SetActiveMesh, AppendTriangle x2, AppendVertex x2, SupportsMetaData, AppendMetaData, BuildMaterial, AssignMaterial

MeshTransforms
- [x] Translate x2, Rotate x6, Scale x4, ToFrame, FromFrame, ConvertZUpToYUp x4, ConvertYUpToZUp x4, FlipLeftRightCoordSystems x4, VertexNormalOffset, PerVertexTransform x7

## Kept

### S1 AppendTriangles(IndexArray3i, groups) loses all groups
- Library caller: MeshGenerator.MakeMesh(SimpleMesh) / MakeSimpleMesh (mesh_generators/MeshGenerators.cs:57).
- Input: 4 vertices, triangles (0,1,2) (0,2,3), groups {7, 9}, a new SimpleMesh (groups enabled).
- Expected: HasTriangleGroups true, groups {7, 9}. Code: Triangles.Add runs first (SimpleMesh.cs:208), then HasTriangleGroups (209) compares FaceGroups.Length 0 with
  Triangles.Length / 3 = 2: false, so no group is added. From then on the lengths never match again: later AppendTriangle(i, j, k, g) drops its group too,
  GetFaceGroupsArray() is null, while Components still says FaceGroups.
- Broken promise: the comments in the two sibling methods, SimpleMesh.cs:162 "the Has* properties compare lengths with Vertices, so evaluate them before appending"
  and :195 "compares lengths with Triangles, so check before appending"; the parameter `groups`.
- Note for the lead: the existing test MeshFixesTests.SimpleMesh_AppendKeepsAttributes (tests/geometry3Sharp.Tests/MeshFixesTests.cs:320) asserts HasTriangleGroups after
  exactly this call, so by hand calculation it fails on this source copy. Check that the copy is the intended revision.
- Siblings: AppendTriangles(int[], ...) and AppendVertices evaluate first, ok.
- Test: AppendTriangles_IndexArray_KeepsGroups

### S2 IsVertex / IsTriangle are true for negative ids
- Library caller: every MeshTransforms loop; ids outside 0..Max-1 reach it in PerVertexTransform(vertices, ...), (vertices, MapV, ...) and (target, source, mapV, ...)
  (MeshTransforms.cs:392, 406, 421), where a map gives -1 for "not mapped".
- Input: any SimpleMesh, IsVertex(-1). Expected false. Code: -1 * 3 < Vertices.Length is true (SimpleMesh.cs:275, 278). PerVertexTransform then calls GetVertex(-1), index -3, block -1:
  ArgumentOutOfRangeException, where a DMesh3 skips the vertex.
- Broken promise: DMesh3.InvalidID = -1 (DMesh3.cs:122); same IMesh member in DMesh3 / NTMesh3 is false for it (core/RefCountVector.cs:69 index >= 0);
  MeshTransforms.cs:400 "Apply TransformF to subset of mesh vertices defined by MapV[vertices]". The interface has no sentence of its own on negative ids.
- Siblings: DSimpleQuadMesh.IsVertex / IsQuad (mesh/SimpleQuadMesh.cs:122, 127).
- Test: IsVertex_IsTriangle_InvalidID_IsFalse

### S3 SimpleMesh(IMesh) puts triangles without a group into group 0
- Library caller: SimpleMeshBuilder.AppendNewMesh(DMesh3), which BinaryG3Reader calls (io/BinaryG3ReaderWriter.cs:75).
- Input: DMesh3 with groups enabled, triangle 0 in group 0, triangle 1 appended without a group (-1).
- Expected: groups {0, -1}. Code: AppendTriangle(..., -1) stores 0 (SimpleMesh.cs:56, 186): {0, 0}. FaceGroupUtil.FindTrianglesByGroup(copy, 0) gives 2 triangles, on the source 1.
- Broken promise: a constructor with parameter `copy`; FaceGroupUtil.cs:72-73 "triangles can have group -1 (the AppendTriangle default)". The copies of the siblings keep -1:
  DMesh3.Copy(IMesh) (DMesh3.cs:347), NTMesh3 (NTMesh3.cs:124). Weaker than S1: no sentence says that the SimpleMesh copy keeps -1.
- Test: CopyOfMesh_KeepsUngroupedTrianglesApart

### S4 Initialize does not change the timestamp
- Library caller: Initialize(flags) by the constructors and SimpleMeshBuilder (new meshes, harmless); the stamp is read by PointAABBTree3 (spatial/PointAABBTree3.cs:76, 87).
- Input: 4 vertices (Timestamp 4), then Initialize(arrays) with other vertices, or Initialize(flags), which empties the mesh. Expected: another Timestamp. Code: still 4.
  A PointAABBTree3 on the mesh then answers from the old points instead of throwing "mesh has been modified since tree construction".
- Broken promise: SimpleMesh.cs:106 "Timestamp is incremented any time any change is made to the mesh".
- Test: Initialize_ChangesTimestamp

## Dropped
- D1 ctor (IMesh) with gaps in the ids: mapV has MaxVertexID entries and triangles are remapped, ok.
- D2 AppendVertex: Has* read after a partial append: each Has* compares with Vertices, which is appended last, ok.
- D3 AppendVertices fills defaults wrongly: Add(values, nRepeat) repeats the whole pattern, ok.
- D4 Get*Buffer at a full or an empty last block: copies iCurBlockUsed elements, 2048 or 0, ok.
- D5 SimpleMesh.Scale(s) counts the timestamp twice: harmless, it only has to change.
- D6 Scale with bFixOrientation, mirrored normals: inverse transpose of (1,1,-1) maps an outward normal to the outward normal, triangles reversed, ok.
- D7 ConvertZUpToYUp and back: (x,z,-y) then (x,-z,y) gives (x,y,z); determinant +1, ok.
- D8 ToFrame / FromFrame / Rotate(Quaternionf) far from the origin: computed in double; what is left is the float quaternion (1 float ulp).
- D9 Rotate(Frame3f): origin and axes are both turned, ok.
- D10 PerVertexTransform(TransformSequence) with a non-uniform scale gives wrong normals: documented, "transformed with TransformV" (MeshTransforms.cs:364).
- D11 SimpleMeshBuilder.AssignMaterial with meshID -1: the list throws ArgumentOutOfRangeException as well.

## OpenContract
- O1 MeshTransforms.Scale(..., bFixOrientation: true) with a mirroring scale and FlipLeftRightCoordSystems throw for a SimpleMesh as documented, but only after all vertices and normals
  are changed: the caller keeps a mirrored, inside-out mesh. Test: RefusedMirror_LeavesMeshUnchanged.
- O2 Scale(..., true) with a zero factor (flatten, scale (1,1,0), normal (0,0,1)): 1 / 0 = infinity, normalized NaN, stored as the normal. The inverse transpose does not exist.
- O3 Attributes that are absent: DMesh3 returns defaults (group -1, normal +Y, colour 1, uv 0) and ignores SetVertexNormal; SimpleMesh throws NullReferenceException.
  Reaches PerVertexTransform with normals (MeshTransforms.cs:339, 354).
- O4 SimpleMeshBuilder.AppendNewMesh(DMesh3) stores a compacted copy, DMesh3Builder the mesh itself: vertex ids of a mesh with gaps are not valid for later AppendTriangle calls.
- O5 (MeshGenerators.cs, not my file) MakeSimpleMesh with WantUVs / WantNormals = false: the mesh still has UVs (0,0) and normals (0,1,0).

## Extreme numbers
- IsVertex(1000000000): 3e9 overflows int to -1294967296, so true (same line as S2).
- Scale(..., true) with factors above about 4.5e15: the scaled normal is shorter than MathUtil.Epsilon and becomes zero.
