# Containers: MeshPointSets, DSubmesh3Set, MeshCaches, MeshIndexUtil, MeshUVSet, MaterialTypes

By hand calculation; nothing was built or run. Files read completely: the six above (420 lines). Read in part, for the callers and the
members these classes forward to: DMesh3, DSubmesh3, EdgeLoop, IndexMap, RefCountVector, DVector, MeshConnectedComponents, PointSetHashtable,
PointAABBTree3, MeshICP, MergeCoincidentEdges, RegionOperator, RegionRemesher, MeshInsertProjectedPolygon, MeshLoopClosure,
DMeshAABBTree3 (winding cache), FastTriWinding, OBJReader, OBJWriter, DMesh3Builder.

## Public members

| Member | Result |
|---|---|
| MeshEdgeMidpoints: Mesh, VertexCount, MaxVertexID, GetVertex, IsVertex, VertexIndices, Timestamp | ok, all read the mesh live, gaps in the edge ids are skipped |
| MeshEdgeMidpoints: HasVertexNormals / Colors, GetVertexNormal / Color | ok, false and constants |
| MeshBoundaryEdgeMidpoints.VertexCount | **kept 2** |
| MeshBoundaryEdgeMidpoints: the other members | ok, live |
| DSubmesh3Set(mesh, keys, func), (mesh, components) | ok; empty key list, empty triangle list and meshes with gaps work |
| DSubmesh3Set: Submeshes, KeyToMesh, GetEnumerator, Mesh, TriangleSetKeys, TriangleSetF | ok, key order; last duplicate key wins (documented) |
| MeshTriInfoCache(mesh): Centroids, Normals, Areas, GetTriInfo | indexed by triangle id, deleted ids stay 0; small triangles: OpenContract |
| MeshTriInfoCache(mesh, scaleFree) (internal) | ok, same operations as DMesh3.GetTriInfo with another epsilon |
| MeshIndexUtil.MapEdgesViaVertexMap, MapLoopViaVertexMap | ok for a map that covers the edges; missing edge: OpenContract |
| DenseUVMesh: UVs, TriangleUVs, AppendUV | ok; ids or counts: OpenContract |
| GenericMaterial.id | **kept 1** (set by OBJReader) |
| GenericMaterial: Invalidf, Invalid, name, Type | value of "not defined": OpenContract |
| OBJMaterial: Ka..Ni, illum, DiffuseColor, Alpha | ok, including Tr = 1 - d |
| OBJMaterial: map_*, bump, disp, decal, refl | **kept 3** (set by OBJReader) |

## Kept

### 1. GenericMaterial.id is not unique: triangles get another material's color
- Where: io/OBJReader.cs:789 `curMaterial.id = Materials.Count`. Replacing a name (line 796) does not raise the count, so the next material
  gets the same id. Faces are sorted into materials by this id (lines 495, 623, UsedMaterials, 342-360).
- Who calls it: StandardMeshReader / OBJReader with ReadMaterials.
- Input: m.mtl with red and blue; an OBJ that names `mtllib m.mtl` twice (two files joined), one red and one blue triangle.
  Ids: red 0, blue 1, then red 2, blue 2.
- Expected: 2 meshes, red triangle (1,0,0), blue triangle (0,0,1). Code: UsedMaterials = {2: blue}, 1 mesh, both triangles blue.
- With n materials all n collapse to the last one used. Two libraries that share one name collapse two materials (a, b | a, c: a and c get 2).
- Promise: io/OBJReader.cs:155 "one mesh per used material"; io/OBJReader.cs:88 "splitting the input mesh by material". Only a warning
  "already exists ... Replacing" is given, which is correct for the same content.
- Test: MaterialIds_LibraryNamedTwice_EveryTriangleKeepsItsMaterial

### 2. MeshBoundaryEdgeMidpoints.VertexCount stays at the count of the constructor
- Where: mesh/MeshPointSets.cs:60-68. MaxVertexID, VertexIndices, IsVertex, GetVertex and Timestamp follow the mesh.
- Who uses it: IPointSet consumers that size arrays by VertexCount: PointAABBTree3.build_top_down (spatial/PointAABBTree3.cs:597-617),
  MeshICP.initialize (mesh_ops/MeshICP.cs:144-149). In the library only MergeCoincidentEdges creates the class; it does not read
  VertexCount and does not edit the mesh while using it, so no library operation is wrong today.
- Input: tetrahedron without its last face (3 boundary edges) and a separate triangle at x = 10 (3). Tree built, last face added, Build().
- Expected: 3 boundary edges; the nearest to (0, 0.5, 0) is the edge with midpoint (10, 1, 0), squared distance 100.25.
- Code: VertexCount 6, the index array is [f, f, f, 0, 0, 0], edge 0 (interior, midpoint (0, 0.5, 0)) is returned.
- The other direction (more boundary edges after a removal): Build() writes past the array, IndexOutOfRangeException.
- Promise: mesh/MeshPointSets.cs:51 "Present mesh boundary-edge midpoints as a point set"; spatial/PointAABBTree3.cs:13-14 "queries throw an
  Exception until Build() is called again".
- Siblings: MeshEdgeMidpoints and RemoveDuplicateTriangles.TriCentroids are right (live counts).
- Test: BoundaryEdgeMidpoints_MeshEdited_RebuiltTreeFindsBoundaryEdge

### 3. Path fields of OBJMaterial hold the command as well
- Where: io/OBJReader.cs:865 `line.Substring( line.IndexOf(tokens[1]) )`: finds the first word of the name inside the command itself.
- Who calls it: every map_*, bump, disp, decal and refl line whose file name has a blank.
- Input: `bump bump map.png`. Expected: "bump map.png". Code: "bump bump map.png" (index 0). `map_Kd a b.png` gives "ap_Kd a b.png".
- OBJWriter then writes `bump bump bump map.png`.
- Promise: io/MaterialTypes.cs:53 (the field is the file of the material); the branch exists only for names with blanks. No sentence in
  the documentation names them, so this is the weakest promise of the three.
- Sibling: io/OBJReader.cs:530, `mtllib lib 1.mtl` is searched as "lib lib 1.mtl" and not found, so all materials are missing (warning).
- Test: MaterialMapPath_FirstWordIsPartOfTheCommand_PathIsTheFileName

## Dropped

- MeshEdgeMidpoints with gaps in the edge ids: EdgeIndices skips them, MaxEdgeID is the size of the id range.
- MeshBoundaryEdgeMidpoints.IsVertex with an id out of range: IsEdge is checked first.
- Midpoint 0.5 a + 0.5 b away from the origin: only rounding.
- Empty boundary (closed mesh) as a point set: one empty leaf, FindNearestPoint gives InvalidID.
- DSubmesh3Set order against KeyToMesh: both are filled in a serial loop after the parallel one.
- DSubmesh3Set keys as boxed int: Dictionary compares by value, KeyToMesh[0] works.
- DSubmesh3Set with lazy keys: enumerated once for both outputs.
- MeshTriInfoCache length of a multiple of the block size, and 0: DVector.resize gives the right Length.
- MeshTriInfoCache parallel writes: each id has its own element.
- scaleFree "bit for bit" against GetTriInfo: same operations in the same order.
- MapLoopViaVertexMap loses BowtieVertices: EdgeLoop says "this may not be initialized".
- MapLoopViaVertexMap orientation: vertices and edges keep their order, FindEdge ignores the direction.
- OBJMaterial.Alpha for `Tr 0.25`: 0.75, right.
- MapLoopViaVertexMap after RegionOperator splits an edge of the loop (RepairPossibleNonManifoldEdges, only with
  RemovePolygonInterior = false): the mapped loop would lack the new vertex. Not refuted, but no input found by hand; no test.

## OpenContract

- DenseUVMesh, mesh/MeshUVSet.cs:8-9 "TriangleUVs has the same # of triangles as that mesh": for a mesh with deleted triangles OBJWriter
  indexes by triangle id. One triangle with id 1 and one UV triangle: written `f 1/1 3/1 2/1`, by count it would be `f 1/1 3/2 2/3`.
  Open whether count or id range is meant. Test: DenseUVMesh_MeshWithDeletedTriangle_WritesTheUVsOfTheTriangle
- Two materials with one name in WriteMesh.Materials: OBJWriter writes two `newmtl` of that name, both parts read back with the last color.
  The default name "///INVALID_NAME" does this to every unnamed material. Test: Materials_TwoWithTheSameName_RoundTripKeepsBothColors
- TriToMaterialMap of -1 after a triangle with a material: OBJWriter writes no line, so the triangle takes the material before it.
- Material names with blanks ("dark red", "dark blue"): OBJReader keeps the first word, so both are "dark". The MTL format forbids blanks.
- `map_Bump` (capital B, as common exporters write it) is an unknown command for OBJReader: bump stays null, with a warning.
- io/MaterialTypes.cs:32 says "-1, or NaN" for a value that the file does not define; d, Ns, Ni and sharpness are float.MinValue (Invalidf), so
  a caller's IsNaN test never fires. The comment is wrong, the constant is used consistently.
- MeshTriInfoCache(mesh): area and normal 0 for a cross product below 2.2e-16 (edges of about 1e-8, or a 1e-6 x 1e-10 triangle, area 5e-17),
  while GetTriArea gives the area. Described at mesh/MeshCaches.cs:35-37; the library uses the scale-free one.
- MapEdgesViaVertexMap / MapLoopViaVertexMap: an edge that B does not have is returned as InvalidID (only a Debug.Assert).
- DSubmesh3Set calls TriangleSetF from several threads: a function that returns a shared buffer gives mixed sets. Not documented.
- DSubmesh3Set with components: TriangleSetF reads the component list live, so after SortByCount it no longer matches KeyToMesh.

## Extreme numbers

- MeshTriInfoCache: edges above about 1e77 overflow the squared length of the cross product, normal 0 or NaN and area infinite.
