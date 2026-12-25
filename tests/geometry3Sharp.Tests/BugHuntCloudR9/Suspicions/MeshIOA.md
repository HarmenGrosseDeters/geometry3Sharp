# MeshIOA: io/MeshIO.cs, io/MeshIOUtil.cs

Nothing was built or run; the values are by hand. Read completely: MeshIO.cs, MeshIOUtil.cs, all mesh writers (OBJ, PLY, STL, OFF, XYZ, 3MF,
glTF, g3mesh, StandardMeshWriter), OBJ / PLY / OFF / XYZ readers, PolygonTriangles, MaterialTypes; partly: STL, 3MF, glTF, Standard readers,
DMesh3Builder, DPolyMesh, ShortestDecimal. Several faults lie in OBJReader / OBJWriter: they are where an option of MeshIO.cs is not honoured.

## Public members checked
MeshIO.cs
- [x] IOCode, IOReadResult / IOWriteResult (code, message, Ok)
- [x] ReadOptions.ReadMaterials: OBJReader only. S1, S2, S3
- [x] ReadOptions.CustomFlags: STLReader only. O1, O2
- [x] ReadOptions.AllowNonFiniteCoordinates: checked in OBJ, STL (both), OFF, PLY, XYZ, 3MF, glTF, g3mesh, PolyMeshIO.ReadOBJ / ReadPLY
- [x] ReadOptions.Defaults (new instance each time), WriteOptions.Defaults (struct copy)
- [x] bWriteBinary: STL, PLY; ignored elsewhere as said
- [x] bPerVertexNormals / Colors / UVs: OBJ, PLY, glTF (XYZ writes normals always, documented on XYZWriter)
- [x] bWriteGroups: S4; groupNamePrefix, GroupNameF: S7
- [x] bCombineMeshes: ascii STL, 3MF
- [x] RealPrecisionDigits: STL, OFF (15 or more shortest, less fixed), PLY (above 7 double)
- [x] bWriteMaterials, MaterialFilePath: S5, S6, S2
- [x] ProgressFunc: O3; AsciiHeaderFunc: OBJ, PLY
- [x] WriteMesh.Mesh / Name (STL, 3MF, glTF) / Materials / TriToMaterialMap / UVs: S5, S6, S8

MeshIOUtil.cs
- [x] FormatDouble, FormatFloat, FindUniqueMaterialList (S6); internal FormatFixed, FormatCoordinate, ParseDouble, ParseFloat, TryParseDouble,
  CheckPrecisionDigits, CheckFinite, OBJGroupName, WholeOBJLine
- [x] PolyMeshIO.WriteOBJ, WritePLY (text, binary, doublePrecision), WriteFile, ReadPLY, ReadOBJ, ReadFile

## Kept (most harmful first)

### S1 Material ids collide after a name is defined twice
- Method: OBJReader.ReadMaterials, OBJReader.cs:789 `curMaterial.id = Materials.Count`. Called by: OBJFormatReader, StandardMeshReader with ReadMaterials.
- Input: a.mtl "red"; b.mtl "red", "blue"; one triangle with each.
- Hand: red id 0 (count 1); second red id 1, replaces (count still 1); blue id 1. Triangles are sorted by id, UsedMaterials[1] = "blue" (last).
- Expected: red triangle Kd (1,0,0), blue triangle Kd (0,0,1). Code: one mesh, both triangles blue.
- Promise: OBJReader.cs:155 "one mesh per used material if there are several materials"; MeshIO.cs:60 "OBJ files load their .mtl material libraries".
- Sibling: none. Test: ReadMaterials_NameDefinedTwice_NextMaterialKeepsItsOwnTriangles

### S2 Material names with a space are cut to the first word
- Method: OBJReader.cs:788 `name = tokens[1]`, :543 `find_material(tokens[1])`. The writer writes the whole name.
- Input: materials "wood red", "wood blue", written with bWriteMaterials, read with ReadMaterials.
- Hand: both are named "wood"; the second replaces the first; both usemtl lines find it.
- Expected: two materials. Code: one mesh, both triangles blue.
- Promise: MeshIO.cs:198 "write the materials in WriteMesh.Materials", MeshIO.cs:60. Group names, mtllib and map names with spaces are read whole.
- Sibling: none. Test: WriteAndReadMaterials_NamesWithASpace_StayTwoMaterials

### S3 A file name with a space is read with the keyword in front
- Method: OBJReader.parse_mtl_path, OBJReader.cs:865 `line.Substring(line.IndexOf(tokens[1]))`: finds the word inside the keyword.
- Input: "map_Kd map 1.png". IndexOf("map") = 0.
- Expected: "map 1.png". Code: "map_Kd map 1.png".
- Promise: the branch exists for names with spaces; "wood 1.png" is read right. MeshIO.cs:60.
- Siblings: all ten map lines, and mtllib (OBJReader.cs:530): "mtllib lib 1.mtl" looks for "lib lib 1.mtl", all materials are lost (warning only).
- Test: ReadMaterials_TextureNameWithASpace_ThatStartsLikeTheKeyword

### S4 A mesh without groups continues the group of the mesh before
- Method: OBJWriter.Write (write_triangles_flat writes no "g"). Called by: StandardMeshWriter.WriteMeshes / WriteFile.
- Input: mesh 0 with group 7, mesh 1 without groups, bWriteGroups.
- Expected: the face of mesh 1 is not in mmGroup7 (eg a bare "g", which both OBJ readers take as the default group). Code: it follows "g mmGroup7".
- Promise: MeshIO.cs:182 "Write triangle groups as OBJ "g" groups": the file states a group that the triangle does not have.
- Sibling: S5. Test: WriteGroups_MeshWithoutGroups_DoesNotContinueTheGroupOfTheMeshBefore

### S5 A mesh without materials continues the material of the mesh before
- Method: OBJWriter.Write (bWriteMaterials false for that mesh, no usemtl). Same for a triangle with map value -1 after one with a material
  (set_current_material skips it).
- Input: mesh 0 with "red", mesh 1 with Materials = null.
- Expected: the face of mesh 1 does not use "red". Code: it follows "usemtl red".
- Promise: MeshIO.cs:248 "Set of materials (possibly) used in this mesh", MeshIO.cs:250 "Maps triangle index to an index in Materials".
- Less sure than S4: OBJ has no line that ends a material, so a fix has to write such faces first or name a neutral material.
- Test: WriteMaterials_MeshWithoutMaterials_DoesNotContinueTheMaterialOfTheMeshBefore

### S6 Two different materials with one name are written as one
- Method: MeshIOUtil.FindUniqueMaterialList (distinct by reference) and OBJWriter.write_materials: "newmtl Material" twice, both faces "usemtl Material".
- Input: two meshes, each with its own "Material" (red, blue), eg read from two files.
- Expected: the two faces name different materials. Code: the same name; a reader gives both the last one (blue).
- Promise: MeshIO.cs:250 "Maps triangle index to an index in Materials"; MeshIO.cs:198. No sentence covers equal names: could be ruled OpenContract.
- Test: WriteMaterials_TwoDifferentMaterialsWithOneName_StayApart

### S7 Options of one write stay in the writer
- Method: OBJWriter.cs:58, :60: options.groupNamePrefix / GroupNameF are stored in the public fields. StandardMeshWriter makes a new writer: only direct users.
- Input: write with prefix "part", then with WriteOptions.Defaults on the same instance, group 7.
- Expected: "g mmGroup7". Code: "g part7".
- Promise: MeshIO.cs:203 "If null, OBJWriter uses "mmGroup"".
- Sibling: STLReader.ParseArguments (STLReader.cs:103-110): CustomFlags of one Read stay in RebuildStrategy / WantPerTriAttribs for the next.
- Test: WriteGroups_SecondWriteWithoutPrefix_UsesTheDefaultPrefix

### S8 WriteMesh.UVs are written with 8 decimals
- Method: OBJWriter.cs:137 `FormatFixed(..., 8)`; per-vertex UVs use 10.
- Input: u = 1.2345e-6 (float).
- Expected: 0.0000012345 (within 5e-11). Code: 0.00000123, off by 4.5e-9 (0.4 %, about 40,000 float ulp).
- Promise: docs/guides/file-formats.md:47 "OBJ colours have 8 decimals and normals and UVs 10".
- Test: WriteSeparateUVs_HaveTenDecimals

## Dropped
- D1 FormatFixed probe wrong about ties: if the probe fails, the exact path is used; both give the documented text.
- D2 FormatFixedExact with e >= 0, decimals = 0, v = 0, -0: digits and padding are right by hand.
- D3 PLY drops normals if one mesh has none: documented on PLYWriter.
- D4 XYZ ignores bPerVertexNormals: documented on XYZWriter.
- D5 PolyMeshIO: groups with 0, negative, only on faces that are not written: "g mmGroup0" reads back as 0. Right.
- D6 PolyMeshIO: a name before "mmGroup{k}" merges two groups: documented.
- D7 PolyMeshIO PLY with a face above 255 corners: "int" count in header and data. Right.
- D8 PolyMeshIO.ReadOBJ negative index before the first vertex: stays negative, face skipped as documented.
- D9 WholeOBJLine: comment that ends in \, several continuations, end of file, line counts: right.
- D10 vn / vt indices over several meshes with different attributes: own counters. Right.
- D11 Deleted vertices and triangles (gaps): every writer maps by id. Right.
- D12 glTF with CenterNodes off, empty mesh, points: right.
- D13 STL facet normal of small triangles: edges are normalized before the cross product.
- D14 STL and 3MF combined: one solid / object, indices offset. Right.

## OpenContract (no tests)
- O1 STLReader.PerTriAttribFlag set to false turns WantPerTriAttribs on (STLReader.cs:108 looks only for the key); the doc says "attach flag".
- O2 A null ReadOptions works in OFF, PLY, XYZ, g3mesh, but throws in STLReader (options.CustomFlags).
- O3 ProgressFunc "(current, total)": OFF reports (N + mi, 2(N - 1)), so (1, 0) for one mesh and (3, 2) for two; STL (0, 0) for one mesh.
  A callback that divides by total fails. MeshIO.cs:209 says only that the meaning differs per writer.
- O4 PolyMeshIO.ReadOBJ skips a bad "v" line "as in OBJReader" (MeshIOUtil.cs:354), but OBJReader now fails there, because skipping shifts the index of
  every later vertex. ReadOBJ returns Ok with faces on other vertices. The skip is documented, the comparison is wrong.
- O5 One used material: faces before the first usemtl get it too (BuildMeshes_Simple, OBJReader.cs:313); with two materials they stay without.
  The Read comment promises one mesh in this case.
- O6 "mtllib a.mtl b.mtl" (several names, allowed by the OBJ format) is looked up as one name; warning, no materials.
- O7 OBJReader.ReadMaterials(path) on a new reader: Materials is null, every newmtl line fails inside the catch, the result is Ok; Read() clears the set anyway.
- O8 Mesh 0 with colors, mesh 1 without: the OBJ has both kinds of v lines and OBJReader then drops all colors without a warning.
- O9 WriteMesh.UVs with gaps in the triangle ids of Mesh: TriangleUVs is read by id; "the same triangles" does not say id or position.
- O10 SimpleQuadMesh.WriteOBJ ignores bWriteGroups although the mesh can have face groups.
- O11 mtllib gets only the file name of MaterialFilePath: a .mtl in another folder than the .obj is not found.

## Extreme numbers
- PolyMeshIO writers and SimpleQuadMesh.WriteOBJ write NaN / infinity with Ok (the other writers refuse).
- PLYWriter refuses for a NaN normal of one mesh although normals are not written because another mesh has none.
- WritePLY with doublePrecision false: a coordinate above float.MaxValue is written as infinity.
