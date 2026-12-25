# MeshIOB: io/MeshIOUtil.cs (MeshIOUtil, PolyMeshIO), io/MeshIO.cs

Read completely: io/MeshIOUtil.cs (657 lines), io/MeshIO.cs (280). Read for the claims and callers: PLYReader, PLYWriter, STLWriter, OBJWriter,
StandardMeshWriter, ThreeMFWriter, OFFWriter, ExactDecimal, ShortestDecimal; parts of OBJReader, XYZReader, STLReader and SimpleQuadMesh
(DPolyMesh, DPolyMeshBuilder); docs/design/QUAD_REMESHING.md 4.1, docs/guides/file-formats.md.

## Members checked

PolyMeshIO
- [x] WriteOBJ: 3, 4, n corners, group changes, first group 0 / negative, unwritable faces, -0, no faces
- [x] WritePLY ascii: uchar / int count (255 / 256 corners), groups, float and double
- [x] WritePLY binary: same, layout of the count and the group
- [x] WriteFile: .obj, .ply, binaryPly, other extension, upper case
- [x] ReadPLY: property order and types, list before / after scalars, extra elements, face before vertex, CRLF header (binary too), comments, big endian
- [x] ReadOBJ: v/vt/vn forms, negative indices, forward references, comments, continuation, CRLF, named groups, mmGroup{k}, bare g -> see O1
- [x] ReadFile: extensions, missing file, UTF-8 BOM

MeshIOUtil
- [x] FormatDouble (a Python port of ShortestDecimal against repr: 554,300 values, no difference), [x] FormatFloat (read only)
- [x] FormatFixed / FormatFixedExact (a port against Python's exact "%.nf": 20,000 values, no difference), FormatCoordinate
- [x] ParseDouble, ParseFloat, TryParseDouble, [x] CheckPrecisionDigits, CheckFinite, [x] OBJGroupName, WholeOBJLine, [x] FindUniqueMaterialList

MeshIO
- [x] IOCode, IOReadResult, IOWriteResult (Ok, empty message), [x] IMeshReader, IMeshWriter
- [x] ReadOptions: Defaults (new instance), ReadMaterials, CustomFlags, AllowNonFiniteCoordinates (all readers call RejectsPosition)
- [x] WriteOptions: every field against the writers that the comment names -> see S1
- [x] WriteMesh: Mesh, Name, Materials, TriToMaterialMap, UVs

## Suspicions

S1 KEPT. OBJWriter keeps the group name options of the write before.
- Method: OBJWriter.Write (io/OBJWriter.cs:57-60 stores options.groupNamePrefix and options.GroupNameF in the writer's own fields).
- Callers: users of OBJWriter directly. StandardMeshWriter makes a new OBJWriter per file and is not affected.
- Input: one triangle in group 7, bWriteGroups; write 1 with groupNamePrefix = "part_", write 2 on the same writer with the default null.
- Expected in write 2: "g mmGroup7". Code: "g part_7". Same with GroupNameF: write 1 with a function giving "wall", write 2 with GroupNameF null
  and groupNamePrefix "part_": expected "g part_7", code "g wall".
- Promise: io/MeshIO.cs:203 "Prefix for OBJ group names, followed by the group ID. If null, OBJWriter uses "mmGroup"."
- Sibling: STLReader.ParseArguments stores the CustomFlags of one read in its fields the same way (no sentence says that they are for one read).
- Test: ObjWriter_GroupNameOptionsOfOneWrite_DoNotReachTheNextWrite

S2 -> O1. ReadOBJ skips an unreadable v line and every later index is one off.
S3 dropped. Ascii PLY with doublePrecision false reads back 0.1, binary reads (double)0.1f: differs by 1.5e-9, below one float ulp (7.5e-9).
S4 dropped. A negative OBJ index before the first vertex: becomes negative and the face is skipped with the warning.
S5 dropped. A face that names a later vertex: checked after the whole file, read correctly.
S6 dropped. Name "wall" and then "mmGroup1" both give group 1: documented (MeshIOUtil.cs:358-359).
S7 dropped. "g mmGroup0" when only an unwritable face has a group: the groups read back are the same.
S8 dropped. 256 corners in uchar: the count type changes to int above 255.
S9 dropped. CRLF in the header of a binary PLY: the reader ends lines at \n and trims, the data starts at the right byte.
S10 dropped. Face element before the vertex element, extra lists, scalars before the list: read by declared order, indices checked at the end.
S11 dropped. "\" in a comment or before a comment: the comment is cut first, continuation only where a \ is left.
S12 dropped. Int.MinValue group: haveGroup makes the first g line appear; read back as written.
S13 dropped. FormatFixed ties, -0, values that round to 0: equal to Python's exact formatting.
S14 dropped. CheckFinite with separate UVs, triangles only, float range: each writer's flags match what it writes, StandardMeshWriter's too.
S15 dropped. Shared ReadOptions.Defaults / WriteOptions.Defaults: a new instance, and a struct copy.
S16 dropped. XYZWriter ignores bPerVertexNormals: documented in XYZReader.cs, and WriteOptions names only OBJ, PLY, glTF.
S17 -> O2, S18 -> O3, S19 -> O4.

## OpenContract

- O1 PolyMeshIO.ReadOBJ, a v line that does not parse. "v 0 0 0 / v 1 0 / v 1 0 0 / v 1 1 0 / v 0 1 0 / f 1 3 4": the file's face is
  (0,0,0) (1,0,0) (1,1,0); the code returns Ok with (0,0,0) (1,1,0) (0,1,0), and a warning if a handler is given.
  The class remarks say "a line that does not parse is skipped, as in OBJReader" (MeshIOUtil.cs:353-354), but OBJReader returns FileParsingError
  (OBJReader.cs:76-77) because "skipping it would shift the index of every later vertex and the faces would silently use other vertices".
  The skip itself is documented and an existing test asserts it (CoverageGateTests), so this is a decision, not a clear bug.
  Test: PolyReadObj_UnreadableVertexLine_DoesNotMoveTheFacesToOtherVertices
- O2 ReadPLY of a file with 0 vertices and 0 faces is Ok with an empty mesh; the class remarks end "A file without vertices or faces returns
  GarbageDataError" (MeshIOUtil.cs:360), which seems meant for OBJ only. No test.
- O3 OBJWriter: a triangle whose TriToMaterialMap entry is -1 stays under the usemtl of the triangle before. No sentence says what -1 means. No test.
- O4 OBJWriter used directly formats a negative group id with the current culture (OBJWriter.cs:187), eg U+2212 as the minus sign in
  sv-SE; StandardMeshWriter sets the invariant culture. No test.

## Extreme numbers

- ReadOBJ: "v inf 0 0" does not parse, so the line is skipped (O1) instead of failing as non-finite; "nan" does the same on .NET Framework only.
- WriteOBJ / WritePLY write NaN and infinity and return Ok (documented); WritePLY with doublePrecision false turns 1e39 into Infinity.
