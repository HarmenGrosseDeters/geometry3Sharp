# File Formats & I/O

`geometry3Sharp` supports standard triangle mesh formats through `StandardMeshReader` and `StandardMeshWriter`, plus specialized readers and writers for point clouds, quad/polygon meshes, tetrahedral meshes, height grids (DGM/DTM), and 2D vector geometry.

---

## Supported mesh and point cloud formats

| Format | Read | Write | Key features & defaults |
|---|---|---|---|
| `.obj` | yes | yes | Materials (`.mtl`), face groups, UVs, vertex colors extension |
| `.stl` | yes | yes | ASCII (read as `double`) and binary (`WriteOptions.bWriteBinary`, `float32`) |
| `.off` | yes | yes | Triangulates polygons (see below); fewer faces than declared, or a face with a missing or out-of-range vertex index, is `FileParsingError` (a bad face line is named by its line number) |
| `.g3mesh` | yes | yes | Packed binary `DMesh3` (`gSerialization`); validates counts and topology on restore, rejects non-finite coordinates (unless `AllowNonFiniteCoordinates`) |
| `.xyz` | yes | yes | ASCII point cloud (`x y z` or `x y z nx ny nz`), vertex-only `DMesh3` |
| `.ply` | yes | yes | ASCII & binary (LE/BE read, LE write); normals, colors, UVs, point sets |
| `.3mf` | yes | yes | Core spec + `basematerials`, `m:colorgroup`, `t:trianglesets`, `b:beamlattice` (`BeamLattice3`); converts to mm by default |
| `.glb` / `.gltf` | yes | yes | glTF 2.0; node transforms applied, primitives as face groups, normals/colors/UVs; on an error nothing is appended to the builder; indices must be unsigned integer accessors |

---

## Reading and writing meshes

- **Namespace & classes:** `g3.StandardMeshReader`, `g3.StandardMeshWriter`, `ReadOptions`, `WriteOptions`
- **Files with several meshes** (glTF nodes with a mesh, 3MF build items, STL solids): `ReadMeshes` returns a list, one mesh per object. `ReadMergedMesh` returns all of them as one mesh (parts not welded, triangle groups kept apart). `ReadMesh` is for files that hold one mesh ([table](#which-files-readmesh-reads)).
- **Example:** [MeshIOExample.cs](../examples/MeshIOExample.cs)

```csharp
using System.Collections.Generic;
using g3;

// One mesh per object of the file; the handler gets the warnings
List<DMesh3> objects = StandardMeshReader.ReadMeshes("scene.glb", (msg, _) => Console.WriteLine(msg));
if (objects == null)
    Console.WriteLine("failed to read scene.glb");

// Or everything as one mesh
DMesh3 mesh = StandardMeshReader.ReadMergedMesh("scan.glb");
if (mesh != null) {
    IOWriteResult res = StandardMeshWriter.WriteMesh("scan.3mf", mesh, WriteOptions.Defaults);
    if (res.code != IOCode.Ok)
        Console.WriteLine(res.message);
} else {
    Console.WriteLine("failed to read scan.glb");
}

// Write several named parts into one .3mf file (read back with StandardMeshReader.ReadMeshes)
var parts = new List<WriteMesh> { new WriteMesh(partA, "part_a"), new WriteMesh(partB, "part_b") };
IOWriteResult plateRes = StandardMeshWriter.WriteFile("plate.3mf", parts, WriteOptions.Defaults);
if (plateRes.code != IOCode.Ok)
    Console.WriteLine(plateRes.message);

// With ReadOptions: connect to warningEvent of a reader instance
var builder = new DMesh3Builder();
var reader = new StandardMeshReader { MeshBuilder = builder };
reader.warningEvent += (msg, _) => Console.WriteLine("warning: " + msg);
IOReadResult readRes = reader.Read("scan.off", ReadOptions.Defaults);
if (readRes.code == IOCode.Ok)
    Console.WriteLine($"{builder.Meshes.Count} meshes");      // the result is in the builder
else
    Console.WriteLine(readRes.message);
```

### GLB meshes are often open

glTF and GLB store a corner once per normal, texture coordinate or colour, so a box with sharp edges loads with 24 vertices and is not closed. Primitives of one glTF mesh that use the same accessors for every attribute share their vertices when they meet earlier primitives of that block only in plain seams (one triangle per side, opposite directions, and no back-side triangle); different accessors or other overlaps keep separate vertices, and nothing is welded by position. `SolidPlaneCut`, `MeshOffset` (hollowing) and other solid operations refuse an open mesh. Repair each object before them:

```csharp
var repair = new MeshRobustRepair(mesh);
if (repair.Apply())
    mesh = repair.Mesh;   // closed, equal corners joined
else
    Console.WriteLine(repair.ResultReason);
```

`new MergeCoincidentEdges(mesh).Apply()` only joins equal corners and keeps the triangles. That is enough for a box, but many models stay open or cross themselves, so check `MeshRobustRepair.NotCleanReason(mesh)` after it. Either way, a joined corner keeps only one of its normals, texture coordinates and colours, so sharp edges and texture seams can look wrong afterwards. Where the repair has to change the surface, it can also fill openings, remove inner surfaces and drop these attributes altogether: compare the result with the file. More: [Repair a broken file](repair-and-wrapping.md#repair-a-broken-file).

### Which files `ReadMesh` reads

| Format | `ReadMesh` |
|---|---|
| `.3mf`, `.gltf`, `.glb` | Always refused (`NotSupportedException`), also with one object |
| `.stl` | Binary and ASCII with one solid are read; ASCII with several solids that have vertices is refused (also a solid whose triangles are all degenerate) |
| `.g3mesh` | Read if it holds one mesh with vertices; refused if it was written with several |
| `.obj`, `.off`, `.ply`, `.xyz` | Read (one mesh with the default options `ReadMesh` uses) |

Use `ReadMeshes` or `ReadMergedMesh` for a refused file. Up to 1.0.324, `ReadMesh` returned the first mesh and dropped the others.

---

## Errors, warnings and what is not read

- **Error handling:** `WriteMesh` returns `IOWriteResult` (`IOCode` + message) without throwing; `StandardMeshReader.ReadMeshes`, `ReadMergedMesh` and `ReadMesh` return `null` on read failure. `ReadMesh` throws if it refuses the file (below) or if the file reads cleanly but contains no mesh.
- **Content that is not read:** where a reader leaves out part of a file (eg data after the declared counts, a required 3MF or glTF extension), the result is `Ok` and `StandardMeshReader.warningEvent` says what; connect to it, or pass a handler to `ReadMeshes`, `ReadMergedMesh` or `ReadMesh`, to notice incomplete meshes. 3MF files in the 0.93 namespace are read; a model in an unknown namespace fails. glTF morph target weights, GPU instancing and meshes of other scenes are not read, each with a warning; a skinned glTF mesh is placed by its joints (its rest pose), not by its node.
- **Colors and attributes that are not read** also give a warning: PLY face colors and face `texcoord`, and OBJ vertex colors if only some vertices have one. So do XYZ values 4 to 6 that look like colors rather than normals, a 3MF part with another unit than the root model, and a GLB file shorter than its header says.
- **Vertex limit:** a vertex takes at most 32,766 triangles. `DMesh3Builder` doubles a full vertex and gives the further triangles to the new one, so no surface is missing, but the mesh has an open seam there. `DoubledVertices` counts them; `StandardMeshReader` says how many in a warning and in the result message, while the code stays `Ok`.
- **Non-finite coordinates:** by default (`ReadOptions.AllowNonFiniteCoordinates = false`), NaN or infinite vertex coordinates (including text values overflowing `double`) fail with `IOCode.FileParsingError` on every .NET runtime. Set `AllowNonFiniteCoordinates = true` to accept them.

---

## Large coordinates and units

- **float32 output at UTM-sized coordinates:** binary STL (`WriteOptions.bWriteBinary`) casts every vertex to `float32`, and many glTF/GLB and 3MF consumers read positions as `float32`. A `float32` has 24 mantissa bits, so at 5,000,000 m the spacing is 0.5 m and a vertex moves by up to 0.25 m. Recentre before writing (translate by the bounding-box center), keep the offset, and add it back after reading; `MeshIOExample.Float32RoundTrip` ([source](../examples/MeshIOExample.cs)) shows the error with and without. `GLTFWriter` and PLY need no manual step (see below).

---

## Notes per format

### STL

- **STL (`STLWriter` / `STLReader`):** With `RealPrecisionDigits` of 15 (the default) or more, ASCII STL coordinates are the shortest text that reads back as the same `double` (with an exponent, `1E-16`, for very small or large values); below 15 they have that many decimals. `STLReader` parses its vertices as `double` (correctly rounded, invariant culture), and its welding strategies compare them in `double`, so an ASCII round trip keeps the precision also at UTM coordinates. For ASCII files of other tools this means: two copies of a vertex written with different digits that round to the same `float32` are two points now (only the tolerant weld, within `WeldTolerance`, joins them), and a coordinate beyond the `float32` range is finite. Binary STL stays `float32` by the format; recentre before writing it, as above.
- **Welding STL:** by default `STLReader` closes cracks up to `WeldTolerance` (1e-6). Where that would collapse triangles of a model smaller than 1, it welds with 1e-6 of the model's largest box side instead, so a small model keeps its triangles (slivers beside long edges are still dropped). With the default tolerance, a closed part that the weld would drop altogether (all its triangles thinner than the tolerance, none touching what stays) is kept; other dropped triangles are counted in a warning. A `WeldTolerance` that you set is used as it is.
- **Triangles STL cannot keep:** STL stores no vertex indices, so a triangle with two corners at one point is not in the mesh that is read. `STLReader` reports their number to `warningEvent`; the result stays `Ok`. This also covers triangles that a `TolerantVertexWeld` you ask for welds together.

### OBJ, OFF and polygon faces

- **Polygons (OBJ, OFF, PLY):** a face with more than three corners is split as a fan from its first corner. Where a corner points inwards, so that the fan would leave the face and overlap itself, the face is triangulated in its plane instead (above 256 corners by `ConstrainedDelaunayMesh2`). A face with a hole can be written as one outline that runs to the hole and back along the same edge. A face whose outline crosses itself keeps the fan, with a warning where a fan triangle faces against the face (a symmetric bowtie, which has no area vector, gets none); so does one above 256 corners whose outline touches itself in another way. An `IPolygonMeshBuilder` gets PLY faces whole.
- **Data a read leaves out, with a warning (`warningEvent`):** OFF colours, normals and texture coordinates; binary STL attribute bytes, where some writers store a colour (`STLReader.WantPerTriAttribs` reads them); 3MF colours, base materials and triangle sets in the `StandardMeshReader` methods (`ThreeMFReader` gives them in `Extensions`); PLY face colours and texture coordinates; values after the coordinates of a plain `OFF` vertex. `StandardMeshReader` also reports a triangle that the file stores twice (same corners, same direction): the mesh holds it once.
- **Data a read leaves out, without a warning:** solid names of STL; the alpha of PLY colours and PLY vertex properties other than position, normal, colour and texture coordinates; glTF tangents (`TANGENT`) and texture coordinate sets after the first (`TEXCOORD_1`); object names (`o`) of OBJ. Skins and animations of glTF are not part of a mesh.
- **Faces that are not flat:** how such a face is split changes the shape, so the three readers report it through `warningEvent`, once per file: the number of faces with a corner off its mean plane by more than 1/100 of the face's width (and 1/10,000 of its radius), and the largest such distance. The triangles are not changed; 3MF, STL and glTF files hold triangles only.
- **OFF and the OBJ attributes (`OFFWriter`, `OBJWriter`, `SimpleQuadMesh.WriteOBJ`):** OFF positions follow ASCII STL (above). OBJ colours and the UVs of a separate layer (`WriteMesh.UVs`) have 8 decimals, normals and per-vertex UVs 10, as the exact decimal value rounded to the nearest (an exact tie to even, as `F` on .NET 10), the same text on every framework. `SimpleQuadMesh.WriteOBJ` writes positions as `OBJWriter` does (the shortest exact text, invariant culture).
- **OBJ materials and groups (`OBJReader`, `OBJWriter`):** in an OBJ file a `g` or `usemtl` line holds for all faces after it. `OBJWriter` therefore puts faces of a mesh without groups that follow a group under `g default`, and gives triangles without a material that follow one with a material `usemtl default`, a grey material it adds to the `.mtl` file. Different materials with one name are written as `name`, `name_2`.
- **OBJ with `ReadOptions.ReadMaterials`:** one mesh per used material, and one for the faces without a material. A material name is all words after `newmtl` or `usemtl`. A name defined again is still one material, with the last definition; of several files in one `mtllib` line the first that defines the name counts.

### PLY and XYZ

- **PLY (`PLYReader` / `PLYWriter`):** positions are written as `double` unless `WriteOptions.RealPrecisionDigits <= 7`. Face-less `.ply` files load as vertex-only `DMesh3` point sets, which `MeshAlphaWrap(mesh)` accepts directly.
- **XYZ (`StandardMeshReader` / `XYZWriter`):** reads `x y z` or `x y z nx ny nz` per line into a vertex-only `DMesh3`; `XYZWriter` writes round-trip exact decimal values.

### glTF / GLB

- **glTF / GLB (`GLTFReader` / `GLTFWriter`):** glTF stores `float32` vertex positions. To preserve precision at large coordinates (such as UTM), `GLTFWriter` writes vertices relative to each mesh's bounding-box center and stores the center in the node translation. `GLTFReader` applies the node transform in `double`. Coordinates are not axis-converted (glTF is Y-up in meters). Draco and meshopt are not supported.
- **glTF PBR materials (`ReadOptions.ReadMaterials` / `WriteOptions.bWriteMaterials`):** opt-in (`GLTFReader.ReadMaterials`, `GLTFWriter.WriteMaterials`). Preserves `PbrMaterial` factors, external URIs, and embedded `bufferView` / `data:` URI images as raw `PbrImageData` bytes (no pixel decoding; `data:` URI images are returned in `*Image`, not `*TextureUri`). Repeated `bufferView` ranges share one `byte[]` and total copied image bytes are bounded by total buffer bytes (warn and skip beyond). `texCoord` != 0 and `KHR_texture_transform` warn and are ignored; samplers are skipped; damaged or missing images warn and keep the mesh.

  `GLTFWriter` deduplicates shared images by reference then content, refuses invalid `PbrImageData` (empty bytes, or `MimeType` containing `,`, `;`, or whitespace; core glTF allows only `image/png` and `image/jpeg`), refuses slots setting both `*TextureUri` and `*Image`, and returns `IOCode.WriterError` for textured materials without `TEXCOORD_0` (including `WriteOptions.Defaults`, where `bPerVertexUVs` is off). Non-`PbrMaterial` entries are skipped with an `IOCode.Ok` message.

### 3MF

- **3MF (`ThreeMFReader` / `ThreeMFWriter`):** `ThreeMFReader.ConvertToMillimeters` is `true` by default. A mirroring item or component transform turns the triangles, so the volume keeps its sign. A model part that does not match its checksum in the zip file is `FileParsingError`. `ThreeMFWriter` writes coordinates unscaled in its configured `Unit` (millimeter by default). The package is byte-reproducible: every zip entry carries the fixed time 1980-01-01 00:00:00 instead of the time of the write, so two writes of the same meshes with the same options give the same bytes on one runtime and operating system.
- **3MF per-part transforms (`ThreeMFTransform`):** **Experimental:** the struct and overload may change. Pass per-mesh build-item transforms (`ThreeMFTransform.FromTranslation`, `FromFrame`, `FromRotationTranslation`, or general 3x3 + translation) via `ThreeMFWriter.ItemTransforms` or `ThreeMFWriter.Write(stream, meshes, itemTransforms, options)`. Identity transforms omit the XML attribute, keeping untransformed output byte-identical.
- **3MF manufacturing extensions (`ThreeMFExtensions`, `BeamLattice3`):** `ThreeMFReader` reads `basematerials`, `m:colorgroup`, `t:trianglesets` (`t:ref` and `t:refrange`), and `b:beamlattice` into `Extensions`. Limits keep `MaxElements = 50000000`; `MaxVertices`, `MaxTriangles`, `MaxBeams`, `MaxDecompressedBytes`, and `MaxEntries` default to `0` (off), and `Cancel` cancels cleanly. Damaged extra data warns and drops only that item while keeping triangles (`IOCode.Ok`). `ApplyTriangleSetsToGroups`, `TransferColorsToVertices`, and `TessellateBeamLattices` default to `false`; untessellated beam-lattice nodes stay in `Extensions` and do not enter the mesh.
- **3MF extension writing & `BeamLattice3`:** pass `ThreeMFWriteExtensions` via `ThreeMFWriter.Extensions` or the 5-argument `Write` overload (null keeps core-only bytes unchanged), or call `WriteBeamLattice` (when `MinLength <= 0`, a strictly positive `minlength` below the shortest beam is written).
- **3MF triangle sets and beam meshes:** `t:trianglesets` emits sorted, deduplicated `<t:ref>` elements by default for `lib3mf 2.5.0` strict compatibility; set `WriteTriangleSetRanges = true` for `<t:refrange>`. `BeamLattice3.ToDMesh3` clamps `radialSegments` to `[3, 128]` and emits closed per-beam meshes; joined beams cross at nodes/joints, so run `SolidBooleanPipeline` before treating a lattice as one solid. See [ThreeMFExtensionsExample.cs](../examples/ThreeMFExtensionsExample.cs).

---

## Bounded I/O & Diagnostics (`BoundedMeshIO`)

- **Direct reader limits (`ReadOptions.Limits`):** Pass a `MeshReadLimits` instance (`MaxFileBytes`, `MaxDecompressedBytes`, `MaxEntries`, `MaxVertices`, `MaxTriangles`, `MaxElements`, `Cancel`; values `<= 0` mean unlimited) on `ReadOptions.Limits` to `StandardMeshReader` or any individual reader. Leaving `Limits` `null` (the default) adds no checks or overhead. Limit errors return `IOCode.FileParsingError` naming the violated limit and set `LimitExceeded = true`; cancellation sets `Cancelled = true`. For `.g3mesh` files, `MaxVertices` and `MaxTriangles` count stored buffer slots (including gaps left by deleted vertices or triangles) to bound allocation before restoring the mesh.

  `PolyMeshIO` (`ReadOBJ`, `ReadPLY`, `ReadFile`) and `MaterialComplexIO` (`ReadPLY`, `ReadFile`) honour `ReadOptions.Limits` caps and cancellation, returning `IOCode.FileParsingError` (`LimitExceeded = true`) on limit violations and `IOCode.GenericReaderError` (`Cancelled = true`) when cancelled. In `PolyMeshIO`, `MaxTriangles` and `MaxElements` count polygon faces (not triangles or corners); face corners are bounded only by `MaxFileBytes`, which the `TextReader`/`BinaryReader` overloads (`ReadOBJ`, `ReadPLY`) do not apply.
- **Unified `ThreeMFReader` fields:** `ThreeMFReader` keeps `MaxElements` (default 50,000,000) and adds `MaxVertices`, `MaxTriangles`, `MaxBeams`, `MaxDecompressedBytes`, `MaxEntries` (all default `0`, unlimited) and `Cancel` (`CancellationToken.None`). When `ReadOptions.Limits` is also set, the stricter positive cap wins and both cancellation tokens are checked. `MaxDecompressedBytes` covers `_rels/.rels`, `*.rels` (capped at 4 MiB when active), and `*.model`. 3MF vertex, triangle, and element limits also count objects stored in the file that no build item references.
- **Thin wrapper & leave-open streams (`BoundedMeshIO`):** `BoundedMeshIO` supports `.obj`, `.stl`, `.off`, `.ply`, `.g3mesh`, `.3mf`, `.glb`, `.gltf`, and `.xyz`. `ReadMeshesWithDiagnostics`, `ReadMergedMeshWithDiagnostics`, and `WriteMeshToStream` delegate to `StandardMeshReader` / `StandardMeshWriter` without closing or disposing caller streams (`CanRead`/`CanWrite`/`CanSeek` remain unchanged).
- **Single-stream writes:** `WriteMeshToStream` accepts only single-stream output; options requiring secondary files on disk (such as `WriteOptions.bWriteMaterials = true`) are refused with `IOCode.WriterError`.
- **Strict caps & external files:** `BoundedIOOptions` defaults are `MaxFileBytes = 256 MiB`, `MaxDecompressedBytes = 256 MiB`, `MaxEntries = 10,000`, `MaxVertices = 50M`, and `MaxTriangles = 100M` (0 allows zero). Seekable re-reads cap at `max(4 * MaxFileBytes, MaxFileBytes + 65536)`. Path-mode glTF `.bin` and OBJ `mtllib` references are confined to the input directory (rooted paths and `../` are never opened; glTF returns `IOCode.FileAccessError`, while OBJ emits a warning and keeps the mesh, matching unlimited reads), read incrementally, and charged on every occurrence. Symbolic links inside that directory are not resolved.

  When `BoundedIOOptions.ReadOptions.Limits` is also set, the stricter limit applies everywhere (stream, early size check, and builder) for file bytes, decompressed bytes, entries, vertices, triangles, and elements, and both cancellation tokens are checked. Zero keeps its existing meaning on each type (`0` on `BoundedIOOptions` allows zero; `<= 0` on `ReadOptions.Limits` means unlimited).
- **Structured diagnostics:** `MeshReadDiagnostics` exposes `Result`, `Meshes`, `Warnings` (capped at `BoundedMeshIO.MaxWarnings` = 1000), `Cancelled`, `LimitExceeded`, `BytesRead`, and `Error` without throwing on corrupt or truncated inputs.
- **Example:** [BoundedMeshIOExample.cs](../examples/BoundedMeshIOExample.cs)

---

## Specialized Geometry Formats

| Domain | Classes | Formats | Notes |
|---|---|---|---|
| Quad / polygon meshes | `g3.PolyMeshIO` | `.obj`, `.ply` (ASCII & binary) | Preserves whole quads and n-gons (`DPolyMesh`); used by `QuadRemesher` |
| Several materials with shared walls (experimental) | `g3.MaterialComplexIO` | `.ply` (ASCII & binary) | Each wall once, with the material on both sides ([below](#several-materials-in-one-file-materialcomplexio)); result of `ExactMeshPartition` |
| Tetrahedral meshes | `gs.TetMeshWriter`, `gs.TetMeshReader` | `.mesh` (Medit), `.msh` (Gmsh 4.1 / 2.2; the reader also takes 4.2), `.vtk` (legacy ASCII) | Read & write ASCII with boundary patch markers & region refs; reader uses status results and bounded allocations |
| Height grids (DGM / DTM) | `g3.HeightGridReader`, `g3.GeoTiffReader`, `g3.HeightGridWriter`, `g3.GeoTiffWriter` | `.xyz` (regular lattice), `.asc` (ESRI ASCII Grid), `.tif` / `.tiff` (single-band float32/float64 GeoTIFF: read uncompressed/LZW/Deflate with Predictor 1 or 3 and optional `CellWindow`, write uncompressed/Deflate; stripped or tiled) | Status-based error reporting, no-data gaps; feeds `TerrainGridTin`; reader bounds decoded chunks (`MaxNodes`, expansion ratio, 64 MiB/chunk) |
| Laser scans (experimental) | `g3.LasReader`, `g3.LasWriter`, `g3.LasPointCloud`, `g3.ILazDecompressor` | `.las` (read 1.0–1.5; write 1.2 & 1.4) | Status-based, double coords, GPS/RGB/NIR/flags, WKT CRS, deterministic output; [LasReaderExample.cs](../examples/LasReaderExample.cs), [LasWriterExample.cs](../examples/LasWriterExample.cs) |
| 2D vector export | `g3.SVGWriter` | `.svg` | Exports 2D curves, polygons, and polylines (ellipses and splines as sampled lines) |
| Triangle 2D meshes (CLI) | `g3cli mesh2d` | `.poly`, `.node`, `.ele` | Exchange format for 2D constrained/quality meshing ([g3cli README](../../tools/g3cli/README.md)) |

### Several materials in one file (`MaterialComplexIO`)

`MaterialComplex` is one mesh of the walls between materials that fill space side by side, such as the result of [`ExactMeshPartition`](booleans-more.md#exact-multi-material-partition-exactmeshpartition).
Neighbours share each wall once, with the same corners. `MaterialComplexIO` stores it as a PLY mesh of triangles with three integers per face:

| Face property | Meaning |
|---|---|
| `material_back`, `material_front` | The materials behind and in front of the triangle: its normal points from back to front. 0 is the outside. The writer puts the larger number behind |
| `face_group` | The triangle group (optional) |

- **Reading** gives the same mesh back bit for bit, or a status that is not `Ok` and says which face is wrong: more than three corners, a negative or fractional material, or the same material on both sides. The two material properties can have any number type and order. A PLY file without one of them fails with `FormatNotSupportedError`. Normals and colors of the vertices are not stored.
- **Not checked:** whether the walls close each material. `ExtractMaterial(id).IsClosed()` says so.
- **Other programs** read the file as a plain triangle mesh, and those that keep face properties also show the materials. As a mesh it is not manifold: where three materials meet, an edge has three triangles. `StandardMeshReader` opens such edges, so use `MaterialComplexIO` for it.
- **Example:** `SaveAndLoad` in [ExactMeshPartitionExample.cs](../examples/ExactMeshPartitionExample.cs)

### Tetrahedral meshes

`TetMeshReader` reads 4-node tetrahedra and 3-node triangles and leaves out points and lines. A file with another surface or
volume element (quadrilateral, prism, pyramid, hexahedron, second-order element) fails with `UnsupportedFormat`, because the mesh
would have a hole without it. A section that it does not know in a Medit or VTK file fails with `BadHeader`; unknown Gmsh sections
are skipped, as the Gmsh manual describes. An element in several Gmsh physical groups gets the first of their tags.
VTK region tags are read from an integer array named `ref`, `CellEntityIds`, `gmsh:physical` or `medit:ref`; without one they are 0.

Vertex, triangle, tetrahedron, and skipped-section limits (`TetMeshReadOptions`) are counted cumulatively across repeated sections in Medit and Gmsh (2.2, 4.1, and 4.2) files; repeated sections within the limits read as usual.

### Height grids

A height grid that reads `Ok` can still carry a note in `HeightGridReadResult.Message`: no node has a height, or a GeoTIFF
holds a GDAL scale / offset or further pages that are not used. For large GeoTIFFs (such as 10,000 × 10,000 1 m tiles), set
`HeightGridReadOptions.CellWindow` to decode only the strips or tiles that touch the requested window; `MaxNodes` then applies
to the window rather than the whole file, and floating-point `Predictor = 3` (Adobe TIFF Technical Note 3) is decoded directly.

Heights need a decimal point. In an XYZ file commas or semicolons may separate the columns (`1,2,3`, `1, 2, 3`, `1;2;3`), but a line
whose comma may be a decimal comma (`1;2;3,5`, `1 2 3,5`; not `1.5,2.5;3` and `1,2,3;4`) or that has an empty field (`1;2;;4`) fails with `BadLine`. The cells must be
square within `GridTolerance` (0.001 cells) up to the far end of the grid, in XYZ files and in GeoTIFFs; else the status is `NonSquareCells`.

### LAS and LAZ point clouds

`LasReader` is not registered in `StandardMeshReader` because a mesh drops per-point classification and return metadata.
`LasPointCloud.Points` (`Vector3d[]`) passes directly to `ClothSimulationFilter`; pass `LasReadOptions.Classes` to keep
only selected ASPRS classes (such as `{ 2 }` for ground) and `MaxPoints` (default 50,000,000; hard cap 80,000,000; WKT
EVLR cap 1 MiB) to bound memory before allocation. `LasPointCloud` also exposes optional `GpsTime` (`double[]`, +8 B/pt)
and `Nir` (`ushort[]`, +2 B/pt) arrays alongside `Rgb`, increasing peak memory by up to +10 B/pt on formats that carry them.

`LasWriter` writes uncompressed, deterministic ASPRS LAS 1.2 (formats 0–3) and LAS 1.4 R15 (formats 0–3, 6–8) files or
streams (leaving caller streams open). The kind of GPS time (`GpsTimeIsAdjustedStandard`) is kept, and Global Encoding
bit 4 (WKT) is always set for formats 6–8 even when no CRS is written. By default (`PointDataRecordFormat == null`), the
point format is the smallest that holds the cloud (`6–8` on LAS 1.4, `0–3` on LAS 1.2); a chosen format that cannot hold
`GpsTime`, `Rgb`, or `Nir` leaves them out and names them in `LasWriteResult.Omitted`. When `ScaleFactor` and `Offset`
are both omitted, a cloud read by `LasReader` keeps its file `Scale` and `Offset` whenever they reproduce every point
exactly within the safe `int32` range; otherwise `LasWriter` centers offsets in `double` and picks a power-of-two scale
per axis guaranteeing `int32` safety (even at UTM `1e8` coordinates).

`LasReader` does not keep scan angle, point source ID, user data, scan direction, edge-of-flight-line flag, scanner
channel, extra bytes, waveforms, GeoTIFF CRS keys, or WKT records under the `liblas` user ID, so reading a file and
writing it back loses them.

Validation rejects non-finite inputs, incompatible version/format pairs, invalid `CreationDayOfYear` (`1..366`),
out-of-range attributes or undefined flag bits, and explicit scale/offset overflows with 0 bytes written. If writing fails
mid-stream (`Cancelled`, `IOError`, or concurrent-mutation overflow), partial bytes may remain (`BytesWritten` reports how
many bytes were emitted). `WktCoordinateSystem` (falling back to `LasPointCloud.CrsWkt`; pass `""` to omit) writes a
`LASF_Projection` record ID `2112` EVLR on LAS 1.4 (setting Global Encoding bit 4) or VLR on LAS 1.2 (max 65,535 bytes).

LAZ files (high bit set on the point format byte or a `laszip encoded` VLR/EVLR with record ID 22204) return
`LasStatus.Compressed` unless `LasReadOptions.LazDecompressor` is supplied; on seekable streams, `LasReader` rewinds to
`initialPos` and delegates to `ILazDecompressor.Decompress` with `options` (including `MaxPoints` and `Cancel`). Built-in
LAZ decompression (see [LAZ_DECOMPRESSION.md](../internal/design/LAZ_DECOMPRESSION.md)), waveform payloads, GeoTIFF CRS key
parsing, and reprojection are out of scope.

When bytes remain after the declared point data that neither EVLRs (1.4+) nor internal waveform packet data (1.3+)
explain, and they hold at least one point record, `LasReadResult.UnexplainedBytes` and `LasReadResult.Message` report
them (`Ok` stays true for non-zero point counts; a declared count of `0` with one or more unexplained records fails with
`LasStatus.BadHeader`).

### Further Reading

- [Getting Started](getting-started.md) — `DMesh3` basics and project setup.
- [Terrain & Point Clouds](terrain-and-pointclouds.md) — `HeightGrid`, `TerrainGridTin`, and point cloud reconstruction.
- [2D & Tetrahedral Meshing](meshing-2d-and-tet.md) — `TetMeshWriter`, `TetMeshMarkers`, and `QualityMesh2`.
