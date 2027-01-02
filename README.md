# geometry3Sharp

A C# library for working with triangle meshes and 2D/3D geometry: read and write mesh files, repair broken models,
combine solids (union, difference, intersection), remesh, simplify, measure and query. It has no third-party runtime
dependencies, runs on .NET 10 and on anything that supports `netstandard2.0` (including Unity), and is licensed under
the permissive Boost license.

It is a fork of [gradientspace/geometry3Sharp](https://github.com/gradientspace/geometry3Sharp) `1.0.324` and keeps
that version's public API. What it adds, above all: booleans and predicates computed exactly, deterministic
algorithms, repair that reports whether its result is clean, and a command line tool.
[All changes against 1.0.324](docs/UPSTREAM_CHANGES.md).

> **Try it without installing:** [browser demos](https://harmengrossedeters.github.io/geometry3Sharp/) ([source](demos/G3Demos/README.md))

---

## What you can do with it

| You want to | Main classes | Guide |
|---|---|---|
| Read or write OBJ, STL, PLY, 3MF, glTF and more | `StandardMeshReader`, `StandardMeshWriter` | [File formats](docs/guides/file-formats.md) |
| Repair a model with holes, self-intersections or bad triangles | `MeshRobustRepair`, `MeshAutoRepair` | [Repair and wrapping](docs/guides/repair-and-wrapping.md) |
| Unite, subtract or intersect solids | `ExactMeshBoolean`, `SolidBooleanPipeline` | [Booleans](docs/guides/booleans-and-imprint.md) |
| Remesh, simplify or deform a mesh | `GuardedRemesh`, `Remesher`, `Reducer`, `ArapMeshDeformer` | [Remeshing and deformation](docs/guides/remeshing-and-deformation.md) |
| Triangulate 2D shapes or build tetrahedral meshes | `QualityMesh2`, `MeshTetrahedralization` | [2D and tet meshing](docs/guides/meshing-2d-and-tet.md) |
| Offset a surface, extract iso-surfaces, build lattices | `MeshOffset`, `MarchingCubes`, `TpmsLattice` | [Contouring and offsets](docs/guides/contouring-and-offsets.md) |
| Find nearest points, ray hits, inside or outside, collisions | `DMeshAABBTree3`, `ContinuousCollision` | [Analysis and queries](docs/guides/analysis-and-queries.md) |
| Measure distances on a surface or make UV maps | `PolyhedralGeodesicDistance`, `UVAtlasGenerator` | [Geodesics and UV](docs/guides/geodesics-and-uv.md) |
| Work with terrain or point clouds | `TerrainGridTin`, `TerrainSlopeDesign`, `PointCloudSurface` | [Terrain and point clouds](docs/guides/terrain-and-pointclouds.md) |

A task-by-task list of operations, with examples that the tests compile, is in the [operations index](docs/OPERATIONS.md).
From the command line or from an AI agent, use [`g3cli`](tools/g3cli/README.md). For 2D polygon booleans and offsets
there is an [optional Clipper2 add-on](addons/geometry3Sharp.Clipper2/README.md).

Not every part is equally mature: see [what is supported](#what-is-supported) before you rely on one.

---

## Getting started

There is no NuGet package of this fork yet (the `geometry3Sharp` package on nuget.org is the original 1.0.324), so
reference the project. You need the .NET 10 SDK or newer (.NET 11 applications use the `net10.0` build).

```bash
git clone https://github.com/HarmenGrosseDeters/geometry3Sharp.git
dotnet new console -o MyApp
dotnet add MyApp reference geometry3Sharp/geometry3Sharp_netstandard.csproj
```

Use `geometry3Sharp_netstandard.csproj`; the older `geometry3Sharp.csproj` is out of date. The core types, such as
`DMesh3`, are in namespace `g3`; many operations are in `gs`.

### A first program

Put this into `MyApp/Program.cs` and run `dotnet run --project MyApp`. It builds two overlapping spheres, checks one,
unites them into a mesh of about 2000 triangles, asks two questions about it and writes `result.ply`:

```csharp
using System;
using g3;
using gs;

// Two solids to work with: spheres of radius 1, their centres 1 apart
DMesh3 Sphere(double x)
{
    DMesh3 mesh = new Sphere3Generator_NormalizedCube { EdgeVertices = 30 }.Generate().MakeDMesh();
    MeshTransforms.Translate(mesh, new Vector3d(x, 0, 0));
    return mesh;
}
DMesh3 a = Sphere(0), b = Sphere(1);
// From files instead: StandardMeshReader.ReadMeshes("a.glb") gives one mesh per object, ReadMergedMesh all of them
// as one mesh (both null if the file cannot be read)

// 1. Check: an empty string means closed, manifold, no self-intersections, no degenerate triangles
Console.WriteLine($"problem: '{MeshRobustRepair.NotCleanReason(a)}'");

// 2. Unite, and simplify the result to 2000 triangles. A defective input is repaired on a copy or refused, and Error says why
var pipeline = new SolidBooleanPipeline(a, b, ExactMeshBoolean.Operations.Union) { TargetTriangleCount = 2000 };
if (!pipeline.Compute()) {
    Console.WriteLine($"refused: {pipeline.Status}: {pipeline.Error}");
    return;
}
DMesh3 union = pipeline.Result;

// 3. Queries: is a point inside, and how far is another one from the surface?
var tree = new DMeshAABBTree3(union, autoBuild: true);
bool inside = tree.IsInside(Vector3d.Zero);
var point = new Vector3d(3, 0, 0);
int nearest = tree.FindNearestTriangle(point);
double distance = Math.Sqrt(MeshQueries.TriangleDistance(union, nearest, point).DistanceSquared);

Console.WriteLine($"{union.TriangleCount} triangles, origin inside: {inside}, distance: {distance:F3}");
StandardMeshWriter.WriteMesh("result.ply", union, WriteOptions.Defaults);
```

It prints:

```text
problem: ''
2000 triangles, origin inside: True, distance: 0.999
```

Operations report failure through their return value and status fields, so check them before you use a result.
`SolidBooleanPipeline` also takes defective solids: open, inconsistently oriented or inside-out ones. By default it repairs a copy and runs again
(`RepairOnRefusal`), and it refuses what it cannot confirm. It closes a missing piece with new surface, up to about one side of a box, without
knowing the true shape; `Report.ClosedOpeningNotConfirmed` says so.

**A broken file? Start with `MeshRobustRepair`.** On 100 broken Thingi10K models, picked towards hard defects, it got 94 right and refused 3.
`MeshAutoRepair`, which keeps the input triangles where it can, got 27 right with its default settings.

Closed input that crosses itself is united. If you repair with
`MeshRobustRepair` yourself, check the shape: it can lose thin walls. More on
the conventions: [getting started](docs/guides/getting-started.md). Longer walk-throughs: [tutorials](docs/guides/tutorials/README.md).

---

## What is supported

Three groups. **Supported:** a wrong result is fixed first, and the API stays compatible. **Usable:** works, with the named limit. **Experimental:** may change or go in any version (classes of upstream `1.0.324` keep their API). "Supported" is a promise about defects, not a claim that nothing fails.

"Clean" means closed, manifold, no self-intersection, no degenerate triangle. Rates are measured on [Thingi10K](https://ten-thousand-models.appspot.com/) print files, Objaverse web models or scanned objects, from November 2026 to January 2027, on different commits. The web models of the boolean and repair rows are drawn at random from all of Objaverse's metadata, with permissive licences only.

A separate program, not the library, decides whether a shape is "right". For booleans: the result is clean and at most 1 % of the solid is wrong at random sample points. For repair: the result is clean and what can be seen from outside is kept to 1 % of the model's diagonal. "Cannot be judged": the files are too open to say what the solid is.

### Supported

| Module | Measured | Limit |
|---|---|---|
| Reading and writing files (OBJ, STL, OFF, PLY, 3MF, glTF/GLB) | 467 print files read without lost area; 366 web `glb` and 6 `3mf` files match a second reader triangle for triangle | Reading drops a repeated triangle; STL also loses triangles whose corners weld together. glTF is not axis- or unit-converted |
| `ExactMeshBoolean` | 3,300 of 3,300 operations on clean Thingi10K pairs clean or consistently empty | Input must be closed and outward: an inside-out input is refused where the result would lack that solid. Exact contact and nearly coplanar sheets can end not clean (reported as such) |
| `SolidBooleanPipeline` with its defaults | Web models, 2,100 operations on 700 new pairs: 576 right, none known to be wrong, 1,497 refused, 24 with an answer that cannot be judged, 3 without an answer in 120 s | Refuses 7 of 10 operations on web models. Print files (238 of 240 pairs) and scans (60 of 60) were measured before the pipeline repaired inputs itself, with `MeshRobustRepair` where it refused |
| `MeshRobustRepair` | Right shape on 197 of 200 new print files and 146 of 300 new web files. Web files closed or with holes up to 0.1 % of the surface: 104 of 118; with a hole above 1 %: 14 of 90; with neighbouring triangles that face opposite ways: 17 of 72 | 17 of the 300 web results are wrong without a mark. Can lose thin walls. Some files take more than 20 s |
| `MeshAlphaWrap` | 200 of 200 wraps (100 print files up to 50,000 triangles, two settings) clean, around the input, within offset + alpha. Defaults: median 0.5 s, longest 4.1 s | Gaps narrower than the ball can leak. Open files can lose solid (3 of 100). Results can be hollow where 1/20 of the diagonal gave a solid (8 of 100 by a tenth or more). A made triangle soup reached 1.7 times offset + alpha (alpha 1/40). Size and time depend on tiny changes of the input |
| 2D triangulation and polygons | 0 defects in 20,796 calls on 350 models | When a hull-domain `QualityMesh2` run hits `PointLimit`, it retries once after peeling exterior hull strips (`L/h >= 2,000`, never crossing segments or losing points) and reports `PeeledHullTriangleCount`/`PeeledHullArea` (1 of 200 real slices stays `PointLimit`: an interior thin double wall). Closed outlines are still better passed as `Mesh2Ring` |
| Winding numbers | No sign mismatch between fast and exact on 300 clean models | On self-intersecting models at most 0.02 % of points differ away from the surface; within 1e-5 of the diagonal 0.49 % (clearly wrong in 8 of 300 models) |

Sources:

- booleans on web models [#1786](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/1786#issuecomment-8142838376) (28 December), on print files and scans [#1786](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/1786#issuecomment-7947384768) (22 December)
- reading [#1786](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/1786#issuecomment-7934546162) and [#3326](https://github.com/HarmenGrosseDeters/geometry3Sharp/pull/3326)
- exact boolean [BooleanComparison](benchmarks/BooleanComparison/README.md) (November)
- repair [#4098](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/4098#issuecomment-8122300761) (27 December)
- alpha wrap [#3494](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/3494#issuecomment-8275056333) (1 January), its triangle soup [#3494](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/3494#issuecomment-8275244136)
- 2D [#2743](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/2743), `QualityMesh2` point limit [#4516](https://github.com/HarmenGrosseDeters/geometry3Sharp/pull/4516)
- winding numbers [WindingAgreementThingi](benchmarks/WindingAgreementThingi/README.md#results)

Exact boolean speed: about 2.6 to 4.1 times the time of Manifold on Thingi10K pairs, depending on the runner CPU (less above 100k triangles); see [the algorithm document](docs/algorithms/BOOLEAN_ALGORITHM.md#12-theoretical-floor-and-current-gap).

### Usable with stated limits

Measured on small random samples, from Thingi10K unless named:

- sweep along a line: 120 of 120 sweeps of 20 models clean, at most 14.5 s ([#3085](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/3085));
- Minkowski sum with a cube or icosahedron: 40 of 40 sums of 20 models of at most 15,000 triangles clean, at most 9.8 s
  (larger sums can take 30 s and more); one operand must be convex ([#3077](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/3077));
- collision of moving meshes: no missed hit in 396 judged sweeps of 99 pairs; the default mode reports 11 very close
  passes as contact, `ExactCertification` none ([CollisionThingi](benchmarks/CollisionThingi/README.md));
- tetrahedra of closed inputs, `MeshTetrahedralization` with its defaults: right on 169 of 176 print files, 5 refused; it can take minutes
  ([#4466](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/4466#issuecomment-8172038152));
- the part of it without a wrap, `MeshEnvelopeTetrahedralization`, alone: right on 206 of 212 print files, 94 of 100 CAD
  parts of one library and 159 of 204 web models. The others are nearly all refused, most of them inputs whose faces cross; it can take
  minutes ([Measured](docs/algorithms/ENVELOPE_TET_MESHING.md#measured));
- terrain tiles, `TerrainTilePyramid` with its defaults: error bound held and no crack on 100 of 100 elevation windows of
  512 × 512 nodes without missing data ([#4834](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/4834)); after 40 local
  edits on 10 windows `UpdateRegion` gave the tiles of a full rebuild bit for bit (#4834);
- building pads, `TerrainBuildingPad`: 150 pads on 50 windows right (rectangular outlines, balanced level, default slopes; #4834);
- `LoopSubdivision` and `CatmullClarkSubdivision`, two levels on triangle meshes, without creases or limit projection: 79 of 100 print files right, 21 refused with a
  reason (neighbouring triangles facing opposite ways, or a bowtie vertex; #4834);
- `MeshLayoutOptimizer`: 84 of 100 print files right, 16 refused with a reason (neighbouring triangles
  facing opposite ways; the reader loads such meshes; #4834).

Hole filling, `MeshOffset` (slow at small distances), `Remesher` (use `GuardedRemesh`: `Remesher` does not check its result), `Reducer` (checks for crossings only), deformation (a motion can cross the mesh over itself), tetrahedral meshing of open inputs (volume can drift on thin parts), TPMS lattices (some domains refused), geodesics (heat method is approximate), UV atlas, plane cut, terrain, convex decomposition (slow on some models), sweep along a line, Minkowski sum.

### Experimental

`MeshMiteredOffset`, `QuadRemesher` (can report success on a folded result), hex meshing, point cloud to surface, sweep of a tool that turns (slow on tools with many triangles), `MeshSkinWeights` (can put vertices on a wrong limb), `MeshSlicer`, `MeshSheetExtension` (refuses most trimmed real sheets, and an accepted extension can miss a curved surface), `OverhangAnalysis`, `Nesting2d`, glTF PBR materials (`PbrMaterial`), `MeshTangents`, `MeshAttributeBaker`, the Godot adapter, and every other new class without a rate on real data.

The classes whose results are not reliable yet (and did not exist in upstream 1.0.324) carry `[Experimental("G3EXPxxx")]`; a compiler that knows the attribute (.NET 8 SDK or newer) reports an error, whatever the project targets, until you acknowledge the ID. Diagnostic IDs are grouped by area:

- `G3EXP001` — point clouds (`PointCloudSurface`, `PointCloudNormals`)
- `G3EXP002` — hex meshing (`VolumetricMeshUntangler`, `VolumetricUntangleResult`, `VolumetricUntangleStatus`, `HexMeshQuality`, `HexQualityStatistics`)
- `G3EXP003` — skin weights (`MeshSkinWeights`)
- `G3EXP004` — quad remeshing (`QuadRemesher`, `QuadRemeshStatus`, `QuadResultCheckMode`, `SizeAdaptationMode`, `PureQuadStatus`, `PositionField`, `PositionFieldStatus`, `IntegrableFrames`, `IntegrableFramesStatus`)
- `G3EXP005` — mitered offset (`MeshMiteredOffset`, including its nested `OffsetModes` and `OffsetStatus`)
- `G3EXP006` — terrain tile exports (`TerrainTileNormals`, `TerrainTile3DTilesWriter`, `TerrainTile3DTilesResult`, `GodotTerrainTileInterop`)
- `G3EXP007` — PBR texture baking (`TextureWrapMode`, `BakeTexture`, `BakeMaterial`)

To opt into an experimental area at a call site, wrap it in `#pragma warning disable G3EXPxxx` / `#pragma warning restore G3EXPxxx`, or add the ID to `<NoWarn>` in your project file (for example `<NoWarn>$(NoWarn);G3EXP004</NoWarn>`). Other classes labelled experimental in `docs/OPERATIONS.md` are marked in documentation only (no compile error), and upstream 1.0.324 classes are never marked `[Experimental]`.

---

## Mesh & Geometry File Formats

`StandardMeshReader` and `StandardMeshWriter` select the format by file extension:

| Format | Read | Write | Notes |
|---|---|---|---|
| `.obj` | yes | yes | Materials (`.mtl`), face groups, UVs, vertex colors extension |
| `.stl` | yes | yes | ASCII and binary (`WriteOptions.bWriteBinary`) |
| `.off` | yes | yes | Triangulates polygons |
| `.g3mesh` | yes | yes | Packed binary `DMesh3` (`gSerialization`) |
| `.xyz` | yes | yes | ASCII point cloud (`x y z` or `x y z nx ny nz`, vertices only) |
| `.ply` | yes | yes | ASCII & binary (LE/BE read, LE write); normals, colors, UVs, point sets; double positions by default |
| `.3mf` | yes | yes | Core spec; build items, components, transforms; converts to mm by default (`ThreeMFReader.ConvertToMillimeters`) |
| `.glb` / `.gltf` | yes | yes | glTF 2.0; node transforms applied; `GLTFWriter` centers positions to preserve precision at large (e.g. UTM) coordinates |

Additional specialized I/O classes include `PolyMeshIO` (quad/polygon OBJ & PLY), `TetMeshWriter` (Medit `.mesh`, Gmsh `.msh`, VTK `.vtk`), `HeightGridReader`/`HeightGridWriter` (XYZ & ESRI ASCII Grid DGM), and `SVGWriter` (2D geometry).

---

## Unity Interop

`geometry3Sharp` builds for `netstandard2.0` and supports transparent conversion with Unity vector/math types (`Vector2`, `Vector3`, `Quaternion`, `Ray`, `Color`, `Bounds`) by defining **`G3_USING_UNITY`** in Unity's Scripting Define Symbols. See [docs/guides/upstream-history-and-tutorials.md#unity-interop-g3_using_unity](docs/guides/upstream-history-and-tutorials.md#unity-interop-g3_using_unity) for details and code examples.

---

## Build and test

```bash
dotnet test tests/geometry3Sharp.Tests                      # library tests on net10.0 (long)
dotnet test tests/geometry3Sharp.Tests -f net48             # Windows: tests against the netstandard2.0 build
dotnet test tests/g3cli.Tests                               # CLI and MCP server tests
dotnet test tests/geometry3Sharp.Clipper2.Tests             # Clipper2 add-on tests
dotnet pack geometry3Sharp_netstandard.csproj -c Release -o artifacts   # includes the API check against 1.0.324
```

Local SDK setup and test tiers: [docs/internal/QA.md](docs/internal/QA.md#5-local-setup). .NET 11 applications use the `net10.0` build.

---

## More documentation

- [Documentation hub](docs/README.md), by reader: users, command line, contributors.
- [Roadmap](docs/internal/ROADMAP.md) and [open topics](docs/internal/OPEN_TOPICS.md): where the project is going.
- [CLAUDE.md](CLAUDE.md) and [AGENTS.md](AGENTS.md): rules for contributors and coding agents.

---

## License & Credits

Licensed under the **Boost Software License 1.0** ([LICENSE](LICENSE)); the vendored `math/CoreMath` and a few ported functions are under the MIT License or similar permissive terms ([THIRD-PARTY-NOTICES.txt](THIRD-PARTY-NOTICES.txt)).

Originally created by Ryan Schmidt ([gradientspace](http://www.gradientspace.com)), incorporating foundational ports from David Eberly's WildMagic5/GTEngine ([Geometric Tools](https://www.geometrictools.com/)) and Christopher Batty & Robert Bridson's [SDFGen](https://github.com/christopherbatty/SDFGen). See [docs/SOURCES.md](docs/SOURCES.md) for all papers and permissive sources used in this fork, and [docs/guides/upstream-history-and-tutorials.md](docs/guides/upstream-history-and-tutorials.md) for original upstream tutorials and history.
