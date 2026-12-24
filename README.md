# geometry3Sharp

Boost-licensed C# library for 2D/3D geometric computing, exact mesh booleans, robust mesh repair, remeshing, meshing, parameterization, geodesics, and spatial queries.

This repository is an actively developed fork of [gradientspace/geometry3Sharp](https://github.com/gradientspace/geometry3Sharp) (`master`, NuGet `1.0.324`). It maintains public API compatibility with upstream `1.0.324` (enforced on `dotnet pack`) while targeting modern .NET (`net10.0` + `netstandard2.0`) and adding exact predicates, deterministic algorithms, tested examples, and a headless CLI/MCP layer.

> **Live demo:** [Browser demos (Blazor WebAssembly)](https://harmengrossedeters.github.io/geometry3Sharp/) — run the operations in your browser, no install ([source](demos/G3Demos/README.md))
>
> **Start here:** [Documentation Hub](docs/README.md) · [Operations Guide & Tested Examples](docs/OPERATIONS.md) · [CLI & MCP (`g3cli`)](tools/g3cli/README.md) · [Changes vs. Upstream 1.0.324](docs/UPSTREAM_CHANGES.md) · [Roadmap](docs/ROADMAP.md)

---

## Quickstart

Reference **`geometry3Sharp_netstandard.csproj`** (targets `net10.0` and `netstandard2.0`; the legacy `geometry3Sharp.csproj` is outdated and kept only for historical reference).

Most core types live in namespace `g3`, while many mesh-processing operations live in `gs`. Include both:

```csharp
using g3;
using gs;

// Read a mesh (OBJ, STL, OFF, PLY, 3MF, glTF/GLB, XYZ, g3mesh), all parts of the file as one
// (ReadMesh returns the first part only)
DMesh3 a = StandardMeshReader.ReadMergedMesh("part_a.glb");
DMesh3 b = StandardMeshReader.ReadMergedMesh("part_b.3mf");

// Exact mesh boolean with SafeRounding (closed, manifold, self-intersection-free except at contacts of the exact solid)
var op = new ExactMeshBoolean(a, b, ExactMeshBoolean.Operations.Difference);
if (op.Compute() && op.RoundingClean)
    StandardMeshWriter.WriteMesh("result.ply", op.Result, WriteOptions.Defaults);
```

See [docs/OPERATIONS.md](docs/OPERATIONS.md) for compiled, test-verified examples covering repair, booleans, remeshing, simplification, UV atlases, geodesics, spatial queries, and terrain tools.

---

## What is supported

Three groups. **Supported:** a wrong result is fixed first, and the API stays compatible. **Usable:** works, with the named limit. **Experimental:** may change or go in any version (classes of upstream `1.0.324` keep their API). "Supported" is a promise about defects, not a claim that nothing fails.

"Clean" means closed, manifold, no self-intersection, no degenerate triangle. Rates are measured on [Thingi10K](https://ten-thousand-models.appspot.com/) print files, Objaverse web models or scanned objects, in November and December 2026, on different commits. Web-model rates come from few of Objaverse's 160 metadata shards (the boolean pairs from one, about 2,500 usable objects), not from the whole collection.

### Supported

| Module | Measured | Limit |
|---|---|---|
| Reading and writing files (OBJ, STL, OFF, PLY, 3MF, glTF/GLB) | 467 print files read without lost area; 366 web `glb` and 6 `3mf` files match a second reader triangle for triangle | Reading drops a repeated triangle; STL also loses triangles whose corners weld together. glTF is not axis- or unit-converted |
| `ExactMeshBoolean` | 3,300 of 3,300 operations on clean Thingi10K pairs clean or consistently empty | Input must be closed and outward: an inside-out input gives a wrong solid with `Success`. Exact contact and nearly coplanar sheets can end not clean (reported as such) |
| `SolidBooleanPipeline`, then `MeshRobustRepair` where it refuses | All operations right on 238 of 240 print-file pairs and 60 of 60 scanned pairs | Web models: 73 of 105 pairs (from 1 of the collection's 160 parts), mostly because repair loses thin walls. On web models the pipeline's defaults alone refuse most defective files |
| `MeshRobustRepair` | 4,449 of 4,476 self-intersecting print files clean, 24 refused | Can lose thin walls on web models without saying so. Some files take more than 20 s |
| `MeshAlphaWrap` | 800 of 800 wraps enclose the input and are clean | Can leak through gaps narrower than the ball. Size and time depend on tiny changes of the input |
| 2D triangulation and polygons | 0 defects in 20,796 calls on 350 models | |
| Winding numbers | No sign mismatch between fast and exact on 300 clean models | On self-intersecting models at most 0.02 % of points differ away from the surface; within 1e-5 of the diagonal 0.49 % (clearly wrong in 8 of 300 models) |

Sources:

- end-to-end boolean [#1786](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/1786#issuecomment-7947384768), pipeline defaults on web models [#1786](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/1786#issuecomment-7933620778)
- reading [#1786](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/1786#issuecomment-7934546162) and [#3326](https://github.com/HarmenGrosseDeters/geometry3Sharp/pull/3326)
- exact boolean [BooleanComparison](benchmarks/BooleanComparison/README.md) (November)
- repair [#2430](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/2430#issuecomment-7789021753)
- alpha wrap [upstream changes](docs/UPSTREAM_CHANGES.md)
- 2D [#2743](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/2743)
- winding numbers [WindingAgreementThingi](benchmarks/WindingAgreementThingi/README.md#results)

### Usable with stated limits

Hole filling, `MeshOffset` (slow at small distances), `Remesher` and `Reducer` (use the guarded modes), deformation (a motion can cross the mesh over itself), tetrahedral meshing (volume can drift on thin parts), TPMS lattices (some domains refused), geodesics (heat method is approximate), UV atlas, plane cut, terrain, convex decomposition (slow on some models), sweep along a line, Minkowski sum.

### Experimental

`MeshMiteredOffset`, `QuadRemesher` (can report success on a folded result), hex meshing, point cloud to surface, rotational sweep, `MeshSkinWeights` (can put vertices on a wrong limb), and every other new class without a rate on real data.

---

## Capabilities Overview

### Exact Geometry, Booleans & Mesh Repair
- **Exact predicates & arithmetic:** `ExactPredicates` (`Orient2d`, `Orient3d`, `InCircle`, `InSphere`) and fixed-width indirect predicates; bit-identical deterministic math (`math/CoreMath`).
- **Exact mesh booleans, partitioning & imprinting:** `ExactMeshBoolean` (union, intersection, difference, n-ary winding predicates, `Resolve`, `SafeRounding`, optional exact rational coordinates), multi-material conformal partitioning (`ExactMeshPartition`), interval-solid booleans (`ToleranceBandBoolean`), lazy chains (`ExactMesh`), soup-to-solid pipeline (`SolidBooleanPipeline`, `MeshSheetExtension`), volumetric CSG gradients (`BooleanVolumeGradient`), and exact surface imprinting (`ExactMeshImprint`).
- **Exact boolean speed:** about 2.6-4.1x Manifold on Thingi10K pairs, depending on the runner CPU (lower above 100k triangles); the per-phase gap to the theoretical floor is in [BOOLEAN_ALGORITHM.md section 12](docs/design/BOOLEAN_ALGORITHM.md#12-theoretical-floor-and-current-gap).
- **Mesh repair & wrapping:** `MeshAutoRepair` + `MeshPostRepairCleanup`, guaranteed-clean `MeshRobustRepair`, `MeshWindingNumberSolidify`, `MeshWindingNumberBoolean`, `MeshAlphaWrap` (Portaneri et al. 2022, built on exact `Delaunay3`, optional `SnapToInput`), and clearance-certified `PassageWrap`.
- **Hole filling & validation:** `MinimalHoleFill`, `SmoothedHoleFill`, `AutoHoleFill`, `PlanarHoleFiller`, `SimpleHoleFiller`, `MeshRepairMetrics`, `MeshRobustRepair.NotCleanReason`.

### Meshing, Remeshing, Contouring & Deformation
- **2D Delaunay & quality meshing:** `DelaunayMesh2`, `ConstrainedDelaunayMesh2` (segments, holes, crossing splits), and `QualityMesh2` (Ruppert/Shewchuk refinement with exact predicates and 2.5D `ToDMesh3()`).
- **3D tetrahedral & quad remeshing:** `MeshTetrahedralization` (with `TetMeshMarkers` and Medit/Gmsh/VTK `TetMeshWriter`), `QuadRemesher` (`CrossField`, `PositionField`, optional `PureQuads`, `DPolyMesh`, `PolyMeshIO`).
- **Isotropic remeshing, simplification & smoothing:** `Remesher` (`ApplySafePreset()`, `MaxDeviation`), `RemesherPro`, `RemeshQualityPass`, `CertifiedRemesher`, `RegionRemesher`, `EdgeLoopRemesher`, QEM `Reducer` (certified `MaxDeviation`, `PreventSelfIntersections`, `PreventFoldOver`), `MeshEnvelope`, `MeshIterativeSmooth`, `LaplacianMeshSmoother`.
- **Mesh deformation:** `ArapMeshDeformer` (as-rigid-as-possible) and `BiharmonicMeshDeformer` (cotangent biharmonic handles), plus `LaplacianMeshDeformer`. `MeshSkinWeights` finds which bones move which vertex, and bends the mesh by them.
- **Contouring, offsets, lofting & lattices:** `MarchingCubes`, `DualContouring` (exact Hermite data, adaptive simplification, self-intersection resolution), `TwoLevelMarchingTetrahedra`, `MeshOffset` (certified offset/inset band), `MeshMiteredOffset` (sharp-feature offset & sheet thickening), `ContourLoft` / `ContourLoftStack`, and `TpmsLattice` (gyroid, Schwarz P/D, Neovius, I-WP, Lidinoid).

### Surface Processing, Geodesics & Parameterization
- **Intrinsic triangulations & geodesics:** `IntrinsicTriangulation` (intrinsic Delaunay flips, signposts, refinement, `IntrinsicCommonSubdivision`), `MeshGeodesicDistance` (heat method), `PolyhedralGeodesicDistance` / `PolyhedralGeodesicPath` (exact polyhedral shortest paths), `VectorHeatMethod` (parallel transport, log map), `MeshGeodesicPath` (FlipOut), and `MeshGeodesicBezier`.
- **UV atlases & parameterization:** `UVAtlasGenerator` (`MeshChartSegmentation`, `MeshDiscCut`, `ConeFlattening`, `UVOverlap`, `UVPacker`), `BoundaryFirstFlattening`, `LSCMParameterization`, `SpectralConformalParameterization`, `ARAPParameterization`, `SLIMParameterization`, `TutteEmbedding`, `FoldoverFreeParameterization`, and `ParameterizationDistortion`.

### Analysis, Spatial Queries, Terrain & Point Clouds
- **Spatial indexes & collision:** `DMeshAABBTree3` (watertight ray hits, exact `IsInside`, scale-free `FastWindingNumber`), `PointAABBTree3`, `MeshBatchQueries`, `LooseQuadtree2d` / `PointQuadtree2d` / `SegmentQuadtree2d` / `TriangleQuadtree2d`, `PointHashGrid2d/3d`, `DSparseGrid3`, `MeshSignedDistanceGrid`, `ContinuousCollision` / `MeshSweepCollision`.
- **Analysis & quality metrics:** `MeshHausdorffDistance`, `MeshDeviation` (signed deviation maps with certified Hausdorff bounds), `MeshWallThickness` (ray, SDF, inscribed ball), `MeshFidelityMetrics` (F-score, normal consistency, edge Chamfer, volume IoU, curvature fidelity), `MeshCurvature`, `TriangleQualityStatistics`, `MeshTopologySummary`, `PrimitiveFit3` (plane, sphere, cylinder, cone via RANSAC + least squares).
- **Terrain & point clouds:** `TerrainSlopeDesign`, `TerrainGridTin` + `HeightGridReader`/`HeightGridWriter` (DGM/DTM), `TerrainCellVolumes`, `TerrainVolumeDifference`, `TerrainDualContouring`, `TerrainSafetyLines`, `ClothSimulationFilter`, `PointCloudNormals`, and `PointCloudSurface`.

### Core Math, Curves, Solvers & Add-ons
- **Foundations:** `DMesh3`, `SimpleMesh`, `DSubmesh3`, `DPolyMesh`, `EdgeLoop`/`EdgeSpan`, `MeshEditor`, `MeshMeasurements`, `MeshTransforms`, vector/matrix/quaternion/frame structs (`Vector2d/3d`, `Frame3d/f`, `AxisAlignedBox2d/3d`, `Box2d/3d`), 2D/3D curves (`Polygon2d`, `GeneralPolygon2d`, `NURBSCurve2`, `PlanarComplex`, `DGraph2/3`), and direct/iterative linear solvers (`SparseCholesky`, `CholeskyDecomposition`, `SparseSymmetricCG`, `SingularValueDecomposition`, `SymmetricEigenSolver`).
- **2D polygon booleans & offsets (optional add-on):** [`addons/geometry3Sharp.Clipper2`](addons/geometry3Sharp.Clipper2/README.md) — robust 2D union/intersection/difference/xor, polyline clipping, offsets, and Minkowski sums on top of vendored [Clipper2](https://github.com/AngusJohnson/Clipper2) (Boost-1.0), keeping the core package dependency-free.
- **Headless CLI & MCP server:** [`tools/g3cli`](tools/g3cli/README.md) — exposes mesh, 2D, terrain, analysis, and conversion workflows as a JSON CLI and MCP server (`g3cli mcp`).

---

## Build, Targets & Tests

- **Project file:** `geometry3Sharp_netstandard.csproj`
- **Target frameworks:** `net10.0` and `netstandard2.0` (compatible with .NET Framework 4.6.1+ / 4.8 and Unity); .NET 11 applications use the `net10.0` build
- **SDK:** .NET 10, or .NET 11 where no .NET 10 SDK is installed
- **Package outputs:** includes XML documentation (`.xml`) and symbol package (`.snupkg`); `dotnet pack` enforces public API compatibility against upstream `1.0.324`.

```bash
dotnet test tests/geometry3Sharp.Tests                      # full test suite on net10.0
dotnet test tests/geometry3Sharp.Tests -f net48             # Windows: tests against netstandard2.0 build
dotnet test tests/g3cli.Tests                               # CLI and MCP server integration tests
dotnet test tests/geometry3Sharp.Clipper2.Tests             # optional Clipper2 add-on tests
dotnet pack geometry3Sharp_netstandard.csproj -c Release -o artifacts
```

GitHub Actions (`.github/workflows/ci.yml`) runs Linux (`net10.0`) and Windows (`net48`) test suites, CLI tests, packaging, and `tests/PackageSmokeTest` on every PR and push to `master`. See [docs/QA.md](docs/QA.md#5-local-setup) for local SDK setup and test tiers.

---

## Mesh & Geometry File Formats

`StandardMeshReader` and `StandardMeshWriter` select the format by file extension:

| Format | Read | Write | Notes |
|---|---|---|---|
| `.obj` | yes | yes | Materials (`.mtl`), face groups, UVs, vertex colors extension |
| `.stl` | yes | yes | ASCII and binary (`WriteOptions.bWriteBinary`) |
| `.off` | yes | yes | Fan-triangulates polygons |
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

## Documentation Map

- **[docs/README.md](docs/README.md)** — central documentation hub by role (users, CLI/MCP, contributors, architecture).
- **[docs/OPERATIONS.md](docs/OPERATIONS.md)** — task-to-class guide, repair/boolean contracts, and compiled examples (`docs/examples/`).
- **[docs/UPSTREAM_CHANGES.md](docs/UPSTREAM_CHANGES.md)** — behavioral changes and bug fixes relative to upstream `1.0.324`.
- **[tools/g3cli/README.md](tools/g3cli/README.md)** — command-line tool and MCP server reference.
- **[addons/geometry3Sharp.Clipper2/README.md](addons/geometry3Sharp.Clipper2/README.md)** — optional 2D polygon booleans/offsets package.
- **[benchmarks/README.md](benchmarks/README.md)** — index of performance and quality benchmarks.
- **[tools/README.md](tools/README.md)** — index of analyzers, fuzzers, verification pilots, and CI tools.
- **[docs/ROADMAP.md](docs/ROADMAP.md)** & **[docs/OPEN_TOPICS.md](docs/OPEN_TOPICS.md)** — direction, milestones, and active open items.
- **[CLAUDE.md](CLAUDE.md)** & **[AGENTS.md](AGENTS.md)** — engineering rules, test requirements, and coding-agent workflow.

---

## License & Credits

Licensed under the **Boost Software License 1.0** ([LICENSE](LICENSE)); the vendored `math/CoreMath` and a few ported functions are under the MIT License or similar permissive terms ([THIRD-PARTY-NOTICES.txt](THIRD-PARTY-NOTICES.txt)).

Originally created by Ryan Schmidt ([gradientspace](http://www.gradientspace.com)), incorporating foundational ports from David Eberly's WildMagic5/GTEngine ([Geometric Tools](https://www.geometrictools.com/)) and Christopher Batty & Robert Bridson's [SDFGen](https://github.com/christopherbatty/SDFGen). See [docs/SOURCES.md](docs/SOURCES.md) for all papers and permissive sources used in this fork, and [docs/guides/upstream-history-and-tutorials.md](docs/guides/upstream-history-and-tutorials.md) for original upstream tutorials and history.
