# Operations Guide & Master Index

For each task: which guide to read, which class to call, and which example shows it.

- **Start here:** [Getting Started](guides/getting-started.md), then the guide for your task.
- **Examples:** every file in [examples/](examples/) is compiled into the test suite, and a test checks the result it documents.
- **Namespaces:** Core types live in `g3`; many mesh-processing classes live in `gs`. Include both: `using g3; using gs;`.
- **Command line:** run operations on files without writing code with [g3cli](../tools/g3cli/README.md).
- **API reference:** the build writes XML documentation next to the assembly.

---

## Topic Guides

| Guide | Topics covered |
|---|---|
| [Which Class to Take](guides/choosing.md) | The class to start with per core operation, and the options most callers set |
| [Getting Started](guides/getting-started.md) | Adding the library to a project, targets, `g3` vs. `gs`, `DMesh3` conventions, `System.Numerics` & Unity interop |
| [File Formats & I/O](guides/file-formats.md) | OBJ, STL, OFF, PLY, 3MF, glTF/GLB, XYZ, g3mesh, UTM precision, `PolyMeshIO`, `MaterialComplexIO`, `TetMeshWriter`, `HeightGridReader`, `GeoTiffReader`, `LasReader`, `LasWriter`, `ILazDecompressor` |
| [Booleans & Imprinting](guides/booleans-and-imprint.md) | `ExactMeshBoolean`, `ExactMeshPartition`, `ToleranceBandBoolean`, `ExactMesh`, `SolidBooleanPipeline`, `ExactMeshImprint`, validation checklist |
| Booleans reference: [inputs and limits](guides/booleans-options.md), [pipeline](guides/booleans-pipeline.md), [cutting](guides/booleans-cutting.md), [materials and more](guides/booleans-more.md) | Details behind the tasks in the booleans guide |
| [Repair & Wrapping](guides/repair-and-wrapping.md) | `MeshAutoRepair`, `MeshRobustRepair`, hole fillers, `MeshWindingNumberSolidify`, `MeshAlphaWrap`, `PassageWrap` |
| Repair reference: [repair](guides/robust-repair-reference.md), [hole filling and wrapping](guides/filling-and-wrapping-reference.md) | Details behind the tasks in the repair guide |
| [Remeshing & Deformation](guides/remeshing-and-deformation.md) | `Remesher`/`Pro`, `Reducer`, `PartitionedReducer`, `MeshEnvelope`, `QuadRemesher`, smoothing, ARAP, Biharmonic, `MeshPlaneCut` |
| Remeshing reference: [remeshers](guides/remeshing-reference.md), [simplification, quads, subdivision](guides/simplification-and-quads-reference.md), [deformation, cutting, splines](guides/deformation-and-cutting-reference.md) | Details behind the tasks in the remeshing guide |
| [2D & Tetrahedral Meshing](guides/meshing-2d-and-tet.md) | `DelaunayMesh2`, `ConstrainedDelaunayMesh2`, `QualityMesh2`, `Clipper2Polygons`, `PlanarComplex`, `MeshTetrahedralization` |
| Meshing reference: [2D](guides/meshing-2d-reference.md), [tetrahedra and volume meshes](guides/tet-and-volume-meshing-reference.md) | Details behind the tasks in the meshing guide |
| [Contouring & Offsets](guides/contouring-and-offsets.md) | `MarchingCubes`, `DualContouring`, `MeshOffset`, `MeshMiteredOffset`, `ContourLoft`, `ContourLoftStack`, `TpmsLattice` |
| Contouring and offset reference: [contouring, lofting, lattices](guides/contouring-reference.md), [offsets](guides/offset-reference.md) | Details behind the tasks in the contouring guide |
| [Geodesics & UV](guides/geodesics-and-uv.md) | `IntrinsicTriangulation`, heat & exact polyhedral geodesics, `VectorHeatMethod`, `MeshGeodesicPath`, `UVAtlasGenerator`, parameterizers |
| [Analysis & Queries](guides/analysis-and-queries.md) | `DMeshAABBTree3`, `MeshBatchQueries`, 2D loose quadtrees, Hausdorff, deviation, fidelity, curvature, wall thickness, `PrimitiveFit3`, CCD |
| [Terrain & Point Clouds](guides/terrain-and-pointclouds.md) | `HeightGrid`, `TerrainGridTin`, `TerrainSlopeDesign`, `TerrainCellVolumes`, `ClothSimulationFilter`, `PointCloudNormals`, `PointCloudSurface` |
| ["Then and Now" Tutorials](guides/tutorials/README.md) | Side-by-side 1.0.324 vs. current fork routes with compiled examples and measured differences |
| [End-to-End Showcases](guides/showcases/README.md) | Multi-stage procedural engineering pipelines combining CSG, terrain, infill, meshing, I/O, and verification |

---

## Operations

Find your task, then open its guide or example.

### Meshes and files

| Task | Main classes | Guide | Example |
|---|---|---|---|
| Build meshes, procedural generators | `DMesh3`, `TrivialBox3Generator`, `GridBox3Generator`, `Sphere3Generator_NormalizedCube`, `CappedCylinderGenerator`, `Cylinder3Generator` *(experimental)* | [Getting Started](guides/getting-started.md) | [MeshConstructionExample](examples/MeshConstructionExample.cs) |
| Convert `g3` math types to/from `System.Numerics` (.NET 8+) | `SystemNumericsInterop` (`ToNumerics`, `ToG3`, `ToG3Double`, `ToMatrix4x4`, `ToFrame3f`, `ToFrame3d`, `AsNumericsSpan`, `AsG3Span`) | [Getting Started](guides/getting-started.md#systemnumerics-interop-net-8) | [SystemNumericsInteropExample](examples/SystemNumericsInteropExample.cs) |
| Safe-by-default non-mutating solid & mesh facade (booleans, repair, simplify, remesh, offset, plane cut, normals, summary) | `SolidOps`, `MeshOps`, `GeometryResult<T>`, `MeshSummary` | [Getting Started](guides/getting-started.md#high-level-facade-solidops--meshops) | [SolidOpsFacadeExample](examples/SolidOpsFacadeExample.cs) |
| Read / write OBJ, STL, OFF, PLY, 3MF (extensions & beam lattices), glTF/GLB, XYZ | `StandardMeshReader`, `StandardMeshWriter`, `PLYReader`/`Writer`, `ThreeMFReader`/`Writer`, `ThreeMFTransform` *(experimental)*, `ThreeMFWriteExtensions`, `ThreeMFExtensionData`, `BeamLattice3`, `GLTFReader`/`Writer` | [File Formats](guides/file-formats.md) | [MeshIOExample](examples/MeshIOExample.cs), [ThreeMFExtensionsExample](examples/ThreeMFExtensionsExample.cs) |
| Bounded leave-open I/O & structured diagnostics (byte/decompression/entry/vertex/triangle caps, cancellation, warning capture) | `BoundedMeshIO`, `BoundedIOOptions`, `MeshReadLimits`, `MeshReadDiagnostics` | [File Formats](guides/file-formats.md#bounded-io--diagnostics-boundedmeshio) | [BoundedMeshIOExample](examples/BoundedMeshIOExample.cs) |
| Flat-buffer engine interop (Godot/Unity/glTF) | `DMesh3Buffers`, `DPolyMeshBuffers`, `MeshBufferImportOptions`, `MeshBufferExportOptions` | [Getting Started](guides/getting-started.md#flat-mesh-buffers-dmesh3buffers-dpolymeshbuffers) | [MeshBuffersExample](examples/MeshBuffersExample.cs) |

### Booleans

Start with the [booleans guide](guides/booleans-and-imprint.md): which class to use, the solid checklist, `SafeRounding` and `SolidBooleanPipeline`.

| Task | Main classes | Guide | Example |
|---|---|---|---|
| Exact booleans (binary, n-ary, winding predicates, resolve) | `ExactMeshBoolean`, `ExactMeshBoolean.AtLeast`, `ExactMeshBoolean.Resolve` | [Booleans](guides/booleans-and-imprint.md) | [ExactMeshBooleanExample](examples/ExactMeshBooleanExample.cs), [UnionTreeExample](examples/UnionTreeExample.cs) (many overlapping bodies: one call or a tree of pairwise unions) |
| Exact multi-material conformal partition (`NTMesh3` complex, per-material extraction, exact volumes, walls between materials, all materials in one PLY file) | `ExactMeshPartition` *(experimental)*, `MaterialComplex`, `MaterialComplexIO`, `PartitionMaterialRule`, `MaterialVolumeInterval`, `MaterialInterface`, `SharedThreeWitness` | [Booleans](guides/booleans-more.md#exact-multi-material-partition-exactmeshpartition) | [ExactMeshPartitionExample](examples/ExactMeshPartitionExample.cs) |
| Break a closed solid into irregular pieces that fit back together (Voronoi cells of seeds, shared surfaces bit-identical) | `SolidFracture` | [Booleans](guides/booleans-more.md#breaking-a-solid-into-pieces-solidfracture) | [SolidFractureExample](examples/SolidFractureExample.cs) |
| Tolerance-band / interval-solid 3-valued booleans (`Certain`, `UncertainBand`, `Possible`, certified volume enclosures) | `ToleranceBandBoolean`, `ToleranceSolid`, `ToleranceBooleanExpr` | [Booleans](guides/booleans-more.md#tolerance-band--interval-solid-booleans-tolerancebandboolean) | [ToleranceBandBooleanExample](examples/ToleranceBandBooleanExample.cs) |
| Exact 3D Minkowski sum (convex ⊕ convex, general closed ⊕ convex, pre/post-rounding exact volumes) | `ExactMeshMinkowskiSum` | [Booleans](guides/booleans-more.md#exact-3d-minkowski-sum-exactmeshminkowskisum) | [MinkowskiSumExample](examples/MinkowskiSumExample.cs) |
| Face ids, face provenance and attribute transfer through a boolean (UV, normal, color) | `ExactMeshBoolean.PreserveTriangleGroups`, `ExactMeshBoolean.TrackFaceProvenance`, `MeshAttributeTransfer` | [Booleans](guides/booleans-more.md#face-provenance-triangle-groups--attribute-transfer), [Tutorial 7](guides/tutorials/07-dmesh3-provenance-and-geodesics.md) | [BooleanAttributeTransferExample](examples/BooleanAttributeTransferExample.cs) |
| Which input triangles each result triangle comes from: booleans, plane cut, hole fills, repairs, appends, compact copies (experimental) | `ExactMeshBoolean.TrackSources`, `SolidBooleanPipeline.TrackSources`, `SolidPlaneCut.TrackSources`, `SourceTracker`, `SourceMap` | [Booleans](guides/booleans-more.md#face-provenance-triangle-groups--attribute-transfer) | [SourceMapExample](examples/SourceMapExample.cs) |
| Volume, moments (`M1`/CoM, `M2`/inertia, weighted integrals) & $SE(3)$/parametric gradients of a boolean (bounded doubles, kinks reported) | `BooleanVolumeGradient`, `PullbackSE3`, `PullbackParameters`, `ExactMeshBoolean.RetainClassification`, `SkipMeshOutput` | [Booleans](guides/booleans-and-imprint.md) | [BooleanVolumeGradientExample](examples/BooleanVolumeGradientExample.cs), [BooleanVolumeOptimizerExample](examples/BooleanVolumeOptimizerExample.cs) |
| Lazy exact boolean chains (single final rounding) | `ExactMesh` (`FromDMesh`, `Union`, `Difference`, `Intersection`, `Round`) | [Booleans](guides/booleans-and-imprint.md), [Tutorial 4](guides/tutorials/04-booleans-and-offsets.md) | [LazyExactMeshExample](examples/LazyExactMeshExample.cs), [Tutorial04BooleansAndOffsetsExample](examples/Tutorial04BooleansAndOffsetsExample.cs) |
| Soup-to-solid boolean + reduction pipeline | `gs.SolidBooleanPipeline`, `gs.SolidBooleanReport` | [Booleans](guides/booleans-and-imprint.md), [Tutorial 4](guides/tutorials/04-booleans-and-offsets.md) | [SolidBooleanPipelineExample](examples/SolidBooleanPipelineExample.cs), [Tutorial04BooleansAndOffsetsExample](examples/Tutorial04BooleansAndOffsetsExample.cs) |
| Pre-flight boolean input diagnosis & typed remediations | `SolidBooleanPipeline.Diagnose`, `gs.SolidBooleanInputDiagnosis`, `gs.SolidBooleanRemediation`, `gs.RemediationRiskClass` | [Booleans](guides/booleans-pipeline.md#pre-flight-diagnosis-structured-remediations--non-finite-refusal) | [SolidBooleanDiagnoseExample](examples/SolidBooleanDiagnoseExample.cs), [Tutorial04BooleansAndOffsetsExample](examples/Tutorial04BooleansAndOffsetsExample.cs) |
| Extruded cut with an open sheet (a sheet that ends inside the solid) | `MeshExtrudeMesh` + `ExactMeshBoolean` (a recipe, no own class) | [Booleans](guides/booleans-and-imprint.md) | [SweptCutExample](examples/SweptCutExample.cs) |
| Exact translational swept volume of a closed tool along a polyline ($M \oplus \text{polyline}$) and direct unrounded subtraction; a tool that also turns, with a stated tolerance *(experimental)* | `ExactMeshSweptVolume`, `SweepStatus` | [Booleans](guides/booleans-cutting.md#swept-volumes-exactmeshsweptvolume) | [SweptVolumeExample](examples/SweptVolumeExample.cs) |
| A cutting sheet that ends just short of the workpiece's surface (diagnosis, then continue it to the surface) | `gs.MeshSheetExtension` *(experimental)* (`Diagnose()`, `Compute()`), `gs.SheetExtensionReport`; in the pipeline `SolidBooleanPipeline.SheetExtension` (opt-in, experimental) | [Booleans](guides/booleans-cutting.md#a-sheet-that-ends-short-of-the-surface) | [SheetExtensionExample](examples/SheetExtensionExample.cs) |
| Exact surface imprinting (without classification) | `ExactMeshImprint` | [Booleans](guides/booleans-and-imprint.md) | [SolidBooleanPipelineExample](examples/SolidBooleanPipelineExample.cs) |

### Repair and wrapping

Start with the decision tree in the [repair guide](guides/repair-and-wrapping.md).

| Task | Main classes | Guide | Example |
|---|---|---|---|
| Repair (topology-preserving or guaranteed clean) | `gs.MeshAutoRepair`, `gs.MeshPostRepairCleanup`, `gs.MeshRobustRepair` | [Repair & Wrapping](guides/repair-and-wrapping.md), [Tutorial 3](guides/tutorials/03-remeshing-and-repair.md) | [MeshRepairExample](examples/MeshRepairExample.cs), [Tutorial03RemeshingAndRepairExample](examples/Tutorial03RemeshingAndRepairExample.cs) |
| Fill boundary holes | `gs.MinimalHoleFill`, `gs.SmoothedHoleFill`, `gs.LiepaHoleFill`, `gs.BiharmonicHoleFill`, `gs.AutoHoleFill`, `PlanarHoleFiller`, `SimpleHoleFiller` | [Repair & Wrapping](guides/repair-and-wrapping.md) | [HoleFillExample](examples/HoleFillExample.cs) |
| Check mesh cleanliness & defects | `gs.MeshRepairMetrics`, `MeshRobustRepair.NotCleanReason`, `DMesh3.CheckValidity` | [Repair & Wrapping](guides/repair-and-wrapping.md) | [RepairMetricsExample](examples/RepairMetricsExample.cs) |
| Rebuild soup / broken mesh as closed solid | `gs.MeshWindingNumberSolidify`, `gs.MeshWindingNumberBoolean` | [Repair & Wrapping](guides/repair-and-wrapping.md), [Tutorial 5](guides/tutorials/05-voxels-winding-and-solidify.md) | [WindingNumberSolidifyExample](examples/WindingNumberSolidifyExample.cs), [Tutorial05VoxelsWindingAndSolidifyExample](examples/Tutorial05VoxelsWindingAndSolidifyExample.cs) |
| Alpha wrapping (a shell around the input, or with `FitToInput` the model itself as a clean solid) & clearance-certified passage wrapping | `gs.MeshAlphaWrap`, `gs.PassageWrap` | [Repair & Wrapping](guides/repair-and-wrapping.md), [Tutorial 3](guides/tutorials/03-remeshing-and-repair.md) | [AlphaWrapExample](examples/AlphaWrapExample.cs), [Tutorial03RemeshingAndRepairExample](examples/Tutorial03RemeshingAndRepairExample.cs) |

### Remeshing, simplification, deformation and cutting

| Task | Main classes | Guide | Example |
|---|---|---|---|
| Isotropic triangle remeshing | `Remesher`, `gs.RemesherPro`, `MeshConstraintUtil`, `MeshProjectionTarget` | [Remeshing](guides/remeshing-and-deformation.md), [Tutorial 3](guides/tutorials/03-remeshing-and-repair.md) | [RemeshExample](examples/RemeshExample.cs), [Tutorial03RemeshingAndRepairExample](examples/Tutorial03RemeshingAndRepairExample.cs) |
| Worst-first quality post-pass after a remesh (min angle never lower, certified band) | `gs.RemeshQualityPass`, `gs.RemeshQualityResult` | [Remeshing](guides/remeshing-and-deformation.md), [Tutorial 3](guides/tutorials/03-remeshing-and-repair.md) | [RemeshQualityExample](examples/RemeshQualityExample.cs), [Tutorial03RemeshingAndRepairExample](examples/Tutorial03RemeshingAndRepairExample.cs) |
| Curvature-adaptive edge lengths for the remesher (shorter where the surface curves; graded, creases not read as curvature) | `gs.RemeshSizing.FromCurvature`, `Remesher.TargetEdgeLengthF` | [Remeshing](guides/remeshing-and-deformation.md), [Tutorial 3](guides/tutorials/03-remeshing-and-repair.md) | [CurvatureSizingExample](examples/CurvatureSizingExample.cs), [Tutorial03RemeshingAndRepairExample](examples/Tutorial03RemeshingAndRepairExample.cs) |
| Remesh within a band of the input, and a certificate of the result (exact self-intersections, certified two-sided Hausdorff, topology, nesting) | `Remesher.MaxDeviation`, `gs.RemeshCertificate` | [Remeshing](guides/remeshing-and-deformation.md), [Tutorial 3](guides/tutorials/03-remeshing-and-repair.md) | [RemeshCertificateExample](examples/RemeshCertificateExample.cs), [Tutorial03RemeshingAndRepairExample](examples/Tutorial03RemeshingAndRepairExample.cs) |
| Certified remeshing by restricted Delaunay refinement (homeomorphic, within a distance bound both ways) | `CertifiedRemesher` | [Remeshing](guides/remeshing-and-deformation.md) | [CertifiedRemeshExample](examples/CertifiedRemeshExample.cs) |
| Simplification with certified deviation & envelopes | `Reducer`, `gs.PartitionedReducer`, `gs.MeshEnvelope` | [Remeshing](guides/remeshing-and-deformation.md), [Tutorial 2](guides/tutorials/02-mesh-simplification.md) | [SimplificationExample](examples/SimplificationExample.cs), [Tutorial02MeshSimplificationExample](examples/Tutorial02MeshSimplificationExample.cs) |
| Quad-dominant & pure-quad remeshing | `gs.QuadRemesher`, `gs.PositionField`, `gs.IntegrableFrames` (`G3EXP004`), `DPolyMesh`, `PolyMeshIO` | [Remeshing](guides/remeshing-and-deformation.md) | [QuadRemeshExample](examples/QuadRemeshExample.cs) |
| Subdivision surfaces (Catmull-Clark & Loop, creases, exact limit positions & normals) | `gs.CatmullClarkSubdivision`, `gs.LoopSubdivision`, `gs.SubdivisionBoundaryMode` | [Remeshing](guides/remeshing-and-deformation.md#subdivision-surfaces-catmullclarksubdivision-loopsubdivision) | [SubdivisionExample](examples/SubdivisionExample.cs) |
| Surface smoothing | `MeshIterativeSmooth`, `LaplacianMeshSmoother` | [Remeshing](guides/remeshing-and-deformation.md) | [SmoothingExample](examples/SmoothingExample.cs) |
| Handle-based mesh deformation | `ArapMeshDeformer`, `BiharmonicMeshDeformer`, `LaplacianMeshDeformer` | [Remeshing](guides/remeshing-and-deformation.md) | [DeformationExample](examples/DeformationExample.cs) |
| Skin weights for given bones | `MeshSkinWeights` (`G3EXP003`) | [Remeshing](guides/remeshing-and-deformation.md#skin-weights-for-bones-meshskinweights) | [SkinWeightsExample](examples/SkinWeightsExample.cs) |
| Plane cut & cap | `MeshPlaneCut` | [Remeshing](guides/remeshing-and-deformation.md) | [PlaneCutExample](examples/PlaneCutExample.cs) |
| Plane cut of a solid into two checked closed solids (and 2D cut-face polygons) | `gs.SolidPlaneCut`, `PlanarFacePolygons` *(experimental)* | [Remeshing](guides/deformation-and-cutting-reference.md#cutting-a-solid-solidplanecut) | [SolidPlaneCutExample](examples/SolidPlaneCutExample.cs) |
| Cut of a solid with several planes at once into closed pieces that fit exactly | `ExactMeshPartition` | [Remeshing](guides/deformation-and-cutting-reference.md#cutting-a-solid-with-several-planes-at-once) | [CutSolidByPlanesExample](examples/CutSolidByPlanesExample.cs) |
| Approximate convex decomposition (watertight cut parts + strictly convex hulls) | `gs.MeshConvexDecomposition`, `gs.ConvexDecompositionPiece` | [Remeshing](guides/remeshing-and-deformation.md#approximate-convex-decomposition-meshconvexdecomposition) | [ConvexDecompositionExample](examples/ConvexDecompositionExample.cs) |
| 3D parametric splines & twist-free rail sweeps (non-convex & hole profiles, watertight caps) | `NURBSCurve3`, `CatmullRomCurve3`, `RailSweepGenerator` | [Remeshing](guides/remeshing-and-deformation.md#3d-parametric-splines-and-rail-sweeps) | [RailSweepExample](examples/RailSweepExample.cs) |

### 2D geometry and meshing

| Task | Main classes | Guide | Example |
|---|---|---|---|
| 2D Delaunay, constrained & quality meshing, 2D convex hull | `DelaunayMesh2`, `ConstrainedDelaunayMesh2`, `QualityMesh2`, `ConstrainedMesh2`, `ConvexHull2` | [2D & Tet Meshing](guides/meshing-2d-and-tet.md) | [Meshing2DExample](examples/Meshing2DExample.cs) |
| 2D convex partition of a polygon with holes (Hertel-Mehlhorn) | `ConvexPartition2d` | [2D & Tet Meshing](guides/meshing-2d-and-tet.md) | [ConvexPartition2dExample](examples/ConvexPartition2dExample.cs) |
| 2D straight skeleton & closed 3D roof / flat-top bevel solid (with holes) | `StraightSkeleton2d`, `PolygonRoofGenerator` | [2D & Tet Meshing](guides/meshing-2d-and-tet.md#2d-straight-skeleton-and-roof-generation-straightskeleton2d-polygonroofgenerator) | [StraightSkeletonExample](examples/StraightSkeletonExample.cs) |
| 2D Voronoi fracture of a polygon (optional add-on) | `g3.Clipper2.PolygonFracture2d` | [2D & Tet Meshing](guides/meshing-2d-and-tet.md) | [PolygonFracture2dExample](examples/Clipper2/PolygonFracture2dExample.cs) |
| 2D visibility polygon (what a point sees among walls) | `Visibility2d` | [2D & Tet Meshing](guides/meshing-2d-and-tet.md) | [Visibility2dExample](examples/Visibility2dExample.cs) |
| 2D shortest path in a walkable area (navmesh funnel) | `NavMeshPath2d` | [2D & Tet Meshing](guides/meshing-2d-and-tet.md) | [NavMeshPath2dExample](examples/NavMeshPath2dExample.cs) |
| 2D profile to solid (mesh, extrude, Boolean, quality pass) | `QualityMesh2`, `MeshExtrudeMesh`, `ExactMeshBoolean`, `gs.RemeshQualityPass` | [2D & Tet Meshing](guides/meshing-2d-and-tet.md) | [ProfileToSolidExample](examples/ProfileToSolidExample.cs) |
| 2D polygon booleans, offsets, Minkowski (optional add-on) | `g3.Clipper2.Clipper2Polygons`, `ClipperFrame`, `Clipper2Options` | [2D & Tet Meshing](guides/meshing-2d-and-tet.md) | [Clipper2Example](examples/Clipper2/Clipper2Example.cs) |
| 2D irregular polygon bin-packing / nesting (optional add-on) | `g3.Clipper2.Nesting2d`, `Nesting2dPart`, `Nesting2dOptions`, `Nesting2dResult` | [Contouring & Offsets](guides/contouring-and-offsets.md#multi-plane-slicing-and-overhang-analysis-meshslicer-overhanganalysis) | [Clipper2 README](../addons/geometry3Sharp.Clipper2/README.md) |

#### 2D polygon booleans and offsets (optional package)

Full documentation for `geometry3Sharp.Clipper2` (`Clipper2Polygons`, `ClipperFrame`, `Clipper2Options`, `Clipper2Result`) is in [guides/meshing-2d-and-tet.md#2d-polygon-booleans--offsets-geometry3sharpclipper2](guides/meshing-2d-and-tet.md#2d-polygon-booleans--offsets-geometry3sharpclipper2) and [addons/geometry3Sharp.Clipper2/README.md](../addons/geometry3Sharp.Clipper2/README.md).

### Tetrahedral and volume meshes

| Task | Main classes | Guide | Example |
|---|---|---|---|
| 3D tetrahedral meshing | `gs.MeshTetrahedralization`, `gs.TetMeshMarkers`, `gs.TetMeshWriter` | [2D & Tet Meshing](guides/meshing-2d-and-tet.md) | [TetMeshExample](examples/TetMeshExample.cs) |
| 3D tetrahedral meshing with better angles (every tet above 15 degrees on most inputs) | `MeshTetrahedralization.FinalDihedralDegrees` | [2D & Tet Meshing](guides/tet-and-volume-meshing-reference.md#opt-in-controls) | [TetMeshExample](examples/TetMeshExample.cs) |
| 3D tetrahedral meshing on the input surface itself (small closed parts) | `MeshTetrahedralization.KeepInputSurface`, `KeepSurfaceMaxVertices` | [2D & Tet Meshing](guides/tet-and-volume-meshing-reference.md#tets-that-fill-the-input-itself-keepinputsurface) | [TetKeepSurfaceExample](examples/TetKeepSurfaceExample.cs) |
| 3D tetrahedral meshing within a tolerance of the input (few tets, the wrap as fallback) | `MeshTetrahedralization.SurfaceTolerance`, `SurfaceToleranceMaxTriangles`, `SurfaceToleranceRefusal` | [2D & Tet Meshing](guides/tet-and-volume-meshing-reference.md#tets-within-a-tolerance-of-the-input-surfacetolerance) | [TetSurfaceToleranceExample](examples/TetSurfaceToleranceExample.cs) |
| 3D tetrahedral meshing inside a closed surface without a wrap (fewest tets, larger angles; usable with stated limits) | `MeshEnvelopeTetrahedralization` | [2D & Tet Meshing](guides/tet-and-volume-meshing-reference.md#tets-inside-a-closed-surface-without-a-wrap-meshenvelopetetrahedralization) | [EnvelopeTetExample](examples/EnvelopeTetExample.cs) |
| 3D tetrahedral meshing size control (curvature, target tet count, boundary sizing) | `MeshTetrahedralization.CurvatureSizingFactor`, `TargetTetCount`, `BoundaryFollowsSize` | [2D & Tet Meshing](guides/tet-and-volume-meshing-reference.md#size-control-curvature-target-element-count-and-boundary-sizing) | [TetMeshSizeControlExample](examples/TetMeshSizeControlExample.cs) |
| Exact multi-material polyhedral & cut-cell volumetric meshing | `PolyhedralCutCellMesher`, `PolyhedralMesh3`, `PolyhedralCutMode`, `RationalPlane` | [2D & Tet Meshing](guides/meshing-2d-and-tet.md#polyhedral-and-cut-cell-volumetric-meshing-polyhedralcutcellmesher) | [PolyhedralCutCellMesherExample](examples/PolyhedralCutCellMesherExample.cs) |
| 3D volumetric mesh untangling & hex validity/quality oracle | `gs.VolumetricMeshUntangler`, `gs.VolumetricUntangleResult`, `gs.VolumetricUntangleStatus`, `gs.HexMeshQuality` (`G3EXP002`) | [2D & Tet Meshing](guides/meshing-2d-and-tet.md#volumetric-mesh-untangling-and-hex-quality-volumetricmeshuntangler-hexmeshquality) | [VolumetricUntanglerExample](examples/VolumetricUntanglerExample.cs) |

### Contouring, offsets, lattices and slicing

| Task | Main classes | Guide | Example |
|---|---|---|---|
| Iso-surface contouring (MC & Dual Contouring) | `MarchingCubes`, `DualContouring`, `gs.MarchingCubesPro`, `MeshSignedDistanceGrid` | [Contouring & Offsets](guides/contouring-and-offsets.md), [Tutorial 4](guides/tutorials/04-booleans-and-offsets.md) | [OffsetSurfaceExample](examples/OffsetSurfaceExample.cs), [DualContouringAndOffsetExample](examples/DualContouringAndOffsetExample.cs), [Tutorial04BooleansAndOffsetsExample](examples/Tutorial04BooleansAndOffsetsExample.cs) |
| Certified mesh offset / inset | `gs.MeshOffset` | [Contouring & Offsets](guides/contouring-and-offsets.md), [Tutorial 4](guides/tutorials/04-booleans-and-offsets.md) | [DualContouringAndOffsetExample](examples/DualContouringAndOffsetExample.cs), [Tutorial04BooleansAndOffsetsExample](examples/Tutorial04BooleansAndOffsetsExample.cs) |
| Feature-preserving mitered offset & open CAD sheet thickening | `gs.MeshMiteredOffset` (`G3EXP005`) | [Contouring & Offsets](guides/contouring-and-offsets.md#feature-preserving-mitered-offset-meshmiteredoffset), [Tutorial 4](guides/tutorials/04-booleans-and-offsets.md) | [MiteredOffsetExample](examples/MiteredOffsetExample.cs), [Tutorial04BooleansAndOffsetsExample](examples/Tutorial04BooleansAndOffsetsExample.cs) |
| Contour lofting (single pair & multi-slice stacks) | `ContourLoft`, `ContourLoftStack` | [Contouring & Offsets](guides/contouring-and-offsets.md), [Tutorial 6](guides/tutorials/06-implicit-modeling-and-lattices.md) | [ContourLoftExample](examples/ContourLoftExample.cs), [Tutorial 6](examples/Tutorial06ImplicitAndLatticesExample.cs) |
| Walls thinner than a grid cell (shells, sheets) | `TwoLevelMarchingTetrahedra` | [Contouring & Offsets](guides/contouring-and-offsets.md), [Tutorial 6](guides/tutorials/06-implicit-modeling-and-lattices.md) | [TwoLevelMarchingTetrahedraExample](examples/TwoLevelMarchingTetrahedraExample.cs), [Tutorial 6](examples/Tutorial06ImplicitAndLatticesExample.cs) |
| TPMS lattices (gyroid, Schwarz, Neovius, I-WP, Lidinoid) | `TpmsLattice` | [Contouring & Offsets](guides/contouring-and-offsets.md), [Tutorial 6](guides/tutorials/06-implicit-modeling-and-lattices.md) | [TpmsLatticeExample](examples/TpmsLatticeExample.cs), [Tutorial 6](examples/Tutorial06ImplicitAndLatticesExample.cs) |
| Parallel multi-plane mesh slicing & overhang / local-minimum analysis | `MeshSlicer`, `SliceLayer2d`, `OverhangAnalysis`, `OverhangIsland`, `UnsupportedMinimum` | [Contouring & Offsets](guides/contouring-and-offsets.md#multi-plane-slicing-and-overhang-analysis-meshslicer-overhanganalysis) | [MeshSlicerAndOverhangExample](examples/MeshSlicerAndOverhangExample.cs) |

### Geodesics and UV

| Task | Main classes | Guide | Example |
|---|---|---|---|
| Hausdorff & heat geodesic distances | `gs.MeshHausdorffDistance`, `gs.MeshGeodesicDistance` | [Geodesics & UV](guides/geodesics-and-uv.md), [Tutorial 7](guides/tutorials/07-dmesh3-provenance-and-geodesics.md) | [DistancesExample](examples/DistancesExample.cs), [PipelineGeodesicsExample](examples/PipelineGeodesicsExample.cs), [Tutorial 7](examples/Tutorial07DMesh3ProvenanceAndGeodesicsExample.cs) |
| Exact polyhedral geodesics & shortest paths | `gs.PolyhedralGeodesicDistance`, `gs.PolyhedralGeodesicPath` | [Geodesics & UV](guides/geodesics-and-uv.md), [Tutorial 7](guides/tutorials/07-dmesh3-provenance-and-geodesics.md) | [Tutorial07DMesh3ProvenanceAndGeodesicsExample](examples/Tutorial07DMesh3ProvenanceAndGeodesicsExample.cs) |
| Intrinsic triangulations, geodesic paths & Bezier curves | `gs.IntrinsicTriangulation`, `gs.VectorHeatMethod`, `gs.MeshGeodesicPath`, `gs.MeshGeodesicBezier` | [Geodesics & UV](guides/geodesics-and-uv.md), [Tutorial 7](guides/tutorials/07-dmesh3-provenance-and-geodesics.md) | [IntrinsicTriangulationExample](examples/IntrinsicTriangulationExample.cs), [Tutorial 7](examples/Tutorial07DMesh3ProvenanceAndGeodesicsExample.cs) |
| UV atlases, disc cuts, parameterizations & UV untangling | `UVAtlasGenerator`, `MeshDiscCut`, `BoundaryFirstFlattening`, `LSCM`/`ARAP`/`SLIM`/`FoldoverFreeParameterization` | [Geodesics & UV](guides/geodesics-and-uv.md) | [UVAtlasExample](examples/UVAtlasExample.cs), [RemeshedUVTransferExample](examples/RemeshedUVTransferExample.cs) (UVs onto a remeshed, decimated copy) |
| Real-time PBR tangents, GPU vertex cache layout & attribute baking | `MeshTangents`, `MeshLayoutOptimizer`, `MeshAttributeBaker` | [Geodesics & UV](guides/geodesics-and-uv.md#real-time-pbr-helpers-meshtangents-meshlayoutoptimizer-meshattributebaker) | [MeshPbrHelpersExample](examples/MeshPbrHelpersExample.cs) |

### Analysis and queries

| Task | Main classes | Guide | Example |
|---|---|---|---|
| Volume, area, bounds, edge stats, genus | `MeshMeasurements`, `MeshQueries` | [Analysis & Queries](guides/analysis-and-queries.md) | [MeasurementsExample](examples/MeasurementsExample.cs) |
| 3D spatial tree, ray hits, inside tests, batch queries | `DMeshAABBTree3`, `MeshBatchQueries` | [Analysis & Queries](guides/analysis-and-queries.md), [Tutorial 1](guides/tutorials/01-mesh-creation-and-queries.md) | [SpatialQueriesExample](examples/SpatialQueriesExample.cs), [BatchQueriesAndCcdExample](examples/BatchQueriesAndCcdExample.cs), [Tutorial01MeshCreationAndQueriesExample](examples/Tutorial01MeshCreationAndQueriesExample.cs) |
| 3D nearest neighbors among points | `PointHashGrid3d<T>`, `PointAABBTree3` | [Analysis & Queries](guides/analysis-and-queries.md) | [PointQueriesExample](examples/PointQueriesExample.cs) |
| 2D loose quadtrees & terrain height queries | `LooseQuadtree2d`, `PointQuadtree2d`, `SegmentQuadtree2d`, `TriangleQuadtree2d` | [Analysis & Queries](guides/analysis-and-queries.md) | [QuadtreeQueriesExample](examples/QuadtreeQueriesExample.cs) |
| All levels of a surface over a plan point (experimental) | `MeshSheetQuery2d` | [Analysis & Queries](guides/analysis-and-queries.md#all-levels-of-a-surface-over-a-plan-point-meshsheetquery2d-experimental) | [SheetQueryExample](examples/SheetQueryExample.cs) |
| Mesh comparison, fidelity, curvature, quality & topology | `gs.MeshFidelityMetrics`, `gs.MeshCurvature`, `gs.TriangleQualityStatistics`, `gs.MeshTopologySummary` | [Analysis & Queries](guides/analysis-and-queries.md) | [FidelityMetricsExample](examples/FidelityMetricsExample.cs) |
| Platform-independent mesh fingerprint (positions & triangles, stored order) | `MeshFingerprint` (`Sha256`, `Short64`) | [Analysis & Queries](guides/analysis-and-queries.md#mesh-fingerprint-meshfingerprint) | [MeshFingerprintExample](examples/MeshFingerprintExample.cs) |
| Exact 3D convex hull, point-in-hull, support queries, exact convexity test; PCA oriented bounding box | `ConvexHull3`, `ContOrientedBox3` | [Analysis & Queries](guides/analysis-and-queries.md#exact-3d-convex-hull-convexhull3--oriented-bounding-box-contorientedbox3) | [ConvexHull3Example](examples/ConvexHull3Example.cs), [AnalysisBuildingBlocksExample](examples/AnalysisBuildingBlocksExample.cs) |
| Deviation maps, wall thickness, primitive fit, 3D segment distance, CCD & mesh sweeps | `gs.MeshDeviation`, `gs.MeshWallThickness`, `PrimitiveFit3`, `DistSegment3Segment3` *(experimental)*, `ContinuousCollision`, `ExactContinuousCollision`, `MeshSweepCollision` | [Analysis & Queries](guides/analysis-and-queries.md) | [AnalysisBuildingBlocksExample](examples/AnalysisBuildingBlocksExample.cs), [BatchQueriesAndCcdExample](examples/BatchQueriesAndCcdExample.cs) |

### Terrain and point clouds

| Task | Main classes | Guide | Example |
|---|---|---|---|
| Certified terrain slope design | `gs.TerrainSlopeDesign`, `SlopeToe`, `SlopeSpec`, `SlopeRamp` | [Terrain & Point Clouds](guides/terrain-and-pointclouds.md) | [TerrainSlopeExample](examples/TerrainSlopeExample.cs) |
| Height grids (DGM/DTM), certified TINs & cell volumes | `HeightGridReader`, `GeoTiffReader`, `gs.TerrainGridTin`, `gs.TerrainCellVolumes`, `gs.ClothSimulationFilter` | [Terrain & Point Clouds](guides/terrain-and-pointclouds.md), [Tutorial 8](guides/tutorials/08-point-clouds-and-reconstruction.md) | [TerrainToolsExample](examples/TerrainToolsExample.cs), [TerrainPipelineExample](examples/TerrainPipelineExample.cs), [Tutorial 8](examples/Tutorial08PointCloudsAndReconstructionExample.cs) |
| Tiled multi-LOD terrain pyramid, incremental digging, shared normals & 3D Tiles 1.1 / Godot export | `gs.TerrainTilePyramid`, `gs.TerrainTile`, `gs.TerrainTilePyramidStatus`, `gs.TerrainTileUpdateResult`, `gs.TerrainTileNormals`, `gs.TerrainTile3DTilesWriter`, `GodotTerrainTileInterop` (normals and exports: `G3EXP006`) | [Terrain & Point Clouds](guides/terrain-and-pointclouds.md#tiled-multi-lod-terrain-terraintilepyramid) | [TerrainTilePyramidExample](examples/TerrainTilePyramidExample.cs) |
| Balanced building pads with cut/fill slopes | `gs.TerrainBuildingPad`, `gs.TerrainBuildingPadStatus` | [Terrain & Point Clouds](guides/terrain-and-pointclouds.md#balanced-building-pads-terrainbuildingpad) | [TerrainBuildingPadExample](examples/TerrainBuildingPadExample.cs) |
| Read / write uncompressed LAS point clouds & pluggable LAZ hook (experimental) | `LasReader`, `LasWriter`, `LasReadOptions`, `LasWriteOptions`, `LasPointCloud`, `ILazDecompressor`, `gs.ClothSimulationFilter` | [File Formats](guides/file-formats.md) | [LasReaderExample](examples/LasReaderExample.cs), [LasWriterExample](examples/LasWriterExample.cs) |
| Scattered-point terrain TIN with guaranteed height error, breaklines, outline and holes | `gs.TerrainScatteredTIN` | [Terrain & Point Clouds](guides/terrain-and-pointclouds.md), [Design](internal/design/TERRAIN_SCATTERED_TIN.md) | [TerrainScatteredTINExample](examples/TerrainScatteredTINExample.cs), [TerrainBreaklinesExample](examples/TerrainBreaklinesExample.cs) |
| Terrain basins: depressions, spill levels, lake volumes | `gs.TerrainBasins` | [Terrain & Point Clouds](guides/terrain-and-pointclouds.md) | [TerrainBasinsExample](examples/TerrainBasinsExample.cs) |
| Terrain contour lines & height profiles (experimental) | `gs.TerrainContours`, `gs.TerrainProfile` | [Terrain & Point Clouds](guides/terrain-and-pointclouds.md#contour-lines-and-height-profiles-terraincontours-terrainprofile) | [TerrainContoursAndProfileExample](examples/TerrainContoursAndProfileExample.cs) |
| Multi-mesh section along a 2D polyline curtain (experimental) | `gs.PathSection`, `gs.MeshPathSectionResult`, `gs.PathSectionSegment` | [Terrain & Point Clouds](guides/terrain-and-pointclouds.md#multi-mesh-vertical-curtain-sections-pathsection) | [PathSectionExample](examples/PathSectionExample.cs) |
| Point cloud normals & surface reconstruction | `gs.PointCloudNormals`, `gs.PointCloudSurface` (`G3EXP001`), `gs.MeshAlphaWrap` | [Terrain & Point Clouds](guides/terrain-and-pointclouds.md), [Tutorial 8](guides/tutorials/08-point-clouds-and-reconstruction.md) | [PointCloudExample](examples/PointCloudExample.cs), [Tutorial 8](examples/Tutorial08PointCloudsAndReconstructionExample.cs) |
| Areas, heights and integrals of a terrain (or of the difference of two) in plan polygons with holes | `gs.TerrainPolygonStatistics` (experimental) | [Terrain & Point Clouds](guides/terrain-and-pointclouds.md#height-statistics-in-plan-polygons-terrainpolygonstatistics) | [TerrainPolygonStatisticsExample](examples/TerrainPolygonStatisticsExample.cs) |

### End-to-end examples

| Task | Main classes | Guide | Example |
|---|---|---|---|
| Mechanical lightweight part (CSG, Gyroid infill, TetMesh, QuadRemesher, certified LOD) | `ExactMesh`, `MeshMiteredOffset`, `TpmsLattice`, `MeshTetrahedralization`, `QuadRemesher`, `Reducer`, `MeshEnvelope` | [Lightweight Part Showcase](guides/showcases/lightweight-part.md) | [LightweightPartShowcaseExample](examples/LightweightPartShowcaseExample.cs) |
| End-to-end site model (CDT terrain, grading, volumes, massing, watertight plinth, tets) | `ConstrainedDelaunayMesh2`, `TerrainSlopeDesign`, `TerrainVolumeDifference`, `ExactMeshBoolean`, `MeshMiteredOffset`, `TpmsLattice`, `MeshTetrahedralization` | [Site Model Showcase](guides/showcases/site-model.md) | [SiteModelShowcaseExample](examples/SiteModelShowcaseExample.cs) |

---

## Command line and MCP (g3cli)

`g3cli` runs operations on files and prints JSON; `g3cli mcp` serves them as an MCP server.
Every command is listed in [tools/g3cli/README.md](../tools/g3cli/README.md).

---

## Adding an example

1. Add `docs/examples/<Name>Example.cs`: a `public static class` in namespace `g3.Examples` with plain library calls and short comments (compiled into the test project only, not into the library).
2. Add a `[Fact]` test `<Name>Example_<WhatItChecks>` to `tests/geometry3Sharp.Tests/DocExamplesTests.cs` that runs the example and asserts the documented behavior.
3. Link `examples/<Name>Example.cs` from the Operations table above and from the corresponding guide in `docs/guides/`. `DocExamplesTests.EveryExample_IsTestedAndLinked` enforces steps 2 and 3.
