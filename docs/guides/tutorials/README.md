# "Then and Now" Tutorials

The "Then and Now" series revisits the topics introduced in the original [Gradientspace geometry3Sharp tutorials](../upstream-history-and-tutorials.md) (written for `geometry3Sharp 1.0.324`) and runs the exact same procedural inputs through both the classic 1.0.324 API route and the modern routes added in this fork.

Every tutorial here uses original prose, links back to the original blog post, pulls its C# snippets directly from tested sources under [docs/examples/](../../examples/) (`DocExamplesTests`), and ships deterministic renders generated from compiled code (`tools/DocRender`).

---

## Tutorials

| # | Topic | Classic call pattern vs. fork route | Compiled Example | Original Post |
|---|---|---|---|---|
| 1 | [Mesh Creation, File I/O, and Spatial Queries](01-mesh-creation-and-queries.md) | `DMesh3` checks vs. `NotCleanReason`; direct binary `.stl` vs. double PLY/GLB/3MF/ASCII STL at UTM; `DMeshAABBTree3` + `MeshBatchQueries` | [Tutorial01MeshCreationAndQueriesExample.cs](../../examples/Tutorial01MeshCreationAndQueriesExample.cs) | [Basic Mesh Creation (2017)](http://www.gradientspace.com/tutorials/2017/7/20/basic-mesh-creation-with-g3sharp) |
| 2 | [Mesh Simplification](02-mesh-simplification.md) | UTM & boundary guards; one-sided vs. two-sided `MaxDeviation` & `MeshEnvelope`; `PreventSelfIntersections`; `PartitionedReducer` | [Tutorial02MeshSimplificationExample.cs](../../examples/Tutorial02MeshSimplificationExample.cs) | [Mesh Simplification with Reducer (2017)](http://www.gradientspace.com/tutorials/2017/8/30/mesh-simplification) |
| 3 | [Remeshing, Quality, Adaptive Sizing, and Repair](03-remeshing-and-repair.md) | Safe preset, `PreserveBoundaryAndFeatures`, `RemeshQualityPass`, `RemeshCertificate`, `RemeshSizing`, `MeshRobustRepair`, `MeshAlphaWrap` | [Tutorial03RemeshingAndRepairExample.cs](../../examples/Tutorial03RemeshingAndRepairExample.cs) | [Remeshing and Mesh Constraints (2018)](http://www.gradientspace.com/tutorials/2018/7/5/remeshing-and-constraints) |
| 4 | [Booleans, Contouring, and Offsets](04-booleans-and-offsets.md) | Voxel SDF + MC vs. `ExactMesh`; `SolidBooleanPipeline`; `DualContouring`; `MeshOffset` vs. `MeshMiteredOffset` | [Tutorial04BooleansAndOffsetsExample.cs](../../examples/Tutorial04BooleansAndOffsetsExample.cs) | [SDF (2017)](http://www.gradientspace.com/tutorials/2017/11/21/signed-distance-fields-tutorial), [Implicit (2018)](http://www.gradientspace.com/tutorials/2018/2/20/implicit-surface-modeling) |
| 5 | [Voxels, Winding Numbers, and Solidify](05-voxels-winding-and-solidify.md) | `Bitmap3` + `VoxelSurfaceGenerator` vs. `MeshWindingNumberSolidify`, `NestingAmbiguous` / `EmptyResult` refusals, `CheckInsideOut` | [Tutorial05VoxelsWindingAndSolidifyExample.cs](../../examples/Tutorial05VoxelsWindingAndSolidifyExample.cs) | [3D Bitmaps & Winding Numbers (2017)](http://www.gradientspace.com/tutorials/2017/12/14/3d-bitmaps-and-minecraft-meshes) |
| 6 | [Implicit Modeling, Thin Shells & Lattices](06-implicit-modeling-and-lattices.md) | `MarchingCubes` vs. `TwoLevelMarchingTetrahedra`, `TpmsLattice` (sheet & graded), `ContourLoft` & `ContourLoftStack` | [Tutorial06ImplicitAndLatticesExample.cs](../../examples/Tutorial06ImplicitAndLatticesExample.cs) | [Implicit (2018)](http://www.gradientspace.com/tutorials/2018/2/20/implicit-surface-modeling) |
| 7 | [`DMesh3` Internals, Provenance & Geodesics](07-dmesh3-provenance-and-geodesics.md) | Compact IDs, `TrackFaceProvenance`, `IntrinsicTriangulation` integers, `PolyhedralGeodesicDistance`, `FlipOut`, Bezier | [Tutorial07DMesh3ProvenanceAndGeodesicsExample.cs](../../examples/Tutorial07DMesh3ProvenanceAndGeodesicsExample.cs) | [`DMesh3` (2017)](http://www.gradientspace.com/tutorials/dmesh3) |
| 8 | [Point Clouds, Filtering & Reconstruction](08-point-clouds-and-reconstruction.md) | Oriented `FastWindingNumber` vs. `PointCloudNormals` + `PointCloudSurface`, `ClothSimulationFilter`, UTM `MeshAlphaWrap` | [Tutorial08PointCloudsAndReconstructionExample.cs](../../examples/Tutorial08PointCloudsAndReconstructionExample.cs) | [Point Set Winding (2018)](http://www.gradientspace.com/tutorials/2018/9/14/point-set-fast-winding) |

---

## Related Indexes

- [Operations Guide & Master Index](../../OPERATIONS.md) — full task-to-class table and compiled examples.
- [Upstream History and Engine Interop](../upstream-history-and-tutorials.md) — links to all eight original 2017–2018 Gradientspace posts.
- [Changes for Users of geometry3Sharp 1.0.324](../../UPSTREAM_CHANGES.md) — detailed list of behavior, precision, and determinism changes.
