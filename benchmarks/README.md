# Benchmarks

Performance, quality, and acceptance-gate benchmarks for `geometry3Sharp`. Most benchmarks generate procedural inputs (no committed mesh files) and record measured before/after numbers in their own `README.md`.

Run any benchmark in Release mode:

```bash
dotnet run --project benchmarks/<BenchmarkName> -c Release
```

For cross-cutting performance analyses and profiling write-ups, see [docs/internal/perf/README.md](../docs/internal/perf/README.md).

---

## Exact Booleans, Predicates & Rounding

| Benchmark | Focus |
|---|---|
| [BooleanCellGraph](BooleanCellGraph/README.md) | `ExactMeshBoolean` Stage 3A (`4A-1` patch cell-graph DFS, chain dedup, filtered degree-4 `Orient3d`) vs. per-patch ray casting across `dense104` `12..192` balls with bit-exact hash checks |
| [PartitionPolicyR2Benchmark](PartitionPolicyR2Benchmark/README.md) | `ExactMeshPartition` Stage 2 Policy R2 (#2078): rounding phase breakdown (`stage1`, `audit`, `policy_r2`, `absorption`), candidate count, single-query + `TriangleTriangleFilter` + exact `shared=3` floor, and `MaxRoundingCandidatesPerVertex` cap |
| [PartitionRealData](PartitionRealData/README.md) | `ExactMeshPartition` on scenes of real solids that overlap, touch, lie in each other or were cut from one, judged without library code (manual workflow `partition-thingi.yml`) |
| [PartitionCoupledEscalationBenchmark](PartitionCoupledEscalationBenchmark/README.md) | `ExactMeshPartition` internal complex-aware coupled rounding escalation: in-process before (`B0`) vs after (`InProc Esc`) on 276 dev + 200 unseen blind multi-material scenes with strict `NotCleanReason == ""`, `PinchSafeNC`, `RoundingClean`, escalation phase ms, and bit-identity checks |
| [SkinWeightsCompare](SkinWeightsCompare/README.md) | `MeshSkinWeights` against Blender's automatic weights and the artists' own on Objaverse figures (#3714) |
| [ToleranceBandBooleanBenchmark](ToleranceBandBooleanBenchmark/README.md) | `ToleranceBandBoolean`: dual timing baseline comparing caller-supplied envelopes vs. end-to-end `MeshMiteredOffset` (`FromNominal`, pre-`#2080`) vs. 200x exact Monte Carlo |
| [MeshMiteredOffsetCellGraph](MeshMiteredOffsetCellGraph/README.md) | `MeshMiteredOffset` (#2040): the exact boolean's patch cell-graph classification on from 2 meshes, off vs. on on a box and the cube sphere (8 to 16 edge vertices), bit-identical results |
| [SolidFractureRough](SolidFractureRough/README.md) | `SolidFracture` (#3739): flat against rough break faces on generated solids and STL folders, with fit, volume, surface and cleanness checks |
| [MeshMiteredOffsetProvenance](MeshMiteredOffsetProvenance/README.md) | `MeshMiteredOffset` Step 0 (#2459, #2464): sampled fast-winding/AABB containment oracle, `ConvexPolyhedron` exact reference, and arrangement piece provenance counters by primitive-pair type (`WorkMesh`, `Prism`, `Wedge`, `CornerOuter`, `CornerSlab`) |
| [MeshMiteredOffsetBisectorCaps](MeshMiteredOffsetBisectorCaps/README.md) | `MeshMiteredOffset` closed `DoubleSided` (#2299, #2464): shared-wall bisector-cap cells with bit-exact wall cancellation, interleaved off vs. on across `CubeSphere` (`ev=8..16`), intersecting spheres (`ev=4..12`), icosphere, torus, and open `WaveSheet` (`8x8..24x24`) no-regression checks |
| [SweptVolumeBenchmark](SweptVolumeBenchmark/README.md) | `ExactMeshSweptVolume` PR 1 procedural parity baseline: naive sequential union vs. single-arrangement 2-cycle vs. batched merge tree (`Box`, `Cylinder24`, `L-Bracket` loop), plus direct unrounded `ToExactMesh` subtraction vs. two-stage |
| [PointCloudInterpolatingBenchmark](PointCloudInterpolatingBenchmark/README.md) | Point cloud to surface (#887): a Co3Ne prototype and geogram against `PointCloudSurface`, the alpha wrap and free tools, on procedural scenes, Thingi10K samplings and airborne LiDAR |
| [LigniteFeatureProbes](LigniteFeatureProbes/README.md) | swept volume, Minkowski sum, exact collision, convex proxies and mitered offset on real Hambach terrain (#3204), each against an oracle that shares no code with it (random lines through unions of convex sets; exact clearance in fractions) |
| [MeshMiteredOffsetThingi](MeshMiteredOffsetThingi/README.md) | `MeshMiteredOffset` Outward and Inward on a seeded sample of clean Thingi10K solids, judged by `MiteredOffsetOracle` and the cleanliness checks; failure rates by mode, distance and class (manual workflow `mitered-offset-thingi.yml`) |
| [MeshOffsetThingi](MeshOffsetThingi/README.md) | `MeshOffset` (SDF + dual contouring) Outward and Inward on the same Thingi10K sample: status, closed / clean, `SelfIntersectionFree`, `BandCertified`, runtime, refusals with a repaired second column, Hausdorff to the mitered result (manual workflow `mesh-offset-thingi.yml`) |
| [OffsetBlackbox](OffsetBlackbox/README.md) | `MeshOffset` against OpenVDB and libigl (black boxes) on the same Thingi10K cases with one shared checker (closed, intersecting pairs, deviation from the exact offset distance at 20000 samples), canary per tool (manual workflow `offset-blackbox-compare.yml`) |
| [RepairFidelityThingi](RepairFidelityThingi/README.md) | `MeshRobustRepair` on the 4476 self-intersecting Thingi10K models: volume change, IoU and Hausdorff distance of the result against the input; outlier rates and worst cases (manual workflow `repair-fidelity-thingi.yml`) |
| [RealDataModulesThingi](RealDataModulesThingi/README.md) | geodesic distances, ARAP, biharmonic deformation, hole filling and TPMS lattices on the clean Thingi10K models: oracle violations (defect classes) with rates and worst cases (manual workflow `real-data-modules-thingi.yml`); `scanned_sets.py` adds Objaverse (CC-BY/CC0) and Google Scanned Objects as sets for the repair and the other modules (manual workflow `real-data-scanned-sets.yml`) |
| [RemeshReference](RemeshReference/README.md) | black-box comparison of `Remesher` with the pmp-library isotropic remesher (MIT), and of `Reducer` with meshoptimizer `meshopt_simplify` (MIT; module `reduce_ext`, workflow `reduce-meshopt-reference.yml`) on the clean Thingi10K models, judged by module `remesh_ext` of RealDataModulesThingi (manual workflow `remesh-pmp-reference.yml`) |
| [BooleanComparison](BooleanComparison/README.md) | `ExactMeshBoolean` vs. external boolean engines (CGAL, Geogram, Manifold) across Thingi10K & ABC pairs |
| [EndToEndBoolean](EndToEndBoolean/README.md) | Random Thingi10K pairs as they are in the file, defective ones included: import, repair, boolean, judged by libigl's winding number; ours vs. Manifold and MeshFix + Manifold |
| [OpenScadComparison](OpenScadComparison/README.md) | clean-room `.csg` evaluator (`ExactMeshBoolean`, `ConvexHull3`) and black-box OpenSCAD (Manifold/CGAL) comparison with identical leaf tessellation |
| [BooleanInputOrder](BooleanInputOrder/README.md) | `ExactMeshBoolean` and `SolidBooleanPipeline` under reorderings of the input triangles and vertex ids, stage by stage, on procedural near-coincident plates |
| [BooleanBreeder](BooleanBreeder/README.md) | evolutionary search (MAP-Elites) for wrong results of `ExactMeshBoolean` and its rounding repair, against random scenes and the generators of the tests (#3569) |
| [BooleanVolumeGradient](BooleanVolumeGradient/README.md) | `BooleanVolumeGradient`: its cost against the boolean, `RetainClassification`, and the default path before / after the change |
| [Boolean30Prestudy](Boolean30Prestudy/README.md) | Stage profiling and measurement probes for Exact Boolean 3.0 |
| [ExactHotspotsStudy](ExactHotspotsStudy/README.md) | Research probes of [docs/research/EXACT_HOTSPOTS_STUDY_2026-11.md](https://github.com/HarmenGrosseDeters/geometry3Sharp/blob/f30fc4b172493fbbe0a9ee4e6cbbd556a96aa0eb/docs/research/EXACT_HOTSPOTS_STUDY_2026-11.md): the exact `orient3d` stage histogram, the repetition of the rounding repair's tri-tri tests, and a pair-cache spike (temporary library patch, not committed) |
| [ExactKernelCostTable](ExactKernelCostTable/README.md) | Per-operation exact-kernel cost table (#2153 item 7): `ExactPredicates` filter vs. exact, `ExactPoint3.Det3` vs. `FixedArith.Orient` by bit width, left-to-right vs. balanced rational & `BigInteger` summation, `VolumeSignFilter` vs. `VolumeSignExact`, `ExactPoint3` GCD/rounding, and `ExactInterval` |
| [ExactImprint](ExactImprint/README.md) | Cost of `ExactMeshImprint` compared to `ExactMeshBoolean` on procedural pairs |
| [ImprintSliverSweep](ImprintSliverSweep/README.md) | Unclean runs of `ExactMeshImprint` on ulp-shifted near-duplicates, per shape, axis and frame (far from the origin) (#1489) |
| [ExtremeBooleans](ExtremeBooleans/README.md) | Reproduction scripts and profiling for extreme-runtime boolean pairs |
| [LevyClassification](LevyClassification/README.md) | Phase-1 propagation classification probe for `ExactMeshBoolean` |
| [MeshMeshCutContactBenchmark](MeshMeshCutContactBenchmark/README.md) | Cost of exact contact detection in `MeshMeshCut.RefuseContact` |
| [OpenCuttingSurface](OpenCuttingSurface/README.md) | Prototype of the candidate semantics for a Difference with an open cutting surface (#1211): existing parts, sheet role, winding rules, swept tool |
| [SheetExtensionProbe](SheetExtensionProbe/README.md) | Spike of the sheet extension design: continues a sheet whose rim ends just short of the workpiece's surface to it (public API only), verifies it exactly, 35 procedural cases in 5 frames with a `selftest` exit code, mutation of the rules by hand, a mode for two mesh files |
| [PredicateComparison](PredicateComparison/README.md) | Accuracy and speed of `orient2d`, `incircle`, and `orient3d` implementations vs. exact reference |
| [SelfIntersectionBenchmark](SelfIntersectionBenchmark/README.md) | Cost of exact self-intersection checks and `Reducer.PreventSelfIntersections` |
| [CoplanarRegionClipping](CoplanarRegionClipping/README.md) | The doubling series of two coplanar fans (#1630): the old rule against `RegionClipping`, pieces and time |
| [Stage5CoplanarBenchmark](Stage5CoplanarBenchmark/README.md) | Stage 5 (4B-1) order-balanced A/B of `ArrangementLinearCoplanarPairs` (#1630): Case S, Case R (rings 61–961), and crossing spheres (`n = 30, 60, 120`) |
| [SelfIntersectionUntangle](SelfIntersectionUntangle/README.md) | Spike: a connectivity-preserving untangling prototype against `MeshRobustRepair`, the exact resolve, the solidify and the alpha wrap on procedural self-intersecting solids |
| [SnapRoundingExperiment](SnapRoundingExperiment/README.md) | Snap-rounding prototypes and quality measurements for `SAFE_ROUNDING.md` |
| [SnapRoundingAddCrossingsBenchmark](SnapRoundingAddCrossingsBenchmark/README.md) | Procedural before/after wall-time, allocation, and box-test benchmark for `SnapRounding2` constructor `SnapGrid.Pixel`/`DecomposeLong`, shared-endpoint guard, and 2D segment BVH in `AddCrossings` (#2880) |
| [SnapRoundingRouteEndpointBenchmark](SnapRoundingRouteEndpointBenchmark/README.md) | Procedural before/after wall-time, allocation, and fast-hit benchmark for `SnapRounding2` `RouteAll` endpoint-only fast paths and $O(H \log H)$ midpoint-partition `BuildPixelNode` (#2743) |
| [SolidBooleanAudit](SolidBooleanAudit/README.md) | Adversarial procedural corpus and an independent oracle (ray crossings, volumes) for an end-to-end audit of `SolidBooleanPipeline` |
| [SolidBooleanBatchUnion](SolidBooleanBatchUnion/README.md) | `SolidBooleanPipeline.BatchUnion` (`Off` vs. `Auto` vs. `ForceBatched`) across 24 procedural dense and adversarial sparse cases (`Sphere ^ PCA-OBB` degree predictor) |
| [SolidBooleanBenchmark](SolidBooleanBenchmark/README.md) | `SolidBooleanPipeline` (exact boolean + guarded reduction + contact pairing) on procedural soups |
| [NeuronSkeletonProbe](NeuronSkeletonProbe/README.md) | Research probe: SWC-style branching tubes (4° forks, 1e-6 branch gaps, loops, 45-segment trees) closed by multi-mesh and tree `ExactMeshBoolean`, `SolidBooleanPipeline`, convolution-field `MarchingCubes` and `MeshAlphaWrap`, with measured mesh clearances |
| [ProceduralSphereUnionProbe](ProceduralSphereUnionProbe/README.md) | Research probe: unions of procedural ball sets (tangency, 1e-12 gaps, cavities, helices, 12–96-ball packings) by multi-mesh and tree `ExactMeshBoolean`, `SolidBooleanPipeline`, `MarchingCubes` and `MeshAlphaWrap` |

## Repair, Alpha Wrap, Remeshing & Simplification

| Benchmark | Focus |
|---|---|
| [MeshRepairBenchmark](MeshRepairBenchmark/README.md) | `MeshAutoRepair` and `MeshRobustRepair` evaluation on Thingi10K and procedural failure cases |
| [RepairDamageStudy](RepairDamageStudy/README.md) | `MeshRobustRepair` on 40 clean Thingi10K solids with 46 kinds of known damage each: how often the right solid comes back (manual workflow `repair-damage-study.yml`) |
| [MeshAutoRepairThingi](MeshAutoRepairThingi/README.md) | Independent exact C++17 judge for `MeshAutoRepair` (`default`, `cleanup`, `cleanup_liepa`) on 100 unseen broken Thingi10K models + UTM/tiny stress (#3423) |
| [TargetedMeshRegression](TargetedMeshRegression/README.md) | Procedural cases (and runtime-only ABC inputs on a hosted runner) for Alpha Wrap, robust repair, exact Boolean, and export fidelity |
| [NotCleanBenchmark](NotCleanBenchmark/README.md) | Runtime of the checks behind `MeshRobustRepair.NotCleanReason` on large procedural meshes |
| [OpenSoupWrapBenchmark](OpenSoupWrapBenchmark/README.md) | Alpha-wrap size estimation on open inputs and `WrapMaxEstimatedTriangles` budget |
| [AlphaWrapFixStarBenchmark](AlphaWrapFixStarBenchmark/README.md) | Alpha-wrap manifold step (`fix_star`) at large box-corner stars, `MaxSteinerPoints` sweep (issue #1607) |
| [AutoRigProbe](AutoRigProbe/README.md) | Spike: joints of a humanoid figure from its surface, next to a bounding-box template (issue #3714) |
| [SmallInputWrapBenchmark](SmallInputWrapBenchmark/README.md) | Alpha-wrap fallback sizing on very small inputs (`SmallInputWrapTriangles`) |
| [LostAreaBenchmark](LostAreaBenchmark/README.md) | Cost of the `MeshRobustRepair.MeasureLostArea` report against the repair on procedural inputs |
| [LostSurfaceRun](LostSurfaceRun/README.md) | `MarkLostSurface` on real files: right results that are marked |
| [HoleFillBenchmark](HoleFillBenchmark/README.md) | Hole fillers (`SimpleHoleFiller`, `MinimalHoleFill`, `SmoothedHoleFill`, `LiepaHoleFill`) on 35 procedural holes: folds, angles, deviation from the removed surface, time |
| [HoleFillThingi](HoleFillThingi/README.md) | G2 real-data hole-filling success rates (`#3423`): `MinimalHoleFill`, `LiepaHoleFill`, `SmoothedHoleFill`, `SmoothedHoleFill(RefineAndFair)`, `BiharmonicHoleFill`, and `AutoHoleFill` on 100 unseen + 20 natural-hole Thingi10K models against an independent exact C++17 topology/intersection/shape judge |
| [MeshTrimLoopBenchmark](MeshTrimLoopBenchmark/README.md) | `MeshTrimLoop.Trim` before/after timing and output-hash parity on ~100k-triangle and ~1.5k-triangle procedural spheres (R58) |
| [CertifiedMedialAxisProbe](CertifiedMedialAxisProbe/README.md) | Why a certified lower bound on local feature size cannot replace SafeRounding's thin-solid criteria (crease witnesses, thin slabs) |
| [MedialAxisPruningSpike](MedialAxisPruningSpike/README.md) | Research track 3 spike ([#2782](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/2782), Round 4 real scans): stopped, cause understood — coverage+gap-guarded carried-flow fixes thin-wall collapse (`0/30` GSO-30, `0/50` Thingi50) and clears `<= 3x` runtime on GSO-30 (`2.96x` med), but fails matched-coverage branch reduction vs the fine `0.5x` `LengthPrune` oracle (`gm = 1.270 [1.049, 1.600]` GSO-30, `1.040 [0.958, 1.128]` noisy Thingi50; unguarded `0.749` GSO-30 with `3/30` collapses) |
| [SharpFeatureProbe](SharpFeatureProbe/README.md) | Measure-first probe for sharp-feature recovery in `MeshAlphaWrap` |
| [SolidifyBenchmark](SolidifyBenchmark/README.md) | Time and result hashes for `MeshWindingNumberSolidify` |
| [ReducerBenchmark](ReducerBenchmark/README.md) | Cost of certified deviation bounds (`Reducer.MaxDeviation`, `TriangleDeviationBounds`) and fold-over checks |
| [ReducerRemesherBaseline](ReducerRemesherBaseline/README.md) | Milestone baseline harness for `Reducer` and `Remesher` |
| [ParallelTinyLoops](ParallelTinyLoops/README.md) | Crossover of `gParallel` loops against plain loops and the inline-first Small loops (#1502), alone and with a busy thread pool |
| [RemeshBenchmark](RemeshBenchmark/README.md) | `Remesher` vs. `RemesherPro` under internal library caller settings |
| [RemeshPreventBenchmark](RemeshPreventBenchmark/README.md) | Cost and result hashes of `Remesher.PreventSelfIntersections` |
| [RemeshQualityBenchmark](RemeshQualityBenchmark/README.md) | Quality and timing impact of `Remesher.MinTriangleQuality` and `ApplySafePreset()` |
| [RestrictedDelaunaySpike](RestrictedDelaunaySpike/README.md) | Feasibility spike for restricted Delaunay certified remeshing |
| [ReferenceParts](ReferenceParts/README.md) | Functional CAD-style part suite measuring cumulative error across chained operations |
| [ConvexDecompositionBenchmark](ConvexDecompositionBenchmark/README.md) | `MeshConvexDecomposition` (#3084): Milestone-0 cut-cost probe (Option 1C vs Option 1B `ExactPlaneCut`), interleaved procedural A/B (`Mcts`/`Greedy`, `Auto`/`WorldAxes`, certified/sampled), and Thingi10K + CoACD black-box harness |
| [ConvexShapeProbe](ConvexShapeProbe/README.md) | `MeshConvexDecomposition` against CoACD on small web models, judged by shape from the two meshes alone (#4466); run by `convex-shape.yml` |

## 2D Meshing, Tetrahedral & Quad Meshing

| Benchmark | Focus |
|---|---|
| [Meshing2Benchmark](Meshing2Benchmark/README.md) | Acceptance gates, golden rows, and ALKIS/Herne corpora for `DelaunayMesh2` / `ConstrainedDelaunayMesh2` / `QualityMesh2` |
| [SnapRoundingIncrementalBenchmark](SnapRoundingIncrementalBenchmark/README.md) | Procedural before/after wall-time and allocation benchmark for `SnapRounding2` incremental SRR rounds (`r >= 2`) and 1-step adjacency skip (#2852) |
| [RealData2DBenchmark](RealData2DBenchmark/README.md) | Stratified Thingi10K 2D real-data harness (slices, silhouettes, offsets) and exact `BigInteger` oracles for `DelaunayMesh2`, `ConstrainedDelaunayMesh2`, `SnapRounding2`, and `Clipper2` |
| [StraightSkeletonBenchmark](StraightSkeletonBenchmark/README.md) | `StraightSkeleton2d` and `PolygonRoofGenerator` (`FullRoof` and `Bevel`) on 200 Thingi10K plane sections judged independently by `StraightSkeletonJudge` (J1–J5, `2^k` bit-identity, right/refused/wrong breakdown, and time per vertex count) |
| [OracleIndexPilot](OracleIndexPilot/README.md) | Certified STRtree spatial index performance for the independent 2D meshing oracle |
| [HigherMathStudy](HigherMathStudy/README.md) | Research probes of [docs/research/HIGHER_MATH_STUDY_2026-11.md](https://github.com/HarmenGrosseDeters/geometry3Sharp/blob/f30fc4b172493fbbe0a9ee4e6cbbd556a96aa0eb/docs/research/HIGHER_MATH_STUDY_2026-11.md): valuation identity on exact Boolean results, the BigInteger profile workload, triangle-soup orientation (Z2 synchronization vs the library) |
| [Meshing2HardProblems](Meshing2HardProblems/README.md) | Research spike prototypes: reference small-angle refinement rules (HP 6) and a certifying checker against the 2D meshing oracle (HP 7) |
| [OracleSourcePilot](OracleSourcePilot/README.md) | Constrained-edge source coverage diagnostics for the 2D meshing oracle |
| [TetMeshBenchmark](TetMeshBenchmark/README.md) | `MeshTetrahedralization` insertion rates, dihedral quality, size control, and crease recovery |
| [TetRealData](TetRealData/README.md) | Success rates of `MeshEnvelopeTetrahedralization`, `SurfaceTolerance` and the default tets on real models (Thingi10K, CAD parts, web models): two judges with planted faults, the lists of models, the evaluation |
| [VolumetricUntanglerBenchmark](VolumetricUntanglerBenchmark/README.md) | `VolumetricMeshUntangler` and `HexMeshQuality` / `TetMeshQuality` canaries, structured `4³`–`16³` scaling, and real-CAD HexMe / Thingi10K untangling (external corpora, no mesh files committed) |
| [TetCdtCensus](TetCdtCensus/README.md) | P4(c) step 0 census: PLC validity, input dihedral, cap faces, thin ratio and the segments / facets the Delaunay tetrahedralization of the vertices lacks (runner workflow `tet-cdt-census.yml`) |
| [TetCdtReference](TetCdtReference/README.md) | P4(c) step 1 reference (milestones 1 to 3): exact rational segment recovery, facet recovery by the classical route and by the cavity route with its own predicates and a brute-force Delaunay tetrahedralization; selftest with property checks, known results and hand mutants |
| [PolyhedralCutCellMesherBenchmark](PolyhedralCutCellMesherBenchmark/README.md) | `PolyhedralCutCellMesher` conformity, volume conservation, solver-readiness metrics, and `UniformGrid` / `AdaptiveOctree` scaling (`32^3`, `Octree5..5`, `Icosphere1` depth 4–5) |
| [CrossFieldBenchmark](CrossFieldBenchmark/README.md) | `CrossField` solve times and smoothness on procedural closed shapes |
| [QuadRemeshBenchmark](QuadRemeshBenchmark/README.md) | `CrossField`, `PositionField`, and `QuadRemesher` stage 2 quality and timing |
| [QuadFlow3BGate](QuadFlow3BGate/README.md) | Stage 3B acceptance gate measurements for `QuadRemesher.PureQuads` |
| [QuadIntegerJumps](QuadIntegerJumps/README.md) | Research spike: integer jumps on the frozen edges of the stage 3B flow of `QuadRemesher.PureQuads` (relaxed bi-directed flow), against the gate runs |
| [QuadRemeshSpike](QuadRemeshSpike/README.md) | Early feasibility prototype for quad remeshing |
| [QuadSeamlessSeedSpike](QuadSeamlessSeedSpike/README.md) | Upper bound of a seamless-parametrization seed (cone metric, two scales) for `PositionField` and `QuadRemesher` |
| [FilletDetection](FilletDetection/README.md) | Research spike: fillet detectors (curvature, DeFillet's Voronoi rolling balls, medial balls) and sharp-edge reconstruction on procedural filleted CAD solids with a known answer |
| [QuadSheafObstruction](QuadSheafObstruction/README.md) | Research spike: sheaf-Laplacian and area-invariant diagnostics of the stage 3B fallbacks of `QuadRemesher.PureQuads` |
| [QuadFlow3BSat](QuadFlow3BSat/README.md) | Research spike: the local SAT instances of the stage 3B repair decided by a clause-learning solver (search or problem), DIMACS dump of the obstructions |

## Contouring, Offsets, Lofting & Lattices

| Benchmark | Focus |
|---|---|
| [MarchingCubesBenchmark](MarchingCubesBenchmark/README.md) | Deterministic ordered slab batching performance for `MarchingCubes` |
| [DualContouringHermite](DualContouringHermite/README.md) | Surface accuracy and evaluation cost of `DualContouring.ExactHermite` |
| [DualContouringIntersections](DualContouringIntersections/README.md) | Intersection-free dual contouring evaluation and upper-bound checks |
| [DualContouringSimplification](DualContouringSimplification/README.md) | Adaptive octree simplification triangle count vs. error for `DualContouring` |
| [ContouringCertificate](ContouringCertificate/README.md) | Stage 1–3 topology certification evaluation for contouring |
| [ContouringSmoothCertificate](ContouringSmoothCertificate/README.md) | Cost and yield of the internal topology certificate for contours of smooth implicit fields (capped TPMS functions) |
| [ContouringSubgridProbe](ContouringSubgridProbe/README.md) | Upper bounds for sharp features from distance grids, walls thinner than a cell (subgrid marching tetrahedra) and a subdivision certificate |
| [ContouringIsotopySubdivision](ContouringIsotopySubdivision/README.md) | A subdivision isotopy certificate (C0 / C1 cells, outward-rounded intervals) for `DualContouring` of implicit fields, against Theorem 5's cell test and the class P certificate |
| [ContouringTopology](ContouringTopology/README.md) | Upper-bound study for contouring topology guarantees |
| [BranchingTubeProbe](BranchingTubeProbe/README.md) | Research probe: genus of a tapered branching-tube fixture with a `1/8` or `1/128` tip gap under aligned and shifted `MarchingCubes`, strict `ExactMeshBoolean` and `MeshAlphaWrap`, with `NotCleanReason` per result |
| [MeshOffsetBenchmark](MeshOffsetBenchmark/README.md) | `MeshOffset` certified band accuracy and timing vs. SDF Marching Cubes |
| [MeshOffsetLargerCells](MeshOffsetLargerCells/README.md) | `MeshOffset` with and without larger cells where the surface is flat (`LargerCells`): time, memory, triangles, certificate |
| [ContourLoftBenchmark](ContourLoftBenchmark/README.md) | Scaling and quality of `ContourLoft` and `ContourLoftStack` |
| [TpmsLattice](TpmsLattice/README.md) | Stage timings for `TpmsLattice` (gyroid, Schwarz P/D, Neovius, I-WP, Lidinoid) |

## Geodesics, Parameterization & Deformation

| Benchmark | Focus |
|---|---|
| [IntrinsicBenchmark](IntrinsicBenchmark/README.md) | `IntrinsicTriangulation`, `MeshGeodesicDistance`, and `VectorHeatMethod` timings and accuracy |
| [IntrBox3Benchmark](IntrBox3Benchmark/README.md) | Ray, line and segment against box classes (exact decision) and the `DMeshAABBTree3` / `DCurve3BoxTree` ray queries that call them, before and after |
| [ExactToDoubleBenchmark](ExactToDoubleBenchmark/README.md) | `ExactPoint3.ToDouble` (num / den * 2^e, correctly rounded since #1410) in isolation and `ExactPoint3.ToVector3d`, ns per call, before and after |
| [IntrinsicIntegerCoordinates](IntrinsicIntegerCoordinates/README.md) | Research spike: integer (normal) coordinates against the traced common subdivision of `IntrinsicTriangulation` |
| [GeodesicOracleBenchmark](GeodesicOracleBenchmark/README.md) | Window counts, interval width, and timing of `ExactMeshGeodesicDistance` and `PolyhedralGeodesicDistance` |
| [GeodesicJudgeThingi](GeodesicJudgeThingi/README.md) | `PolyhedralGeodesicDistance` on random Thingi10K models against an independent judge in 113-bit numbers: distances, nearest sources, paths, refusals (#3930) |
| [ParameterizationBenchmark](ParameterizationBenchmark/README.md) | Timings and distortion metrics for LSCM, BFF, ARAP, SLIM, and Tutte parameterizations |
| [PointCloudSurfaceBenchmark](PointCloudSurfaceBenchmark/README.md) | `PointCloudSurface` on a Fibonacci sphere: time, grid nodes, winding-number evaluations and a mesh hash; #1842 before/after (every grid node remembered) |
| [Remesh2Reference](Remesh2Reference/README.md) | Remesh 2.0 step 0 (#2229): `Reducer` / `Remesher` against meshoptimizer and the PMP library (black boxes, built on a runner), judged by one oracle (clean, self-intersections, angles, certified Hausdorff, time) |
| [UVAtlasBenchmark](UVAtlasBenchmark/README.md) | `UVAtlasGenerator` quality, packing efficiency, and comparison with `xatlas` |
| [MeshLayoutBenchmark](MeshLayoutBenchmark/README.md) | `MeshLayoutOptimizer` (Forsyth 2006) before/after ACMR, ATVR, and runtime on 50k and 200k procedural spheres |
| [SortedSetReplacementBenchmark](SortedSetReplacementBenchmark/README.md) | end-to-end timing of the sizing field, disc cut, geodesic path and remesher band passes after their `SortedSet`s became heaps and bit arrays |
| [ArapClearanceGuardProbe](ArapClearanceGuardProbe/README.md) | Spike: per-vertex clearance bound as intersection guard for ARAP drags vs a sweep per frame (research track 4) |
| [ArapDeformationBenchmark](ArapDeformationBenchmark/README.md) | `ArapMeshDeformer` convergence and runtime on procedural grids |
| [ArapDeformationProbe](ArapDeformationProbe/README.md) | Micro-probe for ARAP covariance SVD building blocks |
| `ArapIncrementalTwist` | Incremental twist stress test for `ArapMeshDeformer` (`Program.cs`) |
| [BiharmonicDeformationBenchmark](BiharmonicDeformationBenchmark/README.md) | `BiharmonicMeshDeformer` runtime and accuracy on procedural grids |

## Spatial Queries, Terrain, 2D Polygons, Solvers & Core

| Benchmark | Focus |
|---|---|
| [BatchQueryBenchmark](BatchQueryBenchmark/README.md) | Throughput of `MeshBatchQueries` (rays, nearest points, inside tests) |
| [RayQueryBenchmark](RayQueryBenchmark/README.md) | Per-ray timing of `DMeshAABBTree3.FindNearestHitTriangle` and exact `IsInside` |
| [WallThicknessBenchmark](WallThicknessBenchmark/README.md) | `MeshWallThickness` (Ray, InscribedSphere) time and allocated bytes, and a bare `NextBoxF` against `NextBoxDF` traversal of `DMeshAABBTree3`; before/after the float box conversion stopped allocating |
| [ExactWindingBenchmark](ExactWindingBenchmark/README.md) | Before/after build, query, and grid timings of `ExactWindingCache` (`DMeshAABBTree3.WindingNumber` & `MeshWindingNumberGrid`) |
| [ExperimentalRealData](ExperimentalRealData/README.md) | Success rates of experimental classes (terrain tiles, building pads, overhangs, subdivision, layout, nesting, tangents, glTF materials, Godot data) on real data, with own judges |
| [FastWindingCacheBenchmark](FastWindingCacheBenchmark/README.md) | Cache build and query timing for `DMeshAABBTree3.FastWindingNumber` |
| [SpatialQueryBruteForce](SpatialQueryBruteForce/README.md) | Trees, quadtrees, hash grids and hull against brute force on Thingi10K, with times |
| [FlatNearestBenchmark](FlatNearestBenchmark/README.md) | Flat box/corner array experiment for `DMeshAABBTree3.FindNearestTriangle`, `MeshOffset`, and `Remesher` projection (#3369) |
| [PlaneCutThingi](PlaneCutThingi/README.md) | `MeshPlaneCut` and `SolidPlaneCut` on random Thingi10K files, each half judged by defects, volume and inside/outside points (manual workflow `plane-cut-thingi.yml`) |
| [WindingAgreementThingi](WindingAgreementThingi/README.md) | `FastWindingNumber` (beta 1.5 and 2.0) against the exact `WindingNumber` on seeded Thingi10K samples (clean and self-intersecting): inside/outside mismatch rates by point class and distance to the surface (manual workflow `winding-agreement-thingi.yml`) |
| [HausdorffBenchmark](HausdorffBenchmark/README.md) | `MeshHausdorffDistance` default vs. certified upper bounds |
| [CcdBenchmark](CcdBenchmark/README.md) | `ContinuousCollision` and `MeshSweepCollision` throughput and interval-path scaling |
| [CollisionThingi](CollisionThingi/README.md) | Group B real-data success rates (`#3423`): `MeshSweepCollision` (conservative and `ExactCertification`), `ContinuousCollision` (`MinSeparation = 0` and `1e-3`), and `ExactContinuousCollision` on 100 unseen + 20 stress Thingi10K pairs against an independent exact/bounded algebraic judge |
| [QuadtreeBenchmark](QuadtreeBenchmark/README.md) | `LooseQuadtree2d` / `PointQuadtree2d` / `SegmentQuadtree2d` / `TriangleQuadtree2d` queries |
| [TerrainBenchmark](TerrainBenchmark/README.md) | Terrain slope design, DGM-to-TIN, offsets, safety lines, and cell volumes on open geodata |
| [TerrainSlopesAndBasins](TerrainSlopesAndBasins/README.md) | Independent C++17 judge (sublevel-set merge tree + 2D Sutherland–Hodgman exact overlay) for `TerrainBasins` and `TerrainSlopeDesign` on 100 unseen NRW DGM1 tiles + flat/UTM stress (#3423, Group C) |
| [TerrainScatteredTinBench](TerrainScatteredTinBench/README.md) | `TerrainScatteredTIN` (#2973) vs cell-mean / local-plane grid TINs and `TerrainDualContouring` up to 1M points, checked by an independent exact `Orient2d` + `BigInteger` oracle |
| [TerrainDigBenchmark](TerrainDigBenchmark/README.md) | Terrain cuts as a real-data class for `ExactMeshBoolean`: the lignite demo's excavator cuts replayed on the NRW DGM1 Hambach block, per-cut phase table (library phases, pairs, view update) |
| [TerrainTileDigBenchmark](TerrainTileDigBenchmark/README.md) | Interleaved `TerrainTilePyramid.Compute()` vs incremental `UpdateRegion(...)` for `16×16` digs on a `2049×2049` procedural terrain, verifying bit-identical output |
| [TerrainSafetySlope](TerrainSafetySlope/README.md) | Safety lines on steep ramps: the longest-first refinement against the queue order, and the certificate's work budget (#2044) |
| [PathSectionBench](PathSectionBench/README.md) | `PathSection` (#3923): procedural exact-judge verification, `20k–320k` scaling before/after `g3.DoubleWord` ratio filter, and real-data runner for USGS 3DEP DEM windows and web `.glb` models |
| [PolygonStatisticsBench](PolygonStatisticsBench/README.md) | `TerrainPolygonStatistics`: areas, heights and integrals in plan polygons, checked by `tools/PolygonStatisticsJudge` on generated and real terrain windows, with time and expected time |
| [Clipper2Benchmark](Clipper2Benchmark/README.md) | 2D polygon offsets and booleans via `addons/geometry3Sharp.Clipper2` |
| [Clipper64ReuseBenchmark](Clipper64ReuseBenchmark/README.md) | Procedural before/after wall-time and allocation benchmark for `[ThreadStatic] Clipper64` reuse in `Clipper2Polygons` (#2845) |
| [SparseCholeskyBenchmark](SparseCholeskyBenchmark/README.md) | `SparseCholesky` AMD ordering, symbolic/numeric factorization, and solve timings |
| [SparseSquareBenchmark](SparseSquareBenchmark/README.md) | `SymmetricSparseMatrix.Square` / `Multiply` timings and the product bits of repeated runs |
| [MultiscaleCholeskyProbe](MultiscaleCholeskyProbe/README.md) | Research spike: multiscale incomplete Cholesky, FSAI and approximate elimination as PCG preconditioners against the direct `SparseCholesky` |
| [PddProbe](PddProbe/README.md) | Research probe: Pointwise Distance Distributions (kNN rows, AMD, column W1, exact EMD) against D2 and PCA baselines for near-duplicates, retrieval and lattice periods (verdict: stop) |
| [CoreMathBenchmark](CoreMathBenchmark/README.md) | Cost of correctly rounded `g3.CoreMathPort.CoreMath` elementary functions |
| [FastWindingAtan2Benchmark](FastWindingAtan2Benchmark/README.md) | End-to-end cost of the correctly rounded `CoreMath.Atan2` in `TriSolidAngle` (repair, solidify, winding-number boolean) |
| [BoxContainBenchmark](BoxContainBenchmark/README.md) | Throughput micro-benchmark for `AxisAlignedBox3d.Contain` |
| [MinkowskiSumBenchmark](MinkowskiSumBenchmark/README.md) | Exact 3D Minkowski sum (`ExactMeshMinkowskiSum`) canaries, support & membership oracles, and Thingi10K `SingleArrangement` vs Morton `HierarchicalTree` A/B (#3077) |
| [MinkowskiConvolutionSpike](MinkowskiConvolutionSpike/README.md) | Docs/bench spike record (Round 3, #3077; `RationalMesh` hook archived on `g3/exact-arrangement-rational-hook-archive`): **`stopped; kill-rule causes diagnosed (not confirmed by a fix); side-swap root cause not isolated`** (`1601406.stl` `34.56 s` at `3a3eee81`; `12/14` clean Suite 1, `23/26` overall; Path 2b ratios non-interleaved ref) |
| [GridIndexerBenchmark](GridIndexerBenchmark/README.md) | Throughput probe for `ShiftGridIndexer3.ToGrid` |
| [LongHashAudit](LongHashAudit/README.md) | Hash collision and distribution audit for `long`-keyed tables outside booleans |
| [TextFormatBenchmark](TextFormatBenchmark/README.md) | Coordinate formatting throughput of `MeshIOUtil.FormatDouble` / `FormatFloat` (`ShortestDecimal`) |
| [BulkBufferBenchmark](BulkBufferBenchmark/README.md) | Interleaved wall time and allocations for `DMesh3Buffers` bulk import, compact export, span copy, and triangle soup export vs. per-element loops |
| [FileWritersAnd3mfImport](FileWritersAnd3mfImport/README.md) | Real-data success rates (Group A, #3423): all 9 `StandardMeshWriter` formats on 100 unseen Thingi10K models + 20×4 far/small stress group, and `ThreeMFReader` on 100 unseen permissive `.3mf` files, judged independently via `trimesh` (MIT) and `lib3mf` (BSD-2-Clause) |

## Cross-Runtime, Verification & Shared Helpers

| Directory | Focus |
|---|---|
| [net48-compare](net48-compare/README.md) | Side-by-side runtime comparison of `.NET Framework 4.8` vs. `.NET 10.0` |
| [MetamorphicFalsification](MetamorphicFalsification/README.md) | Metamorphic relation falsification runs over core geometry operations |
| [MetamorphicBugHunt](MetamorphicBugHunt/README.md) | Metamorphic relations and operation chains (Boolean, repair, remesh, tet, wrap, contouring, 2D mesher; second hunt: `PassageWrap`, feature pass, quad, `TpmsLattice`, `ContourLoft`, readers and writers, geodesics, intrinsic triangulation) on procedural inputs with independent checks of every Success |
| [MagnitudeRobustness](MagnitudeRobustness/README.md) | Probes of the magnitude study: geodesic and intrinsic classes and `DualContouring` at 2^e, root-cause expressions, an exact prescaling wrapper and its cost |
| [TopologyOwnershipProbe](TopologyOwnershipProbe/README.md) | Ordered winding landmarks vs. Betti numbers and shell volumes as a check of where a cavity ends up after a Boolean or forced repair |
| [SheetQueryCheck](SheetQueryCheck/README.md) | `MeshSheetQuery2d` (#3981): exact-fraction judge of the answers, used by the module `sheets` of RealDataModulesThingi, with the pilot numbers |
| [WrapAccuracyProbe](WrapAccuracyProbe/README.md) | Spike: snap back of the alpha wrap onto the input under exact checks and "wrap only the gaps" for solids with holes (procedural and Thingi10K, no mesh files committed) |
| `Shared` | Shared evaluation helpers (`FidelityFields.cs`, `UvEvaluation.cs`) reused by benchmarks and tests |
