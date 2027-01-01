# Open topics

The open issues of geometry3Sharp by area, one line each, as of 2026-12-31 (Berlin). The issue holds the state and the
numbers. A session that opens or closes an issue updates its line here. The earlier board, with its history per topic, is
[at 4d423f74](https://github.com/HarmenGrosseDeters/geometry3Sharp/blob/4d423f74f/docs/internal/OPEN_TOPICS.md).
The plan for the current week is in [plans/](plans/week-2026-12-28.md).

## Exact booleans

- #3982 ExactMeshPartition: success rate on real solids, causes of failures, missing outputs
- #3736 Exact boolean takes 33 s for 8,652 and 228 triangles (web pair 301)
- #2751 Boolean package: open items handed over from #1774 and the net48 limb-kernel port (#929)
- #1047 20 s rule: ExactMeshBoolean on Thingi10K 42327 with its rotated copy takes 18 to 26 s per operation; the time ...
- #4397 Partition: a contact along a side that the rounding made is reported as clean
- #4547 Options to finish: ExactMeshBoolean.RoundingRetryOrders and RoundingConflictSearch
- #4496 Option to finish: SolidBooleanPipeline.BatchUnion
- #4682 ExactMeshBoolean: collapsing a tiny box's bump drags a unit face into a tent/pit (FixedVertexF prefers input ...

## Repair

- #3719 MeshRobustRepair: Solidify fills narrow gaps and closes open shells with a false lid, without a mark in ...
- #3693 20 s rule: MeshRobustRepair takes 26-29 s on 312-600 triangles stored twice (a wrap that is thrown away)
- #3494 Repair: alpha wrap reports success although it is only a thin skin (up to 98 % of the solid missing)
- #2431 20 s rule: MeshRobustRepair exact path 21-45 s on 0.4-1M triangle inputs; exact.check 19-23 s with ...
- #2429 20 s rule: MeshRobustRepair solidify stage takes 13-25 s on 702-2316 triangle inputs, up to 143 s on 48k ...
- #2359 20 s rule: MeshRobustRepair exact.resolve takes 2-2.3 h on rotated 719k-triangle inputs, then is rejected ...
- #2221 Repair 2.0: MeshRobustRepair speed and frame invariance (step 0: baseline, upper bounds, literature)
- #4191 SmoothedHoleFill: the smoothing undoes OffsetDistance almost completely
- #4388 MeshRobustRepair refuses a right result for a body inside a solid with cracks
- #4386 MeshRobustRepair: a small far part comes out flat and is accepted without a mark
- #4497 Options to finish or drop: repair checks without a passed test
- #4494 Option to finish: MeshRobustRepair.KeepExactOnLoss
- #4467 Experiment registration: run the two orientation readings of MeshRobustRepair side by side
- #4425 20 s rule: MeshRobustRepair takes 30 s to 3 minutes on three web files (exact winding numbers when sorting lost ...
- #4630 MeshRobustRepair.PartsChanged misses plates pressed flat and some shortened blocks
- #4679 MeshAutoRepair: fill_any_holes caps outer and inner rims of a disk with through-holes independently, sealing the ...
- #4680 MeshRobustRepair: WeldedOriented (0.01 * edge) collapses thin walls and cavities in the reference, so Repair ...
- #4681 MeshRobustRepair: AlphaWrap fallback balloons a thin wafer (0.001) to 514x thickness (807x volume) with ...
- #4684 Alpha wrap loss mark: seams between touching parts as a rule of their own (after the beta)
- #4696 MeshSlicer: IsRingInsideRing nests identical duplicate rings as holes using rounded midpoints (0.5*(a+b))
- #4698 MeshRobustRepair: majority-area OrientComponents + nonzero rule silently hollows out nested solid (two-box case)
- #4699 MeshAutoRepair: TurnCavitiesBack + OrientComponents silently hollows out nested solid (two-box case)
- #4711 MeshRobustRepair: output 12 to 23 times the input's triangles; Solidify leaves hundreds of specks
- #4731 MeshRobustRepair speed (300 web models, 24af8443): 64 slow on 1T (57 >= 20 s on 4C), uncancelled put_walls_back ...
- #4734 MeshRobustRepair: false mark UnclearHollowSpace on a hollow block stored inside out with a doubled shell

## Offsets

- #3201 MeshOffset: 0.005 runtime tail (grid density, 218/299 Inward & 240/300 Outward >= 20 s; split out of K4)
- #3147 MeshOffset inward by a small wall on thin parts: 28-120 s and millions of triangles (PrintPrep fallback)
- #3134 Offset real-data census on Thingi10K at PrintPrep distances (MeshOffset & MeshMiteredOffset)
- #2623 MeshOffset on Thingi10K: 15 % of the cases are band-uncertified (89 of 514)
- #1806 MeshMiteredOffset speed: thin parts and flat terrain take about 15 times the achievable time (parked)
- #4498 Options to finish or drop: MeshOffset.LargerCells and SheetExtension
- #4495 Option to finish: MeshMiteredOffset.RepairRetryOrders
- #4492 Option to finish: MeshOffset.RefineUncertified and FallbackToFinerCell
- #4477 MeshMiteredOffset: single corner polyhedron dropped at MiterLimit &lt;= 16.0 (235279) + 1224387 clean_models.csv ...
- #4700 MeshOffset: OverlapsItself uses OrientationModes.AreaMajority on inconsistent closed inputs
- #4708 Alpha wrap: use the measured loss to choose alpha inside the library, refine only where detail is missed (after ...

## Terrain

- #2971 Terrain routing: no grade-limited geodesic (surface-shortest path violates 6-10 degree limits by 8-54 degrees)
- #4480 GeoTiffReader returns positions in degrees without saying so; terrain tools then give nonsense
- #4635 Stage 0: Tiled multi-LOD terrain — prior art, design, predictions & checks

## Meshing, remeshing and reduction

- #3297 Tet meshing: follow the input with far fewer tets (successor of #2736)
- #3308 QuadRemesher: the second try of the default check takes up to 58 s on one input (20 s rule)
- #2964 MeshTetrahedralization: thin slab (seam) gets 15 % volume drift and 9 m boundary deviation at default alpha, ...
- #2535 QuadRemesher on Thingi10K: 14 % success on 850 closed clean models at 0.04 (first corpus run)
- #2229 Remesh 2.0: clean safe remeshing and reduction against meshoptimizer and PMP (step 0: baseline, reference ...
- #4171 Over 20 s: guarded remesh with crossings (43 s at 79k triangles) and Reducer with a two-sided limit (25 s at 353k)
- #4580 Remesher normal-flip guard and two projection targets: faults with non-default options
- #4520 Reducer and Remesher lose volume at low triangle counts
- #4640 TpmsLattice: Ok result with loose parts, nothing reports them
- #4646 TpmsLattice: two-level fallback can replace a sound wall (follow-ups of #4521)
- #4647 MeshWallThickness (option InscribedSphere, not default ShapeDiameter): convex 90° edges read 0.67 mm on 3 mm fins ...
- #4648 Part 3: FEA check of default wrap-free tet meshes (heat & strength with scikit-fem)
- #4655 MeshEnvelopeTetrahedralization: interior element size control without alpha wrap (after the beta)
- #4671 Reducer: edges at bowtie vertices and at vertices with a twin are ranked by a point the collapse does not use
- #4683 AutoHoleFill filled 0 of 65 loops across 6 Thingi10K STLs (plus SmoothedHoleFill mismatch & Debug.Assert)
- #4689 Remesher default-settings hunt: 40 web models (rows 7600–7999) vs PMP
- #4727 UVAtlasGenerator vs xatlas after #4533/#4637: runtime (6.2x), seams (+31%), charts (+25%), and MaxCharts
- #4729 Tets: a damaged shell is refused although both directions give the same solid (touching parts, body in a hollow)
- #4739 TpmsLattice: a small domain body can end up empty without a message

## Other modules

- #3426 PointCloudSurface refuses thin walls and scan-like clouds (AmbiguousOrientation)
- #3714 Automatic bones and skin weights for humanoid figures (pre-registration)
- #3248 PrintPrep: more than 90 % of Thingi10K printable
- #3130 MeshConvexDecomposition: diagnose 35/100 Thingi10K models exceeding 20 s (profile before fixing)
- #3128 ExactMeshSweptVolume with a turning tool (`Poses`, experimental): success rate on a random sample of real tools (9 web models on 2026-12-31: 7 work, 1 cannot be repaired, 1 is above the hull limit); tools above 6,000 triangles over 20 s
- #4136 MeshSheetExtension: a sheet curved towards its rim is treated as flat (grazing exits accepted)
- #4205 UV atlas takes 340 s on a 77,000-triangle model: SLIM on every folded chart in every split round
- #4351 Data layout and allocations: where the time goes
- #4577 SLIM: a better start map for cut models, where today's maps are flip-free but unusably distorted (after the beta)
- #4570 ExactMeshSweptVolume at defaults: out of memory on a clean 181k-triangle model, 11 of 30 large models over 20 s
- #4500 Options to label experimental: wrap features without a success rate
- #4634 Textures onto changed meshes (Stage 0 audit and pre-registration)
- #4656 IO: export TetMesh3 to VTK unstructured grid (after the beta)
- #4669 Point clouds: choose between wrap and bypass by blocked sight lines
- #4710 MeshConvexDecomposition: fails on 8 of 35 small web models where CoACD finishes (no-overlap rule, large repaired ...
- #4733 Texture bake counts texels as certain where coloured source layers lie on each other

## Tests, bug hunt and checks

- #3968 Quick test selection skips the RobustRepair test classes for a change in MeshRobustRepair
- #1786 Stabilisation phase: dogfood scenarios, pipeline fuzzer, contract audit
- #929 [local] net48 vs net10 runtime comparison: booleans and alpha wrap, then re-measure the net10-only and ...
- #4098 Release rates: repair and file formats on random real files (registration and results)
- #4614 Bug-hunt leftovers outside the core features (look again 11 January)
- #4565 CI workflow comments point at moved or removed documents (owner edit)
- #4466 Core quality bars: the larger runs (registration and results)
- #4431 Runtime watch: outliers
- #4631 Options to finish: five kept settings without a test so far
- #4691 Say why a call failed and honour a cancel: gaps left after #4653 and #4654
- #4752 Release workflow: tag check in publish must not treat an error as "no tag"

## Demos

- #3000 Lignite demo stress test: reality, adversarial cuts, frame invariance (pre-registration)
- #2291 Demos: library options not exposed
- #4597 Lignite demo: cut pieces grow and digging gets slower (since about 18 December)

## Decided against (not to be revived without a new decision)

Walk on stars; hexahedra until a user has a tolerance; quads (paused); medial axis; the fragment puzzle; 90 % on web models
and rules for single groups of files; closing small rims (#3770); ChooseReadingFirst (#3806); clean-up around changes
(#3957); booleans twice as fast; a new thin-part method for MiteredOffset (#1806); exact cut halves from one partition (not
now); a local frame as default for slope design; a list of known failures in CI. Parked items that have no issue are only in the
old board linked above.

## For the next major version

Changes that break the API of 1.0.324. They wait for a major version, which the owner decides.

- Remove `QueryTuple2d`, an unused copy of `Query2d` for three points (marked `[Obsolete]`; case 9 of #4018)
