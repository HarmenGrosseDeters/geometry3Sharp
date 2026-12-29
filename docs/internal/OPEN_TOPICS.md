# Open topics

The open issues of geometry3Sharp by area, one line each, as of 2026-12-28 (Berlin). The issue holds the state and the
numbers. A session that opens or closes an issue updates its line here. The earlier board, with its history per topic, is
[at 4d423f74](https://github.com/HarmenGrosseDeters/geometry3Sharp/blob/4d423f74f/docs/internal/OPEN_TOPICS.md).
The plan for the current week is in [plans/](plans/week-2026-12-28.md).

## Exact booleans

- #3569 Experiment: breed test cases that break the exact Boolean (evolutionary search against random)
- #3983 Source ids: tell which input triangle every output triangle comes from, in one form across operations
- #3982 ExactMeshPartition: success rate on real solids, causes of failures, missing outputs
- #3736 Exact boolean takes 33 s for 8,652 and 228 triangles (web pair 301)
- #3669 Union of two solids touching at a vertex of high valence is quadratic, out of memory at 32,000 sides
- #3379 ExactMeshBoolean: rounding can push touching parts through each other at a shared edge, RoundingClean stays ...
- #2751 Boolean package: open items handed over from #1774 and the net48 limb-kernel port (#929)
- #1047 20 s rule: ExactMeshBoolean on Thingi10K 42327 with its rotated copy takes 18 to 26 s per operation; the time ...
- #3913 G8: Can the last unclean rounded results be cured? (proof-first study and pre-registration)
- #4407 SolidPlaneCut: the exact way gives the two halves cut faces that nearly coincide (slow partitions of the pieces)
- #4397 Partition: a contact along a side that the rounding made is reported as clean

## Repair

- #3733 Repair: notice a wrong shape without knowing the right one (test of new checks)
- #3719 MeshRobustRepair: Solidify fills narrow gaps and closes open shells with a false lid, without a mark in ...
- #3693 20 s rule: MeshRobustRepair takes 26-29 s on 312-600 triangles stored twice (a wrap that is thrown away)
- #3494 Repair: alpha wrap reports success although it is only a thin skin (up to 98 % of the solid missing)
- #3195 Repair fidelity: model 888456 keeps Hausdorff 0.0144 after ExactResolve
- #2431 20 s rule: MeshRobustRepair exact path 21-45 s on 0.4-1M triangle inputs; exact.check 19-23 s with ...
- #2429 20 s rule: MeshRobustRepair solidify stage takes 13-25 s on 702-2316 triangle inputs, up to 143 s on 48k ...
- #2359 20 s rule: MeshRobustRepair exact.resolve takes 2-2.3 h on rotated 719k-triangle inputs, then is rejected ...
- #2230 20 s rule: box-tree self-joins quadratic on fan-capped cylinders (128k triangles: pipeline 194 s, ...
- #2221 Repair 2.0: MeshRobustRepair speed and frame invariance (step 0: baseline, upper bounds, literature)
- #4191 SmoothedHoleFill: the smoothing undoes OffsetDistance almost completely
- #4178 SmoothedHoleFill: Apply() is true though remeshing the surroundings tore the surface open
- #4400 20 s rule: MeshRobustRepair takes 70 s for 1,000 small cracked boxes (part_solid asks the exact winding number)
- #4388 MeshRobustRepair refuses a right result for a body inside a solid with cracks
- #4386 MeshRobustRepair: a small far part comes out flat and is accepted without a mark
- #4322 20 s rule: four MeshRobustRepair tests take 10 to 30 s alone (two are single library calls above 20 s)

## Offsets

- #3201 MeshOffset: 0.005 runtime tail (grid density, 218/299 Inward & 240/300 Outward >= 20 s; split out of K4)
- #3147 MeshOffset inward by a small wall on thin parts: 28-120 s and millions of triangles (PrintPrep fallback)
- #3134 Offset real-data census on Thingi10K at PrintPrep distances (MeshOffset & MeshMiteredOffset)
- #2623 MeshOffset on Thingi10K: 15 % of the cases are band-uncertified (89 of 514)
- #1806 MeshMiteredOffset speed: thin parts and flat terrain take about 15 times the achievable time (parked)

## Terrain

- #3852 Later: route search with a slope limit on a height grid (from the lignite demo)
- #2971 Terrain routing: no grade-limited geodesic (surface-shortest path violates 6-10 degree limits by 8-54 degrees)
- #4103 TerrainPolygonStatistics: many thin slanted holes are several times slower than expected

## Meshing, remeshing and reduction

- #4024 ConstrainedDelaunayMesh2: quadratic time on a sheared comb (64,000 corners: 67 s)
- #4081 SmoothedHoleFill: 71 s on a rim of 374 short edges, six remeshed fills are thrown away for a few triangles at ...
- #4071 MarchingCubes evaluates the field four times per grid point (MarchingCubesPro: once)
- #3297 Tet meshing: follow the input with far fewer tets (successor of #2736)
- #3308 QuadRemesher: the second try of the default check takes up to 58 s on one input (20 s rule)
- #2964 MeshTetrahedralization: thin slab (seam) gets 15 % volume drift and 9 m boundary deviation at default alpha, ...
- #2535 QuadRemesher on Thingi10K: 14 % success on 850 closed clean models at 0.04 (first corpus run)
- #2229 Remesh 2.0: clean safe remeshing and reduction against meshoptimizer and PMP (step 0: baseline, reference ...
- #3190 VolumetricMeshUntangler: >20 s on 165k-170k boundary-locked hex meshes (50881, 636816)
- #3092 [Parked] Hex meshing Stage 0 (Option B octree-dual): pre-registered design, canaries, and HexMe + Thingi10K ...
- #4200 Reducer: the projection can leave a small part on the wrong side of the surface
- #4171 Over 20 s: guarded remesh with crossings (43 s at 79k triangles) and Reducer with a two-sided limit (25 s at 353k)

## Other modules

- #4050 Checks for crossing triangles are quadratic for many long thin turned triangles
- #3426 PointCloudSurface refuses thin walls and scan-like clouds (AmbiguousOrientation)
- #3366 Plane cut: a closed, right solid or an honest failure (class map, registration, results)
- #3739 SolidFracture: rough break faces
- #3714 Automatic bones and skin weights for humanoid figures (pre-registration)
- #3248 PrintPrep: more than 90 % of Thingi10K printable
- #3204 Lignite feature integration: exact collision, convex proxies, Minkowski, swept volume, mitered offset ...
- #3130 MeshConvexDecomposition: diagnose 35/100 Thingi10K models exceeding 20 s (profile before fixing)
- #3128 ExactMeshSweptVolume (PR 2): 6-DOF rotation real-data & canary pre-registration
- #3084 Approximate convex decomposition (MeshConvexDecomposition): design and pre-registered Thingi10K vs CoACD ...
- #2782 Research track 3 (pre-registration): robust medial axis / skeleton pruning by carried volume and flow
- #4136 MeshSheetExtension: a sheet curved towards its rim is treated as flat (grazing exits accepted)
- #4215 MeshPrincipalCurvature: no valid vertex on a closed mesh in a tiny frame far from the origin (seed 1603550)
- #4205 UV atlas takes 340 s on a 77,000-triangle model: SLIM on every folded chart in every split round
- #4351 Data layout and allocations: where the time goes

## Tests, bug hunt and checks

- #4018 Duplicate code: twins that miss each other's fixes (9 cases)
- #3555 Silent-error search: modules without a real-data rate
- #3968 Quick test selection skips the RobustRepair test classes for a change in MeshRobustRepair
- #3954 Bug hunt (curve, spatial, intersection, EdgeLoop): files 1-12 done (78 red tests), files 13-17 unread
- #3947 Bug hunt (math module, lane G2): 11 of 22 files completed (129 red tests)
- #3930 Bug hunt waves: rules, file lists and who takes what
- #3926 BugHuntG4: containers, grids, serialization and small mesh helpers (19 classes)
- #3916 Bug hunt G5 (Wave 1): 15 files in distance/ and intersection/ (93 confirmed bugs, 38 open-contract)
- #3900 Study: run only the tests a change can affect (measurement, no CI change)
- #3898 Bug hunt class by class: pilot on 20 little-reviewed classes (pre-registration)
- #3849 Test quality: would the unit tests notice a wrong result?
- #3138 OpenSCAD comparison (Manifold & CGAL): pre-registered 50-model benchmark and .csg evaluator
- #1786 Stabilisation phase: dogfood scenarios, pipeline fuzzer, contract audit
- #929 [local] net48 vs net10 runtime comparison: booleans and alpha wrap, then re-measure the net10-only and ...
- #4098 Release rates: repair and file formats on random real files (registration and results)
- #4289 Sorting of the 19 feature pull requests 4263 to 4281 (triage, not a review)

## Demos

- #3922 Dogfooding: PrintSplit
- #3603 Lignite demo: click-to-drive routes ignore sideways tilt
- #3600 LigniteDesktop: the end walls of an excavator sweep are cut vertical
- #3191 Lignite demo: three parked dump-plan and travel problems after concept C
- #3042 Lignite demo: spreader items carried over from #2898 and parked batched atlas draw (#2947)
- #3000 Lignite demo stress test: reality, adversarial cuts, frame invariance (pre-registration)
- #2960 Lignite demo as real-use stress test: pre-registration (geology volumes, geodesic roads, 2D planning, ARAP)
- #2291 Demos: library options not exposed

## Decided against (not to be revived without a new decision)

Walk on stars; hexahedra until a user has a tolerance; quads (paused); medial axis; the fragment puzzle; 90 % on web models
and rules for single groups of files; closing small rims (#3770); ChooseReadingFirst (#3806); clean-up around changes
(#3957); booleans twice as fast; a new thin-part method for MiteredOffset (#1806); exact cut halves from one partition (not
now); a local frame as default for slope design; a list of known failures in CI. Parked items that have no issue are only in the
old board linked above.

## For the next major version

Changes that break the API of 1.0.324. They wait for a major version, which the owner decides.

- Remove `QueryTuple2d`, an unused copy of `Query2d` for three points (marked `[Obsolete]`; case 9 of #4018)
