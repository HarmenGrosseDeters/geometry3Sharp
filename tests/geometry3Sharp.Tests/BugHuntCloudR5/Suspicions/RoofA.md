# RoofA: mesh_generators/PolygonRoofGenerator.cs

Read by hand; nothing was built or run.

## Public members (ticked = checked against the code by reading)
- [x] PolygonRoofMode FullRoof, Bevel
- [x] PolygonRoofStatus Success, InvalidInput, SkeletonFailed, TriangulationFailed, MeshNotClean
- [x] PolygonRoofResult Status, Ok, FailureReason, Mesh (and groups), Skeleton, HasFlatTop
- [x] PolygonRoofResult MaxHeight -> S1
- [x] Fields Polygon, Mode, BevelWidth, Slope; SkeletonOptions -> O1
- [x] Result, Compute() (second call, changed options), both constructors
- [x] GenerateFullRoof, GenerateBevel (argument order, slope and options passed on)
- [x] Constants BottomCapGroupId, FlatTopGroupId, RoofFaceGroupBase -> O2

## Suspicions
- S1 KEPT: MaxHeight in Bevel mode is Slope*BevelWidth even if the roof closes below that height.
- S2 dropped: reversed (clockwise) ring gets wrong edge ids. rev edge j joins old[m-1-j] and old[m-2-j], original edge m-2-j: right.
- S3 dropped: bevel vertex at MaxTime. Solving A x + B y = L t - C for two planes gives exactly the terms of TryRoundVertexAtTime.
- S4 dropped: bevel deeper than the inradius leaves an empty flat top. All vertices are dead, no loops, HasFlatTop = false.
- S5 dropped: Lawson flip or 4-gon diagonal turns a triangle. Quad a,b,c,d -> (a,b,d),(b,c,d), both Orient2d > 0 are required.
- S6 dropped: max-min DP picks an outside diagonal. Both sector tests, the crossing test and Orient2d > 0 exclude it.
- S7 dropped: ear clipping gets stuck on collinear points. A closed-triangle test never leaves an all-collinear rest; triangle with
  extra points on one side worked through by hand.
- S8 dropped: height certificate has a wrong sign. cross(edge, p-u) > 0 on the left; all four sign cases of lo / hi checked.
- S9 dropped: DoubleUlp wrong at the subnormal border. Exponent 52 -> 2^-1023, 53 -> 2^-1022: right.
- S10 dropped: steep slope or long thin plan makes small triangles "degenerate" and the roof is refused. Step 5 accepts them (area > 0).
- S11 dropped: step 5 compares the reason text. NotCleanReason returns exactly "degenerate triangles" (MeshRobustRepair.cs:6029).
- S12 dropped: stale state on a second Compute(). Everything is local, Result is reset first.
- S13 dropped: rounded faces cut each other. Seen from above the upper surface is an exactly checked planar subdivision (a graph over XY).
- S14 moved to OpenContract: SkeletonOptions.MaxTime is ignored (O1).
- S15 moved to OpenContract: triangle group of a clockwise ring (O2).

## S1 (kept)
- Method: TryAssembleAndVerifyMesh, PolygonRoofGenerator.cs:454, `Mode == PolygonRoofMode.Bevel ? Slope * BevelWidth : ...`.
- Callers: BuildRoofMesh (steps 3, 5) and TryBuildWithCertifiedMicroEdgeContraction (steps 4, 6), so every Bevel result.
- Simplest input: rectangle 10 x 4, BevelWidth 3, Slope 0.5.
- Expected: inradius 4/2 = 2, ridge height 0.5 * 2 = 1. Code gives 0.5 * 3 = 1.5. The mesh itself is right (top vertex z = 1).
- Not affected: any bevel that leaves a flat top (then Slope*BevelWidth is the top), FullRoof.
- Broken promise: PolygonRoofGenerator.cs:51 "Maximum Z height of the generated roof solid."
- The existing test Analytical_UnitSquare_Simultaneous4WayApex (tests/geometry3Sharp.Tests/StraightSkeleton2dTests.cs:299-303) already
  expects 1.0 for a 2 x 2 square with bevel 5; by reading, this code gives 5.0, so that test should fail on this copy too.
- Siblings: none in this file. StraightSkeleton2dResult.MaxSkeletonTime is taken from the nodes and is right.
- Test: MaxHeight_BevelWiderThanInradius_IsTheRidgeHeight

## OpenContract
- O1: a finite SkeletonOptions.MaxTime is silently ignored (line 181 sets it from Mode / BevelWidth); the field comment (line 110) says only
  "Optional straight-skeleton solver options". No test.
- O2: for a clockwise outer ring (or counter-clockwise hole) group 2 + e is not the caller's edge e; the caller needs
  Skeleton.Faces[e].EdgeIndex. InputEdgeId is documented as "internal" (StraightSkeleton2d.cs), line 122 does not say it. No test.

## Extreme numbers
- A slope or bevel so small that Slope * time underflows to 0 is refused as MeshNotClean ("non-positive height"), not InvalidInput.
