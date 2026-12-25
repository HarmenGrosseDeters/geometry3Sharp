# RoofB: mesh_generators/PolygonRoofGenerator.cs (read from the end to the beginning)

Read: PolygonRoofGenerator.cs 1-1686 complete; StraightSkeleton2d.cs in parts (options, result types, validation, event loop, FreezeAtMaxTime,
result gate, about 1,300 lines); STRAIGHT_SKELETON_2D.md sections 1-4 and 6; guide meshing-2d-and-tet.md 112-121; the example; MeshRobustRepair.FindDefects.
Nothing was built or run; all values are hand calculation.

## Public members
- [x] PolygonRoofMode (FullRoof, Bevel): ok
- [x] PolygonRoofStatus: ok
- [x] Result.Status, Ok, FailureReason, Skeleton: ok
- [x] Result.Mesh, groups 0 / 1 / 2 + InputEdgeId, bottom z = 0 facing down, top z = Slope * BevelWidth: ok
- [x] Result.HasFlatTop: ok
- [x] Result.MaxHeight: FullRoof ok; Bevel with flat top ok; **Bevel wider than the inradius WRONG (S1)**
- [x] Polygon (holes, either orientation, collinear corners), Slope, BevelWidth: ok
- [x] SkeletonOptions: MaxWorkSteps and MaxRadicalBits passed on, caller's object not changed; MaxTime ignored (O1)
- [x] BottomCapGroupId, FlatTopGroupId, RoofFaceGroupBase, both constructors, GenerateFullRoof, GenerateBevel: ok
- [x] Compute, second call on one instance: Result reset, options and skeleton built fresh, no other state: ok

## All suspicions
1. S1 MaxHeight in Bevel mode without a flat top. KEPT
2. S2 SkeletonOptions.MaxTime is silently ignored. To OpenContract (O1)
3. Bevel depth exactly at an event: loops that touch in a point. Dropped: a refusal is documented (guide line 120); touching islands still give one fan per vertex
4. Hole bridge at a vertex already duplicated by an earlier bridge. Dropped: the sector test uses the neighbours of that occurrence, so only the right copy is accepted
5. Ear clipping skips vertices with the id of an ear corner. Dropped: the second copy of a corner cannot enter a convex ear of a weakly simple ring
6. Four vertices left with a repeated id. Dropped: both diagonals need two strictly CCW triangles, impossible with a repeat
7. Collinear corners leave a polygon without a strict ear. Dropped: a triangulation using all vertices exists, and has two ears; ears with a vertex on the boundary are rejected
8. PointInInteriorSector at reflex corners. Dropped: exterior is oIn <= 0 and oOut <= 0, the code is its complement
9. Max-min-area DP: orientation (i, k, j), polygon edges as diagonals. Dropped: checked by hand
10. Lawson flips across the domain boundary, or an endless loop. Dropped: only edges with two triangles; phase 1 strictly raises the pair minimum, phase 2 is Delaunay, both capped
11. InCircle sign in phase 2. Dropped: +1 = inside for CCW, flips when > 0
12. CDT in the normalized frame while the check uses world coordinates. Dropped: scaling by 2^k is exact; vertices, triangles and boundary are checked again
13. Hole given to the wrong island. Dropped: smallest outer loop containing it, exact winding test
14. Height certificate with negative sides (CheckExactHeightWithinTightBound). Dropped: all sign cases of the squared comparison are right
15. DoubleUlp near power-of-two and subnormal exponents. Dropped: 2^(E-52), correct
16. Micro-edge contraction joins a flat-top node with a lower node. Dropped: isTrunc must be equal
17. Step 5 compares FailureReason with "degenerate triangles", but several defects may be present. Dropped: the exact gate runs again on all other defects
18. Sign of the volume, bottom cap winding. Dropped: outward CCW gives > 0; bottom is (a, c, b)
19. Very small or large Slope trips the area floor. Dropped: step 5 / 6 accept triangles below the floor
20. Joined retry replaces a good result. Dropped: only after a failure, only if it is Ok

## S1 (kept): MaxHeight of a bevel wider than the inradius
- Method: TryAssembleAndVerifyMesh, line 454: `Mode == PolygonRoofMode.Bevel ? Slope * BevelWidth : ...`, whatever hasFlatTop is.
- Callers: no library code reads MaxHeight; users get it from Compute, GenerateBevel. It cannot be cross-checked by the judge, which does not look at it.
- Input: rectangle 10 x 4, BevelWidth 3, Slope 0.5.
- Expected: wavefront ends at t = 4 / 2 = 2, ridge at z = 0.5 * 2 = 1, so MaxHeight = 1 (HasFlatTop false).
- Got: 0.5 * 3 = 1.5; the mesh is right, only the number is wrong. The error has no bound (BevelWidth 1000 gives 500).
- Promise: "Maximum Z height of the generated roof solid." (PolygonRoofGenerator.cs:51). The class comment gives z = Slope * BevelWidth only to
  "any remaining unreached region" (line 84-85), and there is none here.
- The library's own test says the same: StraightSkeleton2dTests.cs:299-303, square 2 x 2, bevel 5, `Assert.Equal(1.0, overBevel.MaxHeight)`; by hand
  this code gives 5 there, so that test should be red too.
- Siblings: none; StraightSkeleton2dResult.MaxSkeletonTime takes the maximum over the nodes and is right.
- Test: BevelWiderThanInradius_MaxHeight_IsTheHeightOfTheSolid

## OpenContract
- O1: SkeletonOptions.MaxTime is ignored in both modes (line 180-184); the comment (line 110) says only "Optional straight-skeleton solver options". No test.

## Extreme numbers
- Slope * Time that underflows to 0 is refused as MeshNotClean (line 218).
- BevelWidth that underflows in the normalized frame is refused as InvalidInput by the skeleton.
