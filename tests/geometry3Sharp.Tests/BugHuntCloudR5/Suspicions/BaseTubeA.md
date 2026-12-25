# BaseTubeA: MeshGenerators.cs, GenCylGenerators.cs

`emu.py` is a float32 re-computation of `TubeGenerator.Generate` for the hand values below; nothing was built.

## Members (ticked = checked)
MeshGenerator: [x] vertices, uv, normals, triangles, groups; [x] WantUVs, WantNormals, WantGroups; [x] Clockwise; [x] Generate;
[x] MakeMesh(SimpleMesh), MakeSimpleMesh; [x] MakeMesh(DMesh3), MakeDMesh; [x] MakeMesh(NTMesh3), MakeNTMesh; [x] append_checked / vertex_limit;
[x] CircularSection; [x] duplicate_vertex_span; [x] append_disc (open, closed, both cycles, groupid); [x] append_rectangle; [x] append_2d_disc_segment;
[x] estimate_normal; [x] bilerp (4 overloads), lerp; [x] Unity block (read only, not compiled here).
TubeGenerator: [x] Vertices, Polygon, Capped, OverrideCapCenter, CapCenter, ClosedLoop, Frame, NoSharedVertices, Clockwise;
[x] startCapCenterIndex, endCapCenterIndex; [x] 4 constructors (nPlaneNormal 0, 1, 2); [x] Generate (open / closed, shared / not, second call). Also CurveUtils.GetTangent / ArcLength.

## All suspicions
K = kept, D = dropped, O = OpenContract, X = extreme.
1. K rings across v[i+1]-v[i-1]: the tube collapses at a corner between unequal segments.
2. K clockwise profile: solid inside out.
3. K first path point twice: start ring and cap lie in the plane of `Frame`, not across the path.
4. K MakeMesh(SimpleMesh) loses the groups.
5. K MakeMesh(SimpleMesh) on a mesh with vertices: indices not shifted.
6. K normals of a circular profile beside the path point away from the path, not from the circle.
7. K estimate_normal is not normalized.
8. K closing twist below 0.001 rad not removed: crack at the seam.
9. K cap centre indices stay from an earlier capped Generate() (no test, limit of 8).
10. K NaN in uv for a path or profile of length 0 (no test, limit of 8).
11. K big coordinates: positions in float (listed in the repository as open item S10; no test).
12. O corner without mitre: section times cos(half the turning angle).
13. O roll of the profile depends on the first tangent, not on `pathPlane`.
14. O Clockwise leaves the vertex normals as they are.
15. O 0 or 1 path point, Vertices null.
16. O append_2d_disc_segment with two different radii.
17. O WantNormals = false on a SimpleMesh gives normals (0,1,0), on a DMesh3 none.
18. D side triangles against the caps: at (1,0) tangent (0,1,0) x (0,0,1) = (1,0,0), outward; bottom fan (k, c, k+1) faces -z, top +z. Right, also with Clockwise.
19. D triangle count for closed / open and shared / not: NV, NV, NV-1, NV-1 strips of 2 Slices. Right.
20. D path starting along -Z (FromTo of opposite vectors): turns about x by 180 deg, a proper rotation. Volume stays positive.
21. D nPlaneNormal 0 and 1: FromPlaneUV is the inverse of ToPlaneUV; a mirrored path only runs the other way round.
22. D closed path whose last point repeats the first: both rings stand across their own leg, volume right.
23. D point repeated inside or at the end of the path: tangents of the neighbours or the last frame are used, right.
24. D cap fan of a profile that does not contain its box centre: documented (GenCylGenerators.cs:11-16).
25. D NTMesh3 without normals: its comment lists "vertices, triangles and groups" only.
26. D non-empty DMesh3 / NTMesh3: documented "should be empty".
27. D cap uv puts all corners on the unit circle: no promise, same in the siblings.
28. D closed loop with shared vertices: uv jumps at the seam; that is what NoSharedVertices is for.
29. D lerp / bilerp of Vector3i rounds .5 to even: a tie, both answers equally near.
30. D append_checked throws for a triangle refused for another reason at a full vertex: that vertex could not take it either.
31. D append_2d_disc_segment angle around 0 / 2 pi with atan2 = -1e-17: becomes 2 pi, end moves up by 2 pi too. RoundRect uses equal radii.
32. D closed loop of 2 points: tangents are 0, no solid exists.

## Kept
### 1. Tube_RectangularLoop_ShortSideKeepsItsSection
- Method: `TubeGenerator.Generate` (GenCylGenerators.cs:100, 112, 125) with `CurveUtils.GetTangent` (CurveUtils.cs:16, 18, 25). Callers: `MeshTopology.MakeElementsMesh`, `MeshEditor.AppendPathSolid`.
- The segments are not normalized before they are added, so the ring follows the longer one.
- Input: closed path (0,0) (100,0) (100,10) (0,10), square profile 1 x 1.
- Expected: section area 1 on every side; 0.707 if the mitre is not widened. Got: short sides 10/sqrt(100^2+10^2) = 0.0995, long sides 0.995. Volume 201.0; four full legs have 220.
- Broken: "Sweep a 2D Profile Polygon along a 3D Path." (GenCylGenerators.cs:9). The geometry is certain, the promise is the definition of a sweep.
- Open path, same cause: (0,0,0) (100,0,0) (100,0,10): thickness 0.1 of the profile at the foot of the short leg.
- Siblings: `DCurve3.Tangent`, `PolyLine2d.GetTangent`, `PolyLine3d.GetTangent` were not checked for this.

### 2. Tube_ClockwiseProfile_HasPositiveVolume
- Input: square 2 x 2 listed clockwise, path (0,0,0) (0,0,10). Expected volume +40, got -40; the vertex normals still point outward, so normals and triangles contradict each other.
- Broken: "By default triangles are counter-clockwise seen from outside, ie normals point outward and closed generated meshes have positive volume." (MeshGenerators.cs:15-16). No comment asks for a counter-clockwise Polygon.
- Precedent: the revolve generators turn an inward result round (RevolveGenerator.cs:389-396).

### 3. Tube_FirstPathPointTwice_StartCapStandsAcrossThePath
- Input: path (0,0,0) (0,0,0) (10,0,0), square 2 x 2. GetTangent(0) = 0, AlignAxis then leaves the frame as given (z).
- Expected: start cap normal (-1,0,0), smallest x 0. Got: (0,0,-1) and -1.
- Broken: MeshGenerators.cs:15 (normals point outward). Precedent: `Curve3Curve3RevolveGenerator` skips such points (RevolveGenerator.cs:191-197).

### 4. MakeSimpleMesh_KeepsTheGroups
- Method: `MakeMesh(SimpleMesh)` (MeshGenerators.cs:57) calls `AppendTriangles(triangles)` without `groups`; SimpleMesh then writes 0. Affects every generator with groups (boxes, cylinder). No library caller of MakeSimpleMesh besides tests.
- Input: two triangles, groups 7 and 3. Expected 7, 3. Got 0, 0.
- Broken: "if false, triangle groups are not copied into the output mesh" (MeshGenerators.cs:36), default true. MakeMesh(DMesh3) and MakeMesh(NTMesh3) copy them.

### 5. MakeMesh_AppendsToASimpleMeshThatHasVertices
- Method: same function, MeshGenerators.cs:56-57: the triangle indices are not shifted by the vertex count of m.
- Input: one triangle at x = 0, then one at x = 5 into the same mesh. Expected: second triangle (3,4,5), x = 5. Got (0,1,2), x = 0.
- Broken: "Append the generated vertices and triangles to m." (MeshGenerators.cs:53). Only the DMesh3 and NTMesh3 versions say that m should be empty (68, 141).

### 6. Tube_CircularProfileBesideThePath_NormalsPointOutward
- Method: GenCylGenerators.cs:144, normal = direction from the path point.
- Input: circle radius 1 about (5,0), 8 corners, path along z. Vertex (4,0): expected (-1,0,0), got (+1,0,0). A profile corner on the path itself gets the normal (0,0,0).
- Broken: "The output normals are currently set to those for a circular profile." (GenCylGenerators.cs:18); this profile is circular.

### 7. EstimateNormal_QuarterCone_NormalsHaveUnitLength
- Method: `estimate_normal` (MeshGenerators.cs:271-273). |e1 x e2| = sin(angle at v0).
- Input: ConeGenerator, 0 to 90 deg, radius 1, height 1, NoSharedVertices. The second flat side is taken at the tip: expected length 1, got sin 45 deg = 0.7071; radius 1, height 100: 0.01.
- Broken: "generated per-vertex normals" (MeshGenerators.cs:25). Other caller: CappedCylinderGenerator, right angles, so correct there.

### 8. Tube_NearlyFlatLoop_LastRingMatchesTheFirst
- Method: GenCylGenerators.cs:113; `MathUtil.PlaneAngleSignedD` gives exactly 0 when sin^2 < 1e-6 (MathUtil.cs:423).
- Input: hexagon with two points lifted by 0.1 and 0.2, circle radius 1. Closing twist -0.0477 deg. Expected gap about 1e-5 (reached with the heights doubled), got 8.3e-4.
- Broken: "so that the last ring matches the first one" (GenCylGenerators.cs:107). PlaneAngleSignedD documents its dead zone, the tube does not allow for it. This is not the acos error near 0. Existing test `Tube_ClosedLoop_SeamRingCoincidesWithFirstRing` asks for 1e-4.

### 9. Cap centre indices (no test)
- GenCylGenerators.cs:42-43, 181, 187. Input: Capped = true, Generate(); Capped = false, Generate(). Expected -1, got the old index, for 2 path points and 8 corners 18 and 19 with only 18 vertices left.
- No comment in the tube promises it; the revolve generators reset both (RevolveGenerator.cs:30, 189). Sibling: VerticalGeneralizedCylinderGenerator does not reset them either, although it documents "-1 if not Capped" (CylinderGenerators.cs:371-374).

### 10. NaN in uv (no test)
- GenCylGenerators.cs:142, 150: division by a path length or circumference of 0. Input: path (0,0,0) (0,0,0): uv.x of the second ring is 0/0 = NaN. Profile with all corners equal: uv.y NaN from the second corner on.

### 11. Big coordinates (known in the repository, no test)
- GenCylGenerators.cs:101, 126, 138; the constructors also cast a 2D path to float (53, 62). Input: path (1e7,0,0) (1e7,0,10), square 0.5 x 0.5: expected volume 2.5, got 0 (float spacing at 1e7 is 1, every x becomes 1e7).
- docs/ROBUSTNESS_SWEEP.md:142 (S10) lists it as deferred. The class comment does not mention it.

## OpenContract (no tests)
- 12: at a 90 deg corner with equal sides the section is 0.707 of the profile (10 x 10 loop, 1 x 1 profile: volume 28.3, full legs have 40).
- 13: with the pathPlane constructors a square profile is rolled against the plane by the angle between the first tangent and the x axis (45 deg for a square path): the same path started at another corner or turned gives another solid. Only `Frame` steers it, marked "[TODO] Frame3d ??".
- 14: "Set to true to reverse the triangle orientation" (MeshGenerators.cs:41) says nothing about normals; they stay outward in all generators.
- 15: one path point or none: ArgumentOutOfRangeException from the list; Vertices null: NullReferenceException.
- 16: r0 belongs to the start, r1 to the end, but x uses r0 and z uses r1: right only when the start lies on the x axis. No caller has two radii.
- 17: WantNormals = false and MakeSimpleMesh(): HasVertexNormals is true, all (0,1,0).

## Extreme numbers
- Path or profile coordinates above 3.4e38 become infinite in float; path steps below 2.2e-16 count as no step (Normalized gives 0).
