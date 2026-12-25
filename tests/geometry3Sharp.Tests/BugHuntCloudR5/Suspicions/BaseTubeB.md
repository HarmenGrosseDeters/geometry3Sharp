# BaseTubeB: GenCylGenerators.cs (TubeGenerator), MeshGenerators.cs (MeshGenerator)

Numbers marked (sim) come from sim.py / sim.c, ports of the float path of the code; the others are by hand.

## Members checked
TubeGenerator: [x] 4 constructors, [x] Vertices, [x] Polygon (null -> circle), [x] Capped, [x] OverrideCapCenter / CapCenter, [x] ClosedLoop,
[x] Frame, [x] NoSharedVertices, [x] startCapCenterIndex / endCapCenterIndex, [x] Generate (all 6 combinations open capped / open uncapped / closed, shared / not), second run.
MeshGenerator: [x] vertices, uv, normals, triangles, groups, [x] WantUVs, WantNormals, WantGroups, [x] Clockwise, [x] MakeMesh(SimpleMesh), MakeSimpleMesh,
[x] MakeMesh(DMesh3), MakeDMesh, [x] MakeMesh(NTMesh3), MakeNTMesh, [x] CircularSection, [x] duplicate_vertex_span, append_disc, append_rectangle,
append_2d_disc_segment, estimate_normal, bilerp (4), lerp. Unity part: read, not compiled here.

## All suspicions
S1 MakeMesh(SimpleMesh) does not offset the indices: KEPT
S2 MakeMesh(SimpleMesh) drops the groups: KEPT
S3 clockwise profile gives an inside-out tube: KEPT
S4 repeated first path point: first ring and start cap not aligned: KEPT
S5 estimate_normal is not unit length: KEPT
S6 cap indices stale after an uncapped run: KEPT
S7 frame quaternion drifts, radius grows with the ring count: KEPT
S8 seam twist below 0.057 degrees ignored: KEPT (lowest; close to the known acos class)
D1 side or cap orientation with a CCW profile: dropped, volume +40 for 4 x 2 x 5, for path +z, -z and (3,4,0) (sim), caps -Z / +Z
D2 path going exactly down (-Z) breaks FromTo: dropped, the opposite branch gives a half turn about x, volume +40
D3 sign of the seam twist: dropped, twists 3.5 to 33 degrees close to 5e-6 (sim)
D4 vertex / triangle array sizes in the 6 combinations: dropped, all slots filled exactly (eg 2 rings, S = 4, NoShared: 10 + 2 + 8 = 20)
D5 path / ring UVs do not reach 1: dropped, the last ring and the duplicated seam vertex get 1
D6 repeated point inside or at the end of the path: dropped, the tangent is still defined or the last frame is kept; only zero-area triangles
D7 stale Polygon.Bounds / ArcLength after an edit: dropped, both are computed on each call
D8 bilerp / lerp argument order (v00, v10, v11, v01): dropped, correct at the 4 corners and (0.5, 0)
D9 append_2d_disc_segment angle wrap: dropped for the RoundRect callers (4 corners by hand: 180-270, 270-360, 0-90, 90-180)
D10 MakeMesh(DMesh3) on a non-empty mesh: dropped, documented ("which should be empty")
D11 float positions far from the origin: dropped, documented (docs/ROBUSTNESS_SWEEP.md:142, S10, deferred)
D12 vertex normals keep pointing outward with Clockwise = true: dropped, only "reverse the triangle orientation" is promised

## Kept

### S1 MeshGenerator.MakeMesh(SimpleMesh)
Callers: MakeSimpleMesh (always empty, fine), user code. Cause: MeshGenerators.cs:57 AppendTriangles(triangles) copies the indices without the vertex count of m.
Input: two boxes (centres x = 0 and x = 100) into one SimpleMesh. Expected: triangles 12..23 use vertices 8..15 (x in [99, 101]). Got: vertices 0..7 (x in [-1, 1]);
the second box has no triangles, the first has all twice.
Promise: MeshGenerators.cs:53 "Append the generated vertices and triangles to m." The DMesh3 / NTMesh3 overloads (:68, :141) say the mesh must be empty, this one does not.
Siblings: the other two overloads (documented). Test: MakeMesh_SimpleMesh_AppendedTrianglesUseTheAppendedVertices

### S2 MeshGenerator.MakeMesh(SimpleMesh) / MakeSimpleMesh
Cause: MeshGenerators.cs:57 never passes groups; SimpleMesh.AppendTriangles(t, groups) has the parameter and fills 0 without it.
Input: CappedCylinderGenerator, 5 slices. Expected groups: 10 x 1, 5 x 2, 5 x 3 (CylinderGenerators.cs, class comment). Got: 20 x 0.
Promise: MeshGenerators.cs:36 "if false, triangle groups are not copied into the output mesh" (default true); :13 MakeSimpleMesh as an equal alternative to MakeDMesh.
Siblings: none (DMesh3 and NTMesh3 copy them). Affects all generators with groups. Test: MakeSimpleMesh_KeepsTheTriangleGroups

### S3 TubeGenerator.Generate
Callers: MeshTopology.MakeElementsMesh (user profiles), user code. Cause: the winding of the triangles assumes a CCW profile, no check of Polygon.IsClockwise.
Input: 4 x 2 rectangle listed clockwise, path (0,0,0)-(0,0,5). Expected volume +40. Got -40 (each triangle mirrored; the vertex and cap normals still point outward, so they oppose the triangles).
Promise: MeshGenerators.cs:15-16 "normals point outward and closed generated meshes have positive volume". Fixed for the siblings:
docs/UPSTREAM_CHANGES.md:322 "a descending profile gave an inside-out mesh -> outward triangles for either direction". Test: Tube_ClockwiseProfile_HasPositiveVolume

### S4 TubeGenerator.Generate
Callers: MeshEditor.AppendPathSolid, MeshTopology.MakeElementsMesh. Cause: GetTangent(0) of two equal points is (0,0,0), AlignAxis to it does nothing: ring 0 keeps the plane of Frame.
Input: path (0,0,0),(0,0,0),(5,0,0), profile 4 x 2. Expected: all x in [0, 5], start cap normal (-1,0,0).
Got: ring 0 = (-2,-1,0),(2,-1,0),(2,1,0),(-2,1,0), so it sticks out 2 in front of the path; start cap normal (0,0,-1).
Promise: GenCylGenerators.cs:9 "Sweep a 2D Profile Polygon along a 3D Path". Fixed for the siblings: docs/UPSTREAM_CHANGES.md:323 "a repeated axis point broke the frame -> repeated points skipped".
Test: Tube_RepeatedFirstPoint_StaysBetweenThePathEnds

### S5 MeshGenerator.estimate_normal
Callers: CappedCylinderGenerator wedge faces (both), ConeGenerator wedge faces (second one), with NoSharedVertices. Cause: MeshGenerators.cs:273 returns e1 x e2 of unit edges, length = sin(angle).
Input: cylinder wedge R = 1, H = 3, 0-90 degrees. Expected length 1. Got 1 / sqrt(10) = 0.316 at the 8 wedge face vertices (the direction is right).
Promise: MeshGenerators.cs:25 "generated per-vertex normals", :266 the name; all other normals of these generators are normalized.
Test: WedgeFaceNormals_AreUnitLength

### S6 TubeGenerator.startCapCenterIndex / endCapCenterIndex
Cause: set only in the capped branch (GenCylGenerators.cs:181, 187), never reset.
Input: 2 path points, 4-gon; Generate(), Capped = false, Generate(). Expected -1, -1. Got 10, 11 with vertices.Count = 10 (out of range).
Promise: initial value -1 (GenCylGenerators.cs:42-43); fixed for the siblings, docs/UPSTREAM_CHANGES.md:323 "cap indices kept from an earlier run -> indices reset".
Siblings with the same fault: VerticalGeneralizedCylinderGenerator (CylinderGenerators.cs:371-374, documented "-1 if not Capped") and its subclass Radial3DArrowGenerator.
Test: Tube_UncappedSecondRun_ResetsCapCenterIndices

### S7 TubeGenerator.Generate, long paths
Callers: all. Cause: Frame3f.AlignAxis multiplies float quaternions (Rotate: q * rotation) once per ring and nobody normalizes the product; q * v needs a unit q.
The length error has one sign: about 5e-8 per ring (sim).
Input: helix R = 5, step 0.02 rad, profile circle of radius 1. Expected radius 1 at each ring. Got at the last ring (sim): 1.0000-1.0004 (4,000 rings),
1.0012-1.0024 (16,000), 1.0056-1.0102 (64,000); the ring also leaves its plane by 0.01. Same on 3 other curves.
Promise: GenCylGenerators.cs:9 (a rigid profile); Quaternionf.cs remarks: "q * v ... assumes q is unit-length"; SetFromTo names "drift if we do repeated SetFromTo()" as the problem to avoid.
Siblings: any loop over Frame3f.AlignAxis / Rotate (Curve3Curve3RevolveGenerator, RevolveGenerator.cs:233, has the same loop; not computed). Test: Tube_LongPath_KeepsItsRadius

### S8 TubeGenerator.Generate, closed loop with NoSharedVertices
Cause: MathUtil.PlaneAngleSignedD(Vector3f) returns exactly 0 for sin < 1e-3 (0.057 degrees), so a smaller seam rotation is not corrected.
Input: ellipse 10 x 6 with 1.2e-3 of height variation, 60 points, radius 1. Seam rotation 0.042 degrees (sim). Expected gap 0 (float: 5e-6). Got 7.4e-4; up to 1e-3 of the radius.
Promise: GenCylGenerators.cs:105-107 "so that the last ring matches the first one". The dead zone itself is documented at MathUtil.cs:412-415.
Near the known class "float angles near 0 (acos)", but the cause is the threshold. Test: Tube_ClosedLoop_SmallTwist_SeamRingCoincidesWithFirstRing

## OpenContract
- Corners: a ring is not widened at a bend. Path (0,0,0),(4,0,0),(4,4,0), profile 2 x 2: volume 27.3 (sim), a mitred sweep has 32. The class says nothing about it.
- Unequal path steps: the tangent is the central difference, not the bisector, so the ring leans to the longer segment.
- Path with 1 point: ArgumentOutOfRangeException; 0 points: same; Vertices not set: NullReferenceException. Also through MeshEditor.AppendPathSolid.
- Normals of a profile away from the path: radial from the path point (0 for a profile vertex on it), not from the profile centre. "normals ... for a circular profile" leaves the centre open.
- Cap UVs of a non-circular profile: every rim vertex is put on the unit circle (Normalized), so the texture is distorted.
- append_2d_disc_segment with two different radii: uses (r0 cos, r1 sin), correct only if the first end lies on the x axis. No caller in the library has different radii.
- MakeMesh(NTMesh3) leaves out normals although NTMesh3 has them; its comment lists only vertices, triangles and groups.

## Extreme numbers
- Path points nearer than about 2e-16: tangent 0, as S4.
