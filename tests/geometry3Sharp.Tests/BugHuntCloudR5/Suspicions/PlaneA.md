# PlaneA: PlaneGenerators.cs (TrivialRectGenerator, GriddedRectGenerator, RoundRectGenerator)

File:line without a name means mesh_generators/PlaneGenerators.cs; MG = mesh_generators/MeshGenerators.cs. Nothing was built or run; values are from
hand calculation, S2 also from a float32/double re-calculation in python.

## Public members
- TrivialRect: Width/Height (unequal, 0) ok; Normal S4; IndicesMap S1, S4; UVMode (3 modes, W>H, H>W, W=H) ok; Clockwise ok; second call ok; groups null ok.
- GriddedRect: EdgeVertices (-1..2, N) ok, vertex rows and bilerp argument order ok; UVs in 3 modes ok; triangle winding equals TrivialRect; groups ok; IndicesMap S1, S4.
- RoundRect: Width/Height unequal ok; Width or Height 0 S3; Radius 0 ok, small against a large width S2, above half a side O1; CornerSteps 0 (chamfer) ok;
  SharpCorners each flag ok (order BL, BR, TR, TL agrees with corner_spans), S2; UVMode 3 modes ok; normals ok; winding of cross and corners ok (+y).
- GetBorderLoop: count, order, sharp corners, CornerSteps 0, unequal sides ok; differs from the mesh only in S2.
- MeshGenerator.MakeMesh / MakeDMesh / MakeNTMesh / MakeSimpleMesh: ok for one empty target; O5.

## All suspicions
Kept
- S1 negative IndicesMap throws instead of mirroring.
- S2 RoundRect corner arcs take radius and angle from rounded float differences.
- S3 RoundRect with Width 0 or Height 0 has NaN UVs.
- S4 IndicesMap with the axes in cyclic order (1,2), (2,3), (3,1): triangles face against Normal.

OpenContract (below): O1 radius above half a side, O2 default Normal with another IndicesMap, O3 IndicesMap with the same axis twice, O4 UVs mirrored seen from the
front, O5 MakeMesh(SimpleMesh) into a mesh that is not empty.

Dropped
- D1 Gridded bilerp gets v01/v10 in the wrong order: caller's v01 is (+w,-h), which is the parameter v10; positions are right.
- D2 append_2d_disc_segment for corners 1 and 3 uses r0 (z distance) with cos and r1 (x distance) with sin: both equal Radius up to rounding; the rest is S2.
- D3 Radius 0 breaks atan2/Normalize: r0 = r1 = 0, all arc points land on the corner, which is right (zero-area triangles only).
- D4 sharp corner off the rectangle corner: inner corner + sqrt(2) R at 45 degrees = the corner. Right.
- D5 triangle and vertex counts with mixed SharpCorners: 10 + 2 per sharp + CornerSteps+1 per round; matches what is written.
- D6 UV aspect in Centered / BottomCorner, W<H and W>H: centred 0.5 +- a/2, a = short/long. Right in all three classes.
- D7 Clockwise does not flip normals: MG:40 speaks only of the triangle orientation, and all three classes here do the same.
- D8 second Generate() keeps old arrays: all arrays are allocated new.
- D9 GetBorderLoop has double points for Radius 0 or R = side/2: so has the mesh boundary.
- D10 GetBorderLoop runs against the mesh boundary direction: only "in boundary order" is promised; the same points in the same cyclic order.
- D11 EdgeVertices 1 or less gives 2: a rect needs 2 per side.

## Kept

### S1 Negative IndicesMap throws
- Method: TrivialRectGenerator.Generate (:42), GriddedRectGenerator.Generate (:111). InRange(IndicesMap.a, 1, 3) tests the signed value; the mirroring in make_vertex
  (:35-36) is dead code. Library callers: TriangulatedPolygonGenerator uses (1,2) only.
- Input: Width 3, Height 5, IndicesMap (-1, 3).
- Expected: vertex with UV (0,0) at (+1.5, 0, -2.5), in general x = 1.5 - 3u, z = -2.5 + 5v. Got: Exception "Invalid IndicesMap!".
- Promise: :19 "Set values to negative to mirror on that axis."
- For the fix: one mirrored axis also turns the triangles over (see S4).
- Siblings: both classes. Test: IndicesMap_NegativeValue_MirrorsThatAxis

### S2 RoundRect corners are wrong where a large Width or Height rounds the radius away
- Method: RoundRectGenerator.Generate -> MeshGenerator.append_2d_disc_segment (MG:226-264). It derives the radius and start / end angle from the
  difference of two vertices that were rounded to float at the size of the WHOLE rect. Where Width - 2 Radius rounds to Width the x offset is 0, so the angle is
  atan2(0,0) = 0 and the radius is 0; at a smaller ratio corners BR and TL put the rounding error of x into z (r0/r1 swapped). Library callers: none.
- Input: Width 1e6, Height 1, Radius 0.01, CornerSteps 1 (float ulp at 1e6 is 0.0625).
- Expected |z| of the corner vertices: sharp 0.5; round 0.49 + 0.01/sqrt(2) = 0.497071.
- Got (z of BL, BR, TR, TL): sharp -0.48, -0.50, 0.50, 0.48; round -0.482929, -0.49, 0.497071, 0.49. The sharp corner of the rectangle is missing (z off by twice the radius).
  Width 1e5, Height 1, Radius 0.1: z of BR -0.471816, expected -0.470711.
- Not rounding: z has the size of Height, one float ulp of Height or Radius moves it by 6e-8. One ulp of Width moves only x. (In x the loss is below one ulp of Width.)
- Promise: :199 "Force individual corners to be sharp"; :337 "The points are the boundary vertices of the generated mesh" (GetBorderLoop uses fixed angles and
  Radius, gives the right z and so differs from the mesh).
- Siblings: append_2d_disc_segment is used only here. Test: RoundRect_LongStrip_CornersKeepTheirHeight

### S3 RoundRect with Width 0 or Height 0: NaN UVs
- Method: RoundRectGenerator.Generate :318-319, (v.x - c.x) / Width = 0/0.
- Input: Width 0, Height 2, Radius 0, UVMode CenteredUVRectangle.
- Expected: a = 0, uvleft = uvright = 0.5, so u = 0.5 and v = 0 or 1. Got: u = NaN for every vertex (also in the other modes; Height 0: v = NaN).
- Promise: UVs of a rect in the unit square; TrivialRect and GriddedRect give 0.5 for the same size. MG:23 "generated per-vertex UVs".
- Siblings: none (the other two set corner UVs directly). Test: RoundRect_CollapsedSide_UVsAreFinite

### S4 Triangles face against Normal for IndicesMap (1,2), (2,3), (3,1)
- Method: TrivialRectGenerator.Generate :83-89, GriddedRectGenerator.Generate :177-179: the winding is fixed, right for (1,3), (2,1), (3,2) only.
- Library caller: TriangulatedPolygonGenerator (uses only the UVs, points and sizes, not hurt).
- Input: IndicesMap (3,1), all else default (Normal = +y), Width 2, Height 3. Also (1,2) with Normal = +z.
- Expected: face normal = Normal. Got: (0->2) x (0->1) = (3,0,2) x (0,0,2) = (0,-6,0), ie -y while the vertex normals are +y; for (1,2): -z.
- Promise: MG:15 "By default triangles are counter-clockwise seen from outside, ie normals point outward"; MG:40 '"Normal" meshes are counter-clockwise (normals point outward)'.
  Less sure: no text says that Normal is the front side for each IndicesMap. Two test files set Clockwise = true with (1,2) to get +z.
- Siblings: both classes. Test: IndicesMap_CyclicAxes_TrianglesFaceAlongNormal

## OpenContract
- O1 Radius above half the shorter side (also the DEFAULT Radius 0.1 with Height 0.1): innerH < 0, the inner rectangle is turned over (faces -y) and the arcs cross; no refusal,
  no clamp, no word in the comments. Test: RoundRect_RadiusAboveHalfSide_NoTurnedTriangles (accepts an exception too).
- O2 IndicesMap (1,2) with the default Normal gives vertex normals (0,1,0) that lie in the plane; the comment (:18) does not say that Normal must be set as well.
- O3 IndicesMap (1,1) is accepted: the second coordinate overwrites the first, the rect becomes a line with no error, although other invalid maps throw.
- O4 With the default map u runs along +x and v along +z, so a texture is mirrored when seen from the front (+y). Same in all three classes; no convention is written down.
- O5 (base class) MakeMesh(SimpleMesh) "Append the generated vertices and triangles to m" (MG:53) does not say that m must be empty, but the triangle indices are not shifted.

## Extreme numbers
- Negative Width/Height mirror the rect and turn the triangles over; EdgeVertices above 46340 overflows N*N; CornerSteps < 0 fails with an index error.
