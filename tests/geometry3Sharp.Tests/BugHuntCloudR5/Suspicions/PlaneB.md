# PlaneB: PlaneGenerators.cs (382 lines, read from the end), base class MeshGenerators.cs (373 lines)

Nothing was built or run. All values are hand calculations.

## Public members checked

TrivialRectGenerator
- [x] Width, Height (unequal, equal, 0)
- [x] Normal (default, other axis): S3
- [x] IndicesMap (1,3), (1,2), (3,1), negative, equal axes: S1, S3, O2
- [x] UVMode (3 modes, W > H, H > W, W = H): correct
- [x] Generate: vertices, uv, normals, triangles; groups stays null; second call makes new arrays

GriddedRectGenerator
- [x] EdgeVertices (1 becomes 2, 2, 3, 8), bilinear corner order, triangles, groups (all 0), UVs: correct
- [x] inherited IndicesMap, Normal, UVMode, Clockwise: S1, S3, else as the parent

RoundRectGenerator
- [x] Width, Height, Radius (0, default, H/2, above H/2): S4, S5
- [x] CornerSteps (0 gives a chamfer, 1, 4): correct
- [x] SharpCorners (each flag, position of each corner, single point at sqrt(2) R): correct
- [x] UVMode (3 modes): correct for W, H > 0
- [x] Generate, second call: correct
- [x] GetBorderLoop: count, order, positions, with sharp corners and CornerSteps 0: correct

MeshGenerator
- [x] vertices, uv, normals, triangles, groups
- [x] WantUVs, WantNormals, WantGroups: S6, O4
- [x] Clockwise: reverses all triangles in the three classes; normals stay, as documented
- [x] MakeMesh(DMesh3), MakeDMesh: correct ("should be empty" is documented)
- [x] MakeMesh(SimpleMesh), MakeSimpleMesh: S2, S6
- [x] MakeMesh(NTMesh3), MakeNTMesh: O4
- [x] CircularSection: plain data

## All suspicions

| Nr | Suspicion | Result |
|---|---|---|
| S1 | A negative IndicesMap value throws | kept |
| S2 | MakeMesh(SimpleMesh) does not offset the triangle indices | kept |
| S3 | Winding ignores IndicesMap and Normal | OpenContract O1, with test |
| S4 | Radius > min(W,H)/2 gives a folded sheet | kept |
| S5 | RoundRect with Width or Height 0 has NaN UVs | kept |
| S6 | MakeMesh(SimpleMesh) drops the groups | kept |
| S7 | corner_spans or atan2 give a wrong arc in one of the corners | dropped: arcs are 180-270, 270-360, 0-90, 90-180 degrees, each a quarter outwards |
| S8 | Gridded passes the corners to bilerp in the wrong order | dropped: tx runs along v00-v01, ty along v00-v10, for positions and UVs |
| S9 | Trivial and Gridded have opposite winding | dropped: both use (00, 11, 01) and (00, 10, 11) |
| S10 | Radius = 0 breaks sharp corners, since force_r > 0 is false | dropped: r0 = r1 = 0, so the point is the centre, which is the corner |
| S11 | Radius = H/2 (stadium) opens the mesh | dropped: zero-area triangles, connectivity stays complete |
| S12 | CornerSteps = 0 gives wrong counts | dropped: 12 vertices, 14 triangles, border of 8 points |
| S13 | GetBorderLoop differs from the mesh | dropped: same angles and sampling, differences are rounding |
| S14 | Radius below half a float ulp of Width: the arc direction is lost and a sharp corner lands 2R inwards | dropped: W = 1e6, H = 1, R = 0.01 gives z = -0.48 instead of -0.5, but the float ulp of W is 0.0625, so it is rounding |
| S15 | UVs are mirrored seen from the normal side | O3 |
| S16 | WantNormals = false still gives a DMesh3 with normals; NTMesh3 gets none of the generated normals | O4 |

## Kept

### S1. IndicesMap: negative values throw
- Method: TrivialRectGenerator.Generate, GriddedRectGenerator.Generate (PlaneGenerators.cs:42, :111).
- Library callers: TriangulatedPolygonGenerator (uses (1,2) only).
- Input: Width 4, Height 2, IndicesMap (1,-3).
- Expected: vertex 0 = (-2, 0, 1), the 2D corner (-2,-1) with the second axis mirrored.
- Got: Exception "Invalid IndicesMap!", because InRange(-3, 1, 3) is false. make_vertex (:35, :36) handles the sign but is never reached.
- Promise: "Set values to negative to mirror on that axis." (PlaneGenerators.cs:19)
- Note for a fix: one mirrored axis also turns the winding round (see O1).
- Siblings: both rect classes.
- Test: IndicesMap_NegativeValue_MirrorsThatAxis

### S2. MakeMesh(SimpleMesh) on a mesh with content uses the old vertices
- Method: MeshGenerator.MakeMesh(SimpleMesh) (MeshGenerators.cs:54-58), SimpleMesh.AppendTriangles copies the indices unchanged (SimpleMesh.cs:209).
- Library callers: MakeSimpleMesh only, with an empty mesh, so the library itself is not affected.
- Input: a 1 x 1 rect, then a 3 x 1 rect, into one SimpleMesh.
- Expected: triangles 2 and 3 use vertices 4..7, total area 1 + 3 = 4.
- Got: they use vertices 0..3 again, total area 2; vertices 4..7 are unused.
- Promise: "Append the generated vertices and triangles to m." (MeshGenerators.cs:53). The DMesh3 overload says "which should be empty" (:68), this one does not.
- Siblings: all generators (base class).
- Test: MakeMesh_SimpleMesh_AppendsToMeshWithContent

### S6. MakeSimpleMesh loses the triangle groups
- Method: MeshGenerator.MakeMesh(SimpleMesh) (MeshGenerators.cs:57): groups are not passed to AppendTriangles(t, groups).
- Library callers: MakeSimpleMesh.
- Input: GridBox3Generator, EdgeVertices 2.
- Expected: groups 0..5 with 2 triangles each.
- Got: HasTriangleGroups is true and all 12 triangles have group 0.
- Promise: "if false, triangle groups are not copied into the output mesh" with WantGroups = true (MeshGenerators.cs:36-37); "triangle groups are the face index 0..5" (BoxGenerators.cs:74).
- Weak point: the summary of this overload names only "vertices and triangles", though it also copies normals and UVs.
- Siblings: every generator with groups. Not visible in the three rect classes, whose groups are null or 0.
- Test: MakeSimpleMesh_KeepsTriangleGroups

### S4. RoundRect: a radius above half the side folds the sheet
- Method: RoundRectGenerator.Generate (PlaneGenerators.cs:248-276); innerW or innerH becomes negative without a check. GetBorderLoop crosses itself for the same reason (:349-350).
- Library callers: none.
- Input: only Height = 0.1 set (Width 1, Radius 0.1, CornerSteps 4 are defaults).
- Expected: a flat sheet inside 1 x 0.1, so area at most 0.1 and no triangle facing down; or a refusal.
- Got: innerH = -0.1. The three rects over the inner width have area 0.08 each (the middle one faces down), the two side rects 0.01 each (face down), the corners 0.0309 together. Sum 0.2909, 6 triangles face down.
- Promise: "Generate a rounded rect centered at origin." (PlaneGenerators.cs:198). No limit of Radius is documented. Whether to clamp or to refuse is open; the test accepts both.
- Siblings: none in this file.
- Test: RoundRect_RadiusAboveHalfHeight_IsNotFolded

### S5. RoundRect of zero width or height has NaN UVs
- Method: RoundRectGenerator.Generate (PlaneGenerators.cs:318-319) divides by Width and Height.
- Library callers: none.
- Input: Width 0, Height 1, Radius 0.
- Expected: finite UVs (TrivialRectGenerator gives 0 and 1 for the same rect).
- Got: tx = 0/0 = NaN, so uv.x is NaN at all vertices.
- Promise: "generated per-vertex UVs" (MeshGenerators.cs:23). Low harm.
- Siblings: none in this file; the two rect classes assign corner UVs without a division.
- Test: RoundRect_ZeroWidth_HasFiniteUVs

## OpenContract
- O1 (S3), with test IndicesMapXY_TrianglesFaceAlongNormal: IndicesMap (1,2) with Normal +z and Clockwise = false gives triangles facing -z (area vector z = -4 each for 4 x 2), against the vertex normals. MeshGenerators.cs:15 says "counter-clockwise seen from outside, ie normals point outward", but no text ties the winding of an open sheet to Normal. The library's own test Discs_FaceTheirNormals (GeneratorOrientationTests.cs:202) demands this for the disc generators. Same with (3,1) and the default Normal, and with Normal = -y and the default map. Existing tests set Clockwise = true to get +z, so a fix changes behaviour for users.
- O2: IndicesMap with equal axes, eg (1,1), passes the "Invalid IndicesMap" check and gives a rect collapsed to a line.
- O3: with the default map and normal +y, u runs along +x and v along +z, so a texture is mirrored seen from the normal side; TrivialBox3Generator with NoSharedVertices is not mirrored.
- O4: WantNormals = false still gives a DMesh3 with normals (0,1,0), from the constructor default; MakeNTMesh fills all normals with (0,1,0) whatever the generator made (its summary names only "vertices, triangles and groups").

## Extreme numbers
- EdgeVertices from 18920 on: the index array length 6 (N-1)^2 overflows int.
- CornerSteps below 0: index out of range instead of a clear refusal.
- Radius below half a float ulp of Width (S14): the arc points fold inwards by up to 2R, below the resolution of Width.
- Negative Width, Height or Radius: not checked, mesh turned over or folded.
