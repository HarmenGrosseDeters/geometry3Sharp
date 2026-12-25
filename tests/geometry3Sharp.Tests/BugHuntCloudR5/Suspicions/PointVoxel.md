# PointVoxel: PointsMeshGenerators.cs, VoxelSurfaceGenerator.cs

Nothing was built or run. Expected and actual values come from hand calculation and a python float32 simulation of the splat code.

## Public members, ticked

PointSplatsGenerator
- [x] PointIndices (0, 1, several; lazy; one-shot), PointIndicesCount (-1, exact, too small, too big, stale on a second call)
- [x] PointF (near, far), NormalF (+Z, -Z, near -Z, turned, long, short, zero), Radius (small, large, negative)
- [x] Generate(), second Generate(), static Generate(IList, ...)
- [x] inherited: Clockwise, WantNormals, WantUVs, WantGroups, vertices, normals, uv, triangles, groups, MakeDMesh, MakeSimpleMesh, MakeNTMesh

VoxelSurfaceGenerator (the only IBinaryVoxelGrid in the library is Bitmap3)
- [x] Voxels (3 unequal dimensions, empty, 0 dimension, own grid with negative Min), SkipInteriorFaces x CapAtBoundary (4 pairs)
- [x] Clockwise, ColorSourceF, MaxMeshElementCount (0, 4, 5, 23, 24, MaxValue), Meshes, Generate() twice

## All suspicions

| # | Suspicion | Result |
|---|---|---|
| 1 | Splat corners computed in a float frame: wrong far from the origin | KEPT |
| 2 | Short normals (length <= 1.19e-7) are zero for the frame, not for the stored normal | KEPT |
| 3 | ColorSourceF is called once per face, not per block | OpenContract, test |
| 4 | PointIndicesCount wrong or stale | OpenContract |
| 5 | PointIndices that can be enumerated only once | OpenContract |
| 6 | Zero normal | OpenContract |
| 7 | WantUVs = true gives no UVs | OpenContract |
| 8 | Splat faces against its normal | dropped: (0,R) turned by +120 degrees twice is CCW about frame Z = normal |
| 9 | Normal -Z or near -Z | dropped: FromTo has a branch; exactly -Z gives a half turn about X, area vector -Z |
| 10 | Long normals (up to 1e7) | dropped: normalized in FromTo; float square overflows only above 1.8e19 |
| 11 | Clockwise = true leaves the normals (both classes) | dropped: the base class says it reverses the triangle orientation only (MeshGenerators.cs:39-42) |
| 12 | Negative Radius flips the splat | dropped: a half turn in its plane, same orientation |
| 13 | Large Radius: about 1e-7 relative error | same cause as 1 |
| 14 | GridBounds.Max taken as inclusive | dropped: exclusive (Bitmap3.cs:10), Generate subtracts One before the inclusive Contains |
| 15 | Bitmap3.Get wraps for an index outside the grid | dropped for the generator: Get is only called inside the bounds |
| 16 | Face corners, normals and neighbour offsets in different order | dropped: all 6 faces computed, both triangles outward, all corners on the face plane |
| 17 | Option pairs | dropped: interior faces only with SkipInteriorFaces = false, boundary faces only with CapAtBoundary = true, independent |
| 18 | MaxMeshElementCount exceeded or meshes left empty | dropped: whole voxel (4f vertices, 2f triangles) counted first, inclusive limit, voxel without faces skipped |
| 19 | Second Generate appends, or empties the list the caller holds | dropped: a new list each time |
| 20 | Big indices | dropped: centre +- 0.5 is exact in double for every int; at int.MaxValue the neighbour wraps and counts as outside, which is right |
| 21 | No voxel set | dropped: one empty mesh, Meshes[0] works |
| 22 | Colours lost in the 2nd mesh | dropped: append_mesh enables them for each mesh |

## Kept

### 1. Splats in single precision
- Method: PointSplatsGenerator.Generate, PointsMeshGenerators.cs:35-37, 44, 48-50. No caller in the library; one existing test (near the origin).
- Input: one point (5000000.3, 4000000.6, 100.25), normal (0,0,1), Radius 0.1.
- Expected: area 3 sqrt(3)/4 * 0.01 = 0.0129904, each corner 0.1 from the point.
- Got: all three corners (5000000.5, 4000000.5, 100.25): area 0, distance 0.2236.
- Smaller case: point (1000.3, -2000.7, 10.1), Radius 0.001 gives area 1.2517e-6 instead of 1.2990e-6 (3.6 % off).
- Broken promise: PointsMeshGenerators.cs:8 "Create a mesh that contains a planar element for each point and normal". PointF, Radius and `vertices` are double.
  Frame3f.cs:13-14: "Use Frame3d when the origin requires double precision (for example, UTM or large world coordinates ...)".
- Siblings (read only where they build the frame): TubeGenerator (GenCylGenerators.cs:101, 126), Curve3Axis3RevolveGenerator, Curve3Curve3RevolveGenerator
  (RevolveGenerator.cs:57, 108, 110, 221, 232, 237, 288, 290) cast double positions to a float frame too.
- Test: PointSplats_FarFromOrigin_KeepTheirPlaceAndSize

### 2. Short normals
- Method: PointSplatsGenerator.Generate, line 44 against line 45. Line 45 normalizes in double (limit 2.2e-16). Line 44 casts the raw normal to float;
  Vector3f.Normalized returns zero for length <= 1.19e-7, and FromTo then returns the identity.
- Input: point 0, Radius 1, normal (1e-8, 0, 0) = cross product of (0,1e-4,0) and (0,0,1e-4).
- Expected: area vector (1.2990, 0, 0). Got: (0, 0, 1.2990), with the stored vertex normals (1,0,0): 90 degrees apart.
- Broken promise: same line 8 "planar element for each point and normal"; Quaternionf.cs:247 "this function can take non-normalized vectors vFrom and vTo".
- Fixing 1 with Frame3d would probably fix this too, but the causes differ: normalizing n before the frame fixes only this one.
- Sibling: every `new Frame3f(p, n)` with an unnormalized n, eg MeshEditor.cs:1030, 1035 (not checked further).
- Test: PointSplats_ShortNormal_TriangleIsPerpendicularToIt

## OpenContract
- ColorSourceF: "we assign colors to each block" (VoxelSurfaceGenerator.cs:21), but it is called once per exposed face (line 89): a random or counting function
  gives one block up to 6 colours. A pure function of the index is right. Test: VoxelSurface_ColorSource_GivesOneColorPerBlock.
- PointIndicesCount: too small (also stale after PointIndices changed) throws IndexOutOfRangeException; too big adds 3 vertices at (0,0,0) with zero normals
  per missing point, and MakeSimpleMesh keeps the triangles (0,0,0). The comment says only that it avoids Count().
- PointIndices that can be read only once: Count() uses it up; the result is N*3 vertices at the origin and no splat. Not documented.
- Zero normal: a splat in the XY plane with stored normal (0,0,0).
- WantUVs = true: no UVs, without a word (uv is always null).
- Bitmap3.Get / Set outside the grid can address another row, eg Get(-1,1,0) reads (dx-1,0,0). The interface does not say what outside means.

## Extreme numbers
- Normals longer than 1.8e19: the float square overflows, FromTo gets zero, same effect as 2.
- More than 7e8 points: N * 3 overflows int. Bitmap3 dimensions with a product above 2^31 overflow (Bitmap3.cs:32).
