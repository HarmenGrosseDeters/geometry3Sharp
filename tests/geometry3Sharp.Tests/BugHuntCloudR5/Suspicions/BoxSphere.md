# BoxSphere: `mesh_generators/BoxGenerators.cs`, `mesh_generators/SphereGenerators.cs`

"BoxGenerators:n" and so on are lines of the file. "By hand calculation" here includes a python model of `GridBox3Generator.Generate` (same loops, same tables).

## Public members checked

- [x] `TrivialBox3Generator.Box`: turned, shifted, unequal, flat. Table `gIndices.BoxFaces` against `Box3d.Corner`: all 6 faces wind outward; `BoxFaceNormals` match
- [x] `TrivialBox3Generator.NoSharedVertices`: 8 / 24 vertices, 12 triangles, closed / open as documented
- [x] `TrivialBox3Generator.normals`: from `v - Box.Center` (right when shifted), face normals from `Box.Axis` (right when turned)
- [x] `TrivialBox3Generator.uv`: square per face (not shared), all 0 (shared, OC1)
- [x] `TrivialBox3Generator.groups`: null in both modes (the base class allows null)
- [x] `GridBox3Generator.Box`: straight and unequal right; turned S1; flat S3; shifted S4
- [x] `GridBox3Generator.EdgeVertices`: 0, 1, negative become 2 ("minimum 2"); 2, 3, 8 give 8 + 12(N-2) + 6(N-2)^2 vertices and 12(N-1)^2 triangles
- [x] `GridBox3Generator.NoSharedVertices = true`: positions, winding, normals, UVs, groups right, also turned, shifted and flat
- [x] `GridBox3Generator.groups`: face index 0..5 in both modes
- [x] `Sphere3Generator_NormalizedCube.Radius`; `Box` turned S1, flat S2, unequal right, shifted right (position and normals)
- [x] `Sphere3Generator_NormalizedCube` triangle count, "on the sphere", smooth normals with both `NoSharedVertices` settings; `NormalizationTypes` (the field is not public)
- [x] `Clockwise` (swaps two indices, in both classes and modes), `WantUVs` / `WantNormals` / `WantGroups` (base class)
- [x] second `Generate()` on one instance, also after changing `NoSharedVertices` or `EdgeVertices`: all arrays are new

## All suspicions

1. KEPT S1: shared grid derives the corner's integer coordinates from the sign of the WORLD coordinates; wrong for a turned box
2. KEPT S2: sphere divides by `Box.Extent`; 0 / 0 for a flat box
3. KEPT S3: flat box, shared grid: unused array entries stay (0,0,0) and become vertices
4. KEPT S4: shared grid normals on box edges use `v.Normalized` without `Box.Center`
5. OPEN OC1: shared vertices: UV is (0,0) on all box edges, but (tx,ty) inside the faces
6. OPEN OC2: shared grid normals on edges of an unequal box lean along the edge
7. OPEN OC3: left-handed box axes give an inside-out mesh
8. OPEN OC4: `MeshEditor.AppendBox(size)` passes `size` as half-extent
9. Dropped: `bilerp` called with (v00, v01, v11, v10). The declaration is (v00, v10, v11, v01) with x along the second argument, so the call is right
10. Dropped: integer `lerp` / `bilerp` misses an edge key by rounding. The exact value is an integer, the error is below 1e-9, `Math.Round` gives it
11. Dropped: face 0 {1,0,3,2} wound inward. (-x) x (+y) = -z, outward
12. Dropped: `Sqrt` of a negative number in the cube mapping. The smallest value is 1 - 1/2 - 1/2 + 1/3 = 1/3
13. Dropped: `Clockwise` does not flip the normals. The comment promises only the triangle orientation, and outward normals are what a clockwise renderer needs
14. Dropped: sphere mapping distorted by unequal extents. Each axis is divided by its own extent, so the cube coordinates are in [-1,1]
15. Dropped: small box far away (half-extent 1e-6 at 1e7) distorts the sphere grid by about 1e-3. That is what 1 ulp of the center does: rounding
16. Dropped: two triangles with the same three rim vertices in a flat box (would be refused). The two sides cut different corners (diagonals 1-3 and 0-2)
17. Dropped: turned box gives more vertices than allocated (index out of range). At most 8 + 12(N-2) edge keys and (N-2)^2 inner vertices per face

## Kept

### S1. Turned box loses corners and volume (shared vertices, the default)
- Method: `GridBox3Generator.Generate`, BoxGenerators:143-147 (`v.x < 0 ? 0 : N - 1` with `v` in world axes instead of along `Box.AxisX/Y/Z`).
- Called by: no library code; the public generator, also the base of `Sphere3Generator_NormalizedCube`.
- Input: half-extents (2, 0.5, 1), axes (0.8,0.6,0), (-0.6,0.8,0), (0,0,1), center 0, EdgeVertices 3.
- Expected: 48 triangles, volume 8 * 2 * 0.5 * 1 = 8.
- Code: corners (1.9,0.8) and (1.3,1.6) both get (N-1,N-1), (-1.9,-0.8) and (-1.3,-1.6) both (0,0). 32 of 48 triangles have a repeated vertex and are
  skipped by `MakeDMesh`: 16 triangles, volume 2. The mesh is still closed, so `IsClosed` does not show it. With EdgeVertices = 2: 4 triangles, volume 0; 8: 196 of 588, volume 5.88.
- How often: 304 of 500 random turns of a cube, 449 of 500 of a 1x2x3 box. A cube turned only about z is mostly right.
- Broken promise: "box to generate, can be oriented (Box3d stores center, axes and half-extents)" (BoxGenerators:80); "2*(EdgeVertices-1)^2 triangles per face" (BoxGenerators:73).
- Sibling: the sphere inherits it: same box, Radius 1, EdgeVertices 8: volume 2.34 instead of 4.10, 196 instead of 588 triangles ("giving 12*(EdgeVertices-1)^2 triangles", SphereGenerators:13). `TrivialBox3Generator` is right.
- Test: `GridBox_TurnedBox_KeepsAllCornersAndVolume`

### S2. Sphere collapses to a point if the box is flat
- Method: `Sphere3Generator_NormalizedCube.Generate`, SphereGenerators:39-41 (division by `Box.Extent`).
- Called by: no library code; demos and tests use the default box, one demo a box with half-extents 1 at a center (Cleavestone TerrainMeshOps.cs:97-99).
- Input: `Box = new Box3d(new Vector3d(1,2,3))` (the constructor that takes only the center, half-extents 0), Radius 2. One zero extent is enough.
- Expected: every vertex at distance 2 from (1,2,3).
- Code: 0 / 0 = NaN; `Normalize` of a NaN vector takes the `else` branch and sets 0; every vertex = (1,2,3), distance 0, normal 0. No error, all values finite.
- Broken promise: "The sphere is centered at Box.Center" and "All vertices lie exactly on the sphere" (SphereGenerators:12-13).
- A fix may also refuse such a box; then the test has to change.
- Test: `Sphere_BoxGivenByCenterOnly_VerticesLieOnSphere` (not shared, so S1 and S3 play no part)

### S3. Flat box: stray vertices at the world origin (shared vertices, the default)
- Method: `GridBox3Generator.Generate`, BoxGenerators:93 (array size) and 143-147. With extent 0 both sides have `v.z = 0`, so both get N-1 and share their rim; fewer vertices are written than allocated.
- Same statement as S1, but a separate mistake: taking the sign along the box axes repairs S1 and not S3; taking the integer coordinates from the corner index repairs both.
- Input: center (100,0,0), half-extents (1,1,0), EdgeVertices 4.
- Expected: all vertices in [99,101] x [-1,1] x {0}.
- Code: 56 allocated, 20 written, 36 vertices at (0,0,0); `GetBounds()` starts at x = 0 instead of 99. Also 72 of 108 triangles have a repeated vertex (`MakeSimpleMesh` keeps them). A flat box at the origin hides it.
- Broken promise: `MakeMesh`: "vertex i of the generator becomes vertex ID i" makes them mesh vertices; "Generate a mesh of a box" (BoxGenerators:72); `Box3d` allows extent 0 ("nonnegative half-extents", math/Box3.cs:8).
- Siblings: `TrivialBox3Generator` and `NoSharedVertices = true` are right. The stray vertices also appear in S1.
- Test: `GridBox_FlatBox_HasNoVerticesOutsideTheBox`

### S4. Shifted box: normals on edges and corners point into the box (shared vertices, the default)
- Method: `GridBox3Generator.Generate`, BoxGenerators:172 (`v.Normalized`, `Box.Center` missing).
- Input: center (10,0,0), half-extents (1,1,1), EdgeVertices 3.
- Expected: n.(v - center) > 0 at every vertex (convex box, center inside); eg at (9,-1,0) the direction (-1,-1,0)/sqrt 2.
- Code: (9,-1,0)/sqrt 82 = (0.994,-0.110,0), n.(v - center) = -0.883. Wrong side at 8 of the 20 edge and corner vertices. A box edge through the origin gives a zero normal there.
- Broken promise: "normals point outward" (MeshGenerators.cs:15). The sibling says "vertex normals point diagonally away from the center" and does subtract it (BoxGenerators:9 and 30).
- Siblings: `TrivialBox3Generator` right; the sphere overwrites the normals.
- Test: `GridBox_ShiftedBox_EdgeNormalsPointOutward`

## OpenContract (no tests)

- OC1: `GridBox3Generator` shared (and the sphere): `uv` is (0,0) at all edge and corner vertices but (tx,ty) inside the faces, so the outer ring of each face has a torn texture. Not documented; the code only has "what to do for UVs in this case ?!?" (BoxGenerators:31, for the trivial box).
- OC2: `GridBox3Generator` shared, centered at 0, half-extents (100,1,1): the normal at edge point (50,1,1) is (0.9996,0.020,0.020), almost along the edge; the bisector of the two faces is (0,0.707,0.707). The grid class does not say which normal it means.
- OC3: a left-handed `Box3d` (axes X, Y, -Z) gives inside-out triangles in all three generators, the face normals stay outward. "Orthonormal axes" does not say right-handed; docs/UPSTREAM_CHANGES.md:41 puts it on the producer of the box.
- OC4: outside the two files: `MeshEditor.AppendBox(..., size)` uses `size` as half-extent, the box is 2 * size wide (mesh/MeshEditor.cs:995). `size` has no comment.

## Extreme numbers

- `EdgeVertices` above 7724: 3 * 12 * (N-1)^2 exceeds the int range, the array size overflows.
- Negative `Extent` or negative `Radius`: inside out (`Box3d` demands nonnegative extents).
- `TrivialBox3Generator` with all half-extents below about 1e-16: normals are 0 (`Normalized` threshold).
