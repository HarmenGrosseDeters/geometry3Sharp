# CylinderA: mesh_generators/CylinderGenerators.cs (CG) and its base MeshGenerators.cs (MG)

Method: read in full, hand calculation, and `sim.py` (an independent Python transcription; float32 for the angles). No dotnet run, Tests.cs is not compiled.

## Public members ticked
"Checked" = triangles (orientation, unused vertices, open edges by position, volume), normals (length, agreement with faces), UV range, groups.
- [x] OpenCylinderGenerator: BaseRadius, TopRadius (unequal: K2), Height, StartAngleDeg, EndAngleDeg (0-360, 30-150, 200-470; descending: O1), Slices (2, 3, 5, 9, 16), NoSharedVertices
- [x] CappedCylinderGenerator: same options; groups 1-5 correct; caps, cap centres, wedge faces (K3, K4), radius 0 at either end
- [x] ConeGenerator: BaseRadius, Height, angles, Slices, NoSharedVertices; ring normals and tip normals (K1), tip count, wedge faces (K3)
- [x] VerticalGeneralizedCylinderGenerator: Sections (1, 2, 3, 4; equal heights), Slices, Capped, NoSharedVertices, startCapCenterIndex, endCapCenterIndex (first call right, second call K5)
- [x] Base: Generate, vertices, uv, normals, triangles, groups, WantUVs, WantNormals, WantGroups (K6), Clockwise, MakeMesh(SimpleMesh) (K6, K7), MakeSimpleMesh, MakeMesh(DMesh3), MakeDMesh, MakeMesh(NTMesh3), MakeNTMesh, CircularSection
- [x] Protected helpers used here: duplicate_vertex_span, append_disc, append_rectangle, estimate_normal (K3). append_2d_disc_segment and bilerp / lerp are not used by this file: read only.

## All suspicions
Kept: K1-K7 below. Open contract: O1-O8. Dropped:
- D1 orientation of sides, closing panel, caps, wedge faces (all 3 generators, shared or not, turned and non-convex wedges): correct by cross products and sim.
- D2 vertex and triangle counts, face block offsets, unused vertices: match in every variant.
- D3 groups of CappedCylinder, second call with another Slices: arrays are allocated anew, right.
- D4 VGC ring index with duplicated inner rings, top cap start in the shared case: right for 2-4 sections.
- D5 closed + NoSharedVertices: u = k / Slices reaches 1 at the seam: right.
- D6 seam vertex k = Slices differs from k = 0 by about 2e-7 * R, angles in float: rounding (1 float ulp).
- D7 tiny wedge at a large start angle (90 to 90.001 degrees) has uneven steps: 1 ulp of the float input moves it as much.
- D8 359.99 < range < 360 counts as closed: the gap goes into the last panel, no wrong mesh.
- D9 radius 0 (cone by TopRadius = 0): collapsed triangles, but topologically closed, right volume.
- D10 "2*Slices triangles" (CG:10) against 2*(Slices-1) for a wedge: CG:39 says so.
- D11 tip normal of the shared cone is the axis: usual choice, stated by the existing test.

## Kept

### K1 ConeGenerator.cone_normal swaps radius and height (sure)
- Callers: ring and tip normals of ConeGenerator, both NoSharedVertices settings. ConeGenerator is not used elsewhere in the library, only by tests, benchmarks and the guide.
- Input: BaseRadius 1, Height 2. The slope line is (-1, 2, 0), so the normal at angle 0 is (2, 1, 0) / sqrt 5 = (0.894, 0.447, 0). Code: (0.447, 0.894, 0), 36.9 degrees off; right only for R = H. A flat cone (R 10, H 0.1) is off by about 89 degrees.
- Broken promise: CG:342 "outward normal of the cone surface at the given angle"; the formula in the same comment is wrong too. (R cos a, H, R sin a) is not perpendicular to (-R cos a, H, -R sin a) unless R = H.
- By reading, the existing test GeneratorOrientationTests.Cone_NormalsMatchTheSurface expects (H, R, 0) with R = 1, H = 2, so it should already be red on this copy.
- Test: Cone_RingNormalIsPerpendicularToTheSlopeLine

### K2 Tapered and stepped sides get horizontal radial normals (sure of the values; promise is the definition of a normal)
- Input: frustum 2 / 1 / height 1: normal at angle 0 is (H, Rb - Rt, 0) = (1, 1, 0) / sqrt 2, code (1, 0, 0), 45 degrees off. Stepped cylinder (2,0) (2,1) (1,1) (1,3): the step faces +y, its normals are horizontal (dot 0, 90 degrees off).
- Broken promise: MG:25 "generated per-vertex normals", MG:15 "ie normals point outward"; CG:9 and CG:79 offer the cone section, CG:355 "a stepped cylinder", CG:368 "sharp edges". ConeGenerator computes a slope normal for the same solid as TopRadius = 0.
- Siblings: CG:53 (Open), CG:130 (Capped), CG:414 (VGC), so also Radial3DArrowGenerator (head and its underside). TubeGenerator documents its limit (GenCylGenerators.cs:18), these do not.
- Test: TaperedAndSteppedSides_NormalsMatchTheSurface

### K3 estimate_normal does not normalize the cross product (sure)
- Callers: wedge faces of CappedCylinder (4 and 5) and Cone (end face) with NoSharedVertices.
- Input: cylinder R = H = 1, 0-90 degrees: length 1 expected, 1/sqrt 2 = 0.707 given, both faces. Cone R 1, H 2: end face 1/sqrt 5 = 0.447 (start face 1: right angle).
- Broken promise: MG:25-26 normals; all other normals are normalized. MG:266 takes unit edges, but they are not perpendicular, so the length is sin(angle).
- Test: WedgeFaces_NormalsHaveUnitLength

### K4 Wedge face normal is estimated from a collapsed corner when one radius is 0 (sure)
- Input: CappedCylinder TopRadius 0, 0-90 degrees, NoSharedVertices: start face (area 0.5) should have (0,0,-1), code (0,0,0) since vertices 1 and 2 of the estimate coincide. BaseRadius 0: same at the end face. Normalizing (K3) does not cure it.
- Broken promise: CG:79 "You get a cone unless BaseRadius = TopRadius", CG:76 wedges supported.
- Sibling: none (ConeGenerator uses other corners).
- Test: WedgeFaces_ZeroRadius_NormalIsNotZero

### K5 VGC keeps the cap centre indices of an earlier call (sure)
- Input: 2 sections, 8 slices, shared; Generate with Capped, then Capped = false and Generate. Expected -1 / -1, code 16 / 17 with only 16 vertices, so an index out of range.
- Broken promise: CG:371 and CG:373 "-1 if not Capped". The Revolve generators reset them at the start of Generate.
- Test: GeneralizedCylinder_CapCentersAreResetWithoutCaps

### K6 MakeSimpleMesh / MakeMesh(SimpleMesh) drops the groups (sure of the values, fairly sure of the promise)
- Input: CappedCylinder, 8 slices: expected 16 / 8 / 8 triangles in groups 1 / 2 / 3, code: all 32 in group 0. MG:57 calls AppendTriangles(triangles) without groups; SimpleMesh then writes 0 (SimpleMesh.cs:214).
- Broken promise: MG:36 "if false, triangle groups are not copied into the output mesh" (default true), CG:81.
- Siblings: every generator with groups. DMesh3 and NTMesh3 paths are right.
- Test: CappedCylinder_SimpleMeshKeepsTheGroups

### K7 MakeMesh(SimpleMesh) does not offset the indices on a mesh that is not empty (values sure, promise likely)
- Input: cylinder radius 1, then radius 2, into one SimpleMesh: all 32 triangles of the second use vertices of the first.
- Broken promise: MG:53 "Append the generated vertices and triangles to m". Only the DMesh3 (MG:68) and NTMesh3 (MG:141) overloads ask for an empty mesh. No library caller does this.
- Test: MakeMesh_SimpleMesh_SecondPartUsesItsOwnVertices

## OpenContract
- O1 EndAngleDeg < StartAngleDeg (90 to 0): the whole wedge is inside out, volume -0.765 instead of +0.765, in all three wedge generators. MG:15-16 promises positive volume without a condition, but nothing says which order of angles is allowed. Test: CappedCylinder_DescendingAngles_PositiveVolume
- O2 wedge: side u ends at (Slices-1)/Slices, not 1 (Slices 2: 0.5), since t divides by Slices while there are Slices-1 panels. CG:23 speaks of the closed case only.
- O3 range above 360 (0-720): the surface wraps twice, volume doubled.
- O4 wedge with Slices = 1: division by 0, NaN vertices without an error; closed with Slices 1 or 2: no solid. No minimum is documented.
- O5 VGC with one section, Capped = false, NoSharedVertices = true: IndexOutOfRangeException; with shared vertices a mesh without triangles.
- O6 VGC v is the height fraction, so a horizontal step has zero UV area.
- O7 negative Height: inside out.
- O8 UV handedness differs: sides, top cap and start face mirrored seen from outside, bottom cap and end face not.

## Extreme numbers
- cone_normal: R and H both below about 1e-7 give a zero normal (Normalize epsilon 1.19e-7).
- Slices around 1e6: float angles make the panels uneven by several percent.
