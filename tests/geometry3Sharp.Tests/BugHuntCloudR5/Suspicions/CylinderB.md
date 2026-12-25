# CylinderB: mesh_generators/CylinderGenerators.cs (read from the end)

CG = mesh_generators/CylinderGenerators.cs, MG = mesh_generators/MeshGenerators.cs

## Ticked members
- VerticalGeneralizedCylinderGenerator: Sections (0, 1, 2, 4; equal heights), Slices, Capped, NoSharedVertices, startCapCenterIndex, endCapCenterIndex, second call
- ConeGenerator: BaseRadius, Height, StartAngleDeg, EndAngleDeg, Slices, NoSharedVertices, cone_normal
- CappedCylinderGenerator: BaseRadius, TopRadius, Height, StartAngleDeg, EndAngleDeg, Slices, NoSharedVertices, groups 1 to 5
- OpenCylinderGenerator: BaseRadius, TopRadius, Height, StartAngleDeg, EndAngleDeg, Slices, NoSharedVertices
- Base: vertices, uv, normals, triangles, groups, Clockwise, WantUVs / WantNormals / WantGroups, MakeMesh / MakeDMesh / MakeSimpleMesh / MakeNTMesh,
  CircularSection, append_disc, append_rectangle, duplicate_vertex_span, estimate_normal

model.py is a double-precision port used only as a hand-calculation aid (Capped, Cone and VGC; Open by reading): no unused vertex, no unset entry,
closed after welding, orientation outward for ascending ranges (radii 2/1, height 3, ranges 0-360, 30-120, -40-230, both sharing modes).

## All suspicions
1. KEPT cone_normal swaps radius and height
2. KEPT VGC: normals ignore the profile; flat steps get radial normals
3. KEPT Open / Capped: side normals ignore the slant when BaseRadius != TopRadius
4. KEPT estimate_normal is not normalized
5. KEPT VGC: cap centre indices stay after a run without caps
6. KEPT Open / Capped wedge: u ends at (Slices-1)/Slices
7. OPEN EndAngleDeg < StartAngleDeg: inside out
8. OPEN negative Height: inside out
9. OPEN range above 360 (eg 0 to 450) counts as closed, rings overlap and the seam panel jumps back
10. OPEN Slices = 1 with a wedge: division by Slices - 1 = 0, NaN vertices
11. OPEN Slices = 2, full circle: two coincident panels, non-manifold, DMesh3 drops triangles
12. OPEN VGC with one section, Capped = false, NoSharedVertices = true: IndexOutOfRangeException
13. OPEN VGC: v follows y only, so a flat step has no texture height
14. OPEN TopRadius = 0 (also arrow TipRadius = 0): zero-area triangles at the tip
15. DROPPED group ids 4 / 5 swapped between the sharing modes: 4 is the start face and 5 the end face in both
16. DROPPED wrong vertex count or overlap of ring, centre, cap and wedge ranges: sums match in every mode, no entry unset
17. DROPPED wedge face UV order: (axis, 0 or 1) and (rim, 0 or 1) match the positions of all 8 / 6 vertices
18. DROPPED wrong end-cap ring in VGC with shared vertices: nRingSize * (Sections.Length - 1) is the last ring
19. DROPPED fYSpan = 0: replaced by 1, v = 0 everywhere, no division by zero
20. DROPPED seam at 359.99 to 360 degrees: the gap is below 0.01 degrees and the ring still closes
21. DROPPED float angle k * fDelta: a few float ulp of 2 pi, rounding
22. DROPPED cap normals and winding, both caps, both modes: (0,-1,0) and (0,1,0), triangles agree
23. DROPPED shared cone tip has the axis as normal: the only symmetric choice for one vertex
24. DROPPED "2*Slices triangles" for a wedge (it has 2*(Slices-1)): stated in the code comment CG:39
25. DROPPED Clockwise does not flip the normals: MG documents only the triangle orientation

## Kept
### 1. ConeGenerator.cone_normal (CG:342-348)
- Called by Generate for the ring and the unshared tips. No library caller of ConeGenerator outside tests and benchmarks.
- Input: BaseRadius 1, Height 4, angle 0. Expected (4,1,0)/sqrt(17) = (0.970, 0.243, 0). Got (1,4,0)/sqrt(17) = (0.243, 0.970, 0), 62 degrees off.
  Right only for R = H.
- Broken: "outward normal of the cone surface at the given angle" (CG:342). The formula in that same comment, "(R cos a, H, R sin a)", is itself wrong:
  the slant (-R,H) times (R,H) is H^2 - R^2, not 0.
- Existing test GeneratorOrientationTests.Cone_NormalsMatchTheSurface (R = 1, H = 2, expects (H,R,0)) should already be red on this copy.
- Test: Cone_RingNormalsArePerpendicularToTheSlant

### 2. VerticalGeneralizedCylinderGenerator normals (CG:414-416, 420)
- Called by Radial3DArrowGenerator: the flat underside of the arrow head and the head cone are wrong with default options.
- Input: sections (r,y) = (1,0) (1,1) (2,1) (2,2). Expected on the flat ring (0,-1,0). Got (cos a, 0, sin a), 90 degrees off.
- Broken: "eg a vase or a stepped cylinder" (CG:355), "want sharp edges" (CG:368: the two copies of a ring get the same normal), "generated per-vertex normals" (MG:25).
- Sibling already corrected: Curve3Axis3RevolveGenerator, "Surface normals" (docs/UPSTREAM_CHANGES.md:322).
- Test: GeneralizedCylinder_FlatStepHasVerticalNormals

### 3. OpenCylinderGenerator (CG:53-55) and CappedCylinderGenerator (CG:130-132) side normals
- Same mistake as 2, in two other loops that need their own correction.
- Input: radii 2 to 1, height 3, angle 0. Expected (3,1,0)/sqrt(10) = (0.949, 0.316, 0). Got (1,0,0), 18 degrees off.
- Broken: "or cone section if BaseRadius != TopRadius" (CG:9), "You get a cone unless BaseRadius = TopRadius" (CG:79), "with outward normals" (CG:82), MG:25.
- Test: ConeSection_SideNormalsFollowTheSlant

### 4. MeshGenerator.estimate_normal (MG:266-274)
- Called by Capped (CG:191, 193) and Cone (CG:319, 321) for the wedge faces with NoSharedVertices = true.
- Input: Capped R = 1, H = 10, 0 to 90 degrees. Expected length 1. Got sin(atan(R/H)) = 0.0995 on all 8 vertices. Cone R = 3, H = 4: 0.6 on the end face.
  Capped with TopRadius = 0: zero normal on the start face (those three points are collinear, so normalizing alone does not correct that one).
- Broken: MG:25 "generated per-vertex normals"; every other normal of these generators is normalized.
- Test: WedgeFaces_NormalsHaveUnitLength

### 5. VerticalGeneralizedCylinderGenerator cap indices (CG:371-374, set only at 450 and 456)
- Input: Slices 8, two sections, Generate with Capped = true, then with Capped = false. Expected -1 / -1. Got 18 / 19, with 18 vertices: both out of range.
- Broken: "output: vertex index of the center of the start (bottom) cap, -1 if not Capped" (CG:371, 373).
- Siblings: TubeGenerator (GenCylGenerators.cs, never reset). The revolve generators were corrected ("indices reset", docs/UPSTREAM_CHANGES.md:323).
- Test: GeneralizedCylinder_CapIndicesAreResetWithoutCaps

### 6. Wedge u (CG:50 and CG:127)
- Input: 0 to 90 degrees, Slices 5, NoSharedVertices = true. Expected u = 1 at the last ring vertex. Got 0.8 (0.5 for Slices = 2).
  A share of the full circle would be 0.25, so 0.8 fits that reading neither.
- Broken: "Set to true if you are going to texture this cylinder, otherwise last panel will not have UVs going from 1 to 0" (CG:23-24). It does not name wedges.
- Test: Wedge_TextureReachesTheEnd

## OpenContract
- 7: StartAngleDeg 90, EndAngleDeg 0: capped volume -1/2, cone -1/6 (Slices 2, unit sizes). MG:15 promises positive volume "by default", no text says that the
  range must ascend. Siblings: Open, and both generators of DiscGenerators.cs (triangles face down, normals up). Test: Wedge_DescendingAngleRangeIsNotInsideOut
- 8: negative Height: all closed shapes inside out, cap normals point inward. No text on the sign.
- 9: range above 360 degrees: accepted as closed, self-overlapping. No text.
- 10: Slices = 1 with a wedge: NaN positions, no refusal.
- 11: Slices = 2 with a full circle: no solid, no refusal.
- 12: one section: with caps a double disc, without caps IndexOutOfRangeException (shared vertices: a ring without triangles). Empty Sections throws from Last().
- 13: flat steps of VGC have zero extent in v.
- 14: radius 0 at an end keeps a full ring of coincident vertices and zero-area triangles.

## Extreme numbers
- cone_normal is (0,0,0) if sqrt(R^2 + H^2) is at most MathUtil.Epsilonf (Vector3f.Normalize); sizes of 1e-6 are above it.
