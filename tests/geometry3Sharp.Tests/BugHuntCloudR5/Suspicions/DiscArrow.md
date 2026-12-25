# DiscArrow: TrivialDiscGenerator, PuncturedDiscGenerator, Radial3DArrowGenerator

Files: `mesh_generators/DiscGenerators.cs` (108 lines), `mesh_generators/ArrowGenerators.cs` (39 lines). Also read: `CylinderGenerators.cs`,
`MeshGenerators.cs`, the callers. No guide or design note names the three classes; `docs/UPSTREAM_CHANGES.md:78` names the arrow (faces outward).
Library callers: none (tests only). They are public API.

## Public members checked

- [x] TrivialDisc.Radius (1, 0, negative, 1e-6, 1e7), StartAngleDeg / EndAngleDeg (full, partial, shifted, equal, above 360), Slices (0, 1, 2, 32)
- [x] PuncturedDisc.OuterRadius / InnerRadius (default, 0 / 1, 0 / 0, equal, inner > outer), StartAngleDeg / EndAngleDeg, Slices (0, 1, 2, 32)
- [x] Radial3DArrow.StickRadius, StickLength, HeadBaseRadius (also < StickRadius), TipRadius (0 and > 0), HeadLength (0, negative)
- [x] inherited by the arrow: Sections, Slices, Capped, NoSharedVertices, startCapCenterIndex, endCapCenterIndex, Clockwise
- [x] outputs vertices, uv, normals, triangles, groups (null), second Generate() with other options (all arrays are new)
- [x] orientation by hand: disc (A, O, B) and annulus (inner k, inner k+1, outer k+1) both face +Y

## Kept

### 1. The arrow overwrites the inherited options NoSharedVertices and Capped
- Method: `Radial3DArrowGenerator.Generate`, `ArrowGenerators.cs:25-26` (`Capped = true; NoSharedVertices = true;`).
- Input: `Slices = 16, NoSharedVertices = false`; and `Slices = 16, Capped = false`.
- Expected: 4 * 16 + 2 = 66 vertices, closed (128 triangles, 192 edges, V - E + F = 2); and 3 * 32 = 96 triangles, startCapCenterIndex -1.
- Got: 136 vertices, 134 boundary edges; 128 triangles, startCapCenterIndex 102. The caller's fields are changed to true, too.
- Broken: `CylinderGenerators.cs:368` "set to true if you are going to texture this or want sharp edges (default true; the mesh is then not closed)";
  `:365` "add flat caps at the first and last section"; `:371` "-1 if not Capped". Nothing on the arrow says that the options are ignored.
- Siblings: none in these files. Test: `Arrow_InheritedOptionsAreHonoured`.

### 2. A range above 360 degrees folds the disc
- Method: `TrivialDiscGenerator.Generate` (`DiscGenerators.cs:18,34,47`), `PuncturedDiscGenerator.Generate` (`:71,81,98`): any range > 359.99 counts
  as "full", but the step is the unclamped range / Slices.
- Input: `EndAngleDeg = 450` (32 slices).
- Expected: a disc covered once (32-gon area 3.1214), all triangles up; or a refusal.
- Got: step 14.0625, last slice at 435.94 = 75.94 degrees, the closing triangle goes back to 0. Disc: 1 of 32 triangles faces down, area 4.2512.
  Annulus: 2 of 64 face down, area 3.1884 instead of 2.3411. With 720 degrees nothing faces down, but the area is 6.1229 (covered twice).
- Broken: `MeshGenerators.cs:15` "triangles are counter-clockwise seen from outside, ie normals point outward"; `DiscGenerators.cs:47` "close disc if we went all the way".
- With 32 slices the fold starts above 360 * 32 / 31 = 371.6 degrees; from 360 to there the disc is right, but unevenly sliced.
- Siblings: `OpenCylinderGenerator` (`CylinderGenerators.cs:34,44`), `CappedCylinderGenerator` (`:102,119`), `ConeGenerator` (`:246,263`).
- Test: `Discs_RangeAbove360_DoesNotFoldBack`.

### 3. A partial disc with one slice has NaN vertices
- Method: both discs, `DiscGenerators.cs:34-36` and `:81-84`: step = range / 0 = infinity, angle of slice 0 = 0 * infinity = NaN.
- Input: `EndAngleDeg = 90, Slices = 1`.
- Expected: slice 0 at StartAngleDeg, ie (1, 0, 0), and 0 triangles; or a refusal.
- Got: disc: 1 of 2 vertices NaN; annulus: 2 of 2 vertices NaN (and their UVs). MakeDMesh passes them on without an error.
- Broken: `DiscGenerators.cs:19` "a partial disc has one segment less than slices", so one slice is 0 segments and its vertex is defined.
- Siblings: `CylinderGenerators.cs:44,119,263` (wedges). Test: `PartialDiscs_OneSlice_FiniteVertices`.

### 4. A punctured disc collapsed to a point has NaN UVs
- Method: `PuncturedDiscGenerator.Generate`, `DiscGenerators.cs:82`: `fUVRatio = InnerRadius / OuterRadius` = 0 / 0.
- Input: `InnerRadius = 0, OuterRadius = 0, Slices = 8`.
- Expected: finite UVs, as TrivialDisc with Radius = 0 gives. Got: 8 of 16 UVs (the inner ring) NaN; the vertices are right (0, 0, 0).
- Broken: no written promise beyond `MeshGenerators.cs:24` "generated per-vertex UVs"; the weakest of the four.
- Test: `PuncturedDisc_CollapsedToAPoint_FiniteUVs`.

## OpenContract

- `InnerRadius > OuterRadius` (2 and 1): all 64 triangles face down while all normals are +Y, inner UVs from -0.5 to 1.5. The names imply inner <= outer,
  nothing says it. Test `PuncturedDisc_InnerLargerThanOuter_FacesItsNormals`.
- The underside of the arrow head (step at y = StickLength) has the same V (2/3) on both rings: 32 triangles without UV area, although NoSharedVertices is
  "if you are going to texture this". Cause in `VerticalGeneralizedCylinderGenerator` (`CylinderGenerators.cs:406`: V from the height only).
  Test `Arrow_HeadUnderside_HasUVArea`.
- The default arrow (TipRadius = 0) has 32 triangles of zero area: 16 of the top cap and 16 of the last span. No test.
- `InnerRadius = 0`: the inner ring is n vertices at the origin, so half of the triangles have zero area and there is a boundary loop of length 0. No test.
- Slices = 0: IndexOutOfRangeException (full) or OverflowException (partial) without a message. No test.

## Dropped

- Radial normals of the arrow under the head and on the cone: known (base class).
- Cap centre indices of the arrow stale: refuted here, the arrow is always capped; 6 * 17 = 102 and 103 are right.
- EndAngleDeg < StartAngleDeg gives reversed triangles: known.
- Disc UVs are mirrored seen from +Y: refuted as a defect, `TrivialRectGenerator` has the same handedness (`PlaneGenerators.cs:78-87`).
- Normals do not turn with Clockwise: refuted, `MeshGenerators.cs:37-40` promises only the reversed triangle orientation.
- Slices means vertices, not segments, on a partial disc: documented (`DiscGenerators.cs:19`).
- Range between 359.99 and 360 is closed: tolerance by design.
- StickLength + HeadLength summed in float (1e7 + 0.5): below 1 ulp of StickLength, rounding.
- HeadBaseRadius < StickRadius, HeadLength = 0: refuted, orientation right or collapsed as expected.
- Negative Radius: refuted, a rotation by 180 degrees, orientation right.
- Negative StickLength / HeadLength: the base needs sections "ordered along +Y"; misuse.
- Full disc with 1 or 2 slices: refuted, area 0 is right.
- Second Generate() on one disc: refuted, no state kept.

## Extreme numbers

- OuterRadius below about 1e-38 times InnerRadius: the UV ratio overflows to infinity.
