# FractureB: mesh_ops/SolidFracture.cs, mesh_ops/SolidFracture.Rough.cs

Hand calculation only, nothing was built or run. The noise values come from a python copy of `noise()` and `split_long_edges`.

## Public members

- `Piece.Mesh`, `Volume`: checked (closed soups, volume about a vertex, recomputed after roughness). `SeedIndex`: checked, ties go to the lowest index.
- `Contact.PieceA/PieceB/Area`, `Contacts`: checked, also after merging and roughness.
- `Solid`, `Seeds`: checked, not modified; unused vertices and id gaps are handled (`SourceTriangle` is an id of `Inputs[0]`).
- `MinPieceFraction`: checked (0, 0.01, large; the mean uses the seed count, as documented).
- `Roughness`: S3. `RoughnessSize`: S4 (small solids). `RoughnessSeed`: checked.
- `InteriorGroupID`, `InteriorGroup`: S2; default group checked (no groups, negative groups, int.MaxValue).
- `ReadOneSide`, `DoubledInput`, `Cancellation`, `Status`, `Error`, `Pieces`: checked. `SeedsMoved`: OpenContract.
- `RandomSeeds`: S1. `ImpactSeeds`: checked. `Compute`: checked, second call on one instance too.

## Kept

### S1 RandomSeeds uses the height for z
- Method: `RandomSeeds`, SolidFracture.cs, `box.Min.z + rng.NextDouble() * box.Height`. `Height` is the y extent, z is `Depth` (AxisAlignedBox3d.cs:90).
- Callers: benchmarks SolidFractureRough and LigniteFeatureProbes, every user of the guide; no other library file.
- Input: box 1 x 1 x 4, 200 seeds. Expected about 100 with z > 2 (standard deviation 7). Code: 0, all z are in [0, 1].
- Same cause: a bar long in y wastes tries (1 x 2000 x 1: one try in 2000 hits), so fewer seeds than asked for a solid that fills its box.
- Promise: "seeds spread evenly inside the solid" (summary of `RandomSeeds`); "`SolidFracture.RandomSeeds` spreads them evenly" (docs/guides/booleans-and-imprint.md:929).
- Siblings: none in these files. Why the tests miss it: cubes, and a pillar that is long in y.
- Test: `RandomSeeds_FillABarThatIsLongInZ`

### S2 Rough faces move the border between two groups of the solid
- Method: `move_vertices`, SolidFracture.Rough.cs. A surface vertex moves if its surface triangles lie in one plane; their groups are not compared.
- Callers: `Compute` with `Roughness > 0`.
- Input: unit cube, the two triangles of the top in groups 1 and 2, cut x = 0.5, Roughness 0.04, RoughnessSize 0.4, RoughnessSeed 1. The cut crosses the border at (0.5, 0.5, 1).
- Expected: area of group 1 over all pieces = 0.5. Code: the vertex moves by 0.3 of its shortest edge (about 0.06), nearly square to the border (noise 0.626, -0.659), so the area is off by about 0.7 * 0.019 = 0.013.
- Promise: "Triangles on the solid's surface keep the group of the solid's triangle" (`InteriorGroupID`); "the solid's surface keeps its groups" (guide:932).
- Siblings: none; without roughness the partition keeps every input triangle apart, so the border is exact.
- Test: `RoughFaces_KeepTheBorderOfTwoGroupsOnAFlatSide`

### S3 Rough faces leave an oblique flat face by more than twice the Roughness
- Method: `move_vertices`: `2 * amplitude * noise(...)`, each component of the noise in [-1, 1]. The bound of 2 holds along an axis; along a normal (1,1,1) / sqrt(3) it is 2 sqrt(3) = 3.46.
- Input: unit cube, cut x + y + z = 1.5, Roughness 0.002, RoughnessSize 0.2, RoughnessSeed 313, 324, 29.
- Expected: at most about 2 (the test allows 2.2). Code: 2.76, 2.74, 2.64 (python copy, the same for all six fans of the hexagon). In a scan of 400 noise seeds, 13 % exceed 2.1.
- Promise: "How far the break faces leave the flat faces ..., as a fraction of the solid's diagonal (at most about twice this)" (`Roughness`). The word "about" makes this the weakest of the four; it can also be fixed in the text.
- Test: `RoughFaces_StayWithinTwiceTheRoughness_OnAnObliqueCut`

### S4 The outline of a break stays straight on small solids with fine triangles
- Method: `move_vertices`: `n.Normalize() > 0` on the cross product of two edges. `Normalize` gives 0 at or below the absolute 2^-52 (Vector3d.cs:82), so a triangle with twice its area below 2.2e-16 counts as a crease and holds its vertices.
- Input: cube of size 2^-20 (9.5e-7) with a column of cells of 1/64 on the top, the cut inside the column. Twice the area of a cell triangle is 2^-52, its cut parts are smaller.
- Expected: the same result as at size 1, scaled (outline off the line by more than 1e-4 of the size; the limit is 0.3 of the shortest edge, about 1e-3). Code: 0 at size 2^-20.
- Promise: "The outline of a break gets jagged where the surface is flat" (guide:931); CLAUDE.md: the 2^k scales give the same result bit for bit.
- Siblings: the same threshold was removed from `MeshRoundingRepair` (comments at MeshRoundingRepair.cs:4648, 5229, 5985). The existing test uses 2^-10 and a cube of 12 triangles.
- Least certain point: that nothing else fails first at this size.
- Test: `RoughFaces_JagTheOutline_OfASmallSolidToo`

## Dropped

- Group lost where a cell face lies on the solid's surface: the arrangement keeps the lowest triangle index of a coplanar stack, which is the solid (input 0).
- Group border lost by the flat simplification: `EnablePreserveSources` keeps every input triangle in its own region.
- Circumcentre formula and the sign of its denominator: recalculated, right; `ToDouble` turns a negative denominator.
- Cells of the box corners reach the solid: a corner is at least 26 box sizes away, the seeds at most 1.8.
- Material number against `cellSeed`: input i is cell i - 1, right.
- A union picks the wrong seed because `Seed` starts at 0: right, also if seed 0 is not part of it.
- Contacts of a union are lost or counted twice in `merge_small`: right, both directions are updated.
- A cavity goes to the wrong shell when parts are nested: smallest shell first, right.
- Contacts miss triangles that the extraction split at a pinched edge: such a piece touches itself and is refused as not clean.
- -0.0 and 0.0 as different keys: both pieces take their positions from the same vertex.
- Edges longer than a sixth of `RoughnessSize`: the text says so for the split, before the move.
- Surface vertices move farther than half their distance from the surface (0): the same text says that they move within the flat part.
- A small piece whose unions all failed is not tried again after its neighbours were merged: possible in the code, no input found by hand.

## OpenContract

- `InteriorGroup` is "the triangle group of the inner surfaces in the last Success result", but a failed `Compute()` after a success sets it to -1.
- `SeedsMoved` stays true after a failure of the moved attempts, although there is no result.
- A small loose part of the solid has no neighbour and stays below `MinPieceFraction`, although the text says "the result has no crumbs".

## Extreme numbers

- Coordinates from 1e100 on and seeds beyond 1e6 diagonals are refused, as documented.
