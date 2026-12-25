# FractureA: SolidFracture.cs + SolidFracture.Rough.cs

Callers in the library: none (grep). Tests, benchmarks (SolidFractureRough, LigniteFeatureProbes), docs example.

## Public members checked
- [x] RandomSeeds: K1. [x] ImpactSeeds: distance = radius*u^2 <= radius, direction uniform, ok
- [x] Compute, second call, retries, cancellation: outputs reset at the start, ok
- [x] Status, Error, Pieces, Contacts (pairs a < b, area of common triangles, order), Piece.Mesh / SeedIndex (tie: lowest) / Volume: ok
- [x] Solid, Seeds (limit 1e6 diagonals), SeedsMoved (factor, shift, 1e-7 per axis): ok
- [x] MinPieceFraction (threshold, order, largest contact, union contacts): ok
- [x] Roughness: K2, K4. [x] RoughnessSize (step = size/6), RoughnessSeed: ok
- [x] InteriorGroupID / InteriorGroup: K3, OC1. [x] ReadOneSide, DoubledInput: K3
- Private: circumcentre, build_cells, rings, joining, Welder, OnEdge, add_parts, cavities, unite, splitting, noise, hollows

## Kept
K1. RandomSeeds: z = Min.z + rnd * box.Height instead of box.Depth (SolidFracture.cs, RandomSeeds).
 Input: box 1 x 1 x 10 (x, y, z), 200 seeds. Expected about 100 with z > 0; code: all z in [-5, -4], 0 of them.
 Height > Depth: many tries fall outside; from about 1000 : 1 it returns fewer than count though the solid fills its box.
 Promise: "seeds spread evenly inside the solid" (SolidFracture.cs:141), "RandomSeeds spreads them evenly" (docs/guides/booleans-and-imprint.md:929).
 Siblings: none (ImpactSeeds does not use the box). Test: RandomSeeds_FillADeepBox. Certain.
K2. move_vertices (Rough.cs): a surface vertex is held only at a crease of the normals, not on a seam of two triangle groups in one plane.
 It slides within the plane (up to 0.3 of its shortest edge) and takes the seam with it.
 Input: unit cube, the two triangles of the +z side in groups 1 and 2, seeds (+-.25,0,0), Roughness 0.04. The break x = 0 crosses the diagonal at (0,0,.5).
 Expected area of group 1: 0.5. Code: 0.5 +- (sqrt2/2 * sideways move), order 1e-3 to 1e-2.
 Promise: "Triangles on the solid's surface keep the group of the solid's triangle" (SolidFracture.cs:92), "the solid's surface keeps its groups" (guide:932).
 Test: RoughBreak_KeepsTheAreaOfEachSurfaceGroup. Very likely (exact size not calculated).
K3. Default interior group: the maximum is taken over the one-sided copy, not over Solid.
 Input: cube stored with both sides, outside group 5, inside group 6. Expected 7; code 6, a group the solid already has.
 Promise: "one above the largest group of the solid" (SolidFracture.cs:93). Test: DefaultInteriorGroup_IsAboveAllGroupsOfADoubledSolid. Very likely, minor.
K4. Roughness bound: each noise component is in [-1,1] and is scaled by 2*A, so the move is up to 2*sqrt3*A = 3.46 A off an oblique face.
 Input: unit cube, seeds (3,3,3)/8, (-3,-3,-3)/8, (5,1,-1)/8, (-1,-5,1)/8, RoughnessSeed 3262. The cell corner at the centre is lattice point 0:
 noise = (.929,.917,.940), move along (1,1,1)/sqrt3 = 3.217 A. Expected "at most about" 2 A (test limit 2.5 A).
 Promise: "at most about twice this" (SolidFracture.cs:76-77). Test: RoughFaces_StayWithinAboutTwiceTheRoughness. Number certain, weight low ("about").

## Dropped
- A crumb whose union is not clean is never tried again after its neighbours merge: simulated 72,000 rectangular 2D cell grids (3x3 to 6x6, fraction 0.5 to 3), no small piece ever stayed.
- Solid face exactly on a cell face loses its group: coplanar stacks take the lowest triangle, that is mesh 0, the solid.
- Coplanar triangles of different groups merged by the flat simplification: provenance switches on PreserveSources, not merged.
- SeedIndex wrong on ties or with Seed = 0 as start: the loop runs in ascending order and falls back to the first key, right.
- Gaps in the ids / unused vertices: removed on a copy, triangle ids stay.
- Corner cells reach the solid: corners at 27 M, solid within 1.8 M of a seed, no.
- Cavity goes to the wrong part: smallest shell that contains it, right for nested shells.
- Inner vertex moves more than half its distance: capped at 0.5 * distance.
- Rough split differs between two pieces: decided by position ids, the same.
- SeedsMoved seeds move more than 1e-7: rng in [-1,1] times factor <= 1, right.

## OpenContract (no tests)
- OC1 InteriorGroup is -1 after a failed or cancelled second Compute(); the comment says "in the last Success result" (SolidFracture.cs:98).
- OC2 SeedsMoved stays true after PartitionFailed ("the last result was computed with ..."), though there is no result.
- OC3 ImpactSeeds can return fewer than count (thin solid, impact far off); only RandomSeeds documents that.

## Extreme numbers
- ImpactSeeds with a radius near the ulp of the coordinates can repeat a seed, Compute() then gives InvalidInput.
