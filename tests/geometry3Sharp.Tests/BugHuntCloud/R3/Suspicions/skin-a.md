> The readers worked on a copy with three planted faults (colour of new vertices in MeshInsertPolygon, sign in MeshSkinWeights.Deform, vertex id in MeshIterativeSmooth.ProjectF). Findings about these three are not faults of the library.

# Reader A: mesh_ops/MeshSkinWeights.cs

Lines read: 1-492 (all), the guide section "Skin Weights for Bones" (docs/guides/remeshing-and-deformation.md 315-353), docs/sources/meshing-and-repair.md 82-89, the example, the tests.
Helpers read: Segment3d.NearestPoint, Quaterniond operators, the contracts of DMeshAABBTree3.FindNearestTriangle / FindNearestHitTriangle, SparseCholesky (contract), DMesh3.GetBounds / CompactCopy, MeshRepairMetrics.TriangleBounds.
Callers: no other library class; benchmarks/AutoRigProbe, docs/examples/SkinWeightsExample.cs, tests.

## Methods and outputs
- Compute, ResultStatus: kept (null outputs on failure, second call, refusals).
- BoneIndex / Weight, form (strongest first, -1, sum 1): kept.
- BoneIndex / Weight, values: broken, findings 2, 3, 6, 7.
- BoneGroups, two groups on one vertex: kept. Piece rule: broken, findings 4, 5.
- BoneAreas, AllowedBones: kept, except for finding 3.
- ClosedMesh: reversed is handled for the closed surface; unused vertices are not (2, 3).
- SolidResolution, Cancel: kept.
- Deform Linear: kept. Deform DualQuaternion (default): broken, finding 1. Normals recomputed, input unchanged: kept.

## Suspicions (written before testing)
1. Deform, DualQuaternion: r is summed with the sign-flipped weight w, d with the unflipped Weight[k].
2. Heat: `size` = CachedBounds.MaxDim counts unused vertices of ClosedMesh.
3. Heat: an unused vertex of ClosedMesh that sees an outside bone sets `warming` for it.
4. GroupsInside: `winding > 0.5` misses inside-out pieces.
5. GroupsInside: a bone is sampled at 7 points only.
6. Hang: takes the weights of corner `a` of the nearest triangle, not of the nearest place.
7. Hang: the gap is measured from the part's vertices only.
8. Heat: only the nearest place of a bone is tested for visibility.

## Red tests
All line numbers are in mesh_ops/MeshSkinWeights.cs. All inputs are boxes of size 1 to 10. "Bar" is the 10 x 1 x 1 bar with 20 steps and two bones that meet at x = 0, as in the documented example.

### 1. Deform_DualQuaternionTranslationDoesNotDependOnTheSignOfARotation
- Method: Deform, Blending.DualQuaternion (the default), line 479: `r = r + w * real[b]; d = d + Weight[k] * dual[b];`. The dual part must take the same signed w.
- Input: bar, both bones shifted by (10, 0, 0), rotations Identity and -Identity (the same rotation).
- Exact: every vertex moves by (10, 0, 0), because both bones have that one motion. By hand: a joint vertex with weights 0.5 / 0.5 gets r = 1, d = 0.5 D - 0.5 D = 0, so it does not move.
- Returned: largest error 10, the whole shift. Status and mesh look normal.
- Reach: any two bones on one vertex whose quaternions have a negative dot product, and a translation (every joint not at the origin has one).
- Broken: line 36 "the mix is a rigid motion"; line 477 "q and -q are the same rotation: take the one on the side of the strongest bone"; docs/sources/meshing-and-repair.md:89 "signs taken from the strongest bone".
- Siblings: none, the only dual quaternion code. The existing sign test uses zero translations and cannot see it.

### 2. Compute_UnusedVertexOfClosedMeshChangesNothing
- Method: Compute, Heat, line 189 `size = body.CachedBounds.MaxDim`. size sets the start of the view rays (1e-4 size inside) and the floor of the distance (0.005 size).
- Input: bar, ClosedMesh = bar plus one vertex in no triangle at (0, 0, 1000).
- Exact: the weights without that vertex, since it is not part of the surface.
- Returned: a weight changes by 0.37 (8e-5 with the vertex at 100, 0.47 at 3000, 0.50 at 10000). Success.
- Broken: line 11 "every point of a closed surface is warmed by the nearest bone"; the class guards against this in Solid(), "unused vertices can lie far away", by TriangleBounds.
- Siblings: Solid() and ValidInput() in the same class use TriangleBounds and are right. Other classes with CachedBounds were not checked.

### 3. Compute_BoneOutsideMovesNothingAlsoWithAnUnusedVertexBesideIt
- Method: Compute, Heat: share[v] is computed for vertices in no triangle too, and `warming` is taken from all of share.
- Input: bar, a third bone outside at z = 0.9, ClosedMesh = bar plus an unused vertex at (0, 0, 1), AllowedBones forbids bone 0.
- Exact: weight 0 for the outside bone, because bone 1 stays allowed for every vertex. Without the unused vertex the result is 0.
- Returned: 0.99994. Success.
- Broken: lines 15-16 "a bone outside moves nothing, unless AllowedBones leaves a vertex no other".
- Note: separate from 2 (another line; the vertex is near). Dropping unused vertices from the copied body would cure both.

### 4. BoneGroups_PieceRuleHoldsForAnInsideOutMesh
- Method: Compute, GroupsInside: `tree.FastWindingNumber(p) > 0.5`; the winding number inside a reversed piece is -1.
- Input: a leg box and a hand box 0.01 beside it, all triangles reversed, BoneGroups {1, 2}, no ClosedMesh.
- Exact: weight 0 of the hand bone on the leg; the hand bone lies outside the leg box. The same mesh not reversed gives 0.
- Returned: 1. Success.
- Broken: lines 55-56 "A separate piece of the mesh follows, besides group 0, only the groups whose bones run through its inside". No comment asks for outward orientation of Mesh, and a reversed ClosedMesh is turned round.
- Siblings: MeshDeviation, MeshPostRepairCleanup, MeshRobustRepair and MeshRobustRepairCompletion use Math.Abs(winding) > 0.5. MeshRobustRepairFilledOpenings:46 has no Abs; not tested.

### 5. BoneGroups_ShortPieceFollowsOnlyTheLimbThatRunsThroughIt
- Method: Compute, GroupsInside: only the points k/8 of a bone are looked up.
- Input: an arm of length 10, a cuff box x = 0.4 .. 0.8 around it, a leg beside the cuff (gap 0.02), BoneGroups {1, 2}.
- Exact: weight 0 of the leg bone on the cuff; the arm bone runs through the cuff box from x = 0.4 to 0.8, the leg bone (y = 1) lies outside it (y <= 0.5). The samples lie at x = 0 and 1.2, both outside the cuff.
- Returned: 1. Success. With the cuff at x = -0.2 .. 0.2, which holds a sample, the probe gave 0.
- Broken: the same sentence as 4.

### 6. PartWithoutBone_TakesTheWeightsOfThePlaceItTouches
- Method: Compute, Hang, line 306: `from[c] = ... GetTriangle(t).a`, one fixed corner of the nearest triangle.
- Input: bar, a button of size 0.004 at (0.48, -0.04), 0.02 above the top face; ClosedMesh = mesh.
- Expected: the bar's own weight there, 0.78, interpolated between its vertices at x = 0 (0.50) and x = 0.5 (0.79).
- Returned: 0.50, error 0.28. At x = 0.52 the button gets 0.79, so 0.04 of movement jumps by 0.29.
- Broken: line 290 "follow rigidly the place where they come nearest to a part that has weights". The bar is divided as in the documented example.
- Limit: the error is at most the change of weight over one triangle, so it is small on the default solid (160 cells) and matters with ClosedMesh.

### 7. PartWithoutBone_HangsWhereItsFaceComesNearest
- Method: Compute, Hang, line 301: only the vertices of the part are measured against the body, never the body's vertices against the part's faces.
- Input: bar with one top vertex raised to a peak (-2, 0, 1.5), a plate x = -4.5 .. 4 at z = 1.55 as one plain box; ClosedMesh = mesh.
- Exact: the gap at the peak is 0.05 (1.55 - 1.5); at the plate's right corners it is 1.05 (1.55 - 0.5). So the plate hangs at the peak, whose weight for bone 0 is 0.99.
- Returned: 0.0005 for bone 0; the plate follows the other bone. Success.
- Broken: line 290, "the place where they come nearest ..., the smallest gap first".
- Limit: needs a part with faces large against the gap, so mostly ClosedMesh.

## Dropped
- 8, visibility tested at the nearest place only: an hourglass body with a trunk area wider than its waist gave leg weights of at most 0.05 with the area and 0.04 without; no wrong result.

## Extreme numbers
None.
