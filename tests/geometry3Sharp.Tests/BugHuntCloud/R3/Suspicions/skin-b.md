> The readers worked on a copy with three planted faults (colour of new vertices in MeshInsertPolygon, sign in MeshSkinWeights.Deform, vertex id in MeshIterativeSmooth.ProjectF). Findings about these three are not faults of the library.

# mesh_ops/MeshSkinWeights.cs (reader B)

## Suspicions, written before any test
S1 Deform, DualQuaternion: the sign w flips only the real part (line 479), the dual part takes Weight[k]: q and -q give different results as soon as there is a translation.
S2 Heat uses body.CachedBounds (unused vertices included) for the step to the inside (1e-4 * size) and the floor (0.005 * size): a loose vertex of ClosedMesh changes the weights or gives NoBoneInside.
S3 Hang copies the weights of corner `a` of the nearest triangle, not of the nearest place.
S4 Hang measures only from the corners of the cold part, so the nearest place of a face or edge is missed.
S5 GroupsInside leaves a piece with only group 0 bones inside unrestricted (null): a hand pulls the robe.
S6 GroupsInside asks winding > 0.5 on the mesh as given: an inside-out mesh loses the piece rule.
S7 GroupsInside samples 7 places per bone: a piece shorter than 1/8 of the bone is missed.
S8 A bone outside, straight above a corner or on an edge: the ray could slip through.
S9 Triangles of zero area in ClosedMesh: NaN weights.
S10 Gaps in the ids of Mesh and ClosedMesh.
S11 One of several parts of ClosedMesh inside out.
S12 BoneAreas with a collapsed triangle.
S13 GroupsInside: 0.0 and -0.0 as different places (hash) on .NET Framework.
S14 Pieces that touch in a vertex count as one piece.
S15 The nearest place of a bone hidden, another place of it visible.
S16 (added after the probe for S9) Negative cotangents are cut to 1e-6: splitting edges of the same surface changes the weights a lot.

## Read
MeshSkinWeights.cs whole (492 lines), guide docs/guides/remeshing-and-deformation.md 315-344, docs/sources/meshing-and-repair.md, the example, the existing tests, DistPoint3Triangle3, Segment3d.NearestPoint, the queries of DMeshAABBTree3, the head of MeshWindingNumberSolidify, the DMesh3 copy constructor.
Callers: no other library class; benchmarks/AutoRigProbe and the example. All faults below reach the user directly.

## Methods and outputs
| Item | Kept? |
|---|---|
| Compute() / ResultStatus | status NoBoneInside wrong with a loose vertex (red 2); other refusals ok by reading |
| BoneIndex, Weight: 4 per id, strongest first, -1, sum 1, null unless Success | form ok, also with gaps in the ids; values wrong in red 2 to 7 |
| BoneGroups: no vertex follows two groups | ok (OneGroup checked by hand) |
| BoneGroups: a piece follows only the limbs inside it | not kept (red 5, 6, 7) |
| BoneAreas | ok, collapsed triangles too |
| AllowedBones | ok |
| ClosedMesh | whole mesh inside out ok; loose vertex not (red 2) |
| SolidResolution, Cancel | ok by reading |
| Deform, Linear | ok by reading |
| Deform, DualQuaternion | not kept with a sign flip and a translation (red 1) |
| Input not modified, second call | ok by reading |

## Red tests

1. `Deform_SameMotionWithOppositeQuaternionSign_IsThatMotion` - Deform, line 479.
 - Input: bar of length 10, bone 0 with (q, t), bone 1 with (-q, t), q = 90 degrees about z, t = (3, 0, 0). Both are the same motion.
 - Exact, by hand: (x, y, z) -> (3 - y, x, z) for every vertex. Returned: up to 3.0 away (the whole translation, at the joint).
 - Cause: `r = r + w * real[b]; d = d + Weight[k] * dual[b]`; the sign in w is missing in the dual part.
 - Broken: lines 477 "q and -q are the same rotation: take the one on the side of the strongest bone"; 41 "the mix is a rigid motion"; docs/sources: "signs taken from the strongest bone". The existing test of -q has zero translations, where the dual part is 0.
 - Siblings: no other dual quaternion code.

2. `Compute_UnusedVertexOfClosedMesh_ChangesNothing` (1000, 100000) - Heat, line 189, used in 196 and 259.
 - Input: the bar with its bones inside; ClosedMesh is the bar plus one vertex without triangles.
 - Exact: an unused vertex is no part of the surface, so the weights are those without it (this case compares two runs); at 100000 the bones still lie inside, so the status must be Success.
 - Returned: vertex at 200 / 1000 / 3000 / 10000: Success with a weight wrong by 0.098 / 0.37 / 0.47 / 0.50. At 100000: NoBoneInside. At 20 and 50 the change is below 1e-3.
 - Broken: line 162 "unused vertices can lie far away" (respected for the solid and in ValidInput, not here); line 30 "NoBoneInside: ... the bones lie outside the body".
 - Siblings, by grep only, not tested: CachedBounds as a size in MeshWallThickness.cs 145 and 207, MeshDeviation.cs 519, RemeshSizing.cs 50, MeshMeshCut.cs 108.

3. `Compute_ButtonFollowsTheNearestPlaceOfACoarseTriangle` - Hang, line 306.
 - Input: ClosedMesh = bar with rings at x = -5, -0.5, -0.25, 0, 0.25, 0.5, 5 (finely divided at the joint) and a button above x = 4.8 to 4.9.
 - Expected: the triangle under the button runs from x = 0.5 to 5, so the ring at 5 has a share of at least 4.3 / 4.5 at the nearest place, and the weight is at least 0.9934 * 4.3 / 4.5 = 0.949. (0.9934 is the library's weight at the end ring; the factor is by hand.)
 - Returned: 0.857, the weight at x = 0.5, 4.3 away. Error at least 0.09.
 - Broken: line 290 "follow rigidly the place where they come nearest to a part that has weights".
 - Cause: corner a of the nearest triangle, whichever that is. Without ClosedMesh the triangles are one cell small and it does little. No sibling found.

4. `Compute_PlateFollowsThePartUnderItsMiddle` - Hang, lines 301-303.
 - Input: ClosedMesh of three boxes: a 10 x 10 plate without a bone, a box with bone 0 at 0.1 under its middle, a box with bone 1 at 0.3 beside its corner.
 - Exact: gaps 0.6 - 0.5 = 0.1 and 5.3 - 5 = 0.3, so the plate follows bone 0 with weight 1. Returned: 0; it follows bone 1.
 - Broken: line 290, "the place where they come nearest ..., the smallest gap first".
 - Cause: only the corners of the cold part are measured, not its edges and faces. Another line and another repair than 3.

5. `Compute_HandDoesNotPullTheRobeWithOnlyTheTrunkInside` - GroupsInside, lines 352 and 356.
 - Input: a robe with only the trunk bone (group 0) inside, a hand (group 1) at its side as a separate piece.
 - Exact by definition: no vertex of the robe follows the hand, 0. Returned: up to 0.80.
 - Broken: lines 55-56 "A separate piece of the mesh follows, besides group 0, only the groups whose bones run through its inside (a hand resting on a robe does not pull it)"; guide line 327.
 - Cause: bones of group 0 are skipped, so a piece with only trunk bones counts as a piece without bones (null) and has no restriction. With a short third bone of a leg group in the robe the result is 0.

6. `Compute_InsideOutMesh_PieceFollowsOnlyTheLimbInsideIt` - GroupsInside, line 354.
 - Input: arm, cuff around it, hand of the other limb leaning on the cuff, all triangles reversed.
 - Exact by definition: 0 for the other limb on the cuff. Returned: 1. The same figure not reversed: 0.
 - Broken: lines 55-56 as above. The solid turns inside-out parts and line 124 turns ClosedMesh, only this test of the winding number (> 0.5, here -1) does not.
 - Siblings: none looked up.

7. `Compute_ShortPieceOnALongBone_FollowsOnlyTheLimbInsideIt` - GroupsInside, lines 352-353.
 - Input: the same figure, not reversed, bone from x = 0 to 8, cuff from x = 2.1 to 2.9.
 - Exact by definition: 0 for the other limb. Returned: 1. With the cuff at 2.6 to 3.4 (a sample at x = 3 lies in it): 0.
 - Broken: lines 55-56 as above; the sampling is not documented.
 - Cause: 7 samples per bone, a piece between two of them is missed.

## Dropped
- S8: a bone outside, over every corner (3 distances) and every edge middle (1 distance) of a box and a sphere, was never seen.
- S9: zero-area triangles give no NaN and sums of 1; the changes found belong to S16.
- S10: gaps in the ids of Mesh and ClosedMesh give the same weights.
- S11: a single part of ClosedMesh inside out follows the wrong bone (0 instead of 1), but line 124 defines the inside as where the normals do not point, and line 70 says the mesh is used as it is.
- S12: collapsed areas give the same weights as the segment they are.
- S13: can only show on .NET Framework, not testable here.
- S14: line 329 says that corners at the same place belong to one piece.
- S15: the source says "nearest visible bone" and the paper means the nearest point of the bone.
- S16: splitting every 7th edge of the bar in its middle, same surface, changes weights by up to 0.25. Line 239 says that negative cotangents are cut on purpose. Worth a look, but documented.

## Extreme numbers
- With ClosedMesh, a part thinner than 1e-4 of the body's size: the step to the inside (line 196) goes through it (from reading, not tested).
