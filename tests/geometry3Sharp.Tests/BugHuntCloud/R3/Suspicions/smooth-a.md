> The readers worked on a copy with three planted faults (colour of new vertices in MeshInsertPolygon, sign in MeshSkinWeights.Deform, vertex id in MeshIterativeSmooth.ProjectF). Findings about these three are not faults of the library.

# Reader A: MeshICP, RigidAlignment, MeshIterativeSmooth, MeshLoopSmooth

All four files were read completely. No guide covers MeshICP, RigidAlignment or MeshLoopSmooth; `docs/guides/remeshing-and-deformation.md` (Surface Smoothing) covers MeshIterativeSmooth.
4 red tests, 5 suspicions dropped.

## Suspicions (written before testing)

- S1 MeshIterativeSmooth.ProjectF gets the list index i, not the vertex id.
- S2 MeshICP.Error is not updated by an iteration below the tolerance, so it is not the last measured one.
- S3 MeshICP.Solve(false) keeps Translation / Rotation of the previous call.
- S4 RigidAlignment loses the turn about the axis of a long thin point set.
- S5 CotanCentroid leaves a vertex where it is if one triangle of the ring has an angle below 1e-4.
- S6 MeshLoopSmooth: a loop that passes a vertex twice.
- S7 MeshICP.Error with UseNormals is a weighted mean, not the mean.
- S8 MeshLoopSmooth / MeshIterativeSmooth on non-compact meshes: index offsets, second call.
- S9 MeshICP on a non-compact source: MapV / FromV, UpdateVertices with normals.

## mesh_ops/MeshICP.cs (lines 1-247)

"tested" = run in a test, "read" = checked by reading only.

- Solve: alignment ok (tested, gaps in the ids, with and without normals); second call with bUpdate = false RED (S3)
- Error: RED (S2)
- Converged, EffectiveConvergeTolerance, MaxIterations, MaxAllowableDistance: ok (read; Converged also tested)
- Translation, Rotation: ok on a first Solve (tested)
- UpdateVertices, positions and normals: ok (tested, gaps in the ids)

### Red: MeshICP_A_Tests.Error_IsTheMeanDistanceOfTheReturnedAlignment
- Method: `MeshICP.Error` after `Solve` (lines 98-104). An iteration that changes the error by less than the tolerance does not store its error. Caller: `g3cli icp` (field `error` and the warning text).
- Input: plate 1024 x 1024 at z = 0, four source points at z = 0.005859375.
- Exact: 0. By hand: one step moves the points onto the plate; the test measures |z| of the vertices that `UpdateVertices` returns, which is 0.
- Returned: 0.005859375, the distance before the first step. Error: 0.0059.
- Size: always less than `EffectiveConvergeTolerance` (default 5e-6 of the target's diagonal, more with a larger `ConvergeTolerance`). The alignment itself is right.
- Broken promise, MeshICP.cs:112: "returns last measured deviation error metric (currently mean distance)".
- Siblings: none in my files.

### Red: MeshICP_A_Tests.Solve_WithoutUpdate_DoesNotStartFromThePreviousSolution
- Method: `Solve(false)`, second call (lines 59-66). It rebuilds the arrays only and starts from the old Translation / Rotation. Library callers: `g3cli icp` calls it once on a new object, so it is not affected.
- Input: unit plates at z = 0 and z = -0.5, four points at z = 0.375. Solve, `UpdateVertices(source)`, `Solve(false)`.
- Exact: translation 0. By hand: after the first solve every source point lies on the plate z = 0.
- Returned: (0, 0, -0.5). The old shift (-0.375) is applied again and the points go to the other plate. Error: 0.5.
- Broken promise, MeshICP.cs:55: "If bUpdate = true, will improve on previous solution", and false is the default.
- Weak point: the comment does not say outright what false does. Translation and Rotation are public fields, so someone may set them as a start value on purpose; a reset in Solve would break that. The owner has to decide between code and comment.
- Siblings: none in my files.

## mesh_ops/RigidAlignment.cs (lines 1-196)

- Solve, rotation: RED for long thin point sets (S4), else ok (read)
- Solve, translation, false cases, ignored weights, coincident points: ok (read; not tested here)
- Exponent, PowerOfTwo, Scale: ok (read)

### Red: RigidAlignment_A_Tests.Solve_LongThinPoints_RecoversTheTurnAboutTheAxis
- Method: `RigidAlignment.Solve` (internal). Caller: `MeshICP.update_transformation`. Tested on Solve directly, not through an ICP run.
- Input: six points, +-3e6 (1,2,2), +-(2,1,-2)/16, +-(2,-2,1)/8, and the same points turned by 90 degrees about the axis (1,2,2). Largest coordinate 6e6, thickness about 0.4 to 0.75.
- Exact: every point is hit. All coordinates are exact doubles and (1,2,2), (2,1,-2), (2,-2,1) are orthogonal, so the pairs match exactly; the exact quaternion written as doubles misses by 1e-16.
- Returned: true, with a point off by 0.0165. One ulp at 6e6 is 9e-10; the end points lie on the axis, so moving them by an ulp does not change the turn to first order.
- Likely cause (not isolated): the turn about the axis rests on terms of size width^2 beside length^2 in one matrix, so rounding costs about 1e-16 length^2 / width^2 in angle.
- Size, same shape with thickness 16 times larger: 1.3e-4 at coordinates 2e6, 1e-3 at 6e6; at 2e5 and below 8e-9 or less. A half turn instead of a quarter turn was fine at all sizes.
- Broken promise, RigidAlignment.cs:22: "The rotation R and translation t that minimize sum_i w_i |R x_i + t - y_i|^2".
- Weak point: needs length to thickness of about 1e6 or more. The comment on JacobiTol (line 19) treats off-diagonal entries below 2^-56 of the matrix as zero, but says nothing about lost accuracy of the result.
- Siblings: none in my files; other covariance fits were not checked.

## mesh_ops/MeshIterativeSmooth.cs (lines 1-133)

- Smooth, all three weights: ok (tested against the definition on an open mesh with gaps in the ids, 3 rounds)
- ProjectF: RED (S1)
- Vertices, Alpha, Rounds, frozen vertices, return value, Validate (always Ok, promises nothing): ok (read)

### Red: MeshIterativeSmooth_A_Tests.ProjectF_IsCalledWithTheVertexId_NotWithTheListIndex
- Method: `Smooth` with `ProjectF` (line 109 passes `i`, the index into `Vertices`). No caller in the library sets it, so only user code is affected.
- Input: pyramid of 5 vertices, list { 4 }, a ProjectF that returns the vertex's own position.
- Exact: called with 4, vertex 4 stays at (0,0,1).
- Returned: called with 0. By reading, vertex 4 then gets the position of vertex 0 (the test stops at the id). Smooth returns true.
- Broken promise, MeshIterativeSmooth.cs:39-40: "called each round as (smoothed position, Vector3f.AxisY (placeholder normal), vertex id) -> new position".
- Not seen when the list is 0..n-1 of a compact mesh, as in the existing test in RobustnessSweepFixTests.
- Siblings: `MeshLoopSmooth.ProjectF` passes the vertex id, correct.

## mesh_ops/MeshLoopSmooth.cs (lines 1-99)

- Smooth: ok (tested against brute force, gaps in the ids, two calls)
- Validate: ok (tested on a boundary loop, `IsEdgeLoop` read)
- ProjectF, Alpha, Rounds, return value: ok (read)

No red test.

## Dropped suspicions

- S5: the comment of CotanCentroid (MeshWeights.cs:116-118) says that degenerate triangles return the input vertex; not tested.
- S6: `Validate` reports such a loop, and nothing is promised for it; not tested.
- S7: the comment says "error metric (currently mean distance)", too loose to call the weights wrong; not tested.
- S8: tests against brute force and the definition were green.
- S9: ICP with gaps in the ids, with and without normals, recovered the known motion (green).

## Extreme numbers

None.
