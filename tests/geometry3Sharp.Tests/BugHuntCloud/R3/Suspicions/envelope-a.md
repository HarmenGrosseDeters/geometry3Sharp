# mesh_ops/MeshEnvelope.cs, reader A

Read: all 618 lines; TriangleHashGrid (386), AxisAlignedBox3d (constructors, Contain, Expand, Intersects), ExactPoint3.ScaleB / Decompose, FloorLog2; guide remeshing-and-deformation.md 207-215, tutorial 02 section 2. No library code calls the class (only tests, examples, benchmarks).

Result: no red test, so there is no test file. Order note: the probes were written right after the reading; this list of suspicions was written after them.

## Methods and outputs
- [x] constructor, Status: order InvalidEpsilon, Empty, TooThin, TooLarge, build; the 1.3e-12 limit follows from the 64 U M margin
- [x] Mesh, Epsilon, PrismCount: PrismCount equals TriangleCount on non-compact meshes
- [x] NormalFraction, LateralFraction: 0.6 cos(22.5 deg); 0.6^2 + 0.8^2 = 1
- [x] Contains, ContainsSegment, ContainsTriangle: checked below
- [x] ExactQueries, AbortedQueries, MaxExactPieces: read, as documented
- [x] LastWitness (internal): not in the envelope whenever set after an exact false

## Suspicions, all dropped
1. Lateral bound 0.6 epsilon at sharp corners and slivers: holds by the normal cone argument; 4000 triangles down to height 1e-8, largest distance of a contained point 0.984 epsilon, no point nearer than 0.5539 epsilon refused.
2. Collinear triangle: the rounded perpendicular could be parallel to the edge, giving a noise normal and TooThin: about 42 million exactly collinear and 0.6 million rounded collinear triangles, all Ready.
3. Candidate search loses prisms (grid levels, box test with <=, mixed triangle sizes, offset 1e7): Contains equals the OR of one-triangle envelopes on 1000 random soups with 40 points each.
4. Id gaps, reversed orientation, collapsed triangles in the soup: two triangles removed per soup, one-triangle envelopes built reversed, every input triangle contained in its envelope.
5. Filters disagree with the exact path, or the answer depends on the vertex order: 40000 segments and 40000 triangles, no difference.
6. The segment test disagrees with the triangle test on the degenerate triangles (a, b, b) and (a, b, a): no difference in 40000.
7. Clipping loses or keeps pieces wrongly: 20 samples and the three edges of each contained triangle are contained; the witness of each exact false is outside.

## Extreme numbers
- An edge near 1e-17 of the longest one, next to the origin, gives OutOfRange although all values are small and finite: (1,1,0), (0,0,0), (-1e-17,1e-17,0), epsilon 0.01; also (1e7,1e7,0), (0,0,0), (-1e-10,1e-10,0). v[(L+2)%3] - v[L] (line 186) absorbs the short edge, the fallback normal is then parallel to it and nh x e[k] is zero (line 225). It breaks "degenerate and sliver triangles get a prism around their longest edge" (line 49) and the OutOfRange comment (lines 26-27), visibly (status), not silently. No test: the edge is below the 1e-6 size limit. PolyhedralEnvelope.cs line 147 has a similar refusal; not tested.
