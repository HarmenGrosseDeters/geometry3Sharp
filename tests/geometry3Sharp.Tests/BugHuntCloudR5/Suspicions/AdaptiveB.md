# AdaptiveB: mesh_generators/AdaptiveDualContouring.cs (read from the end to the start)

Hand calculation: `sim.py` is a python port of the dense F = 1 contour and of the Simplifier (components, QEF, fit, caps, assemble, fan check,
flip check, exact pair check); `run9.py` runs the exact inputs of Tests.cs. Line numbers: AdaptiveDualContouring.cs unless named.

## Public members, ticked
- Implicit, IsoValue, InsideIsLess, Bounds, CellSize: handed on; blocks are anchored at Bounds.Min; unequal grid, shifted shape, open surface at the border: ok
- Tolerance (0, 0.1, 0.25, 0.5, 1): plane distance test ok; **what is lost when all triangles of a piece collapse is not tested: S1, S2**
- MaxLevel (0, 1, 6, above 30): ok. QEFEigenTolerance, QEFCellMargin: handed on, block margin as documented: ok
- ParallelCompute, CancelF: ok / see OpenContract
- Mesh: **S1, S2**
- UniformTriangles, UniformVertices, NonManifoldTriangles: ok
- Clusters, MergedVertices, ClustersByLevel: V = UniformVertices - MergedVertices + Clusters holds (clusters without triangles are counted, S1)
- CheckRounds, RejectedClusters, BaseRepairs: ok (last merge only, see OpenContract)
- BaseSelfIntersectionFree, SelfIntersectionFree: **S3** for a result without triangles, else ok
- PhaseMilliseconds, BasePhaseMilliseconds: OpenContract
- Generate() twice: all outputs reset except BasePhaseMilliseconds (overwritten); ok

## All suspicions
1. KEPT S1: cluster vertex without any triangle passes the check (vertex_bad returns false at 0 triangles)
2. KEPT S2: ring collapse (tube cut) without a vertex left over: components / genus change
3. KEPT S3: SelfIntersectionFree false for an empty result
4. dropped: finish() writes ClustersByLevel = {0} without clusters: no level is wrong
5. dropped: Key(level, root) wrong for components inherited from one child: same vertex set, same smallest id
6. dropped: caps of inherited components: cap test is made at the level where the merge happened; upper levels need all members
7. dropped: a triangle left out by AppendTriangle at a third edge not seen: its cluster vertex keeps an open edge, or all three edges are closed
8. dropped: two clusters triples give one triangle twice (a,b,c)/(a,c,b): IntersectsBeyondShared is true for three shared ids, so refused
9. dropped: BaseHasIntersections stale after a round with topology culprits: the last round always runs the pair check
10. dropped: innocent cluster next to a base intersection is demoted: only less merging, then the base repair runs
11. dropped: many edge vertices (never merged) stay without triangles inside a cluster: with exact signs the envelope test gives no edge vertex on the boxes tried
12. dropped: eps = 1e-9 * block size at level 30: blocks above the grid size only inherit, never evaluated
13. dropped: block box reaches beyond the grid: fit test and "surface must not touch the border" cover it
14. dropped: thin wedge tip moves inward by thickness / angle: design note section 4 gives no guarantee against the surface
15. dropped: flip test against a base triangle without area always refuses: only less merging
16. dropped: UniformTriangles after BaseRepairs is that of the repaired contour: that is the one merged
17. dropped to OpenContract: outputs after a cancel in the second attempt
18. dropped to OpenContract: PhaseMilliseconds "simplify" / "contour"

## Kept

### S1 A piece whose clusters lose all triangles disappears, reported as a good result
- Method: Simplifier.vertex_bad line 249 `if (tris.Count == 0) return false; // isolated`, used by assemble line 454. Called by Generate, and so by
  DualContouring.Generate with its default Simplify = true.
- Input: rod of radius 0.2 cells around a grid line, x from 1.5 to 13.4, CellSize 1, Tolerance 0.25 (default). Every ring: planes +-y, +-z at 0.2 <= 0.25
  from the axis, so all vertices of a block merge to one point of the axis; every triangle spans at most two blocks along x, so two of its corners are one.
- Expected: closed rod, x range 1.5 .. 13.4 (uniform contour: 100 triangles, 52 vertices). Got: 0 triangles, 2 loose vertices, Clusters 2, MergedVertices 52,
  1 round, 0 rejected, SelfIntersectionFree true.
- The same rod on a ball of radius 2.4: triangles end at x = 6.79 instead of 13.4 (6.6 cells lost at tolerance 0.25), 1 loose vertex.
  A bubble of radius 0.2 in a block vanishes too (2 components -> 1).
- Broken promise: line 18-21 "every vertex link one cycle ... So the result is closed and manifold if the uniform contour is";
  DC_ADAPTIVE_SIMPLIFICATION.md section 4 "The topology of the base is kept, not improved", section 3 "every vertex link one cycle".
- Test: ThinRod_OfTheUniformContour_IsNotDropped (wire, antenna). Sibling: DualContouring.Generate (Simplify).

### S2 A ring of triangles collapses: a body falls apart, a hole closes
- Method: assemble (line 377 ff.): only edge counts and fans are checked, never components or V - E + F. No vertex is left over, so a repair of S1 does not find it.
- Input: balls of radius 2.4 at x = 4 and 11 joined by a rod of radius 0.2; block with a through hole of radius 0.2. CellSize 1, Tolerance 0.25.
- Expected: 1 component, V - E + F = 2; and 1 component, V - E + F = 0 (as the uniform contour).
  Got: 2 components, V - E + F = 4 (300 triangles); and V - E + F = 2 (32 triangles). SelfIntersectionFree true, 0 rejected.
  With Tolerance 0.5 the same for radius 0.4, with 1.0 for radius 0.8.
- Broken promise: DC_ADAPTIVE_SIMPLIFICATION.md section 4 "The topology of the base is kept, not improved"; section 3 "Topology test".
- Test: Merge_KeepsTheTopologyOfTheUniformContour (barbell, drilled). Sibling: DualContouring.Generate (Simplify).

### S3 An empty result is reported as not free of self-intersections
- Method: Generate line 113-116: the early return for 0 triangles keeps dc.SelfIntersectionFree of a contour made with ResolveSelfIntersections = false.
- Input: field > 0 everywhere, InsideIsLess, Tolerance 0.25. Expected SelfIntersectionFree = BaseSelfIntersectionFree = true (Tolerance 0 gives true). Got false, false.
- Broken promise: line 74 "true if the last Generate found no intersecting pair"; line 70-72 (the check of the merged mesh; there are no pairs).
- Test: EmptyResult_IsSelfIntersectionFree. Sibling: DualContouring.SelfIntersectionFree, true with Simplify = false, false with the default.

## OpenContract (no tests)
- Cancel during the second attempt (after BaseRepairs = 1): Mesh is null, but Clusters, MergedVertices, ClustersByLevel, UniformTriangles stay from the first
  attempt, and SelfIntersectionFree can be true without a mesh.
- PhaseMilliseconds: "contour" is the sum of both attempts, "simplify" the last one only; BasePhaseMilliseconds the last one only.
- CheckRounds and RejectedClusters start again after a base repair (the work of the first attempt is not reported).

## Extreme numbers
- Tolerance NaN or negative gives the uniform contour without an error.

## DualContouring (for another hunt)
- DualContouring.SelfIntersections.cs:162,199: SelfIntersectionsLeft ("left after resolving") is counted before the moves of the last round, not after them
- DualContouring.cs:397: with the default Simplify, CoveredTriangles / CheckedTriangles ("triangles of the last Generate()") describe the uniform contour, not Mesh; CheckedTriangles is 0 though the result was checked
- DualContouring.cs:415: with Simplify = false a second Generate after a change of Implicit, Bounds, CellSize or IsoValue keeps the old crossings (cleared only at line 231, SetRefinement)
