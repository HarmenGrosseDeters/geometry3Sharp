# Certified patches for the boolean's self-join (#2311, lever P1b)

Status: built (one PR). The self-join of `ExactMeshArrangement` asks `touch_only(T, U)` for every pair of boxes that overlap inside one input mesh. A certified patch answers "touch only" for all pairs inside it, so those pairs skip the filter and the exact tests. The pair list, and so the result, is unchanged.

## 1. Bound and break-even

Measured in #2311 (probe, floating point, 9 pairs, 27 operations): the self-join has 84.7 M box pairs. 36 % share a corner and a further 17 % lie in one certified patch. The pair loop took 6.63 s, 3.56 s (-46 %) with the certificate and 4.85 s (-27 %) for the optimistic corner skip. The probe's build cost 2.8 µs per triangle; break-even is about 0.35 µs per triangle.

The array-based build (this note) costs 0.16 to 0.19 µs per triangle in a floating-point probe (744k triangles, one thread, smooth sphere, bumpy sphere, box grid) and 0.03 µs per triangle in the library on two 950k-triangle spheres (the exact checks included). Corner sharing alone is not a certificate (a pair can share a corner and still cross), so P1 alone is not built: the patch certificate subsumes it.

## 2. The certificate

A patch is a set of edge-connected triangles of one mesh (never culled or degenerate ones). With the axis c, project by dropping coordinate c and keeping the other two cyclically, so the orientation of a triangle's projection is the sign of its normal's component c. The patch is certified if, with exact predicates only:

- (a) every triangle's projection has the same non-zero `Orient2d` sign s;
- (b) no directed edge occurs twice; an edge whose reverse is in the patch is interior, every other edge is a boundary edge; at most one boundary edge leaves each vertex, and the boundary edges form one cycle of at least three edges;
- (c) the projected boundary cycle is a simple polygon: no two of its segments meet (closed segments, exact), except consecutive ones in their common corner.

**Claim.** Two triangles of a certified patch meet at most in the corners or the edge they share.

*Proof.* The interior edges cancel, so the sum of the oriented projected triangles has the boundary chain of (b). By (a) every triangle is positively oriented, so the number of triangles that cover a generic point equals the winding number of the boundary cycle around it, which is 0 or 1 by (c). So no two interiors overlap. Suppose two triangles meet at a point p outside their shared simplex. Count the angle that each triangle covers around p (a vertex: its corner, an edge point: half a turn, an inner point: a full turn). The angles are disjoint and add up to at most one turn. (1) If p is a vertex of a triangle and an interior vertex of the patch, its fan covers a full turn and no other triangle reaches p. (2) If p is on an interior edge, the two triangles at the edge cover a full turn. (3) Otherwise p is a boundary point of both: a boundary vertex or an inner point of a boundary segment, on two different boundary pieces, which (c) excludes unless the pieces are consecutive segments. Two consecutive segments that fold back (one end of the shorter lies on the longer) are caught the same way: the shorter's other end meets the longer segment from a non-consecutive segment, for a polygon of at least four edges, and a boundary of three edges cannot enclose positive triangles that fold back. (4) Two different vertex ids at one projected point are two boundary points in contact or one of them is interior: cases (1) and (3). ∎

Floating point only chooses the candidates: a breadth-first growth from a seed over edge neighbours whose normal component along the seed's dominant axis is above 0.2 of the normal's length, at most 16,384 triangles. A failed prefix is halved (the breadth-first prefix is connected) until it certifies or has one triangle. A triangle that no patch takes stays uncertified.

## 3. Wiring

`find_intersections` builds the patches after the cull, per mesh with at least `SelfJoinPatchMinTriangles` (4096) kept triangles, if the mesh is self-joined and its pairs are not precomputed or skipped. The build is serial and runs before the parallel pair search, so it depends only on the input. `touch_only` returns true first if both triangles carry the same patch id. The hub, partitioned and proxy (linear coplanar) self-joins all call `touch_only`, so all of them use it.

## 4. Cost and tests

The build allocates a hash table of directed edges (4 entries per triangle), the neighbour array (3 ints per triangle) and small per-point arrays; they are temporary. Tests (`ExactSelfJoinPatchTests`): soundness by brute force on noisy spheres and folded grids (also with the normal cone switched off, so the exact checks alone decide), refusal tests for a duplicated directed edge, a fold back, a touching boundary, a hole that touches itself, a helix, a sliver whose floating-point normal has the wrong sign; exact segment tests; pair list equal with and without patches in every exact frame, serial and parallel, with reuse, and the union result bit for bit.

Survivors of the hand mutants (see the PR): the check of the number of boundary edges (at least 3: a positive projected triangle needs 3), the duplicated-edge marking and the one-boundary-edge-per-vertex check cover each other, the culled-triangle filter changes only which pairs could be skipped, and the cell cap of the boundary grid only bounds memory.
