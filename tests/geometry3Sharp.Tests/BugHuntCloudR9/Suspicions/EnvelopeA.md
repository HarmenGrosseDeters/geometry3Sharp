# EnvelopeA: mesh_ops/PolyhedralEnvelope.cs (with docs/design/ENVELOPE.md)

Result: no surviving suspicion, no test. The class is internal; its only callers are the tests and `benchmarks/ReducerBenchmark`,
`benchmarks/BooleanComparison`. No other library file calls it.
(Order of work: the suspicions were tested while reading and written down afterwards, not before as the brief asks.)

## Members ticked
- constructor, `Status` (Ready, InvalidEpsilon, Empty, TooThin, TooLarge, OutOfRange), `Mesh`, `Epsilon`, `PolyhedronCount`
- `Contains`, `ContainsSegment`, `ContainsTriangle` (degenerate queries, ends on facets, repeated and parallel calls: queries write no field)
- internal: `Builder`, `length`, `unit`, `exact_normal`, `classify_triangle_facets`, `pair_box_meets_plane`, `normal_signs`, `box_extrema`,
  `plane_misses_box`, `filter_pair_facets`, `boxes_meet`, `apex`, `in_closure_*`, `inside_*`, `candidates*`, `GetFacet`, `FacetCount`
- in the base code: `TriangleBoxTree` constructor, `Query(box, list)`, `QuerySegment`, `segment_hits`; `ExactPoint3.ScaleB`; the filter of `Orient3d`.
  Not checked: the generated LPI / TPI predicates, the exact stage of `Orient3d`.

## Checks run (python, exact rationals)
- A: port of `Builder`, 12000 triangles (random, sliver, short edge, two equal vertices, point, axis-aligned right / collinear / obtuse; size 1e-6..1e7,
  offset 0..1e7, epsilon from the TooThin limit up). Every accepted polyhedron: all corners computed exactly, largest distance to the triangle 0.99999999999989 epsilon
  (never above 1). Every refusal came from the margin test, none from the qinf, mu or "strictly inside" tests.
- B: the logic of `ContainsTriangle` / `ContainsSegment` (exit crossings, closure restriction, pairs of different polyhedra, facet masks) in the triangle's
  plane against the unpruned set of all critical points, 16000 small-integer cases with many coincidences: no difference
  (7246 outside, 3244 inside without one polyhedron holding all, 47 rejected only by C3). The box pre-filters were read, not run.

## Suspicions, all dropped
1. delta could round above epsilon / sqrt 3. Dropped: factor 1 - 4u covers three roundings; check A.
2. Theta 9 / 29 / 11 / 7 / 20 / 61 u too small. Dropped: derived again: normal 2*1.02+4 < 8, side 2*12+4 = 28, cap 2*3+4 = 10, along 6, perp1 2*7.35+4 = 18.7,
   perp2 2*27.8+4 = 59.7, each plus 1.
3. Lambda = 2 too small. Dropped: 1 + 2 sqrt 2 R / (4R) = 1.71, plus 1 % terms.
4. mu above the planned 32u(c + 4R) would refuse good input. Dropped: worst about 28u c + 84u R; check A, no such refusal.
5. Cap along the median instead of the bisector: corner farther than sqrt 2 delta. Dropped: the angle between side and cap normals is 90 degrees minus the angle
   between edge and median, below 90, so the corner is at delta / cos(half) <= sqrt 2 delta.
6. Obtuse vertex without a cap too far out. Dropped: delta / sin(alpha / 2) <= sqrt 2 delta for alpha >= 90 degrees.
7. Extra cap at a slightly obtuse vertex cuts the triangle. Dropped: the offset is the support over all three vertices.
8. Collinear triangle, longest edge not from v0: box misses a vertex. Dropped: same support argument.
9. MaxFacets = 8 or the byte masks overflow. Dropped: at most 2 + 3 + 3 = 8, bit 7 fits; the loops run in int.
10. exact_normal: shift of negative numbers. Dropped: error below one unit of 2^-61 relative, sign kept.
11. Tree build reorders the box list, so `boxes[p]` is another polyhedron's. Dropped: only `order` is permuted.
12. Deleted triangles shift the index. Dropped: arrays go by `count` over `TriangleIndices()`.
13. Search box too small far from the origin. Dropped: pad epsilon(1+4u) + 4uM against rounding u(M + pad).
14. QuerySegment misses a box for axis-parallel or tiny segments. Dropped: near-zero components test both ends, else 1e-9 relative slack.
15. Segment end exactly on a facet (sign 0) not in the masks. Dropped: the open segment is strictly inside that facet, the end is decided by C1.
16. Edge c-a classified in the wrong direction. Dropped: eCA is set for s(c) < 0 < s(a), and the crossing call passes (c, a).
17. C3 skips pairs of facets of one polyhedron. Dropped: at the lowest uncovered point one convex cone cannot cover the open half-disc; check B.
18. Facets outside `triMask` ignored in the inside tests. Dropped: they are <= 0 at all vertices and < 0 at one, so < 0 in the open triangle.
19. `normal_signs` 0 components choose the wrong box corner. Dropped: that coordinate does not change the value.
20. Degenerate query triangle: plane tests drop polyhedra. Dropped: Orient3d is 0 everywhere, nothing is dropped.
21. TooThin limit of the note (7e-13 size + 1.2e-13 coordinates) wrong. Dropped: refusals seen up to 1.21 times it; the note says "about"
    (it leaves out eta and corr, together about 14u times the coordinate).

## OpenContract
- `PolyhedronCount` after a failed build (TooThin, OutOfRange) is the number of polyhedra built before the failing triangle, not 0. No sentence says what it is.
- docs/design/ENVELOPE.md section 6 ("Triangles use a linear scan over the boxes", "TriangleBoxTree has no box query") and 4.2 ("tests every plane crossing against
  every candidate polyhedron") describe older code: `candidates_box` uses `tree.Query`, and only exit crossings in the closure are tested. Documentation only.

## Extreme numbers
- The facet array takes 576 bytes per triangle. On .NET Framework without gcAllowVeryLargeObjects it passes 2 GB at about 3.7 million triangles, so the
  constructor should throw OutOfMemoryException there, not return TooLarge (limit in the code: 89 million; the enum's text says 33 million). Not run.
