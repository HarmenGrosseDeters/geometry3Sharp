# EnvelopeB: mesh_ops/PolyhedralEnvelope.cs

Result: no kept suspicion. One OpenContract test, one OpenContract line without a test.
The class is internal. No library file calls it: only PolyhedralEnvelopeTests, benchmarks/ReducerBenchmark, benchmarks/BooleanComparison.
There is no guide; the design note is docs/design/ENVELOPE.md.

How checked: reading, hand proof, and two python programs in work/ (ports of the C#, NOT the C# itself; nothing was built or run in .NET):
- q.py: port of ContainsSegment / ContainsTriangle on synthetic polyhedra with small integer planes (many touching, coplanar and
  coincident cases, degenerate queries), against an oracle (every vertex of the arrangement of all facet lines in the query must be
  strictly inside some polyhedron). 48000 triangles and 48000 segments, 0 differences; 646 contained triangles that no single
  polyhedron holds. The port leaves out the box pre-filters and the cover list (checked by reading only) and evaluates the crossing
  points as fractions (the generated LPI / TPI predicates were not checked).
- b.py: port of Builder, exact check of the facets. 10000 triangles (random, sliver, needle, lattice, collinear, point), sizes 1e-6..1e7,
  offsets to 1e7: largest distance of a polyhedron vertex 0.9999999999999 epsilon; TooThin only through the margin test, never the mu,
  qinf or vertex tests, and never above 1.22 times the documented threshold ("about").

## Public members
- [x] Mesh, Epsilon: the given values, also after failure
- [x] Status: InvalidEpsilon, Empty, TooThin, OutOfRange, TooLarge in the documented order
- [x] PolyhedronCount: right when Ready; after failure see OpenContract
- [x] constructor: gaps in triangle ids (own index `count`), degenerate, sliver, right, obtuse, point; all in b.py except gaps (read)
- [x] Contains: boundary = false, status not Ready = false
- [x] ContainsSegment: a == b, end on a facet plane, segment in a facet plane, only exits tested
- [x] ContainsTriangle: collinear, two or three equal corners, coplanar with facets, holes, several facets through one point
- [x] second query on one instance, parallel queries: no instance state is written (tree stacks are ThreadStatic)

## Suspicions (14 written, 12 dropped, 2 moved to OpenContract)
1. Exit crossings only (crossings_covered): entry points missed? Dropped: the first uncovered point from a is an exit of the polyhedron
   that covers the points just before it.
2. sa == 0 with sb < 0 is no crossing: dropped, the facet is strictly negative on the open segment and the ends are tested by C1.
3. C3 skips pairs of facets of one polyhedron (paper allows P_i = P_j): dropped, at the lowest uncovered point two polyhedra have
   distinct boundary lines (ENVELOPE.md 4.5, re-derived); q.py agrees.
4. Triangle inside a facet plane is dropped as disjoint: right, the polyhedra are open.
5. Collinear query triangle decided by edges only: dropped, the three edges cover it.
6. plane_misses_box for a degenerate query (all signs 0): dropped, Orient3d is 0, so nothing is skipped.
7. Dependent planes in C3: dropped, Orient3dTPI returns 0, which is never ea / eb / ec.
8. Search box too small after rounding: dropped, pad 4u eps + 4u M exceeds the rounding of Expand (at most u (M + pad)).
9. QuerySegment misses a box for pad 0: dropped, closed test with relative slack 1e-9.
10. Cap along the median instead of the bisector goes beyond epsilon: dropped, the angle between cap and side normal is 90 deg minus the
    angle(median, edge), so the corner is within sqrt 2 delta; b.py agrees.
11. False TooThin through mu > muPlan or qinf at coordinates 1e7: dropped, 0 of 10000 cases.
12. Degenerate box around the longest edge misses a vertex: dropped, the offsets are the support of all three vertices.
13. PolyhedronCount after failure: OpenContract.
14. "The polyhedron keeps at least 0.9 delta": OpenContract.

## OpenContract
- PolyhedronCount (PolyhedralEnvelope.cs, build(): count++ inside the loop) after a failed build is the number of triangles done before
  the bad one. Input: triangle at the origin, second at (1e7, 1e7, 0), epsilon 1e-7: Status TooThin, count 1. The sibling
  MeshEnvelope.PrismCount is 0 there (set after the loop). Nothing documents the value. Test: PolyhedronCount_AfterFailure_IsZeroLikeMeshEnvelope.
- ENVELOPE.md 4.4 "The polyhedron keeps at least 0.9 delta": the rounding of the three facet points is not counted, so close to the TooThin
  limit b.py finds 0.8988 delta. The epsilon guarantee is not touched. No test.
- Stale text, no wrong result: ENVELOPE.md section 6 says that triangles use a linear scan and TriangleBoxTree has no box query; the code
  uses tree.Query.

## Extreme numbers
- TooLarge tests TriangleCount > int.MaxValue / 24 (89.4 million); just below it, n * 24 exceeds .NET's array length limit, so the constructor
  would throw instead of returning TooLarge. EnvelopeStatus.TooLarge names 33 million, which is MeshEnvelope's limit.
