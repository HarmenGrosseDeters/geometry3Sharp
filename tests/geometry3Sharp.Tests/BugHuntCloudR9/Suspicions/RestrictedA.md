# RestrictedA: mesh_ops/RestrictedDelaunayRefinement.cs (RDR), ExactRestrictedVoronoi.cs (ERV), CertifiedRemesher.cs (CR)

Method: complete reading, plus a python port of the algorithm (exact integer predicates, the same double constructions; work/port.py).
The port gives the pinned torus result of RestrictedDelaunayRefinementTests.Output_IsPinned exactly (V44 T88 I44 R0). No dotnet was run.

## Public members checked
- [x] CR.MaxBallRadius: 0.05 to 50 on the unit cube (OpenContract 1 for the large ones)
- [x] CR.RadiusEdgeBound (R3 test, limits)
- [x] CR.MinSeparation: default, above MaxBallRadius, above 4 MaxBallRadius (suspicion 2)
- [x] CR.MaxSamples: 9, exact count, above 2^21 (OpenContract 2)
- [x] CR.Status, Result, Violations, Error: after InvalidInput, exception, second Compute: reset at the start, no stale value
- [x] CR.ViolationCounts, all fields and Total
- [x] RDR.Compute, SampleLimit, Output, Diagram, Inserted, Refused, counts, ExemptFacets, OutputErrors, ScaleExponent, FacetRulesOnly, CheckEachInsertion
- [x] ERV: ComputeAll, Update, Cell, Summary, IsArc, BadArcsOnce, FacetPointCount, TripleKey/TripleOf, SkipRadius, TakeDirtySites, TakeChangedFacets, Differences, OnlySite
Input: gaps in the ids, isolated vertices (read), turned cubes, unequal boxes (1x2x0.5, 3x2x1, 10x4x2), sizes 1e-6, 10, 1e7 (port).

## Kept
### 1. Samples far off the input surface, status Certified (ERV.btpi / make_kind3)
- Callers: RDR.insert <- drain_facets and the cell rules <- RDR.Compute <- CertifiedRemesher.Compute (guide, demo, examples).
- Input: the 8-vertex unit cube turned by cos/sin (0.6, 0.8) about z, then (0.8, 0.6) about x; MaxBallRadius 0.2.
- Expected: every result vertex on the cube (distance about 1e-16). Code: Certified, 99 vertices, 3 of them off; the worst is
  (0.4667, -0.0667, 0.3333) in cube coordinates, 0.0667 outside the face y = 0.
- Cause, by hand: sites (0,0,1), (1,0,1), (.5,.5,1) lie in the face z = 1; their Voronoi edge is the line (0.5, 0, z), which lies in the face
  y = 0. Turned, the coordinates are rounded, so the exact predicates see a crossing (exact point (0.5, 0, 0.7396)), but the
  float formula x = pa + N / (2 det) divides by a det that is only rounding noise. The result is not tested against the
  polygon edge it was made on (make_kind2 clamps its parameter to [0, 1]; make_kind3 has nothing like it).
- Other cases (port): turn (x .28/.96, y .8/.6, z .6/.8): radius 0.25 -> 0.0696 off, 0.2 -> 0.0318; turn z only, radius 0.15 -> 0.025; cube with
  2x2 sides, z turn, 0.15 -> 0.104 (70 % of MaxBallRadius). Side 1e-6 -> 0.0763 of the side. Side 10, radius 2: one internal sample 1.89 off
  (not in the result). In all: 9 of 54 runs on turned cubes. Not affected: 18 runs on axis-parallel cubes (det exactly 0), 21 runs on turned unequal boxes.
- Promise: CertifiedRemesher.cs:9-10 "the result is a new mesh of sample points on the input surface"; guide
  remeshing-and-deformation.md:150 "Result is a new mesh of samples on the input surface"; CERTIFIED_REMESHING.md 14.9 "a kind-3 point lies in
  plane(t) only up to rounding". (The same note says the points "carry no computed error bound"; the band of the certificate itself holds.)
- Siblings: none in the file; make_kind2 clamps.
- Test: CertifiedRemesh_OfATurnedCube_HasItsVerticesOnTheCube

### 2. MinSeparation above 4 MaxBallRadius is ignored by the initial sample (RDR.cs:129)
- Callers: CertifiedRemesher.Compute.
- Input: unit cube with 4x4 squares per side, MaxBallRadius 0.1, MinSeparation 0.6.
- Expected: no two samples closer than 0.6. Code: Insert(pv, hint, 4 * rmax) instead of max(4 rmax, hmin): 20 samples, the closest 0.5 apart.
  By hand: the start set is a greedy choice of grid points (spacing 0.25) more than 0.4 apart, so neighbours at 0.5 are taken.
- Promise: CertifiedRemesher.cs:71 "no sample is inserted closer than this to another one"; guide:170 "no sample closer than this to another one".
  No upper bound is given. The status is Uncertified (nothing false is certified): lower harm, unusual setting.
- Test: MinSeparation_HoldsForTheInitialSamplesToo

## Dropped
3. LimitReached although the last allowed sample finished the refinement: documented as conservative (CERTIFIED_REMESHING.md 14.9), see OpenContract 2.
4. Isolated vertices are set to 0 and stretch the box: no effect, no corner cell meets S after the first sample; covered by a test.
5. The first sample can be refused by a box corner (4 r_max > the distance to it): rule R0 recovers (Lemma B).
6. FarBalls looks at the first of several points of a facet: the status is unaffected (FarCells and BadEdges count it), the per-facet count is what the tests define.
7. Only the farthest point of a refused cell or facet is tried: if that one is within h_min of its nearest site, all others are.
8. Stale counts or cells after Update, or a second Compute: everything is reset; the port keeps the cells by the same cut rule and reproduces the pinned run.
9. Side test returns 0 and throws on an axis-parallel cube with ties: the weights decide each tie; 18 axis-parallel runs passed.
10. Wrong output orientation for sgn < 0: det > 0 means a, b, c run counterclockwise around the normal; correct.
11. Vertices touching only at a point, closed arcs, spheres in one cell: chi, components and nodes - segments exclude all.
12. TripleKey overflow at 2^21 sites: ids stay below 2^21, the key below 2^63.
13. Edge and triangle arrays with gaps in the ids: sized by Max*ID, filled from the live triangles only.
14. Violations.FarClause counts balls and cells (one far point counts twice): documented so.

## OpenContract
1. MaxBallRadius much larger than the shape (unit cube: 20 and 50) gives Uncertified with an empty Result, since the default MinSeparation
   (MaxBallRadius / 16) then refuses the second sample; up to 10 it is Certified. The documentation does not name this limit.
2. MaxSamples equal to the number of samples needed gives LimitReached with Violations.Total 0 and the complete result; the enum comment says
   "before the refinement finished", only the design note says it is conservative. No test.

## Extreme numbers
None found by reading: over- and underflow are gated in scaled_input.
