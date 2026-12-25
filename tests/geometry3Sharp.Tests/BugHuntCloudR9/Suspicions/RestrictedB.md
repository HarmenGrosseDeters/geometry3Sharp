# RestrictedB: mesh_ops/RestrictedDelaunayRefinement.cs

Read: the file (457 lines), its public wrapper CertifiedRemesher.cs, ExactRestrictedVoronoi.cs, Delaunay3.Insert, the guide section,
CERTIFIED_REMESHING.md 4, 5, 14.1, 14.2, 14.5-14.9, both existing test files. The class is internal; its only library caller is the public `CertifiedRemesher`.
The hand values were checked with a small brute force model (float clipping of all triangles by all bisectors) of the driver.
Nothing was built or run in C#.

## Members

- [x] RMax / MaxBallRadius: R2 exact, "at most" (equal is allowed), scaled exactly
- [x] Rho / RadiusEdgeBound: k = (rho^2, 1), all three edges tested, so the shortest too
- [x] HMin / MinSeparation: default r_max / 16 ok; **kept 1** above 4 r_max
- [x] MaxSamples / SampleLimit: ids stay below 2^21; exact hit: OpenContract 1
- [x] CheckEachInsertion, FacetRulesOnly: only tests
- [x] Status, Output, Diagram, ScaleExponent: reset at the start, null / 0 for InvalidInput
- [x] Inserted, Refused, CheckedInsertions, CheckMismatches: reset; initial refusals are not in Refused (undocumented either way)
- [x] BadEdges (one per Voronoi edge), BadArcs (each pair once), BadCells, CornerCells, FarCells: ok
- [x] FarBalls: **kept 2**
- [x] ExemptFacets, RestrictedFacets, OutputErrors: ok
- [x] Compute: second call, gaps in ids (Copy keeps ids), isolated vertices, several components, translated input: ok by reading
- [x] CertifiedRemesher: Status, Result, Violations, Error, Compute: ok apart from what comes from kept 1 and 2

## Suspicions

1. KEPT. The initial sample ignores HMin.
2. KEPT. final_check looks only at the first point of a site triple for Far.
3. OpenContract. MaxSamples hit by the last insertion that was needed gives LimitReached.
4. Dropped: isolated vertices are set to (0,0,0) and enlarge the box. The corners only move away from S; no corner cell meets S, so the diagram is the same.
5. Dropped: the BFS marks vertices of a refused choice, a small component may stay without a sample. Its cell then has two components or no boundary (chi 2), (C') adds a point.
6. Dropped: one sample and a huge r_max: the cell is the whole closed surface, chi = 2, not a disk, so it is refined.
7. Dropped: all initial samples refused by the corners (4 r_max large). R0 inserts, corner distance is at least sqrt(3) * 8 h_min.
8. Dropped: refusedSite default 0 against siteVersion + 1: never equal by accident. refusedFacet needs an entry.
9. Dropped: a refused element is never retried though a neighbour changed. The farthest point of a cell has its own site as nearest, so the answer is the same until the cell changes.
10. Dropped: `accepted == 0` ends the loop with work left. Nothing was inserted, so no version and no queue entry changed.
11. Dropped: fixPoint too short after insertions in the round. It is read only for ids from the start of the round.
12. Dropped: heap order and ties: correct max-heap, smaller id first.
13. Dropped: orientation of the output: det = n . ((b-a) x (c-a)), positive means like S.
14. Dropped: bad (E') counts of triples with a corner are skipped. CornerCells is 0 at the end once one site of S exists (design 14.9 Lemma B).
15. Dropped: Violations or Diagram stale after InvalidInput or an exception: reset first.
16. Dropped: chi counting of kind-1 / kind-2 points and segments through the smallest triangle: both triangles of the edge hold the segment.
17. Dropped: BadArcsOnce for corners: q < 8 is kept for every i, corners are not summarised, so once.
18. Dropped: InvalidReason order against scaled_input: same conditions, the last text covers the scaling and the 16 r_max^2 limit.

## Kept 1: MinSeparation is ignored by the initial sample

- Where: RestrictedDelaunayRefinement.cs, Compute, `dt.Insert(pv, hint, 4 * rmax, ...)`; it should be max(4 r_max, h_min). Reached from the public CertifiedRemesher.
- Input: box 1 x 1.25 x 1.5 (8 vertices), MaxBallRadius 0.2, MinSeparation 1.6.
- Expected: any two samples at least 1.6 apart. The code: 4 r_max = 0.8 < 1, so all 8 vertices are inserted; smallest distance 1.
- Promise: CertifiedRemesher.cs, MinSeparation: "no sample is inserted closer than this to another one"; guide table: "no sample closer than this to another one";
  class comment of the driver: "An insertion closer than h_min to a sample is refused". Theorem C (ii) also assumes an h-separated initial sample.
- Needs MinSeparation > 4 MaxBallRadius. Such a run cannot be Certified in practice, but it is accepted and returns a Result (Uncertified).
- Test: MinSeparation_AboveFourBallRadii_HoldsForTheInitialSampleToo

## Kept 2: a far surface Delaunay ball is not counted

- Where: final_check, `if (seen.ContainsKey(key)) continue;` before `if (q.Far) FarBalls++`: the second point of the same Voronoi edge is never looked at.
  Reached through CertifiedRemesher.Violations.FarClause and Total.
- Input: triangular prism, height 1, (-2,-1.3) (-0.1,-1) (-0.7,0.1), bottom triangle id 0, top id 7, r_max 1.1, MaxSamples 12 (4 samples).
  One Voronoi edge meets the bottom (radius 0.910) and the top (radius 1.194 > 1.1).
- Expected FarBalls 1, FarClause 1 + 4 = 5. The code: the bottom point comes first, FarBalls 0, FarClause 4.
- Second input: (1.4,1.1) (-1.4,-0.2) (0.2,-1.4), r_max 1.3, MinSeparation 1.6: radii 1.250 and 1.350, expected 1, code 0.
- If both balls are far, the code counts 1 for 2 balls (design section 4 step 3: "each meeting point is a surface Delaunay ball centre").
- Promise: CertifiedRemesher.cs, FarClause: "surface Delaunay balls and cells with a point farther than MaxBallRadius from their sample".
- The status is not wrong: BadEdges is then above 0 and the cell is a FarCell. Only the count is wrong, and it depends on the triangle order.
- Sibling: AssertCountsMatch in RestrictedDelaunayRefinementTests.cs has the same first-point rule, so it cannot see this.
- Test: FarBalls_CountsABallThatIsNotTheFirstOfItsVoronoiEdge

## OpenContract

1. MaxSamples equal to the number of samples the run needs: LimitReached although the result is complete and all violations are 0. The enum says
   "MaxSamples samples were used before the refinement finished" and the driver "LimitReached beyond"; the design note 14.9 calls it conservative.
   The guide does not mention it. Test: MaxSamples_ExactlyWhatTheRunNeeds_IsNotLimitReached

## Extreme numbers

- Nothing beyond the documented limits (2^-970, 2^1020, 2^-100 h_min).

## Lines

- mesh_ops/RestrictedDelaunayRefinement.cs:129 the initial Insert with 4 r_max; :16 the h_min sentence; :362 FarBalls behind the seen check
- mesh_ops/CertifiedRemesher.cs:71 MinSeparation; :58 FarClause; :43 LimitReached
- docs/guides/remeshing-and-deformation.md:170 MinSeparation
- docs/design/CERTIFIED_REMESHING.md:129 ball centre definition; :1063 LimitReached is conservative
