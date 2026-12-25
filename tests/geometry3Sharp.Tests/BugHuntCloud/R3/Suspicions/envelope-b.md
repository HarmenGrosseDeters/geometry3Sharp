# Reader B: mesh_ops/MeshEnvelope.cs

Lines read: 1-618 (all).

## Suspicions (written before testing)

S1. build_prism, exactly or nearly collinear triangle: `perp = d - (d.u1) u1` can be rounding noise that is itself parallel to u1; then `u1.Cross(perp)` is noise of any direction, `unit` accepts it (no threshold), the "normal" is not perpendicular to the longest edge, spread is large, the whole envelope is TooThin (or, triangle below 0.4 eps, the slab is thinner than promised, or two lateral planes are zero vectors).
S2. Prism not within epsilon of the triangle (corner between adjacent lateral directions, slivers, obtuse triangles, degenerate triangles).
S3. ContainsTriangle / ContainsSegment exact clipping: wrong answer when prism planes pass through query corners or edges (touching prisms, coplanar slab planes, collapsed query).
S4. Grid candidates: mixed sizes, far parts, a query box over many cells or outside the key range loses prisms.
S5. Large coordinates (1e7) with thin epsilon: TooThin earlier than the documented 1.3e-12 times the coordinates (spread of the triangle eats the slab).
S6. Non-compact mesh, unused vertices, reversed orientation, corner order: status, PrismCount or answers change.
S7. ExactQueries / AbortedQueries counts, status after a failed build (queries false, PrismCount 0).

## Methods and outputs

| member | promise | kept |
|---|---|---|
| constructor / `Status` | documented reason for every refusal; Ready else | no: S1 (TooThin) |
| `Mesh`, `Epsilon`, `PrismCount` | snapshot, one prism per triangle, also non-compact | yes |
| `Contains` | true: within epsilon; false: outside all prisms | true yes; false: prism too thin in S1 |
| `ContainsSegment` | exact cover by the union | yes (9800 random segments against rational arithmetic, 0 wrong) |
| `ContainsTriangle` | exact cover, also degenerate queries | yes (9800 triangles against samples and an uncovered witness, 0 wrong) |
| `ExactQueries`, `AbortedQueries`, `MaxExactPieces` | counts, limit answered false | yes (by reading, existing tests) |
| `NormalFraction`, `LateralFraction` | 0.8, 0.6 cos 22.5 deg | yes |
| `LastWitness`, `SkipFilters` (internal) | uncovered point; exact only | yes |

## Red test

`CollinearTriangle_GetsAPrismAroundItsLongestEdge_InEveryCornerOrder` (S1)

- Method: constructor, `build_prism` (mesh_ops/MeshEnvelope.cs, `Vector3d nrm = u1.Cross(perp); if (unit(nrm, out nh) == false)`).
- Callers: no class of the library; docs/examples (LightweightPartShowcaseExample, Tutorial02MeshSimplificationExample, both throw or fail on a status that is not Ready), benchmarks/ReducerBenchmark.
- Input: one triangle (0, 0.8, 0.3), (0.6, 1.2, 1.1), (0.3, 1, 0.7) (the third point is the middle of the first two), epsilon 0.01.
- Expected: Ready. By hand: 64 units of 2^-53 times the largest coordinate 1.2 is 8.5e-15, 1e-12 of epsilon; the documented limit is about 1.6e-12. The three points are on one line to 1e-16, so a plane through them has no spread.
- Returned: TooThin for the three cyclic orders of (a, b, c), Ready for the three reversed ones. TooThin at epsilon 0.3 too. One such triangle refuses the whole mesh, every query is then false.
- Cause: `perp` is rounding noise parallel to u1, the cross product of the two is noise in any direction, `unit` has no threshold. Here the "normal" is 7.5 degrees off the perpendicular (n . u1 = 0.131), the spread along it 0.14 instead of 0.
- Broken promises: line 17, `EnvelopeStatus.TooThin`: "epsilon below about 1.3e-12 times the coordinates"; class comment: "degenerate and sliver triangles get a prism around their longest edge (or point)"; `build_prism` comment: "for slivers a cross product of two edges would be rounding noise in an arbitrary direction, this keeps the triangle close to the plane".
- How often: 8 of 187500 random collinear triangles with coordinates in tenths; 0 of about 21 million with integer coordinates; 0 of 5 million midpoints of random doubles.
- Same cause, silent: with epsilon 0.36 to 0.4 the status is Ready, but the prism reaches only 0.41 to 0.45 epsilon perpendicular to the segment at an end (class comment: "at least 0.8 epsilon along the normal, 0.554 epsilon sideways"), so `Contains` gives a wrong false. Conservative, no wrong true. Not a test of its own.
- Siblings: PolyhedralEnvelope is not affected (exact normal). Same pattern, not tested: MeshRoundingRepair.cs:5232-5240 (`off` is noise for an apex on the line, the zero test does not catch it; every move is checked after).

## Dropped

- S2: 218073 accepted points on 6000 triangles (general, sliver, obtuse, segment, point; sizes 1e-6 to 1e6): all within epsilon; the one outlier was the distance class (below).
- S3: no wrong answer on lattice and random soups (touching, coplanar, collapsed queries, permuted corners).
- S4: far small and far large triangles beside small ones: same answers as one envelope per triangle.
- S5: 80000 triangles at 1e7 with epsilon 1.4e-12 to 1e-10 times the coordinates: all Ready.
- S6: deleted triangle, unused vertex, reversed ids and orientation: same status and PrismCount (answers of the second mesh not compared).
- S7: by reading only: counters and the state after a failed build are as documented.

## Extreme numbers

None.

## Noticed outside of the file (no test)

DistPoint3Triangle3 (distance/DistPoint3Triangle3.cs, `DistanceSqrCore`) on a sliver of height/length 4e-6, just above its sliver limit 1e-6: triangle (42873.56988032049, 32915.41588977698, -13405.698782720461), (42781.742926352534, 32360.51248612838, -13130.696208509939), (42781.73552877176, 32360.480859609153, -13130.679248340812), point (42782.81081286652, 32366.960258889903, -13133.886816677361): returns 0.01224, exact (rational arithmetic) 0.00435.
