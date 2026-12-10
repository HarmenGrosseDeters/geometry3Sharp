# Exact Boolean: segment-footprint filter of the crossing grid (B1, #2409)

Status: implemented (2026-12-10). The output is bit-identical to the unfiltered code; only the candidates the grid hands to
`carried_crossings` change. Measurements on the 55928 / 1087141 runner jobs are in section 6.

## 1. Why

On Thingi10K 55928 the own-mesh steps of `classification.open` cost 76 % of the trace CPU: 14.26M in-block steps of
`carried_crossings` find 1.72B candidates in `CrossingGrid` (about 120 per step), and each candidate costs two `local_side`
calls, although only 0.94 % pass `ae != be` (profile of #2409, comment 7590370026; design note
[EXACT_BOOLEAN_OWN_MESH_CERTIFICATE.md](EXACT_BOOLEAN_OWN_MESH_CERTIFICATE.md)). The grid keeps a candidate U if the clipped
box of U meets the step's box. But a step lies in plane(t), where U can only be crossed on its footprint F = U meet plane(t),
a segment. In the profile the box test passes 27.2 % and the segment test 2.4 %.

## 2. The filter

`CrossingGrid.Query` with `Footprint` set (production: `ExactMeshBoolean.CrossingFootprint`, default on) drops candidate U when
both ends p, q of the step are certainly off plane(U) (`plane_side_abs` with the ends' error bound, signs sp, sq in {-1, +1})
and either (a) sp == sq, or (b) the step's padded box does not meet a superset of F. Otherwise it visits U as before.
Rule (a) is the plane prefilter that the box-tree path of T5 already uses. Rule (b) is new.

## 3. Why the output cannot change

For a step in the grid path (`cross == false`) both centroids lie in the relative interior of t, so the segment p-q lies in
plane(t). The visitor's outcome for U is one of: nothing; `Degenerate`; `Crossings += be`.

- With a = side(p), b = side(q) the exact sides of the centroids of plane(U), `ae`/`be` are a/b where nonzero. A zero side
  gives `ae` = sign(N_t . N_U) for both ends (same source triangle), so `ae == be` there. `Degenerate` from `ae == 0 || be == 0`
  needs a zero side, which the filter excludes: it drops only where both signs are certified nonzero (a == sp, b == sq).
- Rule (a): sp == sq gives ae == be and the visitor returns before any crossing test.
- Rule (b): sp != sq means the line p-q meets plane(U) in one point X, and X is in the segment. A crossing or a `Degenerate`
  from the three `orient3d` tests needs X in the closed triangle U (three equal signs: interior; a zero with no opposite sign:
  boundary; X outside the triangle gives two opposite signs, with or without a zero). X is in plane(t) as well, so X is in F,
  and in the step's box.
- The superset of F (`CrossingGrid.footprint`) is the convex hull of small boxes: an end of an edge of U that the
  approximations place on plane(t) (the corner's box), the crossing of an edge whose ends are certainly on opposite sides
  (parameter interval of the exact distances, ends over their boxes), and for an edge with one undecided end the points from
  that end to the farthest the crossing can be. Corners with an unknown side cannot be left out; if all are undecided the hull
  is the triangle. Every comparison widens by 1e-13 to 1e-14 relative. Rule (b) is tested by the box of the hull against the
  step's box, then by the one axis n normal to the line of the two most distant pieces (a separating axis: sound whatever n is).

## 4. Tests

`ExactMeshBooleanCrossingFootprintTests`: the verify mode (`VerifyCrossingFootprint`) runs every step on all candidates as
well and throws where `Degenerate` or the crossing count differs, on the traced cases, the knot, lattice boxes (coincident
planes, corners on planes) and under `Similarity.All()`; results, the step counts and the visited plus dropped candidates
equal the unfiltered run; serial equals parallel and a reused instance repeats. The footprint is checked against exact
arithmetic (the exact ends of U meet plane(t), including corners exactly on the plane, lie in its box and in the
interval of n . x). Pinned: how many candidates are visited and dropped.

## 5. Hand mutants

| # | Mutant | Killed by |
|---|---|---|
| 1 | `sp == sq` becomes `sp != sq` | verify mode: the lattice and traced cases throw |
| 2 | certification (`sp != 2 && sq != 2`) removed | `Grid_DropsNothingWhereTheSidesAreUndecided` (error 1e17) |
| 3, 4 | one side of the footprint box test dropped, or touching counted as a miss | `FootprintMisses_TouchingTheBoxIsNoMiss_OneStepBeyondIs`, pinned counts |
| 5 | the n-axis test dropped | `FootprintMisses_TheNormalAxisSeparatesTheCornerOfTheBoxOfADiagonalFootprint` |
| 7 | the box of an undecided corner left out | not killed: it matters only for a partner with three undecided corners (coplanar with t), which the arrangement does not record as a partner (`AddPartner` only for a segment on the line of two planes); the edges' boxes cover the corner otherwise |
| 8 | an edge with both ends on one side also crosses | `Footprint_ContainsTheExactEndsOfTheIntersectionWithThePlane` |
| 11 | `Footprint` not set in `carried_crossings` | pinned counts |
| 13 | the plane copy of the grid has a wrong coefficient | verify mode |

Mutants of the widening (1e-13, 1e-14 pads, the slop of the n test, the error term of the side bounds) are not killed by an
input: each sits behind a second margin (the relative bound 1e-14 * mag of the same test), so removing one leaves the result
inside the bound on every input tried, including the exact checks above. They stay as the rigor of the error analysis.

## 6. Measurement

See the PR description (local A/B on the knot stand-in; runner results for 55928 and 1087141).

## 7. Not done

The raster still uses the clipped box of U, not its footprint: a candidate whose plane is within error of an end of the step
must be visited wherever the footprint lies, so a footprint raster needs a band around the line of F as well. B2 (the
per-triangle certificate) and early region classification (R1) are separate work.
