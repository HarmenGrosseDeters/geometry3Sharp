# The exact boolean of geometry3Sharp: algorithm

Scope: `ExactMeshBoolean` and the arrangement under it; the wrapper `SolidBooleanPipeline` is only named (end of P7).

Audience: a geometry programmer who does not know the code. This text explains the phases P0 to P7 of `ExactMeshBoolean`
(Union, Intersection, Difference, n-ary and winding-predicate operations), names what each phase takes and gives, the
rules that matter, and what is known to go wrong. It does not replace the code. Phases are named as in the keys of
`PhaseMilliseconds` where one exists. Claims that come from a design note and that were not re-checked are marked
(unverified). Issue numbers refer to the repository's issue tracker; "run" means a measurement quoted in that issue.

Speed attempts: every lever tried, measured or stopped is in [BOOLEAN_SPEED_LEDGER.md](../research/BOOLEAN_SPEED_LEDGER.md); read it before proposing a speed lever.

Maintenance: every line that starts with **Names** lists code names in backticks. `python3 tools/check_docs.py` fails when a plain name is not a word in the library sources, or when `Type.Member` has no declared `Type` whose files contain `Member`. A renamed function therefore breaks the docs check; update this text then. Line numbers are deliberately absent.

Speed: how far each phase is from its theoretical floor, and where the gap to Manifold lies, is in
[section 12](#12-theoretical-floor-and-current-gap) (updated by every speed PR).

Conventions. A point is a rational triple. Input coordinates are doubles, hence exact dyadic rationals. `n_T = (b-a) x (c-a)`
is the normal of triangle `T = (a,b,c)`; its front is the side `n_T` points to. `sgn` is -1, 0 or +1.

---

## 0. Overview

### 0.1 Pipeline and the data handed on

```
 meshes (doubles), roles, Orientation, AllowOpenMeshes, chi (the operation)
   |
 P0 input preparation      Input[m], Closed[m]          fail: InvalidInput, OpenInput, InconsistentOrientation, SelfIntersectingInconsistent, SheetRefused
   |
 P1 setup, predicates      welded point ids, triangles (corners, plane, axis), implicit-point constructions
   |
 P2 intersection           per triangle: Seg (point pair + source tag), Pt (single points), Coplanar partners
   |
 P3 merge                  equal exact points share one id; crossings of segments added      fail: BudgetExceeded
   |                       per touched triangle: its point set P(T), its non-ghost segments
 P4 triangulation          pieces (mesh, source triangle, 3 point ids), ConstraintEdges      => the ARRANGEMENT
   |
 P5 classification         per piece: keep, flip   (winding vector in front, jump across the piece, chi on both sides)
   |
 P6 assembly, simplify     Result mesh, one vertex per fan, exact point per vertex (ResultExactVertices)
   |
 P7 rounding, repair       nearest doubles, local verified edits, RoundingClean            fail: RoundingNotClean (Strict only)
   v
 Result (DMesh3, doubles), Status, Contacts, Counts, PhaseMilliseconds, Rounding report
```

### 0.2 The central idea

- **Exact arrangement.** Every input triangle is cut along all its intersections with all other input triangles into pieces
  that meet only in whole edges and vertices. Points that are not input doubles are kept as exact constructions
  (edge crosses plane, three planes), and every decision is the exact sign of a polynomial in the input doubles.
- **Exactly classified pieces.** A piece is a wall between two regions of space. Each region has a winding vector (one integer
  per input mesh). The result surface is exactly the set of pieces across which the operation predicate `chi` changes.
- **One rounding at the end.** Only P7 rounds: each exact vertex becomes the nearest double. Rounding can create degenerate
  triangles, crossings and false contacts.
- **A verified repair.** Local edits (contractions, flips, zips, moves, removal of tiny components) fix them. Each edit is
  accepted only if exact predicates on the new doubles show fewer defects, and only within a displacement bound.

### 0.3 The exact output specification

Let `c` be a generic point of the input surface (on no input edge and on no intersection line of non-coplanar triangles).
All input triangles through `c` are coplanar: the stack `u_1..u_k` of `c` (duplicates count). Let `n` be the normal of the
representative (the stack member with the lowest triangle index) and `s(u) = +1` if `n_u . n > 0`, else `-1`.

| Quantity | Definition |
|---|---|
| Winding number `w_m(p)` | closed mesh `m`, `p` not on the mesh, any generic ray with direction `d`: the sum over crossed triangles `t` of `sgn(d . n_t)`. An outward oriented solid has +1 inside; an inside-out copy -1. |
| Operation `chi(w)` | predicate on the integer vector `w`. Union: some `w_m > 0`. Intersection: all `w_m > 0`. Difference: `w_0 > 0` and no other `w_m > 0`. AtLeast(k): at least k of the `w_m > 0`. Any other function of `w` is allowed. |
| Jump across a stack | `J(c) = sum over u of s(u) * e_mesh(u)`. Crossing the sheet from front to back: `w^B = w^F + J`. |
| Kept surface | `c` is kept iff `chi(w^F) != chi(w^B)`. The result normal points to the side where `chi` is false: the front if `chi(w^F)` is false, else the back (the piece is flipped). |
| Result | The kept, oriented patches as a 2-chain: each kept point is covered once, normals point out of the region where `chi` holds, edges and vertices have area zero and are never decided on their own. |

How touching and coplanar inputs come out (unit cube A = [0,1]^3, outward oriented, B another cube):

| Case | Union | Intersection | A - B |
|---|---|---|---|
| Identical, same orientation (stack J = (1,1), `w^F = (0,0)`) | A, one copy of the faces | A | empty |
| B = A with all triangles reversed (`J = (+1,-1)`, `w^F = (0,0)`) | A | empty | A |
| Shared full or partial face, opposite orientation (`w^F = (0,1)`, `J = (+1,-1)`) | contact patch gone, boxes merged | empty | A with all its faces |
| Flush face of B inside A, same orientation | A, face kept once | B | A with a dent (flush face kept, flipped) |
| Shared edge or shared vertex only | both surfaces; edge or point is non-manifold in the exact result | empty | A |
| B strictly inside A | A | B | A with a cavity (B's faces flipped) |
| Disjoint | both surfaces | empty | A |

Edge and vertex contacts do not change the surface. `DMesh3` cannot hold an edge with four triangles, so P6 duplicates
vertices there and counts the positions in `Contacts`. Not determined by the specification: the triangulation of every
face, vertex and triangle order, which collinear helper vertices exist, the duplicated contact vertices. Open inputs (only
with `AllowOpenMeshes`) use the generalized winding number thresholded at 1/2; they are outside this specification (P5).

Cost shape, one sentence (run, #2409): on the two slowest Thingi10K cases the classification of open inputs takes 60 to 67 % of the wall time and every other phase at most 16 %.

---

## 1. P0 Input preparation

**Contract**

- In: `n >= 1` `DMesh3`, `Roles` (Solid, or Sheet for the tool of a Difference), `Orientation` (`Refuse` default, `AreaMajority`, `ByNesting`), `AllowOpenMeshes` (default false), the operation.
- Out: per mesh `Input[m]` (the given mesh or a copy with some triangles reversed; vertices never move), `Closed[m]` (`ExactWinding[m]`), the number of flipped triangles (`ReorientedTriangles`, one integer over all inputs).
- Or a failure status and `Result = null`. The meshes passed in are never modified.
- "Closed" means winding-closed: for every pair of welded points, as many triangles run `(u,v)` as run `(v,u)`. Non-manifold edges and self-intersections are allowed.

**Invariants after the phase**

- Every coordinate of every vertex, also of unreferenced ones, is finite (else `InvalidInput`).
- Without `AllowOpenMeshes` every non-sheet mesh is closed; with it, open meshes are listed and used with the generalized winding number.
- Only the order of triangle corners changed, never a position. Check: compare `Input[m]` vertex arrays to the given ones.
- Diagnostics: `Status`, `Error`, `ReorientedTriangles`, `ExactWinding`, `PhaseMilliseconds["input"]`.

**Algorithm**

```
prepare(meshes, orientation, allowOpen):
  require every vertex of every mesh finite                                  # else InvalidInput
  for each solid mesh m:
    closed[m] = edge table balanced (welded by exact position)
    if orientation == ByNesting and the mesh is closed modulo 2:  Input[m] = orient_by_parity(m)   # self-intersecting and inconsistent: SelfIntersectingInconsistent
    elif not closed[m]:                    Input[m] = orient_by_area(m)      # also with Refuse; closed meshes are used as given
  if orientation == Refuse and a component became closed only through flips: fail InconsistentOrientation
  sheet checks (prepare_sheet, per role Sheet mesh): not the first mesh, only in a Difference, no WindingPredicate, an oriented manifold
    surface, a closed workpiece                                                 # else SheetRefused with a SheetRefusal reason
  if not allowOpen and some solid mesh not closed: fail OpenInput

orient_by_area(m):                    # per connected component (neighbour = edge used by exactly two triangles)
  DFS from the lowest triangle id: flip[t] so neighbours run a shared edge in opposite directions
  inconsistent -> component left as it is (not orientable)
  invert = area(flipped) - area(kept) > 1e-9 * (area(flipped) + area(kept))  # tie: the root keeps its orientation
  reverse every triangle t with flip[t] != invert

orient_by_parity(m):                  # only if every edge has an even number of triangles and the mesh is embedded
  per component: odd = parity of crossings of the segment from a triangle's centroid to a far point on its front
  reverse the component so its fronts face the even side         # nested shells become cavities
```

Key details. Which side of a closed surface is "inside" is not in the data, so the default refuses a mesh that is closed
only after flipping triangles; the other modes decide by area or by parity. Welding is by exact double equality (`-0` equals
`+0`), per mesh; the points of different meshes are identified in P1. The area tie rule and the negative-volume test are floating-point with a bound; all other decisions
are exact integers (edge balance, crossing parity). Degenerate cases:

- Empty mesh: closed, `w = 0` everywhere. Triangle with two equal welded corners: skipped in the edge table, dropped later.
- Consistently oriented inside-out closed mesh: used as given (empty solid) in Refuse and AreaMajority; ByNesting reverses it.
- Overlapping closed shells in one mesh under `ByNesting`: used as given (`w = 2` in the overlap); a component with negative volume gives `InconsistentOrientation`.
- Same mesh passed twice: two independent inputs with `w = (1,1)`.

**Names**: `ExactMeshBoolean.Compute`, `prepare_inputs`, `prepare_input`, `prepare_sheet`, `oriented`, `nest_input`, `NestingContext`, `negative_volume`, `windingClosed`, `IsWindingClosed`, `ExactMeshBoolean.OrientationModes`, `BooleanStatus`.

**Further details**

- Sheet refusals: `SheetRefusal` reasons are checked in P0 (`InUnion`, `InIntersection`, `AsFirstOperand`, `WithWindingPredicate`, `NotSurface`, `OrientationInconsistent`, `WorkpieceNotClosed`) and in P5 by `label_sheets` (`RimInsideWorkpiece`, `SidesInconsistent`, `UncutComponents`, `FloatingComponent`). `ExactWinding[m]` is false for a sheet.
- `Refuse` still orients an input that stays open by area (it only refuses a mesh that becomes closed through flips). `ByNesting` falls back to the area rule when an edge has an odd number of triangles, and refuses a self-intersecting, inconsistently oriented, closed-modulo-2 mesh with `SelfIntersectingInconsistent`.

**Known failure modes**

- None found in the issues listed here; the refusals are by design. Open input without `AllowOpenMeshes` is `OpenInput`, not an attempt.

**Decisions and dropped ideas**

- Default `Orientation = Refuse` and `AllowOpenMeshes = false`: an open mesh has no exact interior, and flipped faces change which side is solid (guide and #1446, #1460 as listed in the roadmap).
- Sheets (open cutting surfaces) are accepted only as the tool of a Difference with a closed first mesh; the cell rules for them are not covered here (OPEN).
- `ByNesting` decides orientation by crossing parity of an embedded, even mesh, so nested shells become cavities; it needs an own arrangement per input (extra cost, unverified).

---

## 2. P1 Setup and exact predicates

**Contract**

- In: the prepared meshes. Out: one point id per distinct input position (across meshes), a global triangle list (mesh, corner ids, degenerate flag), and per non-degenerate triangle its plane, projection axis and sign, and edge planes.
- Point ids: input points get ids in vertex order. Implicit points (P2, P3) get ids in parallel; their numbering is not deterministic, only the geometry is.
- Exact points are stored as `ExactPoint3` `(X,Y,Z,W)`, `W > 0`, reduced; the library works on an integer grid (all coordinates times `2^-ScaleExp`, centred), which changes no sign.

**Invariants after the phase**

- No two input point ids have equal coordinates. Degenerate triangles (collinear corners, exactly) are flagged and take no part in P2 to P6.
- `n_T`, `D = n_T . a` are exact; `axis` = index of the largest `|n_T|` component (ties: lower index), `sign` = sign of that component.
- Diagnostics: `PhaseMilliseconds["setup"]`, `["setup.points"]`, `["setup.triangles"]`; `Counts["points"]`.

**Algorithm**

```
weld vertices by exact coordinates
for each triangle T=(a,b,c):  n = (b-a)x(c-a); D = n.a; axis = argmax |n_i| (ties lower); sign = sgn(n_axis)
orient3d(a,b,c,d)  = sgn( ((b-a)x(c-a)) . (d-a) )              > 0: d on the front side of (a,b,c)
side(plane,p)      = sgn( n.p - D )                              = orient3d for the plane of a triangle
orient2(T; p,q,r)  = sign_T * sgn( (q_i-p_i)(r_j-p_j) - (q_j-p_j)(r_i-p_i) ),  (i,j) = (axis+1, axis+2) mod 3
                     > 0: p,q,r counter-clockwise seen from the front of T (points must lie in the plane of T)
a point x in the plane of T is in the closed T iff orient2(T; c_k, c_k+1, x) >= 0 for k = 0,1,2

new points are exact constructions, with sp = side value of P, sq = side value of Q:
  EP(P,Q,plane)      X = (sp*Q - sq*P) / (sp - sq)             precondition sp*sq < 0 (segment crosses the plane)
  SS(P,Q,R,S,axis)   same formula with sp,sq = orient2 values of P,Q against the line RS  (coplanar segments crossing)
  PL(pl1,pl2,pl3)    Cramer: X = (D1 (n2 x n3) + D2 (n3 x n1) + D3 (n1 x n2)) / (n1 . (n2 x n3))

sign of any such expression: s = float evaluation with a proven error bound
  if |value| > bound: return sgn(value) else: evaluate exactly (integer limbs / BigInteger)       # a zero is never decided by a filter
```

Key details. The signs are the only decisions; all later phases are built from `orient3d`, `side`, `orient2`, the equality
and an order of points. The order `compare(p,q)` is any total order that is strictly monotone along every line (the library
uses a linear key `alpha . p` with a fixed `alpha`, then x, y, z); it is needed to find the lo and hi of an interval on a
line. Equality of two points is exact rational equality.

Filters (floating-point bound, box disjointness, the error bound of an implicit point's double approximation) may be skipped;
they must never change a sign. Different constructions can give the same point (a three-plane point can equal an edge-plane
point), so identity is by value (P3).

**Names**: `ExactPredicates.Orient3d`, `Orient3dFilter`, `ExactLimbSigns.PlaneSide`, `ExactLimbSigns.Orient2`, `ExactPoint3`, `ExactMeshArrangement.build_points`, `build_triangles`, `InputTriangle`, `Orient`, `ComparePoints`, `ExactEquals`, `plane_value`, `orient2d_approx`, `order_key`, `edge_plane_exact`, `segments_exact`, `planes_exact`, `EdgePlanePointImplicit`, `SegmentsPointImplicit`, `PlanesPointImplicit`, `AdaptivePredicates`.

**Further details**

- Planes (`compute_planes`) and edge planes (`compute_edge_planes`, the planes through an edge, used by `PL` points in P3) are built lazily when first needed, not all in P1. Points are `FixedPoint3` first and become `ExactPoint3` only where the fixed-width path cannot decide.

**Known failure modes**

- No wrong sign is known on any input in the sources behind this text.
- netstandard2.0 / net48: the fast limb kernels exist only under `#if NET`; there the BigInteger expressions run (S2 chain 3.7 s against 0.7 s, `classification.winding` about 30 times slower; measured 2026-11-29 in #929, quoted in #2751). The port of the kernels to netstandard2.0 (B8) is not done: closed by the owner on 2026-12-17 (#929 comment 7797732076; the netstandard2.0 build explains 18 to 22 % of the net48 excess on the tail models, PR #2956).
- First call in a process about 420 ms on two 12-triangle boxes (#2701, closed): start-up cost, not an algorithm cost.

**Decisions and dropped ideas**

- Implicit points with filtered exact predicates follow the indirect-predicate approach (Attene 2020; Cherchi et al. 2020); expansion arithmetic is implemented from Shewchuk 1997, not copied (`docs/SOURCES.md`).
- The exact files forbid FMA, `float` and unreviewed parallel loops (build errors, analyzers G3E0001 to G3E0003; `CLAUDE.md`).
- Chaining booleans in exact coordinates: the lazy `ExactMesh` (a CSG expression, one exact pass at `Round()`) is built, opt-in (#1107). A materialized exact intermediate is a no-go (owner 2026-12-06, `EXACT_CHAINING_SPIKE.md`): the stage 0 analysis bounds the bit length to `7B+14` (numerator) only under four conditions, and on contact chains of 5 or more steps exact intermediates made 21 of 108 results unclean and fixed none (`EXACT_BOOLEAN_40_DESIGN.md`, procedural runs).

---

## 3. P2 Intersection

**Contract**

- In: points and triangles of P1. Out, per non-degenerate triangle `T`: `Seg(T)` (segments, each with a source tag: from a non-coplanar partner, or from edge `k` of a coplanar partner `U`), `Pt(T)` (single touching points), `Coplanar(T)` (coplanar partners whose closed triangles meet).
- Ends of segments and points are point ids; new ones are implicit points (EP or SS).
- Two meshes that only share a corner there, with the other corners of one triangle strictly on one side of the other's plane, are counted but not kept in the candidate list (#3669): at a vertex where n and m triangles of two solids touch, the list would hold n*m pairs.
- Counts: `intersecting_pairs`, `candidate_pairs`; the property `SelfIntersectingPairs` (pairs inside one mesh that meet beyond their common corners).

**Invariants after the phase**

- Every unordered pair of non-degenerate triangles whose closed triangles meet is processed, except a same-mesh pair that meets only in a shared vertex or a shared edge. A candidate filter may only drop pairs that cannot meet.
- Symmetry: a segment or point added to `T` by pair `(T,U)` is added to `U` too (non-coplanar case). Coplanar clips are added from both sides, but `T` and `U` are not given identical pieces, only consistent boundaries.
- `Coplanar` lists are mutual, except on the proxy path for very large coplanar planes (`used_linear_coplanar_pairs`), where they are incomplete by design.
- Diagnostics: `PhaseMilliseconds["intersections.trees"|"cull"|"pairs"|"planes"|"intersect"]`, the Counts above, `path_choice_*`.

**Algorithm**

```
for each unordered pair (T,U) of non-degenerate triangles with overlapping boxes:
  if mesh(T)==mesh(U) and the closed triangles meet only in a shared vertex or shared edge: continue
  sT[k] = side(U, T_k);  sU[k] = side(T, U_k)
  if all sT strictly one sign, or all sU strictly one sign: continue                # apart
  if all sT == 0:                                                                   # coplanar
      for each edge e of U:  clip(e, T) -> point or segment into T      (tag: U, edge)
      for each edge e of T:  clip(e, U) -> point or segment into U
      if any clip produced something: Coplanar[T] += U;  Coplanar[U] += T      # (or the pair is pre-decided, below)
  else:                                                                             # planes meet in a line L
      PT = { corners of T with sT==0 } + { EP(T_k,T_k+1, plane U) for edges with sT[k]*sT[k+1] < 0 }    # 1 or 2 points on L
      PU = likewise for U against plane T
      lo = max(min PT, min PU);  hi = min(max PT, max PU)                            # order along L
      if lo > hi: continue                                                           # apart on L
      if lo == hi: Pt[T] += lo; Pt[U] += lo        else: Seg[T] += (lo,hi); Seg[U] += (lo,hi)
clip(pq, T) = closed segment pq cut by the three closed half planes orient2(T; edge_k, x) >= 0, the end points are ordered along pq by exact comparison of points (no rational parameter is computed)
```

Key details. One rule covers the proper crossing, a corner on the other plane and an edge in the other plane; there is no
special code for them. The proper case (no sign is zero) can be rejected by the signs alone, without building points
(Devillers-Guigue); that is only an optimisation. Same-mesh pairs that touch only at their own shared corner or edge are
skipped because the surface of one mesh is not cut at its own edges; a coplanar fold lying over a neighbour, a duplicate
triangle, or a T-junction is a real overlap and is processed. Degenerate cases:

- Coplanar pair sharing a corner or an edge and meeting only there (`PreDecideCoplanar`, default on): only the `Coplanar` entries are made, no clip. This changes only which side sub-edges reach `ConstraintEdges`, not points or pieces.
- Identical triangles of different meshes: coplanar, three shared corners, so with `PreDecideCoplanar` (default) only the `Coplanar` entries are made and no clip; each lists the other.
- Shared edge of two non-coplanar triangles of different meshes: the segment equals the shared edge and becomes a constraint along a side of both.
- Vertex of `U` strictly inside coplanar `T`: the clips of `U`'s edges end there, so it becomes a point of `T`.
- Degenerate triangle: no pair.

Optimisations that must not change the result: box trees and self-join paths, the sign prefilter, the culls (`CullOutsideA`
for built-in Difference and Intersection with a closed first mesh; the unpartnered-open-region cull of #2409 R1, applied in
P3), parallel loops, the proxy path for big coplanar planes.

**Names**: `ExactMeshArrangement.Compute`, `find_intersections`, `find_intersections_linear`, `cull`, `separated`, `touch_only`, `meets_only_at_shared`, `intersect`, `plane_points_min_max`, `apart_on_the_line`, `intersect_coplanar`, `clip_into`, `ExactTriangleIntersection.IntersectsBeyondShared`, `TriangleTriangleFilter`, `ExactMeshArrangement.PreDecideCoplanar`, `LinearCoplanarPairs`, `RegionClipping`, `ExactMeshArrangement.build_regions`, `flat_edge`.

**Further details**

- `CullOutsideA` (default true, Difference and Intersection): an input triangle of the first mesh that lies wholly outside a closed mesh (winding number 0 or less, one exact ray, `cull_outside`) is dropped before the pairs are formed. `LinearCoplanarPairs` (default true) skips the pair loop for very large coplanar planes; P5 then asks `QueryActiveCoplanarPartners`, because `Coplanar` is incomplete there.

**Known failure modes**

- No wrong intersection is known. The failures are cost.
- #2230 (reopened 2026-12-22): box-tree self-joins are quadratic on fan-capped cylinders (128k triangles: pipeline 194 s). Levers #2245, #2400, #2419, #2448, #2461, #2490 merged; #2767 fixed the hub fallback: 128k triangles 65 s to 3.4 s, measured at 0.65 degrees; at a real 37 degree tilt 20 s, so it is open again; boxes aligned to the mesh ([SELF_JOIN_STARS.md](SELF_JOIN_STARS.md) section 9) bring the boolean from 19.3 to 1.6 s and the pipeline to 7.4 s (comment 7686182812, procedural data only).
- #1630 (closed): the union of a capped cylinder with its 2-ulp shift. The two cap fans overlay into `O(n^2)` pieces in the exact arrangement; after region clipping the intersecting coplanar pairs still grow x3.9 per doubling (roadmap). The 294 ms of an early run (n = 1920) is obsolete: the pieces are linear now.
- Thingi10K 55928 (#2409): 524,505 intersecting pairs, intersections 2.2 s of 412 s. Pair finding is not the bottleneck there.

**Decisions and dropped ideas**

- Region clipping (internal switch `RegionClipping`, default true in the code; owner approved 2026-11-27 after a corpus run, `COPLANAR_REGION_CLIPPING.md`): the flat edges inside one mesh's coplanar region produce "ghost" segments that are not constraints (P3), so coplanar fans are cut linearly instead of quadratically (union of the 2-ulp pair at ring 481: 27.5 s to 1.4 s). (The roadmap and the design note said "off by default" until this was corrected; the default has been on since 2026-11-28.)
- Dropped: a linear pair stage (stacks by spatial query, no clipping of pairs that cannot cut). Upper bound 0.9 of 1.4 s at ring 481; decided 2026-11-27 not to build (roadmap).
- Pair candidate path for big coplanar planes (`LinearCoplanarPairs`, default true): gave the same points, constraints and pieces on three forced grid cases; its code was not read (OPEN).

---

## 4. P3 Merge: point identity and crossings

**Contract**

- In: the per-triangle `Seg`, `Pt`, `Coplanar` of P2, with implicit points that may be equal by value but differ by construction.
- Out: a canonical id per exact point (`Canonical(id)`); per touched triangle `T` its point set `P(T)` (the points on or inside `T` except its three corners, including segment crossings) and its real (non-ghost) segments; the predicted piece count.
- Possible stop: `BudgetExceeded` when the prediction exceeds `MaxPieces` (before P4).

**Invariants after the phase**

- No two distinct canonical ids have equal exact coordinates. Check: `Counts["merged_points"]` is the number of ids merged away; an exact-reference run sees one tuple per id.
- Every pair of real segments of `T` with four distinct ends that cross properly has its crossing in `P(T)`; segments touching at an end add nothing.
- If `P(T)` has `i` points strictly inside `T` and `e` points on its sides, P4 will give exactly `2i + e + 1` pieces. Diagnostic: `Counts["predicted_pieces"]` against `Counts["pieces"]` after P4.
- `PhaseMilliseconds["merge.points"|"cull_open"|"endpoint_budget"|"crossings"|"points2"|"predict"]`.

**Algorithm**

```
merge_points():   all ids with equal exact value -> one canonical id (smallest construction key; input points are always canonical)
                  # order key and error bound sort candidates; exact comparison only inside overlapping key intervals
if two open inputs and an operation that can discard one:  drop unpartnered open regions            # R1 cull, optional
if EnableEarlyPieceBudgetCheck and MaxPieces > 0: stop when a certified lower bound exceeds MaxPieces
for each touched triangle T (in parallel):                                                          # prepare_triangle
    ghosts = segments whose source is a flat edge of an embedded region        # RegionClipping
    unify ids; drop duplicate segments; segment with equal ends -> point; Pt[T] += ends of real segments
    for each pair of real segments (ab, cd) with 4 distinct ends:
        if orient2(T;a,b,c)*orient2(T;a,b,d) < 0 and orient2(T;c,d,a)*orient2(T;c,d,b) < 0:
            Pt[T] += PL(plane(T), plane through ab, plane through cd)                              # proper crossing
    ghost ends: keep an end on a non-flat side of T; add crossings of a ghost with a real segment, and ghost ends strictly inside one
merge_points() again if new points were made
predicted = sum over touched T of (2 * #inner + #on_side + 1);  if predicted > MaxPieces: stop with BudgetExceeded
```

Key details. Equality is by value, never by construction: the same point is built twice whenever an edge of `B` crosses the
plane of `C` and an edge of `C` crosses the plane of `B`. Crossings exist only with three or more triangles meeting, or with
self-intersections.

A ghost is a clip of a flat edge of an embedded region (an edge shared by two triangles of one mesh that
run it in opposite directions, lie in one plane, with their third corners on opposite sides). A region is embedded unless a
coplanar pair of its own mesh was processed (a real overlap). Ghosts are removed because the surface of a region is not
cut at its inner edges; this makes pieces of a coplanar cluster not follow the input triangles, so P5 must use regions as
stack members, not triangles. Without `RegionClipping`, P5 uses triangles.

**Names**: `ExactMeshArrangement.merge_points`, `merge_cluster`, `Canonical`, `prepare_triangle`, `prepare_touched`, `test_segment_crossing`, `is_ghost_segment`, `ghost_points`, `endpoint_budget_lower_bound`, `predict_pieces`, `PostIntersectionCullOpen`, `MaxPieces`, `EnableEarlyPieceBudgetCheck`, `MergedPoints`, `ExactMeshArrangement.build_regions`, `RegionOf`.

**Further details**

- Order in `ExactMeshArrangement.Compute`: `merge_points`, `PostIntersectionCullOpen` (R1), `endpoint_budget_lower_bound`, `prepare_touched`, a second `merge_points`, `predict_pieces`. `EnableEarlyPieceBudgetCheck` lets the lower bound refuse before the crossings are prepared (`Counts["piece_lower_bound"]`); #2751 settled it as opt-in. With region clipping off, `ghost_points` treats every side as non-flat.

**Known failure modes**

- No wrong merge is known (equality is exact).
- Cost on crumpled open meshes (#2409, run on 55928): merge 35.6 s of 412 s, of which `merge.points2` 25.6 s and 6.6 GB allocated; 3,508,305 arrangement points. Lever 4 (a 3D box guard in `merge_cluster`, #2471) was merged afterwards.
- `BudgetExceeded` is a refusal by design, not a defect; the lower-bound check before the crossings is opt-in (see below).

**Decisions and dropped ideas**

- Merge by value because different constructions give equal points; the library sorts points by an interval of a linear key and compares exactly only where intervals overlap.
- The early piece-budget check (#1738, `EnableEarlyPieceBudgetCheck`, default off): 27.86 s to 5.80 s on a tight cap, one control regressed; making it the default waits for control data (owner), listed in #2751 as item 4.
- The R1 cull of unpartnered open regions (#2409) is on, with an exactness fallback that keeps `OpenInputsWithoutEffect` identical (code comment).
- Two culls drop whole triangles that P5 would drop anyway. `CullOutsideA` has an argument for its interaction with embedded regions (a region that contains a culled triangle is not embedded; `COPLANAR_REGION_CLIPPING.md`, certificate C2); the open-region cull (#2409 R1) has a soundness lemma (bit identity to the unculled reference) in the body of PR #2538, with an independent exact review and 15 hand mutants; that lemma is not copied here.

---

## 5. P4 Triangulation

**Contract**

- In: per touched triangle `T`: its corners, `P(T)`, its real segments. Untouched non-degenerate triangles are passed through as one piece.
- Out: `Output`, a list of pieces `(Mesh, Source, A, B, C)` (canonical point ids, counter-clockwise like the source triangle), and `ConstraintEdges`, the set of unordered point-id pairs that lie on intersection curves.
- `Source` indexes the input triangle; provenance of a piece is exactly (mesh, source).

**Invariants after the phase**

- The pieces of `T` tile `T`: non-degenerate, counter-clockwise like `T`, disjoint interiors, union `= T`. Check: `Counts["pieces"]`; the signed areas of the pieces of `T` sum to `n_T`.
- The vertices of the pieces of `T` are exactly its corners and `P(T)` (no Steiner points); every constraint sub-edge is an edge of the pieces.
- Conformity: a point of `P(T)` on a side of `T` is a vertex of every other triangle that contains it and has a processed pair with `T`; so pieces of different triangles meet in whole edges, except inside the overlap of two coplanar triangles.
- `PhaseMilliseconds["triangulation"]`.

**Algorithm**

```
for each touched T (in parallel), in the projection that drops axis(T):
    triangulation = the three corners as one triangle
    for p in P(T) in a fixed order:                       # exact orient2 only
        locate the triangle containing p by a walk
        strictly inside:  split into 3        on an edge:  split the edge and the triangle across it
        Lawson-legalise the edges opposite p (flip if incircle(a,b,c,d) > 0; never flip a constrained edge)
    for each real segment (a,b): split at every point of P(T) and corner strictly between a and b, collinear
        -> constraint sub-edges; insert each: flip the edges crossed until it is an edge, mark it constrained
    flip non-constrained edges with incircle > 0 until none                       # constrained Delaunay, up to ties
```

Key details. Any triangulation with exactly the vertices corners plus `P(T)` that contains every constraint sub-edge is
conformant; `2i + e + 1` pieces are forced. The library builds a constrained Delaunay triangulation with exact `orient2` and
exact `incircle` (Sloan 1993; Lawson 1977). Only `orient2` is needed for correctness; a Delaunay step is optional. With four
or more cocircular points the result is not canonical.

Two coplanar triangles of different meshes are triangulated independently: the points and constraint edges on
the boundary of their overlap are the same, the interior triangulation of the overlap is not (the diagonal of an inner square
can differ). Hence P5 decides a coplanar overlap per piece (stack of the piece's centroid), never by matching pieces.

**Names**: `ExactMeshArrangement.triangulate_touched`, `touched_points`, `insertion_order`, `Orient`, `InCircle`, `ExactTriangulation2` (`InsertPoint`, `EnsureDelaunay`), `ExactMeshArrangement.Output`, `OutputTriangle`, `ConstraintEdges`.

**Further details**

- Points are inserted in a BRIO and Hilbert order when a triangle has more than `BrioMinPoints = 64` points (#2551, owner 2026-12-11); `EnsureDelaunay` runs after the points and again after the constraints; constraint recovery by flips checks that the quadrilateral is strictly convex and re-queues otherwise. `ConstraintEdges` is used by `join_pieces` in P5.

**Known failure modes**

- No wrong tiling is known. The library's triangulation throws if its preconditions fail (a constraint crossing another or passing through a point); they follow from the P3 invariants, and about 20,000 random small comparisons against an independent exact reference found no case; not proved (OPEN).
- Cost: on 55928 the triangulation takes 61.6 s of 412 s (14.9 %) because 169 input triangles have more than 10,000 pieces each, max 21,885 (#2409).
- Pieces can be arbitrarily thin; no quality guarantee. The count can be quadratic in the input (overlaid fans, #1630).

**Decisions and dropped ideas**

- Each input triangle is triangulated on its own, in its projection, in parallel; coplanar copies are therefore not identical (P5 copes).
- Why Delaunay and not a flip-only triangulation: not stated in the sources (OPEN; hypothesis, unconfirmed: a canonical result that does not depend on insertion order, #1464, and good triangle shape; asked on #3028). A flip-only reference met the invariants above on 756 touched triangles.
- No dropped idea specific to this phase is recorded in the issues listed here.

---

## 6. P5 Classification

**Contract**

- In: `Output` pieces, the prepared meshes, `chi`, and per source triangle the `Coplanar` lists (or regions).
- Out: `keep[i]` and `flip[i]` per piece. A kept piece is output as `(A,B,C)` if not flipped, `(A,C,B)` if flipped.
- For closed inputs everything below is exact. For open inputs see the last paragraph of this phase.

**Invariants after the phase**

- If `keep[i]`, `chi(front_i) != chi(back_i)`; the output normal points to the side where `chi` is false.
- For closed inputs the kept, flipped pieces form a closed oriented set: every edge, by exact vertex position, is run as often `a->b` as `b->a` (checked on 153 operations). Test helper: `IndependentChecks.ClosedManifold`, `MeshRobustRepair.NotCleanReason` on the result of `SafeRounding = false`.
- Of the pieces of one coplanar overlap exactly one is the representative (lowest source index); the others have `keep = false`.
- Diagnostics: `PhaseMilliseconds["classification.stacks_us"|"edges_us"|"patches_us"|"prep_us"|"firsts_us"|"winding_us"|"open_us"|"decisions_us"]`; `Counts["winding_plane_sides"]`, `["coplanar_tests"]`, `["cell_graph_*"]`, `["antipodal_*"]`, `["l2_*"]`.

**Algorithm**

```
for each piece i with source S (one ray per patch in the library, see below):
    q = interior point of the piece on no edge line of a triangle coplanar with S         # the library takes the centroid
    stack = { S } + { U coplanar with S, q strictly inside U }                             # any mesh, duplicates count
    if some U in stack has a smaller index than S: keep[i] = flip[i] = false; continue     # copy of a coplanar overlap
    delta[m] = sum over U in stack with mesh(U)=m of ( n_S . n_U > 0 ? +1 : -1 )
    choose a far point R strictly in front of S, outside every input box, on no plane of a triangle tested
    front = (0,...,0)
    for each input triangle U not in stack:
        if the segment q->R crosses U strictly inside:  front[mesh(U)] += side_U(R)         # +1 if R lies in front of U
        if it touches an edge or vertex of U, or R lies in U's plane:  choose another R and start again
    back = front + delta
    inF = chi(front);  inB = chi(back)
    keep[i] = (inF != inB);  flip[i] = inF                                                  # the result solid must lie behind the output normal
```

Key details. `back = front + delta` because crossing one outward triangle from its front to its back raises the winding number
of its mesh by one; for a coplanar opposite triangle the front of `S` is the back of `U`, so the step is -1; all layers of
the stack are crossed at once, nothing is evaluated between them. Only the sign `w_m > 0` enters `chi` for closed meshes in the built-in operations (a `WindingPredicate` gets the full signed winding vector).
A mesh whose box does not contain `q` has `w_m = 0` without a ray. The far point is random and may not change the value.

Degenerate cases:

- Coplanar, same orientation (A and B over one area): stack `{A,B}`, `delta = (1,1)`; one piece is output; Union and Intersection keep, Difference drops.
- Coplanar, opposite orientation: `delta = (+1,-1)`; Union and Intersection drop, Difference keeps A's face unflipped.
- Two opposite triangles of one mesh over each other: `delta_m = 0`, never kept. Same-orientation doubled shell: `delta_m = 2` (`w = 2` inside).
- Centroid on an edge shared by two coplanar triangles of one flat region: the region counts once (`region_listed_before`), else `delta` doubles.
- Touching at an edge or a vertex only, nested shells, inside-out meshes: nothing special; the winding vectors handle them.

Optimisations that must not change `keep` or `flip`: patches (`join_pieces`: pieces of one mesh joined across an edge with exactly two pieces, equal stacks, one ray per patch; closed meshes only); the cell graph (`classify_cell_graph`: union-find over the two sides of every piece, joined around each edge by the radial order of the pieces, one ray per connected component; active for 2 or more meshes and 64 or more patches (`CellGraphMinMeshes = 2`, `CellGraphMinPatches = 64`), no sheet, no culling, no open input); floating filters; box trees for the ray; far-point choice; the cull `CullOutsideA` (a piece next to a culled region can have a partial `front`, `keep` and `flip` agree).

Open inputs (`AllowOpenMeshes`). An open mesh `M` gets the generalized winding number `gw_M = (1/4 pi) sum Omega_t`
(solid angles; Jacobson et al. 2013), thresholded as `ceil(gw - 1/2)` and fed to `chi` in place of `w_M`. It is evaluated per piece by an exact ray count plus a floating-point sum over the boundary half-edges with an error bound
(the "antipodal" method); a value within the bound of a half-integer is snapped. A piece nothing decides uses the uncertified fast winding number (`UnresolvedByFastWinding`, owner decision #1587). The result is generally not closed; `antipodal_unresolved` greater than 0 means a guess.

**Names**: `ExactMeshBoolean.classify`, `inside` (chi), `AtLeast`, `coplanar_stack`, `coplanar_walk`, `inside_coplanar`, `region_listed_before`, `front_crossings`, `far_point`, `join_pieces`, `patch_winding`, `classify_cell_graph`, `cg_canonical_delta`, `cg_glue_deg4`, `radial_order`, `antipodal_front_winding`, `front_generalized_winding`, `threshold_generalized`, `AntipodalTree`, `trace_open_winding`, `IsWindingClosed`; `ExactMeshCells` (sheets), `ExactLimbSigns.PlaneSide`.

**Further details**

- Hard failure: `front_crossings` throws `InvalidOperationException` after 200 random ray directions all hit a vertex or an edge. `OpenInputsWithoutEffect` is empty when a `WindingPredicate` is set or `Status` is not `Success`. For open inputs more levers exist (L1 patch bounds, L2 carried rays, the R1 fallback); none may change `keep` or `flip` (#2409).

**Known failure modes**

- Closed inputs: no wrong classification is known. A missing intersection in P2 to P4 would make `front` wrong silently (the classification assumes its entry invariants).
- Time on open, self-intersecting or fan inputs is the dominant cost (runs in the issues): #1047, Thingi10K 42327 with its rotated copy (4,624 triangles each, 112,257 self-intersecting pairs), 17.6 to 26 s with 9.8 to 14 s in classification (stacks 4.6 to 7.4 s, open pass 4.4 to 8.0 s); the spread between processes is partly dynamic PGO noise (#825, closed as not planned).
- #2409: 55928 (15.1M pieces): classification 274 s of 412 s, `classification.open` 261 s; 1087141 (1.57M pieces): 15.8 of 26.4 s. The comment of 2026-12-09 (397 s and 31.9 s) predates #2513, #2500 and #2509; after them 312 s and 16.6 s (2026-12-10); a hosted runner measured 150 s and 13.3 s on 2026-12-13 (#2409 comment 20). Size exception for 55928 (owner 2026-12-10, #2519).
- #1630 before its fixes: `coplanar_stack` scanned all coplanar triangles for each of `O(n^2)` cap pieces (cubic); the later measurement shows classification at 43 ms for n = 1920.
- #1587 (closed): an open-input piece within about 1e-8 of an open boundary edge was classified outside silently; the counters `antipodal_*` now report how many pieces were snapped, undecided, wide or unresolved.
- #1514 (merged PR): `spatial/ExactWindingCache.cs`, which `ExactMeshBoolean` does not call; not part of this pipeline.

**Decisions and dropped ideas**

- Classification by winding vectors with the operation as a predicate follows Zhou et al. 2016 and Cherchi et al. 2022 (`docs/SOURCES.md`); n-ary and any `chi` come from this form.
- Open inputs are refused by default; with the option the result is open by design and not exact near a half-integer (guide).
- #2409 levers, each its own bit-identical PR: lever 3 (skip `patch_winding` when no mesh uses exact closed winding, #2420), 1 (strict same-patch carry, #2426), 2 (strict early exit of the 20-ray retry, #2449), 4 (#2471) merged; lever 5 (`AntipodalTreeMinSegments` 1000 to 64..128) was measured and dropped (55928 3.5 % slower, `EXACT_BOOLEAN_TAIL_55928.md` section 7). Levers 6 to 8 (limb `InCircle`, `LocalFrame` filter in `front_crossings`, `MeshRoundingRepair`) are discussed in the first comments of #2409; lever 8 went through #2478, #2500, #2509, #2516.
- The cell graph replaces one ray per patch only above the stated thresholds because it needs conforming, unculled pieces; with culling the pieces are classified by ray. Where those rays cost more than the run without the cull (more than `CullDropSidesPerPiece` = 100 plane sides per piece plus `CullLeftOutSides` = 20 per triangle and box pair the cull left out; the sides estimated from 64 patches; eg an n-ary intersection of cones, not a large assembly beside the body), `Compute()` drops the cull and runs again with the cell graph (#3507): same result, counts only decide, not with `MaxPieces`, a sheet, an open mesh or `CoverMesh`.

---

## 7. P6 Assembly and simplification

**Contract**

- In: kept pieces `(A,B,C,source)` with `flip`, exact points, which points are input points.
- Out: `Result` (`DMesh3`) with one vertex per fan of triangles around an exact point and positions `Round(P(point))`; per vertex the exact point (`ResultExactVertices`, with `ComputeExactVertices`) and a fixed flag; per triangle provenance (with `TrackFaceProvenance`).
- Reports: `NonManifoldEdges`, `SplitNonManifoldEdges`, `ConflictEdges`, `NonManifoldTriangles`, `DroppedTriangles`, `RemovedVertices`, `Contacts`.

**Invariants after the phase**

- For closed inputs every edge of `Result` is run once in each direction (closed, consistently oriented). Duplicated vertices (same position, different ids) exist exactly at point contacts and split non-manifold edges. Expected zero for closed inputs: `ConflictEdges`, `NonManifoldTriangles`, `DroppedTriangles`.
- Input points are never removed by the simplification; the covered oriented regions are unchanged by it (same area, same orientation, same exact volume).
- With `SafeRounding = false` the vertices are the correctly rounded exact points (except split midpoints, below). Diagnostics: `PhaseMilliseconds["assembly"]`, `["assembly.simplify_us"]` (`simplify` is timed inside `assemble`), `["assembly.pairing_us"]`; `Counts["removed_vertices"]`, `["contacts"]`.

**Algorithm**

```
T = [ flip[i] ? (A,C,B) : (A,B,C)  for kept i ];  rotate each to start at its smallest point; sort            # numbering depends on this only
T = planar_simplify(T)                    # if SimplifyFlatRegions (default): remove NEW points that the shape does not need
group the corner slots (t,k) by the undirected edge {T[t][k], T[t][k+1]}
for each edge group G with key {u,v}:
    |G| == 2, opposite directions:  union the slots of both ends;  same direction: ConflictEdges += 1 (open inputs)
    |G| >= 3 (solids touch along the edge):  NonManifoldEdges += 1
        order the triangles around the edge by angle; a triangle running Low->High pairs with its cyclic predecessor if that one runs High->Low
        union the slots of each pair
vertex = class of slots; position = Round(exact point)                         # exact rational to nearest double, ties to even
for each non-manifold edge whose pairs share the same two vertex classes more than once:
    one new vertex per pair at the midpoint of the two rounded ends (double arithmetic); split the pair's two triangles there

planar_simplify:   candidate point v: not an input point, >= 3 triangles, closed fan, and either
    (flat)   all fan triangles in one oriented plane group, or
    (crease) exactly two feature spokes and the two groups lie in different unoriented planes
  remove candidates, fewest incident triangles first; re-triangulate the star's link polygon(s) with its own points only
  (kernel ears, ear clipping as fallback); refuse if a new edge already exists
```

Key details. After `flip` the result triangle is counter-clockwise seen from outside the solid. Around a contact edge the solid
wedges are paired by the right-hand angle: a triangle running Low to High has its solid at decreasing angle, so it pairs with
the predecessor that runs High to Low.

The group of a triangle is its oriented plane (normal scaled to a primitive integer vector, offset). Triangles of different
meshes in one oriented plane form one group, so the overlap of coplanar faces leaves no helper points. Same plane with opposite
orientation (a zero-thickness fold) is kept as it is, as is a point with three or more feature spokes. The final vertex set is
input points on the surface plus new points that are region corners or lie where three or more regions meet; that no removable
helper point survives is not proved (OPEN).

**Names**: `ExactMeshBoolean.assemble`, `order_pieces`, `join_slots`, `pair_around_edge`, `radial_order`, `append_triangle`, `split_bowties`, `provenance_of`, `count_contacts`, `ExactMeshEdgeGroups`, `ExactMeshResultBuilder.TryBuild`, `ExactPlanarSimplify.Run`, `kernel_ears`, `ear_clip`, `group_of`, `normalize_plane`, `ExactPoint3.ToDouble`.

**Further details**

- `order_pieces` rotates the corners to the smallest `ComparePoints` rank, not the smallest point id. `split_bowties` splits vertices; `ExactMeshResultBuilder.TryBuild` builds the result. A split midpoint is the exact rational `(pu + pv)/2` with one synthetic point id shared by both sides (`ResultExactVertices`). `ExactPlanarSimplify` retriangulates a flat region by ear clipping and then flips to Delaunay (Lawson). `PhaseMilliseconds` also has `classification.sheets_us`, `simplify` and the `assembly.*_us` keys (`gather`, `order`, `edges`, `pairing`, `used`, `coords`, `vertices`, `split`, `triangles`, `rest`).

**Known failure modes**

- No assembly defect is known on closed inputs; the counters above stay zero in all runs I know of. A concrete input that makes `ConflictEdges` nonzero for a closed input was not found (OPEN).
- A vertex can have at most 32,766 triangles (a `DMesh3` limit). Beyond it the triangle gets a vertex copy and the seam stays open; the test `ExactBooleanVertexLimitTests` takes about 80 s per case (unverified, from test comments).
- #2979 (closed 2026-12-24; the observation is from before, MeshMiteredOffset on terrain blocks, L = 900): the offset result has a double-sided membrane (two result triangles on the same three vertices, opposite normals) on wedge, prism and corner faces; the five bad vertices appear with and without rounding repair and flat-region simplification, so they are made by the boolean or the piece construction, not by P7. Which phase makes them is not traced (OPEN).
- Open inputs: bowtie vertices are split (`SplitBowtieVertices`); the result is open by design.

**Decisions and dropped ideas**

- One vertex per fan so that touching solids stay manifold; positions are rounded from the exact value, never from an earlier rounded one (the split midpoint is the exception and is computed from rounded ends).
- Input points are never removed by the simplification: SafeRounding and callers rely on them (code comment). With `TrackFaceProvenance` or `PreserveTriangleGroups` points are removed only inside one source triangle or group.
- Canonical order of the kept pieces before numbering (#1464): the exact result did not depend on the input order, the repair did.
- Exact chaining would need the contact split to add no midpoints to the exact result (condition C4 of `EXACT_BOOLEAN_40_DESIGN.md`); it adds them today.

---

## 8. P7 Rounding and repair

**Contract**

- In: the assembled mesh with doubles, `FixedVertexF` (vertex is an input point), `PointIdF` (exact point id per vertex; different ids at one position are a false contact), options.
- Out: `Result` repaired in place (ids not renumbered), `Rounding` (a `MeshRoundingRepair` report), `RoundingClean`, `Contacts`, `Counts["rounding_*"]`.
- With `SafeRounding = false`: rounding only, no repair, `RoundingClean` false, `Rounding` null. With `StrictRounding`: an unclean repair gives status `RoundingNotClean` and no result.

**Invariants after the phase**

- Triangles the repair did not touch are the exact result, rounded. Every accepted edit moved the surface by at most `maxLength` (Hausdorff, two-sided; removed closed components excepted).
- The defect count `D = degenerate triangles + intersecting pairs + false contacts` never rises and falls with every accepted edit.
- Clean: `Rounding.IsClean` = no remaining intersections, no degenerate triangles, no false contacts, no scale problem (`OutsideRange`: 2^-200 to 2^200; `ScaleDisparity`), no removed component thicker than 256 ulps and 1e-3 of `maxLength`. `RoundingClean` can be true with `IsClean` false when only thin removed components remain and `AcceptThinRemovedThickness` (default 0) accepts them. Independent check: `MeshRobustRepair.NotCleanReason(mesh)` (also reports pinches at contacts as "self-intersections").
- Diagnostics: `PhaseMilliseconds["rounding"]`; `Counts["rounding_intersections"|"rounding_degenerate"|"rounding_false_contacts"|"rounding_crossed_contacts"]` (initial), `["rounding_edits"]`, `["rounding_removed_resolvable"]`; `Rounding.MaxDrift`, `MaxLength`, `SmallestRejectedDrift`, `RemainingDegenerate`, `RemainingIntersections`, `VolumeChange`.

**Algorithm**

```
round every exact vertex to the nearest double (correctly rounded, ties to even)                      # P6 does this while building
maxLength[c] = max( RoundingMaxDisplacement * diag(largest component) , UlpFactor * ulp(L_c) , AbsoluteTolerance )   # per component c; 1e-5 default
                       # UlpFactor = RoundingUlpFactor (256) and AbsoluteTolerance = RoundingAbsoluteTolerance (0); both 0 with StrictRounding
bad(t)   = area(t) < 1e-12 * D^2  or corners exactly collinear   # D: diagonal of the whole mesh, except for a component far apart from the rest (FarApart = 100)
defects  = bad triangles + exact intersecting pairs (touching at coinciding positions counts) + false contacts
repeat <= 4 passes while an edit is accepted:
    for each bad triangle (smallest area first):  try cap flip, contractions, flips, zips, strip zip, move of the apex
    for each intersecting pair:                   try contractions, moves of corners, flips
    edit accepted iff   (RejectFoldingEdits off, or the edit adds no down-facing area)  and  drift(edit) <= maxLength  and  the evaluation and pair-test
                        budgets are not used up  and  no moved vertex lands on another vertex  and  each added triangle keeps the normal side of the
                        triangle it replaces (a sliver that is thin against OrientedArea or the move may turn over)  and  bad triangles not more
                        than before  and  intersecting pairs not more than before (counted up to oldI)  and  newI + newB < oldI + oldB
                        # exact predicates on the doubles; equal counts only for an edit that removes a contact, or (final stage,
                        # AcceptNeutralContractionsInStage) a contraction that keeps the counts
separate false contacts (move one vertex off); coarse components: remove valence-3 vertices
position search: move a corner of a remaining defect to one of 26 directions x room/2^j, j = 7..0 (first accepted)
remove tiny or thin closed components (rules below); joint move of two corners as the last resort for a degenerate triangle
conflict stage (RoundingConflictSearch; in SolidBooleanPipeline only in a last run after its steps failed), for a crossing or false contact: move a corner u together with a corner of the crossing that the move of u alone would make
what is left: once more with the drift around it measured instead of carried (measured_stage); then, for a degenerate triangle, removal of a corner of
                       # valence 3 (corner_stage, #2979)
joint sample (RoundingConflictSearch): one corner of the defect and up to seven vertices around it move at once, by positions of a fixed number
                       # sequence; the first proposal with fewer defects wins (#2978; SAFE_ROUNDING.md section 9.5). For degenerate triangles alone
                       # it does not run where RoundingRetryOrders is set
contact edges where the sheets cross are repaired where nothing else is left (contact_order_stage)
thin closed parts that the rounding alone put on the wrong side of the surface are removed (remove_misplaced_parts, #3463)
clean = nothing left of the three defect kinds and no resolvable component removed
```

Key details. The bound is the maximum of its three terms, not the sum; the ulp term matters only where coordinates are coarse
(far from the origin against the mesh size). Drift is bookkept per triangle with anchors (where its corners were when its
bound was last certified), so repeated edits cannot add up beyond the bound. Rounding alone keeps the connectivity of the
exact result, with possibly degenerate triangles, crossings, false contacts and inverted slivers.

A tiny or thin closed component is removed only if it was thinner than 4 ulps of its largest coordinate, or still has a defect,
or the edits changed its volume by more than a factor 2; it makes the result unclean only if it was at least 256 ulps and
1e-3 of `maxLength` thick (#1216). Closed components holding real volume are never removed (`ScaleDisparity`). Effort is
bounded (`MaxPairTests` 5M scaled with the defects, 50 evaluations per defect): at the limit the mesh stays valid and the
defects left are counted.

Degenerate cases: a degenerate triangle in the neck of a handle narrower than the bound is left (no topology change is allowed
to close a handle); a fixed (input) vertex may move within the bound only where no other edit helps; an empty exact result is clean.

**Names**: `MeshRoundingRepair.Apply`, `apply`, `measured_stage`, `corner_stage`, `joint_sample_stage`, `contact_order_stage`, `remove_misplaced_parts`, `add_enclosed_parts`, `jumps_over_part`, `moves_to_wrong_side`, `last_orders`, `FirstClean`, `rederive_groups`, `RederiveProvenance`, `repair_passes`, `fix_degenerate`, `fix_intersection`, `improves`, `improves_core`, `proposed_drift`, `try_collapse`, `try_flip`, `try_zip`, `try_strip`, `try_move`, `try_move_pair`, `search_conflicts`, `try_slide`, `try_remove_vertex`, `separate_false_contacts`, `position_search`, `remove_tiny_components`, `component_scales`; options `ExactMeshBoolean.SafeRounding`, `StrictRounding`, `RoundingMaxDisplacement`, `RoundingMaxPairTests`, `RoundingRetryOrders`; `MeshRobustRepair.NotCleanReason`, `NotCleanReasons`; `ExactPoint3.ToDouble`.

**Further details**

- Before the passes, #2478 lever 1A exits early when `all_components_doomed`. Edits also include `try_slide` on boundary vertices; `repair_passes` runs again after `separate_false_contacts`, `remove_contact_vertices` and around `position_search`; a stage `RuleLocksFollow` follows; `joint_stage` runs only when bad triangles remain (extended to soft-fixed pairs, #1465, #1679); `RejectFoldingEdits` (#2929) refuses folding edits.
- No edit may jump over a separate part (#3463, `SAFE_ROUNDING.md` section 9.4): the pair test sees the mesh before and after an edit, not the space it sweeps. An edit that sweeps a whole other component, or takes a part to the wrong side of the surface, is refused. A part of more than 1,000 corners is not judged.
- What lay inside of a removed tiny or thin part is removed with it where it is on the wrong side without it (#3609).
- `Rounding.NotCleanReason` names everything that blocks `IsClean`. It can be non-empty where `MeshRobustRepair.NotCleanReason(mesh)` is empty, because the mesh alone does not show a removed or a kept too-thin part.
- A refused run of `MeshMiteredOffset` tries up to three other edit orders side by side, each on its own copy; the clean one with the smallest number is taken (#3697).
- After rounding, a changed triangle takes its group and provenance from the nearest old triangle facing the same way (within 60 degrees), first among those at its vertices, else among all old triangles near it (#3699).
- `RoundingRetryOrders` (default 0, #3007): for 1 to 5 remaining degenerate triangles the repair is retried with up to `min(3, RoundingRetryOrders)` other edit orders. Opt-in zero-volume pocket removal: #2917. `PairTestsDefectScale` was lowered from 50k to 20k (#2923). More `Counts`: `rounding_retries`, `rounding_accepted_removed`, `rounding_outside_range`, `rounding_scale_disparity`, `rounding_scale_not_finite`, `rounding_vertex_removals`, `rounding_removed_components`, `rounding_removed_triangles`.
- `SolidBooleanPipeline` (`mesh_ops/SolidBooleanPipeline*.cs`) is outside this document. It wraps the exact boolean with stricter defaults (`StrictRounding`, no open meshes), a Grid retry, sheet extension, batch union, removal of thin inside-out solids, `MinThickness` and `Diagnose`, and reports `PipelineStatus`.

**Known failure modes** (all with `Status = Success` and `RoundingClean` false unless noted; the exact stages were fine in each)

- #2757 (closed): ABC model 00001240 against its mirror (7,300 triangles), difference: 4 degenerate triangles left, `max_drift` = cap 2.58e-7. With the cap x2: 2 left; x10: 0 left and clean (`max_drift` 1.85e-6); x100: 0 degenerate but not clean (`NotCleanReason` self-intersections, comment 7688244514). Of 1800 results in the sweep this was the only row with degenerate triangles left (run 49209632720). Recommended outcome: a documented limit (the issue is closed).
- #1047 (open): Thingi10K 42327 with its rotated copy leaves hundreds of intersections (336, 465, 1,830 for difference, intersection, union); the union closure at 4 ulps is 43 % of the mesh, a sheet-like case. 107554 and 1087141 end with local clusters. The earlier "rare" census (0 of 40) is invalid (see the decisions below); the valid census is running (comment 7814385489).
- #2978 (closed 2026-12-23 with the joint sample stage; the figures are from before it, when 2 of 6 were left): difference of nearly coplanar heightfield solids on real terrain: 6 of 209 chunk results were not clean. Four were crossings on a thin sheet that no single move removes; the conflict stage repairs them ([SAFE_ROUNDING.md](SAFE_ROUNDING.md) section 9.2). Left: a zero-length edge in the neck of a handle, and a volume change of 6.0e-4 m3 by a contraction within the bound.
- #2979 (closed 2026-12-24): MeshMiteredOffset on terrain blocks at L = 1500 refuses with `RoundingNotClean`, 1 degenerate triangle; the smallest rejected edit needed 2.09e-5 against the bound 2.08e-5. The retry with another edit order (`RoundingRetryOrders` 3) makes it succeed in 56 s against 32 s.
- #1630, #2380: the union of the 2-ulp cap pair was unclean from n = 2400 on because the pair-test budget was reached; after the budget law (#2402) and the pair-test levers it finishes clean up to 15,360 slices (comments of 2026-12-14); the remaining quadratic hub-walk time is parked for lack of real-data hubs. #2478 (closed): ulp-shift differences of one ABC model took 25 to 26 s with the rounding at its budget and the result emptied.
- #1465 (closed, limit documented): a degenerate triangle with edges of 1e-8 in the neck of a genus-1 handle that no edit removes.

**Decisions and dropped ideas**

- Parked by the owner: patch-wise snap rounding (2026-12-11, #2427; 0 of 3 models became clean with 4x and 16x the pair-test budget) and a rounding fast-fail gate (2026-12-10, #2427; the best signal catches 17 of 30 and saves 1.5 to 1.9 % of repair time). Dropped: `System.Numerics.Tensors` (the sum order depends on the vector width and breaks bit identity; the boolean SIMD spike gained about 2 %).
- Accepted by the owner: the SafeRounding volume change of about 1e-9 as documented (#2571, 2026-12-12); acceptance of thin removed slivers up to a bound (`AcceptThinRemovedThickness`, #2654); `PairTestsDefectScale` 50k to 20k (#2923); `RoundingRetryOrders` (#3007); opt-in zero-volume pocket removal (#2917); `RejectFoldingEdits` (#2929, merged after the on-arm run). `MaxPieces` no longer counts culled pieces (#2538, status change approved).
- Repair on by default (owner D', Nov 2026): the rounded exact result is often unusable for slicers, FEM and remeshers, so tiny features may be contracted, also exact ones; untouched triangles stay exact, every edit stays within the bound. `StrictRounding` is off so callers choose between a defect and a refusal.
- Thin components (owner 2026-11-22, #1216): removal only by the rules above, after real thin sheets were removed.
- Correct rounding of rational to double (#1410, merged as #1445 and #1484): double rounding had given up to 1 ulp error.
- Dropped (SAFE_ROUNDING.md, section 8, 2026-11-02): option A, snap rounding with linear programs (Milenkovic and Sacks expansion): no-go; it made none of 38 Thingi10K failures clean and does not model the defects after rounding. Option B (snap to a grid and re-resolve) was the stronger prototype (33 of 41 generated leftovers clean) but resolves the whole mesh (median 30 s on Thingi10K failures); recommended only locally and optional; neither prototype is in the library.
- Dropped: closing a handle by contracting a cluster (option C, owner 2026-11-30, #1465): topology must not change; the fallback is the Grid retry of `SolidBooleanPipeline`.
- #1047: the 40-model census that argued "too rare" was invalidated by blind review (0 initial intersections on all rows; comment 7744601008, withdrawal 7744621935), as was a second pass. A new stuck-cluster census (pre-registered 2026-12-16) read out on 2026-12-17: 4 models, 539 groups, plane-snappable classes 14 %, classes where rounding or repair flipped the exact sign 71 % (comment 7814385489, design note PR #3001); probes P-L and P-K are running. Region move and plane-aware snapping are therefore not decided.
- Escalating the displacement bound after a failed repair: recommended as documented limit only, because the sweep gave n = 1 (#2757).
- Certified empty ball per vertex as a rounding guarantee: no build (#1521, merged as a research note): it certifies only what the exact verifier certifies already.

---

## 9. How to use this for analysis

First separate "exact stages wrong" from "rounding at its bound": run once with `SafeRounding = false` and `ComputeExactVertices = true`.
If that result is closed, oriented and has the right volume (`IndependentChecks.ClosedManifold`, `IndependentChecks.Volume`, or the oracle
`Harness/BooleanOracle.cs`), the defect is born in P7.

| Symptom | Phase it points to | First diagnostic |
|---|---|---|
| `InvalidInput`, `OpenInput`, `InconsistentOrientation`, `SelfIntersectingInconsistent`, `SheetRefused` | P0 (`OpenInput`, `SheetRefused` can also come from P5) | `Status`, `Error`, `ReorientedTriangles`, `ExactWinding` |
| `BudgetExceeded`, or a huge piece count | P2 or P3 | `Counts["predicted_pieces"]`, `["piece_lower_bound"]`, `["pieces"]`; `PhaseMilliseconds["merge.*"]` |
| Time in `intersections` | P2 | `Counts["candidate_pairs"]`, `["intersecting_pairs"]`, `["coplanar_tests"]`, `["used_linear_coplanar_pairs"]`, `["path_choice_*"]` |
| Time in `merge.points2` or memory growth | P3 | `Counts["merged_points"]`, `["points"]` (many equal implicit points) |
| Time in `classification.stacks_us` | P5 (coplanar stacks) | `Counts["coplanar_tests"]` (counted in P5); look for large coplanar fans (#1630) |
| Time in `classification.open_us` | P5 (open input) | `Counts["antipodal_*"]`, `["l2_*"]`, `["winding_plane_sides"]` |
| `antipodal_unresolved` or `antipodal_fast_winding` above 0 | P5 | the result near open edges is a guess; `OpenInputsWithoutEffect` |
| Whole faces missing, doubled or flipped in the exact result | P5 (stack, delta, representative), or P0 (orientation) | `ReorientedTriangles`; `classify` on the piece: front, delta, chi on both sides; check against `BooleanOracle` |
| Hole or T-junction in the exact result | P3 or P4 (a missing point or pair), else P6 pairing | compare `Counts["predicted_pieces"]` with `["pieces"]`; `ConflictEdges`, `NonManifoldTriangles`, `DroppedTriangles` |
| A zero-thickness fin (two result triangles, same vertices, opposite normals), or vertices on an input plane closer than the bound, **that stay with `SafeRounding = false`** | Not P7. P2 to P6: `Coplanar` lists (P2), triangulation of coplanar triangles (P4), stack and `delta` (P5), pairing (P6); or sub-ulp slabs in the input (#2979) | Dump the pieces on that plane with `(Mesh, Source)`, stacks, `delta`; try `SimplifyFlatRegions = false`; look for input faces within an ulp of a plane |
| Open edges or `ConflictEdges` above 0 on closed inputs | P6, or an upstream defect of P2 to P5 | `ConflictEdges`; run with simplify off (`SimplifyFlatRegions = false`) to separate P6 |
| Extra vertices on flat faces | P6 simplify | `Counts["removed_vertices"]`, `assembly.simplify_us` |
| `Contacts` above 0 and `NotCleanReason` says "self-intersections" | P6 (by design: pinches) or P7 (false contacts) | `Counts["contacts"]` against `["rounding_false_contacts"]` |
| Degenerate triangles or crossings, exact result fine | P7 | `Rounding.RemainingDegenerate`, `RemainingIntersections`, `MaxDrift` against `MaxLength`, `SmallestRejectedDrift`, `EvaluationLimitReached` |
| Result empty although inputs overlap thinly | P7 (component removal) | `Rounding.RemovedComponentInfos`, `RemovedResolvable` |
| Volume off by a tiny amount | P7 | `Rounding.VolumeChange`; a large mismatch points to P5 |
| `RoundingNotClean` (Strict) or time in `rounding` | P7 | `Error` text (counts, location, smallest rejected drift); `Counts["rounding_edits"]` |

Sign conventions to check first when a reimplementation disagrees: `orient3d` positive on the front side; `n_T = (b-a) x (c-a)`;
`orient2` times `sign` positive for counter-clockwise seen from the front; `back = front + delta`; `flip = chi(front)`.

---

## 10. Tests and oracles: which check guards which guarantee

Type: **asserts** = the test asserts the guarantee against an independent value or oracle; **differential** = it compares two
paths or two runs of the library; **path** = it exercises the path and asserts only validity. The types come from the
review of the tests' asserts for PR #2982 (and a read of `ExactBooleanInputOrderTests`); a row that says "not verified"
was not read.

| Guarantee | Test or oracle | Type | Gap |
|---|---|---|---|
| Orientation and nesting of inputs | `ExactBooleanOrientationTests`, `...OrientationNestingTests`, `...OrientationRefuseTests`, `...InputPreparationTests` | not verified | read the asserts before relying on this row |
| Pair search (self-join, hubs, path choice) | `ExactBooleanPairSearchTests`, `...HubStarPairSearchTests`, `ExactMeshArrangementPathChoiceTests` | differential (paths against each other) | no independent oracle for the set of intersecting pairs |
| The proper case decided by signs alone | `TriTriPrefilterTests` | named by the review as the guard; asserts not read | |
| Coplanar regions | `ExactMeshArrangementRegionTests` and variants, `ExactBooleanCoplanarGroupTieTests`, `ExactBooleanFlushTouchTests` | not verified | near-coplanar on real relief: no procedural repro yet (#2978) |
| Classification (winding, cell graph) | `ExactBooleanCellGraph*Tests`, `ExactBooleanRadialOrderTests`, `ExactBooleanLimbSignsTests`, `ExactBooleanOpenInput*Tests` | differential (cell graph against the per-piece path) | the independent oracle is `Harness/BooleanOracle.cs`; open real models are checked by runner runs only |
| The result is the exact solid | test-only `Harness/BooleanCertificate*.cs` (recomputes the claim from the inputs; several times the boolean's cost) | asserts | fuzz and corpus subsets only; `ConvexPolytopeOracle` serves the offset tests, not the boolean |
| Input-order independence | `ExactBooleanInputOrderTests` | asserts (the result is bit-identical under renumbering since #1464) | only a direct `MeshRoundingRepair` depends on the numbering |
| Rounding repair bound | `MeshRoundingRepairTestsDriftReference`, `ExactBooleanContactCountTests` | asserts | the real-data local minima (#1047, #2978) |
| Volume change and scale disparity | `ExactBooleanRoundingVolumeChangeTests`, `ExactBooleanScaleDisparityTests` | not verified | the review found that these do not assert the bound |
| Contacts and false contacts | `ExactBooleanContactCountTests`, `ExactBooleanInputContactsTests`, `ExactBooleanRoundingContactsTests` | not verified | |
| Vertex split at 32,766 triangles | `ExactBooleanVertexCopyTests`, `ExactBooleanVertexLimitTests` | asserts | guards the assembly, which has no other row |
| 2^k frame invariance | `Harness/Invariance.cs` over `Similarity.All()` in new-operation tests | differential (frames against each other) | non-2^k frames differ by design |
| Determinism and reuse | `ExactBooleanDeterminismTests`, `ExactBooleanReuseTests` | differential | |
| Properties and fuzz | `ExactBooleanPropertyTests.CsCheck.cs`, `...FamiliesPropertyTests.CsCheck.cs`, `ExactBooleanFuzzTests`, `ExactBooleanMetamorphicTests` | not verified (the fuzz compares against the certificate) | contact chains of 5 or more steps only procedurally |
| Real data | runner workflows on Thingi10K and ABC (`thingi-pairs`, `abc-chained`, `boolean-trace`), the survey replay (#2978) | asserts (clean check, volume identities) | every real-data failure above was found there, none by a unit test |

The names come from the file list of `tests/geometry3Sharp.Tests` and its `Harness` folder. "Not verified" means the asserts of
that file were not read; an empty gap column means none was found, not that none exists.

## 11. OPEN items

- OPEN: exact semantics of open inputs (generalized winding evaluated per piece in floating point; the evaluation point inside a piece) and of sheets (`label_sheets`): read from comments only.
- OPEN: `LinearCoplanarPairs` code path not read; whether its default cost rule ever changes a result.
- OPEN: the soundness lemma of the open-region cull is in PR #2538, not in the design notes; the exceptions of `ExactTriangulation2` (preconditions) argued, not proved.
- OPEN: whether the arrangement can leave a removable helper point that P6 simplification does not remove; whether `ConflictEdges` can be nonzero for closed inputs; which phase makes the opposite-oriented fins in #2979.
- OPEN: the first-hand reason of the 100x-cap result in #2757 (not clean after 0 degenerate); the cause of #2978 (hypothesis: near-coincident exact points rounded together, class B of the #1047 census) is not shown.
- OPEN: the 32,766-triangle vertex split was not run (80 s test); why P4 uses a Delaunay triangulation rather than a flip-only one (hypothesis in P4, asked on #3028).

## 12. Theoretical floor and current gap

Measured 2026-12-20 on master 6d9f0f22019d06d24a5f13939dfb16974a7448c0 (issue #2751, pre-registration comments 7892798319 and
7893104765). Every PR that changes the speed of `ExactMeshBoolean` updates this section with a new run.

**Corrections of 2026-12-21** (#2751 comment 7898088560; they supersede the numbers below where they differ):
- *The ratio depends on the runner's CPU.* The same 100 normal pairs, same job, ours warm / Manifold first call: 2.6-3.2x on Intel
  Xeon runners (6975P-C, 8573C), 3.0-4.1x on AMD EPYC (9V74, 7763; thingi-pairs 50702494794, 50702504786). The 3.6x below came from
  one job and is not a fixed property; compare ratios only within one job and with the CPU logged.
- *Target definition (owner 2026-12-21).* The 2x Manifold target is the median over pairs across Intel and AMD runners, with
  the CPU model and the canary logged per row. Current value on that basis (the two CPU-logged jobs above, 100 normal pairs each,
  ours warm / Manifold first call): **3.36x union, 2.93x difference**.
- *Steady state.* One boolean keeps getting faster for about 10 runs in one process, on both sides (ours 1.5x, Manifold 1.4x from
  the second to the steady run), so the ratio at steady state is only 5-9 % lower (thingi-pairs 50696888711, 50699292054).
- *Warm basis and the runner ceiling.* The timed rows of `boolean-trace` are runs 1-3 of a fresh process, 1.58x (normal) and
  1.28x (size) the time of later runs, and the 4-vCPU runners give about 2x on a purely parallel kernel, not 4x. On later runs and
  with the floor terms divided by the measured ceiling, the floor is **19 % of T (normal) and 16 % (size)**, about 0.5-0.8x Manifold
  depending on the CPU. Gaps as a share of T: self-join 0.22 / 0.21, rounding 0.21 / 0.30, output 0.11 / 0.13, input 0.06 / 0.10,
  pairs without the self-join 0.07 / 0.07 (boolean-trace 50693411507; hashes equal master).
- *Rounding.* Its pair tests themselves (fetching triangles, canonical ids, the filter and exact test) are 1-3 % of T; the
  rounding cost is in the search and scans around them (23-32 % of T).

**Check of 2026-12-23** (#2751; `boolean-trace` 51235732178 on master `b39608bd5` against 50754767608 on `f0ec2ab8c`, same
24 normal and 12 size pairs, union and difference):
- All 72 output hashes and triangle counts are equal.
- The sum of the phase times changed by +6 % (normal) and -12 % (size). The two jobs log no CPU model, so this does not
  separate the code from the runner; no speed change is shown either way.
- The ratios against Manifold below were not re-measured (that needs `thingi-pairs`).

**In short** (as measured 2026-12-20, see the corrections above).
- On Thingi10K pairs our boolean takes a median of **3.6x Manifold** in the normal class (1k-100k triangles) and **2.7x** in the size class (100k-1M).
- The floor below is about **12-13 % of our time**: the unavoidable work of an exact boolean on certified clean inputs, with triangulation and classification counted at their actual time. That is about **0.5x Manifold** (normal) and **0.3x** (size).
- The gap is not exact arithmetic: the exact tests are within 2 % of T of their floor. It is bookkeeping over all triangles: rounding (32 % of T), the self-join (21-24 %), assembly (11-12 %), input setup (7-10 %) and the rest of the pair search (7-9 %). On unknown inputs the self-join cannot be made much cheaper: the library's self-check is already faster than a plain reference at one thread, and its gap at four threads is runner scaling (below).
- 2x Manifold needs T about 45-52 % lower on the normal class (25-28 % on the size class). Without the self-join the gaps above the floor add up to 64 % of T, so 2x is reachable in principle but needs most of that bookkeeping closed. Skipping the self-join needs a certified input, an owner decision on the contract.

**The floor.** It assumes both inputs are certified free of self-intersections, so there is no self-join. The self-join is shown
separately as the cost of our contract. A triangle far from the intersection costs one read and one write. Each term is measured
on the case's own data, in the same process and job, single-threaded, as the median of 5 runs after one warm-up, and divided by the
runner's 4 cores (ideal scaling, which keeps the floor low). Probe: branch `claude/boolean-floor-probe`
(`benchmarks/BooleanComparison/FloorProbe.cs`, tool only, never merged).

| term | work it measures | actual phases it is compared with |
|---|---|---|
| input | copy both inputs into flat arrays | `input`, `setup`, `merge` |
| pairs | a float LBVH per input (Morton radix sort) and the A-vs-B query | `intersections.trees`, `.cull`, `.pairs` with both inputs certified |
| self-join | none (floor 0) | `intersections.pairs` minus the same with both inputs certified |
| exact tests | the plane-side test (6 filtered orient3d) on every candidate pair | `intersections.planes`, `.intersect` |
| cut, classification | not modelled: counted at their actual time (exact points, triangulation and inside queries have no cheap model) | `triangulation`, `classification` |
| rounding | the touched output triangles against each other and against the surviving input triangles near them, a plane-side test per box hit | `rounding` |
| output | write the output arrays and build the `DMesh3` from them | `assembly` (with simplify) |

**Per phase** (medians over the rows; gap = (actual − floor) / T, the whole boolean's time; p90 in brackets):

| phase | normal: actual ms | floor ms | actual / floor | gap | size: actual ms | floor ms | actual / floor | gap |
|---|---:|---:|---:|---|---:|---:|---:|---|
| input | 10 | 0.21 | 45 | 0.07 (0.13) | 99 | 3.4 | 34 | 0.10 (0.14) |
| pairs without the self-join | 8.0 | 1.2 | 8 | 0.07 (0.13) | 108 | 15 | 6 | 0.09 (0.12) |
| self-join | 32 | 0 | | 0.21 (0.39) | 253 | 0 | | 0.24 (0.30) |
| exact tests | 2.0 | 0.47 | 6 | 0.02 (0.04) | 22 | 2.6 | 8 | 0.01 (0.03) |
| cut, classification | 8.5 | (actual) | | 0 | 68 | (actual) | | 0 |
| rounding | 42 | 3.1 | 13 | 0.32 (0.39) | 345 | 11 | 41 | 0.32 (0.37) |
| output | 18 | 1.2 | 10 | 0.11 (0.18) | 157 | 19 | 7 | 0.12 (0.15) |
| **T (all)** | **127** | | floor / T **0.128** | | **1028** | | floor / T **0.118** | |

Reading: by the pre-registered rule (median gap of 10 % of T or more) the lever candidates are rounding, the self-join (only with a
certified input: the result is bit-identical without it on all 72 rows), assembly, and on the size class input setup. The rounding gap
is pair tests per box hit, not triangle count ([BOOLEAN_ROUNDING_SPEED.md](BOOLEAN_ROUNDING_SPEED.md), #2751 comment 7892741800).

**The self-check for unknown inputs** (owner 2026-12-20: skip it only for inputs with a clean certificate). A reference
self-check traverses each input's own LBVH and gives box-overlapping pairs the exact test; a lower bound counts pairs with a shared
corner free past the box test. Both are single-threaded; the self-join is timed at one thread and at four (boolean-trace 50684783274,
50688124796, 50689131108; #2751 comments 7895001968, 7896110669):

| class, op | self-join / T | library / reference (1 thread) | library / lower bound (1 thread) | self-join speedup 1 to 4 threads |
|---|---:|---:|---:|---:|
| normal, union | 0.25 | 0.84-0.93 | 1.32-1.45 | 1.36-1.56 |
| normal, difference | 0.17 | 0.47-0.50 | 0.78-0.82 | 1.40-1.7 |
| size, union | 0.25 | 0.82 | 1.12 | 2.01 |
| size, difference | 0.22 | 0.42 | 0.67 | 1.84 |

At one thread the library's self-join is already faster than the reference. The runner's 4 vCPUs give about 2x on a purely
parallel kernel (filtered `Orient3d`: 1.94x median, 1.77-2.15; a 64 MB memory pass: 2.14x), so they behave like 2 cores. Measured
against that ceiling, a cheaper self-check would save about 4 % of T on normal union and nothing elsewhere, and better scaling of
`intersections.pairs` 2-9 % (all of it in the self-join). Neither reaches the 10 % gate on this runner; a blind counter-review of
the same data agrees. On a machine with many physical cores the scaling share could be larger; that is not measured.

**Runs.**
- Floor, phases and the self-join split, all in one job per class: boolean-trace 50676938793 (normal: 24 pairs x union and difference;
  size: 12 pairs), probe f4bc6d012a652946bc14feac8cd1e6b5e0e7e556. The earlier probe runs 50669876209, 50671862106 and 50673238844
  (without the `DMesh3` build, with cut and classification modelled) are superseded.
- Hash check: master run 50668243666, all 72 rows equal to the probe's.
- Manifold: thingi-pairs 50674343362 (label floor-ratio-2751, manifold3d 3.0.1, ours (warm) and Manifold in the same job, first 100 pairs
  per class; normal p25-p75 3.0-4.6x, size 2.2-3.3x). The floor's stride sample is about 15 % slower against Manifold than the first 100
  in the 2026-12-12 run 49002813975 (6.5x against 5.7x cold), so floor / Manifold uses 4.1x (normal) and 2.8x (size).

**Checks.** The disjoint canary gives 0 candidates and 0 touched triangles. On every row the candidates are at least the
boolean's intersecting pairs, and no modelled floor term is above its actual phase by more than 1 ms.

**Weak points.**
- Accepted: the floor is a model, not a proof, and its code is plain C#. The BVH build costs about 180 ns per triangle; a radix sort
  instead of `Array.Sort` did not change it, and with the build at zero the floor is 0.5x Manifold (normal). With every modelled term
  tripled the floor is 1.05x Manifold (normal) and 0.62x (size): the "reachable in principle" reading needs the model to be within
  a factor of about 2 on the normal class.
- Accepted: runners differ by up to 1.5x between jobs (the same probe gave T = 80 and 121 ms on two runs). Every ratio here is taken
  within one job: floor / T from the probe job, ours / Manifold from the thingi-pairs job.
- Accepted: Manifold's time excludes building its mesh from the arrays (about 0.8x of its boolean, measured locally on procedural
  spheres; manifold3d runs multi-threaded, about 3x CPU over wall on 4 cores). Including it would make Manifold slower and our ratio lower.
- Accepted: the probe's broad phase finds about 3x more candidates than the boolean's own culled search, so its pair and exact-test
  terms are higher than necessary; that only raises the floor.
- Accepted: actual phase times are whole milliseconds, so the small phases carry ±1 ms; their gaps stay under 3 % of T.
