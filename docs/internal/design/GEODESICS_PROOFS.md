# Geodesic distance: the arguments behind the bounds

Appendix A of the former design document, moved here unchanged; code comments cite these numbers. The paper is [GEODESICS.md](../../algorithms/GEODESICS.md). Section numbers without "A." inside this file (3.1, 6b, 6e and so on) refer to the long document at commit `f30fc4b172`.


Self-contained statement of why option A's [Lower, Upper] contains the polyhedral distance. The reviewer needs only
this appendix; the algorithm details beyond what is stated here are free choices that do not affect soundness.
Revised after the review of 2026-11-13 (must-fixes M1, M2 and should-fixes S1-S9, marked in the text).

## A.1 Setting

- M: a manifold triangle mesh, possibly with boundary; every triangle certainly non-degenerate (its doubled area
  enclosed away from 0; otherwise Compute fails with a status, owner decision 4). Vertex coordinates are doubles; the
  true edge lengths l_e = |p_a - p_b| are real numbers, enclosed in intervals.
- S: the source vertices. d(x): the polyhedral distance from S to a point x of M (the infimum of the lengths of surface
  paths), the quantity to enclose at the vertices.
- Interval arithmetic: every computed quantity q is an interval [q-, q+] that contains the real value computed by the
  same formula from the true inputs (inclusion property of `ExactInterval`: + - * / sqrt rounded to nearest and widened
  by one ulp). Corner angles: atan2(|u x v|, u . v) with `CoreMath.Atan2` (correctly rounded) widened by one ulp,
  evaluated at the corners of the argument box. This is valid because the box lies in the open upper half plane
  (|u x v| > 0 for a non-degenerate triangle), so it does not contain the origin, and the set of directions of a
  convex box not containing the origin is an arc whose ends are attained at corners; within (0, pi) there is no branch
  cut. (S3: the first draft argued by monotonicity in each argument, which is false in y.)
- Fact F (MMP 1987 [m]: MMP itself was not read; the statement is as Surazhsky et al. 2005, section 3.1, cite it,
  including the parabolic vertices, read 2026-11-13): a shortest path from S to x is a polyline that is straight inside
  every face and across every edge (straight in the unfolding of two adjacent faces), and passes through a vertex other
  than its ends only if the vertex is a boundary vertex or has angle sum **>= 2 pi** (S1: a flat vertex, angle sum
  exactly 2 pi, can lie on a shortest path).

## A.2 Data

A **window** w lives on one side of an edge e and carries:

- an origin o(w): a source or a pseudo-source vertex, with an interval [sigma-, sigma+] for d(o);
- the unfolded origin as a **disk** (S4, revised 2026-11-13): a centre c (doubles, in the frame of e) and a radius r
  with the true unfolded position s* within distance r of c. The first draft proposed an intrinsic form (intervals for
  the distances to the two ends of e, the position rebuilt by the law of cosines); measured in the prototype it is
  unusable: rebuilding a position from two distances amplifies the width by about 2d / L per unfolding (d the distance
  to the source, L the edge length), eg +-1e-8 after a few steps at d = 5, then unbounded. A box carried through
  rotated frames grows by up to sqrt 2 per face (the wrapping effect). A disk does not: a rigid motion, a reflection
  included, maps a disk onto a disk of the same radius. Per frame change (from edge e to edge e' of the face beyond,
  e' with ends P, Q whose positions are interval boxes in the frame of e): the new centre is computed in doubles,
  c' = R (c - p) with p, q the midpoints of the boxes and R the rotation (and reflection, so that the old face lies on
  y < 0) taking the direction of q - p to +x. With delta_P, delta_Q the half diagonals of the two boxes (the true
  P*, Q* lie within delta_P, delta_Q of p, q), the direction error is at most
  alpha = 2 asin((delta_P + delta_Q) / (2 (|PQ| - delta_P - delta_Q))) (plus the rounding of the direction, 8 ulp(|PQ|) /
  |PQ|), which needs delta_P + delta_Q < |PQ| (else the step fails with a status); its first-order form
  (delta_P + delta_Q) / |PQ| may be used only with a margin for delta_P + delta_Q << |PQ|. Then
  r' = r + delta_P + (|c - p| + delta_P + r) alpha + 16 (ulp terms), every term rounded upwards: the true image of s*
  differs from c' by at most r (the old radius, preserved by the motion), delta_P (the shifted origin), the rotation
  error alpha acting on |s* - P*| <= |c - p| + delta_P + r, and the rounding of the computed centre. (The review wrote
  (|c - p| + delta_P) alpha; the r alpha term is added here since r is not negligible against |c - p| in general.) (Review of #807, S3: the first form lacked the cross term alpha delta_P and used box widths; the prototype's
  widths were conservative but its cross term was missing.) So r grows additively by about (|c| + L) 1e-15 per step,
  not multiplicatively. Measured on long bumpy strips (250, 1000 and 4000 x 3 vertices, unit spacing): the
  radius relative to the distance rises to 1.2e-12 and then stays there up to 4000 edge lengths (by distance, log2
  buckets: 4e-14, 8e-14, 1.4e-13, 2.5e-13, 5e-13, 1e-12, 1.1e-12, 1.2e-12, then 1.2e-12 to the end);
- an outer interval O(w) and an inner interval I(w) of e (parameter intervals, clipped to e; I may be empty);
- whether e is a boundary edge on w's side (a **terminal** window, M1): terminal windows are recorded like any other
  (edge ends, Lower, Upper, the pseudo-source trigger) but never propagated.

Lower and upper values of w on a set J of e: L_w(J) = (|x - s| + sigma)- and U_w(J) = (|x - s| + sigma)+, evaluated
in interval arithmetic over x in J and the reconstructed position s.

Lower(v) = the minimum of L_w({v}) over all windows (terminal ones included) whose outer interval contains the vertex v
as an edge end, and 0 if v is in S. Upper(v) = the minimum of U_w({v}) over windows whose inner interval contains v,
and of Upper(u) + l_uv+ over the neighbours u (an edge path is a real path), iterated to a fixed point (Dijkstra on
these values), so Upper is finite on every component with a source.

## A.3 Claims

- **A1 (realised inner intervals).** For every window w there are a real point s* in the reconstructed position set of
  w and a real path P* from S to o(w) of length at most sigma+ such that for every x in I(w) the segment from s* to x
  lies in the unfolded strip of w's history. Then P* followed by that segment is a surface path to x of length at most
  U_w({x}).
  *Initialisation:* a source o in face F: s* = o, sigma = [0, 0], a window on the opposite edge with I = the whole edge
  (a face is convex); terminal if that edge is a boundary edge (M1: eg the unit square split by its diagonal from
  (0, 0) to (1, 1), source (0, 0): the opposite edges of both faces are boundary edges, and without terminal windows
  Lower would be +inf at (1, 0) and (0, 1)).
  *Propagation* across the face F' beyond e into its two other edges: the child's inner interval on an edge e' of F'
  is the set of points that lie on a ray from s through I(w) **for every s in the position set**, computed with
  outward rounding and clipped to e'. The child keeps s* and P*.
  *Degenerate projections (S2):* when the position set is not certainly strictly on the far side of e's line, or a
  denominator of the projection contains 0, the child's inner interval is empty (and its outer interval is the whole
  reachable edge, A3). When it is uncertain on which side of the opposite vertex of F' a ray passes (the split of w
  between the two edges), the inner intervals are kept only where the side is certain.
  *Pseudo-sources:* a pseudo-source at vertex p gets sigma+ = Upper(p) at its creation, which by A2 is at least the
  length of a real path P* to p; its windows start at s* = p. Upper(p) may still be +inf then; when it decreases, p is
  re-emitted or its windows' sigma+ tightened (S5; this affects the width only, not soundness).
  *Inner intervals may be shrunk by any rule* (heuristic trimming included): a subset of a realised set is realised.
- **A2 (Upper).** Upper(v) >= d(v). From A1 and from edge paths being real paths.
- **A3 (outer coverage of a shortest path).** Let gamma be a shortest path from S to a vertex v, crossing edges at
  y_1, ..., y_k between its pseudo-source vertices p_0 (a source), ..., p_m. Claim: for every crossing y_i after p_j
  there is a window w with o(w) = p_j, y_i in O(w) and L_w({y_i}) <= d(y_i); and at each p_j, Lower(p_j) <= d(p_j).
  *Lower side needs no visibility:* for the window of gamma's segment, the position set of w contains the true
  unfolding s* of p_j along gamma's faces; gamma's piece from p_j to y_i is the straight segment in that unfolding
  (F), so its length is |y_i - s*| and d(y_i) = d(p_j) + |y_i - s*| >= sigma- + |y_i - s*| >= L_w({y_i}), given
  sigma- <= d(p_j).
  *Propagation:* the child's outer interval on e' contains every point on a ray from any s in the position set through
  any point of O(w) (outward-rounded interval evaluation of the projection, clipped to e'; the whole reachable edge or
  both edges in the degenerate cases of S2). gamma continues straight from s* through y_i to y_{i+1}, so y_{i+1} is in
  the child's outer interval. At the last crossing before p_{j+1} (or v), the edge end p_{j+1} is reached: O(w)
  contains it (outer intervals are closed and include edge ends they reach), so Lower(p_{j+1}) <= L_w({p_{j+1}}) <=
  d(p_{j+1}). If the edge beyond is a boundary edge, the child is a terminal window and still records its edge ends
  (M1; also the case where p_{j+1} has only boundary edges besides e).
- **A4 (safe pruning, M2).** Any rule that removes a sub-interval J from O(w), or a whole window (J = O(w)), must
  certify over all of J, by an interval evaluation over J:
  inf_J L_w > sup_J B, where B(x) is a certified upper bound of the length of a real path to x, ie either U_{w2}(J) for
  a window w2 with J inside I(w2) (MMP trimming, made one-sided), or Upper(u) + |u - x| for a vertex u of a face
  containing J (evaluated as Upper(u) + sup_{x in J} |u - x|, the segment from u to x lying in that face). The
  inequality is strict between computed bounds. A pointwise test at the ends of J or at a computed bisector point is
  **not** enough: |x - s| - |x - s2| is not monotone on J. In MMP trimming the computed bisector is only a guide: each
  side of it is removed from the dominated window only as far as the interval test over that piece succeeds (split the
  piece if needed); an uncertain band around the bisector stays in both outer intervals.
  Such a rule never removes gamma's crossing y_i from gamma's window: there L_w({y_i}) <= d(y_i) and every real path to
  y_i has length >= d(y_i), so inf_J L_w <= L_w({y_i}) <= d(y_i) <= sup_J B for any J containing y_i, and the
  condition fails. Hence A3's chain survives every pruning.
  The vertex filters of ICH and VTP are **not** of this form: they drop a whole window on a test at its ends, justified
  by a lemma of the respective paper. They may be used in the plain-double measurement probe, but in the certified
  version only after the lemma is proved in interval form as its own claim and reviewed (coordinator, 2026-11-13).
- **A5 (pseudo-source test and re-emission).** A vertex is made a pseudo-source unless it is not on the boundary and
  its angle sum is certainly below 2 pi, ie sum+ < 2 * Math.PI (S1: Math.PI is the double below pi, so 2 * Math.PI,
  an exact doubling, is below 2 pi, and sum+ < 2 * Math.PI implies sum < 2 pi; a flat or uncertain vertex becomes a
  pseudo-source). Extra pseudo-sources cost time only; missing ones would break A3 at a vertex of gamma. A
  pseudo-source emits into **every** incident face, including those behind a saddle (S7; the exact algorithms emit only
  into the shadow region; a certified shadow test is a later optimisation with its own claim). Its windows use sigma- =
  Lower(p) at emission. If Lower(p) later decreases, p is emitted again with the new value (label correcting), so the
  final sigma- of the windows of the chain is <= d(p). The queue order (by window minimum lower value, ties by creation
  id) affects only cost and determinism, not soundness. A limit on re-emissions and windows ends with a status, never
  with a wrong bound.
- **A6 (merging duplicates).** Two windows on the same edge side with the same origin, overlapping outer intervals
  **and** overlapping position sets and sigma intervals (S6: the same origin alone is not enough, since a saddle loop
  can unfold the same vertex to two different places) arise when two face sequences unfold the same pseudo-source to
  the same place, eg on a plane. They may be merged into one with the hull of their position sets and sigma intervals,
  outer = the union, inner = the inner interval of one of them. A3: the merged L is at most both, and its outer
  propagation covers both rays. A1: the kept inner interval keeps its witness s*, which lies in the hull, and the
  child's inner interval is computed for every s in the hull, so it is realised from s*. Without merging, such
  duplicates are never certainly dominated (equal functions) and would double at every step.
  *Amended (#1058, section 6c):* they are merged only when at most one of them has a nonempty inner interval, and the
  kept inner interval is that one (clipped to the merged outer interval). Two nonempty inner intervals, eg the two
  halves of a fan split at a vertex whose rays meet again, stay two windows: dropping one cost Upper up to 8%, and
  skipping a merge removes nothing, so it needs no argument beyond the cost, which section 6c measures.

**Conclusion.** Lower(v) <= d(v) (A3, A4, A5) and d(v) <= Upper(v) (A1, A2), for every vertex v of a component with a
source. Both bounds are deterministic (serial, total order) and, away from overflow and the subnormal range,
bit-identical up to the factor 2^k under 2^k scalings (every operation, the one-ulp widening and the correctly rounded
atan2 of scaled arguments included, scales exactly) (S9). Rotations are not bit-identical: the separate test on the
rotated 169-degree plane checks that the enclosures overlap.

## A.4 Assumptions and open points for the reviewer

1. Fact F for boundary vertices and the exact statement of MMP's lemma (to be read in MMP 1987; section 3.5).
2. A3 needs the window of gamma's segment to be created at all: the initialisation from each source into every
   incident face and the emission of every pseudo-source into every incident face (A5, S7).
3. Points on edge ends and boundary edges are covered by the terminal windows (M1) and by the pseudo-source rule for
   flat vertices (S1); gamma through a vertex that is certainly convex and not on the boundary is impossible by F (S8).
4. Termination and cost are not part of the argument (limits with a status). Whether the uncertain regions stay small
   (they should: two windows with different origins are within rounding of each other only near a bisector point) and
   how much the positions widen along long strips (S4) were measured in stage 1: about 1.2e-12 relative, saturating
   (A.2).
5. Non-manifold input and degenerate triangles are refused with a status; the mollified metric is not used (owner
   decision 4).

## A.5 Second round (2026-11-13): flat vertices, ties, grazing rays, borrowed filters (for review)

Found while building the gate-3 prototype. A7 and A9 are proposed claims for the independent review; A8 is withdrawn.
The prototype implemented an earlier form (an angle-sum stand-in for flatness, the implicit closure below, a sliver
skip and A8); it was exact on every test mesh, but that is a measurement, not the argument.

- **A7 (exactly flat vertices need not be pseudo-sources), constructive form.** (Reviewed; **not shipped**: the
  continuation windows duplicate the ordinary windows on flat regions, section 6b; an open item.) S1 / A5 make every vertex that is not
  certainly convex a pseudo-source; an enclosed angle sum of exactly 2 pi is never certainly below 2 pi, so every flat
  vertex would emit (on the aligned ridge in plain doubles: 281 s instead of 5 s). Proposed instead:
  *Exact flatness test* (decides angle sum = 2 pi exactly, without angles; all predicates exact, on the double
  coordinates). Let n_0, ..., n_{k-1} be p's neighbours in fan order (n_k = n_0), at an interior vertex.
  (i) *Coplanar fan:* every neighbour lies on the plane through p and two non-collinear neighbours (`Orient3d` = 0);
  project onto a coordinate plane on which that plane projects regularly (a plane whose `Orient2d` of p and the two
  neighbours is non-zero). Require every consecutive sector to turn the same way, `Orient2d(p, n_i, n_{i+1}) > 0` (each
  sector angle in (0, pi)), and count the **winding**: with the reference ray from p through n_0, count the sectors i
  that reach or pass the ray, ie `Orient2d(p, n_i, n_0) > 0` and (`Orient2d(p, n_0, n_{i+1}) > 0`, or n_{i+1} on the
  ray: `Orient2d(p, n_0, n_{i+1}) = 0` with n_{i+1} - p in the direction of n_0 - p), the last sector (back to n_0)
  included. The angle sum is 2 pi times that count; require exactly 1. One sign alone does not suffice (review of
  #807, M1): eight sectors of 90 degrees turn the same way and wrap twice (4 pi, a saddle).
  (ii) *Straight fold:* two neighbours a = n_0 and b = n_j lie on a line through p on opposite sides (`Orient3d` and
  `Orient2d` collinearity exact, and (a - p).(b - p) < 0, exact); each half (n_0, ..., n_j and n_j, ..., n_k) is
  coplanar with the line ab, and within its own plane every intermediate neighbour lies strictly on one side of the
  line ab (constant non-zero sign of `Orient2d` against the fold line) with all consecutive sectors turning the same
  way. Then each half goes from ray pa to ray pb without crossing the fold line, ie spans exactly pi, and the total is
  2 pi.
  Any other vertex that is not certainly convex stays a pseudo-source (S1).
  *Continuation window.* When a window's ray through an exactly flat vertex p is possible (p lies in the outer
  interval's image, ie the split point or an edge end of the window's propagation is uncertain about p), unfold p's fan
  into the plane of the current face: by flatness the unfolding is single-valued (going around either side gives the
  same positions). The straight continuations of the rays from the disk (c, r) through p form a cone with apex p; with
  outward rounding it can meet the sectors of several fan faces (review of #807, S1). Create, in **every** fan face
  whose sector the outward-rounded cone meets, a window on the edge opposite p with the same origin and sigma, its disk
  transformed into that edge's frame, outer = the outward-rounded image of the cone in that face, inner empty.
  *Proof sketch.* A shortest path gamma through an interior vertex p with angle sum exactly 2 pi is straight in the flat
  unfolding of p's fan (review of #807, S2; Fact F is the context, MMP [m]): the two branches of gamma at p split the
  fan into two sides whose angles sum to 2 pi; if one side had an angle below pi, that side unfolds into a planar
  sector of angle below pi, and two points of gamma near p, one on each branch, are joined by a chord inside that
  sector which is strictly shorter than the path through p, contradicting gamma being shortest; so both sides are at
  least pi, hence exactly pi, and gamma is a straight line through p in the unfolding; its piece before p is carried by a window w whose outer image contains p (A3), its unfolded origin s* lies
  in w's disk, and its continuation beyond p is the ray from s* through p, which lies in the cone and so hits the edge
  opposite p in F_k inside the continuation window's outer interval; the lower bound there is at most d by the same
  triangle-inequality argument as A3. So A3's chain continues past p without emission from p. Windows that pass p on
  either side are unchanged; the continuation window only covers the ray through p itself.
  *Grazing rays (replaces the sliver skip).* The case where a window's end ray runs exactly along the next edge (the
  source in line with an edge PQ, the ray passing through P and running along PQ) is the ray through the vertex P (and,
  at the far end, Q); it is covered by the continuation window at P (and Q) when they are flat, and by emission when
  they are pseudo-sources. The prototype's skip of such slivers is withdrawn: it cut the sweep of windows around P on
  one side, and nothing proved that the other side's sweep reaches the exit face.
- **A8 (tie slack, Lower - F Delta_max): withdrawn.** The prototype dropped a piece of a new window w where an
  inner-valid window b was better by at most Delta and subtracted F Delta_max from every Lower (F faces, since a
  shortest path crosses each face at most once). That is not sound: the drop removes w's piece at gamma's crossing
  y_i, and b's rays leave y_i in another direction, so b's descendants need not cover gamma's continuation; the real
  path "b to y_i, then along gamma" is carried by no window. The face count bounds the number of drops, not this loss of
  coverage. Ties are resolved only by subsumption (b's disk contains w's, sigma_b contains sigma_w, the outer pieces
  inside b's: then L_b <= L_w pointwise and b's propagation covers w's rays) or by merging into a pending window (A6).
  The subsumption drop is certified: |c_w - c_b| + r_w <= r_b with the left side rounded upwards, and the containments
  sigma_b- <= sigma_w-, sigma_w+ <= sigma_b+, b.o0 <= piece start, piece end <= b.o1 as exact comparisons of doubles.
  In the A7 setting the prototype needed almost no tie drops (0 on every test mesh, 8 on the 317 x 317 terrain).
  Cost of withdrawing A8, measured on the 317 x 317 terrain (net10 Release, same prototype, tie slack 0 against
  1e-12): 1320225 instead of 1320199 windows (+26), 21.5 s instead of 20.5 s (within the run-to-run variation), and a
  much tighter enclosure (largest relative width 4.0e-8 instead of 2.5e-5, since the F Delta_max debt is gone). Drops
  allowed from now on: certified dominance (A4); subsumption, which needs all three of the certified disk containment
  |c_w - c_b| + r_w <= r_b (left side rounded upwards), sigma_b containing sigma_w, and w's outer pieces lying inside
  b's outer interval (exact comparisons); and A6 merging. An accepted A9 rule would be a **fourth** kind of drop: it is
  lemma-based (a VTP observation), not an instance of A4, and is used only after its own review.
- **A9 (VTP's pruning in interval form), a proof sketch, unreviewed.** Qin et al. 2016, Proposition A.1, prove eight observations (a)-(h): with
  windows w0, w1, sources p, q and pseudo-source distances sigma0, sigma1 in one plane, w1 is redundant if a strict
  inequality between two path lengths holds at one constructed point, eg (a): where the line pK meets the upper ray of
  w1 at K, if sigma0 + |pK| < sigma1 + |qK|. The observations are statements about real geometry. Restated: a rule
  may remove w1 (or the sub-window named) only if (1) every geometric precondition (that the line meets the ray, the
  order of points along an edge, a point lying on a segment's extension) is certified for all positions in the disks
  and all sigma in their intervals, by outward-rounded evaluation, and (2) the strict inequality holds between the upper
  enclosure of the left side and the lower enclosure of the right side. Then it holds for the true positions, and the
  real-valued observation applies to them. Conditions for soundness in our setting (review of #807, M2):
  *The dominating side must be realised geometry.* Its path length is enclosed with sigma0+ and over w0's whole disk
  (so it bounds the path from the witness s0* of A1), and every precondition about w0's rays (where a ray of w0 meets
  an edge, a line or another ray) is certified on w0's **inner** interval I(w0), not on O(w0): only rays through I(w0)
  are real surface paths. *The dominated side* is enclosed with sigma1- and over w1's whole disk. That is enough: the
  windows on a chain of A3 come from the final emission of their origin, so sigma1- <= d(o1) <= sigma1+ (A5), and a
  window of an earlier (stale) emission lies on no chain, so removing it is harmless. The removed set is w1's outer
  interval (or the named sub-window of it), which meets A4's whole-piece requirement because the observation concludes
  redundancy of the whole (sub-)window.
  *Template for each observation used* (one claim each, reviewed before use): the observation's statement; its
  geometric preconditions written as predicates over the disks, with w0's rays restricted to I(w0); the inequality as
  (left side)+ over w0's disk with sigma0+ < (right side)- over w1's disk with sigma1-; the removed set.
  *Observation (a), written out:* K is constructed on the upper ray of w1 (the ray from w1's source through w1's upper
  end); preconditions: for every q in w1's disk, K lies on that ray (beyond the edge, in the face where the observation
  is applied), and the segment from w0's source to K is a ray of w0 through a point of I(w0) for every p in w0's disk
  (the point where it crosses w0's edge lies in I(w0), certified), so p -> K is a real path for the witness; inequality:
  (sigma0 + |pK|)+ over w0's disk < (sigma1 + |qK|)- over w1's disk. Observations (b)-(h) each need their written
  interval form under this rule in their own reviewed claim before use; none is used before then.

## A.6 A7' (2026-11-19, for review): an exactly flat vertex needs neither emission nor continuation windows

Replaces the constructive form of A7 (A.5), which is sound but duplicates the ordinary windows (section 6b). The exact
flatness test and the proof that a shortest path through an exactly flat interior vertex p is straight in the unfolding of
p's fan are those of A.5 and are not repeated. What is new is the claim that the **ordinary propagation already
carries the straight continuation**, so p can be of kind 0 (no emission).

*Setting.* p is an interior manifold vertex accepted by the exact flatness test (angle sum exactly 2 pi). A window
W on an edge e of the face F = (a, b, p) with p in its outer image: the ray rho from a point s of W's disk through p
meets the closed edge e at x in O(W) (closed). Let rho' be its continuation beyond p, straight in the unfolding of p's fan
(by flatness the unfolding is single-valued; positions of s in the frame of any edge of any fan face follow from W's
disk by the rigid frame changes of A.2 along the walk, whichever way round p the walk goes). Let F_k be the fan face whose
closed sector at p contains rho' (two faces if rho' runs along an edge; take either), and e_k its edge opposite p.

*Invariant.* A *walk window* is a window W (before any drop of A4, subsumption or A6) on an edge f incident to p or
opposite p, with: origin o and sigma enclosing d(o); a disk that contains the unfolded position s* in f's frame, with s*
in the closed back half-plane of f (A.2, A.3); and a closed outer interval O(W) that contains t_p, the parameter of the
crossing of the ray from s* through p with f (for an edge incident to p: the end p itself, t_p = 0 or L), or, for
the window on the edge opposite p, the crossing of the continuation rho'. The claim: *for every shortest path gamma that
passes through exactly flat interior vertices, and every such vertex p on it, the arrival of gamma at p establishes the
invariant for a window on an edge of p's fan, the invariant is preserved around the fan, and it ends in a window on the
edge e_k opposite p that satisfies A3's invariant for gamma's continuation.* Induction along gamma's flat vertices (collinear
flat chains are everywhere on lattice planes, so a window of the walk of p can be the arrival window of the next
flat vertex q; the arrival types below cover that): A3's chain continues past every flat vertex without a pseudo-source,
with A3's triangle-inequality argument for the lower bound.

*Arrival types.* gamma reaches p (i) as the third vertex beyond the edge e of a window W of the chain (the ordinary case:
p in W's outer image, `Propagate`'s `xc`); (ii) along an edge (q, p), after a pseudo-source, the source or a flat vertex
q: q's emission or the source's windows are whole-edge windows on the edges opposite q, and the window on the edge
(q, p) of a face at q has the whole edge as outer interval (the D = 0 case of `Child`: the rays from a source on the
line of the edge are parallel to it), so t_p = L is in O(W); for a flat q reached by a walk the same holds by the
invariant at q; (iii) p as an edge end of a window's outer interval, ie the ray through p is the end ray of W's cone:
the child whose clip contains that end is created as in (a).

*Proof sketch.* (a) *First step, type (i).* Propagate computes xc, an enclosure of the crossing of the ray through p
with e; the true crossing t_p lies in xc and in O(W) = [O0, O1]. If xc.Hi > O0 the child on the edge (a, p) is created with
the clip [O0, min(O1, xc.Hi)], which contains t_p; otherwise xc.Hi <= O0 and t_p >= O0 force t_p = O0 = xc.Hi, and then
xc.Lo < O1 (W alive), so the child on (p, b) is created with the clip [max(O0, xc.Lo), O1], which contains t_p as its
end. Either way one child, on an edge (p, y_1) of F, has a clip of positive width that contains t_p. (b) *The child
is created, by strict widening.* For a fixed source position the crossing of the rays through the clip's points with
the line of the next edge is strictly monotone in the clip parameter wherever the denominator D of Mu keeps its sign, so a clip of
positive width gives a crossing set of positive width. `Child` computes an enclosure of it (the hull of Mu at the clip
ends, with D certified on the box and the clip, otherwise the whole edge): every interval operation rounds outward,
so the computed enclosure contains the true set and is at least as wide, and the disks never have radius zero, so
`u1 > u0` holds. The set contains the crossing 0 (or L) of the ray through p, as that ray meets the line of (p, y_1) at
its end p. The case D = 0 (the grazing ray of A.5) takes the whole edge. No special case for a collapsing enclosure
is needed or wanted: a window of one spacing would be a window that no argument supports. (c) *Around p.* The window
on (p, y_1) has p at one end of its outer interval (invariant), of positive width, and (a), (b) apply to its propagation
into the next fan face F_1 = (p, y_1, y_2): the child on (p, y_2) has a clip that contains the end of e_1 at p. The walk
goes on face by face, with the disk carried by A.2; the invariant holds at every step. (d) *End of the walk.* In the
unfolding of the fan the walk turns by the sector angles, and the straight continuation rho' lies in the closed sector
of F_k after a total of at most pi (either way round: the two sides of the branches are exactly pi each). In F_k the
window on (p, y_k) splits at the ray through the third vertex y_{k+1}; the child whose clip contains t_p on the side
of the true crossing is the child on the edge e_k opposite p (the one that sits beyond the ray through y_{k+1}'s side
of rho'), by the same case split as (a), and its outer interval contains the crossing of rho' with e_k, which is
the soundness of `Child` (an enclosure of all rays of the clip over all positions of the disk, A3). If rho' runs along an edge
(p, y_j), the walk ends on that edge: its window has the whole-edge outer interval by D = 0 (b) and carries the ray to
y_j by A3's vertex rule (`SetLower` of the third vertex, then the children at y_j). []

*Windows beyond the walk.* Where the walk's turning exceeds pi (a child created past F_k, theta > pi) the windows have
empty inner intervals (their rays are not rays of a real path) and only add terms to the Lower minimum: harmless, and
the same as the windows around a vertex today.

*Assumptions and open points for the reviewer.* (1) The claim needs the ray through p to be an end ray of the closed clips
of both children of a window; this is the strict-enclosure argument of (b) (every operation widens), not a measurement; the
probe of 6d dropped no child by `u1 <= u0` in any run, from 2 x 10^3 to 4 x 10^6 windows, consistent with it.
(2) A window of the walk is dropped only by certified A4 dominance or by subsumption. The point each protects: for a
walk window the point t_p, with L_w(t_p) <= d(p) (it needs sigma- <= d(o), A5's invariant); for W_k the crossing of
rho' with e_k. Subsumption is a same-origin rule: a subsuming window has the same origin, a disk containing w's, and its
outer interval contains w's piece, so it carries t_p as well and its lower function is at most w's on the piece. Windows
of other origins remove a piece only by certified A4 dominance, whose strict inequality at every point of the piece
includes t_p and the crossing of rho': the lower bound there stays at most d. (3) The exact flatness test is the one of
A.5 (reviewed); an angle sum of 2 pi + 1e-16 is **not** flat and stays a pseudo-source, so nothing is claimed for nearly flat
vertices. Flat boundary vertices stay pseudo-sources (S1: a boundary vertex is never kind 0), as does a flat vertex that is a source.

## A.7 The plain-double class (2026-11-19, second version after the independent review; for review)

The class of section 6e is the window propagation of A1-A6 without intervals: a window keeps its edge side, its outer parameter
interval [b0, b1] on the edge, the origin, sigma, and the unfolded position (sx, sy) of the origin in the frame of the edge, in
doubles; no inner intervals, no disks. Layout, 64 bytes: edge side 4, origin 4, b0 and b1 16, sx and sy 16, sigma 8, xi 8 (the
accumulated distance error of the window, after Surazhsky et al. 2005: xi' = max(xi_0, xi_1) + the error added by this step, and
at a merge the larger), e 8 (the error radius of the outer ends, below), exactly 64 (since #1792 also P 8, the position error of the origin: 72 bytes; the origin's root source is in a table by origin
vertex; the sign bit of the side index is the pending, propagated, dead flag; the vertex test's per-vertex error xi_u is an array). The class is **sound in two halves**, which the first version of this note mixed up:

- **Coverage C:** for the shortest path gamma to a vertex v there is a window on gamma's chain whose outer interval contains gamma's
  crossing and whose function f_w(x) = sigma + |x - (sx, sy)| at the crossing is at most d(v) + xi_w.
  **The overshoot bound at a pseudo-source (#2228) and the gap left (#2244).** C's hand-off at a pseudo-source q needs q's emission to carry a bound
  of dist[q] - d(q): the covering candidate's xi, not that of the value accepted last. #2228 tracks it along the accepted values (amendment below).
  **Known gap (#2244; for complete runs counted and closed in A.18):** a covering candidate that arrives after a lower, non-covering value was accepted, and is rejected, is not tracked, so C
  does not hold in that case, also in an `Ok` run (A.11, "Known gap").
- **Realisability R:** for every window w and every x in its outer interval, f_w(x) >= d(x) - xi_w, where d(x) is the polyhedral distance
  of the point x of the edge. `Distance[v]` is the minimum of f_w at v over the windows that reach v, so R is what keeps it from
  undercutting d, and C is what keeps it from overshooting. "Opening an interval only adds windows" is not enough here
  (the first version said it): an added piece on rays that do not exist can undercut d.

R survives a margin opening: f_w is 1-Lipschitz in x, and so is d along the edge, so an interval opened by m beyond a realised
piece has f_w(x) >= d(x) - xi_w - 2 m there; the opening adds 2 m to xi. Openings are therefore allowed only by a margin m
around realised rays, never to a whole edge on the rays' account, with the exceptions of the next paragraphs.

**The ends and the split (replaces the closure margin of the first version, B1).** The ends O0, O1 of a window come from the previous
step's `Mu` and frame change, and are rounded too; if O1 comes out short, the test "xc in [O0, O1]" fails and the ray through the
next flat vertex is lost (the gate-2 failure on the aligned ridge: 9.75e-3). Rules:
1. *Snapping.* The end of a child's clip that is the split ray (the ray from the origin through the third vertex p) maps to the
   vertex p exactly: the child on the edge (a, p) gets the end 0 or L assigned, not computed from `Mu`. Every ray through p meets
   the line of the next edge at p, so this is the true value and no error analysis is needed for it: A.6 (a)-(c) hold for the
   ray through p. The ends where the clip meets O0 or O1 are carried as computed.
2. *Margin on interior ends.* Each window carries e, an error radius of its ends (it matters only at O0 and O1: the code clamps
   a computed `Mu` beyond an edge end to that end). e_child = e_parent x g + the rounding of `Mu` + the rounding of the frame change.
   (a) g is the largest |dMu/dt| over the clip: Mu is monotone where its denominator D keeps its sign, so g is taken at the end where
   |D| is smaller, g = |det| / min(|D(t0)|, |D(t1)|)^2 scaled to the edge length; this is first order, so when e x |dD/dt| is comparable to min |D|
   the interval of D over [t - e, t + e] is evaluated, and if it reaches 0 rule 3 applies. (b) `Mu`'s own rounding near a small D:
   eps (|N| + |Mu| |D|) / |D| (N the numerator), a term of its own. (c) The frame-change rounding is c eps x the largest coordinate
   magnitude, not the extent: the mesh is recentred once on the centre of its bounding box (a translation, applied the same way to every
   input, so 2^k scalings stay bit-exact), and the extent is then the right scale; a mesh far from the origin (UTM) is
   thereby no worse than one at the origin, up to the rounding of the recentring (c eps x the original magnitude, once). The split test is
   xc in [O0 - e, O1 + e] and the children's ends are opened by e. The new window's xi grows by 2 e (the Lipschitz argument above).
3. *D uncertain.* If the sign of D is not certain at a clip end (within e of 0), that end maps to the edge end the rays escape toward
   (the vertex end on the side where D changes sign), not to the whole edge.
4. *The whole edge is allowed only* when the origin is a vertex of the face being entered (an emission: the rays from a vertex to the
   opposite edge are real) or for the ray along an edge from its end (A.6 (d): the edge itself is a path). If sy >= -xi (the origin on
   or near the line of the edge, behind or on it; the position error is xi, a distance, not e, a parameter error) the window is the
   along-the-edge case of rule 4, not a general one. **An along-the-edge window** has the value sigma + |s - q| + |x - q|, with q the
   end vertex it comes from (the ray along the edge is the path to q, then along the edge), and it inherits xi from the window that reached q;
   its only children are the far end vertex (continuing the walk if that vertex is flat, A.6 (d)) and never whole-edge windows in the adjacent faces.

**Amendment of 2026-11-29 (#1792): position error, rule 4', vertex pins, the cost of an opening.** Next to slivers, rule 4 as written above
(the origin within *xi* of the line) made the class return `Ok` with distances up to 17 % too long. The chain:
- the angle term `4 cEps / Rp` at a clip end 1e-6 from the origin gave E of about 1e-7;
- the opening E R^2 / h became a whole edge;
- xi grew by 2 errU per hop to the size of the mesh;
- rule 4 then collapsed windows whose origin lay up to 1.05 (unit scale) off the line, and their rays were lost.

Xi is a distance error that also holds the openings, not a position error. Four changes, each with its bound.

*(P) The position error.* Each window carries P, a bound of |S - S*|: the stored unfolded origin S against the true one S*.
- **The bounds are derived in A.10 (#1965).** This list stated them from two premises that were not derived: a vertex placed in the parent's frame within
  4 Eps of its coordinates, hence the direction within 4 Eps (|A| + |B|) / len, with a factor 8 for safety. The first is false (`Place` errs by up to 13.87 Eps
  |c - a|), so the first version's delta_hop, 8 Eps (|r| (|A| + |B|) / len + |S| + |A| + |B|), and the emission's P = cEps were not proven.
- Emission: P = max(cEps, 16 Eps (|Sx| + |Sy|)) (the placement of the third vertex, A.10 (5)); its Xi carries the same value.
- Child: P_c = P + max(Sy, 0) + delta_hop. The clamp term is 0 in fact: every window has Sy <= 0 (A.10 (4)).
  - delta_hop = max(4 cEps, D_u |r| + 24 Eps (|S| + |A| + |B|)) (A.10 (4)), with r = S - A, A and B the child edge's ends in the parent frame, len its length, and
    D_u the error of the child's unit direction (A.10 (2)).
  - The code takes the norms as L1 norms (|x| + |y|). They are at least the Euclidean ones, so the bound only grows, and they need no square root.
  - Rule 2 (c) assumed 4 cEps, which is too small for a short child edge next to long ones (a sliver: 1e-7 against 1) and for an origin far beyond the extent (long unfoldings). That value stays the floor.
  - The same delta_hop replaces the 4 cEps of the angle term (delta_hop / Rp) and of the frame margin of the opening charge (8 delta_hop, see the rounding margins of (e)).
- Along-the-edge child: P = max(cEps, 20 Eps (|A| + |B|)): its origin is the vertex q, at 0 (exact) or at len, which errs by the placement of the edge's ends (A.10 (6)).
- Merge: P_b = max(P_b, P_w + dp), because b keeps its position and the merged rays come from an origin dp away.
- The child's xi grows by the same max(Sy, 0) + delta_hop (plus cEps), so the realisability chain below holds through the stored origins.
- The window grows from 64 to 72 bytes.

*Rule 4' (replaces rule 4).* Collapse to the along-the-edge window when h = |csy| <= P_c + 4 cEps: the origin may truly be on the line,
which was the intent of rule 4, with the right quantity. Collapse also when h <= xi + 8 cEps and all of the following hold:
- the origin projects outside the edge, on the side of its end vertex q (csx <= 0 or csx >= len);
- q is a pseudo-source (saddle, boundary or source);
- w reaches q: q's coordinate on the parent edge lies in the child's clip [t0, t1], widened by EP there. The proof below needs q's recorded distance to be at most sigma + |S q| (what `RecordEnds` and `Propagate`'s `SetDist` record from w), which w gives only for a q its rays reach (review of 2026-11-29: with EP(0) < B0 < xc the collapse dropped the fan of [B0, xc] while q got its distance from another window, up to about 2 h longer);
- h + 2 P_c <= PinSlack cEps;
- MaxDistance is infinite. With a finite one, q may lie beyond it and never emit, while points of the dropped fan up to h closer are within it.

*Proof (coverage).* Put the edge on the x axis from 0 to len, with q at 0, S* = (-d, -h*), d >= 0, h* <= h + P_c.
- Every dropped ray crosses the edge at some X_u = (u, 0), 0 <= u <= len, and continues to points x.
- The path q -> X_u (along the edge) -> x (along the ray) is a surface path from q. Its excess over the straight |S* x| is
  g(u) = |S* q| + u - |S* X_u| = sqrt(d^2 + h*^2) + u - sqrt((d + u)^2 + h*^2).
- g(0) = 0 and g'(u) = 1 - (d + u) / sqrt((d + u)^2 + h*^2) >= 0, so g grows towards its limit sqrt(d^2 + h*^2) - d <= h*.
- So q's windows, which exist because q is a pseudo-source, reach every point of the dropped fan within h* + |S - S*| <= h + 2 P_c of its distance. They start from q's recorded distance, at most sigma + |S q| because w reaches q (with + xi there, the slack of one emission would not cover the fan).
- Every emission carries at least PinSlack cEps (64 cEps) in its xi (DropSlack since rule 4''), which covers this.
- The hand-off cannot go round in a circle (two pseudo-sources closer than the slack collapse onto each other): q's path runs along e2 and then
  the dropped ray, so for a target it crosses only edges that the dropped window's chain crosses after e2. Each hand-off shortens the remaining
  edge sequence, so the induction ends.

*Realisability.* Unchanged: rule 4' collapses in a subset of the cases rule 4 did.

*Rule 4'' (#3249): no window where q covers the fan.* Where the collapse applies and also (a) q is a pseudo-source, (b) the origin lies beyond q
(csx <= 0 for q = the edge's end a, csx >= len for b), (c) h + 2 P_c <= DropSlack cEps, (d) MaxDistance is infinite, the child is not stored at all.
- The coverage proof above applies to the whole fan, the ray along the edge included (g(u) is that path): q's windows reach every point of it
  within h + 2 P_c of its distance, and q's distance is already recorded from w (w reaches q, checked as for the collapse).
- The collapsed window adds nothing q's own emission does not: its rays run from q along the edge, and q's emission records the far vertex at
  d(q) + len.
- So every emission, its windows and its edge steps, now carries DropSlack cEps = 1024 cEps in its xi (before: PinSlack = 64 cEps in the windows,
  1 cEps in the edge steps; the pins of (d) below still require PinSlack, which this includes). That is about 2e-12 of the extent. The edge steps
  get it too because they are part of q's cover of the fan. It applies with a finite MaxDistance as well, where nothing is dropped.
- The known gap #2244 reaches further: the stored collapsed window carried w.Xi along the edge itself, now only q's emission covers that ray. Where
  w's candidate at q is the covering one but is rejected after a lower value, cov[q] does not hold w.Xi. Distances do not get longer by this (q's
  value is the lower one); only the claimed bound is affected.
- The circle argument of rule 4' holds unchanged.
- With 64 cEps the drop rarely applied: the position error P_c of the dropped children was mostly between 64 and 1024 cEps.
- Why it matters: the collapsed window is at most 1e-9 of the extent wide, its descendants are as narrow, carry distinct origins on one line
  and neither merge nor prune each other. On the #3218 mesh split 4x, 433,000 of 1,318,000 windows were such descendants and one new window
  scanned 422 stored ones on average (28 after).

*Rule 4 asks where the origin projects (#3492).* The plain collapse (h <= tolS) needs an origin that projects outside the edge, and what q0's slack does not hold is carried by q0: A.15.

*Rule 4, silent end vertex (#3357).* The plain collapse (h <= tolS = P_c + 4 cEps) drops the fan behind the edge's end q0 as well, but asks
nothing of q0. A flat or convex q0 emits nothing, so a straight path through the fan is lost: with q0 flat and both edges beside the shortest path
collapsed, an `Ok` run was up to the whole extent too long, with a small bound.
- How wide the fan is: the true origin lies R behind q0 and at most h + P_c <= 2 tolS off the edge's line, so the fan opens at q0 by about 2 tolS / R.
- So a vertex c of the face beyond is in it only if its angle at q0 is that small: |c_y| R <= 4 tolS |q0 c| (`FanHoldsVertex`; the factor 2 on top is
  for the placement of c). Then q0 emits from now on. An emission is a set of paths on the surface, so R holds; q0's windows cover the fan as in the
  proof of rule 4'.
- It takes a product, not a short edge alone: rows 1.9e-5 apart with columns 1e-11 apart failed too. A limit on R alone (1e7 cEps) left 42 of 215 wrong runs.
- A fan that passes the first face without a vertex can hold one farther on. The angle test alone left 6 wrong `Ok` runs of 720,000 (up to 0.3 of the
  extent, found in review), all on meshes whose smallest triangle height was below 1e-9 of the extent. On such a mesh (`NarrowHeight`) q0 therefore emits
  after every plain collapse. The limit is measured, not derived: a wrong result needs a collapse on both sides of the shortest path. Above the limit no
  wrong run is known, but a fan's later faces are not proven empty there.
- Neither rule is enough alone: without the angle test, runs with a smallest height of 1.1e-9 to 1.3e-8 of the extent were wrong again.
- Emitting after every collapse on all meshes costs 22 % (from a corner) to 118 % more windows on regular grids. The windows of a mesh without narrow triangles or such angles do not change.
- A promotion during a run can pass on a value below the queue's current key, which the keep test of A.11 does not foresee, as it did not foresee
  the loss itself.

*Without rule 4' but with P alone*, the far-translated planes (UTM-like) needed 10 to 90 times the windows. Input rounding leaves origins about 1e-13 off grid lines, and only (e) below fixes their cost.

*Vertices of thin triangles emit (#3306).* The collapse by position (h <= P_c + 4 cEps) assumes that the origin's distance from the edge's ends is
large against h: then the dropped fan is narrow. Where the origin lies within a few cEps of a vertex q itself (a triangle with a height near cEps,
eg two vertices 1e-14 apart in a unit mesh), the fan behind q spans up to 180 degrees and nothing covers it unless q emits. A flat or convex q did
not, and the run ended `Ok` with distances such as 2.41 instead of 1 (measured on flat grids: every gap from 1e-15 to 1e-14 had wrong sources). So
all three vertices of a triangle with height <= DropHeight cEps (1024, about 2e-12 of the extent) over its longest edge are pseudo-sources from the
start. An emission is a set of paths on the surface, so R is unaffected; C gains the cover around q. Meshes without such a triangle run unchanged. The emissions remove the values that were too long; values that are too short, within their bound, remain (random flat grids with
non-integer coordinates, review of #3309). So a mesh with such a triangle whose largest bound exceeds ThinBoundLimit = 1e-4 of the extent is
refused (`DegenerateTriangles`): every wrong value measured had a bound above 1e-2, right answers on the real models with such triangles are below
1e-5. The bound is published as `MaxErrorBound`.
*Bound at `WindowLimit` (#3336, #3306).* The keep test says that no later window lowers a value, not that the value is accurate: past narrow triangles it
can carry a large `xi` or `cov` and be far too short (0.06 of the extent on bent sheets; the straight-line floor hides it only on flat ones). On every mesh a
value is therefore kept only if `max(xi, cov)` is at most 1e-4 of the extent, or if it equals the straight line's lower bound (within 64 and 16 `cEps`)
and `xi` alone is at most that: it is then not too long whatever `cov` says. A value raised to the line could be far too short where the way is not straight (0.511 instead of 0.612, #3540).
Before the test `xi` is lowered by the traced path and the edges as after a complete run (A.15); this holds at any time, since d <= dist + `xi` always does. `cov` is left alone, it holds only for
vertices that no later window lowers. A value below the line by more than its own bound (plus 64 `cEps`) proves that
bound false and is not kept either. Complete runs are not filtered (except on thin meshes, #3306). The extra emissions on thin meshes need windows, so some
runs that were `Ok` end `WindowLimit` at the same budget.

*(d) Vertex pins (rule 2, addition).* At a clip end pinned at a vertex p, rule 2 (c)'s angle term `4 cEps / R` is dropped when the wedge it covers is covered otherwise. The pinned ends are:
- an end snapped to the split vertex;
- the end at 0 or L of an emission window, whose origin is the third vertex of the face behind the edge, so its end rays are the face's edges.

*The wedge.* The children each round their origin, S_L and S_R, within P_c of S*. So their end rays through p differ from the true one by an angle psi <= asin(P_c / (R - P_c)) <= 2 P_c / R (R = |S* p| >= 2 P_c). A point x in the wedge behind p therefore lies within psi of the continuation of S* -> p, and dist(p, segment S* x) <= min(|S* p|, |p x|) sin psi <= 2 P_c. The path through p is longer than |S* x| by at most twice that, 4 P_c.

*Who covers the wedge.* Only p's pseudo-source: p is a saddle, a boundary vertex or a source (kind 1; `Compute` sets kind 1 for every source, convex or not). It covers the wedge within 4 P_c. Required: 4 P_c <= PinSlack cEps, the slack of its windows, and MaxDistance infinite (as in rule 4'). Every other vertex keeps the term.

A first version also dropped the term at a vertex convex by more than AngleBand, at a split with both children, on the argument that the two sides' true rays overlap behind p. The review of 2026-11-29 found that unproven: covering the dropped wedge at distance r needs the sibling's rays out to about theta r / (a + r) from p's ray, and a narrow sibling fan (bounded by a saddle or boundary shadow, collapsed by rule 4 or 4', or trimmed) need not supply them. It was removed. It changed nothing measured: every pinned count, the 300-seed sliver sweep (1,051,573 windows) and the UTM, pyramid and torus criteria were the same with and without it.

*The charge.* Every child with a pin end at a pseudo-source vertex gets xi += 4 P_c, whether it dropped the term or not, since it may be the side that covers the wedge of its sibling or neighbour.

*(d') The angle of a hop (#2902).* The angle term of a hop is per end, delta / (R - delta) with R the distance from the origin to the end's pivot and delta the origin's position error (dHop for a pivot on the parent edge, where w.E already holds the parent's share; Pc for a snapped end, see below) (asin(delta / R) <= delta / (R - delta) for R >= 2 delta); where R <= 2 delta there is no bound, E = 1, and TurnShift returns its cap. The earlier `dHop / Max(R, 8 cEps)` had no derivation: for R below delta it understated the turn (origin S = (0, -1e-15), end at t0 = 1e-15, child edge y = 1, dHop = 8.7e-14: E = 0.494 opened the crossing to [-2.196, ..], while a true origin 5e-15 away crosses at x = -4).

An end snapped to the split vertex c is the ray S -> c: its pivot is c, so R = |S c| and delta = Pc, plus dHop where c is the child edge's B (placed to 20 Eps (|A|_1 + |B|_1), A.10 (6)). Before, R was the distance to the pivot on the parent edge, which is about 1e-15 where S lies on the parent's line (a flat sliver), and the term was 0.5 for a ray that was well determined (|S c| >= 0.2). On the real model 129288 this was the seed of the WindowLimit blow-up: E = 0.5, openings of 1e-2 of the extent, xi above xiCap, no merging.

The sound term costs windows: on 2942 Thingi10K models (up to 60000 triangles) the counts of the `Ok` runs changed by a median x1.0009 (99th percentile x1.057, largest x1.89), distances stayed bit-identical on 103 of 107 sampled models (largest difference 2.5e-10, relative 3.5e-11), and model 70043 needs 338901 windows instead of 315657: it misses the default budget (256 per vertex = 334849) by 1.2 % and ends in `WindowLimit`; with `MaxWindows` at twice the default it ends `Ok`. Owner decision 2026-12-16: accepted, the default stays.

An uncertain end next to a snapped end (ds = 0) runs to the side the clip parameter order gives: end 0 to -Max, end 1 to +Max (`ForcedCrossing`, #2916; the sign of N * ds gave -Max for end 1 too and dropped a right child).

*(e) The cost of an opening (rule 2, xi charge).* Rule 2 opened an end by e = errU and charged xi += 2 errU (the Lipschitz argument above). That is still sound, but a ray nearly parallel to the child edge has errU of order E R^2 / h while its real cost is small. The charge is now computed:
- Take a point x of the child's interval beyond the crossing X of an end ray, the ray from S through the parent's clip end Xp.
- The path origin -> Xp -> x is real: Xp is in the parent's interval, so d(Xp) <= f_parent(Xp) + xi_parent by realisability, and Xp and x lie on one face.
- So d(x) - f_child(x) <= xi_parent + E(x) + |S_parent - S_child|, with E(x) = |S Xp| + |Xp x| - |S x|.

*Snapped ends (#3424).* The pivot of an end snapped to c is xc. Where xc lies outside the parent's interval, no real path turns there: 2 |B - xc| more, B the interval's nearer end; and the cut at 2 errU does not hold as it stands (`BeyondLastRay`, A.14).

*Monotonicity.* The derivative of E along the edge is cos(angle at x towards Xp) - cos(angle towards S). It vanishes only where x, S and Xp are collinear, the same argument as `Dominated`: at the crossing c_k of that end ray, where E = 0. So E_k is decreasing below c_k and increasing above it.

*The rule.* The points that need a charge lie outside both true crossings: [u0, min(c0, c1)] and [max(c0, c1), u1]. Between the crossings are the window's true rays.

Both clip ends are pivots of real paths. A snapped end counts too: its pivot is the point xc of the parent edge on the ray through the split vertex c. At a flat c the clips are closed, and xc may lie up to Es beyond the parent's interval, where realisability is not known. The real path then turns at the interval's end, which costs at most 2 x the gap more, so that pivot's E is raised by it. So for x on the low range:
- d(x) - f_child(x) <= xi_parent + E_k(x) + delta_hop + cEps + max(Sy, 0) for either k (5 cEps before delta_hop);
- for an end whose D is certain, E_k is decreasing there (the range lies below c_k), so E_k(x) <= E_k(u0);
- for an end whose D is uncertain (rule 3) the ray may not cross the line at all, so E_k may be monotone in either direction; then only max(E_k(u0), E_k(u1)) bounds it.

The high range is symmetric. The child's xi grows by

  min(2 errU, max(min_k lo_k, min_k hi_k)) + delta_hop + cEps + max(Sy, 0) + the pin charge 4 P_c of (d)

where lo_k = E_k(u0) and hi_k = E_k(u1) for a certain end, and both equal max(E_k(u0), E_k(u1)) for an uncertain one. Each E is evaluated with its rounding margin. Rule 2's Lipschitz bound 2 errU stays an upper limit.

*Earlier versions, and why they were wrong.*
- Charging E at u0 only against the lower end's pivot, and 0 for a snapped end, is wrong when the other end's symmetric opening reaches past a snapped end.
- Taking min_k E_k(u0) for an uncertain end as well is wrong when its E is increasing.
- The rule above avoids both. Charging max(E_k(u0), E_k(u1)) for every end is also sound, but costs the sliver gain: the pyramid fan at 32 x 32 went back to more than 20 s.

*Rounding margins of E (8 Eps (a + b + c) + 8 delta_hop).*
- Each of the lengths a = |S Xp|, b = |Xp x|, c = |S x| is a `Hyp` of two rounded differences. Its relative error is at most 4 Eps (1 per difference, at most 2 for the root of the sum of squares), so the computed a + b - c is within 4 Eps (a + b + c) of the exact value. The margin doubles that.
- The frame change. x is a point of the child's edge, exact in the child's frame. S and Xp are carried over from the parent's frame by one and the same map: the child's direction u~ = (B - A) / len from A. So the frame's error is one common motion of S and Xp, not two independent ones (bound review of 2026-11-29):
  - u~ is normalised by its own computed length, so |u~| = 1 within about 2 Eps: a scale error of 2 Eps, inside 8 Eps (a + b + c).
  - Its angle is off by at most eta = 4 Eps (|A| + |B|) / len (norms L1, as in (P)). Turning S and Xp together by that angle about A leaves a = |S Xp| unchanged; for b and c it is the same as turning x the other way about A, which moves x by at most eta |x - A| <= eta len = 4 Eps (|A| + |B|) <= delta_hop / 2. E is 2-Lipschitz in x, so this moves E by at most delta_hop.
  - The differences and products round S's coordinates by at most 4 Eps (|S| + |A| + |B|) <= delta_hop / 2, and Xp's by at most 4 Eps (|Xp| + |A| + |B|) <= cEps <= delta_hop / 4 (Xp lies on the parent edge, |Xp| <= L).
  - a moves by both roundings, b by Xp's and the motion of x, c by S's and the motion of x: E by at most 2 (delta_hop / 2) + 2 (delta_hop / 4) + delta_hop = 2.5 delta_hop. Nothing here depends on where Xp lies, so the closed clips at a flat c (t0 = B0 > xc, or B1 < xc, by up to Es) are covered too.
  - The margin is 8 delta_hop. 4 delta_hop was sound as well by this argument, and the mutant 8 -> 4 survives the bound tests accordingly; the first written argument of this amendment (two independent errors e_S + e_Xp, with |Xp - A| <= 2 |r| + len) gave 7 delta_hop and is withdrawn: its premise fails at those closed clips. 16 cEps before delta_hop was too small for short child edges.

*Small openings.* The charge is computed only when 2 errU > 1e-10 of the extent. Below that the old charge 2 errU stays: it is an upper bound of the new one, so the shortcut is sound, and it keeps the cost of the charge off the many windows with tiny openings (plane and ridge grids: +22 % time without it, -3 % / +4 % with it).

*Accuracy.* With xi small, merges (rule "Merging", |c_w - c_b| <= delta = 1e-12 extent) happen again where the bloated xi used to exceed `xiCap`.
- A merged window reports its own f, so `Distance` can move by up to 2 delta, still charged in xi.
- Measured: up to 1.8e-13 of the extent below the straight distance, on planes translated to 1.5e4 times their size (master 2e-15 there; without merging 7e-16).
- The class remarks state this.

*Measured (#1792 PR).*
- The far-translated planes go from > 2000 back to 15 windows per vertex, below master's 22.
- Xi stays about 1e-10 instead of 64.
- The sliver sweep has 0 wrong results instead of 27 of 300.

*Limits.* A thin strip with an aspect ratio beyond about 1e5 now ends in `WindowLimit` instead of `PartiallyReached`: its near-parallel windows survive and neither merge nor prune. Master reached `PartiallyReached` there through the unsound collapse (owner's coordinator decision 2026-11-29; follow-up #1825). A source inside a ring of flat vertices 1e-7 from it keeps the angle term at the pins, so it still grows quickly (#1825).

*Each end opens by its own error (#1850).* The child's ends opened by the larger of the two end errors, E R_k^2 / h for k = 0, 1. The model of the implementation notes (1) gives each end its own R_k, and the code now does. On a MarchingCubes torus through grid nodes the larger one had opened the short end of a child, next to the sliver, by 0.113 (unit scale): the vertex two 1e-7 edges from the source then got the window's straight unfolding, 1.992e-7. That is below the straight distance 2e-7 and 18.7 % below the true distance sqrt(6) 1e-7 (the certified oracle on the source's 2-ring), inside the window's xi of 1.34e-6. Master got this vertex right with enough budget; with each end's own error it is exact, and the torus needs 29.6 windows per vertex instead of 41.7 (25.3 after the fixes of the review of 2026-11-29). The charge (e) keeps errU = the larger as its Lipschitz bound, which only grows it. R_k is the origin's distance from the crossing u_k, which is measured from the child's P end while the origin is in the child's canonical frame (A at 0): the crossing is mirrored to len - u_k when P is B. The first version of the per-end opening did not mirror it, so an end could get the other end's R and open too little (found while writing the bound tests of the review of 2026-11-29; master took the larger of the two R for both ends, where the mix could not shrink the opening below the larger). `EndOpenings`, `EndCrossing`, `OpeningCharge` and `HopError` are the internal functions of these bounds; `PolyhedralGeodesicBoundTests` checks them against a 2^-400 fixed-point reference: the true crossing for the worst displacement of the origin by the hop error lies within each end's opening, and on both ranges outside the true crossings one pivot's excess is at most the charge (ordinary, uncertain and snapped-with-gap ends, and origins up to 1e6 away).

*The end opening is the exact shift of a turned ray (#1936).* The opening E R^2 / h (rule 2, `EndOpenings`) and the end error E R^2 / h of `EP` were first-order expansions. A ray from the origin, h from the line and crossing it d from the foot (d = h tan(phi)), crosses at h tan(phi +- eps) after a turn by eps. On the side away from the foot the shift is h tau (1 + t^2) / (1 - |t| tau), t = d / h, tau = tan(E) <= E (1 + E^2) for E <= 1: that is tau R^2 / h / (1 - |d| tau / h). The first-order form lacks the denominator: for E = 1e-7 (inherited next to slivers) and a grazing ray, |d| / h = 1e5, it fell 1 % short, an absolute deficit of about eU^2 / R. When |d| tau >= h the ray can turn parallel to the line and the end is unbounded: the opening covers the whole edge. `TurnShift` computes it for both. The opening also uses the computed crossing unclamped (and is capped at len plus the crossing's distance from the edge, where it covers the whole edge); with the exact shift the clamp was in fact harmless (a turned ray reaches the edge only for an overshoot delta <= k R0 / (1 + k), k = tau R0 / h, and the away-side shift at the clamped R is exactly that), it hurt together with the first-order form. The rounding of the denominator m = 1 - |d| tau / h (up to about 6 Eps absolute: tau's three roundings, the product and the quotient) is covered by dividing by m - 8 Eps, and the other roundings of the result (about 8 Eps relative) by the factor 1 + 16 Eps; for m <= 64 Eps the end is taken as unbounded (bound review of #1943: with 1 + 4 Eps / m, a case at m = 65 Eps fell 2.5 % short, now `TurnShift_NextToTheParallelThreshold_BoundsTheExactShift`). Where the cap applies, the opening keeps its margin 4 cEps, so that us - cap lands beyond the edge's end and not a few ulps inside it.

*Recording a vertex beyond the interval (#1936, bound review of #1943).* `RecordEnds` gives a window's end vertex its distance when the interval reaches within the end error EP of it, and `Propagate` the third vertex c when xc is within EP of the interval. Next to parallel EP is now the whole edge, so a window whose interval ends far from the vertex records f(v), whose ray may not exist. Realisability (f >= d - xi) did not cover that: the record carried only the window's xi. It now carries the excess of the real path through the interval's nearer end P: d(v) <= d(P) + |P v| <= f(P) + xi + |P v| (realisability at P, which lies in the interval), so d(v) - f(v) <= xi + |S P| + |P v| - |S v| (`PivotExcess`, with the rounding margin 8 Eps (a + b + c) of EndE; no position term, the chain runs through the stored origin, as the opening charge's). A vertex inside the interval gets no excess. The fourth such site is the collapse of `MakeChild` (rule 4 / 4'): its window at the end vertex q starts from sigma + |S q| for a q up to EP beyond the clip, so its xi carries the same excess, through the nearer end of the clip's part within the window's interval (a snapped clip end at a flat c may lie up to Es outside it). The pivot's length uses the stored Sy, which realisability at the pivot uses; the record's own length the Sy its site used (`Propagate` and the collapse clamp it to min(Sy, 0)). On the geodesic tests, the bound review of #1943 instrumented 39,176 such records, which lowered a vertex 17 times (by up to 0.25 of the extent against xi of 1e-12 to 1e-8), but a later, better window always replaced them (every final distance within the certified oracle); with the excess their xi is the bound. `EndError` (EP's formula) and `PivotExcess` are tested against the fixed-point reference, and `EveryRecordDuringARun_IsRealisableWithinItsXi` stops runs at 40 window budgets on two ColumnGap terrains and checks every tentative record against the oracle (on a convex flat domain no record can undercut the geodesic, so flat strips carry no check). The site details are tested directly (`BeyondExcess`, `CollapseExcess`: the range against the interval, not the clip). The test cannot see the call sites themselves: on every input searched (ColumnGap terrains, 28 MarchingCubes sliver clusters, and the reviewer's flat L-shape with sliver rows at the reflex corner, at every budget) the uncharged record also stayed above the lower bound, since the straight unfolding from a window's origin did not undercut the geodesic there; the charge is what makes the bound hold where it would. An uncertain end (rule 3: `MakeChild` sets its crossing to +-double.MaxValue, on the side its ray may run to) gets no opening, so the child extends to the edge's end on that side only, as before; and since those points are within no errU of a real crossing, the Lipschitz cap 2 errU of the charge (e) does not hold for them: errU is infinite for such a child, and for a child whose two ends are uncertain (the whole edge), so the charge is the pivots' bound alone. Before, the cap used the uncertain end's finite opening, which did not bound those points (independent review of #1936). Cost: no pinned count changed; the 300-seed sliver sweep needs 1.4 % more windows (still 0 wrong); 18 of the 180 thin-strip runs end in `WindowLimit` instead of `Ok` (122 Ok, all exact; 242,392 windows against 211,085), their grazing rays now get the wider openings they need; the 201 x 201 benchmark rows are +1 % to +4 % (the same window counts: the cost of the division in `EP`). With the recording charge and the margins of #1943's review: the sweep 1,065,671 windows, the strips 244,008 (122 Ok), no pinned count changed. `PolyhedralGeodesicBoundTests.EndOpenings_ContainTheCrossingOfTheTurnedRay_ForAnInheritedAngleAndGrazingRays` checks it against the fixed-point reference and fails on the first-order form.

*Below the true distance, within xi (#1850, open).* A window whose two end crossings both lie at one vertex (both clamped to the end of the edge) still opens by its error there, and its descendants hand on an origin that is not realised. On the torus's 2-ring that leaves a boundary vertex 1.9e-8 short (1.3e-7 relative), within the xi of 1.68e-6 of the window that sets it, as on master. Realisability holds, but `Distance` reports f, not a bound.

The per-hop position model of rule 2 (c), 4 cEps, had a hole of its own (also in #1850): short child edges. It is corrected in (P) above (delta_hop), but that does not change this vertex: there delta_hop is about 2e-15. (P)'s constants were themselves not derived; A.10 (#1965) derives them.

The by-hand mutants: no snapping (kills: aligned ridge, L-shape), e = 0 (the same), D handled by the whole edge (kills: the sliver
family and the cone), delta = 0 (a window budget on the plane), no position check or a large delta (the mesh with one origin
unfolded at two places), the minimum of the pruning at the piece ends instead of the nearest point (a two-source plane), xi_b + xi_w
dropped from the pruning margin, the vertex test without xi_u, the along-the-edge window with whole-edge children (the collinear
chain ending at a convex bend).

**Fragmentation (measured, 2026-11-19; the oracle, A7', centre source).** Pairs of windows of one origin whose outer intervals touch
on one edge side, and why they stayed two windows (a probe in `Add`, not committed):

| mesh | pairs | partner already propagated | different position or sigma | both with an inner interval (the #1058 rule) | merged |
|---|---|---|---|---|---|
| plane 41 x 41 | 13785 | 999 (7 %) | 0 | 11792 (86 %) | 994 |
| plane 101 x 101 | 236161 | 7978 (3 %) | 0 | 222112 (94 %) | 6071 |
| ridge, 75 degrees, 41 x 41 | 27445 | 1784 (7 %) | 0 | 25346 (92 %) | 315 |
| ridge, slope 4, 101 x 101 | 452321 | 12058 (3 %) | 0 | 437740 (97 %) | 2523 |

The oracle's fragmentation is the inner-interval rule of 6c, not propagated partners and not positions (its position test is the
oracle's disk test, not the class's delta: the class's criterion is measured again with the code, below). The class has no inner
intervals, so the rule does not exist there. The gate-2 probe with merging measured 1.0 windows per **edge** on the plane
(6a: 8.6 to 1.0) but 10.0-14.4 per edge on the ridges (6a table; an edge has two sides, the oracle numbers above are per side).
So the merge of this note is not a proof that the ridge fragmentation disappears: the lever "merge with an already propagated
window" (3-7 % of the pairs) is **not needed for the targets** if the benchmark meets the time and memory targets of 6e; if it does
not, the lever is reopened with this table as its reference, the trigger being the time and memory targets, not a number of windows.

**Two bounds instead of one (#3492).** Since A.15 a window carries R's bound (`Xi`) and C's bound (`Cover`) separately. Where this section says xi, R's uses mean `Xi`, C's uses mean `Cover`; the rules below that need the sum of two xi use the one's `Cover` and the other's `Xi`.

(Since #3346 windows of one origin that this merge leaves apart, because of the cap or because of delta, are joined by a second rule: A.16.)

**Merging.** A new window w and a pending window b on one edge side with the same origin, intervals overlapping or touching,
|c_w - c_b| <= delta and |sigma_w - sigma_b| <= delta, merge: b's interval grows to the union, b keeps its own position and sigma (no
averaging, so on one side b never moves: no chain on a side). The merge is **charged** with the computed differences:
xi_b = max(xi_b, xi_w + |c_w - c_b| + |sigma_w - sigma_b|), and the end error e_b = max(e_b, e_w) + the shift of an end that a
position change of |c_w - c_b| causes (the similar-triangles factor of the ray between the two edges, evaluated at the ends of the
clip; its form is fixed with the code and tested). Pointwise |f_b(x) - f_w(x)| <= |c_w - c_b| + |sigma_w - sigma_b| <= 2 delta by the
triangle inequality. A merge is refused when the merged xi would exceed the tested tolerance (about 1e-9 d: a cap tied to the contract,
not a fixed 1e-10 extent, which a path of about 50 crossings would reach and so bring back the fragmentation of 6a); with no
cap the model's bound would be the only guard. After the union b's key is decreased in the indexed heap (one entry per pending
window: there are no stale entries), and the merge scan repeats while it merges, over the side's list in ascending window number
(a deterministic order for the cascades). **delta** is fixed by measurement in the code PR: the distribution of
|c_w - c_b| over the touching same-origin pairs at 317 x 317 on the plane, the ridge and the terrain (the oracle's disk radii reach 1.2e-12 d
by A.2, so duplicates of a far origin can be 1e-12 extent apart, and a delta of exactly 1e-12 extent may not catch them), and the
gap to the distinct images of one origin (unfolded around a vertex, a tube, a loop around a hole: at least an edge length apart). A
delta too large costs only accuracy (2 delta per merge, charged to xi); a delta too small costs windows.

**Error model (rationale of the tolerance form, not a bound).** A window on the chain carries xi = the sum of the rounding of
its frame changes (c eps extent each), of its merges (the computed differences, at most 2 delta each) and of its margin openings (2 e each); the accumulation of xi
(the max plus the step of Surazhsky, or the sum along the chain) agree to first order, and the code uses the form of the merge above. A path crosses K faces, so
|Distance - d| <= K (2 delta + c eps extent + 2 e) up to the last rounding. K is not bounded a priori, c is not derived; the class docs
quote the measured figures (6e), not this.

**Pruning.** For each overlap of a piece of w with the interval of b (the pieces: w's interval cut by b's), the piece is dropped if
(max over the piece of f_b) + xi_b + xi_w + 4 eps extent < (min over the piece of f_w): the maximum of f_b is at an end point and the
minimum of f_w at the point of the piece nearest to (sx, sy), because |x - c| + sigma is convex in x. If the test fails the piece is
bisected to depth 6 (as `Dominated` of A4) and the halves tested. With the margins xi_b + xi_w a drop happens only when
b's function, corrected by its error, is below w's, corrected by its error, over the whole piece: the chain through b covers what w
covered, to within the errors that C already charges. (A near-tie drop loses coverage only if the margins are smaller than the
errors; the A8 failure of A.5 was a tie slack subtracted from Lower, a different mechanism.) **The vertex test** of 6a (the
gate-2 baseline of 3.3 s had it) is part of the class: a piece of w is dropped if min f_w over it > U(u) + max |u - x| + xi_w + xi_u
+ 4 eps extent for u an end of the edge or the third vertex, with U(u) the current best `Distance` estimate of u; by R,
d(u) <= U(u) + xi_u, so a real path of that length exists up to the errors. No lemma-based rule (ICH, VTP) in v1.

*The end error of a merge (#3218, `MergedEndError`).* b keeps its origin S and takes the union of the intervals; w's ends were computed from an origin dp away. Seen from S, the ray to a point at distance R turns by at most asin(dp / R) <= dp / (R - dp), with R the distance from S to the nearest point of the whole edge (EP is also evaluated outside the union: at the edge's ends and at xc; floored at cEps; no bound once R <= 2 dp, `AngleTerm`). The end error is E R^2 / h, so w's E is carried to b's distance from the edge's line by max(1, h_b / h_w), both floored at cEps, and by (1 + turn)^2 >= (R_w / R_b)^2 (R_w <= R_b + dp; at turn = 1 the ends are capped by `TurnShift`). E_b = max(E_b, carried) + turn. The code before #3218 added dp / h_b instead: for an origin nearly on the edge's line (h = 3e-12 extent) a rounding difference dp of 4e-17 became 1.4e-5 rad, xi then exceeded `xiCap`, and windows of one origin neither merged nor pruned (12 000 on one edge side; `WindowLimit` after 174 s on 5576 triangles, 0.4 s after the fix).

**Implementation notes (2026-11-19, the code PR; where the code differs from the text above, the code is right).**
1. *The end error is an angle.* The recurrence e' = e x g of rule 2 grew exponentially on lattices (the end error reached 1e-7 extent on a
   25 x 25 plane: g > 1 at every hop, and a doubling cap did not help). The window carries an **angular** error E (radians) of its rays and
   the error of an end on its edge is E R^2 / h (R: the distance of the origin from the end point, h: its distance from the edge's line, floored
   at 16 eps extent). A hop adds the rounding, 16 eps + 4 cEps / R_p (R_p: the distance of the origin from the nearer clip end). Rays nearly along an
   edge are badly conditioned (h small) and get wide ends, which only widens clips. This is rule 2's content without its exponential.
2. *No recentring.* Every quantity the class uses is a difference of coordinates or a length derived from differences (accurate relative to
   itself), so the magnitude of the coordinates does not enter; the shifted copies of the similarity tests agree (rule 2 (c) is not needed).
3. *The clips are closed only at exactly flat vertices.* At every other vertex the plain clips (strict inequalities, no margin, the split end still
   mapped to the vertex exactly): the tiny windows at the vertex ends of the closed clips tripled the windows on lattices where every vertex is flat
   (4115 of 6580 windows on a 21 x 21 plane), and they are needed only for the ray through a flat vertex (A.6). `ExactMeshGeodesicDistance`
   got an internal `IsFlatVertex` for this (the exact flatness test, whatever the run's settings).
4. *The cap on xi at a merge is a safeguard, 1e-6 extent.* At 1e-9 extent the merging stopped after about 70 crossings on the plane (xi had grown
   to 2e-9 through the charges of the openings) and the windows per vertex grew from 7 to 20 and then without bound; the accuracy is what the tests
   enforce, the cap does not bound it. Next to needles xi exceeds the cap in one step; since #3346 copies above it are joined by the rule of A.16.
5. *delta = 1e-12 extent, measured.* On the plane, the ridges and the terrain, every touching pair of one origin was either within delta (merged) or
   at least 3.9e-5 extent apart (the largest distance below 1e-6 extent was 0 on the planes and the ridges, 3.9e-5 on the 41 x 41 terrain: the
   windows of one origin at a different image).
6. *The vertex test is in; ICH and VTP are not (see 11 for what was measured later).* The saddle 101 x 101 (0.3 (x^2 - y^2)) reaches the default of 64 windows per vertex and ends with
   `WindowLimit`: a mesh whose pseudo-sources are dense needs the stronger pruning of the lemma-based filters, which v1 leaves out (the oracle
   needs 120 windows per vertex there too). The target families (terrain, plane, the ridges) stay below 40 per vertex (the benchmark numbers in
   `benchmarks/GeodesicOracleBenchmark/README.md`).

7. *The dominance recursion stops early (the performance fix of the code PR).* `Dominated` recursed to depth 6 into every piece (127 calls
   per piece and per overlapping window, 824 million calls on a 201 x 201 plane). A piece [l, r] is now left when
   `FMax(a, l, r) <= FMin(b, l, r) + m`: a sub-piece that passes the test needs `FMin(a, sub) > FMax(b, sub) + m`, and `FMin(a, sub) <= FMax(a, l, r)`
   and `FMax(b, sub) >= FMin(b, l, r)` because `Hyp(x - sx, sy)` is monotone in |x - sx| in floating point (every step, the subtraction, the
   squares, the sum and the square root, is monotone), so no sub-piece can pass. The pieces are the same bit for bit (checked by the benchmark's digest over
   all five families at 101, 201 and 317 vertices a side, and by the pins of the window and merge counts). Plane 317 x 317: 24.5 s to 6.1 s; the
   terrain is unchanged at 3.3 s. A second finding of the profile: a debug log of the first version grew a string by concatenation (6 GB allocated
   at 317 x 317); it is gone.
8. *Hand mutants (outcome).* Each mutant of the list above is run against the PR tests. Killed: no snapping of both ends, e = 0, delta = 0
   (the window budget), no position check and a huge delta (the jittered plane), no sigma check, no xi cap, the minimum of the pruning at the
   piece ends, xi_w and xi_b dropped from the dominance margin (each alone and both), from the cut of b's end, the vertex test without xi_u or
   without xi_w, the along-the-edge window as the whole edge, all flat flags false, the sign of either margin flipped. Most of these change the
   window count, not the distances beyond about 1e-15 (the margins are a few cEps), so the kill is the **pinned window and merge counts** of
   `Pruning_WindowAndMergeCounts_ArePinned` (thin slivers, rotated and jittered grids put near ties on both sides of a margin). Two
   survive: (a) snapping of the clip's upper end only (`snap1`): it differs only on a strip of height 1e-8 with five rows (a mesh on which the class leaves
   vertices unreached, item 10), where no result is to be pinned; (b) the escape direction when D is uncertain always `+MaxValue`: the branch
   (a clip end ray parallel to the child edge within the rounding of D) was **not reached by any input of 129 test and benchmark meshes, 3000
   lattice meshes with random diagonals, shears and scalings, and 6000 random integer strips**, in which exact parallelism is common, so the
   mutant is invisible; the branch is the defensive fallback of rule 3 and stays.
9. *Accuracy (measured).* Against the oracle's enclosure the deviation is exactly 0 (the result lies inside [Lower, Upper]) on 12 families at 31 and 41
   vertices a side (and the four 10^4 comparisons of the nightly tier pass at the same tolerance); against closed forms and the straight line the
   largest deviation is 2.4e-15 relative. The tests enforce 5e-15 d + 5e-16 extent (twice the measurement, was 1e-9 and 1e-12, unmeasured), and the class docs quote
   exactly these.
10. *Thin slivers: status `PartiallyReached` (owner decision 2026-11-19).* A strip of height 1e-6 (and 1e-7 .. 1e-8) with five rows of 21 vertices leaves 2-7 of
    105 vertices unreached (aspect ratios of 10^5 to 10^7; heights 1e-9 to 1e-12 and three rows are fine). With `MaxDistance` infinite, `Compute` now walks the
    edges from the sources and, if a vertex of their components has no distance, returns the new status `PartiallyReached` (appended to the enum: an
    API addition) with the reached values kept and `UnreachedVertices` counting the rest; `Ok` guarantees a distance for every vertex of the sources'
    components. The test forces `Ok` as a mutant (it fails). The class docs state it.

11. *Exact trimming (issue #1186, 2026-11-19).* The dominance test of the pruning no longer bisects to depth 6; it computes the set where a
    window is certainly worse than another on the part of the edge they share. Claim: for two windows with origins sa = (ax, ay) and
    sb = (bx, by) (both with y <= 0, the edge on the x axis) the function g(x) = |x - sa| - |x - sb| has at most one critical point. Proof: g'(x) =
    cos(alpha_a) - cos(alpha_b), the cosines of the angles between the edge and the rays from the origins to x; they are equal only if the two rays are
    parallel, that is if x, sa and sb are collinear, and the line through sa and sb meets the line of the edge once (if ay = by it is parallel to
    the edge and there is no critical point: g is monotone). There g takes the extreme value +-|sa - sb| (the triangle inequality, both origins on one
    side of the edge). The set {x: sigma_a + |x - sa| > sigma_b + |x - sb| + m} (m = xi_a + xi_b + the margin of the pruning, as before) is therefore, on each of the
    two monotone pieces [l, xs] and [xs, r], a prefix or a suffix of the piece; its end is found by bisection from the end at which the test
    was **verified** in floating point (48 steps), so the reported set lies inside the true set up to the rounding of the two evaluations, which the
    margin of 4 cEps covers (the same reliance as the old test, which compared the same two evaluations). The old depth-6 recursion found only whole
    dyadic pieces of 1/64 of the overlap: at every crossing of two windows both stayed alive over up to 1/64 of the edge, and at hundreds of crossings per
    edge on the saddle that is most of the windows. The new set contains the old one, so coverage C and realisability R of this note hold unchanged: a
    dropped piece is one on which another window is certainly better, by the margin that C already charges. (If the window that justified a cut is then merged into a
    third window of its origin, C holds through the merge's charge: the merged window has xi at least xi_w + |c_w - c| + |sigma_w - sigma|, as for every merge; the order of the scan
    is the one of the old end cut.) "The new set contains the old one" holds up to the rounding of the two evaluations (the old test compared FMin and FMax bounds). The same function trims the end of an existing
    window b where the new window w is certainly better (the old test cut only an end if the whole overlap qualified); a piece that lies **inside** b is left:
    splitting b into two windows was measured to create more windows than it saves (with the split: plane corner +1 % to +2 %, ridge +2 %, the cone with k = 1e-6 +2 %,
    against the run before the change; without it no family has more windows than before, and terrain and saddle have 1 % to 3 % fewer), so b keeps the hull of what remains.
    The early exit `FMax(a) <= FMin(b) + m` of note 7 stays (it makes the common case cost two
    evaluations).
    *Measured, same machine and runs as the benchmark README.* Distances: 39 runs (plane, terrain, saddle 21 to 141, dome, a rotated saddle, ridge, three sources each)
    against the run before the change: the largest difference is 8.9e-16 absolute and 4.3e-16 relative (the tolerance of the class is 5e-15); 37 of the 39 runs are
    bit for bit equal. Windows: saddle 101 x 101 centre 1.216M to 0.855M, 141 x 141 3.72M to 2.39M; terrain 101 -9 %; plane 101 and 317 unchanged (same digest). Seconds:
    `benchmarks/GeodesicOracleBenchmark/README.md`.
    *Why this is not enough for the 317 x 317 saddle.* At the end of a run on the saddle, 99 % to 100 % of the windows alive on an edge side are *essential*:
    each is the minimum of all live windows of its side, to 1e-12 extent, at some point of its own interval (31, 48 and 82 per vertex at 41, 61 and 101 vertices a side, growing
    linearly with the width). The geodesics follow the lattice lines through chains of saddle vertices, every vertex of a chain adds a piece of the distance function of about
    1e-4 of the edge's length, and any exact window method has to create these windows: a filter that only drops dominated windows (ICH, VTP) cannot reduce the final count,
    and the budget of 64 per vertex is passed at about 78 x 78 (it was passed at about 62 x 62). The 317 x 317 saddle needs about 250 to 275 windows per vertex (27M windows, 1.8 GB)
    and still ends in `WindowLimit`, now after 14 s instead of 41 s; that is by design, the budget is the owner's, and a saddle mesh beyond about 78 x 78 needs an explicit `MaxWindows`.

*Open points for the reviewer.* (1) Snapping (rule 1) is exact for rays through p; e matters only at the interior ends O0, O1 (with
`Mu` clamped to the edge ends); is rule 2's e (second-order D test, the rounding term of `Mu`, recentring) enough for rays near, but not
through, a flat vertex, which A.6 does not need but the tolerance does? (2) R for the exceptions of rule 4: the along-the-edge window and
the emission are realised; is the case "origin on the line of the edge, beyond the end" covered by sy >= -xi and the realisability of
the path to the end vertex? (3) The cap on xi at a merge, set against the tested tolerance, and the dependence of delta on the
measured distribution.

**Amendment of 2026-12-06 (#2228): the overshoot bound of the accepted values.** C hands the cover on at a pseudo-source q through q's emission,
whose windows start at Sigma = dist[q]. On gamma, f at the next crossing is dist[q] + |q x| (plus the placement charge pe), so C needs the emission's xi
to bound dist[q] - d(q). Before #2228 it carried xiV[q], the xi of the value accepted last: R's bound of the undercut d(q) - dist[q], not of the
overshoot.
- *The bound.* If the covering candidate k (d_k <= d(q) + xi_k) was accepted and later values only lowered dist[q], then dist[q] - d(q) <= xi_k -
  (d_k - dist[q]). `SetDist` keeps cov[q] with the accept rule cov = max(xi, cov - (distOld - d)), and cov = xi for the first value: each accepted value
  either is the covering one (cov >= its xi) or lowers dist by distOld - d, which the covering bound loses. cov >= xiV holds throughout.
- *Rounding (GX cross-review of #2228).* The update is computed with directed rounding: drop = Down(fl(distOld - d)), the next double below the
  rounded difference, which lies at or below the exact difference since round-to-nearest errs by at most half the gap on its side; then
  t = Up(fl(c - drop)) >= c - drop >= the exact c - (distOld - d). A bound rounded with a relative factor or a cEps term is not enough when the
  values are more than 2x apart: GX's counter-examples (c = 3, distOld = 4, d = 1 + 2^-52; c = 999 and 999 - 2^-45, distOld = 1000, d = 1 + 2^-44)
  are unit tests of `CoverAfterAccept`. The first value (distOld = +inf) gives cov = xi.
- *Since #3492* R's and C's bound stay apart (A.15): the windows carry xiV in `Xi` and cov in `Cover`, `SetDist` updates cov with the candidate's `Cover`, and cov may be below xiV. Before:
- *Emit.* The emission carries xe = max(xiV[q], cov[q]): its windows have Xi = xe + pe + DropSlack cEps, and its edge steps xi = xe + DropSlack cEps (A.7 rule 4''). R needs
  xiV (the undercut), C needs cov (the overshoot), and one Xi serves both.
- *Cost.* Every pinned window and merge count is unchanged except two: the far-translated planes 65 and 1038 at a finite MaxDistance (1e9, rule 4'
  off) gain 3 and 1 windows (6248 -> 6251, 8976 -> 8977). There the accept rule carries the larger bound at a few emissions where master's xiV was
  not below the true overshoot (measured against the straight distance), so the extra windows are the price of the conservative bound, not a fixed
  violation. The distances stay the same bit for bit. An overwrite case (a lower, non-covering value after the covering one) is rare.
- *Not covered (#2244).* The covering candidate is rejected because a lower, non-covering value came first. Its xi - (d - dist) would bound the
  overshoot too, but tracking it (the "reject rule", with re-emission when the bound rises after q emitted) costs about 45 % more windows on the
  sliver families, and `WindowLimit` on one of them: near-tied rejected candidates with a large xi raise the bound though they do not cover. #2244
  holds the measurements and the idea of a tighter cover test.

**Straight-line floor (#3320).** No path is shorter than the straight line from a point to the nearest source, so a reported value more than 64 cEps
below that line (a window value next to slivers, within its xi) is raised to it: vertices in complete runs and at `WindowLimit`, and face points of
`TracePath`. Where the line is beyond `MaxDistance` no value is reported. Up to 64 sources (the chord rule's limit). Smaller shortfalls stay.

## A.8 Exact paths: `TracePath` (2026-11-19, issue #1; for review)

**Claim.** From the run of A.7 the shortest path from the nearest source to a vertex, or to a point in a triangle, is a polyline on the surface whose
length equals the distance of the run up to the rounding of the unfolding. It is found by backtracing (Mitchell, Mount and Papadimitriou 1987; Surazhsky et al. 2005),
without a parent link between windows.

**Record.** `SetDist` keeps, with every improvement of a vertex's distance (32 bytes per vertex): the kind (1 a source; 2 an edge from the pseudo-source u, the
distance being dist[u] + the edge length; 3 a window), and for a window the edge, the edge side entered (-1 for a terminal window of a boundary edge), the origin
and the unfolded origin image S = (Sx, Sy) in the frame of the edge (a at 0, b on +x, the entered triangle on y >= 0, so Sy <= 0). The record is the one of the
window that gave the final value (an exact tie keeps the lower root, as the distance does). The cost: two stores per improvement; Compute on the 317 x 317 plane and terrain is
within noise of the version without it (plane 6.37 to 6.51 s before, 6.42 to 6.61 s after; terrain 2.82 to 2.95 s before, 2.79 to 3.04 s after).

**Backtracing a vertex v with a window record.** The point Q of v in the frame is a corner of the edge (when v is an end of the window's edge) or the third corner of the
entered triangle (Propagate). The path is the straight segment from Q to S. A *leg* walks it back across the triangles: (1) if Q is not on the edge, the segment crosses the
edge at x = qx + (sx - qx) qy / (qy - sy): a point of the path (or the end vertex, below); (2) in the previous triangle pf (the other side of the edge, the side of S) with
corners A = (0, 0), B = (L, 0), C = (cx, -cy) (the placement of the third vertex): if S is within 1e-9 extent of a corner, the leg ends at that vertex; if C lies within that distance of the segment Q-S
(the path runs along an edge of pf or through a flat vertex) it ends at C; otherwise the segment leaves pf through (a, c) when cross(C - Q, S - Q) < 0, else through (b, c);
(3) Q and S are mapped by the rigid map that puts the exit edge on the x axis in the canonical orientation of that edge with pf on y >= 0, and the leg continues in the
triangle on the other side. A crossing within 1e-9 extent of an end vertex ends the leg at that vertex too. **A leg ends at a vertex u, and the walk continues with u's own
record** (a pseudo-source, a source, or a vertex the path passes through): a subpath of a shortest path is a shortest path, so this is valid wherever the segment passes a vertex, and
it is what makes the walk independent of how the segment meets a vertex (exactly through it, or along an edge). A record of kind 2 adds the edge u-v. The walk ends at a source.
A step budget (2 x triangles + 16 over the whole trace) guards against a failed unfolding (status `TraceFailed`; the points are then not a path).

*Why the segments are real.* The window's realisability R (A.7) says f_w(x) >= d(x) - xi_w, and the ray from S to the vertex runs in the unfolding of the triangle strip the window
came through; the trace unfolds the same strip back from its end. The segment between two consecutive crossings lies in one triangle by construction (both ends are on its edges,
a convex set): the test checks it for every vertex of every tested mesh. A path through a convex vertex (angle sum < 2 pi) cannot occur, because no window continues through one
(A.6): the tests check the angle sum at every interior vertex of every traced path.

**Point in a triangle t** (barycentric b): p = sum b_i P_i. Candidates: each corner with a distance, dist + |p - corner| (the straight segment is inside t); and every live window w on the three edge
sides that enter t whose ray from p to S crosses the edge inside [B0 - 64 cEps, B1 + 64 cEps], value sigma + |p - S|. The smallest wins (the first in list order at a tie, deterministic);
by the coverage argument of A.7 every shortest path to p enters t through one of these sides or comes from a corner. A corner point (one coordinate 1) is the vertex query.
The distance of a point is therefore `min` of enclosure-free values: it carries the tolerance of the run, like `Distance`.

**Tolerance, measured.** |Length - Distance| / Distance, with Length the sum of the 3D lengths of the segments of the points: at most 1.7e-15 on 17 families of 15 to 31 vertices a side (plane, rotated and
jittered plane, pyramid, dome, ridge, saddle, terrain, cube, sphere, tube, L-shape, sliver, two sources; every vertex and about 1/3 of the triangles with random points), and
at the 101, 201 and 317 vertices a side of the benchmark (terrain, plane, saddle; about 2000 vertices each) 1.1e-15 to 2.5e-15 on terrain and saddle, 3.9e-15, 5.9e-15 and 6.0e-15 on the plane (paths of 143 to 469
points: the error grows with the number of crossings, about 1e-17 per crossing). The class docs state 1e-14 relative as a measurement, not a bound (windows merge within 1e-12 extent, A.7; the leg keeps the stored image); the tests at 15 to 31 vertices enforce the tolerance of the distances (5e-15 relative + 5e-16 extent), one test at 101 enforces 1e-14.
**Narrow triangles (2026-12-22).** A triangle of width w turns the unfolded source image by about eps / w (5e-9 of the extent at w = 1e-7), far
above the corner tolerance, so the leg walked past its source and continued elsewhere: `Ok` with a path up to 3.2 too long (random grids with
narrow rows and columns: 23 of 12,110 paths). Now (a) the leg ends at its own origin vertex within 1e-7 of the extent when that vertex is the
third corner, and (b) a finished path whose length differs from the distance by more than 1e-6 of the extent is `TraceFailed`. Same sweep: none
wrong, `TraceFailed` 262 -> 72.

**Needles and missed vertices (2026-12-26, #3930).** Found by an independent judge in 113 bits (4.1 million paths). Two rules were added:

- *The crossing at height 0.* In step (1) the height of Q above the edge can be rounded to exactly 0 though the last point is not on that edge: a needle, or a target within rounding of the edge. The crossing was
  left out, and the next segment was given to a triangle that its start is not in. Now it is left out only where the last point is on the edge. So every segment lies in the triangle that `Faces` names. The traced path
  that bounds the error (A.15) is then on the surface in these cases too, so a few runs next to needles state a smaller error or are answered instead of refused.
- *Missed vertices.* The turned image makes the walk pass beside a vertex of the shortest path and go round it. After the walk, where the length is above the distance by more than 1e-12 of the extent, consecutive points
  on edges of one vertex are replaced by that vertex where this is shorter. Two edges of one triangle that meet in the vertex bound the same triangle as before, so the path stays on the surface, and it only gets shorter.
  A path that was more than 1e-6 too long is returned only if it is within 1e-9 afterwards, else it stays `TraceFailed`.

On thin plates (thickness 1e-11 to 1e-9 of the extent, about 20,000 paths) 163 paths were too long by more than the stated error plus 1e-9, now at most 6. What is left has no single vertex that makes it shorter; 1e-6 of the
extent stays the limit. A target in a triangle within about 1e-8 of a vertex can still get a path through that vertex, at most about 2e-9 longer (the 1e-9 tolerance above).

**Limits, measured (review 2026-11-19).** All of it assumes that no edge of the mesh is much shorter than 1e-7 of the extent. A grid of 9 x 9 with two columns a gap g apart (plane and a terrain): g = 1e-6, 1e-7, 1e-8: every vertex traced, deviation <= 4.7e-16
(one of 99 plane vertices TraceFailed at 1e-8); g = 1e-9 and 1e-10: deviations of 4e-10 to 1e-9 relative (the distance itself is that wide: merges at 1e-12 extent, the margins), no TraceFailed. A strip of aspect 1e8 leaves unreached vertices (the class remarks) and some reached ones
give TraceFailed, never a wrong Ok in the test. The tolerance for 'at a vertex' in the leg is the smaller of 1e-9 extent and a millionth of the smallest edge of the triangle being crossed; the point where the ray crosses back over the edge of the vertex it starts at is not snapped by a distance
(in a sliver a point far along an edge can be close to the line of the next edge: the first version did, and put a segment into the wrong triangle at g = 1e-6).
`TracePath` only reads the instance: calls may run concurrently with each other, not with `Compute`.

**Tests and hand mutants.** Killed: the exit side flipped, the map orientation flipped, the corner test dropped (S at a corner), the crossing at an end vertex dropped, the third corner on the ray dropped, the
snapping of Q at the shared vertex dropped, the hop without a face, the window tolerance with the wrong sign, windows ignored for face points, the corner candidate dropped, the corner delegation dropped, faces not reversed,
`CanTrace` without the status, a record kept on a longer distance, a window record with the wrong side, a hop record with the wrong origin, Length copied from Distance. **Survivors (checked by hand; the script is not committed, as in A.7)**: the detection of S at
the edge's own end vertices A and B (needed only for an along-the-edge window whose record wins a vertex: not reached by the tested families, which get such vertices from hops or from windows with S at the third corner), the clamp
Sy <= 0 of the stored image (rounding of Propagate; unreached), and the budget check inside `Walk` (a chain of hops alone: each leg has its own check); the local vertex tolerance (a global 1e-9 extent passes the tests at g = 1e-8: no input found that needs the local one, kept because the global one is wrong by construction for small triangles);
the `Source` taken from the walk instead of the root (equal on every tested mesh; they can differ at a near tie); and the use of `Distance` instead of `dist` for the corner candidates of a face point (equivalent after the `MaxDistance` check of the best value).

## A.9 Fast angle-sum vertex classification (`PGD-1`) and precomputed side frames (2026-11-26)

Two bit-preserving accelerations in `mesh_ops/PolyhedralGeodesicDistance.cs` speed up `Compute` by **2.88-4.05x** on flat/ridge
meshes and **1.25-1.37x** on terrains while cutting current-thread allocations by **21-39 % (25-35 % at 201-317)** and keeping
all 15 benchmark 64-bit result digests (`Distance`, `NearestSource`, `Windows`) bit-for-bit identical:

1. **Range-guarded `CoreMath.Atan2` angle-sum vertex classifier (`PGD-1`, `TryFastCornerAngle`, `TryFastAngleSumKind`) + flat-first
   fallback.** Previously, every interior vertex ran `oracle.VertexKind(v)` (`ExactInterval` `CornerAngle` with four `CoreMath.Atan2`
   calls per incident triangle plus `Fan` list allocations), followed by a second `oracle.IsFlatVertex(v)` call whenever `kind == 0`.
   Now, for each non-boundary, non-bowtie interior vertex with valence `tc <= AngleMaxValence (1024)`:
   - Each incident triangle corner computes `u2 = |u|^2`, `w2 = |w|^2`, `c2 = |u x w|^2`, `y = sqrt(c2)`, `x = u . w`, and
     `CoreMath.Atan2(y, x)` on the unit-scaled coordinates `vx, vy, vz` (so `2^k` scales stay bit-identical and `fl(a - p)` has
     relative error `<= u` regardless of UTM coordinate offsets). The oracle's `CornerAngle`, which
     decides near `2 pi`, brings each side to unit size first (exact powers of two): before, its fourth powers left the range from
     `2^+/-256` on and gave `kind = 1`, so a few needle meshes got another `MaxErrorBound` at `2^+/-300` (#3930).
   - Guards `u2, w2 in (AngleLenSqLo = 1e-100, AngleLenSqHi = 1e100)` and `c2 > AngleSliverRelSq (1e-20) * (u2 * w2)` exclude
     overflow, subnormal loss, and ultra-thin slivers where `ExactInterval`'s `y.Lo` could hit 0.
   - `tools/ErrorBoundAudit/bounds.py` (`PGD-1`) proves in exact rationals (under the same `CoreMath.Atan2` correct-rounding
     assumption as `ExactMeshGeodesicDistance.CornerAngle`, charging `u * pi` to cover half-ulp `2 u` on `[2, pi]`) that
     `AngleBand = 1e-6 rad` exceeds the worst-case 1024-corner `Atan2` plus recursive sum error (`1.85e-10 rad`) by a margin of
     **5 403x**, and that the non-sliver floor keeps `|C*| / R > 9.9e-11` against cross-product error `6.28e-16` (**1.57e5x** margin).
   - When `angSum < 2*pi - AngleBand` (`kind = 0, flat = false`) or `angSum > 2*pi + AngleBand` (`kind = 1, flat = false`), the
     oracle is skipped completely. Near `2*pi` (or when any guard trips), `oracle.IsFlatVertex(v)` runs first (exact predicates only,
     skipping `ExactInterval` `CornerAngle` on flat planes and ridges); only non-flat vertices inside the band call `oracle.VertexKind(v)`.

2. **Precomputed per-edge endpoints and per-side 2D frames.** One linear pass over `Mesh.EdgeIndices()` populates `edgeA`, `edgeB`,
   `sideOpp`, `sideCx`, `sideCy` (computed by the same `Place` call once per side), and `sideLeftE`, `sideRightE`, `sideLeftS`,
   `sideRightS` (80 transient bytes per edge during `Compute`, released in `Compute`'s `finally` block so post-`Compute` retained
   memory is unchanged), removing repeated `Place`, `Third`, `FaceOfSide`, `Mesh.FindEdge`, `Other`, `SideOf`, and `Mesh.GetEdgeV`
   calls from `Emit`, `Add`, `RecordEnds`, `Propagate`, and `MakeChild` with bit-identical floating-point operations.

Measured (`benchmarks/GeodesicOracleBenchmark/README.md`, `DOTNET_TieredPGO=0`, 2-core Xeon @ 2.30 GHz): at 317 x 317 vertices,
`plane` drops from `10.24 s` to `3.46 s` (2.96x), `ridge4` from `10.01 s` to `3.29 s` (3.04x), `ridge75` from `10.03 s` to `3.48 s`
(2.88x), and `terrain` from `5.21 s` to `3.98 s` (1.31x), with 15/15 identical 64-bit digests, 65-79 MB lower peak working set on
`terrain`/`plane`/`ridge` (and +4-10 MB on `saddle` from the transient side tables).
Tests: `FastCornerAngle_PGD1_GuardsAndExactOracle` and `FastVertexClassification_MatchesOracleAcrossCurvaturesSliversAndScales` in
`PolyhedralGeodesicDistanceTests.cs`.


## A.10 The per-hop position model, derived (#1965, 2026-12-01; for review)

A.7 (P) stated the hop's position error `delta_hop` from two premises that were not derived. The first: each vertex of the child's edge is placed in the parent's frame
within 4 Eps of its coordinates. The second: the direction (B - A) / len therefore errs by 4 Eps (|A| + |B|) / len. The factor 8 was a safety margin.
This section derives the bound. The first premise is false: `Place` errs by up to 13.9 Eps |c - a|. An adversarial search over ulp perturbations
measured 4.05 Eps |c - a|, already above 4 Eps. The rest follows from that. The code implements the bounds below; the tests are named at the end.

**Setting.** u = Eps = 2^-53 and gamma_n = n u / (1 - n u). The standard model applies to `+ - * /` and `Math.Sqrt` (Higham 2002, 2.2):
each operation is the exact result times (1 + theta), |theta| <= u.
- The class works in unit scale (`Down`). Nothing overflows, and underflow costs nothing that matters: lengths are at least 2^-200 of the longest edge
  (`DisparityLimit`), so the squares and products of lengths stay normal. A single coordinate difference can be tiny or zero, and its products may underflow;
  their absolute error, at most 2^-1074 each, is negligible against the bounds below, which are at least u |u| |w| >= 2^-453.
- *The true frame of an edge side.* Edge e = (a, b), third vertex c on that side. The frame puts a* at (0, 0) and b* on +x at (L*, 0), with c* = (x*, y*) and y* > 0.
  Starred values are exact functions of the input doubles.
- *The computed frame.* `elen[e]` = L~ and `Place` = c~ = (x~, y~). These are the only frame data the class has. A point of the edge at parameter t is (t, 0) in both frames.
- *The claim P.* A window stored on a side carries P >= |S - S*|. S is its stored origin; S* is the true origin unfolded into the true frame of that side.
  The windows are consistent across hops because the true frames are: the child's true frame is the true frame of the child edge's target side, whatever
  computed lengths were used on the way.
- *First-order constants.* Every relative error below is at most 40 u, so the second-order terms are below 2^-46 of the first-order ones. They are absorbed
  where a bound has room, not in every intermediate constant (several of those, such as 3 u, 3.5 u L, 4 u and 20 u, are taken at or near their first-order values):
  the placement bound 16 u against the 13.87 u it needs; Delta' = 18 u against 17 u in (2) (which also covers the factor 1 - 2 u of len against |v~| and the
  second-order part of the 3 u); the 24 u of delta_hop against the 20 u it needs in (4) (which also covers the factor 1 + u of the rounded r and the rounding of
  the bound's own evaluation); and 20 u against 19 u for the collapse in (6). The one bound that is not first order, the direction near a degenerate edge, is
  taken exactly (Dunkl-Williams).

**(1) The placement of a vertex.** `Len` and `Place` form u = b - a and w = c - a componentwise: each coordinate is u*_i (1 + alpha_i), |alpha_i| <= u.
- *L.* The squares and the two additions give gamma_5 relative on L^2. The root halves that and adds u, so |L~ - L*| <= 3.5 u L*.
- *x = dot / L.* The dot product of the rounded vectors errs by gamma_3 sum |u_i w_i|. The inputs add 2 u, so the error is at most gamma_5 |u| |w| (Cauchy-Schwarz).
  The quotient adds L's 3.5 u and its own u relative, so |x~ - x*| <= 5 u |w| + 4.5 u |x*|.
- *y = |u x w| / L.* Each cross component is fl(fl(u_j w_k) - fl(u_k w_j)), within gamma_4 (|u_j w_k| + |u_k w_j|) of the exact value with the input errors.
  As a vector that is gamma_4 sqrt(sum_i (|u_j w_k| + |u_k w_j|)^2) <= 4 sqrt(2) u |u| |w|. The norm adds 2.5 u relative and the quotient 1 + 3.5 u relative,
  so |y~ - y*| <= 5.66 u |w| + 7 u |y*|.
- *Together.* With x* = |w| cos(phi) and y* = |w| sin(phi), the largest value of the Euclidean length of the two errors is 13.87 u |w|. Since |w| = |c*|
  <= |c~|_1 (1 + 14 u), every vertex A of the child's edge, in the parent's frame, has

    delta(A) = |A~ - A*| <= 16 u |A~|_1,

  for a: delta = 0; for b: delta <= 3.5 u L~; for c: delta <= 13.87 u |w|. The norms are L1, as in the code, since they bound the Euclidean ones. The
  premise of A.7 (P), 4 u |A|, is too small by a factor of about 3.5.

**(2) The child's direction.** v' = B~ - A~ exactly, v~ its componentwise rounding, len = fl(Hyp(v~)) and u~ = fl(v~ / len). The true direction is
u* = (B* - A*) / |B* - A*|.
- |u~ - v~ / |v~|| <= 3 u: `Hyp` is 2 u relative and the quotient adds u.
- |v~ - (B* - A*)| <= u |v'| + delta(A) + delta(B) <= 17 u (nA + nB) =: Delta, with nA = |A~|_1 and nB = |B~|_1. Here |v'| <= nA + nB.
- *Dunkl-Williams.* In an inner-product space, |x / |x| - y / |y|| <= 2 |x - y| / (|x| + |y|). With |B* - A*| >= |v~| - Delta and |v~| >= len (1 - 2 u):

    D_u := |u~ - u*| <= 3 u + 2 Delta' / (2 len - Delta')  if Delta' < len, else 3 u + 2,     Delta' = 18 u (nA + nB),

  This is exact, not first order: for a short edge whose placement error is comparable to its length (len down to 2^-200 of the longest edge is allowed),
  the direction is unknown, and the bound says so. For Delta' << len it is 3 u + Delta' / len to first order. Against the 4 u (nA + nB) / len of A.7 (P)
  the factor is 4.5.
- |u~| <= 1 + 3 u.

**(3) The rounding of the frame change.** r~ = fl(S - A~) componentwise, csx = fl(fl(ux rx) + fl(uy ry)), and the cross product likewise.
- The rounding of r costs |u~| u |r|.
- The two products and the sum cost gamma_2 per component. As a 2-vector that is gamma_2 sqrt((|ux rx| + |uy ry|)^2 + (|ux ry| + |uy rx|)^2)
  <= sqrt(2) gamma_2 |u~| |r|, since the sum of the squares is |u|^2 |r|^2 + 4 |ux uy rx ry| <= 2 |u|^2 |r|^2.
- Together this is at most 4 u |r| <= 4 u (|S|_1 + nA).
- `csy = -|cross|` takes the side: the absolute value is 1-Lipschitz, and the true value is -|u* x (S* - A*)| as well, **when S* lies on the side of the child's
  line away from the face being entered**, as the origin of every true ray does. A child can also exist only through the opening of an end whose ray passes
  through a vertex of the child's edge (the parent's interval reaches that vertex, and the origin lies beyond the child's line): then the stored origin is the
  mirror image of the true one, and P does not bound |S - S*|. That window carries no true rays, its realisability runs through the pivot of its opening
  charge, which the mirror does not move, and its h is large, so rule 4 / 4' does not collapse it; P is then a bound of the window's positions, not of a
  true origin. This is a limit of the invariant P, not of realisability (review of #2026).

**(4) The hop.** Let P' bound |S_used - S*|. S_used is the stored origin with Sy clamped to min(Sy, 0); since S*'s y is at most 0, the clamp moves S toward S*,
so P' = P would do. The code keeps P' = P + max(Sy, 0), which only grows it; in fact the term is 0, since every window has Sy <= 0 (an emission's is -cy,
a child's is -|cross|, a collapsed window's is 0).
- R~ and R* are the maps x -> (u . x, u_perp . x). Then ||R*|| = 1 and ||R~ - R*|| = |u~ - u*| as 2 x 2 matrices.
- With r = S_used - A~ exactly, the difference splits as

    S_c - S_c* = R~ (r~ - r) + (rounding of the products, (3)) + (R~ - R*) r + R* ((S_used - S*) - (A~ - A*)).

  The true map R* carries the origin's error and A's placement: they enter unturned. A first version of this section split it with R~ on those
  errors and R* - R~ on S* - A*. That turned P' by the direction error too: correct, but larger, and the mutant that drops the term showed it is not needed.
- So |S_c - S_c*| <= P' + delta(A) + 4 u |r| + D_u |r|, with 4 u |r| <= 4 u (|S|_1 + nA). Hence P_c = P' + delta_hop with

    delta_hop = max(4 cEps, D_u |r|_1 + 24 u (|S|_1 + nA + nB)).

  - The 24 u term covers 4 u |S| + 20 u nA with room. The nB term is not needed here; it is needed for (e) below.
  - The floor 4 cEps of rule 2 (c) stays. It only raises the bound.
- *What changed against A.7 (P).* The direction term was 8 u |r| (nA + nB) / len. It is now D_u |r|: about 18 u |r| (nA + nB) / len for a short edge, and
  up to 2 |r| for a degenerate one. It exceeds the floor only for a child edge that is short against its distance from the parent's frame origin, with an
  origin far from it: D_u |r| > 4 cEps.

**(5) The emission.** The emission window's origin is the third vertex c~ of the face behind the edge, mirrored to y <= 0. By (1) its position error is at most
16 u |c~|_1. That is above cEps = 16 u extent when |c~|_1 > extent: c - a is an edge vector, up to sqrt(3) extent long and up to 2.45 extent in L1.
So P_emission = max(cEps, 16 u (|Sx| + |Sy|)). Its Xi carries the same value instead of cEps, since f = sigma + |x - S| errs by at most the error of S.

**(6) The collapse (rule 4 / 4').** The window along the edge from its end vertex q has Sx = 0 or len and Sy = 0, and Sigma = sigma + fl(Hyp(S_used - q~)).
- *Its position.* q = A is exact. For q = B the true end is at |B* - A*|, against the stored len: ||v~| - |B* - A*|| <= Delta, plus 2 u len for `Hyp`. So
  P_collapse = max(cEps, 20 u (nA + nB)).
- *Its realisability.* Realisability at the pivot (A.7, the recording charge) gives d(q*) <= sigma + |S_used q*| + xi_w + qex. The window's value
  Sigma + |x - (Sx, 0)| then undercuts the real path q* -> x by at most:
  - delta(q) <= 16 u (nA + nB): q~ instead of q*, in |S q|;
  - 4 u |S_used q~|: the rounding of `Hyp` and its differences;
  - u Sigma: the rounding of the sum;
  - the position error of Sx, P_collapse.
- So the collapse window's Xi grows by max(8 cEps, 36 u (nA + nB) + 4 u |S q| + 2 u Sigma) + qex. Before, it grew by 8 cEps + qex. The relative terms
  4 u |S q| and u Sigma are not bounded by any multiple of the extent: an unfolding can be far longer than the mesh.

**(e) revisited: the rounding margin 8 delta_hop of the opening charge.** The frame's error is one common map of S and Xp: the translation delta(A), the turn
about A and, since |u~| = 1 +- 3 u, a scale. The turn and the scale together are at most D_u >= |u~ - u*| (a scale of the computed map is part of u~ - u*), so,
seen from x, a point of the child's edge exact in the child's frame, the map moves x by at most delta(A) + D_u len. (The first version of this section called
the map a rigid motion; the scale changes no constant, review of #2026.)
- D_u len <= 3 u len + 2 Delta' <= 39 u (nA + nB) in both cases of (2): for Delta' < len, 2 Delta' len / (2 len - Delta') <= 2 Delta'.
- So x moves by at most 55 u (nA + nB) <= 2.3 delta_hop, using the nB term of (4).
- The coordinates of S round by at most 4 u (|S| + nA) <= delta_hop / 6. Those of Xp, with |Xp| <= L <= sqrt(3) extent, round by 4 u (|Xp| + nA)
  <= 17 u extent <= delta_hop / 3.
- a = |S Xp| moves by at most delta_hop / 2, b = |Xp x| by 2.3 + 1/3 = 2.63 delta_hop, and c = |S x| by 2.3 + 1/6 = 2.47 delta_hop. So E moves by at most 5.6 delta_hop: the margin
  8 delta_hop holds with the new delta_hop. With the old one it held only under the premise this section withdraws.

**Measured against the old bound.**
- The probe computes `Place` and `MakeChild`'s frame change in IEEE doubles and the true frame change with 90 decimal digits.
- Over 30,000 random hops and a hill climb over ulp perturbations of the vertices, the true hop error reached 0.28 of the old delta_hop. So no input searched
  breaks the old bound: the hole is in the proof, not in a run.
- The tests therefore check the bounds against the worst case the model allows, and the model's premise, `Place`'s error, against exact arithmetic.
  - `PolyhedralGeodesicBoundTests.HopError_CoversTheWorstPlacementTheModelAllows` places A and B at the worst displacement of (1), turned against each other.
    It fails on the old bound for every short child edge it draws.
  - `Place_ErrsByAtMostItsBound_AgainstExactArithmetic` covers random faces, slivers and adversarial ulp walks, and the length.
  - `HopError_BoundsTheTrueHop_OfRealFaces` uses real faces, as in the probe, at 2^k scales.
  - The emission and collapse bounds have their own cases.

## A.11 Final distances at WindowLimit (#1966, 2026-12-06; for review)

When a run passes `MaxWindows` it stops between two steps of the queue. Before #1966 it returned NaN everywhere. It now keeps a vertex's value where
that value carries the same two-sided guarantee as in an `Ok` run: R below and C above (A.7). The rule is applied once, at the stop, and costs one pass
over the windows and the vertices.

**The rule.** At the stop, take:
- K, the smallest key in the heap. The heap is not empty there, since the loop runs while it is.
- X, the largest xi of any window created (`Xi`, which only grows: a merge takes the larger) and of any candidate `SetDist` was offered that can
  cover its vertex, accepted or not (a running maximum: a lower value with a smaller xi can replace the covering one, and a covering candidate can
  arrive after a lower one; by R a candidate covers v only if d - xi <= d(v) <= dist[v] + xiV[v], which filters the others out).

(Since #3492 X is the largest `Cover`, C's bound, of the windows, the candidates and the vertices with the fan they carry, A.15; xi_w in the proof's points 2 to 4 and 7 is `Cover`, xiV stays R's bound.)

Keep v (its `Distance` and `NearestSource`) exactly where the computed test (dist[v] + xiV[v] + X) (1 + 8 Eps) < K holds. Every other vertex is NaN.
The status stays `WindowLimit`.

**Claim.** For a kept v, d(v) - xiV[v] <= dist[v] <= d(v) + xi_c, with xi_c the xi of a window or candidate of the run (C's bound). These are the
bounds an `Ok` run gives v; v's value can still fall later, within them, so a kept value is not claimed to be the complete run's value. On the
tested families it is, bit for bit (below).

*Known gap: A.7's C does not hold in one case yet (#2244).* The proof uses C as A.7 states it. #2228 made `Emit` carry the overshoot bound of
the accepted values (A.7, amendment of 2026-12-06), which closes the case of the Gemini cross-review of #2219 where a lower, non-covering value
replaces the covering one (rule 4'' of A.7 adds to the rays that rest on it). It leaves open the case where the covering candidate arrives after a lower value and is rejected (#2244). There an
emitted window can overshoot d by more than its Xi, and the overshoot can grow along a chain of pseudo-sources. So where that case occurs, the upper
bound dist[v] <= d(v) + xi_c does not hold, neither for an `Ok` run nor for a kept value. What holds without C is R, the lower bound; the upper bound
and the frontier argument (3, 4) both rest on C. Measured, every kept value on the tested families is the complete run's, bit for bit (below).
X also takes the largest cov (#2228): (4) uses cov, the overshoot bound of the accepted values. cov exceeds the xi of the candidates and windows
already in X only by its directed rounding, a few ulps after a tie, and a stop at `WindowLimit` always has windows whose xi dominate; no stop found
separates the term, so its mutant survives, and `StopMaxXi_TakesEveryCov` checks the invariant X >= cov.

*What the terms buy.* Without xiV[v] + X the test (dist[v] (1 + 8 Eps) < K) would still give dist[v] < d(v) + xi_F for the frontier item F, but
xi_F can be any pending window's, eg a grazing window's of the size of the mesh. The terms prove the stronger statement that no frontier item is
left on gamma, so xi_c comes from the chain that reached v (Gemini cross-review of #2219, 2.3).

**Proof.**
1. *R holds at any moment.* Realisability is a property of each window (f_w(x) >= d(x) - xi_w on its interval), and `SetDist` records f_w at v with
   xi_w and the excesses it adds. So dist[v] >= d(v) - xiV[v] at the stop, which gives the lower bound and also d(v) <= dist[v] + xiV[v].
2. *C up to a frontier.* C's argument walks along a shortest path gamma to v, crossing by crossing. A window w that covers crossing i with
   f_w <= d(crossing_i) + xi_w hands the cover on in one of these ways, each at the pop of w or of an item that exists then:
   - it is propagated, and its child covers crossing i + 1 (A.7 rules 1 to 3), or a window b already on that side covers it (a merge, or the
     domination drop, whose margins xi_w + xi_b leave the cover to b with f_b <= f_w);
   - gamma passes a pseudo-source q (a saddle, boundary vertex or source): q's value is bounded by C, and q's emission, popped as q's vertex event,
     covers gamma's next crossing; rule 4' and the vertex pins of A.7 rule 2 (d) hand the cover to q or the pin p in the same way (A.7, proof of
     coverage and (d): the wedge behind p lies beyond p, so d(p) <= d(x) <= d(v), and dist[p] <= sigma + |S p| is recorded by w).
   The vertex test drops no crossing of gamma: it drops a piece of w only where min f_w - xi_w > U(u) + xiV[u] + |u x| + margin, while by C at the
   crossing f_w - xi_w <= d(crossing) <= d(u) + |u x| <= U(u) + xiV[u] + |u x| (R at u). So it needs no vertex event, and u may be of any kind.
   So at the stop, either C has reached v (dist[v] <= d(v) + xi_c), or some crossing j, or a pseudo-source q on gamma, is covered by an item that is
   still in the heap: the frontier.
3. *A frontier window is excluded.*
   - Its key is at least K, since it is in the heap. A stale key (of a window cut since its push) is lower than its window's current minimum,
     which is on the safe side.
   - Its key is the computed minimum of f over its interval, at most 4 Eps above the exact minimum m (point 5), and m <= f(crossing_j) <=
     d(crossing_j) + xi_frontier <= d(v) + X, since crossing_j lies on gamma before v.
   - With (1): K <= (d(v) + X) (1 + 4 Eps) <= (dist[v] + xiV[v] + X) (1 + 4 Eps), which the keep test rules out.
4. *A frontier vertex event is excluded.* Its key is dist[q] exactly (`Push` with the value, decreased as it falls). C has reached q, so
   dist[q] <= d(q) + xi_c <= d(v) + X, with d(q) <= d(v) on gamma. Again K <= dist[v] + xiV[v] + X.
5. *The rounding of the keys (the factor).* A key is fl(sigma + Hyp(fl(x* - sx), sy)) with x* the clamp of sx into the interval, exact. The
   difference rounds by Eps (the unit roundoff 2^-53), so its square by 2 Eps, the square itself by Eps, the sum by Eps; the root halves the
   relative error of the radicand (4 Eps) and rounds by Eps: `Hyp` is within (1 + 3 Eps + O(Eps^2)) of the exact length. The sum with sigma >= 0
   rounds by Eps more. So the key is at most (1 + Eps)^4 m = (1 + 4 Eps + 6 Eps^2 + ...) m (Gemini cross-review: not 3 Eps^2).
6. *The rounding of the test.* The computed s = fl(fl(dist + xiV) + X) of non-negative terms is at least (1 - 2 Eps) times the exact sum, and
   the product with 1 + 8 Eps (exactly 1 + 2^-50) rounds by Eps more. So the computed test passes only if the exact sum times
   (1 - Eps)^3 (1 + 8 Eps) >= 1 + 4.9 Eps is below K, which (3) and (4) need with (1 + Eps)^4. In unit scale X >= 64 cEps >= 2^-44 once a
   window exists and distances stay below 2^31, so no subnormal or overflow enters.
7. *Why both xi sets enter X.* The frontier window's own xi bounds (3). In (4) the candidate that covered q is a window, a terminal window on a
   boundary edge (which no window list holds), or the step along an edge from a pseudo-source (`Emit`'s edges, xi = max(xiV, cov) of the emitter + DropSlack cEps);
   it may have been rejected (a lower value was there first) or replaced in `xiV[q]` since, while dist[q] is bounded only by it. So X takes every
   window's xi and the running maximum over every candidate that can cover (review of #1966 and Gemini 2.2). Neither term dominates the other: next
   to a sliver ring of 1e-3 around the source (12 x 12 fan) the running maximum exceeds every window's xi at early stops, and on grids the windows'
   xi is the larger. The vertex's own xi decides too: with a ring of 1e-7, the stop at 89 windows has reached vertices with dist + X < K <= dist +
   xi + X. Minimal inputs for each term are in `PolyhedralGeodesicWindowLimitTests` (from the Gemini cross-review).
   The filter rounds: `SetDist` skips a candidate only if d - xi > (dist + xiV)(1 + 4 Eps), so the two computed sums cannot drop a covering one
   (coordinator review). Its xiV term (a covering candidate needs d - xi <= d(v), and d(v) can lie up to xiV above dist, by R) has no killing
   input: one needs a vertex whose current value undercuts its true distance, a rejected candidate within that undercut, and that candidate's xi
   above every window's and every other candidate's (an `Emit` edge step from a pseudo-source that emits no window, or a window end whose excess
   no child carries). None occurred in about 24,000 stops (grids, jittered grids, sliver fans, one to three sources) nor in the coordinator's
   145,000, and none was constructed; the term stays because R allows that undercut. The factor 1 + 4 Eps survives its mutant for the same
   reason, a fortiori: it matters only within the rounding of the two sums at such a candidate.
   Both are killed at the unit level: the filter is `MayCover`, and `MayCover_EveryTermDecidesACase` gives each term a deciding case.

**MaxDistance.** C holds within MaxDistance as in A.7 (rule 4' is off with a finite one), not beyond. `Add` tests the whole window's key against
MaxDistance before the trims, so a piece can enter the heap with a key above it, and K can exceed it: three sources 0.94 apart, MaxDistance 0.95,
the vertex test trims the emission windows so that every pending key is at least 1.33, while a vertex has reached 0.98 (Gemini cross-review). So a
kept vertex also needs dist[v] <= MaxDistance, as in an `Ok` run.

**The chord rule (#2208, 2026-12-06; for review).** A vertex that fails the keep test is still kept where its value is at most cEps above
the straight distance to the nearest source: dist[v] <= L(v) + cEps, with L(v) a lower bound of min over the sources s of |s v| and cEps = 16 Eps
times the extent (the run's unit of rounding, as everywhere in A.7). The test needs dist[v] <= maxDistU too, as above. The rule applies when the
run has at most 64 sources (`ChordSourceLimit`); with more, the keep test alone decides.

*Claim.* For a vertex kept by the chord rule, d(v) - xiV[v] <= dist[v] <= d(v) + cEps. This is the claim of the keep test with xi_c = cEps, and it
does not use C, so it holds despite the gap #2244. A kept value is not claimed to be the complete run's value: the complete run can lower
it within R (measured: by up to 2.8e-16 on the plane grid). Nor is its `NearestSource` (root[v]) claimed to be the complete run's: with several sources at
distances within cEps of each other, the complete run can end with the other one (exact review of #2265: `Strip(1e-7, 9, 5, alt)` with sources
0 and 44, `MaxWindows` 576, vertex 22). This is the tie ambiguity of an `Ok` run, within the same bound.

*Proof.*
1. Any path on the surface is a curve in space, so it is at least as long as the segment between its ends: d(v) >= min_s |s v| >= L(v).
2. So dist[v] <= L(v) + cEps <= d(v) + cEps, and the lower bound is R (point 1 of the proof above).

*The rounding (directed, not round to nearest).*
- `ChordLower` works on the unit-scale positions vx, vy, vz. These are the mesh's positions exactly: the frame origin is 0 or the midpoint of an
  axis whose coordinates are within a factor of two of it (Sterbenz), and the scale is a power of two. This assumes that no scaled coordinate is
  subnormal, as the whole run does. With isolated vertices the frame comes from the triangles' bounds, so an isolated source outside them
  may get an inexact position; it reaches no other vertex, and any value it adds to the minimum can only lower L.
- Each step is an `ExactInterval` operation whose bounds round outwards: the differences, their squares, the sum, and the root (`Sqrt` rounds
  the root of the lower end down). L is the interval's lower end, so L <= the exact chord.
- The test is computed as d <= Lo(L + cEps), the sum rounded down, so the exact d is at most the exact L + cEps.
- Round to nearest would not do: sqrt(2) rounds to 1.4142135623730951, above the exact root, and 1 + 0.75 u rounds up to 1 + u
  (`PolyhedralGeodesicChordBoundTests`).

*Why a slack cEps.* The computed value of a vertex on a straight ray lies a few ulps above the exact chord: the frame changes, the unfoldings
and the sums round. With slack 0 the flat strips keep 94 of 2622 reached vertices; with cEps they keep all of them.

*Why every source.* The value of v comes from root[v], but a nearer source s2 whose front has not reached v yet bounds d(v) by |s2 v|.
`TwoSources_AValueFromTheFartherSourceIsNotKept` stops after the first source's emission, which gave v the straight distance 1 along an edge, while
the second source lies 0.8 from v. A rule with the chord of root[v] keeps the wrong 1. Testing every source costs one pass over the reached vertices
per source, once at the stop; hence the limit of 64.

*Measured.*
- Flat strips: on the 180 strips of `ThinStrips_AreExactOrWindowLimit_NeverAWrongAnswer` (62 limited runs, 2622 reached vertices), the keep test
  keeps 27 and the chord rule keeps all 2622, each within cEps above the straight distance. Below it a value can lie only within its xi (R): up to 1.1e-15 in
  the axis-aligned frame, and up to 2.75e-7 in a rotated and translated one (0.6 x - 0.8 y + 3e5, 0.8 x + 0.6 y + 4e5, z; exact review of #2265).
  That is the propagation's own undercut, which the chord rule neither causes nor removes; `Distance` = max(dist, L) would remove it, but would
  also change values the keep test keeps today, so the rule leaves the value as computed.
- Bent strips: on the same strips with z = 0.3 x^2 (62 limited runs, 2507 reached), 1148 are kept against 111. The rest lie beyond a fold, where the
  geodesic is longer than the chord. Each kept value lies within its bounds around the exact distance of the unfolded strip.
- Grids: on the plane it keeps every reached vertex (plus 48 to 121 per stop over the keep test); on the saddle it adds 2 vertices per
  stop; on the terrain it adds nothing.
- The windows and the status are unchanged: the strips still end in `WindowLimit`. Only the kept set grows. The cost of the grazing windows
  themselves is (A) of #2208.

**Where it helps, where not (measured).** On 41 x 41 grids (plane, saddle 0.3 (x^2 - y^2), terrain), with `MaxWindows` at 10 to 90 % of the
complete run's windows, the rule keeps 75 to 96 % of the reached vertices, each the complete run's value and source bit for bit. The reached
vertices it drops include values up to 6e-3 above the final ones, so keeping every reached value would be wrong. X is below 2e-8 there. On thin strips
(aspect 1e5 and beyond) X grows to the strip's length, since the grazing windows' xi grows by their openings (A.7 (e)): 27 of 3278 vertices kept in
1 of 60 limited runs (#2208); the chord rule above keeps every reached vertex of the flat ones.

## A.13 A second attempt with proven bounds (#3387)

`PolyhedralGeodesicDistance` refuses meshes with needle triangles or stops at its window budget. There `SecondAttempt` computes a candidate in about 106 bits
(`PolyhedralGeodesicMmp`, a port of D. Kirsanov's MIT-licensed MMP code) and accepts it only if two bounds prove it (`PolyhedralGeodesicCheck`). The bounds do not use how the
candidate was computed, so an error in the port, in its tolerances or in its arithmetic can cost an answer, but not make a wrong one.

**The candidate.** A function f on the edges: on each edge, intervals that cover it, each with f(x) = D + |(x, 0) - (S, -H)|, H >= 0, x the arc length. Intervals narrower than 1e-9
of the edge are left out first and their neighbours take their place (they are remains of the propagation with values far too high).

**Lower bound.** For a triangle T let w_T >= 0 be such that f(x) - f(y) <= |x - y| + w_T for all points x, y on two different edges of T. Where two intervals of an edge meet, f has both
values, and w_T holds for both. Let V be the sum over the vertices of the largest minus the smallest value f has there on the edges at the vertex, and Z the largest value at a source. Then
d(v) >= f(v) - (sum of w_T + V + Z), f(v) the smallest value at v.

*Proof.* Take a shortest path from a source to v. If it meets a triangle T more than once, replace the part between the first and the last point in T by the straight segment, which lies in T
and is not longer. The number of triangles the path meets more than once falls, since the new segment lies in T and meets another triangle only in a common vertex or a common edge, on which the
path then stays. (Two triangles on the same three vertices share all their edges; there the path between two points of the edges is a segment in one of them.) So some shortest path meets every triangle in at most one segment and passes every vertex and every point of an edge at most once. Cut it at the edges and vertices. A piece inside T
between points x and y of two different edges: f(y) <= f(x) + |x - y| + w_T for each value f has at x and y. A piece along an edge runs from one end to the other; the first end is also a point of
the triangle's other edge there, so the same holds with that edge's value. Each T is used once. An interior point of an edge needs nothing more: the bound for the piece that arrives holds for both values of f there.
At a vertex the path may change the edge on which f is read: at most the spread there. It starts with at most Z. Adding up, f(v) <= length + the three sums. Several sources: the same for the source the path starts at.

**The largest violation in a triangle.** For an interval i of one edge and j of another, with the common corner at 0 and the angle t between the edges, x = (u, 0), y = v (cos t, sin t):
the minimum over v on the whole line of f_j(v) + |x - y| is D_j + |x - P|, where P = (S cos t - H sin t, S sin t + H cos t) is the image of j's origin behind its edge, taken at
v0 = u (S sin t + H cos t) / (H + u sin t). The expression is convex in v, so over the piece [a, b] the minimum is at a where v0 <= a, at b where v0 >= b, else at v0. v0 < a is
u ((S - a) sin t + H cos t) - a H < 0, linear in u: at most two cuts divide i into three parts. (If the factor of u is negative, v0 <= a holds on all of i. With H = 0 and u = 0 every v between 0 and S is a
minimum over the line; the end a, or b, is right there too when S < a, or S > b.) On each part the violation is c + |x - (S_i, H_i)| - |x - Q| with a fixed point Q = (q, r): P or an end of j. Its derivative vanishes only where x, (S_i, H_i) and Q,
all taken on one side of the axis, are on one line; that is a maximum only for H_i > r, and the value there is c + |(S_i, H_i) - Q|, which by the triangle inequality it exceeds nowhere. So the
largest violation is at an end of the part, or that value where the line meets the part. No position of a maximum has to be computed, only the sign of two expressions at the ends.

**Rounding.** All numbers that enter a bound are `ExactInterval`s with outward rounding, from the vertex positions on (their translation and scaling to the unit frame are exact). An uncertain sign takes the larger
bound: the value over the whole line of j is below that over the piece, so it is always allowed; a cut is moved into the part where the sign is certain. For the inner maximum two more upper bounds are
used where rounding hides whether it is on the part: the value at an end plus H_i + r (both points moved onto the axis, where the difference is monotone), and the lower of the two end values plus twice the length of the part. Most pairs are settled
by squares before any root is taken; each comparison has one rounding on one side and four on the other, which the factor 1 -+ 2^-50 covers. w_T starts at 4e-15 of the extent.

**Upper bound.** The length of a path from v to a source, or to a vertex that has one already, by points that lie exactly on edges (a + t (b - a), t = x / L in interval arithmetic); the sum of the upper ends of the segment lengths. The
path is found in plain double arithmetic and may be any path. `Distance` is this number, so it is never below the true distance. Back in units of the mesh it is rounded up where the result is subnormal (`MaxErrorBound` one step more), and refused where it is infinite.

**Result.** `Ok` with `Proven` if upper minus lower is at most 1e-6 of the extent at every vertex of the sources' components; `MaxErrorBound` is the largest difference.

**Limits.** The work is counted (comparisons of intervals, pairs of intervals): at most 8000 per vertex, but no less than 5e7 (about 4 s; long thin triangles make the work grow faster than the vertices: a real mesh of 890 vertices needed 4.6e7), and at most 2e8, and 32 for each window of an explicit `MaxWindows`. Above 10^6 vertices (less than 200 steps per vertex; the least a real mesh needed was 212) nothing is tried; the attempt needs about 8 kB per vertex. NaN, infinite or uncovered candidates are refused before any bound.

**Measured** (2026-12-22). Generated sheets with gaps of 1e-12 to 1e-3, bent and flat, 100,000 runs with known distances: of 14,396 refused runs 14,377 are answered, of 1,774 stopped ones 1,770; no distance outside its bounds; the
83,830 `Ok` runs are unchanged. 7 Thingi10K models, raw and as marching cubes output (514 to 27,082 vertices): the second attempt, forced on all 14 meshes, proves all of them within 2e-8 of the extent, in at most 13 s. Attempts that pass the limit took 19 s on 90,000 vertices and 19 to 44 s on 490,000 (one core).
Against wrong candidates: `PolyhedralGeodesicSecondAttemptTests` (nine kinds of faults, the two bounds themselves under small ones, a smooth wrong wave that a check by sampling accepts, NaN, holes).

## A.14 Finished runs checked with the proven bounds (#3424)

On meshes with needle triangles the first run can finish with distances far too long and a small error bound: 20 of 144,459 finished runs on generated meshes (doubled polygons, cones, saddles, fans; points down to 1e-13 apart),
up to 0.7 of the extent, all with a smallest triangle height below 2e-11 of the extent. So where that height is at most `NarrowHeight` = 1e-9 of the extent, a finished run is followed by the second attempt of A.13:

- proven, and each reported distance d lies in [lower - own, upper + own], own = the run's `MaxErrorBound` plus 1e-12 of the extent, and no vertex is left out whose upper bound is below `MaxDistance` by more than own: the first result stays, bit for bit, with its paths;
- proven and contradicted: the proven result replaces it (`Proven`, no paths);
- not proven at every vertex, but a bound contradicts it (each single bound of A.13 holds by itself): `DegenerateTriangles`;
- otherwise the first result stays, unproven.

**Measured** (2026-12-22, new seeds): of 106,791 finished runs 43 wrong ones were replaced and 1 refused, none is left; the others kept every bit. 842 of them could not be proven: the 558 of these compared with the exact distance were right, except the one refused.

**The cause on meshes with normal triangles, corrected.** A flat vertex c lies about 1e-7 of the extent behind a corner that the path turns at (a saddle or boundary vertex). The clips at a flat c are closed: an end is snapped to c although the ray to c crosses the parent's edge outside the window's interval [B0, B1], within the end error.
The record at c carried the cost of that (`BeyondExcess`, #1936), the child window did not. Such a child had xi 2e-12 with a true error of 2e-8 or more, cut the right windows on its edge, and everything behind c came out up to one extent too long.

*The charge.* The real path to a child's point x turns at the interval's nearer end B: its excess is E_B(x) = |S B| + |B x| - |S x|. By the triangle inequality E_B(x) <= E_xc(x) + 2 |B - xc| at every x, and the ray S -> xc meets the child's line at c with a certain D, so E_xc is monotone along the child and 0 at c. So the pivot xc with the surcharge 2 |B - xc| is a valid pivot of `OpeningCharge` on both sides of c:

- the last ray ends before c (left child, xc > B1; right child, xc < B0): only this case was counted before #3424, and only for one of the two ends;
- no ray reaches the child (left child, xc < B0; right child, xc > B1): here xc without its surcharge won against the pivot B.

Not proven: where xc also lies outside the parent's edge, S and B can lie on opposite sides of the child's line, and E_B can peak inside the child instead of at an end. In constructed children the charge was then short by at most 6e-9 of the extent for a parent error E up to 1e-3 (none up to 1e-7); in 183 million children of real runs of the review it never was.

*The bound by the nearest ray.* The charge is cut at 2 errU, which needs a ray of the window within errU of every point of the child. Outside the interval that is missing (`BeyondLastRay`):

- First case: the last ray meets the child's edge between P and Q, and only the points from there to c have no ray. E_B grows towards c there, so E_B(c) bounds them: the cut is at 2 errU + E_B(c). On ordinary meshes the gap is rounding and E_B(c) is of second order in it.
- Second case: the ray over B can be turned past the parallel to the child's line, then no ray is near, however small errU is: no cut. Example (a slit, smallest height 4e-9): a child 3e-4 long needs 0.22 and had 2 errU = 0.008.

**The edges tell (every mesh).** A run also ends `DegenerateTriangles` (then A.13 answers) when two distances differ by more than the length of the edge between them plus twice the run's error bound: the edge is a path, so one of them is certainly wrong. Cost: one pass over the edges. It proves an error, it does not find every one.

**Measured** with a smallest height above 1e-9 of the extent, against closed forms or proven distances:

| shapes | finished runs | wrong before | wrong now |
|---|---|---|---|
| cones, saddles, fans | 515,642 | 2 of the same draws | 0 |
| plates of unit squares with holes, points 2^-20 to 2^-28 from the corners | 645,251 | about 1 in 400,000 | 0 |
| plates around the two examples of the review, shifted and renumbered | 1,003,500 | about 1 in 450 | 0 |

No edge refuses a run there any more. On 10 real models (100 runs) and 18 ordinary meshes (54 runs) every status, distance and number of windows stays the same. On meshes built from near coincidences about 1 in 1,400 finished runs now ends without an answer (114 of 161,075; mostly at the window limit, since a larger xi rules out less) and the second attempt takes over (without paths). With heights below 1e-9, 7 of 68,942 first runs were still wrong (all below 1e-14 of the extent); the cause was rule 4 at an origin over the inside of an edge (A.15). `NarrowHeight` is measured, not proven.
36 more wrong runs with heights below 1e-14, all that a second search found, are fixed as a test: each ends right or refused.

## A.15 Two errors, two bounds (#3492)

Next to needle triangles a finished run could state an error of up to its whole extent although its distances were right to 1e-8. On 28 finished runs of the 100 real models of #3424 whose `MaxErrorBound` was above 1e-4 of the extent, 26 had right distances (largest error 4e-8 of the extent).

**The cause.** A.7 has two claims with one number for both:

- R, "not too short by more than": d(x) <= f_w(x) + `Xi` for every x of the interval;
- C, "not too long by more than": at the crossing with the shortest path that w covers, f_w <= d + `Cover`.

An opening (rule 2) adds points without a real ray, so it costs R. It does not move f at a crossing that a real ray reaches, so C does not pay for it. With one number the opening next to a needle went into C as well, every emission behind it passed it on, and every later window started with it.

**What each step adds.**

| step | `Xi` (R) | `Cover` (C) |
|---|---|---|
| emission at q | xiV[q] + placement + slack | cov[q] + fan[q] + placement + slack |
| a hop: moved origin, rounding, pin wedge 4 P_c | yes | yes |
| opening, `BeyondExcess`, `CollapseExcess` | yes | no: the covered crossing has its ray |
| collapse: rounding and placement of q | yes | yes |
| merge of w into b | max(b, w + dp + ds) | the same with `Cover` |

**Pruning with two bounds.** A piece of a is dropped against b where f_a > f_b + Cover_a + Xi_b + margin. At such an x, d(x) <= f_b + Xi_b < f_a - Cover_a, so a covers no shortest path there: C loses nothing, and b need not take over. The vertex test is the same with d(x) <= dist[u] + xiV[u] + |u x|. The block skip takes each direction's own sum. The former sum Xi_a + Xi_b is no smaller, so the argument is not new, only the number is tighter. A merge needs both bounds within `xiCap`.

**Rule 4 at an origin over the inside of an edge.** The plain collapse (h <= P_c + 4 cEps) kept only the ray along the edge, whatever the origin's place. An origin that projects outside the edge sees it end-on: each dropped ray crosses the edge at X, and the way over q0 to X is longer by at most h + 2 P_c (proof of rule 4'). An origin that projects inside sees every point of the edge directly, in both directions, and the way over an end is longer by up to twice the distance to that end. This lost the right way in all runs that A.14 left open. The collapse now needs csx <= 0 or csx >= len. The general case handles the rest: its angle error is large there, so the child opens wide and pays in `Xi`, not in `Cover`.

**Edges shorter than the slack.** Where 2 (len + cEps) <= DropSlack cEps, the way from any crossing X to an end and back is within the slack every emission carries (triangle inequality), whatever the origin. Such an edge is always left to its end q0, and nothing is stored where q0 emits. It does: a triangle at such an edge has a height below `NarrowHeight`, so every q0 passed by a collapse emits (#3357).

**The fan that q0 carries.** Rule 4' and rule 4'' ask that h + 2 P_c is within an emission's slack; the plain collapse asked nothing, so C was false by up to h + 2 P_c where P_c is large. Now q0 takes the excess: fan[q0] = 4 (h + 2 P_c) if that is above the slack and above the present value, and q0's windows and edge steps carry it in `Cover`. A q0 that has emitted emits again.

- The induction is that of rule 4': each hand-off shortens the rest of the edge sequence.
- The factor 4 bounds the repeats: from 1e-12 to the extent there are at most 20 per vertex.
- X of the keep test takes cov + fan.

**What a path proves.** R's bound of a vertex can still hold the opening of the last window, although a real ray reaches the vertex. After a complete run each vertex with a bound above 1e-8 of the extent is looked at in ascending distance (`LimitByPaths`):

- its path is traced back to the next vertex u (as `TracePath` does). If every piece lies on its face, its length is an upper bound of the way from u, so d(v) <= dist[u] + xiV[u] + length. A trace that fails changes nothing;
- each edge v-u is a path: d(v) <= dist[u] + xiV[u] + len, and d(v) >= d(u) - len >= dist[u] - cov[u] - len.

**The source (#3930).** The named source must have a path of length at most dist[v] + xiV[v]. It is kept through the run in two steps:

- Each candidate value + `Xi` for a vertex v bounds the way over its origin o from any source whose distance to o is at most the dist[o] + xiV[o] that the window or edge was emitted with.
- `upper[o]` is the smallest such sum of all candidates of o, so it is never above the one of an emission, and it only falls. So its source (`upperRoot`) is right for every window of o, whenever it is used. The source of o's present value is not: o can get a lower value with a larger xi from another source while older windows still wait.

`LimitByPaths` then lowers xiV[v] below the bound of the window that gave the value. So where a path from another source lowers the bound, v takes that source: the source of u for the two cases above, and the source of the candidate with the smallest upper bound (A.16). Then the distance of the named source is at most the reported distance plus the stated error.

Before, a vertex next to a nearly touching part could name a source the whole model away. On 7,860 generated runs built for this case 402 had such a vertex; with the change none has. Distances, bounds and traced paths keep their bits.

Every bound used is valid when it is used, whether it has been lowered or not, so the order matters only for how tight the result is. Lengths are rounded up (cEps and a factor 1 + 8 Eps per piece). The refusal of a run with a bound above 1e-4 of the extent (A.7) is judged after this step.

**A large bound that is left.** Where the largest bound is still above 1e-4 of the extent, the run is refused (`DegenerateTriangles`), on every mesh and not only on those with a height below 1024 cEps (owner's decision, 2026-12-23). So `Ok` always states an error of at most 1e-4 of the extent. The second attempt (A.13) then answers it by default, without paths. Example: two needles bound a slit, the first run could state 1.57 with an error of 1.69, the distance is 3.256; this is now the answer. In 20,000 hard runs 14 are refused with the second attempt off and none with it, on 91 real models 2 of 510 and none.

**The origin and the next corner on the edge's line.** The rays split at the point where the ray from the origin S to the third corner c of the next face crosses the edge. Below heights of about 1e-16 of the extent S and c can both be rounded exactly onto the edge. The crossing was then 0 / 0, neither child was made, and every way of S across that face was lost without a trace in a bound. This was the cause of three wrong first runs of 337,000 in the review of #3524. The split is now at S. Any point between S and c is as good: a ray there runs along the edge within the position error, which the children's ends hold.

**Not proven.** The gap #2244 (a covering candidate rejected after a lower value) is counted since #3626 and closed by a reserve (A.18), except at `WindowLimit`. `NarrowHeight` is measured. The case left open in A.14 (an excess that peaks inside a child) concerns R only.

**Measured** (2026-12-23, against proven distances or closed forms, wrong = off by more than the stated error plus 1e-12 of the extent):

| runs | before | now |
|---|---|---|
| finished runs next to needles (doubled polygons, cones, plates, slits, sheets) | about 25 wrong of 540,000 | 0 wrong of 1.03 million |
| with `MaxDistance`, or stopped by `MaxWindows` (80,000 runs) | 26 wrong | 0 wrong |
| 20,000 hard runs: finished with a stated error above 1e-4 | 391 | 0 (14 without the second attempt) |
| the same runs: answered by the first run alone | | 1,194 more, 32 fewer (none fewer with the second attempt) |
| windows of the same runs | 4.535 million | 4.353 million |
| 10 real models, 3 sources each on the file and on its marching cubes surface: largest stated error of a finished run | 0.044 | 4e-6, one run 3e-4 (really off by 3e-5, replaced by proven distances) |
| boxes, tori, spheres and cones with needle points (the review's shapes): finished runs | 792 wrong of 34,915 | 0 wrong of 227,000 |
| 91 real models on a runner (run 51311328116), 526 runs as above: finished | 502 | 510, none lost |
| the same: stated error above 1e-4 of the extent | 17, up to 0.075 | 2 of one model, up to 0.003 (really off by 4e-5, replaced by proven distances) |
| the same: time of the finished runs | | median 0.98 times, in sum 0.80 times |
| flat sheets with gaps of 5e-15 to 1e-13 (1,050 runs), refused | 223 | 3 |

On the 10 real models no distance of the 30 runs on the files changed a bit, two stopped runs now finish, and no distance lies outside the proven bounds.

The price: in 246 of the 20,000 runs the stated error grew from about 1e-11 to about 1e-5. There the origin lies over a short edge and its position is not known better.

## A.16 Copies of one window above the cap (#3346)

Runs on marching cubes meshes did not finish: of 16 first runs on real models that did not finish, 15 were on the models' marching cubes surfaces, and 10 of 400 runs on generated ones took from 6 to over 20 s. Where a flat face lies next to a grid plane, marching cubes leaves rows of needle triangles along it.

**The cause.** Every column of needles splits a window in two at a vertex and lets both pass on, so behind it the edge holds two windows of one origin with the same place to 1e-14 of the extent. On ordinary meshes they merge. Here they stay apart, for one of two reasons:

1. *The cap.* The openings next to needles raise `Xi` to between 1.1e-6 and 1.7e-6 of the extent, just above `xiCap`. Above it no merge is allowed. The dominance test needs a difference of more than the two bounds, and the copies have none. Neither drops the other.
2. *delta.* The position of a window is known only within P, which is 1e-9 to 1e-8 of the extent there. Copies that differ by less than P but more than delta = 1e-12 are kept as if they were two images.

So their number doubles from column to column (24,291 windows on one side of one edge were seen), and each new window is compared with all of them.

**The rule (`Absorb`).** It is asked where the merge of A.7 has not taken w. The stored window b takes a piece [l, r] of w in if

- both have one origin, dp = |c_w - c_b| and ds = |sigma_w - sigma_b| are at most max(delta, P / 2), with P the larger of the two;
- the joined `Cover`, max(Cover_b, Cover_w + dp + ds), is at most `xiCap`;
- the intervals overlap or touch;
- the joined `Xi` is at most 4 times the smaller of the two, and the joined P at most 4 times the smaller one (or delta);
- no end of the edge that has emitted would have to emit again to carry the joined `Cover` on.

b keeps its place; `Cover`, E (`MergedEndError`) and P (max(P_b, P_w + dp)) are those of a merge. Its `Xi` is

| the piece | Xi of b afterwards |
|---|---|
| inside b's interval | Xi_b |
| around b's interval | Xi_w + dp + ds |
| equal to it | the smaller of these two |
| partly outside | the larger |

A window b that was propagated takes only a piece inside its interval, and only if its `Cover`, E and P are already as large as the joined ones: its children were made with them. Such a b does not change.

**Why the bounds hold.** |f_b - f_w| <= dp + ds everywhere on the edge.

- *R:* a point of the joined interval lies in b's old interval, where d <= f_b + Xi_b, or in the piece, where d <= f_w + Xi_w <= f_b + Xi_w + dp + ds. A point in both may use either, which gives the table. So `Xi` does not grow with the number of copies taken in from inside.
- *C:* where w covered a shortest path, f_b <= f_w + dp + ds <= d + Cover_w + dp + ds. b is pending or has carried at least as much on, so what w would have passed on is passed on by b.
- *The ends of the edge.* An end v whose path w covered now gets f_b(v), and `SetDist` only keeps a bound of the overshoot for values it accepts. So cov[v] is raised to Cover_b - (f_b(v) - dist[v]) where b reaches v. If v's last emission carried less (`sent`), v would have to emit again. Then the two windows are not joined: through a close neighbour the new windows come back to v with a little more each time, until no `Cover` is below the cap and nothing joins any more (review of #3597: 481 windows became more than 8,961).
- P / 2 and the factor 4 are not needed for these steps. P / 2 keeps two images apart (at least an edge length, A.7 note 5). The factor keeps a good bound from being joined with a bad one, see the open step.

**The open step (#3626; closed since for complete runs, A.18).** The proof by the vertex's own bound is not complete for the vertices that b reaches later: the third corner of the next triangle and all behind it. There f_b can be up to dp + ds above f_w. If the vertex already has a value in between, `SetDist` rejects b where it would have accepted w, and drops its `Cover`. This is the known gap #2244 (A.7), which joining makes larger: without it the lost `Cover` was about 1e-11, a joined window can carry up to `xiCap`. In the case found, a window with P = 1.3e-13 had been joined into one with P = 3.6e-8, and a vertex was 3.3e-10 of the extent too long while its own bound said 4e-12 (1 of 411,505 runs; 276 of 3,670 on meshes close to that one). With the factor on P there were 0 of 3,267 on those meshes. That removes this cause, it does not prove the step.

The factor does not stop a second case: two windows with the same P = 1.1e-8 join over dp = 2.5e-9, and a later vertex already has exactly the value of the joined window. `SetDist` rejects it with its `Cover` of 2.3e-7, while the window that was taken in would have arrived 3.6e-10 lower. The vertex is 1.8e-10 too long, its own bound says 1.9e-12, and the error stated for the run is 1.2e-7 (1 of 323,349 runs; 3,700 of 50,275 on meshes close to that one).

What this means for a caller: `MaxErrorBound` is the largest bound of all vertices, and it held in every finished run (483,041 in the last review), also in those with a wrong bound at one vertex and in 4,674 runs that tried to make it wrong with `MaxDistance` just behind that vertex.

The ways to close the step, all tried:

| at a rejected window | result |
|---|---|
| pass its `Cover` on, whatever window it is | also closes #2244, but refuses about a tenth of the runs that are `Ok` |
| only for windows whose errors were joined, and what they emit | refuses 218 of 82,351 finished runs (another set of shapes: 101 of 41,651), and a marching cubes case states 9e-6 in place of 2e-6 |
| the joined window takes the lower of the two values, so that it is never rejected where w was not | 6 of 41,651 finished runs refused, but real errors above 1e-9 that at least double: 125 in place of 2 |

The skip of a block of windows asks whether a member can lie within twice that range of w, with the largest P of the block, and whether both `Cover` are within the cap; `Xi` no longer decides.

**The smallest upper bound.** By R every candidate that `SetDist` is offered says d(v) <= value + `Xi`, not only the one with the smallest value. The smallest of these sums is kept (`upper`) and bounds the error of v after the run (`LimitByPaths`, A.15), together with the traced path. Joining changes which window arrives with which bound; without this step 6 of 18,000 runs were newly refused for their stated error, with it none of these, and 70 refused runs are answered.

**Measured** (2026-12-23, one machine, old and new rule in one program, second attempt off, against proven distances):

| runs | before | now |
|---|---|---|
| 200 generated marching cubes meshes (374 to 12390 vertices), 400 runs: not finished within 5 s | 12, nine of them not within 20 s | 0; these take 0.04 to 0.6 s |
| the same: time of the 388 others, in sum | 67 s | 60 s |
| 10 real models and their marching cubes surfaces, 60 runs: not finished within 12 s | 14 | 1 stops at the window limit after 12 s, 1 is refused after 1 s, 12 finish in 0.7 to 3.5 s |
| the same: time of the 46 others, in sum | 23 s | 12 s |
| 72,000 runs on shapes with needle points: `Ok` | 41,651 | 42,166 |
| the same: finished before, refused now | | 2 (`DegenerateTriangles`; the second attempt proves both) |
| the same: windows | 23.4 million | 19.5 million |

No distance lies outside its stated error and the proven one. Runs in which nothing was joined keep every bit, among them all 30 runs on the files of the real models. The largest stated error of a run grew in 1,268 of the 41,649 runs that were `Ok` before and after (more than ten times in 290) and fell in 1,380.

Other factors on `Xi`: with 1.01 fewer bounds grow (858), but 3 runs are refused, and on the real models one more is refused and the slowest take 5 to 6 s. Without the factor on P 2,291 bounds grow and 3 runs are refused.

A run that reaches the window limit anyway takes longer than before (about 1.7 times in the review of #3597), because fewer blocks are skipped. With several sources, `SetDist` can raise cov[v] at an equal distance (a smaller source index) without a new emission; that is older than this rule and belongs to #2244.

**Left.** Windows of one origin that really are about 25 different images along one needle row stay apart (1,008 vertices, `WindowLimit` after 12 s, the second attempt answers in 0.1 s). A run with `SecondAttempt` on waits for that first.

## A.17 A window lost where the split rounds onto the end of the edge (#3424)

`Propagate` splits a window w at the ray from its origin S to the third corner c. That ray crosses the edge at xc. The part from xc to the end vb goes on through the edge c-vb. If c is not flat, the clips are open (A.7, note 3): the right child exists only if w.B1 > xc.

**What went wrong.** S can lie within 1e-9 of vb. Then xc can lie 4e-17 before vb, and it rounds to L. The condition fails and there is no right child. But seen from S, the rays between c and vb open to an angle of about 1e-7 and cover the whole edge c-vb. A vertex behind it loses its straight path and gets a longer one, with an error stated for the longer path's own windows only: 8e-10 of the extent too long, stated 5e-12.

The end of w has the same problem: `MakeChild` clamps it to a length computed in the parent's frame, which can be 2e-16 below L. Then w.B1 = xc < L and there is no child either (review of #3630).

**The rule.** The right child stays if all of this holds:

- w.B1 >= L - `cEps` and xc <= L + `cEps`, with `cEps` = 16 Eps times the extent, the placement error of one hop;
- vb does not emit;
- the distance r = |S vb| is at most 1/64 of the extent.

Its interval runs from c (the split end is mapped to c, as always) to vb.

**Why.** Let t <= 2 `cEps` be the length on the edge that the rounding hides. The hidden rays pass vb within t, so they open to an angle of at most about t / r.

- *vb emits:* the path over vb is at most 2 t longer than a hidden ray's, and every emission carries a slack of 1024 `cEps`. Nothing is lost.
- *r above 1/64 of the extent:* the angle is at most 128 `cEps` / extent. The hidden rays then hug the ray to c and leave it by at most 128 `cEps`. This is the ordinary uncertainty of an open clip at a vertex that is not flat (A.7, note 3), and not larger than what the position error P makes there.
- *S close to vb:* the angle can be large. The rule keeps the child.
- *The end va:* positions are measured from va. With S close to va, xc is a sum of numbers of size r, with an error of a few Eps r, so the angle is a few Eps. The review compared 17,000 runs with such a crossing; none was wrong.
- *w ends well before vb:* its end is a ray through an earlier vertex, again the general case of A.7, note 3.

**What is not proven.** The position error P of S can exceed `cEps` after many hops. A ray to c that crosses more than `cEps` beyond vb, as stored, may in truth cross before it. No run that shows this was found. A tolerance of P in place of `cEps` loses 44 of 61,919 finished runs (without the limit on r).

**Measured** (2026-12-24, second attempt off, against proven distances):

| runs | before | now |
|---|---|---|
| 480,000 on meshes like the first one found, turned and scaled at random: `Ok` with a false stated error | 344 | 0 |
| 204,000 on the closed body of the review, turned, scaled, and with its close points moved: the same | 1,358 | 0 |
| both: `Ok` | 680,995 | 681,604, none lost |
| 256,467 on other shapes with needle points: `Ok` | 164,988 | 164,997 (9 lost, 18 new; the second attempt proves the lost ones) |
| the same: window visits | 4,855 million | 4,864 million |
| 200 generated marching cubes meshes, 400 runs | all `Ok`, 53 s in sum | all `Ok`, 53 s; 0.01 % more windows |
| 10 real models and their marching cubes surfaces, 60 runs | 58 `Ok`, 24 s in sum | the same 58, 24 s; 6 of them change in the last digits |

Versions that were tried: only xc = L and w.B1 = L leaves 201 of 68,000 runs on the body wrong. With the child kept also where vb emits, 73 of the 164,988 are lost in place of 9. Without the limit on r, 1 of 61,919 runs loses its answer for good: a right angle at vb, r = 0.6, and a stated error that was just below the limit of 1e-4.

## A.18 The bound that a rejected window takes with it (#3626, #2244)

**The gap.** `SetDist` rejects a window whose value f at a vertex v is not below dist[v], and forgets its `Cover`. If that window was the one that covers v (f <= d(v) + `Cover`), then dist[v] is above d(v) by up to `Cover` - (f - dist[v]), and cov[v] can say less. v's own windows then carry too small a `Cover`, and so does everything behind them. Seen: a vertex 1.8e-10 of the extent too long whose own bound said 1.9e-12 (A.16).

**The count.** After a complete run `FindLost` computes L, so that dist[v] - d(v) <= cov[v] + L at every vertex. The count itself changes no distance, window or path; the reserve below can keep more windows.

For a vertex v that emits, sent[v] is the cov[v] its last emission carried, and y(v) >= 0 is how far dist[v] - d(v) can be above sent[v]. Take a shortest path to v and its last vertex o before v that emits. The window that covers the path between them comes from o, and its value at v is at most d(v) + `Cover` + y(o). It was offered to v, accepted or not, so

    y(v) <= max(0, cov[v] - sent[v], max over all offers (y(o) + `Cover` - (f - dist[v]) - sent[v])).

The offers are found again from the windows that are left, at both ends of their intervals and at the third corner, and from the edges at every vertex that emitted. A piece that was cut off a window is not one that covers, so it is not needed. The largest y along all chains is found in rounds over the offers, sorted by dist[o] (two rounds on every real model). For a vertex that does not emit the same holds with cov[v] in place of sent[v]. L is the largest of all these.

- *An offer counts only if o can lie before v:* d(o) + |o v| <= d(v) with the straight distance |o v|, d(o) >= dist[o] - sent[o] - y(o), and d(v) at most `upper` (A.16).
- *Rounds that do not end:* next to needles two vertices closer than their errors can each seem to lie before the other. After 32 rounds the sum over all vertices of what each adds by itself is taken. A shortest path visits each vertex once, so this is a bound too.
- *Order:* L is computed before `LimitByPaths` (A.15). That derives a cov from a neighbour's, and what holds for the neighbour's cov + L holds for the derived one + L.

**What is stated.** `MaxErrorBound` = the run's own bound + L. Whether a run is `Ok`, and whether the second attempt contradicts it, is decided by the run's own bound as before, so no answer is lost. Where own bound + L is above 1e-4 of the extent, or a triangle is narrow (A.14), the second attempt looks at the run, and the distance to its two bounds, if smaller, takes the place of the sum. If that is not possible either, 1e-4 of the extent is stated. That number is then not proven; it was not exceeded in the runs below.

**The near tie: a reserve in the pruning.** The windows that o sends carry a `Cover` that is y(o) too small, and in a near tie the pruning of A.7 can drop such a window although it covers. No other window that covers has to be there, so a vertex could then be far too long: on a folded sheet of 16 points with a planted loss of 5e-5 by the size of the sheet (`NearTie_DoesNotCostTheCoveringWindow`). Without the reserve, planted losses of 1e-3, 1e-4 and 1e-5 of the extent put a vertex beyond C + L in 455, 42 and 7 of about 23,000 runs each (review of #3676).

So a window w of o is dropped only where f_w exceeds the other value by `Cover` + xi + margin + r(o), with r(o) = 1e-10 of the extent + twice the loss of o known by then. If y(o) <= r(o) at every cut of a window of o, then what was cut did not cover: f_w > d + `Cover` + y(o) there. The loss known by then is an estimate, updated in `SetDist` by the formula above. After the run `CompareReserve` compares the final y(o) with the smallest r(o) that a window of o was cut with. If none is larger, the count is a bound. (`AddOffer` skips an offer that lies more than 1e-4 of the extent under what v knows. It matters only where a loss is above 1e-4, and then L is as well and the sum is not stated.)

If one is larger (a loss that shows after the cuts), the run is repeated with the losses found, at most twice. If that is not enough, or the repeated run does not finish, the first run stands without the sum: the second attempt looks at it, and otherwise 1e-4 of the extent is stated. At `WindowLimit` nothing is counted: the keep test (A.11) still rests on C with the gap.

**Measured** (2026-12-24, second attempt off, against proven distances):

| runs | before | now |
|---|---|---|
| 22,988 on shapes with needle points: a vertex beyond its bound | 0 | 0 |
| 7,948 on meshes close to the one of A.16: the same | 332 | 0 |
| the 14,439 runs with a narrow triangle: stated error more than 10 times larger | | 1,070 |
| the 9,300 without: the same | | 0 |
| 10 real models and their marching cubes surfaces, 57 runs: the same | | 1 (2.8e-10 to 6e-9 of the extent) |

The table is from before the reserve. With and without the reserve (2026-12-24):

| runs | result |
|---|---|
| 160 on 7 real models | 155 proven at once, 5 after the repeated run; 0 to 0.3 % more windows |
| 87 on 10 real models, default settings | the same distances bit for bit, the same stated error, 83.7 s in place of 81.2 s |
| 36,000 with planted losses of 1e-9 to 1e-3 of the extent | a vertex beyond C + L: 93 without the reserve; with it 1, with L = 9e-4, above what is ever stated (the skipped offers: 0 without that filter) |
| 5,966 on needle shapes, default settings | no answer lost; about 1 in 6 runs is repeated, about 20 % more time |
| the same, `SecondAttempt = false` | 5 of 3,420 answers lost |

## A.19 Parts that touch at a vertex (#3930)

At a vertex p where several fans of triangles meet (a bowtie vertex) the surface is no disk, but it is still a set of flat triangles glued along edges and at p. A path may run through p, so distances, connectivity and
sources follow the vertex id. Until 2026-12 such a mesh was refused (`NonManifoldInput`).

**The run (A.7).** p gets kind 1, whatever its angles, so it emits like a boundary vertex: `Emit` goes over all edges and all triangles at p, of every fan.

- *Realisability:* a window of p in any fan is a path to p, then a straight line in a triangle at p, then on through edges. That is a path on the surface.
- *Coverage:* take a shortest path to q. If it passes p, its part up to p is a shortest path to p, which p's distance covers by the induction of A.7, and the rest starts in some triangle at p, where p's own window covers it. If it
  does not pass p, it stays on edges and triangles where nothing has changed. The rules that leave a fan of rays to the end vertex of an edge (4, 4', 4'') ask only that this vertex emits.
- The angle sum over all fans says nothing: two sharp cones tip to tip add up to less than a full turn, two regular tetrahedra to exactly one. So it is not asked.

**The second attempt (A.13).** The propagation hands an interval from a triangle to the next one over an edge, so it never leaves its fan. Whenever an interval ends at p with a lower value than p had, that value now goes to the edges
at p of every fan, as from a source. Each value is the length of a path and each must be lower than the last, so this ends. The proof stands as it is:

- *Lower bound:* the shortened path still meets each triangle in at most one segment, and V takes the spread of the values at p over all edges there, those of every fan. A candidate that was not handed on has a large spread and proves nothing.
- *Upper bound:* a path from triangle to triangle by points on edges, and at a vertex to any triangle there.

**Tested** against closed formulas (`PolyhedralGeodesicTouchingTests`: chains of folded sheets, a way out through one point and back through another, cones tip to tip, boxes at a corner), with the second attempt alone too.

## A.20 A pause for the second attempt, and its paths (#3930)

**Why runs were slow.** Around a tongue of length L and circumference c, a path with k more laps is longer by about (k c)^2 / 2L. For c = 1e-6 L and a stated error of 1e-8 L that is less than the error for more than a hundred laps, for c = 1e-7 L for more than a thousand, so its keep test cannot
drop their windows. They pile up on the same edges, and each new window is compared with all others on its edge: more than 5,000 comparisons per window on a real model, where 10 to 33 are usual. The second attempt (A.13) divides each
edge into intervals without overlap, in 106 bits, so a lap that is longer loses its interval at once.

**The pause.** When a run has made 2,000,000 comparisons and more than 50 per window, it pauses, and the second attempt gets two units of work for each comparison so far. With a proof the run ends there, `Proven`. Without one it goes on where it
was: the second attempt only reads the first run's vertex classes and writes nothing it uses, so the result has the same bits as without the pause. The next pause comes after eight times as many comparisons. The answer of a pause is accepted by the
test of A.13 alone, so nothing new has to be proven. Runs that reach neither limit are unchanged.

**The paths.** The upper bound of A.13 is the length of a path from the vertex to one that got its path earlier. `TracePath` walks it again: the vertices keep the order in which they got their paths, and the walk from v ends at the first vertex with an
earlier place. The order falls strictly, so the chain ends at a source. The walk is the same function with the same input as in the check, so it finds the same points, and the sum of the lengths is the number the check rounded up.

*A point p in a triangle t.* The walk starts at p instead of a vertex. A straight segment to a corner plus that corner's path is a path too and is taken where it is shorter. `Distance` is the length rounded up, so never below the true distance.
From below: a shortest path to p enters t for the last time at a point y of its edges (a corner, if t has a source), so d(p) = d(y) + |p - y|. By A.13 d(y) >= f(y) - slack for every y. With m the smallest f(y) + |p - y| over **all**
intervals on the three edges of t, d(p) >= m - slack. A path not longer than m + 1e-6 of the extent is therefore right within that limit and the slack, whichever way the walk went. A longer one is reported as `TraceFailed`, and `Distance` is then m.

**Paths that came back.** The walk goes to the point y of the surrounding edges with the smallest f(y) + |p - y|. An interval on an edge of triangle t whose paths come out of t has values that are reached through t, that is past p. Close to that edge such a
value plus |p - y| is as small as the right one, within the walk's tolerance of 1e-13, and the walk crossed the edge, came back and lost up to 4e-7 of the extent. Those intervals are left out, except at a vertex, where the way its value came does not matter.

**Where that rule is wrong.** Between needles lower than rounding an interval and its mirror image have the same values, and the one that is kept can name the wrong side. Then the rule leaves out the only way on. In the review of this section the walk took a
detour there (0.447 instead of 0.331), and the limit above did not notice, because m was taken without the left-out intervals too. Now m is taken over all of them. Where a walk does not come within 1e-13 of the least value, it is repeated over all
intervals, from a point also with each edge of t as the first one: up to 8 walks for a point and 2 for a vertex, whose path keeps the kind of walk it came from.

**Tested** (`PolyhedralGeodesicPauseTests`): tongues with known distances and paths to vertices and points in triangles; folded sheets of needles down to 1e-20 of the extent with a closed formula, points inside triangles, on edges and next to corners;
the reviewer's mesh; a pause at the first window of every run; pauses without a proof; the smallest scales; frames of `Similarity.All()`.

## A.21 Triangles without area (#3930)

**What such a triangle is.** Its corners a, b, m are on one line, m strictly between a and b. As a piece of the surface it is a segment: its edge ab lies on its edges am and mb, point on point. All it says is that whatever is glued to ab is glued to
am and mb. No path gets longer or shorter by it. An unfolding needs a triangle with a height, so the run refused such a mesh.

**Taking it out.** Let (b, a, d) be the neighbour at ab. The flip of ab replaces both triangles by (a, m, d) and (m, b, d), which is the neighbour cut from m to d. The union of points, the gluing and the metric are the same, so are all distances and
all shortest paths. At a border ab has no neighbour, and leaving the triangle out makes am and mb the border. If am and mb both have no neighbour, only a segment would be left, and the mesh stays refused.

*Two such triangles at one edge.* Where the neighbour has no area either, all four corners are on one line. The edge is flipped only where it is the longest of both triangles; else the neighbour goes first. So the two new triangles lie inside the
segment ab. Each step takes a triangle without area away, or replaces the longest edges of two of them by shorter ones out of finitely many segments between vertices, so it ends.

**What is decided exactly.** That three corners are on one line: the exact orientation test in the three planes of two axes, on coordinates scaled by a power of two. All others are never touched, also not a needle whose height is below rounding. Such a
needle, a triangle with two corners at one place, and a flip whose new edge exists already leave a triangle whose area is not surely positive. The run on the copy tests every triangle again and refuses, so a wrong flip could cost an answer, not make a
wrong one as long as the surface is the same.

**Result.** The run works on a copy of the mesh with the same vertex ids. Distances, sources and `MaxErrorBound` are those of the copy. The cut from m to d is no edge of the given mesh. A path that crosses it stays in the triangle (b, a, d), so that
point is left out, and the path is straight there. A point on am is named as a point on ab where the path's triangle has only ab. `Length` is added up again from the points. A point p in a triangle without area is one point of the
surface: it lies on ab and on one of am and mb. So the triangles without area that are glued to each other at p form a chain, and the point is looked up in the triangle with an area at an end of that chain, found by walking over these edges in the
given mesh. Its place in space alone does not decide: two such triangles can lie on one line and share only a piece of it, and beyond that piece the same place is two points of the surface. Meshes on which every triangle has an area take the same way as before, bit for bit.

**Tested** (`PolyhedralGeodesicFlatTriangleTests`): folded sheets with up to six more vertices on a column edge on both of its sides, against the straight line on the unrolled sheet, for every vertex and a point in every triangle; borders; the three planes; refused
cases; frames of `Similarity.All()`.
