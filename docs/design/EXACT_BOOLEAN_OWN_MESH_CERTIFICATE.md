# Own-mesh open classification: footprint filter (B1) or per-triangle certificate (B2)?

Design note for #2409 (Thingi10K 55928, `classification.open`), written 2026-12-10. Input: G8's profile on `50d04c0e`
(#2409 comment 7590370026) and the outcome of approach A (below). Early region classification (R1) is G8's own PR and not
part of this note.

## 1. What the profile says

On 55928, 94.7 % of the trace CPU is own-mesh; `carried_crossings` is 76.1 % (14.26M in-block steps, 1.72B `CrossingGrid`
candidates, 3.42B `local_side` calls), degeneracy fallbacks (`fb_stepped_false`) 11.1 %. The other mesh costs 3.2 %.
Approach A (partner-free regions of the other mesh, built and measured 2026-12-10, bit-identical) is worth 3-5 %: parked.

## 2. The two levers

| | B1: segment-footprint candidates | B2: per-triangle certificate |
|---|---|---|
| What | `CrossingGrid` keeps a candidate U only if the 2D segment `U ∩ plane(t)` can meet the step box, instead of U's clipped 2D box | with G finite on the box of t and a reference margin above G * diam(t), every piece takes the threshold by one write; no steps, no replays |
| Output | bit-identical (same candidate set after the exact test; fallback to the box for near-parallel or coplanar U) | not bit-identical where master's own evaluation is undecided (band up to 2e-6, the exception set of levers 1 and 4); verify mode must show 0 mismatches above it |
| Upper bound on 55928 (G8, M3, M2) | 97.6 % of candidates removed: about 60-65 % of `open` (125-138 s) | 79.3 % of pieces have G * diam < 0.4: 22-25 % alone (47-53 s) |
| Together | 80-85 % (170-180 s) | |
| Exact code touched | `CrossingGrid` (candidate filter only, no new predicate) | `trace_open_winding`: new bound use, new exception set, determinism-ledger entries |
| Proof obligations | completeness of the padded footprint; raster covers it; near-parallel fallback; a `Degenerate` outcome needs contact | continuity lemma (finite G excludes piercing; contacts; stacks); rounding of the diam factor; path independence for non-tree edges; exception set |
| Risk | low: a filter, the exact test stays | medium: a new certificate and a new accepted exception |

## 3. Answer

B1 is the bigger lever per unit of effort and should go first: the larger upper bound (60-65 % against 22-25 %), bit
identical, a localized filter in one class, and the same hand-mutant style as earlier filters. B2 adds about 20 points on top
(80-85 % combined) but only after B1, because B2 removes the steps B1 makes cheap; its remaining value is the replays and
the 11 % degeneracy fallbacks, which B1 does not touch. Order: B1, re-measure on a runner, then decide on B2 with the
remaining share (G8's numbers say B1 leaves about 90 s of `open`, so B2 is still worth it for the 20 s goal; the owner has
declared 55928 a size exception, so neither has to reach 20 s).

## 4. B1 design sketch (for the PR that follows)

- In the local frame of t, rasterise each partner's segment `U ∩ plane(t)` (two exact-bounded points, padded by their error
  bound) instead of its clipped box; a query keeps U only if the padded segment meets the padded step box.
- Candidates that are near-parallel to t or coplanar keep the box test (no footprint).
- Hand mutants for the review: footprint pad removed, parallel fallback removed, raster cell range off by one, step box
  pad removed, coplanar candidates dropped. Each needs an input that kills it (a partner whose segment just touches the
  box; a near-parallel partner; a coplanar partner).
- Tests: hash identity on the existing traced tests and the knot stand-in, candidate count drops, invariance over
  `Similarity.All()`, serial equals parallel.
- Benchmark: `BooleanComparison profile` on the knot stand-in (`knot --shift`) locally; 55928 and 1087141 on a runner, alternating
  A/B in one process.

## 5. After B1: the measured bound and the B2 design (2026-12-11, revised after the Opus cross-check of #2583)

### 5.1 Measurement (upper bound, runner, B1 on)

Probe (timers in `trace_open_winding`, never merged) on Thingi10K 55928 union, `--safe-rounding`, GitHub runner, 4 cores, two runs within 2 %: wall
196 s, `classification.open` 94.6 s (B1 alone: open 266.8 s to 128.4 s and wall 396 s to 257 s in the in-process A/B of the same session, hashes equal).
CPU time of the in-block steps: `carried_crossings` in steps whose carry then succeeds 91.1 s (17.9M steps) plus 31.9 s in replays (7.4M), `carry_bound`
of those 6.8 s; steps whose carry fails 59.7 s (2.9M), which B2 does not touch.

Replay policy (review item 5): a cross step out of a B2 triangle needs chi, which holds the pierce term N(p, q, R) and cannot come from the jumps. B2 writes thr
only; pieces keep lazy chi and the replays stay. So the removable part is the non-replay steps and their `carry_bound`: 91.1 + 6.8 = about 98 CPU-s, not 130.
That is 12 % of wall at 4 busy cores and 21 % at the 2.4 average cores of G8's profile; with the 79 % of pieces for which `G * diam(t)` is below the margin
(G8, M2) the realistic bound is 10-16 % (20-31 s of 196 s). If the replays could be dropped too (neighbouring blocks take their own reference) the bound
would be 13-21 %, at the price of more direct evaluations; not planned. The bound is at the line set for B2 (10 %), so the build has the measured stop rules of 5.6.

### 5.2 Idea and scope

Today a step between two pieces p, q of one input triangle t that is not a safe surface edge runs `carried_crossings`: the exact count of M's triangles that
the segment c_p c_q crosses, then `carry_bound` for the margin. The count is the integer jump of w_M between the two pieces. Lever 1 already skips both across
the safe edges (an edge on no constraint curve). B2 removes the geometry across the remaining edges where the jump is known combinatorially:

- Scope: steps inside one input triangle t only. Cross steps (T5) and L1 per-patch pieces are unchanged. An own-mesh t that touches M's boundary has infinite G
  (box margin 1e-3) and is excluded automatically.
- A non-safe edge e of t lies on the constraint curve of its partner triangles: the triangles U whose intersection with t contains e. The jump of w_M across e is the
  sum of signs over the M-partners of e (0 where none belongs to M, +-1 by the side of U's normal against the crossing direction). Transversal stacks (two M triangles
  meeting in a line inside t) are summed, which is correct; coplanar stacks (t lies in a stack, `stack[q] != null`) fall back (5.3).
- Partners are recorded per edge when the constraint segment is created (the pair that produced it), not derived later from a plane test: a U whose plane contains e
  but whose triangle stops short of e must not count.
- The reference is the first piece of t that has thr and `rem > 0`, whether evaluated by `direct_reference` or carried in by T5; a triangle without such a piece
  falls back entirely. The threshold of piece q is thr(ref) plus the signed jumps along a BFS tree of t's pieces from the reference, valid while
  `rem(ref) > G(box t) * diam(t) * (1 + 1e-12)` (the Biot-Savart bound of `carry_bound`, taken once per triangle).
- B2 builds its own adjacency within t: each interior edge of t's triangulation has exactly two pieces of t. The cluster's `adj` is not used: it keeps the first piece
  per edge key, and on a constraint edge a piece of the partner triangle in the same cluster can come first, so two pieces of t then both link to the partner's piece.

### 5.3 Proof obligations (for the exact review)

- Continuity: with G finite on the box of t, w_M is smooth on the box away from M's surface and jumps by +-1 across each transversal sheet; the Biot-Savart field is
  curl-free on a loop that does not link the boundary, so the integer jump sum between two front points is path independent, and w(q) - w(r) = J + integral of B dl
  along the straight segment, bounded by G * diam(t).
- Front limit: the lemma is written for points displaced by eps * n_t, eps to 0, inside the padded box(t). Once contact (next item) is excluded, the interior of e lies
  in the relative interior of U, so the displaced path near the midpoint of e crosses U and the jump is exactly the sign.
- Contact fallback by U's corners: a partner U with any corner exactly on plane(t) (orient3d == 0) sends the whole triangle to the fallback. Reason: an M edge E in
  plane(t) inside t with U, U' on opposite sides of t is crossed once by the front path (jump +-1), with both in front (ridge) or both behind the net jump is 0; the per-partner
  sum would give +-2 or 0. Coplanar U, and a stack with `stack[q] != null`, also fall back. Contacts at a vertex or edge of t are covered by the same exact tests.
- Path independence in code: a non-tree edge must give the same jump; a mismatch is a bug (a failure in verify mode); in release the triangle falls back.
- Margin: `rem(ref) > G * diam(t) * (1 + 1e-12)`; diam rounded up as in `midpoint_to_centroid_bound` (Factor(14)); the 2e-6 slack of master stays.
- Output: bit-identical to master wherever master's own evaluation is decided; where it is undecided (band up to 2e-6) the same accepted exception as levers 1 and 4,
  checked by verify mode with 0 mismatches above it.
- Determinism: each input triangle is traced serially in a fixed order inside its cluster; no new parallel path, no floating-point reduction across threads.

### 5.4 Per-edge partner data: two options, cost both first

(a) Record the partner ids per constraint edge where the pieces of t are created. (b) Without per-edge storage: per input triangle, the M-partners from the arrangement's
pair list, matched to edges by an exact containment test when B2 runs. Step 1 of the build measures both on 55928 (15.1M pieces) before choosing; the choice and its
numbers go into the PR.

### 5.5 Hand mutants planned (each needs a killing input)

Jump sign flipped (input: a single transversal partner; a symmetric pair hides it); M-partner test removed (all partners counted); stacked partners counted once;
coplanar fallback removed; contact tested only on t's corners (fixture: M edge in plane(t) inside t, three variants: pass-through, front ridge, back ridge);
partner by plane only (U's plane passes through e, U stops short of it); cluster `adj` reused (a cluster where the partner's block precedes t's block);
reference with `rem <= 0` accepted; G taken on the reference piece's box instead of box(t); margin without the `G * diam(t)` term; diam factor 1; 2e-6 slack dropped
from the certificate; non-tree check removed; reference piece reused across triangles; verify mode compares thresholds only above 2e-6.
Other inputs: a tilted open box with a partner through each case (edge contact, vertex contact, stack of two M layers), the knot stand-in, `Similarity.All()`.

### 5.6 Stop rules (measured, 55928 on a runner, `--safe-rounding`, in-process A/B, two runs)

- After build step 1 (partner data only, no use): stop if the peak working set grows by more than **10 %** (owner 2026-12-11), or if
  building the partner lists costs more than 10 % of the remaining bound (about 3 s CPU).
- After step 2 (B2 in `trace_open_winding`): stop if the measured wall gain is below the line set for B2 (10 % of wall, same machine and A/B), or any hash differs
  from master outside the accepted exception set.

### 5.7 Build step 1 measured (2026-12-11): B2 stops at the memory rule

Step 1 recorded, per input triangle with constraint edges, the same-mesh partner triangles of every constraint edge (probe branch, not merged; `RecordEdgePartners`,
default off). Two variants, Thingi10K union, `--safe-rounding`, GitHub runner, separate processes (peak working set cannot be read from an in-process A/B), output hashes equal.

| Variant | Case | Peak working set master (median, range) | with partner data | Triangulation phase | Pairs |
|---|---|---|---|---|---|
| Dictionary per triangle, all partners | 55928 (2 runs per side, no pairing) | 4.76 and 6.02 GB | 6.87 and 6.85 GB (+14 % against the higher master run, +27 % against the mean of both; the master runs themselves differ by 26 %) | +4.4 s wall | |
| | 1087141 (2 runs per side) | 6.40 and 6.42 GB | 7.19 and 7.27 GB (+12 % and +13 %, run against run) | +0.04 s | |
| Flat sorted arrays, same-mesh partners (12 B per pair) | 55928 (5 runs per side, alternating) | 5051 MB (4938-5083) | 6223 MB (5883-6309): **+23 %** | 49.96 s to 50.12 s (+0.16 s) | 7.71M (92 MB, 1.8 % of the peak) |
| | 1087141 (5 runs per side) | 6374 MB (6285-6422) | 6454 MB (6418-6490): +1.3 % | 0.154 s to 0.161 s | 4564 |

Result against the stop rules of 5.6: the build time is far below the 3 s CPU limit, but on 55928 the peak working set grows by +23 % against the 10 % cap, although
the partner data itself is 1.8 % of the peak. The growth is therefore not the data but what building and holding it does to the GC heap (per-triangle temporary lists, many
small long-lived arrays promoted to gen2); a further variant (one global array filled in a counting pass) was not built. Decision: B2 stops here (owner's rule of 2026-12-11).
The upper bound of 10-16 % of wall (5.1) stays the value of the idea if per-edge partner data ever becomes available for free in the arrangement.
