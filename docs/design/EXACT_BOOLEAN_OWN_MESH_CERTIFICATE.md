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

## 5. After B1: the measured bound and the B2 design (2026-12-11)

### 5.1 Measurement (upper bound, runner, B1 on)

Probe (timers in `trace_open_winding`, never merged) on Thingi10K 55928 union, `--safe-rounding`, GitHub runner, 4 cores, two runs within 2 %: wall
196 s, `classification.open` 94.6 s (B1 alone: open 266.8 s to 128.4 s and wall 396 s to 257 s in the in-process A/B of the same session, hashes equal).
CPU time of the in-block steps: `carried_crossings` in steps whose carry then succeeds 91.1 s (17.9M steps) plus 31.9 s in replays (7.4M), `carry_bound`
of those 6.8 s; steps whose carry fails 59.7 s (2.9M), which B2 does not touch. So B2 can remove at most about 130 CPU-s: 17 % of wall at 4 busy
cores, 27 % at the 2.4 average cores of G8's profile. With the 79 % of pieces for which `G * diam(t)` is below the margin (G8, M2) the realistic bound is
13-21 % of wall (25-40 s of 196 s). Above the 10 % line set for B2, so it is built.

### 5.2 Idea

Today a step between two pieces p, q of one input triangle t that is not a safe surface edge runs `carried_crossings`: the exact count of M's triangles that
the segment c_p c_q crosses, then `carry_bound` for the margin. The count is the integer jump of w_M between the two pieces. Lever 1 already skips both across
the safe edges (an edge on no constraint curve). B2 removes the geometry across the remaining edges where the jump is known combinatorially:

- A non-safe edge e of t lies on the constraint curve of some partner triangles. Their meshes are known from the arrangement; the jump of w_M across e is the sum of
  signs of the M-partners of e (0 where no partner belongs to M, +-1 by the side of U's normal against the crossing direction, summed over stacked partners).
- The threshold of piece q is thr(ref) plus the signed jumps along a BFS tree of t's pieces from a reference piece r, valid while the margin of r covers
  `G(box t) * diam(t)` (the same Biot-Savart bound as `carry_bound`, taken once per triangle, not once per step). No step runs `carried_crossings`.

### 5.3 Proof obligations (for the exact review)

- Continuity: with G finite on the box of t, w_M is smooth on the box away from M's surface; inside t the only jumps are on M's intersection curves with t, which are
  edges of t's pieces. Pieces of one input triangle are connected across their edges, so the BFS tree reaches all of them.
- Jump rule: the sign of the jump over an M-partner U of an edge follows from the exact side tests the arrangement already has; a coplanar U, a contact at a vertex or
  an edge of t, and stacks (several M triangles on one edge) fall back to the current step. The rule must be proven for the front limit (the displaced point).
- Path independence: a non-tree edge must give the same jump; a mismatch is a bug, in verify mode a failure, in release the whole triangle falls back.
- Margin: the certificate uses `rem(r) > G * diam(t) * (1 + 1e-12)`; diam is rounded up as in `midpoint_to_centroid_bound`; the 2e-6 slack of master stays.
- Output: bit-identical to master wherever master's own evaluation is decided; where it is undecided (band up to 2e-6) the same accepted exception as levers 1 and 4,
  checked by verify mode with 0 mismatches above it.
- Determinism: each input triangle is traced serially in a fixed order inside its cluster; no new parallel path, no floating-point reduction across threads.

### 5.4 Open point before code

The arrangement keeps `ConstraintEdges` as a set of keys, not which input triangles produced an edge. The jump rule needs, per constraint edge of t, the M-partners
with their side; the first task of the build is to record that where the pieces of t are created (a per-edge list of partner ids), measure its memory on 55928
(15.1M pieces), and keep it out of the path when no open mesh uses the Antipodal path. If that costs more than the time it saves, B2 stops there.

### 5.5 Hand mutants planned (each needs a killing input)

Jump sign flipped; M-partner test removed (all partners counted); stacked partners counted once; coplanar fallback removed; contact fallback removed; margin
without the `G * diam(t)` term; diam factor 1; non-tree check removed; reference piece reused across triangles; verify mode compares thresholds only above 2e-6.
Inputs: a tilted open box with a partner through each case (coplanar, edge contact, vertex contact, stack of two M layers), the knot stand-in, `Similarity.All()`.
