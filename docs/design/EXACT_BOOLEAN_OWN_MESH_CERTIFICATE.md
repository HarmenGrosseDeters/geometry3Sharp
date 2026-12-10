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
