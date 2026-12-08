# Rounding at hub vertices: the added side and the pair-test budget (#1630, options O3 and (b))

An options note for the owner (coordinator decision 2026-12-07, after lever O2, #2372). It covers two decisions that belong
together:
- **O3:** how the rounding's evaluations stop testing the added triangles against every wedge of a hub's star;
- **(b):** whether the effort budget `MaxPairTests` keeps counting box neighbours or counts the pair tests actually made.

A linear rounding on fan caps needs both.

## 1. Where the time is after O2

`MeshRoundingRepair.improves` judges an edit by the intersections before (the removed triangles, "old side") and after (the
added triangles, "new side"). O2 reads the old side from maintained partner lists. The new side still tests every added
triangle against all its box neighbours, and every neighbour is counted into `pairTests`, which the budget compares with
`MaxPairTests` (5M by default, RC4a).

Measured on the #1630 union (capped cylinder with its 2-ulp shift, n slices), linux, 4 cores, Release, with a local probe:

| n | new-side box neighbours | of them sharing a vertex id with the added triangle | pair tests counted (both sides) |
|---:|---:|---:|---:|
| 480 | 206,444 | 192,094 (93 %) | 596,528 |
| 1920 | 2,667,996 | 2,611,458 (98 %) | 7,456,019 |

- Every rim collapse adds a cap wedge, whose box contains the hub and so meets all n wedges of the cap. The two caps share the
  hub vertex in the result: no neighbour shares only a position (0 in both rows).
- At n = 1920 the new side is about 550 ms of the 713 ms rounding (PR #2372). About 90 ms of that is the box enumeration
  (`near`), the rest the pair tests.

## 2. The budget stops the #1630 union from n = 2400 on

The pair tests counted grow as n^2, so the default budget is reached. `Compute()` still reports `Success`, but
`RoundingClean` is false and the result keeps degenerate triangles. The same inputs with the budget raised to 100M:

| n | budget | clean | result triangles (expected 4n) | evaluations | pair tests counted | rounding ms |
|---:|---:|---|---:|---:|---:|---:|
| 2400 | 5M | no (2 degenerate) | 9,602 | 4,806 | 7,106,780 | 834-1,920 |
| 2400 | 100M | yes | 9,600 | 4,806 | 11,453,199 | 1,166 |
| 2880 | 5M | no (2 degenerate) | 11,522 | 5,766 | 10,025,194 | 930-1,069 |
| 2880 | 100M | yes | 11,520 | 5,766 | 16,277,693 | 1,545 |
| 3840 | 5M | no (6,430 degenerate) | 21,790 | 4,472 | 5,004,499 | 572-618 |
| 3840 | 100M | yes | 15,360 | 7,686 | 28,447,225 | 2,150 |

- The budget does what it is for: it bounds the time.
- The counted pair tests are not exact tests. Since O2, 0 of the old side's counted neighbours are tested. On the new side,
  98 % are hub wedges that a star test (section 3) would settle without an exact test.
- The stop is therefore reached by a count of work that is mostly not done.

## 3. O3: the star test for hub-sharing neighbours

The building block exists: `MeshStarIntersections` (#2230, [SELF_JOIN_STARS.md](SELF_JOIN_STARS.md)) proves that two triangles
sharing a vertex v meet beyond v only if the azimuth ranges of their wedges around an axis through v overlap. The ranges are
computed in double with a derived error bound, so there is no false negative (section 5 there; the bound is pinned by
`Bound_FollowsTheDerivation`). The proof holds for **any** fixed axis: the axis only affects how many pairs remain
candidates. The rounding's `intersects` compares canonical ids (equal positions). A pair that shares a raw vertex id also shares
it canonically, and a second shared position puts a common ray into both ranges, so the pair stays a candidate.

**O3a: a filter on the enumerated neighbours** (identical output, budget unchanged).
- In the new loop of `improves`, a box neighbour u that shares a vertex id h with the added triangle t, where h has at least
  `HubDegree` (64) triangles, is tested only if the azimuth ranges of t and u around h overlap. Otherwise it is not intersecting,
  as the exact test would say.
- The ranges come from `MeshStarIntersections.azimuth`, with a fixed axis per hub taken at the start of `Apply` (the star's
  area-weighted normal then). They are cached per current triangle and dropped by `mark_dirty`; the added triangle's range is
  computed with the proposed positions.
- A wide triangle (section 5 there) is tested as before.
- Output identical: the same answers, the same `pairTests` (the neighbours are still counted).
- Upper bound at n = 1920: the new side's exact tests on hub wedges, about 450 ms of the 713 ms, become two range
  comparisons each. The enumeration (about 90 ms) stays.
- Still quadratic, with a small constant. From n = 2400 on the budget still stops the union, as in section 2.
- Size: S-M, about 120 library lines. It reuses a reviewed bound, so the exact review covers the use (raw against canonical
  ids, the proposed position, the cache), not the derivation.

**O3b: a star index instead of the box enumeration** (linear; needs (b)).
- The triangles of a hub's star leave the box tree. They are kept per hub in an interval structure of their azimuth ranges
  (sorted, with a pending list and a rebuild cadence like the changed-triangle tree).
- `near` for a triangle at the hub returns the star candidates whose ranges overlap, plus the box neighbours outside the star.
  For a box query that does not come from the hub, the star is queried by its triangles' boxes: one box tree per star, so its
  O(d) triangles are not visited unless their boxes overlap.
- The old side (O2) already reads partners. With (b) its counted work is the partner reads, not the neighbours.
- Per evaluation O(log d + candidates). The #1630 rounding becomes linear in n.
- Upper bound at n = 1920: the remaining enumeration of both sides (about 180 ms) plus the hub tests. Rounding would go from
  713 ms to the order of the other phases' per-element cost: about 60-120 ms, against the lower bound of 8-15 ms (#1630).
- Size: M-L, about 300-400 library lines (`near`, the dirty and pending logic, the two trees), an exact review, and the
  shared index with `MeshRepairMetrics`' stars (one structure for both, as #2230 section 8 proposes).
- Without (b), O3b cannot remove the enumeration: the budget still needs the neighbour count, which is the enumeration.

## 4. (b): what the budget counts

RC4a (owner 2026-11-17) defines `MaxPairTests` as the effort limit in "exact triangle pair tests"; the code counts box
neighbours.
- **(b1) Count the exact tests made.** The old side counts nothing (partner reads) or its tests (the loop, when the lists
  are unknown). The new side counts the neighbours it tests: with O3a/O3b, the star candidates and the non-star neighbours.
- **(b2) As (b1), plus the enumerated neighbours divided by 16.** It keeps a bound on the time spent enumerating without
  testing: an input whose cost is the enumeration itself still reaches the limit.

What changes:
- Output changes only where the budget is reached. The stop comes later (fewer counted), so more edits are evaluated and the
  result is cleaner or equal. Where the budget is not reached, the output is identical.
- With (b1) and O3a, the #1630 union from section 2 counts roughly the star candidates (about 2-4 per added triangle) and
  the few non-star neighbours. That is about 3-6 per evaluation, so the default budget is not reached at n = 3840: the
  results of the 100M rows in section 2, at O3a's speed.
- With (b2), the enumeration adds n/16 per evaluation: about 0.9M at n = 3840, so it also passes. A union 4x larger would
  reach the limit again, by the enumeration.
- On the abc-chained and Thingi10K sets whose stops RC4a was measured on, the counted work falls by the part of the neighbours
  that are not tested. Not measured here: which of those stops come from the pair tests (`StoppedByPairTests`) and which from
  `maxEvaluations`. Only the former can move. That needs a measurement before the decision: the reference set with (b1) and
  (b2), each stop listed with its cause, the time and the result.
- Docs: `MaxPairTests` and `RoundingMaxPairTests` summaries; `docs/UPSTREAM_CHANGES.md` one line; RC4a's note.

## 5. Options for the owner

| option | output | #1630 at n = 1920 (rounding) | n >= 2400 | size |
|---|---|---|---|---|
| nothing more (O2 only) | - | 713 ms | stops, not clean | - |
| O3a | identical | about 260-300 ms (upper bound) | stops, not clean | S-M |
| O3a + (b1) or (b2) | identical below the budget; cleaner where it was reached | about 260-300 ms | clean (b1 to n = 3840 at least; b2 likewise, then the enumeration limits again) | S-M plus the budget measurement |
| O3b + (b1) | as above | about 60-120 ms (upper bound) | clean, linear | M-L |

**Recommendation:** O3a now. It is identical, so it needs no decision, and it covers most of the remaining time. Then (b2)
after the reference-set measurement of section 4, which fixes the not-clean results from n = 2400 on with a bounded
enumeration. O3b only if the #1630 phase bound (8-15 ms) or an input beyond n = 10k needs it.

## 6. Prior art

- The star test and its bound are this library's (#2230, SELF_JOIN_STARS.md); the azimuth sweep is the plane sweep of
  Shamos and Hoey 1976 on the circle of directions.
- Adjacency culling in collision detection: Volino and Magnenat-Thalmann 1994 (normal cones over surface regions); Curtis,
  Tamstorf and Manocha 2008 (representative triangles); Tang, Curtis, Yoon and Manocha 2009 (ICCD, connectivity-based
  culling of adjacent pairs). Each avoids testing pairs that share mesh features by local geometric arguments, as the star
  test does.
- Papers only; no code was read.

## 7. O3b: the design (coordinator decision 2026-12-07: go, under the identity condition)

The state before O3b:
- O2 (#2372) reads the old side from partner lists;
- O3a (#2385) filters the new side's hub pairs;
- O3c reads the added triangles' hub pairs from the star test.

All three keep `pairTests` equal to the old code's count of box neighbours (`near_count`). The enumeration that counts them is
what is left: 7.5M neighbours at n = 1920 and 111M at n = 7680, about 1.9 n^2.

### 7.1 Identity: the count without the enumeration

`near_count(q)` counts the current triangles whose closed box overlaps q. Let q be the box of a triangle t (current, or added
with its proposed corners), and let h be a corner of t at the same position for t and for the mesh: not moved, or "moved" to
its own position.
- Every current triangle x incident to h has h's position in its box, and so does q. So x overlaps q, whatever else.
- Hence, with H(t) the set of such corners of t that are hubs:

  `near_count(q) = |∪_{h in H(t)} star(h)| + |{x not incident to any h in H(t) : box(x) overlaps q}|`

- The first term is exact from counters: |star(h)| for each h, minus the triangles incident to two corners of H(t). Those
  are the at most 2 triangles at an edge of t, found from the mesh.
- The second term is a box query over the triangles outside those stars (7.3).

The count is the old count by construction, so `pairTests`, the stop of the budget, every evaluation and the output are
unchanged.

The exact tests made do not change either:
- The new side tests, of the star triangles, exactly the pairs O3a does not filter: the candidates of the range index (7.2).
- It tests the outside hits as before.
- The added pairs are O3c's.

### 7.2 The per-hub structure

- **Hubs.** Fixed at the start of each `Apply`: vertices with at least `HubDegree` (64) triangles. A hub stays one for the
  whole Apply, whatever its degree becomes. Correctness does not depend on the degree; it only gates the overhead.
- **Counters.** `starCount[h]`, the number of current triangles incident to h, kept by the hooks that already exist:
  - an appended or changed triangle comes with `mark_dirty`, a removed one with `remove_triangle`;
  - a triangle id carries the hubs it was counted at, so a change removes the old incidences and adds the new.
- **Range index.**
  - Per hub, the azimuth ranges of its incident triangles: `MeshStarIntersections.WedgeInterval` in the hub's axis, fixed at
    its first use in the Apply, as in O3a.
  - Stored in B buckets over [-π - 0.1, 3π + 0.1] (B = 256 per hub; a range enters every bucket it covers; a wide triangle
    goes to a separate always-candidate list).
  - Insert and delete cost the buckets covered: a fan wedge covers 1-2.
  - A query for t's range returns the triangles of the buckets it covers, deduplicated by a stamp per triangle. These are a
    superset of O3a's candidates; each is then checked with `IntervalsOverlap`, as O3a does.
- **Box trees.** The triangles not incident to any hub stay in the main structure: the box tree, the changed-triangle tree
  and the pending scan, unchanged. The triangles incident to a hub (and assigned to their smallest hub) go into a per-hub
  copy of the same structure, so that a query that does not come from that hub still finds them by box. The full pair
  searches (`intersecting_pairs_all`, `_of_changed`) keep their own full tree, as now, so their results are unchanged.

### 7.3 Queries

- **`near` and `near_count` for a query from t** (both sides of `improves`, O2's count, O3a/O3c's tests):
  1. H(t) as in 7.1. With no hub corner, the query is today's, on the main structure plus every hub structure whose bounds
     meet q.
  2. The count: the counters of 7.1, plus the hits of the main structure and of the hub structures that meet q, excluding
     triangles incident to a corner in H(t), which the counters already have.
  3. The enumeration (new side only): the same outside hits, plus the range-index candidates of each h in H(t).
- **The old side** needs only the count (O2 reads the lists).

Per evaluation: O(|H(t)| log d + range candidates + outside hits), against O(d) now. On #1630, d is the cap's degree, the
range candidates are about 3-4 per added triangle, and the outside hits are the wall triangles at the rim (about 6-12).

### 7.4 Test-only cross-check and tests

- With `CheckOnThisThread`, on every evaluation:
  - the count is compared with today's `near_count`, run on the full trees, which stay;
  - the new side's tested set is compared with the old code's tested set minus the O3a- and O3c-filtered pairs.

  A mismatch throws.
- **Tests:** as for O2 and O3a:
  - identity at n = 240 / 480 / 960, plus a non-fan case;
  - checked runs;
  - the budget stop pinned;
  - `Similarity.All` with the 2^k bits;
  - Compute twice;
  - a caller edit between two Apply calls (the counters and indexes reset);
  - direct tests of the counters and the bucket index on constructed fans: two hub corners in one triangle, a hub moved by
    the edit, a wide wedge, a range across the cut;
  - hand mutants for each update path.

### 7.5 Upper bound and scaling

- **n = 1920.** Rounding is about 530 ms on master + O2 + O3a; the enumeration and its per-hit overhead are about 180 ms of
  it, and O3c takes about 90 ms more of the added pairs. Upper bound with O3b: about 150-250 ms (the edits, `improves`' other
  work, the full pair searches, the bookkeeping of the new structures).
- **Scaling.** Linear in n: the per-evaluation work no longer depends on d, and there are 2n + 6 evaluations. Estimated
  0.6-1.0 s at n = 7680, against 4.6 s with O3c alone (budget raised) and a not-clean stop by today's budget.
- **The lower bound** of the phase (8-15 ms at n = 1920) stays out of reach: every evaluation still runs the exact predicates
  of its edit.
- **Size:** about 350-450 library lines (the counters, the bucket index, the per-hub structures, the query split, the
  cross-check), Tier L, exact review.

### 7.6 Outcome (2026-12-08): what was built, and the rest parked

Only part of the design of 7.1-7.5 was built:
- **#2407 (option (A) of the owner, 2026-12-08):** a query from an added triangle with a hub corner tests its neighbours in
  ascending id. The effort, which since #2380 (b2) counts the exact tests made, then no longer depends on the search order.
- **#2412 (O3b step 1):** the hub contraction in one query per evaluation. The upper-bound check before it found 83 % of the
  new side's enumerated neighbours at 3840 slices in the 2 evaluations of the hub contraction. The added triangles at the
  kept hub share one box query, |star(h)| is counted, and only the star triangles the filter may not take are listed. The
  run is identical, counts included. Rounding at 7680 slices: 5382 to 3121 ms (min, interleaved, -42 %); the boolean end
  to end: 9.58 to 8.45 s.

The persistent per-hub structure of 7.2 was not built. Profile of #2412's code (per-query time by kind, two warm runs):

| n | total ms | rounding ms | batched queries (neighbours listed, ms) | hub queries of small evaluations (neighbours, ms) | other queries (neighbours, ms) |
|---:|---:|---:|---|---|---|
| 3840 | 2800-2846 | 1399-1533 | 3,840 (7.4M, 129-197) | 1,310 (2.55M, 164-290) | 28,032 (0.49M, 223-273) |
| 7680 | 6178-6930 | 3771-4515 | 7,680 (29.6M, 589-824) | 2,596 (10.0M, 768-806) | 55,388 (0.96M, 463-501) |

Two levers are left, each worth at most 12-13 % end to end at 7680 slices:
- **Step 1b, about 0.6-0.8 s at 7680:** the batched queries still list the removed star of the contracted hub. Its triangles
  are not at the kept hub, so they sit in the rest, and about half of their boxes overlap each added box. They are counted
  correctly and then skipped as removed. Leaving them out of the listing needs their overlap count without enumerating them.
  For instance: all of them where box(t) holds the contracted vertex's position, the others enumerated.
- **Step 2, about 0.8 s at 7680:** the hub queries of the small evaluations (the wedge collapses beside a hub) still return
  the whole star. That is the persistent per-hub index of 7.2.

A further 2.5 s of the rounding at 7680 lies outside the new side's queries (the old side, commits, passes, tree rebuilds).

**Parked** (coordinator, 2026-12-08). Reopen only if fan caps beyond 7680 slices matter; then step 1b first, and a profile of
the 2.5 s. The Thingi10K lists and the reference set never reach these sizes.
