# Levers for the inputs where the rounding stops at its budget (B2, 2026-12-08)

The owner asked for a comparison of the remaining levers for the inputs where `MeshRoundingRepair` stops at its pair-test
budget: the fan caps of #1630 and Thingi10K 42327 with its rotated copy (#1047). This is measurement and analysis only, with
no library code. Each lever is given with:
- what it fixes, and on which inputs;
- an upper bound;
- its effort and risk;
- whether it changes output.

The ranked recommendation is in section 5.

## 1. What stops, and why

### The #1630 fans (master after #2412/#2415, 4 cores, here)

Measured with `BooleanComparison budget-stops` and `defect-clusters`.

| slices (triangles per input) | budget | O3c | stopped | clean | evaluations | pair tests counted | exact tests made | rounding ms |
|---|---:|---|---|---|---:|---:|---:|---:|
| 3840 (15,360) | 5M | on (default) | - | yes | 7,686 | 2,196,677 | 417,832 | 1,429 |
| 7680 (30,720) | 5M | on | - | yes | 15,366 | 7,766,743 | 828,360 | 4,011 |
| 7680 | 5M | off | pair tests | no | 15,366 | 12,336,820 | 8,168,518 | 3,682 |
| 15360 (61,440) | 5M | on | pair tests | no | 20,919 | 6,145,227 | 1,010,939 | 6,350 |
| 15360 | 100M | on | - | yes | 30,726 | 29,016,259 | 1,615,944 | 12,863 |

- **3840 and 7680 slices.** The fans no longer stop since O3c (#2394): the #1630 union is clean at both sizes.
- **15360 slices: the count, not the tests.** The fans first stop there, at the default budget. At the stop, only 1.0M of the 6.1M counted are exact tests. The rest is the enumeration term of the (b2) count: the box neighbours / 16, about 40M star-filtered neighbours and more.
- **The defects at that stop** (`defect-clusters fans:15360 union 5000000`): 19,616 degenerate triangles, no intersection, in 7 clusters. 4 of the clusters hold 19,592 triangles at about 4,900 vertices each: the four cap fans. The other 3 are 2 clusters of 4-5 vertices and 1 of 16-20.
- **Exact tests are 2-4 % of the fans' rounding time.** The cost per test is about 156 ns: the O3c off/on difference at 7680 slices and a 100M budget is 2.3 s for 14.7M tests. The time is the hub enumeration (the star-filtered pairs and the hub-batch lists: 29.5M at 7680, 118M at 15360), the commits and the tree rebuilds (section 6.1).

### 42327 with its rotated copy (#1047)

Measured by G1 (comment 7507573966; the #2402 data): master after #2402, 4 cores, Windows.

| op | budget | defects left M (initial) | evaluations | edits | exact tests | rounding ms |
|---|---|---:|---:|---:|---:|---:|
| union | ×1 (13.0M) | 105,123 (130,055) | 15,099 | 2,089 | 11.9M | 5,414 quiet |
| union | ×4 | 89,627 | 88,470 | 4,229 | 48.2M | 41,057 |
| union | ×16 | 44,482 | 372,488 | 11,888 | 193.4M | 163,921 (about 105 s CPU) |
| difference | ×1 (5.0M) | 18,194 (25,676) | 13,636 | 1,087 | 4.6M | 2,373 quiet |
| difference | ×16 | 1,333 | 173,143 | 4,183 | 74.4M | 39,076 |

- **Exact tests are about all of the rounding's CPU time here:** at ×16, 93 % of the counted budget, at about 1.8M per second on one core.
- **About 430-519 exact tests per evaluation, and 31-41 evaluations per accepted edit.** So about 97 % of the evaluations are rejections.
- **Union** would need about 330-450M tests to reach M = 0 (170-250 s on one core), and its drift is close to the bound.
- **Difference** would need about 85-100M tests (about 50 s).
- **The hosted run at ×1.** `defect-clusters` (#2436) with the counters of #2439: certify-thingi run 48125009429, master after #2439, 2-core hosted runner. Both operations stop on the pair-test count.

  | op | evaluations | exact tests | defects left (intersections / degenerate) | defect triangles | clusters | largest cluster (vertices, triangles) | rounding ms | total ms |
  |---|---:|---:|---|---:|---:|---|---:|---:|
  | union | 16,648 | 11,992,742 | 103,813 / 816 | 43,463 | 16 | 24,474, 41,408 | 3,702 | 11,445 |
  | difference | 15,340 | 4,594,802 | 17,290 / 399 | 7,960 | 21 | 4,016, 6,677 | 1,730 | 10,752 |

### How an evaluation decides (code reading, `MeshRoundingRepair.improves`)

- **The rule.** An edit is accepted when it adds no defect and removes one. The removed triangles' intersections `oldI` are read from the partner lists.
- **Testing the added triangles.** Each added triangle is tested against its box neighbours. The evaluation is rejected as soon as `++newI > oldI`.
- **The cost of a rejection.** It makes at least `oldI + 1` exact tests, plus every non-intersecting neighbour tested before them. In a dense cluster `oldI` is large, and the neighbours are tested in tree order, or in ascending id at a hub (#2407).
- **What fixes the decision.** Accept or reject depends only on the final count, not on the order. An accepted edit tests every neighbour anyway.

## 2. Levers 1 and 2

### Lever 1: deterministic parallel exact pair tests

**What it fixes.** The time of the exact tests, but only where they are the time: 42327, not the fans (2-4 % there). It changes no count and no result: the same evaluations, the same tests, the same stop, so the same output, and no owner decision.

**Upper bound.** It speeds up only the share of the rounding that is exact tests (about 100 % on 42327). At the default budget (×1), 42327 is not above 20 s on the hosted run (union 11.4 s total, rounding 3.7 s), so lever 1 matters only for a raised budget, that is for a clean result.

| input | 1 core | 4 cores | 2 cores (hosted) | 12 cores |
|---|---:|---:|---:|---:|
| 42327 union, clean (330-450M tests) | 170-250 s | 45-60 s | | 15-21 s |
| 42327 difference, clean (85-100M tests) | about 50 s | about 13 s | about 25 s | |

These are perfect-scaling figures, so the union at 4 cores stays above 20 s even then. At the default budget (×1), 42327's rounding is 2.4-5.4 s. Lever 1 makes it faster but no cleaner, because the stop is a count.

**Effort.** About 300-500 lines and 1-2 weeks.

**Risk.**
- **The count has to stay the same.** It counts the exact tests made in order up to the rejection. A parallel batch tests beyond the first `oldI + 1` intersections, so its count must be the prefix a serial run would have made, and the extra tests are wasted work. With about 97 % of evaluations rejected, that waste can eat the gain unless batches are small.
- **No useful parallel grain inside an evaluation.** Each holds about 500 tests of about 0.55 µs: a few hundred µs per evaluation. That is close to the overhead of a parallel dispatch.
- **Parallelism across evaluations is not possible.** Each depends on the commit of the one before.
- **Review.** `MeshRoundingRepair` is outside the exact-file list, but its tests use exact predicates, so a parallel loop needs the determinism review of the exact rules.

**Changes output.** No.

### Lever 2: region-at-once retriangulation (owner topic; described, not designed)

**What it is.** Replace a whole defect cluster at once, instead of up to 41 local evaluations per accepted edit:
- cut out the region around the cluster;
- rebuild it from the exact arrangement's surface, with float vertices chosen for the whole region together;
- check the region against its surroundings in one pass.

This is the direction of Valque and Lazard 2025: move the vertices of a region and resolve it again, keeping floats.

**What it fixes.** Cleanness on the dense clusters (42327) and on the whole-fan clusters (#1630 beyond 7680 slices), where a sequence of local edits makes slow progress: 31-41 evaluations per edit and drift near the bound. It would also remove most of the exact tests, because a region is checked once.

**Upper bound.** Not measurable from the counters. A region's work is its own arrangement and one check, linear in its size, against about 900 box neighbours per evaluation now (R7 of BOOLEAN_PHASE_BOUNDS.md).

**Effort.** Weeks: a new stage with its own exact review. The open questions:
- the region's boundary must stay fixed;
- a region may contain a handle;
- what to do when no float solution exists in the region.

**Risk.** High: new exact code, a new failure mode, and its own tests and mutants.

**Changes output.** Yes, everywhere it runs: the owner decides.

## 3. Lever 3: rounding a cluster as a joint labelling

[CLUSTER_ROUNDING_AS_LABELING_2026-12.md](https://github.com/HarmenGrosseDeters/geometry3Sharp/blob/f30fc4b172493fbbe0a9ee4e6cbbd556a96aa0eb/docs/research/CLUSTER_ROUNDING_AS_LABELING_2026-12.md) treats a cluster's vertices as variables with candidate float positions, solved jointly by tree decomposition or ILP. That is feasible for about 5-15 vertices.

**What it fixes.** Clusters that local moves cannot fix but a joint move of 3-5 vertices can. It cannot fix the fans: their clusters are whole cap fans of about 4,900 vertices.

**It cannot fix 42327 either** (the hosted run of section 1, at ×1):

| op | defect triangles | in clusters of ≤ 15 vertices | in the largest cluster |
|---|---:|---:|---:|
| union | 43,463 | 32 (0.07 %, 10 clusters) | 41,408 (95 %, 24,474 vertices) |
| difference | 7,960 | 75 (0.9 %, 14 clusters) | 6,677 (84 %, 4,016 vertices) |

The defects are one dense region, not many small clusters.

**Effort.** About 2-3 weeks (a solver, candidates, the check of a joint solution).

**Risk.** Medium:
- the candidate positions must stay within the drift bound;
- the solver's time per cluster needs a bound;
- the result depends on the solver, which must be deterministic.

**Changes output.** Yes, where it runs: the owner decides.

## 4. Lever 4: the literature and library check

### 4a. The old partners first (witness ordering)

**The idea.** In `improves`, test each added triangle first against the old intersecting partners of the triangles it replaces (the partner lists already hold them), then the rest. A rejected evaluation reaches `newI > oldI` after about `oldI + 1` tests instead of after the non-intersecting neighbours between them.

**Prior art.** Temporal coherence in collision detection: Lin and Canny 1991 (closest features kept from the last step), Baraff 1990 (cached separating planes). An edit moves vertices by at most the drift bound, so the old partners are the likely new ones.

**What it fixes.** Fewer exact tests per rejected evaluation, so more evaluations within the same budget: fewer defects left at the stop (42327) and less time per evaluation. It does nothing for the fans, whose count is enumeration.

**Upper bound.** 4a can save only the exact tests of the evaluations that `improves` rejects on the count, less the fewest that reach that exit (`oldI + 1`). #2439 counts them (`CountRejections`, `CountRejectionTests`, `CountRejectionFewestTests`; internal, no behaviour change).

Locally, on master with #2439:

| input | evaluations | exact tests | rejections on the count | their tests | fewest | bound, share of the exact tests |
|---|---:|---:|---:|---:|---:|---:|
| #1630 fans, 240 slices | 486 | 26,089 | 0 | 0 | 0 | 0 % |
| bumpy blob (16), 2-ulp shift | 877 | 27,964 | 34 | 685 | 34 | 2.3 % |
| bumpy blob (24), rotated 1e-6 | 2,986 | 93,854 | 98 | 4,306 | 98 | 4.5 % |

- **Most rejections happen before any pair test.** They come from the degenerate and orientation checks; rejections on the count are 0-3 % of the evaluations.
- **When an evaluation is rejected on the count, `oldI` is almost always 0.** So the first intersection is the exit, after 20-45 tests.
- **The fans have none.**
- **42327 is different** (the hosted run of section 1, at ×1):

  | op | rejections on the count (of the evaluations) | mean oldI | their tests | fewest | bound, share of the exact tests | made / fewest (<2, <4, <8, <16, <64, more) |
  |---|---:|---:|---:|---:|---:|---|
  | union | 10,207 (61 %) | 15.8 | 3,016,031 | 171,433 | 23.7 % | 176 / 652 / 2,041 / 3,085 / 3,802 / 451 |
  | difference | 10,384 (68 %) | 16.5 | 2,511,280 | 181,278 | 50.7 % | 360 / 998 / 2,296 / 3,717 / 2,844 / 169 |

  In the dense region, most evaluations are rejected on the count. They make about 240-300 tests each, against about 17 that can reach the exit, and most make 8 to 64 times the fewest.

  The bound is optimistic: it assumes the old partners are all new intersections too, so that the exit is reached after `oldI + 1` tests. But it is large.
- **What 4a then buys.** The count is mostly exact tests here: 11.99M of 13.02M for the union. So up to 24 % (union) or 51 % (difference) fewer exact tests per evaluation means up to about 1.3 or 2 times the evaluations within the same budget. That is a later stop with fewer defects, and the same factor less time on the way to a clean result.
  - **Difference:** clean needs about 85-100M tests now (section 1), so about 42-76M with 4a.
  - **Union:** it would still need about 250-340M tests, far from clean.

**Effort.** About 50-100 lines and 1-2 days, after the counter.

**Risk.** Low:
- the order is a function of the partner lists, so it is deterministic;
- accepted edits make the same tests, so accept or reject is unchanged.

**Changes output.**
- Where no run stops: identical (the same rule as O3c, #2394).
- At a stop: a later stop with fewer defects. That is the condition the owner accepted for O3c.

**Un-parked (owner, 2026-12-08) as one lever with the tie exit (H1).** Alone, 4a gives little (below). The diagnosis behind the combination:
- On 42327, 65 % (union) and 37 % (difference) of the exact tests are evaluations rejected as ties.
- A tie is rejected only after its whole neighbourhood is tested.
- With the tie exit, the old partners decide it.

Built together in the PR of `docs/design/SAFE_ROUNDING.md` "The tie exit with the old partners first": 4.7× (union) and 2.6× (difference) the evaluations per budget on 42327.

**Before: built and measured alone, then parked (owner, 2026-12-08).** The implementation is draft #2444, closed; its branch `claude/rounding-old-partners-first` is kept.

What it does:
- Before the added triangles are tested against their box neighbours, a pass tests them against the removed triangles' old partners. It uses the same box overlap as `near`, the same star and degenerate filters, and ascending ids.
- The main loop skips the pairs the pass tested.
- Where no run stops, the result is identical: the rounding suites pass, and the blobs and fans are bit-identical because their `oldI` is 0.

On 42327 (hosted, ×1; run 48125009429 on master against run 48133990871 on the draft):

| | difference, master | difference, 4a | union, master | union, 4a |
|---|---:|---:|---:|---:|
| evaluations within the budget | 15,340 | 18,199 (+18.6 %) | 16,648 | 20,077 (+20.6 %) |
| exact tests | 4,594,802 | 4,621,487 | 11,992,742 | 12,005,829 |
| tests of the rejections on the count | 2,511,280 | 1,690,235 (−33 %) | 3,016,031 | 1,775,721 (−41 %) |
| intersections left | 17,290 | 16,570 (−4.2 %) | 103,813 | 103,332 (−0.5 %) |
| degenerate triangles left | 399 | 399 | 816 | 813 |
| pass: tests / hits / exits | - | 807,251 / 247,232 / 3,023 | - | 826,180 / 250,304 / 4,137 |
| rounding share of the total time | 16.1 % | 16.8 % | 32.3 % | 32.4 % |

- **The 4a runner was about 50 % slower in every phase, including those 4a does not touch.** Normalized by its share of the total, the rounding took the same time for about 20 % more evaluations.
- **On the local near-coplanar sheets the gain is 0-6 % more evaluations per budget.**

Two findings:
1. **The realized gain is below the counter's bound.**
   - 4a gives about 20 % more evaluations per budget on 42327, against a bound of 24-51 % of the exact tests.
   - The bound assumed that a rejected evaluation exits after `oldI + 1` tests.
   - The pass mostly brings `newI` up to about `oldI`: about a third of its tests hit, and only 3-4k of about 12k rejections exit inside it.
   - The decisive (`oldI + 1`)-th intersection is still found at a random position among the other neighbours.
   - At ×1 the extra evaluations remove few defects: 4.2 % (difference) and 0.5 % (union) of the intersections.
2. **"The stop comes no earlier" holds only empirically.**
   - The pass can test old-partner pairs that the old order would not have reached before its exit.
   - On 16 sheets at a 200k budget, 4a makes more exact tests at the same evaluation.
   - No test order guarantees a later stop; on the measured cases the stop was never earlier and the defects never more.

Lever 1 (parallel exact tests) is parked too: at ×1 neither operation of 42327 is above 20 s.

### 4b. The enumeration term of the count (the fans)

**The idea.** At 15360 slices, the (b2) count is mostly box neighbours / 16. A count of the star-filtered neighbours that does not enumerate them, or a lower weight for them, moves the stop.

O3b step 1b and step 2 of #2378 (parked, section 6.1) list fewer neighbours but keep the count, by the identity condition. A change of what is counted changes output at the stop, so the owner decides.

**Upper bound.** At 15360 the 5M run counts 6.1M, against 1.0M exact tests. A count of only the exact tests would not have stopped: the clean run at 100M counts 29M, 1.6M of them exact.

**Effort.** Small (the weight) to medium (step 1b).

**Risk.** Low.

**Who needs it.** Only fans beyond 7680 slices, which the Thingi10K lists and the reference set never reach.

### 4c. Snap rounding in 3D (no lever)

**What it is.** Fortune 1999 (vertex rounding of a polyhedral subdivision) and Devillers, Lazard and Lenhart 2018 (3D snap rounding) guarantee a rounded, intersection-free result. They refine the subdivision, with polynomial but high bounds.

**Why not.** Not practical at these sizes and not a local lever. It is the guarantee a region-at-once stage (lever 2) could aim for.

## 5. Ranking and recommendation

| rank | lever | fixes | inputs | upper bound | effort | risk | output |
|---:|---|---|---|---|---|---|---|
| 1 | 4a old partners first (the counter: #2439; built, measured, parked 2026-12-08, section 4a) | time and defects at the stop | 42327 (dense regions) | 23.7 % (union) and 50.7 % (difference) of the exact tests on 42327; 0-4.5 % on the local cases, 0 on the fans | 1-2 days | low | identical without a stop, later stop with |
| 2 | 1 parallel exact tests | time only | 42327 | ≤ cores × on the rounding; 42327 union stays > 20 s even at 4 cores | 1-2 weeks | medium (count identity, wasted speculation) | identical |
| 3 | 4b the enumeration term | the stop of the fans | #1630 beyond 7680 | the fans at 15360 clean at 5M | small | low | changes at the stop |
| 4 | 2 region-at-once | cleanness of dense regions and fans | both | not measurable from counters; the only lever for one region of 24k vertices | weeks | high | changes |
| 5 | 3 joint labelling | cleanness of small clusters | neither | 0.07 % (union) and 0.9 % (difference) of 42327's defect triangles, none of the fans' | 2-3 weeks | medium | changes |

**Recommendation.**

1. **4a (the old partners first): built, measured and parked by the owner (2026-12-08).** About 20 % more evaluations per budget on 42327, but at ×1 only 0.5-4.2 % fewer intersections (section 4a). The text below is the recommendation before the measurement. The counter (#2439) bounds it at 24 % (union) and 51 % (difference) of 42327's exact tests at ×1. It is cheap (1-2 days) and deterministic. It is identical where no run stops. Where a run stops, the stop comes later with fewer defects: the rule the owner accepted for O3c (#2394). Whether that is the coordinator's call or the owner's is open.
2. **Lever 1 after 4a.** 4a shrinks the very work lever 1 parallelizes, and lever 1 matters only for a raised budget. Even then the 42327 union stays above 20 s.
3. **4b** only if fans beyond 7680 slices matter.
4. **Lever 2** stays the owner's topic. The measurements make it the only lever for what is left: one dense region of 24k vertices on the 42327 union, whole cap fans on #1630.
5. **Lever 3 is ruled out** by the measurements on both inputs. It is not worth building for these.

## 6. Carried over from #2378 (closed, superseded)

### 6.1 The profile after O3b step 1 (#2412) and the parked steps

| n | total ms | rounding ms | batched queries (neighbours listed, ms) | hub queries of small evaluations (neighbours, ms) | other queries (neighbours, ms) |
|---:|---:|---:|---|---|---|
| 3840 | 2800-2846 | 1399-1533 | 3,840 (7.4M, 129-197) | 1,310 (2.55M, 164-290) | 28,032 (0.49M, 223-273) |
| 7680 | 6178-6930 | 3771-4515 | 7,680 (29.6M, 589-824) | 2,596 (10.0M, 768-806) | 55,388 (0.96M, 463-501) |

Two levers are left, each worth at most 12-13 % end to end at 7680 slices.

- **Step 1b, about 0.6-0.8 s at 7680.** The batched queries still list the removed star of the contracted hub. Its triangles are not at the kept hub, and about half of their boxes overlap each added box. Leaving them out needs their overlap count without enumerating them.
- **Step 2, about 0.8 s at 7680.** The hub queries of the small evaluations still return the whole star: the persistent per-hub index of #2378 section 7.2. Built in #2478 lever 2 (2026-12-09), together with lever 4b: the effort counts the neighbours the new side keeps (not removed, not taken by the star filter), not every box neighbour.

A further 2.5 s of the rounding at 7680 lies outside the new side's queries (the old side, commits, passes, tree rebuilds). These levers are parked (coordinator, 2026-12-08): reopen only if fan caps beyond 7680 slices matter, then step 1b first and a profile of the 2.5 s.

### 6.2 Prior art on adjacency culling (from #2378 section 6)

- The star test and its bound are this library's (#2230, SELF_JOIN_STARS.md). The azimuth sweep is the plane sweep of Shamos and Hoey 1976 on the circle of directions.
- Adjacency culling in collision detection:
  - Volino and Magnenat-Thalmann 1994: normal cones over surface regions;
  - Curtis, Tamstorf and Manocha 2008: representative triangles;
  - Tang, Curtis, Yoon and Manocha 2009: ICCD, connectivity-based culling of adjacent pairs.

  Each avoids testing pairs that share mesh features by local geometric arguments, as the star test does.

Papers only; no code was read for this note.
