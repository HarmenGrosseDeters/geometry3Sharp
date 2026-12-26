# Week plan 2026-12-21, revision by root cause (2026-12-20)

Revision of [week-2026-12-21.md](week-2026-12-21.md) after the owner called the module-based planning weak. Sections 4, 5 and 11 of that page are replaced by this page where they differ; sections 1, 3 (stream A), 7 to 10 stay. Inputs: the inventory and the stream B triage map of 2026-12-20 (project files, reports), `retro/OPEN.md` and `HANDOVER.md` on `runs/coordinator`, the 89 open issues and 26 open pull requests of 2026-12-20 (REST). Rules: [CLAUDE.md](../../../CLAUDE.md), [AGENT_WORKFLOW.md](../AGENT_WORKFLOW.md) section 8, the project instructions (question everything, comprehensive fix first, real data, pre-registration).

**Revision 2026-12-22:** the order of section 3 is replaced by [section 13 of the week plan](week-2026-12-21.md#13-core-first-owner-2026-12-22) (owner: core first). The classes and their causes stay.

Evidence marks: **read** = the issue body or code was read for this revision; **inferred** = from titles and last comments only. Most of the grouping is inferred; step 0 of every class re-checks it on current master before any fix.

## 1. Method

- Every open issue sits in exactly one class by its suspected cause. A class has a shared proof (one test or probe that shows the cause), one comprehensive fix, one runner A/B with a canary, one review, an exit rule, an owner and a value rank.
- Four groups are ownership labels, not causes, and are marked so: K5 (quad), K8 (hygiene), DEF (deferred) and LANE (Gemini lanes).
- A blind counter-review of the grouping (a fresh Opus session that saw only titles and claimed causes) moved 13 issues and split K3; its points are applied below and listed in section 6.
- Order is by long-term value. Stream A (boolean speed to the floor) stays first by owner rule.

## 2. Classes

### A. Boolean speed to the floor (goal, not a cause): #2751, #2409, #1047
- Shared proof: the A0 re-baseline and the A1 measurement of untouched-triangle work (plan section 3); A1 is measure-only. Fix: the passing lever as one PR (A2) or the floor table (A3). Owner: boolean thread. Exit: plan section 3.
- Dependency (read): #3165 shows that the same-mesh `touch_only` skip in `ExactMeshArrangementRegions.cs` leaves a T-junction slit. A1's lever is also a skip, so K0 comes first or runs beside A1 and its invariant check (closed result, no unbalanced edge) is part of A2's tests.

### K0. Near-degenerate configuration meets a skip or a threshold: #3165, #3166, #2978, #2904, #3003, #2979, #1630, #3155, #2062
- Cause: touching, coplanar, collinear or 1-ULP-off configurations take a special case that is not closed under the result contract. Evidence: #3165 and #3166 read (code path and 192-variant sweep); the rest inferred from titles. The shared-wedge-cap cause of #2979 is in project memory.
- Shared proof: one differential harness that runs every case family under all `Similarity.All()` frames, both operand orders and both arrangement paths, and checks `NotCleanReason`. Fix: close the two arrangement paths, then walk the other members through the same harness.
- A/B: Thingi10K and ABC pairs on runners, canary 109014 (known T-junction). Exit: zero unclean results on the harness; each member closed with a test that fails on old code, or a documented limit. Owner: boolean thread. Value: high, it protects the project's asset (exact, clean output) and unblocks A2.

### K1. Local edit or accepted result is not checked against the contract: #3108, #2889, #2229, #2641, #2740, #2363, #2964
- Cause: editors and verifiers check flip or normal or quality but not the quantities that `NotCleanReason` and the fidelity metrics measure (area floor, displacement, volume, result distance). Evidence: #3108 reproduced on master by the stream B thread; #2740 and #2964 titles say a wrong result is accepted ("silent Success band", "status Ok"); the rest inferred.
- Shared proof: one acceptance helper tested against each editor with its step trace. Fix: one helper used by Reducer, Remesher, MeshPostRepairCleanup and the MiteredOffset result check, each with its own default (owner rule for defaults). The area floor may make the 1e-4 default of #3070 redundant.
- A/B: Thingi10K reduce, remesh and repair-fidelity runs, ref set explicitly, canary a known-clean reduction. Exit: no output below the degenerate floor on the runs; #3070 decided on the numbers. Owner: stream B thread. #2363 also holds a RoundingNotClean part that belongs to K2.

### K2. A discrete gate is fed by raw order, frame or ulp-level sums: #2764, #3110, #2829, #2841, #2965, #3027, #2221
- Cause: result cliffs under permutation, translation or a 1-ulp change. Evidence: #2764 and #3110 read in the inventory (canonical order exists, 4 of 320 refusals remain); #2829 and #2841 routing from issue text; #2965 and #3027 inferred.
- Shared proof: a frame and permutation test per gate (translation, `Similarity.All()`, vertex order, 1-ulp alpha). Fix: canonical input (order and grid origin) or a gate with a safety band; where 1-WL cannot split the input, a documented limit. Biharmonic routing (#2829, #2841) is the smallest member and goes first because it also decides whether the slow SparseQR path of #2787 runs.
- Stop rule: stop if a fix changes outputs that were clean. Owner: stream B thread. Value: high, 2^k invariance is a stated guarantee.

### K3. 20 s rule tail: #3104, #2430, #2226, #2431, #2429, #2427, #2359, #3113, #2787, #3085, #3130, #1806
- Two parts, as the counter-review found. **K3a, ladders** (#3104, #2430, #2226, #3113, part of #2427): every retry or fallback rung re-runs alpha-independent stages from scratch and no operation has a deadline. Read: #3104 (stages run up to three times). Fix: carry stage output across rungs plus one operation-level budget (an early exit for #2359 only after its re-measure, section 5).
- **K3b, separate kernels** (#2429, #2431, #2787, #3085, #3130, #1806, #2359): no shared fix; the shared first step is a per-phase profile on the real case plus a generic-direction canary, as in stream B.
- Exit: the next repair-fidelity and offset runs list every model above 20 s with a diagnosis or a documented size exception. Owner: third thread after K0 and K1 start; K3a first.

### K4. Scale parameter coarser than the local feature size: #2623, #3049, #2191, #2658, #3134, #3019, #3147
- Cause: cell size, alpha or tolerance exceeds thin walls, acute tips or sheets, so the result is uncertified, refused or very large. Evidence: #3126 step 0 (read in memory) shows TooThin refusals are correct; the rest inferred.
- Shared proof: a local feature size estimate per input against the scale used, logged in the real-data census (#3134). Fix candidates: feature-driven refinement (the M5a floor diagnosis of #2623, #3049) or an early certified refusal with the reason. Evidence first: the held-out black-box sample and the #3068 rerun (R1219-3) before any fix PR.
- Exit: the 13 cap-hit cases and the held-out sample judged against the pre-registration. Owner: runner evidence now, thread after K3a. #3147 also belongs to K3a.

### K6. API boundary does not validate or normalise the input: #3132, #3089
- #3132 (read: raw orientation passed to the winding contour) and #3089 (non-finite vertices). Fix: validate or orient at the entry; two small PRs with tests that fail on old code. Owner: stream B thread. Cheap, goes first inside that thread.

### K7. The instrument may be wrong before the library: #2749, #2659, #2919, #2900, #2818
- Cause: oracle or runner definitions, not library behaviour. Read: #2749 (the blow-up is the documented remesh counted as fill area). The others are inferred. Shared step 0: before a fix, a self-test of the instrument on a case with a known answer. Decided in section 5 (#2749 cause run, #2659 loosened check). Value: stops wasted fix work.

### K5, K8, DEF, LANE, CLOSE (ownership groups)
- **K5 quad**: #2535. The T-mesh thread continues; see section 5.
- **K8 hygiene**: #1928, #1786, #1462, #929, #2946, #3056, #3061, #3062 plus R1218-2 and R1219-6. One thread, small steps, no library code.
- **DEF**: #2655, #2708 (ARAP, drag design is an owner decision), #2736 (tet after the speed gate), #2743 (2D real data, R1219-5).
- **LANE** (not cloud work): #3145, #3146, #3138, #3133, #3042, #3000, #2969, #2962, #2960, #2959, #2958, #3092, #3084, #3083, #3077, #3128, #3129, #2973, #2971, #2782, #2744, #3028, #2291. Library defects they find stay in K0 to K4.
- **CLOSE**: #3126 (refusals correct, 0 of 90 fixable; record the result and close, pointing to #3147 for the fallback case).

## 3. Order, owners and capacity

| Rank | Class | Thread | Starts |
|---|---|---|---|
| 1 | A with K0 | boolean thread (merge the two boolean threads into one) | now |
| 2 | K6, K1, then K2 | stream B thread ("Fix exact-core real-data defects") | now |
| 3 | K3a, then K4 evidence | one new thread | Tuesday, after K6 lands |
| 4 | K8 hygiene | operations thread, small steps | beside |

At most 3 cloud development threads: boolean, stream B, K3/K4. The quad T-mesh thread is a fourth and needs the decision in section 5. The CI queue rule holds: no real-data run while 4 or more PRs wait on CI.

## 4. Dropped and parked

- Dropped: #3126 (close with result). Closures: #2244 (documented limit), #2659 after PR 3168, #2965 if K2 covers it, #2291 after listing the remaining rows.
- Parked with a reason: biharmonic SparseQR speed (#2787) until K2 routing is fixed; #2409, #1630 B2 step 2 until the A-gate; MiteredOffset Rank 4 items 3 to 5; tet #2736 until the speed gate; ARAP until a real consumer exists.
- Not dropped: every LANE item stays with its lane.

## 5. Owner decisions

**Decided by the owner 2026-12-20 18:25 (Berlin: yes to the recommendations, recorded on the issues):**
- #2749: the filler default does not change; the cause is found first with one run on the 5 volume-losing holes.
- #2659: the loosened runner check goes ahead (PR 3168 in review).
- #2244: closed with a documented limit.
- #2359: the early exit is not merged; its diagnosis is re-measured on current master (K3b item, no design work before that).
- ARAP drag (#2655, #2708): waits for a real consumer; the #3103 drag paths are re-measured. A re-measure that changes a decision is raised as new evidence.

**Open for the owner:** the quad T-mesh thread (#2535, PRs #3160, #3161) would be a fourth cloud thread. Options: (a) pause until the B4 diagnostic bundle is done, (b) continue as a fourth thread, (c) continue instead of K3/K4 this week. Prior art: QuadWild, QuadriFlow. Recommendation (a), because the plan forbids solver work before the diagnostic and capacity is three threads; the short-term argument for (b) is that the thread is warm.

## 6. Weak points of this plan

- Grouping is mostly from titles. Status: accepted; step 0 of each class re-reproduces on master and moves an issue that does not fit.
- The counter-review judged from titles alone; its points were applied (K3 split, #2979 and #2062 and #1630 and #3155 into K0, #2964 into K1, #2818 into K7, #3132 stays in K6 because the fix is validation at the entry, #3145 to LANE). Status: addressed. Open from it: whether "degeneracy introduced by rounding" (#2641, #2904, #2363, #2359, #3108) is one cause across K0, K1 and K2; the K0 harness answers it.
- K0 as a prerequisite of A2 rests on one read skip (#3165); whether A1's lever has the same flaw is not shown. Status: open, the invariant check in A2 covers it.
- Capacity of three threads is a proposal already approved (2026-12-20); K3/K4 start only after K6 lands, so the week may deliver K0, K1, K6 and K2 but not K3. Status: accepted.
- K7 may be larger than listed: any real-data failure could be an instrument error. Status: open, each class's step 0 includes the instrument self-test.
- Value ranks are judgement, not measured. Status: accepted.
- Real data: every A/B above uses Thingi10K or ABC runners; canaries and procedural cases only validate.
