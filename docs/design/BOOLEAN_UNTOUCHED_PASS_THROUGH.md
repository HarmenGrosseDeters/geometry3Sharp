# Pass-through of untouched triangles in the exact boolean: design note

Status: draft for an Opus cross-check, no library code. Written 2026-12-20 for step A1/A2 of [week-2026-12-21.md](../plans/week-2026-12-21.md) (issue #2751). Nothing here is decided; every number is quoted from a run on #2751. Marks: `[read]` the author read it in this session, `[cited]` quoted from an issue or run, `[inferred]` the author's reading; each claim with a mark has a `Why:`.

## 1. Question and evidence

Question: most input triangles of an ordinary boolean are touched by no intersection, yet every later pass reads them. Could a pass-through, which copies them to the result without rounding, merge and assembly work, save at least 15 % of the warm boolean time (the plan's gate for 1b; the speed program's per-lever bar is 10 %), with the result bit-identical to master? The shares below are shares of the top-level phase sum of one boolean, which is its warm wall time.

Measured on Thingi10K pairs (runs 50597161466, 50599610570 and 50601447552, probe commits only under `benchmarks/` plus step timers in `MeshRoundingRepair`, never merged):

- [cited] 97 % (normal class) and 99 % (size class) of input triangles are untouched; for a difference the T3a cull already drops part of them before the later passes. Why: census of run 50597161466, #2751 comment 7882919003.
- [cited] Directly measured shares of the phase sum T (run 50601447552, medians; #2751 comment 7886118794): far-linear rounding steps 0.077 (normal) / 0.092 (size); assembly including simplify 0.169 / 0.158; the bare pass-through floor (one compact copy plus one area scan, one thread, no seams or ids) 0.108 / 0.105. F + assembly - floor is about 0.14 (normal) and 0.145 (size) with zero cost for seams, ids and simplify; with assembly without simplify 0.09 on normal. The input scan `IsThinOrTiny` is 0.041 / 0.048 of T and is not an untouched-triangle effect.
- [cited] The copy-based estimate (marginal copies of operand A, run 50599610570: V_net 0.31 normal, 0.42 size) is NOT used as evidence: it exceeds the skippable phases on 8 of 30 rows because duplicating A makes the rounding jump 3.0-3.6x (non-linear repair behaviour). Why: blind review 7885301564, reproduced. Honest range for the removable share: normal about 5-14 %, size about 10-15 %. The 15 % gate of plan A1 is therefore not shown to be reached; 1b is neither killed nor established.
- [cited] With the classes of prereg 7883304265 the rounding phase splits into far-linear 0.43 (thin_or_tiny 0.14 of it), crossing-triggered 0.40-0.48 (first_pairs alone 0.38), tree 0.06-0.11. On p0064 far-linear plus tree is 0.56-0.60, so the old sub-boolean figure of #2409 comment 7673155494 is the suspect.
- [cited] Where the time goes (size class CPU samples): exact arithmetic 4.5 %, box-tree 29 %, rounding 24 %. Why: run 50597161466. [inferred] The skippable passes are linear sweeps, not predicates.
- Blind spots: the 100 ms gate dropped 90 of 120 normal rows (the sample is the slow quarter, 18 union to 11 difference); Thingi10K only; no ABC pairs and no terrain; the difference class (cull already applied) is lower, 0.21-0.31. The terrain self-pair share (lever 1a) is measured separately (PR #3112).

## 2. What untouched means, and what stays exact

"Untouched" here means: the arrangement finds no pair for the input triangle and it gets no point or segment, so it enters the later passes as one piece with its own corner points. It does NOT mean unchanged in the output. [read] On master later steps still edit such triangles. Why: `ExactMeshBoolean.SimplifyFlatRegions` is default on and its Lawson flips (`ExactPlanarSimplify.delaunay`) spread into coplanar untouched triangles; the rounding repair (`try_flip`, `ZeroAreaLongEdgeFlip`, `CollapseEdge`, `remove_tiny_components`) edits neighbours of rounded slivers and can delete whole untouched components; classification keeps or drops pieces (`keep[]`) and a difference flips B.

- A pass-through therefore skips only those per-triangle steps whose result is provably the same for an untouched triangle that nothing edits. Any simplify flip or repair edit that reaches an untouched triangle turns it back into a normal one (a dynamic fallback), and the exact result must equal master's.
- `ExactVertexF` is only a promise about the state at the start of `Apply` (the field is read once and cleared): [read] Why: the comment of the field says `Apply` may move such vertices. It does not justify "rounding leaves them".
- Trees, self-join and pair search stay as they are (they prove untouched; lever 1a is separate). Pair search and `remove_tiny_components` still need untouched triangles.
- The test is conservative: touched if anything is unsure (a point on an edge counts as touched). Degenerate input triangles (zero area, collinear) and triangles culled by T3a in a difference are never counted as untouched-and-kept.
- Work is done on arrangement point ids, not input vertex ids: unwelded duplicates in one operand are merged by `Canonical`, and `order_pieces` rotates B's pieces in a difference.

## 3. Stages, in order of expected value

| Stage | Phase | Files | Why this order |
|---|---|---|---|
| R | P7 rounding: steps that are linear in all triangles | `MeshRoundingRepair` (not an exact file) | largest share of V; no id numbering involved |
| A | P6 assembly: ordering, edge groups, numbering, simplify | `ExactMeshBoolean.Assembly.cs` (exact) | second share; the ids are part of the hash; Rank 4 of the reflection |
| C | P5 classification, P3 merge, P4 triangulation | exact files | share at most a few percent; not pursued unless R and A pass |

## 4. Stage R (rounding)

`Apply` already skips the tree for the first pair search when few non-exact triangles exist (local first search, #2621). The steps linear in all triangles, to be re-measured on master before any code: the finite and range scans, `component_scales`, the dictionary of all vertex positions, the flags of exact triangles, the degenerate scan, the thin-or-tiny scan of the operands, the volume blocks, the final state. Measured shares of the rounding phase (run 50601447552, classes of prereg 7883304265): far-linear 0.43 (incl. thin_or_tiny 0.14), crossing-triggered 0.40-0.48, tree 0.06-0.11.

- Predicted value per stage [inferred]: Stage R can remove at most the far-linear share of the rounding, 0.077-0.092 of T, which is below the floor of 0.105-0.108. Stage R alone therefore nets nothing unless the pass-through floor is cut (for example by an in-place mark instead of a copy). Why: #2751 comment 7886118794. This agrees with PR #2632's data [cited] (setup scans 75 ms of 462 ms rounding, fusion bound about 1 %).
- Step 0 (probe branch, no merge): per-step timers of `Apply` on master, per row, with the known-gain case below. Decision input.
- Same bits per step: min and max are order independent; sums are not. The values that need the whole result in the same order: `atPosition.Values` iteration, the per-block volume sums, `component_scales`. A step that cannot give the same bits stays as it is.

## 5. Stage A (assembly)

`order_pieces` ranks all corner points by `arr.SortPoints`, rotates each piece to its smallest rank and sorts pieces by the first two ranks. [read] `SortPoints` already sorts by a double key first (`order_key`, the Alpha-weighted linear key) and calls the exact `ComparePoints` (exact dot product alpha.p, then x, y, z) only where keys do not decide, so sorting untouched corners "as doubles" is what it already does. Why: `ExactMeshArrangement.SortPoints`, review of PR 3115.

- A rank merge saves the O(n log n) sort only if the untouched corners are presorted once per operand and the ranks reused. The list must then be filtered by classification (dropped or flipped untouched triangles). Seam vertices sit in both lists, and the tie break depends on the position in `arr.Output`; the merge must reproduce it.
- Exact arithmetic is 4.5 % of size-class CPU samples [cited], so the exact comparisons are probably not where the time is. The upper bound for stage A must be measured first (time of `SortPoints` plus `order_pieces` on the A1 rows) and may decide the kill rule before any code.
- Simplify: untouched coplanar triangles take part in `SimplifyFlatRegions`; they cannot be skipped there without changing the output unless the region is provably unchanged. Stage A cannot assume that.
- A different numbering is an output change (hash change) and an owner decision, never a side effect. The #1464 canonical order must hold when the caller permutes input triangle ids (`ExactBooleanInputOrderTests`).

## 6. Bit-identical protocol and tests

- A dual mode (as `CheckOnThisThread` does for the pair search): run the pass-through and the old path on the same input and compare the final result after numbering, triangle by triangle with ids, vertex positions, `Counts` and the `Rounding` report; serial and parallel, 1 thread against N threads.
- Hash equality on all rows of `boolean-trace`, `thingi-pairs`, `abc-pairs` and the nightly sets; canary pairs with analytic volumes.
- Invariance over `Similarity.All()` (2^k scales bit for bit), including one case near the subnormal range (the double key must stay exact), determinism, the reuse test, and the #1464 permuted-input test. The dual mode uses the same key and tie breaking as `ComparePoints`, not its own double comparison.
- Tests for: an unwelded seam inside one operand; a repair at a seam that moves a shared input vertex; a difference with T3a culled triangles; a degenerate untouched input triangle.
- Hand mutants, each with the input that kills it: a point on an edge treated as untouched; untouched left out of simplify/Lawson flips; untouched left out of repair or pair search; B not flipped in a difference; `keep[]` ignored; tiny-component scan skipped; `component_scales` taken from the operands; volume blocks over a subset; `atPosition` from a subset; rank merge by lexicographic order; merge without dedupe; wrong tie order; wrong group in `PreserveTriangleGroups`; serial and parallel differ.

## 7. Kill rules (fixed before any code, aligned with the reflection)

One bar per question, so no stage has to clear a bar it cannot reach alone:
- Gate for starting any pass-through code (plan A1, Rank 1b): the directly measured removable share, net of a floor that includes seams and ids, on an unbiased normal sample (no 100 ms gate) and the size class, is at least 15 % of warm wall time. Below 15 % in a class stops 1b for that class with the table posted ("stopped, cause understood" only after the three checks of the kill-rule practice). Current data does not reach it (section 1), so step 0 comes before any design of stages.
- Stage R (step 0 and, if it passes, code): kept only if the replaceable far-linear steps net of the floor are worth at least 5 % of warm wall time; known-gain case: two 369,624-triangle spheres with a tiny cap overlap (must show the gain), control p0064 (crossing dominated, must show little).
- Stage A: the kill rule of Rank 4 in [BOOLEAN_REFLECTION.md](../research/BOOLEAN_REFLECTION.md) only: stop if the gain is below 2 % end to end or below 15 % of assembly; known-gain case: permuted spheres (same input, shuffled order, canonical order unchanged); a proof sketch and a randomized test of the rank merge against `SortPoints`.
- Acceptance of the combined change: the in-process A/B (`benchmark-ab`) on the size class gains at least 10 % of warm wall time (the speed program's per-lever bar) with all hashes equal. Stages are judged on their own bars above; only the combination must reach 10 %.
- Separate small lever, not part of this note: lazy `KeepWhenEmptied` (`IsThinOrTiny` of the inputs, 4-5 % of T). Needs its own pre-registration.
- Stage C: not pursued.

## 8. Prior art

- [read] Cherchi et al. (2020) and (2022) intersect only triangles that cross, in a kd-tree broad phase, and classify per patch with one ray (2022 §5); they do not support cascaded booleans after float rounding (2022 §7.1). Trettner et al. (2022, EMBER) build local BSPs only in cells where faces intersect (§4.3) and emit polygons. Why: papers read in full for [BOOLEAN_REFLECTION.md](../research/BOOLEAN_REFLECTION.md). None has our rounding repair, where most of the linear work sits.
- [cited] Manifold and CGAL are measured baselines whose internals were not read in full; this note makes no claim about them. Why: BOOLEAN_REFLECTION.md section 3.2.
- [cited] The 2026-11 study ([EXACT_BOOLEAN_SPEED_LEVERS_2026-11.md](../research/EXACT_BOOLEAN_SPEED_LEVERS_2026-11.md)) measured 90 to 93 % far work on procedural tubes and bounded levers 1a and 1b; the output-sensitive proxy spike (2026-12-12) was slower, stopped with the lid overhead not separated.

## 9. Weak points

- The census counts arrangement-untouched triangles; simplify and repair still edit some of them, so the true removable share is lower [open until step 0 counts edited untouched triangles].
- The V numbers come from copies of A, which no repair or simplify reaches; the cost at seams and for ids is not measured [open].
- Stage A may save almost nothing, since `SortPoints` is already double-keyed [open, bound first].
- Pairs above 100 ms are a selection of the normal class; Thingi only, no ABC or terrain [accepted].
- Determinism: untouched status comes from the fixed-order pair list and the exact phases, so it is deterministic; thread count matters only where a pass-through adds a parallel reduction [inferred], covered by the 1-thread against N-threads test.

## 10. Questions for the next cross-check

- Which floor design (in-place mark instead of a copy) makes Stage R net positive at all?

- How should step 0 count untouched triangles that simplify or repair later edit, so the census bound becomes a real one?
- Is a presorted per-operand corner list plus filter a sound way to reproduce `SortPoints` ranks, given the tie break by position in `arr.Output`?
- Is the dual mode enough to prove bit identity across serial and parallel runs?
- Do the `PreserveTriangleGroups` and provenance paths need their own stage?

**Names**: `ExactMeshBoolean.assemble`, `ExactMeshBoolean.SimplifyFlatRegions`, `order_pieces`, `SortPoints`, `ComparePoints`, `MeshRoundingRepair.Apply`, `component_scales`, `remove_tiny_components`, `ExactVertexF`, `CheckOnThisThread`, `TriangulatedTriangles`, `ExactPlanarSimplify`.
