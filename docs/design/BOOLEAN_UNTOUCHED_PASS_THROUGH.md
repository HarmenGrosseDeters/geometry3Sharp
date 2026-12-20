# Pass-through of untouched triangles in the exact boolean: design note

Status: draft for an Opus cross-check, no library code. Written 2026-12-20 for step A1/A2 of [week-2026-12-21.md](../plans/week-2026-12-21.md) (issue #2751). Nothing here is decided; every number is quoted from a run on #2751. Marks: `[read]` the author read it in this session, `[cited]` quoted from an issue or run, `[inferred]` the author's reading; each claim with a mark has a `Why:`.

## 1. Question and evidence

Question: most input triangles of an ordinary boolean are touched by no intersection, yet every later pass reads them. Could a pass-through, which copies them to the result without rounding, merge and assembly work, save at least 10 % of the phase sum (the speed program's bar per lever), with the result bit-identical to master?

Measured on Thingi10K pairs (runs 50597161466, 50599610570 and 50601447552, probe commits only under `benchmarks/` plus step timers in `MeshRoundingRepair`, never merged):

- [cited] 97 % (normal class) and 99 % (size class) of input triangles are untouched; for a difference the T3a cull already drops part of them before the later passes. Why: census of run 50597161466, #2751 comment 7882919003.
- [cited] Upper bound of the time attributed to untouched triangles in the skippable phases, pass-through cost taken as zero: size class median 0.49 (pooled 0.41-0.46), normal class 0.39 (pooled 0.46-0.53) of the phase sum. Why: run 50599610570, #2751 comment 7883732977; marginal copies of operand A stand in for untouched triangles.
- [cited] Floor of the pass-through cost (one compact copy plus one area scan of the untouched triangles, one thread): about 10 % of the phase sum (median 0.095 normal, 0.103 size). Net of the floor: size 0.42, normal 0.31 (medians, copy-based). Why: same run.
- [cited] Rounding is only partly far-linear: the step table (run 50601447552) gives far-linear steps 0.39 (normal) and 0.33 (size) of the rounding phase, crossing-triggered repairs 0.00 and 0.26. With the rounding part restricted to far-linear steps V_net is 0.17 (normal) and 0.21 (size); with the mixed steps included 0.29 and 0.33. Why: #2751 comment 7883732977. The first copy-based estimate overstated rounding on p0064 (#2409 comment 7673155494).
- [cited] Where the time goes (size class CPU samples): exact arithmetic 4.5 %, box-tree 29 %, rounding 24 %. Why: run 50597161466. [inferred] The skippable passes are linear sweeps, not predicates.
- Blind spots: Thingi10K only; no ABC pairs and no terrain; the difference class (cull already applied) is lower, 0.21-0.31. The terrain self-pair share (lever 1a) is measured separately (PR #3112).

## 2. What untouched means, and what must stay exact

An input triangle is untouched when the arrangement finds no pair for it (no crossing, no coplanar overlap, no shared position with another mesh, no self pair) and it gets no point or segment; the arrangement then outputs it as one piece with its own input corner points. The census of the probe used exactly this (one output piece).

- The test must be conservative: touched if anything is unsure. It comes from the arrangement after the exact phases, never from boxes.
- Trees, self-join and pair search stay as they are: they are what proves a triangle untouched (lever 1a of #2751 is separate).
- The vertices of an untouched triangle are input doubles, so rounding leaves them (`ExactVertexF`); this is why the rounding may skip tests for them already.
- The tiny-component rule of the rounding scans all triangles (research note 8b, `remove_tiny_components`); a pass-through must keep that decision identical, the drop-cube case is the test.

## 3. Stages, in order of expected value

| Stage | Phase | Files | Why this order |
|---|---|---|---|
| R | P7 rounding: every step that is linear in all triangles | `MeshRoundingRepair` (tier M, not an exact file) | largest share of V, no id numbering involved, previous bound lever 1a of the 2026-11 study |
| A | P6 assembly: ordering, edge groups, vertex numbering | `ExactMeshBoolean.Assembly.cs` (exact) | second share, but result ids are part of the hash |
| C | P5 classification, P3 merge, P4 triangulation | exact files | share at most a few percent; patches already take one ray per patch; not pursued unless R and A pass |

## 4. Stage R (rounding)

`Apply` already skips the tree for the first pair search when the non-exact triangles are few (local first search, #2621), and the pair rule skips the tests of unchanged pairs. What remains linear in all triangles, to be re-measured on master before any code (the 2026-11 table is stale): the finite and range scans, `component_scales`, the dictionary of all vertex positions, the flags of exact triangles, the degenerate scan, the thin-or-tiny scan of the operands, the volume blocks, and the final state.

- Step 0 (a probe branch, no merge): a Stopwatch per step of `Apply` on the A1 rows, summed per step, with the floor of section 1. This table is the decision input.
- Per step the requirement is the same value bit for bit; for `component_scales` that means the diagonal of the largest component and the degenerate area from the same doubles. Min and max are order independent; any sum is not and needs the same order.
- A step that cannot give the same bits stays as it is.

## 5. Stage A (assembly)

The numbering of the result comes from `order_pieces`: all corner points of all kept pieces are ranked by exact position (`SortPoints`), each piece is rotated to its smallest rank, and the pieces are sorted by the first two ranks. The rank of one untouched corner therefore depends on every new point. A pass-through that keeps ids needs the same ranks.

- Idea to be checked: untouched corners are input doubles, so their order is a sort of doubles (cheap); new points are few and sorted exactly; the global rank is a merge of the two lists in linear time.
- If ids cannot be reproduced, the stage is stopped. A different numbering is an output change (hash change) and an owner decision, never a side effect.
- Edge pairing and vertex classes of an untouched region are the input's own connectivity, except at its seam with touched pieces; the seam vertices must be classified exactly as today (contacts, non-manifold edges, split bowties).

## 6. Bit-identical protocol and tests

- A dual mode (as `CheckOnThisThread` does for the rounding pair search): run the pass-through and the old path on the same input and compare the result triangle by triangle with ids, vertex positions, `Counts` and `Rounding` report; used by tests and by the A/B workflow on every row.
- Hash equality on all rows of `boolean-trace`, `thingi-pairs`, `abc-pairs` and the nightly sets; the canary pairs with analytic volumes.
- Invariance over `Similarity.All()` (2^k scales bit for bit), determinism (parallel equals serial, repeated runs), the reuse test, and the #1464 input-order test.
- Hand mutants, each with the input that kills it: treat a touched triangle as untouched (seam pair fails), skip the tiny-component scan (drop-cube case), wrong rank merge (two interleaved point sets), skip the seam classification (non-manifold contact edge), cached scale from the operands where the union merges two components.

## 7. Kill rules (fixed before any code)

- Stage R is built only if step 0 shows replaceable linear steps worth at least 10 % of the size-class phase sum after the floor; otherwise stopped, with the table posted.
- Stage A is built only if the rank merge is proved to give the same ranks (a proof sketch and a randomized test of the merge against `SortPoints`) and its upper bound after the floor is at least 5 % of the phase sum.
- Each stage is accepted only if the in-process A/B (`benchmark-ab`) on the size class gains at least 10 % of its phase sum with all hashes equal; a stop counts only after the three checks of the kill-rule practice.
- Stage A also follows the kill rule of Rank 4 in [BOOLEAN_REFLECTION.md](../research/BOOLEAN_REFLECTION.md): stop if the gain is below 2 % end to end or below 15 % of assembly, with a permuted-sphere known-gain case (same input, shuffled triangle order, #1464 canonical order unchanged).
- Stage C: not pursued.

## 8. Prior art

- [read] Cherchi et al. (2020) and (2022) intersect only triangles that cross, in a kd-tree broad phase, and classify per patch with one ray (2022 §5); they do not support cascaded booleans after float rounding (2022 §7.1). Trettner et al. (2022, EMBER) build local BSPs only in cells where faces intersect (§4.3) and emit polygons. Why: papers read in full for [BOOLEAN_REFLECTION.md](../research/BOOLEAN_REFLECTION.md). None of them has our rounding repair, which is where most of the linear work sits.
- [cited] Manifold and CGAL are measured baselines whose internals were not read in full; this note makes no claim about how they treat untouched faces. Why: BOOLEAN_REFLECTION.md section 3.2.
- [cited] The 2026-11 study ([EXACT_BOOLEAN_SPEED_LEVERS_2026-11.md](../research/EXACT_BOOLEAN_SPEED_LEVERS_2026-11.md)) measured 90 to 93 % far work on procedural tubes and bounded levers 1a and 1b; the output-sensitive proxy spike (2026-12-12) was slower, stopped with the lid overhead not separated.

## 9. Weak points

- The upper bound uses copies of operand A as stand-in for untouched triangles; touched pieces may cost about ten times more per piece. Status: open until step 0.
- The floor of the cost is a lower bound; seam handling and ids add to it. Status: open.
- Pairs above 100 ms are a selection of the normal class. Status: accepted.
- The step table laps cover 83 % of the rounding phase; the rest is unattributed. Status: open.
- The V numbers come from copies of A, not real untouched triangles; the pass-through cost beyond the floor (seams, ids) is not measured. Status: open until step 0.

## 10. Questions for the cross-check

- Is the rank-merge idea sound given how `SortPoints` compares exact points (ties, equal positions with different ids)?
- Which rounding steps depend on the order of vertex or triangle ids, so that a skipped scan would change a later decision?
- Is the dual mode enough to prove bit identity, or does a part of the result depend on timing or thread count?
- Is a stage between R and A needed (the `PreserveTriangleGroups` and provenance paths copy per source triangle)?

**Names**: `ExactMeshBoolean.assemble`, `order_pieces`, `SortPoints`, `MeshRoundingRepair.Apply`, `component_scales`, `remove_tiny_components`, `ExactVertexF`, `CheckOnThisThread`, `TriangulatedTriangles`.
