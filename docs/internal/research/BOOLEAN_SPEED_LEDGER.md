# Boolean speed ledger: every speed attempt, measured, stopped or discussed (2026-12-20)

Purpose: before anyone proposes a new speed lever for `ExactMeshBoolean`, look here first. The ledger lists what was tried, measured, stopped, rejected or only discussed, with the numbers, the cause of each failure and whether that cause still holds on master `90e1566d`. It was made on 2026-12-20 for issue #2751 (the boolean speed goal: both-clean pairs within about 2x of Manifold, measured 3.6x normal / 2.7x size) after four basic approaches were proposed that turned out to overlap earlier work heavily.

Read-only research: no library code changed. The detail tables hold 380 deduplicated rows in six topic files (links below); the 522 raw extraction rows they were merged from are in the coordinator's project files, not in the repo. This page is the summary, the mapping of the four approaches, the failure patterns and the list of what is genuinely untried.

## 1. How it was made and how far to trust it

- Five independent extractions (docs/internal/research, docs/internal/design + docs/internal/perf + benchmarks, GitHub issues and PRs via REST, the coordinator data branch with plans and roadmap, project files and memory notes) gave 522 rows. Sources that are not in this repository (coordinator handover and takeover notes `HANDOVER` / `TAKEOVER`, memory notes `MEM`, project notes and reports named `notes/...` / `reports/...`, the cross-discipline briefs `GX_TOPIC1/2`) cannot be checked from the repo; a row that cites one carries the mark `[source not in repo]` and its numbers are as quoted by the extraction. Six topic consolidations merged duplicates, re-read primary sources where extractions conflicted, checked every cited PR for merged / closed state with `pulls/N`, and checked "still holds on master" in the code (grep, not timing re-runs).
- Numbers are quoted with their workload and run id. A number without a run id comes from a doc and was not re-run. Rows say `UNVERIFIED` where no primary was found.
- Not re-run: no timing was repeated for this ledger. "Holds on master" means the mechanism or cause is still present in the code or doc, not that a gain was re-measured.

## 2. The six topic tables

| File | Topic | Rows |
|---|---|---|
| [T1-parallelism-layout.md](boolean-speed-ledger/T1-parallelism-layout.md) | Parallelism, thread scaling, data layout (SoA, flat arrays), GC, SIMD, caching, JIT, benchmark method, the Manifold gap and the floor model | 66 |
| [T2-pair-search.md](boolean-speed-ledger/T2-pair-search.md) | Pair search, LBVH, box filters, per-triangle plane filter, coplanar predecision, hubs, GX broadphase ideas | 57 |
| [T3-output-sensitive.md](boolean-speed-ledger/T3-output-sensitive.md) | Self-join, patch certificate, `CertifiedInputs`, untouched pass-through (A1 1a-1d), output-sensitive proxy, B2, region carry, 55928 levers | 71 |
| [T4-rounding.md](boolean-speed-ledger/T4-rounding.md) | Rounding phase: local first search, R1-R3, snap rounding variants, #1047 clusters, the "2.3x" derivation | 76 |
| [T5-predicates-representation.md](boolean-speed-ledger/T5-predicates-representation.md) | Implicit points, indirect predicates, fixed-width points, EMBER / plane-based, literature check | 30 |
| [T6-assembly-misc.md](boolean-speed-ledger/T6-assembly-misc.md) | Classification, assembly, triangulation, n-ary / chains / dig path, pipeline overhead, certified modes, 55928 tail, process decisions | 80 |

Total 66 + 57 + 71 + 76 + 30 + 80 = 380 rows. Each file ends with its own "what this topic says about A1-A4" section and a weak-point table.

## 3. The four approaches against the ledger

| Approach | Verdict | What exists | Genuinely untried part |
|---|---|---|---|
| A1 data-parallel restructuring (SoA, flat arrays, passes) | Pieces tried, whole not | Parallel tree build, assembly, classification, setup scans (#962: 4-10 % each at best); flat-array pair test 1-2 %; struct-array triangles about 0 time; SIMD about 2 %; caller-first loops fixed pool starvation (#1502); the pair search is already an array-based Karras LBVH | A whole-pipeline fused flat-array pass (input, setup, pairs, merge, rounding scans, output) was only modelled (floor probe, tool only, never merged). Sub-phases `order`, `vertices`, `simplify`, `setup.points` stay near-serial. `intersections` has serial fraction s 0.37 at 4 threads on 12-20 and was never decomposed |
| A2 output-sensitive end to end | Built where it can be, parked where it cannot | `CertifiedInputs` / `SkipSelfPairs` on master (bit-identical 72/72; -24.1 % `dig.boolean` on the terrain dig, not -50 %: the 27 s repair stays); lazy first search #2621; lazy measurement #1782; L1 exact-exact pair skip | (a) a self-check that never enumerates corner-sharing box pairs (they are 65-83 % of box pairs); P1 was bounded, never built or A/B'd alone; floor run 50681204605: self-join 2.5-3.3x above an LBVH lower bound on unions = 0.15-0.19 of T as an upper bound. (b) Pass-through with an in-place mark: never costed; directly measured, copying untouched triangles (0.105-0.108 of T) costs more than the skippable far-linear rounding (0.077-0.092) |
| A3 implicit points + indirect predicates, round once | Representation built; predicate half and "round once" not as stated | Implicit points (LPI/TPI/SSI keys) with lazy exact construction, fixed-width points, one round-to-nearest per output vertex, n-ary lazy chains (#1107). Generated indirect predicates exist but only `PolyhedralEnvelope` calls them | A timed (not counted) wiring of indirect Orient/InCircle in the arrangement on current code; the 2 % bound counts avoidable constructions at the #246 head, not time. Cherchi-style filtered evaluation of the output coordinate without constructing the full rational: not examined |
| A4 plane-based (EMBER) | No-go twice | EXACT_CHAINING_SPIKE (2026-11-19): replaceable share 33-35 %, realistic -17 to -26 %, 26-bit quantisation breaks the exact-on-doubles contract; plane-based materialised chains no-go | The falsification probe M1 was never run (owner no-go). The premises are partly stale (rounding is 30-40 % of T now, 20-21 % then). Inference, not a measurement, that the no-go still holds |

### What the literature does, verified for this ledger (paper text read for 2022, abstract only for 2020)

- Manifold (source read, Apache-2.0): no exact arithmetic; symbolic perturbation plus a tolerance; guarantees manifold output from manifold input; does not handle self-overlapping input; creates new vertices with plain float computations and has no rounding step. It is not output-sensitive: `AppendWholeEdges` loops over every input halfedge and the winding pass touches all vertices. Parts of its assembly are serial (`AppendPartialEdges`, `AppendNewEdges`); triangulation and degenerate removal are not parallel (wiki). Its data-parallel kit is a Morton-code radix-tree BVH, per-thread hit stores, `exclusive_scan`, `inclusive_scan` and `stable_sort`.
- Cherchi et al. 2022 (arXiv 2205.14151, method text read via a summarising fetch tool): plane terms of Orient3D cached per triangle, float filter first (rational stage never reached in their benchmark), implicit points kept implicit, TBB parallelism (patch construction and extraction did not gain), O(n) segment insertion (Livesu 2021) instead of earcut, one axis-aligned ray per patch with an octree for classification, Swiss-table hashing and arena allocators. The explicit conversion happens for the classification rays; the final snap to floats is described as "possibly introducing small mesh defects" and cascaded Booleans carry "no guarantees". So the paper's speed does not come with our output contract (clean doubles). Thingi10K, 3,814 Booleans on 12 cores: 4.5 min against 28.3 min for Zhou et al.
- Cherchi 2020: abstract only (PDF behind a script wall). Open.
- Consequence for A3: the paper's speed levers are mostly bookkeeping (plane-term caching, hashing, allocators, insertion, classification rays), not the predicates. Plane-term caching is the ledger's per-triangle plane filter (measured 0 % in PAIR_SEARCH, returns unmeasured in THREAD_SCALING 7.1.4); classification is only 4 % of ordinary pairs here; triangulation levers (#2175, #2202, #2551) and the hash/merge guards (#2471) were done. Not found in the ledger and worth a check against our code: arena / small-array allocation in the arrangement hot loops (T1-30 covers pooling and stackalloc as "no gain" on 2026-11 code).

## 4. Where the time is, and what that rules out

- Floor model (#2751 comment 7894318003, PR #3173 open): same-job warm gap 3.6x normal, 2.7x size. The modelled floor is 12-13 % of T (about 0.5x Manifold). The gaps by phase: rounding 0.32, self-join 0.21-0.24, assembly 0.11-0.12, input 0.07-0.10 of T. 2x needs T 45 % lower on the normal class (1 - 2/3.66; the "52 %" in the issue does not reproduce).
- Rounding on both-clean pairs is certification (0 initial intersections on 80/80); the repair edit loop is 0.2-1 %. "Rounding at zero still leaves about 2.3x" is 3.66 x (1 - 0.36); it mixes a sum-based share with a median ratio, and other recorded shares give 2.2-2.5x.
- Exact arithmetic is about 10 % of CPU samples (4.5-11 % across runs). Predicate-side ideas (A3, A4) therefore attack at most that share.
- Even the best parallel-only bound at 4 threads is 21-34 % of T (making rounding and assembly fully linear), so parallelism alone cannot reach 2x.

## 5. Common failure patterns

1. **Small-share ceilings.** Every lever is bounded by its phase share: L1 skip -21.5 % of rounding, local first search -3.9 % of the boolean, lazy measurement -3.5 % at 4 threads, SIMD about 2 %, flat arrays 1-2 %, tri-tri cache +24.7 % slower. The gap is spread over five phases; no single one is a 2x.
2. **Upper bounds that do not survive end to end.** P1b patch certificate: probe -46 % against a path-off baseline, default path 1.00-1.05 slower (PR #2663, closed). R1 uncapped local search: predicted 14 % of the boolean, realised about 4.4 % of T (PR #3162, stopped; 106788 and 56093 differences 6-9 % slower). Pass-through 1b: first estimate 25-50 %, refuted by blind review to 5-15 %. Cause class: bounds built from marginal copies, sums against medians, or unscaled formulas.
3. **Cost moves instead of vanishing.** Terrain dig: -76 % `lib.intersections` CPU but -21.5 % wall, because the 27 s repair stays. R1: the tree is skipped but pair tests per box hit dominate. Pass-through: the copy of untouched triangles costs more than the skipped work.
4. **Re-proposals of rejected levers.** Local first search was closed in 2026-11 (#1322, "not worth it") and came back as #2621 (merged, -3.9 %, up to -37 % on mid-size unions) and R1 (stopped). The per-triangle plane filter measured 0 % and reappears unmeasured. Output-sensitive was tried at least five times (12-12 proxy, 12-13 reopen, A1 1b, A1d, B2).
5. **Probes that cannot decide.** The output-sensitive proxy was stopped with "cause not understood" (open-mesh classification of cut parts, 75-98 % of the sub-boolean); A1d was invalid (unscaled bound, unrealistic floor); the first self-check floor run (50679412970) was invalid. Several kills therefore stay re-openable.
6. **Contract constraints.** Bit-identical result ids and order, clean output doubles, exactness on the input doubles. These rule out naive round-once (not clean on 23 of 33 non-empty ops), EMBER's 26-bit quantisation, and a pass-through that changes ordering (#1464 canonical order). "Untouched" is not "unchanged": simplify flips, repair edits and tiny-component removal change untouched triangles.
7. **Wrong cost centre.** The gap is bookkeeping (certification, self-join, assembly, input), not exact arithmetic.
8. **Measurement hygiene.** Cold versus warm (the thingi-pairs `ours` `<op>_ms` is cold; use `<op>_warm_ms`), cross-job runner variance up to 1.5x (ratios only within one job), and the Manifold ratio 2.5x (cross-job) versus 3.6x (same job) never reconciled.

## 6. Genuinely untried or re-openable (each needs a pre-registration before work)

1. A self-check traversal that never enumerates corner-sharing pairs, for inputs without a certificate. Bound: on ordinary pairs the self-join is 0.14-0.26 of T, so halving it is 7-13 %; the first floor number is an upper bound with corner pairs counted free. P1b's failure cause (tests versus traversal) does not apply to P1 as a real traversal.
2. A costed in-place-mark pass-through (design note BOOLEAN_UNTOUCHED_PASS_THROUGH s4, s10). Honest range 5-14 % (normal) and 10-15 % (size) against the 15 % gate.
3. Decomposing the `intersections` serial fraction (s 0.37 at 4 threads): one `boolean-trace` run with sub-phases at 1 and 4 threads. The only cheap data-parallel probe with room.
4. Pipeline overhead: the `SolidBooleanPipeline` input check and final check are 18-39 % of pipeline time, measured only as a bound on two spheres (2026-11-22). One `boolean-trace` run with the check timers closes it.
5. A timed wiring of indirect Orient in the arrangement (not a count), only if somebody wants A3 seriously; expected cap about 10 % (exact share).
6. Contract-changing modes (implicit output; triangle soup without the clean guarantee; rounding without verification, lever 5): owner decisions, never built.
7. A many-core re-measure: the 12-core numbers predate #956, #962, #2632 and the December rounding and pair changes.

## 7. Corrections found in existing docs

- `docs/internal/roadmap/exact-boolean.md` lines about 11, 911, 920, 961, 1012 still say the speed work is "stopped"; ROADMAP.md line 30 states the stop was lifted completely on 2026-11-29.
- The research note on slow tests says pool starvation is "not done"; it is fixed on master (caller-first loops, #1502). The scaling numbers 43.8 / 24.4 / 17.0 s are from before #962.
- The research notes still call the certified self-join skip parked or open; `CertifiedInputs` is on master (fed by `SolidBooleanPipeline`, #2273). The dig path does not use it in production (dig chunks contain folds; `MeasureCertifiedChunks` is measurement only).
- "A3 is already the architecture" is only half true: implicit points and one nearest rounding yes; indirect predicates in the arrangement no (`ExactMeshArrangement.Orient` constructs the exact points and then evaluates).
- The "10 % bar dropped" decision has no primary owner message in the repo. `docs/internal/plans/open-work-plan-2026-12-12.md` line 65 and HANDOVER say it was dropped; `docs/internal/AGENT_WORKFLOW.md` line 293 and `docs/internal/plans/boolean-speed-program.md` still use the 10 % language.
- B2 stopped at step 1 (PR #2611, 55928 +23 % peak against a 10 % cap); no step 2 branch, PR or result exists.
- The GX broadphase probes 1-3 and the AlphaEvolve pilot (approved 2026-12-09) left no trace of having run. PR #2448 (outlier box partition, work cut 11-27 % but 8-43 % slower) was reverted by #2490; the GX brief cites it as its "constant-factor trap".

## 8. Weak points of this ledger

Each row that is not closed gives why it cannot be closed cheaply, what closing costs and the step already running (none means: no step running, no owner decision needed unless stated).

| Weak point | Status |
|---|---|
| Result numbers inside the long research notes (ROUNDING_COST, SNAP_ROUNDING_3D, EXACT_HOTSPOTS_STUDY, SAFE_ROUNDING s8, EXACT_BOOLEAN_PERFORMANCE) are as quoted by the extractions; verdict-relevant rows were re-checked in PR and issue text | accepted: all are single-digit-percent levers, verdicts agree across two extractions; a wrong number would have to move a lever above the 15 % gate to change a decision |
| Cherchi 2020 method text and the EMBER TOG paper not read (2020: abstract only; 2022: read via a summarising tool, exact quotes unchecked) | accepted: the 2020 PDF is behind a script wall and the TOG paper is paywalled, so no agent can fetch them; closing costs a person's manual download plus about 1 h reading; no step running. It cannot change the A3 verdict, which rests on our code and measurements (exact arithmetic about 10 % of CPU) and on the 2022 text, the successor of the 2020 method |
| The Manifold Morton sort and `impl.cpp` cleanup were not read | closed on 2026-12-20: `src/sort.cpp` and `src/impl.cpp` of Manifold (Apache-2.0, master; ref not recorded) read. No code was copied, the files were read only for behaviour. `SortGeometry` computes 30-bit Morton codes of all vertices and faces and `stable_sort`s all of them; nothing is output-sensitive, so the comparison stands |
| Manifold warm ratio 2.5x versus 3.6x unreconciled | open: not cheap because it needs the per-pair rows of two runs (49171572235 normal, 50674343362 size; artifacts exist, not expired) matched by pair and operation, about one session; no step running. Decisions use only the same-job 3.6x / 2.7x (#2751 gate); the 2.5x is cross-job and runner variance up to 1.5x is known |
| Self-check result (comment 7895001968, posted 21:35 UTC on 2026-12-20) has no blind review yet; the per-operation split was chosen after the data | open: the review must come from a session that did not run the probe, so this ledger cannot do it; cost one fresh reviewer session reading the comment and the artifact. Step running: the lever's pre-registration in #2751, which waits for this review (not started when this was written) |
| Rows that depend on a single memory note: the 2026-12-12 spike near shares 7.9 % / 1.2 % (not reproduced from run 48966622710), region carry 3-5 % (no run id found) | open: the artifact of run 48966622710 holds only phase and CPU category tables (checked: no near-share row), so reproducing the near shares needs a re-run of the probe, about 1 runner job plus a session; region carry has no run on GitHub at all. No step running. Neither verdict (proxy spike stopped, region carry parked) rests on these two numbers, so they cannot change a decision |
| `near` box cache of #1406: identifier `G3_NEAR_PENDING` no longer exists; the mechanism is `pendingBox` / `pendingBoxVersion` in `MeshRoundingRepair.cs` | addressed |
| PR merged / closed states | addressed: checked with `pulls/N` for the cited PRs; the extractions were wrong in places (#1416 merged and #1429 not; #1323 merged) |
| Primary comments of #1047 (74), #929, #2478, #2427, #2431, #2409 read only partly | accepted: their numbers enter through `BOOLEAN_REFLECTION.md` and the #2751 quotes; the ledger rows from them are marked; a missed number would have to exceed the 15 % gate to matter |
| Sources not in the repo (`HANDOVER`, `TAKEOVER`, `MEM`, project notes and reports, GX briefs) | accepted: rows are marked `[source not in repo]`; the verdict of such a row is backed by a repo or GitHub source in the same row wherever one exists |

## 9. How to use this page

Before a new lever: find its rows (search the topic files for the phase and the idea), read the cause, check section 5 for the pattern it would fall into, write the kill formula and a canary into the pre-registration (project rule), and name the row it re-opens. A lever that is not in section 6 is probably in a row already.
