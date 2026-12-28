# Every feature group: improve now, later, or leave

Decided by the owner on 2026-12-22. The list covers all 28 module groups of the library assessment and belongs to [section 13 of the week plan](week-2026-12-21.md#13-core-first-owner-2026-12-22), which holds the criteria E, R and P.

- **Now:** core first, tet meshing is important, quads second, the agreed offset packages finish.
- **Later:** starts when groups in "now" are finished.
- **Leave:** bug fixes only. A wrong result is still fixed; new work needs a user or a decision.
- A real need can move a group up at any time. Nothing is removed.

| Group | Decision | Main defect or gap | Done when | Thread or issue |
|---|---|---|---|---|
| Exact boolean | now | nearly coplanar terrain sheets: 0 of 209 cuts failed since PR #3456 (`#2978` closed; was 6); exact contact: 31 of 408 not clean (November); inside-out input gives a wrong solid with `Success` | the contact set is run again without unclean results, inside-out input is refused (`SolidBooleanPipeline` does; for `ExactMeshBoolean` it would be a default change, owner) | "Fix boolean issues as one package", #2978, PR #3243 |
| `SolidBooleanPipeline` | now | refuses defective files the repair could fix | E1 to E6 of the week plan | "Fix boolean issues as one package", #1786, PR #3268 |
| `MeshRobustRepair` | now | web models: 61 of 312 operations are silently wrong after a repair, mostly because thin walls get lost | R1 to R4 of the week plan | "Fix slow and leftover mesh repair cases", #2429, #3248 |
| `MeshAutoRepair` | now | no rate of its own; probable cause of 2 silent errors when the pipeline calls it first | the pipeline uses it only with a check of the result (part of E1) | "Fix boolean issues as one package" |
| Tetrahedra | now | follows the input only with 59 to 105 times the tets | volume error at most 1 % and usable angles at a tenth of today's tets, or a named limit | "Research exact tet meshing with quality guarantees", #3297 |
| Alpha wrap | now, one point | leak through narrow gaps fixed (PR #3274, on by default) and size jumps fixed (`#2965`, `#3027` closed) | done | #2965, #3027, PR #3274 |
| Hole filling | now, one point | smoothed fills lost volume (fixed, PR #3209); triangles of area 0 on straight holes (fixed, PR #3271); rate not measured since | the fix is merged (PR #3271); left: one run on real holes | #2749 |
| `MeshMiteredOffset` | now, then stop | about 10 % refused (2026-12-15, before PRs #3235 and #3273), corner gaps, memory; in 12 of the last 15 red nightly runs | the three agreed packages are merged; what still fails is refused and documented | #2363, #2979, #3278, #2740 |
| `QuadRemesher` | now, second priority | clean at the asked density on 251 of 850 models; a clean rate at the asked density is still low | folded results are refused by default for closed inputs (done, `ResultCheck = RefuseFolded`); more only after the core | "Count only clean quad results", #2535 |
| `MeshOffset` | now, one point | slow at small distances: 218 of 299 inward runs above 20 s (before PRs #3257 and #3287, which make it faster) | the slow cases have a fix or a time estimate; the two options that raise the certified rate from 82 to 98 % are the default or named in the refusal | "Speed up MeshOffset at small distances", #3201 |
| Exact geodesics | now, one point | 15 to 26 s on nearly flat regions (`#3249` closed 2026-12-22) | done, #3249 is closed | "Fix slow geodesics and deformation solves", #3249 |
| Terrain | now, with the boolean | 0 of 209 cuts failed since PR #3456 (`#2978` closed); no success rate for slopes and basins | one run for slopes and basins | #2978 |
| Readers and writers | now, small | reading whole files is fixed (PR #3275); glTF and 3MF never compared with another reader | one import check for glTF and 3MF without a lost triangle | "Assess the whole library against its goals" |
| Remesher | now (moved up by the owner, 2026-12-22) | 57 % of 3,129 models clean by default, 97.5 % guarded (2026-12-14, before PR #2994) | the thread registers a stronger one before it starts; at least: the guide shows the guarded mode first | "Make Remesher and Reducer results clean" |
| Reducer | now (moved up by the owner, 2026-12-22) | guarded (`PreventSelfIntersections`): 0 of 548 models not clean at both ratios since PR #3174; without the guard about 120 of 548 at a tenth of the triangles | the thread registers a stronger one before it starts; at least: the guide names the guarded mode as the safe one | "Make Remesher and Reducer results clean" |
| Convex decomposition | now (owner 2026-12-22) | 600 random models on runners (2026-12-24, PR #3639): 596 succeed, all 150 unused ones, no wrong result, 17 above 20 s; the first 150 before the package (PR #3401): 115 | the 4 refusals and the 17 above 20 s | #3130 |
| Plane cut with caps | now (moved up by the owner, 2026-12-22) | `SolidPlaneCut`: 0 of 5,140 cuts of 257 closed real models wrong, 0.8 % refused (models up to 100,000 triangles, 80 % difficult planes); a plane just beside a large face takes 0.1 to 1.3 s (before: 2.4 to 5.9 s). `MeshPlaneCut`: 370 of 3,400 cuts of clean models are not right, `CutDefects` marks all of them | the rate is shown (done); the slow case is fixed or explained (done); what `MeshPlaneCut` gets wrong is refused or marked (done) | "Make plane cuts right on real models", #3366 |
| Sweep along a line, Minkowski sum | later, finished 2026-12-23 | small samples, not a rate: sweeps clean in 234 of 234 cases on 40 random models, Minkowski sums in 40 of 40 on 20 random models (at most 15,000 triangles; convex tools with 12 and 20 triangles) | done: runs of 20 random models instead of the 100 planned, because no case failed; one operand of a Minkowski sum must be convex, very large sums are refused | PRs #3386, #3400, #3471, #3504; #3128 (rotation stays an experiment) |
| Spatial queries, convex hull, collision | later | no rate of their own | one comparison with brute force on real models | no owner yet |
| 2D triangulation and polygons | leave | none known: 0 defects in 20,796 calls | done | bug fixes only |
| Winding numbers | leave | none known: agree with the exact number on 600 models | done | bug fixes only |
| Deformation (ARAP, biharmonic) | leave | 56 % of one-step ARAP motions cross themselves; the optional back-off makes 96 % of these clean (2026-12-13 to 12-16) | done, PR #3276 is merged; reopens with a real user | PR #3276 |
| TPMS lattices | leave | 17.5 % refused, 0.3 % failed | done, refusals documented | bug fixes only |
| Heat geodesics | leave | approximate: 78 % outside 2 % plus half an edge | done, stated in the guide; the exact ones exist | bug fixes only |
| UV atlas | leave | 159 of 250 within the distortion limit, no overlaps (October) | done, limit documented | bug fixes only |
| Hex untangler | leave | 14 of 90 after projection to the surface | stopped by the owner on 2026-12-21 until someone needs it | #3092 |
| Point cloud to surface | leave | tested on one laser scan tile | stays an experiment until someone needs it | none |
| Partition, tolerance band, polyhedral cells, certified remesher, contour loft, primitive fit, passage wrap | leave | no rate on real data | stay experiments until someone needs them | none |

## Robustness and speed per group (2026-12-24)

A second view beside the decisions above; it changes none of them. **Factor** is time today over achievable time ([rule](../qa/benchmark-rules.md#how-fast-should-it-be-time-against-expected-time)); "unknown" means there is no estimate. **Passed** means passed on real models with no known silent error. It is not yet "robust": that also needs an independent search for silent errors, see "Which groups are robust" below, whose findings came after this table. Booleans are outside the speed phase (owner, 2026-12-23).

| Group | Robustness | Factor | Speed source |
|---|---|---|---|
| Exact boolean | Limits: #3379 (thin hollow #3609 fixed) | 5 to 6, parked | [audit](https://github.com/HarmenGrosseDeters/geometry3Sharp/blob/f30fc4b172493fbbe0a9ee4e6cbbd556a96aa0eb/docs/perf/RUNTIME_FACTOR_AUDIT_2026-12.md), 12-21 |
| `SolidBooleanPipeline` | Limits: 2.9 % no answer on known web pairs, which the cures were made on (#1786) | its long times are the repair's | run 51443829667 |
| `MeshRobustRepair` | Not yet on web models. Printable after repair alone: 41.0 % of 300 web, 93.2 % of 9,997 Thingi10K; after PrintPrep's corrections 66.7 % and 98.65 % (measured on ae3f7981; the code changed since in #3677, #3701) (#3248) | 2 to 7 | 10 slow web pairs, cloud machine, before #3625 |
| `MeshAutoRepair` | No rate; the findings #3724, #3809, #3810 and #3832 are fixed (PRs #3735, #3878, #3872, #3839) | unknown, under 0.5 s | 10 models, pilot |
| Tetrahedra | Not yet: 88 of 100 (12-23) | about 4; 5 with `SurfaceTolerance` (estimate) | run 51366309297 |
| Alpha wrap | Not yet: thin skin (#3494); the gap leak is fixed (#3274) | below 2 | audit, 12-21 |
| Hole filling | Limits: 4 of 163 holes lose volume; closed by the owner (12-24) | unknown, slowest hole 1.4 s | #2749 |
| `MeshMiteredOffset` | Limits: 1.44 % of offsets failed in the night run, before #3655 and #3660 | 15 (5 to 34), thin parts | #2363, #1806 |
| `QuadRemesher` | Not yet (251 of 850 clean before the second try) | 12 to 36, opt-in path, old | audit, 12-21 |
| `MeshOffset` | Limits: missing thin sheets and self-crossing results are no longer certified (#3620, #3678) | 2 to 3; 6 to 9 on very thin sheets | #3201, before 12-24 speed work |
| Exact geodesics | Limits: a few runs still unfinished | about 1.4 on terrain | audit, 12-21 |
| Terrain | No rate for slopes and basins | unknown | - |
| Readers and writers | Limits: one import check; read findings #3721 to #3723, fixes in PRs 3728, 3731, 3734, 3740, 3741 | 2 to 4 | #3657 |
| Remesher | Not yet by default; guarded 97.5 % clean (12-14) | 3 on mine terrain | #2229 |
| Reducer (guarded) | Passed: 0 of 548 not clean; finding #3698 fixed (PR 3705) | 6.5 to 8.4 (goal dropped) | audit, 12-21 |
| Convex decomposition | Passed: 150 of 150 random | 1 or less in the median against CoACD; up to 6 on slow cases | #3130 |
| Plane cut with caps | `SolidPlaneCut` passed: 0 wrong in 5,300 cuts; `MeshPlaneCut` marks in #3645; open finding #3699 | 5 in one case, cured by #3649 | #3366 |
| Sweep, Minkowski sum | Passed, small samples | about 2 (sweep) | #3085 |
| Spatial queries, hull, collision | No rate | queries 2 to 3; hull 4 to 6 on real models (#3627 draft) | #3369 |
| 2D triangulation and polygons | Passed: 0 defects in 20,796 calls; finding #3696 fixed (PR 3703) | about 3 | audit, #3441 |
| Winding numbers | Passed: 600 models | 2.5 to 3, cold caches | #3369 |
| Deformation | Not yet: 56 % of one-step ARAP motions cross themselves | unknown | - |
| TPMS lattices | Limits: 17.5 % refused | unknown | - |
| Heat geodesics | Approximate, documented | unknown | - |
| UV atlas | Limits: distortion limit missed on some models | 20 to 30 on the largest | #3452, before #3648 and #3671 |
| Hex untangler | Experiment: 14 of 90 | unknown, parked | - |
| Point cloud to surface | Experiment: a very thin sparse wall goes unnoticed (documented) | about 2.4 | #3412 |
| Partition, tolerance band, cells, loft, fit, wraps | Experiment | unknown | - |

### Which groups are robust (2026-12-24)

**Robust** means passed on real models that were not used to build it, and a dedicated search for silently wrong results, by someone other than the author and with its own inputs, left none open. Code reviews do not count, even with their own inputs: most look mainly at the changed code.

| Group | Verdict | Evidence so far | What is missing or limited |
|---|---|---|---|
| `SolidBooleanPipeline` | Not yet: final run on unseen web pairs running | known web pairs, which the cures were made on: 2.9 % no answer (50 new web pairs: 12.3 % of 81 operations); 19 % of right answers carry a mark, target 10 % (#1786) | the result on the 210 reserved web pairs (run 51552100484) |
| `MeshRobustRepair` | Not yet | 41.0 % of 300 web models printable after repair alone, 93.2 % of 9,997 Thingi10K (#3248) | open finding where a damaged result counts as a success (#3494; #3513 and #3413 closed, PRs #3677, #3701); slow on large web pairs |
| Winding numbers | Robust | brute force on 10 models and random soups (#3369); 600 models (WindingAgreementThingi) | on self-intersecting models the fast number can pick the other side of 0.5: clear mismatches only within 1e-5 diagonals of the surface, farther out up to 0.029 % of points per class (one class 0.29 %) |
| Plane cut with caps (`SolidPlaneCut`) | Passed with an open finding (labels only) | 0 wrong on 265 closed models and no wrong shape in the dedicated search, 12,000 generated cuts and 400 on 10 real models (#3366) | cut faces can carry the outer surface's group when a corner layer lies a hair beside the plane (#3699); rate measured up to 100,000 triangles, a later search of 86 cuts at 96,000 to 106,000 and 240 on real models found none wrong (#3366) |
| Convex decomposition | Robust | 150 of 150 models not used before (#3639); dedicated search: 1,502 generated successes and 10 real models, then 4 of 5 larger ones (up to 80,474 triangles), no wrong result (#3555) | robust is not solving everything: 213 of 303 runs with a corner limit (`MaxVerticesPerHull`) and `PreventHullOverlap` refuse, honestly; 4 refusals and 17 above 20 s in 600 models; the model of 124,874 triangles was cancelled after 490 s |
| Sweep, Minkowski sum | Robust | 40 and 20 real models (#3085, #3077); dedicated search: 5,244 generated sweeps and 4,010 sums, then sweeps and sums on 10 small and 5 larger real models, no wrong result (#3555) | small real sample; on the larger models 29 of 36 sums refuse at the default work limit (the 4 re-run with raised limits, one per model, were right); one Minkowski operand must be convex |
| Reducer (guarded) | Not yet: no held-out real models shown | dedicated search, 4,948 generated and 567 real reductions, then 160 more with the cure; its finding, a small part jumping to the other side (#3698), is fixed in PR 3705: random scenes wrong in the hundreds before, 0 after (#2229) | the 548 models are not shown to be held out (491 real models of several parts: 0 wrong before and after, no result changed); a part that already crosses the surface and the border of an open surface are not judged; over 50 s on a cube of 24,300 triangles with `MaxDeviation` (#3738) |
| 2D: Delaunay, constrained Delaunay, snap rounding, Clipper2 booleans and offset | Robust | 195 models that no earlier 2D run had used, as far as the issues show: 11,590 cases, 0 defects; dedicated search with generated inputs, mostly small (#3555): no wrong result | quality meshing, `WedgeTolerance` (on the real models only), region labels, Minkowski sum and simplification of the add-on were not searched |
| Other 2D (`Arrangement2d`, straight skeleton and roofs, `PolySimplification2`, other polygon tools) | Not yet: not shown on held-out real models | bug hunt (#3358, findings fixed); metamorphic hunt 2; search of `Arrangement2d`: 6,000 cases, the colour finding fixed in PR 3703 (#3555) | no dedicated search of the skeleton, roofs or the other tools; `PolySimplification2` can leave a result beyond its deviation bound without a mark (#3358) |
| Readers and writers | Not yet: not re-checked after the fixes | dedicated search: 6,000 generated files in 6 formats, 1,000 each against an own reference for glTF and 3MF, 10,500 files written, none wrong on writing (#3555) | cured by the reader fixes of batch 4: small open STL models (#3721, PR 3728) and dropped parts (#3737, PR 3740), inner polygon corners (#3722, PR 3731; a self-crossing outline keeps the old split, with a warning), skins (#3723, PR 3741) with warnings for other unread glTF content (PR 3734); no real 3MF files yet; no real-file rate |
| `MeshAutoRepair` | Not yet: not re-checked since the fix of #3809 (PR #3878) | dedicated search with cleanup: 19,217 results on generated solids, 3,214 on 10 damaged real models with none wrong (#3555) | 4 silently wrong, a thin tip was cut (#3724, fixed by PR #3735); closed hollow spaces are filled, as the guide says |

Of the other groups marked "Limits", none qualifies now. The exact boolean had its own hunt (#1786) and its wrong shapes are fixed or reported as not clean (#3379, still open; inside-out input giving a wrong solid with `Success` is documented), but triangle groups and provenance can be those of the wrong input (#3699). The others lack a dedicated search, an unseen sample, or have an open finding.

Order of the speed phase, by gap and by how often the slow case occurs:

1. `MeshRobustRepair`: in 88 of 196 repaired web pairs the repair takes more than 20 s. In the slow pairs 97 % of the time is repair.
2. `MeshMiteredOffset` on thin parts: the largest gap on a default path of a group in "now".
3. `MeshOffset`, above all on very thin sheets.
4. Tets and quads.
5. Remesher on terrain, the plane-cut case, the convex hull.

## Order inside "now"

1. Boolean, pipeline and repair, with PrintPrep as the test that finds their defects (week plan 13.1).
2. The groups with one open point: their pull requests finish, then they move to "leave".
3. Tet meshing: the experiments of #3297, with runs behind those of the first point.
4. Remesher and Reducer in their own thread, beside the points above; their runs on real models go behind those of the first point.
5. Quads: the approved default change, then nothing more until the core is done.

## Weak points

- **Some rates are older than a merged fix.** Checked against master on 2026-12-22: the Reducer, quad and hole filling rows are corrected, and the rows measured before a later change name its date or pull request. The new rate is due with the end criterion of the group.
- **Most rates come from different dates and samples.** Accepted: each is good enough to rank the groups, none is quoted as a comparison. The sources are in the evidence file of the assessment (project files).
- **"Leave" can hide a defect nobody has measured.** Open for the experiments: closing it needs one real-data run per module, which only pays off with a user. Until then they stay out of the supported list.
- **Two "later" groups have no owner.** Accepted: they start when a group in "now" is finished, so that the number of parallel threads does not grow.
