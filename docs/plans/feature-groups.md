# Every feature group: improve now, later, or leave

Decided by the owner on 2026-12-22. The list covers all 28 module groups of the library assessment and belongs to [section 13 of the week plan](week-2026-12-21.md#13-core-first-owner-2026-12-22), which holds the criteria E, R and P.

- **Now:** core first, tet meshing is important, quads second, the agreed offset packages finish.
- **Later:** starts when groups in "now" are finished.
- **Leave:** bug fixes only. A wrong result is still fixed; new work needs a user or a decision.
- A real need can move a group up at any time. Nothing is removed.

| Group | Decision | Main defect or gap | Done when | Thread or issue |
|---|---|---|---|---|
| Exact boolean | now | nearly coplanar terrain sheets: 6 of 209 cuts not clean; exact contact: 31 of 408 not clean (November); inside-out input gives a wrong solid with `Success` | #2978 is closed, the contact set is run again without unclean results, inside-out input is refused (`SolidBooleanPipeline` does; for `ExactMeshBoolean` it would be a default change, owner) | "Fix boolean issues as one package", #2978, PR #3243 |
| `SolidBooleanPipeline` | now | refuses defective files the repair could fix | E1 to E6 of the week plan | "Fix boolean issues as one package", #1786, PR #3268 |
| `MeshRobustRepair` | now | web models: 61 of 312 operations are silently wrong after a repair, mostly because thin walls get lost | R1 to R4 of the week plan | "Fix slow and leftover mesh repair cases", #2429, #3248 |
| `MeshAutoRepair` | now | no rate of its own; probable cause of 2 silent errors when the pipeline calls it first | the pipeline uses it only with a check of the result (part of E1) | "Fix boolean issues as one package" |
| Tetrahedra | now | follows the input only with 59 to 105 times the tets | volume error at most 1 % and usable angles at a tenth of today's tets, or a named limit | "Research exact tet meshing with quality guarantees", #3297 |
| Alpha wrap | now, one point | leaks through gaps narrower than the ball; size jumps after tiny changes of the input | the leak fix is merged (owner sees the numbers first) | #2965, #3027, PR #3274 |
| Hole filling | now, one point | smoothed fills lost volume (fixed, PR #3209); triangles of area 0 on straight holes (fixed, PR #3271); rate not measured since | the fix is merged (PR #3271); left: one run on real holes | #2749 |
| `MeshMiteredOffset` | now, then stop | about 10 % refused (2026-12-15, before PRs #3235 and #3273), corner gaps, memory; in 12 of the last 15 red nightly runs | the three agreed packages are merged; what still fails is refused and documented | #2363, #2979, #3278, #2740 |
| `QuadRemesher` | now, second priority | clean at the asked density on 251 of 850 models; reports success on folded results | folded results are refused by default: the check is merged (PR #3264) and off by default, the approved default change is still to be made; more only after the core | "Count only clean quad results", #2535 |
| `MeshOffset` | now, one point | slow at small distances: 218 of 299 inward runs above 20 s (before PRs #3257 and #3287, which make it faster) | the slow cases have a fix or a time estimate; the two options that raise the certified rate from 82 to 98 % are the default or named in the refusal | "Speed up MeshOffset at small distances", #3201 |
| Exact geodesics | now, one point | 15 to 26 s on nearly flat regions | #3249 is closed | "Fix slow geodesics and deformation solves", #3249 |
| Terrain | now, with the boolean | the same 6 of 209 cuts; no success rate for slopes and basins | #2978 is closed; later one run for slopes and basins | #2978 |
| Readers and writers | now, small | reading whole files is fixed (PR #3275); glTF and 3MF never compared with another reader | one import check for glTF and 3MF without a lost triangle | "Assess the whole library against its goals" |
| Remesher | now (moved up by the owner, 2026-12-22) | 57 % of 3,129 models clean by default, 97.5 % guarded (2026-12-14, before PR #2994) | the thread registers a stronger one before it starts; at least: the guide shows the guarded mode first | "Make Remesher and Reducer results clean" |
| Reducer | now (moved up by the owner, 2026-12-22) | guarded (`PreventSelfIntersections`): 0 of 548 models not clean at both ratios since PR #3174; without the guard about 120 of 548 at a tenth of the triangles | the thread registers a stronger one before it starts; at least: the guide names the guarded mode as the safe one | "Make Remesher and Reducer results clean" |
| Convex decomposition | now (owner 2026-12-22) | 150 random models on runners (2026-12-23, PR #3401): 150 succeed (master 115), no wrong result, none lost, 0.69 of the time, 1 above 20 s (master 20), 46 % fewer hulls; more hulls on 3 of 115, one 11 instead of 4 | the strips of that one model, then a random run of the fix | #3130 |
| Plane cut with caps | now (moved up by the owner, 2026-12-22) | `SolidPlaneCut`: 0 of 5,140 cuts of 257 closed real models wrong, 0.8 % refused (models up to 100,000 triangles, 80 % difficult planes); slow for a plane just beside a large face. `MeshPlaneCut`: 370 of 3,400 cuts of clean models wrong without notice | the rate is shown (done); the slow case is fixed or explained; what `MeshPlaneCut` still misses is refused or documented | "Make plane cuts right on real models", #3366 |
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
