# Open retro items (ledger)
One line per item: id, owner, raised, status. The daily retro reads this first and posts only new items plus items older than 3 days with no owner. Owners: ops = the operational coordinator thread (process items); other owners are package threads for their module. Harmen picks owners where marked "no owner".

| id | item | owner | raised | status |
|---|---|---|---|---|
| R1218-1 | #2764: canonical order gives numbering independence only; ask Harmen whether it is worth the 4/320 refusals (post "bit identical over N orders; frame flips 59 vs 49; 4/320 refusals") | ops (post), Harmen (decide) | 2026-12-18 | closed 2026-12-20: Harmen keeps canonical order; 4/320 refusals get an issue |
| R1218-2 | #2988 allocation guard "least of 5" is weaker than the PR text; add a test or reword | test/CI hygiene thread | 2026-12-18 | done 2026-12-22 (#3247) |
| R1218-3 | #3012 Track 3 stop: report the n = 10 interval; try one noisy scan set or word the stop "no gain on smooth photogrammetry scans" | medial-axis (track 3) thread | 2026-12-18 | rejected 2026-12-28 (coordinator: moot or no value left) |
| R1218-4 | `20s-rule` label on the trackers that folded 13 not_planned issues, table row per folded defect, spot-check 3 | "Plan the performance phase again" | 2026-12-18 | open, 11 days; the performance thread closed 12-29 without it |
| R1218-5 | #2751 comment: classification of the 17 non-bit-identical AlphaWrap frame cases and the cause of 113863 | "Clean up repo and documentation" | 2026-12-18 | solved 2026-12-28 (#2751: one-ulp ties) |
| R1218-6 | MeshOffset opt-ins (RefineUncertified, FallbackToFinerCell, AllowCoarserCell, MaxStoredNodesForRetry): one benchmark row per combination on the same 300 models and a "which option when" guide section; consider one Quality option | "Rate every feature beyond robust" | 2026-12-18 | open, 11 days (the three options are still public) |
| R1219-1 | HANDOVER entry for 12-18 and a watchdog line "no HANDOVER commit for 12 h while PRs merged"; entry at every merge batch from now on | ops | 2026-12-19 | rejected 2026-12-28 (coordinator: moot or no value left) |
| R1219-2 | this ledger | ops | 2026-12-19 | done (this file) |
| R1219-3 | #3068 evidence: rerun the 13 cap-hit cases on master before and after the #3068 merge (full SHAs, canary logged), count shared-cap map hits on the 900 rows, one pipeline test that reaches the map-hit path | ops (rerun), MiteredOffset thread (counter, test) | 2026-12-19 | rejected 2026-12-29 (retro: rerun posted 12-19, class is experimental) |
| R1219-4 | #1047 P1: pre-register `clean` mode and the same bar on two more models (118230, 107554) before any promotion | "Make solid booleans completely robust" | 2026-12-19 | rejected 2026-12-28 (boolean thread, #1047: decides nothing any more) |
| R1219-5 | #3008: PR body links the run id of the runner A/B on both refs | G1 lane (SnapRounding2) | 2026-12-19 | rejected 2026-12-28 (coordinator: moot or no value left) |
| R1219-6 | script or test that greps each constant named in an algorithm document against the source line it cites (check_docs name check of #3033 is a start) | "Clean up repo and documentation" | 2026-12-19 | open, 10 days |
| R1222-1 | HANDOVER entry for the night of 12-22 (merges, merge-owner changes, decisions, held PRs); entry per merge batch | ops | 2026-12-22 | rejected 2026-12-28 (coordinator: moot or no value left) |
| R1222-2 | list results that used ResultVolumeIoU / MeshFidelityMetrics on open multi-part inputs; inside-out open part as canary | "Rate every feature beyond robust" | 2026-12-22 | solved 2026-12-28 (users of the metrics listed in the rating doc) |
| R1222-3 | owner-facing results carry head SHA, real sample n and counter-review state, else 'preliminary' | coordinator | 2026-12-22 | solved 2026-12-28 (rule in MEMORY.md) |
| R1223-1 | label open wrong successes, known-limit line each and the changed defaults in the release notes | "Rate every feature beyond robust" | 2026-12-23 | solved 2026-12-28 (list of known silent wrong results replaces the label; its upkeep is R1229-2) |
| R1223-2 | volume-missing check on PrintPrep C3 passes; C preliminary until then | PrintPrep thread | 2026-12-23 | done 2026-12-24 (99.04 void, #3510) |
| R1223-3 | master batch must not show success after a red run on the same SHA (CI change) | Harmen (OK), CI thread | 2026-12-23 | done 2026-12-25 (#3497) |
| R1224-1 | a card for a change that missed its registered bar says so first and names a new bar or why the old one was wrong | coordinator | 2026-12-24 | solved 2026-12-28 (rule in MEMORY.md) |
| R1224-2 | wrong-success label; #3513, #3654, #3658 in Known limits | "Rate every feature beyond robust" | 2026-12-24 | solved 2026-12-28 (as R1223-1) |
| R1224-3 | MEMORY.md under 16 KB | retro (for coordinator) | 2026-12-24 | solved 2026-12-28 (MEMORY.md about 14.4 KB, topic notes in index-topics.md) |
| R1225-1 | master: netstandard-c exceeds 60 min, no complete run since 12-24; split or speed up | CI thread; Harmen (OK) | 2026-12-25 | done 2026-12-26 |
| R1225-2 | ExactPoints_ComputedConcurrently failed once on net11: issue and repeat run | boolean thread | 2026-12-25 | done 2026-12-25 (#3893, #3914) |
| R1225-3 | night batch two: full Linux run at the merged commit, or say on the card that there is none | merge thread | 2026-12-25 | closed 2026-12-26 (merged on card) |
| R1226-1 | merge #4168 or revert #4030 | merge thread | 2026-12-26 | done 2026-12-27 (#4168 in batch twelve) |
| R1226-2 | Nightly and daily net48 on the current head, both green before release talk | retro, until a green run exists | 2026-12-26 | solved 2026-12-28 (Nightly and five net48 parts green on 33d4e17d, run 52300678004; the release commit run is on the release list) |
| R1226-3 | boolean default: judge canary for vanishing lids, one number with SHA | boolean thread | 2026-12-26 | done 2026-12-26 (one number, owner yes) |
| R1226-4 | #3494 'decided to leave': owner decision or remove from gate list | coordinator | 2026-12-26 | done 2026-12-26 (#4192) |
| R1227-1 | master CI: 3MF tests on .NET 11, and net11 finishes within its limit | 3MF / CI thread; Harmen (OK for CI change) | 2026-12-27 | done 2026-12-27 (#4314, #4327) |
| R1227-2 | batch thirteen: name the test that runs past the Windows and net48 limits before merging; no higher timeouts | merge / boolean thread | 2026-12-27 | done 2026-12-28 (#4348, #4416; #4413) |
| R1227-3 | browser demos: issue and fix for the failing Pages check (no deploy since 12-23) | coordinator | 2026-12-27 | done 2026-12-27 (#4318) |
| R1228-1 | release gate: update repair rating (146 of 300, by damage) and ask the owner which damage range must be robust | coordinator; Harmen | 2026-12-28 | done 2026-12-28 (owner: closed or holes up to 0.1 %) |
| R1228-2 | release gate: list #4386, #4397, #4412 with blocks-beta yes or no | "Rate every feature beyond robust" | 2026-12-28 | solved 2026-12-28 (card 21:10 names #4397, #3494, #3719, #4191; #4386 stays a proposal) |
| R1228-3 | README pipeline row (web 73 of 105, recipe before #4129): measure on today's defaults or quote 65 of 300 | rating thread ("Rate every feature beyond robust") | 2026-12-28 | solved 2026-12-28 (#4448) |
| R1228-4 | README repair row (4,449 of 4,476 "clean", probe commit): replace with 197 of 200 and 146 of 300 | rating thread | 2026-12-28 | solved 2026-12-28 (#4448) |
| R1228-5 | README alpha wrap row: not re-run since two default changes; rerun the 800 or say so | rating thread | 2026-12-28 | solved 2026-12-28: 100 fresh Thingi10K files, no fault on them (#3494 comment 8147206059); README wording open |
| R1228-6 | README reading row (after #4439) and release list rows without a run (convex decomposition) or out of date (MeshOffset) | rating thread | 2026-12-28 | open, 1 day (reading row still the 22 Dec figures) |
| R1228-7 | performance phase (12-24): no retro tracked it; plan against result every Monday, first 2027-01-04 | retro; "Plan the performance phase again" | 2026-12-28 | open, 1 day (phase closed with owners and dates; compare on Monday 01-04) |
| R1214-1 | capped cylinders at n = 64000 end in OpenInput after the grid snap; only a sentence in a #2230 comment, no own issue | "Make solid booleans completely robust" | 2026-12-14 | solved 2026-12-28 (#2230: DMesh3 holds 32,766 triangles per vertex; not the booleans) |
| R1215-1 | tools/merge_train.py retired but still in the tree | no owner | 2026-12-15 | rejected 2026-12-28 (merge trains are back since 12-22; the script is named in CLAUDE.md and AGENT_WORKFLOW.md and imported by tools/test_master_batch.py) |
| R1216-1 | #2602 closed on an attribution from 2 of 54 models | "Fix slow and leftover mesh repair cases" | 2026-12-16 | solved 2026-12-28 (#2602: ten more models, the cause holds) |
| R1228-8 | settle: peak memory with the larger geodesic window budget (#2820) never checked; one a day, from 12-29 | retro | 2026-12-28 | solved 2026-12-29 (#2820 states 684 MB managed heap peak on the 57 heaviest; process working set never measured, not worth a run) |
| R1228-9 | settle: tail time (p90, max) of the ARAP default of #2881 never stated; one a day, from 12-29 | retro | 2026-12-28 | open |
| R1228-10 | settle: refusal time under the boolean pair budget of #2923 (claimed 4x longer) never measured on the corpus; one a day, from 12-29 | retro | 2026-12-28 | open |
| R1228-11 | settle: surviving mutant M8 (skip of a self-intersection check) in #2992; one a day, from 12-29 | retro | 2026-12-28 | open |
| R1229-1 | Reducer and Remesher bar measured before #4596, #4611, #4594 and #4622: rerun the 137 models on the release commit | "Run Remesher and Reducer in parallel" | 2026-12-29 | open: coordinator decided on 2026-12-29 to rerun once on the beta commit after the #4622 cure; "bar met" counts as open until then |
| R1229-2 | rating doc list of known silent wrong results: stale entries, #4576 and #4622 missing | "Rate every feature beyond robust" | 2026-12-29 | open |
| R1229-3 | close #4590 and #4607; rate a feature only after plain-default runs of every class in it | "Run Remesher and Reducer in parallel" | 2026-12-29 | open |
| R1229-4 | README 2D row: name QualityMesh2 limit and the plain-default figures (#4451, #4516) | "Clean up repo and documentation" | 2026-12-29 | open |
| R1229-5 | way of working: in the last repair sample, files above 20,000 triangles were a third of the files but 76 % of the repair time and 97 % of the automatic judging time (coordinator's figures, not yet checked); check what fast rounds with small files save; let lie by the coordinator, Harmen pointed it out | coordinator (check: retro, 12-30) | 2026-12-29 | open |
