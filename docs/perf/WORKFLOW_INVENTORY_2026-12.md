# Workflow inventory and runner cost, 2026-12-21

Where the runner time of the 60 workflows in `.github/workflows` goes, measured from the last 1000 runs (about 3.5 days, 2026-12-18 to 2026-12-21) and the job times of sampled runs. The rules that follow from it are in [../qa/benchmark-rules.md](../qa/benchmark-rules.md).

## Findings

- A manual real-data dispatch is the largest single cost. One run of `reduce-meshopt-reference` took 3064 job minutes (66 jobs), one of `offset-blackbox-compare` 2932, `mitered-offset-thingi` up to 1156 for about 80 models, `alpha-defaults` 545 to 681, a full `mesh-offset-thingi` about 420. One CI run of the full stage is about 100 to 150 job minutes.
- The defaults caused it: `count` was 300 or 0 (the whole list) and shards 12 to 64 in `real-data-modules-thingi`, `remesh-pmp-reference`, `repair-fidelity-thingi`, `reduce-meshopt-reference`, `winding-agreement-thingi`, `printprep-thingi` and the mitered and mesh-offset workflows. A dispatch without arguments was a full run.
- Of 194 completed manual dispatches of the measurement workflows, 52 ended in under 5 minutes and 14 of those failed (a bad input, a stale ref). A pilot catches such a failure in one job instead of 16 to 64.
- Setup per shard (checkout, .NET, build, model fetch) is 1.5 to 3.5 minutes. Fetching models is under 30 s, so a cache does not pay. A 64-shard run pays about 3 hours of setup.
- Packing models by triangle count is a poor cost proxy (Spearman 0.41 against measured time); on the mitered run 50709943039, 41.5 % of the case time gave no result (timeouts at 300 s, out of memory). The cost-balanced shards and the early stop for this are in the work of the mitered thread (branch `claude/mitered-bench-runtime`), not repeated here.
- The queue is the next cost. On 2026-12-21 at 19:50 UTC, 27 runs were queued and 4 running. Runs of the same workflow wait for each other and for the CI of open PRs; the first job of a mitered run started 15 minutes after the dispatch. Matrix runs hold up to 6 to 8 runners each.
- `ci.yml` is already staged (quick stage, full stage on label). In the sample the PR jobs `linux-c` (30 min), `linux` (16 min) and `linux-b` (12 min) dominate; the scheduled batch adds `net11`, `netstandard-b` and `isolated` (26, 48, 14 min). 86 of 211 PR runs were cancelled by a newer push. No change proposed here; see the proposals below.

## Measures taken (manual measurement workflows, `tools/dispatch_guard.py`)

- Defaults are a pilot: 5 models, 1 to 2 shards.
- The first step of the `plan` job refuses a dispatch without `question`, with more than 8 models (or the whole list) without `full_reason`, with empty or thin shards, and while more than 1 other run of the workflow (or, above a pilot, 5 of all measurement workflows) is queued or running (`queue_override` names a reason). It prints the estimated runner minutes.
- Thirteen workflows with a model count or range are wired with the full rules: mitered-offset-thingi, mesh-offset-thingi, printprep-thingi, real-data-modules-thingi, real-data-scanned-sets, remesh-pmp-reference, repair-fidelity-thingi, winding-agreement-thingi, offset-blackbox-compare, reduce-meshopt-reference, alpha-defaults, quad-reference, quad-quadwild. The estimate uses measured seconds per case only for the first two (31 and 21 s, from the row counts of runs 50709943039 and 50771492232, setup included).
- Twenty-six more workflows have a fixed corpus or sample and no model count (job timeouts of 2 to 5.8 h, up to 8 parallel shards; observed 45 to 91 job minutes per run for boolean-trace, terrain-survey-replay and hex-sliding-realdata). They get a `guard` job with `question` and the queue limit only (`G_PILOT_RULE=off`); a job that publishes (`publish`, `summary`, `report`) also needs the guard to have passed. Next step for these: a model count input, so the pilot rule can apply.
- Not wired, below about 60 job minutes per dispatch or no measurement: benchmark-ab (5 to 19), groundwater-oracle (20 min timeout), lignite-epoch-dig (12), targeted-mesh-abc, uvatlas-compare, fillet-abc, offset-blackbox-probe, tier-rule and the CI-like workflows.

## Findings and proposals for the owner (CI gates and schedules, not changed)

- **nightly.yml** failed in 4 of 4 runs (50 to 63 job minutes each, about 1 runner hour a day). The failures are real library defects, a different seed each night: MiteredOffset Outward "result vertex distance below 0.9 d" in the pipeline fuzzer (all 4 runs; classes #2640 and #2363), a frame-invariance break at scale 2^-10 in RemeshQuality (seed 1037255), a Geodesic time budget breach in frame `utm` (248.6 s CPU against 20 s, seed 1040039), degenerate triangles in `ToleranceBandBoolean` (seeds 1036215, 1040466) and a rounding contact (seed 1040110). Nobody acted on four red nights because the failure only shows in the log. Proposal: after the nightly job, one step that reads the trx, lists each failing seed with its class (the text before the first colon of the failure line) and whether that class is on a list of known classes in the repository, and opens or updates one issue per new class (`tools/` script, `issues: write`). Saving: no minutes; the failures reach a thread with seed and class.
- **pages.yml** failed in 21 of 21 runs on push to master since 2026-12-18 (456 wall minutes; 22 min each), always on the same line: the browser check of the mine game reports "dump did not change the mine; the bench plan was not applied: plan refused: bench 1 leaves the 32 by 32 field" (PR #3213 fixes this cause; 2 more causes are named in its title). The one success was a manual run on 2026-12-21. Change: none to the workflow; fix #3213, and let the push run stop at the first failing check so a red master costs minutes once, not 22 min per push.
- **docs.yml**: 324 runs in 3.5 days, 1603 wall minutes (about 5 min each); it is path-filtered (`**/*.md`, the checker and its test) and posts the `full-ci` status of a Markdown-only PR, so it is needed. 6 PR runs were cancelled by a newer push. No saving without dropping the status; leave as is.
- **ci.yml**: 14,237 job minutes in the 3.5 days (about 68 runner hours a day). A full PR run averages 70 job minutes (116 green, 10 red, 41 cancelled); a quick-only PR run 3. The 41 cancelled full runs spent 2879 job minutes (20 % of all CI minutes) because a push to a PR with the label `full-ci` restarts the whole matrix. Proposal: on `synchronize` of a PR with `full-ci`, run only `quick` and reset the status to pending; the coordinator sets `full-ci` again after the review. Expected saving: up to 2,900 job minutes per 3.5 days. Legs by minutes: linux-c 3641, linux 2415, linux-b 2253, linux-tools 1352, netstandard 1171, windows-net10 956; scheduled batches 219 job minutes each (7 in the window, 3 cancelled). The check set stays the same; no check is dropped.

## All workflows

Default shards are the new defaults. Job minutes are summed over the jobs of a sampled run.

| Workflow | Name | Trigger | Default shards | Runs (3.5 d) | ok/fail/cancelled | Median wall min | Last run | Job minutes per run (sampled) |
|---|---|---|---|---|---|---|---|---|
| abc-chained | ABC chained booleans | workflow_dispatch | - | 0 | 0/0/0 | - | - |  |
| abc-pairs | ABC pairwise booleans | workflow_dispatch | - | 0 | 0/0/0 | - | - |  |
| alpha-defaults | Alpha-wrap defaults (800 meshes) | workflow_dispatch | 2 | 5 | 4/0/0 | 63 | 2026-12-21 | 545 to 681 (18 jobs) |
| benchmark-ab | Benchmark A/B | workflow_dispatch | - | 21 | 12/8/1 | 6 | 2026-12-21 | 5 to 19 (1 job) |
| boolean-features | Boolean benchmark features and strata | workflow_dispatch | - | 0 | 0/0/0 | - | - |  |
| boolean-scaling | Boolean thread scaling (phase breakdown at 1 and N threads) | workflow_dispatch | - | 2 | 2/0/0 | 29 | 2026-12-20 |  |
| boolean-trace | Boolean trace (phase breakdown and sampling profile) | workflow_dispatch | - | 28 | 25/2/1 | 13 | 2026-12-21 | 10 to 91 (2 jobs) |
| certify-thingi | Certify Thingi10K operations | workflow_dispatch | - | 0 | 0/0/0 | - | - |  |
| ci | CI | push,pull_request,schedule,workflow_dispatch | - | 411 | 220/13/89 | 22 | 2026-12-21 |  |
| coverage | Coverage | pull_request,schedule,workflow_dispatch | - | 1 | 1/0/0 | 103 | 2026-12-21 | 135 (6 jobs, 1 run) |
| determinism | determinism | workflow_call,workflow_dispatch | - | 0 | 0/0/0 | - | - |  |
| docs | Docs | push,pull_request,workflow_dispatch | - | 324 | 250/0/17 | 2 | 2026-12-21 |  |
| fillet-abc | Fillet detection on ABC (manual) | workflow_dispatch | - | 0 | 0/0/0 | - | - |  |
| groundwater-oracle | groundwater-oracle-modflow | workflow_dispatch | - | 0 | 0/0/0 | - | - |  |
| hex-sliding-realdata | Hex boundary sliding real-data sample (Thingi10K) | workflow_dispatch | 4 | 4 | 0/1/1 | 170 | 2026-12-21 | 6 to 82 |
| hex-untangler-realdata | Hex untangler real-data sample (Thingi10K) | workflow_dispatch | 4 | 5 | 4/1/0 | 14 | 2026-12-21 | 32 to 39 |
| lignite-epoch-dig | Lignite epoch dig on NRW terrain (2022 to 2025) | workflow_dispatch | - | 2 | 2/0/0 | 11 | 2026-12-20 |  |
| mesh-offset-thingi | MeshOffset (SDF + dual contouring) on Thingi10K | workflow_dispatch | 2 | 11 | 9/0/0 | 120 | 2026-12-21 | 417 to 419 (18 jobs, full); 8 to 72 (small) |
| meshing-recheck-tools | Meshing recheck tools | pull_request,workflow_dispatch | - | 0 | 0/0/0 | - | - |  |
| mitered-offset-thingi | MeshMiteredOffset on Thingi10K | workflow_dispatch | 2 | 13 | 7/0/2 | 42 | 2026-12-21 | 96 to 1156 (8 jobs) |
| native-aot | native-aot | pull_request,workflow_dispatch | - | 0 | 0/0/0 | - | - |  |
| net48-compare | net48 against net10.0 (#929) | workflow_dispatch | - | 0 | 0/0/0 | - | - |  |
| new-tests-on-base | New tests on base | workflow_call | - | 0 | 0/0/0 | - | - |  |
| nightly | Nightly | schedule,workflow_dispatch | - | 4 | 0/4/0 | 53 | 2026-12-21 | 58 to 69 (3 jobs) |
| offset-blackbox-compare | MeshOffset against external offset tools on Thingi10K (black | workflow_dispatch | 2 | 1 | 0/1/0 | 565 | 2026-12-19 | 2932 (18 jobs, 1 run) |
| offset-blackbox-probe | MeshOffset black-box tools, availability probe (step 0) | workflow_dispatch | - | 0 | 0/0/0 | - | - |  |
| oracle-index-pilot | Oracle indexes | pull_request,workflow_dispatch | - | 0 | 0/0/0 | - | - |  |
| pages | Pages (browser demos) | push,schedule,workflow_dispatch | - | 25 | 1/21/2 | 18 | 2026-12-21 |  |
| printprep-thingi | PrintPrep Thingi10K sweep | workflow_dispatch | 1 | 14 | 11/0/1 | 29 | 2026-12-21 | 22 to 60 (18 jobs) |
| quad-abc | QuadRemesher on ABC CAD models | workflow_dispatch | - | 0 | 0/0/0 | - | - |  |
| quad-quadwild | Quad reference comparison (QuadWild, GPL black box) | workflow_dispatch | 2 | 0 | 0/0/0 | - | - |  |
| quad-reference | Quad reference comparison (Instant Meshes, QuadriFlow) | workflow_dispatch | 2 | 11 | 6/0/4 | 43 | 2026-12-21 | 27 to 181 (15 jobs) |
| real-data-modules-thingi | Real-data module checks on Thingi10K | workflow_dispatch | 2 | 21 | 14/1/2 | 4 | 2026-12-21 | 0 to 41 (24 jobs); 39 (3 jobs) |
| real-data-scanned-sets | Real-data checks on Objaverse and Google Scanned Objects | schedule,workflow_dispatch | 1 | 1 | 1/0/0 | 14 | 2026-12-20 |  |
| reduce-meshopt-reference | Reducer reference (meshoptimizer) on Thingi10K | workflow_dispatch | 1 | 11 | 7/2/2 | 27 | 2026-12-21 | 3064 (66 jobs, 1 run) |
| region-clipping-corpus | Region clipping corpus | workflow_dispatch | - | 0 | 0/0/0 | - | - |  |
| remesh-abc | Remesher on ABC CAD models | workflow_dispatch | - | 0 | 0/0/0 | - | - |  |
| remesh-pmp-reference | Remesher reference (pmp-library) on Thingi10K | workflow_dispatch | 1 | 0 | 0/0/0 | - | - |  |
| remesh-quality | Remesh quality (Thingi10K) | workflow_dispatch | - | 0 | 0/0/0 | - | - |  |
| remesh2-reference | Remesh 2.0 reference comparison (meshoptimizer, PMP) | workflow_dispatch | - | 0 | 0/0/0 | - | - |  |
| repair-fidelity-thingi | Repair fidelity on Thingi10K | workflow_dispatch | 1 | 49 | 40/0/5 | 5 | 2026-12-21 | 0 to 20 (13 jobs) |
| runtime-watch | Runtime watch | schedule,workflow_dispatch | - | 1 | 1/0/0 | 48 | 2026-12-21 |  |
| strata-families | Stratified benchmark procedural families | workflow_dispatch | - | 0 | 0/0/0 | - | - |  |
| t6-cgal | T6 comparison (CGAL EPECK or Geogram) | workflow_dispatch | - | 0 | 0/0/0 | - | - |  |
| targeted-mesh-abc | Targeted ABC mesh benchmark | workflow_dispatch | - | 0 | 0/0/0 | - | - |  |
| terrain-basins-nrw | TerrainBasins check on NRW DGM1 tiles | workflow_dispatch | - | 0 | 0/0/0 | - | - |  |
| terrain-dig-split | Terrain dig self-pair split (measurement, issue 2751) | workflow_dispatch | - | 1 | 1/0/0 | 8 | 2026-12-20 |  |
| terrain-survey-replay | Terrain survey replay (real-data boolean check, issues 2978  | workflow_dispatch | - | 9 | 6/1/1 | 56 | 2026-12-21 | 45 to 64 (1 job) |
| tet-cdt-census | Tet CDT census on Thingi10K | workflow_dispatch | 6 | 0 | 0/0/0 | - | - |  |
| tet-cdt-step1 | Tet CDT step 1 on Thingi10K | workflow_dispatch | 6 | 0 | 0/0/0 | - | - |  |
| tet-compare | Tet mesher comparison | workflow_dispatch | 4 | 0 | 0/0/0 | - | - |  |
| tet-sample | Tet meshing runner sample | workflow_dispatch | 6 | 0 | 0/0/0 | - | - |  |
| tet-tetgen-blackbox | TetGen black-box on Thingi10K (P4(c) reference) | workflow_dispatch | 4 | 0 | 0/0/0 | - | - |  |
| thingi-contact | Thingi10K contact pairs | workflow_dispatch | - | 0 | 0/0/0 | - | - |  |
| thingi-pairs | Thingi10K pairs (full runs) | workflow_dispatch | - | 7 | 7/0/0 | 9 | 2026-12-21 | 14 to 18 (4 jobs) |
| end-to-end-boolean | Thingi10K pairs as they are: repair and boolean, judged from outside (#1786) | workflow_dispatch | - | - | - | - | 2026-12-22 | new |
| tier-rule | tier-rule | workflow_dispatch | - | 0 | 0/0/0 | - | - |  |
| untangle-contours | Untangle solidify contours (Thingi10K wrap cases) | workflow_dispatch | - | 0 | 0/0/0 | - | - |  |
| uvatlas-compare | UV atlas comparison (UVAtlasGenerator vs xatlas) | workflow_dispatch | - | 0 | 0/0/0 | - | - |  |
| winding-agreement-thingi | FastWindingNumber vs exact winding on Thingi10K | workflow_dispatch | 1 | 0 | 0/0/0 | - | - |  |
| z3-pilot | Z3 pilot | pull_request,workflow_dispatch | - | 18 | 10/1/0 | 1 | 2026-12-21 |  |
