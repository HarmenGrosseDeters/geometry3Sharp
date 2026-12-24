# QuadRemesher against Instant Meshes and QuadriFlow on Thingi10K (#2535)

The same 850 closed Thingi10K models as [QUAD_REMESHER_THINGI10K.md](QUAD_REMESHER_THINGI10K.md) (ids in `benchmarks/MeshRepairBenchmark/cases/quad_thingi_list850.txt`), target 0.04 of the bounding box diagonal. Run 48783364581 of `.github/workflows/quad-reference.yml` (GitHub-hosted runners, 12 shards; driver `benchmarks/MeshRepairBenchmark/quad_reference.py`; rows on the data branch `runs/quad-reference`).

## Method

- Tools: `QuadRemesher` (the library, default options, with the retry of #2576), Instant Meshes (BSD-3 plus the Enhancements clause, commit `7b31608`) and QuadriFlow (MIT, commit `810b7a0`), built from their public repositories at the pinned commits and run as black boxes ([sources](../sources/meshing-and-repair.md)). No source of them is read or ported; no binary or mesh is committed.
- Input and target: the input as OBJ; the target is `area / edge²` quads. The pinned Instant Meshes writes about 4.05 times the quads it is asked for: measured on a sphere of 5,120 triangles with a local build of the pinned commit (gcc 13, cmake below 4; `-f` 200 gives 808, 800 gives 3314, 3200 gives 13028), three points of one model, so a rule of thumb rather than a calibration. It gets a quarter of the target; the median faces / target of 0.99 over the corpus shows that this matched the density. The column faces / target shows the density reached.
- Judge: the same code for every tool (`BENCH_REPAIR=quadeval`). Success means closed, manifold and the input's Euler characteristic. This is stricter than "a mesh came out": a result of the wrong genus is a failure. It does not see folds or distance, so the counts on this page are closed meshes, not clean ones; runs after 2026-12-21 also have the verdict of `tools/QuadJudge` (`clean`, `at_density`).
- Workflow inputs: `tools` picks the tools (`ours`, `retries`, `instant`, `quadriflow`, `quadriflow-sat`). The `ref` input is pinned to one commit SHA once, and every job checks out that SHA.
- Memory: every tool process is capped at 6 GiB. Time is the wall time of the tool process (ours: `Compute()` only), on a GitHub-hosted runner shared by one shard at a time; compare orders of magnitude only.

## Result

| Tool | Success | Genus 0 | Genus 1 | Genus 2-3 | Genus 4+ | Quad share | Irregular / vertex | Corner dev. p95 | Aspect p95 | Faces / target | Median time |
|---|---|---|---|---|---|---|---|---|---|---|---|
| QuadriFlow | 597 (70.2 %) | 94.2 % | 80.8 % | 60.8 % | 24.2 % | 100 % | 0.064 | 28.9° | 1.96 | 0.93 | 1.2 s |
| QuadRemesher | 453 (53.3 %) | 75.1 % | 59.9 % | 44.3 % | 14.2 % | 86 % | 0.145 | 22.0° | 1.54 | not recorded | 3.5 s |
| Instant Meshes | 188 (22.1 %) | 37.8 % | 22.6 % | 8.2 % | 0.9 % | 100 % | 0.082 | 25.8° | 1.79 | 0.99 | 0.23 s |

Quality columns are medians over the successful models of each tool. The time of QuadRemesher is `Compute()` only (input already loaded); the time of the other two is the whole tool process including reading and writing the OBJ, so the rows are not a like-for-like timing.

- QuadRemesher closes 14 models that QuadriFlow does not; QuadriFlow closes 158 that QuadRemesher does not (71 genus 0, 42 genus 1, 21 genus 2-3, 24 genus 4+; 76 under 10k triangles). 611 of 850 are closed by at least one of the two.
- Failures of QuadRemesher are all refusals (`NoFaces`: the extracted faces do not close up). It never returns an open or wrong-genus mesh as a success.
- The reference tools fail silently, with a mesh that is not usable under the judge. Instant Meshes: 589 open or non-manifold and of a wrong Euler characteristic, 36 open or non-manifold, 34 closed but of a wrong genus, 3 without output. QuadriFlow: 160 open or non-manifold and of a wrong Euler characteristic, 71 closed but of a wrong genus, 21 open or non-manifold, 1 abort (`SIGABRT`).
- Each tool's quality medians are over its own successes, which are different sets of models. On the 439 models that both QuadRemesher and QuadriFlow close the picture is the same: QuadRemesher has the better shaped quads (corner deviation 21.9° against 28.5°, aspect 1.54 against 1.90), but fewer of them (86 % quads against 100 %) and more irregular vertices (0.145 against 0.062 per vertex).

## What follows

- The gap to QuadriFlow is largest on genus 0 (75 % against 94 %) and in the tail of high genus (14 % against 24 %), not in the size class (all classes lie within a few points of the totals).
- The strict judge penalizes the reference tools for a changed genus (71 QuadriFlow results are closed and manifold but of another genus); under a judge of "closed and manifold" QuadriFlow would score higher. The comparison is meant for a library that promises the input's topology.
- Paper ideas that could explain the gap (not measured here): QuadriFlow solves the integer offsets as a network flow with a repair step that guarantees a closed quad mesh from the field it gets (Huang et al., 2018); QuadRemesher has the same flow in `PureQuads`, which is opt-in and closed 3.8 % at 0.04 on this corpus (92 % `BudgetExceeded`), so the default path lacks the repair that closes the genus 0 cases. The candidate lever is a cheaper closing step on the default path.

Reproduce: dispatch `quad-reference.yml` (inputs `shards`, `mesh_range`, `tools`, `edge`); `mesh_range 0:20` is a smoke run.

## `RetryFinerScales` (opt-in, run 48832404464)

The same 850 models and target 0.04 with `RetryFinerScales` on: 567 closed (66.7 %), against 453 (53.3 %) without it. All 453 old successes are bit-identical (faces, quads, vertices, irregular vertices, Euler characteristic, corner and aspect percentiles), none is lost, and all 114 gained results are closed, manifold and of the input's Euler characteristic: 52 at the factor 0.85 and 62 at 0.7 of the target edge. The gained results have about 1.4 to 2.1 times the faces of the target; the models they replace took a median of 8.0 s (maximum 43 s) because up to three runs are made. Of the 71 genus 0 models that QuadriFlow closes and the default run does not, 26 close this way.

## Why the rest fails: walls thinner than a quad, and `RetryAdaptedEdge`

Wall thickness (inscribed spheres, `MeshWallThickness`) measured against the target edge on the 850 models at 0.04 with `RetryFinerScales` on (567 closed; run 48859536193): 254 of the 283 failures tear (the vertices on the boundary of the open result) at walls thinner than one edge, 18 more at walls between one and two edges, 4 at thick walls, 7 give no result. The models whose 5th percentile wall thickness is at least half an edge close in 96 of 98 cases (98 %); those with at most 5 % of their area thinner than half an edge in 203 of 210 (96.7 %), genus 0 in 97 of 98. A smaller global target does not help (298 closed at 0.01; the union over every scale tried is about 75 %), and a wall-thickness size field (`SizeFunction` of `RemeshSizing.FromWallThickness`, capped at the target) loses more than it gains (256 closed with a strong field, 547 with a mild one, against 567: the integrable-frames solve raises the curl when it is forced to the sizes).

Choosing the target edge from the thickness instead (twice the area-weighted 5th percentile, between 0.01 and 0.04 of the diagonal; run 48953390748): 659 closed, 120 of them models the default run refuses and 28 lost ones. As a last-resort retry (`RetryAdaptedEdge`, run 48966412729 of the implementation, with `RetryFinerScales` on) only the refused models are run again: 687 closed (80.8 %), the 567 old successes are bit-identical (faces, quads, triangles, vertices, irregular vertices, Euler characteristic, corner and aspect percentiles), none is lost, the 120 gained results are closed, manifold and of the input's Euler characteristic, at 0.25 to 0.90 (median 0.42) of the target edge, with a median of 3610 faces; the refused models take a median of 20.6 s, at most 200 s. By the edge used: 43 of 99 at the floor 0.01, 146 of 214 below 0.02, 158 of 191 below 0.03, 111 of 136 below 0.04. The 163 that stay refused: 94 of genus 4 or more, 46 need an edge below the floor, about 117 tear although their walls fit the adapted edge. Median 1.37 times the faces of the target on the models that change (up to 28 times); median 5.2 s per model over the corpus.

