# Remesher reference: pmp-library (#2229)

Black-box comparison of `Remesher` with the isotropic remesher of pmp-library (`uniform_remeshing`, with `detect_features` at 30 degrees and projection, 10 passes) on the clean closed Thingi10K models.

- Licence: pmp-library is MIT (stated in its README, checked 2026-12-14 from the project page); it bundles third-party code (for example Eigen, MPL-2.0) that is built only on the runner, never committed or distributed. No pmp source is read, ported or committed: `pmp_remesh.cpp` is our own driver and calls the public API documented at pmp-library.org/remeshing.html.
- Run: `.github/workflows/remesh-pmp-reference.yml` (manual, GitHub-hosted runners). The models are fetched from huggingface at run time; only result rows leave the job.
- Judge: module `remesh_ext` of `benchmarks/RealDataModulesThingi` (driver `RemeshExt`): the same target edge length (max of the mean edge and diagonal / 120) for both tools, and for each result `MeshRobustRepair.NotCleanReason`, the topology change, the Hausdorff distance to the input and the time. Rows also hold our `Remesher` (default recipe, and `GuardedRemesh` with the work budget) on the same model.
- Pin: pmp-library is built from a full commit SHA (input `pmp_commit`, default the commit of tag 3.0.0 as `git ls-remote` showed it on 2026-12-14); the SHA is written to `pmp_sha.txt` with the rows.
- Canary: before the cases, `canary.py` remeshes a generated unit sphere with the built tool and checks the known answer (closed oriented mesh, triangle count implied by the edge length, vertices on the sphere). A failing canary stops the job.
- Time: compare `pmp_tool_ms` (detect features and remesh inside the tool) with `noguard_ms`; `pmp_ms` is the whole process (start-up, read, write) and is not comparable. A tool that does not finish within the budget is a `pmp_timeout` defect row.
- Status: the driver and the workflow have not run yet; header names and function signatures follow the documentation and are checked by the smoke run (`ids` or `count` small).

## Reducer reference: meshoptimizer (#2229)

Black-box comparison of `Reducer` with `meshopt_simplify` of meshoptimizer (MIT, checked 2026-12-17: `LICENSE.md`) on the clean closed Thingi10K models, workflow `.github/workflows/reduce-meshopt-reference.yml`, module `reduce_ext`. `meshopt_simplify.cpp` is our own driver of the public `meshoptimizer.h` API; meshoptimizer is built from a full commit SHA (`mo_commit`, default the commit of tag v1.3, `git ls-remote` 2026-12-17) on the runner only, nothing of it is read, ported or committed. The tool collapses to existing vertices, so it writes the kept triangles as indices into the input vertices and the judge uses its own double precision copy. Two ratios (0.5 and 0.1 of the triangles); meshoptimizer may stop above the target at its error limit (0.5), and our `Reducer` (plain and with `PreventSelfIntersections`) is then asked for the count meshoptimizer reached. Per result: `NotCleanReason`, topology change, Hausdorff upper bound over the diagonal, time (`mo_tool_ms` against `red_ms`). Canary: `canary_meshopt.py` simplifies a generated sphere and checks count, indices and that the kept vertices lie on it.

### Reducer self-intersection check: grid update in place (#2229, PR 3029)

- Measured with the `reduce_ext` module on a temporary branch (phase timers in the Reducer, in-process switches for the old paths, `claude/reduce-ext-diag`, not for master): runs 50127712997 (20 models of 43k to 123k triangles) and 50127719024 (86 models up to 40k), best of 3, ratios 0.5 and 0.1, `PreventSelfIntersections` on.
- The result hash (triangles and vertex bits) of the new path, the old grid update and the old path with the old candidate test are equal on all 106 models at both ratios. Time of the new path over the old one, median per model: 0.934 to 0.935 (worst model 1.02, best 0.87).
- Canary of the profile: a procedural sphere with 400 ns of spin per queue update; the neighbour phase must grow by the spin within 20 % (passed on 105 of 106 models in the profile runs).
- The timers distort the split of the check, so shares come from ablations with the timers off. Guarded time on the large models: plain Reducer 29 %, ring setup and grid upkeep 28 %, grid traversal 11 %, candidate callbacks 34 % (the exact filter 15 %).
