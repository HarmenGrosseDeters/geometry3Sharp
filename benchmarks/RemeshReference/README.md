# Remesher reference: pmp-library (#2229)

Black-box comparison of `Remesher` with the isotropic remesher of pmp-library (`uniform_remeshing`, with `detect_features` at 30 degrees and projection, 10 passes) on the clean closed Thingi10K models.

- Licence: pmp-library is MIT (stated in its README, checked 2026-12-14 from the project page); it bundles third-party code (for example Eigen, MPL-2.0) that is built only on the runner, never committed or distributed. No pmp source is read, ported or committed: `pmp_remesh.cpp` is our own driver and calls the public API documented at pmp-library.org/remeshing.html.
- Run: `.github/workflows/remesh-pmp-reference.yml` (manual, GitHub-hosted runners). The models are fetched from huggingface at run time; only result rows leave the job.
- Judge: module `remesh_ext` of `benchmarks/RealDataModulesThingi` (driver `RemeshExt`): the same target edge length (max of the mean edge and diagonal / 120) for both tools, and for each result `MeshRobustRepair.NotCleanReason`, the topology change, the Hausdorff distance to the input and the time. Rows also hold our `Remesher` (default recipe, and `GuardedRemesh` with the work budget) on the same model.
- Pin: pmp-library is built from a full commit SHA (input `pmp_commit`, default the commit of tag 3.0.0 as `git ls-remote` showed it on 2026-12-14); the SHA is written to `pmp_sha.txt` with the rows.
- Canary: before the cases, `canary.py` remeshes a generated unit sphere with the built tool and checks the known answer (closed oriented mesh, triangle count implied by the edge length, vertices on the sphere). A failing canary stops the job.
- Time: compare `pmp_tool_ms` (detect features and remesh inside the tool) with `noguard_ms`; `pmp_ms` is the whole process (start-up, read, write) and is not comparable. A tool that does not finish within the budget is a `pmp_timeout` defect row.
- Status: the driver and the workflow have not run yet; header names and function signatures follow the documentation and are checked by the smoke run (`ids` or `count` small).
