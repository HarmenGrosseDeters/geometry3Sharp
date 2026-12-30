# Block limit of the triangle loops, by thread count (#4570, PR 4722)

`run.ps1` builds the merge base and the PR head (each with a per-thread busy-time logger, `logger-*.patch`), runs
`ExactMeshSweptVolume` on real Thingi10K models and the 30 boolean pairs of `pairs.tsv` at 4, 8, 16, 20 and 28 threads,
and stops on any result that differs from the known hash. Not part of the library; no meshes in the repository.
