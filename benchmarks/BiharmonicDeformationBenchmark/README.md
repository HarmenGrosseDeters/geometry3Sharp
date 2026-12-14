# Biharmonic displacement benchmark (#886)

`BiharmonicMeshDeformer.Compute` on a procedural grid on `[0,1]^2` (two triangles per cell): the left column is fixed,
the right column is moved by `(0.1, 0, 0.05 sin(2 pi y))`. Method and limits: [design note](../../docs/design/BIHARMONIC_DEFORMATION.md).

```
dotnet run --project benchmarks/BiharmonicDeformationBenchmark -c Release -- <nx> <ny> [warm runs, default 5]
```

The first `Compute` of the process is the cold run (JIT included); the median is over the warm runs that follow on
the same instance (the factorization is repeated on every call, so a warm run is not cheaper by caching).

Results (cloud container, 2 cores; one process per row, median across 3 interleaved `master`/`HEAD` runs per size at `10k–40k`, 2 runs at `100k`):

| Vertices | Handles | Variant | Cold ms | Warm median ms (5 runs) | Allocated MB (cold) | Peak working set MB | Residual | Note |
|---:|---:|---|---:|---:|---:|---:|---:|---|
| 10 000 (100 x 100) | 200 | `master` | 759 | 244 | 71 | 162 | 7.3e-16 | baseline `FastCholesky` |
| 10 000 (100 x 100) | 200 | PR (`#2772`) | 800 | 260 (+6.6%) | 72 | 163 | 7.3e-16 | 0-bit diff vs `master` |
| 23 104 (152 x 152) | 304 | `master` | 1 349 | 417 | 174 | 242 | 7.8e-16 | baseline `FastCholesky` |
| 23 104 (152 x 152) | 304 | PR (`#2772`) | 1 520 | 454 (+8.9%) | 176 | 325 | 7.8e-16 | 0-bit diff vs `master` |
| 40 000 (200 x 200) | 400 | `master` | 1 880 | 780 | 309 | 466 | 8.5e-16 | baseline `FastCholesky` |
| 40 000 (200 x 200) | 400 | PR (`#2772`) | 1 965 | 818 (+4.9%) | 313 | 591 | 8.5e-16 | 0-bit diff vs `master` |
| 99 856 (316 x 316) | 632 | `master` | 3 949–4 498 | 2 072–2 073 | 813–818 | 915–989 | 1.1e-15 | `FastCholesky` |
| 99 856 (316 x 316) | 632 | PR (`#2772`) | 5 166–5 476 | 3 047–3 056 | 930–935 | 883–1 000 | 1.3e-16 | escalates to `FastCholeskyRefined` |

### Default-path cost and escalation

- At `10k–40k`, the `+4.9%` to `+8.9%` warm overhead (`+16 ms` to `+38 ms`, `+1–4 MB` allocation) comes from the post-solve forward-error estimates on moving problems: `ConstantProbeError` (reusing the `bOnes` RHS accumulated during `Q` assembly) and `RefinementStepError` (1 DD `L^T M^-1 L u` evaluation plus triangular solves on non-zero displacement axes, here `x` and `z`). Zero-displacement axes are skipped and outputs remain bit-identical to `master`.
- At `100k` (`316 x 316`), `kappa(Q_ff)` pushes the one-step fast estimate past `RelativeTolerance` (`1e-8`), so `TryRefineFastCholesky` applies up to 4 DD residual refinement steps reusing the existing `Q` Cholesky factor (`FastCholeskyRefined`), tightening `Residual` by `~8x` (`1.1e-15` -> `1.3e-16`) while keeping warm time around `3.05 s`.

### Escalated interior-sliver timings

Single cold runs on planar grids with an interior sliver row (`dy = eps`, uniform shift `(1, 2, 3)`):

| Grid (vertices) | Handles | `eps` | `master` | PR (`#2772`) |
|---|---:|---:|---|---|
| `201 x 100` (20 100) | 402 | `1e-2` | `0.41 s` `Success` (err `6.3e-8`) | `0.64 s` `Success` (`FastCholeskyRefined`, err `0.0`) |
| `201 x 100` (20 100) | 402 | `1e-8` | `0.27 s` `LinearSolveFailed` | `4.91 s` `Success` (`EscalatedSparseQR`, err `0.0`) |
| `401 x 253` (101 453) | 802 | `1e-2` | `2.24 s` `Success` (err `9.4e-7`) | `3.46 s` `Success` (`FastCholeskyRefined`, err `0.0`) |
| `401 x 253` (101 453) | 802 | `1e-8` | `1.52 s` `LinearSolveFailed` | `7.50 s` `ResourceLimit` (see [#2787](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/2787)) |
| `401 x 253` (101 453) | 60 | `1e-2` | `2.22 s` `Success` (err `5.6e-7`) | `3.52 s` `Success` (`FastCholeskyRefined`, err `0.0`) |
| `401 x 253` (101 453) | 60 | `1e-8` | `1.57 s` `LinearSolveFailed` | `7.40 s` `ResourceLimit` (see [#2787](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/2787)) |

The `400 000 000`-op Givens work budget (`MaxMatrixContributions * 40`) caps the escalated `SparseQR` tail below the 20 s time budget by returning `Status.ResourceLimit` in `~7.4–7.5 s`; see [#2787](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/2787) for supernodal QR / KKT follow-up.
