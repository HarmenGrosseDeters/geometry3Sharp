# Biharmonic displacement benchmark (#886)

`BiharmonicMeshDeformer.Compute` on a procedural grid on `[0,1]^2` (two triangles per cell): the left column is fixed,
the right column is moved by `(0.1, 0, 0.05 sin(2 pi y))`. Method and limits: [design note](../../docs/design/BIHARMONIC_DEFORMATION.md).

```
dotnet run --project benchmarks/BiharmonicDeformationBenchmark -c Release -- <nx> <ny> [warm runs, default 5]
```

The first `Compute` of the process is the cold run (JIT included); the median is over the warm runs that follow on
the same instance (the factorization is repeated on every call, so a warm run is not cheaper by caching).

Results (cloud container, 2 cores; one process per row, median across 3 interleaved `master`/`HEAD` runs per size at `10k–40k`, 2 runs at `~100k`):

| Vertices | Handles | Variant | Cold ms | Warm median ms (5 runs) | Allocated MB (cold) | Peak working set MB | Residual | Note |
|---:|---:|---|---:|---:|---:|---:|---:|---|
| 10 000 (100 x 100) | 200 | `master` | 771 | 257 | 71 | 165 | 7.3e-16 | baseline `FastCholesky` |
| 10 000 (100 x 100) | 200 | PR (`#2772`) | 842 | 202 (noise; cold +9.2%) | 72 | 180 | 7.3e-16 | 0-bit diff vs `master` |
| 23 104 (152 x 152) | 304 | `master` | 1 510 | 455 | 173 | 238 | 7.8e-16 | baseline `FastCholesky` |
| 23 104 (152 x 152) | 304 | PR (`#2772`) | 1 655 | 482 (+5.9%) | 176 | 291 | 7.8e-16 | 0-bit diff vs `master` |
| 40 000 (200 x 200) | 400 | `master` | 1 951 | 809 | 309 | 584 | 8.5e-16 | baseline `FastCholesky` |
| 40 000 (200 x 200) | 400 | PR (`#2772`) | 2 047 | 874 (+8.0%) | 313 | 543 | 8.5e-16 | 0-bit diff vs `master` |
| 99 856 (316 x 316) | 632 | `master` | 4 270–4 276 | 2 285–2 288 | 813–818 | 956–972 | 1.1e-15 | `FastCholesky` |
| 99 856 (316 x 316) | 632 | PR (`#2772`) | 5 666–5 803 | 3 386–3 402 (+48%) | 937–942 | 755–804 | 1.3e-16 | `FastCholeskyRefined`, max diff `1.2e-9` |
| 100 172 (317 x 316) | 632 | `master` | 4 115–4 174 | 2 221–2 341 | 819 | 934–981 | 1.2e-15 | `FastCholesky` |
| 100 172 (317 x 316) | 632 | PR (`#2772`) | 5 508–5 655 | 3 390–3 507 (+51%) | 944 | 787–821 | 1.4e-16 | `FastCholeskyRefined`, max diff `2.2e-9` |

### Default-path cost and escalation

- At `10k–40k`, the `+5.9%` to `+8.0%` warm overhead (and `+6–9%` cold) comes from the post-solve forward-error estimates on moving problems (`ConstantProbeError` and one-step `RefinementStepError` on active axes); outputs remain bit-identical to `master`.
- At `~100k` (`316 x 316`, `317 x 316`), `kappa(Q_ff)` pushes the one-step fast forward-error estimate past `RelativeTolerance` (`1e-8`), so `TryRefineFastCholesky` runs DD residual refinement steps on the existing `Q` Cholesky factor (`FastCholeskyRefined`, `+48–51%` warm time), cutting `Residual` ~8–9x (`1.1–1.2e-15` -> `1.3–1.4e-16`) with max vertex difference `1.2e-9` (`316 x 316`) and `2.2e-9` (`317 x 316`) vs `master` on `[0,1]^2` (up to `~3e-7` on larger-span grids).

### Escalated interior-sliver timings

Single cold runs on planar grids with an interior sliver row (`dy = eps`): uniform shift `(1, 2, 3)` and tip sine bend `(0, 0, 0.1 * diag * sin(pi * u))`:

| Grid (vertices) | Handles | Load | `eps` | `master` | PR (`#2772`) |
|---|---:|---|---:|---|---|
| `201 x 100` (20 100) | 402 | shift | `1e-2` | `1.29 s` `Success` (err `6.3e-8`) | `1.72 s` `Success` (`FastCholeskyRefined`, err `0.0`) |
| `201 x 100` (20 100) | 402 | shift | `1e-8` | `0.72 s` `LinearSolveFailed` | `2.71 s` `Success` (`EscalatedSparseQR`, err `0.0`) |
| `201 x 100` (20 100) | 402 | bend | `1e-4` | `1.34 s` `Success` (res `1.5e-13`, err `1.4e-3`) | `1.78 s` `Success` (`FastCholeskyRefined`, res `2.1e-16`) |
| `201 x 100` (20 100) | 402 | bend | `1e-6` | `1.39 s` `Success` (res `4.7e-11`, err `8.61`) | `2.77 s` `Success` (`EscalatedSparseQR`, res `1.7e-16`) |
| `401 x 253` (101 453) | 802 | shift | `1e-2` | `2.52 s` `Success` (err `9.4e-7`) | `3.88 s` `Success` (`FastCholeskyRefined`, err `0.0`) |
| `401 x 253` (101 453) | 802 | bend | `1e-2` | `4.18 s` `Success` (res `1.7e-15`, diff `5.1e-6`) | `5.25 s` `Success` (`FastCholeskyRefined`, res `1.9e-16`) |
| `401 x 253` (101 453) | 802 | shift | `1e-8` | `1.68 s` `LinearSolveFailed` | `5.62 s` `ResourceLimit` (see [#2787](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/2787)) |
| `401 x 253` (101 453) | 60 | shift | `1e-2` | `2.33 s` `Success` (err `9.9e-7`) | `3.71 s` `Success` (`FastCholeskyRefined`, err `0.0`) |
| `401 x 253` (101 453) | 60 | shift | `1e-8` | `1.77 s` `LinearSolveFailed` | `8.14 s` `ResourceLimit` (see [#2787](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/2787)) |

The `400 000 000`-op Givens work budget (`MaxMatrixContributions * 40`) caps escalated `SparseQR` (`Status.ResourceLimit` in `~5.3–5.6 s` standalone for 802 handles, `~6.2 s` isolated under test harness). Once `SparseQR` is entered, the **QR work charge** (`LastQrWork`) is exact across `Similarity.All()`, 90° rotations, mirrors, `x/y` swaps, and random renumberings when 1-WL refinement separates vertices or yields automorphism orbits (via 1-WL ordering and structural-zero preservation). On non-symmetric graphs that 1-WL cannot split, status can still flip near the `400M` budget under rotation or mirroring, and **routing to `SparseQR` is not permutation- or frame-invariant** (pre-QR fast assembly/escalation gates and multi-component `compMinRank` ordering remain order-dependent); see [#2787](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/2787), [#2841](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/2841), and [#2829](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/2829).
