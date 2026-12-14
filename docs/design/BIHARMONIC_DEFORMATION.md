# Biharmonic displacement deformation (#886)

`BiharmonicMeshDeformer` moves a few handle vertices to given targets and lets the rest of the mesh follow with the
smoothest displacement field, in the sense of the squared cotangent Laplacian. It is a displacement solve with point
constraints. It is **not** the bounded biharmonic *weights* of the paper (no bounds, skinning weights, affine handle
frames or volumetric domains) and it is not ARAP (#896).

## Method

For each connected component, with displacement `u` per vertex and `u = target - rest` at each handle, minimize
`1/2 u^T L^T M^-1 L u` independently for x, y and z.

- `L` is the symmetric cotangent stiffness matrix of the rest triangles.
- `M` is diagonal, one third of each incident triangle's area per vertex (barycentric lumping). It stays positive on
  obtuse triangles, where the Voronoi mass of Meyer et al. does not, which is why it was chosen.
- With `Q = L^T M^-1 L`, the fast path assembles `Q_ff u_f = -Q_fc u_c` and factors it once with `SparseCholesky`.
- After the fast solve, a constant-translation probe (`|u_f - 1|`), a one-step double-double residual refinement check,
  and the stationarity `Residual` check test accuracy against `max(RelativeTolerance, 1e-14)` (or
  `max(RelativeTolerance, 1e-15)` for `Residual`). If `Q` overflows, Cholesky fails, or any check fails,
  `BiharmonicMeshDeformer` escalates per connected component without squaring `kappa(M^-1/2 L)`:
  1. Re-assemble `L` with Knuth `TwoSum` / Dekker `TwoProduct` double-double off-diagonals and exact negative row sums.
  2. For small handle counts (`nc <= 64`, `nf * nc <= 2e6`), solve the mixed KKT Schur complement on `L_ff` (power-of-two
     equilibrated Cholesky with double-double iterative refinement), verify partition of unity `L_ff^-1 L_fc 1 = -1`,
     guard `|S^-1|_inf` conditioning, run a full constant-1 translation probe through Schur (`axis == 3`), and bound
     forward displacement sensitivity to `rc` uncertainty via `sum_c (|S^-1| ec)_c * |L_ff^-1 (M_f W_c)|` (avoiding both
     `S^-1` and obtuse `L_ff^-1` sign cancellation as well as tiny-mass underflow).
  3. Otherwise (or if `L_ff` is indefinite/inaccurate), solve the column-scaled least-squares problem `M^-1/2 L_f D` via
     George & Heath (1980) row-by-row Givens sparse QR with Björck (1967) CSNE double-double residual refinement and a
     constant-reproduction forward-error gate.

Sources are in [SOURCES.md](../SOURCES.md): Jacobson et al. 2011 sections 3.1 and 3.4, Pinkall and Polthier, Meyer et al.,
Botsch and Sorkine, George and Heath 1980, Björck 1967/1996, Higham 2002, Knuth 1969, and Dekker 1971. No external code
was read.

## Behaviour

- The input mesh is not modified. The result is a copy with the handles imposed exactly (bit for bit); vertex normals
  are recomputed when present.
- Every connected component needs at least one handle (isolated vertices count), otherwise `UnanchoredComponent`.
- Each component is normalized (rest radius, and the largest handle displacement) before assembly, so the result does
  not depend on the unit or on tiny motions of a huge mesh. Scaling by a power of two gives the same result bit for bit
  (`Similarity.All()` test); escalation scaling uses exact powers of two (`MathUtil.FloorLog2`, `ExactPoint3.ScaleB`).
- If every vertex of the mesh is a handle, the solve is skipped (`Iterations = 0`, `Residual = NaN`) after an exact
  check that no triangle is degenerate. In a mixed mesh, a component whose vertices are all handles is not assembled, but
  the other components are solved (`Iterations = 1`).
- Translation of all handles by the same vector moves every vertex by it (to tolerance). A rigid motion given on **all**
  vertices is reproduced exactly. A rigid rotation given on only a *subset* is not extended: the linear energy is not
  rotation-invariant, so the free vertices are not rotated rigidly with it. Use ARAP for that.
- `Status`: `Success`; `InvalidInput` (null or empty mesh, null handles, unknown handle id, non-finite coordinates or
  settings); `UnanchoredComponent`; `DegenerateTriangle` (exact zero-area test); `NumericalRange` (overflow or underflow
  of a weight, a dot product with a term that underflows to exactly zero, a handle motion that the normalization flushes to
  zero, a non-finite intermediate); `LinearSolveFailed` (factorization fails or forward-error / residual bounds exceed
  `RelativeTolerance`); `NonFiniteResult`; `ResourceLimit`. `Mesh` is null unless `Success`.
- `Residual` is the backward-error stationarity check normalized per vertex against `RelativeTolerance` (default `1e-8`).
  Because ill-conditioned sliver vertices inflate its denominator, escalation and failure are gated on actual forward
  step and constant-translation error rather than `Residual` alone, preventing silent corrupt `Success` results (#2656).
- Terms below half an ulp of a matrix entry, and the part of `target - rest` below half an ulp of the target, are rounded
  away like in any floating-point assembly. Rejected instead as `NumericalRange` are losses that remove a whole quantity:
  a dot-product term that underflows to zero, a handle motion flushed to zero by normalization, and intermediate overflow.
- Limits: `MaxMatrixContributions` (default 10^7 uncompressed outer-product entries) bounds assembly and `SparseQR` fill
  (`2 * MaxMatrixContributions` nonzeros). The solver is deterministic (no libm/FMA; fast `SparseCholesky` keeps its
  deterministic `Array.Sort`/`gParallel.ForRange` ordering, while `Schur`/`SparseQR` escalation runs strictly serial
  without `Array.Sort`) and runs one `Compute` at a time per instance without reusing factors across calls.

## Tests

- [`BiharmonicMeshDeformerTests.cs`](../../tests/geometry3Sharp.Tests/BiharmonicMeshDeformerTests.cs): independent unit-square
  (`z_2 = 3/4`), `Similarity.All()`, reuse, translation, all-vertex rigid motion, invalid/disconnected/degenerate inputs,
  extreme-range cases, `MaxMatrixContributions`, and an independent dense reference solve on obtuse triangles.
- [`BiharmonicDefectTriageTests.cs`](../../tests/geometry3Sharp.Tests/BiharmonicDefectTriageTests.cs): analytic paraboloid
  canary (`u = x^2 + y^2`), CAD-like slivers failing silently or returning `LinearSolveFailed` on `master`, `nc > 64`
  `SparseQR` escalation, unsolvable `1e-16` sliver rejection, mixed-conditioning components, `Similarity.All()`
  bit-identity on escalated paths, and `StationarityScaled` overflow fallback.
- [`BiharmonicSolvePathTests.cs`](../../tests/geometry3Sharp.Tests/BiharmonicSolvePathTests.cs): internal `SolvePath`
  dispatch checks and `ComputeAbsScaledInverse` / `TrySolveComponentSchur` mixed-sign sensitivity tests
  (including obtuse `L_ff^-1`, tiny-mass underflow, and near-singular `S` guards).
  Hand mutations killed: disabling the constant probe, dropping exact row sums, zeroing DD refinement steps, disabling
  `SparseQR`, dropping the forward-error gate, disabling diagonal equilibration, disabling `Schur`, disabling Schur
  `axis == 3` / `rc`-perturbation gates, using signed `S^-1 (+ec)` sensitivity, using non-negative `L_ff^-1 (bd)` sensitivity,
  and disabling the `|S^-1|_inf` conditioning guard (`M1`–`M11`).

## Benchmark

[`benchmarks/BiharmonicDeformationBenchmark`](../../benchmarks/BiharmonicDeformationBenchmark/README.md): a grid with
the left column fixed and the right column moved; 10k vertices about 0.26 s, 100k about 4.5 s warm.

## Parked: certified accuracy

An opt-in mode that returned a *proved* bound on the position error (interval arithmetic: a dense interval solver
up to 16 vertices, and a sparse spectral certificate with geometric path bounds up to 100k vertices) was developed in this PR
and then parked by the owner decision of 2026-11-16 (ship the core, certify later). It is preserved unchanged,
with its design notes (`BIHARMONIC_IMPLEMENTATION_PLAN.md`, `BIHARMONIC_CERTIFICATE_PROOF.md`), probes and results, on the
branch [`claude/biharmonic-certificate-parked`](https://github.com/HarmenGrosseDeters/geometry3Sharp/tree/claude/biharmonic-certificate-parked).
Its open gates are #980 (the aligned 100k grid does not certify, cold runs take 25 to 60 s) and #976 (a 20 s tail on
one 10k certificate). It is not part of the library and was never in a release, so adding it later is an addition to the API.
