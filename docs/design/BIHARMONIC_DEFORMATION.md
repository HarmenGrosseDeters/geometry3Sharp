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
- With `Q = L^T M^-1 L`, the fast path assembles `Q_ff u_f = -Q_fc u_c` (accumulating the constant-1 RHS `bOnes` alongside `Q`) and factors it once with `SparseCholesky`.
- After the fast solve, a constant-translation probe (`|u_f - 1|`), a one-step double-double residual refinement check,
  and the stationarity `Residual` check compute one-step error **estimates** against `max(RelativeTolerance, 1e-14)` (or
  `max(RelativeTolerance, 1e-15)` for `Residual`). If `Q` overflows, Cholesky fails, or any check fails,
  `BiharmonicMeshDeformer` re-assembles `L` with Knuth `TwoSum` / Dekker `TwoProduct` double-double off-diagonals and exact
  negative row sums, then escalates per case without squaring `kappa(M^-1/2 L)`:
  1. `FastCholeskyRefined`: if the existing `Q` Cholesky factor succeeded, apply up to 4 double-double residual refinement steps on `Q`
     and accept if constant-translation, step, and residual estimates pass (resolving mild slivers and large well-conditioned
     grids such as 100k at ~3 s instead of falling through to QR).
  2. `EscalatedSchur`: for small handle counts (`nc <= 64`, `nf * nc <= 2e6`), solve the mixed KKT Schur complement on `L_ff`
     (power-of-two equilibrated `SparseCholesky` with double-double iterative refinement), check partition of unity
     `L_ff^-1 L_fc 1 = -1`, guard `|S^-1|_inf` conditioning, run a constant-1 translation probe through Schur (`axis == 3`),
     and estimate forward displacement sensitivity to `rc` uncertainty via `sum_c (|S^-1| ec)_c * |L_ff^-1 (M_f W_c)|` (avoiding
     both `S^-1` and obtuse `L_ff^-1` sign cancellation as well as tiny-mass underflow). All forward and sensitivity checks are
     one-step error **estimates**, not proved position-error bounds.
  3. `EscalatedSparseQR`: otherwise (or if `L_ff` is indefinite/inaccurate), sorts component vertices and `AssembleExactRowSumLaplacian` triangles in canonical `(x,y,z)` coordinate order (power-of-two span-exponent edge scaling), orders columns symbolically with `CholeskyAnalysis`, and solves `M^-1/2 L_f D` via George & Heath (1980) row-by-row Givens sparse QR (raw-array R/work buffers) with Björck (1967) CSNE refinement and deterministic `40 * MaxMatrixContributions` work budget (`LastQrWork` invariant to vertex/triangle permutations).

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
  Clean grids within `RelativeTolerance` (e.g. `10k–40k`) keep `master`'s fast-path bits; clean `~100k` grids whose
  one-step fast forward-error estimate exceeds `RelativeTolerance` escalate to `FastCholeskyRefined` (`~1.2e-9`–`2.2e-9`
  max diff on `[0,1]^2` sine bend, up to `~3e-7` on larger-span `~100k` grids, tightening residual ~8–9x).
- If every vertex of the mesh is a handle, the solve is skipped (`Iterations = 0`, `Residual = NaN`) after an exact
  check that no triangle is degenerate. In a mixed mesh, a component whose vertices are all handles is not assembled, but
  the other components are solved (`Iterations = 1`).
- Translation of all handles by the same vector moves every vertex by it (to tolerance). A rigid motion given on **all**
  vertices is reproduced exactly. A rigid rotation given on only a *subset* is not extended: the linear energy is not
  rotation-invariant, so the free vertices are not rotated rigidly with it. Use ARAP for that.
- `Status`: `Success`; `InvalidInput` (null or empty mesh, null handles, unknown handle id, non-finite coordinates or
  settings); `UnanchoredComponent`; `DegenerateTriangle` (exact zero-area test); `NumericalRange` (overflow or underflow
  of a weight, a dot product with a term that underflows to exactly zero, a handle motion that the normalization flushes to
  zero, a non-finite intermediate); `LinearSolveFailed` (factorization fails or forward-error estimates / residual exceed
  tolerance); `NonFiniteResult`; `ResourceLimit` (matrix assembly exceeds `MaxMatrixContributions`, escalated `SparseQR` fill
  exceeds `2 * MaxMatrixContributions`, or escalated `SparseQR` Givens merge work exceeds `40 * MaxMatrixContributions`).
  `Mesh` is null unless `Success`.
- `Residual` is the backward-error check against `RelativeTolerance` (default `1e-8`), **not** a bound on the position
  error: for an ill-conditioned system (a very fine mesh with few handles) the positions can be less accurate than the
  residual suggests. Likewise, all fast and escalated forward and sensitivity checks are one-step **estimates** rather than
  proved position-error bounds; gating on both translation reproduction and one-step correction estimates prevents the
  silent corrupt `Success` results where sliver vertices inflated `Stationarity`'s denominator (#2656).
- `RelativeTolerance`: positive finite tolerance applied to both `Residual` and the forward-error estimates (floored at
  `1e-14` for the fast forward-error estimates and `1e-15` for the fast `Residual` escalation check); default `1e-8`.
- Terms below half an ulp of a matrix entry, and the part of `target - rest` below half an ulp of the target, are rounded
  away like in any floating-point assembly. Rejected instead as `NumericalRange` are losses that remove a whole quantity:
  a dot-product term that underflows to zero, a handle motion flushed to zero by normalization, and intermediate overflow.
- Limits: `MaxMatrixContributions` (default `10^7` uncompressed outer-product entries) bounds assembly, `SparseQR` fill
  (`2 * MaxMatrixContributions` nonzeros), and the escalated `SparseQR` Givens merge-work budget (`40 * MaxMatrixContributions`,
  i.e. `4e8` ops by default; Class B time cap returning `Status.ResourceLimit` in ~5.2 s standalone / ~8.5 s under test harness
  on 101k severe slivers, tracked in #2787). The solver is deterministic (no libm/FMA) and permutation-invariant on escalated
  paths across random vertex/triangle renumberings: `SparseCholesky` uses deterministic `gParallel.ForRange` and `Array.Sort`,
  `CholeskyAnalysis` uses deterministic `Array.Sort` plus `gParallel.ForRange` via `CholeskyNestedDissection` for `nf >= 5000`,
  and Schur / `SparseQR` run serially on canonically coordinate-sorted components and rows.

## Tests

- [`BiharmonicMeshDeformerTests.cs`](../../tests/geometry3Sharp.Tests/BiharmonicMeshDeformerTests.cs): independent unit-square
  (`z_2 = 3/4`), `Similarity.All()`, reuse, translation, all-vertex rigid motion, invalid/disconnected/degenerate inputs,
  extreme-range cases, `MaxMatrixContributions`, and an independent dense reference solve on obtuse triangles.
  Hand mutations that fail them: inverse masses replaced by 1, a non-uniform mass, a flipped constraint sign, handles not
  imposed, the underflow guard removed, the residual gate removed, the per-vertex residual normalization replaced.
- [`BiharmonicDefectTriageTests.cs`](../../tests/geometry3Sharp.Tests/BiharmonicDefectTriageTests.cs): public-API tests failing
  on `master`—analytic paraboloid canary (`u = x^2 + y^2`), CAD-like slivers, `nc > 64` `SparseQR` escalation, unsolvable
  `1e-16` sliver rejection, mixed-conditioning components, `Similarity.All()` bit-identity on escalated paths,
  `StationarityScaled` overflow fallback, non-constant sliver cancellation (`RefinementStepError`), and mild interior-sliver refinement.
- [`BiharmonicSolvePathTests.cs`](../../tests/geometry3Sharp.Tests/BiharmonicSolvePathTests.cs): internal `SolvePath` dispatch,
  `FastCholeskyRefined` & 101k `Slow` path/work-budget pins, permutation invariance across reversed/random vertex and triangle
  orders (`MinimumDegree` & `CholeskyNestedDissection`), `ComputeAbsScaledInverse` / `TrySolveComponentSchur` mixed-sign
  sensitivity tests, and dedicated gate tests (`poErr`, `axis == 3`, `schurTransErr`, fast/refined residual escalation,
  stalled `sStepErr`, `SparseQR` fill cap `2 * MaxMatrixContributions`, failed-escalation `NaN` residual reset, and `qrStepErr`).
  Unbundled single-gate hand mutations (`31` mutants in PR verification): `30/31` killed (`M1`–`M9`, `M11`–`M24`, `N2` refined
  `relTol`, `N9a`–`N9d` fill cap initial-insert & merge checks, `N13` `NaN` residual reset, `N14` canonical ordering); `M10` (`worstDx > relTol`)
  survived because `SparseCholesky`'s `1e-14` pivot floor and `Z[c]`'s 4-step `0.1` tolerance shadow it.

## Benchmark

[`benchmarks/BiharmonicDeformationBenchmark`](../../benchmarks/BiharmonicDeformationBenchmark/README.md): `[0,1]^2` grid with
the left column fixed and the right column moved; clean `10k–40k` warm medians keep fast-path bits (`0.20 s` at `10k`,
`0.48 s` at `23k` `+5.9%`, `0.87 s` at `40k` `+8.0%`); at `~100k` (`316x316`, `317x316`), `FastCholeskyRefined` runs in
`3.39–3.51 s` warm (`+48–51%`) while cutting `Residual` ~8–9x (`~1.2–2.2e-9` max diff vs `master`). Escalated 20k `1e-8`
slivers finish in `3.43 s` (5.25 s on `1e-6` sine bends where `master` gives error `8.61`), 101k mild slivers in `3.88 s`,
and 101k severe slivers (`eps = 1e-8`) hit deterministic `Status.ResourceLimit` in `5.25 s` (#2787).

## Parked: certified accuracy

An opt-in mode that returned a *proved* bound on the position error (interval arithmetic: a dense interval solver
up to 16 vertices, and a sparse spectral certificate with geometric path bounds up to 100k vertices) was developed in this PR
and then parked by the owner decision of 2026-11-16 (ship the core, certify later). It is preserved unchanged,
with its design notes (`BIHARMONIC_IMPLEMENTATION_PLAN.md`, `BIHARMONIC_CERTIFICATE_PROOF.md`), probes and results, on the
branch [`claude/biharmonic-certificate-parked`](https://github.com/HarmenGrosseDeters/geometry3Sharp/tree/claude/biharmonic-certificate-parked).
Its open gates are #980 (the aligned 100k grid does not certify, cold runs take 25 to 60 s) and #976 (a 20 s tail on
one 10k certificate). It is not part of the library and was never in a release, so adding it later is an addition to the API.
