# Scan Surface Reconstruction Study (Stage 0 Owner Decision Note)

Status: **Stage 0 study only — no code implementation.** Respects the deferral of `#887` (Screened Poisson, closed as not planned on 2026-11-15) and open item `#3426` (`PointCloudSurface` refuses thin walls and scan-like clouds with `AmbiguousOrientation`).

This note inspects the current `gs.PointCloudNormals` and `gs.PointCloudSurface` pipeline, catalogs its failure modes on thin walls, partial scans, and `AmbiguousOrientation`, and compares two candidate next directions: **Dipole / Iterative Winding-Number Normal Orientation** versus **Screened Poisson Surface Reconstruction**.

---

## 1. Current Pipeline Inspection

`gs.PointCloudSurface` (`mesh_ops/PointCloudSurface.cs`) executes three stages:

1. **Normal estimation (`gs.PointCloudNormals`, `mesh_ops/PointCloudNormals.cs`):**
   - Merges exact duplicate coordinates and normalizes points into a power-of-two unit frame.
   - Fits unoriented tangent planes via 16-nearest-neighbor PCA (`Neighbors = 16`) and estimates `Spacing` (median 6th-neighbor distance divided by `sqrt(6 / pi)`) and `NoiseSigma` (square root of the median smallest covariance eigenvalue normalized by `k - 3`).
   - Builds an enclosing, closed, self-intersection-free shell with `MeshAlphaWrap` using `Alpha = max(2.5 * Spacing, 6.5 * NoiseSigma)` (escalated up to `MaxEscalations = 3` times by `1.6x` when auto-selected and `ConfidentFraction < MinConfidentFraction = 0.9`).
   - Casts two exact-parity probes (`p + d * n` and `p - d * n`, `d = 1.5 * (Alpha + Offset)`) against the wrap via `MeshBatchQueries.IsInsideBatch`. Points whose probes fail to separate inside from outside are left unconfident (sign guessed from nearest wrap point only).
   - Applies two post-hoc confidence-stripping filters (never flips signs): `RejectFarFromWrap` (`0.9 * Alpha` reach limit) and `RejectExitThroughSamples` (ray-exit cylinder check for thin-wall cross-exits).
   - Optional `ScannerPositions` override probe decisions by turning each axis toward its sensor, checking line-of-sight blocking (`MaxBlockedFraction = 0.04`) and wrap-probe contradiction (`CheckScannerAgainstProbes`, 3% threshold).

2. **Blended implicit field:**
   - Computes `PointAABBTree3.FastWindingNumber` over deduplicated oriented points with per-point disc area weights (`pi * d_j^2 / (j + 1)`, `j = min(8, k - 1)`).
   - Evaluates the `0.5` iso-surface of `(0.5 - w(p)) * s` inside `HoleFactor = 1.5` local spacings of the nearest sample, smoothly blended over `[1.5, 2.25]` local spacings into the signed distance of the alpha wrap so large gaps close watertight.

3. **Contouring and cleanup:**
   - Traces near-surface cells (`EvaluateNearSurfaceOnly`) and runs `MarchingCubes` on a uniform grid (`CubeSize = Spacing / 2.5`, hard cap `MaxGridNodes = 20_000_000`).
   - Removes closed noise-bubble components smaller than `MinComponentAreaFraction = 0.05` of the largest component, then validates closure, finiteness, single component, `MeshRobustRepair.FindDefects` (excluding both `DegenerateTriangles` and self-intersection checks), and `MaxUncoveredFraction = 0.01` within `CoverFactor = 4` local spacings.

---

## 2. Documented Failure Modes

### 2.1 Thin Walls (`#3426`, `#3428`, `#3465`)

- **Probe blind zone:** The two-sided wrap probe requires the inner probe `p - 1.5 * (Alpha + Offset) * n` to sit inside the wrap while the outer probe sits outside. Any wall thinner than roughly `2 * 1.5 * (Alpha + Offset)` causes both probes to land outside the wrap, stripping confidence and triggering `AmbiguousOrientation`.
- **Sub-spacing silent inversion:** As documented in `PointCloudNormals`, walls of `1` to `2.5` `Spacing` cannot be distinguished from noise. They can return `NormalsStatus.Success` with roughly half their signs wrong, producing a filled solid downstream.
- **Asymmetric sampling across walls:** With roughly 10x fewer samples on one face, the wrap follows the dense face and bubbles or passes through the sparse face. `ConfidentShareByArea` (`75%` area threshold, capped at `16x` median `d6^2`) and `ConfidentShareBesideBubbles` catch many cases, yet walls thinner than the sparse-side spacing can still slip through as `Success` with the dense side inverted.
- **Late warning only:** `SecondSheetSuspected` flags `67/80` wrong sparse-wall runs and `83/83` equally sampled thin walls on low-noise synthetic tests, but drops off under noise (`>= 0.18 * Spacing`) and does not correct any normal sign.

### 2.2 Partial Scans and Open Sheets

- **No topological outside:** `PointCloudNormals` fundamentally assumes the sample set bounds a solid. An open wall, partial elevation scan, façade, or single-sided interior room scan has no enclosed interior; both probes land in the unbounded complement, yielding `AmbiguousOrientation` and preventing `PointCloudSurface` from running at all (`NormalsFailed`).
- **Hole leakage and escalation distortion:** Gaps wider than `Alpha` allow the alpha wrap to carve through the interior. Auto-escalation widens `Alpha` up to `4.096x`, which recovers closed solids with missing patches but further widens the thin-wall blind zone and degrades sharp corners.
- **Interior viewpoints:** Without `ScannerPositions`, an object scanned from inside a cavity produces inverted normals. `PointCloudSurface` forces `CheckScannerAgainstProbes = true` because it requires outward normals for a closed solid, so room-interior scans cannot reuse it directly.

### 2.3 Grid Resolution, Bias, and Status Semantics

- **Uniform grid cost and memory:** `PointCloudSurface` uses a uniform lattice (`MaxGridNodes = 20_000_000`, ~162 MB dense node cache plus frontier/root memos). Large aspect-ratio scans or thin walls requiring fine `CubeSize` hit `GridTooLarge` or exceed the 20 s latency ceiling (for example, `51.3 s` at 500 m / 2 m on a real NRW tile in `LIGNITE_POINT_CLOUD_SURFACE.md`).
- **Negative volume bias and feature rounding:** Marching cubes at iso-value `0.5` rounds sharp corners and crests (`-1.4%` to `-3.2%` volume bias in `LIGNITE_POINT_CLOUD_SURFACE.md`), and the output is no longer guaranteed to enclose all points.
- **No partial/open-surface output:** `SurfaceStatus.Success` requires exactly one closed, manifold, outward-oriented component. Legitimate multi-part scans or open partial reconstructions fail as `NotClean` or `DataDropped`.
- **Single-scan dependence:** Prior to `PointCloudRegistration`, aligning multi-view partial scans required external registration before reconstruction could even see a complete closed cloud.

---

## 3. Option A vs. Option B Comparison

The two candidate upgrades solve **different layers** of the reconstruction problem and are complementary rather than mutually exclusive:

- **Option A — Dipole / Iterative Winding-Number Normal Orientation:** replaces or augments the alpha-wrap probe stage in normal orientation.
  - **Metzer et al. (2021), *Orienting point clouds with dipole propagation*, ACM TOG 40(4), Article 165:** propagates consistent signs across a neighborhood graph guided by an electric-dipole potential approximation of the surface, decoupling thin opposite walls where Euclidean MST jumps fail.
  - **Xu et al. (2023), *GCNO*, ACM TOG 42(4) (arXiv:2304.11605; full author list and article number unverified per `POINT_CLOUD_RECONSTRUCTION.md` §2):** optimizes point normal signs globally by regularizing the generalized winding-number field so values cluster sharply near `0` (outside) and `1` (inside) with low total boundary gradient.

- **Option B — Screened Poisson Surface Reconstruction (C2):** replaces the uniform winding-number contouring stage while still **requiring** oriented normals as input.
  - **Kazhdan & Hoppe (2013), *Screened Poisson surface reconstruction*, ACM TOG 32(3), Article 29 (DOI `10.1145/2487228.2487237`):** solves `nabla . (nabla chi) = div(V)` plus a point-value screening term on an adaptive octree with B-spline basis functions, setting the iso-value to the weighted average of `chi` at the samples.

| Criterion | Option A: Dipole / Winding-Number Orientation | Option B: Screened Poisson (Adaptive Octree) |
|---|---|---|
| Pipeline stage addressed | Normal orientation (input to FWN, Poisson, ICP) | Indicator-field solve & surface extraction (needs normals) |
| Fixes `#3426` thin walls? | **Yes (primary lever):** dipole / GWN energy separates closely spaced opposite sheets | **No by itself:** inverted input normals cause Poisson to inflate, pinch, or invert thin walls |
| Fixes partial / open scans? | **Partial:** keeps consistent tangent orientation on open sheets; still needs trimming for watertightness | **Partial:** produces smooth watertight closure with extrapolation unless trimmed by density / wrap |
| Fixes `#887` smoothness / bias? | **No:** keeps existing `PointCloudSurface` marching-cubes bias and rounding | **Yes (primary lever):** smoother surface, point interpolation via screening, adaptive octree detail |
| Reuses existing library blocks? | High: `PointAABBTree3.FastWindingNumber`, `SymmetricEigenSolver`, `PointTree`, `gParallel` | Medium: `SparseSymmetricCG` / `SparseCholesky` exist; octree B-spline discretization & multigrid are missing |
| Implementation tier & effort | **M** (1-2 PRs; no octree or multigrid solver; ~300-600 lines plus tests) | **L** (multi-PR: adaptive octree, B-spline stiffness/mass assembly, multigrid/CG, density trimming) |
| Determinism & `2^k` invariance | Good: pure `CoreMath` / algebraic energy and canonical ordering; exact power-of-two normalization | Harder: octree depth/padding, multigrid smoothing order, and solver tolerances must stay deterministic |
| Licensing risk | Low: clean-room from published papers (no GPL/AGPL code) | Low if clean-room from Kazhdan & Hoppe (2013); note PoissonRecon reference code is MIT (check before any read) |
| Main failure / risk | Global non-convex optimization (GCNO) can be slow on large clouds or settle in flipped local minima on disjoint cavities | High code volume and memory tuning; unbounded hallucinated sheets across huge gaps unless trimmed |

Note: **iPSR** (Hou et al., *Iterative Poisson surface reconstruction*, ACM TOG 41(4), Article 128, 2022) couples both stages in an outer loop, but requires building Screened Poisson first (tier L+) and inherits its solver and hallucination risks.

---

## 4. Measured Baseline Context (Already in Repo)

No new benchmarks were executed in this Stage 0 study (edit-only scope). Existing measurements already recorded in the repository frame the decision:

- `POINT_CLOUD_RECONSTRUCTION.md` §8 (`PointCloudSurface` on 6000-point torus, `CubeSize = Spacing / 2.5`): clean mean deviation `0.0073` vs. `0.0096` wrap, `noise 1%` mean `0.034` vs. `0.129` wrap (`362` bubbles removed, `2.82%` area), hole bridged with `2.1%` wrap area.
- `POINT_CLOUD_RECONSTRUCTION.md` §8 (#3412 speed update): near-surface evaluation reduced a 20k-point sphere from `41 s` to `8 s` on 4 cores.
- `LIGNITE_POINT_CLOUD_SURFACE.md`: real NRW tile 500 m / 2 m (`149,597` points) took `51.3 s` in `PointCloudSurface` with `-1.4%` volume bias, compared with `3.0 s` for `MeshAlphaWrap` (`+0.33%` offset bias) and `0.3 s` for height-field `TerrainDualContouring`.

---

## 5. Pre-Registered Recommendation & Decision Gate

**Recommendation: keep `#887` (Screened Poisson) deferred, and treat Option A (Dipole / Winding-Number Orientation) as the first candidate if `#3426` becomes prioritized.**

Rationale:

1. **Root-cause order:** Screened Poisson cannot fix `#3426` because `PointCloudSurface` fails in `PointCloudNormals` before any surface field is built. Improving orientation unlocks thin walls and multi-view partial scans for both the existing `FastWindingNumber` surface path and any future Poisson path.
2. **Existing prerequisite unlocked:** Multi-view scan alignment (`gs.PointCloudRegistration`, WP 5F) now provides a path to combine partial scans into denser, closed clouds before invoking `PointCloudNormals` / `PointCloudSurface`, which may reduce `#3426` pressure in real workflows without adding a solver.
3. **Lower cost and risk:** Option A is tier M and directly reuses `PointAABBTree3.FastWindingNumber` and deterministic `2^k`-normalized k-d tree queries, whereas Option B is tier L requiring an adaptive octree B-spline solver that duplicates a large standalone codebase.

### Proposed Owner Decision Gate

Do **not** schedule implementation until an actual scan use case triggers one of the following measurable gates:

- **Gate for Option A (orientation upgrade for `#3426`):** A benchmark of real or procedural thin-wall and partial-scan clouds (thickness `1.0` to `2.5` `Spacing`, plus open shells and asymmetric-density walls) shows unacceptable `AmbiguousOrientation` or silent-inversion rates even after multi-scan registration with `PointCloudRegistration` (and without `ScannerPositions`). Require Option A to outperform the alpha-wrap probe on those clouds while preserving `>= 99%` accuracy and `Similarity.All()` invariance on the existing `PointCloudNormalsTests` suite.
- **Gate for Option B (Screened Poisson, reopening `#887`):** Only after reliable normals exist on the target scans, demonstrate a concrete quality or aspect-ratio gap where `PointCloudSurface` (`CubeSize` tuned, post-`#3412` near-surface evaluation) fails user accuracy, smoothness, or `< 20 s` latency requirements on real oriented clouds.

---

## 6. References

- Barill, G., Dickson, N. G., Schmidt, R., Levin, D. I. W., & Jacobson, A. (2018). *Fast winding numbers for soups and clouds*. ACM TOG 37(4), Article 43.
- Berger, M., Tagliasacchi, A., Seversky, L. M., Alliez, P., Guennebaud, G., Levine, J. A., Sharf, A., & Silva, C. T. (2017). *A survey of surface reconstruction from point clouds*. Computer Graphics Forum 36(1), 301–329.
- Hoppe, H., DeRose, T., Duchamp, T., McDonald, J., & Stuetzle, W. (1992). *Surface reconstruction from unorganized points*. SIGGRAPH 1992, 71–78.
- Hou, F., Wang, C., Wang, W., Qin, H., Qian, C., & He, Y. (2022). *Iterative Poisson surface reconstruction (iPSR) for unoriented points*. ACM TOG 41(4), Article 128 (`arXiv:2209.09510`).
- Kazhdan, M., & Hoppe, H. (2013). *Screened Poisson surface reconstruction*. ACM TOG 32(3), Article 29 (DOI `10.1145/2487228.2487237`).
- Metzer, G., Hanocka, R., Zorin, D., Giryes, R., Panozzo, D., & Cohen-Or, D. (2021). *Orienting point clouds with dipole propagation*. ACM TOG 40(4), Article 165 (`arXiv:2105.01604`).
- Xu, R., Dou, Z., Wang, N., Xin, S., Tu, C., et al. (2023). *Globally consistent normal orientation for point clouds by regularizing the winding-number field* (GCNO). ACM TOG 42(4) (`arXiv:2304.11605`; complete author list and article number unverified, see `POINT_CLOUD_RECONSTRUCTION.md` §2).
