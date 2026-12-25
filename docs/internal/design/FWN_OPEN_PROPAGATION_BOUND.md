# Certified Fast-Winding Order-3 / Order-4 Bound & Open-Mesh Sign Propagation

- **Scope:** `DMeshAABBTree3.EnsureFastWindingBoundCache`, `DMeshAABBTree3.FastWindingNumberWithBound`, and open-mesh sign propagation in `WindingNumberOctree` (PR #2712, `#2427`).
- **Status:** Active only for `DMeshAABBTree3.FWNBeta >= 2.0` and `FWNApproxOrder == 2` on large single-mesh open or inconsistently oriented inputs (`Mesh.TriangleCount >= 32768`, `0 < openEdges <= 1024`). Below `FWNBeta = 2.0` or when `FWNApproxOrder != 2`, `WindingNumberOctree` takes the exact same evaluation path as `master` (bit-identical and run-to-run deterministic across parallel executions, including at low `FWNBeta <= 0.8`).

---

## 1. Why Fixed Margins and Low `FWNBeta` Fail

1. **Order-2 Far-Field Error Scales Without a Fixed Constant:**
   For `FastTriWinding.EvaluateOrder2Approx`, each expanded cluster $C$ with area $A_C$, expansion radius $R_C$, and distance $d_C > \beta R_C$ can incur worst-case error up to
   $$|e_C(\mathbf{q})| \le \frac{A_C}{4\pi d_C^2}\, \frac{\rho^2(3 - 2\rho)}{(1 - \rho)^2}, \qquad \rho = \frac{R_C}{d_C} < \frac{1}{\beta}.$$
   Stacking parallel patches (`TwoParallelPatches` with total area $A = \pi$ or $4\pi$) places multiple dipole errors in phase so any fixed constant margin (e.g. `0.05` or `1e-9`) can certify a false inside/outside sign whenever $|w_{\text{FWN}} - w_{\text{exact}}| > |w_{\text{FWN}} - w_{\text{iso}}|$.
2. **Parallel Order Dependence Below `FWNBeta = 2.0`:**
   On `FWNBeta <= 0.8` (and generally without a rigorous bound certificate), near-cutoff errors exceed a small constant buffer and parallel thread order changes which neighbour seeds propagate first, producing non-deterministic outputs across runs (`3` hashes observed on open spheres at `FWNBeta <= 0.8`). Requiring `FWNBeta >= 2.0 && FWNApproxOrder == 2` plus a provable per-node error bound keeps low-$\beta$ runs bit-identical to `master` while certifying `95.78 %`–`96.72 %` of `SurfaceCells` nodes on Thingi10K `113906` at $\beta = 2.0$.

---

## 2. Exact Order-3 Octupole Tensor & Order-4 Remainder Derivation

### 2.1 Setup & Parameterization (Matching `FastTriWinding`)

For a cached BVH cluster $C$ with stored expansion center $\mathbf{p}_C = \text{FastWindingCache}[iBox].\text{Center}$ and radius $R_{\text{bound}} = \max\!\big(R_C,\; \max_{\mathbf{v} \in C} \|\mathbf{v} - \mathbf{p}_C\|\big)(1 + 10^{-12})$ (strictly bounding every vertex of $C$ around the exact stored center double $\mathbf{p}_C$, immune to $\sqrt{\cdot}$ rounding), consider a query $\mathbf{q}$ passing `can_use_fast_winding_cache`:
$$\mathbf{r} = \mathbf{p}_C - \mathbf{q}, \qquad d = \|\mathbf{r}\|, \qquad \hat{\mathbf{u}} = \frac{\mathbf{r}}{d}, \qquad \rho = \frac{R_{\text{bound}}}{d} < \frac{1 + 10^{-12}}{\beta} < 1.$$
For every point $\mathbf{x} = \mathbf{p}_C + \boldsymbol{\delta}$ on triangle $T_i \subset C$ with unit normal $\mathbf{n}_i$ and area $a_i$, let $\mathbf{y}(s) = \mathbf{r} + s\boldsymbol{\delta}$, $y(s) = \|\mathbf{y}(s)\|$, and $s \in [0, 1]$. The solid-angle integrand is
$$g_i(s) = \frac{1}{4\pi} \frac{\mathbf{n}_i \cdot \mathbf{y}(s)}{y(s)^3}.$$
Its derivatives along $\mathbf{y}'(s) = \boldsymbol{\delta}$ are
$$g_i'(s) = \frac{1}{4\pi}\left[\frac{\mathbf{n}_i \cdot \boldsymbol{\delta}}{y^3} - \frac{3(\mathbf{n}_i \cdot \mathbf{y})(\mathbf{y} \cdot \boldsymbol{\delta})}{y^5}\right],$$
$$g_i''(s) = \frac{1}{4\pi}\left[-\frac{6(\mathbf{n}_i \cdot \boldsymbol{\delta})(\mathbf{y} \cdot \boldsymbol{\delta})}{y^5} - \frac{3(\mathbf{n}_i \cdot \mathbf{y})\|\boldsymbol{\delta}\|^2}{y^5} + \frac{15(\mathbf{n}_i \cdot \mathbf{y})(\mathbf{y} \cdot \boldsymbol{\delta})^2}{y^7}\right].$$
Evaluating at $s = 0$ reproduces `FastTriWinding.EvaluateOrder2Approx`:
- $\sum_{i \in C} \int_{T_i} g_i(0)\, dS = \frac{1}{4\pi d^3} \mathbf{r} \cdot \sum_{i \in C} a_i \mathbf{n}_i$ (`Order1Vec`),
- $\sum_{i \in C} \int_{T_i} g_i'(0)\, dS = \big(\sum_{i \in C} a_i (\bar{\mathbf{x}}_i - \mathbf{p}_C) \otimes \mathbf{n}_i\big) : \nabla^2 G(\mathbf{r})$ (`Order2Mat`, exact because $\boldsymbol{\delta}$ is affine on $T_i$).

By Taylor's theorem with integral remainder at order 3 around $s = 0$:
$$e_C(\mathbf{q}) = w_{\text{exact}, C}(\mathbf{q}) - w_{\text{FWN}, C}(\mathbf{q}) = \underbrace{\sum_{i \in C} \int_{T_i} \frac{1}{2} g_i''(0)\, dS}_{T_3(C, \mathbf{q})} + R_4(C, \mathbf{q}),$$
where
$$\frac{1}{2} g_i''(0) = \frac{3}{8\pi d^4}\Big[(\mathbf{n}_i \cdot \hat{\mathbf{u}})\big(5(\hat{\mathbf{u}} \cdot \boldsymbol{\delta})^2 - \|\boldsymbol{\delta}\|^2\big) - 2(\mathbf{n}_i \cdot \boldsymbol{\delta})(\hat{\mathbf{u}} \cdot \boldsymbol{\delta})\Big],$$
$$R_4(C, \mathbf{q}) = \frac{1}{2} \sum_{i \in C} \int_{T_i} \int_0^1 (1 - s)^2\, g_i'''(s)\, ds\, dS.$$

### 2.2 Exact Quadratic Rule & Signed Octupole Sum $T_3(C, \mathbf{q})$

On triangle $T_i$ with relative corners $\boldsymbol{\delta}_k = \mathbf{v}_{i,k} - \mathbf{p}_C$ ($k \in \{0, 1, 2\}$) and centroid $\bar{\boldsymbol{\delta}}_i = \frac{1}{3}(\boldsymbol{\delta}_0 + \boldsymbol{\delta}_1 + \boldsymbol{\delta}_2)$, the degree-2 integral is exact via the 4-point symmetric quadrature rule:
$$Q^{(i)}_{ab} = \int_{T_i} \delta_a \delta_b \, dS = \frac{a_i}{12}\Big(\delta_{0,a}\delta_{0,b} + \delta_{1,a}\delta_{1,b} + \delta_{2,a}\delta_{2,b} + 9\bar{\delta}_{i,a}\bar{\delta}_{i,b}\Big), \qquad 0 \le a \le b \le 2.$$
Caching $S_{c, ab}(C) = \sum_{i \in C} n_{i, c} Q^{(i)}_{ab}$ ($18$ symmetric scalars across $c \in \{0, 1, 2\}$) yields
$$T_3(C, \mathbf{q}) = \frac{3}{8\pi d^4}\sum_{c=0}^{2}\Big[\hat{u}_c\big(5\,\hat{\mathbf{u}}^T S_c \hat{\mathbf{u}} - \operatorname{tr}(S_c)\big) - 2\,(S_c \hat{\mathbf{u}})_c\Big].$$
Summing $T_3(C, \mathbf{q})$ **before** taking $|\cdot|$ over all expanded clusters $\mathcal{E}(\mathbf{q})$ preserves opposite-sheet and azimuthal cancellation:
$$\big|w_{\text{FWN}}(\mathbf{q}) - w_{\text{exact}}(\mathbf{q})\big| = \left|\sum_{C \in \mathcal{E}(\mathbf{q})} T_3(C, \mathbf{q}) + \sum_{C \in \mathcal{E}(\mathbf{q})} R_4(C, \mathbf{q})\right| \le \left|\sum_{C \in \mathcal{E}(\mathbf{q})} T_3(C, \mathbf{q})\right| + \sum_{C \in \mathcal{E}(\mathbf{q})} |R_4(C, \mathbf{q})|.$$

### 2.3 Order-4 Remainder Bounds ($B_{\text{Leg},4}$, $B_{\text{Tay},4}$, $B_{\text{dir},4}$)

Let $\widetilde{M}_3(C) = \sum_{i \in C} r_i \int_{T_i} \|\boldsymbol{\delta}\|^2\, dS$ with $r_i = \max_{k \in \{0,1,2\}} \|\boldsymbol{\delta}_k\|$. By convexity of $\|\cdot\|$ over $T_i$, $M_3(C) = \sum_{i \in C}\int_{T_i} \|\boldsymbol{\delta}\|^3\, dS \le \widetilde{M}_3(C)$.

1. **Legendre Multipole Tail $B_{\text{Leg},4}$:**
   Writing $\frac{\mathbf{y}}{\|\mathbf{y}\|^3} = \nabla_{\mathbf{q}}\frac{1}{\|\mathbf{r} + \boldsymbol{\delta}\|}$ in Legendre polynomials of $\delta / d$, degrees $m = 0, 1, 2$ match Order-1, Order-2, and $T_3$ identically, leaving
   $$R_4(C, \mathbf{q}) = \frac{1}{4\pi}\sum_{i \in C} \int_{T_i} \sum_{m=3}^{\infty} \mathbf{n}_i \cdot \nabla_{\mathbf{q}}\!\left(\frac{\|\boldsymbol{\delta}\|^m P_m(-\hat{\mathbf{u}}\cdot\hat{\boldsymbol{\delta}})}{d^{m+1}}\right) dS.$$
   Using $\big\|\nabla_{\mathbf{q}}\big(d^{-(m+1)} P_m(t)\big)\big\| = d^{-(m+2)}\sqrt{(m+1)^2 P_m(t)^2 + (1-t^2)P_m'(t)^2} \le \frac{m+1}{d^{m+2}}$ on $t \in [-1, 1]$, $\|\boldsymbol{\delta}\|^m \le \|\boldsymbol{\delta}\|^3 R_{\text{bound}}^{m-3}$, and $\sum_{k=0}^\infty (k + 4)\rho^k = \frac{4 - 3\rho}{(1-\rho)^2}$:
   $$|R_4(C, \mathbf{q})| \le \frac{\widetilde{M}_3(C)}{4\pi d^5}\,\frac{4 - 3\rho}{(1 - \rho)^2} =: B_{\text{Leg},4}(C, \mathbf{q}).$$
2. **Taylor-Integral Bounds $B_{\text{Tay},4}$ & $B_{\text{dir},4}$ (Comparison):**
   Differentiating $g_i''(s)$ gives $g_i'''(s) = \frac{3\|\boldsymbol{\delta}\|^3}{4\pi y(s)^5}\;\mathbf{n}_i \cdot \big[(15a^2 - 3)\hat{\boldsymbol{\delta}} + (15a - 35a^3)\hat{\mathbf{y}}(s)\big]$ where $a = \hat{\mathbf{y}}(s)\cdot\hat{\boldsymbol{\delta}} \in [-1, 1]$. With $\frac{1}{2}\int_0^1 (1-s)^2\,ds = \frac{1}{6}$, $\| (15a^2 - 3)\hat{\boldsymbol{\delta}} + (15a - 35a^3)\hat{\mathbf{y}} \|^2 = 175a^6 - 165a^4 + 45a^2 + 9 \le 64 = 8^2$, and $y(s) \ge d_{\min} = \max(d - R_{\text{bound}}, \operatorname{dist}(\mathbf{q}, \text{AABB}_C))$, this yields $B_{\text{Tay},4} = \widetilde{M}_3 / (\pi d_{\min}^5)$ and directional normal-cone bound $B_{\text{dir},4} = \frac{1}{8\pi d_{\min}^5}[12(h_C M_2 + \delta_n \widetilde{M}_3) + 20\mu_y \widetilde{M}_3]$.
   **Why production uses $B_{\text{Leg},4}$ directly:** at $\rho \le 0.5$ ($\beta \ge 2.0$), $(d/d_{\min})^5 = (1-\rho)^{-5}$ reaches $32\times$ at the cutoff, whereas $B_{\text{Leg},4}$ pays only $d^{-5}$ with $(4-3\rho)/(1-\rho)^2 \le 10$ — so $B_{\text{Leg},4}$ alone dominates $B_{\text{Tay},4}$ and $B_{\text{dir},4}$ and certifies the same `3,884 / 4,055` (`95.78 %`) nodes on `113906` without normal-cone storage.

### 2.4 Scale-Free (`2^k`) Normalization & Rounding Slop

To avoid $R^4$ / $R^5$ overflow/underflow at extreme $2^k$ scales (e.g. $2^{-100} .. 2^{+100}$), `FWNBoundInfo` stores dimensionless quantities normalized by `RBound`:
$$\tilde{S}_{c,ab} = \frac{S_{c,ab}}{R_{\text{bound}}^4}, \qquad \text{M3Norm} = \frac{\widetilde{M}_3}{R_{\text{bound}}^5},$$
evaluated via $\rho^4$ and $\rho^5$. Rounding slop on double/float accumulation and the `(float)` cast in `WindingNumberOctree` is absorbed by:
$$B_{\text{total}} = \left(\left|\sum T_3\right| + \sum B_{\text{Leg},4}\right)(1 + 10^{-6}) + 10^{-12}\big(1 + |w| + \sum |T_3|\big) + |w_{\text{orig}} - (\text{float})w_{\text{orig}}|.$$

### 2.5 Selective `split2` & Biot-Savart Edge Guard

- **Zero-allocation Pass 0 & `split2`:** Pass 0 (`flat_with_bound_num`) matches `FastWindingNumber` bit-for-bit with zero heap allocations and tracks the top-4 largest-$B_4$ clusters (`Top4Clusters`) on the stack. When Pass 0 fails $|w_{\text{orig}} - w_{\text{iso}}| > B_{\text{total}}$ with finite totals, `fast_winding_split2_fast` splits up to 2 largest-$B_4$ clusters 1 BVH level deeper for up to 2 rounds using a small inline pool (`SmallClusterPool`) and conservative subtraction slack, without re-walking the BVH (`95.78 %` to `96.72 %` certified on `113906` at `+0.01 %` extra visits).
- **Edge propagation (`WindingNumberOctree`):** A seed records `margin = |w_cert - WindingIso| - bound > 0`. Neighbours copy `Inside` across an axis edge `[a, b]` of length $h$ only when `triangles_overlap` on a `1e-3 * h`-padded box around `[a, b]` is false AND `edge_open_bound(mid, bestMargin) < bestMargin` (cumulative Biot-Savart bound $(h / (4\pi)) \sum_k w_k L_k / d_k^2$, with an `O(1)` bounding-box shortcut using `boxDist - halfSpan - 1e-12 * ...`), updating `remMargin = bestMargin - bound > 0`.

### 2.6 Sign-Only `NodeValue` Contract & Empirical Order Independence

- **Sign-only `NodeValue` magnitudes in open mode:** When open propagation is active (`DMeshAABBTree3.FWNBeta >= 2.0`, `FWNApproxOrder == 2`, `>= 32,768` triangles, `1..1024` open/inconsistent edges), `WindingNumberOctree.NodeValue` returns canonical inside/outside sentinels for certified seeds and propagated neighbours, vs raw `FastWindingNumber` floats for uncertified nodes. Over borderline surface-cell corners, parallel and serial thread schedules can alternate between canonical sentinels and raw floats (observed on 4 corners of crossing open spheres at `FWNBeta = 2.0`, grid 64), while signs agree. `WindingNumberOctree.NodeValue` magnitudes in open mode are therefore **sign-only** (`DualContouring` / Solidify uses `UnpropagatedNodeValue` on crossings and stays bit-identical across schedules).
- **Empirical sign-level order independence at $\beta \ge 2.0$:** Unlike the per-node remainder certificate itself, sign-level independence across parallel thread schedules at $\beta \ge 2.0$ is **empirical, not proven**: a propagated neighbour sign can differ from a later direct evaluation only if a node $b$ reaches uncertified evaluation on one schedule while another schedule propagates from a certified neighbour $a$, which requires the uncertified fast error $|e(b)|$ to exceed both $B_{\text{margin}}(a) - |e(a)|$ and $|w_{\text{exact}}(b) - w_{\text{iso}}|$. Across adversarial searches over $\approx 2.4\text{M}$ propagated nodes at $\beta \ge 2.0$, the worst observed ratio was $|e(b)| / |w_{\text{exact}}(b) - w_{\text{iso}}| = 0.13 < 1$.

---

## 3. Probe, Corpus Benchmarks & Hand Mutants

- **`113906` node bound probe (`4,055` nodes, exact `WindingNumber` checked on all `4,055`):**
  - `beta = 2.0`: `B_signed3_iso` (`B_Leg,4`) certifies `3,884 / 4,055` (`95.78 %`); `B_signed3_split2` certifies `3,922 / 4,055` (`96.72 %`, `+0.01 %` extra visits); `0` sign errors; `0` bound violations (`max |err| / B = 0.0720`).
  - `beta = 1.5`: `B_signed3_dir` certifies `453 / 4,055` (`11.17 %`), `B_signed3_split2` `657 / 4,055` (`16.20 %`); therefore open propagation is gated strictly to `FWNBeta >= 2.0 && FWNApproxOrder == 2`.
- **43-model Solidify corpus (`FWNBeta = 2.0`, 3 interleaved repeats vs `master`, plus exact sign checks):**
  - `113906` (`48,257` tris, `520` boundary edges): total `89,797 ms -> 58,998 ms` (`+34.3 %`), signing `72,760 ms -> 40,817 ms` (`+43.9 %`), evals `1,058,372 -> 472,672`, `19,304` propagated coarse nodes, `0 / 57,705` certified sign errors, bit-identical output hash.
  - `41940` (`43,770` tris, `232` boundary edges): total `15,474 ms -> 13,361 ms` (`+13.7 %`), signing `8,373 ms -> 6,341 ms` (`+24.3 %`), `47,336` propagated coarse nodes, `0` certified sign errors, bit-identical output hash.
  - All `43 / 43` corpus models are bit-identical to `master` at `FWNBeta = 2.0` with `0` certified sign errors; full `MeshRobustRepair` at default `FWNBeta = 1.5` is bit-identical on `113906` and `41940`.
- **Hand mutants (`OpenWindingPropagationTests`, 17 tests pass on clean code):**

| Mutant | Change applied | Killing test |
| :--- | :--- | :--- |
| `MA` | Omit `- halfSpan` in `edge_open_bound` box shortcut | `EdgeOpenBound_MatchesAnalyticFormula_ConservativeNearBoundary_AndScaleFreeAtExtreme2k` |
| `MC` | Replace `B_signed3_split2` with fixed `1e-9` margin | `OpenMesh_TwoParallelPatchesCanary_BoundSound_AndFixedMarginFails` |
| `MG` | Omit `1e-3 * h` overlap box padding | `OpenMesh_NeighbourEdgeOverlapPadding_KillsMutantMG`, `InconsistentlyOrientedMesh_UsesWeightTwo_AndZeroSignLeaks` |
| `MSeedFv` | Use `(float)wOrig > WindingIso` instead of `wCert > WindingIso` on `split2`-certified seeds | `OpenMesh_SplitCertifiedSeed_UsesCertifiedWindingSign_KillsMSeedFv` |
| `M_gate05` / `M_gate15` | Lower `FWNBeta >= 2.0` gate to `0.5` or `1.5` | `OpenMesh_ReuseBuildAndBuildOnGrid_EdgeCasesHandled`, `OpenMesh_LowFastWindingBeta_BehavesLikeMaster_AndDeterministicAcrossRepeats`, `OpenMesh_TwoParallelPatchesCanary_BoundSound_AndFixedMarginFails` |
| `M_T3zero` | Zero signed octupole term `t3 = 0.0` | `FastWindingErrorBound_FarAsymmetricPatch_RequiresSignedOctupoleTerm` |
| `M_T3term` | Drop `- 2.0 * suc` in `octupole_row` | `FastWindingErrorBound_FarAsymmetricPatch_RequiresSignedOctupoleTerm` |
| `M_Leg4` | Zero order-4 Legendre remainder `b4 = 0.0` | `FastWindingErrorBound_RandomProceduralOpenMeshes_ZeroViolations_AndExactSignCertification`, `OpenMesh_TwoParallelPatchesCanary_BoundSound_AndFixedMarginFails` |
| `M_RBound` | Halve `rBound = 0.5 * rMax` | `FastWindingErrorBound_RandomProceduralOpenMeshes_ZeroViolations_AndExactSignCertification` |
| `M_split2` | Bypass `fast_winding_split2_fast` fallback | `FastWindingErrorBound_RandomProceduralOpenMeshes_ZeroViolations_AndExactSignCertification`, `OpenMesh_TwoParallelPatchesCanary_BoundSound_AndFixedMarginFails` |
