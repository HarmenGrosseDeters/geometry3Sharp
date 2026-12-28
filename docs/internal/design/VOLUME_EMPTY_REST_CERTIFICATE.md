# Certified Empty-Rest Solid-Angle Cover for Volume IoU Checks (`#2142` Lever 2a)

*Proof note and measurements for `VolumeEmptyRestCertificate` (`mesh_ops/VolumeSampleStrata.cs`) and its integration into `MeshRepairMetrics.sample_region` (`mesh_ops/MeshRepairMetrics.Components.cs`).*

---

## 1. Problem

When a scene has more than `MeshRepairMetrics.MaxSampledComponents` (64) connected components, `sample_region` previously fell back to `WholeBox` (`clip`, the 1%-expanded scene AABB) plus two-stratum `SampleStrata` (core cells around component boxes + rest cells everywhere else; see [VOLUME_CHECK_SAMPLING.md](VOLUME_CHECK_SAMPLING.md)).

Because an open mesh component can induce generalized winding number $w(p) > 0.5$ outside its own AABB, uncertified `SampleStrata` had to keep a non-zero rest stratum weight $V_{\text{rest}} = V_{\text{clip}} - V_{\text{core}}$ in the Horvitz–Thompson estimator and form a 16-corner Bonferroni-corrected Wilson interval (`BonferroniZ(z, 4)`). On sparse multi-part scenes such as `PlateScene(17)` (84 components in a $60 \times 60 \times 60$ box, solid volume $\approx 0.68$, $V_{\text{rest}} / V_{\text{core}} \approx 10^3$), even an exact self-comparison ($\text{IoU} = 1.0$) could not early-stop: zero hits in the rest stratum only certify $a_{\text{rest}} \le z^2 / (n_{\text{rest}} + z^2)$, which multiplied by $V_{\text{rest}}$ keeps $\text{IoU}_{\text{low}} \approx 0.0088 < 0.99$ all the way to the full `103,125`-sample budget.

**Lever 2a** replaces the uncertified rest stratum with an **exact mathematical certificate**: a finite union of axis-aligned boxes $U \subseteq \text{clip}$ whose complement $\text{clip} \setminus U$ is provably disjoint from the generalized-winding solids of both meshes. Because the true solid volume in $\text{clip} \setminus U$ is **exact zero** (not merely statistically small), the rest stratum carries weight $0$, single-stratum Wilson bounds at $z$ apply, and `VolumeIoUAtLeast` can sample directly in $U$ (or certified `SampleStrata` with `restWeight = 0`) and early-stop cleanly.

---

## 2. Mathematical Proof

Let a mesh $M$ decompose into edge-connected triangle components $C_1, \dots, C_m$. By linearity of the generalized winding number (Jacobson et al. 2013),
$$w_M(p) = \sum_{c=1}^{m} w_{C_c}(p), \qquad w_C(p) = \frac{1}{4\pi} \sum_{T \in C} \Omega(T, p),$$
where $\Omega(T, p) = \int_T \frac{(x - p) \cdot n_T}{\|x - p\|^3}\, dS(x)$ is the signed solid angle subtended by oriented triangle $T$ at $p$. A point $p$ lies in the winding solid of $M$ iff $w_M(p) > 0.5$.

### Theorem 1 — Winding-Closed Components Have Zero Halo ($R = 0$)

Let $C$ be a component with $\partial C = 0$ as an integral 1-chain. In `IsWindingClosedComponent`, we check the sufficient $O(|T_C|)$ condition that $|T_C| \ge 4$ and every mesh edge incident to a triangle of $C$ has two incident triangles in $C$ traversing that edge in opposite directions (`EdgeForward(ta, ev.a, ev.b) != EdgeForward(tb, ev.a, ev.b)`).

Then $w_C : \mathbb{R}^3 \setminus C \to \mathbb{Z}$ is integer-valued and locally constant on every connected component of $\mathbb{R}^3 \setminus C$. Because $\text{box}(C)$ is compact and convex, $\mathbb{R}^3 \setminus \text{box}(C)$ is connected and unbounded, and $w_C(p) \to 0$ as $\|p\| \to \infty$. Therefore:
$$w_C(p) = 0 \qquad \forall\, p \notin \text{box}(C).$$

Consequently, every winding-closed component contributes exact zero winding outside its tight triangle AABB $\text{box}(C)$ and needs **no halo padding** ($R = 0$).

*Note:* Checking `!mesh.IsBoundaryEdge(eid)` alone is insufficient: a closed manifold shell with a flipped triangle has zero boundary edges yet $\partial C \neq 0$ (the edges of the flipped triangle appear with multiplicity $\pm 2$). Checking opposite edge traversal explicitly forces any inconsistently oriented closed shell onto the conservative open path.

### Theorem 2 — Single Open-Component Solid-Angle Bound

For any oriented triangle $T$ of area $A(T)$ and any point $p$ at Euclidean distance $d(p, T) \ge d > 0$,
$$|\Omega(T, p)| = \left|\int_T \frac{(x - p) \cdot n_T}{\|x - p\|^3}\, dS(x)\right| \le \int_T \frac{1}{\|x - p\|^2}\, dS(x) \le \frac{A(T)}{d^2}.$$
Summing over $T \in C$ and using $d(p, \text{box}(C)) \le d(p, T)$ (since $T \subseteq \text{box}(C)$) yields:
$$|w_C(p)| \le \frac{A(C)}{4\pi\, d(p, \text{box}(C))^2} \qquad \forall\, p \notin \text{box}(C).$$

### Theorem 3 — Stokes Boundary-Cap Tightening

Let $C$ be an open component with net directed boundary 1-chain $\partial C$ (computed by summing oriented triangle edges in `TryBoundaryCapUpper` and keeping edges with non-zero net multiplicity). Let $\text{box}(\partial C) \subseteq \text{box}(C)$ be the AABB of the vertices of $\partial C$, and choose the apex
$$q = \tfrac{1}{2}\text{box}(\partial C).\text{Min} + \tfrac{1}{2}\text{box}(\partial C).\text{Max} \in \text{box}(\partial C).$$
Form the oriented boundary cone $\tilde{C} = q * (-\partial C)$ (for each boundary edge $(u, v)$ of multiplicity $m$, add $|m|$ oriented triangles connecting $q$ to $(u, v)$ with the opposing orientation). Then $\partial(C + \tilde{C}) = \partial C - \partial C = 0$ and $\text{box}(C + \tilde{C}) = \text{box}(C)$ since $q \in \text{box}(\partial C) \subseteq \text{box}(C)$.

By Theorem 1 applied to the closed 2-chain $C + \tilde{C}$, $w_C(p) + w_{\tilde{C}}(p) = 0$ for every $p \notin \text{box}(C)$. Hence by Theorem 2 applied to $\tilde{C}$:
$$|w_C(p)| = |w_{\tilde{C}}(p)| \le \frac{A(\tilde{C})}{4\pi\, d(p, \text{box}(\partial C))^2} \qquad \forall\, p \notin \text{box}(C).$$

When $A(\tilde{C})^{\text{hi}} < A(C)^{\text{hi}}$ (for instance, a closed sphere or thin shell missing one or a few triangles), we add tight $\text{box}(C)$ directly to the cover (zero halo on the full shell) and treat only $(\text{box}(\partial C), A(\tilde{C})^{\text{hi}})$ as an open halo source. If $\partial C = 0$ (e.g., an even-multiplicity closed 2-chain not caught by the simple manifold check), $A(\tilde{C})^{\text{hi}} = 0$ and no halo is needed outside $\text{box}(C)$. When $A(\tilde{C})^{\text{hi}} \ge A(C)^{\text{hi}}$ (e.g., a flat sheet), we keep $(\text{box}(C), A(C)^{\text{hi}})$.

### Theorem 4 — Multi-Component Nearest-Box Bound

Let $(B_1, A_1), \dots, (B_k, A_k)$ be the open halo sources of a single mesh $M$ (each either $(\text{box}(C), A(C))$ or $(\text{box}(\partial C), A(\tilde{C}))$), with halo radii $R_1, \dots, R_k > 0$. Define the padded boxes $B_j^+ = [\text{Min}_j - R_j,\, \text{Max}_j + R_j]$ and the total cover
$$U_M = \left(\bigcup_{\text{closed or capped}} \text{box}(C)\right) \cup \left(\bigcup_{j=1}^k B_j^+\right).$$

Consider any point $p \notin U_M$. Every closed component contributes $0$ to $w_M(p)$ (Theorem 1), and for every open source $j \in \{1, \dots, k\}$ we have $p \notin B_j^+$, which implies $d(p, B_j) \ge R_j$ (in fact $d_\infty(p, B_j) > R_j$ implies $d_2(p, B_j) > R_j$).

Let $i \in \arg\min_j d(p, B_j)$ be a box nearest to $p$. For every $j \ne i$, let $D_{ij} = d(B_i, B_j)$ be the minimum Euclidean distance between the closed boxes $B_i$ and $B_j$. By the triangle inequality, for any $x_i \in B_i$ and $x_j \in B_j$ realizing $d(p, B_i)$ and $d(p, B_j)$,
$$D_{ij} \le \|x_i - x_j\| \le \|x_i - p\| + \|p - x_j\| = d(p, B_i) + d(p, B_j) \le 2\, d(p, B_j),$$
so $d(p, B_j) \ge \max(R_j, D_{ij}/2)$. Summing Theorems 2–3 over all $k$ open sources yields:
$$|w_M(p)| \le U_i := \frac{A_i}{4\pi R_i^2} + \sum_{j \ne i} \frac{A_j}{4\pi \max(R_j^2,\, D_{ij}^2 / 4)}.$$

Therefore, if $U_i \le \tau_{\max}$ for every $i \in \{1, \dots, k\}$, then $|w_M(p)| \le \tau_{\max}$ for every $p \notin U_M$.

- **Pairwise refinement ($k \le 256$):** Start from the single-component radii $R_j = \min(R_j^{\text{self}}, R_j^{\text{univ}})$ with $\tau_{\text{self}} = 0.35$, where $R_j^{\text{univ}} = \sqrt{A_j / (4\pi \cdot 0.399 / k)}$ is the guaranteed universal bound. For up to 16 rounds, verify $U_i \le 0.40$ for all $i$; whenever $U_i > 0.40$, multiply $R_i$ and every $R_j$ whose active bound is $R_j^2 \ge D_{ij}^2 / 4$ by $\sqrt{2}$ (clamped at $R^{\text{univ}}$). If still not satisfied after 16 rounds, assign $R_j = R_j^{\text{univ}}$ and verify $\sum_j A_j / (4\pi R_j^2) \le 0.40$.
- **Large open counts ($k > 256$):** Skip the $O(k^2)$ pairwise matrix and assign $R_j = R_j^{\text{univ}}$ directly in $O(k)$ time, verified explicitly.
- **Two meshes ($A, B$):** Certify $U_A$ and $U_B$ independently and take $U = (U_A \cup U_B) \cap \text{clip}$. Outside $U$, both $|w_A(p)| \le 0.40 < 0.50$ and $|w_B(p)| \le 0.40 < 0.50$.

### Why $\tau_{\max} = 0.40 < 0.50$ (FastWindingNumber Assumption)

The proofs above establish exact `restWeight = 0` for the **exact** generalized winding number $w_M(p)$. `DMeshAABBTree3.FastWindingNumber` evaluates exact solid angles for nearby triangles and dipole/quadrupole multipole expansions ($\beta = 2.0$) for well-separated clusters (Barill et al. 2018). Keeping $\tau_{\max} = 0.40$ leaves a $0.10$ safety margin below the $0.50$ iso-threshold—matching the pre-existing `1.6 * Math.PI` ($= 4\pi \cdot 0.40$) constant of `MeshRepairMetrics.component_cover`. That the multipole approximation error stays within this $0.10$ margin is an **assumption**, not a theorem.

### Theorem 5 — Floating-Point Conservatism (`ExactInterval`)

Every inequality in Theorems 1–4 is verified in outward-rounded IEEE 754 binary64 arithmetic using `ExactInterval.Up` and `ExactInterval.Down` (Rump, Zimmermann, Boldo & Melquiond 2009, Theorem 3.1; `math/ExactIntervals.cs`):

1. **Triangle area upper bound (`TriangleAreaUpper`):** Repeated-vertex triangles return `0.0`; otherwise edge vectors $e = v_1 - v_0$, $f = v_2 - v_0$, cross product $e \times f$, and $\|e \times f\|^2$ are evaluated in `ExactInterval`, taking `lenHi = Up(Math.Sqrt(sqHi))` and `Up(0.5 * lenHi)`. Component sums accumulate via `Up(areaHi + ta)`.
2. **Boundary-cap apex (`TryBoundaryCapUpper`):** `SafeMidpoint(Min, Max)` computes `0.5 * Min + 0.5 * Max` (which never overflows and scales bit-for-bit under $2^k$ in the normal range) and clamps to `[Min, Max]` (a no-op for normals, ensuring $q \in \text{box}(\partial C) \subseteq \text{box}(C)$ even for subnormals such as `double.Epsilon` or `3 * double.Epsilon`). Edge keys are sorted before accumulation for determinism; cone areas accumulate via `Up(mult * ta)` and `Up(sumHi + term)`.
3. **Constants & denominators:** `PiLo = Down(Math.PI)`, `FourPiLo = Down(4.0 * PiLo)` so `FourPiLo <= 4 * pi`. For every radius $R_j$, `r2Lo = Down(R_j * R_j)` and `denomLo = Down(FourPiLo * r2Lo)`.
4. **Box distance lower bound (`BoxDistSqLower`):** Each positive axis gap uses `Down(bMin - aMax)`, squared with `Down(g * g)`, summed with `Down`, and multiplied by `0.25` with `Down(0.25 * d2Lo)` to form `halfD2Lo[i,j] <= D_ij^2 / 4`.
5. **Explicit post-verification:** Every code path ($k = 1$, $k > 256$, pairwise loop, universal fallback) explicitly accumulates `sum = Up(sum + Up(areaHi / denomLo))` and accepts only if `sum <= WindingCap` (`0.4`).
6. **Outward box expansion & grid cell clamping:** Padded boxes use `[Down(Min - r), Up(Max + r)]`. When `SampleStrata.BuildCertified` rasterizes certified boxes onto a grid, `certified_axis_range` uses an $O(1)$ fast path plus $O(\log n)$ binary search to widen each axis range `[i0, i1]` until `Up(min + Up(i0 * cell)) < lo` and `Down(min + Down((i1 + 1) * cell)) > hi`, so no point generated by `NextRest` can round into any certified box and sparse-grid range accounting stays bounded by `MaxCells` even at large offsets (e.g., UTM coordinates).
7. **Non-finite / overflow / underflow guard:** Any NaN or infinity in any triangle vertex (`v0`, `v1`, `v2`), infinite box extent (`Width`/`Height`/`Depth == +Infinity`), overflow, or zero denominator causes `TryBuild` to return `false` (`BuildCertified` to return `null`) and `sample_region` falls back cleanly to the existing uncertified path.

---

## 3. Why `restWeight = 0` Is Exact and How Sampling Uses the Cover

For every $p \in \text{clip} \setminus U$, Theorems 1–5 give $1_A(p) = 0$ and $1_B(p) = 0$. Therefore:
$$\int_{\text{clip} \setminus U} 1_{A \cap B}(p)\, dp = 0, \qquad \int_{\text{clip} \setminus U} 1_{A \cup B}(p)\, dp = 0.$$
Thus $\text{IoU}(A, B) = \frac{\text{Vol}((A \cap B) \cap U)}{\text{Vol}((A \cup B) \cap U)}$ identically, with **zero truncation bias**.

In `MeshRepairMetrics.sample_region`:

1. `VolumeEmptyRestCertificate.TryBuild` builds the certified cover and removes contained/duplicate boxes via a bounded X-sweep (`PruneContained`, $O(C \log C + C \cdot \min(k_x, 64))$). To prevent quadratic blowup on large triangle soups (where every triangle is an open component and halos $\propto \sqrt{k}$ overlap heavily), `TryBuild` bails out cheaply before area/Stokes/halo work if open components exceed `MaxCertifiedOpenComponents = 1024` or total boxes exceed `MaxCertifiedBoxes = 4096`.
2. Before building any overlap index, `sample_region` checks `sumVol < 0.75 * clip.Volume` in $O(C)$ time and bails out to `WholeBox + SampleStrata` when bloated above `MaxSampledComponents`. Otherwise `SampleRegion(certBoxes, indexOverlaps: true, maxEarlierOverlaps: 32)` aborts its overlap sweep as soon as any box exceeds `32` earlier overlaps ($O(C \log C + 32 C)$ time and memory), sampling uniformly from $U$ via $O(\log C)$ binary search on the cumulative box-volume CDF. Above `MaxSampledComponents`, `SampleRegion.Volume()` skips $O(C^3)$ coordinate compression and returns the $O(1)$ box-volume sum upper bound.
3. **Selection rule:**
   - Use `certRegion` directly when `finiteSum && MaxEarlierOverlaps <= 32 && (tighterThanClip || totalComponents <= MaxSampledComponents)` (where `tighterThanClip` means `BoxVolumeSum < 0.75 * clip.Volume`). When `certRegion` already hits the input solid on $\ge 1\%$ of pilot/evaluated samples, `volume_iou` and `volume_iou_at_least` skip redundant `SampleStrata` builds; if the hit rate is low ($< 1\%$, e.g., a tiny solid alongside a large flat open-sheet halo) or `0`, `SampleStrata` (`#1985` / `#2005`) is still consulted.
   - Use `SampleStrata.BuildCertified(clip, certBoxes)` (`EmptyRestCertified = true`, `restWeight = 0`, single-stratum Wilson at `z`) when `tighterThanClip` holds but `MaxEarlierOverlaps > 32`.
   - Otherwise (e.g., dense overlapping sheets filling most of `clip`), fall back to the existing `WholeBox + SampleStrata` path.
4. **Determinism & $2^k$ invariance:** All edge/box orderings are deterministic, `Random(seed)` generates points serially before parallel classification into indexed arrays, and reductions are serial. Every floating-point step (`0.5*Min + 0.5*Max`, `ExactInterval` arithmetic, `pow2_at_least`) scales cleanly under exact $2^k$ similarity frames.

---

## 4. Benchmarks (Before vs. After Lever 2a)

Measured on Windows 11, .NET 10.0 Release, JIT-warmed best-of-3 against `origin/master` (`a87986c5e`) via the committed benchmark command (`benchmarks/MeshRepairBenchmark/EmptyRestBench.cs`, full table also in [benchmarks/MeshRepairBenchmark/README.md](../../../benchmarks/MeshRepairBenchmark/README.md)):

```
dotnet run -c Release --project benchmarks/MeshRepairBenchmark -- --empty-rest-bench --reps 3
```

`PlateScene(n)` has `4n` input components (3 closed + 1 open per part). All verdicts are unchanged; every dense IoU stays well inside the stated 4σ Wilson estimator interval.

### Sparse `PlateScene(n)` (`MeshRobustRepair` & Direct Volume Checks)

| Scene | Metric | Before (`a87986c5e`) | After Lever 2a | Speedup | Verdict / IoU (4σ interval) |
|---|---|---:|---:|---:|---|
| `PlateScene(17)` (68 input comps) | Whole repair (`NoClusterRepair`) | 551.6 ms (vol 464 ms) | 605.8 ms (**vol 276 ms**) | 0.91× (vol **1.68×**) | Unchanged (`Refused`) |
| `PlateScene(17)` | Full repair (clusters) | 3,703.7 ms | **2,873.1 ms** | **1.29×** | Unchanged (`Solidify`, 21 clusters, IoU `0.9876 -> 0.9826`) |
| `PlateScene(17)` | `VolumeIoUAtLeast` self | 377.3 ms (103,125 smp) | **73.1 ms** (25,000 smp) | **5.16×** | `True`, `1.0000` (`[0.0088, 1] -> [0.9943, 1]`) |
| `PlateScene(17)` | `VolumeIoUAtLeast` blob | 26.0 ms (6,250 smp) | **7.3 ms** (3,125 smp) | **3.56×** | `False`, `0.0173 -> 0.0106` (`[0.0053, 0.0208]`) |
| `PlateScene(18)` (72 input comps) | Whole repair (`NoClusterRepair`) | 431.8 ms (vol 385 ms) | **119.5 ms** (**vol 78 ms**) | **3.61×** (vol **4.94×**) | Unchanged (`Refused`) |
| `PlateScene(18)` | Full repair (clusters) | 3,306.6 ms | **2,736.9 ms** | **1.21×** | Unchanged (`stop=WorkCap`) |
| `PlateScene(18)` | `VolumeIoUAtLeast` self | 423.7 ms (103,125 smp) | **85.9 ms** (25,000 smp) | **4.93×** | `True`, `1.0000` (`[0.0079, 1] -> [0.9942, 1]`) |
| `PlateScene(18)` | `VolumeIoUAtLeast` blob | 41.2 ms (6,250 smp) | **9.0 ms** (3,125 smp) | **4.58×** | `False`, `0.0051 -> 0.0061` (`[0.0025, 0.0147]`) |
| `PlateScene(20)` (80 input comps) | Whole repair (`NoClusterRepair`) | 494.3 ms (vol 445 ms) | **132.3 ms** (**vol 92 ms**) | **3.74×** (vol **4.84×**) | Unchanged (`Refused`) |
| `PlateScene(20)` | Full repair (clusters) | 1,987.9 ms | **1,249.8 ms** | **1.59×** | Unchanged (`stop=DegenerateInScene`) |
| `PlateScene(20)` | `VolumeIoUAtLeast` self | 1,144.1 ms (103,125 smp) | **69.4 ms** (25,000 smp) | **16.49×** | `True`, `1.0000` (`[0.0064, 1] -> [0.9942, 1]`) |
| `PlateScene(20)` | `VolumeIoUAtLeast` blob | 31.3 ms (6,250 smp) | **7.4 ms** (3,125 smp) | **4.23×** | `False`, `0.0105 -> 0.0080` (`[0.0037, 0.0173]`) |
| `PlateScene(32)` (128 input comps) | Whole repair (`NoClusterRepair`) | 701.0 ms (vol 694 ms) | **161.0 ms** (**vol 102 ms**) | **4.35×** (vol **6.80×**) | Unchanged (`Refused`) |
| `PlateScene(32)` | Full repair (clusters) | 1,983.3 ms | **1,283.8 ms** | **1.54×** | Unchanged (`stop=DegenerateInScene`) |
| `PlateScene(32)` | `VolumeIoUAtLeast` self | 594.1 ms (103,125 smp) | **97.7 ms** (25,000 smp) | **6.08×** | `True`, `1.0000` (`[0.0025, 1] -> [0.9943, 1]`) |
| `PlateScene(32)` | `VolumeIoUAtLeast` blob | 63.1 ms (9,375 smp) | **10.8 ms** (3,125 smp) | **5.84×** | `False`, `0.0089 -> 0.0099` (`[0.0049, 0.0199]`) |

### Dense Volume Checks & Triangle-Soup Guard (No Regression)

| Scene | Metric | Before (`a87986c5e`) | After Lever 2a | IoU Before (4σ interval) | IoU After (4σ interval) |
|---|---|---:|---:|---|---|
| `CubeGrid100_half` (true IoU `0.50`) | `VolumeIoUAtLeast` | 8.8 ms (u=1446) | 9.0 ms (u=3125) | `0.4965` `[0.4443, 0.5489]` | `0.4870` `[0.4514, 0.5228]` |
| `DenseSphere_closed` | `VolumeIoUAtLeast` | 5.4 ms (u=1511) | 5.8 ms (u=1681) | `0.9146` `[0.8813, 0.9392]` | `0.9280` `[0.8986, 0.9494]` |
| `DenseSphere_open` | `VolumeIoUAtLeast` | 5.4 ms (u=1511) | 6.1 ms (u=1681) | `0.9146` `[0.8813, 0.9392]` | `0.9280` `[0.8986, 0.9494]` |
| `Soup20k` (20k disjoint tris) | `sample_region` | 2.1 ms | 5.7 ms | `WholeBox=True` | `WholeBox=True` (bails out at 1,024 open comps) |
| `Soup20k` (20k disjoint tris) | `VolumeIoU` | 344.7 ms | 330.7 ms | `0.0000` | `0.0000` |

*Note on `CubeGrid100_half` estimator variance:* On a single 3,125-sample round-1 draw with $u = 1,446$ union hits (before) or $u = 3,125$ union hits (after, exact $R = 0$ boxes give 100% union hit rate), the 4σ Wilson interval around true $\text{IoU} = 0.5000$ has half-width $\pm 0.052$ (`[0.4443, 0.5489]`) before and $\pm 0.036$ (`[0.4514, 0.5228]`) after; both the earlier `0.5366 -> 0.4998` (`h = 0.35` cubes) and `0.4965 -> 0.4870` (`h = 0.40` cubes) estimates lie inside these intervals with identical `False` verdicts.

### Per-Cluster `volume` Share After Lever 2a (Upper Bound for Lever 2b)

| Scene | Clusters run | Cluster total | `solidify` | `volume` | `volume` share | Per-cluster volume samples (before -> after) |
|---|---:|---:|---:|---:|---:|---|
| `PlateScene(17)` | 21 / 21 | 2,960 ms | 2,491 ms (84.2%) | 397 ms | **13.4%** | `787,500 -> 350,000` (-56%) |
| `PlateScene(18)` | 22 / 22 | 2,925 ms | 2,483 ms (84.9%) | 360 ms | **12.3%** | `837,500 -> 375,000` (-55%) |
| `PlateScene(20)` | 9 / 24 | 1,318 ms | 1,083 ms (82.2%) | 195 ms | **14.8%** | `375,000 -> 187,500` (-50%) |
| `PlateScene(32)` | 9 / 38 | 1,273 ms | 1,064 ms (83.6%) | 171 ms | **13.4%** | `375,000 -> 187,500` (-50%) |

Lever 2a cuts per-cluster volume sampling by 50–56%. After Lever 2a, 82–85% of `apply_clusters` time sits in serial per-cluster `solidify` (with `volume` at 12–15%), confirming parallel cluster compute + serial commit as the primary lever for Lever 2b.

---

## 5. Verification & Mutation Teeth

`tests/geometry3Sharp.Tests/VolumeEmptyRestCertificateTests.cs` verifies:

- **Halo-halved mutant (M1, `r = 0.5 * radii[i]`):** Killed by `FourLayerOpenPlate_SolidOutsideHalvedHalo_IsContainedInCertifiedRegion` (a 4-turn manifold square helicoid of area $\approx 4$ whose winding number at $(0, 0, \pm 0.50)$ is $\approx 2/3 > 0.5$, inside the certified $k=1$ halo $R \approx 0.893$ and outside the halved halo $R/2 \approx 0.447$) and by `AdjacentOpenPlates_NearestBoxPairwiseBound_ContainsCombinedSolid`.
- **Pairwise nearest-box disabled (M2):** Killed by `AdjacentOpenPlates_NearestBoxPairwiseBound_ContainsCombinedSolid` (6 adjacent 1-layer open plates whose individual radii $\approx 0.477$ miss $z = \pm 0.60$ where combined $w \approx 0.78 > 0.5$, while pairwise growth covers it).
- **Box distance from centres (M3b, `(a.Center - b.Center).LengthSquared`):** Killed by `LongAdjacentStrips_BoxDistNotCenterDist_ContainsCombinedSolid` (6 adjacent 1-layer open plates with thin length-20 radial strips shifting box centres $\ge 10$ apart while pairwise box gaps remain $\le 5 \times 10^{-3}$; centre distance keeps halos at $R \approx 0.477$ and misses $z = \pm 0.60$ where combined $w \approx 0.78 > 0.5$).
- **Orientation check dropped in `IsWindingClosedComponent` (M3):** Killed by `ClosedComponent_ZeroHalo_FlippedTriangleFallbackToOpen` (a closed cube gets $R = 0$; flipping 1 triangle keeps 0 boundary edges but non-zero $\partial C$ and forces an open halo).
- **Certified `restWeight` set non-zero (M4):** Killed by `CertifiedSampleStrata_HasZeroRestWeight_AndEarlyStopsOnIoUOne` (`SampleStrata.BuildCertified` sets `RestVolume = 0` and early-stops in $\le 12,500$ samples on two far unit cubes where uncertified `SampleStrata.Build` exhausts all `100,000` samples).
- **Triangle-soup guard:** `LargeTriangleSoup_BailsOutFast_NoQuadraticBlowup` verifies 20,000 disjoint triangles bail out in `< 2 s` (`~6 ms` measured) and pins the `MaxCertifiedOpenComponents = 1024` vs `1025` boundary.
- **Determinism, parallelism, reuse, and invariance:** Forced parallel handover (`gParallel.SmallLoopBudgetTicksOnThisThread = 1`) matches forward (`0`) and reverse (`-1`) serial order and repeated calls bit for bit; `Similarity.All()` matches bit for bit on all exact $2^k$ frames and preserves verdicts on non-exact frames for open spheres, `PlateScene(17)` (self and blob, $> 64$ components), and `SampleStrata.BuildCertified` (`certified_axis_range`).
