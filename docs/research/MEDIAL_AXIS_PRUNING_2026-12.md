# Robust Medial Axis & Skeleton Pruning on Noisy Meshes (Literature Study, Z3 Proofs & Step 3 Spike)

Status: Research Track 3, Steps 1–3 (Rounds 1–3, 2026-12-15; docs/bench-only PR [#2786](https://github.com/HarmenGrosseDeters/geometry3Sharp/pull/2786)). Covers primary-paper synthesis across 8 domains, Z3 local configuration proofs ([`medial_pruning_flow.py`](../../tools/Z3Pilot/medial_pruning_flow.py)), standalone Step 3 spikes ([`MedialAxisPruningSpike`](../../benchmarks/MedialAxisPruningSpike/README.md)), and Z3 frame-tie side search ([`frame_tie_search.py`](../../tools/Z3Pilot/frame_tie_search.py)). Zero library code changed; tracked in [issue #2782](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/2782) with blind [GX counter-review](https://github.com/HarmenGrosseDeters/geometry3Sharp/pull/2786#issuecomment-7742863428). Final verdict: **stopped, cause understood: extraction dominates runtime (~98 %); branch reduction holds on noisy input (0.47 vs LP5x) but not on clean input; coverage collapse on 985343/1505021/1601406.** Re-openable lead: **carried-flow pruning on noisy input**, conditional on a faster medial extractor.

This report expands and verifies from full primary papers the initial 2026-12-12 sketch in [ROBUST_MEDIAL_AXIS_PRUNING_2026-12.md](ROBUST_MEDIAL_AXIS_PRUNING_2026-12.md), documents two Z3 refutations of that note, and evaluates the pre-registered kill rule on 9 procedural canaries and 50 closed manifold Thingi10K meshes before any GX library design work.

## 1. Existing `geometry3Sharp` Context

The library has no general medial-axis or curve-skeleton solver yet, only local building blocks and benchmarks:

- [`MeshWallThickness`](../../mesh_ops/MeshWallThickness.cs): evaluates `Ray`, `ShapeDiameter` cone rays, and `InscribedSphere` shrinking balls (Ma et al. 2012 with `SeparationAngle = 30` degrees from Dey & Zhao 2004). It uses parity nesting for cavities and reports `NaN` on degenerate faces.
- [`VoronoiDetector`](../../benchmarks/FilletDetection/VoronoiDetector.cs) and [`MedialDetector`](../../benchmarks/FilletDetection/MedialDetector.cs): benchmark fillet detectors using `Delaunay3` circumcenters on triangle centroids and 7-point shrinking balls per facet.
- [`CertifiedMedialAxisProbe`](../../benchmarks/CertifiedMedialAxisProbe/Program.cs): proves component-wide ordinary local feature size is zero on boxes/slabs due to convex crease witnesses `c = (e, 1/2, e)` (`DistanceToEdge -> 0`), establishing why pruning must use a filtered/weak feature scale ([CERTIFIED_MEDIAL_AXIS_STUDY.md](CERTIFIED_MEDIAL_AXIS_STUDY.md)).
- [`NeuronSkeletonProbe`](../../benchmarks/NeuronSkeletonProbe/Program.cs): generates procedural SWC branching tubes (`y-junction-60deg`, `acute-fork-12deg`, `acute-fork-4deg`, near-tangent gaps `1e-2` and `1e-6`, `intentional-loop`, `dendrite-tree-45`).

## 2. Literature Synthesis Across Eight Domains (Full Primary Papers)

Every guarantee and failure mode below is drawn strictly from primary papers read in full during this study. Section 3 explicitly records related papers whose PDFs could not be opened.

### 2.1 Scale Axis, $\lambda$-Medial Axis, Erosion Thickness & Scale-Spaces

- **$\lambda$-medial axis ($\lambda$-MA, Chazal & Lieutier 2005):** Defines $\mathcal{M}_\lambda(O) = \{x \in O : F(x) \ge \lambda\}$ using the circumradius $F(x)$ of closest boundary contacts $C(x)$ ($\|\nabla x\|^2 = 1 - F^2/R^2$). *Guarantee:* for $\lambda < \text{wfs}(O)$, $\mathcal{M}_\lambda$ is homotopy-equivalent to $O$ and converges under small Hausdorff noise $d_H \le \varepsilon$, with Hausdorff continuity away from finitely many critical $\lambda_i$ for piecewise-analytic shapes. *Cost & Failure:* one Delaunay diagram + circumradius test, yet single-scale thresholding is blind to thin structural features ($F < \lambda$ erases limbs once $\lambda$ clears noise) while flat plates at radius $\lambda$ vanish discontinuously under $\varepsilon$-shrinkage.
- **Erosion thickness (ET, Liu et al. 2011; 3D Yan et al. 2016):** Extends 2D $ET(x) = \tilde{R}(x) - R(x)$ (longest inscribed tube half-length EDF minus ball radius) to 3D via shortest burning trees from $\partial M$ at unit speed ($\tilde{R} = R$ on $\partial M$, halting at seams until one sector remains). Computes burn trees in $O(|A|\log|N|)$ (typically seconds vs >15 min for geodesic MGF) with curve erosion thickness $ETC = BTC - BTM$ paired with simple-pair cell-complex contraction. *Guarantee:* continuity on local 2D sheets, no spurious local minima, and insensitivity to boundary ripples that make MGF jump discontinuously. *Failure:* requires a clean pre-meshed medial complex; closed micro-pockets stall the burning front; pure $ET$ scores measure sheet flatness rather than tubularity ($ST = (\tilde{R}-R)/\tilde{R}$ needed in 2D), and saddle points allow pure thresholding to disconnect shapes.
- **Voxel Cores (Yan et al. 2018):** Extracts interior Voronoi subcomplexes of Gauss-digitized integer boundary vertices. *Guarantee:* thin ($\le 2$-dim), strictly inside $O_h$, homotopy-equivalent to $O_h$ (and smooth $O$ for $h < \frac{2\sqrt{3}}{3}r$), converging in Hausdorff distance to $\mathcal{M}_\lambda$ as $h \to 0$. *Cost & Failure:* $O(h^{-2})$ scaling in boundary vertices via integer TetGen and pocket-free topology, but staircase artifacts require coarse $\lambda$ or high $h^{-1}$ resolution on sharp CAD creases.
- **Progressive MAT (PMAT, Faraj et al. 2013) & Q-MAT (Li et al. 2015):** PMAT collapses medial half-edges sorted by sphere-absorption ratio $c_{ij} = \|p_i - p_j\| / |r_i - r_j|$ in $O(|M_S|\log|M_S|)$, avoiding SAT tunnels but allowing coarse simplified elements to protrude outside $S$. Q-MAT minimizes 4D Slab Quadratic Error $e_i^2 = [n_i^\top(c - c_x) + (r - r_x)]^2$ weighted by Choi–Seidel stability $(E + k)\Gamma_{ij}^2$ ($k = 10^{-5}$) plus boundary tangent penalties. *Failure:* Q-MAT disables link-condition topology guards above 200 vertices for speed and fails to preserve sharp CAD edges.
- **Skeletonisation scale-spaces (Gierke & Peter 2025, `arXiv:2503.03450`):** Formalizes causal, similarity-invariant sparsification paths $P = (P_1, \dots, P_m)$. Proves two dual paths: (1) the *Compression path* minimizes unique reconstruction impact $I_{\ell,S} = O_\ell \setminus \bigcup_{i \in \Sigma_\ell \setminus S} B(i)$, maximizing area/volume fidelity at the cost of **disconnecting the skeleton**; (2) the *Branch pruning path* iteratively peels least-impactful endpoint branches without touching branching junctions, preserving homotopy and decreasing topological complexity $C_\ell$.

### 2.2 Persistent Homology, Distance-to-Measure & Discrete Morse Skeletons

- **Diagram stability & $\mu$-reach (Cohen-Steiner et al. 2007; Chazal et al. 2009):** Persistence diagrams of $D$ satisfy $d_B(D(f), D(g)) \le \|f - g\|_\infty$, even though critical locations jump on flat plateaus. The critical function $\mu$-reach ($r_\mu$) proves a critical-value gap $]4\varepsilon/\mu^2, r_\mu(K') - 3\varepsilon[$ stabilizing homology recovery on non-smooth polyhedra where classical reach ($r_1$) vanishes at creases.
- **Distance-to-Measure (DTM, Chazal, Cohen-Steiner, Mérigot 2011):** Defines $d_{\mu,m_0}^2(x) = \frac{1}{m_0} \int_0^{m_0} \delta_{\mu,m}(x)^2\,dm$ (mean squared distance to $k_0$ nearest neighbors). It is $1$-Lipschitz, $1$-semiconcave, and Wasserstein-stable ($\|d_\mu - d_{\mu'}\|_\infty \le m_0^{-1/2} W_2(\mu,\mu')$), eliminating sensitivity to isolated point outliers where Hausdorff-based Voronoi poles explode, at the cost of $O(m_0^{1/k})$ smoothing bias.
- **Discrete Morse skeletons (Delgado-Friedrichs, Robins, Sheppard 2015):** Constructs lower-star discrete gradient vector fields $V$ on cubical complexes ($O(N)$ local cell construction), extracts unstable sets of critical cells, and simplifies via close-pair cancellation up to persistence $\tau$ without building the full persistence diagram first. *Guarantee:* explicitly preserves 2D critical sheets alongside 1D tunnels in porous media. *Failure:* axis-aligned V-paths introduce grid anisotropy unless coordinates are off-grid refined.

### 2.3 Neuron Tracing (TREES Toolbox)

- **Minimum-cost MST & diameter tapering (Cuntz et al. 2010, 2011):** Models dendritic arbors via greedy trees minimizing `wiring cost + bf * path-length-to-root cost` (Cajal laws, $bf \in [0, 1]$ balancing total length vs electrotonic attenuation to soma). *Key geometric mechanisms:* quadratic diameter scaling matching downstream electrotonic/current flow capacity, suppression of multifurcations in favor of binary forks, and space-filling competitive tiling. For stack segmentation, unsupervised distance MSTs fail without supervised carrier points, demonstrating why topological noise cannot be solved by MST wiring length alone.

### 2.4 Vessel Scale-Space Filters

- **Eigenvalue ratio filters (Sato et al. 1998; Frangi 2001 thesis Ch.2; Jimenez-Carretero et al. 2013):** Sato's multi-scale filter $\lambda_{123} = |\lambda_3|(\lambda_2/\lambda_3)^{\gamma_{23}}(1 + \lambda_1/|\lambda_2|)^{\gamma_{12}}$ (asymmetric $\alpha = 0.25$ for $\lambda_1 > 0$) and Frangi's product filter $V_o(s) = (1 - e^{-R_A^2/(2\alpha^2)}) e^{-R_B^2/(2\beta^2)} (1 - e^{-S^2/(2c^2)})$ quantify tube vs plate ($R_A = |\lambda_2|/|\lambda_3|$), tube vs blob ($R_B = |\lambda_1|/\sqrt{|\lambda_2\lambda_3|}$), and noise floor ($S = \|\Lambda\|_2$). *Failure:* bifurcations violate the single small + two large negative eigenvalue assumption, causing junction fragmentation; sharp hole rims and bright airway walls trigger false positives (requiring secondary hollow-tube airway subtraction in ISBI 2013); scale steps $s \le 1.5$ keep discrete error $<4\%$ ($O(K N)$ cost).
- **Flux-integrated vesselness (Krissian et al. 2000):** Proves elliptical or curved vessels break pure Hessian eigenvalue ratio criteria ($\lambda_1/\lambda_2 = (r_x/r_y)^2$) and pull small vessel ridges toward adjacent large vessels. Replaces local eigenvalues with **offset radial gradient flux** integrated around a circle orthogonal to $\vec{v}_3$ at radius $\sqrt{3t}$ with $\gamma=1$ Lindeberg normalization ($R_{\max} \approx 0.233$, scale radius $\sqrt{2 t_{\max}}$), plus radius-proportional endpoint snap across bifurcations ($d < \alpha r + \beta$).

### 2.5 Physarum, Leaf Venation & Space Colonization Flow Models

- **Dynamic flow adaptation (Tero et al. 2010; Bonifaci, Mehlhorn, Varma 2012):** Models edge conductivity via Poiseuille flux $Q_{ij} = D_{ij}(p_i - p_j)/L_{ij}$ and adaptation $\dot{D}_{ij} = |Q_{ij}|^g / (1 + |Q_{ij}|^g) - D_{ij}$ across stochastic source-sink pulses. Bonifaci et al. prove global convergence via a non-smooth Lyapunov functional $V = (\min_S C_S)^{-1}\sum L_e D_e + (C_{\{s_0\}}-1)^2$: optimal paths win while redundant corridors decay exponentially at rate $f(P_i)-1$. In Tero et al., cyclic source pulses preserve fault-tolerant transport loops (cost-resilience trade-off).
- **Dissipation-vs-capacity phase transition (Bohn & Magnasco 2007):** Minimizing Joule/Poiseuille dissipation $J = \sum I_{kl}^2/(d_{kl}\kappa_{kl})$ under capacity constraint $\sum \kappa_{kl}^\gamma = K^\gamma$ reduces to minimizing $\sum w_{kl}|I_{kl}|^\Gamma$ with $\Gamma = \frac{2\gamma}{\gamma + 1}$. Crucially, **$\gamma = 1$ ($\Gamma = 1$) separates a unique looped continuum ($\gamma > 1$, convex) from a concave economy-of-scale regime ($\gamma < 1$) whose equilibria are always loopless trees** trapped in local optima. Lesson: steady-state single-load concave flow pruning naturally destroys handle loops unless topological cycles are guarded explicitly.
- **Basipetal Murray flux-radius accumulation (Runions, Lane, Prusinkiewicz 2007):** Space colonization grows skeletons toward Voronoi-partitioned attraction zones (influence radius $d_i$, kill distance $d_k$) and propagates node caliber from unit terminal leaves to root by the Pipe / Murray power law $r^n = r_1^n + r_2^n$ ($n \in [2,3]$), directly grounding bottom-up carried-capacity conservation.

### 2.6 Drainage-Area River Network Pruning & Scaling Laws

- **Scaling-break initiation threshold (Tarboton, Bras, Rodriguez-Iturbe 1991):** Shows arbitrary flow-accumulation area thresholds $S_a$ generate scale-dependent drainage density $D_d \propto S_a^{-1/2}$. Determines the physical transition scale objectively using (1) Broscoe's constant stream-drop law ($t$-test comparing Strahler order-1 vertical drops against higher orders) and (2) the slope–area scaling break $S \propto A^{-\theta}$ between convex diffusive hillslopes and concave fluvial channels.
- **Slope-weighted initiation & hysteresis (Montgomery & Dietrich 1992):** Field measurements prove **drainage area alone fails on varied steepness**; channel heads obey a critical shear/transport product $(A/b)S^2 \approx \text{const}$ ($A S^2 \in [500, 4000]\text{ m}^2$), with $L \approx 1.78 A^{0.49}$ across 11 orders of magnitude and $h=1$ ($l \propto A$) on unchanneled hillslopes. Channel heads exhibit asymmetric expansion-vs-infilling hysteresis.
- **Hack & Tokunaga universality (Dodds & Rothman 2000):** Classifies branched drainage basins via $(h, d)$ ($l \propto a^h$, $l \propto L_\parallel^d$), contrasting random undirected walks $(5/8, 5/4)$, directed networks $(2/3, 1)$, self-similar Tokunaga trees $(1/2, 1)$, and Optimal Channel Networks minimizing $\sum a_i^{1-h}$. Warns that intra-basin allometric crossovers invalidate naive global power-law extrapolation across small leaf caps.

### 2.7 Grassfire with Curvature Flow & Medial Surfaces

- **Hamilton–Jacobi Skeletons & Flux Invariants (Siddiqi et al. 2002; Dimitrov, Damon, Siddiqi 2003; Bouix et al. 2005):** Formulates Blum grassfire via the Hamiltonian flow $\dot{q} = \nabla D, \dot{p} = 0$ and measures Average Outward Flux (AOF) through small spheres. Applying a singular divergence theorem proves $\lim_{\varepsilon\to 0}\text{AOF}$ vanishes everywhere off the skeleton yet equals $-\frac{2}{\pi}\sin\alpha$ at regular points, $-\frac{1}{\pi}(\alpha+\sin\alpha)$ at endpoints, and $-\frac{1}{\pi}\sum\sin\alpha_i$ at junctions (inverting $(\alpha, r)$ to reconstruct $\partial X$). Pairing AOF sorting with Kong–Rosenfeld / Malandain simple-point + Pudney endpoint checks runs in $O(n) + O(k\log k)$ with guaranteed homotopy, though Bouix et al. observe noise drops centerline overlap on high-torsion helices down to $56\%$ and still fall back on heuristic length pruning ($> \text{max vessel diameter}$) on vessel trees.
- **Mean Curvature Skeletons & 3D Skeleton STAR (Tagliasacchi et al. 2012; Tagliasacchi et al. 2016):** Proves mean curvature flow $\dot{S} = -Hn$ increases tangent-disk anisotropy in principal curvature direction $k_1$ ($\langle\dot{v}, v\rangle = -H \Pi_p(v)$), collapsing surfaces cleanly onto medial centers when regularized by Voronoi poles and dynamic edge-split/collapse remeshing (avoiding interior-breaking flips). Halting early produces hybrid **meso-skeletons** (sheets on plates, curves on cylinders). The 2016 STAR codifies why local metrics (AOF, separation angle, divergence) disconnect shapes along ligature bridges whereas global collapse metrics (MGF, boundary area collapsed) are monotonic and homotopy-preserving yet expensive ($O(n^2 \log n)$ for MGF).

### 2.8 Voronoi Clearance in Robotics

- **$\theta$-Simplified Medial Axis ($\theta$-SMA, Foskey, Lin, Manocha 2003):** Keeps medial points whose separation angle $S(x) = \max_{p_1, p_2 \in NS(x)} \angle p_1 x p_2 > \theta$. *Guarantees:* nested hierarchy converging as $\theta \to 0$, uniform-voxel / octree convergence within Hausdorff $\frac{\sqrt{3}}{2}\varepsilon$, and certified volume/boundary reconstruction bounds $\text{Vol}(X)/\text{Vol}(X_\theta) \le g(\theta)^3$ for $g(\theta) = (1 - \frac{4}{3}\sin^2\frac{\theta}{2})^{-1/2}$ ($O(p/\varepsilon + \varepsilon^{-3})$). *Failure:* **does not preserve homotopy** (disconnects sheets and creates holes even on simply-connected inputs) and is **scale-blind**, keeping sharp $\delta$-tall noise spikes while removing broad $90^\circ$ fillets.
- **Hierarchical Generalized Voronoi Graph (HGVG, Choset & Burdick 1997, 2000):** Constructs a 1D deformation-like roadmap using line-of-sight visible distance $d^V$ via continuation along $G(y, \lambda) = [d_1-d_2, \dots, d_1-d_m]^\top = 0$. Proves that in $\mathbb{R}^3$, 3-equidistant 1D seams (GVG) **disconnect generically** around interior holes/obstacles (halo cycles violating Yap's disk-cell condition), requiring 2nd-order $\text{GVG}^2$ edges and discontinuous occluding edges linked by constrained gradient descent to guarantee roadmap connectivity, accessibility, and departability under generic transversality. Clearance $D(x)$ sets a direct physical stop threshold matching agent/feature tolerance.

## 3. Unobtainable Open Primary PDFs

Seven papers referenced across the literature are explicitly disclosed here as **not read in full** (no indirect claim from abstracts is treated as primary verification):

- **Miklos, Giesen, Pauly (2010), *Discrete Scale Axis Representations for 3D Geometry*, ACM TOG:** ACM Digital Library paywalled; personal PDF mirrors inaccessible. Scale-axis construction, speed, and limitations were verified through full primary texts that analyze and compare against it (Faraj et al. 2013; Li et al. 2015; Yan et al. 2016; Tagliasacchi et al. 2016).
- **Giesen, Miklos, Pauly, Wormser (2009), *The Scale Axis Transform*, SGP:** ACM paywalled / inaccessible mirror; analyzed via the same full-read secondary comparisons above.
- **Dey & Sun (2006), *Defining and Computing Curve-Skeletons with Medial Geodesic Function*, SGP:** ACM paywalled; MGF definition, $O(n^2\log n)$ cost, and ripple discontinuities were read in full via Liu et al. (2011), Yan et al. (2016), and Tagliasacchi et al. (2012, 2016).
- **Runions et al. (2005), *Modeling and Visualization of Leaf Venation Patterns*, ACM TOG:** source host timed out on DNS; full 3D space-colonization and Murray/Pipe flux accumulation formulation was read in Runions, Lane, Prusinkiewicz (2007).
- **Chambers, Fillmore, Stephenson, Wintraecken (2025), *Burning or Collapsing the Medial Axis is Unstable*, La Matematica:** open HAL preprint is gated behind an interactive JS bot challenge (`Anubis`), and Springer final version is paywalled. Not bypassed per project policy.
- **Betthauser et al. (2018), *A Salience Measure for 3D Shape Decomposition* (WEDF) & Chaussard, Couprie, Talbot (2011), *A Discrete $\lambda$-Medial Axis*:** open HAL PDFs gated behind the same JS bot challenge; left unread.

## 4. Cross-Domain Method Comparison Matrix

| Family & Primary Source | Topological Guarantee | Noise Stability | Principal Failure Mode | Complexity / Cost | Transferable Principle |
|---|---|---|---|---|---|
| $\lambda$-MA (Chazal & Lieutier 2005) | Homotopic for $\lambda < \text{wfs}(O)$ | Hausdorff stable away from $\lambda_i$ | Erases thin structural ribs ($r < \lambda$) | Delaunay + $O(N)$ scan | Certified critical-scale lower bound |
| Erosion Thickness (Liu 2011; Yan 2016) | Continuous on sheets; uses simple-pair collapse | Ripple-invariant vs geodesic MGF | Needs clean medial mesh; misses 1D tubes; saddles disconnect | $O(\|A\|\log\|N\|)$ on medial mesh | Interior burning-vs-radius excess |
| Scale-Space Paths (Gierke & Peter 2025) | Homotopic along Branch Pruning path | Causal, similarity-invariant | Compression path disconnects loops/components | Greedy ball-impact updates | **Exclusive** unique reconstruction volume $I_{\ell,S}$ |
| DTM & DMT (Chazal 2011; Delgado 2015) | Preserves 2D sheets & 1D cycles via $\tau$-pairs | $W_2$-stable to isolated outliers | Grid alignment bias; DTM blurs creases at scale $m_0$ | $O(N)$ local V-field build | Close-pair cancellation preserves topology cleanly |
| Vessel Flux (Krissian 2000; Sato 1998; Frangi 2001) | None (voxel/Hessian map) | Suppresses white background noise | Breaks at junctions; false positives on hole rims | $O(K N)$ discrete scale sweeps | Radial flux + scale-normalized $r$ response |
| TREES / Venation (Cuntz 2010; Runions 2007) | Spanning tree (acyclic) | Competitive spatial partitioning | Cannot recover cycles; MST needs carrier points | $O(N \log N)$ nearest allocation | **Basipetal flux/diameter accumulation** |
| River Pruning (Tarboton 1991; Montgomery 1992) | Directed drainage forest | Channel heads shift monotonically with $\tau$ | Drainage area alone fails on steepness changes | $O(N \log N)$ flow routing | Threshold by **carried drainage + local slope** |
| HJS / MCF (Siddiqi 2002; Tagliasacchi 2012) | Homotopic (simple-point / manifold collapse) | Integral AOF smoothes moderate boundary ripples | Noise helices ($56\%$ overlap); length heuristic at ends | $O(n + k\log k)$ grid / Cholesky MCF | Homotopy-preserving simple-point peel |
| $\theta$-SMA & HGVG (Foskey 2003; Choset 2000) | HGVG connected via $\text{GVG}^2$; $\theta$-SMA drops homotopy | $\theta$-SMA stable across flat tessellations | $\theta$-SMA keeps needle noise; 3D GVG halos disconnect | Octree SDF / continuation trace | Clearance ties directly to physical tolerance |

## 5. Step 2 Pre-Registered Hypothesis & Z3 Local-Configuration Proofs

**Hypothesis (`#2782`):** Judge each simple skeleton branch/cell $e$ by bottom-up **Kirchhoff accumulated exclusive carried volume / flow** ($Q(e) = v_{\text{excl}}(e) + \sum_{c} Q(c)$) divided by accumulated footprint surface area ($A_{\text{acc}}(e) = a_{\text{foot}}(e) + \sum_{c} A_{\text{acc}}(c)$), keeping $d_{\text{excl}}(e) = Q(e)/A_{\text{acc}}(e)$ above the calibrated noise bound $\delta/2$ with a simple-leaf cycle guard—rather than branch length, separation angle, or circumradius.

### 5.1 Two Refutations of the 2026-12-12 Desk Note (`ROBUST_MEDIAL_AXIS_PRUNING_2026-12.md`)

Running Z3 exact real-arithmetic models (`tools/Z3Pilot/medial_pruning_flow.py`) exposed two structural errors in the earlier informal carried-depth note:

1. **Exclusive reconstruction volume vs. raw FT-inverse Voronoi volume:** A shallow flat bump of height $h \le \delta$ and width $w > 2(T+h)$ on a slab of thickness $T$ owns an interior Voronoi region reaching down to depth $(T+h)/2$, giving $V_{\text{vor}}/A = \Theta(T) > \delta$ (`cex_voronoi_volume_keeps_shallow_bump_on_thick_slab`). Only the *exclusive* reconstruction volume $v_{\text{excl}}(e)$ (unique impact in Gierke & Peter 2025) isolates the feature's actual geometry.
2. **Calibration $\delta/2$ vs. $\delta$ and 2D-vs-3D dimensionality factor:** At threshold $\delta$, a $3\delta$-wide 2D square rib with end-cap footprint has $d_{\text{excl}} = 9\delta^2 / 9\delta = \delta$ (pruned by $d \le \delta$), and **every 3D circular or square tube of width $t = 3\delta$ and any length $L > 0$** satisfies $d_{\text{excl,3D}} = \frac{t L}{4L + t} < \frac{3}{4}\delta < \delta$ (`unsat_desk_note_always_prunes_3delta_3d_tube` proved universally `UNSAT`). Calibrating the cut to $d_{\text{excl}} \le \delta/2$ provably rejects all $h \le \delta$ triangular bumps (2D), $90^\circ$ corner wedges ($s \le \delta$), and 3D ridge bumps while preserving both $t \ge 3\delta, L \ge \delta$ 2D ribs ($\ge 0.6\,\delta$) and $t \ge 3\delta, L \ge 2\delta$ 3D tubes ($\ge \frac{6}{11}\delta$).

### 5.2 Z3 Formal Obligations & Solver-Verified Rational Witnesses

Running `tools/Z3Pilot/test_medial_pruning_flow.py` checks 42 quantifier-free `QF_NRA`/`QF_LRA` obligations (11 `UNSAT` theorems paired with 11 `SAT` non-vacuity and 10 controlled `__control_*` mutants, plus 9 `SAT` counterexamples and 1 symmetric exact-tie witness; summary in [`z3_summary.txt`](../../benchmarks/MedialAxisPruningSpike/results/z3_summary.txt)) in `0.51 s` (`unittest 1.03 s`). Extracted exact rational witnesses (`--witnesses`, $\delta = 1$):

| Obligation ID | Z3 Result | Solver Witness ($\delta = 1$) / Mutant Scope | Procedural C# Fixture Spec |
|---|---|---|---|
| `cex_length_keeps_noise_spike_drops_thick_stub` | `SAT` | Spike `(w=1, h=15/16)`, stub `(t=6, L=5/8)`, `tau_len=29/32` | Extrude wall with `(1, 15/16)` triangle vs `6 x 5/8` stub (3D fixture uses `L=0.85`): length keeps spike, flow keeps stub (`15/29 > 1/2`) |
| `cex_lambda_ma_drops_long_thin_rib` | `SAT` | Rib `(t=7/2, L=11)`, slab bump `(R=4, w=1, h=1/2)`, `lam=2` | Half-thickness `R=4` slab with `(1, 1/2)` bump + `(7/2, 11)` rib; `lambda=2` erases rib (`7/4 < 2`) |
| `cex_theta_sma_keeps_needle_noise_spike` | `SAT` | Needle `(w=1/4, h=1/2)`, fillet leg `s=6`, `c0=1/4` | Sharp `~151.9 deg` needle vs `90 deg` `s=6` fillet; `theta`-SMA keeps needle and drops fillet |
| `cex_sat_swallows_thin_fin_near_thick_body` | `SAT` | 3D fin `(t=4, L=3)` on ball `R=13`, SAT `s=47/32` (`~1.469`) | Sphere radius `13` joined with `4 x 4 x 3` fin; SAT `s=47/32` absorbs fin tip ball completely |
| `cex_unnormalized_volume_fails_2k_scaling` | `SAT` | `(V=1, A=1, V0=1, alpha=1)` scaled by `2x` (`8V=8`) | Scale `(V, A, delta)` by `2^k`; raw threshold flips while `d_excl <= alpha*delta` is invariant |
| `cex_tessellation_vertex_count_bias` | `SAT` | Branch 1 `(1, 1, rho=1)` vs Branch 2 `(1/2, 1, rho=2)` | Subdivide one branch `2x` without changing shape; unweighted vertex ranking flips |
| `cex_voronoi_volume_keeps_shallow_bump_on_thick_slab` | `SAT` | Mesa `(w=10, h=1)` on slab `T=31/8` | Flat step `w=10, h=1` on thick slab `31/8` catches FT-inverse vs `V_excl` depth bug |
| `cex_desk_note_2d_threshold_delta_prunes_3delta_square_rib` | `SAT` | 2D square rib `(t=3, L=3)` | Exact `3 x 3` square rib ties `d = 1 == delta` under naive `d <= delta` |
| `cex_desk_note_3d_tube_pruned_at_delta` | `SAT` | 3D tube `(t=3, L=10)` (`d_excl = 30/43 < 1`) | Long `t=3` 3D cylinder/prism proves naive `d <= delta` defect across all lengths (`UNSAT` proof) |
| `sat_exact_threshold_tie_on_symmetric_3d_tube` | `SAT` | 3D symmetric stub `(t=4, L=1)` (`d_excl = 4/8 == 1/2`) | Frame-tie canary for `Similarity.All()` exact tie at `delta = 1` |

Proven `UNSAT` theorems across all reals (+ paired `__control_*` mutants verified `SAT`):

- **`unsat_2d_triangular_bump_below_half_delta` / `unsat_3d_ridge_bump_below_half_delta`:** Every triangular or prismatic bump with $0 < h \le \delta$, $w > 0$, and arbitrary apex overhang $a \in \mathbb{R}$ strictly satisfies $d_{\text{excl}} < \delta/2$. Mutant testing $0.49\,\delta$ is `SAT` (`w = 51, h = 1`).
- **`unsat_2d_rectangular_rib_kept_above_half_delta` / `unsat_3d_tube_3delta_len_2delta_above_half_delta`:** Every $t \ge 3\delta, L \ge \delta$ 2D rib and $t \ge 3\delta, L \ge 2\delta$ 3D tube exceeds $\delta/2$. Mutants relaxing $L \le \delta$ (`L = 1/2` in 2D, `L = 1` in 3D) are `SAT`, mapping the short-stub transition boundary.
- **`unsat_2d_corner_fillet_small_pruned` / `_large_kept`:** Within $3.14 < \pi < 3.15$, $90^\circ$ corner wedges with leg $s \le \delta$ prune strictly below $\delta/2$, whereas $s \ge 5\delta$ fillets survive strictly above $\delta/2$; crossing occurs in $(\delta, 5\delta)$ (`SAT` at `s = 19/4`).
- **`unsat_2k_scaling_invariance_carried_depth`:** Scaling $(V, A, \delta) \mapsto (s^3 V, s^2 A, s\delta)$ preserves $V \le \alpha\delta A$ identically; omitting threshold scaling is `SAT`.
- **`unsat_kirchhoff_monotone_accumulation` & `unsat_carried_depth_subdivision_invariance`:** Non-negative bottom-up flow guarantees $Q(\text{parent}) \ge Q(\text{child})$, conservation $Q(\text{root}) = \sum v_i$, and invariance under footprint subdivision (disproved for unweighted segment averaging via `SAT` mutant).
- **`unsat_cycle_guard_preserves_handle`:** On the 4-vertex cycle-plus-leaf model (`e01,e12,e20` triangle plus leaf `e23`), restricting pruning to simple degree-1 leaves preserves $\beta_1 = 1$ regardless of edge depth scores; disabling the leaf guard breaks $\beta_1$ to `0` (`SAT`).

## 6. Step 3 Spike Implementation, Base-Complex Reduction, Invariances, Mutants & Known-Gain Canaries

The Step 3 prototype ([`benchmarks/MedialAxisPruningSpike/`](../../benchmarks/MedialAxisPruningSpike/README.md)) builds on untouched `geometry3Sharp` primitives (`Delaunay3`, `DMeshAABBTree3` / `FastWindingNumber`, `MeshWallThickness.InscribedSphere`, `Remesher`, and `ExactMeshBoolean`). Zero `mesh_ops/` or core library files were modified. Committed outputs reside under [`results/`](../../benchmarks/MedialAxisPruningSpike/results/thingi50_summary.md): [`canary_results.csv`](../../benchmarks/MedialAxisPruningSpike/results/canary_results.csv), [`thingi50_results.csv`](../../benchmarks/MedialAxisPruningSpike/results/thingi50_results.csv), [`thingi50_summary.md`](../../benchmarks/MedialAxisPruningSpike/results/thingi50_summary.md), and [`z3_summary.txt`](../../benchmarks/MedialAxisPruningSpike/results/z3_summary.txt).

- **Interior 2-complex & 4-phase Betti-preserving base reduction (`ReduceBaseComplex`):** Before any pruning rule scores edges, a homotopy-preserving base-complex simplifier reduces raw Delaunay dual fragmentation while retaining genuine 2D sheets (`canary_unit_box_dense`, Z3 slabs/fins):
  - *Phase 0a/0b & Phase 1 (swallowed Whitehead collapse with sheet-preserving rim guard):* Classifies swallowed interior Voronoi vertices/edges against parent balls via exact binary BVHs, and collapses swallowed free triangle/edge pairs without eroding genuine sheet rims.
  - *Phase 2 (component-atomic origin-tracked ribbon peel, $\beta = 0.55$):* Strips spurious sliver sheet rims along boundary ribbons atomically per connected sheet component.
  - *Phase 3 (BVH carried-ball leaf collapse, $\eta = 0.22$):* Collapses simple tubular leaf vertices already covered by parent inscribed balls.
  - *Phase 4 (degree-2 swallowed bridge contraction with cycle guard):* Contracts degree-2 globally swallowed 1D bridge chains via a work queue while preserving handle loops (`!alreadyConnected`).
  - *Remesh-neutral site subdivision:* Uniformly splits edges above `0.25` (up to `<= 6` segments via `Math.Ceiling(maxEdgeLen / 0.14)` without source-mesh-dependent coarsening).
- **Exact `SphereLuneVolume` & flow pruning:** Rewrites $R \approx r$ lune overlap terms against catastrophic cancellation (`R - r` factorization), partitions surface footprint area by solid angle, and peels `CarriedFlowTet` / `CarriedFlowExcl` via simple-edge (Type-1) and simple-leaf (Type-2) Kirchhoff accumulation.
- **Reproducibility & invariances (`--self-test`):**
  - `2^k` uniform scaling bit-identity (`4/4` across $2^{-20}..2^{20}$): `canary_clean_tube = 16F247512A91BCE1`, `canary_torus_handle = C8A8DB8CEC6D7C01`, `canary_y_junction_tube = A5041D516D96CFBB`, `z3_cex_length_spike_vs_stub = 2C9883760D388382`.
  - Triangle-order permutation determinism (`4/4` bit-identical) and `1%` noise repeatability (`canary_y_junction_tube = EECFC20205420651`).
  - Exact `350x350` brute-force Hausdorff parity (`deltaChmf=0.00E+000, deltaHaus=0.00E+000`) and `SphereLuneVolume` cancellation stress test at `R=1+1e-11, r=1, d=1e-9` (`Stable=3.204739E-009` vs `Legacy=0.000000E+000`).
  - `Similarity.All()` 8-frame invariance: `canary_clean_tube` (`exp=1`: `8/8 PASS`, `B=1, L=2, Betti=(1,0,0), Chmf<=0.06%, 2S-Haus<=2.20%`), `canary_torus_handle` (`exp=1`: `8/8 PASS`, `B=1, L=0, Betti=(1,1,0), Chmf<=0.11%, 2S-Haus<=1.74%`), `canary_y_junction_tube` (`exp=3`: `8/8 PASS`, `B=3, L=3, Betti=(1,0,0), Chmf=0.00%, 2S-Haus<=0.27%`); symmetric `z3_exact_tie_4x1_stub` gives `3 PASS` (`identity`, `scale 2^-10`, `scale 2^10`, `B=51`) + `5 TIE-SENSITIVE PASS` (`B` varies `11..58`, `Betti=(1,0,0)`).
- **Hand-applied mutants (`--mutants`, `6/6 KILLED`):**
  1. `DeskNoteThresholdDelta`: `base=(917N,489F) gap=0.0000` -> `mut=(546N,211F) gap=0.1203`.
  2. `DisableCycleGuard`: `canary_torus_handle` `baseBetti=(1,1,0) nodes=162` -> `mutBetti=(3,0,0) nodes=3`.
  3. `DisableKirchhoffAccum`: `z3_cex_desk_note_3d_tube` `base=(917N,489F)` -> `mut=(995N,559F)`.
  4. `DisableBallClip`: `z3_cex_desk_note_3d_tube` `base=(917N,489F)` -> `mut=(959N,516F)`.
  5. `DisableCanonicalSort`: `clean=3D213292B91CFFA7` -> `perm=92AF52B979D89E09`.
  6. `DisableBaseCollapse`: `canary_y_junction_tube` `base=(689N,3B)` -> `mut=(6043N,2B)`.

### 6.1 Structural Known-Gain Canaries & Sheet-Preservation Controls (`CANARY GATE: VALID`)

On clean and `1x`/`2x` remeshed structural canaries, `ReduceBaseComplex` removes raw dual fragmentation (`2440N -> 51N`, `2385N -> 162N`, `6043N -> 689N` on clean tube/torus/Y-tube), yielding exact expected branch counts (`B = 1, 1, 3`) and `0.0%` `iso1x -> iso2x` branch drift while preserving genuine 2D sheets on `canary_unit_box_dense` (`clean=1370F, iso1x=1349F, iso2x=3163F, noisy=1111F`, `S=1` large sheet in `RawVoronoi` on all 4). On `1%`-noisy structural canaries measured against analytical ground-truth skeletons (`GT_SpurB` and `GT_Loss%`), `CarriedFlowExcl` cuts `GT_SpurB` by `88.3%` (`9` vs `77`), `94.8%` (`5` vs `97`), and `81.2%` (`31` vs `165`) relative to `LengthPrune2x` at equal or lower `GT_Loss%` (note that `RawVoronoi` post-`BaseCollapse` itself already has `GT_SpurB = 5, 0, 2` before single-triangle Type-1 rim peeling fragments noisy rims into extra small sheet islands):

| Canary (`expB`, `expBetti`) | Variant | `RawPre -> RawBase` (`N/F/B`) | `RawVoronoi` `GT_SpurB` / `GT2SH` | `LengthPrune2x` `B` / `GT_SpurB` / `Loss%` | `LambdaMA1x` `B` / `Betti` | `CarriedFlowExcl` `N/F/B` (`S:sm/lg`) / `GT_SpurB` / `Loss%` / `GT2SH` |
|---|---|---|---|---|---|---|
| `canary_clean_tube` (`1`, `(1,0,0)`) | `clean` | `2440/1601/1 -> 51/0/1` | `0` / `1.75%` | `1` / `0` / `1.75%` | `1` / `(1,0,0)` | `47/0/1 (0:0/0)` / `0` / `1.75%` / `1.75%` |
| `canary_clean_tube` (`1`, `(1,0,0)`) | `iso1x` | `4028/3096/1 -> 512/0/1` | `0` / `1.28%` | `1` / `0` / `2.88%` | `1` / `(1,0,0)` | `499/0/1 (0:0/0)` / `0` / `2.13%` / `2.13%` |
| `canary_clean_tube` (`1`, `(1,0,0)`) | `iso2x` | `8364/6464/1 -> 750/0/1` | `0` / `1.24%` | `1` / `0` / `2.93%` | `1` / `(1,0,0)` | `734/0/1 (0:0/0)` / `0` / `2.41%` / `2.41%` |
| `canary_clean_tube` (`1`, `(1,0,0)`) | `noisy (1%)` | `2607/1767/3 -> 1344/763/6` | `5` / `7.78%` | `78` / `77` / `1.81%` | `6` / `(1,0,0)` | `946/460/10 (4:3/1)` / `9` / `1.81%` / `7.00%` |
| `canary_torus_handle` (`1`, `(1,1,0)`) | `clean` | `2385/1617/1 -> 162/0/1` | `0` / `1.76%` | `1` / `0` / `1.76%` | `1` / `(1,1,0)` | `162/0/1 (0:0/0)` / `0` / `1.76%` / `1.76%` |
| `canary_torus_handle` (`1`, `(1,1,0)`) | `iso1x` | `4128/3196/1 -> 556/0/1` | `0` / `1.63%` | `1` / `0` / `1.63%` | `1` / `(1,1,0)` | `556/0/1 (0:0/0)` / `0` / `1.63%` / `1.63%` |
| `canary_torus_handle` (`1`, `(1,1,0)`) | `iso2x` | `7164/5393/1 -> 835/0/1` | `0` / `0.85%` | `1` / `0` / `0.85%` | `1` / `(1,1,0)` | `835/0/1 (0:0/0)` / `0` / `0.85%` / `0.85%` |
| `canary_torus_handle` (`1`, `(1,1,0)`) | `noisy (1%)` | `2336/1568/1 -> 1189/667/1` | `0` / `8.35%` | `98` / `97` / `1.80%` | `1` / `(1,1,0)` | `1019/518/6 (3:2/1)` / `5` / `1.52%` / `8.23%` |
| `canary_y_junction_tube` (`3`, `(1,0,0)`) | `clean` | `6043/4597/1 -> 689/0/3` | `0` / `1.24%` | `3` / `0` / `3.10%` | `3` / `(1,0,0)` | `680/0/3 (0:0/0)` / `0` / `2.20%` / `2.20%` |
| `canary_y_junction_tube` (`3`, `(1,0,0)`) | `iso1x` | `5957/4435/1 -> 575/0/3` | `0` / `1.04%` | `3` / `0` / `2.76%` | `3` / `(1,0,0)` | `562/0/3 (0:0/0)` / `0` / `2.38%` / `2.38%` |
| `canary_y_junction_tube` (`3`, `(1,0,0)`) | `iso2x` | `11663/8414/1 -> 708/0/3` | `0` / `1.26%` | `3` / `0` / `3.20%` | `3` / `(1,0,0)` | `692/0/3 (0:0/0)` / `0` / `2.47%` / `2.47%` |
| `canary_y_junction_tube` (`3`, `(1,0,0)`) | `noisy (1%)` | `4308/2862/1 -> 2922/1750/5` | `2` / `6.98%` | `168` / `165` / `1.07%` | `5` / `(1,0,0)` | `2127/1128/34 (15:14/1)` / `31` / `0.89%` / `6.71%` |

Summary of Z3 witness fixtures and the sheet-box control (`clean -> 1% noisy` `CarriedFlowExcl` vs `LengthPrune2x` in [`canary_results.csv`](../../benchmarks/MedialAxisPruningSpike/results/canary_results.csv)):

| Fixture (`delta`, `tris`) | `RawVoronoi` Clean `N/F/B` (`Betti`) | `LengthPrune2x` Clean -> Noisy `B` | `CarriedFlowExcl` Clean -> Noisy `B` (`cov% C/N`) | Noisy `RawVoronoi` -> `CarriedFlowExcl` `Betti` |
|---|---|---|---|---|
| `z3_cex_length_spike_vs_stub` (`1`, `1416`) | `1550/997/4` (`(1,0,0)`) | `99 -> 72` | `43 -> 43` (`100.0 / 97.8%`) | `(1,0,7) -> (1,0,7)` |
| `z3_cex_lambda_rib_vs_slab_bump` (`1`, `1052`) | `1175/727/12` (`(1,0,0)`) | `61 -> 65` | `33 -> 34` (`99.0 / 92.9%`) | `(1,0,0) -> (1,0,0)` |
| `z3_cex_sat_fin_on_ball` (`1`, `2516`) | `411/238/6` (`(1,0,0)`) | `18 -> 21` | `8 -> 17` (`59.3 / 47.3%`) | `(1,0,0) -> (1,0,0)` |
| `z3_cex_desk_note_3d_tube` (`1`, `654`) | `1149/678/2` (`(1,0,0)`) | `34 -> 65` | `13 -> 43` (`100.0 / 100.0%`) | `(1,0,0) -> (1,0,0)` |
| `z3_exact_tie_4x1_stub` (`1`, `1052`) | `3563/2265/44` (`(1,0,0)`) | `109 -> 110` | `51 -> 58` (`99.7 / 99.8%`) | `(1,0,6) -> (1,0,6)` |
| `canary_unit_box_dense` (`0.1`, `1452`) | `2093/1370/2` (`(1,0,0)`) | `1 -> 56` | `3 -> 6` (`100.0 / 94.4%`) | `(1,0,0) -> (1,0,0)` |

## 7. Thingi10K 50-Model Evaluation, Equal-Feature-Loss Pareto Curve & Kill-Rule Verdict

All `50/50` closed manifold Thingi10K meshes (`1,044`–`14,802` tris, median `3,548` tris; fetched via `fetch_thingi_subset.py --out-dir <out-dir> --count 50 --seed 20261214`) were evaluated in six contiguous `--skip`/`--limit`/`--append` batches and aggregated alongside the live canary gate (`--canaries --summarize-csv`, [`thingi50_summary.md`](../../benchmarks/MedialAxisPruningSpike/results/thingi50_summary.md)) under registered parameters: `delta = 0.01 * diag`, registered `1%` boundary noise (`amp = 1.0 * delta`), and independent `Remesher` 5-pass projection pairs (`50/50` closed `iso1x -> iso2x` pairs, `0` dropped, triangle ratio median `1.97x`, p90 `2.17x`, `0` hard timeouts `> 60 s`).

- **Pre-collapse vs. post-`BaseCollapse` census (`RawPre -> RawBase`):** On clean inputs, medians move from `19124.5N / 13422.5F / 29B` (`S=1, C=23, Rc=1`) to `12740N / 6844F / 82B` (`S=6.5, C=74, Rc=0`); across `iso1x -> iso2x`, branch drift drops from `50.0%` (`p90 166.7%`) pre-collapse to `37.1%` (`p90 88.4%`) post-collapse (`abs_med dLargeS = 0.0`, `dCurve = 5.5`). Under `CarriedFlowExcl` (`0.5x`), residual Type-1 single-triangle sheet-rim nibbling raises `iso1x -> iso2x` drift back to `47.4%` (`p90 150.0%`; `abs_med dSmallS = 9.0, dCurve = 15.5`).
- **`SphereLuneVolume` cancellation fix quantification (`CarriedFlowExcl` vs. `CarriedFlowExclLegacyLune`):** Across all `200` Thingi10K model-variants, `10/200` differ (`3` with branch deltas; `max|dNodes| = 4`, `max|dBranches| = 2`, `max|dGap/Diag| = 0.000E+000`), and `5/36` canary evaluations differ (`max|dBranches| = 2` on `z3_cex_lambda_rib_vs_slab_bump`, `z3_cex_sat_fin_on_ball`, and `z3_exact_tie_4x1_stub`). While fixing `R ~ r` cancellation improves numerical robustness, on coarse discrete meshes `SphereLuneVolume` still scales as $O(r^2 \Delta)$ against single-tet solid-angle `aAcc[u]` $O(h_{\text{mesh}}^2)$, introducing an $(r/h)^2$ coupling on finely tessellated patches near thick bodies.

### 7.1 Dual Runtime Baselines (`ms` on Clean Thingi10K Variants)

| Stage / Routine | Median (ms) | p90 (ms) | Max (ms) |
|---|---|---|---|
| `Extract (Delaunay + Winding + BaseCollapse)` | `1181.0` | `7613.3` | `23850.5` |
| `BaseCollapse (within Extract)` | `508.1` | `3782.4` | `14661.5` |
| `Rule only: LambdaMA1x (skeleton baseline)` | `34.9` | `275.1` | `940.0` |
| `Rule only: CarriedFlowExcl (0.5x)` | `90.5` | `524.2` | `1825.0` |
| `Total Extract + LambdaMA1x` | `1217.8` | `7840.4` | `24790.5` |
| `Total Extract + CarriedFlowExcl` | `1269.0` | `8034.2` | `25675.4` |
| `Existing MeshWallThickness(InscribedSphere)` | `270.9` | `797.6` | `2250.3` |

- **Runtime ratios & timeout scope:** Total `(Extract + CarriedFlowExcl) / (Extract + LambdaMA1x)` = `1.03x` median (`1.09x` p90); rule-only `CarriedFlowExcl / LambdaMA1x` = `1.76x` median; `(Extract + CarriedFlowExcl) / MeshWallThickness(IS)` = `4.50x` median (`16.54x` p90).
- **Over-20s case:** Only `1/50` clean models (`id=112920`, `9,296` tris) exceeds `20 s` (`Extract = 23,850.5 ms` = `9,188.9 ms` Delaunay/Winding + `14,661.5 ms` `BaseCollapse`, total `25,675.4 ms`; `TimeoutSeconds = 20.0` only guards `Delaunay3` insertion and initial classification, leaving `timed_out=0` in CSV so the overrun is recorded rather than aborted). For `Extract + CarriedFlowExcl`, all `noisy`, `iso1x`, and `iso2x` runs finish within `14,186.4 ms` (`id=99467 iso2x`; max across all rules is `14,537.9 ms` for `LengthPrune2x`).

### 7.2 Unconditional All-Methods Pareto Benchmark (50 Thingi10K Models, 1% Noise)

Noisy `SpurB` below is `max(0, noisy.Branches - clean.Branches)` and `SpurB Pool` compares the 50-model sum against `LengthPrune2x` without filtering out zeros:

| Method | Clean `N/F/B/L` (med) | Noisy `SpurB` (med/p90) | `SpurB` Pool vs `Len2x` | Noisy `Cov%` / `Gap` | Noisy `Chmf%` / `2SHaus%` | `Iso2x B%` (med/p90) | `Iso2x Chmf%` / `2SHaus%` | `Sheets (S/L)` / `Curve/Chord` | Rule `ms` (med/p90) |
|---|---|---|---|---|---|---|---|---|---|
| `RawVoronoi` | `12740/6844/82/44` | `251.0/1569` | `-38.0%` | `78.03%` / `0.0253` | `0.80%` / `6.00%` | `37.1%/88.4%` | `0.50%` / `3.29%` | `2/6` / `74/0` | `49.5/256.6` |
| `LengthPrune0_5x` | `10841/5268/210/78` | `280.5/1592` | `-36.7%` | `77.66%` / `0.0257` | `0.81%` / `6.00%` | `38.8%/150.0%` | `0.51%` / `3.29%` | `48/10` / `161/0` | `65.2/430.0` |
| `LengthPrune1x` | `10307/4907/279/102` | `252.5/1304` | `-22.3%` | `76.19%` / `0.0260` | `0.82%` / `6.00%` | `59.3%/164.4%` | `0.52%` / `3.32%` | `52/9` / `230/0` | `84.9/529.9` |
| `LengthPrune2x` | `9112/4459/284/112` | `195.0/1075` | `0.0%` | `73.99%` / `0.0275` | `0.85%` / `5.91%` | `66.1%/154.9%` | `0.53%` / `3.45%` | `48/9` / `232/0` | `88.8/589.1` |
| `LengthPrune3x` | `7980/4167/264/128` | `152.5/819` | `11.5%` | `70.52%` / `0.0294` | `0.88%` / `5.97%` | `67.0%/95.2%` | `0.53%` / `3.74%` | `48/8` / `238/0` | `115.1/562.9` |
| `LengthPrune5x` | `6634/3597/258/96` | `135.5/863` | `22.6%` | `64.89%` / `0.0348` | `0.92%` / `6.33%` | `49.7%/76.5%` | `0.53%` / `4.22%` | `42/14` / `206/0` | `106.4/601.4` |
| `LengthPrune8x` | `5528/2452/234/78` | `98.0/855` | `30.5%` | `60.48%` / `0.0430` | `1.09%` / `7.28%` | `43.1%/69.3%` | `0.58%` / `4.81%` | `30/12` / `184/0` | `122.3/639.7` |
| `LambdaMA1x` | `10840/5810/102/70` | `248.5/1087` | `14.6%` | `73.36%` / `0.0264` | `0.80%` / `6.10%` | `52.5%/195.6%` | `0.52%` / `3.43%` | `2/4` / `99/1` | `34.9/275.1` |
| `LambdaMA2x` | `7576/4250/110/86` | `85.5/742` | `51.8%` | `60.06%` / `0.0353` | `0.80%` / `6.15%` | `56.1%/275.0%` | `0.65%` / `5.48%` | `4/3` / `106/1` | `31.2/256.0` |
| `ThetaSMA30` | `10990/6512/118/73` | `391.5/1905` | `-63.2%` | `77.07%` / `0.0258` | `0.78%` / `5.99%` | `35.4%/138.0%` | `0.49%` / `3.17%` | `6/6` / `102/3` | `44.1/262.1` |
| `ThetaSMA60` | `10386/6153/130/82` | `462.5/2223` | `-82.3%` | `75.99%` / `0.0261` | `0.79%` / `5.99%` | `35.7%/138.0%` | `0.50%` / `3.17%` | `6/8` / `117/4` | `43.1/214.7` |
| `CarriedFlowTet` | `10292/5720/126/16` | `116.0/819` | `26.0%` | `71.47%` / `0.0298` | `0.82%` / `5.93%` | `41.2%/120.8%` | `0.52%` / `3.51%` | `28/10` / `84/0` | `78.9/518.0` |
| `CarriedFlowExcl0_25x` | `10428/5182/138/16` | `134.0/964` | `25.4%` | `71.42%` / `0.0315` | `0.85%` / `6.35%` | `28.6%/146.2%` | `0.52%` / `3.76%` | `34/9` / `89/0` | `72.9/480.7` |
| `CarriedFlowExcl` | `9499/4805/181/12` | `98.5/807` | `33.1%` | `68.69%` / `0.0346` | `0.91%` / `6.65%` | `47.4%/150.0%` | `0.53%` / `4.11%` | `48/10` / `107/0` | `90.5/524.2` |
| `CarriedFlowExcl1x` | `8550/3589/236/12` | `90.0/779` | `39.8%` | `63.66%` / `0.0395` | `0.96%` / `7.53%` | `59.1%/181.1%` | `0.54%` / `4.83%` | `64/17` / `140/0` | `99.3/508.6` |
| `CarriedFlowExcl1_5x` | `7479/2872/245/8` | `59.0/755` | `42.7%` | `61.75%` / `0.0409` | `1.07%` / `7.66%` | `72.1%/187.2%` | `0.56%` / `5.42%` | `76/18` / `144/0` | `96.5/475.7` |
| `CarriedFlowExcl2x` | `6458/2458/238/6` | `49.0/738` | `49.2%` | `60.81%` / `0.0431` | `1.16%` / `8.04%` | `93.0%/250.0%` | `0.64%` / `5.75%` | `70/21` / `140/0` | `82.8/606.8` |
| `CarriedFlowExclLegacyLune` | `9500/4805/181/12` | `98.0/807` | `33.1%` | `68.69%` / `0.0346` | `0.91%` / `6.65%` | `47.4%/150.0%` | `0.53%` / `4.11%` | `48/10` / `107/0` | `87.0/539.0` |

- **Equal-feature-loss Pareto (~71% & ~69% coverage):** At matched `~71%` noisy coverage, `CarriedFlowTet` (`Cov 71.47%`, `SpurB 116.0`, median noisy `B=298.0`, `2S-Haus 5.93%`) and `CarriedFlowExcl0_25x` (`Cov 71.42%`, `SpurB 134.0`, median noisy `B=343.5`) cut net excess branches vs `LengthPrune3x` (`Cov 70.52%`, `SpurB 152.5`, median noisy `B=475.5`, `2S-Haus 5.97%`) by only `16.4%` and `15.7%` pooled (`23.9%` and `12.1%` median).
- **Equal-feature-loss Pareto (~69% & ~60.5% coverage):** At `CarriedFlowExcl` (`0.5x`, `Cov 68.69%`, `2S-Haus 6.65%`), pooled excess-branch reduction reaches `33.1%` vs `LengthPrune2x` (`Cov 73.99%`), `24.4%` vs `LengthPrune3x` (`Cov 70.52%`), and `13.5%` vs `LengthPrune5x` (`Cov 64.89%`). At `CarriedFlowExcl2x` (`Cov 60.81%`, `2S-Haus 8.04%`) vs `LengthPrune8x` (`Cov 60.48%`, `2S-Haus 7.28%`), median `SpurB` drops `50.0%` (`49.0` vs `98.0`) and pooled excess drops `26.8%` (median noisy `B` `354.5` vs `366.0`; 50-model sum `31,924` vs `33,794`, `5.5%` pooled reduction).

### 7.3 Betti Homology Across Clean, 1%-Noisy, and Remeshed Variants

| Method | Clean vs Raw `Brk%` | Clean vs Solid `Brk%` | Noisy vs Raw `Brk%` | Noisy vs Solid `Brk%` | Iso1x vs Raw `Brk%` | Iso1x vs Solid `Brk%` | Iso2x vs Raw `Brk%` | Iso2x vs Solid `Brk%` |
|---|---|---|---|---|---|---|---|---|
| `RawVoronoi` | `0.0%` | `78.0%` | `0.0%` | `100.0%` | `0.0%` | `64.0%` | `0.0%` | `68.0%` |
| `LengthPrune0_5x`..`LengthPrune8x` | `0.0%` | `78.0%` | `0.0%` | `100.0%` | `0.0%` | `64.0%` | `0.0%` | `68.0%` |
| `LambdaMA1x` | `76.0%` | `94.0%` | `98.0%` | `100.0%` | `54.0%` | `68.0%` | `78.0%` | `82.0%` |
| `LambdaMA2x` | `90.0%` | `96.0%` | `98.0%` | `100.0%` | `84.0%` | `84.0%` | `92.0%` | `94.0%` |
| `ThetaSMA30` | `90.0%` | `92.0%` | `100.0%` | `100.0%` | `68.0%` | `72.0%` | `64.0%` | `72.0%` |
| `ThetaSMA60` | `94.0%` | `96.0%` | `100.0%` | `100.0%` | `78.0%` | `78.0%` | `78.0%` | `84.0%` |
| `CarriedFlowTet` | `0.0%` | `78.0%` | `0.0%` | `100.0%` | `0.0%` | `64.0%` | `0.0%` | `68.0%` |
| `CarriedFlowExcl0_25x`..`CarriedFlowExcl2x` | `0.0%` | `78.0%` | `0.0%` | `100.0%` | `0.0%` | `64.0%` | `0.0%` | `68.0%` |
| `CarriedFlowExclLegacyLune` | `0.0%` | `78.0%` | `0.0%` | `100.0%` | `0.0%` | `64.0%` | `0.0%` | `68.0%` |

- **RawVoronoi vs. `InputSolidBetti` mismatch breakdown:** `CarriedFlowExcl` and `LengthPrune` preserve the `RawVoronoi` homology identically (`0.0%` break vs `RawVoronoi` across all `200/200` Thingi10K runs and `36/36` canary runs), whereas non-simple-guard rules break homology heavily (`LambdaMA1x 54–98%`, `ThetaSMA30 64–100%`). However, `RawVoronoi` itself already disagrees with `InputSolidBetti` on `39/50` clean (`b0=2, b1=36, b2=28`), `50/50` `1%`-noisy (`b0=4, b1=49, b2=50`), `32/50` `iso1x` (`b0=3, b1=28, b2=26`), and `34/50` `iso2x` (`b0=0, b1=28, b2=25`) models, with `rb1 > sb1` on `36 / 49 / 28 / 27` models and `rb1 < sb1` on `1/50` (`iso2x`). The $\beta_2 > 0$ voids (`28/50` clean, `50/50` noisy, plus `1%`-noisy `z3_cex_length_spike_vs_stub` $\beta_2 = 7$ and `z3_exact_tie_4x1_stub` $\beta_2 = 6$) arise from unfilled Delaunay dual 3-cells around interior Delaunay vertices whose incident tet star is sealed or partially rejected by flood-fill / `IsPointInside` (`> 0.75`); the complete per-model cause of all `rb1 != sb1` discrepancies on arbitrary Thingi10K shapes (including `id=89518` `iso2x` `rb1=4 < sb1=5`) is **cause not understood**.

### 7.4 Pre-Registered Per-Criterion Verdict (`#2782`)

| Criterion (`#2782`) | Procedural Canary Result (`VALID`) | Thingi10K 50-Model Result (1% Noise / `2x` Remesh) | Verdict |
|---|---|---|---|
| **Canary Gate** | `canary_clean_tube` (`1`), `canary_torus_handle` (`1`, `(1,1,0)`), `canary_y_junction_tube` (`3`) hit exact `B`, `Betti`, `0.0%` remesh drift, `8/8` `Similarity.All()`, `6/6` mutants killed; `canary_unit_box_dense` keeps sheet (`S=1`). | Gate `VALID`; `0` dropped remeshes (`50/50`), `0` hard timeouts. | **PASS (Run Valid)** |
| **1. Spurious Branch Reduction (`>= 50%` vs `LengthPrune` at `<=` feature loss)** | `CarriedFlowExcl` cuts `GT_SpurB` vs `LengthPrune2x` by `88.3%` (`9` vs `77`), `94.8%` (`5` vs `97`), and `81.2%` (`31` vs `165`) at `<=` `GT_Loss%`. | **Killed:** `33.1%` pooled reduction vs `LengthPrune2x`, `24.4%` vs equal-cov `LengthPrune3x` (`Cov 68.7%` vs `70.5%`), `13.5%` vs `LengthPrune5x`, `26.8%` pooled reduction at `2x` vs `Len8x` (`2S-Haus` `8.04%` vs `7.28%`). | **KILL TRIGGERED (cause understood: Type-1 rim fragmentation + `(r/h)^2` area coupling)** |
| **2. `2x` Uniform Isotropic Remesh (`<= 25%` branch drift)** | `0.0%` drift on all 3 structural canaries (`1 -> 1`, `1 -> 1`, `3 -> 3`; `GT 2S-Haus <= 2.47%`). | **Killed:** `47.4%` med / `150.0%` p90 on `CarriedFlowExcl` (`RawVoronoi` `37.1%` med / `88.4%` p90, `2S-Haus 3.29–4.11%`). Type-1 rim nibbling understood; residual non-tubular CAD curvelet drift on `RawVoronoi` is **cause not understood**. | **Stopped, cause not understood (Type-1 rim nibbling understood; `RawVoronoi` CAD curvelet drift cause not understood)** |
| **3. Homology (`Betti`), `2^k` Scaling & `Similarity.All()`** | `2^k` (`4/4`), perm (`4/4`), `Similarity.All()` (`8/8` structural), `0.0%` break vs `RawVoronoi`; noisy Z3 `b2 > 0` on `2/5` fixtures. | Pruning operator: `0.0%` break vs `RawVoronoi` (`200/200`). End-to-end vs `InputSolidBetti`: **Killed** (`78%/100%/64%/68%` break already on `RawVoronoi`). $\beta_2 > 0$ from unfilled dual 3-cells understood; `rb1 != sb1` is **cause not understood**. | **Stopped, cause not understood (pruning operator PASS vs `RawVoronoi`; `RawVoronoi` vs `InputSolidBetti` fails: $\beta_2 > 0$ voids understood, `rb1 != sb1` incl. `id=89518` cause not understood)** |
| **4. Runtime (`<= 3x` baseline & `<= 20 s`)** | Sub-second on all 9 procedural canaries (`276 ms` max collapse on clean). | vs `LambdaMA1x`: `1.03x` total / `1.76x` rule-only (**PASS**). vs `MeshWallThickness(IS)`: `4.50x` med / `16.54x` p90, and `1/50` clean (`id=112920`, `25.7 s`) exceeds `20 s` (**Killed**). | **KILL TRIGGERED vs `MeshWallThickness(IS)` & `20 s` max (PASS vs `LambdaMA1x`)** |

### 7.5 Weakest Point & Recommendation (Round 2 Raw Delaunay Dual)

- **Overall verdict (Round 2 raw Delaunay dual):** **Stopped; cause partly not understood (RawVoronoi CAD curvelet drift; rb1 != sb1 incl. id 89518)** — stop library `mesh_ops/` implementation built on a raw Delaunay dual 2-skeleton. Both open Round 2 causes are resolved in Round 3 below (§7.6).
- **Weakest point (Round 2):** The raw interior Delaunay Voronoi 2-skeleton is neither topologically equivalent to the input solid (`78%` clean / `100%` noisy `RawVoronoi` vs `InputSolidBetti` mismatches) nor closed under Type-1 rim peeling without generating small detached sheet islands (`33.1%` pooled noise reduction on Thingi10K, `47.4%` remesh drift). In addition, coupling `O(r^2 * delta)` `SphereLuneVolume` directly with `O(h^2)` per-tet solid-angle footprints introduces tessellation sensitivity on fine patches near thick regions.
- **Round 3 scope (executed before any library code):** Diagnose both Round 2 open causes (`r3_failure_diagnosis.txt`), pre-register and evaluate an alternative sphere-shrinking medial axis (`ShrinkingBallMedial.cs`) against the same 4 criteria, canaries, and Thingi50 at `1%` noise + `2x` remesh (§7.6).

### 7.6 Round 3: Failure Diagnosis & Sphere-Shrinking Medial Axis (`#2782`)

#### 7.6.1 Diagnosis of Round 2 Open Causes (`r3_failure_diagnosis.txt`)

- **`RawVoronoi` `iso1x -> iso2x` CAD curvelet drift ([`Round3Diagnosis.cs`](../../benchmarks/MedialAxisPruningSpike/Round3Diagnosis.cs), [`r3_failure_diagnosis.txt`](../../benchmarks/MedialAxisPruningSpike/results/r3_failure_diagnosis.txt)):**
  - `118916`: `RawBase` `9 -> 54` (`0` vanished / `45` appeared, `45/45` `REPART_ON_SHEET`), `r/hLoc` median `0.28` (`45/45` `r < hLoc`), `Betti` `(1,7,2) -> (1,7,1)`.
  - `1501547`: `RawBase` `47 -> 192` (`1` vanished / `146` appeared, `146/146` `REPART_ON_SHEET`), `r/hLoc` median `0.49` (`97/146` `r < hLoc`), `Betti` `(1,9,0) -> (1,64,41)`.
  - `985343`: `RawBase` `497 -> 1421` (`0` vanished / `924` appeared, `924/924` `REPART_ON_SHEET`), `r/hLoc` median `0.07` (`924/924` `r < hLoc`), `Betti` `(1,36,1) -> (1,29,0)`.
  - Across all 3 models, all `1,115` appeared branches (`45 + 146 + 924`) have `geomAbsent = 0` and `repartitionedWithinTau = 1,115` (`100%` sheet repartitioning where `r < hLoc`).
- **Model `89518` (`rb1=4 < sb1=5` at `iso2x`, `diag=103.446017`):**
  - Shortest $H_1$ cycle matching identifies the lost handle as `iso1x L1` (`centroid=(7.318, 29.898, 6.531)`, `len/diag=0.7728`, `rMin=0.8686`, `rMin/hIso2=0.256`; nearest clean loop `L4` has `rMin=0.2306`, `rMin/hIso2=0.068`).
  - Baseline `iso2x` loses the loop already in `primalTetB=(1,1,0)` and `baseB=(1,4,0)`. Ablations confirm surface under-sampling relative to the dual: `SkipFF` stays `(1,4,0)` (not flood-fill), `MultiPt` gives `(1,7,0)`, `ForceSubdiv2` gives `(1,6,0)`, and both `ForceSubdiv3` and `iso4x` (`hIso4=2.396839`) recover exact `(1,5,0)`.

#### 7.6.2 Sphere-Shrinking Medial Axis Alternative (`ShrinkingBallMedial.cs`)

To eliminate Delaunay dual rim fragmentation, Round 3 pre-registered on `#2782` a Ma–Bae–Hu–Kim (2012) shrinking-ball medial axis extractor with Dey & Zhao (2004) `30`-degree separation angle ([`ShrinkingBallMedial.cs`](../../benchmarks/MedialAxisPruningSpike/ShrinkingBallMedial.cs), [`ShrinkingBallRunner.cs`](../../benchmarks/MedialAxisPruningSpike/ShrinkingBallRunner.cs); background shrinking-ball dual context noted in `ShrinkingBallMedial.cs`: Jalba, Kustra & Telea 2013, Peters 2018, not read in full). It adds smooth edge-midpoint seeds, an active-set 3D MEB contact circumradius (Welzl 1991 formulation), ball consolidation (`0.25`, swallow `1.05`), winding filtering (`> 0.5`), `GF(2)` homology-preserving 2-cell filling with per-candidate `Stage 3b-ii` BFS visit caps, Whitehead 3-cell collapse, and no wall-clock `TimeoutSeconds` cutoff, paired with shared `ReduceBaseComplex` and `CarriedFlowExcl`. Pre-run gate verified before Thingi50: `--self-test-sb` `ALL PASSED` (`2^k` `4/4`, perm `4/4`, noise, all 4 `Similarity.All()` suites), `--mutants-sb` `8/8 KILLED`, and `--canaries-sb` `CANARY GATE: VALID` (`648` rows).

#### 7.6.3 Round 3 Thingi50 Per-Criterion Scorecard ([`thingi50_sb_summary.md`](../../benchmarks/MedialAxisPruningSpike/results/thingi50_sb_summary.md))

Measured over `50/50` closed manifold Thingi10K meshes (`1044`–`14802` tris, median `3548`; `50/50` closed `iso1x -> iso2x` pairs, ratio med `1.97x`, p90 `2.17x`; `0` timeouts across `3,600` rows in [`thingi50_sb_results.csv`](../../benchmarks/MedialAxisPruningSpike/results/thingi50_sb_results.csv)):

| Criterion (`#2782`) | Canary Result | Round 3 Thingi50 Result (1% Noise / `2x` Remesh) | Verdict |
|---|---|---|---|
| **Canary Gate** | `CANARY GATE: VALID` (clean/iso1x/iso2x: exact `B=[1, 1, 3]`, `Betti`, `0.0%` drift, `GT 2S-Haus <= 2.48% <= 6%`; `1%` noisy: `GT_Loss <= 3.02% <= 6%`, `Nodes/Faces < RawVoronoi`; `8/8` mutants) | `50/50` closed pairs, `0` dropped remeshes, `0` timeouts | **PASS (Run Valid)** |
| **1. Spurious Branch Reduction (`>= 50%` vs `LengthPrune` at matched loss)** | Equal `spur=0` & `GT_Loss` (`2.73%/3.02%/2.53%`) on noisy tube/torus/Y-tube (`BaseCollapse` hits `B=1`); `Len2x` keeps fewer `N/F` (`1257/4028`, `987/3538`, `1642/4940` vs `1325/4387`, `990/3579`, `1826/5674`) | `61.9%` vs fixed `Len2x`; **`48.1%`** at matched `CovFrac` (95% CI `[23.7%, 68.6%]`; `37W/2T/11L`); `57.2%` at matched `MaxGapDiag` (`37W/4T/9L`) | **MISSES BAR (`48.1% < 50%`)** |
| **2. `2x` Uniform Isotropic Remesh (`<= 25%` branch drift)** | `0.0%` drift on all 3 structural canaries | `CarriedFlowExcl` **`0.0%` med** / `66.7%` p90 (95% CI `[0.0%, 0.0%]` vs `57.0%` `LenMatched`); `RawVoronoi` `0.0%` / `50.0%`; `118916` `0.0%`, `1501547` `0.0%`, `985343` `4.5%`, `89518` `0.0%` | **PASS** |
| **3. Homology (`Betti`), `2^k` & `Similarity.All()`** | `2^k` (`4/4`), perm (`4/4`), `Similarity.All()` (`8/8` structural), `0.0%` break vs `RawVoronoi` | Operator `0.0%` vs `RawVoronoi` (`200/200`), `b2=0` (`200/200`), **`89518` resolved** (`(1,5,0)`); `RawVoronoi` vs `InputSolidBetti` breaks drop to `60%/98%/44%/42%` | **Prune PASS; `89518` resolved; `b0`/`b1` pockets remain** |
| **4. Runtime (`<= 3x` baseline & `<= 20 s`)** | Sub-second on structural canaries | Clean `Extract + CarriedFlowExcl`: med `2127.2 ms`, p90 `5838.3 ms`, max `15284.1 ms <= 20 s`; `1.01x` `Extract + LambdaMA1x`; **`7.97x` `MeshWallThickness(IS)`** (`269.6 ms`, p90 `20.01x`) | **MISSES `3x` BAR (`7.97x > 3x`)** |

- **Additional Round 3 observations:**
  - `SphereLuneVolume` cancellation fix (`CarriedFlowExcl` vs `CarriedFlowExclLegacyLune`): `0/200` Thingi10K pairs differ (`max|dNodes| = 0`, `max|dBranches| = 0`).
  - `RawVoronoi` vs `InputSolidBetti` breaks have `b2 = 0` on all `200/200` runs (`clean`: `b0=4, b1>sb1=27, b1<sb1=1 [128344]`; `noisy`: `b0=45, b1>sb1=48, b1<sb1=1 [128344]`; `iso1x`: `b0=12, b1>sb1=13, b1<sb1=2 [116875, 128344]`; `iso2x`: `b0=11, b1>sb1=12, b1<sb1=3 [116875, 128344, 145508]`). Model `128344` (`3,598` tris, signed volume `-3216.99`) yields `0` clean balls because `ShrinkingBallMedial.cs` checks signed `WindingNumber > 0.5` without `Math.Abs` on inward-oriented solids.

#### 7.6.4 Final Verdict, GX Counter-Review Reconciliation & Re-Openable Lead

- **Final verdict:** **stopped, cause understood: extraction dominates runtime (~98 %); branch reduction holds on noisy input (0.47 vs LP5x) but not on clean input; coverage collapse on 985343/1505021/1601406.** No pivot and no CI edit for Z3; PR [#2786](https://github.com/HarmenGrosseDeters/geometry3Sharp/pull/2786) closes Track 3 as a docs/bench-only research record.
- **Blind GX counter-review reconciliation ([comment #7742863428](https://github.com/HarmenGrosseDeters/geometry3Sharp/pull/2786#issuecomment-7742863428), `n = 49` excluding inward-oriented `128344`):**
  - *Runtime (~98% in extraction):* Shrinking-ball `extract_ms` is median `2253 ms` (`p90 6435 ms`, `max 15008 ms`) versus `CarriedFlowExcl` `rule_ms` median `27 ms` (`max 297 ms`, ~`2%` of pipeline). Total `(extract + CFE) / MeshWallThickness(IS)` median ratio is `8.3x` (`n = 49`; `p10 2.9x`, `p90 21x`, `max 72x`). Single-run A/A `CFE / CFE-LegacyLune` (`196/196` bit-identical outputs) `rule_ms` noise spans `0.46–2.20` (`p10–p90`, `max 3.16`), confirming sub-`30 ms` rule timings sit in clock noise.
  - *Noisy vs clean branch reduction (`gm (b_CFE+1)/(b_LP+1)`):* On noisy input (`cov med/mean 0.778 / 0.731`), `CFE` improves over `LP5x` (`0.770 / 0.743`) on `42/1/6` models (`gm = 0.47 [0.35, 0.59]`), over `LP0_5x` (`0.858 / 0.819`) on `39/1/9` (`0.42 [0.29, 0.58]`), and over the per-model oracle (`0.61 [0.43, 0.82]`). On clean input, `gm` is `1.16 [0.94, 1.49]` vs `LP2x` (`14/24/11`), `0.80 [0.64, 1.00]` vs median-matched `LP3x` (`24/14/11`), `0.95 [0.82, 1.14]` on nearest-coverage tolerance matching (`n = 34..39`, `24..26` ties), and `1.50 [1.17, 2.00]` vs the per-model oracle (`iso1x 1.45 [1.11, 2.01]`, `iso2x 1.42 [1.11, 1.93]`); the unguarded mean comparison vs `LP5x` (`34/9/6`, `0.48 [0.38, 0.61]`) was pulled down by collapses, and `31/49` clean models already have `RawVoronoi branches <= 1` (leaving ~`18` multi-branch models).
  - *Coverage collapses (`1c` regime) & fragmentation:* Three thick/complex models collapse coverage and shatter branch counts: `985343` (`12,056` tris, cov `1.000 -> 0.077`, `LP3x 0.973`, `iso2x 0.299`, branches `65/134/140` vs `Raw 1/1/1`, `iso2x` 2S-Haus `12.8%`), `1505021` (`3,962` tris, `0.972 -> 0.374`, `LP3x 0.960`, `iso2x 0.375`, branches `92/84/54` vs `Raw 17/27/8`, `iso2x` 2S-Haus `21.3%`), and `1601406` (`14,802` tris, `0.936 -> 0.370`, `LP3x 0.694`, `iso2x 0.329`, branches `253/184/147` vs `Raw 3/1/1`, `iso2x` 2S-Haus `8.3%`). Overall `CFE` increases branches above `RawVoronoi` on `11/12/11` of `49` models (`835` vs `261` total clean branches), and `iso2x` 2S-Haus median is `0.0365 [0.032, 0.043]` (`p90 0.083`, `max 0.213`, `26/49 > 3.5%`) vs `RawVoronoi` `0.0290 [0.024, 0.034]` (`17/49 > 3.5%`) and `LengthPrune3x` `0.0297` (`18/49 > 3.5%`), even where branch counts agree (`35/49` `CFE` vs `10/49` `LP3x` / `41/49` `Raw`; summed `182` vs `162`).
- **Re-openable lead:** **Carried-flow pruning on noisy input** (`gm = 0.47 [0.35, 0.59]` vs `LP5x` at matched noisy coverage, `0.0%` median `iso2x` branch drift, `89518` resolved) is recorded as a re-openable lead **conditional on a faster medial extractor** (fast enough that total pipeline runtime clears `<= 3x MeshWallThickness(IS)`) paired with a coverage-floor guard against the `985343/1505021/1601406` collapse mode.
- **Weakest point:** The empirical evaluation rests on `50` Thingi10K models (`n = 49` usable; `31/49` single-branch clean `RawVoronoi`; `1/50` inward-oriented mesh `128344` returning `0` clean shrinking balls due to signed `WindingNumber > 0.5`), while `RawVoronoi` vs `InputSolidBetti` still breaks on `60%/98%/44%/42%` (`b0`/`b1` splits on noisy/thin pockets).


## 8. Side Investigation: Z3 Search for Frame-Dependent Ties in Exact Decisions

As a companion Z3 search ([`tools/Z3Pilot/frame_tie_search.py`](../../tools/Z3Pilot/frame_tie_search.py), tested via `test_frame_tie_search.py`), 16 `QF_NRA`/`QF_LRA`/`QF_LIA` obligations across 4 families ran in `0.312 s` (`unittest 0.366 s`, `4 UNSAT`, `12 SAT` rational witnesses) to characterize rigid-frame rounding cliffs:

- **Family 1 (`MeshPostRepairCleanup.mostly_inside` `0.5` vs `0.5 + 1e-6`):** Proves unguarded `1/2` flips under `1e-12` jitter (`A_tot=1, A_in=1/2`), while the `1e-6` margin blocks all exact `1/2` ties up to `1e-9` jitter (`UNSAT`) and leaves `0.5 + 1e-6` flippable (`SAT` control).
- **Family 2 (`OpenBodies.Encloses` `0.5` vs `0.75` fallback):** Proves planar/hemisphere boundary winding `|w| = 1/2` flips across `1e-12` jitter (`5.00000000001e-1` vs `4.99999999999e-1`), whereas `0.75` separates `|w| = 1/2` strictly (`UNSAT`).
- **Family 3 (`OpenBodies` majority vote parity):** Even sample counts (`n = 2k`, including `4, 6, 8` when `TriangleCount < 9` skips the `9`-sample path) admit exact `50/50` ties (`2/4`), whereas any odd `n = 2k + 1` forbids `2 * votes == n` (`UNSAT`).
- **Family 4 (Carried-depth `Q/A == delta/2` tie):** Symmetric `4x4x1` stub ties identically (`Q = 1/2, A = 1, delta = 1`) and flips under `1e-12` jitter, while conservative `(1 + 1e-6) * (delta/2)` hysteresis blocks all frame jitter `<= 1e-10` (`UNSAT`).
