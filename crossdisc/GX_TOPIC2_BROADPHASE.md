## 1. Restatement of the Problem

We need a 3D triangle broad phase for a mesh-boolean pipeline that takes $n$ triangles (from one mesh for self-intersections, or two meshes for pairwise intersections) and outputs a superset of all touching or intersecting triangle pairs $(i, j)$ to be filtered by exact geometric predicates.

The specific failure regime occurs when **almost all triangles are long, thin strips** (aspect ratio $A = L / h \in [10^2, 10^4]$, where $L$ is longest-edge length and $h$ is altitude) **tilted off the world coordinate axes**, sharing either one dominant direction (an off-axis fan-capped cylinder), a few discrete dominant directions (two tilted cylinders; a rotated box with a cylinder at its rim), or locally similar directions with modest angular spread.

Three structural mechanisms make the current broad-phase toolbox break down here:

1. **World-AABB bloat scales with $A$, not $O(1)$.** A strip of length $L$ and width $h$ at angle $\theta$ to the nearest world axis has transverse AABB extent $\Theta(L \sin\theta + h)$. When $\theta \sim 45^\circ$ and $L/h \sim 10^3$, the AABB is $O(A)$ times too wide in two transverse directions and $O(A^2)$ times too large in volume. For $n$ strips arranged around a cylinder of circumference $P \sim n h$ and height $L$, every strip's world AABB overlaps $\Theta\!\big(n \min(1, L/P)\big)$ others, driving both leaf overlap and internal-node overlap to $\Theta(n^2)$.
2. **Existing mitigations target different regimes.** Outlier partitioning assumes long triangles are rare relative to the median triangle; here the median triangle *is* long. Hub-star decomposition handles high-valence vertex fans (like cylinder end-caps), not parallel side-wall strips. Axis-aligned spatial splitting (such as Early Split Clipping) requires $\Theta(A)$ sub-boxes per strip to reduce transverse width from $L \sin\theta$ to $h$, blowing up memory and reference counts at $A = 10^3$–$10^4$.
3. **The constant-factor trap.** Adding tighter per-node pruning in world space only helps if the reduction in visited node pairs beats the extra arithmetic and cache footprint per node test. In your measurements, tighter per-axis pruning cut node work by 11–27% but slowed wall time by 8–43%. A viable method must therefore either keep the inner node-pair test as cheap as a 6-double AABB test (6 comparisons) or reduce candidate work by orders of magnitude (e.g., $100\times$–$1000\times$, not 20%).

All proposals must preserve the library's five hard invariants: **zero false negatives** (certified IEEE-754 binary64 enclosures without FMA; exact predicates downstream), **bit-identical determinism** (serial equals parallel, thread-count and input-order independent where promised), **exact $2^k$ scale invariance**, a **global deterministic work budget** that reports non-clean rather than failing silently, and **provable soundness** with detectable fallback whenever a heuristic fails to tighten.

---

## 2. Analogies from Other Fields

### Cross-Disciplinary Table

| Field | Concept | Source | Mapping to Our Problem | Transferability & Reason |
| :--- | :--- | :--- | :--- | :--- |
| **Physics (Liquid Crystals)** | Nematic order tensor $Q = \frac{1}{W}\sum w_i(\frac{3}{2}\mathbf{u}_i\mathbf{u}_i^T - \frac{1}{2}I)$, scalar order parameter $S$, director $\mathbf{n}$ | de Gennes & Prost (1993), *The Physics of Liquid Crystals* (2nd ed.), Oxford Univ. Press | Computes dominant strip axis $\mathbf{n}$ and alignment quality $S \in [0, 1]$ from headless longest-edge directions $\pm\mathbf{u}_i \in \mathbb{RP}^2$, completely independent of macro-shape. | **Transferable.** Directly solves vertex-PCA's blind spots (short fat cylinders, strip-triangulated cubes) and yields an exact variance measure of transverse AABB bloat. |
| **Physics / Chemistry (Molecular Dynamics)** | Director-aligned orthorhombic cell lists and Onsager longitudinal/transverse coordinate rescaling | Bolhuis & Frenkel (1997), *J. Chem. Phys.* 106(2):666–687; Allen (2019), *Mol. Phys.* 117:2391–2417 | Rotate coordinates so the nematic director aligns with one axis; transverse extents shrink from $O(L)$ to $O(h + L\sin\theta_{\max})$. | **Partly transferable.** The frame rotation transfers directly; uniform cell grids do not handle disparate triangle sizes, multiple directors, or $\theta_{\max} \gg h/L$ (replacing the grid with an AABB BVH inside the frame fixes size disparity). |
| **Physics / Chemistry (Nonequilibrium MD)** | Oblique (sheared / triclinic) lattice cell coordinates $L^{-1}x$ | Dobson, Fox & Saracino (2014), arXiv:1412.3784 | Maps two non-parallel dominant directions $(\mathbf{d}_A, \mathbf{d}_B)$ plus $\mathbf{d}_A \times \mathbf{d}_B$ into one oblique dual basis where *both* clusters' strips are simultaneously thin in two coordinates. | **Transferable.** Directly provides an exact, ultra-cheap 3-axis cross-cluster filter between two differently oriented clusters (e.g., two tilted cylinders). |
| **Chemistry / Statistical Physics (MD)** | Anisotropic bounding neighborhoods + Verlet near-neighbor lists (NNLs) | Donev, Torquato & Stillinger (2005), *J. Comput. Phys.* 202(2):737–764 & 765–793 | Explicitly diagnoses cubic cell-list failure for elongated hard rods and encloses each rod in a tight oriented neighborhood, rebuilding NNLs lazily over time. | **Partly transferable.** Tight anisotropic envelopes transfer; Verlet amortization depends on temporal coherence across many time steps, which a one-shot boolean does not have. |
| **Chemistry (Colloidal Rods / MD)** | Multi-sphere covering of strongly anisotropic rods for cubic cell lists | Dussi, Chiappini & Dijkstra (2018), *Mol. Phys.* (doi:10.1080/00268976.2018.1471231) | Covers each long rod with overlapping spheres of diameter $\approx w$ so standard cubic cell lists apply. | **Not transferable.** Requires $\Theta(L/w) = \Theta(A)$ primitives per triangle; at $A = 10^3$–$10^4$ and $n = 128\text{k}$, primitive count explodes to $10^8$–$10^9$ (the same scaling barrier as fine ESC). |
| **Chemistry / Materials (MD & Virial Computation)** | Root bounding spherocylinder (capsule) + per-body OBB BVH; quantized Morton LBVH | Vega & Lago (1994), *Comput. Chem.* 18:55; Tortora & Doye (2017), *J. Chem. Phys.* 147(22):224504; Howard et al. (2016), *Comput. Phys. Commun.* 203:45–52; Howard et al. (2019), *Comput. Mater. Sci.* 164:139–146 | Capsules bound arbitrary-angle long rods tightly in 7 doubles; Howard et al. use conservatively rounded Morton LBVHs for scale disparity and deterministic neighbor lists. | **Transferable** (capsules & conservative BVH rounding). World-space LBVHs alone solve polydispersity rather than uniform slant, but capsule bounds transfer directly to arbitrary-angle strips. |
| **Plasma Physics (Fusion Turbulence)** | Field-aligned coordinates and the Flux-Coordinate Independent (FCI) local-alignment approach | Beer, Cowley & Hammett (1995), *Phys. Plasmas* 2(7):2687; Hariri & Ottaviani (2013), *Comput. Phys. Commun.* 184(11):2419–2429 | Tokamak eddies have aspect $10^2$–$10^4$ along magnetic field lines; global field-aligned coordinates break at X-points (multi-direction junctions), so FCI uses local unaligned patches coupled across interfaces. | **Partly transferable.** The PDE grid interpolation does not transfer, but the architectural lesson transfers directly: avoid forcing one global frame across multi-direction junctions; use locally aligned frames coupled by an explicit cross-frame interface. |
| **Astrophysics (Planetary Rings / Disks)** | Local shearing-box coordinates | Wisdom & Tremaine (1988), *Astron. J.* 95:925–940 | Uses a sheared local coordinate frame matched to a uniform background velocity gradient with sliding periodic boundaries. | **Not transferable.** Relies on a single smooth, globally periodic shear field; CAD meshes exhibit discrete, abruptly intersecting orientations rather than continuous shear. |
| **Computational Biology (Cytoskeletal Networks)** | Segmented filament discretization + domain-decomposed spherocylinder steric search (Cytosim, aLENS) | Nedelec & Foethke (2007), *New J. Phys.* 9(11):427; Yan, Zhang & Shelley (2019), *J. Chem. Phys.* 150(6):064109; Yan et al. (2022), *eLife* 11:e74160 | Models actin/microtubules as rigid or segmented spherocylinders (capsules) with parallel spatial binning and exact segment-segment distance checks. | **Partly transferable.** Spherocylinder primitives and segment-distance bounds transfer; however, biological codes keep rigid-segment aspect ratios moderate ($L/D \sim 10$) or subdivide flexible filaments into short segments, which does not scale to fixed $A = 10^4$ triangles. |
| **Materials Science (Granular Mechanics / DEM)** | Linear-time spatial binning (NBS, CGrid) and DEM spherocylinder contact detection | Munjiza & Andrews (1998), *Int. J. Numer. Meth. Eng.* 43(1):131–149; Williams, Perkins & Cook (2004), *Eng. Comput.* 21(2–4):235–248; Pournin et al. (2005), *Granular Matter* 7(2–3):119–126 | Maps objects to grid cells via single-pass binning masks; represents elongated grains as spherocylinders. | **Partly transferable.** Spherocylinder geometry transfers; world-axis NBS/CGrid grids suffer the same diagonal bloat as world AABBs unless placed inside a director-aligned frame, and grid cell sizing still struggles with extreme polydispersity. |
| **Mathematics / Computational Geometry** | OBBTree (15-axis SAT), Swept-Sphere Volumes (LSS/RSS), and fixed-direction $k$-DOPs | Gottschalk, Lin & Manocha (1996), *ACM SIGGRAPH*, pp. 171–180; Larsen, Gottschalk, Lin & Manocha (2000), *IEEE ICRA*; Klosowski et al. (1998), *IEEE TVCG* | Tighter bounding volumes at every BVH node to reduce false overlaps on slanted geometry. | **Partly transferable** (OBBTree, $k$-DOP) / **Transferable** (LSS capsules). Per-node OBBTree pays a $3\times 3$ relative transform + 15-axis SAT at every node pair (high constant factor); fixed-direction $k$-DOPs still bloat for arbitrary slants unless $k$ is large; 7-double LSS capsules stay compact and rotation-invariant. |
| **Mathematics / Computational Geometry** | Early Split Clipping (ESC) and Spatial Splits BVH (SBVH) | Ernst & Greiner (2007), *IEEE Symp. Interactive Ray Tracing*; Stich, Friedrich & Dietrich (2009), *HPG*, pp. 7–14 | Clips long diagonal triangles against splitting planes into multiple tighter sub-boxes during BVH construction. | **Partly transferable.** Fails as a standalone cure at $A = 10^4$ (requires $\Theta(A)$ references per triangle), but works well as a *secondary* refinement inside a coarsely aligned frame where residual $\sin\theta$ is small. |
| **Mathematics / Computational Geometry** | Sweep-and-Prune (SAP) and 2D output-sensitive plane sweep | Cohen et al. (1995), *ACM I3D*, pp. 189–196; Tracy, Buss & Woods (2009), *IEEE VR*; Bentley & Ottmann (1979), *IEEE Trans. Comput.* C-28(9):643–647 | Projects boxes onto sorted axes to enumerate overlapping intervals in $O(n \log n + k_{\text{1D}})$. | **Partly transferable.** Fails in world axes on slanted strips, and even in a director frame a single 1D sweep degrades to $O(n^2)$ on stacked planar layers; however, 1D sweep along $\mathbf{d}_A \times \mathbf{d}_B$ is effective for crossing cylinders. |
| **Mathematics / CS (Randomized Algorithms)** | Locality-Sensitive Hashing (LSH) for segments / vectors | Indyk & Motwani (1998), *ACM STOC*, pp. 604–613 | Hashes nearby geometric objects to the same bucket with high probability in sublinear time. | **Not transferable.** Probabilistic recall permits false negatives, violating exactness and provability; forcing zero false negatives degenerates LSH into a deterministic grid/tree. |
| **Operations Research & Spatial Databases** | Sort-Tile-Recursive (STR) R-tree packing; 2D irregular nesting via No-Fit Polygons (NFP) | Leutenegger, Lopez & Edgington (1997), *IEEE ICDE*, pp. 497–506; Bennell & Oliveira (2008), *Eur. J. Oper. Res.* 184(2):397–415 | STR bulk-loads static spatial trees with low sibling overlap; NFP computes exact Minkowski-sum contact regions for polygonal packing. | **Partly transferable** (STR) / **Not transferable** (NFP). STR improves static tree packing *after* rotating into a tight frame, but cannot cure slanted world AABBs; NFP is 2D and quadratic in distinct shape/orientation pairs. |
| **Computer Graphics (Hair / Fur Ray Tracing)** | Hybrid aligned / unaligned (oriented) BVH exploiting local orientation similarity | Woop, Benthin, Wald, Johnson & Tabellion (2014), *HPG* | Uses cheap world AABBs at upper/isotropic nodes and switches to local oriented frames only where neighboring strands share a coherent direction. | **Transferable.** Directly matches our workload and constant-factor constraint: avoids per-node OBB overhead everywhere orientations are mixed or already aligned, and amortizes one frame change across an entire subtree. |
| **Computer Graphics / Robotics (Cloth & Hair Simulation)** | Short-segment discretization; continuum/FLIP bulk contact; normal-cone self-collision culling | Bridson, Fedkiw & Anderson (2002), *ACM TOG* 21:594–603; Selle, Lentine & Fedkiw (2008), *ACM TOG* 27(3):64; McAdams et al. (2009), *ACM TOG* 28(3):62; Daviet, Bertails-Descoubes & Boissieux (2011), *ACM TOG* (Article 139); Li, Kaufman & Jiang (2021), *ACM TOG* 40(4):170; Volino & Magnenat-Thalmann (1994), *Comput. Graph. Forum* 13:155–166 | Avoids quadratic hair/cloth contact via short segments, continuum volume projection, or normal-cone curvature bounds. | **Not transferable** (short-segment remeshing, continuum/guide approximations) / **Partly transferable** (normal-cone culling). Continuum solvers are approximate; remeshing explodes count at $A=10^4$; normal-cone culling helps only self-intersections of clean manifold patches (not two-mesh boolean pairs) and requires an exact projected-contour test. |

---

### Direct Answers to the Three Sub-Questions

1. **What do molecular dynamics codes do when all particles are long rods with nematic order parameter $S \approx 1$?**
   Standard cubic cell lists break down once $L \gg D$ because cell edge length must exceed $L+D$, placing $O((L/D)^2)$–$O((L/D)^3)$ rods per cell (Donev, Torquato & Stillinger 2005). MD/MC codes handle nematic rods with four tactics:
   - *Box/director alignment with orthorhombic cells* (and Onsager longitudinal rescaling $z' = z/L$, $(x',y') = (x/D, y/D)$ for $L/D \to \infty$; Bolhuis & Frenkel 1997; Allen 2019): cell size is $c_\parallel \ge L + D$ along the director and $c_\perp \ge D + L\sin\theta_{\max}$ transversely. This fails if angular spread $\theta_{\max} \gg D/L$ or if multiple non-parallel directors coexist.
   - *Multi-sphere rod covering* (Dussi, Chiappini & Dijkstra 2018): decomposes each rod into $O(L/D)$ overlapping spheres inside a fine cubic grid; practical for $L/D \lesssim 30$, unusable at $A = 10^2$–$10^4$.
   - *Tight anisotropic bounding neighborhoods + Verlet NNLs* (Donev, Torquato & Stillinger 2005) or *bounding spherocylinders + per-rod OBB BVHs* (Tortora & Doye 2017): avoids cubic bloat, but Verlet lists rely on temporal coherence over many time steps.
   - *Oblique/deforming cell lists* in nonequilibrium MD (Dobson, Fox & Saracino 2014) and *Morton LBVHs* for size disparity (Howard et al. 2016, 2019).
   *Honest conclusion:* MD has no drop-in solution for static, multi-director, $A = 10^4$ scenes. What transfers cleanly are the **nematic $Q$-tensor** for headless axis extraction, **director-aligned / oblique coordinate frames**, and **capsule (spherocylinder) enclosures**.

2. **Is there a data-driven per-cluster frame choice under which AABBs of slanted strips become tight, with a cost model that predicts when it pays off?**
   **Yes — using the edge-orientation (nematic) tensor, not vertex-position PCA.**
   For a set of strips with longest-edge vectors $\mathbf{e}_i = L_i \mathbf{u}_i$ and altitudes $h_i$, projecting into an orthonormal frame with primary axis $\mathbf{n}$ gives transverse extent $W_{\text{eff},i}(\mathbf{n}) \le h_i + L_i \sin\theta_i$, where $\sin^2\theta_i = 1 - (\mathbf{u}_i \cdot \mathbf{n})^2$. Minimizing the total squared transverse bloat $\sum_i L_i^2 \sin^2\theta_i$ over $\mathbf{n} \in S^2$ is *exact* maximization of $\mathbf{n}^T M \mathbf{n}$ for the length-squared orientation tensor $M = \sum_i \mathbf{e}_i \mathbf{e}_i^T$. Unlike vertex-position PCA (which fails on a short fat cylinder or a strip-triangulated rotated cube), $M$ finds the exact strip axis regardless of macro-shape.
   Tightness holds inside cluster $C_c$ when $\theta_{\max} \lesssim h / L = 1/A$ (or, for reducing pairwise overlap on a surface of perimeter $P$, when $L \sin\theta_{\max} \ll P$).
   A dimensionless, $2^k$-scale-invariant **cost model** directly predicts payoff before building a cluster tree:
   - Measure the **surface-area contraction ratio** $G_c = \frac{\sum_{i \in C_c} \text{SA}(\text{AABB}_{\text{world}}(T_i))}{\sum_{i \in C_c} \text{SA}(\text{AABB}_{R_c}(T_i))}$ and the **world bloat density** $\rho_{\text{world}}(C_c) = \frac{\sum_{i \in C_c} \text{SA}(\text{AABB}_{\text{world}}(T_i))}{\text{SA}(\text{AABB}_{\text{world}}(C_c))}$.
   - On an off-axis 128k-triangle cylinder, $\rho_{\text{world}} \sim 10^4$ and $G_c \sim 10^3$; on an axis-aligned cylinder or isotropic mesh, $G_c \approx 1$.
   - The extra build cost of peeling $C_c$ into its own framed AABB tree is strictly $O(m_c)$ vertex projections (total BVH leaf count across all clusters stays $n$, with zero triangle duplication) plus cross-cluster root/subtree checks against the other $K - 1$ clusters. Accepting a cluster only when $m_c \ge m_{\min}$ (e.g., $\max(64, 0.02 n)$), $\rho_{\text{world}}(C_c)$ is large, and $G_c \ge \tau_{\text{gain}}$ (e.g., $3.0$) guarantees near-zero overhead on non-pathological inputs and orders-of-magnitude work reduction when it triggers.

3. **How do strand-contact methods in hair and cloth simulation avoid quadratic work?**
   They rely on four distinct mechanisms, only one of which transfers fully to exact CAD booleans:
   - *Discretizing strands into short segments* ($L/d \sim 2$–$10$; Bridson et al. 2002; Selle et al. 2008; Li et al. 2021 C-IPC), making world AABBs and spatial hashes naturally tight — unusable for fixed $A = 10^4$ input triangles.
   - *Replacing bulk pairwise strand contact with Eulerian/FLIP grids or guide wisps* (McAdams et al. 2009; Daviet et al. 2011) — unusable because it is approximate and misses exact contacts.
   - *Normal-cone + boundary-contour self-collision culling* (Volino & Magnenat-Thalmann 1994) — helpful only for single-mesh self-intersections on smooth manifold patches, not for two-mesh booleans.
   - *Hybrid aligned/unaligned BVHs exploiting local orientation similarity* (Woop et al. 2014) — **directly transferable**: keep world AABBs where directions are mixed, and switch to a shared oriented frame once a cluster or subtree has coherent strand direction.

---

## 3. Top Proposals in Detail

### Proposal 1 (Primary Recommendation): Nematic-Cluster Framed AABB Forest with Oblique-Axis Cross-Cluster Traversal

This directly targets all three measured failure cases while preserving the 6-comparison inner loop of an AABB BVH inside every cluster.

#### Mechanism

1. **Deterministic, scale-invariant orientation extraction.**
   For every triangle $T_i$, let $\mathbf{e}_i$ be its longest edge (tie-broken canonically by vertex/edge index) and $s = \lfloor \log_2(\max_j \|\mathbf{e}_j\|_\infty) \rfloor$. Rescale $\tilde{\mathbf{e}}_i = 2^{-s} \mathbf{e}_i \in [-2, 2]^3$.
   Identify slanted-thin candidate triangles (using the existing scale-invariant slant/altitude test). Accumulate the symmetric $3\times 3$ orientation tensor $M = \sum_i \tilde{\mathbf{e}}_i \tilde{\mathbf{e}}_i^T$ using **fixed-point 128-bit integer accumulation** (quantizing each product $\tilde{e}_{i,a}\tilde{e}_{i,b} \in [-4, 4]$ by $2^{40}$ to `Int64` and summing in 128-bit integers). Because integer addition is associative and commutative, $M$ is bit-identical across serial runs, parallel runs of any thread count, input permutations, and $2^k$ scalings.
2. **Greedy nematic peeling on $\mathbb{RP}^2$ (up to $K_{\max}$, e.g. $K_{\max} = 8$).**
   - Compute the principal eigenvector $\mathbf{d}_c$ of $M$ via a fixed-iteration symmetric $3\times 3$ Jacobi eigensolver with canonical sign (largest-magnitude component positive; tie-break $x > y > z$).
   - Complete $\mathbf{d}_c$ to a deterministic near-orthonormal frame $R_c = [\mathbf{u}_0, \mathbf{u}_1, \mathbf{d}_c]^T$ (Gram-Schmidt from the world axis least aligned with $\mathbf{d}_c$; or use the remaining two eigenvectors of $M$ when well separated, which also automatically aligns $\mathbf{u}_0$ or $\mathbf{u}_1$ with planar strip sets).
   - Select unclustered slanted-thin triangles aligned within angle $\theta_{\text{tol}}$ of $\mathbf{d}_c$ (e.g., $\|\hat{\mathbf{e}}_i \times \mathbf{d}_c\| \le \sin\theta_{\text{tol}}$, or directly per-triangle gain $\text{SA}(\text{AABB}_{R_c}(T_i)) \le \frac{1}{\tau_{\text{tri}}} \text{SA}(\text{AABB}_{\text{world}}(T_i))$).
   - Evaluate the **cost-model gate** ($m_c \ge m_{\min}$ and surface-area contraction $G_c \ge \tau_{\text{gain}}$). If accepted, commit cluster $C_c$ with frame $R_c$, remove $C_c$ from the unclustered pool, and repeat; otherwise stop peeling.
   - All remaining triangles (compact triangles, axis-aligned strips, or isotropic debris) stay in the world-frame fallback cluster $C_0$ (which continues to use the existing single-tree + outlier-partition + hub-star pipeline).
   - *Planar / cap bonus:* If the unclustered pool has $\lambda_3 \ll \lambda_1 \approx \lambda_2$ (oblate spectrum, e.g., fan caps or planar polygons perpendicular to an axis $\mathbf{n}_3$), orienting $C_c$ with $\mathbf{n}_3$ collapses all cap triangles into a zero-thickness slab along $\mathbf{n}_3$, separating opposing caps and isolating rim contacts immediately.
3. **Certified framed AABB tree per cluster.**
   For each cluster $C_c$ ($c \ge 1$), transform each vertex $v$ by the exact binary64 matrix $R_c$ without FMA:
   $$\tilde{y}_a = \text{fl}(r_{a,0} v_x + r_{a,1} v_y + r_{a,2} v_z), \qquad \varepsilon_a = 4u\big(|r_{a,0}||v_x| + |r_{a,1}||v_y| + |r_{a,2}||v_z|\big) + \eta_{\text{sub}},$$
   where $u = 2^{-53}$, $4u > \gamma_3 = 3u/(1-3u)$ (Higham 2002), and $\eta_{\text{sub}} = 2^{-1070}$ guards subnormals. Enclose $T_i$ by $[\min_v (\tilde{y}_a - \varepsilon_a), \max_v (\tilde{y}_a + \varepsilon_a)]$ (falling back to $C_0$ if any value is non-finite). Build the existing flat Morton AABB tree over these $m_c$ boxes.
   - **Self-pairs $(C_c, C_c)$** run the untouched 6-comparison AABB tree traversal.
4. **Oblique-basis cross-cluster traversal for $(C_A, C_B)$ ($A \neq B$).**
   Naive 6-face-axis testing between frame $R_A$ and frame $R_B$ fails catastrophically (stays $\Theta(m_A m_B)$) on **two tilted cylinders** because every strip of $B$ projects to length $\Theta(L)$ on both transverse axes of $R_A$ unless one axis is orthogonal to $\mathbf{d}_B$.
   Instead, inspired by oblique lattice coordinates (Dobson, Fox & Saracino 2014), precompute **once** for the cluster pair $(A, B)$:
   - **Axis 1 (common perpendicular):** $\mathbf{n}_{AB} = \text{unit}(\mathbf{d}_A \times \mathbf{d}_B)$ (whenever $\|\mathbf{d}_A \times \mathbf{d}_B\| > 0$). Because $\mathbf{n}_{AB} \perp \mathbf{d}_A$ and $\mathbf{n}_{AB} \perp \mathbf{d}_B$, strips in *both* $A$ and $B$ have width $O(h)$ along $\mathbf{n}_{AB}$. In $R_A$'s coordinates, $\mathbf{n}_{AB}$ depends essentially only on $(u_0, u_1)$ (two non-zero entries plus $O(u)$ non-orthogonality residual), and similarly only on $(w_0, w_1)$ in $R_B$.
   - **Axis 2:** $\mathbf{e}_A = \text{unit}(\mathbf{d}_A \times \mathbf{n}_{AB})$ (thin in $A$, locates $A$'s strip along $B$'s longitudinal axis $\mathbf{d}_B$).
   - **Axis 3:** $\mathbf{e}_B = \text{unit}(\mathbf{d}_B \times \mathbf{n}_{AB})$ (thin in $B$, locates $B$'s strip along $A$'s longitudinal axis $\mathbf{d}_A$).
   - Plus certified interval linear-map matrices $[C_{A \to B}] \supseteq R_B R_A^{-1}$ and $[C_{B \to A}] \supseteq R_A R_B^{-1}$ (computed once per cluster pair in double-double / exact residual arithmetic so non-orthogonality of $R_A, R_B$ is rigorously enclosed).
   - During dual-BVH traversal of $(T_A, T_B)$, test **$\mathbf{n}_{AB}$ first** (~6–8 flops, or ~4 flops for the newly descended child while caching the parent's interval on the stack), then $\mathbf{e}_A$, $\mathbf{e}_B$, and the longitudinal bounds along $\mathbf{d}_A, \mathbf{d}_B$.

#### Why It Fits the Five Constraints

- **Exact decisions:** Because $x \mapsto R_c x$ is an exact linear (hence affine) map on $\mathbb{R}^3$ — *even without exact orthogonality of $R_c$* — $p \in T_i \cap T_j \implies R_c p \in R_c(T_i) \cap R_c(T_j) \subseteq B_i^{(c)} \cap B_j^{(c)}$. Cross-cluster tests project via certified interval dual-basis rows enclosing $R_A^{-1}$ and $R_B^{-1}$, so any rejected node pair is mathematically proved disjoint in $\mathbb{R}^3$. Zero false negatives.
- **Determinism:** Fixed-point 128-bit integer accumulation of $M$, canonical Jacobi eigenvector tie-breaking, deterministic Morton tree build, and canonical sorted deduplication of candidate pairs ensure bit-identical serial and parallel execution independent of thread count (and of input triangle order if tie-breaks use canonical geometric keys or vertex-coordinate lexicographic order).
- **Scale invariance ($2^k$):** $\tilde{\mathbf{e}}_i = 2^{-s}\mathbf{e}_i$ is bit-identical under $v \mapsto 2^k v$, so $M$, $R_c$, and all precomputed cross-cluster interval matrices $[C_{AB}]$ are bit-identical. In normal binary64 range ($|v| \gtrsim 2^{-965}$), $\tilde{y}_a \pm \varepsilon_a$ shifts exponents by $+k$ with bit-identical mantissas (since $\eta_{\text{sub}} = 2^{-1070}$ absorbs below ULP for normal values), preserving bit-identical tree topology and candidate traversal.
- **Bounded effort:** Partition $(C_c, C_c)$ and $(C_A, C_B)$ traversals into a fixed canonical list of subtree-pair tasks, each with a deterministic work counter `workAt[t]` and a deterministic per-task cap; check $\sum_t \text{workAt}[t] > B_{\text{global}}$ in canonical task order and report `NotClean` deterministically if exceeded.
- **Provability:** Zero-false-negative soundness is unconditional; the cost-model ratio $G_c$ and residual transverse bloat $\rho(C_c, R_c)$ explicitly detect when peeling does not tighten the cluster (falling back cleanly to $C_0$ or reporting excessive residual bloat).

#### Complexity & Constant Factor

- **Build:** $O(n \log n)$ total (same leaf count $n$ as one tree; $K \le K_{\max} = O(1)$ passes over unclustered triangles for peeling).
- **Intra-cluster query:** $O(m_c \log m_c + k_{cc})$ whenever angular spread $\theta_{\max} \lesssim h/L$. Inner node test is **6 comparisons** (identical to existing AABB traversal).
- **Cross-cluster query (e.g., two tilted cylinders of $m$ strips each):** Along $\mathbf{n}_{AB} = \mathbf{d}_A \times \mathbf{d}_B$, strips at height $z$ only overlap strips within $|z_a - z_b| \le O(h)$. Integrating the cylindrical strip density $\rho(z) = \frac{m}{2\pi\sqrt{R^2 - z^2}}$ over $z \in [-R+h, R-h]$ gives $O(m \log m)$ candidate pairs plus $O(\sqrt{m})^2 = O(m)$ at the two tangent poles — **$O(m \log m + k_{AB})$ total** instead of $\Theta(m^2)$! Per-node cross test is ~8–18 flops (dominated by the 2-component $\mathbf{n}_{AB}$ early reject).

#### Risks

1. **Smoothly varying orientations (cones, curved lofts, twisted strips):** If strips fan smoothly across $360^\circ$ (e.g., a $30^\circ$ cone with $A = 10^3$), no small $K \le 8$ of global frames achieves $L \sin\theta_{\max} \lesssim h$. Proposal 1 will either fail its tightening gate and fall back to $C_0$, or leave residual bloat $L \sin\theta_{\max} / h$.
2. **Many distinct directions ($K > K_{\max}$):** An assembly with 20 differently oriented cylinders leaves the remaining $20 - K_{\max}$ cylinders in $C_0$. (Mitigated if peeling runs per connected component / per input mesh, or via Proposal 2.)
3. **Nearly parallel cluster pairs ($\sin\psi$ very small):** When two clusters have small inter-director angle $\psi$, the inverse of $[\mathbf{d}_A, \mathbf{d}_B, \mathbf{d}_A \times \mathbf{d}_B]$ has condition number $O(1/\sin\psi)$; the oblique axes $(\mathbf{e}_A, \mathbf{e}_B)$ remain well-conditioned because we normalize $\mathbf{n}_{AB}$ and use $\mathbf{d}_A \times \mathbf{n}_{AB}$, while for $\psi < \psi_{\min}$ the 6 face axes already suffice.

#### What a First Prototype Must Show

- On all three measured failure cases (128k off-axis fan-capped cylinder, two tilted cylinders, rotated box + rim cylinder):
  - **Box-pair tests** drop by $\ge 100\times$ (from ~230M down to $< 2\text{M}$).
  - **Broad-phase wall time** drops from 9–19 s to $< 0.3\text{ s}$ (including orientation extraction and tree build), with net end-to-end speedup despite the framing pass.
  - **Zero regression** ($< 2\%$ overhead) on ordinary non-slanted meshes and axis-aligned cylinders (confirming the cost-model gate stays silent when not needed).
  - **Bit-identical** exact intersection outputs across 10 random rigid rotations, uniform $2^k$ scales ($k \in \{-20, \dots, 20\}$), and 1 vs. $N$ threads.

---

### Proposal 2: Hybrid Local-Orientation BVH (Shared-Frame Treelets)

Adapted from Woop, Benthin, Wald, Johnson & Tabellion (2014, *HPG*) from ray tracing to dual-tree BVH traversal, this extends Proposal 1 from *globally* discrete directions to **locally coherent, globally varying** orientations (cones, swept/lofted shells, multi-part assemblies with $> K_{\max}$ orientations).

#### Mechanism

1. **Coarse upper world-AABB tree (with directional split fallback).**
   Construct a standard world-space BVH top-down (or from centroid Morton order — note that even on a rotated cylinder or cone, centroids of adjacent strips sit consecutively around the cross-section circle, so centroid Morton order already clusters spatially and directionally coherent patches!).
   At any internal node $u$ with count $m_u \in [m_{\text{min}}, m_{\text{max}}]$ (e.g., $64 \le m_u \le 4096$):
   - Evaluate its local fixed-point nematic tensor $M_u$ and scalar alignment ratio $\lambda_1 / \text{tr}(M_u)$.
   - **Case A (Locally nematic, $\lambda_1 / \text{tr}(M_u) \ge \tau_S$):** Compute local frame $R_u$ and surface-area contraction $G_u = \sum \text{SA}(\text{AABB}_{\text{world}}) / \sum \text{SA}(\text{AABB}_{R_u})$. If $G_u \ge \tau_{\text{gain}}$, **freeze frame $R_u$ for the entire subtree** rooted at $u$, transform its $m_u$ triangles once into certified $R_u$-AABBs, and build a standard flat AABB treelet beneath $u$.
   - **Case B (Mixed directions but high bloat, e.g., two crossing cylinders sharing a spatial region):** If $u$'s world-AABB overlap proxy is high and $\lambda_1 / \text{tr}(M_u)$ is bimodal ($\lambda_1, \lambda_2$ both significant), perform a **directional bipartition** (assigning each triangle to the eigenvector $\mathbf{d}_1$ or $\mathbf{d}_2$ with larger $|\hat{\mathbf{e}}_i \cdot \mathbf{d}|$) instead of a spatial split, cleanly separating crossing cylinders into two locally nematic children!
   - **Case C (Compact or axis-aligned):** Continue standard world-AABB construction with zero frame overhead.
2. **Traversal of mixed world nodes and framed treelets.**
   - **World vs. World:** Plain 6-comparison AABB test.
   - **Same treelet (self-pairs inside $u$):** Plain 6-comparison AABB test in frame $R_u$ (zero rotations!).
   - **Treelet $u$ vs. Treelet $v$ (distinct frames $R_u, R_v$):** Only when their world AABBs (stored at the treelet roots!) overlap do we precompute the certified oblique/relative transform $([C_{uv}], \mathbf{n}_{uv}, \mathbf{e}_u, \mathbf{e}_v)$ once and run the dual traversal of $(u, v)$ exactly as in Proposal 1.
   - **Treelet $u$ vs. World node $w$:** Treat $w$ as frame $I$ (using $R_u$ directly!).

#### Why It Fits the Five Constraints

- **Exact decisions:** Every treelet root stores both a certified world AABB (enclosing the world vertices of its subtree) and its internal certified $R_u$-AABBs. Any rejection uses either exact world-AABB disjointness or the certified interval frame transform of Proposal 1. Zero false negatives.
- **Determinism:** Deterministic top-down construction (or fixed-block Morton tree + deterministic bottom-up/top-down treelet conversion) with 128-bit integer-accumulated local tensors $M_u$; serial equals parallel bit-for-bit.
- **Scale invariance ($2^k$):** Same $2^{-s_u}$ power-of-two shift per node (or global $2^{-s}$ shift across the mesh) guarantees bit-identical $M_u$, $R_u$, switching decisions, and $2^k$-scaled treelet boxes.
- **Bounded effort:** Identical deterministic task-partitioned work accounting as Proposal 1, including a bounded count of cross-treelet precomputations counted directly into the work budget.
- **Provability:** Soundness is provable; if a subtree never triggers Case A, it transparently degrades to the certified world AABB tree (detected via bloat telemetry).

#### Complexity & Constant Factor

- **Build:** $O(n \log n)$ (each triangle enters at most one framed treelet, so per-triangle projection happens at most once).
- **Query:** $O(n \log n + k)$ on piecewise-coherent or smoothly curved surfaces of $n$ strips whenever the surface can be covered by treelets of angular spread $\Delta\theta \lesssim h / L$ (or with bounded treelet-pair overlap $O(n)$).
- **Constant factor:** Zero rotation overhead on intra-treelet and world-world pairs; frame-pair precomputation is amortized over the entire subtree-subtree overlap.

#### Risks

1. **Treelet granularity sensitivity:** On a steep cone or tightly curved tube where strip direction rotates rapidly with azimuth, making treelets small enough that $L \sin\Delta\theta \lesssim h$ can produce many small treelets ($K \sim \Theta(A)$), increasing cross-treelet precomputations and world-AABB overlap at upper levels.
2. **Upper-tree world-AABB overlap on long strips:** On a 128k off-axis cylinder, if a single cylinder is split into 64 treelets whose roots use world AABBs, all 64 roots' world AABBs will still overlap each other ($64^2 / 2 = 2048$ root pairs)! Keeping the switching threshold high enough (so an entire coherent cylinder becomes **one** treelet — recovering Proposal 1!) is essential.
3. **Implementation complexity:** Higher than Proposal 1 (mixed node types in one tree, directional-split branch in builder, treelet-to-world and treelet-to-treelet traversal kernels).

#### What a First Prototype Must Show

- Matches Proposal 1 within ~10–15% on the three discrete-direction cases (by forming 1 treelet per cylinder), **and** achieves $> 20\times$ reduction in box-pair work and $> 5\times$ wall-time speedup on a **tilted tapered cone** and a **twisted lofted strip surface** (where Proposal 1 degrades due to continuous direction variation).
- Build overhead stays below $1.5\times$ the current Morton AABB tree build.

---

### Proposal 3: Witness-Certified Line-Swept-Sphere (Capsule / LSS) Lower Hierarchy

Inspired by Swept-Sphere Volumes (Larsen, Gottschalk, Lin & Manocha 2000), molecular-dynamics spherocylinders (Vega & Lago 1994; Tortora & Doye 2017), and cytoskeletal/DEM fiber engines (Pournin et al. 2005; Yan et al. 2019), this replaces boxes with **7-double capsules** $(p_0, p_1, r)$ — eliminating frame selection and angular-spread limits altogether, at the trade-off of a higher per-node test cost.

#### Mechanism

1. **7-double capsule enclosure.**
   A single long, thin triangle $T = (v_0, v_1, v_2)$ with longest edge $[v_a, v_b]$ and altitude $h$ is tightly enclosed by the capsule with spine $[v_a, v_b]$ and radius $r = h + \varepsilon_{\text{fit}}$ (just **7 doubles = 56 bytes**, compared to 48 bytes for an AABB and 120 bytes for a 15-double OBB). Its volume is $O(L h^2)$ at **every orientation in $\mathbb{R}^3$** — completely rotation-invariant and immune to cones, twists, or isotropic needle clouds.
2. **Bottom-up parent capsule fitting (hybrid AABB-top / LSS-bottom or full LSS BVH).**
   - Given a deterministic Morton-ordered (or directional-spatial) tree, compute a capsule for each leaf and internal node bottom-up: extract the local spine direction $\mathbf{d}$ from the child spines (e.g., longest child spine, or 128-bit integer-accumulated nematic axis of child spines), project the child spine endpoints onto the line through the centroid along $\mathbf{d}$ to obtain parent endpoints $[P_0, P_1]$, and set parent radius $R = \max_{\text{child } j} \big(\text{dist}(p_{j,k}, [P_0, P_1]) + r_j\big) + \varepsilon_{\text{parent}}$.
   - Keep cheap world AABBs (or Proposal 1 frames) at upper nodes where capsule radius $R \approx \|P_1 - P_0\|$ (no longer elongated), switching to capsules only where $R \ll \|P_1 - P_0\|$.
3. **One-axis witness-certified capsule-capsule rejection (no exact segment-distance solver needed!).**
   To test capsules $A = ([a_0, a_1], r_A)$ and $B = ([b_0, b_1], r_B)$:
   - Run the fast floating-point segment-segment closest-points routine (Vega & Lago 1994) to obtain *approximate* closest points $\tilde{p} \in [a_0, a_1]$ and $\tilde{q} \in [b_0, b_1]$, and form the candidate separating direction $\mathbf{w} = \tilde{q} - \tilde{p}$.
   - **Soundness certificate:** For *any* nonzero $\mathbf{w} \in \mathbb{R}^3$, Cauchy–Schwarz guarantees
     $$\min_{x \in [a_0, a_1],\, y \in [b_0, b_1]} \|y - x\|_2 \;\ge\; \frac{\min(\mathbf{w}\cdot b_0, \mathbf{w}\cdot b_1) - \max(\mathbf{w}\cdot a_0, \mathbf{w}\cdot a_1)}{\|\mathbf{w}\|_2}.$$
     Reject $(A, B)$ if and only if
     $$\text{fl}\big(\min(\mathbf{w}\cdot b_0, \mathbf{w}\cdot b_1) - \max(\mathbf{w}\cdot a_0, \mathbf{w}\cdot a_1)\big) > (r_A + r_B)\,\text{fl}(\|\mathbf{w}\|_2) + \varepsilon_{\text{cert}},$$
     where $\varepsilon_{\text{cert}}$ is a closed-form Higham (2002) bound covering the four dot products, one subtraction, one square root, and the radius sum (no FMA).
   - If $\mathbf{w} = \mathbf{0}$ or the inequality fails (including near-parallel degeneracies), conservatively treat the pair as overlapping! Thus **imprecision or degeneracy in Vega–Lago can only cause a harmless false positive, never a false negative.**

#### Why It Fits the Five Constraints

- **Exact decisions:** The Cauchy–Schwarz witness check proves a separating slab of width $> r_A + r_B$ in exact real arithmetic using only four dot products. Zero false negatives, no tolerance tuning.
- **Determinism:** Purely local deterministic bottom-up fitting and deterministic pair test; serial equals parallel bit-for-bit.
- **Scale invariance ($2^k$):** Scaling vertices by $2^k$ scales $a_i, b_j, r_A, r_B$ by exact $2^k$, so $\tilde{p}, \tilde{q}, \mathbf{w}$ scale by $2^k$ (exact exponent shift), dot products and $(r_A + r_B)\|\mathbf{w}\|_2$ and $\varepsilon_{\text{cert}}$ all scale by $2^{2k}$, giving bit-identical pruning decisions.
- **Bounded effort:** Identical deterministic task-level work budget as Proposal 1.
- **Provability:** Soundness holds unconditionally by elementary convex geometry (Cauchy–Schwarz + triangle inequality for the Minkowski sum of a segment and a ball).

#### Complexity & Constant Factor

- **Build:** $O(n \log n)$ (linear bottom-up capsule refit over the tree).
- **Query:** $O(n \log n + k)$ on **arbitrary orientations** — including off-axis cylinders, two tilted cylinders, steep cones, twisted ribbons, and 3D isotropic clouds of thin strips (provided the spatial grouping separates non-touching strands).
- **Constant factor (the honest caution):** Each capsule-capsule test costs ~35–55 flops (Vega–Lago closest points + 4-dot-product witness verification), roughly $6\times$–$9\times$ more expensive than a 6-comparison AABB test. Therefore, on a *single* aligned cylinder where Proposal 1 already has $O(n)$ candidates at 6 comparisons/test, a pure Capsule BVH will be slower in wall time than Proposal 1! Its strength is as either (a) a **leaf-level / low-tree filter** inside $C_0$ (the unaligned fallback cluster of Proposal 1!) or (b) a **general fallback tree** whenever Proposal 1 detects high bloat with low nematic order (cones, twisted meshes, isotropic needles).

#### Risks

1. **Higher per-node cost on benign or single-director inputs:** Must not replace plain AABBs where AABBs (world or framed) are already tight — directly heeding your measured 8–43% slowdown lesson.
2. **Poor spatial grouping destroys parent capsule tightness:** If Morton sorting interleaves crossing strips from two intersecting surfaces inside the same lower node, the parent capsule's radius bloats to $O(L)$. Needs either directional-aware splitting or combining with Proposal 1/2 at the top levels.
3. **Wide triangles (aspect $A \sim 1$):** A capsule encloses a regular equilateral triangle with radius $h \approx 0.87 L$ (essentially a sphere), looser than an AABB; hence capsules should only be used on elongated nodes ($r < 0.25 \|p_1 - p_0\|$).

#### What a First Prototype Must Show

- **Direct A/B against Proposal 1 and pure OBBTree** on: (i) the 128k off-axis cylinder, (ii) two tilted cylinders, (iii) a steep $30^\circ$ off-axis cone with 128k generator strips, and (iv) an isotropic 3D cloud of $50\text{k}$ random-angle thin strips ($A = 1000$).
- Confirm two hypotheses:
  1. On (i)–(ii), Proposal 1 beats pure LSS on wall time by $2\times$–$5\times$ (validating the low-constant-factor advantage of framed AABBs).
  2. On (iii)–(iv) (and as a fallback inside Proposal 1's unclustered bucket $C_0$), witness-certified LSS beats both world AABBs and Proposal 1 by $> 10\times$ in wall time, and beats per-node 15-axis OBBTree in both memory ($56$ vs. $120$ bytes/node) and wall time.

---

### How the Proposals Compose

Proposals 1 and 3 are naturally complementary rather than competing:
- **Stage 1 (Proposal 1)** peels up to $K_{\max}$ dominant nematic clusters into plain framed AABB trees with oblique cross-cluster traversal — solving the three measured failure cases at the minimum possible per-node cost (6 comparisons intra-cluster, ~8 flops early-reject cross-cluster).
- **Fallback for $C_0$ (Proposal 3 or Proposal 2)** handles whatever slanted-thin triangles remain unclustered (e.g., curved cones, twisted ribbons, or $> K_{\max}$ directions) using either framed treelets (Proposal 2) or witness-certified LSS capsules (Proposal 3), activated only when the world-bloat metric of $C_0$ remains high.

---

## 4. Open Questions

1. **Are the real failure cases dominated by a few discrete directions, or do curved/tapered strip surfaces (cones, lofts, fillets) occur frequently?**
   If $>95\%$ of problematic meshes come from a handful of planar/cylindrical/extruded directions ($K \le 8$), Proposal 1 alone solves the problem with minimal code and the lowest constant factor. If steep cones, toroidal strips, or twisted lofts are common, Proposal 2 (framed treelets) or Proposal 1 + Proposal 3 fallback becomes essential.
2. **Per-input-mesh clustering vs. joint clustering in two-mesh booleans:**
   For a two-mesh boolean $A \cap B$, the pipeline often builds one tree per operand mesh (for $A$-vs-$B$ cross queries) plus self-pair queries. Peeling frames *per operand mesh* naturally separates "two tilted cylinders" into 1 cluster for Mesh $A$ and 1 cluster for Mesh $B$ (with zero peeling ambiguity!), while *joint* clustering matters only when a single mesh contains multiple dominant directions (e.g., a rotated box with an attached cylinder). Should cluster peeling run per mesh first, with an upper bound on total clusters across both meshes?
3. **Interaction with existing hub-star decomposition and fan caps:**
   On a fan-capped cylinder, hub-star decomposition already handles intra-cap self-pairs, while *cap-vs-side* and *cap-vs-other-mesh* still traverse the tree. In Proposal 1, does putting the oblate cap plane into the cylinder-axis frame (zero thickness along $\mathbf{a}$) suffice, or do radial cap triangles against an obliquely intersecting second mesh still create $O(n)$ false positives in $(x', y')$ that benefit from Proposal 3's capsules?
4. **Morton sorting inside a framed cluster of very high aspect ratio ($A = 10^4$):**
   Inside a director-aligned frame $R_c$, the cluster's global bounding box may have aspect ratio $H / (2R) \sim 1$, while individual strips have $H / h \sim 10^4$ and identical longitudinal midpoints $z'_i \approx H/2$. Standard 3D Morton coding wastes a third of its bits on the nearly constant $z'$-midpoint; a **2D transverse Morton code** on $(x', y')$ (or variance-weighted bit allocation) may produce markedly tighter internal nodes on extruded/cylindrical strip meshes.
5. **Input-order independence contract for the broad phase vs. the boolean result:**
   Exact downstream filtering makes the *final* intersecting-pair set independent of broad-phase order as long as the work budget is not hit. When the budget *is* hit, does the API require the exact budget-exceeded boundary to be invariant under arbitrary input triangle permutations (which favors 128-bit integer tensor accumulation + geometric coordinate tie-breaking), or only invariant across serial/parallel runs on the same input array?
6. **Extreme coordinate regimes for $2^k$ scale invariance:**
   For normal binary64 coordinates ($|v| \in [2^{-950}, 2^{950}]$), the $2^{-s}$ shift and subnormal guard $\eta_{\text{sub}} = 2^{-1070}$ preserve exact bit-identity under $2^k$ scaling. What exponent range do the invariance test suites cover, and should overflow/underflow near $2^{\pm 1000}$ fall back cleanly to the unrotated world AABB tree (with the exact same fallback trigger across all $2^k$ scales inside the test range)?