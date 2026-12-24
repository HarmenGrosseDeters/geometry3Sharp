# Exact 2D Straight Skeleton and Roof / Bevel Generator

Design note, exact-arithmetic bounds, failure-mode analysis, independent judge specification, and 200-section Thingi10K evaluation for `StraightSkeleton2d` and `PolygonRoofGenerator` (tracking issue: [#3421](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/3421)).

All algorithms are implemented strictly from published academic papers and own exact-algebraic derivations. No GPL/LGPL or clean-room-restricted code (CGAL, GEOS, Triangle / Triangle.NET, Surfer / Surfer2) was read or ported.

---

## 1. Class Map

| File | Types | Role |
|---|---|---|
| `comp_geom/StraightSkeleton2dKernel.cs` | `internal static StraightSkeleton2dKernel` (`NormalizedFrame`, `RoofPlane`, `RadicalTerm`, `EventTriple`, `SplitVertexPrecomp`, `ExactNodeRef`, `CutHitExact`, `BigRat`) | Exact power-of-two + Sterbenz normalization, certified `ExactInterval` filters, cached 128-bit `ExactSqrtP128`, Besicovitch radical-sum sign decision, multi-class exact rational cancellation, zero-nested-radical collinear-cut predicates/rounding, and trig-free CCW ray ordering. |
| `comp_geom/StraightSkeleton2d.cs` | `public StraightSkeleton2d`, `StraightSkeleton2dOptions`, `StraightSkeleton2dResult`, `StraightSkeleton2dStatus`, `StraightSkeleton2dNode`, `StraightSkeleton2dArc`, `StraightSkeleton2dFace` | Exact input validation, corrected event-driven SLAV wavefront engine, simultaneous multi-way clustering + CCW Cyclic Fan Rule, immediate antiparallel ridge collapse, `MaxTime` bevel truncation, post-propagation exact collinear-cut resolution (`#3451`), deterministic global `WorkSteps` budget, and final exact verification gate. |
| `mesh_generators/PolygonRoofGenerator.cs` | `public PolygonRoofGenerator`, `PolygonRoofMode`, `PolygonRoofStatus`, `PolygonRoofResult` | Builds a closed, 2-manifold, outward-oriented, self-intersection-free `DMesh3` (`FullRoof` or `Bevel` with flat top) from `StraightSkeleton2d` using zero-Steiner exact triangulation, two-phase Lawson flips, Klincsek DP fallback, certified `<= 4*Slope*ulp + 2*ulp` micro-edge contraction, and a strict cleanliness gate. |
| `tests/geometry3Sharp.Tests/StraightSkeletonJudge.cs` | `public static StraightSkeletonJudge` | Self-contained independent exact `BigInteger` (`JDyadic`/`JRat`) oracle verifying J1–J6 (including `J6_CollinearCut`) without sharing any kernel code with `StraightSkeleton2dKernel`. |
| `tests/geometry3Sharp.Tests/StraightSkeletonJudgeTests.cs` | `StraightSkeletonJudgeTests` | Clean acceptance plus 19 planted-error tests proving the judge catches every violation of J1–J6 (including shifted and detached collinear cuts). |
| `tests/geometry3Sharp.Tests/StraightSkeleton2dTests.cs` | `StraightSkeleton2dTests` | Exact kernel tests, analytical canaries, regular polygons, random reflex/orthogonal/multi-hole polygons, `#3451` irrational collinear merges, `#3594` Example B, Idea A wake-up ties, `Similarity.All2D()` + `2^k` (`±600`) bit-identity, `WorkSteps` budget/size series, `MaxRadicalBits` cap, reuse, determinism, and invalid-input refusals. |
| `tests/geometry3Sharp.Tests/StraightSkeletonReviewTests.cs` | `StraightSkeletonReviewTests` | Independent exact-review regression tests covering tip-to-tip tilted spikes, start-corner invariance on diagonal blocks, extreme `2^k` scales (`±890`), born reflex corner splits, full split-cache upper bounds, same-time phantom split rescanning, and `CanCertifyRejectSplit` soundness. |
| `benchmarks/StraightSkeletonBenchmark/` | `Program.cs`, `run_thingi_sections.py`, `README.md` | Procedural canary (`SteppedHollowTower`) and local 200-section Thingi10K runner (external cache outside the repo). |

---

## 2. Method & Literature Analysis

### 2.1 Roof Model (Aichholzer et al. 1995; Aichholzer & Aurenhammer 1996)

Given a simple `GeneralPolygon2d` (CCW outer ring, CW holes, strictly disjoint and nested), orient every input edge $e_i = (u_i \to v_i)$ so the polygon interior lies strictly to its left. Each edge sweeps inward at unit speed along the supporting line $L_i(t)$:

$$\Pi_i(x, y, t) \equiv A_i x + B_i y + C_i - L_i t = 0$$

where $A_i = -(v_{i,y} - u_{i,y})$, $B_i = v_{i,x} - u_{i,x}$, $C_i = u_{i,x} v_{i,y} - u_{i,y} v_{i,x}$, and $L_i = \sqrt{A_i^2 + B_i^2} > 0$. The upper envelope of the planes $z = \text{Slope} \cdot t$ is the roof model of Aichholzer & Aurenhammer (1996): every input edge owns one connected monotone face whose height at $(x, y)$ equals $\text{Slope} \cdot \operatorname{dist}_{\perp}((x, y), \text{line}(e_i))$.

### 2.2 Known Errors of Felkel & Obdržálek (1998) and How They Are Eliminated

Felkel & Obdržálek's original SLAV algorithm has four well-known structural bugs (documented by Tănase & Veltkamp 2003 and Huber & Held 2011/2012):

1. **Single-split-per-reflex-vertex bug / phantom splits:** Precomputing only the earliest split event per reflex vertex drops real splits when the earliest split target has already shrunk past the hit point (phantom split). **Fix:** Each reflex vertex maintains a lazy sorted split cache with an exact cursor `(SplitCursorTime, SplitCursorEdgeId)`. `IsStale` never discards a live reflex vertex solely because a target segment died; phantom and dead-target splits immediately advance the cursor so the next true split joins the priority queue (or the current simultaneous batch if at the same exact time $t^*$).
   - **No split at a corner's own birth time:** A reflex corner created during propagation (`HasBirthEvent == true`) sits at its birth point at time $t^*$, where its simultaneous cluster has already resolved every incident edge passing through that point. `RefillSplitCache` skips split candidates at exact time $t^*$ (`cmpNow == Zero`) for born corners; otherwise, when two tilted spikes meet tip to tip and spawn a new reflex corner on the spike edges, taking a zero-time split against those edges would recreate the same cluster forever.
2. **Reflex-reflex and multi-way simultaneous collisions:** Processing simultaneous events sequentially as independent binary edge/split events corrupts SLAV pointers when two reflex vertices collide, when a reflex vertex hits a wavefront vertex (vertex event), or when $k \ge 3$ edges collapse simultaneously (e.g., regular $n$-gons). **Fix:** All priority-queue events sharing exact time $t^*$ are popped as one batch, partitioned into spatial clusters using exact `SameEventPointAtEqualTime`, and resolved simultaneously per cluster.
3. **Wrong cyclic reconnection at multi-way vertices:** Pairing surviving wavefront segments in arbitrary arrival order produces crossed loops and folded faces. **Fix (CCW Cyclic Fan Rule, Huber & Held 2011):** Around each simultaneous cluster point $p^*$, every surviving incoming segment $s_{\text{in}}$ (ray leaving $p^*$ along $-d(s_{\text{in}})$) and surviving outgoing segment $s_{\text{out}}$ (ray leaving $p^*$ along $+d(s_{\text{out}})$) is sorted in exact counter-clockwise cyclic order using trig-free `CompareRayDirectionCCW`. Alternating incoming/outgoing rays pair uniquely around the circle; any non-alternating configuration triggers immediate refusal (`TopologyInvariantFailed`).
4. **Antiparallel edge collapses:** When two opposite parallel edges meet at $t^*$, the wavefront forms a zero-height horizontal ridge whose endpoints collapse instantaneously at $t^*$. **Fix:** Immediately after cyclic pairing, any newly created antiparallel vertex (`Det2Sign == 0`, `DotDirSign < 0`) is placed on `antiparallelQueue` and collapsed at the exact same time $t^*$ using `CompareAntiparallelEndpointsAtEventTime`, emitting the horizontal ridge arc (`IsRidge = true`) and closing the vanishing edges before advancing time.
   - **Equal-length antiparallel endpoint reuse:** When both opposite endpoints $u$ and $w$ are equidistant (`u(t*) == w(t*)`), `ResolveAntiparallelQueue` resolves the shared far meeting node through whichever endpoint already has a node born at $t^*$ (checking `w` first when `w` was born at $t^*$) and closes the earlier-born endpoint's arc into that node. Always creating the node from `u` would mint a second node ID when `w` was born at $t^*$ and cause start-corner-dependent `TopologyInvariantFailed` refusals.

---

## 3. Exact Algebraic Kernel & Error Bounds

### 3.1 Power-of-Two + Sterbenz Normalization

`TryBuildFrame` computes `exp0 = BinaryExponent(max(|x|, |y|))` (refusing `exp0` outside `[-900, 900]` or coordinates whose dynamic range loses bits under `ScaleB`), optionally applies an exact Sterbenz shift `(ox, oy)` verified by zero `TwoSum` residual for every vertex (removing UTM offsets cleanly), and scales by `-exp1` into `[-2, 2]`. Under any `2^k` input scaling staying in normal binary64 range, `exp0` shifts by `+k` while `exp1`, `(ox, oy)`, and all normalized vertex coordinates remain **bit-for-bit identical**.

### 3.2 Zero Nested Square Roots

Because $A_i, B_i, C_i$ are exact dyadic rationals (`ExactDyadic`) and $L_i = 2^{e_i}\sqrt{q_i}$ with integer $q_i > 0$, every 3-plane intersection $(x, y, t) = \Pi_i \cap \Pi_j \cap \Pi_k$ is given by Cramer's rule with **no nested radicals**:

$$t_{ijk} = \frac{N_{ijk}}{M_{ijk}}, \quad N_{ijk} = C_i D_{jk} + C_j D_{ki} + C_k D_{ij} \in \mathbb{D}, \quad M_{ijk} = D_{jk} L_i + D_{ki} L_j + D_{ij} L_k$$

where $D_{pq} = A_p B_q - A_q B_p \in \mathbb{D}$. Every predicate reduces to the sign of a finite linear combination $\sum_r c_r \sqrt{q_r}$ with $c_r \in \mathbb{D}$, $q_r \in \mathbb{Z}_{>0}$:

- `TryCreateEventTriple` (sign of $M_{ijk}$): 3 terms.
- `CompareEventTimeToDouble` ($t_e \gtrless t_0$): 4 terms.
- `CompareEventTimes` ($t_a \gtrless t_b \iff \operatorname{sign}(M_a M_b) \cdot \operatorname{sign}(N_a M_b - N_b M_a)$): 6 terms.
- `EvaluatePlaneAtEvent` ($M_e \Pi_p(e) = N_{pjk} L_i + N_{ipk} L_j + N_{ijp} L_k - N_{ijk} L_p$): 4 terms.
- `CompareAntiparallelEndpointsAtEventTime`: 7 terms.
- `CompareEventPointsAlongEdge`: up to 18 terms.

### 3.3 Multi-Stage Sound Decision & Besicovitch Zero Proof

Every sign predicate executes three sound stages (never an epsilon guess):

1. **Stage 1 (`ExactInterval` filter):** Outward-rounded IEEE-754 binary64 intervals (`ExactInterval` uses Rump–Zimmermann–Boldo–Melquiond 1-ULP widening on every arithmetic operation, including subnormals). If the interval excludes $0$, its sign is mathematically proven. `SplitVertexPrecomp.CanCertifyRejectSplit` uses the exact identities $M_{ijk} = A_k U_x + B_k U_y + L_k U_L$ and $N_{ijk} = A_k W_x + B_k W_y + C_k U_L$ for $O(1)$ certified rejection of non-approaching ($M \ge 0$) and out-of-window split edges. When `iM` straddles $0$ in `TryCreateEventTriple`, `iM` is tightened via certified `BigInteger` radical intervals (`CertifiedBigIntRatioInterval`) so subsequent intervals stay finite.
2. **Stage 0 (cached 128-bit `ExactSqrtP128`, when `MaxRadicalBits >= 128`):** Each `RoofPlane` lazily caches $w_i = \lfloor\sqrt{q_i \cdot 2^{256}}\rfloor$ (`w_i^2 <= q_i 2^{256} < (w_i + 1)^2`). `EvalRawTermsP128` forms sound integer bounds $[L, U]$ on $2^{128 - e_{\min}} \sum_r c_r \sqrt{q_r}$ with zero GCD or pairwise radical reduction. If $L > 0$ or $U < 0$, the exact sign is proven immediately.
3. **Stage 2 (exact square-class reduction + Besicovitch 1940 + adaptive `IntegerSqrt`):** `ReduceRadicalClasses` strips factors of $4$, folds perfect squares into $q = 1$, and merges any two terms $(q_a, q_b)$ whose product $q_a q_b$ is a perfect integer square ($w^2 = q_a q_b \implies \sqrt{q_b} = (w / q_a)\sqrt{q_a}$).
   - $0$ surviving classes $\implies$ **exact zero** (proven).
   - $1$ class $\implies$ sign of its rational coefficient.
   - $2$ classes $\implies$ exact integer squared comparison $a_0^2 q_0 d_1^2 \gtrless a_1^2 q_1 d_0^2$.
   - $\ge 3$ classes $\implies$ remaining radicands have pairwise distinct square-free parts; by Besicovitch's theorem (1940) they are linearly independent over $\mathbb{Q}$, so the sum is strictly non-zero. Adaptive certified `IntegerSqrt` intervals double precision $p$ up to `MaxRadicalBits` (default `4096`). If the interval still contains $0$ at `MaxRadicalBits`, the predicate returns `ExactSignResult.Undecidable` and the solver refuses cleanly.

### 3.4 Exact Rounding & Stop Rule

- **Rounding (`TryRoundRadicalRatioToDouble`):** Evaluates sound `BigInteger` enclosures $[q_{\min}, q_{\max}]$ and rounds directly at the world exponent (`exp0 + exp1`, with `worldAddDy` shifted by `+exp0`) via `ExactDyadic.Quotient`, succeeding iff `RN(qMin) == RN(qMax)` (single-rounding correctness with exact `2^k` bit-identity). When numerator and denominator have equal square-class count $k \ge 1$ with a common rational ratio (`TryCancelExactRationalRatio`), Besicovitch's linear independence theorem guarantees exact rational cancellation so even exact binary64 midpoints (such as `#3594` Example B) round in one step without iteration. Precision exhaustion returns `RoundingFailed`.
- **Stop rules & deterministic budget (`WorkSteps`):**
  - `WorkSteps` is a Class C solver-defined work charge (Review Checklist Classes 14/16): it counts **every** priority-queue event pop (including stale, phantom, and simultaneous batch events), **every** active-edge probe inside `RefillSplitCache` (including initialization), Idea A wake-ups, and Phase 3b collinear-cut boundary steps. Default cap `MaxWorkSteps = 0` sets `max(2_000_000, 40_000 * totalInputEdges)` (`long`). Exhausting `MaxWorkSteps` returns `BudgetExceeded` (never `Success`).
  - `MaxTime`: processes all events with exact time $t \le \text{MaxTime}$, then freezes remaining active wavefront loops at $t = \text{MaxTime}$ into `TruncationLoops`.
  - Mid-propagation 180-degree collinear merges of two fragments of the **same** input edge reunite directly into one wavefront segment (`sameEdgeMergeQueue`); merges of two **distinct** collinear input edges construct an exact dyadic vertical bisector plane whenever the along-edge projection simplifies to an exact rational $P/Q$ within the operand bit cap, and otherwise unify their identical roof plane during propagation and resolve the exact perpendicular chord in Phase 3b (§3.6).
  - Final verification gate (`BuildAndVerifyResult`) checks every face loop and truncation loop is closed, has distinct vertices and non-zero edges, strictly positive exact 2D area, zero exact 2D self-intersections (`CycleSelfCrossesExact`), and starts with its input edge before returning `Success`.

### 3.5 Error-Bound Derivations for Dual-Plane BVH, Shifted Anchors, and Lazy Time Tightening (`#3441`)

All speed-ups in `#3441` preserve bit-for-bit identical output to the exhaustive scan because every pruning rule and tightened interval is a mathematically proven conservative bound:

1. **Shifted local anchor (eliminating catastrophic cancellation without altering exact values):**
   - **Edge constant (`RoofPlane.iC`):** For a non-vertical edge $e = (U \to V)$ with $\Delta x = V_x - U_x$, $\Delta y = V_y - U_y$, $A = -\Delta y$, $B = \Delta x$, the algebraic identity $C = U_x V_y - U_y V_x \equiv U_x \Delta y - U_y \Delta x$ holds identically over $\mathbb{R}$. Computing `iC = ux * dy - uy * dx` in outward-rounded `ExactInterval` arithmetic preserves enclosure while avoiding $O(\|U\| / \|V - U\|)$ cancellation on short edges far from the origin.
   - **Shared-vertex ray origin (`SplitVertexPrecomp`):** For two non-vertical incident edges $i, j$ meeting at $V_i = U_j$ with $U_L = D_{ij} < 0$, the unique intersection of $A_i x + B_i y + C_i = 0$ and $A_j x + B_j y + C_j = 0$ is exact $(V_{i,x}, V_{i,y})$, so `X0 = Of(pi.V.x)`, `Y0 = Of(pi.V.y)` is exact (`0`-width) and equals $(W_x / U_L, W_y / U_L)$ identically. Consequently `CanCertifyRejectSplit` computes $N_{ijk} = U_L (A_k (X_0 - U_{k,x}) + B_k (Y_0 - U_{k,y})) \equiv A_k W_x + B_k W_y + C_k U_L$ (since $C_k = -(A_k U_{k,x} + B_k U_{k,y})$).
   - **3-plane local origin shift (`TryCreateEventTriple`):** Translating $(x, y) = (o_x + x', o_y + y')$ to an incident vertex $(o_x, o_y)$ replaces each $C_p$ by $C'_p = A_p o_x + B_p o_y + C_p = A_p (o_x - U_{p,x}) + B_p (o_y - U_{p,y})$ (identically $0$ when $(o_x, o_y) \in \{U_p, V_p\}$). Because the repeated-column determinants vanish identically,
     $$N'_{ijk} = C'_i D_{jk} + C'_j D_{ki} + C'_k D_{ij} = N_{ijk} + o_x \underbrace{(A_i D_{jk} + A_j D_{ki} + A_k D_{ij})}_{=\,0} + o_y \underbrace{(B_i D_{jk} + B_j D_{ki} + B_k D_{ij})}_{=\,0} \equiv N_{ijk},$$
     and $M'_{ijk} \equiv M_{ijk}$ is independent of $C_p$. Cramer's rule in shifted coordinates gives exact $x = o_x + X'_{\text{num}} / M_{ijk}$ and $y = o_y + Y'_{\text{num}} / M_{ijk}$, so outward-rounded `ExactInterval.Of(ox) + iXNum / iM` (and `iY`) strictly encloses $(x_{ijk}, y_{ijk})$. Similarly `EvaluatePlaneAtEvent` evaluates the exact identity $A_p (x - U_{p,x}) + B_p (y - U_{p,y}) - L_p t \equiv \Pi_p(x, y, t)$ for non-vertical planes.
   - **Subtree local anchor (`BuildSplitPlaneBvh.BoxCLocal`):** Every non-vertical edge $k$ in a BVH subtree has normalized plane $a_k x + b_k y + c_k - t = 0$ with $a_k = A_k / L_k \in [-1, 1]$, $b_k = B_k / L_k \in [-1, 1]$, $c_k = -(a_k U_{k,x} + b_k U_{k,y})$. Around any finite subtree anchor $(c_x, c_y)$,
     $$a_k x + b_k y + c_k \equiv a_k (x - c_x) + b_k (y - c_y) + c_{\text{loc},k}, \qquad c_{\text{loc},k} = a_k (c_x - U_{k,x}) + b_k (c_y - U_{k,y}).$$
     Taking the hull `BoxA`, `BoxB`, `BoxCLocal` over outward-rounded enclosures of $(a_k, b_k, c_{\text{loc},k})$ guarantees $(a_k, b_k, c_{\text{loc},k}) \in \text{BoxA} \times \text{BoxB} \times \text{BoxCLocal}$ for every edge $k$ in the subtree (falling back to $[-1, 1]$ or $[-\infty, +\infty]$ on any non-finite intermediate).

2. **Dual-plane BVH bounds and outer bounding-box ray exit (`TryBoundBvhNode`, `SplitVertexPrecomp.TRayExitHi`):**
   - **Approaching rate ($R_k$):** Along the reflex ray $(x(t), y(t)) = (x_0 + t v_x, y_0 + t v_y)$ with $v_x = -U_x / U_L$, $v_y = -U_y / U_L$, $U_L = D_{ij} < 0$, the signed plane distance $D_k(t) = a_k x(t) + b_k y(t) + c_k - t$ has derivative
     $$D'_k(t) = a_k v_x + b_k v_y - 1 = -R_k, \qquad R_k = 1 - (a_k v_x + b_k v_y) = \frac{M_{ijk}}{L_k D_{ij}}.$$
     Since $L_k > 0$ and $D_{ij} < 0$, $M_{ijk} < 0 \iff R_k > 0$. Thus `iR = 1 - (BoxA * Vx + BoxB * Vy)` with `iR.Hi <= 0` certifies $R_k \le 0 \implies M_{ijk} \ge 0$ for every edge in the subtree (no approaching split).
   - **Window lower/upper bounds (`iDMin`, `tNodeLo`, `iDMax`):** For any approaching edge ($R_k > 0$), $D_k(t)$ hits zero at $t_k = t_{\min} + D_k(t_{\min}) / R_k$.
     - If `iDMin.Hi < 0`, then $D_k(t_{\min}) < 0$ for all edges in the subtree, so every approaching edge hits at $t_k < t_{\min} \le t_{\text{cursor}}$ and is safely pruned.
     - If `iDMin.Lo > 0` and both `iDMin.Lo` and `iR.Hi` are finite (and `iR.Hi > 0` by the check above), then for every approaching edge ($0 < R_k \le \text{iR.Hi}$), $t_k \ge t_{\min} + \text{iDMin.Lo} / \text{iR.Hi} \ge \operatorname{Down}(t_{\min} + \operatorname{Down}(\text{iDMin.Lo} / \text{iR.Hi})) = t_{\text{node,lo}}$, where `ExactInterval.Down` is IEEE `nextDown` (including overflow to `+Infinity` mapping to `+double.MaxValue <= real`). Best-first traversal pops in non-decreasing $t_{\text{node,lo}}$ and stops as soon as `item.TLo > tMaxHi`.
     - If `tMaxHi` is finite and `iDMax.Lo > 0`, then $D_k(t_{\max}) = R_k (t_k - t_{\max}) > 0 \implies t_k > t_{\max}$ for every approaching edge in the subtree.
   - **Ray bounding-box exit (`TRayExitHi`):** Every active wavefront segment lies inside the polygon's outer bounding box $[B_{x,\min}, B_{x,\max}] \times [B_{y,\min}, B_{y,\max}]$. When `Vx.Lo > 0`, `num = Up(bboxMaxX - X0.Lo) >= bboxMaxX - x_0` (strictly $> 0$ whenever $B_{x,\max} \ge X_{0,\text{lo}}$, since `Up(0.0) = +double.Epsilon`); if `num <= 0`, then $x_0 \ge X_{0,\text{lo}} > B_{x,\max}$ so $t_x = 0$ prunes only $t > 0$; otherwise $t_x = \operatorname{Up}(\text{num} / V_{x,\text{lo}}) \ge (B_{x,\max} - x_0) / v_x$, so for every $t > t_x$, $x(t) > B_{x,\max}$. Symmetric cases for `Vx.Hi < 0`, `Vy.Lo > 0`, `Vy.Hi < 0` take `TRayExitHi = min(tx, ty)` over finite bounds. Since `tMaxHi = min(tGlobalMax, TRayExitHi)` and pruning checks strict `tNodeLo > tMaxHi`, no split event inside the outer bounding box is ever discarded.
   - **Dynamic `AliveCount`:** `CreateSegment` increments `AliveCount` along the leaf-to-root path when `ActiveSegments.Count` transitions $0 \to 1$ (including after a split resurrects an edge), and `KillSegment` decrements it on $1 \to 0$. Thus `node.AliveCount == 0` iff every edge in the subtree has zero active segments.

3. **Lazy 128-bit event time tightening & primitive radicand canonicalization (`TryTightenEventTimeIntervalP128`, `RoofPlane.EnsureExact`):**
   - **Primitive GCD radicand folding:** For $A = m_A 2^{e_{\min}}$, $B = m_B 2^{e_{\min}}$ with $g = \gcd(|m_A|, |m_B|)$, $p_A = |m_A|/g$, $p_B = |m_B|/g$, and $p_A^2 + p_B^2 = 4^s q$ (with $4 \nmid q$), $L = g \cdot 2^{e_{\min}+s}\sqrt{q}$ identically (folding $q = r^2$ into $g \cdot r$ with $q = 1$). `CombineMatchingRadicandsDyadic` merges equal-$q$ terms in exact dyadic arithmetic before any 128-bit or `BigRat` evaluation; any merged plane shares the same exact $q$ and therefore the same cached `ExactSqrtP128`.
   - **128-bit time interval (`TryTightenEventTimeIntervalP128`):** `EvalRawTermsP128` uses each plane's cached $w = \lfloor\sqrt{q \cdot 2^{256}}\rfloor$ ($w \le \sqrt{q}\cdot 2^{128} \le w + 1$) to form exact integer bounds $m_{\text{lo},128} \cdot 2^{m_{\text{exp},128} - 128} \le M_{ijk} \le m_{\text{hi},128} \cdot 2^{m_{\text{exp},128} - 128}$. If $0$ is strictly excluded (matching proven `signM`), let $0 < m_{\text{small}} \le |M_{ijk}| \cdot 2^{128 - m_{\text{exp},128}} \le m_{\text{large}}$. With exact $N_{ijk} = n_M \cdot 2^{n_E}$ (`Det3NExact`), if $n_M = 0$ then $t_{ijk} = 0$ exactly (`[0, 0]`); otherwise setting `pow2Shift = mExp128 - 128 - nE` gives
     $$\frac{|n_M|}{m_{\text{large}}} \cdot 2^{-\text{pow2Shift}} \le \frac{|N_{ijk}|}{|M_{ijk}|} \le \frac{|n_M|}{m_{\text{small}}} \cdot 2^{-\text{pow2Shift}}.$$
     `CertifiedBigIntRatioInterval` evaluates `ExactDyadic.Quotient` (IEEE-754 RN, error $\le 0.5\text{ ulp}$) and widens outward by `Down`/`Up` (handling underflow to $0 \mapsto [0, \text{double.Epsilon}]$ and overflow $\mapsto [\text{double.MaxValue}, +\infty]$), then restores `sign(N) * signM` and intersects with `stage1T` (retaining `tight` if `stage1T` was non-finite). Both `stage1T` and `tight` enclose exact $t_{ijk}$, so their intersection is a certified 1–2 ULP enclosure computed at most once per overlapping `EventTriple` (`IsTimeTightened`).
4. **Deferred `EventTriple` X/Y intervals and fused split precomputation (B.1, `#3441`):**
   - `TryCreateEventTriple(..., computeXY: false)` omits the 2D Cramer intervals `XInterval`/`YInterval` (`HasXY = false`) until a spatial predicate (`EvaluatePlaneAtEvent`, `SameEventPointAtEqualTime`, `CompareEventPointsAlongEdge`, or outer-bbox/Idea A checks) requests them via `ComputeEventXY`. `TryCreateSplitEventTriple(pre, pk, tMinLo, tMaxHi, ...)` reuses the reflex vertex's precomputed `(Ux, Uy, UL, X0, Y0)` to evaluate $M_{ijk} = A_k U_x + B_k U_y + L_k U_L$ and $N_{ijk} = U_L (A_k (X_0 - U_{k,x}) + B_k (Y_0 - U_{k,y}))$ once, rejecting $M \ge 0$ and out-of-window candidates ($t_{\text{hi}} < t_{\min,\text{lo}}$ or $t_{\text{lo}} > t_{\max,\text{hi}}$) before constructing `EventTriple`; for surviving candidates, the ray enclosure `X0 + TimeInterval * Vx`, `Y0 + TimeInterval * Vy` encloses the exact intersection $(x_{ijk}, y_{ijk})$ without extra divisions.
5. **Certified segment-extent phantom-split rejection with exact corner-change wake-up (Idea A, `#3441`):**
   - **Certified corner trajectory (`ComputeCornerRay`):** Any non-antiparallel wavefront corner $u = \Pi_1 \cap \Pi_2$ ($D_{12} = A_1 B_2 - A_2 B_1 \ne 0$) traces the exact linear ray $(x_u(t), y_u(t)) = (W_x / D_{12}, W_y / D_{12}) + t (-U_x / D_{12}, -U_y / D_{12})$ while both incident planes remain active, where $W_x = B_1 C_2 - B_2 C_1$, $W_y = A_2 C_1 - A_1 C_2$, $U_x = B_1 L_2 - B_2 L_1$, $U_y = A_2 L_1 - A_1 L_2$. Outward-rounded `ExactInterval` divisions (tightened with exact `ExactDyadic` / 128-bit `EvalRawTermsP128` whenever `iD` is wide) produce certified enclosures $(X_0, Y_0, V_x, V_y)$; any non-finite or zero-straddling denominator sets `HasFiniteRay = false` (conservative: never rejects). For initial adjacent non-vertical edges ($V_1 = U_2$) or initial collinear vertical bisectors ($p_1.\text{IsVertical}$ with $p_1.U = p_2.U \ne p_1.V$), the ray origin is exact $(p_2.U_x, p_2.U_y)$; mid-propagation dyadic vertical planes ($U = V = 0$) always use $W / D$.
   - **A.1 convex-bounded slab monotonicity:** Parameterize input edge $e_k = (U_k \to V_k)$ by $s(x, y) = B_k (x - U_{k,x}) - A_k (y - U_{k,y}) = (p - U_k) \cdot d_k$. At any non-reflex start corner $u_S$ (interior angle $\theta_S \in (0, \pi]$), $ds(u_S)/dt = L_k \cot(\theta_S/2) \ge 0$; at any non-reflex end corner $u_E$ ($\theta_E \in (0, \pi]$), $ds(u_E)/dt = -L_k \cot(\theta_E/2) \le 0$. Thus for every $t \ge \max(t_{\text{birth}}(u_S), t_{\text{birth}}(u_E))$ while neither corner changes, $s(u_S(t_{\text{birth}})) \le s(u_S(t)) \le s(u_E(t)) \le s(u_E(t_{\text{birth}}))$. When `!HasBirthEvent`, the endpoint's exact normalized coordinates come from `nodeRefs[StartNodeId]` (fast-pathing `0` / $|d_k|^2$ when equal to `pk.U` / `pk.V`, and computing the exact projection when a collinear merge carried an initial vertex from another coplanar input edge). If outward-rounded `sHit` satisfies `sHit.Hi < sSB.Lo || sHit.Lo > sEB.Hi`, the split point at $t_{\text{hit}}$ is certified strictly outside segment $[u_S(t_{\text{hit}}), u_E(t_{\text{hit}})]$.
   - **A.2 velocity-bounded 2D segment AABB at $t_{\text{hit}}$:** For any active segment $[u_S, u_E]$ (convex, collinear, or reflex endpoints) whose corners have finite `CornerRay` enclosures, at exact split time $t^* \in t_{\text{hit}}$ every point $p \in [u_S(t^*), u_E(t^*)]$ is a convex combination of $u_S(t^*) \in X_0(u_S) + t_{\text{hit}} V_x(u_S)$ and $u_E(t^*) \in X_0(u_E) + t_{\text{hit}} V_x(u_E)$ (and identically in $y$). Hence `xIv.Hi < min(xSH.Lo, xEH.Lo) || xIv.Lo > max(xSH.Hi, xEH.Hi)` (or symmetrically in $y$, guarding against `NaN`) mathematically certifies that $(x_{ijk}, y_{ijk}) \notin [u_S(t^*), u_E(t^*)]$ while neither endpoint changes.
   - **Exact corner-change wake-up invariant:** Because a corner change (edge event, split, antiparallel collapse, or collinear merge) can replace a fast-shrinking convex endpoint by a slower convex endpoint, a growing reflex endpoint, or an absorbed coplanar segment, any candidate deferred during `RefillSplitCache` with $t_{\text{lo}} \le t_{\max,\text{hi}}$ is registered on `inputEdges[k].DeferredSplits`. Every call to `CreateSegment`, `KillSegment`, `WireNewCorner`, and `sameEdgeMergeQueue` marks the affected `InputEdgeId`; immediately after resolving the simultaneous batch at $t^*$, `WakeDeferredSplitsForChangedEdges` drains all marked edges, re-parks candidates still certified outside the updated segments, and brings back all remaining candidates (pushing directly with `IsWokenSplit = true` when `v.SplitExhausted` or $(t_{\text{hit}}, k) \le (\text{SplitCursorTime}, \text{SplitCursorEdgeId})$—including the exact-time tie `cmpCur == Zero && edgeId <= v.SplitCursorEdgeId` reached when a coplanar edge absorbs a higher-ID collinear partner—and invalidating `v.SplitCachePos` otherwise). All wake-up checks are charged against `WorkSteps <= maxWorkSteps`.

### 3.6 Exact Post-Propagation Resolution of Irrational Collinear Merges (`#3451`)

When two distinct collinear input edges $e_1, e_2$ (same supporting line and inward normal, hence the exact same roof plane $\Pi_e$) meet mid-propagation at a pocket closure $p^* = \Pi_i \cap \Pi_j \cap \Pi_k$ whose along-edge projection $\sigma(p^*) = B_e x_{p^*} - A_e y_{p^*} = P_{p^*} / M_{p^*}$ is irrational, constructing a vertical bisector plane would introduce irrational coefficients and nested square roots into subsequent 3-plane events. Instead, following Held & Palfrader (2016, arXiv:1604.03362), propagation ignores the 180-degree collinear boundary:

1. **Zero-perturbation propagation:** `WireNewCorner` unions $e_1$ and $e_2$ in a lazy coplanar union-find (`coplanarParent`), records `(e1, e2, mergeNodeId, birthEvent, Pi_e)` in `deferredCuts`, and merges the two wavefront segments on `sameEdgeMergeQueue`. Because $\Pi_{e_1} \equiv \Pi_{e_2}$, every subsequent wavefront event is bit-for-bit invariant, and normal polygons with `deferredCuts == null` pay zero Phase 3b cost (only an $O(V)$ 32-byte zero-GC-reference `CompactNodeRef` record per node).
2. **Exact zero-nested-radical exit hit (`CutHitExact`):** In Phase 3b (`ResolveDeferredCollinearCuts`), for each active coplanar group $g$, `TryTraceUnionBoundaryCycle` traces the simply-connected CCW union face boundary cycle (guaranteed hole-free because every face is monotone from its supporting line). For each deferred cut at $p^*$, every boundary vertex $v$ is classified along the wall by `CompareExactNodeAlongEdge` ($\operatorname{sign}(\sigma(v) - \sigma(p^*))$). The vertical ray $\sigma = \sigma(p^*)$ advancing strictly above $t(p^*)$ hits either:
   - an existing boundary vertex $v \ne p^*$ with $\sigma(v) = \sigma(p^*)$ and $t(v) > t(p^*)$ (excluding bottom-pinch pocket closures $(- , +)$), or
   - a strict right-to-left boundary arc crossing ($\sigma(u) > \sigma(p^*) > \sigma(v)$) with non-coplanar neighbor plane $\Pi_k$ (or bevel truncation plane $t = t_{\max}$).
   Solving $\Pi_e = 0$, $\Pi_k = 0$, and $B_e x - A_e y = P_{p^*} / M_{p^*}$ yields closed-form rational expressions over $\mathbb{Q}(\{\sqrt{q}\})$ with **zero nested square roots**:
   $$K_{ek} = \operatorname{dot}_{ek} L_e - L_e^2 L_k, \qquad t_q = \frac{(\operatorname{dot}_{ek} C_e - L_e^2 C_k) M_{p^*} + \det_{ek} P_{p^*}}{K_{ek} M_{p^*}},$$
   $$x_q = \frac{L_e (B_k P_{p^*} - A_e C_k M_{p^*}) - L_k (B_e P_{p^*} - A_e C_e M_{p^*})}{K_{ek} M_{p^*}}, \qquad y_q = \frac{L_e (-A_k P_{p^*} - B_e C_k M_{p^*}) + L_k (A_e P_{p^*} + B_e C_e M_{p^*})}{K_{ek} M_{p^*}},$$
   where $\operatorname{dot}_{ek} = A_e A_k + B_e B_k$, $\det_{ek} = A_e B_k - B_e A_k$, and $L_e^2 = A_e^2 + B_e^2 \in \mathbb{D}$. Every numerator and denominator is a finite linear combination of $\sqrt{q}$ terms (at most 6 terms in `TryRoundCutHitPosition`, 5 terms for $t_q > t(p^*)$, 12 or 36 terms in `CompareCutHitTimes`), decided by `ExactInterval` + Besicovitch `RadicalSumSign` and rounded in a single world-exponent IEEE-754 rounding (preserving exact `2^k` bit-identity including $k = \pm 600$).
3. **Global subdivision and face relabeling:** Every hit arc is subdivided on both sides in exact sorted order (deduplicating exact coincident hits on opposite ridges), truncation hits are spliced into `TruncationLoops` (zero T-junctions on flat-top bevel caps), each union cycle is split along its chords into $|E_g|$ disjoint cycles matched uniquely to their input edges, and all incident arc face IDs are relabeled before the final exact self-verification gate runs.

---

## 4. Closed 3D Roof & Bevel Mesh Generation (`PolygonRoofGenerator`)

1. **Triangulation (zero Steiner points):** Bottom cap and flat top caps try exact 1-to-1 `ConstrainedDelaunayMesh2` (rejecting any snapping or Steiner insertion) with an exact Eberly visibility-bridging + ear-clipping fallback (`TryTriangulateLoopsWithExactBridging`). Simple roof faces use exact `Orient2d` ear-clipping with optimal 4-gon diagonal choice, two-phase exact diagonal flipping (Phase 1: max-min-area flips for triangles below `2e-12 * normDiag^2`; Phase 2: area-guarded exact Delaunay `InCircle` flips), and Klincsek's (1980) $O(n^3)$ globally optimal max-min-area triangulation DP for $n \le 64$.
2. **Certified internal micro-edge contraction:** On trig-constructed regular or rotated symmetric polygons, 1-ULP input rounding can split an exact simultaneous apex into ~`1e-15` micro-ridges below `MeshRobustRepair.NotCleanReason`'s `1e-12 * diag^2` heuristic floor. Step 4 contracts *only* internal-to-internal boundary arcs when the surviving vertex passes an exact `BigInteger` J3 certificate $|z - \text{Slope} \cdot d_{\perp}| \le 4 \cdot \text{Slope} \cdot \text{ulp}(\max|\text{coord}|) + 2 \cdot \text{ulp}(|z|)$ on every incident face and preserves strict positive exact 2D area.
3. **Two-tier cleanliness gate:** Direct assembly and contracted assembly require full `MeshRobustRepair.NotCleanReason(mesh, true) == ""` and positive normalized signed volume. When real `float32` STL slices contain genuine ~`1e-7` micro-ridges whose triangles have strictly positive exact 3D area (~`1e-14`) and cannot be contracted within 4 ULP without violating J3, Step 5 accepts the uncontracted mesh **only if** `(FindDefects(mesh, true) & ~DegenerateTriangles) == None`, every triangle has strictly positive normalized 3D area, and normalized signed volume is strictly positive (matching repository precedent in `MeshConvexDecomposition` and `ExactMeshPartition`).

---

## 5. Independent Judge & Planted Errors

`StraightSkeletonJudge` (`tests/geometry3Sharp.Tests/StraightSkeletonJudge.cs`) is a completely independent exact `BigInteger` (`JDyadic`/`JRat`) verifier sharing zero kernel code with `StraightSkeleton2dKernel`:

- **J1:** Every sloped face group `RoofFaceGroupBase + e` maps 1-to-1 to input edge `e`, contains edge `e` in matching orientation, and has zero missing or extra face IDs.
- **J2:** Exact `BigInteger` sum of 2D projected triangle areas of all sloped faces (plus flat top cap) equals the exact input polygon area; pairwise exact 2D triangle-interior overlap check confirms faces cover the polygon exactly once (exact 2D SAT / separating edge + interior point check).
- **J3:** Exact `BigInteger` squared-distance verification that every sloped-face vertex satisfies `z = Slope * dist_perp((x, y), line(e))` within certified single-rounding ULP bounds (and `z = 0` on bottom cap, `z = Slope * BevelWidth` on flat top).
- **J4:** Checks all mesh vertices are finite first, verifies `FindDefects(mesh, true) & ~DegenerateTriangles == None`, every triangle has strictly positive exact `JDyadic` 3D cross-product (and strictly positive exact 2D orientation on projected faces), closed 2-manifold edge and vertex fans (rejecting bowtie vertices), and strictly positive exact `JDyadic` signed volume.
- **J5:** Scaling polygon (and `BevelWidth`) by `2^-10` and `2^10` yields bit-identical topology, triangle groups, and `ScaleB`-matched vertex coordinates.
- **J6 (`J6_CollinearCut`):** Wherever two neighbouring faces share the exact same supporting line and inward direction, their common border must be perpendicular to the supporting wall (`|(hi - lo) . (V - U)| <= 8 * ulp(maxCoord) * |V - U|` in exact `JDyadic` arithmetic) and must begin at either a shared 180-degree input vertex or an exact pocket closure (`>= 2` distinct non-coplanar incident faces).

`StraightSkeletonJudgeTests` verifies 19 planted errors covering all 6 clauses (including shifted collinear-cut upper endpoints that pass J1–J3 and fail only `J6_CollinearCut`, and parallel cuts with detached lower starts).

---

## 6. Real-Data Evaluation: Thingi10K Plane Sections & Real House Outlines

Full commands, machine details, and before/after pilot speedups are recorded in [benchmarks/StraightSkeletonBenchmark/README.md](../../benchmarks/StraightSkeletonBenchmark/README.md).

### 6.1 Baseline 200-Section Thingi10K Evaluation (`#3421`)

Across **200 plane sections of 100 Thingi10K models** (`81,576` vertices total, median `252.5`, max `2,762`; `106/200` with holes up to `40` holes; `1` model `238420` with `5,353` vertices / `18` holes timed out at `90 s` before `#3441`):

- **FullRoof:** **`189/200` right (94.5%)**, **`11/200` refused (5.5%)**, **`0/200` wrong (0.0%)**.
- **Bevel(35%):** **`192/200` right (96.0%)**, **`8/200` refused (4.0%)**, **`0/200` wrong (0.0%)**.
- **`2^k` bit-identical (`<= 200` vertices):** **`82/82` (100.0%)**.
- **Refusal breakdown:** 100% of refusals (`11/11` FullRoof, `8/8` Bevel) were explicit `UndecidableEvent` refusals for distinct-edge mid-propagation 180-degree collinear merges at irrational projections (resolved in `#3451` below; slow-tail speed-up in `#3441`).

### 6.2 Post-Propagation Irrational Collinear Merges (`#3451`, Verified with Extended Judge J1–J6)

Measured on Linux x86_64 (.NET 10.0 `-c Release`) comparing `#3575` (`ee77c27`) against `#3451`, with every success verified by the extended judge `J1–J6` (`#3451` collinear refusals and `#3594` rounding refusals reported in separate columns):

| Dataset | Mode | Before Right | Before `#3451` | After Right | After `#3451` | After `#3594` | Wrong | Raw Bit-Id on Before-Right |
|---|---|---:|---:|---:|---:|---:|---:|---:|
| Cached Thingi10K (`400`: `280` tuning+reserve + `120` prior unseen) | `FullRoof` | `383/400` | `17` | **`400/400`** | `0` | `0` | `0` | **`383/383` (100%)** |
| Cached Thingi10K (`400`: `280` tuning+reserve + `120` prior unseen) | `Bevel` | `388/400` | `12` | **`400/400`** | `0` | `0` | `0` | **`383/383`** (+5 fallback->35% width) |
| Real OSM house footprints (`128` valid across `28` capitals, +`3` invalid) | `FullRoof` | `78/128` | `50` | **`128/128`** | `0` | `0` | `0` | — |
| Real OSM house footprints (`128` valid across `28` capitals, +`3` invalid) | `Bevel` | `127/128` | `1` | **`128/128`** | `0` | `0` | `0` | — |
| Pre-registered unseen Thingi10K (`100` sections, seed `0x55202612233451`) | `FullRoof` | `98/100` | `2` | **`100/100`** | `0` | `0` | `0` | **`98/98` (100%)** |
| Pre-registered unseen Thingi10K (`100` sections, seed `0x55202612233451`) | `Bevel` | `98/100` | `2` | **`100/100`** | `0` | `0` | `0` | **`98/98` (100%)** |
| Pre-registered unseen Thingi10K (all `130` from `65` models) | `FullRoof` | `124/130` | `6` | **`130/130`** | `0` | `0` | `0` | **`124/124` (100%)** |
| Pre-registered unseen Thingi10K (all `130` from `65` models) | `Bevel` | `124/130` | `6` | **`130/130`** | `0` | `0` | `0` | **`124/124` (100%)** |

- **Known 17 cases (`15` primary + `2` reserve):** `17/17` pass `FullRoof`, `Bevel(fallback)`, `Bevel(35%)`, `2^k` (including `k = -600, +600` on `442388` and `409634`), bit-identical mirrored copies (`17/17`), and all `48/48` outer start corners on `442388` (`V = 48`).
- **Pre-registered unseen `2^k` (`<= 200` vertices):** `48/48` on the first 100 sections (`64/64` across all 130).
- **Interleaved normal-polygon speed (`ee77c27` vs `#3451`, `BASE/NEW/NEW/BASE/BASE/NEW`):** `+1.48%` sum-of-medians (`-0.20%` median per outline) on the 5 slowest heavy normal outlines (`3456.01 -> 3507.14 ms`) and `-6.38%` (`-5.44%` median) on 15 medium normal outlines (`465.03 -> 435.35 ms`; combined `+0.55%`, well below the `+5%` kill threshold).
