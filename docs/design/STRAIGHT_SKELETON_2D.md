# Exact 2D Straight Skeleton and Roof / Bevel Generator

Design note, exact-arithmetic bounds, failure-mode analysis, independent judge specification, and 200-section Thingi10K evaluation for `StraightSkeleton2d` and `PolygonRoofGenerator` (tracking issue: [#3421](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/3421)).

All algorithms are implemented strictly from published academic papers and own exact-algebraic derivations. No GPL/LGPL or clean-room-restricted code (CGAL, GEOS, Triangle / Triangle.NET, Surfer / Surfer2) was read or ported.

---

## 1. Class Map

| File | Types | Role |
|---|---|---|
| `comp_geom/StraightSkeleton2dKernel.cs` | `internal static StraightSkeleton2dKernel` (`NormalizedFrame`, `RoofPlane`, `RadicalTerm`, `EventTriple`, `SplitVertexPrecomp`, `BigRat`) | Exact power-of-two + Sterbenz normalization, certified `ExactInterval` filters, cached 128-bit `ExactSqrtP128` Stage-0 exact evaluation, Besicovitch radical-sum sign decision, exact rounding, and trig-free CCW ray ordering. |
| `comp_geom/StraightSkeleton2d.cs` | `public StraightSkeleton2d`, `StraightSkeleton2dOptions`, `StraightSkeleton2dResult`, `StraightSkeleton2dStatus`, `StraightSkeleton2dNode`, `StraightSkeleton2dArc`, `StraightSkeleton2dFace` | Exact input validation, corrected event-driven SLAV wavefront engine, simultaneous multi-way clustering + CCW Cyclic Fan Rule, immediate antiparallel ridge collapse, `MaxTime` bevel truncation, deterministic global `WorkSteps` budget, and final exact face/loop verification gate. |
| `mesh_generators/PolygonRoofGenerator.cs` | `public PolygonRoofGenerator`, `PolygonRoofMode`, `PolygonRoofStatus`, `PolygonRoofResult` | Builds a closed, 2-manifold, outward-oriented, self-intersection-free `DMesh3` (`FullRoof` or `Bevel` with flat top) from `StraightSkeleton2d` using zero-Steiner exact triangulation, two-phase Lawson flips, Klincsek DP fallback, certified `<= 4*Slope*ulp + 2*ulp` micro-edge contraction, and a strict cleanliness gate. |
| `tests/geometry3Sharp.Tests/StraightSkeletonJudge.cs` | `public static StraightSkeletonJudge` | Self-contained independent exact `BigInteger` (`JDyadic`/`JRat`) oracle verifying J1–J5 without sharing any kernel code with `StraightSkeleton2dKernel`. |
| `tests/geometry3Sharp.Tests/StraightSkeletonJudgeTests.cs` | `StraightSkeletonJudgeTests` | Clean acceptance plus 17 planted-error tests proving the judge catches every violation of J1–J5. |
| `tests/geometry3Sharp.Tests/StraightSkeleton2dTests.cs` | `StraightSkeleton2dTests` | Exact kernel tests, analytical canaries, regular polygons, random reflex/orthogonal/multi-hole polygons, sub-`1e-13` perturbations, `Similarity.All2D()` + `2^k` bit-identity, `WorkSteps` budget/size series, `MaxRadicalBits` cap, reuse, determinism, and invalid-input refusals. |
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

- **Rounding (`TryRoundRadicalRatioToDouble`):** Evaluates sound `BigInteger` enclosures $[q_{\min}, q_{\max}]$ and rounds directly at the world exponent (`exp0 + exp1`, with `worldAddDy` shifted by `+exp0`) via `ExactDyadic.Quotient`, succeeding iff `RN(qMin) == RN(qMax)` (monotonicity of IEEE-754 RN guarantees single-rounding correctness with no premature underflow when `exp0 > 0` and no subnormal double-rounding when `exp0 < 0`, while preserving exact `2^k` scale bit-identity across normal outputs). Pure single-class rational ratios (`sqrt(q)` cancels) round directly without iteration. Precision exhaustion returns `RoundingFailed`.
- **Stop rules & deterministic budget (`WorkSteps`):**
  - `WorkSteps` is a Class C solver-defined work charge (Review Checklist Classes 14/16): it counts **every** priority-queue event pop (including stale, phantom, and simultaneous batch events) **plus every** active-edge probe inside `RefillSplitCache` (including initialization). Default cap `MaxWorkSteps = 0` sets `max(2_000_000, 40_000 * totalInputEdges)` (`long`). Exhausting `MaxWorkSteps` returns `BudgetExceeded` (never `Success`).
  - `MaxTime`: processes all events with exact time $t \le \text{MaxTime}$, then freezes remaining active wavefront loops at $t = \text{MaxTime}$ into `TruncationLoops`.
  - Mid-propagation 180-degree collinear merges of two fragments of the **same** input edge reunite directly into one wavefront segment (`sameEdgeMergeQueue`); merges of two **distinct** collinear input edges construct an exact dyadic vertical bisector plane whenever the along-edge projection simplifies to an exact rational $P/Q$ within the operand bit cap, and return `UndecidableEvent` at irrational projections rather than approximating.
  - Final verification gate (`BuildAndVerifyResult`) checks every face loop and truncation loop is closed, has distinct vertices and non-zero edges, strictly positive exact 2D area, zero exact 2D self-intersections (`CycleSelfCrossesExact`), and starts with its input edge before returning `Success`.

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

`StraightSkeletonJudgeTests` verifies 17 planted errors covering all 5 clauses (missing face, duplicate edge assignment, swapped face provenance, face shifted outside, gap in cover, crossing-edge overlap, nested interior overlap without edge crossings, skeleton and roof height perturbed both upward and downward, wrong flat-top height, missing flat-top cap, open boundary mesh, inverted triangle orientation, non-finite vertex, bowtie vertex, self-intersection spike, and 1-ULP `2^k` drift).

---

## 6. Real-Data Evaluation: 200 Thingi10K Plane Sections

Full commands, machine details, and before/after pilot speedups are recorded in [benchmarks/StraightSkeletonBenchmark/README.md](../../benchmarks/StraightSkeletonBenchmark/README.md).

Across **200 plane sections of 100 Thingi10K models** (`81,576` vertices total, median `252.5`, max `2,762`; `106/200` with holes up to `40` holes; `1` model `238420` with `5,353` vertices / `18` holes timed out at `90 s`):

- **FullRoof:** **`189/200` right (94.5%)**, **`11/200` refused (5.5%)**, **`0/200` wrong (0.0%)**.
- **Bevel(35%):** **`192/200` right (96.0%)**, **`8/200` refused (4.0%)**, **`0/200` wrong (0.0%)**.
- **`2^k` bit-identical (`<= 200` vertices):** **`82/82` (100.0%)**.
- **Refusal breakdown:** 100% of refusals (`11/11` FullRoof, `8/8` Bevel) are explicit `UndecidableEvent` refusals for distinct-edge mid-propagation 180-degree collinear merges at irrational projections (tracked in [#3451](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/3451); slow-tail `> 20 s` $O(r \cdot n)$ scan tracked in [#3441](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/3441)). Zero triangulation failures, zero cleanliness failures, and zero wrong skeletons occurred.
- **Warm-JIT median runtime by vertex count (`FullRoof` / `Bevel 35%`):**
  `3–16`: `5.1 / 0.9 ms` · `17–32`: `16.5 / 8.9 ms` · `33–64`: `21.2 / 9.3 ms` · `65–128`: `103.7 / 37.4 ms` · `129–256`: `190.6 / 84.5 ms` · `257–512`: `383.1 / 182.8 ms` · `513+`: `1232.4 / 730.2 ms`.
