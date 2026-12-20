# Exact Polyhedral Swept Volumes (`g3.ExactMeshSweptVolume`)

Status: **PR 1 design approved (owner 2026-12-18)** — translational swept volumes only. Rigid rotation (PR 2) and Minkowski sums on the same 2-chain cancellation engine are sequenced after PR 1 and `ConvexHull3` and remain gated below.

---

## 1. Scope & Long-Term Order (Owner Decision 2026-12-18)

1. **PR 1 (this document, proved):** Exact translational swept volume (`g3.ExactMeshSweptVolume`, equivalent to $M \oplus \text{polyline}$) via an exact positive 2-cycle with shared-wall cancellation fed into `ExactMeshBoolean`. Already serves CNC linear moves (`G01`) and dig-engine cutters without requiring a convex hull or Minkowski sum.
2. **Exact 3D convex hull (`ConvexHull3`):** Standalone exact hull built on `ExactPredicates.Orient3d`.
3. **PR 2 (gated — see §6):** 6-DOF rigid rotational sweep, only after:
   - an independent Opus exact cross-check of the rotation proof (pose containment and $w \ge 0$ at grazing strips),
   - a pre-registered declared side (outer bound inflated by sagitta vs. chord approximation with measured error), and
   - an empirical halving test verifying the $O(\Delta\theta^2)$ convergence claim.
4. **Exact 3D Minkowski sums:** Built on the same exact 2-chain cancellation engine rather than thousands of per-patch convex hulls.

The class is named `g3.ExactMeshSweptVolume` (`mesh_ops/ExactMeshSweptVolume*.cs`) so it automatically sits under the existing `mesh_ops/ExactMesh*.cs` analyzer rules in `.editorconfig` (`RS0030`, `G3E0001`–`G3E0003`, `G3E0005`, `CS1591`—no gate-file edit needed).

---

## 2. Prior Art, License & Patent Decision

**Decision (owner 2026-12-18): exact 2-cycle only. No implicit or spacetime-continuation mode.**

| Method / Source | Mechanism | Strength / Limitation | IP / License |
|---|---|---|---|
| **Sellán, Aigerman & Jacobson (SIGGRAPH 2021)**, *Swept Volumes via Spacetime Numerical Continuation* | Implicit SDF $g(x) = \min_{t} f(T(t)^{-1}x)$ traced via 4D numerical continuation and dual contouring | Handles smooth organic trajectories; grid-aliased (loses flat CNC faces and sharp creases), optimization local minima | **Not used:** public release notes a pending US patent filed in 2021 by Adobe Inc. |
| **Campen & Kobbelt (SGP 2010)**, *Polygonal Boundary Evaluation of Minkowski Sums and Swept Volumes* | Superset facets (VF/FV/EE), local coveredness culling, localized octree-BSP outer-boundary extraction | Exact for translational sweeps and Minkowski sums, crisp edges; outer-boundary flood fill omits internal voids unless given witness points | Paper only (Boost-safe) |
| **Weld & Leu (1990)**; **Abrams & Allen (2000)** | Boundary of a swept solid is contained in the sweep of its boundary ($\partial(M \otimes \tau) \subseteq \partial M \otimes \tau$) | Exact basis for outward-swept prisms and grazing splits; Abrams & Allen reported floating-point arrangement failures | Papers only (Boost-safe) |
| **Zhou et al. (SIGGRAPH 2016)**; **Cao et al. (arXiv:2412.15564 / SIGGRAPH 2026)** | Per-element positive solid polyhedra + exact 2-chain cancellation + exact winding-number arrangement ($w > 0$) | Resolves arbitrary self-intersections **and preserves all internal voids** with zero grid aliasing | Existing foundation in `ExactMeshBoolean` and `MeshMiteredOffset` |

---

## 3. Exact Translational Swept Volume Theorem & Proof (PR 1)

### 3.1 Setup

Let $M \subset \mathbb{R}^3$ be a closed, consistently outward-oriented polyhedron (so its exact winding number satisfies $w_M(x) \in \{0, 1\}$ everywhere off $\partial M$; possibly non-convex, arbitrary genus, and with internal cavities). Let $p_0, p_1, \dots, p_N \in \mathbb{R}^3$ be consecutive distinct waypoints defining the piecewise-linear translational path $\gamma = \bigcup_{k=0}^{N-1} [p_k, p_{k+1}]$.

Define the exact translational swept volume as:
$$SV(M, \gamma) = \bigcup_{k=0}^{N-1} \bigcup_{t \in [0, 1]} \bigl(M + (1 - t) p_k + t p_{k+1}\bigr) = M \oplus \gamma.$$

Write $M_k = M + p_k$, and for each segment $k$ let $d_k = p_{k+1} - p_k$. For each oriented triangle $f = (a, b, c)$ of $M$, let $f_k = f + p_k$ and $f_{k+1} = f + p_{k+1}$, and let $P_k(f)$ be the swept triangular prism $\operatorname{conv}(f_k \cup f_{k+1})$.

### 3.2 Exact Decomposition into Positively Oriented Tetrahedra

Fix a global canonical vertex numbering on $M$ (via lexicographic `(x, y, z)` sorting, matching `MeshCanonicalOrder`). For any triangle $f$ of $M$, sort its three vertex indices as $u < v < w$ and let $\text{even} \in \{\text{true}, \text{false}\}$ indicate whether $(u, v, w)$ is an even permutation of the outward-oriented triple $(a, b, c)$.

Every quad side wall between an edge $(i, j)$ ($i < j$) at step $k$ and step $k+1$ uses the canonical diagonal $(i_k, j_{k+1})$. Because the diagonal depends only on the ordered pair $(i, j)$ of canonical vertex indices, any two triangles sharing edge $(i, j)$ share the exact same two wall triangles with opposite orientations.

Partition the prism $P_k(f)$ along those canonical diagonals into three tetrahedra:

- **When `even == true`** (outward base $(u_0, v_0, w_0)$, outward top $(u_1, v_1, w_1)$):
  - $T_1 = (u_0, v_0, w_0, w_1)$
  - $T_2 = (u_0, v_0, w_1, v_1)$
  - $T_3 = (u_0, v_1, w_1, u_1)$
- **When `even == false`** (outward base $(u_0, w_0, v_0)$, outward top $(u_1, w_1, v_1)$):
  - $T_1 = (u_0, w_0, v_0, w_1)$
  - $T_2 = (u_0, w_1, v_0, v_1)$
  - $T_3 = (u_0, w_1, v_1, u_1)$

**Pure-translation collinearity property:** Under exact arithmetic, $u_1 - u_0 = v_1 - v_0 = w_1 - w_0 = d_k$, so all three tetrahedra have the exact same signed volume:
$$6 \operatorname{Vol}(T_1) = 6 \operatorname{Vol}(T_2) = 6 \operatorname{Vol}(T_3) = \bigl((b_0 - a_0) \times (c_0 - a_0)\bigr) \cdot d_k = 2 \operatorname{Vol}(P_k(f)).$$

### 3.3 Realized Floating-Point Coordinates & 3-Tet Positivity Guard

In IEEE-754 double arithmetic, computing realized pose vertices $u_k = \operatorname{fl}(u + p_k)$ can introduce up to $0.5\text{ ulp}$ of shear per coordinate between $u_1 - u_0$, $v_1 - v_0$, and $w_1 - w_0$. If the prism is evaluated on the *realized* pose vertices (the exact vertices passed into `ExactMeshArrangement`):

- **Fast path:** If `Orient3d(T_1) > 0 && Orient3d(T_2) > 0 && Orient3d(T_3) > 0`, all three tetrahedra are strictly positively oriented and share their two internal diagonal faces with opposite orientations. Their internal diagonals cancel algebraically, so the union of their 12 faces equals the **8 outer faces** of the prism $P_k(f)$ with winding number $w_{P_k(f)} \in \{0, 1\}$ everywhere (never negative).
- **1-ULP grazing shear fallback:** If some $T_j$ has `Orient3d(T_j) <= 0` while another has `Orient3d(T_i) > 0`, emit the 4 outward faces $(p, r, q), (p, q, s), (q, r, s), (r, p, s)$ of **only** the individual tetrahedra $T_j$ with `Orient3d(T_j) > 0`. Zero-volume and inverted tetrahedra are never emitted.
- **Trailing faces:** If all three tetrahedra have `Orient3d(T_j) <= 0`, emit nothing for $f$ at step $k$.

**Short rounded-case proof (realized IEEE-754 pose vertices):** For each face $f$ at step $k$, the 3-tet sum $T_1(f) + T_2(f) + T_3(f)$ equals the prism 3-chain on the realized double pose vertices $M_k$ and $M_{k+1}$. Summing over all faces $f$ of $M$, every shared side-wall quad $(i_k, j_k, j_{k+1}, i_{k+1})$ uses the canonical diagonal $(i_k, j_{k+1})$ determined solely by canonical vertex indices $i < j$; because $M$ is winding-closed (`IsWindingClosed`), every directed edge $(i, j)$ is balanced by $(j, i)$, so all side walls cancel identically by exact position, leaving:
$$\sum_f \bigl(T_1(f) + T_2(f) + T_3(f)\bigr) = [M_{k+1}] - [M_k].$$
Emitting exactly the strictly positive tetrahedra ($\text{Orient3d}(T_j) > 0$) therefore yields the step chain:
$$C_k = [M_k] + \sum_{T_j > 0} [T_j] = [M_{k+1}] + \sum_{T_j \le 0} \bigl(-[T_j]\bigr).$$
Because every $[T_j]$ with $T_j > 0$ has $w \in \{0, 1\}$ and every $-[T_j]$ with $T_j \le 0$ has $w \in \{0, 1\}$ (zero when degenerate, $+1$ inside the negated inverted tetrahedron), both equalities give $w(C_k) \ge \max(w(M_k), w(M_{k+1}))$ everywhere off $\partial C_k$. By induction over $k = 0, \dots, N-1$, the full multi-step cycle satisfies $w(C) \ge \max_k w(M_k)$ on the realized rounded pose vertices.

Non-negativity ($w(C) \ge 0$) additionally requires every realized rounded pose to satisfy $w(M_k) \ge 0$: this holds for exact translations (or non-inverted poses), whereas coordinate-wise rounding of a thin tool does not guarantee $w(M_k) \ge 0$ in general. `ExactMeshBoolean` runs with `Orientation = OrientationModes.Refuse`, so any negative cell fails loudly instead of silently producing inverted geometry.

*(Note on `even == true` vs `even == false` shared internal faces: for `even == true`, $T_1 \cap T_2 = (u_0, v_0, w_1)$ appears as $(u_0, v_0, w_1)$ in $T_1$ and $(u_0, w_1, v_0)$ in $T_2$; $T_2 \cap T_3 = (u_0, v_1, w_1)$ appears as $(u_0, v_1, w_1)$ in $T_2$ and $(u_0, w_1, v_1)$ in $T_3$. For `even == false`, `EmitTet(u0, w0, v0, w1)` emits $(v_0, u_0, w_1) \equiv (u_0, w_1, v_0)$ and `EmitTet(u0, w1, v0, v1)` emits $(u_0, v_0, w_1)$; $T_2 \cap T_3 = (u_0, v_1, w_1)$ appears as $(u_0, w_1, v_1)$ in $T_2$ and $(u_0, v_1, w_1)$ in $T_3$. Both match the exact 8 outer faces listed in the implementation.)*

### 3.4 Theorem (Single-2-Cycle Correctness & Void Preservation)

Let $F^+_k$ be the faces of $M$ contributing a positive prism (or positive tet subset) at step $k$, and let $S_k = M_k \cup \bigcup_{f \in F^+_k} P_k(f)$ (where $P_k(f)$ denotes the union of the emitted strictly positive tetrahedra for $f$). Define the 3-chain:
$$C = [M_0] + \sum_{k=0}^{N-1} \sum_{f \in F^+_k} [P_k(f)].$$

**Claim.** For exact translations (where $u_1 - u_0 = d_k$ exactly), $M_{k+1} \subseteq S_k$ for every $k = 0, \dots, N-1$, and $S_k = M_k \oplus [0, d_k]$. Consequently, at every point $x \notin \operatorname{supp}(\partial C)$:

1. **Non-negativity:** $w_{\partial C}(x) = w_{M_0}(x) + \sum_{k=0}^{N-1} \sum_{f \in F^+_k} w_{P_k(f)}(x) \in \mathbb{Z}_{\ge 0}$.
2. **Exact occupancy:** $w_{\partial C}(x) > 0 \iff x \in \bigcup_{k=0}^{N-1} S_k = SV(M, \gamma)$.
3. **Exact void preservation:** Any enclosed void (such as the central hole of a closed box loop, or an internal cavity of a hollow tool moved less than the cavity width) lies outside every $M_0$ and every $P_k(f)$, so $w_{\partial C}(x) = 0$ there and the void boundary is extracted exactly.

**Proof.**

- *($M_k \oplus [0, d_k] = S_k$):* Clearly $M_k \subseteq S_k$ and each point $q + t d_k$ of a forward-facing triangle $f \in F^+_k$ ($t \in [0, 1]$) lies in $P_k(f)$, so $P_k(f) \subseteq M_k \oplus [0, d_k]$ since $f \subseteq M_k$. Conversely, let $y \in M_k \oplus [0, d_k]$ with $y \notin M_k$. Consider the ray $r(t) = y - t d_k$ for $t \in [0, 1]$. At $t = 0$, $r(0) = y \notin M_k$; since $y \in M_k \oplus [0, d_k]$, there exists $t^* \in (0, 1]$ with $r(t^*) \in M_k$. Let $t_0 = \inf \{t \in (0, 1] : r(t) \in M_k\}$. Because $M_k$ is closed and $r(t) \notin M_k$ for $t < t_0$, the entry point $q = r(t_0)$ lies on $\partial M_k$ where the ray enters $M_k$ along $-d_k$. Any face $f \ni q$ entered from outside along $-d_k$ satisfies $n_f \cdot (-d_k) < 0$, i.e., $n_f \cdot d_k > 0$, so $f \in F^+_k$ and $y = q + t_0 d_k \in P_k(f) \subseteq S_k$. (For a boundary ray grazing a crease or vertex, the point $y$ lies in the closure $\overline{\bigcup_{f \in F^+_k} P_k(f)}$ because $M_k$ is a closed regular solid.) In particular, setting $t = 1$ gives $M_{k+1} \subseteq S_k$.
- *(Non-negativity):* $M_0$ has $w_{M_0} \in \{0, 1\}$, and every emitted primitive $P_k(f)$ (or individual positive tet $T_j$) is a closed strictly positively oriented solid with $w \in \{0, 1\}$. By linearity of winding numbers on 2-cycles (Jacobson et al. 2013; Zhou et al. 2016), $w_{\partial C}(x)$ is a sum of terms in $\{0, 1\}$, hence in $\mathbb{Z}_{\ge 0}$.
- *(Exact occupancy):* If $w_{\partial C}(x) > 0$, then either $x \in M_0 \subseteq S_0$ or $x \in P_k(f) \subseteq S_k$ for some $k, f$. Conversely, suppose $x \in \bigcup_{k=0}^{N-1} S_k$ and let $k^* = \min \{k : x \in S_k\}$. If $k^* = 0$, either $x \in M_0$ (so $w_{M_0}(x) = 1$) or $x \in P_0(f)$ for some $f$ (so $w_{P_0(f)}(x) = 1$). If $k^* > 0$, then $x \notin S_{k^*-1}$. Since $M_{k^*} \subseteq S_{k^*-1}$, we have $x \notin M_{k^*}$, so $x \in S_{k^*} \setminus M_{k^*} \subseteq \bigcup_{f \in F^+_{k^*}} P_{k^*}(f)$. Thus some $w_{P_{k^*}(f)}(x) = 1$, and by non-negativity $w_{\partial C}(x) \ge 1$.
- *(Algebraic cancellation invariance):* Removing any pair of triangles $(+t, -t)$ with bit-identical vertex coordinates and opposite orientation contributes $+w_t(x) - w_t(x) = 0$ identically to $w_{\partial C}(x)$ everywhere. Between adjacent forward faces sharing edge $(i, j)$, the canonical side wall quads cancel bit-for-bit; between consecutive steps $k-1$ and $k$ when $f \in F^+_{k-1} \cap F^+_k$, the top cap $+f_k$ of $P_{k-1}(f)$ cancels the bottom cap $-f_k$ of $P_k(f)$ bit-for-bit; and at $k = 0$, $+f_0$ of $M_0$ cancels $-f_0$ of $P_0(f)$. Only $\partial C$'s uncancelled 2-cycle enters `ExactMeshArrangement`. $\square$

### 3.5 Note on Self-Overlapping Positive Tools

If the caller passes a multi-body tool whose shells overlap ($w_M(x) \ge 2$ somewhere), `ExactMeshSweptVolume` first detects `WindingOutsideZeroOneOfInput[0]` in the single-mesh pre-check and resolves the tool once via `ExactMeshBoolean` (`Union`) so $w_M \in \{0, 1\}$ before generating prisms. This avoids spurious internal faces on overlapping shank/flute primitives. Note that `count_inside_out` samples one triangle per connected component, so a single self-intersecting closed component that has $w = 0$ outside its sampled triangle but a negative-winding ($w = -1$) lobe elsewhere is resolved by `w > 0` (dropping the negative lobe) rather than refused as `InsideOut`.

---

## 4. Normalization, Determinism & Direct Boolean Integration

### 4.1 Per-Axis Exact Work Frame

To satisfy exact $2^k$ scale invariance and handle UTM coordinates ($\sim 6 \times 10^6\text{ m}$):

- Compute per-axis exact origin `originTool` on welded tool vertices and `originPath` on deduplicated waypoints using Knuth TwoDiff (`ExactOriginAxis`, matching `MeshMiteredOffset`): shift axis $c$ by the bounding-box midpoint iff `fl(v[c] - mid) == v[c] - mid` is IEEE-754 exact for every coordinate on that axis, else `0`.
- Compute `combinedExtent` from the Minkowski sum of the centered tool and path AABBs, derive power-of-two `scaleExp`, and scale both tool vertices and waypoints by `ExactPoint3.ScaleB(..., -scaleExp)`.
- Canonicalize tool vertex and triangle order (lexicographic `(x, y, z)`, cyclic-min-vertex rotation, lexicographic triangle sort) matching `MeshCanonicalOrder` so vertex/triangle permutations give bit-identical results.
- Unscale after `ExactMeshBoolean`. When `originTool + originPath != 0` (e.g., UTM), record pre-unscale point IDs, unscale to world coordinates, verify `MeshRobustRepair.NotCleanReason` (shifting into `[2^-100, 2^100]` if needed), and run a strict `MeshRoundingRepair` pass (with `MaxDisplacement` capped relative to the tool diagonal) if unscaling created a new false contact or sliver.

### 4.2 Direct Unrounded Subtraction (CNC & Dig Engine)

`BuildExactSweepCycle()` constructs the cancelled winding-closed 2-cycle directly on realized world vertices `vWorld[i] + p_k` (using rolling $O(V)$ pose buffers and the same `Orient3d > 0` 3-tet check on those world vertices, guaranteeing zero unscale inversion; empty or collapsed cycles are refused). `ToExactMesh()` wraps it in `ExactMesh.FromDMesh(cycle)`.

A CNC simulator or chunked dig engine can then compute `new ExactMeshBoolean(workpieceOrChunk, cycle, Operations.Difference)` (or `workpiece.Difference(sweptExact).Round()`):
- One arrangement and one final rounding instead of rounding the swept volume and then subtracting it.
- `ExactMeshBoolean`'s existing outside-`MeshA` cull automatically discards sweep faces disjoint from the target chunk.

---

## 5. Batched Merge Tree for Long Trajectories

For short trajectories (`BatchSegments == 0 || SegmentCount <= BatchSegments`), the whole cancelled 2-cycle runs in a single `ExactMeshBoolean` call (empty second mesh keeps `CellGraphMinMeshes = 2` active, matching `MeshMiteredOffset`).

For longer trajectories (`SegmentCount > BatchSegments`, default `BatchSegments = 16`), contiguous chunks of `BatchSegments` segments each emit their own independent closed 2-cycle starting with $[M_{k_0}]$, resolve via `ExactMeshBoolean` (with `ExactPlanarSimplify` collapsing coplanar CNC floors and walls immediately), and merge in a deterministic balanced binary tree (contiguous chunk ranges always share a pose, so every merge invokes `ExactMeshBoolean.Union`).

`MaxPieces` is forwarded per `ExactMeshBoolean` call (not cumulative across chunks/merges; in `BuildExactSweepCycle()`, it applies only to tool pre-check and resolve). `MaxCycleEntries` caps raw triangle entries per sweep 2-cycle before cancellation (`0` = unlimited; returning `SweepStatus.BudgetExceeded`). In batched `Compute()`, `MaxCycleEntries` applies per chunk and all chunk solids stay resident until merged, so normal CLI `sweep` runs (up to 50k waypoints) are bounded by timeout rather than `MaxCycleEntries`. `g3cli sweep` sets a default cap for both sweep and `--subtract` modes.

---

## 6. Open / Gated Design — 6-DOF Rigid Rotation (PR 2, UNPROVEN)

> **Status: UNPROVEN / GATED.** Do **not** write rotation code until an independent Opus exact cross-check of the rotation proof passes, the declared side is pre-registered, and the empirical halving test is recorded.

The proof in §3.4 holds **strictly for pure translations**. For rigid motions $T(t) = (R(t), p(t)) \in SE(3)$ with $R(t_k) \neq R(t_{k+1})$, two properties remain unproven and require the pre-PR 2 cross-check:

1. **Pose containment ($M_{k+1} \subseteq S_k$):** Under rotation, a face $f$ can graze (change sign of `Orient3d(a0, b0, c0, p1)` across $f$) or twist into a ruled patch where the straight-line chord between $v_k$ and $v_{k+1}$ does not contain the continuous arc $T(t)(v)$. Including $[M_{k+1}]$ on grazing steps and splitting faces along the zero-flux crossing plus using exact 6-vertex hulls (`ConvexHull3`) at grazing strips must be proved watertight with $w_{\partial C} \ge 0$ everywhere—never negative winding.
2. **Declared side (owner feedback 2026-12-18):** Chord prisms between sampled poses cut *inside* the outward-bulging circular arc of a rotating point, so an uninflated chord sweep can **miss material**—unacceptable for CNC gouge checking, dig accounting, and collision clearance. Before PR 2, pre-register whether v1 rotation is:
   - a **conservative outer bound** (inflated by the exact sagitta bound $R_{\max}(1 - \cos(\Delta\theta / 2))$ + AABB midpoint deviation bound), or
   - a **chord approximation** with a stated, measured two-sided error bound.
3. **Convergence rate:** Measure the claimed $O(\Delta\theta^2)$ convergence with an empirical halving test before PR 2 rather than asserting it.
4. **Kinematics note (owner feedback 2026-12-18):** `Screw` (ScLERP) is the planned default interpolation for `FromFrames`, because a single revolute hinge is an exact screw motion. However, the lignite bucket wheel on a slewing **and** pitching boom is a composition of multiple articulated rotations, **not** a single screw motion, so it must be supplied through `FromCurve(Func<double, Frame3d>)`.

---

## 7. Real-Data Verdict Gate

Procedural shapes (boxes, L-brackets, U-channels, hollow boxes, figure-8 loops) are unit-test canaries only. The PR 1 translational real-data verdict is pre-registered on issue #3083 (with explicit canary, oracles, and kill rule):

- real CAD/mesh cutters from Thingi10K (`benchmarks/RealDataModulesThingi`, module `sweep`) swept along multi-segment self-overlapping paths, and
- the real Bagger 288 bucket-wheel translational hub trajectory derived from `ExcavatorWheelKinematics` (standalone sweep and direct unrounded terrain-block subtraction; `demos/LigniteDesktop` stays untouched until a separate demo PR after PR 2 rotation lands).

---

## 8. Acceptance Criteria (PR 1 — Translational)

- Every `SweepStatus.Success` result with `SafeRounding = true` passes `MeshRobustRepair.NotCleanReason(result, checkSelfIntersections: true)` (empty or pure touching contacts verified free of crossings).
- Zero disagreements against the independent exact inverse-polyline segment-vs-solid oracle in `ExactMeshSweptVolumeTests` across interior, exterior, self-overlap, and void probes (oracle self-checks against deliberately broken meshes).
- Exact analytical volumes match within `SafeRounding` drift on boxes, closed loops, and hollow cavities.
- `Similarity.All()`: $2^{-10}$ and $2^{10}$ scales match `Identity` bit for bit; UTM (both tool-at-UTM and path-at-UTM), rotated, and millimetre/kilometre frames stay clean and agree within `DistanceResolution`.
- Permutation invariance (`Invariance.Permuted`), reused-instance equality (including after a failed call), determinism across repeated runs, mid-run cancellation, and `MaxPieces` boundary (`P` succeeds, `P - 1` returns `BudgetExceeded`).
