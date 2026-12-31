# Exact Polyhedral Swept Volumes — PR 2: 6-DOF Rigid Rotation Design & Proof Note

> **Superseded, never built.** The library's sweep of a turning tool is described in [SWEPT_VOLUME_ALGORITHM.md](../../algorithms/SWEPT_VOLUME_ALGORITHM.md).

Status: **Review `#6441984960` fixes complete — `A1`, `A2`, `B4` passed (+ both proof rigor nits fixed); `B3` updated with post-`intersections.pairs` hook (`C1`), `Model B` time-budget check with margin `m = 1.65` (`C3`), pre-registered refusal band + non-vacuity floor + small-tool stratum (`C2`), and minor nits.** Ready for final delta check and merge. Pre-registration issue: `#3128` (synced at this revision). Do **not** write PR 2 rotation code until PR `#3093` is signed off and merged.

Companion to [SWEPT_VOLUME.md](SWEPT_VOLUME.md) (PR 1 translational `ExactMeshSweptVolume`, merged via `#3088`). Uses `g3.ConvexHull3` (merged via `#3087`).

Reproducible scripts (stdlib only): [`swept_volume_rotation_checks.py`](swept_volume_rotation_checks.py) (`python3 -I docs/internal/design/swept_volume_rotation_checks.py`) and runner step-0 [`swept_volume_rotation_adapt200.py`](swept_volume_rotation_adapt200.py).

---

## 1. Scope, API & Kinematics

**Exact 2-cycle only (owner decision 2026-12-18):** No implicit SDF or spacetime-continuation mode.

Planned API extensions on `g3.ExactMeshSweptVolume`:

- `FromFrames(DMesh3 tool, IReadOnlyList<Frame3d> frames, RotationMode mode = RotationMode.OuterBound, ...)` — interpolates consecutive frames with **shortest-arc constant-speed screw motion (ScLERP)** by default (single revolute hinge). Because `q` and `-q` represent the same rotation in `SO(3)`, PR 2 canonicalizes the relative quaternion `q_rel = fl(conj(q_k) * q_{k+1})` to `w >= 0` (`Δθ ∈ (0, π)`); raw `q_rel.w < 0` is canonicalized, **not** refused (**Opus pt 2**). Callers needing a rotation `>= π` must subdivide it into steps `< π`. Ambiguous half-turn `Δθ = π` (`!(w- > 0)` or `!(dtheta+ < π)`) is **refused** (**R6**).
- `FromCurve(DMesh3 tool, Func<double, Frame3d> curve, double t0, double t1, double maxDeviation, Func<double, double, double> accelBound, ...)` — evaluates arbitrary articulated motions. **Required for the lignite Bagger 288 bucket wheel**, because a slewing **and** pitching boom is two revolute joints (and wheel spin is a **third** rotation — **R7**).
- **Declared-motion contract (R7):** On the real returned `DMesh3` (with depth-summed union-tree rounding padding, §4.3.1), `OuterBound` encloses the **declared interpolated motion** (`ScLERP` for `FromFrames`, caller curve for `FromCurve`), **not** an unmodeled machine controller. A 5-axis CNC interpolates linearly in joint space (not ScLERP), so `FromFrames` is **not** gouge-safe for it — pass its exact joint-interpolated `FromCurve`.
- `FromCurve` caller contract (**R7**): `accelBound(ta, tb)` must return a certified upper bound on $\sup_{\tau \in [t_a, t_b]} \sup_{q \in M} \|\ddot{T}(\tau)(q)\|_2$ (by convexity and affinity, achieved at the vertices of $M$), and steps must be split at every $C^2$ kink (no kinks inside `[t_k, t_{k+1}]`).
- `RotationMode` enum (pre-registered declared side; see §2): `OuterBound` (**default**) and `ChordApprox` (opt-in).

---

## 2. Pre-Registered Declared Side

| Mode | Side relative to declared sweep $SV(M, T)$ | Guarantee | Intended use |
|---|---|---|---|
| `OuterBound` (default) | **Strict superset on the real returned `DMesh3`** ($SV(M, T) \subseteq \text{out}_{\text{DMesh3}}$), multi-chunk safe | Zero-miss via depth-summed rounding/repair hull padding $\delta_{\text{tree}}$ (§4.3.1); requires `RemovedComponents == 0` at every node. Excess bounded per §5.4 | CNC gouge checking (exact machine curve), dig accounting, collision clearance |
| `ChordApprox` (opt-in) | **Two-sided approximation** (cuts inside arcs **and** slanted edges) | Sampled-pose containment only ($w(C) \ge \max_k w(\hat{M}_k)$); **no bound on missing material** (**R1**) | Visualization, fast previews, parity benchmarks |

**Real-output rounding/repair padding (Finding A, `#6439546806`):** In PR 1 (`Builder.cs:654-707`), `merge_chunk_range` runs `ExactMeshBoolean` with `SafeRounding = true` and `StrictRounding = true` (`UlpFactor = 0`, `AbsoluteTolerance = 0`, `MaxDisplacement = RoundingMaxDisplacement = 1e-5` at `ExactMeshBoolean.cs:1479-1480`) at every leaf and internal node before feeding its parent. Therefore the root's rounded `DMesh3` reflects up to $h = 1 + \lceil\log_2 C\rceil$ rounding+repair stages plus world-unscale repair (`Builder.cs:494-530`).

PR 2 **pads every hull in `OuterBound` by the union-tree depth bound $\delta_{\text{tree}}$** (§4.3.1) and checks `op.Rounding.RemovedComponents == 0` and `MaxDrift <= δ_node` at every node (failing loudly if violated). That keeps chunking and memory limits intact and makes **`H1`/`H2` cover the real returned `DMesh3` on both single- and multi-chunk calls**.

For exact pre-repair diagnostics only (e.g., Canary 1's `O(Δθ²)` rate without the `1e-5` repair floor), PR 2 exposes an opt-in diagnostic path setting `SafeRounding = false` + `ComputeExactVertices = true` and returning `ExactMeshBoolean.ResultExactVertices` (`ExactMeshBoolean.cs:633-643`; note that with `SafeRounding = true`, `ResultExactVertices` holds pre-repair entries only).

**Unpadded end-to-end drift bound (opt-out):** If a caller disables $\delta_{\text{tree}}$ padding, the returned `DMesh3` can shift inward or outward by up to $h\cdot\delta_{\text{node}} + \delta_{\text{world}}$ (assuming `RemovedComponents == 0`; §4.3.1 gives both terms explicitly).

**Mandatory API doc warning for `ChordApprox` (R1):** *`ChordApprox` has **no** bound on missing material and can miss or add up to $\sim R$ on large steps; on slanted silhouette edges it cuts inside at first order $O(\Delta\theta)$, not the sagitta. Never use `ChordApprox` for CNC gouge checking, dig/volume accounting, or collision clearance.*

---

## 3. Theorem A — Exact 3-Tet Identity & Grazing Strips (`ChordApprox`)

Let $M$ be a closed, winding-closed triangle mesh (`ExactMeshBoolean.IsWindingClosed(M)`). Let $\hat{M}_k$ and $\hat{M}_{k+1}$ be two consecutive realized double-precision poses ($\hat{u}_k = \operatorname{fl}(T_k(u))$). Use the global canonical vertex ordering $u < v < w$ and 3-tet decomposition $T_1(f), T_2(f), T_3(f)$ from [SWEPT_VOLUME.md](SWEPT_VOLUME.md) §3.2.

1. **Exact side-wall cancellation:** Every shared wall quad $(i_k, j_k, j_{k+1}, i_{k+1})$ picks diagonal $(i_k, j_{k+1})$ from canonical indices $i < j$ alone. Since $M$ is winding-closed, every directed edge $(i, j)$ is balanced by $(j, i)$, so all side walls cancel bit-for-bit even with rounding shear or coincident on-axis vertices:
   $$\sum_{f \in M} \bigl(T_1(f) + T_2(f) + T_3(f)\bigr) = [\hat{M}_{k+1}] - [\hat{M}_k].$$
2. **Multi-step combination & pose containment (R5):**
   $$C^{\text{chord}} = [\hat{M}_0] + \sum_{k=0}^{N-1} \sum_{f \in M} \sum_{\substack{j \in \{1,2,3\} \\ \text{Orient3d}(T_j(f)) > 0}} [T_j(f)].$$
   Per step, $C_k = [\hat{M}_k] + \sum_{T_j > 0} [T_j] = [\hat{M}_{k+1}] + \sum_{T_j \le 0}(-[T_j])$, so $w(C_k) \ge \max(w(\hat{M}_k), w(\hat{M}_{k+1}))$ and by induction $w(C^{\text{chord}}) \ge \max_k w(\hat{M}_k)$ off $\partial C^{\text{chord}}$, including grazing strips.
3. **Negative-pocket masking guard (R4):** Coordinate-wise rounding of a thin tool can create a negative-winding pocket ($w(\hat{M}_k) = -1$) that later $+1$ tetrahedra cancel to `0`, silently hiding it from `OrientationModes.Refuse`. Therefore `ChordApprox` must run an **exact precheck on every realized pose $\hat{M}_k$** verifying $w(\hat{M}_k) \in \{0, 1\}$ everywhere (refuse if violated).
4. **No convexity spikes:** Every vertex of $T_j(f)$ lies in $\{u_k, v_k, w_k, u_{k+1}, v_{k+1}, w_{k+1}\}$, so $T_j(f) \subseteq \operatorname{conv}(f_k \cup f_{k+1})$.

**Exact rational check (`swept_volume_rotation_checks.py`):** unit cube `[-0.5, 0.5]^3` rotated around Z (axis inside cube):

| rotation step | uncancelled tris | mixed-sign faces | `sum_pos` | `sum_neg` |
|---|---:|---:|---:|---:|
| `90°` around Z | `0` | `7 / 12` | `1.6667` | `-1.6667` |
| `150°` around Z + shift | `0` | `12 / 12` | `2.5815` | `-2.5815` |
| `179°` around Z | `0` | `8 / 12` | `2.0115` | `-2.0115` |

**Why `ChordApprox` cuts inside at $O(\Delta\theta)$, not sagitta (R1):** On slanted edge `a0 = (1, -0.5, 0) → b0 = (1, 0.5, 1)` rotated around Z (`r_max = sqrt(1.25)`), the mid-step distance from the bilinear midpoint to the diagonal plane `(a0, b0, b1)` shrinks by `~2x` per halving while sagitta shrinks by `~4x`:

| `dtheta` | `mid_gap` | `sag(r_max)` | `mid_gap / sag` |
|---:|---:|---:|---:|
| `22.5000°` | `7.438e-2` | `2.148e-2` | **`3.46x`** |
| `11.2500°` | `3.869e-2` | `5.384e-3` | **`7.19x`** |
| `5.6250°` | `1.970e-2` | `1.347e-3` | **`14.63x`** |
| `2.8125°` | `9.937e-3` | `3.367e-4` | **`29.51x`** |

*(The ratio grows by `2x` per halving without bound; with `r = 1.0` instead of `r_max`, the factor is `~1.12x` larger.)*

---

## 4. Theorem B — Certified Conservative Outer Bound (`OuterBound`)

Let $T : [t_0, t_N] \to SE(3)$ be a continuous rigid motion ($C^2$ on each step $[t_k, t_{k+1}]$) with exact pose $M(t) = T(t)(M)$ and realized double-precision endpoint poses $\hat{u}_k = \operatorname{fl}(T(t_k)(u))$.

### 4.1 Per-Face Inflated Hull & Directed Outward Rounding (R2, R3)

For each triangle $f = \triangle(a, b, c) \in M$ and step $k$, let $\varepsilon_k(f) \ge 0$ be an **upward-rounded** upper bound on the time-matched curve-to-chord deviation (with explicit margins for $\Delta\theta$ and axis rounding; **R2**), and let $\eta_k(f) \ge 0$ be an **upward-rounded** bound on $\|\hat{T}_s(v) - T(t_s)(v)\|_\infty$ ($s \in \{k, k+1\}$; **R3**).

Set $\varepsilon_{\text{tot}}(f) = \operatorname{nextUp}(\varepsilon_k(f) + \eta_k(f))$ (using IEEE-754 `Math.BitIncrement` / `Math.BitDecrement` at **every** arithmetic operation in the bound). Define the $L_\infty$-padded hull via `g3.ConvexHull3`:
$$\widetilde{H}_k(f) = \operatorname{conv}\Bigl(\bigl\{\operatorname{roundOut}(v_s, \pm \varepsilon_{\text{tot}}(f)) : v \in f,\ s \in \{k, k+1\}\bigr\}\Bigr),$$
where per axis $c$, the `−` corner is `Math.BitDecrement(v_s[c] - eps_tot)` and the `+` corner is `Math.BitIncrement(v_s[c] + eps_tot)` (**48 corners**, `6 × 8`). Because round-to-nearest (`<= 0.5 ulp`) plus `BitDecrement`/`BitIncrement` (`<= 1 ulp`) pushes each corner outward by at most `1.5 ulp`, define the outward corner-rounding slack:
$$\eta_{\text{corner}}(f) = \operatorname{roundUp}\!\left(2\,\max_{s \in \{k, k+1\},\, v \in f,\, c} \operatorname{ulp}\bigl(|v_s[c]| + \varepsilon_{\text{tot}}(f)\bigr)\right),$$
where $\operatorname{ulp}(y) = \text{Math.BitIncrement}(y) - y$ (handles subnormals and powers of 2; requires $\operatorname{fl}(|v_s[c]| + \varepsilon_{\text{tot}}(f)) < \text{Double.MaxValue}$, failing loudly on non-finite).

**Rounding option (b) removed (R3):** Adding `1 ulp` of `max(|v_k|, |v_{k+1}|)` is **unsound** when $\varepsilon \gg |v|$. Counterexample verified by `swept_volume_rotation_checks.py`: `v = 1e-10, eps = 0.1` gives `1 ulp(|v|) = 1.292e-26 < add_err = 5.604e-18`. **Only directed outward rounding (`BitDecrement` / `BitIncrement` of the round-to-nearest result) is permitted.**

### 4.2 Forward Derivation of Pose Rounding Error $\eta_k(f)$ (R3)

For $T(v) = Rv + p$ with unit quaternion $q = (w, x, y, z)$:

1. **Quaternion normalization (F2):** Refuse zero/non-finite `q`. Enclose $\|\hat{q}\|_2^2$ in an **outward-rounded interval** $[lo, hi]$ (accumulating `roundDown(q[i]^2)` / `roundUp(q[i]^2)` with directed rounding, or exact/double-word sum) and set $\delta_n = \max(0, \operatorname{roundUp}(1 - lo), \operatorname{roundUp}(hi - 1))$ — **never** `BitIncrement(Abs(fl(normSq) - 1))`, which underestimates on `(1, 2^-27, 0, 0)`. No unsupported libm `sin`/`cos` error constant is assumed; if a caller builds $\hat{q}$ from trig, include that error in $\delta_n$. Normalize non-unit `Frame3d` quaternions first with power-of-two scaling (tracking $32u$ instead of $16u$ below).
2. **Rotation matrix error:** Building $\hat{R}$ via standard $I + 2(q_v q_v^T - \|q_v\|^2 I + w [q_v]_\times)$ gives $|\hat{R}_{ij} - R_{ij}| \le \delta_R = 4\delta_n + 16u$ (or $4\delta_n + 32u$ when normalizing a non-unit input quaternion).
3. **Matrix-vector + translate error (analyzed evaluation order):** PR 2 **must** evaluate poses in the exact analyzed order $\operatorname{fl}(\hat{R}v + p)$ (do not substitute a differently-ordered quaternion-vector multiply without re-deriving $\eta_k$). With $\gamma_n = nu / (1 - nu)$ and upward rounding (adding subnormal guard `3 * Double.Epsilon`):
   $$|\operatorname{fl}(\hat{R}v + p)_i - (Rv + p)_i| \le \bigl(\gamma_3 + u(1 + \gamma_3)\bigr)\sum_{j=1}^3 |\hat{R}_{ij}|\,|v_j| + u|p_i| + (1 + \gamma_3)(1 + u)\,\delta_R\,\|v\|_1.$$
   **Verified (`swept_volume_rotation_checks.py`):** `25,000` random stored unit quaternions (`0` fails, `max = 0.5282`) and `25,000` non-unit quaternions in `[0.1, 10]` (`0` fails, `max = 0.4379`) vs 50-digit `Decimal`.
4. **Caller curve error:** For `FromCurve`, add any curve-evaluation error $\eta_{\text{curve}}$ supplied by the caller.

### 4.3 Multi-Step Combination, Homotopy Skin & Negative-Pocket Precheck (R4, R5)

Define the full multi-step `OuterBound` 3-chain (**R5** — only $\hat{M}_0$ is added once):
$$C^{\text{out}} = [\hat{M}_0] + \sum_{k=0}^{N-1} \sum_{f \in M} [\widetilde{H}_k(f)].$$

1. **Exact negative-pocket precheck (R4):** Before summing hulls, run an exact check verifying $w(\hat{M}_0) \in \{0, 1\}$ everywhere (no negative-winding pocket from coordinate-wise rounding of a thin tool). Adding $+1$ hulls can otherwise cancel a $-1$ pocket to `0`, which `OrientationModes.Refuse` does **not** catch (it only reacts to a negative total). Every $\widetilde{H}_k(f)$ has `ComputeExactVolume > 0` and `Dimension == 3`, so $w_{\widetilde{H}_k(f)} \in \{0, 1\}$ everywhere — no negative term is ever added after $\hat{M}_0$.
2. **Exact face containment:** For $q = \lambda a + \mu b + \nu c \in f$ and $t \in [t_k, t_{k+1}]$, affinity gives $T(t)(q) = \sum \lambda_v T(t)(v)$. Each vertex lies within $\varepsilon_k(f)$ of a time-matched point on $[T(t_k)(v), T(t_{k+1})(v)]$, whose realized counterpart on $[\hat{v}_k, \hat{v}_{k+1}]$ is within $\eta_k(f)$, so $T(t)(v) \in \widetilde{H}_k(f)$ and by convexity $T(t)(q) \in \widetilde{H}_k(f)$.
3. **Homotopy proof for the $\hat{M}_0$ rounding skin (R4):** Consider the vertex-wise linear homotopy $H_0(q, s) = (1 - s) T(t_0)(q) + s \hat{T}_0(q)$, $s \in [0, 1]$. For every vertex $v \in f$, $\|\hat{T}_0(v) - T(t_0)(v)\|_\infty \le \eta_0(f) \le \varepsilon_{\text{tot}}(f)$, so $H_0(q, s) \in \widetilde{H}_0(f)$ for all $q \in f$, $s \in [0, 1]$. Any point $y \in M(t_0) \setminus \hat{M}_0$ crosses $\partial H_0(\cdot, s)$ at $s_0 = \sup\{s : y \in H_0(M, s)\}$ and therefore lies in $\bigcup_f \widetilde{H}_0(f)$.
4. **Full continuous sweep containment (unrounded 2-cycle):** Let $y \in M(t^*)$ for some $t^* \in [t_0, t_N]$. If $y \in M(t_0)$, item (3) places $y$ in $\hat{M}_0 \cup \bigcup_f \widetilde{H}_0^{\text{base}}(f)$. Otherwise $t_0^* = \inf\{t \in [t_0, t^*] : y \in M(t)\}$ lies in some $[t_k, t_{k+1}]$ with $y \in \partial M(t_0^*)$ (compactness of $M$, continuity of $T$), so item (2) places $y$ in $\bigcup_f \widetilde{H}_k^{\text{base}}(f)$, giving $w(C^{\text{out,base}}, y) \ge 1$.

### 4.3.1 Multi-Chunk Union-Tree Rounding & Repair Padding Proof (Finding A, `#6439546806`; Fixes `A1`, `A2`, `#6439924711`)

In `ExactMeshSweptVolume`, `merge_chunk_range` (`Builder.cs:654-707`) evaluates $C \ge 1$ chunks in a balanced binary tree of maximum leaf-to-root node count $h = 1 + \lceil\log_2 C\rceil$ (`h = 1` for a single boolean). Every node calls `ExactMeshBoolean` with `SafeRounding = true` and `StrictRounding = true` (`UlpFactor = 0`, `AbsoluteTolerance = 0`, `MaxDisplacement = r`, default `r = 1e-5` at `ExactMeshBoolean.cs:1479-1480`).

*(If a caller explicitly disables `StrictRounding`, replace $r\cdot D_{\text{diag}}$ below with $\max(r\cdot D_{\text{diag}}, \text{UlpFactor}\cdot\operatorname{ulp}(\max|x|), \text{AbsoluteTolerance})$.)*

1. **Per-node perturbation bound & explicit `c_edit`:** Before repair, rounding exact arrangement vertices to `double` moves each vertex by at most $0.5\sqrt{3}\,\operatorname{ulp}(M_{\text{work}})$ (up to $\sqrt{3}\,\operatorname{ulp}(M_{\text{work}})$ for touch-split edge midpoints, `ExactMeshBoolean.cs:635-638`), where $M_{\text{work}}$ is the largest absolute work-frame coordinate.

   `MeshRoundingRepair` bounds every edit's carried drift by `MaxDrift <= maxLength = r * diag_node` (`MeshRoundingRepair.cs:125, 1554, 1575, 1584, 5452`). Defining `K_node` as the node's total edit count (`Collapses + Flips + Moves + Zips + VertexRemovals + ZeroLengthEdgesMerged`, capped at runtime by `K_max`), the IEEE-754 rounding error of distance helpers and `refCarry + far` / `most + step` is bounded by $16\,\operatorname{ulp}(M_{\text{work}})$ per edit along any anchor chain.

   Setting $c_{\text{edit}} = 16\,K_{\max}$ (e.g., $K_{\max} = 10^5 \Rightarrow c_{\text{edit}}\operatorname{ulp}(1) \approx 3.55\times 10^{-10} \ll 10^{-5}$; refuse loudly if `K_node > K_max`):
   $$\delta_{\text{node}} = \operatorname{roundUp}(r\cdot D_{\text{diag}} + \delta_{\text{round,node}}), \qquad \delta_{\text{round,node}} = \operatorname{roundUp}\bigl((\sqrt{3} + 16\,K_{\max})\,\operatorname{ulp}(M_{\text{work}})\bigr).$$
   PR 2 enforces `op.Rounding.RemovedComponents == 0`, `K_node <= K_max`, and `op.Rounding.MaxDrift <= δ_node` at every node (refusing loudly if violated). `RemoveTinyComponents` (`MeshRoundingRepair.cs:1338, 1391`) is the **only** mutation path calling `remove_triangle` (`:1929`) outside `commit_drift()`, so `RemovedComponents == 0` guarantees zero dropped components.
2. **World-unscale bound:** After the root node, `unscale_mesh` + optional world `MeshRoundingRepair` (`Builder.cs:494-530`, only when `originWorld != 0` and repair triggers) adds at most:
   $$\delta_{\text{world}} = \operatorname{roundUp}\!\bigl(\min(10^{-5} D_{\text{diag}}, 10^{-3} D_{\text{tool}}) + \delta_{\text{unscale}} + \delta_{\text{ulp,world}}\bigr),$$
   with `repair.RemovedComponents == 0` and edit-count cap enforced identically (`δ_world = δ_unscale` when `originWorld == 0`, where `2^scaleExp` scaling is exact for normal doubles).
3. **Closed-form fixed-point padding (`D_diag` accounts for child outward drift, `A2` minor):** Let $r_w = 10^{-5}$ when `originWorld != 0` ($0$ otherwise), and $\delta_{\text{world},0} = \delta_{\text{unscale}} + \delta_{\text{ulp,world}}$. Padded hulls grow the box diagonal by at most $2\sqrt{3}\,\delta_{\text{tree}}$; child subtrees of depth $\le h - 1$ drift outward by at most $\delta_{\text{tree}}$ per side (adding at most $2\sqrt{3}\,\delta_{\text{tree}}$ more), so every node's `diag_node <= D_diag = D_0 + 4\sqrt{3} * delta_tree` ($D_0$ = diagonal of $\bigcup\widetilde{H}_k^{\text{base}}$).

   Requiring $4\sqrt{3}\,(hr + r_w) < 0.5$ (at $r = r_w = 10^{-5}$, `MaxAdaptiveSteps = 1,024`, $h \le 11 \Rightarrow 4\sqrt{3}(hr + r_w) \le 8.31\times 10^{-4}$), set:
   $$\delta_{\text{tree}} = \operatorname{roundUp}\!\left(\frac{(hr + r_w)\,D_0 + h\,\delta_{\text{round,node}} + \delta_{\text{world},0}}{1 - 4\sqrt{3}\,(hr + r_w)}\right).$$
   Set $D_{\text{diag}} = \operatorname{roundUp}(D_0 + 4\sqrt{3}\,\delta_{\text{tree}})$, $\delta_{\text{node}} = \operatorname{roundUp}(r\,D_{\text{diag}} + \delta_{\text{round,node}})$, $\delta_{\text{world}} = \operatorname{roundUp}(\min(r_w D_{\text{diag}}, 10^{-3} D_{\text{tool}}) + \delta_{\text{world},0})$.

   At runtime, bump $\delta_{\text{tree}} \leftarrow \operatorname{nextUp}(\delta_{\text{tree}})$ (recomputing $D_{\text{diag}}$, $\delta_{\text{node}}$, $\delta_{\text{world}}$) until $h\,\delta_{\text{node}} + \delta_{\text{world}} \le \delta_{\text{tree}}$ holds in floating point (`A2` rigor nit 2). Then pad every hull in $L_\infty$ with $\varepsilon_{\text{pad}}(f) = \operatorname{nextUp}(\varepsilon_k(f) + \eta_k(f) + \delta_{\text{tree}})$.
4. **Per-edit solid sandwich proof of $A_{-\delta_{\text{node}}} \subseteq B \subseteq A_{+\delta_{\text{node}}}$ (`A2`, re-derived from code, not comments):**
   Define $S_{+\delta} = \{x : \operatorname{dist}_2(x, S) \le \delta\}$ and $S_{-\delta} = \{x : B_2(x, \delta) \subseteq S\}$.
   - *Exact-to-double rounding:* Moving each vertex $p^* \mapsto \operatorname{fl}(p^*)$ along the straight-line homotopy $p_t = (1-t)p^* + t\operatorname{fl}(p^*)$ keeps every triangle inside $(\partial A)_{+\delta_{\text{rnd}}}$ ($\delta_{\text{rnd}} = 0.5\sqrt{3}\,\operatorname{ulp}(M_{\text{work}})$, or $\sqrt{3}\,\operatorname{ulp}(M_{\text{work}})$ at touch splits), so $w(M_0, x) = w(A, x)$ wherever $\operatorname{dist}_2(x, \partial A) > \delta_{\text{rnd}}$.
   - *Single-edit cycle identity:* Every mesh mutation outside `RemoveTinyComponents` calls `commit_drift()` (`MeshRoundingRepair.cs:5332-5403`, verified across all 8 call sites `:5663, 5767, 5841, 5939, 6218, 6476, 6551, 6598`). Each replaces oriented patch $R$ with $N$ sharing the exact oriented boundary ($\partial R = \partial N$), so $Z = R - N$ is a closed 2-cycle and $w(M_t, x) - w(M_{t-1}, x) = -w(Z, x)$ off $\partial M_{t-1} \cup \partial M_t$. We bound $\operatorname{dist}_2(z, R) \le \text{step}$ for all $z \in \operatorname{supp}(w(Z))$:
     - `try_merge_zero_length` (`:5553-5666`): requires `pa == pb` (`:5668`) and cancels coincident opposite-orientation pairs `(b,x,y)`, leaving coordinates identical; $Z = 0$, $\text{step} = 0$.
     - `try_move` / `try_slide` (`:6502-6554`), `try_move_pair` (`:6561-6604`), `try_collapse` (`:5672-5772`): vertex-wise linear homotopy $v_t = (1-t)v + t v'$. Each triangle sweeps a cone/tet where $\sum_i \lambda_i(v_t - v) = t\sum_i \lambda_i(v' - v)$, so every point lies within $\max_i \|v'_i - v_i\|_2$ of its pre-edit triangle (collapsing triangles become ghosts with original anchors, `:3530-3534`).
     - `try_flip` (`:5796-5845`, incl. `zero_area_long_edge_flip` `:5776-5794`): $Z = (a,b,c) + (b,a,d) - (c,d,b) - (d,c,a)$ is the single tetrahedron $\operatorname{conv}(a,b,c,d)$. Bound `(1)` (`:5826`, `crossing = 2*segments_distance(a,b,c,d)`): let $p \in ab, q \in cd$ be the witness points (`:5516`); translating $c, d$ by $p - q$ yields a flat quad $F_R = F_N$ meeting at $p$, so $Z = (R - F_R) - (N - F_N)$ has $\operatorname{dist}_2(z, R) \le 2\|p - q\|_2$ by the triangle inequality.

       Bound `(2)` (`:5827-5828`, `general`): writing $z = \lambda c + (1-\lambda)u$ ($u \in abd$) and taking $q' \in \partial abd$ nearest to $c$, $r_z = \lambda q' + (1-\lambda)u \in abd \subseteq R$ gives $\|z - r_z\|_2 \le \operatorname{dist}_2(c, \partial abd)$; symmetrically for $d$, giving $\operatorname{dist}_2(z, R) \le \min(\operatorname{dist}_2(c,\partial abd), \operatorname{dist}_2(d,\partial abc)) \le \text{general}$. Bound `(3)` (`:5830-5831`, `flat_convex`): exact coplanar crossing diagonals give $Z = 0$.
     - `try_zip` (`:5862-5942`): code checks $0 < s_c, s_d < 1$, $s_c \ne s_d$ (`:5876-5878`). WLOG $s_c < s_d$; `R = {(a,b,c),(b,a,d),(c,b,x),(d,a,y)}` and `N = {(c,d,x),(d,b,x),(d,c,y),(c,a,y)}` share oriented 6-cycle `(c,a,y,d,b,x)`. Define exact witness points $c' = a + s_c(b - a)$, $d' = a + s_d(b - a)$ on $ab$ (collinear splits agree as chains regardless of ordering, so strict $c' < d'$ is not needed) with $d_{\max} = \max(\|c - c'\|_2, \|d - d'\|_2)$ (`:5909` uses the exact same clamped parameter).

       Flattening $c \mapsto c', d \mapsto d'$ collapses $T, U$ to zero area and partitions `(c',b,x)` and `(d',a,y)` identically on both sides, so $F_R = F_N$ as 2-chains! Apply the same straight-line vertex homotopy to $R$ and $N$ (swept 3-chains $H_R, H_N$): because the swept boundary strip $S$ is shared, $Z = \partial(H_R - H_N)$ and $\operatorname{supp}(w(Z)) \subseteq \operatorname{supp}(H_R) \cup \operatorname{supp}(H_N)$ (`A2` rigor nit 1). Points in $\operatorname{supp}(H_R)$ lie within $d_{\max}$ of $R$, and points in $\operatorname{supp}(H_N)$ lie within $d_{\max}$ of $F_N = F_R$ (hence within $2\,d_{\max} = \text{step}$ of $R$). *(Case $s_d < s_c$ at `:5890-5897` is symmetric.)*
     - `zip_strip` (`:6026-6222`): code verifies a simple disk boundary (`:6039-6077`), Euler characteristic $1$ (`:6073`), exact witness parameters $s_v = \text{param}[v] \in [0, 1]$ with $w = \max_v \|(v - e_0) - s_v(e_1 - e_0)\|_2$ (`:6095-6102`), and strict chain monotonicity along both sides (`:6114-6119`). Define exact $v' = e_0 + s_v(e_1 - e_0) \in [e_0, e_1]$ ($\|v - v'\|_2 \le w$; outer vertices $x_o$ stay fixed). Flattening sends every strip triangle into segment $[e_0, e_1]$ ($F_{\text{strip}} = 0$).

       For each unsplit outer triangle with `|rank[r] - rank[p]| == 1` (`:6140-6141`), neither `R` nor `N` contains it (opposite sides share `(p,r)`/`(r,p)`). For each split outer triangle $o = (r, p, x_o)$, the added fan along `merged[ip..ir]` (`:6144-6147`) projects monotonically onto `(r', p', x_o)` (tied `param` pairs collapse to zero-area triangles), so $F_R = F_N$ as oriented 2-chains! Using the same vertex homotopy for $R$ and $N$ (shared swept boundary strip $S$), $Z = \partial(H_R - H_N)$ has $\operatorname{supp}(w(Z)) \subseteq \operatorname{supp}(H_R) \cup \operatorname{supp}(H_N)$ (`A2` rigor nit 1), giving $\operatorname{dist}_2(z, R) \le w + w = 2w = \text{step}$.
     - `try_remove_vertex` (`:6408-6479`): replaces fan $R = \{(u,a,b),(u,b,c),(u,c,a)\}$ by $N = \{(a,b,c)\}$. Taking $q' = \text{dist.TriangleClosest} \in (a,b,c)$ (`:6445-6447`), the homotopy $u_t = (1-t)u + t q'$ maps $R$ onto $N$ with $F_R = N$, moving every point by $\le \|u - q'\|_2 = \text{step}$.
   - *Induction over anchors & ghosts (`commit_drift`, `:5332-5403`):* Maintain per triangle $f$ anchor $\bar{f}$ and carry $c_f$ with $b_f = c_f + \max_i \|v_i(f) - a_i\|_2 \le \text{MaxDrift}_t$, $\operatorname{dist}_2(\bar{f}, M_0) \le c_f$, and $\operatorname{supp}(w(M_t - M_0)) \subseteq (M_0)_{+\text{MaxDrift}_t}$. For `editMoves == true` (`:3516-3541`), convexity of the ball keeps $\|v_t - a_i\|_2 \le \max(b_f^{\text{old}}, b_f^{\text{new}}) - c_f$, and collapsing triangles persist as ghosts carrying $(\bar{f}, c_f)$.

     For `editMoves == false` (`:3543-3561`), `editDrift = most + step` covers every $p \in R$ (within `most` of $M_0$) plus `step` to every $z \in \operatorname{supp}(w(Z))$ (and covers lost ghosts `:3550-3560`), stamping `set_reference(t_new, editDrift)` on $N$ (`:5390`). Hence for all $x$ with $\operatorname{dist}_2(x, \partial M_0) > \text{MaxDrift}$, $w(M_T, x) = w(M_0, x)$, proving $A_{-\delta_{\text{node}}} \subseteq B \subseteq A_{+\delta_{\text{node}}}$ (including the `double` rounding slack $\delta_{\text{round,node}}$)!
5. **Per-chunk base coverage & union-tree induction (`A1`, `#6439924711`):**
   - *Per-chunk base coverage:* Because $L_\infty$ padding by $\delta_{\text{tree}}$ contains the Euclidean ball $B_2(\cdot, \delta_{\text{tree}})$, every $y \in SV(M, T) \setminus \hat{M}_0$ lies in some base hull $\widetilde{H}_k^{\text{base}}(f)$ and hence $B_2(y, \delta_{\text{tree}}) \subseteq \widetilde{H}_k(f) \subseteq L_c^{\text{raw}}$ for the **single** chunk $c$ holding step $k$ (all winding terms are $\ge 0$).

     For every $y \in \hat{M}_0$, any $z \in B_2(y, \delta_{\text{tree}}) \setminus \hat{M}_0$ has segment $[y, z]$ crossing $\partial\hat{M}_0 \subseteq \bigcup_f \widetilde{H}_0^{\text{base}}(f)$, so $B_2(y, \delta_{\text{tree}}) \subseteq \hat{M}_0 \cup \bigcup_f \widetilde{H}_0(f) \subseteq L_0^{\text{raw}}$, because **$\hat{M}_0$ and all step-0 hulls sit in the same chunk $c = 0$**. Therefore:
     $$SV(M, T) \;\subseteq\; \bigcup_{c=0}^{C-1} \bigl(L_c^{\text{raw}}\bigr)_{-\delta_{\text{tree}}}.$$
   - *Tree induction (no invalid erosion-over-union distribution!):* Using $(A \cup B)_{-\delta} \supseteq A_{-\delta} \cup B_{-\delta}$, $(A_{-\delta_1})_{-\delta_2} \supseteq A_{-(\delta_1+\delta_2)}$, $(A \cup B)_{+\delta} = A_{+\delta} \cup B_{+\delta}$, and $(A_{+\delta_1})_{+\delta_2} = A_{+(\delta_1+\delta_2)}$, depth $h$ plus world repair yields:
     $$SV(M, T) \;\subseteq\; \bigcup_{c=0}^{C-1} \bigl(L_c^{\text{raw}}\bigr)_{-\delta_{\text{tree}}} \;\subseteq\; \text{out}_{\text{DMesh3}} \;\subseteq\; \bigl(C^{\text{out,pad}}\bigr)_{+\delta_{\text{tree}}}.$$
   This preserves chunking and memory limits intact and proves zero-miss containment (`H1`) on the **real returned `DMesh3`** for both single- and multi-chunk calls. *(Unpadded opt-out calls may shift inward or outward by up to $h\cdot\delta_{\text{node}} + \delta_{\text{world}}$.)*

### 4.4 Certified Axis-Free Screw Bound & `FromCurve` Bound (Fix A, R2, R7)

- **Constant-speed screw motion (`FromFrames`, shortest-arc ScLERP, $\Delta\theta \in (0, \pi)$):** Form the relative quaternion in standard left-to-right IEEE-754 order $\hat{q}_{\text{rel}} = \operatorname{fl}(\operatorname{conj}(\hat{q}_k)\,\hat{q}_{k+1})$ (no FMA required; FMA is strictly tighter) and canonicalize sign so $\hat{w} \ge 0$ (**Opus pt 2** — raw $\hat{w} < 0$ is flipped to the shortest arc, not refused), using the outward-rounded interval $\delta_n$ of $\hat{q}_{\text{rel}}$ from §4.2 (**F2**).

  Each component of $\hat{q}_{\text{rel}}$ is a 4-term dot product $\sum_{i=0}^{3} s_i a_i b_i$. By Higham's dot-product bound and Cauchy–Schwarz, setting $u = \hat{q}_{\text{rel}} / (\|\hat{q}_k\|_2 \|\hat{q}_{k+1}\|_2)$ and $v = \operatorname{unit}(\operatorname{conj}(\hat{q}_k)\,\hat{q}_{k+1})$ ($\|v\|_2 = 1$), each component satisfies $|u_j - v_j| \le \gamma_4$ ($\gamma_4 = 4u_{\text{mach}}/(1 - 4u_{\text{mach}})$, plus subnormal guard $4\cdot\text{Double.Epsilon}$), so $\|u - v\|_2 \le 2\gamma_4$. Normalizing amplifies distance by at most $2$: $\|\operatorname{unit}(\hat{q}_{\text{rel}}) - v\|_2 = \|u / \|u\|_2 - v\|_2 \le |1 - \|u\|_2| + \|u - v\|_2 \le 2\|u - v\|_2 \le 4\gamma_4$. Add this product error into $\delta_q$ (feeding **both** $s^+$ and $w^-$; **Opus pt 3**):
  $$\delta_{\text{prod}} = \operatorname{roundUp}\!\bigl(4\gamma_4 + 4\cdot\text{Double.Epsilon}\bigr) \quad (\approx 16u_{\text{mach}}),$$
  and set $\delta_q = \delta_{\text{prod}}$ for stored unit inputs, or $\delta_q = \operatorname{roundUp}(\delta_{\text{prod}} + 32u_{\text{mach}})$ if $\hat{q}_k, \hat{q}_{k+1}$ were normalized from non-unit `Frame3d` inputs (**F4**: `16u` per input quaternion).

  Compute $\|\hat{q}_v\|_2^+$ via **power-of-two scaling**, wrapping the **final** `Math.ScaleB` / `ldexp` in `Math.BitIncrement` so subnormal outputs cannot round down (**Opus pt 8**; never naive `qx*qx + qy*qy + qz*qz`, which underflows on `(1, 1e-165, 0, 0)`; **F3**) — or use the upward-rounded $L_1$ bound $\operatorname{roundUp}(|\hat{q}_x| + |\hat{q}_y| + |\hat{q}_z|)$. Guard $lo_1 = \operatorname{roundDown}(1 - \delta_n)$ and $hi_1 = \operatorname{roundUp}(1 + \delta_n)$, refusing if `!IsFinite(q_rel)`, $\delta_n \ge 1$, $\delta_{n,\max} \ge 1$, or `!(lo_1 > 0)` (**F1**). Set:
  $$s^+ = \operatorname{roundUp}\!\left(\frac{\|\hat{q}_v\|_2^+}{\operatorname{roundDown}(\sqrt{lo_1})} + \delta_q\right), \quad w^- = \max\!\left(0,\, \operatorname{roundDown}\!\left(\frac{\hat{w}}{\operatorname{roundUp}(\sqrt{hi_1})} - \delta_q\right)\right),$$
  $$\Delta\theta^+ = \operatorname{roundUp}\!\left(2\,\min\!\left(\frac{s^+}{w^-},\ \text{halfPiUp} \cdot s^+\right)\right), \quad \text{halfPiUp} = \frac{\operatorname{BitIncrement}(\pi)}{2}.$$
  Using `BitIncrement(Math.PI) / 2.0` avoids the `6.123e-17` underestimation of `Math.PI / 2.0` (**F4**). This bound is **trig-free** (zero `atan2`, zero libm margin, never `acos`). Refuse if `!(w^- > 0)` or **`!(dtheta+ < Math.PI)`** — never `dtheta+ >= Math.PI`, because `NaN >= Math.PI` is `false` (**F1**, **R6**).

  Checked in `swept_volume_rotation_checks.py`: `(0°, 179.9°]` `0` fails, worst `bound/exact = 1.3755x` (`100.92°`), `1.0000x` at `0.01°`, `1.0006x` at `5°`, `3.141473 rad < π` at `179°`. Rounded checks: `F2` counterexamples, `F3` `(1, 1e-165, 0, 0)`, subnormal `(5e-324, 5e-324, 0)`, and `w = 0`/`delta_n >= 1`/`NaN` refusals pass; `10,000` non-unit `[2^-100, 2^100]` (`delta_q = 16u`): `0` fails; `10,000` `conj(q_k)*q_{k+1}` pairs (unit & non-unit, negative raw `w_rel`, tiny steps down to `1e-16`): `0` fails.
  - Avoid `1 - cos(Δθ/2)` (which **underflows to `0.0`** at $\Delta\theta = 10^{-8}$ vs true `1.25e-17`).
  - Use the **axis-free** chord relation $L_\perp = 2 r \sin(\Delta\theta/2) \le L$ (zero axis-estimation error input!):
    $$\varepsilon_k^{\text{screw}}(f) = \operatorname{roundUp}\!\left(\frac{L_{\max}^+(f)\,\Delta\theta^+}{8} \cdot \min\!\left(\text{halfPiUp},\ \frac{1}{1 - (\Delta\theta^+)^2 / 24}\right)\right) \le \operatorname{roundUp}\!\left(\frac{\text{piUp}}{16}\,\Delta\theta^+\,L_{\max}^+(f)\right),$$
    where $L_{\max}^+(f) = \operatorname{roundUp}\bigl(\max_{v \in f} \|\hat{v}_{k+1} - \hat{v}_k\|_2 + 2\cdot\operatorname{BitIncrement}(\sqrt{3})\,\eta_k(f)\bigr)$ (**N4**; `piUp = Math.BitIncrement(Math.PI)`). All operations round upward; on the time-matched chord point, axial error is **`0`** independent of pitch. Checked over `(0°, 179°]` in `swept_volume_rotation_checks.py`: `max(exact/jordan) = 0.9945`, `max(exact/tight) = 1.0000`.
- **General `FromCurve` (e.g., Bagger 288 two-rotation boom):** Linear-interpolation Taylor remainder on $[t_k, t_{k+1}]$ ($\Delta t = t_{k+1} - t_k$):
  $$\varepsilon_k(f) = \operatorname{roundUp}\!\left(\frac{(\Delta t)^2}{8}\,A_k\right), \qquad A_k = \text{accelBound}(t_k, t_{k+1}).$$
- **Bagger 288 full-wheel analytical upper bound (R7, zero sampling):** Triangle inequality over the boom hub vector `(81, 0, -18.2)` and full wheel rim `(10.8, ±1.7)` (cants preserve norm!) gives **`r_boom_upper = 93.9525 m`** (strictly above the sampled `93.9360 m`), `r_xy_max (level) = 95.9049 m`, and `pivot + r_boom_upper = 97.9525 m`. For constant slew `50°` and pitch `10°`, **`||a||_bound = 106.0766 m/unit²`**. With non-zero ground pitch/roll, `r_xy` must be measured perpendicular to the **tilted slew axis**. **Wheel spin** is a **third rotation** (add a 3rd angular rate or enclose with the axisymmetric cylinder).

---

## 5. Measurements, Hausdorff Bound & Honest Rates (Fix B, R8)

All numbers below are reproduced by `python3 -I docs/internal/design/swept_volume_rotation_checks.py`.

### 5.1 Proved vs. Only-Measured Convergence

- **Proved $O(\Delta\theta^2)$:** circular arc sagitta, `r Δθ² / 8` time-matched screw bound, uniform screw lag bound `Δθ² / 64`, sector outer-arc deficit `N (R²/2)(Δθ - sin Δθ)`, and $C^2$ Taylor chord remainder.
- **Only measured (not proved):** all 3D volume convergence claims and the Bagger 288 `1.38x` Taylor tightness ratio.
- **Invalid gate removed (R8):** On a box canary, slanted diagonals lie mostly inside $SV$, so a `4x` volume-halving ratio can hide the $O(\Delta\theta)$ term. PR 2 must **not** gate on a blanket `4x` halving check.

### 5.2 Measured Bagger 288 Full-Wheel Deviation (`r_boom_upper = 93.9525 m`, `||a||_bound = 106.0766`)

| `N` | `max_lin_dev` (m) | Taylor bound (m) | tightness |
|---:|---:|---:|---:|
| `2` | `2.376475` | `3.314894` | `1.395x` |
| `4` | `0.598057` | `0.828724` | `1.386x` |
| `8` | `0.149854` | `0.207181` | `1.383x` |
| `16` | `0.037496` | `0.051795` | `1.381x` |
| `32` | `0.009378` | `0.012949` | `1.381x` |
| `64` | `0.002345` | `0.003237` | `1.381x` |

### 5.3 Twisted-Quad Excess Scaling ($O(\Delta\theta)$, `2.000x` per halving)

Slanted edge `(1, -0.5, 0) → (1, 0.5, 1)` rotated around Z across `90°` (note: measures chain/tet volume, not `vol(out \ SV)`):

| `N` | `dtheta` | `vol_one` | `N × vol_one` | ratio |
|---:|---:|---:|---:|---:|
| `4` | `22.50°` | `2.537e-2` | `1.015e-1` | — |
| `8` | `11.25°` | `6.405e-3` | `5.124e-2` | `1.981x` |
| `16` | `5.62°` | `1.605e-3` | `2.568e-2` | `1.995x` |
| `32` | `2.81°` | `4.015e-4` | `1.285e-2` | `1.999x` |
| `64` | `1.41°` | `1.004e-4` | `6.425e-3` | **`2.000x`** |

### 5.4 Certified One-Sided Hausdorff Excess Bound (Fix B)

For any point $x \in \widetilde{H}_k(f)$, $L_\infty$ padding plus corner rounding (§4.1) gives $p \in \operatorname{conv}(\hat{f}_k \cup \hat{f}_{k+1})$ with $\|x - p\|_2 \le \sqrt{3}\,\bigl(\varepsilon_{\text{tot}}(f) + \eta_{\text{corner}}(f)\bigr)$. Write $p = (1 - \alpha)\hat{q}_k + \alpha \hat{q}_{k+1}$ ($\alpha \in [0, 1]$, $\hat{q}_s = \sum_{v \in f} \lambda_{s,v}\hat{v}_s$) and compare with the valid face point $\bar{q} = \sum_{v \in f} \bigl((1-\alpha)\lambda_{k,v} + \alpha\lambda_{k+1,v}\bigr)v \in f$ at time $t_\alpha = t_k + \alpha(t_{k+1} - t_k)$:

- **Centroid & rounding split:** Splitting $v = \bar{v}_f + (v - \bar{v}_f)$ around face centroid $\bar{v}_f$ isolates endpoint rounding ($\le \sqrt{3}\,\eta_k(f)$) and the centroid chord error $\|(1-\alpha)T(t_k)(\bar{v}_f) + \alpha T(t_{k+1})(\bar{v}_f) - T(t_\alpha)(\bar{v}_f)\|_2$. On screw motion, translation cancels and the chord error is $\le \varepsilon_k(f)$. On $C^2$ `FromCurve` with $\|\ddot{T}(\tau)(\bar{v}_f)\|_2 \le A_k$, Taylor's theorem gives $\le \frac{\alpha(1-\alpha)}{2}(\Delta t_k)^2 A_k \le \frac{(\Delta t_k)^2}{8} A_k = \varepsilon_k(f)$.
- **Relative-vector bound — screw ($c = \tfrac{1}{2}$):** $\|R_k - R_\alpha\|_{\text{op}} \le \alpha\Delta\theta_k$ and $\|R_{k+1} - R_\alpha\|_{\text{op}} \le (1-\alpha)\Delta\theta_k$. With $\alpha(1-\alpha) \le \frac{1}{4}$ and $\|v - \bar{v}_f\|_2 \le \operatorname{diam}(f)$, the rotation term is $\le 2\alpha(1-\alpha)\,\Delta\theta_k\,\operatorname{diam}(f) \le \frac{1}{2}\,\Delta\theta_k\,\operatorname{diam}(f)$.
- **Relative-vector bound — `FromCurve` ($c = 1$ via oscillation $\Delta\theta_k$):** Define the step rotation oscillation:
  $$\Delta\theta_k := \sup_{s, t \in [t_k, t_{k+1}]} \angle\bigl(R(s), R(t)\bigr)$$
  (or any certified upper bound, e.g. $\omega_{\max,k}\,\Delta t_k$ from an angular-speed bound). The relative-vector term is $(1-\alpha)\sum_v \lambda_{k,v}(R(t_k)-R(t_\alpha))(v-\bar{v}_f) + \alpha\sum_v \lambda_{k+1,v}(R(t_{k+1})-R(t_\alpha))(v-\bar{v}_f)$.

  Because $t_k, t_\alpha, t_{k+1} \in [t_k, t_{k+1}]$, both $\|R(t_s) - R(t_\alpha)\|_{\text{op}} = 2\sin(\angle(R(t_s), R(t_\alpha))/2) \le \Delta\theta_k$ ($s \in \{k, k+1\}$). Since $\|v - \bar{v}_f\|_2 \le \operatorname{diam}(f)$ and $\sum_v \lambda_{s,v} = 1$, the triangle inequality gives $((1-\alpha) + \alpha)\,\Delta\theta_k\,\operatorname{diam}(f) = 1 \cdot \Delta\theta_k \cdot \operatorname{diam}(f)$. *(Note: a one-sided bound $\max_t \|R(t) - R(t_k)\|_{\text{op}} \le \theta_0$ would instead give $c = 2$ via triangle inequality.)*
- **Combined certified one-sided Hausdorff excess bound on the real returned `DMesh3` (Fix B, Opus pt 6, Finding A):** Adding $\delta_{\text{tree}}$ (§4.3.1) to $L_\infty$ hull padding adds $\sqrt{3}\,\delta_{\text{tree}}$, and outward rounding/repair drift of the union tree plus world repair adds $\delta_{\text{tree}}$ (total $(\sqrt{3}+1)\,\delta_{\text{tree}}$; set $\delta_{\text{tree}} = 0$ on the `SafeRounding = false` exact diagnostic hook):
  $$\sup_{x \in \text{out}_{\text{DMesh3}}} \operatorname{dist}_2\bigl(x, SV(M, T)\bigr) \;\le\; \max_{k,\,f}\Bigl(\sqrt{3}\,\bigl(\varepsilon_{\text{pad}}(f) + \eta_{\text{corner}}(f)\bigr) + \sqrt{3}\,\eta_k(f) + \varepsilon_k(f) + c\,\Delta\theta_k\,\operatorname{diam}(f)\Bigr) + \delta_{\text{tree}},$$
  with $\varepsilon_{\text{pad}}(f) = \operatorname{nextUp}(\varepsilon_k(f) + \eta_k(f) + \delta_{\text{tree}})$, $c = \frac{1}{2}$ for screw, and $c = 1$ for `FromCurve` using oscillation $\Delta\theta_k$.
- **Verified (`swept_volume_rotation_checks.py`):** `50,000` random 3D screw triangles (`Δθ ∈ [1e-4, 179°]`, pitch `∈ [-5, 5]`): **`0` failures**, `max(dist / bound) = 0.5488`. `25,000` random curved segments (`R(u) = R_z(a u) R_x(b sin(π u))` + curved translation, oscillation `Δθ_k`): **`0` failures**, `max(dist / bound) = 0.7361`.
- **Sampled-excess caveat:** Any sampled excess measurement is a **lower estimate** of the true $\sup_{x \in C^{\text{out}}} \operatorname{dist}_2(x, SV(M, T))$; the verification harness samples **all hull vertices plus face points**.

---

## 6. `OuterBound` Cost Plan — Measured on 5 Real Thingi10K Cutters (§8 item 4)

Measured with a standalone Release console probe calling `g3.ConvexHull3` directly on 5 clean, closed, manifold Thingi10K models from `benchmarks/BooleanComparison/thingi-pairs/clean_models.csv` (fetched outside the repo; zero PR 2 library code, single-threaded, **zero arrangement time included**).

### 6.1 Measured Raw Triangle Counts & `ConvexHull3` Build Time (48-Corner `L∞` Hull)

Screw motion `90°` around Z through centroid (`ctr`), `N = 16` (`5.62°/step`) and `N = 64` (`1.41°/step`), plus `off10` (axis at `10× diam`, `N = 64`) and pitch `1× diam` (`ctr_p`, `N = 16`). All hulls succeeded (`fail = 0`).

| Thingi ID | `|F|` | `ctr_90_N64` tris/h (avg) | tris/step | `N=64` raw tris | `ms/step` | `proj_s` (`N=64` hulls only) | `off10` `N=64` tris | `ctr_p` `N=16` tris/h |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| `37928` | `1,198` | `32/44/46/48` (`43.7`) | `52,324` | `3.35M` | `365.6`* | **`23.40 s`** | `3.34M` | `47.4` |
| `37967` | `2,540` | `38/44/46/48` (`44.0`) | `111,828` | `7.16M` | `759.2` | **`48.59 s`** | `7.16M` | `48.8` |
| `37272` | `4,450` | `28/42/48/52` (`42.8`) | `190,592` | `12.20M` | `1,334.6` | **`85.41 s`** | `12.17M` | `47.4` |
| `39158` | `8,396` | `24/40/44/44` (`39.7`) | `333,720` | `21.36M` | `2,345.7` | **`150.12 s`** | `21.50M` | `45.6` |
| `41098` | `9,600` | `38/44/44/44` (`42.0`) | `403,344` | **`25.81M`** | `2,766.5` | **`177.06 s`** | `25.78M` | `48.0` |

*\*Steady-state `ctr_90_N64` time shown (`37928` first config `ctr_90_N16` hit a `1,248.3 ms` JIT/GC spike; subsequent `ctr_90_N16_p` was `378.4 ms`). Actual `L∞` hulls average **`39.7–44.0` tris** (max `54` with pitch), ~`290 µs/hull` sequentially — even **without** any exact arrangement, fixed `N = 64` already exceeds the `20 s` rule on **all 5 cutters** (`23.4–177.1 s`).*

**Padding-shape overhead (`37928`, `1,198` tris, `ctr_90_N64`):** `0-pad` (`6` corners) emits `9,502` tris (`7.9/f`, `98.5 ms/step`, `6.3 s` for `N=64`); `L1`-octahedron (`36` corners, radius `√3·ε`) emits `44,070` tris (`36.8/f`, `334.8 ms/step`); `L∞`-cube (`48` corners) emits `52,324` tris (`43.7/f`, `369.6 ms/step`). `L∞` padding inflates triangle count **`5.5×`** and hull time **`3.75×`**.

### 6.1.1 Measured `ExactMeshBoolean` Arrangement Time (Single-Chunk `h = 1`, Multi-Angle)

§6.1 above measured **hull construction only** (`zero arrangement time`). To fit an arrangement term across **more than 2 cutters and more than `5°` (including `90°`)** for `B3` Option A, a standalone Release probe ran `ExactMeshBoolean(cycle, empty, Union)` (`SafeRounding = true`, `StrictRounding = true`, `SimplifyFlatRegions = true`, single chunk `h = 1`) on tight §4.4 `L∞`-padded `OuterBound` 2-cycles (`N = 1`) of all 5 §6.1 cutters (`37928`, `37967`, `37272`, `39158`, `41098`) across `5°`, `15°`, `30°`, and `90°`, logging `CandidatePairs` (`ExactMeshArrangement.CandidatePairs`), `pieces`, and `points`. All 14 completed runs returned `Success` with `rem_comps = 0`:

| Case (`cutter`, `Δθ`) | `raw_tris` | `hull_ms` | `bool_ms` | `out_tris` | `cand_pairs` | `pieces` | `max_drift` |
|---|---:|---:|---:|---:|---:|---:|---:|
| `37928_5_N1_full` | `53,262` | `1,661.4` | `7,030.7` | `12,100` | `270,161` | `1,193,472` | `1.65e-4` |
| `37967_5_N1_full` | `114,302` | `883.0` | `13,674.5` | `24,246` | `602,863` | `2,736,376` | `7.26e-5` |
| `37272_5_N1_full` | `192,296` | `1,533.2` | `47,030.9` | `37,448` | `1,368,271` | `6,849,336` | `4.36e-4` |
| `37928_15_N1_full` | `53,280` | `1,357.2` | `9,862.8` | `12,414` | `350,644` | `1,748,860` | `7.33e-5` |
| `37928_30_N1_full` | `53,272` | `433.6` | `20,216.3` | `12,966` | `628,806` | `3,989,642` | `4.87e-5` |
| `37928_90_N1_sub100` | `4,380` | `242.2` | `3,107.3` | `1,742` | `59,429` | `421,354` | `0.00` |
| `37928_90_N1_sub300` | `13,156` | `494.3` | `45,390.6` | `4,676` | `659,654` | `8,214,924` | `0.00` |
| `37967_15_N1_sub300` | `13,158` | `557.1` | `3,933.4` | `5,116` | `125,538` | `708,414` | `1.48e-5` |
| `37967_30_N1_sub300` | `13,126` | `149.1` | `22,811.2` | `4,056` | `442,075` | `4,710,426` | `2.17e-6` |
| `37272_15_N1_sub300` | `10,846` | `115.3` | `2,611.4` | `8,000` | `90,438` | `486,164` | `1.00e-4` |
| `37272_30_N1_sub300` | `10,834` | `137.7` | `7,323.9` | `7,206` | `180,518` | `1,243,330` | `8.67e-5` |
| `37272_90_N1_sub300` | `10,786` | `168.9` | `79,961.4` | `4,010` | `760,702` | `13,899,314` | `1.15e-5` |
| `41098_5_N1_sub300` | `12,574` | `98.5` | `2,570.9` | `8,464` | `106,896` | `574,192` | `2.23e-4` |
| `41098_30_N1_sub300` | `12,574` | `116.9` | `23,970.0` | `7,482` | `423,048` | `4,833,858` | `3.29e-4` |

*(Cold-start JIT accounts for higher `hull_ms` on each batch's first row: `37928_5_N1_full`, `37928_15_N1_full`, `37928_90_N1_sub100`.)* **Cancelled / OOM rows (tight §4.4):**

| Case (`cutter`, `Δθ`) | `raw_tris` | `hull_ms` | `bool_ms` | Outcome | `cand_pairs` | `points` | `pieces` / Model B pred |
|---|---:|---:|---:|---|---:|---:|---|
| `39158_5_N1_full` | `336,704` | `3,072.6` | `343,496.3` | `Cancelled` | `4,859,931` | `9,625,256` | `31,867,718` (`197.8 s`) |
| `37967_90_N1_sub300` | `13,196` | `222.9` | `120,302.4` | `Cancelled` | `1,964,252` | `11,344,813` | pred `248.7 s` |
| `39158_90_N1_sub300` | `10,024` | `102.5` | `120,981.9` | `Cancelled` | `1,643,105` | `2,526,660` | pred `217.7 s` |
| `41098_90_N1_sub300` | `12,516` | `161.7` | `120,763.9` | `Cancelled` | `1,288,938` | `7,244,429` | pred `135.7 s` |
| `37928_90_N1_full` | `~52k` | — | — | **OOM (exit `134`)** | — | — | *`2.6%` of old `2M` cap* |

*(Supersedes the earlier `5°`-only Jordan-padded table, which fit `0.005262 * raw_tris^1.273 ms` on 2 cutters and hit `45 s` timeouts on `90°` runs. Notably, `37928_90_N1_full` ran out of memory at only `~52k` raw triangles, showing that raw triangle count alone cannot bound arrangement memory or time when `Δθ_step` is large.)*

**Fitted arrangement models (`n = 14` completed runs, `11` dof; 4 cutters `37928`/`37967`/`37272`/`41098`, 4 angles `5°`/`15°`/`30°`/`90°`; note `7` of the `14` rows are `sub100`/`sub300` partial tools — first `k` faces — not complete cutters):**

- **Model B (primary — `cand_pairs` = `pairs.Count` right after `intersections.pairs` at `mesh_ops/ExactMeshArrangement.cs:2826`, complete before any `intersect()`):**
  $$t_{\text{arr,ms}}(\text{cand\_pairs}, \text{raw\_tris}) = 9.618045 \times 10^{-3} \cdot \text{cand\_pairs}^{1.4985} \cdot \text{raw\_tris}^{-0.4897}$$
  **All 14/14** completed runs fall within ratio **`[0.792, 1.376]`** arr / **`[0.801, 1.464]`** total (with §6.1 hull term `0.00693 * raw_tris`; rounding to 3 decimals `0.009618, 1.498, -0.490` shifts ranges slightly to `[0.799, 1.387]` / `[0.807, 1.475]`). Fit diagnostics: log residual SD `0.163`, exponent SEs `±0.064` (`cand_pairs`) and `±0.055` (`raw_tris`), **leave-one-out arr ratios `[0.754, 1.605]`** (worst: `37928_90_N1_sub100`).

  Cancelled checks: `37967_90_sub300`, `39158_90_sub300`, and `41098_90_sub300` were cut off at `~120 s` below Model B's `135.7–248.7 s` predictions. **`39158_5_N1_full` was cancelled at `343.5 s` vs `197.8 s` arr predicted — `1.74×` is a censored *lower bound* on the true ratio, which may exceed `2×`** (out of budget at default, and hints Model B may under-predict at large `raw_tris`). With `n = 14` (`11` dof) bracketing the in-budget regime (`37928_5_full` and `37928_15_full`), rule `(iii)` is **pinned** as a fixed pre-registered threshold once `C2`/`C3` keep the in-budget set non-empty and density-bounded.
- **Diagnostic alternatives (for comparison):**
  - *Model A (post-arrangement `pieces`):* `6.442039e-3 * pieces^0.990`, ratio `[0.797, 1.309]` (nearly linear in output arrangement pieces).
  - *Model C (`cand_pairs`, `deg`):* `2.296155e-3 * cand_pairs^1.141 * deg^0.354`, ratio `[0.643, 1.387]`.
  - *Fit 1 (`cand_pairs` alone):* `7.722267e-3 * cand_pairs^1.128`, ratio `[0.535, 2.406]` (fails `2×` on `37272_90_N1_sub300`).
  - *Fit 2 (`raw_tris`, `deg` — pre-hull screening of the 200-cutter draw only):* `2.119692e-2 * raw_tris^1.023 * deg^1.008`, ratio `[0.295, 3.024]`. Total `20 s` crossings (with `0.00693 * raw_tris`): `5°`: `135,327`, `15°`: `47,251`, `30°`: `24,049`, `90°`: `8,186` actual raw triangles.
  - *Fit 3 (`5°` only, `n = 4`, 4 cutters):* `1.957461e-1 * raw_tris^0.986`.

### 6.2 What Adaptive Stepping Saves (Pinned Minimum Uniform `N`, Tight §4.4 Bound)

**Pinned adaptive step rule (`B4`, `#6439924711`):** PR 2 uses **minimum uniform integer `N`** in `[1, 1024]` with `Δθ = Δθ_total / N < π` (not power-of-2 bisection!) such that the tight §4.4 bound satisfies `eps_tight(r, Δθ, d_par / N) <= tol * diam` (at runtime using `L_max^+ = roundUp(L_max + 2·BitIncrement(sqrt(3))·eta_k)` and upward rounding). Definitions: `diam` = AABB diagonal length of the tool vertices; `center` = AABB midpoint; `"pitch 1·diam"` = **total** axial travel `d_par = 1.0 * diam` over the full move (`d_par / N` per step).

| Thingi ID (`rz/d`) | `ctr` `90°` `1e-2` | `ctr` `90°` `1e-3` | `ctr` `90°` `1e-4` | `ctr` `179°` `1e-3` | `off10` `90°` `1e-3` | `off10` `90°` `1e-4` |
|---|---:|---:|---:|---:|---:|---:|
| `37928` (`0.3542`) | `4` (`-94%`, J:`5`) | `11` (`-83%`, J:`14`) | `34` (`-47%`, J:`42`) | `21` (`-67%`, J:`27`) | `57` (`-11%`, J:`71`) | `179` (`+180%`, J:`224`) |
| `37967` (`0.4557`) | `4` (`-94%`, J:`5`) | `12` (`-81%`, J:`15`) | `38` (`-41%`, J:`47`) | `24` (`-63%`, J:`30`) | `57` (`-11%`, J:`72`) | `180` (`+181%`, J:`225`) |
| `37272` (`0.4073`) | `4` (`-94%`, J:`5`) | `12` (`-81%`, J:`15`) | `36` (`-44%`, J:`45`) | `23` (`-64%`, J:`28`) | `57` (`-11%`, J:`71`) | `179` (`+180%`, J:`224`) |
| `39158` (`0.2902`) | `3` (`-95%`, J:`4`) | `10` (`-84%`, J:`12`) | `30` (`-53%`, J:`38`) | `19` (`-70%`, J:`24`) | `57` (`-11%`, J:`71`) | `179` (`+180%`, J:`224`) |
| `41098` (`0.3509`) | `4` (`-94%`, J:`5`) | `11` (`-83%`, J:`14`) | `33` (`-48%`, J:`42`) | `21` (`-67%`, J:`26`) | `57` (`-11%`, J:`71`) | `179` (`+180%`, J:`224`) |

*(Parentheses show earlier loose `π/16` Jordan values `J:`. For `5°` centered, all 5 cutters need `N = 1` at `tol = 1e-2..1e-3` (`-98%` vs `N = 64`) and `N = 2..3` at `1e-4` (`-95%..-97%`). For `off10` at `tol = 1e-3`, `41098` needs `57` steps = **`22.99M` tris / `~157.7 s` hulls only**.)*

### 6.3 Trailing-Face Culling Upper Bound (Body-Twist Flux)

Share of faces with `n·ξ(v) < 0` on all 3 vertices (`back`), and with margin `min_v (-n·ξ(v)) > √3·ε_tot` (`mS3`, plus hull-tri share `tSaved`). **Upper bound only** — a local backward-flux test is **not** sound on concave tools without an interior-occupation proof:

| Thingi ID | `ctr_90_N64` `back / mS3 (tSaved)` | `off10_90_N64` `back / mS3 (tSaved)` | `ctr_p_90_N16` `back / mS3 (tSaved)` |
|---|---|---|---|
| `37928` (`1,198`) | `40.7% / 39.2% (39.5%)` | `77.6% / 73.0% (74.4%)` | `47.7% / 41.1% (41.6%)` |
| `37967` (`2,540`) | `48.5% / 47.0% (46.9%)` | `50.4% / 48.5% (48.3%)` | `47.9% / 46.1% (46.3%)` |
| `37272` (`4,450`) | `43.1% / 41.1% (41.5%)` | `17.8% / 15.9% (15.8%)` | `31.3% / 26.5% (26.3%)` |
| `39158` (`8,396`) | **`0.0% / 0.0% (0.0%)`** | `45.3% / 45.3% (46.1%)` | **`1.2% / 1.2% (1.1%)`** |
| `41098` (`9,600`) | **`0.0% / 0.0% (0.0%)`** | `50.0% / 49.1% (49.1%)` | `48.8% / 48.8% (48.8%)` |

**Key finding:** On axisymmetric parts rotated around their own axis (`39158`, `41098`), trailing-face culling saves **`0.0%`**. Even off-axis or on asymmetric tools it is bounded at **`15.8%–74.4%`** (before any concavity proof).

### 6.4 Concrete Cost Plan & Budgets for PR 2 (Opus pt 7)

Naive per-face 48-corner `g3.ConvexHull3` **fails the `20 s` rule in hull construction alone** (`23.4–177.1 s` at `N = 64`; even `41098` at `ctr`, `90°`, `tol = 1e-3`, tight `N_adapt = 11` is `4.44M` tris / `~30.4 s` sequentially). Before scaling PR 2 to `10k`-face tools:

1. **Adaptive step sizing (§6.2, pinned minimum uniform `N`):** pick the smallest uniform `N` meeting `ε_tight <= tol * diam` (cuts centered `90°` by `81%–95%` at `tol = 1e-3..1e-2` and `5°` by `98%` at `1e-3`; surfaces `off10` cost upfront instead of hiding under-refinement).
2. **Replace per-face `Quickhull` on 48 corners:** benchmark deterministic parallel hull building **and** a closed-form/analytic hull of `conv(f_k ∪ f_{k+1}) ⊕ B_∞(ε)` (or `tetra`/`L1-oct` padding, §6.5b), targeting `<= 50 µs/face` instead of `290 µs/face`.
3. **Per-step batching + balanced binary union tree** with `ExactPlanarSimplify` (reusing PR 1's pattern so intermediate overlaps collapse before climbing the tree).
4. **Per-operation budgets (Opus pt 7; NOT per-chunk as in PR 1; `B3` Option A + `#6441984960` `C1`–`C3`):**
   In PR 1 (`ExactMeshSweptVolume.cs:67-80`, `Builder.cs:422, 618, 742`), `MaxPieces` and `MaxCycleEntries` default to `0` (unlimited) and `MaxCycleEntries` is checked only *per chunk*, while all chunks stay resident until `merge_chunk_range` finishes. PR 2 leaves PR 1's existing fields untouched and enforces **per-operation** budgets on every `FromFrames` / `FromCurve` call (all finite, non-zero by default; failing loudly with `SweepStatus.BudgetExceeded` or `SweepStatus.Cancelled` — never OOM or silent hang):

   | Budget option (PR 2) | Scope & accounting unit | Default | When / where checked |
   |---|---|---|---|
   | `MaxRawTriangles` | Upfront **and** incremental triangle count (overflow-safe `checked` / `Int128`) | **`250,000`** *(B3 Option A)* | **Before** any hull: `\|F\| + \|F\| * N * k_max` (`k_max = 92` `L∞`, `68` `L1-oct`, `44` `tetra`; `12` `ChordApprox`), plus per emitted batch / split. Upfront overflow = **listed `BudgetExceeded` refusal** |
   | `ModelB` pair-phase guard (`m = 1.65`) | **Per union-tree node vs remaining budget:** `cand_pairs = pairs.Count` at `ExactMeshArrangement.cs:2826` (`intersections.pairs`), **total** `t_model_ms` (hull + arrangement) | `t_model <= (TimeBudgetMs - elapsed) / 1.65` (`<= 12.12 s` at `elapsed = 0`) | **New internal hook** right after `intersections.pairs` lap (`:2826`), **before** plane construction / `intersect()` (`:2884`). Evaluates the **total** `t_model_ms` (hull + arrangement, not arrangement-only) against remaining budget. Skips `intersect()`, returns `BudgetExceeded` *(exact code → Tier L review in PR 2)* |
   | `MaxLiveCycleEntries` | Peak **resident** entry count (entries, **not** bytes) across all live chunks & union-tree nodes | `4,000,000` | Add on chunk build; subtract when freed after merge; add parent output. Tracks peak watermark; harness records peak managed heap bytes separately |
   | `MaxTotalCycleEntries` | **Cumulative** entry count (entries, **not** bytes) across all chunks + union-tree stages | `16,000,000` | Incremented on every chunk emit and every union-tree node output |
   | `MaxTotalPieces` | Cumulative distinct hull/tet solids fed into exact arrangements across the **whole** call | `2,000,000` | Checked upfront (`\|F\| * N + 1` for `OuterBound`, `3 * \|F\| * N + 1` for `ChordApprox`) and per chunk |
   | `MaxAdaptiveSteps` | Maximum uniform step count `N_adapt` allowed by the pinned minimum-uniform-`N` rule (§6.2, `B4`) | `1,024` | Checked before building hulls (refuses loudly with `BudgetExceeded` if no `N <= MaxAdaptiveSteps` satisfies `tol`) |
   | `TimeBudgetMs` + `CancellationToken` | Linked `CTS` with `CancelAfter(TimeBudgetMs)` *(soft in repair; out-of-budget latency up to `43.5 s`)* | `20,000` ms | Passed into `ExactMeshBoolean.Cancellation`, `w ∈ {0, 1}` prechecks, optional `MeshConvexDecomposition.Cancellation`; polled every `256` faces in hull build. `MeshRoundingRepair` (`ExactMeshBoolean.cs:1081, 1473`, `Builder.cs:524`) does not poll it (bounded by `RoundingMaxPairTests`; out-of-budget cancellation latency reached **`43.5 s`** on `39158_5_N1_full` at `4.86M` pairs: `343.5 s` elapsed on a `300 s` timeout; not an in-budget bound) |

   **Why `MaxRawTriangles = 250,000` + `Model B` guard at `m = 1.65` (`C1`, `C3`, `#6442337095`):**
   - *Raw cap:* At `300,000` (`k_max = 92`), `Fit 2` predicts `ctr_5` has `2/71` (`2.8%`) > `20 s`, **and `ctr_30` admits 1 tool at `Δθ_step = 15°` (`1/1 = 100% > 20 s`, predicted `58.2 s`)**. At **`250,000`**, **zero** `ctr_30` tools enter (`Δθ_step <= 5°` on every in-budget adaptive-`N` case), and on `Fit 2`, **`0/62`** (`ctr_5` / fixed `N=1`) and **`0/22`** (fixed `N=2`) exceed `20 s` (theoretical `N=1` ceiling `floor(250,000 / 93) = 2,688`; largest 200-draw in-budget tool is `|F| = 2,652`).
   - *Why **not** a flat `MaxCandidatePairs = 350,000`:* First, `ExactMeshArrangement.CandidatePairs` (`:2924`/`:2933`) is assigned *after* `intersect()` and excludes degenerate/culled/touch-only/plane-separated pairs (`candidates()` `:3092`ff), so plain AABB sweep-and-prune counts a different superset. Second, because `Model B` scales as `raw_tris^-0.4897`, a flat `350k` cap predicts **`33.7 s`** at `raw = 4k`, **`20.8 s`** at `10.8k`, and **`19.0 s`** at `13k` — admitting small tools (`|F| <= 250`) at `30°–90°` above `20 s`!
   - *`Model B` hook (`C1` + `C3` + `R3` + `R4`):* An internal hook right after `clock.Lap("intersections.pairs")` (`:2826`) reads the exact `pairs.Count` that `Model B` was fitted on, **before** any `intersect()` call (`:2884`), and evaluates the **total hull-plus-arrangement form** of `Model B` (`t_model_ms = 0.00693 * raw_tris + 9.618045e-3 * pairs.Count^1.4985 * raw_tris^-0.4897`; arrangement-only would give `145/149/175/191` instead of `148/154/176/193`). It checks against the **remaining** time budget, refusing with `BudgetExceeded` iff **`t_model_ms(raw_tris, pairs.Count) > (TimeBudgetMs - elapsed) / m`** (`elapsed` = wall time since the `FromFrames` / `FromCurve` call started). Checking remaining budget keeps multi-node (`h >= 2`) calls under `20 s` *while each node's actual/model ratio stays `<= 1.65`* (rather than relying on soft cancellation, whose out-of-budget latency reached **`43.5 s`** on `39158_5_N1_full` at `4.86M` pairs: `343.5 s` on a `300 s` timeout; not an in-budget bound — PR 2 logs cancel-to-return latency per case). Because this edits `mesh_ops/ExactMeshArrangement.cs`, **PR 2 requires exact-code (Tier L) review**.
   - *Choice of margin **`m = 1.65`** (`12.12 s` cutoff at `elapsed = 0`):* Set strictly above the worst **leave-one-out** arr ratio **`1.605`** (`37928_90_N1_sub100`) and max in-sample total ratio **`1.464`**. On the 14 completed runs, it keeps **all 7/7** runs under `11.22 s` and refuses **6/6** runs over `20 s`. *Trade-off:* `37967_5_N1_full` (`14.56 s` actual, `15.51 s` `Model B` total) is conservatively refused (admitting it requires `m <= 1.29`, below the `1.464` max total ratio). On small tools (`|F| = 100 / 200 / 300`, `raw ≈ 4.5k / 8.9k / 13.4k`), `m = 1.65` caps `pairs.Count` at **`183k / 229k / 261k`** (vs `383k / 511k` at `|F| = 1,004 / 2,652`).
   - *Cost of reaching refusal (`C1`):* PR 2 records `t_refusal_ms = t_hull + t_setup + PhaseMilliseconds["intersections.pairs"]`; a `BudgetExceeded` refusal that itself takes `> 20 s` fails the `20 s` rule.
   - *Padding trade-off:* Smaller `k_max = 68/44` admit larger `|F|` under `250,000` (`8/77` and `27/96` > `20 s` on `ctr_5` under `Fit 2`), so default padding stays `L∞`, `k_max = 92`.

   **5-cutter `N_max` at `250,000` (`k_max = 92`):** `37928` (`1,198`): `2`; `37967` (`2,540`): `1`; `37272` (`4,450`): `0`; `39158` (`8,396`): `0`; `41098` (`9,600`): `0`.

   **Pre-registered upfront refusal formula (independent of `cap` or `k_max`):** Upfront refusal triggers iff `|F| * (1 + N * k_max) > MaxRawTriangles` over the committed 200-ID draw (`rows = sorted(csv.DictReader(...), key=lambda r: int(r["id"])); sample200 = random.Random(20261221).sample(rows, 200)`, `statistics.median = 5,990`, `SHA256 = 89f22b421c5b7be41cafe3745abc5e0caa52ac07c162c7c45c2d00648989505a`). Changing `MaxRawTriangles` or `k_max` (`92` `L∞`, `68` `L1-oct`, `44` `tetra`) re-evaluates rule `(ii)` automatically.

   **Upfront raw-cap instantiation at `cap = 250,000`, `k_max = 92` (fixed `N`, 200-cutter draw):** `N=1`: **`138/200` (`69.0%`)**, `62` raw-pass (`sha=a7bea26391c292d1`; `k=68`: `123`, `k=44`: `104`); `N=2`: **`178/200` (`89.0%`)**, `22` raw-pass (`sha=a678242633ee17d5`; `k=68`: `158`, `k=44`: `132`; guard band unpredicted); `N>=4` (`4..64`): **`200/200` (`100.0%`)**, `0` pass (`sha=89f22b421c5b7be4`; `N=4, k=44`: `175/200`). *(Full `3,236`-model `clean_models.csv`, `k=92`: `N=1`: `2,248/3,236` (`69.5%`, `988` raw-pass); `N=2`: `2,910/3,236` (`89.9%`, `326` raw-pass); `N>=4`: `3,236/3,236` (`100.0%`).)*

   **Reported `Model B` (`m = 1.65`, total hull + arrangement) refusal prediction on `ctr_5` (`62` raw-pass tools, `|F| ∈ [1,004..2,652]`, `raw ≈ 44.5*|F|`):** Using the 4 measured `5°` densities (`pairs / |F|`) — *reported only, NOT a kill rule (`R1`)*:
   - `225.5` (`37928_5_full`): **`148/200` refused**, **`52` in-budget** (`sha=818714ba1497d5bb`, largest in-budget `|F| = 2,104`).
   - `237.3` (`37967_5_full`): **`154/200` refused**, **`46` in-budget** (`sha=a5b541c4767cfcb5`).
   - `307.5` (`37272_5_full`): **`176/200` refused**, **`24` in-budget** (`sha=3d2616acd9f8300e`).
   - `356.3` (`41098_5_sub300`): **`193/200` refused**, **`7` in-budget** (`sha=ab14058f154f8906`; `|F| ∈ [1,004..1,100]`).

   **Adaptive-`N` prediction at `cap = 250,000` (`tol = 1e-3`, minimum uniform `N`, tight §4.4 formula; [`swept_volume_rotation_adapt200.py`](swept_volume_rotation_adapt200.py) `--check-sha d3521bd37a2bcba403e71fb169c663081b136edf9c0ef7e322ae4e7c14d90de7`):**
   - `ctr_5`: raw-cap **`138/200`** refused (`62` raw-pass); after `Model B` (`m = 1.65`) guard, **`148..193/200` refused (`7..52` in-budget)** predicted — *reported alongside measured density distribution, never overstated as `62`!*
   - `ctr_30`: **`200/200`** raw-refused at `k=92` (`k=68`: `198`, `k=44`: `174`). All remaining 14 paths (`ctr_90/179`, `ctr_p_5..179`, `off10_5..179`, `off10_p_5..179`): **`200/200`** raw-refused (`sha=89f22b421c5b7be4`; `k=44` at `ctr_p_5`/`off10_5`/`off10_p_5`: `175`).

   **Plain real-data scope at default (`250k` raw + `Model B` `m = 1.65`):** On the 200-tool draw (`|F| >= 1,004`), **only `ctr_5` (and fixed `N = 1` at `5°`) keeps tools in budget: `7..52` real cutters** (`|F| ∈ [1,004..2,104]` at density `225.5`, `5°`; `N >= 4` and Bagger-class wheel cutters refuse with `BudgetExceeded` unless raised). To exercise `30°`/`90°` where `Model B` is tightest, §7 adds a **small-tool stratum (`|F| < 1,000`)**.

   Callers may raise any limit explicitly for offline batch runs; pre-registration and regression tests keep the `20,000 ms` budget and record every individual over-budget in-budget-sized case as a defect under `CLAUDE.md`.
5. **Conservative trailing-face culling** is **optional follow-up**, not the primary lever (`0%` on centered axisymmetric cutters; requires its own global soundness proof).

### 6.5 Measured Cost Alternatives `(a)`, `(b)`, `(c)` on the Same 5 Thingi10K Cutters

Measured with the same standalone Release probe on `37928`, `37967`, `37272`, `39158`, `41098` (zero PR 2 library code, single-threaded, zero arrangement time; `MeshConvexDecomposition` run from `origin/master` with `ConcavityThreshold = 0.05`, `MaxHulls = 64`, `PreventHullOverlap = false`, `CertifyConcavity = true`):

**`(a)` Hulls per convex piece from `MeshConvexDecomposition` (`ctr_90_N64`, `L∞` `8` corners/vertex):**

| Thingi ID | pieces (verts, maxV) | `volRatio` (`maxRelConc`) | `decomp_ms` | `step` tris | `N=64` tris | `hull_ms/step` | `total_s` (`N=64`) |
|---|---:|---:|---:|---:|---:|---:|---:|
| `37928` (`1,198`) | `31` (`1,746`, `161`) | `1.021×` (`0.0451`) | `25,119.3` | `7,858` | `502,912` (**`-85%`**) | `80.4` | `30.27 s` |
| `37967` (`2,540`) | `9` (`1,101`, `267`) | `1.164×` (`0.0441`) | `5,159.4` | `4,338` | `277,632` (**`-96%`**) | `47.6` | `8.21 s` |
| `37272` (`4,450`) | **`BudgetExceeded`** | (`5.298 > 4.313`) | — | — | — | — | — |
| `39158` (`8,396`) | `9` (`1,670`, `249`) | `1.444×` (`0.0364`) | `24,930.7` | `6,044` | `386,816` (**`-98.2%`**) | `85.7` | `30.42 s` |
| `41098` (`9,600`) | `4` (`1,100`, `298`) | **`4.774×`** (`0.0474`) | `5,725.7` | `5,006` | `320,384` (**`-98.8%`**) | `81.4` | `10.93 s` |

- *Proof status for `(a)`:* **Containment (`H1`): YES** (with `PreventHullOverlap = false`, `M = ⋃ Part_j ⊆ ⋃ Hull_j`). **Tight excess (`H2`): NO** — `ConcavityThreshold`-sized inflation is permanent (`volRatio` up to `4.774×` on thin hollow `41098`, independent of `N`). Decomposition itself costs `5.2–25.1 s`, leaves total time at **`30.27 s`** (`37928`) and **`30.42 s`** (`39158`) (N1), and failed `BudgetExceeded` on `37272`.

**`(b)` Tighter padding than the `L∞` cube (`ctr_90_N64`; `s_L1 = √3·ε_k + 3·η_k` encloses `||d_curve||_2 ≤ ε_k`, `||d_round||_∞ ≤ η_k`):**

| Padding (corners/face) | Proof holds? | `37928` avg (`s`) | `37967` avg (`s`) | `37272` avg (`s`, fails) | `39158` avg (`s`, fails) | `41098` avg (`N=64`, `s`) |
|---|---|---:|---:|---:|---:|---:|
| `0-pad` (`6c`) | **NO** | `7.9` (`13.6`) | `8.0` (`15.0`) | `7.6` (`20.7`, `222`) | `7.3` (`37.4`, `698`) | `8.0` (`4.92M`, `47.3`) |
| `tetra` (`24c`, min 3D) | **YES** (`√3× ε_k`, `3× η_k`) | `31.0` (`65.2`*) | `30.4` (`35.4`) | `30.2` (`60.9`, `0`) | `29.0` (`108.8`, `0`) | `29.5` (`18.12M`, `122.1`) |
| `L1-oct` (`36c`) | **YES** (`1× ε_k`, `√3× η_k`) | `36.8` (`21.0`) | `37.2` (`47.0`) | `36.3` (`78.3`, `0`) | `36.2` (`136.4`, `0`) | `37.2` (`22.86M`, `161.7`) |
| `L∞-cube` (`48c`) | **YES** (`1× ε_k`, `1× η_k`) | `43.7` (`23.1`) | `44.0` (`51.2`) | `42.8` (`84.3`, `0`) | `39.7` (`151.3`, `0`) | `42.0` (`25.81M`, `172.4`) |

*\*`37928 tetra` hit a JIT/GC spike (`1,018.6 ms/step`). Trade-off (N2): `tetra` (`24c`) cuts hull tris by `~27%–30%` (not `5.5×`) at the cost of a wider worst-corner padding radius — `3·ε_k + 3√3·η_k` (`√3×` larger on `ε_k`, `3×` larger on `η_k`; `3×` overall if using `s = 3·ε_tot`) vs `√3·ε_k + √3·η_k` for `L∞` (`L1-oct`: `√3·ε_k + 3·η_k`) — raising the `H2` excess term if chosen over `L∞`. `0-pad` fails on `222`/`698` coplanar faces and violates containment.*

**`(c)` Per-face `L∞` hulls ONLY for silhouette faces (sign flip of `n·ξ` across face or shared edge, or grazing `|n·ξ| ≤ tol`):**

| Thingi ID | `ctr_90_N64` sil% (`N=64` tris, `s`) | `off10_90_N64` sil% (`N=64` tris, `s`) | `ctr_p_90_N16` sil% (`N=16` tris, `s`) |
|---|---|---|---|
| `37928` (`1,198`) | `29.5%` (`0.95M`, `6.89 s`) | `32.4%` (`1.05M`, `7.21 s`) | `33.1%` (`0.30M`, `2.02 s`) |
| `37967` (`2,540`) | `18.2%` (`1.31M`, `9.05 s`) | `11.6%` (`0.84M`, `5.85 s`) | `18.2%` (`0.35M`, `2.43 s`) |
| `37272` (`4,450`) | `25.7%` (`3.02M`, `22.83 s`) | `24.6%` (`2.85M`, `20.52 s`) | `23.1%` (`0.78M`, `5.59 s`) |
| `39158` (`8,396`) | **`100.0%`** (`21.36M`, `147.27 s`) | `16.0%` (`3.08M`, `21.06 s`) | `16.5%` (`0.90M`, `6.25 s`) |
| `41098` (`9,600`) | **`100.0%`** (`25.81M`, `175.52 s`) | `4.2%` (`1.07M`, `7.32 s`) | `2.5%` (`0.19M`, `1.22 s`) |

- *Proof status for `(c)`:* **NO** — silhouette-only hulls do **not** preserve the `OuterBound` proof (requires retaining `M_0`/`M_N` plus a global proof that non-silhouette faces stay inside the closed union, failing on concave pockets and mid-step `n(t)·ξ` sign flips). Moreover, centered pure rotation on axisymmetric `39158`/`41098` marks **`100.0%`** of faces as silhouette (`flip = 7,600 / 9,600`).

**Summary of `(a)`–`(c)`:** No single trick keeps both the tight `OuterBound` proof **and** `< 20 s` on `10k × 64`. `(a)` achieves **`6.7×–80.6×`** fewer tris (including `37928` at `6.7×`; **still `30.27 s` / `30.42 s`** total on `37928` and `39158` due to decomposition — **N1**), useful only as an opt-in `DecomposedOuterBound` envelope when `volRatio` is acceptable; `(b)` saves at most `~30%` soundly (`tetra`, wider `H2` excess radius — **N2**); `(c)` saves `68%–98%` off-axis/pitched but `0%` on centered axisymmetric tools and breaks the proof.

### 6.6 Prior Art on Swept-Volume Cost Reduction

How published swept-volume papers keep cost down (papers only; no GPL code):
- **Campen & Kobbelt (SGP 2010):** cull interior elementary VF/EE/FV facets by local coveredness, discretize motion adaptively, and extract boundaries locally rather than globally.
- **Kaul & Rossignac (1992); Barki et al. (2009):** cull non-supporting / non-horizon tentative faces.
- **Hachenberger (2007):** convex decomposition + pairwise sums + Boolean union (slow under exact Nef polyhedra).
- **Abrams & Allen (2000):** emit ruled patches only from silhouette / grazing edges (non-conservative approximation).
- **Sellán et al. (2021):** avoid explicit arrangements via spacetime continuation + implicit SDF (not used here).

---

## 7. Pre-Registration Plan (Issue `#3128`)

- **Hypotheses (on the real returned `DMesh3` output, multi-chunk safe; §4.3.1):**
  - `H1`: On the **real returned `DMesh3`** (with $\delta_{\text{tree}}$ hull padding and `RemovedComponents == 0` enforced at every node, §4.3.1), `OuterBound` misses zero points of the true continuous declared sweep (beyond `delta_pose` only on irrational-pose checks).
  - `H2`: On that real returned `DMesh3`, `OuterBound` excess satisfies the §5.4 bound (`excess <= max_{k,f}(sqrt(3)*(eps_pad + eta_corner) + sqrt(3)*eta_k + eps_k + c*dtheta_k*diam(f)) + delta_tree + delta_oracle + delta_pose`), with $c = 1/2$ for screw and $c = 1$ for `FromCurve` using oscillation $\Delta\theta_k$ (`delta_tree = 0` on the `SafeRounding = false` exact diagnostic hook).

    *(Off-axis nit: on `off10` sweeps where `D_0 ≈ 20·diam`, `δ_tree ≈ (h+1)·1e-5·D_0` reaches `~1e-3·diam` at `h >= 5`, so `δ_tree` padding dominates `H2` excess and adaptive `N` buys nothing once `ε < δ_tree`.)* Sampled excess is a **lower estimate** of the true `sup`; the harness samples **all hull vertices plus face points** (centroids + 3 edge midpoints = 4+ points/face, `seed = 20261221`). *(Harness supplies analytical $\omega_{\max}\Delta t_k$ for $\Delta\theta_k$ on `FromCurve` canaries — **N3**.)*
  - `H2` volume-excess rates (**asymptotic — Opus pt 5**): The bands `[3.5, 4.5]` (`O(Δθ²)`) and `[1.8, 2.2]` (`O(Δθ)`) are **asymptotic only**, not universal at `N = 32 -> 64`:
    - For `E(Δθ) = a·Δθ + b·Δθ²`, the `N -> 2N` ratio is `2(1 + k)/(1 + k/2)` with `k = (b/a)·Δθ(N)`, which lies in **`[1.8, 2.2]` iff `k <= 2/9 ≈ 0.222`**, i.e., **`N >= 4.5·(b/a)·Δθ_total`** (at `Δθ_total = 90°`, `N = 32` fails whenever `b/a > 4.53`).
    - For `E(Δθ) = b·Δθ² + c·Δθ³` (`a = 0`), the `N -> 2N` ratio is `4(1 + m)/(1 + m/2)` with `m = (c/b)·Δθ(N)`, which lies in **`[3.5, 4.5]` iff `m ∈ [-2/9, 2/7]`** (`[-0.222, 0.286]`) **and** `b·Δθ(2N)² >> vol_floor(η + δ_tree)`.
    - Every canary below is gated at `N = 32 -> 64` against its **reference-computed halving ratio (`±15%`)**, and the asymptotic `[3.5, 4.5]` / `[1.8, 2.2]` band is enforced only from the canary's stated **`N_asymp`** onward.
  - `H3`: `ChordApprox` contains every sampled pose $\hat{M}_k$; miss depth is reported without a claimed bound.
- **Blind oracle (separate session, Opus pt 4):**
  - **Pitch `0` (pure rotation) canaries — exact rational Cayley:** On a rational axis with rational Cayley parameter $s = \tan(\theta/2) \in \mathbb{Q}$, rational sub-parameters $s_m \in \mathbb{Q}$ (`64×` sub-steps) lie **exactly** on the continuous circular arc (`delta_pose = 0`).
  - **Pitched-helix canary — rational `FromCurve`, NOT constant-pitch `FromFrames` screw:** Because $\theta(s) = 2\arctan(s)$ is nonlinear in $s$, the exact rational pitched canary is declared as a **`FromCurve`** motion $R(s(t)),\, p_0 + d_\parallel t$ (both $R$ and $p$ exact rational at every rational sub-sample $t_m$, analytical `accelBound`, `delta_pose = 0`).
  - **Constant-pitch `FromFrames` screws & real-data screws (irrational poses):** Evaluate each `64×` sub-sample with **certified interval / ball arithmetic** (e.g., MPFR / `mpmath.iv`) and add the rigorous pose-enclosure radius **`delta_pose`** to `H1` / `H2`.
  - **Sub-sample margin `delta_oracle` (Finding 4 nit):** Fixed `64×` sub-steps, `seed = 20261221`. On `s`-uniform Cayley samples (which are **not** uniform in `θ`), use the **largest angular gap** $\Delta\theta_{\text{sub},\max} = \max_m(\theta(s_{m+1}) - \theta(s_m)) \le 2\Delta s$ (not $\Delta\theta_k / 64$) in $\delta_{\text{oracle}} = \frac{1}{2}\max_k \sqrt{(R_{\max}\Delta\theta_{\text{sub},\max})^2 + d_{\parallel,\text{sub},\max}^2}$; on `θ`-uniform `FromFrames` samples $\Delta\theta_{\text{sub},\max} = \Delta\theta_k / 64$ ($d_{\parallel,k}$ per step `k`, **N2**); on general `FromCurve`, $\frac{1}{2}\max_k v_{\max,k}(\Delta t_k/64)$.
  - The oracle's winding test **must not reuse library arrangement or winding code** (standalone exact rational ray-cast or signed solid-angle sum).
- **Canaries (one unambiguous asymptotic band + `N_asymp` per canary; F5, Opus pts 2, 5, 8):**
  1. **Box solid of revolution** (`axis ∥ edges`, pitch `0`, rational Cayley `90°`): asymptotic **`O(Δθ²)`**, band **`[3.5, 4.5]`** valid from **`N_asymp = 8`** (sector arc deficit `3.977x` at `4 -> 8`, `3.994x` at `8 -> 16`, `3.9996x` at `32 -> 64`). Because default `r = 1e-5` adds a constant `δ_tree` pad volume floor (`~2.7e-4` vs `1.58e-4` sector deficit at `N = 64`), evaluate this rate check via the opt-in **`SafeRounding = false` + `ComputeExactVertices = true` + `ResultExactVertices`** diagnostic hook (or `RoundingMaxDisplacement <= 1e-7`, `58×` headroom).
  2. **Large-pitch helix of slanted-silhouette tetrahedron** (`Δθ = 90°`, pitch `> 0`, rational `FromCurve` $R(s(t)), p_0 + d_\parallel t$, `delta_pose = 0`, plus separate `FromFrames` constant-pitch check with ball-arithmetic `delta_pose`): asymptotic **`O(Δθ)`**, band **`[1.8, 2.2]`** from **`N_asymp = max(8, ceil(4.5 * (b/a) * Δθ_total))`**. Before PR 2 coding, compute `b/a` by fitting `E(Δθ) = a·Δθ + b·Δθ²` from an independent reference volume script at `N = 64, 128, 256` and commit those reference values in the test/oracle header (Finding 5 nit).
  3. **Pure-rotation slanted-silhouette tetrahedron** (pitch `0`, rational Cayley `90°`): asymptotic **`O(Δθ)`**, band **`[1.8, 2.2]`** valid from **`N_asymp = 8`** (twisted quad §5.3: `1.981x` at `4 -> 8`, `1.995x` at `8 -> 16`, `1.999x` at `32 -> 64`; if `eps_tot` padding adds `b·Δθ²`, enforce `N >= max(8, ceil(4.5 * (b/a) * Δθ_total))`).
  4. **Vertex on rotation axis** (must succeed cleanly with exact cancellation / containment).
  5. **`Δθ = π` half-turn refusal** (must refuse via `!(w- > 0)` / `!(dtheta+ < π)`; shortest-arc ScLERP canonicalizes raw `q_rel.w < 0` to `w >= 0` — **Opus pt 2**, long-way refusal dropped; separate test verifies raw `q_rel.w < 0` takes the short arc `< π` instead of refusing).
  6. **Thin tool inverted by rounding** (must refuse via R4 exact `w(M̂_k) ∈ {0, 1}` precheck).
  7. **`Similarity.All()` & UTM-offset invariance (Opus pt 8, `#6439546806` nit):** (a) pure **`2^k` scaling** must be **bit-identical** after unscaling by `2^-k`; (b) an **exact-representable** large shift (`fl(v + offset) == v + offset`) has symmetric Hausdorff distance bounded by `2·√3·(η_utm + η_origin) + (√3+1)·δ_tree` on the real `DMesh3` (`δ_tree = 0` on the exact hook); (c) a non-exact `~1e6` UTM shift adds input quantization **`2·√3·η_input`** (`η_input = ulp(max|v + offset|)`).
  8. **Mutant canaries:** `ε = 0`, option-(b) rounding, `η = 0`, and `δ_tree = 0` on a multi-chunk call (each must be killed by `H1` / oracle or rounding check).
- **Real data (fixed selection & primary config, Opus pt 8, `#6439546806`, `#6439924711` `B4`):**
  - Exact 200-cutter draw: `rows = sorted(csv.DictReader(l for l in open("benchmarks/BooleanComparison/thingi-pairs/clean_models.csv") if not l.startswith("#")), key=lambda r: int(r["id"])); sample200 = random.Random(20261221).sample(rows, 200)` (`statistics.median = 5,990`, `SHA256 = 89f22b421c5b7be41cafe3745abc5e0caa52ac07c162c7c45c2d00648989505a`; full sorted 200-ID list and 200-row adaptive-`N` table committed in `#3128`; fetched outside repo).
  - **Runner step 0 (`B4`):** before the PR 2 real-data run, the runner executes `python3 -I docs/internal/design/swept_volume_rotation_adapt200.py <mesh_dir> --check-sha d3521bd37a2bcba403e71fb169c663081b136edf9c0ef7e322ae4e7c14d90de7` to regenerate and verify the committed 200-row table directly on the runner.
  - **Primary configuration (`B4` pinned rule):** **minimum uniform `N`** in `[1, 1024]` with `Δθ = Δθ_total / N < π` (not bisection!) satisfying `eps_tight(r, Δθ, d_par / N) <= 1e-3 * diam` (with `diam` = AABB diagonal, `center` = AABB midpoint, `"pitch 1·diam"` = total axial travel over the move; runtime adds `2·BitIncrement(sqrt(3))·eta_k` to `L_max^+` and rounds upward).

    Seeded screw paths: `Δθ ∈ {5°, 30°, 90°, 179°}`, axis through `center` and `+10×` `diam`, pitch `0` and `1×` `diam`, plus **fixed-`N` sweeps** (`N ∈ {1, 2, 4, 8, 16, 32, 64}`) reported alongside.

    **Plain scope at default (`250k` raw + `Model B` `m = 1.65`):** On the 200-tool draw (`|F| >= 1,004`), **only `ctr_5` (and fixed `N = 1` at `5°`) keeps tools in budget: `7..52` real cutters** (`|F| ∈ [1,004..2,104]` at density `225.5`, `5°`; `N >= 4` and the other 15 adaptive paths keep **`0`**). On `off10`, `δ_tree` can also rival `ε = 1e-3·diam` at `h >= 5`.
  - **Small-tool stratum (`|F| < 1,000`, `C3`, `R2`):** Because `clean_models.csv` has a `>= 1,000`-face floor (only `73464` at `1,000` sits below `1,004`), PR 2 adds a dedicated stratum of **clean, closed, manifold, PWN, non-self-intersecting Thingi10K meshes with `|F| < 1,000`** (`NotCleanReason == ""`, fetched outside repo). **Runner step 0 (before the PR 2 sweep):** compute the candidate ID list at a **named commit** and post the list and its **`SHA256`** to `#3128` **before** the sweep runs; then sample `random.Random(20261221).sample(rows, min(40, len(rows)))` from that pinned list (sorted by `int(id)`), swept at **fixed `N = 1`, `Δθ ∈ {30°, 90°}`** (centered Z axis, pitch `0`), exercising the region where `Model B` is tightest (`|F| = 100..300`, `max pairs.Count = 183k..261k`).

    *(Only **real, non-decimated** runs count toward the `>= 10` in-budget small-tool floor below; real data is required for the verdict. If Thingi10K metadata yields `< 20` clean models below `1,000` faces, `20` deterministic decimated closed-manifold copies of the smallest `20` tools from the 200-draw at `target |F| ∈ {100, 300, 600}` may be added as `synthetic-decimated` diagnostics only — never counted toward the floor.)*
  - Bagger 288 full wheel cutter: slew `-25°..+25°`, pitch `+5°..-5°`, `N ∈ {2..64}`, standalone and terrain subtraction. *(Runs under explicit caller-raised offline budget if above `250k` / `Model B` `m = 1.65`; default PR 2 calls refuse with `BudgetExceeded`.)*
  - **Default size budget (`B3` Option A + `C1`/`C3`/`R3`/`R4`, §6.4):** `MaxRawTriangles = 250,000` (upfront **`|F| * (1 + N * k_max) > MaxRawTriangles`**) **plus** **`Model B` remaining-budget pair-phase guard** inside a new internal hook right after `intersections.pairs` (`mesh_ops/ExactMeshArrangement.cs:2826`, before `intersect()`): evaluate the **total hull-plus-arrangement** `t_model_ms(raw_tris, pairs.Count)` and refuse with `BudgetExceeded` iff **`t_model_ms(raw_tris, pairs.Count) > (TimeBudgetMs - elapsed) / 1.65`** (`<= 12.12 s` at `elapsed = 0`; bounds multi-node calls *while each node's actual/model ratio stays `<= 1.65`*, rather than relying on soft cancellation whose out-of-budget latency reached `43.5 s` on `39158_5_N1_full` at `4.86M` pairs; exact code → Tier L review in PR 2).
- **Kill rules (restated per `#7907831607`, `#6439546806`, `#6439924711`, `#6441984960`, `#6442337095`, and `#6442551775`):**
  - **(i) Correctness (all in-budget cases):** any `OuterBound` oracle miss on the **real returned `DMesh3`** (beyond `delta_pose` on irrational poses), any `ChordApprox` sampled-pose miss, excess above the §5.4 bound (`+ delta_tree + delta_oracle + delta_pose`), `RemovedComponents > 0` or `K_node > K_max` silently accepted, canary halving ratio outside `±15%` of its reference ratio at `N = 32 -> 64` or outside its asymptotic band at `>= N_asymp`, unlisted refusal or `not_clean`, `volume_decreased`, nondeterminism, or exception.
  - **(ii) Deterministic refusal formula, per-case `Model B` consistency & non-vacuity (`C2`, `R1`, `R2`):**
    1. *Upfront raw cap:* pre-register **`|F| * (1 + N * k_max) > MaxRawTriangles`** over the 200-ID draw (and committed `N_adapt` table, `SHA256 = d3521bd3...90de7`, runner step 0). At `250,000`, `k_max = 92`: `N = 1` & `ctr_5` raw-refuse `138/200` (`sha=a7bea26391c292d1`); `N = 2` raw-refuses `178/200` (`sha=a678242633ee17d5`); `N >= 4` & other 15 adaptive paths raw-refuse `200/200` (`sha=89f22b421c5b7be4`). Any mismatch is a kill.
    2. *Per-case `Model B` (`m = 1.65`, total hull + arrangement) consistency kill (`R1`):* **kill** if any refusal or admission fails to match **`t_model_ms(logged raw_tris, logged pairs.Count) > (TimeBudgetMs - logged elapsed) / 1.65`**, recomputed from the logs. The `ctr_5` band **`148..193 / 200` refused (`7..52` in-budget)** from the 4 measured `5°` densities (`225.5`: `148`, `sha=818714ba1497d5bb`; `237.3`: `154`, `sha=a5b541c4767cfcb5`; `307.5`: `176`, `sha=3d2616acd9f8300e`; `356.3`: `193`, `sha=ab14058f154f8906`) is a **reported prediction only** (NOT a kill; a miss is reported with the measured density distribution).
    3. *Non-vacuity kill (`R2`):* **kill** if fewer than **`5` real `ctr_5` tools** from the 200-draw **or** fewer than **`10` real (non-decimated) in-budget runs** from the pinned small-tool stratum (`|F| < 1,000`, `30°`/`90°`) remain in budget, so rule `(iii)` cannot pass vacuously. `synthetic-decimated` runs are diagnostics only and do not count toward the floor.
  - **(iii) Time per fixed `N`, multi-node calls, size/pair class & refusal-reach cost (`C1`, `C3`, `R3`, `R4`):** kill if **`> 10%` of in-budget cases exceed `20 s`** (including multi-node `h >= 2` calls, bounded via remaining-budget `Model B` hook while each node stays `<= 1.65×` predicted, rather than soft cancellation whose out-of-budget latency reached `43.5 s` at `4.86M` pairs), OR any in-budget case exceeds **`2×` the pinned total `Model B` cost model** (`raw_tris` = actual emitted `M_0 + hull` tris; `cand_pairs` = `pairs.Count` at `ExactMeshArrangement.cs:2826`; summed across union-tree nodes when `h >= 2`):
    $$t_{\text{model,ms}}(\text{raw\_tris}, \text{cand\_pairs}) = 0.00693 \cdot \text{raw\_tris} + 9.618045 \times 10^{-3} \cdot \text{cand\_pairs}^{1.4985} \cdot \text{raw\_tris}^{-0.4897}$$
    OR any `BudgetExceeded` refusal itself takes `t_refusal_ms = t_hull + t_setup + PhaseMilliseconds["intersections.pairs"] > 20,000 ms` (`C1`). **A case admitted by both budgets (`MaxRawTriangles` and `Model B`) that ends `Cancelled` counts as an in-budget case at its full wall time from call to return (including cancel-to-return latency); it counts toward both the `> 10%` (`> 20 s`) rule and the `2× t_model` rule, and opens a defect issue as a guard miss (`R4`). Log the cancel-to-return latency per case.** Every individual in-budget case (or refusal) `> 20 s` opens a defect issue under `CLAUDE.md`. *(All 14 fit runs in `[0.792, 1.376]` arr / `[0.801, 1.464]` total, LOO `[0.754, 1.605]`; re-baselined only when hull or arrangement changes. Old `"median > 10× PR 1"` rule dropped — **N3**.)*
  - **(iv) Deferred to a later arrangement-speed package *(NOT a PR 2 target / NOT a PR 2 kill rule; `B3` Option A)*:** Raising the default `MaxRawTriangles` back to earn `<= 50%` refusal at `N = 8` on the fixed 200-cutter draw (`>= 4,404,312` for `L∞` `k_max = 92`, `>= 3,256,920` for `L1-oct` `k_max = 68`, or `>= 2,109,528` for `tetra` `k_max = 44`) moves to a follow-on package targeting arrangement and chunking speed.

    In that package, **`measured MaxRawTriangles`** is defined as the **largest cap `M*`** at which rule `(iii)` holds on the in-budget 200-cutter draw (so raising a default without speeding up hull/arrangement cannot satisfy it). Blind counter-review of code and oracle remains required before the PR 2 verdict.

---

## 8. Cross-Check Status (Originally §7; Through Review `#6442551775`)

| # | Cross-check item | Status |
|---|---|---|
| 1 | Screw bound (`Fix A`, `R2`, `F1`–`F4`, Opus pts 2–3, 8) | **Fixed:** shortest-arc ScLERP (`q_rel.w >= 0`, raw `w < 0` flipped not refused, `Δθ = π` refused); `delta_prod = roundUp(4γ_4 + 4·Double.Epsilon)` added to `delta_q` (`0/10k` unit & non-unit, tiny steps to `1e-16`); interval `delta_n`, scaled L2 norm + `BitIncrement(ScaleB)`, `halfPiUp`, `!(dtheta+ < π)`; `0` fails `(0°, 179.9°]` & `10k` non-unit. |
| 2 | Real-output rounding & `δ_tree` (`R3`, `F2`, `#6439546806` **A**, `#6439924711` **A1/A2**, `#6441984960` nits) | **PASS (+ 2 rigor nits fixed):** **§4.3.1** per-chunk base coverage (**A1**), code-derived edit proof (**A2**), shared homotopy `Z = ∂(H_R - H_N)` for `try_zip`/`zip_strip` (no strict `c' < d'`), runtime `nextUp` bump for `h·δ_node + δ_world <= δ_tree`, `RemovedComponents == 0`, exact diagnostic hook. |
| 3 | `M̂_0` skin & masking (`R4`, `R5`) | **Fixed:** linear-homotopy proof + per-chunk `δ_tree` base coverage + mandatory exact `w(M̂_0) ∈ {0, 1}` precheck (`w(M̂_k)` per step in `ChordApprox`) + explicit $C^{\text{out}}$ / $C^{\text{chord}}$ formulas. |
| 4 | Cost, arrangement fit, `(a)`–`(c)`, budgets (`#6439924711` **B3**, `#6441984960` **C1–C3**, `#6442337095` **R1–R3**, `#6442551775` **R4**) | **Fixed:** `MaxRawTriangles = 250,000` + total (hull + arrangement) `Model B` hook after `intersections.pairs` (`:2826`, `m = 1.65`, against remaining budget `TimeBudgetMs - elapsed`, Tier L PR 2 review; out-of-budget `43.5 s` cancel latency noted); per-case consistency kill (`148..193/200` `ctr_5` band reported only, largest `|F| = 2,104`); pinned small-tool pool step 0 + real-only floor; multi-node & admitted `Cancelled` cases (full wall time + per-case cancel-to-return latency log) in rule `(iii)`; rule `(iv)` deferred; `39158` censored `>= 1.74×`. |
| 5 | `ChordApprox` miss & on-axis (`R1`) | **Fixed:** mandatory API warning ($O(\Delta\theta)$ miss, no bound); math PASS for on-axis vertices (code path tested in PR 2). |
| — | `H2`, oracle, `B4` `N_adapt` script & kills (`#6439924711` **B4**) | **PASS:** `diam(f)` + `(√3+1)·δ_tree` + off-axis note; Cayley `Δθ_sub_max <= 2Δs`; canary 1 exact hook / canary 2 `b/a` pre-coding / canary 7 exact+non-exact shifts; **pinned minimum uniform `N`** + committed runner step-0 `swept_volume_rotation_adapt200.py` (`SHA256 = d3521bd3...90de7`). |

*Label mapping note:* `R1`–`R8` match `b0f0e322`; items 1–6 match `1ae5f1f2`; `F1`–`F5`/`N1`–`N5` match `ebd85e40`; Opus pts 1–8 match `7906281736` (`368860dd`); `#7907831607` (`577c925e`) closed hook/cancellation/IDs/N1–N3; `#6439546806` (`fdaf9df7`) introduced `(A)`/`(B)`; `#6439924711` (`aead48b5`/`ac52ae61`) fixed `A1`, `A2`, `B4`; `fd761f9c` added `B3` Option A; `47d2b5da` resolved `#6441984960` (`C1`–`C3` + nits); `3e921f91` resolved `#6442337095` (`R1`–`R3` + nits); this commit resolves **`#6442551775` (`R4`)**.
