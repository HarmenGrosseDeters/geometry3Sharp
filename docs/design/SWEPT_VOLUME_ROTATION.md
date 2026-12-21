# Exact Polyhedral Swept Volumes — PR 2: 6-DOF Rigid Rotation Design & Proof Note

Status: **Opus delta review findings from `577c925e` (#7907831607) applied — ready for final delta check.** Pre-registration issue: `#3128` (synced at this revision). Do **not** write PR 2 rotation code until PR `#3093` is signed off and merged.

Companion to [SWEPT_VOLUME.md](SWEPT_VOLUME.md) (PR 1 translational `ExactMeshSweptVolume`, merged via `#3088`). Uses `g3.ConvexHull3` (merged via `#3087`).

Reproducible script for the numbers below (stdlib only, no dependencies): [`swept_volume_rotation_checks.py`](swept_volume_rotation_checks.py) (`python3 -I docs/design/swept_volume_rotation_checks.py`).

---

## 1. Scope, API & Kinematics

**Exact 2-cycle only (owner decision 2026-12-18):** No implicit SDF or spacetime-continuation mode (patent avoidance; see [SWEPT_VOLUME.md](SWEPT_VOLUME.md) §2).

Planned API extensions on `g3.ExactMeshSweptVolume`:

- `FromFrames(DMesh3 tool, IReadOnlyList<Frame3d> frames, RotationMode mode = RotationMode.OuterBound, ...)` — interpolates consecutive frames with **shortest-arc constant-speed screw motion (ScLERP)** by default (single revolute hinge). Because `q` and `-q` represent the same rotation in `SO(3)`, PR 2 canonicalizes the relative quaternion `q_rel = fl(conj(q_k) * q_{k+1})` to `w >= 0` (`Δθ ∈ (0, π)`); raw `q_rel.w < 0` is canonicalized, **not** refused (**Opus pt 2**). Callers needing a rotation `>= π` must subdivide it into steps `< π`. Ambiguous half-turn `Δθ = π` (`!(w- > 0)` or `!(dtheta+ < π)`) is **refused** (**R6**).
- `FromCurve(DMesh3 tool, Func<double, Frame3d> curve, double t0, double t1, double maxDeviation, Func<double, double, double> accelBound, ...)` — evaluates arbitrary articulated motions. **Required for the lignite Bagger 288 bucket wheel**, because a slewing **and** pitching boom is two revolute joints (and wheel spin is a **third** rotation — **R7**).
- **Declared-motion contract (R7):** On the **exact unrounded 2-cycle**, `OuterBound` encloses the **declared interpolated motion** (`ScLERP` for `FromFrames`, caller curve for `FromCurve`), **not** an unmodeled machine controller. A 5-axis CNC interpolates linearly in joint space (not ScLERP), so `FromFrames` is **not** gouge-safe for it — pass its exact joint-interpolated `FromCurve`.
- `FromCurve` caller contract (**R7**): `accelBound(ta, tb)` must return a certified upper bound on $\sup_{\tau \in [t_a, t_b]} \sup_{q \in M} \|\ddot{T}(\tau)(q)\|_2$ (by convexity and affinity, achieved at the vertices of $M$), and steps must be split at every $C^2$ kink (no kinks inside `[t_k, t_{k+1}]`).
- `RotationMode` enum (pre-registered declared side; see §2): `OuterBound` (**default**) and `ChordApprox` (opt-in).

---

## 2. Pre-Registered Declared Side

| Mode | Side relative to declared sweep $SV(M, T)$ | Guarantee | Intended use |
|---|---|---|---|
| `OuterBound` (default) | **Exact unrounded 2-cycle:** strict superset ($SV(M, T) \subseteq \text{out}_{\text{exact}}$). **Default rounded `DMesh3`:** superset up to rounding bound | Zero-miss on exact/work-frame output; default `DMesh3` may shift by rounding/repair bound (below). Excess bounded per §5.4 | CNC gouge checking (use exact output or subtract rounding margin; exact machine curve), dig accounting, collision clearance |
| `ChordApprox` (opt-in) | **Two-sided approximation** (cuts inside arcs **and** slanted edges) | Sampled-pose containment only ($w(C) \ge \max_k w(\hat{M}_k)$); **no bound on missing material** (**R1**) | Visualization, fast previews, parity benchmarks |

**Exact-cycle output path & rounded-output caveat (Opus pt 1):** In PR 1 (`mesh_ops/ExactMeshSweptVolume.Builder.cs:480-540`), the boolean runs in a shifted/power-of-two-scaled work frame and rounds back to IEEE-754 `double` (`unscale_mesh`). When `originWorld != 0` and repair triggers, `MeshRoundingRepair` sets `worldMaxDisp = min(1e-5, 1e-3 * toolDiagCheck / checkDiag)` (`Builder.cs:514-522`), bounding absolute movement to `worldMaxDisp * checkDiag = min(1e-5 * checkDiag, 1e-3 * toolDiagCheck)` in `checkMesh`'s scaled frame (plus work-frame `ExactMeshBoolean` rounding when `SafeRounding = true`).

To avoid certifying an unexposed object, PR 2 **must** expose an opt-in exact work-frame boundary output (internal/public hook returning the unrounded 2-cycle vertices before `unscale_mesh` and `MeshRoundingRepair`). `H1` and `H2` test that exact output directly. Default rounded `DMesh3` output is certified for CNC gouge checking only when the caller subtracts the rounding/repair displacement bound from tool clearance (or uses the exact output path).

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
4. **Full continuous sweep containment (exact unrounded cycle; Opus pt 1):** Let $y \in M(t^*)$ for some $t^* \in [t_0, t_N]$. If $y \in M(t_0)$, item (3) places $y$ in $\hat{M}_0 \cup \bigcup_f \widetilde{H}_0(f)$. Otherwise $t_0^* = \inf\{t \in [t_0, t^*] : y \in M(t)\}$ lies in some $[t_k, t_{k+1}]$ with $y \in \partial M(t_0^*)$ (compactness of $M$, continuity of $T$), so item (2) places $y$ in $\bigcup_f \widetilde{H}_k(f)$, giving $w(C^{\text{out}}, y) \ge 1$. *(This holds on the exact unrounded 2-cycle; see §2 for the post-arrangement `MeshRoundingRepair` caveat.)*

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

All numbers below are reproduced by `python3 -I docs/design/swept_volume_rotation_checks.py`.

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
- **Combined certified one-sided Hausdorff excess bound (tightened to `diam(f)`, Opus pt 6):**
  $$\sup_{x \in C^{\text{out}}} \operatorname{dist}_2\bigl(x, SV(M, T)\bigr) \;\le\; \max_{k,\,f}\Bigl(\sqrt{3}\,\bigl(\varepsilon_{\text{tot}}(f) + \eta_{\text{corner}}(f)\bigr) + \sqrt{3}\,\eta_k(f) + \varepsilon_k(f) + c\,\Delta\theta_k\,\operatorname{diam}(f)\Bigr),$$
  with $c = \frac{1}{2}$ for screw and $c = 1$ for `FromCurve` using oscillation $\Delta\theta_k$.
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

### 6.2 What Adaptive Stepping Saves (Exact §4.4 Bound)

Minimum uniform `N_adapt` so `max_f ε_screw(f) <= tol × diam` (compared to fixed `N = 64`):

| Thingi ID | `ctr` `90°` `tol=1e-2` | `ctr` `90°` `tol=1e-3` | `ctr` `90°` `tol=1e-4` | `ctr` `179°` `tol=1e-3` | `off10` `90°` `tol=1e-3` | `off10` `90°` `tol=1e-4` |
|---|---:|---:|---:|---:|---:|---:|
| `37928` (`R/d=0.35`) | `5` (`-92%`) | `14` (`-78%`) | `42` (`-34%`) | `27` (`-58%`) | `71` (**`+11%`**) | `224` (**`+250%`**) |
| `37967` (`R/d=0.46`) | `5` (`-92%`) | `15` (`-77%`) | `47` (`-27%`) | `30` (`-53%`) | `72` (**`+13%`**) | `225` (**`+252%`**) |
| `37272` (`R/d=0.41`) | `5` (`-92%`) | `15` (`-77%`) | `45` (`-30%`) | `28` (`-56%`) | `71` (**`+11%`**) | `224` (**`+250%`**) |
| `39158` (`R/d=0.29`) | `4` (`-94%`) | `12` (`-81%`) | `38` (`-41%`) | `24` (`-63%`) | `71` (**`+11%`**) | `224` (**`+250%`**) |
| `41098` (`R/d=0.35`) | `5` (`-92%`) | `14` (`-78%`) | `42` (`-34%`) | `26` (`-59%`) | `71` (**`+11%`**) | `224` (**`+250%`**) |

*(For `5°` centered, all 5 cutters need only `N = 1` at `tol = 1e-2..1e-3` — `-98%` vs `N = 64` — and `N = 3` at `1e-4`. For `off10` at `tol = 1e-3`, `41098` needs `71` steps = **`28.6M` tris / `~197 s` hulls only**.)*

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

Naive per-face 48-corner `g3.ConvexHull3` **fails the `20 s` rule in hull construction alone** (`23.4–177.1 s` at `N = 64`; even `41098` at `ctr`, `90°`, `tol = 1e-3`, `N_adapt = 14` is `5.65M` tris / `~38.7 s` sequentially). Before scaling PR 2 to `10k`-face tools:

1. **Adaptive step sizing (§6.2):** drive `Δθ_k` from a target `ε` budget (cuts centered `90°` by `77%–94%` and `5°` by `98%`; surfaces `off10` cost upfront instead of hiding under-refinement).
2. **Replace per-face `Quickhull` on 48 corners:** benchmark deterministic parallel hull building **and** a closed-form/analytic hull of `conv(f_k ∪ f_{k+1}) ⊕ B_∞(ε)` (or `tetra`/`L1-oct` padding, §6.5b), targeting `<= 50 µs/face` instead of `290 µs/face`.
3. **Per-step batching + balanced binary union tree** with `ExactPlanarSimplify` (reusing PR 1's pattern so intermediate overlaps collapse before climbing the tree).
4. **Per-operation budgets (Opus pt 7; NOT per-chunk as in PR 1):**
   In PR 1 (`ExactMeshSweptVolume.cs:67-80`, `Builder.cs:422, 618, 742`), `MaxPieces` and `MaxCycleEntries` default to `0` (unlimited) and `MaxCycleEntries` is checked only *per chunk*, while all chunks stay resident until `merge_chunk_range` finishes. PR 2 leaves PR 1's existing fields untouched and enforces **per-operation** budgets on every `FromFrames` / `FromCurve` call (all finite, non-zero by default; failing loudly with `SweepStatus.BudgetExceeded` or `SweepStatus.Cancelled` — never OOM or silent hang):

   | Budget option (PR 2) | Scope & accounting unit | Default | When / where checked |
   |---|---|---|---|
   | `MaxRawTriangles` | Upfront **and** incremental triangle count (overflow-safe `checked` / `Int128`) | **`2,000,000`** *(Option A)* | **Before** any hull: `\|F\| + \|F\| * N * k_max` (`k_max = 92` `L∞`, `68` `L1-oct`, `44` `tetra`; `12` `ChordApprox`), plus per emitted batch / split. Upfront overflow = **listed `BudgetExceeded` refusal** |
   | `MaxLiveCycleEntries` | Peak **resident** entry count (entries, **not** bytes) across all live chunks & union-tree nodes | `4,000,000` | Add on chunk build; subtract when freed after merge; add parent output. Tracks peak watermark; harness records peak managed heap bytes separately |
   | `MaxTotalCycleEntries` | **Cumulative** entry count (entries, **not** bytes) across all chunks + union-tree stages | `16,000,000` | Incremented on every chunk emit and every union-tree node output |
   | `MaxTotalPieces` | Cumulative distinct hull/tet solids fed into exact arrangements across the **whole** call | `2,000,000` | Checked upfront (`\|F\| * N + 1` for `OuterBound`, `3 * \|F\| * N + 1` for `ChordApprox`) and per chunk |
   | `MaxAdaptiveSteps` | Total motion segments `N_adapt` allowed after adaptive subdivision (prevents runaway subdivision on `off10` / high-curvature `FromCurve`) | `1,024` | Checked on every step split before queuing sub-intervals |
   | `TimeBudgetMs` + `CancellationToken` | Linked `CancellationTokenSource` with `CancelAfter(TimeBudgetMs)` covering the whole call | `20,000` ms | Passed into `ExactMeshBoolean.Cancellation`, `w ∈ {0, 1}` exact prechecks, any optional `MeshConvexDecomposition.Cancellation`, and polled every `256` faces in hull build (`BudgetExceeded` on timeout, `Cancelled` on caller token) |

   **Why `MaxRawTriangles = 2,000,000` (Option A, from the 5-cutter data in §6.1):** Across `37928`–`41098`, single-threaded `g3.ConvexHull3` runs at `6.79–7.03 µs/actual raw tri` (mean **`6.93 µs/raw tri`**; `39.7–44.0` actual tris/hull vs `92` worst case). At `2,000,000`, actual hulls cap at `0.67M–0.94M` tris (**`4.69–6.58 s`** hulls only, leaving **`~13.4–15.3 s`** for `ExactMeshArrangement` under `20 s`).

   **5-cutter `N_max` at `2,000,000`:** `37928` (`1,198`): `18` (`0.94M`, `6.58 s`); `37967` (`2,540`): `8` (`0.89M`, `6.07 s`); `37272` (`4,450`): `4` (`0.76M`, `5.34 s`); `39158` (`8,396`): `2` (`0.67M`, `4.69 s`); `41098` (`9,600`): `2` (`0.81M`, `5.53 s`). *(At `4,000,000`, hulls alone take `11.1–13.2 s`; at `1,000,000`, `39158`/`41098` drop to `N_max = 1`.)*

   **Exact 200-cutter draw & projected refusal counts (`\|F\| + \|F\|·N·92 > 2,000,000`):** Drawn with `rows = sorted(csv.DictReader(l for l in open("benchmarks/BooleanComparison/thingi-pairs/clean_models.csv") if not l.startswith("#")), key=lambda r: int(r["id"])); sample200 = random.Random(20261221).sample(rows, 200)` (`statistics.median = 5,990`, `[99] = 5,976`, `[100] = 6,004`, `SHA256 = 89f22b421c5b7be41cafe3745abc5e0caa52ac07c162c7c45c2d00648989505a`).

   Refused counts: `N=1`: `45/200` (`22.5%`; `20.4%` all), `N=2`: `69/200` (`34.5%`; `34.1%`), `N=4`: `104/200` (`52.0%`; `50.3%`), `N=8`: `137/200` (`68.5%`; `69.2%`), `N=16`: `178/200` (`89.0%`; `89.8%`), `N=32/64`: `200/200` (`100.0%`).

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
- **Sellán et al. (2021):** avoid explicit arrangements via spacetime continuation + implicit SDF (excluded here due to patent).

---

## 7. Pre-Registration Plan (Issue `#3128`)

- **Hypotheses:**
  - `H1`: On the **exact unrounded 2-cycle** (via the mandatory exact/work-frame output hook, §2), `OuterBound` misses zero points of the true continuous declared sweep. *(Default rounded `DMesh3` output adds PR 1 work-frame rounding / `MeshRoundingRepair` `worldMaxDisp * checkDiag` displacement; callers needing strict zero-miss CNC gouge checking use the exact output or subtract that margin — **Opus pt 1**.)*
  - `H2`: On that exact output, `OuterBound` excess satisfies the certified §5.4 Hausdorff bound (`excess <= sqrt(3)*(eps_tot + eta_corner) + sqrt(3)*eta_k + eps_k + c*dtheta_k*diam(f) + delta_oracle + delta_pose`), evaluated as **`max` over all steps `k` and faces `f`**, with $c = 1/2$ for screw and $c = 1$ for `FromCurve` using oscillation $\Delta\theta_k$. Sampled excess is a **lower estimate** of the true `sup`; the harness samples **all hull vertices plus face points** (centroids + 3 edge midpoints = 4+ points/face, `seed = 20261221`). *(Harness supplies analytical $\omega_{\max}\Delta t_k$ for $\Delta\theta_k$ on `FromCurve` canaries — **N3**.)*
  - `H2` volume-excess rates (**asymptotic — Opus pt 5**): The bands `[3.5, 4.5]` (`O(Δθ²)`) and `[1.8, 2.2]` (`O(Δθ)`) are **asymptotic only**, not universal at `N = 32 -> 64`:
    - For `E(Δθ) = a·Δθ + b·Δθ²`, the `N -> 2N` ratio is `2(1 + k)/(1 + k/2)` with `k = (b/a)·Δθ(N)`, which lies in **`[1.8, 2.2]` iff `k <= 2/9 ≈ 0.222`**, i.e., **`N >= 4.5·(b/a)·Δθ_total`** (at `Δθ_total = 90°`, `N = 32` fails whenever `b/a > 4.53`).
    - For `E(Δθ) = b·Δθ² + c·Δθ³` (`a = 0`), the `N -> 2N` ratio is `4(1 + m)/(1 + m/2)` with `m = (c/b)·Δθ(N)`, which lies in **`[3.5, 4.5]` iff `m ∈ [-2/9, 2/7]`** (`[-0.222, 0.286]`) **and** `b·Δθ(2N)² >> vol_floor(η)`.
    - Every canary below is gated at `N = 32 -> 64` against its **reference-computed halving ratio (`±15%`)**, and the asymptotic `[3.5, 4.5]` / `[1.8, 2.2]` band is enforced only from the canary's stated **`N_asymp`** onward.
  - `H3`: `ChordApprox` contains every sampled pose $\hat{M}_k$; miss depth is reported without a claimed bound.
- **Blind oracle (separate session, Opus pt 4):**
  - **Pitch `0` (pure rotation) canaries — exact rational Cayley:** On a rational axis with rational Cayley parameter $s = \tan(\theta/2) \in \mathbb{Q}$, rational sub-parameters $s_m \in \mathbb{Q}$ (`64×` sub-steps) lie **exactly** on the continuous circular arc (`delta_pose = 0`).
  - **Pitched-helix canary — rational `FromCurve`, NOT constant-pitch `FromFrames` screw:** Because $\theta(s) = 2\arctan(s)$ is nonlinear in $s$, the exact rational pitched canary is declared as a **`FromCurve`** motion $R(s(t)),\, p_0 + d_\parallel t$ (both $R$ and $p$ exact rational at every rational sub-sample $t_m$, analytical `accelBound`, `delta_pose = 0`).
  - **Constant-pitch `FromFrames` screws & real-data screws (irrational poses):** Evaluate each `64×` sub-sample with **certified interval / ball arithmetic** (e.g., MPFR / `mpmath.iv`) and add the rigorous pose-enclosure radius **`delta_pose`** to `H1` / `H2`.
  - **Sub-sample margin `delta_oracle` (Finding 4 nit):** Fixed `64×` sub-steps, `seed = 20261221`. On `s`-uniform Cayley samples (which are **not** uniform in `θ`), use the **largest angular gap** $\Delta\theta_{\text{sub},\max} = \max_m(\theta(s_{m+1}) - \theta(s_m)) \le 2\Delta s$ (not $\Delta\theta_k / 64$) in $\delta_{\text{oracle}} = \frac{1}{2}\max_k \sqrt{(R_{\max}\Delta\theta_{\text{sub},\max})^2 + d_{\parallel,\text{sub},\max}^2}$; on `θ`-uniform `FromFrames` samples $\Delta\theta_{\text{sub},\max} = \Delta\theta_k / 64$ ($d_{\parallel,k}$ per step `k`, **N2**); on general `FromCurve`, $\frac{1}{2}\max_k v_{\max,k}(\Delta t_k/64)$.
  - The oracle's winding test **must not reuse library arrangement or winding code** (standalone exact rational ray-cast or signed solid-angle sum).
- **Canaries (one unambiguous asymptotic band + `N_asymp` per canary; F5, Opus pts 2, 5, 8):**
  1. **Box solid of revolution** (`axis ∥ edges`, pitch `0`, rational Cayley `90°`): asymptotic **`O(Δθ²)`**, band **`[3.5, 4.5]`** valid from **`N_asymp = 8`** (sector arc deficit `3.977x` at `4 -> 8`, `3.994x` at `8 -> 16`, `3.9996x` at `32 -> 64`) up to the `η` rounding floor.
  2. **Large-pitch helix of slanted-silhouette tetrahedron** (`Δθ = 90°`, pitch `> 0`, rational `FromCurve` $R(s(t)), p_0 + d_\parallel t$, `delta_pose = 0`, plus separate `FromFrames` constant-pitch check with ball-arithmetic `delta_pose`): asymptotic **`O(Δθ)`**, band **`[1.8, 2.2]`** from **`N_asymp = max(8, ceil(4.5 * (b/a) * Δθ_total))`**. Before PR 2 coding, compute `b/a` by fitting `E(Δθ) = a·Δθ + b·Δθ²` from an independent reference volume script at `N = 64, 128, 256` and commit those reference values in the test/oracle header (Finding 5 nit).
  3. **Pure-rotation slanted-silhouette tetrahedron** (pitch `0`, rational Cayley `90°`): asymptotic **`O(Δθ)`**, band **`[1.8, 2.2]`** valid from **`N_asymp = 8`** (twisted quad §5.3: `1.981x` at `4 -> 8`, `1.995x` at `8 -> 16`, `1.999x` at `32 -> 64`; if `eps_tot` padding adds `b·Δθ²`, enforce `N >= max(8, ceil(4.5 * (b/a) * Δθ_total))`).
  4. **Vertex on rotation axis** (must succeed cleanly with exact cancellation / containment).
  5. **`Δθ = π` half-turn refusal** (must refuse via `!(w- > 0)` / `!(dtheta+ < π)`; shortest-arc ScLERP canonicalizes raw `q_rel.w < 0` to `w >= 0` — **Opus pt 2**, long-way refusal dropped; separate test verifies raw `q_rel.w < 0` takes the short arc `< π` instead of refusing).
  6. **Thin tool inverted by rounding** (must refuse via R4 exact `w(M̂_k) ∈ {0, 1}` precheck).
  7. **`Similarity.All()` & UTM-offset invariance (Opus pt 8):** pure **`2^k` scaling** in `Similarity.All()` must be **bit-identical** after unscaling by `2^-k`; **UTM translation offset** (e.g., `|p| ~ 1e6`) has symmetric Hausdorff distance bounded by **`2·√3·(η_utm + η_origin)`** on the exact unrounded cycle (plus work-frame rounding/repair bound on default `DMesh3`).
  8. **Mutant canaries:** `ε = 0`, option-(b) rounding, and `η = 0` (each must be killed by `H1` / oracle or rounding check).
- **Real data (fixed selection & primary config, Opus pt 8 & delta review):**
  - Exact 200-cutter draw: `rows = sorted(csv.DictReader(l for l in open("benchmarks/BooleanComparison/thingi-pairs/clean_models.csv") if not l.startswith("#")), key=lambda r: int(r["id"])); sample200 = random.Random(20261221).sample(rows, 200)` (`statistics.median = 5,990`, `SHA256 = 89f22b42...505a`, full sorted ID list committed in `#3128`; fetched outside repo).
  - **Primary configuration:** **adaptive `N`** targeting `ε_budget = 1e-3 · diam` (§6.2) on seeded screw paths (`Δθ ∈ {5°, 30°, 90°, 179°}`, axis through tool and at `>= 10×` diam, pitch `0` and large), plus **fixed-`N` sweeps** (`N ∈ {1, 2, 4, 8, 16, 32, 64}`) reported alongside. Bagger 288 full wheel cutter: slew `-25°..+25°`, pitch `+5°..-5°`, `N ∈ {2..64}`, standalone and terrain subtraction.
  - **Default size budget (Option A, §6.4):** `MaxRawTriangles = 2,000,000` (`|F| + |F|·N·92 > MaxRawTriangles` fails loudly upfront with **listed `BudgetExceeded` refusal**, not a kill).
- **Kill rules (restated per Opus delta review `#7907831607`):**
  - **(i) Correctness (all in-budget cases):** any `OuterBound` oracle miss on the exact unrounded cycle (beyond `delta_pose` on irrational poses), any `ChordApprox` sampled-pose miss, excess above the §5.4 bound (`+ delta_oracle + delta_pose`), canary halving ratio outside `±15%` of its reference ratio at `N = 32 -> 64` or outside its asymptotic band at `>= N_asymp`, unlisted refusal or `not_clean`, `volume_decreased`, nondeterminism, or exception.
  - **(ii) Deterministic refusal set:** upfront `|F| + |F|·N·92 > MaxRawTriangles` refusal is deterministic in `|F|` and `N`; **any mismatch** between the actual and pre-registered predicted refusal set per `N` (`45/200` at `N=1`, `69/200` at `N=2`, `104/200` at `N=4`, `137/200` at `N=8`, `178/200` at `N=16`, `200/200` at `N=32, 64` for `2,000,000`) is a kill.
  - **(iii) Time per fixed `N` & raw-triangle size class:** kill if **`> 10%` of in-budget cases exceed `20 s`** OR measured time exceeds **`2×` the pre-registered cost model** `t = c * raw_tris + arrangement` (`c = 6.93 µs/raw tri` single-threaded from §6.1; re-baselined only when hull construction changes). Every individual in-budget case `> 20 s` also opens a defect issue under `CLAUDE.md`. *(The old `"median > 10× PR 1"` rule is dropped — **N3**.)*
  - **(iv) Performance target PR 2 must earn (replaces old `> 50%` stop rule):** achieve a measured `MaxRawTriangles` (via faster/analytic/parallel hull building, §6.4 #2) giving **`<= 50%` refusal at `N = 8`** on the fixed 200-cutter draw (`>= 4,404,312` for `L∞` `k_max = 92`, `>= 3,256,920` for `L1-oct` `k_max = 68`, or `>= 2,109,528` for `tetra` `k_max = 44`). Blind counter-review of code and oracle before verdict.

---

## 8. Cross-Check Status (Originally §7; After R1–R8, A–B, Items 1–6, F1–F5, Opus `368860dd` & `#7907831607`)

| # | Cross-check item | Status |
|---|---|---|
| 1 | Screw bound (`Fix A`, `R2`, `F1`–`F4`, Opus pts 2–3, 8) | **Fixed:** shortest-arc ScLERP (`q_rel.w >= 0`, raw `w < 0` flipped not refused, `Δθ = π` refused); `delta_prod = roundUp(4γ_4 + 4·Double.Epsilon)` added to `delta_q` (`0/10k` unit & non-unit, tiny steps to `1e-16`); interval `delta_n`, scaled L2 norm + `BitIncrement(ScaleB)`, `halfPiUp`, `!(dtheta+ < π)`; `0` fails `(0°, 179.9°]` & `10k` non-unit. |
| 2 | Directed rounding & `η_k` (`R3`, `F2`, Opus pt 1) | **Fixed:** option `(b)` removed; `eta_corner` (`<= 2 ulp`, finite `< Double.MaxValue`); interval `delta_n` (`0.5282`/`0.4379`, `0` fails), order `fl(R̂ v + p)`. **Exact work-frame output hook mandated** so `H1`/`H2` test the exact 2-cycle; rounded `DMesh3` CNC gouge claim scoped to rounding/repair margin (§2/§4.3/§7). |
| 3 | `M̂_0` skin & masking (`R4`, `R5`) | **Fixed:** linear-homotopy proof + mandatory exact `w(M̂_0) ∈ {0, 1}` precheck (`w(M̂_k)` per step in `ChordApprox`) + explicit $C^{\text{out}}$ / $C^{\text{chord}}$ formulas. |
| 4 | `ConvexHull3` cost, `(a)`–`(c)`, budgets (Opus pt 7, N1–N3, Option A) | **Measured (§6.1–§6.5):** `41098` `N=64` = `25.81M` tris / `177.06 s` hulls only; `(a)` `6.7×–80.6×` fewer tris (`30.27 s`/`30.42 s` on `37928`/`39158`, permanent concavity); `(b)` `tetra` `-27%..30%` sound (`√3× ε_k`, `3× η_k`); `(c)` `0%` axisymmetric (not sound). `MaxRawTriangles = 2,000,000`, `CancelAfter` wired into `ExactMeshBoolean`/prechecks/decomp, entries-not-bytes noted. |
| 5 | `ChordApprox` miss & on-axis (`R1`) | **Fixed:** mandatory API warning ($O(\Delta\theta)$ miss, no bound); math PASS for on-axis vertices (code path tested in PR 2). |
| — | `H2` excess, oracle, rates & kills (`Fix B`, `F5`, Opus pts 4–6, 8, `#7907831607`) | **Fixed:** `diam(f)`; oscillation `Δθ_k` (`c = 1`, `0/25k`), `c = 1/2` screw (`0/50k`); Cayley `Δθ_sub_max <= 2Δs` + ball/interval `delta_pose`; canary 2 `b/a` pre-computed before coding; exact `random.sample` draw (`median = 5,990`, SHA256); `Similarity.All()` bit-id + UTM `η` bound; restated kill rules (i)–(iv) & adaptive `N` primary. |

*Label mapping note:* `R1`–`R8` match Opus cross-check `b0f0e322`; items 1–6 match Opus delta review `1ae5f1f2`; `F1`–`F5` and `N1`–`N5` match independent delta review `ebd85e40`; Opus pts 1–8 match cross-check `7906281736` (`368860dd`); `#7907831607` (`577c925e`) closes exact-output path, `CancelAfter`, exact 200-ID call/median, UTM tolerance, `N1`–`N3`, and restated kill rules.
