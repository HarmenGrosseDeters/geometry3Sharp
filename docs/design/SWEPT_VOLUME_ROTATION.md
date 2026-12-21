# Exact Polyhedral Swept Volumes — PR 2: 6-DOF Rigid Rotation Design & Proof Note

Status: **Measured cost alternatives `(a)`–`(c)` (§6.5), prior-art line (§6.6), and all 8 Opus cross-check findings from `368860dd` applied.** Pre-registration issue: `#3128` (synced). Do **not** write PR 2 rotation code until PR `#3093` is signed off and merged.

Companion to [SWEPT_VOLUME.md](SWEPT_VOLUME.md) (PR 1 translational `ExactMeshSweptVolume`, merged via `#3088`). Uses `g3.ConvexHull3` (merged via `#3087`).

Reproducible script for the numbers below (stdlib only, no dependencies): [`swept_volume_rotation_checks.py`](swept_volume_rotation_checks.py) (`python3 -I docs/design/swept_volume_rotation_checks.py`).

---

## 1. Scope, API & Kinematics

**Exact 2-cycle only (owner decision 2026-12-18):** No implicit SDF or spacetime-continuation mode (patent avoidance; see [SWEPT_VOLUME.md](SWEPT_VOLUME.md) §2).

Planned API extensions on `g3.ExactMeshSweptVolume`:

- `FromFrames(DMesh3 tool, IReadOnlyList<Frame3d> frames, RotationMode mode = RotationMode.OuterBound, ...)` — interpolates consecutive frames with **shortest-arc constant-speed screw motion (ScLERP)** by default (single revolute hinge). Because `q` and `-q` are identical in `SO(3)`, PR 2 canonicalizes the relative quaternion `q_rel = conj(q_k) * q_{k+1}` to `w >= 0` (`Δθ ∈ (0, π)`); rotations `> π` must be subdivided by the caller into steps `< π`. Ambiguous `Δθ = π` (`!(w- > 0)` or `!(dtheta+ < π)`) is **refused** (**R6**, Opus pt 2).
- `FromCurve(DMesh3 tool, Func<double, Frame3d> curve, double t0, double t1, double maxDeviation, Func<double, double, double> accelBound, ...)` — evaluates arbitrary articulated motions. **Required for the lignite Bagger 288 bucket wheel**, because a slewing **and** pitching boom is two revolute joints (and wheel spin is a **third** rotation — **R7**).
- **Declared-motion contract (R7):** `OuterBound` encloses the **declared interpolated motion** (`ScLERP` for `FromFrames`, caller curve for `FromCurve`), **not** an unmodeled machine controller. A 5-axis CNC interpolates linearly in joint space (not ScLERP), so `FromFrames` is **not** gouge-safe for it — pass its exact joint-interpolated `FromCurve`.
- `FromCurve` caller contract (**R7**): `accelBound(ta, tb)` must return a certified upper bound on $\sup_{\tau \in [t_a, t_b]} \sup_{q \in M} \|\ddot{T}(\tau)(q)\|_2$ (by convexity and affinity, achieved at the vertices of $M$), and steps must be split at every $C^2$ kink (no kinks inside `[t_k, t_{k+1}]`).
- `RotationMode` enum (pre-registered declared side; see §2): `OuterBound` (**default**) and `ChordApprox` (opt-in).

---

## 2. Pre-Registered Declared Side

| Mode | Side relative to declared sweep $SV(M, T)$ | Guarantee | Intended use |
|---|---|---|---|
| `OuterBound` (default) | **Strict superset of the exact unrounded 2-cycle** ($SV(M, T) \subseteq \text{out}_{\text{exact}}$) | Never misses material of the **declared** motion before output rounding; excess bounded per §5.4 *(Opus pt 1: see rounding caveat below)* | CNC gouge checking (with exact machine curve), dig accounting, collision clearance |
| `ChordApprox` (opt-in) | **Two-sided approximation** (cuts inside arcs **and** slanted edges) | Sampled-pose containment only ($w(C) \ge \max_k w(\hat{M}_k)$); **no bound on missing material** (**R1**) | Visualization, fast previews, parity benchmarks |

**Exact-cycle vs. rounded-output caveat (Opus pt 1):** PR 1 shifts/scales into a work frame and `MeshRoundingRepair` may move vertices by up to `min(1e-5, 1e-3 * toolDiag / checkDiag)` (`mesh_ops/ExactMeshSweptVolume.Builder.cs:514`). The strict-superset proof covers the **exact unrounded 2-cycle**; a rounded `DMesh3` is **not** a proven strict superset unless outward rounding or unrounded/work-frame exact output is returned.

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

- **Constant-speed screw motion (`FromFrames`, shortest-arc ScLERP, $\Delta\theta \in (0, \pi)$):** Form the relative quaternion $\hat{q}_{\text{rel}} = \operatorname{fl}(\operatorname{conj}(\hat{q}_k)\,\hat{q}_{k+1})$ and canonicalize sign so $\hat{w} \ge 0$ (Opus pt 2), using the outward-rounded interval $\delta_n$ of $\hat{q}_{\text{rel}}$ from §4.2 (**F2**).

  Each component of $\hat{q}_{\text{rel}}$ is a 4-term dot product with error $\le \gamma_4(1 + \delta_{n,\max})$ (`delta_n_max = max(dn_k, dn_{k+1})`). Add the product error $\delta_{\text{prod}} = \operatorname{roundUp}\bigl(2\gamma_4(1 + \delta_{n,\max})/(1 - \delta_{n,\max})\bigr)$ into $\delta_q$ (Opus pt 3): $\delta_q = \delta_{\text{prod}}$ for stored unit inputs, or $\delta_{\text{prod}} + \operatorname{roundUp}(32u)$ if `q_k, q_{k+1}` were normalized from non-unit `Frame3d` inputs (**F4**).

  Compute $\|\hat{q}_v\|_2^+$ via **power-of-two scaling**, wrapping the **final** `Math.ScaleB` / `ldexp` in `Math.BitIncrement` so subnormal outputs cannot round down (Opus pt 8; never naive `qx*qx + qy*qy + qz*qz`, which underflows on `(1, 1e-165, 0, 0)`; **F3**) — or use the upward-rounded $L_1$ bound $\operatorname{roundUp}(|\hat{q}_x| + |\hat{q}_y| + |\hat{q}_z|)$. Guard $lo_1 = \operatorname{roundDown}(1 - \delta_n)$ and $hi_1 = \operatorname{roundUp}(1 + \delta_n)$, refusing if `!IsFinite(q_rel)`, $\delta_n \ge 1$, $\delta_{n,\max} \ge 1$, or `!(lo_1 > 0)` (**F1**). Set:
  $$s^+ = \operatorname{roundUp}\!\left(\frac{\|\hat{q}_v\|_2^+}{\operatorname{roundDown}(\sqrt{lo_1})} + \delta_q\right), \quad w^- = \max\!\left(0,\, \operatorname{roundDown}\!\left(\frac{\hat{w}}{\operatorname{roundUp}(\sqrt{hi_1})} - \delta_q\right)\right),$$
  $$\Delta\theta^+ = \operatorname{roundUp}\!\left(2\,\min\!\left(\frac{s^+}{w^-},\ \text{halfPiUp} \cdot s^+\right)\right), \quad \text{halfPiUp} = \frac{\operatorname{BitIncrement}(\pi)}{2}.$$
  Using `BitIncrement(Math.PI) / 2.0` avoids the `6.123e-17` underestimation of `Math.PI / 2.0` (**F4**). This bound is **trig-free** (zero `atan2`, zero libm margin, never `acos`). Refuse if `!(w^- > 0)` or **`!(dtheta+ < Math.PI)`** — never `dtheta+ >= Math.PI`, because `NaN >= Math.PI` is `false` (**F1**, **R6**).

  Checked in `swept_volume_rotation_checks.py`: `(0°, 179.9°]` `0` fails, worst `bound/exact = 1.3755x` (`100.92°`), `1.0000x` at `0.01°`, `1.0006x` at `5°`, `3.141473 rad < π` at `179°`. Rounded checks: `F2` counterexamples, `F3` `(1, 1e-165, 0, 0)`, subnormal `(5e-324, 5e-324, 0)`, and `w = 0`/`delta_n >= 1`/`NaN` refusals pass; `10,000` non-unit `[2^-100, 2^100]` (`delta_q = 16u`): `0` fails; `10,000` `conj(q_k)*q_{k+1}` pairs incl. tiny steps down to `1e-12`: `0` fails.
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
4. **Three explicit budgets (Opus pt 7; failing loudly with `BudgetExceeded` / `Cancelled`):**
   - **Upfront refusal:** compute `|F| * N * 92` (`92 = 2*48 - 4`, max triangles of a 48-vertex convex hull); refuse **before** building any hull if it exceeds `MaxRawTriangles`.
   - **Cumulative cycle-entry budget:** `MaxTotalCycleEntries` summed across **all live chunks** (PR 1 checks `MaxCycleEntries` per chunk while keeping all chunks resident until merge).
   - **Wall-clock time budget:** `TimeBudget` / `CancellationToken` checked per chunk and per hull batch.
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

- *Proof status for `(a)`:* **Containment (`H1`): YES** (with `PreventHullOverlap = false`, `M = ⋃ Part_j ⊆ ⋃ Hull_j`). **Tight excess (`H2`): NO** — `ConcavityThreshold`-sized inflation is permanent (`volRatio` up to `4.774×` on thin hollow `41098`, independent of `N`). Decomposition itself costs `5.2–25.1 s` and failed `BudgetExceeded` on `37272`.

**`(b)` Tighter padding than the `L∞` cube (`ctr_90_N64`; `s_L1 = √3·ε_k + 3·η_k` encloses `||d_curve||_2 ≤ ε_k`, `||d_round||_∞ ≤ η_k`):**

| Padding (corners/face) | Proof holds? | `37928` avg (`s`) | `37967` avg (`s`) | `37272` avg (`s`, fails) | `39158` avg (`s`, fails) | `41098` avg (`N=64`, `s`) |
|---|---|---:|---:|---:|---:|---:|
| `0-pad` (`6c`) | **NO** | `7.9` (`13.6`) | `8.0` (`15.0`) | `7.6` (`20.7`, `222`) | `7.3` (`37.4`, `698`) | `8.0` (`4.92M`, `47.3`) |
| `tetra` (`24c`, min 3D) | **YES** (`3×` rad) | `31.0` (`65.2`*) | `30.4` (`35.4`) | `30.2` (`60.9`, `0`) | `29.0` (`108.8`, `0`) | `29.5` (`18.12M`, `122.1`) |
| `L1-oct` (`36c`) | **YES** (`√3×` rad) | `36.8` (`21.0`) | `37.2` (`47.0`) | `36.3` (`78.3`, `0`) | `36.2` (`136.4`, `0`) | `37.2` (`22.86M`, `161.7`) |
| `L∞-cube` (`48c`) | **YES** (`1×` rad) | `43.7` (`23.1`) | `44.0` (`51.2`) | `42.8` (`84.3`, `0`) | `39.7` (`151.3`, `0`) | `42.0` (`25.81M`, `172.4`) |

*\*`37928 tetra` hit a JIT/GC spike (`1,018.6 ms/step`). Because `tetra` (`24c`) is the theoretical vertex minimum enclosing a 3D ball yet still yields **`29.0–31.0` tris/hull** (only `~27%–30%` fewer than `L∞`, not `5.5×`), padding shape alone cannot hit `20 s`. `0-pad` fails on `222`/`698` coplanar faces and violates containment.*

**`(c)` Per-face `L∞` hulls ONLY for silhouette faces (sign flip of `n·ξ` across face or shared edge, or grazing `|n·ξ| ≤ tol`):**

| Thingi ID | `ctr_90_N64` sil% (`N=64` tris, `s`) | `off10_90_N64` sil% (`N=64` tris, `s`) | `ctr_p_90_N16` sil% (`N=16` tris, `s`) |
|---|---|---|---|
| `37928` (`1,198`) | `29.5%` (`0.95M`, `6.89 s`) | `32.4%` (`1.05M`, `7.21 s`) | `33.1%` (`0.30M`, `2.02 s`) |
| `37967` (`2,540`) | `18.2%` (`1.31M`, `9.05 s`) | `11.6%` (`0.84M`, `5.85 s`) | `18.2%` (`0.35M`, `2.43 s`) |
| `37272` (`4,450`) | `25.7%` (`3.02M`, `22.83 s`) | `24.6%` (`2.85M`, `20.52 s`) | `23.1%` (`0.78M`, `5.59 s`) |
| `39158` (`8,396`) | **`100.0%`** (`21.36M`, `147.27 s`) | `16.0%` (`3.08M`, `21.06 s`) | `16.5%` (`0.90M`, `6.25 s`) |
| `41098` (`9,600`) | **`100.0%`** (`25.81M`, `175.52 s`) | `4.2%` (`1.07M`, `7.32 s`) | `2.5%` (`0.19M`, `1.22 s`) |

- *Proof status for `(c)`:* **NO** — silhouette-only hulls do **not** preserve the `OuterBound` proof (requires retaining `M_0`/`M_N` plus a global proof that non-silhouette faces stay inside the closed union, failing on concave pockets and mid-step `n(t)·ξ` sign flips). Moreover, centered pure rotation on axisymmetric `39158`/`41098` marks **`100.0%`** of faces as silhouette (`flip = 7,600 / 9,600`).

**Summary of `(a)`–`(c)`:** No single trick keeps both the tight `OuterBound` proof **and** `< 20 s` on `10k × 64`. `(a)` achieves `26×–81×` fewer tris on convex-friendly parts (useful as an explicit opt-in `DecomposedOuterBound` envelope when `volRatio` is acceptable), `(b)` saves at most `~30%` soundly (`tetra`), and `(c)` saves `68%–98%` off-axis/pitched but `0%` on centered axisymmetric tools and breaks the proof.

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
  - `H1`: `OuterBound` misses zero points of the true continuous declared sweep on the **exact unrounded 2-cycle** (Opus pt 1: rounded `DMesh3` output adds `MeshRoundingRepair` displacement up to `min(1e-5, 1e-3 * toolDiag / checkDiag)` unless exact/outward rounding is used).
  - `H2`: `OuterBound` excess satisfies the certified §5.4 Hausdorff bound (`excess <= sqrt(3)*(eps_tot + eta_corner) + sqrt(3)*eta_k + eps_k + c*dtheta_k*diam(f) + delta_oracle + delta_pose`, tightened to **`diam(f)`**, Opus pt 6), evaluated as **`max` over all steps `k` and faces `f`**, with $c = 1/2$ for screw and $c = 1$ for `FromCurve` using oscillation $\Delta\theta_k$. Sampled excess is a **lower estimate** of the true `sup`; the harness samples **all hull vertices plus face points** (centroids + 3 edge midpoints = 4+ points/face, `seed = 20261221`). *(Harness supplies analytical $\omega_{\max}\Delta t_k$ for $\Delta\theta_k$ on `FromCurve` canaries — **N3**.)*
  - `H2` volume-excess rates (Opus pt 5): `[3.5, 4.5]` (`O(Δθ²)`) and `[1.8, 2.2]` (`O(Δθ)`) are **asymptotic** (`a·Δθ + b·Δθ²` exceeds `2.2` whenever `b/a > ~4` at `N = 32 -> 64`). Gate each canary against its **reference-computed halving ratio (`±15%`)** at fine `N` (`N = 128 -> 256` where `b·Δθ ≪ a`, or explicitly stated per canary).
  - `H3`: `ChordApprox` contains every sampled pose $\hat{M}_k$; miss depth is reported without a claimed bound.
- **Blind oracle (separate session, Opus pt 4):**
  - Build **exactly rational canaries** using rational Cayley `tan(θ/2)` on a rational axis plus rational per-step linear axial shifts (because irrational `atan(θ)` couples axial pitch on arbitrary screws, and double-frame axes involve `sqrt`).
  - For irrational/real-data screws, add an explicit pose margin **`delta_pose`** (bounding the exact-vs-rational pose gap) to `H1`/`H2`, fix sample count (`64×` sub-steps, `seed = 20261221`), and add full-speed margin $\delta_{\text{oracle}} = \frac{1}{2}\max_k \sqrt{(R_{\max}\Delta\theta_k)^2 + d_{\parallel,k}^2}/64$ ($d_{\parallel,k}$ per step `k`, **N2**; $\frac{1}{2}\max_k v_{\max,k}(\Delta t_k/64)$ for `FromCurve`).
  - The oracle's winding test **must not reuse library arrangement or winding code** (standalone exact rational ray-cast or signed solid-angle sum).
- **Canaries (one unambiguous rate band per canary; F5, Opus pt 2, 5, 8):**
  - Box solid of revolution (`axis ∥ edges`, pitch `0`): asymptotic **`O(Δθ²)`** (reference-computed ratio `±15%`, asymptotic `[3.5, 4.5]`).
  - Large-pitch helix of slanted-silhouette tetrahedron (`Δθ = 90°`, pitch `> 0`): asymptotic **`O(Δθ)`** (reference-computed ratio `±15%`, asymptotic `[1.8, 2.2]`), Hausdorff bound per §5.4 with full-speed `delta_oracle`.
  - Pure-rotation slanted-silhouette tetrahedron (pitch `0`): asymptotic **`O(Δθ)`** (reference-computed ratio `±15%`, asymptotic `[1.8, 2.2]`).
  - Vertex on rotation axis, `Δθ = π` (must refuse; shortest-arc ScLERP canonicalizes `q_rel.w >= 0` — **Opus pt 2**, long-way refusal dropped), thin tool inverted by rounding (must refuse via R4 precheck), `Similarity.All()` / UTM-offset far-from-origin invariance with **scale-dependent `η` tolerance** (not bit-identical, since `η` depends on `|p|` — **Opus pt 8**), and mutant canaries (`ε = 0`, option-b rounding, `η = 0`).
- **Real data (fixed selection, Opus pt 8):** `200` clean Thingi10K cutters drawn deterministically with **`seed = 20261221`** from `benchmarks/BooleanComparison/thingi-pairs/clean_models.csv` (sorted by numeric ID before shuffle, fetched outside repo); seeded screw paths with `Δθ ∈ {5°, 30°, 90°, 179°}`, axis through tool and at `>= 10×` diameter, pitch `0` and large; Bagger 288 full wheel cutter, slew `-25°..+25°`, pitch `+5°..-5°`, `N ∈ {2..64}`, standalone and terrain subtraction.
- **Kill rule:** any `OuterBound` oracle miss on the exact unrounded cycle (beyond `delta_pose` on irrational poses), any `ChordApprox` sampled-pose miss, excess above the §5.4 bound (plus `delta_oracle + delta_pose`), canary halving ratio outside `±15%` of its reference ratio, unlisted refusal or `not_clean`, `volume_decreased`, nondeterminism, exception, `> 10%` cases over `20 s` *(note: every individual case `> 20 s` also opens a defect issue under `CLAUDE.md` — **Opus pt 8**)*, or `OuterBound` median `> 10×` PR 1 translation on the same tool. Blind counter-review of code and oracle before verdict.

---

## 8. Cross-Check Status (Originally §7; After R1–R8, A–B, Items 1–6, F1–F5 & Opus `368860dd` pts 1–8)

| # | Cross-check item | Status |
|---|---|---|
| 1 | Screw bound (`Fix A`, `R2`, `F1`–`F4`, Opus pts 2–3, 8) | **Fixed:** shortest-arc ScLERP (`q_rel.w >= 0`, `Δθ = π` refused); `delta_prod` added to `delta_q` (`0/10k` incl. tiny steps); interval `delta_n`, scaled L2 norm + `BitIncrement(ScaleB)`, `halfPiUp`, `!(dtheta+ < π)`; `0` fails `(0°, 179.9°]` & `10k` non-unit. |
| 2 | Directed rounding & `η_k` (`R3`, `F2`, Opus pt 1) | **Fixed:** option `(b)` removed; `eta_corner` (`<= 2 ulp`, finite `< Double.MaxValue`); interval `delta_n` (`0.5282`/`0.4379`, `0` fails), order `fl(R̂ v + p)`. Strict superset scoped to exact unrounded 2-cycle (`MeshRoundingRepair` caveat in §2/§4.3/§7). |
| 3 | `M̂_0` skin & masking (`R4`, `R5`) | **Fixed:** linear-homotopy proof + mandatory exact `w(M̂_0) ∈ {0, 1}` precheck (`w(M̂_k)` per step in `ChordApprox`) + explicit $C^{\text{out}}$ / $C^{\text{chord}}$ formulas. |
| 4 | `ConvexHull3` cost, `(a)`–`(c)`, budgets (Opus pt 7) | **Measured (§6.1–§6.5):** `41098` `N=64` = `25.81M` tris / `177.06 s` hulls only; `(a)` convex decomp `26×–81×` fewer tris (permanent concavity excess, `5–25 s` decomp); `(b)` `tetra` `-27%..30%` sound; `(c)` silhouette `0%` axisymmetric (not sound). Upfront + cumulative + time budgets specified (§6.4). |
| 5 | `ChordApprox` miss & on-axis (`R1`) | **Fixed:** mandatory API warning ($O(\Delta\theta)$ miss, no bound); math PASS for on-axis vertices (code path tested in PR 2). |
| — | `H2` excess, oracle & rates (`Fix B`, `F5`, Opus pts 4–6, 8) | **Fixed:** tightened to `diam(f)`; oscillation `Δθ_k` (`c = 1`, `0/25k`), `c = 1/2` screw (`0/50k`); rational Cayley canaries + `delta_pose` + independent winding oracle; reference-computed `±15%` rate bands; fixed Thingi seed `20261221`; UTM `η` tolerance; `CLAUDE.md` `20 s` note. |

*Label mapping note:* `R1`–`R8` match Opus cross-check `b0f0e322`; items 1–6 match Opus delta review `1ae5f1f2`; `F1`–`F5` and `N1`–`N5` match independent delta review `ebd85e40`; Opus pts 1–8 match cross-check `7906281736` (`368860dd`).
