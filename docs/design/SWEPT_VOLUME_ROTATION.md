# Exact Polyhedral Swept Volumes — PR 2: 6-DOF Rigid Rotation Design & Proof Note

Status: **DRAFT / GATED — awaiting independent Opus exact cross-check.** Do **not** write PR 2 rotation code until the cross-check in §7 passes and the real-data pre-registration issue (§6) is opened.

Companion to [SWEPT_VOLUME.md](SWEPT_VOLUME.md) (PR 1 translational `ExactMeshSweptVolume`, merged via `#3088`). Uses `g3.ConvexHull3` (merged via `#3087`).

---

## 1. Scope, API & Kinematics

**Exact 2-cycle only (owner decision 2026-12-18):** No implicit SDF or spacetime-continuation mode (patent avoidance; see [SWEPT_VOLUME.md](SWEPT_VOLUME.md) §2).

Planned API extensions on `g3.ExactMeshSweptVolume`:

- `FromFrames(DMesh3 tool, IReadOnlyList<Frame3d> frames, RotationMode mode = RotationMode.OuterBound, ...)` — interpolates consecutive frames with **constant-speed screw motion (ScLERP)** by default, because a single revolute hinge is an exact screw motion.
- `FromCurve(DMesh3 tool, Func<double, Frame3d> curve, double t0, double t1, double maxDeviation, Func<double, double, double> accelBound, ...)` — evaluates arbitrary articulated motions. **Required for the lignite Bagger 288 bucket wheel**, because a slewing **and** pitching boom is a composition of two revolute joints, not a single screw motion.
- `RotationMode` enum (pre-registered declared side; see §2):
  - `OuterBound` (**default**): conservative outer enclosure guaranteed never to miss material from chord cutting or pose rounding.
  - `ChordApprox`: uninflated 3-tet chord sweep with exact shared-wall cancellation; guarantees sampled-pose containment only.

---

## 2. Pre-Registered Declared Side

Owner feedback (2026-12-18) requires declaring which side PR 2 sits on before coding, because uninflated chord prisms cut *inside* outward-bulging circular arcs and therefore **miss material** (wrong for CNC gouge checking, dig accounting, and collision clearance).

| Mode | Side relative to continuous sweep $SV(M, T)$ | Guarantee | Intended use |
|---|---|---|---|
| `OuterBound` (default) | **Strict superset** ($SV(M, T) \subseteq \text{out}$) | Never misses material; over-approximation bounded by $\varepsilon_{\text{tot}} = O(\Delta\theta^2)$ on chord deviation plus $O(\Delta\theta)$ tent excess on slanted twisted quads (§5) | CNC gouge checking, dig accounting, collision clearance |
| `ChordApprox` (opt-in) | **Two-sided approximation** (cuts inside arcs by sagitta) | Contains every sampled pose $M_k$ ($w(C) \ge \max_k w(M_k)$) with fast wall cancellation; reports analytical chord-deficit bound | Visualization, fast previews, parity benchmarks |

---

## 3. Theorem A — Exact 3-Tet Identity & Grazing Strips (`ChordApprox`)

Let $M$ be a closed, winding-closed triangle mesh (`ExactMeshBoolean.IsWindingClosed(M)`). Let $M_k$ and $M_{k+1}$ be two consecutive **realized** double-precision poses ($u_k = \operatorname{fl}(T_k(u))$). Use the exact same global canonical vertex ordering $u < v < w$ and 3-tet decomposition $T_1(f), T_2(f), T_3(f)$ as [SWEPT_VOLUME.md](SWEPT_VOLUME.md) §3.2.

**Claim (algebraic identity under arbitrary rigid motion and rounding shear).**

1. **Exact side-wall cancellation:** Summing over all faces $f \in M$, every shared side-wall quad $(i_k, j_k, j_{k+1}, i_{k+1})$ chooses diagonal $(i_k, j_{k+1})$ determined solely by canonical indices $i < j$. Because $M$ is winding-closed, every directed edge $(i, j)$ is balanced by $(j, i)$, so all side walls cancel bit-for-bit by exact position:
   $$\sum_{f \in M} \bigl(T_1(f) + T_2(f) + T_3(f)\bigr) = [M_{k+1}] - [M_k].$$
2. **Pose containment at grazing strips:** Emitting **only** strictly positive tetrahedra ($\text{Orient3d}(T_j(f)) > 0$) yields the exact 3-chain:
   $$C_k = [M_k] + \sum_{f,\, T_j > 0} [T_j(f)] = [M_{k+1}] + \sum_{f,\, T_j \le 0} \bigl(-[T_j(f)]\bigr).$$
   Because every $+[T_j]$ ($T_j > 0$) and every $-[T_j]$ ($T_j \le 0$) has winding number in $\{0, 1\}$, both equalities give $w(C_k) \ge \max\bigl(w(M_k), w(M_{k+1})\bigr)$ off $\partial C_k$. By induction, $w(C) \ge \max_k w(M_k)$ across all poses $k = 0, \dots, N$, even when every face has mixed-sign tetrahedra.
3. **Non-negativity condition:** $w(C) \ge 0$ holds whenever every realized pose satisfies $w(M_k) \ge 0$ (non-inverted rigid poses). Coordinate-wise double rounding of a thin tool does not guarantee $w(M_k) \ge 0$ in general; `ExactMeshBoolean` runs with `Orientation = OrientationModes.Refuse`, so any negative cell fails loudly.
4. **No convexity spikes:** Every vertex of $T_j(f)$ belongs to $\{u_k, v_k, w_k, u_{k+1}, v_{k+1}, w_{k+1}\}$, so by convexity $T_j(f) \subseteq \operatorname{conv}(f_k \cup f_{k+1})$ identically — a mixed-sign grazing face can never spike outside the 6-vertex convex hull of its two end poses.

**Exact verification (Python, rational `Fraction` `Orient3d`):** On a unit cube `[-0.5, 0.5]^3` rotated around Z (axis passing directly through the cube):

| rotation step | uncancelled tris | mixed-sign faces | `sum_pos` | `sum_neg` |
|---|---:|---:|---:|---:|
| `90°` around Z | `0` | `7 / 12` | `1.6667` | `-1.6667` |
| `150°` around Z + shift | `0` | `12 / 12` | `2.5815` | `-2.5815` |
| `179°` around Z (near-antipodal) | `0` | `8 / 12` | `2.0115` | `-2.0115` |

**Why Theorem A alone is not an outer bound:** It guarantees sampled-pose containment $M_k \subseteq C$, **not** continuous-path containment $T(t)(M) \subseteq C$ for $t \in (t_k, t_{k+1})$: vertex arcs bulge outside the chord by the sagitta ($O(\Delta\theta^2)$), screw chords lag axially ($O(\Delta\theta^2)$), and the 3-tet diagonal differs from the bilinear ruled surface on slanted edges ($O(\Delta\theta)$ pointwise twist).

---

## 4. Theorem B — Certified Conservative Outer Bound (`OuterBound`)

Let $T : [t_k, t_{k+1}] \to SE(3)$ be a continuous rigid motion with exact pose $M(t) = T(t)(M)$ and realized double-precision endpoint poses $u_k = \operatorname{fl}(T(t_k)(u))$, $u_{k+1} = \operatorname{fl}(T(t_{k+1})(u))$.

### 4.1 Per-Face Inflated 6-Vertex Convex Hull

For each triangle $f = \triangle(a, b, c) \in M$, suppose we have a certified upper bound $\varepsilon_k(f) \ge 0$ on the continuous curve-to-chord deviation of its vertices:
$$\forall v \in \{a, b, c\},\ \forall t \in [t_k, t_{k+1}]: \quad \operatorname{dist}_2\bigl(T(t)(v), [T(t_k)(v), T(t_{k+1})(v)]\bigr) \le \varepsilon_k(f),$$
and a certified upper bound $\eta_k(f) \ge 0$ on the coordinate-wise floating-point rounding error $\|\operatorname{fl}(T(t_s)(v)) - T(t_s)(v)\|_\infty \le \eta_k(f)$ ($s \in \{k, k+1\}$).

Set $\varepsilon_{\text{tot}}(f) = \operatorname{roundUp}(\varepsilon_k(f) + \eta_k(f))$ (directed rounding upward via `BitIncrement`) and define the $L_\infty$-padded 6-vertex convex hull using `g3.ConvexHull3`:
$$\widetilde{H}_k(f) = \operatorname{conv}\Bigl(\{a_k, b_k, c_k, a_{k+1}, b_{k+1}, c_{k+1}\} + \{-\varepsilon_{\text{tot}}(f), +\varepsilon_{\text{tot}}(f)\}^3\Bigr).$$

Because $\operatorname{conv}(P + Q) = \operatorname{conv}(P) + \operatorname{conv}(Q)$ for finite sets and $B_2(0, r) \subseteq [-r, +r]^3 = B_\infty(0, r)$, $\widetilde{H}_k(f)$ is computed from at most `48` double-precision vertices (`6 × 8` corners, rounded outward or exact power-of-two padding) via `ConvexHull3`.

### 4.2 Exact Containment & Non-Negativity Proof

**Claim.** Define the 3-chain:
$$C_k^{\text{out}} = [M_k] + \sum_{f \in M} [\widetilde{H}_k(f)].$$
Then:

1. **Non-negativity (zero grazing-strip risk):** Every $\widetilde{H}_k(f)$ is a closed, strictly positively oriented convex polyhedron from `ConvexHull3` (with `ComputeExactVolume > 0`, `Dimension == 3`), so $w_{\widetilde{H}_k(f)}(x) \in \{0, 1\}$ everywhere off its boundary — never negative. Thus $w(C_k^{\text{out}}) \ge w(M_k)$ everywhere (and $\ge 0$ whenever $w(M_k) \ge 0$; `OrientationModes.Refuse` guards rounded poses).
2. **Exact continuous face containment:** Write $q = \lambda a + \mu b + \nu c \in f$ ($\lambda, \mu, \nu \ge 0$, sum $1$). Since $T(t)$ is affine, $T(t)(q) = \lambda T(t)(a) + \mu T(t)(b) + \nu T(t)(c)$. For each $v \in f$, pick $p_v \in [T(t_k)(v), T(t_{k+1})(v)]$ with $\|T(t)(v) - p_v\|_2 \le \varepsilon_k(f)$ and the matching realized point $\hat{p}_v \in [v_k, v_{k+1}]$ with $\|\hat{p}_v - p_v\|_\infty \le \eta_k(f)$. Then $\|T(t)(v) - \hat{p}_v\|_\infty \le \varepsilon_{\text{tot}}(f)$, so $T(t)(v) \in \widetilde{H}_k(f)$. By convexity, $T(t)(q) \in \widetilde{H}_k(f)$ for all $q \in f$ and $t \in [t_k, t_{k+1}]$.
3. **Exact continuous solid containment:** Let $y \in M(t^*)$ for some $t^* \in [t_k, t_{k+1}]$. If $y \in M(t_k)$, then $y$ is enclosed by $[M_k]$ (accounting for $\eta_k$ on $M_k$ — see §7 item 3). Otherwise $y \notin M(t_k)$; let $t_0 = \inf \{t \in [t_k, t^*] : y \in M(t)\}$. By compactness of $M$ and continuity of $T$, $y \in \partial M(t_0)$, so $y = T(t_0)(q)$ for some face $f \in M$ and $q \in f$. By (2), $y \in \widetilde{H}_k(f)$, so $w_{\widetilde{H}_k(f)}(y) = 1$ and $w(C_k^{\text{out}}, y) \ge 1$.

**Note on culling:** Theorem B above uses **no** trailing-face culling. Any optimization that skips interior/trailing faces at step $k$ requires a separate proof that the skipped face stays strictly inside $M_k$ by margin $> \varepsilon_{\text{tot}}(f)$ for all $t \in [t_k, t_{k+1}]$ (flagged in §7).

**Note on `ConvexHull3` input rounding:** Adding $\pm \varepsilon_{\text{tot}}$ to `v_k` in IEEE-754 double can round *inward* by `0.5 ulp`. Therefore either (a) compute the box corners with directed outward rounding (`nextDown` for `−ε`, `nextUp` for `+ε` per axis), or (b) inflate $\varepsilon_{\text{tot}}$ by an additional `1 ulp` of $\max(|v_k|, |v_{k+1}|)$ so the rounded corners strictly enclose the exact box.

### 4.3 Certified Curve-to-Chord Bounds $\varepsilon_k(f)$

- **Constant-speed screw motion (`FromFrames`, ScLERP):** Let $\Delta\theta \in (0, \pi)$ be the rotation angle, $d_\parallel$ the signed translation along the screw axis $\hat{u}$, and $R(f) = \max_{v \in f} r(v)$ the maximum perpendicular distance of $f$'s vertices to the screw axis.
  - **Radial sagitta (pure rotation component):**
    $$s(f) = R(f)\bigl(1 - \cos(\Delta\theta / 2)\bigr) \le \frac{R(f)\,(\Delta\theta)^2}{8}.$$
  - **Subtle screw axial-chord lag (when $d_\parallel \neq 0$):** On a helix, the axial coordinate $z$ is linear in the angle $\phi \in [-a, +a]$ ($a = \Delta\theta/2$), whereas the straight chord between endpoints is parameterized by $\sin\phi$. At parameter $u = \phi / a \in [-1, 1]$, the axial mismatch is $|d_\parallel| \cdot \bigl|\frac{u}{2} - \frac{\sin(ua)}{2\sin a}\bigr|$, which has small-angle asymptote $|d_\parallel| \frac{(\Delta\theta)^2}{72\sqrt{3}}$ and satisfies the uniform bound $|d_\parallel| \frac{(\Delta\theta)^2}{24\sqrt{3}}$ for all $\Delta\theta \in (0, \pi)$ (analytic proof requested in §7 item 1).
  - **Combined Euclidean bound:** $\varepsilon_k(f) = \sqrt{s(f)^2 + \bigl(|d_\parallel| \cdot \delta_{\max}(\Delta\theta)\bigr)^2}$. (For pure rotation $d_\parallel = 0$, $\varepsilon_k(f) = s(f)$ exactly.)
- **General rigid curve (`FromCurve`, e.g., Bagger 288 two-rotation boom):** For any $C^2$ trajectory $t \mapsto T(t)(v)$ on $[t_k, t_{k+1}]$ with step $\Delta t = t_{k+1} - t_k$, the linear-interpolation Taylor remainder gives:
  $$\varepsilon_k(f) = \frac{(\Delta t)^2}{8} \max_{v \in f} \sup_{\tau \in [t_k, t_{k+1}]} \left\|\frac{d^2}{d\tau^2} \bigl(T(\tau)(v)\bigr)\right\|_2.$$
  For the Bagger 288 slewing ($\dot\psi$) + pitching ($\dot\alpha$) boom at constant rates (`BoomPivotLocal = (4, 0, 30)`, `Reach = 85 m`, `WheelRadius = 10.8 m`, `r_boom = 93.41 m`, `r_xy <= 97.41 m`):
  $$\left\|\ddot{p}(\tau)\right\|_2 \le \dot\psi^2 R_{xy,\max} + 2|\dot\psi\,\dot\alpha|\,R_{\text{boom}} + \dot\alpha^2 R_{\text{boom}}.$$

---

## 5. Empirical Halving Measurements

All numbers below were measured directly via Python scripts on this repository's exact Bagger 288 kinematics (`ExcavatorWheelKinematics.ComputeDoubleWheelBasis`).

### 5.1 Strictly $O(\Delta\theta^2)$ terms (`~4.00x` per halving)

| quantity | halving sequence | measured ratio | closed-form bound verified |
|---|---|---:|---|
| Circular arc sagitta ($r = 1$) | `90° → 2.8125°` (`2.929e-1 → 3.012e-4`) | **`3.999x`** | $r \Delta\theta^2 / 8$ (`ok`) |
| Screw axial-chord lag ($d_\parallel = 1$) | `90° → 3.75°` (`2.109e-2 → 3.435e-5`) | **`4.001x`** | $\Delta\theta^2 / (24\sqrt{3})$ (`ok` up to `179°`) |
| Outer-arc sector area deficit ($R = \sqrt{4.25}$, `90°`) | `N = 2 → 64` (`3.327e-1 → 3.351e-4`) | **`4.000x`** | exact $N \frac{R^2}{2}(\Delta\theta - \sin\Delta\theta)$ |
| Bagger 288 `FromCurve` tooth deviation (`slew 50°, pitch 10°`) | `N = 2 → 64` (`2.3769 m → 0.002342 m`) | **`3.999x`** | $C^2$ Taylor bound (tightness **`1.375x`** at all `N`) |

Detail — Bagger 288 outermost bucket tooth (`local = (10.8, 1.7, 0)`, `||a||_bound = 105.4815 m/unit²`):

| `N` | `dslew` | `dpitch` | `max_dist` (m) | `max_lin_dev` (m) | Taylor bound (m) | tightness |
|---:|---:|---:|---:|---:|---:|---:|
| `2` | `25.00°` | `5.00°` | `2.376085` | `2.376924` | `3.296298` | `1.387x` |
| `4` | `12.50°` | `2.50°` | `0.597559` | `0.597708` | `0.824074` | `1.379x` |
| `8` | `6.25°` | `1.25°` | `0.149678` | `0.149709` | `0.206019` | `1.376x` |
| `16` | `3.12°` | `0.62°` | `0.037446` | `0.037453` | `0.051505` | `1.375x` |
| `32` | `1.56°` | `0.31°` | `0.009364` | `0.009366` | `0.012876` | `1.375x` |
| `64` | `0.78°` | `0.16°` | `0.002341` | `0.002342` | `0.003219` | `1.375x` |

### 5.2 Honest $O(\Delta\theta)$ term (`2.000x` per halving) — twisted-quad edges

When a triangle edge is **not** parallel to the instantaneous rotation axis (tested on `a0 = (1, -0.5, 0) → b0 = (1, 0.5, 1)` rotated around Z across `90°`):

| `N` | `dtheta` | quad non-planarity | per-step tet vol | summed `N × vol` | ratio |
|---:|---:|---:|---:|---:|---:|
| `4` | `22.50°` | `2.975e-1` | `2.537e-2` | `1.015e-1` | `1.924x` |
| `8` | `11.25°` | `1.547e-1` | `6.405e-3` | `5.124e-2` | `1.981x` |
| `16` | `5.62°` | `7.880e-2` | `1.605e-3` | `2.568e-2` | `1.995x` |
| `32` | `2.81°` | `3.975e-2` | `4.015e-4` | `1.285e-2` | `1.999x` |
| `64` | `1.41°` | `1.996e-2` | `1.004e-4` | `6.425e-3` | **`2.000x`** |

Axis-parallel edges (`a0 = (1, 0, 0) → b0 = (1, 0, 1)` around Z at `30°`) have **exact zero** twist volume. Therefore, PR 2 **must not** claim global $O(\Delta\theta^2)$ convergence across arbitrary meshes with slanted exposed edges; chord/sagitta/Taylor error is $O(\Delta\theta^2)$, while twisted-quad non-planarity and summed tetrahedron excess volume scale as $O(\Delta\theta)$.

---

## 6. Pre-Registration Plan & Kill Rule (Before PR 2 Code)

Before writing any PR 2 rotation implementation, open a dedicated GitHub pre-registration issue with:

1. **Canaries:**
   - Solid of revolution (`box [1,2] × [-0.5,0.5] × [0,1]` rotated `90°` around Z): verify exact containment of densely sampled interior points (`t ∈ [0, 1]`, 0 missed points in `OuterBound`), clean `NotCleanReason`, and halving convergence of excess volume against the analytical value.
   - Single-axis screw (pitch `> 0`, `Δθ = 90°`): verify axial-lag enclosure (no point on the true helix escapes `OuterBound`).
2. **Real-data targets:**
   - Clean closed Thingi10K cutters (`clean_models.csv`, fetched outside the repo) swept along a multi-frame screw trajectory (including large angle steps and grazing faces).
   - **Real Bagger 288 two-rotation `FromCurve` sweep** (`slew -25°..+25°`, `pitch +5°..-5°`, mine coordinates `(5000, 10000, 200)`), both standalone and direct unrounded terrain-block subtraction via `ToExactMesh()`.
3. **Kill rule:** Any missed true-sweep interior point in `OuterBound`, any `not_clean` (other than pure zero-crossing contacts), any `volume_decreased`, any `not_deterministic`, any `exception`, or `> 10%` cases over `20 s` on Thingi10K kills the PR 2 verdict pending root-cause fix.

---

## 7. Independent Opus Exact Cross-Check Checklist (Gate to PR 2 Code)

The following 5 items must be verified by an independent Opus exact cross-check before writing PR 2 code:

1. **Uniform screw axial-chord lag bound:** Prove (or tighten/replace) $\max_{u \in [-1, 1]} \bigl|\frac{u}{2} - \frac{\sin(ua)}{2\sin a}\bigr| \le \frac{(2a)^2}{24\sqrt{3}}$ for all $a \in (0, \pi/2)$ (and handle $a \ge \pi/2$ by subdividing every screw step to $\Delta\theta \le \pi/2$).
2. **Directed outward rounding of $\widetilde{H}_k(f)$ corners:** Verify the exact `nextDown`/`nextUp` (or `+ 1 ulp` of $\max(|v_k|, |v_{k+1}|)$) padding handles subnormal/overflow boundaries and guarantees exact enclosure of `T(t)(v)` in IEEE-754 double arithmetic (including the `eta_k(f)` pose-evaluation bound from `Matrix`/`Quaternion`/trig rounding).
3. **`M_k` boundary rounding in Theorem B:** Notice Theorem B checks $y \in M(t_k)$ via $[M_k]$; check the `<= eta_k(f)` skin between exact $M(t_k)$ and realized $M_k$ is fully covered by $\bigcup_f \widetilde{H}_k(f)$ (it is, because $t = t_k$ is included in the $T(t)(q) \in \widetilde{H}_k(f)$ statement for every face $f$!). Confirm no gap remains for interior points within $\eta_k$ of $\partial M(t_k)$.
4. **`ConvexHull3` degeneracy & performance:** Verify behavior when a face $f$ is stationary or coplanar (where `ConvexHull3` with `ε_tot == 0` returns `Dimension < 3`, so skip emitting that zero-volume hull safely), and quantify the cost of `|F| × N` 48-point hulls (or prove a safe conservative culling margin for interior trailing faces).
5. **Theorem A (`ChordApprox`) grazing-strip edge cases:** Double-check that `build_segment_range_cycle_no_fail_state` handles **degenerate/coincident** realized vertices across rotation (e.g., a vertex on the rotation axis where `v_k == v_{k+1}`) without breaking edge balance or emitting negative tetrahedra.
