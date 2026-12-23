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
| **Weld & Leu (1990)**; **Abrams & Allen (2000)** | Boundary of a swept solid is contained in the sweep of its boundary ($\partial(M \otimes \tau) \subseteq \partial M \otimes \tau$) | Basis of the construction (3.2): front triangles, contour walls and the tool boundary are enough; Abrams & Allen reported floating-point arrangement failures | Papers only (Boost-safe) |
| **Zhou et al. (SIGGRAPH 2016)**; **Cao et al. (arXiv:2412.15564 / SIGGRAPH 2026)** | Per-element positive solid polyhedra + exact 2-chain cancellation + exact winding-number arrangement ($w > 0$) | Resolves arbitrary self-intersections **and preserves all internal voids** with zero grid aliasing | Existing foundation in `ExactMeshBoolean` and `MeshMiteredOffset` |

---

## 3. Exact Translational Swept Volume Theorem & Proof (PR 1)

### 3.1 Setup

Let $M \subset \mathbb{R}^3$ be a closed, consistently outward-oriented polyhedron (so its exact winding number satisfies $w_M(x) \in \{0, 1\}$ everywhere off $\partial M$; possibly non-convex, arbitrary genus, and with internal cavities). Let $p_0, p_1, \dots, p_N \in \mathbb{R}^3$ be consecutive distinct waypoints defining the piecewise-linear translational path $\gamma = \bigcup_{k=0}^{N-1} [p_k, p_{k+1}]$.

Define the exact translational swept volume as:
$$SV(M, \gamma) = \bigcup_{k=0}^{N-1} \bigcup_{t \in [0, 1]} \bigl(M + (1 - t) p_k + t p_{k+1}\bigr) = M \oplus \gamma.$$

Write $M_k = M + p_k$, and for each segment $k$ let $d_k = p_{k+1} - p_k$. For each oriented triangle $f = (a, b, c)$ of $M$, let $f_k = f + p_k$.

### 3.2 The Boundary, Emitted Directly

The front triangles of segment $k$ are those that face the way, $F^+_k = \{f : ((b_k - a_k) \times (c_k - a_k)) \cdot d_k > 0\}$. The boundary cycle of the swept solid follows from the boundary of the tool: it starts as $\partial M_0$, and segment $k$ changes it by

1. **ends:** the front triangles leave $M_k$ ($-f_k$) and arrive at $M_{k+1}$ ($+f_{k+1}$),
2. **walls:** the contour edges, between a front triangle and one that is not, sweep a quad each, outward side as the front triangle runs the edge.

The contour is counted per edge: `contour[e]` is the number of front triangles that run edge $e$ upwards minus those that run it downwards. It is 0 between two front triangles, $\pm 1$ on the usual contour, and up to $\pm 2$ and more where several shells meet in an edge; as many walls are emitted. This is the boundary picture of Weld and Leu (1990) and of the swept boundary patches of Abrams and Allen (2000): only the parts of the boundary that can become boundary are generated. The prisms of the single triangles appear in the proof below, not in the code.

What one segment adds and the next one removes is not emitted either: a triangle that is front in segments $k-1$ and $k$ would arrive at $M_k$ and leave it again, and a front triangle of segment 0 would leave the start. So the caps are $\{-f_k : f \in F^+_k \setminus F^+_{k-1}\}$ and $\{+f_{k+1} : f \in F^+_k \setminus F^+_{k+1}\}$, and at the start only the triangles outside $F^+_0$ remain. Triangles that still coincide with opposite orientation, eg where a way runs back over itself, cancel by exact position as before.

Every wall over edge $(i, j)$, $i < j$ in the canonical numbering (lexicographic `(x, y, z)`, matching `MeshCanonicalOrder`), is cut along the diagonal $(i_k, j_{k+1})$, so walls over the same edge are the same two triangles whichever triangle emits them.

`MaxCycleEntries` counts, as a measure of the work that does not depend on what cancels, one entry per tool triangle and eight (two ends, six wall triangles) per front triangle and segment; `CancelledTrianglePairs` is half of the difference between this count and the triangles of the cycle.

### 3.3 Rounded Poses: Exact Translations Where It Matters

The poses are doubles, $v_k = \operatorname{fl}(v + p_k)$, so the two poses of a triangle can differ from a translation by an ulp per coordinate. The closedness of the cycle does not depend on it (3.2 uses vertex indices only). The sides do: for a triangle almost parallel to the way, the start $(a_k, b_k, c_k)$ seen from the end, the end seen from the start, and the walls can lie on different sides (*twisted*). No choice of front triangles then gives a slab with winding 0 or 1, and leaving the triangle out opens ulp-thin gaps beside it (in 5,000 random sweeps along faces of tilted tools this turned 160 results into refusals).

`untwist_poses` looks for a twisted triangle by three exact orientations per triangle and segment. If there is none, the poses are used as they are, bit for bit. If there is one, tool and way are rounded to a common grid, per axis: with $m = \max|v| + \max|p| < 2^e$ the grid is $2^{e-53}$, so that every $v + p_k$ is a multiple of the grid with $|v + p_k| \le 2^e$ and therefore a double. All poses are then **exact translations** of one tool, which is the assumption of 3.4. The grid is the last bit of the largest pose. A pose moves by at most half of $2^{e-53}$ for the tool and half for the way, so by up to one step per axis: twice what the rounding of one sum moves the farthest pose. Poses near the origin, which the plain sums round more finely, move by up to that step too. The grid scales with $2^k$, so the results stay bit-identical under such scales.

Rounding the coordinates of a tool with walls thinner than that grid can invert it; the plain sums do the same at the farthest pose, but not at poses near the origin. In random sweeps with tools thinner than $10^{-4}$ of their size, about 0.4 % more are refused than with the plain sums. `ExactMeshBoolean` runs with `Orientation = OrientationModes.Refuse`, so a negative cell fails loudly instead of silently producing inverted geometry.

### 3.4 Theorem (Single-2-Cycle Correctness & Void Preservation)

Write $P_k(f) = \operatorname{conv}(f_k \cup f_{k+1})$ for the slab of a front triangle; for exact translations it is a triangular prism with winding number 0 or 1. Let $S_k = M_k \cup \bigcup_{f \in F^+_k} P_k(f)$ and let $\partial C$ be the cycle of 3.2.

**Lemma (the cycle is a sum of slabs).** $\partial C = \partial M_0 + \sum_k \sum_{f \in F^+_k} \partial P_k(f)$ as 2-chains, up to the choice of the diagonals, which is the same on both sides.
*Proof.* $\partial P_k(f)$ is $-f_k + f_{k+1}$ plus one wall per edge of $f$, oriented as $f$ runs it. Summed over $F^+_k$, the walls over an edge $e$ add up to the net number of runs, which is `contour[e]`; all walls over $e$ use the same two triangles. The ends that 3.2 leaves out are pairs $+f_k - f_k$ of the sum. $\square$

**Claim.** For exact translations, $S_k = M_k \oplus [0, d_k]$, in particular $M_{k+1} \subseteq S_k$. At every point $x \notin \operatorname{supp}(\partial C)$:

1. **Non-negativity:** $w_{\partial C}(x) = w_{M_0}(x) + \sum_{k} \sum_{f \in F^+_k} w_{P_k(f)}(x) \ge 0$.
2. **Exact occupancy:** $w_{\partial C}(x) > 0 \iff x \in \bigcup_k S_k = SV(M, \gamma)$.
3. **Exact void preservation:** an enclosed void (the central hole of a closed box loop, a cavity of a hollow tool moved by less than its width) lies outside $M_0$ and every $P_k(f)$, so $w_{\partial C}(x) = 0$ there and its boundary is extracted exactly.

**Proof.**

- *($S_k = M_k \oplus [0, d_k]$):* Clearly $M_k \subseteq M_k \oplus [0, d_k]$, and $P_k(f) \subseteq M_k \oplus [0, d_k]$ since $f_k \subseteq M_k$. Conversely, let $y \in M_k \oplus [0, d_k]$ with $y \notin M_k$. On the ray $r(t) = y - t d_k$, $t \in [0, 1]$, some $r(t^*)$ lies in $M_k$. Let $t_0 = \inf \{t : r(t) \in M_k\}$. Because $M_k$ is closed, $q = r(t_0)$ lies on $\partial M_k$, where the ray enters $M_k$ along $-d_k$. A face $f \ni q$ entered along $-d_k$ satisfies $n_f \cdot d_k > 0$, so $f \in F^+_k$ and $y = q + t_0 d_k \in P_k(f)$. (A ray that grazes a crease or a vertex: $y$ lies in the closure, because $M_k$ is a closed regular solid.) $t = 1$ gives $M_{k+1} \subseteq S_k$.
- *(Non-negativity):* by the lemma and the linearity of winding numbers on 2-cycles (Jacobson et al. 2013; Zhou et al. 2016), $w_{\partial C}$ is a sum of terms in $\{0, 1\}$.
- *(Exact occupancy):* If $w_{\partial C}(x) > 0$, some term is positive and $x \in S_k$ for some $k$. Conversely, let $k^* = \min \{k : x \in S_k\}$. If $k^* = 0$, then $x \in M_0$ or $x \in P_0(f)$ for some $f$. If $k^* > 0$, then $x \notin S_{k^*-1} \supseteq M_{k^*}$, so $x \in P_{k^*}(f)$ for some $f$. In each case one term is 1 and the others are non-negative. $\square$

Poses that are not twisted but still differ from a translation by an ulp: each $P_k(f)$ is then the solid between its two ends with walls cut along the canonical diagonals, all on the same side, so non-negativity holds as above; the occupancy holds up to the rounding of the poses.

### 3.5 Note on Self-Overlapping Positive Tools

If the caller passes a multi-body tool whose shells overlap ($w_M(x) \ge 2$ somewhere), `ExactMeshSweptVolume` first detects `WindingOutsideZeroOneOfInput[0]` in the single-mesh pre-check and resolves the tool once via `ExactMeshBoolean` (`Union`) so $w_M \in \{0, 1\}$ before the cycle is built. This avoids spurious internal faces on overlapping shank/flute primitives. Note that `count_inside_out` samples one triangle per connected component, so a single self-intersecting closed component that has $w = 0$ outside its sampled triangle but a negative-winding ($w = -1$) lobe elsewhere is resolved by `w > 0` (dropping the negative lobe) rather than refused as `InsideOut`.

### 3.6 One Net per Wall Plane (`MergePlanes`, internal, on by default)

A sweep along an axis stacks its caps and wall strips in few planes. The arrangement cuts all of them against each other: about $n^2$ pieces for $n$ strips.
`ExactMeshPlaneNet` replaces the triangles of a plane that is normal to an axis or along one, with at least 16 of them, by a triangulation of their sum. Each region is in it
once, with the number of times that the triangles cover it, counted with their orientation. `ExactMeshBoolean.TriangleWeights` (internal) takes these numbers.
Only `Compute` does this; `BuildExactSweepCycle` and `ToExactMesh` give the plain cycle.

**Why the solid does not change.** The old and the new chain lie in the plane and have the same boundary, edge for edge. Their difference is a closed chain in a plane,
and its winding number is 0 at every point off the plane. So $w$ is the same everywhere off the plane, whatever was rounded inside it: the crossings that the 2D
triangulation rounds only move edges within the plane, and each input edge is joined to its rounded chain by slivers of the plane. The equality of the boundaries is
checked with integers; a plane that fails, or gains nothing, keeps its triangles.

New corners are marked, so that the clean-up of flat regions removes them like points of the arrangement. With `TrackSegmentGroups` nothing is merged, because the
groups need the walls apart.

**Weights in the boolean.** A triangle with the weight $n$ stands for $n$ copies of itself. The weight enters wherever the winding number changes by a crossing: the
rays, the walls of the cell graph, the two sides of a kept piece, and the test that the input is closed. Everything else reads geometry only. Two pieces of the
input at an edge without a third one have the same weight, because the edge is balanced, so they may share a patch as before. A flat region
(`COPLANAR_REGION_CLIPPING.md`) joins triangles of the same weight only. The weights belong to the triangles as given, so such an input is refused if it is not closed with them, never reoriented.

**The limit for oblique edges.** The walls keep their straight edges, and a rounded crossing is off them by a rounding error. So they cut the triangles and slivers around it
into tiny pieces. A plane therefore keeps its triangles if more than one in eight triangles of its net is a sliver with an area (`MinTrianglesPerSliver`). On 419 random
sweeps of prisms (combs, gears, stars, flowers) the net was 1.6 to 2.8 times faster in the median up to 12.5 % slivers, and slower from about 14 % on. Slivers without an area cost nothing; edges along the axes make only those.

**Slanted walls along an axis.** In a plane that is normal to an axis every rounded point stays in the plane. In a plane along $z$ that is normal to no axis (the wall of
a prism that moves along $z$) a rounded crossing would leave it, so there the net uses only given vertices. Triangles are grouped by the segment that they are seen as
along $z$, so the walls of one group lie between the same two lines along $z$: their edges along $z$ meet at vertices, and parallel edges do not cross. If two edges cross
elsewhere, the group keeps its triangles. Planes along no axis are left alone.

---

## 4. Normalization, Determinism & Direct Boolean Integration

### 4.1 Per-Axis Exact Work Frame

To satisfy exact $2^k$ scale invariance and handle UTM coordinates ($\sim 6 \times 10^6\text{ m}$):

- Compute per-axis exact origin `originTool` on welded tool vertices and `originPath` on deduplicated waypoints using Knuth TwoDiff (`ExactOriginAxis`, matching `MeshMiteredOffset`): shift axis $c$ by the bounding-box midpoint iff `fl(v[c] - mid) == v[c] - mid` is IEEE-754 exact for every coordinate on that axis, else `0`.
- Compute `combinedExtent` from the Minkowski sum of the centered tool and path AABBs, derive power-of-two `scaleExp`, and scale both tool vertices and waypoints by `ExactPoint3.ScaleB(..., -scaleExp)`.
- Canonicalize tool vertex and triangle order (lexicographic `(x, y, z)`, cyclic-min-vertex rotation, lexicographic triangle sort) matching `MeshCanonicalOrder` so vertex/triangle permutations give bit-identical results.
- Unscale after `ExactMeshBoolean`. When `originTool + originPath != 0` (e.g., UTM), record pre-unscale point IDs, unscale to world coordinates, verify `MeshRobustRepair.NotCleanReason` (shifting into `[2^-100, 2^100]` if needed), and run a strict `MeshRoundingRepair` pass (with `MaxDisplacement` capped relative to the tool diagonal) if unscaling created a new false contact or sliver.

### 4.2 Direct Unrounded Subtraction (CNC & Dig Engine)

`BuildExactSweepCycle()` constructs the cancelled winding-closed 2-cycle directly on realized world vertices `vWorld[i] + p_k` (using rolling $O(V)$ pose buffers and the same twist check, 3.3, on those world vertices, so nothing is unscaled; empty or collapsed cycles are refused). `ToExactMesh()` wraps it in `ExactMesh.FromDMesh(cycle)`.

A CNC simulator or chunked dig engine can then compute `new ExactMeshBoolean(workpieceOrChunk, cycle, Operations.Difference)` (or `workpiece.Difference(sweptExact).Round()`):
- One arrangement and one final rounding instead of rounding the swept volume and then subtracting it.
- `ExactMeshBoolean`'s existing outside-`MeshA` cull automatically discards sweep faces disjoint from the target chunk.

---

## 5. Batched Merge Tree for Long Trajectories

For short trajectories (`BatchSegments == 0 || SegmentCount <= BatchSegments`), the whole cancelled 2-cycle runs in a single `ExactMeshBoolean` call (empty second mesh keeps `CellGraphMinMeshes = 2` active, matching `MeshMiteredOffset`).

For longer trajectories (`SegmentCount > BatchSegments`, default `BatchSegments = 16`), contiguous chunks of `BatchSegments` segments each emit their own independent closed 2-cycle starting with $\partial M_{k_0}$, resolve via `ExactMeshBoolean` (with `ExactPlanarSimplify` collapsing coplanar CNC floors and walls immediately), and merge in a deterministic balanced binary tree (contiguous chunk ranges always share a pose, so every merge invokes `ExactMeshBoolean.Union`).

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
