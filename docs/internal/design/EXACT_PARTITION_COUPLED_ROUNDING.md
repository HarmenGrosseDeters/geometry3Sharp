# Complex-Aware Coupled Rounding Escalation for `ExactMeshPartition`

**Status:** Escalation implemented in `mesh_ops/ExactMeshPartitionCoupledRounding.cs` (enabled by default, with additive public opt-out `ExactMeshPartition.EnableCoupledEscalation`); Tier L design note, component ablation, blind verification, and soundness proofs.

**Related documents:** [EXACT_MESH_PARTITION.md](EXACT_MESH_PARTITION.md) (Policy R2 & thin-cell absorption), [SAFE_ROUNDING.md](SAFE_ROUNDING.md), [SAFE_ROUNDING_D1_DRIFT.md](SAFE_ROUNDING_D1_DRIFT.md), [EXACT_VOLUME_SIGN.md](EXACT_VOLUME_SIGN.md), [DETERMINISM_PROOF.md](DETERMINISM_PROOF.md), [SNAP_ROUNDING_3D.md](https://github.com/HarmenGrosseDeters/geometry3Sharp/blob/f30fc4b172493fbbe0a9ee4e6cbbd556a96aa0eb/docs/design/SNAP_ROUNDING_3D.md).

---

## 1. Problem Statement & Escalation Architecture

In [EXACT_MESH_PARTITION.md](EXACT_MESH_PARTITION.md), baseline Policy R2 (`B0`) rounds an exact multi-material arrangement onto IEEE-754 `double` coordinates by:
1. Running `MeshRoundingRepair` (Stage 1) independently on each 2-manifold interface sheet `(m_back, m_front)`,
2. Auditing the assembled global complex (`audit_global` + `audit_rounded_orientations`),
3. Attempting a bounded global rescue pass (`try_coupled_edge_collapse` and single-vertex nudges), and
4. Optionally absorbing certified `<= 4 ulp` thin defect cells (`AbsorbThinCells = true`).

On hard multi-material configurations—flat tetrahedron tips protruding through rotated faces (`B1`), thick lever-arm tips, sandwiched 3-material slices thicker than `4 ulp`, acute 3-material wedges, and near-coplanar curved overlaps—independent per-sheet Stage 1 collapses can create `shared = 3` double faces or invert an adjacent shell, while single-vertex nudges deadlock when opposing wall vertices must move together.

**Escalation Wiring (`ExactMeshPartition.Compute`):**
- Baseline `run_rounding_pipeline` (`B0`) and certified `<= 4 ulp` thin-cell absorption (`AbsorbThinCells`) run unchanged first. Every scene that already succeeded cleanly stays **bit-identical** with **zero** escalation overhead.
- Only when `EnableCoupledEscalation && !isClean && !absorbedAny && SafeRounding && lastStage1FailureReason is null` does `Compute()` invoke `run_coupled_rounding_pipeline` once on the already-computed `ExactMeshArrangement` and simplified sheets (`RoundingSheetSnapshot`, zero re-arrangement and zero re-simplification).
- On clean certification (`escClean == true`) and successful `build_complex_output`, the certified complex is adopted; on failure (including a `build_complex_output` failure such as a vertex valence limit), baseline outputs, witnesses, `ExactMaterialVolumes`, `OccupancyMaskOfMaterial`, status, and error are preserved intact while `partition_coupled_*` work counters and the `coupled_escalation` timer record the attempted run. Callers can set the public `EnableCoupledEscalation = false` property to disable escalation and reproduce the baseline-only output bit-for-bit.

---

## 2. Published Prior Art & LP Ablation Verdict

### 2.1 Published Prior Art
- **Milenkovic & Sacks (2019), *CAD* 108:** *Geometric rounding and feature separation in meshes*; exact-predicate polyhedral rounding and feature separation over non-inverting vertex positions, showing local feasibility is stronger than greedy 1-vertex moves on constrained thin cells while requiring careful handling of nonlinear edge-edge crossing constraints and multi-vertex coupling.
- **Freitag & Plassmann (2000), *IJNME* 49:** *Local optimization-based simplicial mesh untangling and improvement*; local feasible-region vertex smoothing to untangle inverted tetrahedral/surface stars while keeping incident signed volumes positive.
- **Devillers, Lazard & Lenhart (2020), *DCG* 64, and Valque & Lazard (2025), *CGF* 44(5):** Formal complexity and lower bounds for 3D snap-rounding; arbitrary 3D polyhedral complexes cannot be snap-rounded onto a fixed grid without worst-case exponential subdivision or topological simplification.
- **Fortune (1999), *DCG*:** *Vertex-rounding a three-dimensional polyhedral subdivision*; polyhedral modeling with exact arithmetic and controlled rounding back to floating point.
- **Gleixner, Steffy & Wolter (2016), *INFORMS JoC* 28:** *Iterative refinement for linear programming*; demonstrates that floating-point LP solutions must be certified with exact arithmetic/predicates rather than trusted directly.

### 2.2 Why Discrete `1V + 2V + Collapses` Won Over LP and Cap Flips
1. **No LP solver:** A pre-registered 4-way ablation on a 123-case hard corpus (`B0`, `B1` collapses+1V, `B2` `B1`+discrete `26×26` 2V, `B3` `B1`+exact-coefficient LP) showed `B2` beat `B3` by `+6` clean cases (`113/123` vs `107/123` zero-abs; `38/41` vs `34/41` unabsorbable) with `5.1×` lower median drift on shared solves.
2. **Keep `2V`, drop cap flips:** Component ablation on the 46 `B0`-failing scenes of the 276-scene corpus (`AbsorbThinCells = true`) showed:
   - Full (`Coll + Flip + 1V + 2V`): `40/46 (87.0%)`
   - No cap flips (`Coll + 1V + 2V`): `39/46 (84.8%)` (`-1` scene, within noise; dropping cap flips removes ~125 lines of Tier-L code and guarantees the initial `D2`-padded `TriangleBoxTree` stays conservatively valid across chained collapses without auxiliary tree buffers)
   - No `2V` (`Coll + Flip + 1V`): `33/46 (71.7%)` (`-7` scenes; keeping `2V` earns `+7` scenes for `+2.5 s`)
   - No collapses (`Flip + 1V + 2V`): `29/46 (63.0%)` (`-11` scenes and `156×` worse median drift)
   - `1V` only: `4/46 (8.7%)`

---

## 3. Core Invariants & Deterministic Design

1. **`1e-12 * AreaDiag^2` Area Floor & Cavity Propagation:**
   Every defect check enforces the `ExactMeshPartition` / `MeshRobustRepair.NotCleanReason` `1e-12 * diag^2` triangle area floor. `propagate_enclosing_cavity_diags` propagates the enclosing outer shell's diagonal onto `AreaDiag` of nested cavity shells of the same material so `ExtractMaterial(m)` passes strict `NotCleanReason`, while keeping `CompDiag` immutable for displacement bounds (`#2079` component isolation).
2. **Exact Unrounded Shell Orientation Ground Truth (`ExpectedSign`):**
   Each material shell's target volume sign (`+1` outer, `-1` cavity) is computed from the exact unrounded `ExactMeshArrangement` (`build_unrounded_ground_truth_shells` + `compute_unrounded_shell_volume_sign`) using exact `ExactPoint3` rational differences, sound `ExactInterval3` filtering, and exact `BigInteger` fallback.
3. **Deterministic Sorting (`DeterministicApis.txt`):**
   Instead of hand-rolled inline sorts, `RebuildSingleShellCache` uses `List<int>.Sort()` on distinct vertex IDs and `run_coupled_phase` uses `List<int>.Sort(Comparison<int>)` with strict total order `(VertShells[v].Count, v)` on distinct vertex IDs. Both call sites are registered as `P3` `site` entries in `DeterministicApis.txt` and audited by `G3D0001–G3D0009`.
4. **Exact Dyadic $2^k$ Scaling:**
   All search radii, step ladders, and bounds use exact power-of-two shifts (`ExactMeshBoolean.ldexp_exact`, `ilogb_pos`) with zero `float`, zero FMA, and zero parallel loops.

---

## 4. Formal Soundness, Drift, Anti-Tunneling & Termination Proofs (Tier L)

Let $K = (V, T, S)$ be the multi-material triangle complex from `arr`, with initial rounded positions $p_0(v) \in \mathbb{F}^3$, immutable component diagonals $D_{\text{comp}}(v)$, and cavity-propagated area diagonals $D_{\text{area}}(v)$.

### Theorem 1 (Non-Inversion & Exact Shell Orientation Preservation)
*If `run_coupled_rounding_pipeline` returns `isClean == true`, then every closed shell $\sigma$ of every material $m$ has exact rounded signed volume sign equal to its exact unrounded arrangement orientation sign $s^*(\sigma) \in \{-1, +1\}$.*

**Proof.**
1. `build_unrounded_ground_truth_shells` partitions each material along manifold edges and exact `ExactMeshBoolean.radial_order` pairings at non-manifold edges, then evaluates $s^*(\sigma) = \operatorname{sign}(6 V_{\text{exact}}(\sigma))$ from exact rational `arr.Exact(pid)` coordinates.
2. During search, each shell maintains an `ExactInterval` enclosure of $6 V(\sigma)$ (and a lazy `ExactDyadic` exact sum when the interval straddles zero) plus per-vertex star lists `VertToTris`, so every 1V/2V candidate move (`ShellVolumeSignAfterMove`) and edge collapse (`ShellCollapseKeepsVolume`) verifies the exact signed volume sign in $O(\deg)$ rather than $O(|\sigma|)$, requiring `InvShells` non-increasing under strict lexicographic decrease of `(InvShells, Shared3, Crossings, Degen)` and exact `== ExpectedSign` on every accepted collapse.
3. The final certification gate never trusts the incremental cache: it runs both `audit_rounded_orientations` and `find_inverted_shells_fresh` (computing `ExactPredicates.VolumeSign` from scratch on every shell) and requires zero inverted or zero-volume shells. $\square$

### Theorem 2 (Hard Displacement / Reference-Rule Drift Cap & Tree Soundness)
*If `run_coupled_rounding_pipeline` returns `isClean == true`, then every active vertex $v$ and every vertex $u \in \text{MergedVerts}[v]$ collapsed into $v$ satisfies*
$$\|p(v) - p_0(u)\|_2 \le D_2(u) := \max\bigl(\texttt{RoundingMaxDisplacement} \cdot D_{\text{comp}}(u),\; 256 \cdot \operatorname{ulp}(M_{\text{comp}}(u))\bigr).$$
*Moreover, the initial `D2`-padded `TriangleBoxTree` remains conservatively valid across all moves and chained edge collapses without cap flips.*

**Proof.**
1. `CompDiag` is immutable and separate from `AreaDiag`. Every 1V move, 2V move, and edge collapse (`dropV -> keepV`) requires `within_orig_bounds` over $v$ and every $u \in \text{MergedVerts}[v]$, and `run_coupled_rounding_pipeline` re-audits `WithinBounds` over all active vertices before certifying `isClean == true`.
2. Without cap flips, the only topological edit is edge collapse `dropV -> keepV`. Because `within_orig_bounds` requires $p(\text{keepV})$ to stay within $D_2(u)$ of $p_0(u)$ for every $u$ ever collapsed into `keepV` (transitivity of `MergedVerts`), every surviving triangle's active vertices remain inside the initial `D2`-padded AABB of that triangle in `Tree`; only tombstoned `TriDead` entries need filtering in `QueryTree`. $\square$

### Theorem 3 (Two-Layer Anti-Tunneling & Completeness Under `id1 = keepV`)
*If `run_coupled_rounding_pipeline` returns `isClean == true`, then:*
1. *(Layer 1 — Swept-Tetrahedron Completeness Lemma): No 1V move, 2V move, or edge collapse `dropV -> keepV` sweeps any surviving incident triangle across any non-degenerate, crossing-free, non-exempt nearby triangle $T_B$ (or across the partner vertex's non-exempt fan in a 2V move), even though `swept_tet_clear` excludes $\{\text{id}_0, \text{id}_1, \text{id}_A, \text{id}_B\}$ from `point_in_closed_tet` when $\text{id}_1 = \text{keepV}$.*
2. *(Layer 2 — Cross-Material Non-Overlap): No closed 2-manifold shell of any material $m_1$ lies strictly inside the closed boundary of any distinct material $m_2 \neq m_1$.*

**Proof.**
1. *Layer 1 (Swept-Tetrahedron Completeness):* Consider a surviving triangle $(v, a, b)$ moving linearly as $v(t) = (1 - t)p_0 + t p_1$, $t \in [0, 1]$, sweeping the closed tetrahedron $S = \operatorname{conv}(p_0, p_1, p_a, p_b)$ with vertex set $V(S) = \{\text{id}_0, \text{id}_1, \text{id}_A, \text{id}_B\}$ and four closed boundary faces $F_{\text{start}} = (p_0, p_a, p_b)$, $F_{\text{end}} = (p_1, p_a, p_b)$, $F_{\text{sideA}} = (p_0, p_1, p_a)$, and $F_{\text{sideB}} = (p_0, p_1, p_b)$. Let $T_B \in \text{nearby}$ be any non-degenerate, non-exempt nearby triangle (`precompute_nearby_tris` filters exact-degenerate $T_B$; on a non-inverted closed shell, any vertex/edge of a collinear triangle is still bounded by adjacent non-degenerate faces, and `audit_global` rejects any remaining exact-degenerate triangle before certification).
   - *At least one vertex of $T_B$ lies outside $V(S)$:* Because `collect_nearby_for_verts` excludes triangles incident to $\text{id}_0$ ($v$ / `dropV`), $\text{id}_0 \notin V(T_B)$. For 1V/2V moves, $\text{id}_1 \in \{-1, -2\}$ matches no real vertex ID. For edge collapse ($\text{id}_0 = \text{dropV}$, $\text{id}_1 = \text{keepV}$), `try_complex_aware_edge_collapse` checks `shares_all_three` against all triangles in `combined` and `queryBuf` before calling `passes_swept_antitunnel_single`, ruling out $V(T_B) = \{\text{keepV}, a, b\}$. Hence $V(T_B) \setminus V(S) \neq \emptyset$, and the shared simplex $K = \operatorname{conv}(V(T_B) \cap V(S))$ is empty, a vertex of $F_{\text{end}}$, or an edge of $F_{\text{end}}$.
   - *Suppose $T_B$ meets $S$ beyond $K$:* Pick any $q \in (T_B \cap S) \setminus K$.
   - *Case 1 ($\operatorname{Orient3d}(p_0, p_1, p_a, p_b) \neq 0$):*
     - If any $w \in V(T_B) \setminus V(S)$ satisfies $w \in S$, then $w \notin \{\text{id}_0, \text{id}_1, \text{id}_A, \text{id}_B\}$, so `point_in_closed_tet(pos[w], p0, p1, pa, pb, tetOrient)` tests $w$ and **rejects**.
     - Otherwise every $w \in V(T_B) \setminus V(S)$ lies strictly outside $S$. Choose one such $w$ and consider $[q, w] \subset T_B$. Because $q \in S$, $w \notin S$, and $S$ is compact and convex, the last intersection point $r = (1-\lambda)q + \lambda w$ (maximal $\lambda \in [0, 1)$ with $r \in S$) lies on $\partial S = F_{\text{start}} \cup F_{\text{end}} \cup F_{\text{sideA}} \cup F_{\text{sideB}}$. Since $K$ is an extremal face of $T_B$ opposite $w$ and $q \notin K$, $q$ has strictly positive barycentric weight on $V(T_B) \setminus V(S)$, and moving toward $w$ with $\lambda \ge 0$ keeps that weight strictly positive; hence $r \notin K$. Therefore $r \in (T_B \cap F) \setminus K_F$ (where $K_F = \operatorname{conv}(V(T_B) \cap V(F)) \subseteq K$) for at least one face $F \in \{F_{\text{start}}, F_{\text{end}}, F_{\text{sideA}}, F_{\text{sideB}}\}$.
     - If $F \in \{F_{\text{sideA}}, F_{\text{sideB}}\}$, `TriangleTriangleFilter.IntersectsBeyondShared` in `swept_tet_clear` **rejects**. If $F = F_{\text{end}}$, `IntersectsBeyondShared` in `try_complex_aware_edge_collapse` / `evaluate_local_defects` **rejects** (on 1V/2V moves, a newly exact-degenerate $F_{\text{end}}$ cannot certify clean because `audit_global` rejects all exact degeneracies and Layer 2 audits final nesting). If $F = F_{\text{start}}$, $T_B$ already intersected the pre-move triangle $F_{\text{start}}$ beyond shared vertices (impossible for any crossing-free pre-move triangle).
   - *Case 2 ($\operatorname{Orient3d}(p_0, p_1, p_a, p_b) = 0$, coplanar/flat $S$):* A planar convex hull of 4 points is either a triangle (one of the 4 faces) or a convex quadrilateral whose two opposite-diagonal triangulations are two pairs of the four faces $\{F_{\text{start}}, F_{\text{end}}, F_{\text{sideA}}, F_{\text{sideB}}\}$ (in whichever cyclic order the 4 vertices appear), so $S = F_{\text{start}} \cup F_{\text{end}} \cup F_{\text{sideA}} \cup F_{\text{sideB}}$ holds in all cyclic orders (any collinear side face is a boundary edge contained in the remaining faces). Thus $q \in (T_B \cap F) \setminus K_F$ for a non-degenerate face $F$ and is caught by `IntersectsBeyondShared`.
   - *2V moves & cross-fan protection:* For a 2V move $(u_0, v_0) \to (u_1, v_1)$, `passes_swept_antitunnel_pair` decomposes each shared triangle $(u, v, w)$ into the two-step homotopy $(u_0, v_0, w) \to (u_1, v_0, w) \to (u_1, v_1, w)$ across swept tetrahedra $S_1 = \operatorname{conv}(u_0, u_1, v_0, w)$ and $S_2 = \operatorname{conv}(v_0, v_1, u_1, w)$, and checks Step 1 (`u`-only and $S_1$) against both `near` and non-exempt `v`-only triangles at $v_0$, and Step 2 (`v`-only and $S_2$) against both `near` and non-exempt `u`-only triangles at $u_1$ (with `u` mapped to `-1` to match $u_1$). Any crossing of the shared intermediate face $F_{\text{mid}} = (u_1, v_0, w)$ by a triangle with vertices outside $S_1 \cup S_2$ must enter and exit the union $S_1 \cup S_2$ through its outer boundary faces (checked by `swept_tet_clear`, $F_{\text{start}}$, and $F_{\text{end}}$), while any vertex inside $S_1$ or $S_2$ is caught by `point_in_closed_tet`.
   - Consequently, excluding $\text{id}_1 = \text{keepV}$ from `point_in_closed_tet` eliminates the false-rejection bug where every `keepV`-incident triangle trivially satisfied `point_in_closed_tet(pos[keepV]) == true` (which previously caused `0` collapses) while losing **zero** tunneling cases.
2. *Layer 2 (Shell-Based Cross-Material Non-Overlap):* Initially crossing or inverted triangles are exempt from Layer 1 so valid untangling moves are not blocked. Once `audit_global` certifies zero crossings, zero `shared = 3`, zero degeneracies, and zero inverted shells, `audit_cross_material_nesting` partitions each material $m_1$ into closed 2-manifold shells via `ExactMeshEdgeGroups.GroupEdges` and `pair_nonmanifold_shell_edge` (never merging pinch-connected shells) and checks each shell against every distinct material $m_2 \neq m_1$ via exact ray parity (`try_exact_ray_parity`) on off-boundary vertices, falling back to exact `BigInteger` rational barycentres $(a + b + c) / 3$ with perturbed $+X$ ray parity (`try_exact_barycentre_ray_parity`, zero floating-point rounding) on non-`(m1, m2)` triangles when all shell vertices lie on $\partial m_2$, and conservatively refusing if off-boundary geometry cannot be certified outside $m_2$. $\square$

### Theorem 4 (Deterministic Termination & Exact $2^k$ Scale Invariance)
*`run_coupled_rounding_pipeline` always terminates deterministically, and scaling all input coordinates by $2^k$ (within Stage 1's supported exponent window $[2^{-200}, 2^{200}]$) yields bit-identical topology and $2^k$-scaled IEEE-754 vertex bit patterns.*

**Proof.**
1. *Termination:* Every loop has hard deterministic caps (`maxPasses <= 4` in Phase A, single Phase C residual pass with `maxPasses <= 3`, `<= 3` 2V rounds per phase, `<= 512` collapse edits per drain, `MaxTotalCollapseAttempts = 4096`, `MaxDiscreteCandidatesPerVertex = 512`, `MaxTotalSingleEvals = 32768`, `MaxJointProbesPerPair = 8192`, `MaxTotalJointProbes = 131072`, `MaxJointEvalsPerPair = 128`, `MaxTotalJointEvals = 2048`), every accepted 1V/2V move strictly decreases the non-negative lexicographic tuple `(InvShells, Shared3, Crossings, Degen)`, and every accepted collapse removes at least one triangle.
2. *Determinism & $2^k$ Scaling:* `ExactMeshPartitionCoupledRounding.cs` is enrolled in `G3D0001–G3D0009` with `DeterministicApis.txt` coverage, zero `float`, zero FMA, and zero parallel loops. All thresholds and step ladders are exact degree-1 homogeneous under `ldexp_exact(..., k)` and all exact predicates are sign-invariant under positive scaling. $\square$

*Order of the checks (the results do not depend on it).* A place is taken only if its defects are strictly fewer and no sweep of Theorem 3 is rejected. At one corner it is mostly the same incident triangle whose sweep is rejected at place after place, so its sweep comes first, before the defects of the place are counted (`swept_order`, `LastSweptReject`). At a corner with 307 triangles and about 10,000 nearby ones a rejected place costs one sweep in place of the count and up to 307 sweeps.

---

## 5. Measured In-Process Escalation Benchmark & Blind Verification

Full in-process before/after measurements (`EnableCoupledEscalation = false` vs `true`) on both the 276-scene dev corpus and the 200-scene unseen blind corpus (`C3` seeds `6000+`, `C4` seeds `9100+`)—reporting strict `NotCleanReason(checkSelfIntersections: true) == ""`, `PinchSafeNC`, `RoundingClean`, and wall-clock timings—are recorded in [benchmarks/PartitionCoupledEscalationBenchmark/README.md](../../../benchmarks/PartitionCoupledEscalationBenchmark/README.md).

## 6. The last step: flat layers and tiny places (#3982)

`ExactMeshPartition.TinySpots.cs` runs after the escalation, for results that are still not clean. Two causes were left on real scenes and on turned boxes with faces in one plane:

- **Flat layers.** Two inputs with a common plane that a rotation parts in the last digit leave layers without a thickness that `double` can hold. The rounding makes them flat and cuts them off from their material at single vertices (a pinch that the exact complex does not have). Their two sides have different triangles, so nothing cancels.
- **Tiny places.** All corners of the defect triangles lie within the displacement bound, where several walls meet. No single edge there can collapse (the link condition of one wall fails).

**Steps.** Each round starts from the defect lists of the audits, and ends with an audit of the whole complex; at most 8 rounds. A round without a step ends them.

1. `fill_flat_pieces`: a closed piece of a material between two parallel planes, and at most 4 ulp thick on average at the exact places of its vertices (`is_thin`, twice the volume over the area; the ulp of the component's largest coordinate; the places are rounded to doubles, so the limit is good to about 1.5 ulp), goes to the neighbour with the largest wall to it. That wall goes, the others change their material. No vertex moves.
2. `TryCut`: a flat fan that hangs on its material elsewhere is cut off with a cap over its ring, and goes to a neighbour in the same way.
3. `TryDraw`: all vertices in a ball go to one of them. The ball grows from the size of the defect to the displacement bound. Of triangles with the same three corners only the wall between the outer two materials stays (`net_wall`).

**Why the result is right.**

- *Closed.* Steps 1 and 2 give a closed region from one material to another, so the boundary of each changes by a closed surface. Step 3 maps every boundary by a map of the vertices, and a mapped cycle is a cycle; `net_wall` only cancels opposite triangles.
- *Close.* In step 3 the new place is within the displacement bound of the exact place of every vertex merged into it (`within_orig_bounds`). In steps 1 and 2 the way from the exact wall to its new place is at most the way that the rounding moved the vertex plus the thickness of the piece, and `is_flat` keeps this sum within the bound. Several such pieces on top of each other move a wall further each time without moving a vertex, so `Shift` keeps for each vertex how far its walls went, `is_flat` adds it, and step 3 adds it for the vertices it moves.
- *No cell is lost.* A cell or a hollow of the exact complex never goes as a whole; that stays with `AbsorbThinCells`, its limit of 4 ulp and its list `AbsorbedCells`. The check that counts is `KeepsCells`, on the final result: every cell of the exact complex, a hollow included, needs a cell of its own in the result, with at least half of the area of its outer shell in triangles that can come from it (all of their vertices, or vertices merged into them, lie on it; a vertex that the exact complex has only on other materials rules the triangle out, one that the rounding made says nothing). The pairs are found by augmenting paths. If two cells were joined or one is gone, there are too few for all, whichever step did it. A cell cut in two could hide a join from that count, so no shell of the result may have a quarter of the walls of two cells either, in triangles that can come from one cell only, and a shell is not taken for a cell if it has a quarter of the walls of another one, or triangles that can only come from one other and none that can only come from this one. Where every triangle can come from several cells, the volumes decide: the shell may have as much more than the cell as the walls can gain within the displacement bound (at most twice the bound times both areas). What a cell holds counts for neither; which shell lies in which cell is decided at the exact points, for a corner can be closer to a wall than its rounding. An intact cell always fits. A cell that is lost was thinner than that, so a part with more volume is not taken for it, but one that is about as thin still is. So a cell may lose less than a quarter of its walls to another one.
  - A shell counts as a cell if its volume is positive, by its exact sign on both sides. A shell around something else inside a cell has a negative one; what it holds is a cell itself, and two such shells may become one where two solids come to touch.
  - The rules inside the steps only keep the search from ways that this check would refuse: step 1 takes pieces with a contact where the piece and another one come from one fan of the exact complex (`PartedFans`) and leaves the largest piece of each cell, steps 2 and 3 ask `loses_shell`. Alone they are not enough: a triangle with all corners on two cells says nothing about either, a merged vertex can join fans of two cells, and the wall that a piece takes away can be the last one of its neighbour.
  - It is no promise for the shape of a thin layer: one thinner than the displacement bound can lose a part, as in the rounding before this step.
- *Clean.* The result is taken only if all audits pass (degenerate, crossing and double triangles, orientation of the shells, pinches, nesting of the materials, area floor of the sheets), and only in place of a result that was not clean. Everything else stays bit for bit.

**Cost.** A failed ball is not tried again until a step changes something, and all rounds together compare at most 4 million pairs of triangles plus 1,000 for each triangle. The search for flat pieces and the audits go once over the triangles of each material, however many contacts it has, and at a contact once over the corners of the fans there, however many cells touch (800 cells at one vertex: 0.6 s, with the pairs of fans one by one more than 100 s). The token is read for each contact and before each defect. `TryPart` and `TryPartSide` (6.1) try many places for one defect, so they look at the limit and the token before each. The scenes that came out clean needed up to 224,000 pairs (321 triangles).

The weight of a defect in the comparison of a step is 4, that of a pinch 1: a cut can leave pinches that the next round removes.

**Order.** The step must run last. Before the escalation it changed results that the escalation makes clean without it (4 clean scenes became marked, 38 other ones changed).

### 6.1 The steps that lose no vertex

On a run over 440 random scenes of real models, most results that stayed marked had one of these causes: walls of two inputs with nearly the same place whose edges the repair of the sheets flipped differently, so that flat triangles cross; triangles without an area (caps) along a side where several walls meet; a contact that the rounding made; and a thin cell that the repair turned over. Drawing the place together does not help there, for the vertices are farther apart than the bound or belong to different cells.

If the steps above do not make the result clean, `TryClean` starts again from the complex before them, now with these steps too. So a result that the steps above make clean stays bit for bit as it was. For each defect the first step that leaves fewer defects is taken, in this order: `TryCut`, then the ones below, then `TryDraw`; caps come before all other defects.

- `TryNet`: walls with the same three corners become the wall between the outer two materials.
- `TryFlip`: a side of one of two triangles that cross is flipped. Both triangles of the flip are of one sheet, and the two diagonals cross when seen along their common normal. (Up to three flips in a row before the count of defects was looked at cured no more of the 640 generated scenes or the 18 real ones.)
- `TryJoin`: a corner that lies on the wrong side of a side or a triangle of another wall, closer than the bound. All triangles at that side (or with those corners) are split at the corner.
- `TrySplit`: for a cap, a flip of its long side; else the corner moves off the side by a small part of the bound; else the side is led through the corner as in `TryJoin`.
- `TryPart`: a material touches itself where the exact complex does not. One of the parts gets a vertex of its own, at the exact place of a vertex that was merged into this one, or a small part of the bound beside it. Where the part has a side in common with other walls, a triangle between the two vertices closes the gap. One part goes in each round, so a contact of more than nine parts stays.
- `TryPartSide`: a material has a side more than twice where the exact complex does not. Two triangles of one sheet there get a new corner in the middle of the side, a small part of the bound beside it.
- `TryRestore`: the vertices of a cell that is turned over, or of a contact, go back to their exact places. `TryTurn`: one corner of a tetrahedron that is turned over goes to the other side of its opposite face.

**Why the result is right.** The argument is that of section 6; what is new:

- *Closed.* A split replaces a triangle by triangles with the same boundary once every triangle at the side is split, and a flip keeps the boundary of the two. In `TryPart` the boundary of each material in the part runs along a side `v-w` some number of times more in one direction; the triangles `(v, v', w)` take exactly this number (`gaps_beside`), so nothing stays open.
- *Close.* Each corner of a triangle has a bound `w` on how far the wall is from its exact place there: its own way from its exact place, or what `Shift` says. At any other point of the triangle the bound is the mean of its three corners, by the weights of the point. This holds when only vertices move, and the steps keep it:
  - A split leads a side `a-b` through a corner `c` at the distance `h` from it. A point of the new triangle with the weight `λ` for `c` lies `λ h` at most from a point of the old one that has `λ` for the place on `a-b` instead of `c`. So `w(c) = max(w(a), w(b)) + h` is enough (`way_led`), and nothing changes at the other corners. In a triangle it is the same with its three corners.
  - A flip from `a-b` to `c-d` moves the wall by the distance `h` of the two sides where they cross, and by less towards the four sides around. The old bound, plus this, and the new bound are both linear on the four triangles that the two sides cut, so they are compared where the two cross: `w(c) = w(d) = max(w(a), w(b)) + h` is enough.
  - Walls that go onto each other (`fill_flat_pieces`, `TryCut`): one wall stands for all of them, so each corner gets the largest `w` of the piece and its thickness (`carry`).
  - When the vertex moves on, `Shift` grows by the way it moves. A step is refused if a `w` would pass the displacement bound. The first run keeps its older sum of a vertex's way and its `Shift`.
- *No cell is lost, clean:* the same checks at the end (`KeepsCells`, all audits). A new vertex counts as the one that it stands for (`CopyOf`).
- *The origin of a triangle.* The two triangles after a flip share out what both covered, and one of them can lie on the face of the other. A triangle farther from the plane of its face than the bound takes the closest face among the triangles of the step (`renew_source`). What the rounding of the face's normal can make of the distance counts for the face that the triangle has, so a face hardly wider than an ulp keeps its triangle.

- *A contact of the exact complex.* The criterion of #2205 knows a rounded fan by a vertex that only one exact fan has at the contact. The repair of a sheet can replace this vertex by a flip next to the contact, and a contact that the exact complex has was marked. In this step a fan is also known by its cell (`fan_of_cell`): it has a vertex of the exact complex that lies on one shell of the material alone, all of its exact vertices lie on that shell, and the same goes for the vertices merged into these; exactly one exact fan at the contact is on the shell, and nothing was merged into the contact. If two exact fans there are on one shell, or the fan has new vertices only, it stays a defect.

- *A contact along a side.* Two walls of a material that run along one side can hang together across it, so that there is one fan at each end and the criterion of #2205 sees nothing. In the run with all steps, a side that a material has more than twice is a defect unless the exact complex has it with as many triangles, between the same vertices or ones merged into them (`HasSide`). A result that is clean without that run gets the run too if it has such a side (`AllSidesMade`, `OnlySides`), and keeps its state from before if the run does not end clean, so the check never marks a result (#4397). On 335 scenes of real models 5 of 428 right results with such sides had one that the rounding made: a slit narrower than the last digit had closed. A result of the coupled escalation is not checked; none of about 7,000 generated ones had such a side. Where two boxes with a face in one plane give parts that meet along a line, the exact complex can have a gap thinner than the last digit there and no step parts the walls; the contact stays.

**Cells that would be lost.** A step that `loses_shell` refuses, `KeepsCells` or a cell that stays turned over names the cell (`LostCells`). With `AbsorbThinCells`, `try_absorb_thin_defect_cells` then gets these cells, with its own certificate of 4 ulp and its list `AbsorbedCells`, and the rounding runs once more without them. If that round is not clean either, the result is the one before it (`RoundSnapshot`). A thicker cell is never taken, and the result stays marked.

**What stays marked.** Many thin layers folded on each other, rows of caps beside another layer, and cells thinner than the displacement bound but thicker than 4 ulp that no step can keep.

## 7. What the repeated checks keep (#3982)

`audit_global` runs again after each repair pass, about ten times in a hard scene, though few triangles change in between.

**Crossings (`CrossingMemory`).** Whether two triangles cross depends on their three corners and the places of these alone, and the test is exact. So a pair keeps its answer while neither triangle changes. The memory holds the places, the sorted corners and the triangles that crossed another one. A triangle is unchanged if the last audit had one with the same three corners, each at the same place; nobody reports changes to it, so no repair step can forget one. The next audit tests the pairs with a changed triangle, and those of two triangles that both crossed another one. All other pairs are still apart. Degenerate triangles, double faces, orientation, nesting and volumes are checked in full each time.

**Walls ahead of a point (`ShellWalls`).** The questions whether a shell lies in another one, or a material in another one, send a ray along x. A triangle whose box lies beside the point, or before it, is not hit; this holds at the exact points too, since rounding keeps the order of coordinates. After 100 questions to the same shell a box tree finds the others.

**Known crossings first (`PairOrder`).** Policy R2 and the coupled phase end the count for a place as soon as it is no better than the best one, so they test the pairs that crossed at earlier places first, the frequent ones in front. The count and the choice of the place do not depend on the order.

**Crossings that no move ends (`PairOrder.Fixed`).** Policy R2 tries about 2,000 places for a corner that it cannot cure. Only two sides of a triangle move with its corner. If the third side already meets a triangle with which it shares no corner, the two cross at every place where the moved triangle is not degenerate, so this is tested once. In the coupled phase two corners can move; a triangle with both has no side that stays.

**Sheets that come again (`SheetRepairs`).** After thin cells were absorbed, all is rounded again, though most sheets are as they were. `MeshRoundingRepair` is deterministic and gets nothing but the sheet, its fixed corners and its two bounds, so a sheet with the same input takes the result of the last rounding.

**What did not pay.** Determinants with the corner in one row change linearly with it, so signs at the 8 ends of a box hold in all of it. That ended 10 % of the remaining tests and saved no time: the other crossings are contacts without a strict sign, or end within the box (not told apart). Skipping a corner near which nothing has changed since a failed search never applied in two slow scenes: each pass there also collapses edges, which ends what was kept.
