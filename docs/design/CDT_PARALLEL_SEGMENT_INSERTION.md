# Parallel Segment Insertion in `ConstrainedDelaunayMesh2` (Route A Design Note)

**Status:** Design note for independent cross-check (no Route A code implemented yet).  
**Related:** Issue #2220 (Step 0 profile and upper bounds), [CDT_M2_COVER_CERTIFICATE.md](CDT_M2_COVER_CERTIFICATE.md), Blelloch–Gu–Shun–Sun (2016, 2020).

---

## 1. Goal and Contract

Parallelize segment recovery (`Builder.InsertConstraints` in `comp_geom/ConstrainedDelaunayMesh2.cs`) using **deterministic reservation rounds** (Route A, Blelloch–Gu–Shun–Sun 2016/2020) so that:

1. **Bit-identical output:** For any input, `ConstrainedDelaunayMesh2` produces the exact same `Vertices`, `Triangles`, `Neighbours`, `Labels`, `Subsegments`, `SubsegmentSources`, `CompactSavedSources`, and `Diagnostics` (bit-for-bit) as today's serial execution, regardless of `MaxThreads` (1, 2, 4, 8, ...).
2. **ResolveCrossings included:** The proof and protocol cover both `ResolveCrossings == false` and `ResolveCrossings == true`.
3. **Clean-room & papers-only:** Based solely on Blelloch, Gu, Shun & Sun (2016/2020), Sloan (1993), and Shewchuk & Brown (2015); no Triangle/Triangle.NET or CGAL code.

---

## 2. Today's Serial Execution Model

`Builder.InsertConstraints()` processes constraints in fixed input order:
`Rings` -> `Regions` (ring boundaries) -> `PreloadedSources` -> `Segments`.

Each initial constraint `P` is passed to `Drain(P)`, which uses a LIFO `Stack<Piece> pending` and processes `InsertPiece(piece, pending)` until `pending` is empty. For a piece `(u, w)` on the current kernel state `K = (V, H, Seg, Pts, leaving, Sources, VertexCount, TriangleSlots)`:

1. **Degenerate (`u == w`):** no-op.
2. **Existing edge (`k.FindEdge(u, w)` returns `existing >= 0`):**
   - If `Seg[existing] < 0`: checks the two opposite apices `apex` of `existing` and `H[existing]` for `Near(apex, u, w, piece) && !NearPoint && Shortens`. If triggered, calls `Split(apex, piece, pending)` (pushes `(apex, w)` then `(u, apex)`; **zero mutation to `K`**). Otherwise calls `k.SetConstraint(existing, k.NewConstraint(...))`.
   - If `Seg[existing] >= 0`: calls `k.AddConstraintSource(Seg[existing], ...)` for each source of `piece`.
3. **Walk from `u` toward `w`:**
   - Scans `k.Star(u)` starting from `k.leaving[u]` to find the unique triangle `h / 3` whose wedge at `u` contains direction `u -> w`.
   - Checks the two vertices `a, b` of `h` for tolerance-split (`WithinPieceTolerance && NearSources && Shortens`). If triggered, calls `Split` (**zero mutation to `K`**).
   - Loops through crossed triangles (`crossedHalfEdges` = `[h_0, h_1, ..., h_{m-1}]`):
     - If `Seg[h] >= 0`: calls **`Cross(piece, h, pending)`**.
     - If the opposite vertex `v` is collinear (`Orient2d(pu, pw, pv) == 0`) or within tolerance (`WithinPieceTolerance && NearSources && Shortens`): calls `Split(v, piece, pending)` (**zero mutation to `K`**).
   - Once `v == w` is reached without crossing or splitting: calls **`k.RecoverEdge(u, w, crossed)`** (`RecoverEdgeSloan` or `RecoverEdgeCavity`) followed by `k.SetConstraint(edge, k.NewConstraint(...))`.

### What `Cross(piece, h, pending)` mutates

When `ResolveCrossings == true`, `Cross` performs:
1. `other = k.UnconstrainSlice(h)` (clears `Seg[h]` and `Seg[H[h]]`).
2. `k.RestoreDelaunayEdge(h)` (Lawson flip cascade starting at `h` — can flip unconstrained edges outside the original walk).
3. `located = k.LocatePointFromCanonical(x.x, x.y, h / 3, out exact, out onEdge)` (deterministic walk from `h / 3`, canonicalized to `min(e, H[e])` on shared edges).
4. `p = exact >= 0 ? exact : NearVertexInTriangle(x, located, piece, other)`.
5. If `p < 0`: `p = k.InsertPointLocated(x.x, x.y, located, onEdge)` (allocates `VertexCount++`, splits 1 triangle into 3 or 2 into 4 via `NewSlots(2)`, runs Lawson flips).
6. Pushes 4 sub-pieces onto `pending` (LIFO): `(r, p)`, `(p, l)`, `(p, w)`, `(u, p)`, which `Drain` processes **before** advancing to the next top-level constraint.

### Why Output Depends on Exact IDs and Slot Order

`NonDelaunayEdges()`, `RestoreDelaunay()`, `Output()`, and `Builder.Build()` iterate `t = 0 .. TriangleSlots - 1` and `e = 0 .. 2`:
- `triangles[]`, `neighbours[]`, `labels[]` are ordered by compactified `t` (`id[t]`).
- `subsegments[]` are ordered by `(t, j)` for `nb < 0 || nb > i`.
- `VertexCount` assigns IDs to crossing vertices `p`, which feed into `outId[]` and `rot` (minimum vertex ID rotation `a < b && a < c` in `Builder.Build()`).
- `k.Sources` assigns sequential constraint IDs `0, 1, ...`, which feed into `k.Seg[]` and `savedSourceMap[]`.

Therefore, **bit-identical output** requires not only the same final set of edges and triangles, but also **identical `V`, `H`, `Seg`, `Pts`, `VertexCount`, `TriangleSlots`, and `k.Sources` state** (or an explicit canonicalization step, which is out of scope for bit-identity against serial master).

---

## 3. Exact Conflict Footprint

Define the **conflict footprint** $F(\text{op})$ of a single `InsertPiece` execution $\text{op}$ on kernel state $K$ as a set of **triangle slots** $T(\text{op}) \subseteq [0, \text{TriangleSlots})$ and **constraint IDs** $C(\text{op}) \subseteq [0, \text{Sources.Count})$:

1. **Split (`ov == 0` or tolerance split):**
   - Reads only (`V, H, Seg, Pts, leaving[u]`), mutates nothing in $K$.
   - $T(\text{op}) = \text{walked triangles}$ (read-set), write-set $= \emptyset$.
2. **ExistingEdge (`FindEdge(u, w)` succeeds without split):**
   - Write-set: the two triangles sharing `existing`: $\{ \lfloor \text{existing}/3 \rfloor, \lfloor H[\text{existing}]/3 \rfloor \}$ (if `existing` is not a ghost twin, both are real; if hull, one is ghost), plus `Seg[existing]` / `Sources[Seg[existing]]`.
   - Read-set: `Star(u)` (to locate `existing` and check the two opposite apices).
   - **Conflict footprint $F(\text{op})$:** the two triangles incident to `existing` (plus `Star(u)` if `Star(u)` can be mutated by a concurrent op).
3. **`RecoverEdge(u, w, crossed)`:**
   - Let $C_{\text{walk}}$ be the set of triangles traversed by `crossed` (specifically, $\lfloor h_0/3 \rfloor$, $\lfloor H[h_0]/3 \rfloor$, and each subsequent $\lfloor H[h_i]/3 \rfloor$ up to $w$).
   - Both `RecoverEdgeSloan` and `RecoverEdgeCavity` **only flip/rewire diagonals strictly inside $C_{\text{walk}}$**:
     - No vertex outside $C_{\text{walk}}$ is added or moved.
     - No edge on $\partial C_{\text{walk}}$ is flipped or unconstrained.
     - **Crucial boundary effect:** Although no triangle outside $C_{\text{walk}}$ is rewritten in `V` or `Seg`, `RecoverEdge` **rewires `H` on the exterior twins** of $\partial C_{\text{walk}}$ (because the interior triangle slot adjacent to a boundary edge $b \in \partial C_{\text{walk}}$ may change during flips/earcut), and updates `leaving[v]` for vertices $v \in \partial C_{\text{walk}}$.
   - Therefore, the **exact conflict footprint** of `RecoverEdge` is:
     $$T(\text{op}) = C_{\text{walk}} \cup \{ t' \mid t' \text{ shares a boundary edge } b \in \partial C_{\text{walk}} \text{ with } C_{\text{walk}} \}$$
     i.e., **the cavity $C_{\text{walk}}$ plus the 1-ring of triangles across its boundary edges** (every triangle whose `H` or `V` or new-edge adjacency touches the cavity).
   - Note: `RecoverEdge` allocates **0 new triangle slots** and **0 new vertices**, and allocates **1 constraint ID** in `k.Sources`.
4. **`Cross(piece, h, pending)` (with `ResolveCrossings`):**
   - Mutates `Seg[h]`, `Seg[H[h]]`, runs `RestoreDelaunayEdge(h)`, runs `LocatePointFromCanonical`, optionally calls `InsertPointLocated` (`NewSlots(2)`, `VertexCount++`, Lawson flips).
   - Because Lawson flips in `RestoreDelaunayEdge(h)` and `InsertPointLocated` can propagate beyond $C_{\text{walk}}$ across any unconstrained edge whose `InCircle` test fails, the **exact conflict footprint** is:
     $$T(\text{op}) = C_{\text{walk}} \cup C_{\text{Lawson}} \cup \{ t' \mid t' \text{ shares an edge with } C_{\text{walk}} \cup C_{\text{Lawson}} \}$$
     where $C_{\text{Lawson}}$ is every triangle visited by `InCircle` or flipped/split during `RestoreDelaunayEdge(h)` and `InsertPointLocated`, plus `NewSlots` allocated by the split.

---

## 4. Commutativity and Bit-Identity Proof

### Lemma 1 (Topological & State Commutativity on Disjoint Footprints)
Let $\text{op}_1, \text{op}_2$ be two `InsertPiece` executions on state $K$ (neither of which is a `Cross` pushing un-drained children, or whose entire `Drain` subtrees have been expanded). Suppose:
1. $T(\text{op}_1) \cap T(\text{op}_2) = \emptyset$, and
2. $C(\text{op}_1) \cap C(\text{op}_2) = \emptyset$ (disjoint constraint IDs read/modified).

Then:
- Neither $\text{op}_1$ nor $\text{op}_2$ reads or writes any `V[3t..3t+2]`, `H[3t..3t+2]`, `Seg[3t..3t+2]`, `Tag[t]` for any $t$ in the other's footprint.
-Wait: what about `leaving[v]` when $v \in \partial C_1 \cap \partial C_2$ (a shared endpoint or boundary vertex)?
  - `InsertPiece` uses `leaving[u]` only as the starting half-edge of the full circular `Star(u)` scan to find the unique wedge containing direction $u \to w$ (or edge $(u, w)$). Because the wedge/edge is unique and $\partial C_1, \partial C_2$ do not overlap in triangles (only at the vertex $v$), the star walk at $v$ finds the exact same half-edge $h$ regardless of which half-edge `leaving[v]` points to.
  - However, `leaving[v]` itself is written by `Touch(t)`. If `leaving[v]` is only used as a starting point for full-star scans (and `LocatePointFrom` uses `hint`, not `leaving`), `leaving[v]`'s final value does not affect `V, H, Seg, Pts`. (To make `leaving[v]` itself bit-identical, any shared boundary vertex `v` simply takes the write from the **higher** serial index $\max(i, j)$ in Phase 2, matching serial order!).
- Therefore, executing $\text{op}_1$ then $\text{op}_2$ produces the **exact same** `V`, `H`, `Seg` topology as executing $\text{op}_2$ then $\text{op}_1$, up to the sequential IDs assigned by `NewConstraint`, `NewVertex`, and `NewSlots`.

### Theorem 1 (Prefix-Preserving Reservation Rounds Are Bit-Identical to Serial Order)
Consider a batch of $B$ pending pieces $[P_0, P_1, \dots, P_{B-1}]$ in exact serial order, where $P_0$ is the next piece in the serial `InsertConstraints` / `Drain` stream.

**Round Protocol:**
1. **Parallel Speculative Phase (Read-Only on $K$):**
   Each worker $i \in [0, B-1]$ executes the read-only walk of $P_i$ on the immutable snapshot $K$:
   - If $P_i$ is a `Split`, it records the two child pieces and a **read-only** footprint $R(P_i)$ (the walked triangles).
   - If $P_i$ is `ExistingEdge` or `RecoverEdge`, it records the cavity + 1-ring footprint $T(P_i)$, and the number of new `Sources` IDs ($\Delta s_i \in \{0, 1\}$). (0 new vertices, 0 new slots).
   - If $P_i$ is `Cross`, it records the dry-run Lawson footprint $T(P_i)$ (using a thread-local scratch overlay or dry-run flip tracker on $K$ without mutating $K$), $\Delta v_i \in \{0, 1\}$ new vertices, $\Delta \text{slots}_i \in \{0, 2\}$ new slots, and its 4 child pieces.
2. **Reservation Phase:**
   Each $P_i$ attempts to reserve every triangle slot $t \in T(P_i)$ (and $R(P_i)$ for `Split`) via `Interlocked` atomic `min`: `reservedBy[t] = min(reservedBy[t], i)`.
   (For constraint IDs in `ExistingEdge` / `Cross`, also reserve `Seg` IDs in `C(P_i)` via `min`.)
3. **Deterministic Commit Set Selection (Why Naive Out-of-Order Commit Breaks Serial Equivalence):**
   Suppose $P_0$ commits, $P_1$ is **deferred** because $T(P_1) \cap T(P_0) \neq \emptyset$, and $P_2$ has $T(P_2) \cap T(P_0) = \emptyset$ and $T(P_2) \cap T(P_1) = \emptyset$.
   - **Subtlety:** Even though $T(P_2) \cap T(P_1) = \emptyset$ on snapshot $K$, in serial order $P_1$ runs **after** $P_0$ on $K \oplus P_0$. Could $P_1$'s walk on $K \oplus P_0$ expand into $T(P_2)$?
     - **Yes**, in general: if $P_0$ flipped/split triangles in $T(P_0)$ that overlapped $P_1$'s walk, $P_1$'s new walk on $K \oplus P_0$ could take a different path, or hit a crossing, or trigger a Lawson cascade that reaches $T(P_2)$!
     - **Furthermore**, if $P_1$ is a `Cross` or `Split`, in serial order $P_1$'s **entire `Drain` subtree** executes before $P_2$.
   - **Sufficient Condition for Bit-Identical Commit:**
     In round $r$, let $m \le B$ be the **conflict-free prefix** (or more generally, the set $I$ of pieces $P_i$ such that:
     1. $P_i$ wins all its reservations ($reservedBy[t] = i$ for all $t \in T(P_i)$), **AND**
     2. **No earlier deferred piece $P_j$ ($j < i$) can reach $T(P_i)$** — which is trivially satisfied if we commit the **maximal prefix** $P_0, \dots, P_{m-1}$ where all $P_0, \dots, P_{m-1}$ are mutually disjoint, OR if we only defer $P_j$ and allow $P_i$ ($i > j$) when $P_j$ is confined to a bounding region disjoint from $T(P_i)$).
     - Wait: if we only commit a prefix $P_0 \dots P_{m-1}$, what is the expected prefix length $m$?
       - For **unordered / spatially independent inputs** (e.g., `parcels` or `terrain` breaklines): consecutive segments in input order are often adjacent (e.g. a polyline or parcel ring shares endpoint $v$!). If $P_0 = (v_0, v_1)$ and $P_1 = (v_1, v_2)$ share vertex $v_1$:
         - Their **walks** $C_{\text{walk}}(P_0)$ and $C_{\text{walk}}(P_1)$ share the 1-ring around $v_1$!
         - If $T(\text{op})$ includes the 1-ring of $\partial C_{\text{walk}}$, then **every consecutive pair of segments in a polyline or ring conflicts at their shared vertex $v_1$**, making the conflict-free prefix length $m = 1$!

---

## 5. Critical Engineering Finding: The Shared-Vertex Bottleneck & How to Overcome It

Section 4 exposes the **single most important design constraint** for Route A:

> In `coastline` (1 ring of 400k edges), `parcels` (100k rings of 4 edges), and `terrain` (contour polylines), consecutive segments in input order **share endpoints** ($v_1$). If two segments sharing $v_1$ conflict, then a strict serial prefix has $m = 1$ (zero parallelism).

Two mechanisms resolve this while preserving **bit-identity**:

1. **Batching across non-adjacent constraints (Strided / Multi-Ring Batch):**
   - In `parcels-400k` (100k separate rings) and `terrain-400k` (thousands of separate contour lines), different rings/polylines are **spatially separated** and do **not** share endpoints.
   - If the batch $[P_0, \dots, P_{B-1}]$ is drawn from $B$ **independent** rings/segments, consecutive items in the batch do **not** share vertices.
   - **To preserve serial bit-identity:** We still need to know that an earlier deferred $P_j$ ($j < i$) cannot interfere with $P_i$. By **Theorem 1**, this holds if:
     - Either we **re-order** only across independent components? No — re-ordering changes `k.Sources` IDs unless we assign `k.Sources` IDs in serial order **or** we prove `P_j` and `P_i` commute.
     - How do we prove `P_j` (deferred because it conflicted with `P_0`) cannot reach `T(P_i)`?
       If $P_0$ and $P_j$ are **non-crossing** (`RecoverEdge`), `RecoverEdge` is strictly confined to $C_{\text{walk}}(P_j)$. Wait: $P_j$'s walk on $K \oplus P_0$ is confined to the **convex hull of $C_{\text{walk}}(P_0) \cup C_{\text{walk}}(P_j)$** (actually the union of triangles intersected by segment $P_j$, which can only change inside $C_{\text{walk}}(P_0)$!).
       Specifically, if segment $P_j$ does not cross $P_0$ (or we check the line segment $P_j$ against $T(P_i)$: **a `RecoverEdge` walk for $(u_j, w_j)$ can ONLY ever visit triangles whose closed triangle intersects the line segment $\overline{u_j w_j}$!**).
       **Key Geometric Fact:** Any triangle $t$ visited by `InsertPiece(u_j, w_j)` (without `Cross`) MUST intersect the segment $\overline{u_j w_j}$! Therefore, if we reserve a **bounding-box / segment-strip** (or every triangle intersecting $\overline{u_j w_j}$ + 1-ring), **that set of triangles is invariant under any flips inside $C_{\text{walk}}(P_0)$ outside $T(P_i)$**? Wait: flips inside $C_{\text{walk}}(P_0)$ *create* new triangles intersecting $\overline{u_j w_j}$, all of which are **inside $C_{\text{walk}}(P_0)$**, which is already disjoint from $T(P_i)$!
       **Therefore:** For non-crossing `RecoverEdge` pieces, $P_j$'s post-$P_0$ walk can **ONLY** visit triangles in $T(P_0) \cup T(P_j)$! It can **NEVER** escape into $T(P_i)$ if $T(P_i)$ is disjoint from $T(P_0) \cup T(P_j)$!

2. **Prefix-sum ID assignment + Deterministic Apply:**
   - For the committed set $I = \{P_{i_1}, P_{i_2}, \dots, P_{i_k}\}$ (sorted by serial index $i_1 < i_2 < \dots < i_k$):
   - Prefix-sum $\Delta s_i$ (`Sources` IDs), $\Delta v_i$ (`VertexCount`), $\Delta \text{slots}_i$ (`NewSlots`) in serial order of $I$.
   - Each worker $P_{i_r} \in I$ applies its flips/splits/constraints into `V, H, Seg, Tag` using its pre-assigned `(sourceIdBase, vertexIdBase, slotBase)`.
   - `leaving[v]` updates at shared boundary vertices (if any) are resolved by taking the highest index $i_r$ in $I$.
   - **Result:** 100% bit-identical to serial execution of $I$, with zero locks during Phase 2!

3. **`ResolveCrossings` (`Cross`) and `Split` Handling:**
   - When `P_i` hits `Cross` or `Split`, it pushes child pieces onto `pending`.
   - Because `Cross` runs unbounded Lawson flips (`RestoreDelaunayEdge` + `InsertPointLocated`) and spawns 4 child pieces that must drain before subsequent pieces in serial order, **any `Cross` piece acts as a serial barrier** for pieces after it in the batch (i.e., if $P_j$ is `Cross`, no $P_i$ with $i > j$ is committed in that round; $P_j$ drains its crossing subtree, and the next parallel round resumes immediately after).
   - On `coastline-400k`, `parcels-400k`, and `terrain-400k`, crossings are rare (< 1% of segments), so parallel rounds run at full concurrency between rare `Cross` barriers while remaining **100% bit-identical** even when `ResolveCrossings == true`.

---

## 6. Summary & Next Steps (For Opus Cross-Check)

- **Conflict footprint $F(\text{op})$:** Cavity triangles $C_{\text{walk}}$ (plus Lawson flip triangles for `Cross`) **plus** the 1-ring of triangles sharing a boundary edge with $\partial C_{\text{walk}}$, plus `C(op)` constraint IDs.
- **Commutativity:** Two non-`Cross` operations with disjoint $F(\text{op})$ commute topologically, and with deterministic prefix-sum ID assignment + `max(i)` for `leaving[v]`, produce **bit-identical** `V, H, Seg, Pts, Sources`.
- **Deferred-dependency bound:** A non-`Cross` piece $P_j$ deferred due to $P_0$ can never enter $T(P_i)$ ($i > j$) if $T(P_i) \cap (T(P_0) \cup T(P_j)) = \emptyset$, because `InsertPiece(u_j, w_j)` only ever visits triangles intersecting segment $\overline{u_j w_j}$, and any new triangles created by $P_0$ lie strictly inside $T(P_0)$.
- **`Cross` barrier:** `Cross` (and `Split` if its children may `Cross`) acts as a deterministic barrier for $i > j$ in the round, preserving exact LIFO `Drain` semantics with `ResolveCrossings`.
- **Implementation stays paused** until this design note is cross-checked by Opus.
