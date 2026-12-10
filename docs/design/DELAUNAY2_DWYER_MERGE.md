# `DelaunayMesh2` Option C — Dwyer Seam Merge Proof Note

**Scope:** `#2220` Option C (Phase 2 of 3), implemented in `comp_geom/DelaunayMesh2.DivideAndConquer.cs` and `comp_geom/DelaunayKernel2.cs`.
**Sources (clean-room, papers only):**
- R. A. Dwyer, *A faster divide-and-conquer algorithm for constructing Delaunay triangulations*, Algorithmica 2 (1987), 137–151.
- L. J. Guibas & J. Stolfi, *Primitives for the manipulation of general subdivisions and the computation of Voronoi diagrams*, ACM Trans. Graph. 4(2) (1985), 74–123 (§9.1–§9.2).
- P. Su & R. L. S. Drysdale, *A comparison of sequential Delaunay triangulation algorithms*, Comput. Geom. 7(5–6) (1997), 361–385.

---

## 1. Partition & Disjoint-Hull Invariant

Given $N$ finite validated input points $P = \{p_0, \dots, p_{N-1}\}$ and a fixed power-of-two leaf count $K(N) \in \{1, 4, 8, 16\}$ (determined solely by $N$, never by thread count), `PartitionAlternatingCuts` recursively splits `[lo, hi)` at `mid = lo + ((hi - lo) >> 1)` using `NthElement` under the strict total order `LessCut(axisX)`:

- **Vertical cut (`axisX == true`, even depth):** lexicographic $(x, y, \text{inputIndex})$.
- **Horizontal cut (`axisX == false`, odd depth):** lexicographic $(y, x, \text{inputIndex})$.

**Lemma 1 (Disjoint Convex-Hull Interiors & Exact Cross-Cut Duplicate Detection).**
Let $A = \{p_{\text{perm}[i]} : i \in [\text{lo}, \text{mid})\}$ and $B = \{p_{\text{perm}[i]} : i \in [\text{mid}, \text{hi})\}$.
1. Under `LessCut`, $A$ and $B$ share a coordinate $(x, y)$ if and only if there exists $i \in [\text{lo}, \text{mid})$ with $p_{\text{perm}[i]} = p_{\text{perm}[\text{mid}]}$.
   *Proof:* Since every $a \in A$ satisfies $a \le_{\text{lex}} p_{\text{perm}[\text{mid}]} \le_{\text{lex}} b$ for every $b \in B$, equality $(x_a, y_a) = (x_b, y_b)$ forces $(x_a, y_a) = (x_{\text{mid}}, y_{\text{mid}})$. $\square$
2. When no cross-cut duplicate exists (`HasCrossCutDuplicate == false`), $A$ and $B$ are strictly separated by an infinitesimal tilt of the cut line (`x = x_mid` for `axisX`, `y = y_mid` for `!axisX`). Consequently, $\operatorname{conv}(A)$ and $\operatorname{conv}(B)$ are **completely disjoint** (no shared vertices, no overlapping hull segments, no overlapping interiors).
3. **Orientation unification:** For `axisX == false`, rotating the plane by $-90^\circ$ ($(x', y') = (y, -x)$, determinant $+1$) preserves both `ExactPredicates.Orient2d` and `ExactPredicates.InCircle` while placing $A$ strictly to the left of $B$. Thus a single tangent-and-zipper routine handles both vertical and horizontal cuts identically.

---

## 2. Half-Edge & Slot-Capacity Invariants

Each leaf `b` covering `[lo, hi)` ($m = \text{hi} - \text{lo}$ points) is built independently into a `DelaunayKernel2` and copied into the disjoint slot slice `[2 * lo, 2 * hi)` of one shared flat `V`/`H` array (`Infinite = N`, unused slots marked `V[3 * s] = -1`).

- Every real triangle `(u, v, w)` is CCW: `Orient2d(u, v, w) > 0`.
- Every ghost triangle `g` has cyclic vertices `(Infinite, a, b)` where hull edge `a -> b` has the triangulation interior to its **right**. `NextGhost(g)` (across `b -> Infinite`) walks **CW** around the hull; `PrevGhost(g)` (across `Infinite -> a`) walks **CCW**.
- **Euler slot budget (Lemma 2):** A closed ghost-augmented triangulation of $n \ge 3$ distinct non-collinear points has exactly $2n - 2$ slots (real + ghost). Hence every `HasArea == true` leaf `[lo, hi)` uses at most $2m - 2$ slots and retains at least **2** untouched spare slots `[SpareCursor, SpareEnd)` inside `[2 * lo, 2 * hi)`.
- When merging two disjoint triangulations of $F_A = 2 n_A - 2$ and $F_B = 2 n_B - 2$ slots, the merged triangulation has $F = 2(n_A + n_B) - 2 = F_A + F_B + 2$ slots. Taking 2 spare slots from `left` and pushing all $k_L + k_R$ deleted inner ghosts onto `freeSlots` before the zipper starts gives the exact algebraic invariant at every step of the zipper:
  $$|\text{freeSlots}| = |\text{leftChain}| + |\text{rightChain}| + 1$$
  - Before `gLow`: $|\text{freeSlots}| = 2 + k_L + k_R$; allocating `gLow` establishes the invariant.
  - Pruning a regular real triangle pops 1 chain edge, pushes 2 chain edges, and pushes 1 freed slot (`+1` on both sides).
  - Pruning a degree-2 ear triangle (which owns two consecutive edges on the active chain) pops 2 chain edges, pushes 3 entries (`spurTop`, `spurBot`, and the surviving neighbor edge), and pushes 1 freed slot (`+1` on both sides); `spurBot` and `spurTop` stitch directly to each other when popped by their two seam triangles.
  - Emitting a seam triangle pops 1 chain edge and pops 1 slot (`-1` on both sides).
  - When both chains empty, $|\text{freeSlots}| = 1$, which allocates `gHigh` and leaves $|\text{freeSlots}| = 0$.
  - The merged node inherits `right`'s untouched spare range `[right.SpareCursor, right.SpareEnd)` ($\ge 2$ spare slots) for the next tree level.

---

## 3. Why the Seam Merge Yields a Valid Delaunay Triangulation

Every geometric decision in `MergePair` uses **only** `ExactPredicates.Orient2d`, `ExactPredicates.InCircle`, and exact IEEE-754 coordinate comparisons (`LessCut`, `IsBetweenExact`); zero floating-point shortcuts or tolerances are used.

1. **Extreme mutually visible seeds (`FindExtremeGhost`):**
   Because `LessCut` is a strict linear functional on a convex polygon, any local extremum on a convex hull is the unique global extremum. Hill-climbing from `AnyGhost` reaches `gLStart = maxCut(A)` and `gRStart = minCut(B)`, which are mutually visible across the separating line.
2. **Lower and upper common tangents:**
   - Starting from `(gLStart, gRStart)` in `(Area, Area)`, the lower-tangent walk advances `gLBot` CW (`NextGhost`) whenever `Orient2d(L, R, L_cw) < 0`, and advances `gRBot` CCW (`PrevGhost`) whenever `Orient2d(L, R, R_ccw) < 0` (positive-area convex hulls separated by `LessCut` cannot expose a CW/CCW edge collinear with and strictly between `L` and `R`). When one or both sides are sorted chains (`FindChainChainTangents`, `(Chain, Area)`, `(Area, Chain)`), `Orient2d == 0 && IsBetweenExact` skips collinear chain interior endpoints.
   - Because `L -> R` lies outside the interior wedges of $A$ and $B$, the walk is strictly monotone and terminates at the unique lower supporting segment `L_bot -> R_bot` with `Orient2d(L_bot, R_bot, p) >= 0` for all $p \in A \cup B$ and no hull vertex of $A$ or $B$ strictly between `L_bot` and `R_bot`.
   - Symmetrically, the upper-tangent walk (CCW on $A$, CW on $B$) finds `R_top -> L_top` with `Orient2d(R_top, L_top, p) >= 0` for all $p \in A \cup B$ and no hull vertex strictly between `L_top` and `R_top`.
3. **Rising seam zipper (Guibas & Stolfi 1985, Theorem 9.1):**
   - Deleting the inner ghosts between `L_bot..L_top` on $A$ and `R_bot..R_top` on $B$ initializes `leftChain` (directed path from `L_bot` to `L_top` in $A$) and `rightChain` (directed path from `R_top` down to `R_bot` in $B$), plus lower ghost `gLow = (Infinite, R_bot, L_bot)`.
   - At each step with base edge `(L, R)`:
     - On `rightChain`, while the top edge `R_1 -> R` has `Orient2d(L, R, R_1) > 0`, belongs to a real triangle `tR = (R_1, R, R_2)` (not a surviving outer ghost), and `InCircle(L, R, R_1, R_2) > 0` (strictly inside), edge `R_1 -> R` cannot belong to any Delaunay triangulation of $A \cup B$: any circle through `R` and `R_1` enclosing neither `L` nor `R_2` would have to separate `{L, R_2}` on opposite sides of `R_1 -> R`, impossible since `R_2` lies inside `(L, R, R_1)` while `L` lies on it. Thus `tR` is deleted and replaced on `rightChain` by its two remaining edges `R_1 -> R_2` and `R_2 -> R`.
     - Symmetrically on `leftChain`, any real triangle `tL = (L, L_1, L_2)` with `Orient2d(L, R, L_1) > 0` and `InCircle(L, R, L_1, L_2) > 0` is deleted.
     - After pruning, the surviving candidate `R_1` (if valid) has empty circumcircle `(L, R, R_1)` with respect to all of $B$ (by the local Delaunay property of $B$), and `L_1` (if valid) has empty circumcircle `(L, R, L_1)` with respect to all of $A$.
     - Comparing `s = InCircle(L, R, L_1, R_1)` selects the candidate whose circumcircle contains neither the other candidate nor any point of $A \cup B$: `L_1` if `s < 0`, `R_1` if `s > 0`, and deterministically `L_1 < R_1` if `s == 0`.
     - Every emitted seam triangle `(L, R, X)` has `Orient2d(L, R, X) > 0` and an empty circumcircle over $A \cup B$.
   - When both chains empty (`curL == lTop`, `curR == rTop`), `gHigh = (Infinite, L_top, R_top)` closes the outer convex hull.
   - Finally, `DelaunayKernel2.CanonicalizeTies` independently verifies every real triangle's CCW orientation, every half-edge twin symmetry, every interior edge's `InCircle <= 0` condition, and `HullIsConvex` before publishing.

---

## 4. Degeneracy & Tie Resolution

1. **Cocircular steps (`InCircle == 0`, e.g. grids):**
   - Pruning uses **strict** `InCircle > 0`, so valid cocircular edges in $A$ or $B$ are preserved rather than oscillating.
   - When both `L_1` and `R_1` are valid and `InCircle(L, R, L_1, R_1) == 0`, the zipper breaks the tie deterministically by global input vertex index (`lCand < rCand`), producing a valid Delaunay triangulation of the cocircular polygon.
   - `Publish` then runs `DelaunayKernel2.CanonicalizeTies` (decision D18), which fans every maximal cocircular polygon from its smallest global representative index — guaranteeing the canonical triangle set is **identical** to the serial `DelaunayMesh2` build.
2. **Collinear points on or along the cut:**
   - Lexicographic `LessCut` ensures points on `x = x_mid` are split cleanly in `y` (or in `x` for `y = y_mid`) with zero overlapping hull edges.
   - `IsBetweenExact` in the chain-tangent walks (`FindChainChainTangents`, `(Chain, Area)`, `(Area, Chain)`) skips any collinear interior endpoint strictly between `a` and `b`, preserving `HullIsConvex` (`Orient(a, b, c) <= 0`).
3. **Leaves with `< 3` points or only collinear points (`HasArea == false`):**
   Zero-area leaves are stored as `(x, y)`-sorted distinct representative vertex chains (`Chain`) and merged directly in `MergePair` without falling back to `BuildSubtreeSerial`: `(Chain, Chain)` collinear unions concatenate via `MergeSortedChains`, while non-collinear `(Chain, Chain)`, `(Chain, Area)`, and `(Area, Chain)` merges initialize temporary hull ghosts/spurs in the unified boundary-node zipper. If the root still has `HasArea == false`, `Publish` returns `Triangulation2Status.Empty` with exact first-index `InputToVertex`.
   - Full-hull envelopment (`gLBot == gLTop` or `gRBot == gRTop`) wraps the entire boundary loop (`allLeftDeleted` / `allRightDeleted`) into the active seam chain and closes `gHigh` directly to `gLow` across the enveloped side; multi-depth spur cancellation updates symmetric negative `bTwin` indices with `bSpur = 1`.
4. **Duplicates across the cut:**
   - Within a single leaf, `DelaunayKernel2` already maps every duplicate to its minimum global input index (`lk.Representative`).
   - Across a cut, when `perm[mid]` has duplicates in `[lo, mid)`, `PartitionAlternatingCuts` shifts `mid` deterministically past the duplicate class `(px, py)` so all copies stay on one side of the cut (`HasCrossCutDuplicate == false`). When every point in `[lo, hi)` is identical (`HasCrossCutDuplicate == true`), both subtrees are chains and collapse directly to the minimum-index single-point chain `[rep]` (`DegenerateFallbackCount == 0`).

---

## 5. Worst-Case Seam Guard

On an adversarial strip aligned with a cut line (e.g., two parallel columns separated by a vertical cut), a single seam can have $\Theta(m)$ triangles, which the Dwyer zipper still merges in $O(m)$ time (faster than an $O(m \log m)$ serial rebuild). `SeamWorkLimit(m)` is therefore sized at $O(m)$ in 64-bit `long` arithmetic (no `int` overflow above $268\text{M}$ points):

$$\text{SeamWorkLimit}(m) = \max(256,\; 8 m)$$

- Any valid seam of up to $2m$ triangles completes directly through the zipper (`SeamFallbackCount == 0`), while `SeamWorkLimitOverrideForTests` lets tests exercise the deterministic `BuildSubtreeSerial` fallback path.
- If `work > SeamWorkLimit(m)` (or if the end-of-zipper endpoint/slot-count invariants fail), `MergePair` aborts the zipper and rebuilds `[cut.Lo, cut.Hi)` via `BuildSubtreeSerial` into `[2 * cut.Lo, 2 * cut.Hi)`, overwriting any partial edits in that disjoint slice. Because `work` depends only on the deterministic inputs of that merge node, the fallback decision is 100% deterministic.

---

## 6. Determinism Proof (`serial == parallel`)

1. `LeafCountFor(N)` depends only on `N` (never on `MaxThreads` or `ProcessorCount`).
2. `PartitionAlternatingCuts` runs `NthElement` independently per node at each level on disjoint slices `[lo, hi)` of `perm` with strict total order `LessCut`, producing bit-identical `perm` and `cuts` regardless of schedule.
3. `BuildLeaves` and `AssembleFlatLeaves` operate on disjoint leaf slices `[lo, hi)` and disjoint slot ranges `[2 * lo, 2 * hi)`.
4. At each merge level (`8 -> 4 -> 2 -> 1` for $K = 16$), all `pairCount` calls to `MergePair` read and write strictly disjoint slot ranges `[2 * cut.Lo, 2 * cut.Hi)` and disjoint `GlobalVertex` entries (`perm[cut.Lo..cut.Hi)`). There are zero shared mutable states, zero atomics, and zero reductions in non-deterministic order.
5. `CompactDeadSlots` runs a single deterministic two-pointer pass at the root, followed by `Publish` (`CanonicalizeTies` + `Extract` / `ExtractParallel`, which is already proven bit-identical between serial and parallel).

Therefore, for any `MaxThreads` (`0, 1, 2, 4, 8, ...`) and any `gParallel.SerialOrderOnThisThread` schedule, every run from `16,384` points up executes the same `K(N)` partition and Dwyer merge tree (Option (a) runs the same divide-and-conquer pipeline at `MaxThreads == 1` as in parallel, rather than canonicalizing triangle order afterwards because cache-blocked reordering added 9.5–21.5 % overhead at 1M points). The output `Triangles`, `Neighbours`, `Vertices`, `InputToVertex`, and `Status` are **bit-identical** across all thread counts (`N < 16,384` uses the serial/single-tree kernel unchanged), and the canonical triangle set is **identical** to the single-tree `DelaunayMesh2` oracle.
