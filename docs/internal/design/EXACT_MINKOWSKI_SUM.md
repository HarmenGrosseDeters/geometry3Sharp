# Exact 3D Minkowski Sum (`ExactMeshMinkowskiSum`)

Status: **design & pre-registration (Tier L, additive API, Path 1 + Path 2b only)** — branch `g3/exact-minkowski-sum` from `50ef1a6b9b03cb66788e2fc9c14cd94b350f3ab0`, pre-registered on [issue #3077](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/3077).  
No changes to existing defaults, owned exact-boolean files, `MeshOffset`, `MeshRobustRepair`, or `demos/LigniteDesktop/ExcavatorWheelKinematics.cs`.  
No GPL/LGPL code (CGAL, TetGen, Triangle, GEOS) was opened or read; prior art is from published papers only.

---

## 1. Repository Search Summary

Before designing the module, the repository was searched for existing Minkowski sum, convex hull, and convex decomposition code:

| Area | Existing code | Reusable? |
|---|---|---|
| 3D Minkowski sum API | None in library, CLI, or tests. | New additive module required (`mesh_ops/ExactMeshMinkowskiSum*.cs`). |
| 2D Minkowski sum | `addons/geometry3Sharp.Clipper2/Clipper2Polygons.cs` (`MinkowskiSum`, `MinkowskiDifference`) + `g3cli polygon2d` (PR #702). | 2D integer polygons only; not reusable in 3D. |
| 3D Minkowski probe | [MESH_OFFSET.md](https://github.com/HarmenGrosseDeters/geometry3Sharp/blob/f30fc4b172493fbbe0a9ee4e6cbbd556a96aa0eb/docs/design/MESH_OFFSET.md) §4 Option C & §5.1 (throwaway probe, uncommitted): per-triangle hulls `t ⊕ P` united via one N-ary `ExactMeshBoolean`. Measured `sphere` (300 tris): `4.5 s`, `lshape` (620 tris): `11.5 s`, `sphere` (1,200 tris): `64.7 s` (`~50 ms/tri` at `d ≈ h`). | Confirms `ExactMeshBoolean` handles overlapping closed hulls cleanly; motivates coplanar patch grouping and hierarchical union testing. |
| 3D convex hull in demo | `demos/LigniteDesktop/ExcavatorWheelKinematics.cs` had its own beneath-beyond hull (`BuildExactConvexHull3D`) at the time of this design. | Left untouched (per scope decision) and not reusable: it lived in a demo. It has since been replaced there by `ConvexHull3`. |
| 3D convex decomposition | None (`MeshTetrahedralization` wraps via `MeshAlphaWrap`, an approximate outer surface). | Out of scope in this PR (no BSP decomposition; Path 1 + Path 2b only). |
| Audited exact building blocks | `ConvexHull3` (`ComputeExactGrid`, `ExactInt3` in `comp_geom/ConvexHull3.ExactGrid.cs`), `ExactPoint3` (`Decompose`, `BitLength`, `ScaleB`, `ToDouble`, `Det3`), `ExactPredicates.Orient3d`, `ExactRational` (`internal` in `mesh_ops/PolyhedralMesh3.cs`), `ExactPlaneKey` (`internal`), `ExactMeshBoolean` (union + `ComputeExactVertices` + `RecordCertificate` + `SafeRounding`/`StrictRounding`). | Yes — reused directly without modifying any existing file. `.editorconfig` automatically enforces `RS0030` and `G3E0001`–`G3E0003` on `mesh_ops/ExactMesh*.cs` and `comp_geom/ConvexHull3*.cs`, and `G3E0005` on `mesh_ops/`. |

---

## 2. Prior Art & Architectural Comparison (Papers Only)

- **Matheron (1975)** (*Random Sets and Integral Geometry*, Wiley) and **Rossignac & Requicha (1986)** (*Offsetting operations in solid modelling*, CAGD 3(2)): boundary-inclusion identity for closed solids.
- **Guibas & Seidel (1987)** (*Computing convolutions by reciprocal search*, DCG 2(1)): convolution characterization of Minkowski sums.
- **Barber, Dobkin & Huhdanpaa (1996)** (*The Quickhull Algorithm for Convex Hulls*, ACM TOMS 22(4)): conflict-list Quickhull used with exact predicates for Path 1 and patch hulls (via `ConvexHull3.ComputeExactGrid`).
- **Fogel & Halperin (2007)** (*Exact and efficient construction of Minkowski sums of convex polyhedra with applications*, CAD 39(11), approach only; CGAL not read): exact dual/spherical-arrangement convex sums — faster asymptotically than `|V_A|·|V_B|` hull input, deferred until large convex-pair profiling warrants it.
- **Hachenberger (2009)** (*Exact Minkowski sums of polyhedra and exact and efficient decomposition of polyhedra into convex pieces*, Algorithmica 55, approach only; CGAL not read): exact convex decomposition + pairwise convex sums + exact union (deferred: BSP decomposition is intentionally excluded from this PR).
- **Barki, Denis & Dupont (2009, 2011)** (*Contributing vertices-based Minkowski sum computation of convex polyhedra*, CAD 41(7); *Contributing Vertices-Based Minkowski Sum of a Non-Convex–Convex Pair of Polyhedra*, ACM TOG 30(1)): generates a facet superset via contributing vertices and trims via 2D arrangements.
- **Campen & Kobbelt (2010)** (*Polygonal Boundary Evaluation of Minkowski Sums and Swept Volumes*, CGF 29(5), SGP 2010): local-coveredness culling of `VF`/`FV`/`EE` facets followed by outer-boundary extraction; avoids unioning solid hulls (note: cites only 288 of 12,264 facets surviving on one example).
- **Lien (2008)** (*A Simple Method for Computing Minkowski Sum Boundary in 3D Using Collision Detection*, WAFR 2008, STAR 57) and **Behar & Lien (2011)** (*Fast and robust 2D Minkowski sum using reduced convolution*, IEEE/RSJ IROS 2011): **reduced convolution** filters convolution primitives using local reflex/compatibility rules to avoid decomposing solids or unioning thousands of overlapping hulls entirely. (Lien 2008 trims 3D convolution facets via 2D arrangements + collision detection, intentionally trading exactness on low-dimensional features for simplicity.)

### Why Path 2b First (and Its Known Limit)

**Path 2b** uses the exact Rossignac–Requicha boundary-sweep identity for any closed solid $G$ and closed convex solid $C$ with anchor point $b_0 \in C$:

$$G \oplus C = (G + b_0) \cup \bigcup_{p \in \mathcal{P}(\partial G)} (p \oplus C)$$

*Proof (3 lines):* Every $x \in G \oplus C$ has the form $g_0 + c$ with $g_0 \in G$, $c \in C$. Consider the segment $[g_0, x - b_0]$ from $g_0 \in G$ to $x - b_0$. If $x - b_0 \in G$, then $x \in G + b_0$. Otherwise, the segment crosses $\partial G$ at some point $p^* \in p \subset \partial G$, so $p^* = (1 - \lambda) g_0 + \lambda (x - b_0) = x - ((1 - \lambda) c + \lambda b_0)$ for $\lambda \in [0, 1]$. By convexity of $C$, $c^* = (1 - \lambda) c + \lambda b_0 \in C$, so $x = p^* + c^* \in p \oplus C$. Conversely, $G + b_0 \subseteq G \oplus C$ and $p \oplus C \subseteq G \oplus C$ since $b_0 \in C$ and $p \subseteq G$. This holds for **arbitrary genus, non-manifold pinch-free solids, and enclosed cavities** (including hollow shells). $\square$

**Comparison with Behar & Lien (2011) / Lien (2008) / Campen & Kobbelt (2010):**
- On **CAD solids with large flat faces** (swept toolboxes, excavation chunks, L-shapes, housings), exact coplanar convex patch merging reduces thousands of triangles to tens of patches, so Path 2b runs fast and directly reuses the library's audited `ExactMeshBoolean` without adding a new 3D boundary-trimming kernel.
- On **curved Thingi10K meshes**, coplanar patches approach `|T(G)|` (one patch per triangle), returning to the regime measured in [MESH_OFFSET.md](https://github.com/HarmenGrosseDeters/geometry3Sharp/blob/f30fc4b172493fbbe0a9ee4e6cbbd556a96aa0eb/docs/design/MESH_OFFSET.md) §5.1 (`64.7 s` at 1,200 triangles). Reduced convolution avoids unioning thousands of hulls entirely and is therefore the **primary follow-up** if the real-data benchmark shows Path 2b misses its runtime bar on curved inputs.
- **No BSP decomposition (Path 2a) and no general ⊕ general (Path 3)** are included in this PR: keeping the exact core minimal (Path 1 + Path 2b) makes it small enough for an exact review and provides the foundation for swept volumes.

---

## 3. Exact Algorithm Specification (Path 1 + Path 2b)

### 3.1 Exact Common Power-of-Two Integer Grid
- Validate finiteness on **all** vertices of `MeshA` and `MeshB` (`!double.IsNaN && !double.IsInfinity`; reject `InvalidInput` otherwise). Reject null or zero-triangle meshes (`InvalidInput`).
- Compute bounding boxes and minimum binary exponent `eMin` **only from vertices referenced by triangles** (unused far finite vertices never distort bounds or grid exponent).
- Decompose every referenced coordinate via `ExactPoint3.Decompose(v, out m, out e)` onto the shared integer grid $2^{e_{\min}}$, storing exact `BigInteger` coordinates using `ConvexHull3.ExactInt3`.
- Center each mesh separately by integer shift `cA = (minA + maxA) >> 1`, `cB = (minB + maxB) >> 1`, so local coordinates stay small even at UTM offsets (`632117.25, 5712043.5, 113.75`). World coordinates of `a_local + b_local` equal `(a_local + b_local + cA + cB) * 2^eMin` **exactly**.
- **Scale bit-identity under `(A, B) -> (2^k A, 2^k B)`:** `eMin` shifts by `+k`; all integer coordinates, centers, `Orient3d` decisions, patch partitions, Morton keys, and exact rational volume numerators/denominators are **identical** (`V` scales by `2^(3k)`), and every rounded output coordinate scales bit-for-bit by `2^k`.
- **Bounded operand bit length:** every finite IEEE-754 `double` decomposes into `m * 2^e` with `|m| < 2^53` and `e` in `[-1074, 971]`, so any non-overflowing input grid integer is bounded to `<= 2098` bits (`<= 2099` local, `<= 2100` summed, `<= ~6305` bits in `Det3` intermediates; Class 14 `O(1)` operand-size bound). Sums whose rounded `double` coordinate overflows finite range fail cleanly with `InvalidInput`.

### 3.2 Input Topology & Exact Convexity Check
- Require each operand to be closed (even undirected edge valence) and consistently outward oriented via a welded half-edge balance check on `GridMesh` in `PrepareOperand` (inconsistently oriented meshes return `InconsistentOrientation`).
- Note: a consistently inverted closed mesh (`vol6 < 0`) is rejected as `InconsistentOrientation` rather than silently producing an empty sum.
- **Exact convexity test (`IsExactlyConvex`)** on a closed, positively oriented mesh `M`:
  1. Fast exact reject: build welded undirected edge table (using `EdgeKeyComparer.Instance`). Reject if any edge does not have valence 2 (counting opposite directed half-edges) or if any adjacent pair `(a, b, c)`, `(b, a, d)` is strictly reflex (`Orient3d(a, b, c, d) > 0`).
  2. Build exact hull `H = ComputeGridHull(usedLocalVerts)` via `ConvexHull3.ComputeExactGrid`.
  3. Confirm `vol6(M) == vol6(H) > 0` **and** every non-degenerate triangle of `M` has an outward `ExactPlaneKey` present in `H.PlaneKeys`. (Prevents double-wrapped shells, star polyhedra, cavities, and disconnected components from passing as convex.)
- **Zero-tolerance convexity:** no epsilon is used. Triangulated quad faces bent by ~1 ulp (such as `Sphere3Generator_NormalizedCube` via `CubeMapping` or irrationally rotated quad-faced boxes) are honestly classified non-convex; Path 2b still handles them when paired with a strictly convex tool (such as a simplicial octahedron or tetrahedron).

### 3.3 Exact 3D Quickhull (Reused: `ConvexHull3.ComputeExactGrid`)
- Delegates all exact 3D convex hull construction to the shared library type `g3.ConvexHull3.ComputeExactGrid` (`comp_geom/ConvexHull3.ExactGrid.cs`, see [CONVEX_HULL_3D.md](CONVEX_HULL_3D.md)) using `ConvexHull3.ExactInt3`, keeping one audited Quickhull implementation across `ExactMeshMinkowskiSum` and future convex decomposition.
- `ComputeGridHull` forwards `Cancellation`, accumulates `Orient3dCalls` / `BigIntCalls`, propagates `HullStatus.Cancelled` as `OperationCanceledException`, and returns `null` for non-`Success` or non-positive-volume hulls.
- The `ExactOrient3d` helper retained in `ExactMeshMinkowskiSum.cs` serves only the `O(E)` reflex-dihedral pre-check in `IsExactlyConvex` (exact 53-bit `ExactPredicates.Orient3d` fast path with `BigInteger` `ExactPoint3.Det3` fallback).

### 3.4 Path 1 — `ConvexConvex`
- Extract the extreme/hull vertices of `A` and `B` (`|V_A|`, `|V_B|`). Check `|V_A| * |V_B| <= MaxConvexPointPairs` (else `BudgetExceeded`).
- Form all exact integer sums `a_local + b_local` (with exact shift `cA + cB`).
- Run `ComputeGridHull` (`ConvexHull3.ComputeExactGrid`) to get canonical merged exact vertices, triangles, and `vol6`.
- **Pre-rounding exact volume:** `ExactVolumeRational = ScaleRationalByPow2(vol6 / 6, 3 * eMin)`.
- Round vertices to `double` via `ExactPoint3.ToDouble(v + totalShift, 1, eMin)` and record `ResultExactVertices` in world coordinates (exact `ExactPoint3` on grid `2^eMin`). Check whether every rounded `double` equals its exact integer coordinate (`ExactInputsToUnion` / `MaxInputSumRoundingError`).
- Compute `RoundedVolumeRational` from the rounded `Result` mesh's triangles. If rounding introduced any degenerate or self-intersecting triangle and `SafeRounding` is enabled, run `MeshRoundingRepair` (reporting `MaxRoundingDrift` and `RoundingClean`; failing with `RoundingNotClean` if `StrictRounding && !RoundingClean`).

### 3.5 Path 2b — `BoundaryPatchSweep`
- If neither operand is convex, return `MinkowskiStatus.NonConvexOperands`.
- If `A` is convex and `B` is not, swap roles internally (`G = B`, `C = A`, commutativity $A \oplus B = B \oplus A$).
- **Coplanar convex patch partition (`PartitionCoplanarConvexPatches`):**
  - Group non-degenerate triangles of `G` by exact outward `ExactPlaneKey`.
  - Sort triangles within each plane group canonically by welded vertex `ExactInt3` coordinates.
  - Greedily grow convex polygon patches: merge an adjacent unvisited coplanar triangle sharing strictly one contiguous directed edge `(u, v)` with the patch boundary when both newly formed splice corners remain convex (`ExactOrient2d >= 0` using `BigInteger` 2D cross product oriented by `DomSign`). Remove exact collinear loop vertices after each patch finishes.
- **Joined convex patches (`ConvexPatchJoiner`, `mesh_ops/ExactMeshMinkowskiSum.ConvexPatches.cs`):** neighbouring coplanar patches are joined to clusters `P` whose convex hull lies in the solid `G`; section 3.6. One hull `conv(P) + V_C` replaces the hulls of all patches of `P`.
  - Enforce `clusters <= MaxPatchHulls` (else `BudgetExceeded`). `Counts["coplanar_patch_count"]` is the number before the joining, `Counts["patch_count"]` the number of hulls.
- **Anchor & patch hulls:**
  - Select canonical anchor $b_0 \in V_C$ minimizing exact squared distance to `(minC + maxC) >> 1` (lexicographic `ExactInt3` tie-break).
  - Check `sum(|patch_k| * |V_C|) <= MaxConvexPointPairs` (else `BudgetExceeded`).
  - Build base solid `G0 = G + b_0` and each closed convex patch hull `H_k = ExactConvexHull(patch_k + V_C)`. Convert to `double`s via `ExactPoint3.ToDouble`, tracking `ExactInputsToUnion` and `MaxInputSumRoundingError`.
- **Exact union (`UnionModes`):**
  - `SingleArrangement`: concatenate all `H_k` into one mesh (distinct vertex IDs per hull so no non-manifold edges) and run one `ExactMeshBoolean(G0, hullsMesh, Union)` with `ComputeExactVertices = true` and `RecordCertificate = true`. Compute pre-rounding `ExactVolume` from `(CertificateAssembled, ResultExactVertices)` **before** `SafeRounding`, and `RoundedVolume` from `Result` **after** `SafeRounding`.
  - `HierarchicalTree`: compute exact 30-bit 3D Morton code (10 bits per axis) for each hull center relative to the exact integer bounding box of all hull centers (100% `2^k`-scale bit-identical; tie-break by canonical patch index). Sort hulls by Morton code and union in balanced batches of size `TreeGroupSize` (always `SafeRounding = true` on intermediate levels so every child input is clean and closed), then merge pairs level-by-level until one `H_union` remains, finishing with `ExactMeshBoolean(G0, H_union, Union)` capturing `(CertificateAssembled, ResultExactVertices)`.
  - `HasSingleExactVolume` is `true` on Path 1 (Quickhull runs in exact `BigInteger` before rounding), and on Path 2b only when `ExactInputsToUnion == true` and `union_calls == 1`.
  - Default `UnionModes.Auto`: calibrated by the local Thingi10K A/B benchmark in `benchmarks/MinkowskiSumBenchmark/README.md`.

### 3.6 Joined Convex Patches
For a set `P` of boundary triangles with `conv(P)` in the closed solid `G`: `P ⊕ C ⊂ conv(P) ⊕ C ⊂ G ⊕ C`. So the hull of `P + V_C` can stand for the hulls of all patches of `P`, and the union `(G + b_0) ∪ ⋃ (conv(P_i) ⊕ C)` is still `G ⊕ C`.

**Growth.** Seeds are taken by decreasing patch area (computed on the common grid, ties by canonical patch index). From a seed the cluster grows breadth-first over patches that share an edge. A patch is added if no vertex of the cluster lies above its plane and no vertex of it lies above the plane of a patch of the cluster. Then every triangle of the cluster lies on the boundary of `conv(P)`.

**Acceptance.** `conv(P)` lies in `G` if
1. no triangle of `G` outside the cluster meets the open hull, and
2. the winding number of `G` at one point of the open hull is positive.

With (1) no triangle of `G` meets the open hull at all, so the winding number is constant there and (2) decides for all of it. If (1) fails, the longest prefix of the growth order that fulfils it is found by bisection: the hulls of the prefixes are nested, so (1) is monotone. A cluster that ends with one patch or in one plane is left as its coplanar patches.

**Separation test for (1).** A triangle misses the open hull if a plane has the hull on one closed side and the triangle on the other, with at least one hull vertex off the plane. Three kinds are tried:
- a face of the hull,
- the plane of the triangle,
- a silhouette edge of the hull (seen from a triangle vertex) with that vertex.

Every plane is verified against all vertices with `ExactPredicates.Orient3d` on the input coordinates, so a plane that is missed makes a cluster smaller and never a result wrong. On irregular surfaces the third kind matters: on Thingi10K 1601406 (14,507 coplanar patches) it reduces the number of hulls from 10,223 to 5,472. A fourth kind, an edge of the triangle with a vertex of the hull, changed the number on none of three models and is left out.

**Winding number for (2).** The test point is the mean of the hull vertices, used only if it lies strictly inside the hull (exact signs). The signed crossings of a ray along x are counted with the perturbed rule of `ExactRayTriangle`. (2) matters for self-overlapping input: a small solid inside an inverted shell has winding number 0 and is not solid.

**Bounds.** A cluster has at most 512 patches, and its vertex count times that of the tool is limited to `2^16`: the growth compares each patch with all vertices of its cluster, and one hull is built from all vertex sums.

**Rounding.** The joined pieces give the same solid with other vertices and faces, so now and then its rounding leaves a defect where that of the single patches leaves none (8 of 1,091 random solids; the other way round 13). If the result is not `RoundingClean`, the sum is therefore computed once more with single patches and groups of 8, and that result is taken if it is clean. So no case that is clean with single patches is lost. `Counts["single_patch_retry"]` is 1 if the second result was taken and 0 if not; without a retry it is absent. Each try has the full `MaxArrangementPieces`. With `SafeRounding = false` nothing is retried.

**Contacts and leftovers.** The union accepts two corners at one position as a contact; the sum does not (`IsRoundedMeshClean`). If the last union leaves such corners, a second `MeshRoundingRepair` without `SharedPositionsTouch` moves them apart within what the first one left of the bound. If that fails, the last union runs once more with `RoundingLeftoverCure` (which needs the exact points and can take seconds), at most once per sum; the try with single patches comes last and does without it.

**Refusals.** The number of pieces only grows, so the joining ends as soon as it has more than `MaxPatchHulls`; `Counts["patch_count"]` is then the limit plus one.

**Dropping contained pieces gains nothing.** `conv(P) ⊕ C ⊂ conv(Q) ⊕ C` holds only if `conv(P) ⊂ conv(Q)` (cancellation law for convex bodies). By (1) the triangles of `P` do not enter the open hull of `Q`, so this happens only for coplanar leftovers.

---

## 4. Pre-Rounding vs Post-Rounding Volume Contract

`SafeRounding` edits `Result` after the exact computation, so testing "exact equality" on the rounded mesh mixes two different solids. `ExactMeshMinkowskiSum` therefore exposes both volumes separately:

| Quantity | Meaning |
|---|---|
| `ExactVolumeNumerator / ExactVolumeDenominator`, `ExactVolume` | Exact rational volume of the **pre-rounding** result (Path 1: exact integer hull; Path 2b: `CertificateAssembled` + `ResultExactVertices` before `SafeRounding`). |
| `RoundedVolumeNumerator / RoundedVolumeDenominator`, `RoundedVolume` | Exact rational volume of the **post-rounding** `DMesh3 Result`. |
| `HasSingleExactVolume` | `true` on Path 1 (exact integer hull before rounding), and on Path 2b iff `ExactInputsToUnion == true` and only one exact union call ran. |
| `RoundingVolumeDifference`, `RoundingVolumeRelativeDifference` | `|RoundedVolume - ExactVolume|` and `|RoundedVolume - ExactVolume| / ExactVolume`. |
| `MaxRoundingDrift` | Maximum vertex drift reported by `MeshRoundingRepair` (0 if no repair edits ran). |

**Pre-registered bound on `|V_rounded - V_exact|`:**
- Path 1 when every `a + b` is exact in IEEE-754 `double`: `|V_rounded - V_exact| == 0`.
- Path 1 with rounding to `double` (no repair edits): first-order estimate `~2 * Area(R) * ulp(max|v|)` (neglecting `O(ulp^2)` quadratic/cubic Steiner terms).
- Path 2b `SingleArrangement`: first-order bound `Area(R) * max(MaxRoundingDrift, 4 * ulp(max|v|))` plus any removed-component volume (`Counts["rounding_removed_components"]`); relative difference targets `<= 1e-3` on non-sliver outputs with `RoundingMaxDisplacement = 1e-5` (thin shells with high `Area * diag / V` can exceed `1e-3` because `MaxDisplacement` scales with `diag(R)`).
- Path 2b `HierarchicalTree` (depth `L`): `|V_tree - V_single| / V_single <= 1e-3` (cumulative per-level drift estimate `L * Area(R) * RoundingMaxDisplacement * diag(R) / V`).
- When `HasSingleExactVolume == false`, `ExactVolume` is the pre-rounding exact volume of the **root union step**, not the unrounded Minkowski sum of the original operands.
- On general real-world STLs whose coordinates span wide binary exponents, `a + b` commonly exceeds 53 significand bits, so `ExactInputsToUnion == false` is normal and expected.

---

## 5. Pre-Registered Oracles, Canaries, Runtime Bar & Kill Rule

### 5.1 Canaries (Known Exact Volumes)
1. **`cube ⊕ cube`:** `[0, 1]^3 ⊕ [0, 1]^3 = [0, 2]^3`, exact volume `8/1`, 8 vertices, 12 triangles, zero rounding difference; plus asymmetric axis-aligned boxes `(a+d)(b+e)(c+f)`.
2. **`sphere ⊕ cube`:** for convex triangulated sphere `S_n` and cube `[0, a]^3`, exact mixed-volume rational oracle:
   $$V(S_n \oplus [0, a]^3) = V(S_n) + a\bigl(A_{yz}(S_n) + A_{xz}(S_n) + A_{xy}(S_n)\bigr) + a^2\bigl(w_x(S_n) + w_y(S_n) + w_z(S_n)\bigr) + a^3$$
   must match `ExactVolumeRational` with **zero error**, and converge monotonically from below to Steiner's smooth limit $a^3 + 6 a^2 R + 3 \pi a R^2 + \frac{4}{3} \pi R^3$.
3. **Non-convex canaries:** `L-shape ⊕ cube` (both orders) and `hollow box ⊕ small cube` (inner cavity preserved and shrunk exactly) must match closed-form exact rational pre-rounding volumes.

### 5.2 Independent Strong Oracles
Brunn–Minkowski ($V(A \oplus B)^{1/3} \ge V(A)^{1/3} + V(B)^{1/3}$) is weak and almost never catches missing pockets or excess volume. Tests and benchmarks enforce two stronger independent oracles:
1. **Support-function oracle:** across 64 deterministic directions `u` (axes, diagonals, Fibonacci sphere), check `h(A ⊕ B, u) = h(A, u) + h(B, u)` (exact integer equality pre-rounding on Path 1; within rounding drift bound on `Result` for both paths).
2. **Sampled membership oracle:** for points `x` (targeted inward/outward boundary offsets, cavities/notches, and seeded box samples), skip only points within `2 * drift` of `∂Result`, and assert `x ∈ Result` iff `(x - B) ∩ A ≠ ∅` using an independent AABB + `ExactTriangleIntersection` + solid point-in-mesh check.

### 5.3 Real-Data Runtime Bar & Hierarchical Union Expectation
Measured locally on closed Thingi10K meshes (`<= 2,000` triangles plus larger strata up to `60 s` cap) `⊕` convex cube at `2 %` of part diagonal:
- **Target median wall time (`<= 2,000` tris):** `<= 15 s` (any single model `> 20 s` flagged per `CLAUDE.md`).
- **Hierarchical union A/B expectation:** Morton `HierarchicalTree` achieves `>= 1.5x` median speedup over `SingleArrangement` on curved `1k–2k` Thingi10K meshes with `100 %` clean outputs, `0` support/membership oracle failures, and `|V_tree - V_single| / V_single <= 1e-3`. If it misses that bar, `SingleArrangement` remains the `Auto` default.

### 5.4 Kill Rule
Stop and diagnose before shipping if:
- Any canary misses its exact pre-rounding rational volume.
- Any `Success` result fails `MeshRobustRepair.NotCleanReason` (closed, 2-manifold, finite, zero degenerate triangles, zero self-intersections).
- Any `2^k` scale (`Similarity.Pow2Small`, `Similarity.Pow2Large`) differs by even 1 bit after scaling back.
- Any support-function or sampled-membership oracle fails.
- Any unit test exceeds `5 s` (`10 s` with `Slow`).
- If Path 2b exceeds `20 s` median on `<= 2,000`-tri curved Thingi10K parts even with Morton hierarchical union, record the measured knee honestly, keep `MaxPatchHulls -> BudgetExceeded`, and document Behar & Lien (2011) / Lien (2008) / Campen & Kobbelt (2010) reduced convolution as the follow-up for high-poly curved parts.

---

## 6. Measured Results & Calibration

Measured 2026-12-18 (`Release`, `net10.0`) via `benchmarks/MinkowskiSumBenchmark` on local Thingi10K STLs (full tables and exact commands in [benchmarks/MinkowskiSumBenchmark/README.md](../../../benchmarks/MinkowskiSumBenchmark/README.md)):

| Run | Result | Key metric |
|---|---|---|
| 5 procedural canaries | 5/5 `Success`, 100 % clean | `cube+cube` = `8/1`, `lshape+cube` = `325/64`, `0` mem mismatches, `SupErr <= 1.78E-15` |
| Interleaved A/B (`<= 1,300` tris, `cube` 2%, 6 models) | `single` 4/6 (2 cancelled at `65.5–110.3 s`); `tree2` 6/6; `tree8` 6/6 | `tree8` median `5.14 s` (`3.33x` vs `single` completed 4, max `|V_tree-V_single|/V_single = 4.63E-12`) |
| `tree8` `<= 2,500` tris (`cube` 2%, 14 models) | 14/14 `Success`, 100 % clean, `0/838` mem mismatches, `0` > `20 s` | `<= 2,000` tris (11 models): median `9.86 s` (meets `<= 15 s` bar); all 14: median `10.99 s`, max `18.09 s` |
| `tet` & `ico` tools (`<= 1,160` tris, `tree8`, 4 models) | `tet` 4/4 clean; `ico` 4/4 clean | `tet` median `6.39 s` (max `9.32 s`); `ico` median `7.93 s` (max `13.52 s`); `0/480` mem mismatches |
| `pow2` bit-identity (`2^-10`, `2^10`, Thingi10K `single`) | 3/3 `PASS` (`105338.stl`, `89518.stl`, `106705.stl`) | Bit-for-bit equal after inverse power-of-two scaling |
| Scaling-knee probe (`tree8`, `MaxPatchHulls = 20000`) | `2.7k`–`5.4k` clean; `14.8k` cancelled (`90.1 s`) | `129918.stl` (`3,528/3,536` patches): `19.97 s`; `852088.stl` (`5,251` patches): `30.45 s` |

- **`UnionModes.Auto` decision:** `HierarchicalTree(g=8)` passes the pre-registered bar (`>= 1.5x` median speedup, `100 %` clean, `0` oracle mismatches, `|V_tree - V_single|/V_single <= 1e-3`). `Auto` keeps `SingleArrangement` for `<= 32` patches (preserving `HasSingleExactVolume = true` on CAD parts) and uses Morton `HierarchicalTree(TreeGroupSize = 8)` above `32` patches. Since the joining of convex patches (section 3.6) the default is `TreeGroupSize = 4`: with fewer and larger hulls it is the fastest of 2, 4 and 8 on 38781 and 263199 and equal to 8 on 1601406.
- **Default limits (December 2026):** `MaxPatchHulls = 6000` and `MaxArrangementPieces = 4,000,000`, twice the largest value that a case of the calibration run needed, rounded up to one digit (rule registered before the run, #3077). The run had 20 random Thingi10K models of at most 15,000 triangles, each with a cube and an icosahedron of 2 % of the diagonal, without limits: 40 of 40 sums clean, no wrong point in 15,937 judged, at most 9.8 s, 2,979 hulls, 1,917,902 pieces and 1.3 GB. The old limits refuse 9 of the 40.
- **Cost near the limits:** a rough sphere of 18,252 triangles (5,955 hulls, 2,745,802 pieces) takes 15 s and 2.1 GB on 4 cores, one with 5,843 hulls and 3,910,822 pieces 24 to 28 s and 2.2 GB. A sum whose first result is not clean runs a second time from single patches (30 s with 3,345,532 pieces). Tools with more triangles were not calibrated; they need more pieces for each hull.
- **Measured limits & follow-up:** Path 2b wall time is driven by cumulative union arrangement work, **not** patch count: across 35 calibration Thingi10K models (`tree8`, `cube` 2 %), `r(patches, union_ms) = 0.793` whereas `r(arrangement_pieces, union_ms) = 0.987` (median `12.9 µs/piece`). Three models under `MaxPatchHulls = 3000` still exceeded `20 s` (`213388.stl`: `2,807` patches / `1,227,544` pieces / `20.7 s`; `51139.stl`: `2,287` / `1,646,140` / `23.7 s`; `263199.stl`: `2,835` / `2,252,924` / `30.7 s`). Until December 2026 the default `MaxArrangementPieces` was **`900,000`** cumulative across all union calls (`EnableEarlyPieceBudgetCheck = true`; 19/19 calibration models `<= 900,000` completed in `<= 12.7 s`, and across 60 disjoint held-out models — `30` `1k–6k` + `30` `2k–4k` stress — `48/48` `Success` runs were clean with `0/2,872` mem mismatches and `0` `> 20 s` successes, max `16.6 s`, plus `12/60` clean `BudgetExceeded` refusals). **The limit is a deterministic work budget, not a 20 s wall-clock time bound:** cost per piece varies `2–3×` (`10.2–25.4 µs/piece` on the 60 held-out models, and `~38.8 µs/piece` on `112230.stl` in one earlier run: `18.88 s` vs `8.65 s` in calibration), so a high-cost mesh near `900,000` pieces can exceed `20 s`, and cumulative piece-budget refusals occur mid-tree/pre-root after `~10.8–14.7 s`. Callers needing strict wall-clock bounds should pass `CancellationToken`. Also, `ExactInputsToUnion == False` on all 14 real STLs due to wide floating-point exponents, and `ExactMeshBoolean` checks cancellation between stages (`107068.stl` `single` stopped at `110.3 s` under a `60 s` token). Reduced convolution (#3077) is the algorithmic follow-up for curved parts; the >20 s union-work caveats are also noted on #3130.

