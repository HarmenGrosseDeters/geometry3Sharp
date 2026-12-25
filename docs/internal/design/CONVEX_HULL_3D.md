# Exact 3D Convex Hull (`ConvexHull3`)

Design note for PR 1 of the exact 3D Minkowski sum package ([#3077](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/3077)).
`g3.ConvexHull3` provides one shared, strictly additive, exact 3D convex hull in `comp_geom/` so that
`ExactMeshMinkowskiSum`, future convex decomposition, and general callers reuse the same implementation
rather than maintaining separate hulls.

---

## 1. Scope and Non-Goals

- **In scope:** Public `g3.ConvexHull3` for `IReadOnlyList<Vector3d>` and `DMesh3`, internal exact-grid
  entry point `ComputeExactGrid` for `ExactInt3` (`BigInteger` coordinates), exact volume, exact
  point-in-hull classification, directional support queries, and exact closed-mesh convexity testing
  (`IsClosedMeshConvex`).
- **Non-goals:** Changing `ConvexHull2`, migrating demo hulls (`ExcavatorWheelKinematics`),
  or implementing 3D convex decomposition or Minkowski sums in this PR.

---

## 2. Public API Summary

All types live in namespace `g3` (`comp_geom/ConvexHull3.cs`, which lists its parts, and `comp_geom/ConvexHull3.ExactGrid.cs`).

| Member | Purpose |
|---|---|
| `enum HullStatus` | `NotComputed`, `Success`, `InvalidInput`, `Degenerate`, `BudgetExceeded`, `Cancelled` |
| `Points` / `SourceMesh` | Input point list or mesh (all mesh vertices validated finite; only triangle-referenced collected) |
| `MergeCoplanarFaces` (default `true`) | Merge adjacent coplanar triangles into convex polygons and drop collinear boundary vertices |
| `BuildMesh` (default `true`) | Populate `Result` with a closed outward-oriented `DMesh3` |
| `MaxInputPoints` / `MaxOrient3dCalls` (`0` = unlimited) | Optional budgets; excess returns `BudgetExceeded` |
| `Cancellation` | Cooperative `CancellationToken`; cancellation returns `Cancelled` |
| `Compute()` / static `Compute(...)` | Instance returns `bool` and resets all output fields on reuse; statics return `DMesh3` or throw |
| `HullVertices`, `HullVertexIndices` | Lexicographically sorted unique vertices (`-0.0` normalized to `+0.0`) and smallest original index / `vid`; with `MergeCoplanarFaces = false`, may include non-extreme coplanar boundary/edge vertices |
| `HullTriangles`, `HullFacets` | Canonical outward-oriented triangles and CCW polygonal facets (3-tuples when merge is false; lazily materialized on first access when all facets are triangles) |
| `Volume`, `SurfaceArea`, `ComputeExactVolume` | Correctly rounded volume (`ExactPoint3.ToDouble`), double surface area, and reduced `BigInteger` rational volume; all three are computed on first access |
| `PointLocation(Vector3d)` | Exact `-1` (inside), `0` (boundary), or `+1` (outside) via `ExactPredicates.Orient3d` |
| `SupportIndex(Vector3d)`, `Support(Vector3d)` | Index into `HullVertices` (smallest index on ties) and vertex maximizing `dir.Dot(v)` |
| `IsClosedMeshConvex(DMesh3, ...)` | Exact check for closed, outward-oriented, manifold, positive-volume, convex polyhedral boundary |

---

## 3. Shared Generic Quickhull Architecture

Both double-precision inputs (`DoubleKernel`) and arbitrary-precision integer-grid inputs (`GridIntKernel`)
run the same private generic method `RunQuickhull<TKernel>` (Barber, Dobkin & Huhdanpaa 1996) specialized
over `where TKernel : struct, IHullKernel`:

1. **Canonical collection, duplicate removal, and zero-sort Quickhull (`N > 64`):** Inputs validate finiteness
   (single branchless `x - x` check with exact error-index fallback on invalid input), normalize `-0.0` to
   `+0.0`, and compute `eScale` from the single maximum coordinate magnitude `maxAbs`. Small clouds (`N <= 64`)
   and `GridIntKernel` pre-sort and deduplicate upfront; larger double-precision clouds (`N > 64`) remove
   repeated points in place with a pooled open-addressed hash table (keeping the smallest original index or
   mesh `vid`) so duplicates cost zero orientation tests, then skip full `O(N log N)` input sorting and
   preserve identical canonical order by breaking all ties (initial simplex extremes, cached farthest apex,
   and horizon cycle start) via `kernel.IsBefore`. Total probe steps in the hash table are capped at
   `1,024 + 16N`; if adversarial collisions reach the limit, remaining points pass through unchanged (keeping
   deduplication strictly `O(N)` worst-case, while any surviving duplicates are bounded by `MaxOrient3dCalls`
   and `Cancellation` without changing any output).
2. **Initial simplex selection:** For `N <= 64`, `i0 = 0` and `i1 = n - 1` after sorting; for `N > 64`,
   exact lexicographic min `i0` and max `i1` are fused into the `DoubleKernel` scaling pass. `i2` maximizes heuristic cross-product area squared subject to exact
   non-collinearity (one exact check on the global maximum with exact fallback on collinear/underflow ties);
   `i3` maximizes heuristic tetrahedron volume subject to exact `Orient3d(i0, i1, i2, i) != 0` (same fast-path
   with exact fallback). If no such `i2` or `i3` exists, `Dimension` is reported as `0`, `1`, or `2` with
   `Status = Degenerate`. If `Orient3d(i0, i1, i2, i3) > 0`, `i1` and `i2` are swapped so `i3` lies strictly
   behind outward CCW face `(i0, i1, i2)`.
3. **Conflict-list Quickhull loop and cache layout:** Each active face stores strictly outside points
   (`Orient3d > 0`) linked through `NextPoint` and caches its farthest point (`BestPoint`/`BestDist`) in `O(1)`
   as points are added. Faces live in a thread-pooled array of compact 104-byte AoS `HullFace` records
   (`FacePlane`, `VisibleStamp`, and signed `FaceGen` in the first 64-byte cache line; corners, `(face << 2) | edge`
   twin half-edges, and conflict-list heads in the second). Above `ReuseFaceThreshold = 512`, dead face slots
   are recycled via a LIFO free list to keep peak memory near `2R` faces on large hulls; packing `FaceGen` into
   `ActiveQueue` skips stale queue entries so exact FIFO order is preserved. Each iteration copies the `m` new
   cone faces into dense L1-hot buffers before orphan reassignment so conflict-point tests stay in L1 cache even
   when recycled slots span the face pool.
4. **Coplanar facet merging and collinear removal:** When `MergeCoplanarFaces` is true, BFS across twin
   edges groups connected coplanar faces using `SidePt` against the seed triangle (`== 0`), reusing
   `HullFace.VisibleStamp` above `lastStep + 1` as patch IDs without clearing. Interior directed edges cancel
   to yield one simple CCW boundary loop. An initial simplex vertex `refVert` in `{i0, i1, i2, i3}` strictly
   behind the seed plane (`Orient3d < 0`) lets `Orient3d(prev, curr, next, refVert) == 0` identify collinear
   vertices exactly without cross products or `BigInteger` in `DoubleKernel`.
5. **Canonical output:** Surviving vertices (`R <= N`) are collected in `O(R)` and sorted in `O(R log R)` by
   exact `(x, y, z)` (preserving `O(N + R log R)` instead of `O(N log N)`). Each facet rotates to start at its
   smallest compact vertex index and fan-triangulates `(v0, fk, fk+1)`. `HullTriangles` and `HullFacets` are
   canonicalized by an `O(V + F)` single-pass bucket sort on their rotated minimum vertex (`<= 32` uses
   `Array.Sort`). When all facets are triangles (`polyCount == 0`), `HullFacets` is materialized lazily on first
   access from the immutable triangle snapshot via `Interlocked.CompareExchange` (matching `Volume` and
   `SurfaceArea`), and `PointLocation` reads that immutable triangle snapshot directly without forcing allocation.

---

## 4. Exactness, Scaling, and Error Bounds

- **Zero `BigInteger` in `DoubleKernel`:** `DoubleKernel` precomputes `eScale = max(e + BitLength(|m|))`
  from `ExactPoint3.Decompose` and scales heuristic coordinates by `ExactPoint3.ScaleB(v, -eScale)`.
  Every scaled coordinate satisfies `|s| < 1.0` (no overflow) and shifts identically under `2^k` scaling
  of normal coordinates. All combinatorial decisions that the plane filter below leaves open call `ExactPredicates.Orient3d` (and
  `ExactPredicates.Orient2d` on `(x, y)`, `(y, z)`, `(z, x)` for collinearity) on the original unscaled
  `Vector3d` coordinates, so extreme mixed exponents (even where scaled heuristics underflow to `0.0`)
  keep exact signs.
- **Plane filter:** `DoubleKernel.SidePt` first evaluates `n . (p - a)` on the scaled coordinates, `n = (b - a) x (c - a)`.
  With `u = 2^-53`, `m1`, `m2` the largest components of `b - a` and `c - a`, and `E` the largest extent of
  the points: a component of `n` has two products with three rounding errors each and one subtraction,
  `8 u m1 m2`, over the three terms `24 u m1 m2 E`; the differences `p - a` add 6, the products 6 and the two
  sums 10, together `46 u m1 m2 E` up to second-order terms. The sign is taken where the value exceeds
  `64 u m1 m2 E`; elsewhere, and where `m1 m2 E <= 1e-280` (underflow), `ExactPredicates.Orient3d` decides.
  The combinatorial result is therefore the exact one, and the call counts stay the same under `2^k`.
- **Exact volume:** (on first access, from a copy of the hull as computed, outside `Cancellation`) `ComputeExactVolume` maps surviving hull vertices onto their common `2^eMin` integer
  grid (shifted by `HullVertices[0]`), sums exact `ExactPoint3.Det3` signed volumes, scales by
  `2^(3 * eMin) / 6`, reduces by gcd, and rounds once to `double` via `ExactPoint3.ToDouble`.
- **Exact-grid core (`ConvexHull3.ExactGrid.cs`):** `ComputeExactGrid` accepts `ExactInt3`
  (`BigInteger X, Y, Z`), taken relative to the first point. `ExactPredicates.Orient3d` decides when all four
  points have `BitLength <= 53` on every coordinate. Otherwise a double filter decides on the rounded coordinates,
  with the static error bound `2^-42 M^3` (`M` = largest coordinate; derivation at `det3_error`), and
  `ExactPoint3.Det3` (counted in `BigIntCalls`) the cases it leaves open. The farthest point and the start
  tetrahedron are chosen the same way: only candidates within twice the bound of the rounded maximum are compared
  exactly. The filter changes no result, only the number of `BigInteger` determinants. It returns `ExactGridHull` with `LocalVertices`, `Triangles`, `Facets`,
  `Volume6`, and `ExactPlaneKey` facet planes for downstream exact CSG and Minkowski code.
- **Closed-mesh convexity (`IsClosedMeshConvex`):** Validates finiteness on all vertices, welds exact
  duplicate coordinates, forbids duplicate identical triangles, checks manifold edge count `2` with
  opposite orientations, single edge-connected component, Euler characteristic `V - E + F = 2`,
  single-cycle vertex links (no bowties), and `Orient3d <= 0` at every dihedral edge, verifies
  `vol6(M) > 0`, runs `ConvexHull3` (`BuildMesh = false`), enforces exact `vol6(M) == vol6(H)`, and
  confirms every triangle lies on a supporting plane of the hull's exact `ExactPlaneKey` set (for
  zero-area triangles, all three vertices must satisfy the same supporting plane equation).

---

## 5. Complexity and Weakest Points

- **Expected vs. worst-case cost:** Quickhull has `O(n log r)` expected complexity in Barber et al.
  (1996) on well-distributed inputs with `r` output vertices (not benchmarked in this PR), and can
  reach `O(n^2)` in worst-case coplanar or nearly-degenerate configurations where conflict lists stay
  large. `DoubleKernel.SelectInitialSimplex` performs up to `3n` `Orient2d` calls (not counted in
  `Orient3dCalls`). Callers processing untrusted clouds should set `MaxOrient3dCalls` and pass a
  `CancellationToken`.
- **Linear point location:** `PointLocation` scans `HullFacets` linearly (`O(|F|)` exact `Orient3d`
  calls per query) rather than building a Dobkin-Kirkpatrick hierarchy.
- **Exact sliver facets:** Exact convex hulls of noisy float32 meshes can contain genuine
  exact-nonzero sliver facets whose area falls below floating-point thresholds (such as
  `NotCleanReason`'s `1e-12 * diag^2`).
- **Determinism:** Single-threaded, zero `float`, zero libm, zero FMA, `EdgeKeyComparer.Instance` on
  all `long` hash sets and dictionaries, and canonical sorting throughout. `SupportIndex` and
  `SurfaceArea` scale coordinates by exact powers of two and fall back to exact `BigInteger` dot/cross
  arithmetic when scaling would underflow or leave a near-tie.

---

## 6. Downstream Reuse

- **`ExactMeshMinkowskiSum` (planned PR #3080, not yet on `master`, #3077):** Will switch onto
  `ConvexHull3.ComputeExactGrid` and `ConvexHull3.IsClosedMeshConvex` after this PR merges.
- **Convex decomposition (planned):** Calls `ConvexHull3` directly on `Vector3d` / `DMesh3` and
  `IsClosedMeshConvex` for exact hull construction and convexity tests.

---

## 7. References

- C. B. Barber, D. P. Dobkin, H. Huhdanpaa, *The Quickhull Algorithm for Convex Hulls*,
  ACM Transactions on Mathematical Software 22(4), 469–483, 1996.
- J. R. Shewchuk, *Adaptive Precision Floating-Point Arithmetic and Fast Robust Geometric Predicates*,
  Discrete & Computational Geometry 18(3), 305–363, 1997.
