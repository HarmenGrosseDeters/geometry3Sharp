# Scattered-point terrain TIN with guaranteed height error (`TerrainScatteredTIN`)

Status: **implemented as `gs.TerrainScatteredTIN`** (`mesh_ops/TerrainScatteredTIN.cs`, issue #2973). Additive API only; existing terrain classes (`TerrainGreedyTIN`, `TerrainGridTin`, `TerrainDualContouring`) are unchanged.

## 1. Problem

In #2969 (`docs/design/LIGNITE_POINT_CLOUD_SURFACE.md`), `TerrainGreedyTIN` and `TerrainGridTin` required a regular `HeightGrid` built by snapping scattered scan points to cell centres. On a 65° bench face, half a cell is ~1–2 m vertically, so those paths guaranteed `0.2 m` against the **snapped grid**, not the raw points — roughly twice the raw-point error of `TerrainDualContouring`.

## 2. Cheap check first: local-plane height fit at grid nodes

Before writing a new triangulator, we tested fitting each grid node height with a weighted least-squares local plane (`z = a + b dx + c dy`, weight `w = (1 - d^2 / R^2)^2`, `R = 1.5 * cell` and `2.0 * cell`) over nearby raw points, using the existing grid TIN classes:

- **Smooth rolling terrain (256 m / 2 m, 16,384 pts, noise 0.06 m):** local-plane fitting eliminated the slope bias (`mean+greedy(0.2)`: `10,655` tris, `p99 = 0.365 m` → `plane(1.5)+greedy(0.2)`: `1,583` tris, `p99 = 0.204 m`; `plane(1.5)+gridtin(0.2)`: `2,569` tris, `p99 = 0.186 m` vs `dualcontour(0.15)`: `3,806` tris, `p99 = 0.198 m`).
- **Benched pit (sharp 65° faces, crests and toes, noise 0.06 m):** the stopping rule fired against local-plane resampling — fitting a plane across a crest/toe rounds the crease regardless of `eps`:
  - 256 m / 4 m: `plane(1.5)+greedy(0.05)` `p99 = 2.136 m` vs `dualcontour(0.15)` `p99 = 1.520 m` (+40.5 % worse).
  - 500 m / 2 m: `plane(1.5)+gridtin(0.2)` `p99 = 1.017 m` (`max = 1.693 m`) vs `dualcontour(0.15)` `p99 = 0.694 m` (`max = 1.390 m`) (+46.5 % worse).
  - 1000 m / 1 m (1M pts): `plane(1.5)+greedy(0.05)` `p99 = 0.384 m` (`max = 1.167 m`) vs `dualcontour(0.15)` `p99 = 0.265 m` (`max = 0.812 m`) (+44.9 % worse).

Therefore the cheap check did **not** reach dual contouring's accuracy on sharp-featured terrain, and we proceeded with the direct scattered-point TIN.

## 3. Algorithm and guarantees

`gs.TerrainScatteredTIN` operates directly on the raw `(x, y, z)` input points with no grid snapping:

1. **Filtering and deterministic deduplication.** Non-finite points and coordinates exceeding `DelaunayMesh2.CoordinateLimit` are skipped and counted (`SkippedNonFiniteCount`). Signed zeros `-0.0` in `x, y` are normalized to `+0.0`. Finite points are sorted lexicographically by `(x, y, inputIndex)` and grouped on exact `(x, y)` equality. Exact `(x, y)` duplicates are collapsed deterministically according to `DuplicateHeightMode` (`Mean` default, `First`, `Min`, `Max`); `DuplicateCount` and `MaxDuplicateSpread` are always reported.
2. **Exact convex-hull seed.** Andrew's monotone chain using `ExactPredicates.Orient2d` computes the strict CCW convex-hull corners (dropping collinear hull points; they remain assignable to hull edges and split them via `DelaunayKernel2.SplitEdge` if their vertical error exceeds `MaxError`).
3. **Exact 2D Delaunay refinement.** The hull corners seed `DelaunayKernel2` (the exact 2D Bowyer-Watson / Lawson engine shared by `DelaunayMesh2` and `QualityMesh2`, with ghost triangles and no supertriangle). Unassigned points are stored in per-triangle singly linked lists (`head[]` / `next[]`). A lazy-versioned binary max-heap tracks the worst vertical error per triangle. Each iteration pops the worst triangle with error above `MaxError`, calls `DelaunayKernel2.InsertPointLocated`, and redistributes only the points of the rewritten triangle slots (`DelaunayKernel2.Dirty`) using a cached plane and fast double `Orient2d` filter with exact `ExactPredicates.Orient2d` fallback.
4. **Guaranteed error check.** Double-precision plane evaluation is guarded by a conservative Higham rounding margin and a subnormal-safe floor (`1e-290`, so relative error bounds never underflow to `0` and non-finite intermediate values always fall back). Whenever a point's error interval straddles `MaxError` (or a triangle determinant is ill-conditioned or subnormal), `|z_TIN(x, y) - z| > MaxError` is decided **exactly** using arbitrary-precision `BigInteger` arithmetic over the exact IEEE 754 binary64 values (no division, no rounding). `AchievedError` is a conservative upper bound over all unique representative points (including `RoundingMargin`); `RawAchievedError` adds the duplicate half-spread per point (with rounding slack) so deviations among exact `(x, y)` duplicates are never hidden.
5. **Invariances and determinism.** Lexicographic sorting, sorted `Mean` summation anchored at `zMin`, exact predicates, zero hash-order dependence, and exponent-only scaling of the error bounds make the result deterministic, independent of input ordering (except `DuplicateHeightMode.First`, which selects the first input height by definition), and **bit-identical** (topology, vertex count, triangle order, scaled vertex coordinates) under exact `2^k` scaling of `(x, y, z, MaxError)`.
6. **Vertex cap and cancellation.** `MaxVertices` stops refinement cleanly with `TerrainScatteredTINStatus.VertexLimitReached` and `MaxErrorMet = false` (strict convex-hull corners are always retained to preserve coverage; if the hull alone already meets `MaxError`, `Status` is `Ok`). `CancelF` stops cleanly (including during initial evaluation and final error scan) with `TerrainScatteredTINStatus.Cancelled` and `Result = null`.

## 4. API summary (additive)

```csharp
var tin = new TerrainScatteredTIN(points) {
    MaxError = 0.2,
    MaxVertices = int.MaxValue,
    DuplicateMode = DuplicateHeightMode.Mean,
    CancelF = () => false
};
bool ok = tin.Compute();
// Outputs: Status, Message, Result (DMesh3), AchievedError, RawAchievedError,
//          RoundingMargin, MaxErrorMet, SkippedNonFiniteCount, DuplicateCount,
//          MaxDuplicateSpread, HullVertexCount, InsertedInteriorCount
```

## 5. Measured results

See [benchmarks/TerrainScatteredTinBench/README.md](../../benchmarks/TerrainScatteredTinBench/README.md) for the full table generated by `dotnet run --project benchmarks/TerrainScatteredTinBench -c Release`. On the 1M-point benched pit canary (`1000 m / 1 m`, UTM 32N, noise `0.06 m`, `eps = 0.2 m`, 2 cores, .NET 10.0.15):

- `TerrainScatteredTIN(0.2)`: `24,454` tris, `3.11 s`, `p99 = 0.131 m`, `max = 0.200 m`, `miss = 0`, `flip = 0`, `viol = 0`.
- `TerrainDualContouring(tol=0.15)`: `148,082` tris, `6.57 s`, `p99 = 0.265 m`, `max = 0.812 m`, `miss = 1,122`, `flip = 0`, `viol = 17,701`.
- `TerrainGreedyTIN(0.2)` on cell-mean grid: `205,872` tris, `8.68 s`, `p99 = 0.724 m`, `max = 1.634 m`, `miss = 2,049`, `flip = 0`, `viol = 88,590`.
- At matched `p99` (`0.262 m` vs DC `0.265 m`), `TerrainScatteredTIN(0.4)` uses `11,588` tris (**12.8× fewer** than DC) and `2.74 s` (**2.4× faster**).

All results are verified by an independent exact `Orient2d` point-in-triangle + `BigInteger` plane-normal height-error oracle (zero shared code with `TerrainScatteredTIN`).

## 6. Known limitations and weakest points

- **Real laser-scan tiles not yet run in this environment:** `opengeodata.nrw.de` is unreachable from the development VM. `TerrainScatteredTinBench` accepts `--xyz <tile.xyz.f64> --cell <m> --eps <m>` so >= 3 NRW tiles (`3dm_l_las`, `dl-de/zero-2-0`) can be measured directly on a runner with outbound access.
- **Point-wise noise sensitivity:** an exact `L_inf` guarantee inserts every outlier/spike whose error exceeds `MaxError`. On noisy unclassified returns or `noise > MaxError`, vertex counts approach `n`.
- **Convex-hull coverage:** concave tile outlines and interior data gaps (buildings, water) are spanned by triangles rather than left open and reported (unlike `TerrainDualContouring`'s `GapCells` / `GapArea`).
- **No breakline constraints or vertex-removal decimation in v1.**
