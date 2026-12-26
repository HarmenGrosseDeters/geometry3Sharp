# Scattered-point terrain TIN with guaranteed height error (`TerrainScatteredTIN`)

Status: **implemented as `gs.TerrainScatteredTIN`** (`mesh_ops/TerrainScatteredTIN.cs`, issue #2973). Additive API only; existing terrain classes (`TerrainGreedyTIN`, `TerrainGridTin`, `TerrainDualContouring`) are unchanged.

## 1. Problem

In #2969 (`docs/internal/design/LIGNITE_POINT_CLOUD_SURFACE.md`), `TerrainGreedyTIN` and `TerrainGridTin` required a regular `HeightGrid` built by snapping scattered scan points to cell centres. On a 65° bench face, half a cell is ~1–2 m vertically, so those paths guaranteed `0.2 m` against the **snapped grid**, not the raw points — roughly twice the raw-point error of `TerrainDualContouring`.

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
3. **Exact 2D Delaunay refinement with Hilbert locality.** After computing the convex hull, unique points (`un >= 256`) are renumbered along a `2^k`-scale-invariant 16-bit-per-axis Hilbert curve derived from their bounding box (ties broken by pre-Hilbert lexicographic rank `uOrigRank` so results match the pre-Hilbert order; the output is always deterministic for the same input and matches the earlier lazy-heap implementation except at ties in large fans with `> 64` dirty triangles). The hull corners seed `DelaunayKernel2`. Unassigned points are stored in per-triangle singly linked lists inside packed `TriSlot` records. An indexed binary max-heap tracks the worst vertical error per triangle (zero stale entries). Large dirty cavities (`nd > 64`) use an exact `O(log deg)` CCW star-fan locator around the newly inserted vertex.
4. **Guaranteed error check.** Double-precision plane evaluation is guarded by a conservative Higham rounding margin, a subnormal-safe floor (`1e-290`), and `ProdUnderflow` guards on both numerator products (`zb * cay`, ...) and gradient products (`gx = (n1 - n2) * invDet`, `gy = (n3 - n4) * invDet`, catching extreme large-XY/tiny-Z scaling such as `xy = 2^215, z = 2^-900`). Whenever a point's error interval straddles `MaxError`, a product underflows, or a triangle determinant is ill-conditioned or subnormal, `|z_TIN(x, y) - z| > MaxError` is decided **exactly** using arbitrary-precision `BigInteger` arithmetic. `AchievedError` is a conservative upper bound over all unique representative points (including `RoundingMargin`); `RawAchievedError` adds the duplicate half-spread per point (with rounding slack). `RawMaxErrorMet` is `true` on duplicate-free clouds whenever `MaxErrorMet` is `true`, and checks exact `zMin`/`zMax` bounds only on points that have exact `(x, y)` duplicates with different heights.
5. **Invariances and determinism.** Lexicographic sorting, sorted `Mean` summation anchored at `zMin`, exact predicates, bounding-box Hilbert renumbering with `uOrigRank` tie-breaking, zero hash-order dependence, and exponent-only scaling of the error bounds make the result deterministic, independent of input ordering (except `DuplicateHeightMode.First`, which selects the first input height by definition), and **bit-identical** under exact `2^k` scaling of `(x, y, z, MaxError)`.
6. **Vertex cap, cancellation, and bulk mesh output.** `MaxVertices` stops refinement cleanly with `TerrainScatteredTINStatus.VertexLimitReached` and `MaxErrorMet = RawMaxErrorMet = false` (strict convex-hull corners are always retained to preserve coverage; if the hull alone already meets `MaxError`, `Status` is `Ok`). `CancelF` stops cleanly (polled by work done in inner loops, including hull construction, Hilbert renumbering, phases 5–7, and redistribution) with `TerrainScatteredTINStatus.Cancelled` and `Result = null`. The final `DMesh3` is built via `DMesh3.FromEdgeStructure` (exact same vertex/triangle/edge numbering as `AppendVertex`/`AppendTriangle`, normals discarded). `Message` reports duplicate-height raw-bound failures (never on duplicate-free clouds) and non-zero `SkippedNonFiniteCount`.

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
//          RoundingMargin, MaxErrorMet, RawMaxErrorMet, SkippedNonFiniteCount,
//          DuplicateCount, MaxDuplicateSpread, HullVertexCount, InsertedInteriorCount
```

Compiled example: [TerrainScatteredTINExample.cs](../../examples/TerrainScatteredTINExample.cs).

## 5. Measured results

See [benchmarks/TerrainScatteredTinBench/README.md](../../../benchmarks/TerrainScatteredTinBench/README.md) for the full tables generated by `dotnet run --project benchmarks/TerrainScatteredTinBench -c Release`.

- **1M-point benched pit (`1000 m / 1 m`, UTM 32N, noise `0.06 m`, `eps = 0.2 m`, .NET 10.0.15, 2 cores):**
  - `TerrainScatteredTIN(0.2)`: `24,454` tris, `3.01 s`, `p99 = 0.131 m`, `max = 0.200 m`, `miss = 0`, `flip = 0`, `viol = 0`.
  - `TerrainDualContouring(rms=0.15)`: `148,082` tris, `6.42 s`, `p99 = 0.265 m`, `max = 0.812 m`, `miss = 1,122`, `flip = 0`, `viol = 17,701`.
  - `TerrainScatteredTIN(0.4)`: `11,588` tris, `2.72 s`, `p99 = 0.262 m`, `max = 0.400 m`, `miss = 0`, `flip = 0`, `viol = 0` (**12.8× fewer tris** and **2.4× faster** than DC at matched input-point `p99`).
- **True-surface off-input evaluation (`500 m / 2 m` pit, `60,000` independent samples):**
  - `TerrainScatteredTIN(0.2)`: `8,678` tris, `true p50 = 0.011 m`, **`true p99 = 0.525 m`**, `max = 1.853 m`.
  - `TerrainScatteredTIN(0.4)`: `5,582` tris, `true p50 = 0.014 m`, **`true p99 = 0.476 m`**, `max = 1.853 m`.
  - `TerrainDualContouring(rms=0.15)`: `30,527` tris, **`true p50 = 0.006 m`**, `true p99 = 1.015 m`, `max = 1.824 m`.
  - `TerrainDualContouring(rms=0.4)`: `13,847` tris, `true p50 = 0.008 m`, `true p99 = 0.941 m`, `max = 1.996 m`.
  - Against the true surface, `TerrainScatteredTIN` is roughly **2× better at `p99`** with **2.5–5.5× fewer triangles**, while `TerrainDualContouring` is better at `p50` because it averages noise. `TerrainDualContouring.Tolerance` is an RMS plane distance, not an `L_inf` vertical bound.
- **Real laser-scan tiles (USGS 3DEP `LPC`, `UT_Central_QL2_2018_LAS_2019`, Bingham Canyon open-pit mine, US Public Domain, never committed, with Hilbert order):**
  - `12TVK0085` (ground `cls=2`, `1.84M` pts): `scattered(0.2)` `426,541` tris, `9.48 s`, `p99 = 0.182 m`, `max = 0.667 m`, `viol = 9` (`627` exact duplicates, `spread = 1.13 m`, **`rawOk = false`**) vs DC `388,806` tris, `18.99 s`, `p99 = 0.336 m`, `max = 8.606 m`, `viol = 83,349`.
  - `12TVK0086` (ground `cls=2`, `2.06M` pts): `scattered(0.2)` `380,979` tris, `9.45 s`, `p99 = 0.181 m`, `max = 0.200 m`, `viol = 0` (`166` dups, `spread = 0.05 m`, **`rawOk = true`**) vs DC `383,817` tris, `15.14 s`, `p99 = 0.305 m`, `max = 2.715 m`, `viol = 71,768`.
  - `12TVK0088` (ground `cls=2`, `1.83M` pts): `scattered(0.2)` `351,907` tris, `7.76 s`, `p99 = 0.183 m`, `max = 0.200 m`, `viol = 0` (`271` dups, `spread = 0.32 m`, `rawOk = true`) vs DC `325,681` tris, `14.72 s`, `p99 = 0.250 m`, `max = 1.239 m`, `viol = 50,133`.
  - `12TVK0085` (unfiltered `1M` sample): `scattered(0.2)` `1,248,528` tris, `9.68 s`, `p99 = 0.185 m`, `max = 4.650 m`, `viol = 217` (`1,107` dups, `spread = 9.30 m`, `rawOk = false`) vs DC `853,829` tris, `26.84 s`, `p99 = 4.599 m`, `max = 64.102 m`, `viol = 534,654`.
- **Noisy / adversarial speed (Round 1 → Indexed heap + bulk → + Hilbert order):**
  - `1M smooth, noise=0.06`: `10.67 s → 8.24 s → 4.89 s`.
  - `250k noise=2.0 m`: `6.42 s → 3.34 s → 2.15 s` (`8.95 µs/ins`).
  - `1M noise=2.0 m` (`960,014` ins): `22.77 s → 17.25 s → 14.25 s` (`14.84 µs/ins`).
  - `2M noise=2.0 m` (`1,919,447` ins): **`28.02 s`** (`14.60 µs/ins`, `0.98×` linear vs `1M`).
  - `100k circle + inner`: `22.43 s` (gap ~`21.3 s`) `→ 0.92 s →` **`0.88 s`** (gap `192 ms`).
  - All counts match across rounds; per the independent review, output meshes are the same except for ties in large fans (`> 64` dirty triangles).

All results are verified by an independent exact `Orient2d` point-in-triangle + `BigInteger` plane-normal height-error oracle (zero shared code with `TerrainScatteredTIN`). Note that `miss` counts points outside the mesh footprint and excludes them from `p99`/`max`/`rmse`.

## 6. Known limitations and weakest points

- **Duplicate `(x, y)` heights:** exact duplicates with different heights cannot both be interpolated by a single-valued height field. They occur even in mm-precision classified ground returns (`627` dups, up to `1.13 m` on `12TVK0085`). Always check `RawMaxErrorMet` and `RawAchievedError` if the raw-point bound matters.
- **Point-wise noise sensitivity:** an exact `L_inf` guarantee inserts every outlier/spike whose error exceeds `MaxError`. On unfiltered scans or when `MaxError` is below noise, vertex counts approach `n` and accuracy against the true surface gets worse (`0.2 → true p99 0.525 m` vs `0.4 → 0.476 m` on the 500 m pit). Set `MaxVertices` or filter ground returns first.
- **Real-data diversity:** all three real tiles measured locally come from one USGS 3DEP project (`UT_Central_QL2_2018_LAS_2019`); NRW `3dm_l_las` tiles remain unmeasured here because `opengeodata.nrw.de` is unreachable from this VM. Broader city/farmland/forest USGS tiles were measured in the PR #3800 re-review.
- **Convex-hull coverage:** concave tile outlines and interior data gaps (buildings, water) are spanned by triangles rather than left open and reported (unlike `TerrainDualContouring`'s `GapCells` / `GapArea`).
- **No breakline constraints or vertex-removal decimation in v1.**
