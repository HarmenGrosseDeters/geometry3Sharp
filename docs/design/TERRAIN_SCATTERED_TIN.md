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
3. **Exact 2D Delaunay refinement.** The hull corners seed `DelaunayKernel2` (the exact 2D Bowyer-Watson / Lawson engine shared by `DelaunayMesh2` and `QualityMesh2`, with ghost triangles and no supertriangle). Unassigned points are stored in per-triangle singly linked lists inside packed `TriSlot` records. An indexed binary max-heap tracks the worst vertical error per triangle (zero stale entries). Each iteration pops the worst violating triangle, calls `DelaunayKernel2.InsertPointLocated`, and redistributes only the points of the rewritten triangle slots (`DelaunayKernel2.Dirty`) using a cached plane and fast double `Orient2d` filter with exact `ExactPredicates.Orient2d` fallback; large dirty cavities (`nd > 64`) use an exact `O(log deg)` CCW star-fan locator around the newly inserted vertex.
4. **Guaranteed error check.** Double-precision plane evaluation is guarded by a conservative Higham rounding margin, a subnormal-safe floor (`1e-290`), and numerator-product underflow guards (`ProdUnderflow`, catching separate extreme XY/Z scaling such as `xy = 2^-300, z = 2^-800`). Whenever a point's error interval straddles `MaxError`, a product underflows, or a triangle determinant is ill-conditioned or subnormal, `|z_TIN(x, y) - z| > MaxError` is decided **exactly** using arbitrary-precision `BigInteger` arithmetic over the exact IEEE 754 binary64 values. `AchievedError` is a conservative upper bound over all unique representative points (including `RoundingMargin`); `RawAchievedError` adds the duplicate half-spread per point (with rounding slack), and `RawMaxErrorMet` reports honestly whether every kept raw input point (including exact `(x, y)` duplicates) meets `MaxError`.
5. **Invariances and determinism.** Lexicographic sorting, sorted `Mean` summation anchored at `zMin`, exact predicates, zero hash-order dependence, and exponent-only scaling of the error bounds make the result deterministic, independent of input ordering (except `DuplicateHeightMode.First`, which selects the first input height by definition), and **bit-identical** (topology, vertex count, triangle order, scaled vertex coordinates) under exact `2^k` scaling of `(x, y, z, MaxError)`.
6. **Vertex cap, cancellation, and bulk mesh output.** `MaxVertices` stops refinement cleanly with `TerrainScatteredTINStatus.VertexLimitReached` and `MaxErrorMet = RawMaxErrorMet = false` (strict convex-hull corners are always retained to preserve coverage; if the hull alone already meets `MaxError`, `Status` is `Ok`). `CancelF` stops cleanly (polled by work done in inner loops, including hull construction, phases 5–7, and redistribution) with `TerrainScatteredTINStatus.Cancelled` and `Result = null`. The final `DMesh3` is built via `DMesh3.FromEdgeStructure` (exact same vertex/triangle/edge numbering as `AppendVertex`/`AppendTriangle`, normals discarded). `Message` reports duplicate-height raw-bound failures and non-zero `SkippedNonFiniteCount`.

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

Compiled example: [TerrainScatteredTINExample.cs](../examples/TerrainScatteredTINExample.cs).

## 5. Measured results

See [benchmarks/TerrainScatteredTinBench/README.md](../../benchmarks/TerrainScatteredTinBench/README.md) for the full tables generated by `dotnet run --project benchmarks/TerrainScatteredTinBench -c Release`.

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
- **Real laser-scan tiles (USGS 3DEP `LPC`, `UT_Central_QL2_2018_LAS_2019`, Bingham Canyon open-pit mine, US Public Domain, never committed):**
  - `12TVK0085` (ground `cls=2`, `1.84M` pts): `scattered(0.2)` `426,541` tris, `12.22 s`, `p99 = 0.182 m`, `max = 0.667 m`, `viol = 9` (`627` exact duplicates, `spread = 1.13 m`, **`rawOk = false`**) vs DC `388,806` tris, `15.91 s`, `p99 = 0.336 m`, `max = 8.606 m`, `viol = 83,349`.
  - `12TVK0086` (ground `cls=2`, `2.06M` pts): `scattered(0.2)` `380,979` tris, `12.98 s`, `p99 = 0.181 m`, `max = 0.200 m`, `viol = 0` (`166` dups, `spread = 0.05 m`, `rawOk = false` on margin) vs DC `383,817` tris, `15.58 s`, `p99 = 0.305 m`, `max = 2.715 m`, `viol = 71,768`.
  - `12TVK0088` (ground `cls=2`, `1.83M` pts): `scattered(0.2)` `351,907` tris, `11.62 s`, `p99 = 0.183 m`, `max = 0.200 m`, `viol = 0` (`271` dups, `spread = 0.32 m`, `rawOk = true`) vs DC `325,681` tris, `14.41 s`, `p99 = 0.250 m`, `max = 1.239 m`, `viol = 50,133`.
  - `12TVK0085` (unfiltered `1M` sample): `scattered(0.2)` `1,248,528` tris, `11.62 s`, `p99 = 0.185 m`, `max = 4.650 m`, `viol = 217` (`1,107` dups, `spread = 9.30 m`, `rawOk = false`) vs DC `853,829` tris, `27.90 s`, `p99 = 4.599 m`, `max = 64.102 m`, `viol = 534,654`.
- **Noisy / adversarial speed:** `1M noise=2.0 m` (`960,014` inserted) improved from `22.77 s → 17.25 s`; `100k circle + inner` improved from `22.43 s` (max cancel gap ~21.3 s) → **`0.92 s`** (max cancel gap `193 ms`), with identical output counts.

All results are verified by an independent exact `Orient2d` point-in-triangle + `BigInteger` plane-normal height-error oracle (zero shared code with `TerrainScatteredTIN`). Note that `miss` counts points outside the mesh footprint and excludes them from `p99`/`max`/`rmse`.

## 6. Known limitations and weakest points

- **Duplicate `(x, y)` heights:** exact duplicates with different heights cannot both be interpolated by a single-valued height field. They occur even in mm-precision classified ground returns (`627` dups, up to `1.13 m` on `12TVK0085`). Always check `RawMaxErrorMet` and `RawAchievedError` if the raw-point bound matters.
- **Point-wise noise sensitivity:** an exact `L_inf` guarantee inserts every outlier/spike whose error exceeds `MaxError`. On unfiltered scans or when `MaxError` is below noise, vertex counts approach `n` and accuracy against the true surface gets worse (`0.2 → true p99 0.525 m` vs `0.4 → 0.476 m` on the 500 m pit). Set `MaxVertices` or filter ground returns first.
- **Real-data diversity:** all three real tiles come from one USGS 3DEP project (`UT_Central_QL2_2018_LAS_2019`); NRW `3dm_l_las` tiles remain unmeasured here because `opengeodata.nrw.de` is unreachable from this VM.
- **Convex-hull coverage:** concave tile outlines and interior data gaps (buildings, water) are spanned by triangles rather than left open and reported (unlike `TerrainDualContouring`'s `GapCells` / `GapArea`).
- **No breakline constraints or vertex-removal decimation in v1.**
