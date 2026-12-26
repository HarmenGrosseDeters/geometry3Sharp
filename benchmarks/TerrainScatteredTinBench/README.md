# TerrainScatteredTinBench (#2973)

Compares `TerrainScatteredTIN` directly on scattered `(x, y, z)` points against:

- `TerrainGreedyTIN` (with `RemoveVertices = true`) on a cell-mean grid and on a local weighted least-squares plane-fit grid (`R = 1.5 * cell`),
- `TerrainGridTin` on the same two grids (for grids up to `250 x 250`),
- `TerrainDualContouring` at `Tolerance = 0.15, 0.2, 0.4, 0.8`. Note: `TerrainDualContouring.Tolerance` is an **RMS distance to sampled planes**, not a maximum vertical (`L_inf`) distance like `TerrainScatteredTIN.MaxError`; there is no "same tolerance" between the two.

Every output mesh is checked by an independent exact `Orient2d` point-in-triangle oracle (with `BigInteger` exact plane-normal vertical error check near `eps` and linear-scan fallback on bin miss) measuring `p99`, `max`, `rmse`, `miss` (points outside mesh footprint — **excluded from `p99`, `max`, and `rmse`**), `flip` (non-CCW triangles), and `viol` (points exceeding `eps`). For procedural scenes with an analytic ground truth, `true[p50, p99, max]` evaluates the output mesh against independent **off-input** samples of the true surface (`30,000` samples on 256 m scenes, `60,000` on 500 m pit).

## Running

Procedural suite (smooth terrain + benched pit up to 1M points, UTM 32N frame):

```bash
dotnet run --project benchmarks/TerrainScatteredTinBench -c Release
```

Real laser-scan tile (`*.xyz.f64`, never committed):

```bash
dotnet run --project benchmarks/TerrainScatteredTinBench -c Release -- --xyz <tile.xyz.f64> --cell 1.0 --eps 0.2 --skip-grids
```

Breaklines, outline and hole on the benched pit (#3844):

```bash
dotnet run --project benchmarks/TerrainScatteredTinBench -c Release -- --lines
```

Optional flags: `--maxverts <n>` caps output vertices on unfiltered noisy scans; `--skip-grids` skips the cell-mean / local-plane grid baselines.

## Procedural Results

Command: `dotnet run --project benchmarks/TerrainScatteredTinBench -c Release`
Environment: .NET `10.0.15`, Unix `6.18.65.0`, 2 cores.

### Smooth rolling (UTM): 128×128 grid, 16,384 pts, cell = 2 m, noise = 0.06 m, eps = 0.2 m

| Method | Triangles | Time | `p99` | `max` | `rmse` | `miss` | `flip` | `viol` | true `p50` | true `p99` | true `max` |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| `mean+greedy(0.2)` | 10,655 | 1.10 s | 0.365 m | 0.513 m | 0.141 m | 264 | 0 | 2,485 | 0.102 m | 0.386 m | 0.566 m |
| `mean+gridtin(0.2)` | 22,090 | 0.96 s | 0.331 m | 0.515 m | 0.123 m | 264 | 0 | 1,644 | 0.091 m | 0.365 m | 0.576 m |
| `plane(1.5)+greedy(0.2)` | 1,583 | 0.06 s | 0.204 m | 0.503 m | 0.096 m | 264 | 0 | 201 | 0.074 m | 0.196 m | 0.240 m |
| `plane(1.5)+gridtin(0.2)` | 2,569 | 0.08 s | 0.186 m | 0.232 m | 0.082 m | 264 | 0 | 64 | 0.062 m | 0.180 m | 0.219 m |
| `dualcontour(rms=0.15)` | 3,806 | 0.71 s | 0.198 m | 0.296 m | 0.071 m | 154 | 0 | 150 | 0.042 m | 0.197 m | 0.297 m |
| `dualcontour(rms=0.2)` | 3,446 | 0.55 s | 0.305 m | 0.458 m | 0.103 m | 154 | 0 | 1,102 | 0.058 m | 0.312 m | 0.483 m |
| `dualcontour(rms=0.4)` | 2,852 | 0.13 s | 0.603 m | 0.835 m | 0.205 m | 154 | 0 | 4,398 | 0.103 m | 0.603 m | 0.846 m |
| `dualcontour(rms=0.8)` | 2,684 | 0.11 s | 2.106 m | 2.600 m | 0.545 m | 154 | 0 | 7,327 | 0.183 m | 2.145 m | 2.581 m |
| `scattered(0.2)` | **2,158** | 0.13 s | **0.176 m** | **0.199 m** | 0.077 m | **0** | **0** | **0** | 0.057 m | **0.172 m** | 0.229 m |
| `scattered(0.4)` | 1,046 | 0.05 s | 0.356 m | 0.400 m | 0.159 m | 0 | 0 | 0 | 0.120 m | 0.354 m | 0.428 m |

### Benched pit 256 m / 4 m (UTM): 64×64 grid, 4,096 pts, noise = 0.06 m, eps = 0.2 m

| Method | Triangles | Time | `p99` | `max` | `rmse` | `miss` | `flip` | `viol` | true `p50` | true `p99` | true `max` |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| `mean+greedy(0.2)` | 1,424 | 0.03 s | 2.697 m | 4.748 m | 0.559 m | 126 | 0 | 580 | 0.013 m | 3.168 m | 5.302 m |
| `mean+gridtin(0.2)` | 2,526 | 0.06 s | 2.706 m | 4.305 m | 0.575 m | 126 | 0 | 672 | 0.014 m | 3.318 m | 5.384 m |
| `plane(1.5)+greedy(0.2)` | 1,718 | 0.06 s | 2.120 m | 2.820 m | 0.569 m | 126 | 0 | 967 | 0.024 m | 2.400 m | 3.691 m |
| `plane(1.5)+gridtin(0.2)` | 3,188 | 0.06 s | 2.319 m | 3.085 m | 0.633 m | 126 | 0 | 1,098 | 0.019 m | 2.472 m | 3.520 m |
| `dualcontour(rms=0.15)` | 4,240 | 0.05 s | 1.520 m | 2.118 m | 0.385 m | 74 | 0 | 827 | **0.010 m** | 2.256 m | 3.672 m |
| `dualcontour(rms=0.2)` | 4,084 | 0.06 s | 1.542 m | 2.118 m | 0.387 m | 74 | 0 | 827 | 0.011 m | 2.258 m | 3.672 m |
| `dualcontour(rms=0.4)` | 3,310 | 0.07 s | 1.701 m | 2.687 m | 0.410 m | 74 | 0 | 834 | 0.012 m | 2.315 m | 3.838 m |
| `dualcontour(rms=0.8)` | 2,326 | 0.04 s | 2.147 m | 3.941 m | 0.511 m | 74 | 0 | 900 | 0.014 m | 2.528 m | 4.387 m |
| `scattered(0.2)` | **1,498** | **0.01 s** | **0.148 m** | **0.198 m** | **0.031 m** | **0** | **0** | **0** | 0.013 m | 1.688 m | 3.735 m |
| `scattered(0.4)` | 1,250 | 0.02 s | 0.323 m | 0.399 m | 0.064 m | 0 | 0 | 0 | 0.014 m | **1.603 m** | 3.735 m |

### Benched pit 500 m / 2 m (UTM): 250×250 grid, 62,500 pts, noise = 0.06 m, eps = 0.2 m

| Method | Triangles | Time | `p99` | `max` | `rmse` | `miss` | `flip` | `viol` | true `p50` | true `p99` | true `max` |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| `mean+greedy(0.2)` | 18,380 | 0.51 s | 1.417 m | 2.641 m | 0.306 m | 517 | 0 | 8,081 | 0.011 m | 1.622 m | 2.789 m |
| `mean+gridtin(0.2)` | 30,314 | 0.62 s | 1.348 m | 2.449 m | 0.298 m | 517 | 0 | 8,749 | 0.012 m | 1.605 m | 2.685 m |
| `plane(1.5)+greedy(0.2)` | 10,289 | 0.50 s | 0.920 m | 1.543 m | 0.202 m | 517 | 0 | 6,841 | 0.019 m | 1.061 m | 1.950 m |
| `plane(1.5)+gridtin(0.2)` | 29,109 | 0.52 s | 1.017 m | 1.693 m | 0.233 m | 517 | 0 | 8,232 | 0.009 m | 1.142 m | 1.866 m |
| `dualcontour(rms=0.15)` | 30,527 | 0.79 s | 0.694 m | 1.390 m | 0.145 m | 282 | 0 | 5,289 | **0.006 m** | 1.015 m | 1.824 m |
| `dualcontour(rms=0.2)` | 26,249 | 0.66 s | 0.698 m | 1.407 m | 0.146 m | 282 | 0 | 5,415 | 0.006 m | 1.006 m | 1.819 m |
| `dualcontour(rms=0.4)` | 13,847 | 0.49 s | 0.777 m | 1.945 m | 0.175 m | 282 | 0 | 7,211 | 0.008 m | 0.941 m | 1.996 m |
| `dualcontour(rms=0.8)` | 9,911 | 0.38 s | 0.879 m | 2.455 m | 0.205 m | 282 | 0 | 8,445 | 0.009 m | 0.977 m | 2.656 m |
| `scattered(0.2)` | **8,678** | **0.13 s** | **0.145 m** | **0.200 m** | **0.035 m** | **0** | **0** | **0** | 0.011 m | 0.525 m | 1.853 m |
| `scattered(0.4)` | 5,582 | 0.12 s | 0.301 m | 0.400 m | 0.074 m | 0 | 0 | 0 | 0.014 m | **0.476 m** | 1.853 m |

Against the **true surface** on the 500 m pit, `TerrainScatteredTIN` is roughly **2× better at `p99`** (`0.476–0.525 m` vs `0.941–1.015 m`) with **2.5–5.5× fewer triangles**. `TerrainDualContouring` wins at the median (`p50 = 0.006–0.008 m` vs `0.011–0.014 m`) because it averages noise. Setting `MaxError` **below the noise floor** makes the result both larger and worse against the true surface (`0.2` gives `true p99 = 0.525 m` at `8,678` tris, whereas `0.4` gives `0.476 m` at `5,582` tris).

### Benched pit 1000 m / 1 m (1M, UTM): 1000×1000 grid, 1,000,000 pts, noise = 0.06 m, eps = 0.2 m

| Method | Triangles | Time | `p99` | `max` | `rmse` | `miss` | `flip` | `viol` |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| `mean+greedy(0.2)` | 205,872 | 8.59 s | 0.724 m | 1.634 m | 0.152 m | 2,049 | 0 | 88,590 |
| `plane(1.5)+greedy(0.2)` | 28,130 | 4.38 s | 0.358 m | 0.935 m | 0.074 m | 2,049 | 0 | 27,228 |
| `dualcontour(rms=0.15)` | 148,082 | 6.42 s | 0.265 m | 0.812 m | 0.052 m | 1,122 | 0 | 17,701 |
| `scattered(0.2)` | **24,454** | **3.01 s** | **0.131 m** | **0.200 m** | **0.037 m** | **0** | **0** | **0** |
| `scattered(0.4)` | 11,588 | 2.72 s | 0.262 m | 0.400 m | 0.066 m | 0 | 0 | 0 |

## Breaklines, outline and holes (#3844)

Command: `--lines`. Benched pit 1000 m, 1,000,000 points, `MaxError` 0.2 m, .NET `10.0.16`, 4 cores, best of 3. The lines are the crests and toes of the 10 benches. "true" compares the result with the true pit at 60,000 places that are no input points.

| Run | Line vertices | Time | Factor | Triangles | true `p50` | true `p99` | true `max` |
|---|---:|---:|---:|---:|---:|---:|---:|
| no lines | 0 | 1.34 s | 1.00 | 24,454 | 0.015 m | 0.147 m | 0.665 m |
| lines, 5 m, not compared (`CheckLineHeights = false`) | 7,693 | 0.61 s | 0.46 | 15,384 | 0.000 m | 0.025 m | 0.036 m |
| lines, 5 m | 7,693 | 1.52 s | 1.14 | 15,384 | 0.000 m | 0.025 m | 0.036 m |
| lines, 5 m, outline and hole | 7,693 | 1.56 s | 1.17 | 13,301 | 0.000 m | 0.026 m | 0.153 m |
| lines, 0.2 m, not compared | 191,667 | 4.94 s | 3.69 | 383,332 | 0.000 m | 0.020 m | 0.027 m |

With the lines the largest error against the true pit falls from 0.665 m to 0.036 m, with 37 % fewer triangles. `LinesAgree` is false here although the lines are exact: the surface of the points alone cuts the crests off, and the comparison reports that.

Real ground points (8 USGS 3DEP patches, public domain: city, farmland, forest, canyon; 52,837 to 821,959 points; downloaded temporarily). Lines were derived from the points, because no surveyed lines were available. Factors are against the same run without lines and rings, for lines on 4 of the patches and for the outline on 6:

| Run | Expected | Measured |
|---|---:|---:|
| lines, not compared | 1.0 to 1.3 | 0.7 to 1.0 |
| lines, compared | 2.0 to 2.4 | 1.2 to 1.8 |
| outline and 3 holes | 1.0 to 1.3 | 0.9 to 1.3 |
| outline, 3 holes and lines, compared | 2.0 to 2.4 | 1.2 to 1.9 |

The comparison costs less than a second run because both share the loaded and sorted points.

The border of an outline with a hole stays within 0.20 m of the surface without rings on all 8 patches. Straight edges between the ring's corners would be up to 89 m off (canyon).

## Real Laser-Scan Tiles (USGS 3DEP LPC, US Public Domain)

Downloaded temporarily and never committed. Source: USGS 3DEP Lidar Point Cloud (`UT_Central_QL2_2018_LAS_2019`, Bingham Canyon open-pit mine, mm coordinates, US Public Domain — tiles `12TVK0085`, `12TVK0086`, `12TVK0088`). Ground tiles use ASPRS class `2`; the unfiltered sample keeps every 5th point (first `1,000,000`) of `12TVK0085`.

| Tile | Points | Method | Triangles | Time | `p99` | `max` | `rmse` | `miss` | `viol` | `ok` / `rawOk` | `dup` / `spread` |
|---|---:|---|---:|---:|---:|---:|---:|---:|---:|---|---|
| `12TVK0085` (ground) | 1,838,021 | `dualcontour(rms=0.15)` | 388,806 | 18.99 s | 0.336 m | 8.606 m | 0.103 m | 1,716 | 83,349 | — | — |
| `12TVK0085` (ground) | 1,838,021 | `scattered(0.2)` | 426,541 | 9.48 s | 0.182 m | 0.667 m | 0.070 m | 0 | 9 | `true` / **`false`** | 627 / 1.130 m |
| `12TVK0085` (ground) | 1,838,021 | `scattered(0.4)` | 165,881 | 7.72 s | 0.346 m | 0.670 m | 0.134 m | 0 | 5 | `true` / **`false`** | 627 / 1.130 m |
| `12TVK0086` (ground) | 2,062,717 | `dualcontour(rms=0.15)` | 383,817 | 15.14 s | 0.305 m | 2.715 m | 0.093 m | 2,167 | 71,768 | — | — |
| `12TVK0086` (ground) | 2,062,717 | `scattered(0.2)` | 380,979 | 9.45 s | 0.181 m | 0.200 m | 0.070 m | 0 | 0 | `true` / `true` | 166 / 0.050 m |
| `12TVK0086` (ground) | 2,062,717 | `scattered(0.4)` | 139,085 | 6.76 s | 0.340 m | 0.400 m | 0.132 m | 0 | 0 | `true` / `true` | 166 / 0.050 m |
| `12TVK0088` (ground) | 1,832,933 | `dualcontour(rms=0.15)` | 325,681 | 14.72 s | 0.250 m | 1.239 m | 0.082 m | 1,895 | 50,133 | — | — |
| `12TVK0088` (ground) | 1,832,933 | `scattered(0.2)` | 351,907 | 7.76 s | 0.183 m | 0.200 m | 0.071 m | 0 | 0 | `true` / `true` | 271 / 0.320 m |
| `12TVK0088` (ground) | 1,832,933 | `scattered(0.4)` | 104,277 | 7.52 s | 0.342 m | 0.438 m | 0.135 m | 0 | 2 | `true` / **`false`** | 271 / 0.320 m |
| `12TVK0085` (unfiltered) | 1,000,000 | `dualcontour(rms=0.15)` | 853,829 | 26.84 s | 4.599 m | 64.102 m | 1.179 m | 790 | 534,654 | — | — |
| `12TVK0085` (unfiltered) | 1,000,000 | `scattered(0.2)` | 1,248,528 | 9.68 s | 0.185 m | 4.650 m | 0.059 m | 0 | 217 | `true` / **`false`** | 1,107 / 9.300 m |
| `12TVK0085` (unfiltered) | 1,000,000 | `scattered(0.4)` | 1,029,697 | 7.42 s | 0.369 m | 4.650 m | 0.117 m | 0 | 180 | `true` / **`false`** | 1,107 / 9.300 m |

All real tiles had `flip = 0` and `miss = 0` for `TerrainScatteredTIN`. Real mm-precision ground returns contain exact `(x, y)` duplicates with different heights (up to `1.13 m` on `12TVK0085`, `0.32 m` on `12TVK0088`, and `9.30 m` unfiltered): `RawMaxErrorMet` flags true raw-bound failures honestly (and stays `true` on `12TVK0086` at `eps = 0.2`, where every duplicate truly meets `0.2`), while `MaxErrorMet` certifies one representative height per unique `(x, y)` position.

## Noisy / Adversarial Performance (Before vs After Optimization)

Profiled on `1M` / `2M` points (`324000+i, 5642000+j`, `noise = 2.0 m`, `MaxError = 0.2 m`) and `100k` circle (`50,000` hull + `50,000` inner):

| Case | Round 1 | Indexed heap + bulk | + Hilbert order | Output vs Round 1 |
|---|---:|---:|---:|---|
| `1M smooth, noise=0.06, eps=0.2` (`129,909` tris) | 10.67 s | 8.24 s | **4.89 s** | Same except ties in large fans |
| `250k noise=2.0, eps=0.2` (`480,199` tris) | 6.42 s | 3.34 s | **2.15 s** (8.95 µs/ins) | Same except ties in large fans |
| `1M noise=2.0, eps=0.2` (`1,920,065` tris) | 22.77 s | 17.25 s | **14.25 s** (14.84 µs/ins) | Same except ties in large fans |
| `2M noise=2.0, eps=0.2` (`3,838,927` tris) | — | — | **28.02 s** (14.60 µs/ins) | Expected 28.48 s (0.98× linear) |
| `100k circle + inner, eps=0.2` (`143,972` tris) | 22.43 s (gap ~21.3 s) | 0.92 s (gap 193 ms) | **0.88 s** (gap 192 ms) | Same except ties in large fans |

All counts (`tris`, `hull`, `ins`) match across rounds; per the independent review, output meshes are the same except for ties in large fans (`> 64` dirty triangles with points directly on fan edges).

Post-Hilbert phase profile (`1M noise=2.0`, `960,014` inserted, instrumented run):

| Phase | Pre-Hilbert (prof2) | Post-Hilbert (prof3) | Factor |
|---|---:|---:|---:|
| Total (instrumented) | 25.82 s | **15.51 s** | 1.66× |
| `pre` (incl. `hilb = 0.75 s`) | 1.36 s | 1.61 s | 0.85× |
| `heap` (`Pop`) | 0.79 s | **0.59 s** | 1.33× |
| `ins` (`InsertPointLocated`) | 5.75 s | **2.59 s** | 2.22× |
| `drain` | 2.30 s | **1.06 s** | 2.18× |
| `prep` (`PrepareDirtyCache`) | 1.22 s | **0.93 s** | 1.31× |
| `assign` (`AssignToDirty`) | 2.53 s | 2.42 s | 1.05× |
| `eval` (`AddPointAndEvaluateCached`) | 3.79 s | **2.32 s** | 1.63× |
| `push` | 0.34 s | **0.25 s** | 1.34× |
| `mesh` (edge arrays, dummy `DMesh3`) | 3.05 s | **1.03 s** | 2.97× |

Root causes fixed: lazy max-heap (`61%` stale pops, 4 Gen-2 GCs, redundant `ExceedsMaxError` on pop) replaced by an indexed binary max-heap and packed `TriSlot`; `DMesh3.AppendTriangle` replaced by `DMesh3.FromEdgeStructure`; quadratic `LocatePointFrom` walk on large cavities (`nd > 64`) replaced by an exact `O(log deg)` CCW star-fan locator; x-major memory order replaced by a `2^k`-scale-invariant 16-bit Hilbert curve (ties broken by pre-Hilbert lexicographic rank); work-based `CancelF` polling added in inner loops.

## Weakest points

- Real NRW `3dm_l_las` tiles remain unmeasured here (`opengeodata.nrw.de` is unreachable from this VM); the three real tiles measured above are USGS 3DEP `LPC` (same open-pit/UTM terrain class, US Public Domain).
- With point noise or outliers larger than `MaxError`, the exact `L_inf` guarantee inserts almost every point (set `MaxVertices` or filter ground returns first; `MaxError` below noise makes the output both larger and worse against the true surface).
- On `12TVK0085` unfiltered, `1.25M` triangles are still produced at `eps = 0.2` without `MaxVertices`.
- All three real tiles measured locally are from one USGS project (`UT_Central_QL2_2018_LAS_2019`); broader city/farmland/forest tiles were measured in the PR #3800 re-review.
