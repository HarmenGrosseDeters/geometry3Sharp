# TerrainScatteredTinBench (#2973)

Compares `TerrainScatteredTIN` directly on scattered `(x, y, z)` points against:

- `TerrainGreedyTIN` (with `RemoveVertices = true`) on a cell-mean grid and on a local weighted least-squares plane-fit grid (`R = 1.5 * cell`),
- `TerrainGridTin` on the same two grids (for grids up to `250 x 250`),
- `TerrainDualContouring` (`Tolerance = 0.15`).

Every output mesh is checked by an independent exact `Orient2d` point-in-triangle oracle (with `BigInteger` exact plane-normal vertical error check near `eps` and linear-scan fallback on bin miss) measuring `p99`, `max`, `rmse`, `miss` (points outside mesh footprint), `flip` (non-CCW triangles), and `viol` (points exceeding `eps`).

## Running

Procedural suite (smooth terrain + benched pit up to 1M points, UTM 32N frame):

```bash
dotnet run --project benchmarks/TerrainScatteredTinBench -c Release
```

Real NRW laser-scan tile (`*.xyz.f64` from `benchmarks/TerrainBenchmark/fetch_data.py`, `dl-de/zero-2-0`, never committed):

```bash
dotnet run --project benchmarks/TerrainScatteredTinBench -c Release -- --xyz <tile.xyz.f64> --cell 1.0 --eps 0.2
```

## Results

Command: `dotnet run --project benchmarks/TerrainScatteredTinBench -c Release`
Environment: .NET `10.0.15`, Unix `6.18.65.0`, 2 cores.

### Smooth rolling (UTM): 128×128 grid, 16,384 pts, cell = 2 m, noise = 0.06 m, eps = 0.2 m

| Method | Triangles | Time | `p99` | `max` | `rmse` | `miss` | `flip` | `viol` |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| `mean+greedy(0.2)` | 10,655 | 0.94 s | 0.365 m | 0.513 m | 0.141 m | 264 | 0 | 2,485 |
| `mean+gridtin(0.2)` | 22,090 | 0.98 s | 0.331 m | 0.515 m | 0.123 m | 264 | 0 | 1,644 |
| `plane(1.5)+greedy(0.2)` | 1,583 | 0.07 s | 0.204 m | 0.503 m | 0.096 m | 264 | 0 | 201 |
| `plane(1.5)+gridtin(0.2)` | 2,569 | 0.08 s | 0.186 m | 0.232 m | 0.082 m | 264 | 0 | 64 |
| `dualcontour(tol=0.15)` | 3,806 | 0.74 s | 0.198 m | 0.296 m | 0.071 m | 154 | 0 | 150 |
| `scattered(0.2)` | **2,158** | **0.11 s** | **0.176 m** | **0.199 m** | 0.077 m | **0** | **0** | **0** |
| `scattered(0.4)` | 1,046 | 0.04 s | 0.356 m | 0.400 m | 0.159 m | 0 | 0 | 0 |

### Benched pit 256 m / 4 m (UTM): 64×64 grid, 4,096 pts, noise = 0.06 m, eps = 0.2 m

| Method | Triangles | Time | `p99` | `max` | `rmse` | `miss` | `flip` | `viol` |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| `mean+greedy(0.2)` | 1,424 | 0.03 s | 2.697 m | 4.748 m | 0.559 m | 126 | 0 | 580 |
| `mean+gridtin(0.2)` | 2,526 | 0.06 s | 2.706 m | 4.305 m | 0.575 m | 126 | 0 | 672 |
| `plane(1.5)+greedy(0.2)` | 1,718 | 0.06 s | 2.120 m | 2.820 m | 0.569 m | 126 | 0 | 967 |
| `plane(1.5)+gridtin(0.2)` | 3,188 | 0.06 s | 2.319 m | 3.085 m | 0.633 m | 126 | 0 | 1,098 |
| `dualcontour(tol=0.15)` | 4,240 | 0.23 s | 1.520 m | 2.118 m | 0.385 m | 74 | 0 | 827 |
| `scattered(0.2)` | **1,498** | **0.01 s** | **0.148 m** | **0.198 m** | **0.031 m** | **0** | **0** | **0** |
| `scattered(0.4)` | 1,250 | 0.01 s | 0.323 m | 0.399 m | 0.064 m | 0 | 0 | 0 |

### Benched pit 500 m / 2 m (UTM): 250×250 grid, 62,500 pts, noise = 0.06 m, eps = 0.2 m

| Method | Triangles | Time | `p99` | `max` | `rmse` | `miss` | `flip` | `viol` |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| `mean+greedy(0.2)` | 18,380 | 0.52 s | 1.417 m | 2.641 m | 0.306 m | 517 | 0 | 8,081 |
| `mean+gridtin(0.2)` | 30,314 | 0.50 s | 1.348 m | 2.449 m | 0.298 m | 517 | 0 | 8,749 |
| `plane(1.5)+greedy(0.2)` | 10,289 | 0.50 s | 0.920 m | 1.543 m | 0.202 m | 517 | 0 | 6,841 |
| `plane(1.5)+gridtin(0.2)` | 29,109 | 0.58 s | 1.017 m | 1.693 m | 0.233 m | 517 | 0 | 8,232 |
| `dualcontour(tol=0.15)` | 30,527 | 0.86 s | 0.694 m | 1.390 m | 0.145 m | 282 | 0 | 5,289 |
| `scattered(0.2)` | **8,678** | **0.14 s** | **0.145 m** | **0.200 m** | **0.035 m** | **0** | **0** | **0** |
| `scattered(0.4)` | 5,582 | 0.11 s | 0.301 m | 0.400 m | 0.074 m | 0 | 0 | 0 |

### Benched pit 1000 m / 1 m (1M, UTM): 1000×1000 grid, 1,000,000 pts, noise = 0.06 m, eps = 0.2 m

| Method | Triangles | Time | `p99` | `max` | `rmse` | `miss` | `flip` | `viol` |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| `mean+greedy(0.2)` | 205,872 | 8.68 s | 0.724 m | 1.634 m | 0.152 m | 2,049 | 0 | 88,590 |
| `plane(1.5)+greedy(0.2)` | 28,130 | 4.46 s | 0.358 m | 0.935 m | 0.074 m | 2,049 | 0 | 27,228 |
| `dualcontour(tol=0.15)` | 148,082 | 6.57 s | 0.265 m | 0.812 m | 0.052 m | 1,122 | 0 | 17,701 |
| `scattered(0.2)` | **24,454** | **3.11 s** | **0.131 m** | **0.200 m** | **0.037 m** | **0** | **0** | **0** |
| `scattered(0.4)` | 11,588 | 2.74 s | 0.262 m | 0.400 m | 0.066 m | 0 | 0 | 0 |

## Weakest points

- Real NRW laser-scan tiles (`3dm_l_las`, >= 3 tiles) have not yet been executed because `opengeodata.nrw.de` is unreachable from this sandbox VM.
- With point noise or outliers larger than `MaxError`, the exact `L_inf` guarantee inserts every violating point.
