# FlatNearestBenchmark (#3369)

Measured experiment testing whether flat contiguous box and leaf-ordered triangle corner arrays speed up `DMeshAABBTree3.FindNearestTriangle` (and two whole-run callers: `MeshOffset` and `Remesher` projection) without changing `DMesh3` or `DistPoint3Triangle3`.

## Usage

Supply a temporary directory outside the repository containing `selection.csv` and `meshes/` downloaded from Thingi10K (deleted after the run; no mesh files are committed):

```bash
dotnet run -c Release --project benchmarks/FlatNearestBenchmark -- profile <thingi-dir> 4000 5
dotnet run -c Release --project benchmarks/FlatNearestBenchmark -- bench <thingi-dir> 4000 5
dotnet run -c Release --project benchmarks/FlatNearestBenchmark -- lazy-short <thingi-dir> 4000 5
dotnet run -c Release --project benchmarks/FlatNearestBenchmark -- users-offset <thingi-dir> 0 5 0.05 serial 0 10
dotnet run -c Release --project benchmarks/FlatNearestBenchmark -- users-offset <thingi-dir> 0 5 0.05 parallel 0,1,2,5,6
dotnet run -c Release --project benchmarks/FlatNearestBenchmark -- users-remesh <thingi-dir> 0 5 0 10
dotnet run -c Release --project benchmarks/FlatNearestBenchmark -- users-remesh-inline <thingi-dir> 0 5 0,1,2
```

## Measured Results (`perf-g7-flat-nearest`, base `270c28cf`)

Machine: Linux x86-64, 4-core Intel Xeon @ 2.00 GHz (38.5 MB L3), .NET 10, Release. Sample: 10 distinct Thingi10K models (deduplicated by `Thing ID`, seed `20261227`, stratified across 10k–1M faces: `1207666`, `1432740`, `95663`, `1458678`, `678267`, `368147`, `56630`, `789794`, `308214`, `147463`).

### Step 1 — Profile Breakdown (30 model x distribution cases, 1T)

- Boxes + tree walk: **53.4%** median (range 41.1%–72.0%)
- Triangle reads (`GetTriVertices`): **17.7%** median (range 6.0%–28.3%; 21%–28% on 183k–404k models)
- `boxes + read` combined: **72.7%** warm median, **74.1%** cold median (gate: >= 20%)
- Distance formula alone (`dist_only`): **22.2%** median; upper bound `1 - dist/total` = **78.2%**

### Step 3 — Bare Query & Build/Memory (10 models, 5 interleaved rounds, 120,000 queries bit-identical)

| Metric | Median (`OLD -> NEW`) | Range / Detail | `OLD -> OLD` Control |
|---|---|---|---|
| 1T warm (`Q=4000`) | **-36.3%** | -52.2% to -27.3% | +0.6% |
| 1T cold (`Q=512`, 80 MB L3 flush) | **-36.3%** | -45.0% to -26.4% | +1.1% |
| 2T warm (`Q=4000`, half machine) | **-36.1%** | -45.1% to -26.9% | +0.9% |
| 2T cold (`Q=512`, 80 MB L3 flush) | **-33.9%** | -44.0% to -17.6% | +0.7% |
| Flat copy time / `Build()` | **44.9%** | 1.9–46.9 ms (12%–61% of `Build()`) | — |
| Flat memory | **129.4 B/tri** | 1.29–49.59 MB (56 B/box + 80 B/tri) | — |
| Payoff queries (1T warm) | **5,669** near / **1,426** inside / **900** far | 365–15,168 near | — |

### Step 4 — Real Users & Lazy Query-Count Gate (`256 + N / 32`, non-blocking `Monitor.TryEnter`)

| Caller | Median (`OLD -> NEW`) | Range | `OLD -> OLD` Control |
|---|---|---|---|
| `MeshOffset` (`d=+0.05*diag`, parallel, 5 `Success` models, lazy gate) | **-25.0%** | -36.3% to -22.0% | -0.6% |
| `MeshOffset` (5 `InvalidInput` early-refusal models, serial, 9 rounds, lazy gate) | **0.0%** | -1.2% to +0.8% (`1458678`: **-0.9%**, was +5.6%) | -0.5% |
| Short runs (`Q = 1, 10, 50, 200`, 10 models, fresh tree, lazy gate) | **+1.2%** (`Q=200`) | `0 B` flat memory on all 10 models (`Q=1`: 8–26 us) | +2.5% |
| Multi-threaded lazy crossover (`2T`, `Q = max(40k, 5*thresh)`, 10 models) | **-26.5%** | -37.6% to +4.8% (1 build/tree, bit-equal) | +0.9% |
| `Remesher` (`AfterRefinement`, 10 models, default parallel proj) | **-3.65%** | -9.4% to +0.1% | +1.05% |
| `Remesher` (`Inline`, 3 models `0,1,2`) | **-13.8%** | -16.5% to -8.3% | -0.4% |

### Step 4 — `FindNearestHitTriangle`, `FindAllHitTriangles`, `SegmentParity` (`perf-g7-flat-step4`)

```bash
dotnet run -c Release --project benchmarks/FlatNearestBenchmark -- profile-step4 <thingi-dir> 2000 5
dotnet run -c Release --project benchmarks/FlatNearestBenchmark -- bench-step4 <thingi-dir> 2000 5
dotnet run -c Release --project benchmarks/FlatNearestBenchmark -- users-repair <thingi-dir> 0 5 parallel 0,1,2,3,4
dotnet run -c Release --project benchmarks/FlatNearestBenchmark -- users-repair <thingi-dir> 0 5 parallel 5,6,7,8,9
```

| Query / Caller | Profile `boxes+read` | Median (`OLD -> NEW`) | Range / Detail | `OLD -> OLD` Control |
|---|---:|---|---|---|
| `FindNearestHitTriangle` (1T / 2T) | **77.9%** (`kern=12.3%`) | **-35.4%** / **-34.9%** | -45.7% to -23.2% | +1.8% |
| `FindAllHitTriangles` (1T / 2T) | **76.2%** (`kern=14.5%`) | **-38.2%** / **-38.6%** | -49.6% to -27.6% | +1.0% |
| `SegmentParity` (1T / 2T) | **82.8%** (`kern=11.6%`) | **-38.8%** / **-37.8%** | -47.2% to -23.2% | +0.5% |
| `MeshRobustRepair` (damaged copy, 10 models, bit-equal) | — | **-0.25%** | -19.9% (`1432740`) to +5.0% (`368147`) | -1.1% |
