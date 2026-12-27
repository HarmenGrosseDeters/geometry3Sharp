# FlatNearestBenchmark (#3369)

Measured experiment testing whether a flat contiguous box array (`FlatNearestBox[]` + leaf-ordered `int[]` triangle IDs) speeds up `DMeshAABBTree3.FindNearestTriangle` (and whole-run callers `MeshOffset` and `Remesher` projection) without changing `DMesh3` or `DistPoint3Triangle3`.

## Usage

Supply a temporary directory outside the repository containing `selection.csv` and `meshes/` downloaded from Thingi10K (deleted after the run; no mesh files are committed):

```bash
dotnet run -c Release --project benchmarks/FlatNearestBenchmark -- profile <thingi-dir> 4000 5
dotnet run -c Release --project benchmarks/FlatNearestBenchmark -- bench <thingi-dir> 4000 5
dotnet run -c Release --project benchmarks/FlatNearestBenchmark -- lazy-short <thingi-dir> 4000 5
dotnet run -c Release --project benchmarks/FlatNearestBenchmark -- worst-case <thingi-dir> 4000 5
dotnet run -c Release --project benchmarks/FlatNearestBenchmark -- users-offset <thingi-dir> 0 5 0.05 serial 0 10
dotnet run -c Release --project benchmarks/FlatNearestBenchmark -- users-offset <thingi-dir> 0 5 0.05 parallel 0,1,2,5,6
dotnet run -c Release --project benchmarks/FlatNearestBenchmark -- users-remesh <thingi-dir> 0 5 0 10
dotnet run -c Release --project benchmarks/FlatNearestBenchmark -- users-remesh-inline <thingi-dir> 0 5 0,1,2
```

## Measured Results (`perf-g7-flat-nearest`, merged `origin/master` `08b45dd3`)

Machine: Linux x86-64, 4-core Intel Xeon @ 2.00 GHz (38.5 MB L3), .NET 10, Release. Sample: 10 distinct Thingi10K models (deduplicated by `Thing ID`, seed `20261227`, stratified across 10k–1M faces: `1207666`, `1432740`, `95663`, `1458678`, `678267`, `368147`, `56630`, `789794`, `308214`, `147463`).

### Step 1 — Profile Breakdown (30 model x distribution cases, 1T)

- Boxes + tree walk: **53.4%** median (range 41.1%–72.0%)
- Triangle reads (`GetTriVertices`): **17.7%** median (range 6.0%–28.3%; 21%–28% on 183k–404k models)
- `boxes + read` combined: **72.7%** warm median, **74.1%** cold median (gate: >= 20%)
- Distance formula alone (`dist_only`): **22.2%** median; upper bound `1 - dist/total` = **78.2%**

### Copy Layout & Threshold Selection (Boxes-Only vs Full, 1T vs MT Copy, `N/32` vs `N/8` vs `N/2`)

| Variant | Memory (B/tri) | Copy Time (ms / % of `Build`) | Bare 1T Warm (30 cells) | Worst-Case Stop-After-Copy (median / max) | `MeshOffset` (5 `Success`, parallel) |
|---|---:|---:|---:|---:|---:|
| Full (`boxes + tris`), 1T, `256 + N/32` | 129.4 | 8.9 ms (39.6%) | -36.0% (-43.2%..-25.2%) | +26.1% / **+37.3%** | **-28.3%** (ctrl -1.3%) |
| Full (`boxes + tris`), 1T, `256 + N/2` | 129.4 | 8.9 ms (39.6%) | -36.0% | +1.9% / **+7.0%** | — |
| Boxes-only (`boxes + int[]`), 1T, `256 + N/8` | 53.4 (-58.7%) | 4.6 ms (11.3%) | -23.8% (-32.6%..-10.4%) | +2.8% / **+7.6%** | — |
| Boxes-only (`boxes + int[]`), MT, `256 + N/2` | 53.4 (-58.7%) | 3.8 ms (12.3%) | -23.8% | +2.7% / **+6.1%** | — |
| **Boxes-only (`boxes + int[]`), 1T, `256 + N/2` (shipped)** | **53.4 (-58.7%)** | **4.6 ms (11.3%)** | **-23.8%** (1T cold -22.9%, 2T warm -24.1%, ctrl +0.4%) | **+0.9% / +3.2%** (5 rounds, ctrl -0.1%) | **-20.1%** (ctrl +0.2%; `1458678` refused -1.6%) |

Why **boxes-only 1T at `256 + N/2`** was chosen:

- Eliminating the 80 B/tri corner copy cuts flat memory by **58.7%** (`53.4 B/tri`, 0.54–20.32 MB) and cuts single-threaded copy time to **11.3% of `Build()`** (0.4–12.4 ms with `GC.AllocateUninitializedArray` + `stackalloc` DFS), while keeping **66%** of the bare query gain (`-23.8%` 1T warm, `-22.9%` 1T cold, `-24.1%` 2T warm, all bit-identical) and **71%** of `MeshOffset`'s whole-run gain (`-20.1%` vs `-28.3%`).
- Multi-threaded copy added `origOfSlot` allocation and threadpool wake-up jitter that worsened the worst-case bound (`+21.7%` at `N/8`, `+6.1%` at `N/2`), whereas single-threaded copy stays strictly below `+3.2%` across all 10 models when runs stop immediately after the copy triggers at `256 + N/2`.
- Short and early-refusal runs (`1458678`: `-1.6%`) allocate `0 B` of flat arrays.

### Step 3 — `FindTriangleWithin`, `FindNearestTriangleByClosestPoint`, `FindNearestVertex` (`perf-g7-flat-step3`)

```bash
dotnet run -c Release --project benchmarks/FlatNearestBenchmark -- profile-step3 <thingi-dir> 2000 5
dotnet run -c Release --project benchmarks/FlatNearestBenchmark -- bench-step3 <thingi-dir> 2000 5
dotnet run -c Release --project benchmarks/FlatNearestBenchmark -- users-hausdorff <thingi-dir> 0 5 1e-3
```

| Query / Caller | Profile `boxes+read` | Median (`OLD -> NEW`) | Range / Detail | `OLD -> OLD` Control |
|---|---:|---|---|---|
| `FindTriangleWithin` (1T / 2T) | **70.7%** (`dist=21.7%`) | **-24.1%** / **-23.8%** | -36.3% to +8.0% (180k bit-equal) | +0.9% |
| `FindNearestTriangleByClosestPoint` (1T / 2T) | **69.0%** (`dist=23.6%`) | **-21.4%** / **-20.6%** | -30.1% to -5.5% (180k bit-equal) | +0.6% |
| `FindNearestVertex` (1T / 2T) | **~91.7%** (`dist=8.3%`) | **-26.2%** / **-24.0%** | -36.5% to -9.3% (180k bit-equal) | +0.2% |
| `MeshHausdorffDistance` (`Symmetric`, `relTol=1e-3`, 10 models, `256+N/2`) | — | **+0.9%** | -13.5% to +7.5% (`V ~ N/2` crosses gate near end on low-subdiv meshes `56630`/`308214`; `N/4` gave `-6.3%` 10/10 faster but `+8.2%` worst-case) | +0.2% |
