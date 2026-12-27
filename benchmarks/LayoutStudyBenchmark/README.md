# LayoutStudyBenchmark (#4351)

Measurement harness for Issue #4351 ("Data layout and allocations: where the time goes"). It modifies **zero library files**: all library profiling runs against unmodified `geometry3Sharp`, and both throwaway `DVector<T>` prototypes (`PrototypeBlocks/` using `T[][]` and `PrototypeSingle/` using a single `T[]`) compile `geometry3Sharp` sources out-of-tree while substituting only `core/DVector.cs`.

## Usage

Supply a temporary directory outside the repository containing `selection.csv` and `meshes/` downloaded from Thingi10K (deleted after running; no mesh files are committed):

```bash
# Build all three isolated workers + harness
dotnet build benchmarks/LayoutStudyBenchmark/BaselineWorker/BaselineWorker.csproj -c Release
dotnet build benchmarks/LayoutStudyBenchmark/BlocksWorker/BlocksWorker.csproj -c Release
dotnet build benchmarks/LayoutStudyBenchmark/SingleWorker/SingleWorker.csproj -c Release
dotnet build benchmarks/LayoutStudyBenchmark/LayoutStudyBenchmark.csproj -c Release

# B.2: EventPipe 1 kHz CPU + GC/Allocation profile (unmodified library)
dotnet run --no-build -c Release --project benchmarks/LayoutStudyBenchmark -- profile <thingi-dir> all 2500

# B.3: Interleaved whole-run timing (Baseline vs Blocks T[][] vs Single T[] + OLD-vs-OLD control)
dotnet run --no-build -c Release --project benchmarks/LayoutStudyBenchmark -- dvec-bench <thingi-dir> all 5

# B.3: Isolated-process OS peak RSS (VmHWM) & allocated bytes
dotnet run --no-build -c Release --project benchmarks/LayoutStudyBenchmark -- dvec-rss <thingi-dir> all
```

An optional trailing comma-separated model-ID filter (`[modelFilter]`) splits large runs into shorter commands.

## Summary of Measured Results (`perf-g7-layout`)

Machine: Linux x86-64, 4-core Intel Xeon @ 2.00 GHz (38.5 MB L3), .NET 10, Release. Sample: the same 10 distinct Thingi10K models (`1207666`, `1432740`, `95663`, `1458678`, `678267`, `368147`, `56630`, `789794`, `308214`, `147463`; 10k–404k triangles).

### B.2 EventPipe 1 kHz Profile (Baseline Unmodified Library, 10-Model Medians)

| Feature | `DVector+DMesh` (non-inlined) | `yield return` (direct) | `Dict` / `HashSet` | `Alloc` / `GC` (+ `PollGC`) | `Real calc` | Alloc MB/iter (max on 404k) | Notable Hot Frames |
|---|---:|---:|---:|---:|---:|---:|---|
| `MeshRobustRepair` (10) | 4.6% | 3.0% | 1.8% (max 4.5%) | 1.4% (~3.3% w/ PollGC) | 88.4% | 353.6 (2,844) | `FastTriWinding.ComputeCoeffs` 10.8%, `Monitor.Enter` (`gParallel` `yield` lock) 5.1%, `SelfPairs` 4.5% |
| `SolidBooleanPipeline` (10) | 3.6% | 3.5% (max 6.2%) | 3.7% (max 6.7%) | 3.5% (~6.4% w/ PollGC) | 84.4% | 174.4 (1,480) | `SelfPairs` 9.6%, `EdgeTable.Build` 3.1%, `Buffer.Memmove` 2.1%, `Monitor.Enter` 1.9% |
| `MeshOffset` (`Success`, 5) | 0.1% | 0.2% | 0.5% | 0.6% | 98.9% | — | `DMeshAABBTree3.find_nearest_tri` 48.7%, `tree_traversal` 5.8%, `Monitor.Enter` 1.7% |
| `MeshOffset` (`All`, 10) | 0.4% | 0.9% | 1.4% (max 5.0%) | 2.2% | 93.8% | 161.5 (711) | `find_nearest_tri` + `SelfPairs` + `Dict/Hash` on early-refusal checks |
| `Remesher` (10) | 0.2% | 0.2% | 0.0% | 0.7% | 98.9% | 174.1 (1,134) | `ProcessEdge` 24.4%, `find_nearest_tri` 14.7%, `move_degrades` 8.3%, `Monitor.Enter@gParallel` **7.7%** |
| `Reducer` (10) | 1.7% | 1.8% | 0.0% | 1.0% | 95.8% | 33.5 (211) | `UpdateNeighbours` 10.7%, `collapse_creates_flip` 9.4%, `CollapseEdge` 9.1% |

### B.3 Throwaway `DVector<T>` Prototypes (10-Model Medians, 100% Bit-Equal)

| Workload | `Blocks T[][]` Time | `Single T[]` Time | `OLD-vs-OLD` Ctrl | `Blocks` `VmHWM` (max) | `Single` `VmHWM` (max) | `Single` Alloc |
|---|---:|---:|---:|---:|---:|---:|
| `Remesher` (10) | -3.8% | **-24.7%** (-29.6%..-19.5%) | +1.8% | -0.3% (+5.8%) | +19.9% (+57.7%) | +35.6% |
| `MeshOffset` (`Success`, 5) | **-6.2%** | **-19.0%** (-32.8%..-17.3%) | -1.5% | 0.0% (+1.7% all 10) | +16.5% (+56.8% all 10) | +10.4% |
| `MeshOffset` (`All`, 10) | -3.0% | **-12.7%** | -1.3% | 0.0% (+1.7%) | +16.5% (+56.8%) | +10.4% |
| `Reducer` (10) | -3.6% | **-18.7%** (-48.3%..-4.8%) | -0.9% | 0.0% (+9.5%) | +13.7% (+25.1%) | +17.0% |
| `MeshRobustRepair` (10) | -2.1% | **-13.0%** (-21.9%..-8.7%) | +0.6% | -0.2% (+11.6%) | +19.6% (+65.9%) | +16.6% |
| `SolidBooleanPipeline` (10) | -3.7% | **-9.2%** (-15.3%..-4.0%) | +0.3% | +0.1% (+15.2%) | +13.0% (+41.6%) | +3.0% |
| `MeshBuild: AppendBuild` (10) | +1.5% | **-16.7%** | -1.0% | +1.5% (+3.7%) | +20.0% (+39.0%) | +99.6% |
| `MeshBuild: Copy` / `CompactCopy` (10) | -1.0% / -7.2% | +82.9% / +159.5% (-54.5% / -67.0% on 404k) | — | — | — | — |

Full per-model breakdown and B.4 ranked recommendations are posted in Issue #4351.
