# VolumetricUntanglerBenchmark

Reproducible benchmark harness for `gs.VolumetricMeshUntangler`, `gs.HexMeshQuality`, and `gs.TetMeshQuality`.
Every run prints `Commit`, `AssemblyVersion`, `CPU`, and `Runtime` so results are tied to an exact revision.
No mesh files are committed; external corpora live outside the repository.

## Build & Run

```bash
dotnet build benchmarks/VolumetricUntanglerBenchmark/VolumetricUntanglerBenchmark.csproj -c Release
dotnet run --project benchmarks/VolumetricUntanglerBenchmark/VolumetricUntanglerBenchmark.csproj -c Release --no-build -- --canaries
dotnet run --project benchmarks/VolumetricUntanglerBenchmark/VolumetricUntanglerBenchmark.csproj -c Release --no-build -- --scaling
```

Real-data corpora (using the external cache from `benchmarks/HexMeshSpike/fetch_data.py`: HexMe Zenodo `6642020`, and 100 seeded clean Thingi10K meshes from `benchmarks/BooleanComparison/thingi-pairs/clean_models.csv`, seed `42`):

```bash
dotnet run --project benchmarks/VolumetricUntanglerBenchmark/VolumetricUntanglerBenchmark.csproj -c Release --no-build -- --hexme-tet ~/.cache/g3_hex_spike --out hexme_tet.csv
dotnet run --project benchmarks/VolumetricUntanglerBenchmark/VolumetricUntanglerBenchmark.csproj -c Release --no-build -- --thingi-tet ~/.cache/g3_hex_spike --out thingi_tet.csv
dotnet run --project benchmarks/VolumetricUntanglerBenchmark/VolumetricUntanglerBenchmark.csproj -c Release --no-build -- --hex-dir <dir-of-vtk-hex-meshes> --out hex.csv
```

All corpus commands accept `--skip N` and `--limit M` and flush each CSV row immediately.
Default untangler parameters match the library defaults (`MaxStages = 16`, `SweepsPerStage = 6`, `PolishSweeps = 4`, `ShapeWeight = 0.85`, `EnableParallel = true`), with a `30.0 s` wall-time cap via `CancelF`.

## Modes

- `--canaries`: `canary-tet-cube-n4`, `canary-hex-cube-n4`, and `canary-hex-cube-clean`. Exits non-zero on any failure.
- `--scaling`: warmed-up sequential Release timings (median of 3 runs after 1 warmup), serial vs parallel, exact bit-identity, and exact oracle check on `4³`–`16³` Kuhn tet grids and `4³`–`12³` hex grids.
- `--hexme-tet <cacheDir>`: all HexMe `c`-variant ASCII VTK `VTK_TETRA` meshes, positively oriented, interior vertices displaced by `1.5 × localMinEdge` (`seed 42`), untangled with `RestVertices = rest.Vertices`.
- `--thingi-tet <cacheDir>`: Thingi10K surfaces tetrahedralized with `MeshTetrahedralization` (`TargetEdgeLength = diag / 15`, `RelativeAlpha = 8`, `RelativeOffset = 200`, `30.0 s` prep cap), interior vertices displaced by `1.5 × localMinEdge` (`seed 42`), untangled with `RestVertices = rest.Vertices`.
- `--hex-dir <dir>`: ASCII VTK `VTK_HEXAHEDRON` (`CELL_TYPES == 12`) meshes, interior vertices displaced by `1.2 × localMinEdge` (`seed 42`), untangled with `RestVertices = null` (ideal-cube reference).
- `--runner-canaries [--out <csv>]`: runs the 6 pre-registered procedural canaries (`#3092`) with `2^k` and `serial == parallel` bit-identity checks into the 28-column runner CSV schema. Exits `0` iff all 4 known-pass canaries succeed and all 6 report zero silent exact-oracle failures, zero invariance failures, and zero boundary drift.
- `--single-mesh <file> --id <id> [--tracks 1a,1b,2] [--inv-limit N] [--inv-state <file>] [--out-1a <csv>] [--out-1b <csv>] [--out-2 <csv>]`: runs one surface mesh through the benchmark-only `OctreeDualGenerator` (`EnableFitting = false`, MIT `cinolib` inward pillowing) and evaluates Tracks `1A` (`natural-raw-pillow`), `1B` (`natural-projected` with 2D boundary fold-over diagnostics), and `2` (`perturbed-real-hex`), appending to the requested CSVs for `.github/workflows/hex-untangler-realdata.yml`.

## Recorded Results (PR `#3109`, `1c91b40`, `4` vCPUs, `.NET 10.0.15`, `Release`)

### Structured Scaling (`--scaling`)

| Grid | Elements | Free Vtx | Invalid (Before → After) | Stg / Swp | Serial (ms) | Parallel (ms) | Speedup | Bit-Identical | MinSJ |
|---|---:|---:|---:|---:|---:|---:|---:|---|---:|
| Tet `4×4×4` | 384 | 27 | `91 → 0` | `1 / 10` | `11.7` | `11.7` | `1.00×` | `True` | — |
| Tet `8×8×8` | 3,072 | 343 | `1,120 → 0` | `4 / 28` | `90.6` | `63.3` | `1.43×` | `True` | — |
| Tet `12×12×12` | 10,368 | 1,331 | `4,285 → 0` | `10 / 64` | `799.5` | `238.0` | `3.36×` | `True` | — |
| Tet `16×16×16` | 24,576 | 3,375 | `10,655 → 0` | `9 / 58` | `1,824.3` | `532.1` | `3.43×` | `True` | — |
| Hex `4×4×4` | 64 | 27 | `42 → 0` | `2 / 16` | `9.9` | `9.3` | `1.06×` | `True` | `0.9080` |
| Hex `8×8×8` | 512 | 343 | `432 → 0` | `2 / 16` | `86.3` | `44.1` | `1.96×` | `True` | `0.5083` |
| Hex `12×12×12` | 1,728 | 1,331 | `1,539 → 0` | `2 / 16` | `324.6` | `106.1` | `3.06×` | `True` | `0.5704` |

### Real-CAD Pre-Registered Run (PR `#3109`, `30.0 s` cap)

| Corpus | Resolvable / Total | Success | Skipped | Invalid (Before → After) | Oracle / Bnd Exact | Median / p95 / Max (s) |
|---|---:|---:|---:|---:|---|---|
| HexMe tet (`<= 250k`) | `56 / 57` | `56/56` (`100.0%`) | `1` (`n13_acute_line`, 0 interior) | `266,160 → 0` | `56/56` / `56/56` | `0.054` / `0.888` / `2.578` |
| HexMe tet (`> 250k`, up to `1.83M`) | `6 / 6` | `6/6` (`100.0%`) | `0` | `1,723,227 → 0` | `6/6` / `6/6` | `8.017` / `24.474` / `25.001` |
| Stage 0 hex (HexMe `58` + Thingi10K `85`) | `115 / 143` | **`115/115` (`100.0%`)** | **`28` dropped invalid rest meshes*** | `1,443,505 → 0` | `115/115` / `115/115` | `0.918` / `3.070` / `10.026` |
| Thingi10K tet (`100` CAD) | `100 / 100` | `100/100` (`100.0%`) | `0` | `66,297 → 0` | `100/100` / `100/100` | `0.026` / `0.109` / `0.158` |

\*`115/115` resolvable (`51/51` HexMe + `64/64` Thingi10K); `28/143` (`19.6%`) Stage 0 hex meshes (`7` HexMe + `21` Thingi10K) were excluded as `SkippedSource` because `gs.HexMeshQuality.NotValidReason` rejected their rest mesh under the fixed-diagonal 5-tet volume check (the pre-registration required `NotValidReason == null`).
