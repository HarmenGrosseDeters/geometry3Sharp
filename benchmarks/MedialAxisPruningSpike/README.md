# Medial Axis Pruning Spike

Research benchmark evaluating carried-volume / Kirchhoff flow pruning against branch length, `lambda`-MA, `theta`-SMA, and the existing `MeshWallThickness.InscribedSphere` baseline for [MEDIAL_AXIS_PRUNING_2026-12.md](../../docs/research/MEDIAL_AXIS_PRUNING_2026-12.md) ([issue #2782](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/2782)).

**Verdict:** stopped, cause understood: extraction dominates runtime (~98 %); branch reduction holds on noisy input (0.47 vs LP5x) but not on clean input; coverage collapse on 985343/1505021/1601406 (per [GX counter-review](https://github.com/HarmenGrosseDeters/geometry3Sharp/pull/2786#issuecomment-7742863428); `89518` resolved; `0.0%` median `iso2x` drift). Re-openable lead: **carried-flow pruning on noisy input**, conditional on a faster medial extractor.

## Usage

```sh
dotnet build benchmarks/MedialAxisPruningSpike -c Release
dotnet run --project benchmarks/MedialAxisPruningSpike -c Release -- --self-test --mutants --canaries
dotnet run --project benchmarks/MedialAxisPruningSpike -c Release -- --self-test-sb --mutants-sb --canaries-sb
```

To fetch and run the 50-model Thingi10K closed manifold subset strictly into an external temp directory:

```sh
python3 benchmarks/MedialAxisPruningSpike/fetch_thingi_subset.py --out-dir <out-dir> --count 50 --seed 20261214
dotnet run --project benchmarks/MedialAxisPruningSpike -c Release -- --thingi <out-dir>/meshes --limit 50 --csv benchmarks/MedialAxisPruningSpike/results/thingi50_results.csv
dotnet run --project benchmarks/MedialAxisPruningSpike -c Release -- --thingi-sb <out-dir>/meshes --limit 50 --csv benchmarks/MedialAxisPruningSpike/results/thingi50_sb_results.csv
```

Large runs can be batched deterministically via `--skip <n> --limit <k> --append`, then aggregated with canaries via:

```sh
dotnet run --project benchmarks/MedialAxisPruningSpike -c Release -- --canaries --canary-csv benchmarks/MedialAxisPruningSpike/results/canary_results.csv --summarize-csv benchmarks/MedialAxisPruningSpike/results/thingi50_results.csv --summary-md benchmarks/MedialAxisPruningSpike/results/thingi50_summary.md
dotnet run --project benchmarks/MedialAxisPruningSpike -c Release -- --canaries-sb --canary-csv benchmarks/MedialAxisPruningSpike/results/canary_sb_results.csv --summarize-csv-sb benchmarks/MedialAxisPruningSpike/results/thingi50_sb_results.csv --summary-md benchmarks/MedialAxisPruningSpike/results/thingi50_sb_summary.md
dotnet run --project benchmarks/MedialAxisPruningSpike -c Release -- --diagnose-r3 <out-dir>/meshes --out benchmarks/MedialAxisPruningSpike/results/r3_failure_diagnosis.txt
```

Committed result artifacts under `results/`:

- `results/canary_results.csv` & `results/canary_sb_results.csv`: all 9 procedural canaries x 4 variants (`clean`, `iso1x`, `iso2x`, `1% noisy`) x 18 methods (Round 2 Delaunay dual and Round 3 sphere-shrinking).
- `results/thingi50_results.csv` & `results/thingi50_sb_results.csv`: all 50 closed Thingi10K meshes x 4 variants x 18 methods (`3,600` data rows each, `0` timeouts).
- `results/thingi50_summary.md` & `results/thingi50_sb_summary.md`: aggregated runtime baselines, Pareto quality metrics, Betti homology break rates, matched-coverage bootstrap analysis, and `SphereLuneVolume` diff census.
- `results/r3_failure_diagnosis.txt`: Round 3 diagnosis of the 3 worst CAD `iso1x -> iso2x` `RawVoronoi` drift models (`118916`, `1501547`, `985343`) and lost loop `L1` in model `89518`.
- `results/z3_summary.txt`: Z3 `4.15.4` verification summary (`42/42` flow obligations, `16/16` frame-tie obligations).
