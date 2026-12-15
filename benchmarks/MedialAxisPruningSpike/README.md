# Medial Axis Pruning Spike

Research benchmark evaluating carried-volume / Kirchhoff flow pruning against branch length, `lambda`-MA, `theta`-SMA, and the existing `MeshWallThickness.InscribedSphere` baseline for [MEDIAL_AXIS_PRUNING_2026-12.md](../../docs/research/MEDIAL_AXIS_PRUNING_2026-12.md) ([issue #2782](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/2782)).

**Verdict:** Stopped; cause partly not understood (RawVoronoi CAD curvelet drift; rb1 != sb1 incl. id 89518).

## Usage

```sh
dotnet build benchmarks/MedialAxisPruningSpike -c Release
dotnet run --project benchmarks/MedialAxisPruningSpike -c Release -- --self-test --mutants --canaries
```

To fetch and run the 50-model Thingi10K closed manifold subset strictly into an external temp directory:

```sh
python3 benchmarks/MedialAxisPruningSpike/fetch_thingi_subset.py --out-dir <out-dir> --count 50 --seed 20261214
dotnet run --project benchmarks/MedialAxisPruningSpike -c Release -- --thingi <out-dir>/meshes --limit 50 --csv benchmarks/MedialAxisPruningSpike/results/thingi50_results.csv
```

Large runs can be batched deterministically via `--skip <n> --limit <k> --append`, then aggregated with canaries via:

```sh
dotnet run --project benchmarks/MedialAxisPruningSpike -c Release -- --canaries --canary-csv benchmarks/MedialAxisPruningSpike/results/canary_results.csv --summarize-csv benchmarks/MedialAxisPruningSpike/results/thingi50_results.csv --summary-md benchmarks/MedialAxisPruningSpike/results/thingi50_summary.md
```

Committed result artifacts under `results/`:

- `results/canary_results.csv`: all 9 procedural canaries x 4 variants (`clean`, `iso1x`, `iso2x`, `1% noisy`) x 18 methods.
- `results/thingi50_results.csv`: all 50 closed Thingi10K meshes x 4 variants x 18 methods (`3,600` data rows).
- `results/thingi50_summary.md`: aggregated runtime baselines, Pareto quality metrics, Betti homology break rates, and `SphereLuneVolume` diff census.
- `results/z3_summary.txt`: Z3 `4.15.4` verification summary (`42/42` flow obligations, `16/16` frame-tie obligations).
