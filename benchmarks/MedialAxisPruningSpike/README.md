# Medial Axis Pruning Spike

Research benchmark evaluating carried-volume / Kirchhoff flow pruning against branch length, `lambda`-MA, `theta`-SMA, and the existing `MeshWallThickness.InscribedSphere` baseline for [MEDIAL_AXIS_PRUNING_2026-12.md](https://github.com/HarmenGrosseDeters/geometry3Sharp/blob/f30fc4b172493fbbe0a9ee4e6cbbd556a96aa0eb/docs/internal/research/MEDIAL_AXIS_PRUNING_2026-12.md) ([issue #2782](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/2782)).

**Verdict:** stopped, cause understood: Round 4 coverage+gap-guarded carried-flow (`CarriedFlowGuarded`) eliminates thin-wall collapse (`0/30` GSO-30, `0/50` Thingi50; `985343/1505021/1601406` fixed, `128344` recovered), preserves homology (`0.0%` vs `RawVoronoi`), passes real-scan remesh stability (`0.0%` med drift), and clears `<= 3x` runtime on real GSO scans (`2.96x` med, max `8.94 s`), but fails matched-coverage branch reduction vs the fine `0.5x`-step `LengthPrune` oracle on real physical scans (`gm = 1.270 [1.049, 1.600]`, multi-branch `1.272 [0.917, 1.861]`; unguarded `0.749 [0.538, 1.014]` with `3/30` collapses) and noisy Thingi50 (`gm = 1.040 [0.958, 1.128]`).

## Usage

```sh
dotnet build benchmarks/MedialAxisPruningSpike -c Release
dotnet run --project benchmarks/MedialAxisPruningSpike -c Release -- --self-test --mutants --canaries
dotnet run --project benchmarks/MedialAxisPruningSpike -c Release -- --self-test-sb --mutants-sb --canaries-sb
```

To fetch and run the `30`-model Google Scanned Objects real physical scan subset (`seed = 20261217`) and the `50`-model Thingi10K closed manifold subset (`seed = 20261214`) strictly into external temporary directories:

```sh
python3 benchmarks/MedialAxisPruningSpike/fetch_gso_scans.py --out-dir <gso-dir> --count 30 --seed 20261217
dotnet run --project benchmarks/MedialAxisPruningSpike -c Release -- --canaries-sb --gso-sb <gso-dir>/meshes --limit 30 --csv benchmarks/MedialAxisPruningSpike/results/gso30_sb_results.csv --summary-md benchmarks/MedialAxisPruningSpike/results/gso30_sb_summary.md

python3 benchmarks/MedialAxisPruningSpike/fetch_thingi_subset.py --out-dir <thingi-dir> --count 50 --seed 20261214
dotnet run --project benchmarks/MedialAxisPruningSpike -c Release -- --thingi <thingi-dir>/meshes --limit 50 --csv benchmarks/MedialAxisPruningSpike/results/thingi50_results.csv
dotnet run --project benchmarks/MedialAxisPruningSpike -c Release -- --thingi-sb <thingi-dir>/meshes --limit 50 --csv benchmarks/MedialAxisPruningSpike/results/thingi50_sb_results.csv
dotnet run --project benchmarks/MedialAxisPruningSpike -c Release -- --canaries-sb --thingi-r4-ab <thingi-dir>/meshes --limit 50 --csv benchmarks/MedialAxisPruningSpike/results/thingi50_r4_ab_results.csv --summary-md benchmarks/MedialAxisPruningSpike/results/thingi50_r4_ab_summary.md
```

Large runs can be batched deterministically via `--skip <n> --limit <k> --append`, then aggregated with canaries via:

```sh
dotnet run --project benchmarks/MedialAxisPruningSpike -c Release -- --canaries --canary-csv benchmarks/MedialAxisPruningSpike/results/canary_results.csv --summarize-csv benchmarks/MedialAxisPruningSpike/results/thingi50_results.csv --summary-md benchmarks/MedialAxisPruningSpike/results/thingi50_summary.md
dotnet run --project benchmarks/MedialAxisPruningSpike -c Release -- --canaries-sb --canary-csv benchmarks/MedialAxisPruningSpike/results/canary_sb_results.csv --summarize-csv-sb benchmarks/MedialAxisPruningSpike/results/thingi50_sb_results.csv --summary-md benchmarks/MedialAxisPruningSpike/results/thingi50_sb_summary.md
dotnet run --project benchmarks/MedialAxisPruningSpike -c Release -- --canaries-sb --canary-csv benchmarks/MedialAxisPruningSpike/results/canaries_r4_sb.csv --summarize-gso-sb benchmarks/MedialAxisPruningSpike/results/gso30_sb_results.csv --summary-md benchmarks/MedialAxisPruningSpike/results/gso30_sb_summary.md
dotnet run --project benchmarks/MedialAxisPruningSpike -c Release -- --canaries-sb --summarize-thingi-r4-ab benchmarks/MedialAxisPruningSpike/results/thingi50_r4_ab_results.csv --summary-md benchmarks/MedialAxisPruningSpike/results/thingi50_r4_ab_summary.md
dotnet run --project benchmarks/MedialAxisPruningSpike -c Release -- --diagnose-r3 <thingi-dir>/meshes --out benchmarks/MedialAxisPruningSpike/results/r3_failure_diagnosis.txt
```

Committed result artifacts under `results/`:

- `results/canary_results.csv`, `results/canary_sb_results.csv`, & `results/canaries_r4_sb.csv`: procedural canary suites across Rounds 2–4 (Round 4 adds `canary_thin_walled_shell`, correlated `scan_wave` on `canary_y_junction_tube`, `CarriedFlowGuarded`/`CarriedFlowGuarded1x`, and `0.5x`-step `LengthPrune`; `1,066` rows).
- `results/gso30_sb_results.csv` & `results/gso30_sb_summary.md`: Round 4 primary real-scan evaluation (`30` Google Scanned Objects real physical scans x `4` variants `raw_scan`/`smooth_ref`/`iso1x`/`iso2x` x `26` methods, `3,120` data rows, `0` timeouts, `5x` shuffled `rule_ms`, `10,000`-resample oracle bootstrap).
- `results/thingi50_r4_ab_results.csv` & `results/thingi50_r4_ab_summary.md`: Round 4 `Thingi50` A/B & coverage-guard regression (`50` models including fixed `128344` and guarded `985343/1505021/1601406`, `5,200` data rows, `0` timeouts).
- `results/thingi50_results.csv`, `results/thingi50_sb_results.csv`, `results/thingi50_summary.md`, & `results/thingi50_sb_summary.md`: Round 2 Delaunay dual and Round 3 sphere-shrinking Thingi50 baselines (`3,600` data rows each, `0` timeouts).
- `results/r3_failure_diagnosis.txt`: Round 3 diagnosis of the 3 worst CAD `iso1x -> iso2x` `RawVoronoi` drift models (`118916`, `1501547`, `985343`) and lost loop `L1` in model `89518`.
- `results/z3_summary.txt`: Z3 `4.15.4` verification summary (`42/42` flow obligations, `16/16` frame-tie obligations).
