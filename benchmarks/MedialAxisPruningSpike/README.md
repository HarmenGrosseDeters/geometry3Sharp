# Medial Axis Pruning Spike

Research benchmark evaluating carried-volume / Kirchhoff flow pruning against branch length, `lambda`-MA, `theta`-SMA, and the existing `MeshWallThickness.InscribedSphere` baseline for [MEDIAL_AXIS_PRUNING_2026-12.md](../../docs/research/MEDIAL_AXIS_PRUNING_2026-12.md) ([issue #2782](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/2782)).

## Usage

```sh
dotnet build benchmarks/MedialAxisPruningSpike -c Release
dotnet run --project benchmarks/MedialAxisPruningSpike -c Release -- --self-test --mutants --canaries
```

To fetch and run the 50-model Thingi10K closed manifold subset strictly into an external temp directory:

```sh
python3 benchmarks/MedialAxisPruningSpike/fetch_thingi_subset.py --out-dir <out-dir> --count 50 --seed 20261214
dotnet run --project benchmarks/MedialAxisPruningSpike -c Release -- --thingi <out-dir>/meshes --limit 50 --csv <csv-path>
```

Large runs can also be batched deterministically via `--skip <n> --limit <k>` and `--append`.
