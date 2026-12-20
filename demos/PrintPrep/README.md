# PrintPrep

An end-to-end 3D-print preparation **test harness** (not a product) on `geometry3Sharp`. It chains real library operations into a realistic preparation workflow to surface, minimize, and report reproducible library defects without modifying library code.

See [PREREGISTRATION.md](PREREGISTRATION.md) for the locked checks, tolerances, canaries, and Thingi10K sampling rules.

## Reports & Status

- **Stage 0:** Pre-registration manifest (`preregistration.json`), independent exact oracles (volume, slice area, 2D perimeter nesting/crossings, `2^k` bit identity), cube and hollow-sphere canaries, and oracle mutation tests — **pass**.
- **Stage 1:** [STAGE1_REPORT.md](STAGE1_REPORT.md) — 50 / 50 stratified Thingi10K models (`Load` → `MeshRobustRepair` → `MeshOffset` inward → `MeshPlaneCut`).
- **Stage 2:** [STAGE2_REPORT.md](STAGE2_REPORT.md) — same 50 models end-to-end (`Drain holes` → procedural `PolygonFont2d` embossed text → `Reducer` → `Clipper2` perimeters/infill → overhang & medial-axis thin walls).
- **Stage 3 (500 models):** Sharded manual GitHub Actions workflow [`.github/workflows/printprep-thingi.yml`](../../.github/workflows/printprep-thingi.yml) (`workflow_dispatch`, 8 shards, fetches Thingi10K into `$RUNNER_TEMP`, uploads JSONL + Markdown census only).

## Layout

- `PREREGISTRATION.md` and `preregistration.json` — locked tolerances and sampling plan.
- `SOURCES.md` — dependencies and clean-room references.
- `data/sample_50.csv` and `data/sample_500.csv` — reproducible Thingi10K ID/path/stratum lists (no mesh files).
- `tools/fetch_thingi10k.py` — local or sharded Thingi10K fetcher (writes meshes outside git).
- `tools/summarize_run.py`, `tools/summarize_stage2.py`, `tools/census_stage3.py` — checks tables and per-module defect census.
- `src/PrintPrep.Core` — pipeline wrappers, independent exact oracles, procedural font/canaries, and reporting types.
- `src/PrintPrep.Cli` — headless CLI (`canary`, `smoke`, `run-stage1`, `run-stage2`).
- `tests/PrintPrep.Tests` — xUnit canary, oracle mutation, Stage 1, and Stage 2 tests.

## Run Locally

```bash
dotnet test demos/PrintPrep/tests/PrintPrep.Tests -c Release
dotnet run --project demos/PrintPrep/src/PrintPrep.Cli -c Release -- canary
```

## Run Full 500-Model Sweep on GitHub Actions

Once `.github/workflows/printprep-thingi.yml` is on `master`, dispatch it manually:

```bash
gh workflow run printprep-thingi.yml -f ref=master -f mode=stage2 -f count=500 -f shards=8 -f max_layers=24
```

## Rules

- Zero changes to library code outside `demos/PrintPrep/`.
- No mesh files committed; tests and bug repros are procedural C#.
- No GPL code read or ported; papers and docs only.
- A defect counts only when its minimal procedural repro fails on current `master`.
