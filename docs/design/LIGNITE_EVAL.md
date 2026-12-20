# Lignite Eval Scorecard (`lignite-eval`)

Status: headless CLI (`demos/LigniteEval`, `net10.0`) and core evaluator (`demos/LigniteDesktop/LigniteEvalScorecard.cs`).
Non-certified diagnostic tool. Default subsurface geology in the demo is **synthetic geology** (see [LIGNITE_DESIGN_SURFACE.md](LIGNITE_DESIGN_SURFACE.md) and `#3000`).

## Purpose

One headless command that produces a deterministic JSON and Markdown scorecard covering:

- Design (`E0 → D`) and actual (`E0 → E2`) cut, fill, and net volumes in m³ (`NetM3 = FillM3 - CutM3`).
- Volumetric cut IoU vs `E2` (at `noiseBandM` and raw `0 m`), plus RMS and vertical `max |dz|` vs `E2` and `E0`.
- Symmetric 3D Hausdorff distance (`MeshHausdorffDistance`) on triangulated heightfields between `D` and `E2` (deterministically strided when grid dimensions exceed `HausdorffMaxGridSide = 101`).
- Surface change radar quantiles (`p5`, `median`, `p95`, `p95|dz|`, MAD `sigma`, verdict) from `SurfaceChangeRadar`.
- Mass haul balance (`PureHaulWork`, `TotalHaulWork`, `MeanHaulDistanceM`, `AllocatedM3`, `SpoilM3`, `BorrowM3`, relaxations) from `MassHaulBalance`.
- Exact-dig fallback accounting (via `BooleanHealthLog` or CLI flags; reported as `not-run` when no dig session ran).
- Per-stage and total runtime in milliseconds.
- Built-in procedural canary (`1 × 1 km` flat terrain, `400 × 400 × 10 m` cut box, `200 × 200 × 5 m` fill pad, `E2 == D`) verifying exact analytical volumes, `IoU = 1.0`, `Hausdorff ≈ 0`, `stable p95|dz| = 0`, and mass haul work.

## Usage

```bash
# Procedural canary only (exits non-zero if any canary assertion fails)
dotnet run --project demos/LigniteEval -c Release -- --mode canary --out-json eval.json --out-md eval.md

# Real-data pushback scorecard against packed .f32 epoch tiles (runs canary first)
dotnet run --project demos/LigniteEval -c Release -- --mode pushback --epoch-dir <dir> --e2-prefix bdom2025 --e0-km 322 --n0-km 5637 --km 10 --cell-m 25 --budget-m3 272500000 --out-json eval.json --out-md eval.md

# Do-nothing E0 vs E2 baseline on packed .f32 tiles
dotnet run --project demos/LigniteEval -c Release -- --mode tiles --epoch-dir <dir> --e0-prefix dgm2022 --e2-prefix bdom2025 --out-json eval.json --out-md eval.md
```

## Non-circularity & limits

- Rejects `DesignSurface` instances with missing `Provenance`, `UsesFutureEpoch = true`, or held-out epoch tokens (`e1`/`e2`/`e3`, `2023`–`2025`, `bdom`, `ndom`) when `RequireNonCircularDesign = true`.
- Never commits raw terrain tiles, rasters, or JSON/Markdown outputs generated from private or real-world runs.
- Subsurface geology remains synthetic geology; spatial IoU against 2025 (`E2`) is a diagnostic check, not a real-world mine-plan benchmark.
