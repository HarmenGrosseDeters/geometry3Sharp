# PrintPrep Stage 2 Report (Same 50 Stratified Thingi10K Models)

- **Run ID:** `printprep-v1`
- **Manifest SHA-256:** `4f30208b93758294c6998b7764eb95db101ba660607b3462b8a2a8887f8b265c` (`preregistration.json` unchanged)
- **Library base commit:** `3daa32c` (`master`)
- **Sample file:** `data/sample_50.csv` (exact same 50 models as Stage 1 so upstream and Stage 2 outcomes stay cleanly separated)
- **Command:** `PrintPrep.Cli run-stage2 --sample demos/PrintPrep/data/sample_50.csv --meshes demos/PrintPrep/data/meshes --out demos/PrintPrep/runs/stage2_50.jsonl --resume --max-layers 24`
- **Summary command:** `python3 demos/PrintPrep/tools/summarize_stage2.py --jsonl demos/PrintPrep/runs/stage2_50.jsonl --sample demos/PrintPrep/data/sample_50.csv`

## Stage & Check Counts (50 / 50 Accounted For)

| Metric | Pass | Fail | Refused:TooThin | Refused:NotResolved | Refused:GridTooLarge | Timeout | Exception | Skip |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| Overall (Stage 2) | 38 | 1 | 11 | 0 | 0 | 0 | 0 | 0 |
| Repair (upstream) | 50 | 0 | 0 | 0 | 0 | 0 | 0 | 0 |
| Hollow (upstream) | 39 | 0 | 11 | 0 | 0 | 0 | 0 | 0 |
| Drain holes (`SolidBooleanPipeline` Diff) | 39 | 0 | 0 | 0 | 0 | 0 | 0 | 11 |
| Embossed text (procedural `PolygonFont2d` + Union) | 39 | 0 | 0 | 0 | 0 | 0 | 0 | 11 |
| `Reducer` (`PreventSelfIntersections`, `MinCollapseTriangleQuality = 0.05`) | 38 | 1 | 0 | 0 | 0 | 0 | 0 | 11 |
| Toolpaths (`MeshPlaneCut` + `Clipper2` + `C5` nesting) | 39 | 0 | 0 | 0 | 0 | 0 | 0 | 11 |
| Thin walls (`MeshWallThickness.Methods.InscribedSphere`) | 39 | 0 | 0 | 0 | 0 | 0 | 0 | 11 |
| `C7` Runtime `<= 20 s` (library ops) | 49 | 1 | 0 | 0 | 0 | 0 | 0 | 0 |

## ExactQuantities Cross-Check

- Drain holes `[ExactVolumeMin, ExactVolumeMax]` vs independent `ExactVolumeOracle`: **`39 / 39 Pass`**
- Embossed text `[ExactVolumeMin, ExactVolumeMax]` vs independent `ExactVolumeOracle`: **`39 / 39 Pass`**

## Timing Distribution (seconds)

| Stage | p50 | p95 | max | > 20 s |
|---|---:|---:|---:|---:|
| Total | 7.440 | 22.816 | 50.608 | 5 |
| Drain holes | 0.480 | 2.203 | 3.390 | 0 |
| Embossed text | 0.359 | 2.067 | 3.704 | 0 |
| `Reducer` | 0.367 | 1.700 | 2.258 | 0 |
| Toolpaths | 1.680 | 8.898 | 18.832 | 0 |
| Wall check | 0.420 | 2.327 | 8.759 | 0 |

## Stage 2 Findings & Attribution vs Stage 1

- **No upstream double-counting:** The `11` models returning `Refused:TooThin` in Stage 1 are identical (`Skip` on all Stage 2 ops). Note that Stage 2's `hollow_status` reports `Pass` when `MeshOffset` succeeds (`39 / 39`) so Stage 2 downstream modules still execute on the `13` uncertified-band cases reported separately in [STAGE1_REPORT.md](STAGE1_REPORT.md).
- **Candidate `Reducer` finding (`1 / 39`):** model `244777` (`high_tris`, `181,142 -> 135,856` triangles in `2.258 s`) passed repair, hollow, drain holes, and embossed text cleanly, then exited `Reducer` with `NotCleanReason = "degenerate triangles"` even with `PreventSelfIntersections = true` and `MinCollapseTriangleQuality = 0.05`. Needs minimal procedural reproduction on `master` (and deduplication against `#3069`) before filing.
- **`C7 > 20 s` (`1 / 50`):** `112535` (`multi_component`) flagged `hollow:22.78s` (`MeshOffset` `Empty`), matching Stage 1 (`23.64 s`). `112852` finished under `20 s` in this run (`17.67 s` total).
- **`C5` nesting and `C8` checks:** `0` perimeter crossings or nesting failures across all `39 / 39` hollowed models (exact oracle checked on the first 6 non-empty layers per model). Note that `wall_min_inscribed` reports very small values near acute Boolean intersections (`244777`: `5.19E-07`).

No GitHub issues have been filed yet — per project rules, a finding counts only after minimal procedural reproduction fails on current `master`.

## Band Certification Update (`Uncertified` Accounting + Opt-In Refinement)

After the baseline run above (and the partial `191 / 500` snapshot where `65 / 152` inward offsets ran without a certified band, related to `#2623`), PrintPrep was updated with zero library changes:

- Added explicit `CheckStatus.Uncertified` so any inward offset with `BandCertified == false` is counted as `Uncertified` across `Stage1Runner`, `Stage2Runner`, and all summary scripts — never as `Pass`.
- Enabled `MeshOffset`'s existing opt-in `RefineUncertified = true` and `FallbackToFinerCell = true` flags in `HollowPipeline`, `Stage1Runner`, and `Stage2Runner`, recording `hollow_uncertified_triangles`, `hollow_refine_rounds`, and `hollow_finer_cell_used`.

### Before / After on `data/sample_50.csv`

| Metric | Before (defaults) | After (`RefineUncertified` + `FallbackToFinerCell`) |
|---|---:|---:|
| Uncertified inward offsets | `13 / 39` | `0 / 39` (`11` refined, `2` finer-cell fallback: `80442`, `244777`) |
| Overall (`Pass` / `Uncertified` / `Fail` / `Refused:TooThin`) | `38 / 0* / 1 / 11` | `38 / 0 / 1 / 11` |
| Drain holes / Embossed text / `ExactQuantities` | `39 / 39` each | `39 / 39` each |
| `Reducer` (`PreventSI`, `MinQual = 0.05`) | `38 / 39` (`244777`) | `38 / 39` (`244777`, filed as `#3108`) |
| Total 50-model wall time | `469.1 s` (p50 `7.440 s`) | `627.4 s` (p50 `8.357 s`) |
| `C7 > 20 s` flags | `1` (`112535`: `22.78 s`) | `3` (`112852`: `22.92 s`, `112535`: `24.41 s`, `244777`: `44.18 s`) |

`*` Before this change, `Stage2Runner` reported uncertified inward offsets as `Pass` in `hollow_status` and `overall` (tracked separately in `STAGE1_REPORT.md` as `13` uncertified cases).

Command: `PrintPrep.Cli run-stage2 --sample demos/PrintPrep/data/sample_50.csv --meshes demos/PrintPrep/data/meshes --out demos/PrintPrep/runs/stage2_50_certified.jsonl --resume --max-layers 24`
Summary command: `python3 demos/PrintPrep/tools/summarize_stage2.py --jsonl demos/PrintPrep/runs/stage2_50_certified.jsonl --sample demos/PrintPrep/data/sample_50.csv`

