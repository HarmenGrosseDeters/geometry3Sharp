# PrintPrep Stage 1 Report (50 Stratified Thingi10K Models)

- **Run ID:** `printprep-v1`
- **Manifest SHA-256:** `4f30208b93758294c6998b7764eb95db101ba660607b3462b8a2a8887f8b265c`
- **Library base commit:** `3daa32c` (`master`)
- **Sample file:** `data/sample_50.csv` (seed `20261220`, zero mesh files committed)
- **Strata counts:** `clean` 7, `open_or_nonmanifold` 7, `degenerate_or_dup` 6, `self_intersecting` 6, `not_pwn` 6, `multi_component` 6, `high_tris` 6, `high_aspect_tri` 6
- **Command:** `PrintPrep.Cli run-stage1 --sample demos/PrintPrep/data/sample_50.csv --meshes demos/PrintPrep/data/meshes --out demos/PrintPrep/runs/stage1_50.jsonl --resume`
- **Summary command:** `python3 demos/PrintPrep/tools/summarize_run.py --jsonl demos/PrintPrep/runs/stage1_50.jsonl --sample demos/PrintPrep/data/sample_50.csv`

## Stage & Check Counts (50 / 50 Accounted For)

| Metric | Pass | Fail | Refused:TooThin | Refused:NotResolved | Refused:GridTooLarge | Refused:InputContract | Timeout | Exception | Skip |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| Overall | 7 | 32 | 11 | 0 | 0 | 0 | 0 | 0 | 0 |
| Load (`StandardMeshReader`) | 50 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0 |
| Repair (`MeshRobustRepair`) | 50 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0 |
| Hollow (`MeshOffset` inward) | 7 | 32 | 11 | 0 | 0 | 0 | 0 | 0 | 0 |
| Slice (`MeshPlaneCut`, copy per layer) | 39 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 11 |
| `C1` Repair clean | 50 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0 |
| `C1` Hollow clean | 39 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 11 |
| `C2` Wall certified (`BandCertified` & bound) | 26 | 13 | 0 | 0 | 0 | 0 | 0 | 0 | 11 |
| `C2` Wall grid margin (`minWall >= 0.98 * t`) | 9 | 30 | 0 | 0 | 0 | 0 | 0 | 0 | 11 |
| `C3` Hollow volume (`1e-9` exact) | 39 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 11 |
| `C4` Slice area (`1e-9` exact) | 39 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 11 |
| `C6` Scale `2^k` bit-id | 9 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 41 |
| `C7` Runtime `<= 20 s` (library ops) | 48 | 2 | 0 | 0 | 0 | 0 | 0 | 0 | 0 |

## Precision Summary

- **`C3` exact signed volume relative error:** max `0.000E+00` across `39` hollowed models.
- **`C4` exact horizontal slice area relative error:** max `2.030E-14` across `39` models (`2,688` non-grazing layers checked; `1` grazing layer reported separately; `0` `CutLoopsFailed`; `0` `FoundOpenSpans`).
- **`C2` certified bound violations (`minWall < t - BandDeviation`):** `0 / 39` (all `13` uncertified cases still satisfy the reported `BandDeviation` bound honestly).
- **`C6` `2^k` scale sweep (`k in {-10, -3, 0, 3, 10}`):** `9 / 9` Pass (1 of the first 10 models, `74152`, returned `Refused:TooThin` and was skipped).

## Timing Distribution (seconds)

| Stage | p50 | p95 | max | > 20 s |
|---|---:|---:|---:|---:|
| Total | 10.170 | 113.103 | 257.879 | 20 |
| Load | 0.023 | 0.172 | 0.777 | 0 |
| Repair | 0.408 | 5.079 | 18.078 | 0 |
| Hollow | 1.358 | 8.354 | 24.427 | 2 |
| Slice (op) | 0.629 | 4.814 | 6.967 | 0 |
| Slice Oracle | 4.373 | 98.765 | 233.517 | 14 |

## Failure Signatures & Triage Notes

| Signature | Count | Classification | Sample Thingi10K IDs |
|---|---:|---|---|
| `hollow:c2_wall_grid_margin` | 19 | Pre-registered operational tolerance mismatch (`0.02 * t` is tighter than `MeshOffset`'s default `BandTolerance = 0.125 * t` at `RelativeCellSize = 0.25`); `C2WallCertified` passed on all 19. Manifest stays locked; not a library bug. | `47687`, `100036`, `44917`, `58394`, `237181` |
| `hollow:c2_band_uncertified` | 13 | `MeshOffset` returned `BandCertified = false` (`band / t` in `0.129` to `0.197`, zero bound violations). Needs follow-up comparison against existing open `MeshOffset` band-certification issues (for example `#3049`) before filing. | `268657`, `244777`, `51353`, `1722412`, `44998`, `134609`, `51320`, `697226`, `55401`, `80442`, `113999`, `46463`, `95315` |
| `C7 > 20 s` (`MeshOffset`) | 2 | Candidate performance findings (not yet minimized or filed): `112852` (`not_pwn`, 446 repaired tris, `24.43 s`, `Success`) and `112535` (`multi_component`, 39,478 repaired tris, `23.64 s`, `Empty`). | `112852`, `112535` |

## Harness Fixes Found via Oracle-First Triage

1. **`PlaneSlicePipeline` `CollapseDegenerateEdgesOnCut`:** procedural icosphere smoke hit `1.632E-09` relative area mismatch on default `MeshPlaneCut`; disabling `CollapseDegenerateEdgesOnCut` dropped error to `2.078E-16` (expected edge-collapse behavior, not a library bug).
2. **`ExactSliceAreaOracle` lazy `BigRational`:** vertex-plane classification now uses exact native IEEE-754 double comparison, building `BigRational` only for crossing triangles; oracle time is recorded in `slice_oracle_seconds` separately from `slice_seconds`.
3. **`C6` timeout guard:** `244777` initially failed `C6` with `timeout at 2^-10` because `TimedOut()` included `slice_oracle_seconds` (`253.32 s` vs `3.9 s` in `MeshPlaneCut`). Excluding oracle time and re-running `244777` gave `C6 = Pass`.

No GitHub issues have been filed yet — per project rules, a finding counts only after minimal procedural reproduction fails on current `master`.
