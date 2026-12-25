# TerrainDigBenchmark

Terrain cuts as a real-data class for `ExactMeshBoolean`: the lignite demo's excavator cuts (`demos/LigniteDesktop/ExactDigWorld.cs`, design note
[LIGNITE_EXACT_DIG.md](../../docs/internal/design/LIGNITE_EXACT_DIG.md)) on the NRW DGM1 Hambach block (licence dl-de/zero-2-0). The terrain is downloaded at run
time by the demo's own loader (`DgmTileStore.DownloadHambach1mAsync(6)`, cached in the user's app data); no terrain is committed. Pre-registration and
results: issue #2838.

## Run

```
dotnet run -c Release --project benchmarks/TerrainDigBenchmark -- replay benchmarks/TerrainDigBenchmark/cuts-hambach-6h.csv [--chunk 16] [--out dir] [--limit n] [--grid]
dotnet run -c Release --project benchmarks/TerrainDigBenchmark -- record [--hours 6] [--out dir] [--ui] [--km n] [--frame-dt s] [--time-scale x] [--hourly] [--machines]
```

- `replay` applies a fixed cut list (cut parameters only, `cuts-hambach-6h.csv`: 419 cuts of a 6 h auto-mode run with the UI defaults, 3 excavators); `--grid` replays it in the height-grid mode.
- `record` runs the auto mode (UI defaults) for the given simulated hours and writes the cut list it made (`cuts.csv`) and the cuts per simulated hour; it also prints each spreader's measured dump room at the start. `--ui` matches the demo's frame loop (10 km block, 1/60 s frames at time scale 40, sub-steps of at most 6 s); `--km`, `--frame-dt` and `--time-scale` set those separately; `--hourly` prints a progress line every simulated hour; `--machines` (with `--hourly`) adds each spreader's and excavator's state (buffer, placed volume, bench position; station, slice, belt block, dug volume).
- `cuts-hambach-6h.csv` was recorded with the earlier dump-bench choice (best score only, before the dump room was measured); a fresh `record` now chooses other dump benches and gives a different list.
- `replay --certify-chunks` (measurement only, issue #2751 lever 1a; default off): marks each chunk as a certified-clean operand so the library skips the operand self-join, and prints `self_joins_skipped`. The chunks are not certified by the library, so the arm is an upper bound; the `cutlog_sha256` of both arms must be equal. `.github/workflows/terrain-dig-split.yml` runs both arms interleaved on a runner.
- `slab [--n 70 --reps 12]`: the known-gain case of the self-join skip (issue #2751, lever 1a): a closed 20k-triangle slab minus a 12-triangle cutter, with and without the certified-input mark; exit 1 if the hook does not engage, the results differ, or the wall gain is below 15 %. A replay with `--certify-chunks` is only trustworthy if this passes. Lesson of the 1a run (2026-12-20): a kill rule says "speedup" or "reduction" with its formula (reduction = 1 - cert/base); write the formula in every pre-registration.
- `ego [--frames 800] [--max-ms 5.0]`: `EgoKinematicsEngine` steady-state step-time guard (moved out of unit tests so wall-clock jitter never flakes CI). Runs a full-360 deg mid-air slew on an immutable COW `TerrainHeightSnapshot` (default 800 frames at 60 Hz / 15x fun-speed), verifies the canary (`0` cuts, monotonic `PoseSeq`, `> 360 deg` slew), prints `p50`/`p95`/`max` and `engine_max`, and exits `1` if the canary fails or `engine_max > --max-ms` (`2` on invalid arguments).
- `replay --survey [--survey-hours n]` (issues #2958, #2978): survey reconciliation of the as-mined ground against the planned strips; prints `SURVEY` summary lines and one `SURVEY FAILURE` line per chunk that is not clean. `.github/workflows/terrain-survey-replay.yml` runs it on a runner for one full commit SHA (manual dispatch, canary first).
- Both print the commit and run a canary first (flat ground, a 2 rad sector with a 45 deg batter: exact volume within 0.5 % of the analytic sweep, booking within 1 %); the run is invalid if it fails (exit 1).
- Output: `cuts-result.csv` (per cut: status, refusal, overhang area, reason, ms, triangles, pairs, volumes, every phase) and `summary.md` (counts, per-cut quantiles, phase table, grid volume, refused cuts, skipped strips, the world-wide overhang check). Exit 3 if a cut fell back to the grid, 4 if any column of the built chunks has an overhang.

Phases: `dig.*` are wall times of the cut's stages (footprint, chunks = build or resync, boolean = the parallel chunk Booleans with the seam step and the repair, seams = seam check, view = grid view and booking rays, commit); `dig.*_cpu` and `lib.*` (`ExactMeshBoolean.PhaseMilliseconds`) are summed over the chunks, so they can exceed 100 % of the wall time.

## Results (4-core container, net10.0 Release)

Replay of `cuts-hambach-6h.csv`, 16 m chunks, measured at commit 35f804a (the cut list of this directory):

| | value |
|---|---:|
| cuts / exact / refused (would overhang) / fall-backs | 419 / 355 / 64 / 0 |
| seam mismatches, overhang cells committed, overhang columns in the world | 0, 0, 0 |
| per cut ms: mean, p50, p95, max | 47.3, 45.7, 99.9, 174.4 |
| exact volume vs booked | 123378 m3 vs 123438 m3 (+0.05 %) |
| grid mode, same list (`--grid`) | 144553 m3 in 419 cuts, 27245 m3 of them in the 64 cuts the exact mode refuses |
| exact vs grid on the 355 cuts both make | 123378 m3 vs 117307 m3 (+5.2 %); per cut of at least 50 m3 (n = 259): median +0.1 %, 5 to 95 % -3.2 % to +30 % |

Phases (sum over the 355 exact cuts, % of the summed cut wall time):

| phase | sum s | % | p50 ms | p95 ms |
|---|---:|---:|---:|---:|
| dig.boolean (wall) | 14.45 | 86.0 | 40.0 | 86.5 |
| lib.intersections (CPU) | 19.49 | 116.0 | 48.0 | 118.0 |
| dig.repair_cpu | 14.12 | 84.0 | 34.3 | 104.8 |
| lib.assembly | 2.24 | 13.3 | 4.0 | 21.0 |
| lib.triangulation | 1.23 | 7.3 | 1.0 | 15.0 |
| dig.view | 1.15 | 6.8 | 2.7 | 10.2 |
| dig.check_cpu | 1.13 | 6.7 | 2.5 | 10.0 |
| dig.footprint | 0.71 | 4.2 | 1.7 | 2.5 |
| dig.seams | 0.42 | 2.5 | 1.1 | 3.0 |

Per cut (p50 / p95): chunk triangles 9378 / 18624, chunks 7 / 14, changed 5 / 12, candidate pairs 1457 / 3741, intersecting pairs 376 / 908.
The library's self-pair search over the whole chunk (`lib.intersections`) and the rounding repair over the whole chunk dominate; both scale with
the chunk's triangles, not with the cut. Earlier, by chunk size (an older 250-cut list): 64 m 125 ms, 32 m 65 ms, 16 m 42 ms, 8 m 38 ms mean per cut.

The grid replay changes the ground differently (it shaves the top `window` metres of a column even above the wheel's reach, and it makes the cuts the
exact mode refuses), so later cuts of the list start from different ground; the per-cut tail is that divergence, the median is the like-for-like part.
Before the no-overhang rule (older cut list, the reach band cut under ground above it) 221 of 250 cuts left a roof and the exact mode removed 22 % less
than the grid mode.

### Record run, safe-reach pullback (single run, 4-core container, net10.0 Release, exact dig on)

`record --hours 6 --ui --hourly` (10 km block, 3 excavators, 2 spreaders, UI defaults, default seed), one run each, before = master, after = the safe-reach pullback:

| | before | after |
|---|---:|---:|
| cuts / exact / refused / fall-backs | 122 / 104 / 18 / 0 | 1356 / 1346 / 10 / 0 |
| strips pulled back / retries / skipped | 0 / 0 / 17118 | 1322 / 41 / 0 |
| overhang columns in the world | 0 | 0 |
| exact volume vs booked | 36078 m3 vs 36066 m3 | 38492 m3 vs 38586 m3 |
| per cut ms: mean, p95 | 57.6, 158.3 | 18.0, 38.8 |
| wall time | 17.3 s | 39.7 s |

The pulled-back strips are narrower, so there are 11 times as many cuts for 7 % more volume.

## Long run (480 simulated hours)

`record --hours 480` (43809 cuts, the list is not committed: 7.7 MB) replayed with `replay <list>`, 16 m chunks, 4 cores, commit 03f2da7:

| | value |
|---|---:|
| cuts / exact / refused (would overhang) / fall-backs | 43809 / 39223 / 4581 / 5 (3 seam mismatches, 2 chunks with crossings left) |
| overhang cells committed, overhang columns in the world | 0, 0 |
| per cut ms: mean, p50, p95, max | 37.5, 33.3, 81.6, 1040 |
| exact volume vs booked | 4140747 m3 vs 4140656 m3 (-0.002 %) |
| wall time of the replay | 1867 s (31 min) |

After the follow-up seam fixes (corner vertices in the seam snap, empty shells removed; `docs/internal/design/LIGNITE_EXACT_DIG.md` section 2 items 7
and 8), commit fa66151 plus those fixes: 43809 / 36980 / 6829 / **0** fall-backs, 0 seam mismatches, 0 overhang cells and columns, per cut ms 40.1 /
34.7 / 89.9 / 502, exact 4088733 m3 vs booked 4088846 m3 (0.003 %), wall 2129 s (35 min, tests ran beside it for some minutes). The run is
identical to the one before up to cut 24611, which fell back to the grid there; the grid cut shaved the ground above the reach, the exact cut keeps it,
so later cuts of the recorded list (planned on the old state) are refused more often (6829 instead of 4633).

The same list before the two-stage repair and the chunk pre-filter fix (`docs/internal/design/LIGNITE_EXACT_DIG.md` section 3): 77 fall-backs (40 seam
mismatches, 37 crossings). Each fall-back is visible (`DigCutRecord.FellBack`, the cut runs on the grid); the target stays 0. The replay times the
cuts only; the recording run with the planner took 74 min.
