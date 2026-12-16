# Lignite Desktop Threading Architecture & Perf Census

> **Branch**: `g9/lignite-threading-architecture` (stacked on PR #2949 `g9/lignite-ego-models`)
> **Merge order**: `#2943` -> `#2952` -> `#2949` -> this PR
> **Status**: Pre-registered design note & census (2026-12-16)

## 1. Sim-Thread Perf Census (2 h UI-matched run, all auto excavators running)

Command:
`dotnet run -c Release --no-build --project benchmarks/TerrainDigBenchmark -- record --hours 2 --ui --perf-census`
(10×10 km NRW DGM1 Hambach block, 3 bucket-wheel excavators, 2 spreaders, `ExactBoolean`, UI frame step `1/60 s × 40x = 0.667 s`, 10,800 coordinator steps = 2.00 h simulated, 112.7 s wall, 12 cores).
A 0.25 h sub-scope breakdown (`record --hours 0.25 --ui --perf-census`) isolated the per-excavator `ExcavatorStep` overhead.

| Job on Sim Thread | Calls (2 h) | >= 16 ms | >= 50 ms | Freq (>=16 ms / sim h) | p50 (ms) | p95 (ms) | max (ms) | Total (ms) |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| `CoordStep` (total) | 10,800 | 533 | 356 | 266.5 | 6.85 | 15.69 | 1,362.15 | 108,923.4 |
| `MaintainBeltGrade` (`GradeBeltLine`) | 168 | 1 (21× on 20 km live) | 1 | 0.5 (continuous on un-reducible belt) | 2.04 | 2.82 | **1,352.78** (2,663.9 live) | 1,711.5 |
| `GradeBeltLine:Verbindungsband -> Absetzer_1` | 1 | 1 | 1 | 0.5 | 814.75 | 814.75 | 814.75 | 814.8 |
| `GradeBeltLine:Sammelband (Bagger_3)` | 1 | 1 | 1 | 0.5 | 529.81 | 529.81 | 529.81 | 529.8 |
| `CarveStrip` (`ExactBoolean`) | 618 | 567 | 216 | 283.5 | 46.00 | 80.27 | **535.09** | 29,354.9 |
| `SpreaderStep` (`DumpTerrace`) | 21,600 | 1 | 0 | 0.5 | 0.00 | 0.01 | 16.36 | 5,281.1 |
| `PlanAdvance` (`TerrainPlanner.Plan` + `GradeStand`) | 9 | 0 (10 km 2 h; multi-100 ms on ramps) | 0 | 0.0 | 3.38 | 11.22 | 11.22 | 40.1 |
| `ConveyorStep` | 10,800 | 0 | 0 | 0.0 | 0.16 | 0.42 | 4.87 | 1,982.8 |
| `PrepareCutsAhead` | 10,799 | 0 | 0 | 0.0 | 0.00 | 0.00 | 0.92 | 8.0 |
| `ExcavatorStep` non-cut overhead (`FaceLimitTan` Bishop search, 0.25 h breakdown) | ~32,400 | 0 (6.8 ms/step combined) | 0 | 0.0 | 2.26 / exc | 3.38 / exc | ~12 | **~70,600** (65% of sim wall!) |

### Root Findings
1. **`MaintainBeltGrade` retry loop & no-op scans**: Every 64 steps, `MaintainBeltGrade` re-scans all ground belts (`2.04 ms` even with zero terrain edits) and re-runs `GradeBeltLine` (`815–2,664 ms` across 7–8 tiles) endlessly on any belt whose pinned stand or steep edge prevents `MaxGradeDeg` from dropping below `limit`.
2. **`FaceLimitTan` (`PitSlopeSizing.StableFaceDeg`) recomputed every tick**: A pure Bishop limit-equilibrium search (`2.26 ms` per excavator) ran ~32,400 times in 2 h for the exact same `(Pos.X, Pos.Y, ActiveTerraceFloorZ, window)`, consuming **~65% of total sim wall time**.
3. **Exact Boolean cuts (`CarveStrip`)**: 91.7% of cuts exceed 16 ms (`p50 = 46.0 ms`, `p95 = 80.3 ms`, `max = 535.1 ms`). Because Ego Mode kinematics ran serially inside `AutoMineCoordinator.Step` on the same single `SimulationWorker` thread, every auto-excavator cut or belt regrade froze the manual boom in mid-air while DX11 rendered the stale pose at ~55 FPS.
4. **`PlanAdvance` (`TerrainPlanner.Plan` / `DesignAccessRoad` / `DesignRamp`)**: Rare in the first 2 h of 10 km, but heavy when machines build long inter-bench roads/ramps; must run against snapshots off the tick loop.

## 2. Target Architecture

### A. Decoupled 60 Hz Ego Kinematics & Camera Path
- **Immutable Terrain Height Snapshot (`TerrainHeightSnapshot`)**: `DgmTileStore` maintains a copy-on-write snapshot of tile height arrays (`ushort[][]`, tile-granular copy-on-write on mutation, published atomically via `Volatile.Write`). Readers never lock `DgmTileStore`.
- **Dedicated 60 Hz Ego Path (`EgoKinematicsEngine`)**: Runs on every render frame (`< 0.1 ms`), reading `TerrainHeightSnapshot` lock-free to integrate crawler drive, steering, boom slew, boom pitch, wheel spin, and Cab/Chase camera transforms. Enforces I1 longitudinal and cross-slope pre-checks directly on `TerrainHeightSnapshot` (exact same `CanMoveManualStep` / `MeasureLocalBaselineGradeDeg` / `CrossSlopeDegAt` formulas).
- **Edit-Request Queue (`ManualCutRequest` -> `SimulationWorker`)**: Only **real bucket-wheel cuts** (when `WheelOn`, dig budget/wheel-feed allow, and `|deltaFromAnchor| >= MinStripAngleRadF`) enqueue a `ManualCutRequest` (pose, anchor, slew arc, floor Z, pitch, `simDt`) into a bounded FIFO queue consumed by `SimulationWorker`. `SimulationWorker` executes the cut through `ManualExcavatorController` + `ConveyorNetwork.ReleaseWheelFeed`, updates `TerrainHeightSnapshot`, and publishes `ManualCutFeedback` (dig budget, wheel feed, belt fill, refusal reason, dug volume) back via volatile reference.
- **No pausing of auto excavators**: Every auto excavator and spreader continues running live on `SimulationWorker` + background worker tasks while Ego Mode stays locked to 60 Hz.

### B. Root Fixes for Census Slow Jobs
1. **`MaintainBeltGrade` dirty-tile tracking & settled-belt marking**:
   - Track tile indices modified since the last belt check (`_beltDirtyTiles`). If zero tiles changed, `MaintainBeltGrade` is `O(1)` (`0.00 ms`).
   - Only check belts whose polyline bounding box intersects `_beltDirtyTiles`.
   - If `GradeBeltLine` runs on a belt and `MaxGradeDeg` still does not drop below `limit` (cannot be reduced further due to pinned stands or corridor limits), mark that belt **settled** at the current tile-edit version so it is never retried endlessly; any subsequent edit to a tile under that belt clears the settled mark automatically.
2. **Bit-exact `FaceLimitTan` memoization**:
   - Cache `StableFaceDegFunc(x, y, toeZ, h)` keyed by `(DoubleToInt64Bits(x), DoubleToInt64Bits(y), DoubleToInt64Bits(toeZ), DoubleToInt64Bits(h))`, invalidated whenever `Deposit` changes or `StableFaceDegFunc` is replaced. Pure function -> bit-identical output, eliminates ~70 s of redundant Bishop searches per 2 h.
3. **Background planning, grading & cut speculation with deterministic fixed-order commit (`AsyncBackgroundJobs`)**:
   - **`PlanAdvance` background tasks**: Read-only route/road/ramp planning runs asynchronously against a copy-on-write `DgmTileStore` snapshot (`TileEditVersions` captured at launch). Commits in fixed excavator order (`0..N-1`) only if all read tiles' versions match; otherwise recomputes serially in fixed order.
   - **Background speculative exact-cut preparation**: Extends `ExactDigWorld` speculation to prepare upcoming cuts asynchronously on worker threads against snapshot state, validating exact arguments + `ExactDigWorld.SpeculationHolds` before committing in fixed excavator order (`0..N-1`).

### C. Pre-Registered Target & Kill Rule
- **Performance target**: During a live 360° mid-air slew and driving in Ego Mode with **all 3 auto excavators and 2 spreaders running** (`ExactBoolean`), `get_perf_trace` shows **no frame over 50 ms** (`gapMax <= 50 ms` after steady state, `egoPoseStepMax < 5 ms`) and **zero mid-air stops**.
- **Correctness kill rule**: A **24 h headless `--ui` run** (`TerrainDigBenchmark record --hours 24 --ui`) with multi-threaded background jobs enabled MUST produce **bit-identical** `terrain_sha256`, `cutlog_sha256`, and `cutscsv_sha256` to single-thread mode (`--serial`), with the flat-ground volume canary passing on both. Any hash mismatch fails the kill rule and blocks merge.

### D. Hand Mutants for Commit Order & Invalidation

| Mutant | Mutation | Killing Test (`LigniteThreadingArchitectureTests`) |
|---|---|---|
| **M1** | Reverse commit order of overlapping/parallel cuts (`N-1..0` instead of `0..N-1`) | `ParallelBackgroundCoordinator_FixedCommitOrder_IsBitIdenticalToSerial_KillsM1` |
| **M2** | Skip `CorridorUnchanged` tile-version check before committing a background route plan | `SimBackgroundPlanner_CommitsValidRoute_AndRejectsStaleSnapshot_KillsM2` |
| **M3** | Omit clearing a settled belt mark when a non-belt terrain edit modifies a tile under the belt | `MaintainBeltGrade_SkipsUnchangedTiles_SettlesUnreducibleBelt_AndClearsMarkOnTileEdit_KillsM3` |
| **M4** | Omit `FaceLimitTan` cache invalidation when `StableFaceDegFunc` or `GeologyHorizonShiftM` changes | `FaceLimitTan_MemoizesBitExact_AndInvalidatesOnFuncOrGeologyChange_KillsM4` |
| **M5** | Drain `ManualCutRequest` queue out of FIFO order (LIFO) or drop a queued cut | `EgoKinematicsEngine_QueuedManualCuts_ProcessInStrictFifoOrder_AndKillLifoMutantM5` |

## 3. Verification Results

### A. 2 h Sim-Thread Census Before vs. After Root Fixes (`record --hours 2 --ui --perf-census`)
- **Wall time (2 h sim, 10 km, 3 excavators, 2 spreaders, ExactBoolean)**: `112.75 s` -> **`42.28 s`** (**2.67× faster**)
- **`CoordStep` p50**: `6.85 ms` -> **`0.15 ms`** (**45× faster**)
- **`ExcavatorStep` p50 / p95**: `2.26 / 3.38 ms` -> **`0.00 / 0.00 ms`** (`FaceLimitTan` bit-exact cache)
- **Bit-identity vs. pre-fix 2 h baseline**: `terrain_sha256`, `cutlog_sha256`, and `cutscsv_sha256` all matched bit-for-bit (`85cae30f...`, `b700903c...`, `618937a0...`).

### B. 24 h Headless A/B Kill-Rule Check (`record --hours 24 --ui --serial` vs `--parallel`)
- **Flat-ground volume canary**: `exact 32639.9 m³, analytic 32651.0 m³, booked 32640.4 m³ -> OK` (both runs)
- **Invariants I1–I10 (12 h and 24 h)**: `INVARIANTS: all hold` (both runs; 6,983 exact cuts, 0 overhangs, 0 fallbacks)
- **Serial (`--serial`)**: `wall = 436.95 s`, `terrain_sha256 = d246f480298b31cfdd67f732eda4e898d948a5695fefb94b0c46231b2562f576`, `cutlog_sha256 = 002fe045e65985fb6dac3cb0650884aa25e7490db6fa74d742315c8c8e169852`, `cutscsv_sha256 = 2dd6b02d0413e7f4f9e3bbf3c6b570f55d8748a9fc79e9403094e7812896560d`
- **Multi-thread (`--parallel` + `SimBackgroundPlanner`)**: `wall = 424.31 s`, **bit-identical** across all three SHA-256 hashes; `65/113` `PlanAdvance` routes committed directly from background tasks; `MaintainBeltGrade` ran `GradeBeltLine` only once per belt across 2,025 checks (`p50 = 0.83 ms`).

### C. Live Full-Load `get_perf_trace` (4K `3157×1952`, Ego Mode active, all 3 auto excavators + 2 spreaders live)
- **FPS**: `56` FPS
- **`frameMs`**: `gapP50 = 15.95 ms`, `gapP95 = 31.43 ms`, **`gapMax = 41.29 ms` (meets `<= 50 ms` target)**, `cpuP50 = 0.51 ms`, `drawP50 = 0.14 ms`, **`atlasMax = 0.0 ms`**
- **`egoEngine`**: `lastFrameStepMs = 0.004 ms`, `maxFrameStepMs = 0.53 ms` (reads immutable `TerrainHeightSnapshot`, zero wait on `SimulationWorker`)
- **`workerMs`**: `p50 = 0.03 ms`, `p95 = 0.21 ms`
- **`backgroundJobs`**: `planSubmitted = 5`, `planCommitted = 3`, `planRejectedStale = 2`
- **Tests**: `41/41` passing (`LigniteThreadingArchitectureTests`, `ManualExcavatorTests`, `MachineModelLoaderTests`, `McpBridgeServerTests`), Release `LigniteDesktop` + `TerrainDigBenchmark` + `net48` compatibility build all `0 errors`.

