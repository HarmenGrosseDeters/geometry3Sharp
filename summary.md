# Laptop CI, Windows part

commit: 9f0eacfd3d8fd8f99f3079f2a662a35f25520a8f
base: 64362e6f73378b0d18d0d880493a04ddf0bf25e0
dotnet: 11.0.101
processors: 28
changed files: 62, library: True, determinism: False

| step | result | minutes |
|---|---|---|
| net48-build-1 | ok | 1 |
| net48-pr | FAIL | 27 |
| net48-pr-alone | ok | 1 |
| clipper2-net48 | ok | 1 |
| bench-reporting | ok | 0 |
| net48-bench-smoke | ok | 1 |
| net48-bench-smoke-pwsh | not run (no PowerShell 7) | 0 |
| build-net10 | ok | 1 |
| windows-net10 | ok | 6 |
| determinism | not asked for by the scope of this batch | 0 |

| result file | total | passed | failed | not run | outcome |
|---|---|---|---|---|---|
| net48-pr | 6183 | 6181 | 2 | 0 | Failed |
| clipper2-net48 | 389 | 389 | 0 | 0 | Completed |
| windows-net10 | 6768 | 6768 | 0 | 0 | Completed |

Repeated alone, net48-pr-alone:
- Passed, 00:00:00.6100000: geometry3Sharp.Tests.ExactMeshBooleanTestsBudget.Cancellation_DuringTheArrangement_StopsSoon
- Passed, 00:00:02.5890000: geometry3Sharp.Tests.TerrainSafetySlopeTightExcessTests.Slope30_Excess005_FinishesFast_WithFiniteResult

Failures of the first run by name:

- net48-pr: Failed: geometry3Sharp.Tests.ExactMeshBooleanTestsBudget.Cancellation_DuringTheArrangement_StopsSoon: 3019 ms
- net48-pr: Failed: geometry3Sharp.Tests.TerrainSafetySlopeTightExcessTests.Slope30_Excess005_FinishesFast_WithFiniteResult: Slope-30 ExcessTolerance=0.05 took 29,53 s (>= 20 s)

Hang or crash (from the logs):

none
