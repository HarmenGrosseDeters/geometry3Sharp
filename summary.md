# Laptop CI, Windows part

commit: 2a06d80e0e45541b944fd563d2baadbc2dd29287
base: 9ca7df4d07cb023f1b029580d0f7783fe79456bc
dotnet SDK: 11.0.101
runtime for net10.0: .NET 10.0.16
processors: 28
changed files: 218, library: True, determinism: False
checkout files changed on this machine: 0

| step | result | minutes |
|---|---|---|
| net48-pr | ok | 2 |
| clipper2-net48 | ok | 1 |
| bench-reporting | ok | 0 |
| net48-bench-smoke | ok | 1 |
| net48-bench-smoke-pwsh | not run (no PowerShell 7) | 0 |
| debug-build-net10 | ok | 1 |
| debug-build-net48 | ok | 1 |
| debug-build-netstandard2.0 | ok | 0 |
| build-net10 | ok | 1 |
| windows-net10 | ok | 2 |
| determinism | not asked for by the scope of this batch | 0 |

| result file | total | passed | failed | not run | outcome |
|---|---|---|---|---|---|
| net48-pr | 753 | 753 | 0 | 0 | Completed |
| clipper2-net48 | 389 | 389 | 0 | 0 | Completed |
| windows-net10 | 2024 | 2024 | 0 | 0 | Completed |

Failures of the first run by name:

none in the result files

Hang or crash (from the logs):

none
