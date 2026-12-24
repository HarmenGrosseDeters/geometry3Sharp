# Laptop CI, Windows part

commit: bdb84e6c76d7c1090ed60fbf9dd1aa721cea1cf3
base: 0771d22c91c80a82c1bb369d8b9a28dbaf85cfb5
dotnet SDK: 11.0.101
runtime for net10.0: .NET 10.0.16
processors: 28
changed files: 24, library: True, determinism: False
checkout files changed on this machine: 0

| step | result | minutes |
|---|---|---|
| net48-pr | ok | 17 |
| clipper2-net48 | ok | 1 |
| bench-reporting | ok | 0 |
| net48-bench-smoke | ok | 1 |
| net48-bench-smoke-pwsh | not run (no PowerShell 7) | 0 |
| build-net10 | ok | 1 |
| windows-net10 | ok | 8 |
| determinism | not asked for by the scope of this batch | 0 |

| result file | total | passed | failed | not run | outcome |
|---|---|---|---|---|---|
| net48-pr | 3618 | 3618 | 0 | 0 | Completed |
| clipper2-net48 | 389 | 389 | 0 | 0 | Completed |
| windows-net10 | 4862 | 4862 | 0 | 0 | Completed |

Failures of the first run by name:

none in the result files

Hang or crash (from the logs):

none
