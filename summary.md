# Laptop CI, Windows part

commit: 9f0eacfd3d8fd8f99f3079f2a662a35f25520a8f
base: 64362e6f73378b0d18d0d880493a04ddf0bf25e0
dotnet: 11.0.101 [C:\Program Files\dotnet\sdk]
processors: 28
changed files: 62, library: True, determinism: False

| step | result | minutes |
|---|---|---|
| net48-build-1 | FAIL | 0 |
| net48-pr | FAIL | 0 |
| clipper2-net48 | FAIL | 0 |
| bench-reporting | FAIL | 0 |
| net48-bench-smoke | FAIL | 0 |
| net48-bench-smoke-pwsh | not run (no PowerShell 7) | 0 |
| build-net10 | FAIL | 0 |
| windows-net10 | FAIL | 0 |
| determinism | not asked for by the scope of this batch | 0 |

| result file | total | passed | failed | not run | outcome |
|---|---|---|---|---|---|
| net48-pr | MISSING | | | | FAIL |
| clipper2-net48 | MISSING | | | | FAIL |
| windows-net10 | MISSING | | | | FAIL |

Failures of the first run by name:

none in the result files

Hang or crash (from the logs):

none
