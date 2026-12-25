# Laptop CI, Windows part

commit: 25947eacae1bebc6a52f80e04f9d58827f825308
base: 4d423f74fb444afc0af0e83e46009a525d93b065
dotnet SDK: 11.0.101
runtime for net10.0: .NET 10.0.16
processors: 28
changed files: 377, library: True, determinism: True
checkout files changed on this machine: 0

| step | result | minutes |
|---|---|---|
| net48-build-1 | ok | 1 |
| net48-pr | ok | 2 |
| clipper2-net48 | ok | 1 |
| bench-reporting | ok | 0 |
| net48-bench-smoke | ok | 1 |
| net48-bench-smoke-pwsh | not run (no PowerShell 7) | 0 |
| debug-build-net10 | ok | 1 |
| debug-build-net48 | ok | 1 |
| debug-build-netstandard2.0 | ok | 0 |
| build-net10 | ok | 1 |
| windows-net10 | ok | 3 |
| corpus-net10.0 | ok | 0 |
| corpus-net48 | ok | 1 |
| det-build | ok | 0 |
| det-net10-parallel | ok | 1 |
| det-net10-serial | ok | 1 |
| det-net10-nohw | ok | 1 |
| det-net10-notiered | ok | 1 |
| det-net48-parallel | ok | 1 |
| det-net48-parallel2 | ok | 1 |
| det-net48-serial | ok | 1 |
| det-x86-build | ok | 0 |
| det-net48-x86 | ok | 2 |
| det-adversary-net48 | ok | 3 |

| result file | total | passed | failed | not run | outcome |
|---|---|---|---|---|---|
| net48-pr | 754 | 754 | 0 | 0 | Completed |
| clipper2-net48 | 389 | 389 | 0 | 0 | Completed |
| windows-net10 | 2025 | 2025 | 0 | 0 | Completed |
| corpus-net10.0 | 96 | 96 | 0 | 0 | Completed |
| corpus-net48 | 96 | 96 | 0 | 0 | Completed |

Failures of the first run by name:

none in the result files

Hang or crash (from the logs):

none
