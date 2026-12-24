# Laptop CI, Windows part

commit: 7898dbc6ef78e6c11349825245ad3ab63e04eb5a
base: f30fc4b172493fbbe0a9ee4e6cbbd556a96aa0eb
dotnet SDK: 11.0.101
runtime for net10.0: .NET 10.0.16
processors: 28
changed files: 106, library: True, determinism: True
checkout files changed on this machine: 0

| step | result | minutes |
|---|---|---|
| net48-build-1 | ok | 0 |
| net48-pr | ok | 26 |
| clipper2-net48 | ok | 1 |
| bench-reporting | ok | 0 |
| net48-bench-smoke | ok | 1 |
| net48-bench-smoke-pwsh | not run (no PowerShell 7) | 0 |
| build-net10 | ok | 1 |
| windows-net10 | ok | 13 |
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
| net48-pr | 5408 | 5408 | 0 | 0 | Completed |
| clipper2-net48 | 389 | 389 | 0 | 0 | Completed |
| windows-net10 | 6767 | 6767 | 0 | 0 | Completed |

Failures of the first run by name:

none in the result files

Hang or crash (from the logs):

none
