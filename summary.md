# Laptop CI, Windows part

commit: 09fc3bd3e542dc2bbc477372fce99b4f393f7d2a
base: a1006b0581d6a663b837294e04871bab4b25f8b0
dotnet SDK: 11.0.101
runtime for net10.0: .NET 10.0.16
processors: 28
changed files: 87, library: True, determinism: True
checkout files changed on this machine: 0

| step | result | minutes |
|---|---|---|
| net48-build-1 | ok | 0 |
| net48-pr | ok | 11 |
| clipper2-net48 | ok | 1 |
| bench-reporting | ok | 0 |
| net48-bench-smoke | ok | 1 |
| net48-bench-smoke-pwsh | not run (no PowerShell 7) | 0 |
| build-net10 | ok | 1 |
| windows-net10 | ok | 6 |
| det-build | ok | 0 |
| det-net10-parallel | ok | 1 |
| det-net10-serial | ok | 1 |
| det-net10-nohw | ok | 1 |
| det-net10-notiered | ok | 1 |
| det-net48-parallel | ok | 1 |
| det-net48-parallel2 | ok | 1 |
| det-net48-serial | ok | 1 |
| det-x86-build | ok | 0 |
| det-net48-x86 | ok | 1 |
| det-adversary-net48 | ok | 2 |

| result file | total | passed | failed | not run | outcome |
|---|---|---|---|---|---|
| net48-pr | 5734 | 5734 | 0 | 0 | Completed |
| clipper2-net48 | 389 | 389 | 0 | 0 | Completed |
| windows-net10 | 6909 | 6909 | 0 | 0 | Completed |

Failures of the first run by name:

none in the result files

Hang or crash (from the logs):

none
