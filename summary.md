# Laptop CI, Windows part

commit: c7427e67e5150425c0c357e177dad4d5be9f9bea
base: 3491e4fffcdc9dfe1d1db042d059263a7813d1a8
dotnet SDK: 11.0.101
runtime for net10.0: .NET 10.0.16
processors: 28
changed files: 48, library: True, determinism: True
checkout files changed on this machine: 0

| step | result | minutes |
|---|---|---|
| net48-build-1 | ok | 0 |
| net48-pr | FAIL | 22 |
| net48-pr-alone | ok | 1 |
| clipper2-net48 | ok | 1 |
| bench-reporting | ok | 0 |
| net48-bench-smoke | ok | 1 |
| net48-bench-smoke-pwsh | not run (no PowerShell 7) | 0 |
| build-net10 | ok | 1 |
| windows-net10 | FAIL | 11 |
| windows-net10-alone | ok | 0 |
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
| det-adversary-net48 | ok | 4 |

| result file | total | passed | failed | not run | outcome |
|---|---|---|---|---|---|
| net48-pr | 7310 | 7308 | 2 | 0 | Failed |
| clipper2-net48 | 389 | 389 | 0 | 0 | Completed |
| windows-net10 | 8511 | 8510 | 1 | 0 | Failed |

Repeated alone, net48-pr-alone:
- Passed, 00:00:01.6500000: geometry3Sharp.Tests.ReducerFlatFaceTimeTests.BoxOfManyCells_ReducesInTime
- Passed, 00:00:01.2490000: geometry3Sharp.Tests.RemesherFlatFaceTimeTests.BoxOfManyCells_RemeshesInTime

Repeated alone, windows-net10-alone:
- Passed, 00:00:01.0254329: geometry3Sharp.Tests.ReducerFlatFaceTimeTests.BoxOfManyCells_ReducesInTime

Failures of the first run by name:

- net48-pr: Failed: geometry3Sharp.Tests.ReducerFlatFaceTimeTests.BoxOfManyCells_ReducesInTime: stopped at 13326 triangles
- net48-pr: Failed: geometry3Sharp.Tests.RemesherFlatFaceTimeTests.BoxOfManyCells_RemeshesInTime: 3,5 s
- windows-net10: Failed: geometry3Sharp.Tests.ReducerFlatFaceTimeTests.BoxOfManyCells_ReducesInTime: stopped at 11404 triangles

Hang or crash (from the logs):

none
