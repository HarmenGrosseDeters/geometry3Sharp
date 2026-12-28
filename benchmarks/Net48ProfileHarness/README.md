# Net48ProfileHarness

Standalone multi-target console harness (`net10.0` and `net48`) for comparing `.NET Framework 4.8` against `.NET 10.0` on the same commit without modifying library code or adding a workflow.

## Cases

- `repair-report-apply`, `repair-report-self-intersect`, `repair-report-volume-iou`: the workloads from `MeshAutoRepairReportTests` (6 scenes with `CheckSelfIntersections = true` and `ResultVolumeSamples = 20000`, plus standalone `HasSelfIntersections` and `VolumeIoU`).
- `dmesh-property-open`, `dmesh-property-closed`: standalone port of the seeded random edit + full topology/snapshot checking suites from `DMesh3PropertyTests` (no xUnit dependency).
- `exact-bool-1..5`: `ExactMeshBoolean.Compute()` on 5 mesh pairs passed on the command line (via `--pair A B` or 10 positional paths; `--synthetic` runs 5 procedural solid pairs for smoke-checking). Meshes are read once before timing; by default both meshes are centered at the origin with `B` shifted by `(0.15, 0.10, 0.05) * maxDim` so arbitrary models overlap (pass `--raw-coords` to keep original coordinates).
- Kernel share micro-cases (all run the exact same `--kernel-calls` count, default `20000`):
  - `share-winding-exact` (`DMeshAABBTree3.WindingNumber`)
  - `share-winding-fast` (`DMeshAABBTree3.FastWindingNumber`)
  - `share-pred-insphere-bigint` (`ExactPredicates.InSphere` on nearly/exactly cospherical points forcing `insphere_bigint`)
  - `share-pred-orient3d-exact` (`ExactPredicates.Orient3d` on nearly/exactly coplanar points forcing the exact stage)
- `control-vertex-loop`: plain vertex loop using neither winding nor `BigInteger` nor exact predicates.

Each run starts with a canary check (`ExactMeshBoolean` union of `[0,2]^3` and `[1,3]x[0,2]^2`, expected exact volume `12.0`, closed and valid), printing `CANARY PASS` or exiting with code `1`. Each case then runs warm-up rounds (default `2`), repeated timed runs (default `7`), checks hash determinism across every round, prints median/min/max ms, median allocated bytes, and a 16-hex SHA-256 hash of the result.

## Build (both targets)

```text
dotnet build benchmarks/Net48ProfileHarness/Net48ProfileHarness.csproj -c Release
```

## Run & Compare (Windows, Release)

```powershell
# 1. net10.0 baseline
dotnet benchmarks/Net48ProfileHarness/bin/Release/net10.0/Net48ProfileHarness.dll `
  --warmup 2 --repeats 7 --kernel-calls 20000 `
  --pair p1a.stl p1b.stl --pair p2a.stl p2b.stl --pair p3a.stl p3b.stl --pair p4a.stl p4b.stl --pair p5a.stl p5b.stl `
  --out net10.json

# 2. net48 comparison (prints ratio net48/net10.0 and verifies identical hashes)
benchmarks/Net48ProfileHarness/bin/Release/net48/Net48ProfileHarness.exe `
  --warmup 2 --repeats 7 --kernel-calls 20000 `
  --pair p1a.stl p1b.stl --pair p2a.stl p2b.stl --pair p3a.stl p3b.stl --pair p4a.stl p4b.stl --pair p5a.stl p5b.stl `
  --compare net10.json --out net48.json
```

Pass `--raw-coords` to keep original file coordinates, or `--op intersection|difference` to change the boolean operation.
