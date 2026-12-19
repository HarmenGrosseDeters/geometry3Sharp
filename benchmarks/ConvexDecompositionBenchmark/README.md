# ConvexDecompositionBenchmark

Benchmarks and pre-registration harness for `gs.MeshConvexDecomposition` (issue `#3084`).

All procedural fixtures are generated at runtime; no mesh files are stored in the repository.

## Commands

```bash
# Milestone-0 cut-cost probes (15-cut / 16-piece tree)
dotnet run --project benchmarks/ConvexDecompositionBenchmark -c Release -- --probe-partition
dotnet run --project benchmarks/ConvexDecompositionBenchmark -c Release -- --probe-cut

# Interleaved procedural A/B suite (Mcts/Greedy, Auto/WorldAxes, CertOn/CertOff)
dotnet run --project benchmarks/ConvexDecompositionBenchmark -c Release -- --ab

# Pre-registered Thingi10K + CoACD black-box comparison (local datasets only)
dotnet run --project benchmarks/ConvexDecompositionBenchmark -c Release -- \
  --thingi <thingi_dir> --coacd <coacd_bin> --out results.csv --seed 3084 --threads 1
```

## Milestone-0 Cut-Cost Probe Results (`net10.0` Release, Linux)

Gate: `Torus_12k` 15-cut tree `<= 3,000 ms` with 100% clean watertight pieces.

### Option 1C: `ExactMeshPartition([piece, halfBox])` — FAIL

Command: `dotnet run --project benchmarks/ConvexDecompositionBenchmark -c Release -- --probe-partition`

| Fixture | Tris | Cuts | Pieces | TotalCutMs | MedianCutMs | MaxCutMs | Clean | Fail | RelVolErr | HullMs | TotalHullVerts |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| `LBracket` | 28 | 15 | 16 | 363.1 | 9.8 | 216.4 | 16/16 | 0 | 4.81E-013 | 18.5 | 209 |
| `HollowOpenBox` | 32 | 15 | 16 | 354.5 | 8.3 | 162.0 | 16/16 | 0 | 3.97E-012 | 18.9 | 228 |
| `SlottedToaster` | 44 | 15 | 16 | 675.9 | 15.2 | 252.5 | 16/16 | 0 | 3.81E-012 | 31.0 | 260 |
| `Torus_2k` | 1920 | 15 | 16 | 3205.7 | 56.1 | 2391.2 | 16/16 | 0 | 1.95E-011 | 192.1 | 1429 |
| `Torus_12k` | 12000 | 15 | 16 | 7316.8 | 87.8 | 5787.2 | 16/16 | 0 | 1.10E-011 | 238.4 | 5103 |
| `NestedHollowSphere` | 12696 | 15 | 16 | 1295.5 | 61.6 | 251.5 | 16/16 | 0 | 4.81E-014 | 141.8 | 5020 |

### Option 1B: `MeshConvexDecomposition.ExactPlaneCut` — PASS

Command: `dotnet run --project benchmarks/ConvexDecompositionBenchmark -c Release -- --probe-cut`

| Fixture | Tris | Cuts | Pieces | TotalCutMs | MedianCutMs | MaxCutMs | Clean | Fail | RelVolErr | HullMs | TotalHullVerts |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| `LBracket` | 28 | 15 | 16 | 59.0 | 3.1 | 12.0 | 16/16 | 0 | 1.27E-016 | 14.1 | 193 |
| `HollowOpenBox` | 32 | 15 | 16 | 56.3 | 2.9 | 8.1 | 16/16 | 0 | 8.71E-016 | 13.0 | 206 |
| `SlottedToaster` | 44 | 15 | 16 | 107.9 | 5.5 | 21.3 | 16/16 | 0 | 2.28E-016 | 20.4 | 229 |
| `Torus_2k` | 1920 | 15 | 16 | 629.7 | 25.4 | 261.9 | 16/16 | 0 | 1.49E-015 | 171.3 | 1361 |
| `Torus_12k` | 12000 | 15 | 16 | 1246.4 | 32.7 | 643.1 | 16/16 | 0 | 8.47E-015 | 400.4 | 4957 |
| `NestedHollowSphere` | 12696 | 15 | 16 | 953.4 | 55.7 | 150.7 | 16/16 | 0 | 4.82E-014 | 393.1 | 5019 |

## Interleaved Procedural A/B Results (`net10.0` Release, Linux)

Command: `dotnet run --project benchmarks/ConvexDecompositionBenchmark -c Release -- --ab` (`MaxThreads = 1`, alternating run order per fixture).

### A: `Mcts` vs `Greedy` (`Auto`, certified)

| Fixture | Tris | Tau | Config | Status | Hulls | MaxRelConc | HullVol/InVol | CleanParts | CleanHulls | WallMs |
|---|---:|---:|---|---|---:|---:|---:|---|---|---:|
| `LBracket` | 28 | 0.05 | Mcts | Success | 2 | 0.0000 | 1.000 | yes | yes | 539.2 |
| `LBracket` | 28 | 0.05 | Greedy | Success | 2 | 0.0000 | 1.000 | yes | yes | 104.5 |
| `HollowOpenBox` | 32 | 0.05 | Mcts | Success | 4 | 0.0000 | 1.000 | yes | yes | 585.0 |
| `HollowOpenBox` | 32 | 0.05 | Greedy | Success | 4 | 0.0325 | 1.054 | yes | yes | 656.8 |
| `HollowOpenBox_Rot` | 32 | 0.05 | Mcts | Success | 4 | 0.0013 | 1.000 | yes | yes | 1399.3 |
| `HollowOpenBox_Rot` | 32 | 0.05 | Greedy | Success | 32 | 0.0280 | 1.032 | yes | yes | 44114.4 |
| `SlottedToaster` | 44 | 0.05 | Mcts | Success | 10 | 0.0149 | 1.003 | yes | yes | 2085.6 |
| `SlottedToaster` | 44 | 0.05 | Greedy | Success | 3 | 0.0446 | 1.231 | yes | yes | 401.3 |
| `Arch` | 28 | 0.05 | Mcts | Success | 3 | 0.0000 | 1.000 | yes | yes | 259.6 |
| `Arch` | 28 | 0.05 | Greedy | Success | 3 | 0.0010 | 1.000 | yes | yes | 268.9 |
| `HollowCube` | 24 | 0.05 | Mcts | Success | 10 | 0.0321 | 1.025 | yes | yes | 1613.1 |
| `HollowCube` | 24 | 0.05 | Greedy | Success | 7 | 0.0255 | 1.038 | yes | yes | 1063.6 |
| `Torus_576` | 576 | 0.06 | Mcts | Success | 11 | 0.0305 | 1.042 | yes | yes | 8164.9 |
| `Torus_576` | 576 | 0.06 | Greedy | Success | 7 | 0.0556 | 1.108 | yes | yes | 3427.1 |
| `NestedHollowSphere` | 600 | 0.16 | Mcts | BudgetExceeded | 19 | 0.2206 | 1.269 | yes | yes | 27224.8 |
| `NestedHollowSphere` | 600 | 0.16 | Greedy | Success | 22 | 0.1399 | 1.136 | yes | yes | 16141.4 |

An earlier run of Suite A also captured `Torus_2k` (`1920` tris, `tau = 0.05`) before the run was canceled on `NestedHollowSphere(12)`: `Mcts` `Success` (`26` hulls, `0.0393`, `1.049`, `23454.8 ms`) vs `Greedy` `BudgetExceeded` (`59` hulls, `0.2392`, `1.102`, `97673.8 ms`), both with clean parts and hulls.

### B: `Auto` vs `WorldAxes` (`Mcts`, certified)

| Fixture | Tris | Tau | Config | Status | Hulls | MaxRelConc | HullVol/InVol | CleanParts | CleanHulls | WallMs |
|---|---:|---:|---|---|---:|---:|---:|---|---|---:|
| `LBracket` | 28 | 0.05 | Auto | Success | 2 | 0.0000 | 1.000 | yes | yes | 227.7 |
| `LBracket` | 28 | 0.05 | WorldAxes | Success | 2 | 0.0068 | 1.001 | yes | yes | 580.3 |
| `HollowOpenBox` | 32 | 0.05 | Auto | Success | 4 | 0.0000 | 1.000 | yes | yes | 514.4 |
| `HollowOpenBox` | 32 | 0.05 | WorldAxes | Success | 4 | 0.0328 | 1.061 | yes | yes | 294.1 |
| `HollowOpenBox_Rot` | 32 | 0.05 | Auto | Success | 4 | 0.0013 | 1.000 | yes | yes | 1047.7 |
| `HollowOpenBox_Rot` | 32 | 0.05 | WorldAxes | Success | 48 | 0.0494 | 1.099 | yes | yes | 14373.0 |
| `SlottedToaster` | 44 | 0.05 | Auto | Success | 10 | 0.0149 | 1.003 | yes | yes | 2071.0 |
| `SlottedToaster` | 44 | 0.05 | WorldAxes | Success | 12 | 0.0431 | 1.171 | yes | yes | 2148.2 |
| `Arch` | 28 | 0.05 | Auto | Success | 3 | 0.0000 | 1.000 | yes | yes | 264.6 |
| `Arch` | 28 | 0.05 | WorldAxes | Success | 3 | 0.0214 | 1.019 | yes | yes | 131.7 |
| `HollowCube` | 24 | 0.05 | Auto | Success | 10 | 0.0321 | 1.025 | yes | yes | 1618.6 |
| `HollowCube` | 24 | 0.05 | WorldAxes | Success | 21 | 0.0500 | 1.034 | yes | yes | 2770.1 |
| `Torus_576` | 576 | 0.06 | Auto | Success | 11 | 0.0305 | 1.042 | yes | yes | 8017.9 |
| `Torus_576` | 576 | 0.06 | WorldAxes | Success | 24 | 0.0570 | 1.100 | yes | yes | 14225.3 |
| `NestedHollowSphere` | 600 | 0.16 | Auto | BudgetExceeded | 19 | 0.2206 | 1.269 | yes | yes | 27301.7 |
| `NestedHollowSphere` | 600 | 0.16 | WorldAxes | BudgetExceeded | 64 | 0.2224 | 1.276 | yes | yes | 162837.9 |

### C: `CertOn` vs `CertOff` (`Mcts`, `Auto`)

| Fixture | Tris | Tau | Config | Status | Hulls | MaxRelConc | HullVol/InVol | CleanParts | CleanHulls | WallMs |
|---|---:|---:|---|---|---:|---:|---:|---|---|---:|
| `LBracket` | 28 | 0.05 | CertOn | Success | 2 | 0.0000 | 1.000 | yes | yes | 223.8 |
| `LBracket` | 28 | 0.05 | CertOff | Success | 2 | 0.0000 | 1.000 | yes | yes | 241.1 |
| `HollowOpenBox` | 32 | 0.05 | CertOn | Success | 4 | 0.0000 | 1.000 | yes | yes | 494.9 |
| `HollowOpenBox` | 32 | 0.05 | CertOff | Success | 4 | 0.0000 | 1.000 | yes | yes | 519.7 |
| `HollowOpenBox_Rot` | 32 | 0.05 | CertOn | Success | 4 | 0.0013 | 1.000 | yes | yes | 1082.6 |
| `HollowOpenBox_Rot` | 32 | 0.05 | CertOff | Success | 4 | 0.0013 | 1.000 | yes | yes | 964.9 |
| `SlottedToaster` | 44 | 0.05 | CertOn | Success | 10 | 0.0149 | 1.003 | yes | yes | 2165.2 |
| `SlottedToaster` | 44 | 0.05 | CertOff | Success | 10 | 0.0141 | 1.003 | yes | yes | 2138.8 |
| `Arch` | 28 | 0.05 | CertOn | Success | 3 | 0.0000 | 1.000 | yes | yes | 271.7 |
| `Arch` | 28 | 0.05 | CertOff | Success | 3 | 0.0000 | 1.000 | yes | yes | 260.0 |
| `HollowCube` | 24 | 0.05 | CertOn | Success | 10 | 0.0321 | 1.025 | yes | yes | 1645.0 |
| `HollowCube` | 24 | 0.05 | CertOff | Success | 10 | 0.0313 | 1.025 | yes | yes | 1637.7 |
| `Torus_576` | 576 | 0.06 | CertOn | Success | 11 | 0.0305 | 1.042 | yes | yes | 8166.7 |
| `Torus_576` | 576 | 0.06 | CertOff | Success | 10 | 0.0577 | 1.060 | yes | yes | 8119.4 |
| `NestedHollowSphere` | 600 | 0.16 | CertOn | BudgetExceeded | 19 | 0.2206 | 1.269 | yes | yes | 27174.9 |
| `NestedHollowSphere` | 600 | 0.16 | CertOff | BudgetExceeded | 16 | 0.2206 | 1.277 | yes | yes | 22870.4 |

## Thingi10K + CoACD Harness

The `--thingi` mode implements the pre-registered strata from issue `#3084`: Stratum A (`<= 2k` tris, `n=50`), Stratum B (`2k-10k` tris, `n=50`), Stratum C (`10k-30k` tris, `n=20`, `60 s` cap), and `10` convex controls, with clean-solid pre-filtering via `MeshRobustRepair.NotCleanReason` and interleaved runs against an external CoACD binary (`--preprocess-mode off`). Neither Thingi10K nor a CoACD binary is present in this environment, so real-data comparison remains to be executed on a machine with both installed.
