# PartitionCoupledEscalationBenchmark

Measures real in-process **Before (`EnableCoupledEscalation = false`)** vs **After (`EnableCoupledEscalation = true`)** multi-material partitioning in `ExactMeshPartition` (single exact arrangement, single planar simplification, internal escalation only when baseline Policy R2 + optional `<= 4 ulp` thin-cell absorption are not clean).

All inputs are generated procedurally (zero mesh files):
- **`DevSet276` (`N = 276`):** `ContactAssemblyFixtures` (`Unit` + `RotUTM`), `CurvedSolids.Pairs` + 3rd intersecting box (`Unit` + `RotUTM`), `BooleanFuzzCases.ClosedFamilies` 3-mesh assemblies (`seeds 5000+`), and 4-kind procedural CAD/curved/coating/cavity assemblies (`seeds 9000+`, Unit + UTM).
- **`BlindSet200` (`N = 200`, unseen fresh seeds):** `BooleanFuzzCases.ClosedFamilies` 3-mesh assemblies (`seeds 6000+`, 140 scenes) and 4-kind procedural CAD assemblies (`seeds 9100+`, 60 scenes), never inspected while tuning the code.

Every run reports **all three** cleanliness metrics for both Before (`B0`) and After (`InProc Esc`):
- **`StrictNC`:** `MeshRobustRepair.NotCleanReason(ExtractMaterial(m), checkSelfIntersections: true) == ""` for every extracted material `m`.
- **`PinchNC`:** `NotCleanReason(..., checkSelfIntersections: false) == ""` and every connected component of `ExtractMaterial(m)` passes `NotCleanReason(comp, checkSelfIntersections: true) == ""`.
- **`RClean`:** `Compute() == true && RoundingClean == true` (exact zero degeneracies, crossings, `shared = 3`, inverted shells, cross-material nesting violations, and hard-cap drift violations).

## Command

```bash
dotnet run --project benchmarks/PartitionCoupledEscalationBenchmark -c Release -m:1 -p:BuildInParallel=false --disable-build-servers --
```

Flags: `--dev` (only `DevSet276`), `--blind` (only `BlindSet200`), `--absorb-only` (skip `AbsorbThinCells = false`).

## Measured Results (2026-12-02, .NET 10.0 Release, Linux x64)

### Unseen BlindSet200 (`C3[6000+] + C4[9100+]`, `N = 200`)

| Mode | Variant | Strict `NotClean == ""` | `PinchSafeNC` | `RoundingClean` | Med ms | P95 ms | Max ms | Total ms | `coupled_escalation` ms | Coll / 1V / 2V | B0-clean bit mismatches |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---|---:|
| `Absorb=true` | Before (`B0`) | `158/200 (79.0%)` | `163/200 (81.5%)` | `171/200 (85.5%)` | `8.0` | `420.5` | `1245` | `14714` | `0` | `0 / 0 / 0` | — |
| `Absorb=true` | After (`InProc Esc`) | **`179/200 (89.5%)`** (`+21/-0`) | **`188/200 (94.0%)`** | **`198/200 (99.0%)`** (`+27/-0`) | `8.0` | `586.3` | `2816` | `22190` | `7772` | `260 / 232 / 4` | **`0`** |
| `Absorb=false` | Before (`B0`) | `152/200 (76.0%)` | `157/200 (78.5%)` | `165/200 (82.5%)` | `6.0` | `390.8` | `1226` | `12204` | `0` | `0 / 0 / 0` | — |
| `Absorb=false` | After (`InProc Esc`) | **`179/200 (89.5%)`** (`+27/-0`) | **`187/200 (93.5%)`** | **`197/200 (98.5%)`** (`+32/-0`) | `4.0` | `534.8` | `2110` | `19678` | `7370` | `278 / 259 / 9` | **`0`** |

### DevSet276 (`C1 + C2 + C3[5000+] + C4[9000+]`, `N = 276`)

| Mode | Variant | Strict `NotClean == ""` | `PinchSafeNC` | `RoundingClean` | Med ms | P95 ms | Max ms | Total ms | `coupled_escalation` ms | Coll / 1V / 2V | B0-clean bit mismatches |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---|---:|
| `Absorb=true` | Before (`B0`) | `206/276 (74.6%)` | `216/276 (78.3%)` | `230/276 (83.3%)` | `11.0` | `1208.8` | `8883` | `71796` | `0` | `0 / 0 / 0` | — |
| `Absorb=true` | After (`InProc Esc`) | **`235/276 (85.1%)`** (`+29/-0`) | **`250/276 (90.6%)`** | **`269/276 (97.5%)`** (`+39/-0`) | `11.0` | `1555.8` | `10556` | `93049` | `22160` | `715 / 526 / 44` | **`0`** |
| `Absorb=false` | Before (`B0`) | `196/276 (71.0%)` | `205/276 (74.3%)` | `219/276 (79.3%)` | `11.0` | `828.5` | `6623` | `54559` | `0` | `0 / 0 / 0` | — |
| `Absorb=false` | After (`InProc Esc`) | **`221/276 (80.1%)`** (`+25/-0`) | **`244/276 (88.4%)`** | **`263/276 (95.3%)`** (`+44/-0`) | `9.0` | `2340.5` | `9075` | `88520` | `34262` | `664 / 750 / 45` | **`0`** |

Key takeaways:
- **Zero regressions** across all 952 measured runs (`0` `StrictNC` regressions, `0` `RClean` regressions, `0` cross-material nesting violations, and `0` bit-mismatches on all `B0`-clean scenes).
- On the unseen `BlindSet200` (`Absorb=true`), strict `NotCleanReason == ""` improves from `79.0%` to `89.5%` (`+10.5 pp`, `+21/-0`), and `RoundingClean` improves from `85.5%` to `99.0%` (`+13.5 pp`, `+27/-0`), spending `7.77 s` total in `coupled_escalation` across the 29 escalated scenes (`0 ms` on the 171 `B0`-clean scenes).
