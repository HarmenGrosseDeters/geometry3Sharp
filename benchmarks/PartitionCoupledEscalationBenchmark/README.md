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

## Measured Results (2026-12-05, .NET 10.0 Release, Linux x64, 2 vCPU)

### Unseen BlindSet200 (`C3[6000+] + C4[9100+]`, `N = 200`)

| Mode | Variant | Strict `NotClean == ""` | `PinchSafeNC` | `RoundingClean` | Med ms | P95 ms | Max ms | Total ms | `coupled_escalation` ms | Coll / 1V / 2V | `nv` | B0-clean bit mismatches |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---|---:|---:|
| `Absorb=true` | Before (`B0`) | `158/200 (79.0%)` | `163/200 (81.5%)` | `171/200 (85.5%)` | `8.0` | `415.4` | `1229` | `13795` | `0` | `0 / 0 / 0` | `0` | — |
| `Absorb=true` | After (`InProc Esc`) | **`179/200 (89.5%)`** (`+21/-0`) | **`188/200 (94.0%)`** | **`198/200 (99.0%)`** (`+27/-0`) | `7.0` | `687.2` | `3039` | `23637` | `9827` | `260 / 232 / 4` | `0` | **`0`** |
| `Absorb=false` | Before (`B0`) | `152/200 (76.0%)` | `157/200 (78.5%)` | `165/200 (82.5%)` | `5.5` | `387.8` | `1250` | `12221` | `0` | `0 / 0 / 0` | `0` | — |
| `Absorb=false` | After (`InProc Esc`) | **`179/200 (89.5%)`** (`+27/-0`) | **`188/200 (94.0%)`** | **`198/200 (99.0%)`** (`+33/-0`) | `6.5` | `627.3` | `2435` | `22342` | `10109` | `278 / 255 / 9` | `0` | **`0`** |

### DevSet276 (`C1 + C2 + C3[5000+] + C4[9000+]`, `N = 276`)

| Mode | Variant | Strict `NotClean == ""` | `PinchSafeNC` | `RoundingClean` | Med ms | P95 ms | Max ms | Total ms | `coupled_escalation` ms | Coll / 1V / 2V | `nv` | B0-clean bit mismatches |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---|---:|---:|
| `Absorb=true` | Before (`B0`) | `206/276 (74.6%)` | `216/276 (78.3%)` | `230/276 (83.3%)` | `8.5` | `1222.2` | `8143` | `71108` | `0` | `0 / 0 / 0` | `0` | — |
| `Absorb=true` | After (`InProc Esc`) | **`233/276 (84.4%)`** (`+27/-0`) | **`248/276 (89.9%)`** | **`267/276 (96.7%)`** (`+37/-0`) | `9.0` | `1542.0` | `10303` | `92666` | `22871` | `710 / 520 / 18` | `0` | **`0`** |
| `Absorb=false` | Before (`B0`) | `196/276 (71.0%)` | `205/276 (74.3%)` | `219/276 (79.3%)` | `8.0` | `793.8` | `6627` | `55000` | `0` | `0 / 0 / 0` | `0` | — |
| `Absorb=false` | After (`InProc Esc`) | **`221/276 (80.1%)`** (`+25/-0`) | **`242/276 (87.7%)`** | **`261/276 (94.6%)`** (`+42/-0`) | `8.0` | `2555.5` | `9320` | `92956` | `37977` | `660 / 753 / 34` | `0` | **`0`** |

### Curved-Sandwich Worst-Case Scaling (Family C, `gap = 80 ulp(3)`, `Sphere3Generator_NormalizedCube`, `R = 0.7`)

With $O(\deg)$ incremental shell volumes (`ExactInterval` + lazy `ExactDyadic` + `VertToTris`) and global caps (`MaxTotalJointProbes = 131072`, `MaxTotalCollapseAttempts = 4096`):

| `EdgeVertices` | Input tris | `coupled_escalation` ms (After, 2 vCPU) | `coupled_escalation` ms (Before, 4 vCPU) | `joint_probes` | `collapse_attempts` | `shell_vol_tris` |
|---:|---:|---:|---:|---:|---:|---:|
| `7` | `456` | `568` | — | `131,072` | `1,262` | `336,555` |
| `10` | `996` | `595` | — | `131,072` | `1,982` | `357,764` |
| `12` | `1,476` | `546` | — | `131,072` | `2,366` | `358,357` |
| `20` | `4,356` | `605` | — | `131,072` | `4,096` | `363,534` |
| `24` | `6,372` | `609` | `19,700` | `131,072` | `4,096` | `379,329` |
| `40` | `18,276` | **`861`** | `32,500` | `131,072` | `4,096` | `385,601` |

Key takeaways:
- **Zero regressions** across all 952 measured runs (`0` `StrictNC` regressions, `0` `RClean` regressions, `0` cross-material nesting violations with exact `BigInteger` rational barycentres and `0` pairwise `ExactMeshBoolean.Operations.Intersection` overlaps across all 79 escalated-clean `DevSet276` scenes, and `0` bit-mismatches on all `B0`-clean scenes).
- On the unseen `BlindSet200` (`Absorb=true`), strict `NotCleanReason == ""` improves from `79.0%` to `89.5%` (`+10.5 pp`, `+21/-0`), and `RoundingClean` improves from `85.5%` to `99.0%` (`+13.5 pp`, `+27/-0`), spending `9.83 s` total in `coupled_escalation` across the 29 escalated scenes (`0 ms` on the 171 `B0`-clean scenes).
- On the worst-case failing curved sandwich (`EdgeVertices = 40`, `18,276` triangles), `coupled_escalation` drops from `32.5 s` to **`0.86 s`** (~38× faster), with `shell_vol_tris` growing only `1.15×` across a `40.1×` increase in input triangles.
