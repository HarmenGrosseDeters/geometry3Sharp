# BooleanCellGraph (`4A-1` Patch-Level Cell-Graph DFS)

Committed benchmark and large-scale differential verifier for Stage 3A (`4A-1`, [EXACT_MESH_PARTITION.md](../../docs/design/EXACT_MESH_PARTITION.md) §2): patch-level cell-graph DFS with connected-chain curve deduplication and filtered degree-4 `Orient3d` fast path inside `ExactMeshBoolean`.

## Command

```bash
dotnet build benchmarks/BooleanCellGraph/BooleanCellGraph.csproj -c Release -m:1
dotnet run --project benchmarks/BooleanCellGraph/BooleanCellGraph.csproj -c Release --no-build -- 12,24,48,96,192 3
```

Each case runs 1 warm-up per arm followed by `reps` order-balanced paired rounds (`reps = 3` for `12..48`, `1` for `96..192`, at least `5` for the two adverse rows) of `4A-1` OFF (`CellGraphMinMeshes = int.MaxValue`) vs `4A-1` ON (default thresholds `CellGraphMinMeshes = 2`, `CellGraphMinPatches = 64`), and asserts bit-identical FNV-1a 64-bit hashes over all output vertex coordinates (`DoubleToInt64Bits`) and triangle tuples.

## Measured Results (`2026-11-30`, `.NET 10.0`, Release, shared cloud VM)

| case | pieces | patches | cells | anchors | winding OFF | winding ON | winding speedup | total OFF | total ON | total speedup | chain / fast1 / fast2 / fallback | hash (bit-exact) |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---|---|
| `dense104_12` | 8,588 | 185 | 78 | 1 | 13.3 ms | 5.0 ms | 2.65× | 208.0 ms | 195.4 ms | 1.06× | 1,490 / 159 / 0 / 0 | `610c694678039935` |
| `dense104_24` | 23,424 | 729 | 275 | 1 | 70.3 ms | 13.1 ms | 5.36× | 432.1 ms | 333.6 ms | 1.30× | 4,363 / 680 / 0 / 0 | `6ed4f304d5580a76` |
| `dense104_48` | 82,268 | 4,904 | 1,701 | 1 | 364.8 ms | 36.9 ms | 9.90× | 1,077.5 ms | 759.1 ms | 1.42× | 15,859 / 4,801 / 0 / 0 | `261d03a18e190f1a` |
| `dense104_96` | 272,892 | 27,322 | 9,238 | 1 | 2,766.7 ms | 157.1 ms | 17.61× | 5,087.9 ms | 2,554.5 ms | 1.99× | 50,050 / 27,119 / 0 / 0 | `eb2a11ab504d33e5` |
| `dense104_192` | 861,508 | 119,598 | 40,125 | 1 | 15,233.9 ms | 641.1 ms | 23.76× | 22,300.1 ms | 8,062.3 ms | 2.77× | 146,553 / 119,203 / 0 / 0 | `8418c2e5f56d3892` |

## Adverse inputs (review of PR #1964)

Two rows follow the dense rows: `disjoint_3x60` (3 meshes of 60 disjoint spheres each, 180 components, so 180 anchor rays: the cell graph saves no ray and only adds its own build) and `boxgrid_4x4` (16 face-sharing unit boxes, coplanar opposite stacks on every inner face). The first version cast the anchor rays one after another, while the per-patch path casts one ray per patch in parallel; the anchors are now cast in parallel too, one independent exact ray per component into its own slot (`cg_anchor_rays`), and the DFS that combines them stays serial.

Before (`13751e56`, serial anchors) and after (parallel anchors), the same job on the same 4-core cloud VM, `-- 12,24,48 11` (medians of 11 paired rounds), two rounds each:

| case | winding OFF | winding ON before | winding ON after | total ON / OFF before | total ON / OFF after |
|---|---:|---:|---:|---:|---:|
| `disjoint_3x60` | 2.0 / 2.1 ms | 7.7 / 6.8 ms | 3.3 / 3.8 ms | 1.18 / 1.14 | 1.07 / 1.08 |
| `boxgrid_4x4` | 0.8 / 1.1 ms | 0.3 / 0.4 ms | 0.4 / 0.4 ms | 0.99 / 0.89 | 0.92 / 1.02 |
| `dense104_48` | 161.4 / 158.2 ms | 19.9 / 19.2 ms | 18.8 / 19.1 ms | 0.71 / 0.66 | 0.66 / 0.70 |

On `disjoint_3x60` the cell graph still costs about 1.5 ms more than the per-patch path (its build: stack deltas, boundary edges, cells; about 2 % of the boolean); the rays themselves now cost what they cost before. The totals vary by about 5 ms between rounds on this VM.

## Binary booleans (`CellGraphMinMeshes = 2`, `#1047` lever 1 & `#1630`, `2026-12-07`)

Windows x64, Intel Core i7-8700 @ 3.20 GHz, `.NET 10.0.401` Release, `DOTNET_PROCESSOR_COUNT=4`, `DOTNET_TieredPGO=0`, base `936a6fa5d` + `CellGraphMinMeshes = 2`.

(Measured on `936a6fa5d`; the code changed since in #2372, #2385 and #2394 (rounding of the `#1630` cases), #2384 and #2390 (the winding of the `#1047` case), so the times below are stale; the hashes and the speedup of the winding stage are not affected.)

### Command

```powershell
# PowerShell (on Linux/macOS prefix with DOTNET_PROCESSOR_COUNT=4 DOTNET_TieredPGO=0)
$env:DOTNET_PROCESSOR_COUNT = '4'; $env:DOTNET_TieredPGO = '0'
dotnet build benchmarks/BooleanCellGraph/BooleanCellGraph.csproj -c Release -m:1
dotnet run --project benchmarks/BooleanCellGraph/BooleanCellGraph.csproj -c Release --no-build -- --binary 11 3
dotnet run --project benchmarks/BooleanCellGraph/BooleanCellGraph.csproj -c Release --no-build -- --pair <case_42327>/A.off <case_42327>/B.off union 3
# Single-process #1047 check via BooleanComparison:
dotnet build benchmarks/BooleanComparison/BooleanComparison.csproj -c Release -m:1
dotnet benchmarks/BooleanComparison/bin/Release/net10.0/BooleanComparison.dll run <case_42327>/A.off <case_42327>/B.off union out.off
```

### Paired order-balanced results (median of 11 pairs for small cases, 3 pairs for `#1630` and `#1047`)

| case | pieces | patches | cells | anchors | winding OFF | winding ON | winding speedup | total OFF | total ON | total speedup | chain / fast1 / fast2 / fallback | hash (bit-exact) |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---|---|
| `bin_bars_6x6` (small connected > 64) | 3,024 | 84 | 49 | 1 | 0.8 ms | 0.5 ms | **1.63×** | 14.8 ms | 14.3 ms | 1.04× | 684 / 36 / 0 / 0 | `b6c2a5ac6007ad5e` |
| `bin_cyl20_2ulp` (small shifted cyl > 64) | 436 | 74 | 4 | 1 | 0.6 ms | 0.9 ms | 0.68× | 11.8 ms | 12.3 ms | 0.96× | 4 / 0 / 0 / 84 | `ae62e83e364b7e9e` |
| `bin_disjoint_2x35` (adverse > 64, 70 anchors) | 840 | 70 | 140 | 70 | 0.3 ms | 0.4 ms | 0.86× | 6.6 ms | 6.8 ms | 0.98× | 0 / 0 / 0 / 0 | `d01144bf3d9d59ff` |
| `cyl480_2ulp` (`#1630`, `n = 480`) | 9,636 | 1,700 | 4 | 1 | 26.4 ms | 11.3 ms | **2.35×** | 298.6 ms | 293.5 ms | 1.02× | 4 / 0 / 0 / 1,924 | `2cef1dcd00ddd23c` |
| `cyl960_2ulp` (`#1630`, `n = 960`) | 19,236 | 3,366 | 4 | 1 | 58.9 ms | 27.9 ms | **2.11×** | 647.4 ms | 625.8 ms | 1.03× | 4 / 0 / 0 / 3,844 | `0dd1d0a5e9dd3b9a` |
| `cyl1920_2ulp` (`#1630`, `n = 1,920`) | 38,436 | 6,704 | 4 | 1 | 186.5 ms | 43.2 ms | **4.32×** | 1,877.8 ms | 1,754.8 ms | 1.07× | 4 / 0 / 0 / 7,684 | `08c759a3a11d5ed2` |
| `42327_union` (`#1047`, Thingi10K 42327 + rotated copy) | 1,027,964 | 186,240 | 14,521 | 1 | 4,545.2 ms | 1,065.1 ms | **4.27×** | 20,510.2 ms | 16,318.9 ms | **1.26×** | 35,890 / 227 / 3 / 43,245 | `59e40992aa3f7c48` |

Single-process `BooleanComparison run` on `42327` union (4 cores, `DOTNET_TieredPGO=0`, 3 fresh processes): `14,739 / 14,904 / 14,947 ms` (median **`14,904 ms`**, `classification.winding` `1,083.6 ms`), SHA-256 byte-identical (`DEBDC8CDE8EA4A692428CD21D9BE6567E60A91EFD0E77A47C3BC1F62FA054CE3`) to the `CellGraphMinMeshes = 3` baseline (`22,094 / 26,816 / 26,933 ms`, `classification.winding` `5,459 ms`; the paired warm table above isolates the pure cell-graph delta without host background variance: `−3,480 ms` in winding, `−4,191 ms` / `−20.4%` total).

## Reading

- **Exactness:** Every size from 12 to 192 balls (up to 861,508 arrangement pieces and 40,125 cells) and every binary case (`bin_bars_6x6`, `bin_cyl20_2ulp`, `bin_disjoint_2x35`, `#1630` `cyl480..1920_2ulp`, `#1047` `42327_union`) matches per-patch exact ray casting **bit-for-bit** (`0` mismatches).
- **Winding speedup:** Exact anchor rays drop from `119,598` to `1` on `dense104_192` (`23.76×` winding, `2.77×` total), from `186,240` to `1` on `#1047` `42327_union` (`4.27×` winding, `1.26×` total), and from `6,704` to `1` on `#1630` `cyl1920_2ulp` (`4.32×` winding, turning `O(n^2)` winding linear in `n`).
- **Binary booleans (`nm == 2`):** Default `CellGraphMinMeshes = 2` activates from `64` patches when `CulledCount == 0`, all inputs are closed, and `sheetRole == null`. Small binary cases below `64` patches stay on per-patch rays (`0%` overhead); cases just above `64` patches (`70–84` patches, including the 70-anchor adverse case `bin_disjoint_2x35`) stay within `−0.5` to `+0.5 ms` of per-patch rays.
- **Unit-test timing (`24`-ball differential test):** `ExactBooleanCellGraphSlowTests.Dense104_24Balls_CellGraphMatchesPerPatchBitForBit` runs both ON and OFF in about `1.2 s` on Release (`net10.0`), so it carries no `Slow` trait; it stays in its own class for the narrowed Stryker filters.
