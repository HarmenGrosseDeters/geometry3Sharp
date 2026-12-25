# MinkowskiSumBenchmark

Benchmark for `ExactMeshMinkowskiSum` (`docs/internal/design/EXACT_MINKOWSKI_SUM.md`, issue #3077). No mesh files are committed; pass a local Thingi10K directory via `--dir`.

## Usage

```bash
dotnet run -c Release --project benchmarks/MinkowskiSumBenchmark -- --canaries-only
dotnet run -c Release --project benchmarks/MinkowskiSumBenchmark -- --dir <thingi10k-dir> --tool cube --scale 0.02 --mode ab --max-tris 2500 --timeout-sec 60
```

## Flags

- `--dir <path>`: directory containing `*.stl`, `*.off`, or `*.obj` meshes (not committed).
- `--tool cube|tet|ico`: convex tool shape scaled to `--scale` times the part's bounding-box diagonal (default `cube`, `0.02`).
- `--mode single|tree2|tree8|ab`: `SingleArrangement`, Morton `HierarchicalTree` (`TreeGroupSize = 2` or `8`; the library default is `4`), or interleaved `ab`.
- `--max-tris <N>`: maximum input triangle count (default `2500`).
- `--timeout-sec <S>`: per-run cancellation timeout in seconds (default `60`).
- `--repair-open`: optional separate stratum repairing open/inverted inputs via `MeshRobustRepair` before running.
- `--pow2-checks <N>`: number of closed models verified bit-for-bit under `2^-10` and `2^10` scaling (default `3`).
- `--canaries-only`: run only the procedural canaries (`cube+cube`, `lshape+cube`, `icosphere320+cube`, `sphere300+ico12`, `sphere300+cube`).
- Note: the benchmark sets `MaxPatchHulls = 20000` (library default `6000`) and `MaxArrangementPieces = 0` (library default `4000000`, cumulative across all union calls) to measure the curved-mesh scaling knee beyond the default budgets.

## Joined convex patches and groups of 4 (measured 2026-12-22)

Ten Thingi10K models with 1,214 to 16,528 triangles, cube and icosahedron of 1 % of the diagonal, limits lifted, one process on a 4-core cloud machine. "Before" is one hull per coplanar patch and `TreeGroupSize = 8`; "after" is the default (`JoinConvexPatches`, `TreeGroupSize = 4`, the double filter of `ConvexHull3.ComputeExactGrid` in both). Both are clean in all 20 cases. "Points" counts disagreements between the two solids at 10,000 points per case, 1e-2 to 1e-7 of the diagonal beside the surfaces. Times are a pilot on a machine that also ran other work; the verdict on speed comes from a runner.

| Model | Tool | Hulls before | after | Time before (s) | after | Factor | Triangles before | after | Rel. volume difference | Points |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| 99467 | cube | 1375 | 109 | 6.7 | 0.8 | 8.4 | 6136 | 4068 | `-7.5E-015` | 0 |
| 99467 | ico | 1375 | 109 | 6.6 | 1.5 | 4.4 | 14794 | 9524 | `9.8E-011` | 0 |
| 99468 | cube | 1376 | 110 | 6.0 | 0.8 | 7.5 | 6208 | 4148 | `-5.8E-015` | 0 |
| 99468 | ico | 1376 | 110 | 5.2 | 1.0 | 5.2 | 11030 | 9084 | `-3.7E-011` | 0 |
| 107068 | cube | 500 | 132 | 2.4 | 0.5 | 4.8 | 3412 | 1830 | `1.1E-016` | 0 |
| 107068 | ico | 500 | 132 | 2.0 | 1.0 | 2.0 | 6738 | 4964 | `1.1E-013` | 0 |
| 112230 | cube | 1220 | 462 | 4.4 | 2.0 | 2.2 | 5830 | 4244 | `2.7E-009` | 5 |
| 112230 | ico | 1220 | 462 | 10.7 | 2.8 | 3.8 | 10264 | 8842 | `3.0E-013` | 0 |
| 904481 | cube | 1096 | 382 | 4.8 | 1.5 | 3.2 | 6978 | 6376 | `1.5E-012` | 0 |
| 904481 | ico | 1096 | 382 | 4.3 | 1.9 | 2.3 | 7300 | 6998 | `5.5E-011` | 0 |
| 213388 | cube | 2807 | 1016 | 9.9 | 3.7 | 2.7 | 11324 | 10350 | `1.5E-012` | 0 |
| 213388 | ico | 2807 | 1016 | 7.0 | 3.7 | 1.9 | 14218 | 12434 | `1.9E-010` | 0 |
| 51139 | cube | 2287 | 1106 | 7.5 | 3.9 | 1.9 | 8328 | 7032 | `-3.9E-016` | 0 |
| 51139 | ico | 2287 | 1106 | 13.2 | 11.7 | 1.1 | 49522 | 43914 | `-1.6E-011` | 0 |
| 263199 | cube | 2835 | 1109 | 12.6 | 3.4 | 3.7 | 11932 | 9818 | `4.3E-014` | 0 |
| 263199 | ico | 2835 | 1109 | 10.1 | 6.8 | 1.5 | 48404 | 36134 | `-9.8E-012` | 0 |
| 38781 | cube | 6050 | 1242 | 19.8 | 4.1 | 4.8 | 48120 | 25402 | `4.3E-015` | 0 |
| 38781 | ico | 6050 | 1242 | 19.8 | 10.3 | 1.9 | 78190 | 54222 | `-2.8E-011` | 1 |
| 1601406 | cube | 14507 | 5472 | 30.6 | 18.4 | 1.7 | 69614 | 69420 | `-1.4E-011` | 0 |
| 1601406 | ico | 14507 | 5472 | 27.8 | 14.3 | 1.9 | 83152 | 80326 | `3.9E-011` | 0 |

- The 5 and 1 differing points (112230 cube, 38781 ico) lie within the displacement that `SafeRounding` may use. On 112230 the volumes before the last rounding vary by 5e-10 of the volume over the group sizes 2 to 16 with one hull per patch and by 5e-12 with joined patches: fewer union levels round less.
- What is left is the exact union: about three quarters of the time. Pieces wholly inside others do not exist beyond coplanar leftovers ([EXACT_MINKOWSKI_SUM.md](../../docs/internal/design/EXACT_MINKOWSKI_SUM.md) 3.6).

## Results (measured 2026-12-18, Release, `net10.0`, local Thingi10K STLs)

No local paths or mesh files are committed; `<thingi10k-dir>` stands for the local STL directory.

### Procedural Canaries

Command: `dotnet run --project benchmarks/MinkowskiSumBenchmark/MinkowskiSumBenchmark.csproj -c Release -- --canaries-only` (also repeated at the start of every real-data run below; values from the interleaved A/B run).

| Canary | TrisA | Patches | Path | Status | ms | OutTris | Clean | ExactVol == Expected | RelDiff | SupErr | Mem |
|---|---:|---:|---|---|---:|---:|---|---|---:|---:|---|
| `cube+cube` | 12 | 0 | `ConvexConvex` | `Success` | 177 | 12 | clean | True | `0.00E+00` | `0.00E+00` | 0/60 |
| `lshape+cube` | 24 | 10 | `BoundaryPatchSweep` | `Success` | 370 | 114 | clean | True | `0.00E+00` | `4.44E-16` | 0/60 |
| `icosphere320+cube` (5%) | 320 | 0 | `ConvexConvex` | `Success` | 175 | 428 | clean | n/a | `9.39E-17` | `8.88E-16` | 0/59 |
| `sphere300+ico12` (5%, `CubeMapping`) | 300 | 246 | `BoundaryPatchSweep` | `Success` | 2722 | 572 | clean | n/a | `0.00E+00` | `1.78E-15` | 0/60 |
| `sphere300+cube` (5%, `CubeMapping`) | 300 | 246 | `BoundaryPatchSweep` | `Success` | 1430 | 588 | clean | n/a | `0.00E+00` | `1.78E-15` | 0/60 |

`Sphere3Generator_NormalizedCube` (`CubeMapping`) bends quad diagonals by ~1 ulp, so zero-tolerance convexity routes it through `BoundaryPatchSweep` (246 patches; 2.72 s with `ico12` vs 4.5 s in the [MESH_OFFSET.md](https://github.com/HarmenGrosseDeters/geometry3Sharp/blob/f30fc4b172493fbbe0a9ee4e6cbbd556a96aa0eb/docs/internal/design/MESH_OFFSET.md) §5.1 probe). `icosphere320` is strictly convex and takes `ConvexConvex` in 175 ms.

### Interleaved A/B (`single` vs `tree2` vs `tree8`, `cube` at 2% diagonal, `<= 1,300` tris)

Command: `dotnet run --project benchmarks/MinkowskiSumBenchmark/MinkowskiSumBenchmark.csproj -c Release -- --dir <thingi10k-dir> --tool cube --scale 0.02 --mode ab --max-tris 1300 --timeout-sec 60 --pow2-checks 0`

| Model | Tris | Patches | Mode | Status | ms (part/hull/union) | OutTris | Clean | RelDiff | VsSingle | SupErr | Mem | ExactIn | SingleEx |
|---|---:|---:|---|---|---:|---:|---|---:|---:|---:|---|---|---|
| `105338.stl` | 1044 | 684 | `single` | `Success` | 18739 (24/685/17925) | 3156 | clean | `8.57E-15` | - | `7.11E-15` | 0/60 | False | False |
| `105338.stl` | 1044 | 684 | `tree2` | `Success` | 5502 (6/652/4797) | 2322 | clean | `1.13E-15` | `1.30E-15` | `7.11E-15` | 0/60 | False | False |
| `105338.stl` | 1044 | 684 | `tree8` | `Success` | 3921 (6/666/3200) | 2300 | clean | `1.13E-15` | `1.30E-15` | `7.11E-15` | 0/60 | False | False |
| `89518.stl` | 1048 | 1021 | `single` | `Success` | 39586 (5/823/38607) | 3092 | clean | `1.28E-12` | - | `7.11E-15` | 0/60 | False | False |
| `89518.stl` | 1048 | 1021 | `tree2` | `Success` | 7781 (23/873/6483) | 4344 | clean | `2.34E-18` | `3.89E-12` | `7.11E-15` | 0/60 | False | False |
| `89518.stl` | 1048 | 1021 | `tree8` | `Success` | 6293 (5/873/5014) | 4162 | clean | `2.21E-18` | `4.63E-12` | `7.11E-15` | 0/60 | False | False |
| `106705.stl` | 1090 | 767 | `single` | `Success` | 9607 (5/582/8899) | 4514 | clean | `2.64E-18` | - | `1.42E-14` | 0/60 | False | False |
| `106705.stl` | 1090 | 767 | `tree2` | `Success` | 6069 (5/611/5207) | 4684 | clean | `6.26E-18` | `6.02E-13` | `1.42E-14` | 0/60 | False | False |
| `106705.stl` | 1090 | 767 | `tree8` | `Success` | 5098 (5/619/4218) | 4374 | clean | `5.60E-18` | `3.58E-13` | `1.42E-14` | 0/60 | False | False |
| `212133.stl` | 1152 | 886 | `single` | `Success` | 7461 (44/714/6491) | 4182 | clean | `3.60E-18` | - | `2.22E-16` | 0/59 | False | False |
| `212133.stl` | 1152 | 886 | `tree2` | `Success` | 5638 (5/747/4775) | 4322 | clean | `2.51E-13` | `1.12E-11` | `2.22E-16` | 0/59 | False | False |
| `212133.stl` | 1152 | 886 | `tree8` | `Success` | 4633 (25/713/3779) | 4248 | clean | `2.51E-13` | `8.38E-14` | `2.22E-16` | 0/59 | False | False |
| `107068.stl` | 1214 | 500 | `single` | `Cancelled` | 110289 (5/386/0) | 0 | - | `0.00E+00` | - | `0.00E+00` | 0/0 | False | False |
| `107068.stl` | 1214 | 500 | `tree2` | `Success` | 3639 (5/437/3119) | 3394 | clean | `0.00E+00` | - | `1.42E-14` | 0/59 | False | False |
| `107068.stl` | 1214 | 500 | `tree8` | `Success` | 5186 (5/746/4339) | 3412 | clean | `0.00E+00` | - | `1.42E-14` | 0/59 | False | False |
| `196194.stl` | 1254 | 894 | `single` | `Cancelled` | 65469 (6/1155/0) | 0 | - | `0.00E+00` | - | `0.00E+00` | 0/0 | False | False |
| `196194.stl` | 1254 | 894 | `tree2` | `Success` | 5310 (23/820/4401) | 2540 | clean | `1.86E-16` | - | `2.84E-14` | 0/60 | False | False |
| `196194.stl` | 1254 | 894 | `tree8` | `Success` | 5544 (6/808/4667) | 2422 | clean | `2.05E-16` | - | `2.84E-14` | 0/60 | False | False |

Summary: `SingleArrangement` (4 ok, 2 cancelled): median `14173.0 ms`, max `39586 ms`. `HierarchicalTree(g=2)` (6 ok): median `5570.0 ms`, max `7781 ms`, `2.49x` median speedup vs single, max `|V_tree - V_single|/V_single = 1.12E-11`. `HierarchicalTree(g=8)` (6 ok): median `5142.0 ms`, max `6293 ms`, `3.33x` median speedup vs single (plus 2 `single` timeouts), max `|V_tree - V_single|/V_single = 4.63E-12`.

Note: on `107068.stl`, `single` ran to `110.3 s` under a `60 s` token because `ExactMeshBoolean` checks cancellation between stages rather than inside every arrangement loop. In an earlier `mode=ab --max-tris 2500` run, `105338.stl`, `89518.stl`, and `106705.stl` passed `pow2 bit-identity` (`2^-10` and `2^10`) on `single`.

**`UnionModes.Auto` calibration decision:** `HierarchicalTree(g=8)` clears the pre-registered bar (`>= 1.5x` median speedup, `100 %` clean, `0` oracle mismatches, `|V_tree - V_single|/V_single <= 1e-3`) and beats `tree2` on 4/6 models and overall median (`5142 ms` vs `5570 ms`). `UnionModes.Auto` therefore keeps `SingleArrangement` for `<= 32` patches (single exact volume on CAD parts) and selects `HierarchicalTree(TreeGroupSize = 8)` above `32` patches.

### Full `<= 2,500`-Triangle Stratum (`tree8`, `cube` at 2% diagonal)

Command: `dotnet run --project benchmarks/MinkowskiSumBenchmark/MinkowskiSumBenchmark.csproj -c Release -- --dir <thingi10k-dir> --tool cube --scale 0.02 --mode tree8 --max-tris 2500 --timeout-sec 60 --pow2-checks 0`

| Model | Tris | Patches | Status | ms (part/hull/union) | OutTris | Clean | RelDiff | SupErr | Mem |
|---|---:|---:|---|---:|---:|---|---:|---:|---|
| `105338.stl` | 1044 | 684 | `Success` | 9861 (42/1044/8637) | 2300 | clean | `1.13E-15` | `7.11E-15` | 0/60 |
| `89518.stl` | 1048 | 1021 | `Success` | 8900 (9/1588/6854) | 4162 | clean | `2.21E-18` | `7.11E-15` | 0/60 |
| `106705.stl` | 1090 | 767 | `Success` | 6501 (5/659/5474) | 4374 | clean | `5.60E-18` | `1.42E-14` | 0/60 |
| `212133.stl` | 1152 | 886 | `Success` | 6186 (5/807/5229) | 4248 | clean | `2.51E-13` | `2.22E-16` | 0/59 |
| `107068.stl` | 1214 | 500 | `Success` | 6753 (13/477/6202) | 3412 | clean | `0.00E+00` | `1.42E-14` | 0/59 |
| `196194.stl` | 1254 | 894 | `Success` | 7928 (6/881/6938) | 2422 | clean | `2.05E-16` | `2.84E-14` | 0/60 |
| `1120771.stl` | 1416 | 903 | `Success` | 11867 (6/891/10710) | 5256 | clean | `3.48E-14` | `1.42E-14` | 0/60 |
| `904481.stl` | 1520 | 1096 | `Success` | 12542 (70/1268/10530) | 6978 | clean | `1.49E-12` | `2.84E-14` | 0/60 |
| `40614.stl` | 1544 | 977 | `Success` | 18087 (17/1289/16058) | 7346 | clean | `8.28E-18` | `1.42E-14` | 0/60 |
| `44058.stl` | 1732 | 737 | `Success` | 12638 (97/818/11421) | 6444 | clean | `6.99E-19` | `3.55E-15` | 0/60 |
| `129892.stl` | 1784 | 1753 | `Success` | 10104 (15/1602/8240) | 4508 | clean | `4.84E-13` | `8.88E-16` | 0/60 |
| `78324.stl` | 2278 | 1140 | `Success` | 12548 (15/979/11406) | 6856 | clean | `2.63E-18` | `1.42E-14` | 0/60 |
| `110370.stl` | 2346 | 2231 | `Success` | 15937 (12/2150/13339) | 7440 | clean | `2.24E-14` | `7.11E-15` | 0/60 |
| `98019.stl` | 2484 | 1152 | `Success` | 15412 (15/1403/13785) | 6078 | clean | `4.79E-14` | `1.78E-15` | 0/60 |

14/14 `Success`, `100 %` clean, `0/838` membership mismatches, `0` models `> 20 s`. Median: `10985.5 ms` across all 14 (`9861 ms` on the 11 models `<= 2,000` tris, meeting the `<= 15 s` bar); max `18087 ms`. All 14 reported `ExactInputsToUnion = False` and `HasSingleExactVolume = False` (wide STL binary exponents cause `a + b` to exceed 53 bits).

### Alternate Convex Tools (`tet` and `ico`, `tree8`, 2% diagonal, `<= 1,160` tris)

Commands: same as above with `--tool tet --max-tris 1160` and `--tool ico --max-tris 1160`.

| Tool | Models OK | Clean | Mem Mismatches | Median ms | Max ms | `> 20 s` |
|---|---:|---|---:|---:|---:|---:|
| `tet` (4 verts) | 4/4 | 100 % | 0/240 | 6392.5 | 9321 | 0 |
| `ico` (12 verts) | 4/4 | 100 % | 0/240 | 7927.5 | 13517 | 0 |

### Curved-Mesh Scaling-Knee Probe (`tree8`, `cube` at 2% diagonal, `MaxPatchHulls = 20000`)

Command: `dotnet run --project benchmarks/MinkowskiSumBenchmark/MinkowskiSumBenchmark.csproj -c Release -- --dir <thingi10k-subset-dir> --tool cube --scale 0.02 --mode tree8 --max-tris 20000 --timeout-sec 90 --pow2-checks 0`

| Model | Tris | Patches | Status | ms (part/hull/union) | OutTris | Clean | SupErr | Mem |
|---|---:|---:|---|---:|---:|---|---:|---|
| `112230.stl` | 2692 | 1220 | `Success` | 18882 (73/1559/16827) | 5830 | clean | `1.42E-14` | 0/60 |
| `129918.stl` | 3536 | 3528 | `Success` | 19965 (18/3989/15518) | 5774 | clean | `1.78E-15` | 0/60 |
| `852088.stl` | 5434 | 5251 | `Success` | 30453 (95/4282/25727) | 7352 | clean | `1.42E-14` | 0/60 |
| `1601406.stl` | 14802 | 14507 | `Cancelled` | 90052 (194/16702/0) | 0 | - | `0.00E+00` | 0/0 |

The `20 s` knee is driven by cumulative union arrangement work, **not** patch count: `112230.stl` took `18.88 s` in the run above with only `1,220` patches (`16.83 s` in union). A 35-model Thingi10K calibration (`tree8`, `cube` 2 %, `MaxArrangementPieces = 0`, `MaxPatchHulls = 20000`) confirmed `r(patches, union_ms) = 0.793` vs **`r(arrangement_pieces, union_ms) = 0.987`** (median `12.9 µs/piece`), with 3 models below `MaxPatchHulls = 3000` still exceeding `20 s`: `213388.stl` (`2,807` patches, `1,227,544` pieces, `20.7 s`), `51139.stl` (`2,287`, `1,646,140`, `23.7 s`), and `263199.stl` (`2,835`, `2,252,924`, `30.7 s`). Default `MaxArrangementPieces = 900,000` (cumulative across all union calls, `EnableEarlyPieceBudgetCheck = true`) passed all 19/19 models `<= 900,000` in `<= 12.7 s` locally (`112230.stl`: `486,008` pieces, `8.65 s` in the calibration run) and refused all 16/16 models above `900,000` with `BudgetExceeded`; callers needing strict wall-clock limits should pass `CancellationToken`.

### Held-Out 30-Model Validation at Exact Defaults (`MaxArrangementPieces = 900000`, `MaxPatchHulls = 3000`, `UnionMode = Auto`)

Measured on a 2-vCPU Intel Xeon @ 2.30 GHz Ubuntu 24.04 cloud VM (`Release`, `net10.0`; no `MinkowskiSumBenchmark` `workflow_dispatch` workflow exists on `master` yet). Models are the first 30 entries (`1,000 <= tris <= 6,000`) from `clean_models.csv` shuffled with `SplitMix64(20261212)` excluding all 50 calibration-directory IDs (strictly disjoint from the 35-model calibration set).

Command: `dotnet run -c Release --project benchmarks/MinkowskiSumBenchmark/MinkowskiSumBenchmark.csproj -- --dir <thingi10k-holdout-dir> --use-defaults --mode auto --tool cube --scale 0.02 --max-tris 6000 --timeout-sec 90 --pow2-checks 0`

- **Procedural canaries:** `5/5` `Success`, `5/5` `clean`, exact volumes `True` (`cube+cube`: `181 ms`, `lshape+cube`: `393 ms`, `icosphere320+cube`: `204 ms`, `sphere300+ico12`: `2,866 ms`, `sphere300+cube`: `1,439 ms`), `0/299` mem mismatches.
- **Held-out outcomes:** **`25/30` `Success`** (`25/25` `clean`, **`0/1,496` mem mismatches**, max `SupErr = 4.26E-14`), **`0` `> 20 s` `Success` runs**, `5/30` clean `BudgetExceeded` refusals (`0` timeouts, `0` errors).
- **Time vs pieces (25 `Success` rows):** median total `6,984 ms`, max total `16,607 ms` (`133992.stl`, `505,728` pieces, `12,830 ms` union), max pieces `831,508` (`67523.stl`, `13,150 ms`). `r(patches, union_ms) = 0.652` vs **`r(pieces, union_ms) = 0.871`** (`r(pieces, total_ms) = 0.840`). Union `µs/piece`: min `12.30`, median `13.96`, max `25.37` (`133992.stl`).
- **Refusals (`5/30`, all `BudgetExceeded`):** `2` by `MaxArrangementPieces = 900,000` (`118920.stl`: `890,820` pieces before tree internal union `>= 9,184 > 9,180`, `12,870 ms`; `212134.stl`: `890,088` pieces before `>= 9,913 > 9,912`, `14,738 ms`); `3` by `MaxPatchHulls = 3,000` (`178197.stl`: `3,003` patches, `42 ms`; `1036398.stl`: `3,879` patches, `34 ms`; `1505022.stl`: `4,368` patches, `68 ms`). Default `MaxArrangementPieces = 900,000` is kept unchanged.

| Model | Tris | Patches | ArrPieces | Status | ms (part/hull/union) | OutTris | Clean | SupErr | Mem | Note |
|---|---:|---:|---:|---|---:|---:|---|---:|---|---|
| `134619.stl` | 1012 | 605 | 228002 | `Success` | 5739 (7/489/5131) | 3484 | clean | `2.84E-14` | 0/60 | |
| `49384.stl` | 1068 | 545 | 253914 | `Success` | 4658 (6/480/4011) | 4418 | clean | `1.42E-14` | 0/60 | |
| `343533.stl` | 1170 | 584 | 417412 | `Success` | 5709 (24/472/5154) | 2042 | clean | `7.11E-15` | 0/60 | |
| `702392.stl` | 1260 | 906 | 266674 | `Success` | 5134 (26/775/4194) | 3612 | clean | `3.55E-15` | 0/60 | |
| `375261.stl` | 1276 | 954 | 324688 | `Success` | 5894 (6/751/5023) | 4610 | clean | `1.42E-14` | 0/60 | |
| `107067.stl` | 1374 | 755 | 443514 | `Success` | 6539 (30/596/5828) | 2664 | clean | `2.84E-14` | 0/60 | |
| `113866.stl` | 1462 | 1116 | 424636 | `Success` | 6984 (12/942/5870) | 5232 | clean | `1.78E-15` | 0/60 | |
| `73164.stl` | 1462 | 642 | 242618 | `Success` | 4279 (27/642/3546) | 3130 | clean | `1.42E-14` | 0/60 | |
| `65004.stl` | 1466 | 709 | 506328 | `Success` | 7006 (32/577/6271) | 4422 | clean | `7.11E-15` | 0/60 | |
| `133992.stl` | 1484 | 1368 | 505728 | `Success` | 16607 (49/1436/12830) | 9000 | clean | `7.11E-15` | 0/60 | |
| `43850.stl` | 1596 | 754 | 377364 | `Success` | 6383 (8/611/5699) | 4230 | clean | `7.11E-15` | 0/60 | |
| `827640.stl` | 1664 | 1572 | 327172 | `Success` | 5861 (9/1379/4409) | 2788 | clean | `7.11E-15` | 0/60 | |
| `1275115.stl` | 1712 | 513 | 232458 | `Success` | 3881 (14/438/3377) | 3926 | clean | `2.84E-14` | 0/60 | |
| `1356644.stl` | 1728 | 1268 | 321574 | `Success` | 5626 (9/1043/4497) | 3624 | clean | `8.88E-16` | 0/60 | |
| `702388.stl` | 1764 | 1451 | 427770 | `Success` | 7118 (9/1250/5720) | 3774 | clean | `3.55E-15` | 0/60 | |
| `422368.stl` | 1776 | 855 | 353948 | `Success` | 6723 (8/754/5861) | 6184 | clean | `7.11E-15` | 0/60 | |
| `199814.stl` | 1830 | 1490 | 597586 | `Success` | 8986 (9/1427/7350) | 6684 | clean | `2.84E-14` | 0/59 | |
| `1453582.stl` | 1980 | 1008 | 513004 | `Success` | 7611 (8/778/6713) | 6848 | clean | `1.42E-14` | 0/59 | |
| `225945.stl` | 2190 | 1658 | 563374 | `Success` | 9006 (12/1606/7247) | 4324 | clean | `1.42E-14` | 0/60 | |
| `110782.stl` | 2402 | 1723 | 508608 | `Success` | 8790 (14/1469/7101) | 5450 | clean | `2.84E-14` | 0/60 | |
| `74933.stl` | 2542 | 1454 | 629926 | `Success` | 10715 (60/1182/9215) | 7670 | clean | `1.42E-14` | 0/60 | |
| `178193.stl` | 2680 | 2037 | 741364 | `Success` | 14248 (17/1935/10808) | 15658 | clean | `7.11E-15` | 0/59 | |
| `462527.stl` | 2792 | 1444 | 820550 | `Success` | 12565 (20/1101/11296) | 8566 | clean | `4.26E-14` | 0/60 | |
| `118920.stl` | 2878 | 2130 | 890820 | `BudgetExceeded` | 12870 (14/1763/0) | 0 | - | `0.00E+00` | 0/0 | tree internal union `>= 9184 > 9180` |
| `212134.stl` | 3104 | 2607 | 890088 | `BudgetExceeded` | 14738 (17/2600/0) | 0 | - | `0.00E+00` | 0/0 | tree internal union `>= 9913 > 9912` |
| `827639.stl` | 3160 | 2962 | 781592 | `Success` | 12462 (30/2511/9687) | 7066 | clean | `1.78E-15` | 0/60 | |
| `67523.stl` | 3204 | 1826 | 831508 | `Success` | 13150 (17/1593/11238) | 8808 | clean | `7.11E-15` | 0/59 | |
| `178197.stl` | 3804 | 3003 | 0 | `BudgetExceeded` | 42 (0/0/0) | 0 | - | `0.00E+00` | 0/0 | `3003 > MaxPatchHulls 3000` |
| `1036398.stl` | 4326 | 3879 | 0 | `BudgetExceeded` | 34 (0/0/0) | 0 | - | `0.00E+00` | 0/0 | `3879 > MaxPatchHulls 3000` |
| `1505022.stl` | 5296 | 4368 | 0 | `BudgetExceeded` | 68 (0/0/0) | 0 | - | `0.00E+00` | 0/0 | `4368 > MaxPatchHulls 3000` |

### Held-Out 30-Model Stress Check (`2,000 <= tris <= 4,000`, Exact Defaults `MaxArrangementPieces = 900000`, `MaxPatchHulls = 3000`, `UnionMode = Auto`)

Measured on the same 2-vCPU Intel Xeon @ 2.30 GHz Ubuntu 24.04 cloud VM (`Release`, `net10.0`). Models are the first 30 entries (`2,000 <= tris <= 4,000`) from `clean_models.csv` shuffled with `SplitMix64(20261220)`, excluding all 50 calibration-directory IDs and all 30 IDs from the first held-out set above (`60` held-out models total across both runs).

**Work-budget note:** `MaxArrangementPieces = 900,000` is a deterministic **work budget, not a 20 s wall-clock time bound**. Across all 60 held-out models, `union µs/piece` ranged `10.16–25.37` (and `112230.stl` hit `~38.8 µs/piece` in one earlier run: `18.88 s` vs `8.65 s` in calibration), so a high-cost mesh near `900,000` pieces can exceed `20 s`, and cumulative piece-budget refusals occur mid-tree/pre-root after `~10.8–14.7 s`. Pass `CancellationToken` for strict wall-clock limits.

- **Procedural canaries:** `5/5` `Success`, `5/5` `clean`, exact volumes `True` (`cube+cube`: `182 ms`, `lshape+cube`: `388 ms`, `icosphere320+cube`: `184 ms`, `sphere300+ico12`: `2,521 ms`, `sphere300+cube`: `1,330 ms`), `0/299` mem mismatches.
- **Outcomes:** **`23/30` `Success`** (`23/23` `clean`, **`0/1,376` mem mismatches**, max `SupErr = 5.68E-14`), **`0` `> 20 s` `Success` runs**, `7/30` clean `BudgetExceeded` refusals (`0` timeouts, `0` errors).
- **Time vs pieces (23 `Success` rows):** median total `11,186 ms`, max total `14,924 ms` (`178200.stl`, `733,882` pieces), max pieces `890,106` (`196208.stl`, `12,784 ms`). `r(patches, union_ms) = 0.217` vs **`r(pieces, union_ms) = 0.874`** (`r(pieces, total_ms) = 0.871`). Union `µs/piece`: min `10.16`, median `13.67`, max `18.06`.
- **Refusals (`7/30`, all `BudgetExceeded`, all `arrPieces <= 900,000`):** `5` by `MaxArrangementPieces = 900,000` (`73736.stl`, `250400.stl`, `109014.stl`, `106146.stl`, `90277.stl`: `10.8–14.0 s`); `2` by `MaxPatchHulls = 3,000` (`697210.stl`: `3,358` patches, `60 ms`; `250395.stl`: `3,372` patches, `34 ms`).

| Model | Tris | Patches | ArrPieces | Status | ms (part/hull/union) | OutTris | Clean | SupErr | Mem | Note |
|---|---:|---:|---:|---|---:|---:|---|---:|---|---|
| `462520.stl` | 2080 | 1076 | 545526 | `Success` | 10980 (32/888/9852) | 7376 | clean | `5.68E-14` | 0/60 | |
| `84032.stl` | 2090 | 1093 | 512174 | `Success` | 8234 (10/939/7107) | 6948 | clean | `1.42E-14` | 0/60 | |
| `59440.stl` | 2120 | 1350 | 560442 | `Success` | 10328 (13/1315/8823) | 7348 | clean | `7.11E-15` | 0/60 | |
| `65612.stl` | 2130 | 2117 | 483306 | `Success` | 7015 (11/1934/4908) | 3176 | clean | `1.42E-14` | 0/59 | |
| `59752.stl` | 2206 | 2148 | 842934 | `Success` | 12675 (55/1941/10246) | 6380 | clean | `7.11E-15` | 0/60 | |
| `58007.stl` | 2272 | 2141 | 637314 | `Success` | 9698 (15/1995/7471) | 5078 | clean | `3.55E-15` | 0/60 | |
| `591244.stl` | 2304 | 904 | 463096 | `Success` | 7587 (11/793/6631) | 8596 | clean | `1.42E-14` | 0/60 | |
| `73736.stl` | 2388 | 2161 | 883808 | `BudgetExceeded` | 13951 (52/2335/0) | 0 | - | `0.00E+00` | 0/0 | root union `>= 16193 > 16192` |
| `472030.stl` | 2444 | 1954 | 828598 | `Success` | 11747 (12/1695/9968) | 6220 | clean | `5.68E-14` | 0/60 | |
| `97170.stl` | 2456 | 1412 | 763376 | `Success` | 11375 (11/1092/10148) | 6730 | clean | `2.84E-14` | 0/59 | |
| `387872.stl` | 2486 | 1518 | 765894 | `Success` | 11205 (12/1227/9699) | 6842 | clean | `7.11E-15` | 0/60 | |
| `126813.stl` | 2608 | 1237 | 864016 | `Success` | 13470 (21/1096/12206) | 8860 | clean | `1.42E-14` | 0/60 | |
| `276935.stl` | 2608 | 1472 | 668904 | `Success` | 11186 (14/1371/9671) | 5362 | clean | `1.42E-14` | 0/60 | |
| `97507.stl` | 2630 | 1906 | 643548 | `Success` | 10666 (28/1671/8835) | 6422 | clean | `3.55E-15` | 0/60 | |
| `486860.stl` | 2634 | 2401 | 688182 | `Success` | 10701 (20/2393/8203) | 3552 | clean | `5.55E-17` | 0/60 | |
| `777037.stl` | 2704 | 1635 | 870958 | `Success` | 12189 (13/1389/10694) | 4842 | clean | `2.84E-14` | 0/60 | |
| `178200.stl` | 2710 | 1999 | 733882 | `Success` | 14924 (33/1988/10970) | 17082 | clean | `1.42E-14` | 0/59 | |
| `196208.stl` | 2740 | 2254 | 890106 | `Success` | 12784 (47/2065/10538) | 4936 | clean | `1.42E-14` | 0/60 | |
| `38638.stl` | 2878 | 2503 | 667832 | `Success` | 11640 (15/2083/9268) | 6738 | clean | `3.55E-15` | 0/60 | |
| `250400.stl` | 2960 | 2876 | 897856 | `BudgetExceeded` | 12186 (32/2788/0) | 0 | - | `0.00E+00` | 0/0 | tree internal union `>= 2145 > 2144` |
| `100645.stl` | 3016 | 1730 | 719470 | `Success` | 11908 (24/1769/9834) | 8384 | clean | `7.11E-15` | 0/60 | |
| `1489590.stl` | 3044 | 1215 | 519586 | `Success` | 8281 (16/1061/7055) | 8454 | clean | `2.84E-14` | 0/59 | |
| `76908.stl` | 3072 | 1716 | 524264 | `Success` | 9753 (34/1511/7978) | 6978 | clean | `7.11E-15` | 0/60 | |
| `238638.stl` | 3246 | 822 | 372042 | `Success` | 5965 (24/753/5087) | 5254 | clean | `7.11E-15` | 0/60 | |
| `697210.stl` | 3374 | 3358 | 0 | `BudgetExceeded` | 60 (0/0/0) | 0 | - | `0.00E+00` | 0/0 | `3358 > MaxPatchHulls 3000` |
| `109014.stl` | 3458 | 2494 | 899506 | `BudgetExceeded` | 11893 (18/2202/0) | 0 | - | `0.00E+00` | 0/0 | tree internal union `532 > 494` |
| `250395.stl` | 3492 | 3372 | 0 | `BudgetExceeded` | 34 (0/0/0) | 0 | - | `0.00E+00` | 0/0 | `3372 > MaxPatchHulls 3000` |
| `106146.stl` | 3678 | 1511 | 877796 | `BudgetExceeded` | 13486 (35/1398/0) | 0 | - | `0.00E+00` | 0/0 | root union `>= 22205 > 22204` |
| `409635.stl` | 3830 | 1772 | 866242 | `Success` | 13247 (22/1593/11479) | 8420 | clean | `7.11E-15` | 0/60 | |
| `90277.stl` | 3916 | 1842 | 895792 | `BudgetExceeded` | 10753 (40/1513/0) | 0 | - | `0.00E+00` | 0/0 | tree leaf batch union `4604 > 4208` |

### Step A Performance Package — Interleaved 60-Model A/B (`70bb1cce` vs `Step A`)

Measured interleaved (alternating `base → Step A` / `Step A → base`, isolated `AssemblyLoadContext`s, 2-vCPU Intel Xeon @ 2.30 GHz Ubuntu 24.04 VM, `Release`, `net10.0`, exact library defaults `MaxArrangementPieces = 900000`, `MaxPatchHulls = 3000`, `UnionMode = Auto`). Pre-registered on `#3130` (kill rule: median total reduction `< 15 %` → stop).

- **Changes:** `ExactMeshBoolean.CertifiedInputs` on internal tree union nodes with `Status == Success && RoundingClean == true` (never raw rounded patch hulls or `G0`) + deterministic `gParallel.ForRange` on `patch_hulls` and tree union levels (`gParallel.SerialOnThisThread = true` per worker, canonical-order serial reduction of counts, errors, `MaxInputSumRoundingError`, `ExactOrient3dCalls`, rounding stats, and `MaxArrangementPieces` budgets).
- **Procedural canaries (ref):** `3/3` `BitId = True`, `Ser == Par = True`, `2^-6/2^6` `True`, `NotCleanReason = ''`, `RoundingClean = True`, exact volumes `True` (`cube+cube`: `1 → 1 ms`; `lshape+cube`: `44 → 43 ms`, `-2.3%`; `sphere300+cube`: `1,691 → 994 ms`, **`-41.2%`**).
- **60 held-out models (`30` `H1` `1k–6k` + `30` `H2` `2k–4k` stress):**
  - **Paired `Success`:** `48/48`, **`48/48` bit-identical to `base` (`70bb1cce`)**, `max |V_A - V_base|/V_base = 0.00E+00`, `max SupErr = 2.80E-14`.
  - **Cleanliness:** `48/48` clean by `MeshRobustRepair.NotCleanReason(result, true) == ""`; `RoundingClean == true`: `48/48` (`base`) and `48/48` (`Step A`).
  - **`BudgetExceeded`:** `12/12` matched identically with identical cumulative piece counts (`0` new failures, `0` `> 20 s` runs).
  - **Timing:** median total `9,105.5 ms` (`base`) → `6,475.5 ms` (`Step A`); **`1 - med(A)/med(base) = 28.9%`**; median per-model `1 - A/base =` **`28.3%`** (min **`20.9%`** on `133992.stl`, max **`35.9%`** on `827640.stl`); max total `16,127 → 12,763 ms`. Known-gain `196208.stl`: `12,409 → 8,587 ms` (`-30.8%`).
  - **Spot checks on real models (`1275115.stl`, `343533.stl`, `196208.stl`):** `serial == parallel` `3/3`, `2^10` bit-identity `3/3`.
- **Verdict:** **PASS** (clears the `15 %` kill bar by `+13.3–13.9 pp` even on 2 vCPUs).


