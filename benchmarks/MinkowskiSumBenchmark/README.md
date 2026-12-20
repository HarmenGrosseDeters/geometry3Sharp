# MinkowskiSumBenchmark

Benchmark for `ExactMeshMinkowskiSum` (`docs/design/EXACT_MINKOWSKI_SUM.md`, issue #3077). No mesh files are committed; pass a local Thingi10K directory via `--dir`.

## Usage

```bash
dotnet run -c Release --project benchmarks/MinkowskiSumBenchmark -- --canaries-only
dotnet run -c Release --project benchmarks/MinkowskiSumBenchmark -- --dir <thingi10k-dir> --tool cube --scale 0.02 --mode ab --max-tris 2500 --timeout-sec 60
```

## Flags

- `--dir <path>`: directory containing `*.stl`, `*.off`, or `*.obj` meshes (not committed).
- `--tool cube|tet|ico`: convex tool shape scaled to `--scale` times the part's bounding-box diagonal (default `cube`, `0.02`).
- `--mode single|tree2|tree8|ab`: `SingleArrangement`, Morton `HierarchicalTree` (`TreeGroupSize = 2` or `8`), or interleaved `ab`.
- `--max-tris <N>`: maximum input triangle count (default `2500`).
- `--timeout-sec <S>`: per-run cancellation timeout in seconds (default `60`).
- `--repair-open`: optional separate stratum repairing open/inverted inputs via `MeshRobustRepair` before running.
- `--pow2-checks <N>`: number of closed models verified bit-for-bit under `2^-10` and `2^10` scaling (default `3`).
- `--canaries-only`: run only the procedural canaries (`cube+cube`, `lshape+cube`, `icosphere320+cube`, `sphere300+ico12`, `sphere300+cube`).
- Note: the benchmark sets `MaxPatchHulls = 20000` (library default `3000`) and `MaxArrangementPieces = 0` (library default `900000`, cumulative across all union calls) to measure the curved-mesh scaling knee beyond the default budgets.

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

`Sphere3Generator_NormalizedCube` (`CubeMapping`) bends quad diagonals by ~1 ulp, so zero-tolerance convexity routes it through `BoundaryPatchSweep` (246 patches; 2.72 s with `ico12` vs 4.5 s in the `MESH_OFFSET.md` §5.1 probe). `icosphere320` is strictly convex and takes `ConvexConvex` in 175 ms.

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

