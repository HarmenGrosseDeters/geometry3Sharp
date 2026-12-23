# StraightSkeletonBenchmark

Local real-data benchmark and independent verification harness for `StraightSkeleton2d` and `PolygonRoofGenerator` (`FullRoof` and `Bevel` modes) on 200 horizontal plane sections of Thingi10K models, judged by the independent `BigInteger` oracle [`StraightSkeletonJudge`](../../tests/geometry3Sharp.Tests/StraightSkeletonJudge.cs).

No mesh files are committed to this repository; Thingi10K meshes are fetched into an external directory outside the repository tree (`run_thingi_sections.py` refuses any `--data-dir` inside the repository).

## Canary Check

Before running real meshes, verify the harness on the procedural `SteppedHollowTower` solid (two horizontal cross-sections with concentric holes):

```bash
dotnet run --project benchmarks/StraightSkeletonBenchmark -c Release -- canary
```

Expected output:

```text
CANARY PASS (2 stepped hollow tower sections verified with FullRoof, Bevel, and 2^k bit-identity).
```

## 200-Section Thingi10K Reproduction

```bash
python3 benchmarks/StraightSkeletonBenchmark/run_thingi_sections.py plan \
  --out <cache-dir>/plan.json --models 140

python3 benchmarks/StraightSkeletonBenchmark/run_thingi_sections.py fetch \
  --plan <cache-dir>/plan.json --data-dir <cache-dir> --limit 140 --jobs 8

python3 benchmarks/StraightSkeletonBenchmark/run_thingi_sections.py run \
  --plan <cache-dir>/plan.json --data-dir <cache-dir> \
  --out <cache-dir>/thingi_200.jsonl \
  --target-sections 200 --per-model 2 --pow2-max-verts 200 \
  --timeout 90 --jobs 4
```

Each model runs in an isolated subprocess (`slice-run`). Every cross-section polygon is extracted with `MeshIsoCurves` / Clipper2 loop cleaning, solved in both `FullRoof` and `Bevel(35% of max skeleton time)` modes, and independently judged against all five invariants:

- **J1:** Every sloped face belongs to exactly one input edge.
- **J2:** All sloped faces (plus flat top cap in bevel mode) cover the input polygon exactly once (exact `BigInteger` area sum and zero overlapping face interiors).
- **J3:** Every roof vertex height equals `Slope * dist_perp((x, y), line(e))` within certified single-rounding `BigInteger` bounds.
- **J4:** The generated `DMesh3` is closed, 2-manifold, outward-oriented, finite, strictly positive exact 3D area per triangle, positive volume, and free of exact 3D self-intersections.
- **J5:** Scaling inputs by `2^-10` and `2^10` produces bit-identical topology and bit-identical scaled vertex coordinates (checked on every section with `<= 200` vertices).

Outcomes are reported separately as **`right`** (returned `Success` and passed J1–J5), **`refused`** (returned non-`Success` with a non-empty reason), and **`wrong`** (returned `Success` and failed any J1–J5 check; hard invariant: `wrong == 0`).

## Measured Results (2026-12-22)

- **Machine:** Linux x86_64, 4-vCPU Intel Xeon @ 2.00 GHz, .NET 10.0 (`-c Release`), `--jobs 4`, `--timeout 90`.
- **Corpus:** 200 plane sections across 100 Thingi10K models (`81,576` total vertices, median `252.5`, max `2,762`; `106/200` sections with holes, max `40` holes; `1` model `238420` with `5,353` vertices / `18` holes timed out at `90 s` and is reported separately as a timeout).
- **Canary:** `CANARY PASS` (`2/2` sections, `FullRoof`, `Bevel`, and `2^k` bit-identity).
- **`2^k` bit-identity checked:** **`82/82` (100%)**.

### Summary

| Mode | Sections | Right | Refused | Wrong | Refusal cause |
|---|---:|---:|---:|---:|---|
| `FullRoof` | 200 | **189 (94.5%)** | 11 (5.5%) | **0 (0.0%)** | `11x` `UndecidableEvent`: mid-propagation 180-degree collinear merge at irrational coordinates |
| `Bevel(35%)` | 200 | **192 (96.0%)** | 8 (4.0%) | **0 (0.0%)** | `8x` `UndecidableEvent`: mid-propagation 180-degree collinear merge at irrational coordinates |

### Time per Vertex Count

Each model runs in its own subprocess (`--per-model 2`), so section `#0` of a model includes ~180–210 ms of cold .NET JIT startup in `FullRoof`, whereas section `#1` (`Warm Med`) and all `Bevel(35%)` calls run in the warmed JIT.

#### FullRoof

| Vertices | N | Right | Refused | Wrong | All Med (ms) | Warm Med (ms) | P95 (ms) | Max (ms) |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| `3–16` | 20 | 20 | 0 | 0 | 95.28 | 5.07 | 281.64 | 281.64 |
| `17–32` | 5 | 5 | 0 | 0 | 194.56 | 16.47 | 261.84 | 261.84 |
| `33–64` | 11 | 10 | 1 | 0 | 91.35 | 21.23 | 349.05 | 349.05 |
| `65–128` | 26 | 23 | 3 | 0 | 237.79 | 103.67 | 514.70 | 897.17 |
| `129–256` | 38 | 32 | 6 | 0 | 314.77 | 190.61 | 843.17 | 1061.48 |
| `257–512` | 51 | 50 | 1 | 0 | 697.39 | 383.08 | 2509.15 | 3782.66 |
| `513+` | 49 | 49 | 0 | 0 | 2505.33 | 1232.37 | 11735.26 | 29662.32 |

#### Bevel (35% of max skeleton time)

| Vertices | N | Right | Refused | Wrong | All Med (ms) | Warm Med (ms) | P95 (ms) | Max (ms) |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| `3–16` | 20 | 20 | 0 | 0 | 3.56 | 0.93 | 26.01 | 26.01 |
| `17–32` | 5 | 5 | 0 | 0 | 8.85 | 8.87 | 27.24 | 27.24 |
| `33–64` | 11 | 11 | 0 | 0 | 12.50 | 9.26 | 255.31 | 255.31 |
| `65–128` | 26 | 25 | 1 | 0 | 33.93 | 37.39 | 130.78 | 152.03 |
| `129–256` | 38 | 32 | 6 | 0 | 82.50 | 84.49 | 269.77 | 346.56 |
| `257–512` | 51 | 50 | 1 | 0 | 187.26 | 182.79 | 523.31 | 621.36 |
| `513+` | 49 | 49 | 0 | 0 | 878.37 | 730.18 | 7748.41 | 20020.88 |

### Kernel Optimization Before / After (20-Section Pilot)

Before/after adding `SplitVertexPrecomp`, certified `iM` interval refinement, Stage-0 128-bit cached-`IntegerSqrt` exact evaluation, and incremental dirty-face contraction (same machine, `-c Release`):

| Section | Vertices / Holes | Before | After | Speedup |
|---|---:|---:|---:|---:|
| `718339@0.50` | `490 / 0` | `22.30 s` | `2.64 s` | `8.4×` |
| `1681119@0.23` | `725 / 5` | `> 45 s` (timeout) | `2.00 s` | `> 22×` |
| `462546@0.23` | `2228 / 1` | `> 45 s` (timeout) | `4.54 s` | `> 10×` |

### Slow Tail & Refusal Follow-Ups (`> 20 s` and `5.5%` FullRoof Refusal Stop Rule)

- **Slow tail (`> 20 s`, tracked in [#3441](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/3441)):** Under `--jobs 4` on 4 vCPUs, 1 of 200 collected sections (`1681122`, `z0.23_p0`, `V=2207, R=1404, H=9`) took `29.66 s` (`FullRoof`) and `20.02 s` (`Bevel`), and 1 model (`238420`, `V=5353, H=18`) exceeded the `90 s` subprocess timeout. Both stem from the $O(r \cdot n)$ active-edge scan during reflex split-cache refills in SLAV propagation without a kinetic triangulation or generalized motorcycle graph (Huber & Held 2012).
- **Irrational distinct-edge collinear merges (`5.5%` FullRoof / `4.0%` Bevel, tracked in [#3451](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/3451)):** 100% of refusals (`11/200` FullRoof, `8/200` Bevel) are explicit `UndecidableEvent` refusals when two distinct collinear input edges separated by an asymmetric pocket reunite at an irrational along-edge projection; same-edge reunions and exact rational projections are already handled cleanly.
