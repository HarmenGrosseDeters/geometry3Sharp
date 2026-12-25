# MeshMiteredOffsetProvenance (Step 0)

CLI runner for the `MeshMiteredOffset` Step 0 correctness oracle (`MiteredOffsetOracle`) and arrangement piece-provenance counters (`MiteredOffsetProvenance`, PR #2459 / #2464).

Reads the exact arrangement through the read-only `internal` hook `MeshMiteredOffset.ArrangementProvenanceHook` without altering any library behaviour.

## Usage

```bash
dotnet build benchmarks/MeshMiteredOffsetProvenance/MeshMiteredOffsetProvenance.csproj -c Release
dotnet run --project benchmarks/MeshMiteredOffsetProvenance -c Release --no-build -- --quick --oracle
```

Available flags:

- `--quick` (default): `Box_Out`, `RotBox_Out`, `FlangedCone8_In`, `WaveSheet8x8_DS`
- `--wavesheet`: `WaveSheet(8x8, 16x16, 24x24)` `DoubleSided` (`#2464`)
- `--cones`: `FlangedCone(8, 16, 24)` and `BoredCone(8, 16, 24)` `Inward` (`#1806`)
- `--sphere`: `CubeSphere(ev=8, 12, 16)` `Outward` / `Inward` / `DoubleSided` (`#2040`, `#2299`)
- `--seeded`: `N2114_1030101_Out`, `N2114_1030113_Out` (`SeededSolid`, `MiterLimit = 1.5`)
- `--all`: runs `--wavesheet`, `--cones`, `--sphere`, and `--seeded`
- `--case <name>`: run a single named case (e.g., `--case WaveSheet24x24_DS`)
- `--oracle`: run sampled containment (`FastWindingNumber` + AABB distance) and convex `ConvexPolyhedron` reference checks on each result (exits `1` if any oracle fails)
- `--no-convex-fast-path`: disable `ConvexInsetEnabled` so convex `Inward` inputs enter the general arrangement path
- `--reps <N>`: repeat each case `N` times and report the median wall time

## Corner Classification & Per-Class Piece Attribution (`MiteredOffsetCornerClassifier`)

Each run with `CornerPolyCount > 0` also replays `MeshMiteredOffset`'s work-frame vertex umbrellas (read-only, zero library changes) to classify every emitted corner into six disjoint classes (`Tier1`, `Tier1Blocked`, `MixedConvexLike`, `Saddle`, `Rim`, `Other`), verify 1-to-1 triangle-count alignment against `ArrangementProvenanceSnapshot.CornerTriCounts`, attribute both `CornerSlab` pieces and all corner-involved pieces per class with exact integer conservation, and measure saddle `s_e(u) + s_e(v) < lenNorm` feasibility.

Measured on `origin/master` (`fe6e3a2f`, `net10.0` Release, `exactMatch=True` and `mismatches=0` on every case):

```bash
for c in WaveSheet8x8_DS WaveSheet16x16_DS WaveSheet24x24_DS CubeSphere8_Out CubeSphere16_Out N2114_1030101_Out N2114_1030113_Out; do
  dotnet run --project benchmarks/MeshMiteredOffsetProvenance -c Release --no-build -- --case "$c"
done
```

| Case | Total pieces | Corners | `Tier1` corners (`slab%` / `all%`) | `MixedConvexLike` corners (`slab%` / `all%`) | `Saddle` corners (`slab%` / `all%`) | `Rim` corners (`slab%` / `all%`) | Saddle `s_e(u)+s_e(v)<lenNorm` (max ratio) |
|---|---:|---:|---|---|---|---|---|
| `WaveSheet8x8_DS` | 72,882 | 92 | 2 / 2.2% (1.3% / 1.6%) | 20 / 21.7% (11.3% / 15.4%) | 62 / 67.4% (33.8% / 50.0%) | 8 / 8.7% (2.0% / 3.7%) | 130/130 (0.121) |
| `WaveSheet16x16_DS` | 329,078 | 404 | 26 / 6.4% (3.4% / 4.5%) | 60 / 14.9% (7.5% / 10.4%) | 302 / 74.8% (36.0% / 56.2%) | 16 / 4.0% (0.8% / 1.4%) | 546/546 (0.200) |
| `WaveSheet24x24_DS` | 794,744 | 940 | 82 / 8.7% (4.3% / 5.8%) | 140 / 14.9% (7.1% / 10.1%) | 694 / 73.8% (34.8% / 56.4%) | 24 / 2.6% (0.5% / 1.0%) | 1,186/1,186 (0.224) |
| `CubeSphere8_Out` | 94,012 | 296 | 140 / 47.3% (20.9% / 40.2%) | 156 / 52.7% (27.7% / 53.5%) | 0 | 0 | — |
| `CubeSphere16_Out` | 461,044 | 1,352 | 636 / 47.0% (20.5% / 40.5%) | 716 / 53.0% (24.4% / 52.9%) | 0 | 0 | — |
| `N2114_1030101_Out` | 463,896 | 1,209 | 567 / 46.9% (20.3% / 38.9%) | 642 / 53.1% (25.2% / 49.9%) | 0 | 0 | — |
| `N2114_1030113_Out` | 463,048 | 1,209 | 567 / 46.9% (20.6% / 38.4%) | 642 / 53.1% (25.3% / 49.9%) | 0 | 0 | — |

## GX Brainstorm Spike Modes (`MiteredOffsetC1Spike`)

Read-only measurement spike (zero library code changes in `mesh_ops/`, documented in `docs/internal/design/MITERED_OFFSET_STRATEGY.md` §8.8):

- `--spike-pv`: exact `BigInteger` 3D Voronoi-cone LP (`P_v = {0}`, zero tolerance, Farkas-certified) on `WaveSheet8/16/24_DS`, `CubeSphere16_Out`, `N2114_1030101_Out`
- `--spike-mixed [--case <name>] [--reps N]`: scratch C1 Voronoi-cone prototype (`C1Tier1Only`, `C1MixedOnly`, `C1Tier1AndMixed`) interleaved against `origin/master` with slab-vs-outer piece deltas, exact `ExactMeshBoolean` symmetric-difference volume, and `MiteredOffsetOracle.CheckSampledContainment`
- `--spike-saddle [--reps N]`: `WaveSheet8/16/24_DS` lost saddle miter-fill volume, distance-to-input distribution (`min/p01/med/max` over `d`), and oracle check under `[PvZero]`, `[NoPosPv]`, and `[AllSaddle]` omission rules
- `--spike-drift`: raw vs canonicalized `|n_f · dir_e|` and `d · |n_f · dir_e|` against `clipEps = 1e-11` across corpus meshes, 20 `SeededSolid(allowSlivers: true)` seeds, and synthetic `10^2..10^8` sliver boxes
- `--spike-c1 [--reps N]`: runs all four GX spike measurements sequentially
- `--spike-aw-fills [--count N]`: exact `BigRat` four-fill comparison (`C1`, `Σ⁻`, `Σ⁺`, `#2424`) and $d$-band containment on `N` (default `10`) `WaveSheet24x24_DS` saddle vertices (Aurenhammer & Walzl 2016, §8.8.5)
- `--spike-aw-mixed [--case <name>] [--max-verts N] [--verbose]`: exact mixed-vertex pattern census, stratified `BigRat` audit (`Old` vs `Σ⁻` / `Σ⁺`), and full-mesh `ExactMeshBoolean` symmetric-difference check on `CubeSphere16_Out`, `N2114_1030101_Out`, and `N2114_1030113_Out` (§8.8.6)
- `--spike-aw-2424 [--case <name>]`: `#2424` `build_vertex_distributive_cap` saddle firing counts and exact rational audit of `Weld(weldTolSq = 1e-12)` across all 9 spike inputs (§8.8.7)
- `--spike-aw`: runs `--spike-aw-fills`, `--spike-aw-mixed`, and `--spike-aw-2424` sequentially

## C1 Strictly-Convex Corners (Interleaved vs `origin/master`)

Command run 3x interleaved (`master`, `head` per case, `Release`, `net10.0`):

```bash
dotnet run --project benchmarks/MeshMiteredOffsetProvenance/MeshMiteredOffsetProvenance.csproj -c Release --no-build -- --case <NAME>
```

| Case | Master ms (med) | C1 ms (med) | Speedup | Master pieces | C1 pieces | Patches (before -> after) | Slab tris (before -> after) |
|---|---:|---:|---:|---:|---:|---|---|
| `CubeSphere8_Out` | 6648.1 | 4651.0 | 1.43x | 94012 | 59392 (-36.8%) | 2161 -> 1153 | 6452 -> 3512 |
| `CubeSphere12_Out` | 12041.8 | 8220.2 | 1.46x | 239468 | 156348 (-34.7%) | 5144 -> 3355 | 15956 -> 8916 |
| `CubeSphere16_Out` | 22686.3 | 12842.9 | 1.77x | 461044 | 290140 (-37.1%) | 9733 -> 6455 | 29708 -> 15952 |
| `N2114_1030101_Out` | 17643.6 | 11175.5 | 1.58x | 463896 | 320772 (-30.9%) | 11022 -> 7861 | 27207 -> 16116 |
| `N2114_1030113_Out` | 18031.4 | 12507.3 | 1.44x | 463048 | 344010 (-25.7%) | 10375 -> 8375 | 27207 -> 18042 |
| `WaveSheet24x24_DS` | 22777.2 | 20179.9 | 1.13x | 794744 | 744020 (-6.4%) | 68713 -> 61539 | 19680 -> 17876 |
| `CubeSphere12_DS` | 2352.7 | 2378.6 | 0.99x | 12568 | 12568 (0.0%) | 2 -> 2 | 0 -> 0 |
