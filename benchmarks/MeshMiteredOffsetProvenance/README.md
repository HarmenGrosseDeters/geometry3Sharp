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

## C1 Strictly-Convex Corners (Interleaved vs `origin/master`)

Command run 3x interleaved (`master`, `head` per case, `Release`, `net10.0`):

```bash
dotnet run --project benchmarks/MeshMiteredOffsetProvenance/MeshMiteredOffsetProvenance.csproj -c Release --no-build -- --case <NAME>
```

| Case | Master ms (med) | C1 ms (med) | Speedup | Master pieces | C1 pieces | Patches (before -> after) | Slab tris (before -> after) |
|---|---:|---:|---:|---:|---:|---|---|
| `CubeSphere16_Out` | 23352.0 | 13624.4 | 1.71x | 461044 | 290140 (-37.1%) | 9733 -> 6455 | 29708 -> 15952 |
| `N2114_1030101_Out` | 17913.0 | 11063.9 | 1.62x | 463896 | 288034 (-37.9%) | 11022 -> 6947 | 27207 -> 14704 |
| `N2114_1030113_Out` | 18011.7 | 10800.9 | 1.67x | 463048 | 288906 (-37.6%) | 10375 -> 7053 | 27207 -> 14704 |
| `WaveSheet24x24_DS` | 22449.0 | 21235.9 | 1.06x | 794744 | 744020 (-6.4%) | 68713 -> 61539 | 19680 -> 17876 |
| `CubeSphere12_DS` | 2430.3 | 2427.6 | 1.00x | 12568 | 12568 (0.0%) | 2 -> 2 | 0 -> 0 |

