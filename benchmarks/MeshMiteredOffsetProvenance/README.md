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
