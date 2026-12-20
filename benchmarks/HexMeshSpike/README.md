# HexMeshSpike (Stage 0, `#3092`)

Standalone feasibility spike for **Option B — Adaptive Strongly-Balanced, Paired Octree-Dual All-Hex Meshing**
(Livesu, Pitzalis, Cherchi, *ACM TOG* 41(2), 2021) with zero library changes.
Design specification and verdict live in [docs/design/HEX_MESHING.md](../../docs/design/HEX_MESHING.md).
Pre-registration issue: [#3092](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/3092).

## Components

- `TransitionSchemesData.cs` — all 13 `mlivesu/cinolib` transition schemes (8 core + 5 `_WB`) scaled by `20` into exact
  integers in `[0, 20]^3` (MIT License, commit `b042a267eb4d9da309e836cdad9c969cd674734d`).
- `TransitionSchemes.cs` — exact-integer `IntPrimalMesh` and MIT `cinolib` `hex_transition_orient` /
  `hex_transition_install` port using `Int3` / `Int3x3` arithmetic (no floating-point `1e-6` comparisons).
- `HexMeshData.cs` — `SpikeHexMesh`, MIT `cinolib` Verdict `ScaledJacobian` metrics (`SAND2007-1751`), and the
  independent exact `HexMeshOracle.NotValidReason` (8 corner tets + Verdict's 9th principal-axes subtet +
  `ScaledJacobian > 0`) with an 8-case self-test suite (including Mutant 7).
- `OctreeDualMesher.cs` — clean-input gate (`MeshRobustRepair.NotCleanReason`), exact power-of-two working frame,
  multi-component solid decomposition, tight `1.12 * span` strongly-balanced paired octree, exact dualization,
  parallel exact `DMeshAABBTree3.WindingNumber` inside selection, guarded component pruning / spurious-cavity filling,
  pinch repair, trouble-point topology refinement up to `MaxOctreeDepth = 8`, and conditional global inward pillowing
  (MIT `cinolib/padding.cpp` port).
- `GaranzhaUntangler3D.cs` — deterministic multi-color parallel 3x3 Gauss-Newton 3D Garanzha et al. (2021)
  regularized barrier untangler with strict 3-plane corner and crease snapping, separate smooth/crease `SJ` floors,
  targeted worst-hex polish, and exact 9-subtet `ExactPredicates.Orient3d` guards.
- `HexMeVtkReader.cs` — ASCII VTK 2.0 `UNSTRUCTURED_GRID` reader extracting closed outward boundary triangles from
  `CELL_TYPES == 10` tetrahedra.
- `fetch_data.py` — downloads HexMe (Zenodo `6642020`, `c`/`u` `.vtk` variants) and 100 seeded clean Thingi10K meshes
  (seed `42`, stratified from `benchmarks/BooleanComparison/thingi-pairs/clean_models.csv`) into an external cache
  directory, refusing any path inside the git repository.

## Running

Build in Release mode:

```bash
dotnet build benchmarks/HexMeshSpike/HexMeshSpike.csproj -c Release
```

Run self-tests, transition unit tests, clean-input refusal checks, and all 11 procedural canaries (including
`2^-10`, `2^10`, and repeat bit-identity):

```bash
dotnet run --project benchmarks/HexMeshSpike/HexMeshSpike.csproj -c Release --no-build -- --canaries
```

Fetch external corpora outside the repository (no mesh files are committed):

```bash
python3 benchmarks/HexMeshSpike/fetch_data.py --cache-dir ~/.cache/g3_hex_spike
```

Run the real-data Stage 0 evaluation (`BaseDepth = 3`, `SurfaceDepth = 5`, `MaxOctreeDepth = 8`, `MaxHexes = 250,000`,
`60 s` per-model timeout):

```bash
dotnet run --project benchmarks/HexMeshSpike/HexMeshSpike.csproj -c Release --no-build -- --hexme ~/.cache/g3_hex_spike --out hexme.csv
dotnet run --project benchmarks/HexMeshSpike/HexMeshSpike.csproj -c Release --no-build -- --thingi ~/.cache/g3_hex_spike --out thingi.csv
```

## Locked `#3092` Gate Thresholds

- `100.0%` of `Success` pass `HexMeshOracle.NotValidReason == null` (all 8 corner tets + 9th principal-axes subtet
  `Orient3d > 0`, paired internal quads with opposite orientation, closed 2-manifold quad skin, finite vertices, exact
  `components / shells / chi`).
- Resolvable real-data `Success` rate `>= 95%` on HexMe and `>= 95%` on Thingi10K (kill `< 90%`).
- `100%` of `Success` have `MSJ > 0`; median `MSJ >= 0.15` (kill `< 0.10`), median `ASJ >= 0.65` (kill `< 0.55`),
  `p01(SJ) >= 0.25` on `>= 90%` of `Success`.
- Symmetric `MeshHausdorffDistance` median `<= 0.5%` diag, p95 `<= 2.0%`; relative volume error median `<= 1.0%`.
- `100%` bit-identical under `2^-10`, `2^10`, and repeat runs on all canaries; median wall time `<= 10 s` (kill `> 20 s`
  on `<= 50k`-hex outputs).

## Licensing

No GPL, LGPL, AGPL, or MPL code was read or ported. MIT-licensed portions from `mlivesu/cinolib` retain their original
copyright headers and are logged in [docs/sources/meshing-and-repair.md](../../docs/sources/meshing-and-repair.md).
