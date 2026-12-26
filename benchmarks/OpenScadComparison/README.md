# OpenSCAD Comparison (`benchmarks/OpenScadComparison`)

Black-box comparison harness evaluating `geometry3Sharp` against OpenSCAD (Manifold backend, plus CGAL backend with `120 s` timeout) on `.csg` trees with identical leaf tessellation (`$fn`).

- **Pre-registration issue:** [#3138](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/3138)
- **Clean-room rule:** OpenSCAD is invoked only as a black-box CLI tool (GPL; never read its source). No `.scad` or mesh files are committed.
- **Manifest:** `manifest_50.csv` locks 50 public permissively/CC-licensed `.scad` files from GitHub (`MIT`, `CC0-1.0`, `BSD-2-Clause`, seed `20261220`, pinned commit SHAs). The runner also accepts a local folder of Thingiverse/Printables `.scad` files with a license CSV.

## Supported `.csg` constructs

- Transforms: `multmatrix` (4x4 affine; flips orientation when `det < 0`, rejects singular/non-finite matrices).
- Booleans: `group`, `union`, `difference`, `intersection` (`ExactMeshBoolean`, `SafeRounding = true`).
- `hull` (`ConvexHull3.Compute`).
- `minkowski` (exact pairwise vertex-sum convex hull via `ConvexHull3.IsClosedMeshConvex` + `ConvexHull3.Compute`; non-convex operands and pairs above `250,000` points are reported explicitly as `unsupported`).
- `linear_extrude` (`height`, `center`, `twist`, `scale`, `slices`): built on `TriangulatedPolygonGenerator` + `MeshExtrudeMesh` (straight extrusions) and `ContourLoftStack` (twist/scale). Zero/negative scale is reported as `unsupported`.
- `rotate_extrude` (`angle`, `$fn`): built on `Curve3Axis3RevolveGenerator` around Z for off-axis loops (with pole welding for loops touching `x == 0`, and `ExactMeshBoolean` hole subtraction). Partial angles (`< 360`) and `x < 0` profiles are reported as `unsupported`.
- 2D path (`Csg2dEvaluator`): `circle`, `square`, `polygon` (with EvenOdd multi-path holes), `multmatrix`, `union`, `difference`, `intersection`, and `offset` (`r`, `delta`, `chamfer`) through `geometry3Sharp.Clipper2` (`Clipper2Polygons`).
- Wrappers/modifiers: `color`, `render`, `*` (disable, counted), `%` (background, counted), `#` (debug, counted), `!` (root override, counted).
- Leaves: OpenSCAD-exported `leaf_<i>.{g3mesh,off,stl,ply,obj}` via `--leaves <dir>` (identical `$fn` tessellation), relative `import`/`mesh`, and procedural `cube`, `cylinder`, `sphere`, `polyhedron`.
- Genuinely missing nodes (`text`, `surface`, `projection`, etc.): counted across the full active tree and reported with `status: "unsupported"`, never dropped silently.

## Build and run

```bash
dotnet build benchmarks/OpenScadComparison -c Release

# Analytic canary: cube([20,20,20]) - cylinder(h=30, r=5, $fn=N)
dotnet benchmarks/OpenScadComparison/bin/Release/net10.0/OpenScadComparison.dll --canary

# Self-test (all constructs, modifiers, unsupported tracking, 2^k scale invariance, determinism)
dotnet benchmarks/OpenScadComparison/bin/Release/net10.0/OpenScadComparison.dll --selftest

# Full black-box comparison against OpenSCAD (requires OpenSCAD 2025+/2026.11-RC1 with Manifold backend)
# Pilot of 5 models (one per stratum):
python3 benchmarks/OpenScadComparison/run_comparison.py \
  --openscad /path/to/openscad \
  --manifest benchmarks/OpenScadComparison/manifest_50.csv \
  --ids scad_27,scad_31,scad_13,scad_10,scad_38 \
  --fn 32 --timeout 120 \
  --out-jsonl pilot.jsonl --out-md pilot.md

# All 50 models (resumable incremental JSONL; resolves pinned repo includes via OPENSCADPATH):
python3 benchmarks/OpenScadComparison/run_comparison.py \
  --openscad /path/to/openscad \
  --manifest benchmarks/OpenScadComparison/manifest_50.csv \
  --fn 32 --timeout 120 --resume \
  --out-jsonl results.jsonl --out-md results.md
```

On GitHub Actions, run `.github/workflows/openscad-comparison.yml` manually (`workflow_dispatch`, guarded by `tools/dispatch_guard.py`; pilot first, then all 50 with `full_reason`). OpenSCAD 2026.11-RC1 runs as a SHA256-pinned black-box AppImage on `ubuntu-latest`.

Note: per-model leaf primitive exports share one `--timeout` budget (stopping at the first failed leaf), so a model with many leaves can end with `leaf_export_timeout`.

Unit tests: `python3 -m unittest discover -s benchmarks/OpenScadComparison -p 'test_run_comparison.py' -v`.
