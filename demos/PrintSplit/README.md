# PrintSplit

`PrintSplit` is a command-line demo that splits 3D models larger than a printer's build volume into clean, pinned pieces laid flat on build plates and saved as `.3mf` or `.stl` with JSON and Markdown reports.

It is built strictly on the public API of `geometry3Sharp` and reuses wall-thickness and size checks directly from [`demos/PrintPrep`](../PrintPrep/README.md) via project reference.

---

## Pipeline

1. **Load & repair** (`StandardMeshReader`, `MeshRobustRepair`, `PrintPrep.Core` `PrintableCheck` & `VisibleSurface`): reads STL, OBJ, 3MF, PLY, OFF, or glTF/GLB, repairs damaged solids, and refuses open surfaces or non-solids clearly.
2. **Choose flat cuts** (`ContOrientedBox3`, `PieceOrientation`, `CutPlanner`): recursively plans flat cuts so every piece fits the build volume with few cuts and no thin slivers.
3. **Cut solids** (`gs.SolidPlaneCut`): splits each oversized piece into closed, manifold solids while keeping enclosed cavities attached to their outer shells.
4. **Add pins & mating holes** (`Clipper2Polygons`, `ExactMeshBoolean`): places cylindrical alignment pins on one side of each cut interface and matching holes widened by `--clearance` on the other, away from thin walls.
5. **Check assembly** (`g3.MeshSweepCollision`): sweeps each cut subassembly in along its pin insertion axis with `ExactCertification = true` and `SolidParts = true`.
6. **Lay flat, pack & export** (`ConvexHull3`, `ConvexHull2`, `StandardMeshWriter`): orients each piece flat (avoiding pin-down faces), packs pieces onto `WxD` build plates with margin, writes `.3mf` or `.stl` plate files, and emits `report.md` and `report.json`.

---

## Examples

### Example 1: Oversized Non-Convex L-Bracket (Procedural, Offline)

A non-convex `260 x 220 x 70 mm` L-bracket (`60 mm` leg width) exceeds a `200 x 200 x 200 mm` build volume on both X and Y. `PrintSplit` makes 2 flat cuts, adds 4 alignment pins (`r = 3.0 mm`, `L = 6.0 mm`, `0.20 mm` clearance everywhere), verifies collision-free assembly insertion, and packs the 3 pieces flat onto 2 build plates.

![Example 1: Oversized L-Bracket split into 3 pinned pieces on 2 plates](assets/example1-lbracket.png)

#### How to run Example 1

Generate the procedural L-bracket and split it directly from the repository root:

```bash
dotnet run --project demos/PrintSplit/src/PrintSplit.Cli -c Release -- \
  sample l-bracket l-bracket.stl

dotnet run --project demos/PrintSplit/src/PrintSplit.Cli -c Release -- \
  split l-bracket.stl --out out_lbracket --build-volume 200x200x200 --clearance 0.2 --format 3mf
```

Expected output: `3` pieces, `2` cuts, `4` pins, `2` build plates (`out_lbracket/plate_01.3mf`, `out_lbracket/plate_02.3mf`), plus `out_lbracket/report.md` and `out_lbracket/report.json`.

---

### Example 2: Thingi10K `58394` (Real Open/Non-Manifold Mechanical Housing)

Thingi10K model `58394` (`open_or_nonmanifold` stratum, `888` raw triangles, `34 x 34 x 12 mm`) starts as a broken open mesh. Scaled `7.5x` to `255 x 255 x 90 mm`, `PrintSplit` repairs it into a clean `960`-triangle solid, splits it with `3` cuts into `4` quadrants, adds `10` pins and mating holes (`0.20000 mm` measured clearance everywhere, `1.20 mm` minimum wall around every hole), passes all `6` `MeshSweepCollision` insertion sweeps, and packs the 4 pieces flat onto `2` build plates (`6.4 s` total).

![Example 2: Thingi10K 58394 repaired and split into 4 pinned pieces on 2 plates](assets/example2-thingi-58394.png)

#### How to run Example 2

Fetch Thingi10K model `58394` into a temporary folder using `PrintPrep`'s fetcher, then run `PrintSplit`:

```bash
python3 demos/PrintPrep/tools/fetch_thingi10k.py \
  --sample-csv demos/PrintPrep/data/sample_50.csv --ids 58394 --out-dir tmp_meshes

dotnet run --project demos/PrintSplit/src/PrintSplit.Cli -c Release -- \
  split tmp_meshes/58394.stl --out out_58394 --scale 7.5 --build-volume 200x200x200 --clearance 0.2 --format 3mf
```

Expected output: `4` pieces, `3` cuts, `10` pins, `2` build plates (`out_58394/plate_01.3mf`, `out_58394/plate_02.3mf`), and `out_58394/report.md`. Delete `tmp_meshes` when done.

---

## CLI Reference

```text
PrintSplit.Cli split <input.stl|obj|3mf|ply|off|glb> [options]
PrintSplit.Cli sample <l-bracket|hollow-box|slab> <output.stl>
```

| Option | Default | Description |
|---|---|---|
| `-o, --out <dir>` | `<name>_split` | Output directory for plate files and reports |
| `-b, --build-volume <WxDxH>` | `200x200x200` | Printer build volume in mm |
| `--clearance <mm>` | `0.2` | Radial and axial pin-to-hole clearance in mm |
| `--pin-radius <mm>` | `3.0` | Target pin radius (apothem) in mm |
| `--min-pin-radius <mm>` | `1.0` | Minimum adapted pin radius in mm |
| `--pin-length <mm>` | `6.0` | Protruding pin length in mm |
| `--min-wall <mm>` | `0.4` | Minimum printable wall thickness in mm |
| `--pin-wall-margin <mm>` | `1.2` | Minimum solid wall kept around pins and holes in mm |
| `--pins-per-interface <n>` | `2` | Maximum pins placed per cut interface island |
| `--no-pins` | off | Split and pack without pins or holes |
| `--plate-margin <mm>` | `5.0` | Margin around build plate edges and between pieces |
| `--scale <factor>` | `1.0` | Uniform scale factor applied after load |
| `--target-size <mm>` | off | Uniformly scale largest extent to this size in mm |
| `--format <3mf\|stl>` | `3mf` | Output file format (`3mf` per plate or `stl` per piece) |
| `--binary-stl` | off | Write binary STL when `--format stl` |
| `--timeout <sec>` | `120` | Repair and split time limit in seconds |

---

## Verification

Run the independent verification suite:

```bash
dotnet test demos/PrintSplit/tests/PrintSplit.Tests/PrintSplit.Tests.csproj -c Release
```

The independent judge (`IndependentSplitJudge`) checks exact `BigRational` volume conservation, pairwise interior disjointness, re-union equality (`ExactMeshBoolean.Union` + `MeshHausdorffDistance`), exact added/removed pin and hole volumes, `PrintPrep` wall thickness (`PrintableCheck.Thickness` and `MaterialBehind`), dense Euclidean pin-to-hole clearance measurement, rotation and 2x scale invariance, determinism, and three planted faults (undersized/interfering hole, lost piece, and pin/hole leaving a thin wall).

### Stage 2 Summary (10 Stratified Thingi10K Models, Scaled to >= 4 Pieces)

Models are the first 10 entries of [`demos/PrintPrep/data/sample_50.csv`](../PrintPrep/data/sample_50.csv), fetched into a temporary directory outside git and deleted after the run.

| Model ID | Stratum | Raw Tris | Scale | Pieces / Cuts / Pins / Plates | Total (s) | Pin Gap (mm) | Independent Judge |
|---|---|---|---|---|---|---|---|
| `47687` | `clean` | 484 | 63.45x | 8 / 7 / 29 / 8 | 6.4 | `0.20000` | FAIL (`SolidPlaneCut` oblique multi-cut rejoin, `hd=42.39 mm`) |
| `100036` | `open_or_nonmanifold` | 245 | 12.26x | 7 / 6 / 16 / 6 | 5.5 | `0.20000` | PASS (with logged axis-cut clamp workaround) |
| `44917` | `degenerate_or_dup` | 896 | 10.04x | 8 / 4 / 8 / 5 | 3.9 | `0.20000` | PASS (with logged cut-vertex conformance workaround) |
| `51330` | `self_intersecting` | 3,600 | 4.71x | 8 / 5 / 17 / 2 | 6.9 | `0.20000` | PASS (with logged cut-vertex conformance workaround) |
| `112852` | `not_pwn` | 444 | 3.63x | 4 / 3 / 8 / 4 | 4.6 | `0.20000` | PASS (with logged cut-vertex conformance workaround) |
| `74152` | `clean` | 448 | 4.88x | 8 / 7 / 24 / 8 | 5.7 | `0.20000` | PASS (with logged axis-cut clamp workaround) |
| `58394` | `open_or_nonmanifold` | 888 | 7.50x | 4 / 3 / 10 / 2 | 6.4 | `0.20000` | PASS (with logged cut-vertex conformance workaround) |
| `268657` | `multi_component` | 41,972 | 8.19x | 29 / 14 / 40 / 24 | 13.6 | `0.20000` | FAIL (`SolidPlaneCut` oblique rejoin `hd=28.81 mm`; input 4-tri splinter `<0.4 mm`) |
| `51353` | `high_aspect_tri` | 5,470 | 2.29x | 4 / 3 / 6 / 2 | 8.0 | `0.20000` | PASS (with logged cut-vertex conformance workaround) |
| `244777` | `high_tris` | 124,876 | 1.70x | 6 / 3 / 14 / 4 | 28.5 | `0.20000` | FAIL (`SolidPlaneCut` oblique multi-cut rejoin, `hd=0.886 mm`) |
