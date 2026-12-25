# PrintSplit

`PrintSplit` is a command-line demo that splits 3D models larger than a printer's build volume into clean, pinned pieces laid flat on build plates and saved as `.3mf` or `.stl` with JSON and Markdown reports.

It is built strictly on the public API of `geometry3Sharp` and reuses wall-thickness and size checks directly from [`demos/PrintPrep`](../PrintPrep/README.md) via project reference.

---

## Pipeline

1. **Load & repair** (`StandardMeshReader`, `MeshRobustRepair`, `PrintPrep.Core` `PrintableCheck` & `VisibleSurface`): reads STL, OBJ, 3MF, PLY, OFF (all as mm) or glTF/GLB (metres, converted). Damaged and open models are repaired, which can change their shape or close them, and the run says so; a model that repair cannot make a solid is refused.
2. **Turn and tidy** (`ContOrientedBox3`, `CutPreparation`): leaves out separate specks that are too small to print (and says so), then turns the model once onto its own flat faces, or its tightest box, if that differs from the file's axes, so that every cut is across one of three axes.
3. **Cut solids** (`CutPlanner`, `gs.SolidPlaneCut`): plans flat cuts so every piece fits the build volume with few cuts and no thin slivers. Both halves of a cut get the same cut face. Planes that would leave a thin flange beside a face, or move a corner of an earlier cut face, are taken only when no plane nearby avoids it, with a warning.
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

### Example 2: Hollow box on a small printer (procedural)

A `280 x 120 x 90 mm` box with a `14 mm` wall, printed on a `120 x 120 x 120 mm` printer: `5` cuts, `6` pieces, `18` pins in the walls, `6` plates. The cavity stays a cavity and every cut face is a ring.

![Example 2: hollow box split into 6 pinned pieces on 6 plates](assets/example2-hollow-box.png)

```bash
dotnet run --project demos/PrintSplit/src/PrintSplit.Cli -c Release -- \
  sample hollow-box hollow-box.stl

dotnet run --project demos/PrintSplit/src/PrintSplit.Cli -c Release -- \
  split hollow-box.stl --out out_hollow --build-volume 120x120x120
```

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
| `--timeout <sec>` | `120` | Time limit in seconds for repair and for planning the cuts, each |

---

## Known limits

- One frame for all cuts: a part whose arms point in different directions can need one to three more pieces than with a frame per piece. Oblique cuts made one after the other do not fit exactly (see [the plane cut guide](../../docs/guides/remeshing-and-deformation.md)).
- The pieces come out in the cut frame and laid flat, not in the file's position. `report.json` records the frame.
- Separate solids with a mean thickness below `--min-wall` and smaller than ten times it are left out.
- Only thin walls along a cut plane are looked for. A slanted face close to a cut can still leave a thin edge.
- Pins sit on one side of a cut, so a piece can rest on a small area when laid flat. The run warns about it; print such a piece with supports.
- A run removes the `plate_*` files of an earlier run from an output folder that holds its report.

## Verification

Run the independent verification suite:

```bash
dotnet test demos/PrintSplit/tests/PrintSplit.Tests/PrintSplit.Tests.csproj -c Release
```

The independent judge (`IndependentSplitJudge`) checks exact `BigRational` volume conservation, pairwise interior disjointness, re-union equality (`ExactMeshBoolean.Union` + `MeshHausdorffDistance`), exact added/removed pin and hole volumes, `PrintPrep` wall thickness (`PrintableCheck.Thickness` and `MaterialBehind`), dense Euclidean pin-to-hole clearance measurement, rotation and 2x scale invariance, determinism, and three planted faults (undersized/interfering hole, lost piece, and pin/hole leaving a thin wall).

### Ten real models

The first 10 entries of [`demos/PrintPrep/data/sample_50.csv`](../PrintPrep/data/sample_50.csv), scaled until they need at least 4 pieces, on a `200 x 200 x 200 mm` printer. The models are downloaded to a temporary folder and never committed. All 10 pass the judge; the pin gap is `0.20000 mm` on every one.

| Model ID | Stratum | Scale | Pieces / Cuts / Pins / Plates | Time (s) |
|---|---|---|---|---|
| `47687` | `clean` | 63.45x | 11 / 10 / 53 / 11 | 4.0 |
| `100036` | `open_or_nonmanifold` | 12.26x | 7 / 6 / 16 / 6 | 1.8 |
| `44917` | `degenerate_or_dup` | 10.04x | 10 / 6 / 12 / 4 | 1.5 |
| `51330` | `self_intersecting` | 4.71x | 8 / 5 / 17 / 2 | 1.6 |
| `112852` | `not_pwn` | 3.63x | 4 / 3 / 8 / 4 | 0.8 |
| `74152` | `clean` | 4.88x | 8 / 7 / 24 / 8 | 1.4 |
| `58394` | `open_or_nonmanifold` | 7.50x | 4 / 3 / 10 / 2 | 1.2 |
| `268657` | `multi_component` | 8.19x | 28 / 14 / 40 / 24 (one speck left out) | 6.5 |
| `51353` | `high_aspect_tri` | 2.29x | 4 / 3 / 6 / 2 | 1.6 |
| `244777` | `high_tris` | 1.70x | 4 / 3 / 10 / 4 | 10.6 |

Times are of the tool alone on a 4-core cloud machine, one run.
