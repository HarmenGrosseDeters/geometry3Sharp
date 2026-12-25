# RepairDesktop

A small Windows desktop demo (G4) for inspecting, repairing, comparing, and saving meshes using the existing `MeshRobustRepair` and `PrintPrep.Core` calls (no custom geometry code).

## Start with one command (Windows)

```powershell
dotnet run --project demos/RepairDesktop/src/RepairDesktop -c Release
```

Build check on Linux:

```bash
dotnet build demos/RepairDesktop/src/RepairDesktop -c Release -p:EnableWindowsTargeting=true
```

Run the cross-platform Core tests:

```bash
dotnet test demos/RepairDesktop/tests/RepairDesktop.Tests -c Release
```

Headless CLI runner (shares `RepairDesktop.Core`, used for scripted checks and Thingi10K sweeps):

```bash
dotnet run --project demos/RepairDesktop/src/RepairDesktop.Cli -c Release -- model.stl --mode robust --save-3mf out.3mf --json
```

(Pass `--allow-marked` to explicitly permit saving a `Marked` `.3mf` result, and `--overwrite` to allow replacing another existing `.3mf` or `_before.obj` / `_after.obj` file.)

## What it does

- **Drop `.stl`, `.obj`, or `.3mf`** anywhere onto the window (or click **Open...**).
- **Inspects and marks defects** reported by `DMesh3`, `MeshRobustRepair.FindDefects`, `MeshRepairMetrics.SelfIntersectionPairs`, and `MeshPostRepairCleanup.FindInvertedComponents`:
  - Red ribbons: open edges (display cap: 5,000, with a visible counter when capped)
  - Magenta triangles: self-intersecting (crossing) pairs (display cap: 40,000 overlay triangles, shown when capped)
  - Orange triangles: inside-out components (parity check; notes when it differs from `FindDefects`'s nonzero-winding rule)
  - Dark grey faces: the back side of the surface, seen through an opening. A whole part in dark grey is inside out
  - Amber triangles: lost surface reported by `MeshRobustRepair.LostTriangleIds` (populated when `MeasureLostArea` is enabled)
- **Repairs** via either `MeshRobustRepair` (with `CheckSelfIntersections`, `MarkLostSurface`, `MeasureAddedSurface`, `MeasureFilledSpace`, `MeasureResultVolumeIoU`, `MeasureLostArea`, `RefuseFilledHollows`) or `PrintPrep` (`FilledHollows.MayStay` + `PrintableCheck.Judge` + `MeshCleanlinessOracle.Check`).
- **Never shows a refused or marked result as good:**
  - **Green (`CLEAN`):** `Apply()` succeeded, `ResultPath` is neither `AlphaWrap` nor `Solidify`, `ResultReason == ""`, `NotCleanReason == ""`, `FindDefects == None`, `MeshCleanlinessOracle` clean, `CheckSelfIntersections` and `MeasureVolumeIoU` enabled, `ResultLosses == None`, `LooseTrianglesLeftOut == 0`, `ThinComponentsRemoved == 0`, no open piece of the file missing as a whole, no place without thickness in the result above a millionth of its surface (`LeftoverPieces`), `UnclearShellsFilled == 0`, `ComponentsFlippedByNesting == 0`, `LostSurfaceShare`/`FilledSpaceShare`/`AddedSurfaceShare`/`VolumeIoU`/`ResultVolumeIoU`/`MissingVolumeShare`/`ExtraVolumeShare` all finite and within thresholds, no filled hollows/spaces, and (in PrintPrep mode) `PrintableCheck` ran and passed. (`LostAreaShare`, shown as "File area not in result", and `LostTriangleIds` are diagnostics, highlighted in amber, because interior walls of overlapping solids are removed by design.)
  - **Amber (`MARKED`):** geometry is clean, but the result was rebuilt (`AlphaWrap` / `Solidify`), the input encloses no solid (e.g., an open sheet that may have become a thin plate), or any loss flag, loose triangle or piece without thickness left out, open piece missing, place without thickness in the result, filled unclear shell, nesting flip, unmeasured/`NaN` check, filled space/hollow, volume loss/addition warning, parity/nonzero note, or missing/failed PrintPrep check is present. Saving requires explicit confirmation (`allowMarked: true` / `--allow-marked`).
  - **Red (`REFUSED`):** refused, unclean, empty, cancelled, or failed. Displays `ResultReason`, `FallbackReason`, `SolidifyReason`, `WrapReason`, `ExactResolveReason`, and `LostParts` details. **Save 3MF** is disabled.
- **Responsive during long repairs:** runs load/inspect/repair/save on background threads with live stage text, elapsed timer, indeterminate progress bar, and **Cancel** wired to `MeshRobustRepair.CancelF`.
- **Save as `.3mf`:** allowlist check (`Clean`, or confirmed `Marked`), never overwrites the opened input file (resolves symlinks across parent directories, compares case-insensitively, and holds `FileShare.Read` on the input during `File.Move`), refuses to replace any other existing file unless `overwrite: true` (`--overwrite` in CLI; `SaveFileDialog.OverwritePrompt` in WPF), atomic temp-file write and read-back verification via `StandardMeshWriter`, `RepairPipeline.LoadMesh`, and `MeshRobustRepair.NotCleanReason`.

## Known limitations

- Built with WPF `Viewport3D` (no extra native packages, no Win32 `HwndHost` drag-and-drop airspace issues); slower than Direct3D 11 on very large meshes (>100k triangles). Display overlays are capped at 5,000 open edges and 40,000 triangles per overlay layer (with visible cap notices).
- `MeshRobustRepair` does not emit live percentage progress, so progress is stage-based and indeterminate.
- Library calls `MeshInspector`'s `FindDefects`/`SelfIntersectionPairs`/`FindInvertedComponents`, `MeshRepairMetrics.VolumeIoU`, `PrintableCheck.Judge`, and the 3MF save read-back check do not accept cancellation tokens; cancellation is checked before/after those steps and inside `MeshRobustRepair.CancelF`.
- Windows UI is verified by `-p:EnableWindowsTargeting=true` compilation on Linux; Core logic, verdicts, cancellation, and 3MF I/O are unit-tested on Linux.
- No mesh files, local paths, or private data are committed.
