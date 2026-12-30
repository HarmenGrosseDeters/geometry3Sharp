# PrintPartsShowcase

Command-line example that builds three 3D-printable parts procedurally with `geometry3Sharp`, runs printability checks, writes millimeter-unit 3MF files, verifies each written 3MF by reading it back, and prints one summary table:

1. `lamp_shade`: gyroid sheet lattice (`TpmsLattice`) between two concentric rings (`r_in = 35 mm`, `r_out = 45 mm`, `h = 70 mm`).
2. `wall_bracket`: L-bracket with two gusset ribs and two `6.4 mm` through screw holes (`SolidOps.Union` / `SolidOps.Difference`).
3. `heat_sink`: base plate (`60 x 50 x 6 mm`) with seven vertical fins (`SolidOps.Union`).

Checks reported for every part (nothing is silently cleaned up or removed):

- Closedness and `MeshRobustRepair.FindDefects` (excluding self-intersections, checked separately)
- Connected component count and loose part count (`MeshConnectedComponents`)
- Exact self-intersections (`MeshRepairMetrics.HasSelfIntersections`)
- 3MF read-back check (`StandardMeshReader.ReadMeshes`): expects 1 closed, defect-free, non-self-intersecting part with relative volume error `<= 1e-4`
- Wall thickness (`gs.MeshWallThickness`, default `InscribedSphere`): minimum, area-weighted 1st percentile (`p1`), and percentage of valid surface area below `0.4 mm`
- Overhang area, fraction, and unsupported minima (`OverhangAnalysis`, `45°`, build plate `z = 0` excluded)
- Volume (`MeshMeasurements.VolumeArea`)
- Wall-clock time per step (build, lattice, topology, crossings, wall thickness, overhangs, 3MF write, 3MF read-back)

The program exits with code `1` if any part fails closedness, defects, loose parts, self-intersections, or 3MF read-back, and code `2` on invalid CLI arguments.

## Usage

```bash
dotnet run --project demos/PrintPartsShowcase/PrintPartsShowcase.csproj -c Release -- --out /path/outside/repo
```

Pass `--wall-method ray` for edge-to-edge wall thickness:

```bash
dotnet run --project demos/PrintPartsShowcase/PrintPartsShowcase.csproj -c Release -- --out /path/outside/repo --wall-method ray
```

Options: `--part all|lamp|bracket|heatsink`, `--out <dir>` (defaults to a temporary folder outside the repository), `--lattice-div <N>` (default `20`), `--cell-size <mm>` (default `20.0`), `--vf <frac>` (default `0.34`), `--wall-method inscribed|ray|sdf` (default `inscribed`), `--skip-wall`.

## Expected output (net10.0, Release, Linux)

Default (`--lattice-div 20`, `--wall-method inscribed`):

| Part | Tris | Closed | Defects | Parts (Loose) | Self-Cross | ReadBack | Wall[inscribed] min/p1/<0.4mm | Overhang (mm² / %) | Unsup. Min | Volume (cm³) | Build / Lat / Topo / Cross / Wall / OH / Write / RB (ms) | Notes |
| --- | ---: | :---: | --- | ---: | :---: | :---: | ---: | ---: | ---: | ---: | --- | --- |
| lamp_shade | 163580 | yes | none | 1 (0) | no | ok | 0.00/0.30/1.61% (nan:0) | 5896.0 (9.1%) | 129 | 78.62 | 12079 / 5129 / 107 / 221 / 3720 / 148 / 870 / 1142 | tpms=Ok div=20 cell=20.0 vf_req=0.34 vf_real=0.330 mean_w=1.88mm cells=630403 shifts=0 raw_lat_loose=4 |
| wall_bracket | 316 | yes | none | 1 (0) | no | ok | 1.33/1.33/0.00% (nan:0) | 60.2 (0.5%) | 0 | 26.62 | 156 / 0 / 6 / 1 / 9 / 0 / 3 / 3 | back=6mm shelf=6mm holes=2xD6.4mm ribs=2 |
| heat_sink | 180 | yes | none | 1 (0) | no | ok | 0.67/2.00/0.00% (nan:0) | 0.0 (0.0%) | 0 | 47.40 | 34 / 0 / 0 / 0 / 6 / 0 / 1 / 1 | base=60x50x6mm fins=7 w=3mm gap=6mm h=28mm |

With `--wall-method ray`:

| Part | Tris | Closed | Defects | Parts (Loose) | Self-Cross | ReadBack | Wall[ray] min/p1/<0.4mm | Overhang (mm² / %) | Unsup. Min | Volume (cm³) | Build / Lat / Topo / Cross / Wall / OH / Write / RB (ms) | Notes |
| --- | ---: | :---: | --- | ---: | :---: | :---: | ---: | ---: | ---: | ---: | --- | --- |
| lamp_shade | 163580 | yes | none | 1 (0) | no | ok | 0.00/0.73/0.49% (nan:0) | 5896.0 (9.1%) | 129 | 78.62 | 11352 / 4851 / 94 / 186 / 1329 / 153 / 919 / 1049 | tpms=Ok div=20 cell=20.0 vf_req=0.34 vf_real=0.330 mean_w=1.88mm cells=630403 shifts=0 raw_lat_loose=4 |
| wall_bracket | 316 | yes | none | 1 (0) | no | ok | 4.00/4.00/0.00% (nan:0) | 60.2 (0.5%) | 0 | 26.62 | 130 / 0 / 7 / 2 / 6 / 0 / 2 / 3 | back=6mm shelf=6mm holes=2xD6.4mm ribs=2 |
| heat_sink | 180 | yes | none | 1 (0) | no | ok | 3.00/3.00/0.00% (nan:0) | 0.0 (0.0%) | 0 | 47.40 | 28 / 0 / 0 / 0 / 1 / 0 / 1 / 3 | base=60x50x6mm fins=7 w=3mm gap=6mm h=28mm |

## Notes

- **Why `InscribedSphere` reads thin (`#4647`):** the inscribed-sphere method is cut short at every convex 90° edge, so it reports `0.67 mm` on the `3 mm` heat-sink fins and `1.33 mm` on the `4 mm` bracket ribs. With `--wall-method ray`, those read `3.00 mm` and `4.00 mm`. On the curved gyroid `lamp_shade`, a single minimum (`0.00 mm`) says little: most of the area below `0.4 mm` (`71%` `inscribed`, `76%` `ray`) is where the inner and outer cylinders cut the gyroid into feather edges; `p1` is `0.30 mm` (`inscribed`) / `0.73 mm` (`ray`) and only `1.61%` / `0.49%` of the surface area is below `0.4 mm`.
- **Lamp shade overhangs:** the gyroid lattice has `5896.0 mm²` (`9.1%`) overhanging beyond `45°` and `129` unsupported local minima spread over the height (`10` below `z = 10 mm`, `110` between `10` and `60 mm`, `9` above `60 mm`). Printing this part requires support or a steeper cell angle.
- **Why `--lattice-div 20` is the default (`cell_size = 20 mm`, `vf = 0.34`):**
  - At `div=10` (cube `2.0 mm`), the gyroid wall (`mean_w = 1.67 mm`) is thinner than two cubes, so marching cubes pinches off `196` loose 8-triangle specks (`vf_real = 0.288`, `140` loose parts remaining after unioning the rings, `1.8 s` lattice / `4.8 s` build).
  - At `div=20` (cube `1.0 mm`), `vf_real = 0.330` and `mean_w = 1.88 mm` (`~5 s` lattice / `~12 s` build); `TpmsLattice` still emits `4` loose boundary tabs (`#4640`), all of which bond into the top and bottom rings so the final shade is `1` connected part (`0` loose).

Generated 3MF files must stay outside the repository; no mesh or image files are committed.
