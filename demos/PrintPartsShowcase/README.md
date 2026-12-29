# PrintPartsShowcase

Command-line example that builds three 3D-printable parts procedurally with `geometry3Sharp`, runs printability checks, writes millimeter-unit 3MF files, and prints one summary table:

1. `lamp_shade`: gyroid sheet lattice (`TpmsLattice`) between two concentric rings (`r_in = 35 mm`, `r_out = 45 mm`, `h = 70 mm`).
2. `wall_bracket`: L-bracket with two gusset ribs and two `6.4 mm` through screw holes (`SolidOps.Union` / `SolidOps.Difference`).
3. `heat_sink`: base plate (`60 x 50 x 6 mm`) with seven vertical fins (`SolidOps.Union`).

Checks reported for every part (nothing is silently cleaned up or removed):

- Closedness and `MeshRobustRepair.FindDefects` (excluding self-intersections, checked separately)
- Connected component count and loose part count (`MeshConnectedComponents`)
- Exact self-intersections (`MeshRepairMetrics.HasSelfIntersections`)
- Minimum wall thickness (`gs.MeshWallThickness`, default `InscribedSphere`)
- Overhang area, fraction, and unsupported minima (`OverhangAnalysis`, `45°`, build plate `z = 0` excluded)
- Volume (`MeshMeasurements.VolumeArea`)
- Wall-clock time per step (build, lattice, topology, crossings, wall thickness, overhangs, 3MF export)

## Usage

```bash
dotnet run --project demos/PrintPartsShowcase/PrintPartsShowcase.csproj -c Release -- --out /path/outside/repo --lattice-div 20
```

The lamp shade needs `--lattice-div 20` (default cell size `20 mm`, volume fraction `0.34`):

- At `div=10` (cube `2.0 mm`), the gyroid wall (`mean_w = 1.67 mm`) is thinner than two cubes, so marching cubes pinches off `196` loose 8-triangle specks (`vf_real = 0.288`, `140` loose parts remaining after unioning the rings, `1.8 s` lattice / `4.8 s` build).
- At `div=20` (cube `1.0 mm`), `vf_real = 0.330` and `mean_w = 1.88 mm` (`6.7 s` lattice / `13.5 s` build); `TpmsLattice` still emits `4` loose boundary tabs (`#4640`), all of which bond into the top and bottom rings so the final shade is `1` connected part (`0` loose).

Options: `--part all|lamp|bracket|heatsink`, `--out <dir>`, `--lattice-div <N>`, `--cell-size <mm>`, `--vf <frac>`, `--wall-method inscribed|ray|sdf`, `--skip-wall`.

Generated 3MF files must go outside the repository; no mesh or image files are committed.
