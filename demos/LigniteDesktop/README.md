# LigniteDesktop

An open-pit lignite mine on real public terrain (Hambach block, NRW), dug by bucket-wheel excavators with the exact booleans of `geometry3Sharp`. It is a **test rig for the library**: thousands of near-coplanar cuts into a laser-scanned surface, each checked for closed, manifold, overhang-free results. It is not a planning tool. Every volume, plan and stability figure is non-certified, and the coal seam is assumed.

## Status

The mine simulation is frozen (owner decision 2026-12-21):

- **Goes on:** probes that try one library operation on the real terrain (as in #3204), each with a rule for when to drop it.
- **Fixes only:** fleet, belts and spreaders, planning, water, geotechnics, time model, machine models.
- **Not continued:** the fill check, and the geotechnics and groundwater validation.

## Run

The app is WPF and Direct3D 11 and needs Windows:

```bash
dotnet run --project demos/LigniteDesktop -c Release
```

It loads the 1 m terrain on first start (cached in `%LocalAppData%\G3Lignite\`), then *Auto Mode* starts the default fleet: 4 excavators and 3 spreaders. The planner places excavators from the top down, and only the fourth goes to the pit floor, where the seam is. With fewer excavators a run moves overburden only.

An MCP server on `localhost:5199` offers the same functions to scripts.

It builds on Linux too, as CI does (label `full-ci`):

```bash
dotnet build demos/LigniteDesktop -c Release -p:EnableWindowsTargeting=true
```

Without a window, `benchmarks/TerrainDigBenchmark` runs the same auto mode on the same terrain:

```bash
dotnet run --project benchmarks/TerrainDigBenchmark -c Release -f net10.0 -- record --hours 24 --ui --hourly --out <dir>
```

Measured with this command (24 simulated hours, seed 1, about 13 minutes):

| Excavators | Dug (bank m³) | Coal delivered (bank m³) | Cuts | Refused cuts |
|---|---:|---:|---:|---:|
| 3 (`--excavators 3`, the default before) | 374,060 | 0 | 4,114 | 143 |
| 4 (default) | 525,566 | 117,050 | 5,366 | 396 |

Both runs keep every mine invariant and leave no overhang. A refused cut is one that would undercut a belt or leave an overhang; it is skipped, not repaired.

**Cut the ground open at the section line** (under *Vertical section*; a 10 km line takes about 1 to 3 s, in the background) hides the ground between the camera and the line and shows the layers in the cut face. The face comes from `SolidPlaneCut` on solids built from the layers (`GroundSection.cs`, no display code). Machines, belts and clicks ignore the cut. Fill shows in rust orange, whether it lies above the loaded terrain or in a hole that was dug and filled again.

## What is real and what is assumed

- **Real:** the terrain (DGM1 2022, 1 m), the older Copernicus surface, aerial photos, groundwater levels, and the exact geometry of every cut.
- **Assumed:** the seam (70 m thick, its depth set so that the real pit floor lies in coal), layer depths, soil values, machine availability and shift rules. Coal volumes and stripping ratios follow from these assumptions.
- `useCopernicusComparison` and `compare_terrain_epoch` compare the loaded terrain with the older Copernicus surface. Changes below 8 m are not counted, neither in the volumes nor in the planned-against-actual overlap.

## Data and licences

Nothing is committed; the app downloads the data at run time. Sources and licences are listed in [terrain-analysis-and-spatial.md](../../docs/sources/terrain-analysis-and-spatial.md#lignite-demo-surface-textures-lidar-osm--nrw-groundwater-calibration).

Copernicus WorldDEM-30 ([licence](https://documentation.dataspace.copernicus.eu/APIs/SentinelHub/Data/DEM/resources/license/License-COPDEM-30.pdf), Article 6) has duties for everyone who passes the data or a result made from it on:

- show the credit, the liability disclaimer and the no-endorsement line (`CopernicusDem.Credit`; the app shows it and the comparison results carry it);
- bind the people you pass it on to by the same duties (Article 6(e)). Keep the credit in screenshots, exports and reports, and tell the recipients.

## Design notes

[LIGNITE_EXACT_DIG.md](../../docs/internal/design/LIGNITE_EXACT_DIG.md) (the exact cuts, the part that tests the library), [MINE_DIGITAL_TWIN.md](../../docs/internal/design/MINE_DIGITAL_TWIN.md) (invariants), [LIGNITE_STRESS_TEST.md](https://github.com/HarmenGrosseDeters/geometry3Sharp/blob/f30fc4b172493fbbe0a9ee4e6cbbd556a96aa0eb/docs/internal/design/LIGNITE_STRESS_TEST.md) and the other `LIGNITE_*` and `MINE_*` entries of the [design index](../../docs/internal/design/README.md).
