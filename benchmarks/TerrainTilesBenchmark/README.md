# TerrainTilesBenchmark (Stage 1 Spike)

Prototype and measurement harness for Stage 1 of tiled multi-LOD terrain generation (issue #4635).

## Data & Terms of Use

`UsgsFetcher` downloads five `513 × 513` m (`1.0 m` cell size, projected NAD83 / UTM meters) windows from the **USGS 3D Elevation Program (3DEP) 1-meter DEM** ImageServer (`https://elevation.nationalmap.gov/arcgis/rest/services/3DEPElevation/ImageServer/exportImage`):

- `flat`: Red River Valley plain, MN/ND (`EPSG:26914`)
- `hilly`: Blue Ridge hills, NC (`EPSG:26917`)
- `steep`: Yosemite Valley cliffs, CA (`EPSG:26911`)
- `coast`: Coastal Maine/WA window containing genuine `NoData` ocean cells
- `city`: San Francisco urban hills & embankments, CA (`EPSG:26910`)

Terms of use: **U.S. Public Domain** (17 U.S.C. § 105). Credit: *"Map services and data available from U.S. Geological Survey, National Geospatial Program."*

Downloaded GeoTIFFs live under `data/` (ignored by `.gitignore`), are **never committed**, and are deleted at the end of Stage 1.

## Usage

```powershell
dotnet build benchmarks\TerrainTilesBenchmark\TerrainTilesBenchmark.csproj -c Release -m:4
dotnet run --no-build --project benchmarks\TerrainTilesBenchmark\TerrainTilesBenchmark.csproj -c Release -- fetch
dotnet run --no-build --project benchmarks\TerrainTilesBenchmark\TerrainTilesBenchmark.csproj -c Release -- baseline-save
dotnet run --no-build --project benchmarks\TerrainTilesBenchmark\TerrainTilesBenchmark.csproj -c Release -- stage1
dotnet run --no-build --project benchmarks\TerrainTilesBenchmark\TerrainTilesBenchmark.csproj -c Release -- baseline-verify
```
