# ExperimentalRealData

Success rates on real data for classes the main README lists as "Experimental mostly because we have no success rate":
`TerrainTilePyramid`, `TerrainBuildingPad`, `OverhangAnalysis`, `MeshLayoutOptimizer`, `LoopSubdivision`,
`CatmullClarkSubdivision`, the managed part of the Godot adapter, `Nesting2d`, `MeshTangents`, glTF materials.
Every judge is written in this folder and uses no verdict of the code under test; each has a canary with a known answer
and one to three planted faults it must catch, and a run without all canaries is invalid.

Run on a runner with `.github/workflows/real-data-run.yml` (`kind=bench`, `target=ExperimentalRealData`), or locally:

    python3 tools/real_sample.py --out <dir outside the repository> --usgs 5 --thingi 5
    dotnet run --project benchmarks/ExperimentalRealData -c Release -- [features=tiles,pad] [webfirst=1100] <dir>

The textured web models (Objaverse, CC BY / CC0) are fetched by the program into a temporary folder and deleted.
