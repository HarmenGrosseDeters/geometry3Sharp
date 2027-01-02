# SkinWeightsCompare (issue #3714)

`MeshSkinWeights` of two library commits and Blender's automatic weights against the artist's own weights, on rigged figures
from Objaverse 1.0 (CC BY and CC0). Sample rule, measures and bar: the pre-registration on #3714.

- `draw.py` wrote `sample.csv` from the file headers alone (object ids only).
- `run.py` downloads each file, runs every variant and prints one `ROW` line each; the file is deleted right after.
- `report.py` sums the `ROW` lines up.
- Blender runs as a black box from PyPI (`bpy==5.3.1`, Python 3.13). It is GPL: it is not shipped and its code is not read.

No mesh and no geometry is committed or uploaded.
