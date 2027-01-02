# SkinWeightsCompare (issue #3714)

`MeshSkinWeights` of two library commits and Blender's automatic weights against the artist's own weights, on rigged figures
from Objaverse 1.0 (CC BY and CC0). Sample rule, measures and bar: the pre-registration on #3714.

- `draw.py` wrote `sample.csv` from the file headers alone (object ids only).
- `run.py` downloads each file, runs every variant and prints one `ROW` line each; the file is deleted right after.
- `report.py` sums the `ROW` lines up.
- Blender runs as a black box from PyPI (`bpy==5.3.1`, Python 3.13). It is GPL: it is not shipped and its code is not read.

No mesh and no geometry is committed or uploaded.

## Result, 2027-01-02

196 of the 220 figures passed the rules fixed beforehand. Median share of wrong-limb positions: ours plain 9.2 %, with limb
groups only 3.0 %, with trunk areas only 0.73 %, with both 0.13 %; Blender 3.6 % on the 92 figures it weighted (best of five
sizes and clean-ups). Numbers and limits: the result comment on #3714. Runs 53297722161, 53300538199, 53303066495.

The runs used `real-data-web-sample.yml` with its jobs replaced on the branch, at commit 287f24a0 (all variants), 4f01a191
(`blender-best`) and the one after it (`onlygroups`, `onlyareas`); that change is not part of the PR.
