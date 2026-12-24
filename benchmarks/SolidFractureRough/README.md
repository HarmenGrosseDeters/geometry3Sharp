# SolidFracture with rough break faces (#3739)

`dotnet run -c Release [-- <folder with .stl>]`: flat against rough break faces on generated solids, or on the closed,
clean STL models of a folder. Every success is checked: volume, clean pieces, a reversed twin for every inner triangle,
outer triangles on the solid, and 60 points inside the solid that must each lie in one piece. `R="0 0.03"` picks the
roughness values.

Run of 2026-12-24 (linux, net10.0, one cloud machine, roughness 0, 0.03 and 0.05):

| data | rough runs | success | volume error | time rough | time flat |
| --- | --- | --- | --- | --- | --- |
| 5 generated solids, 8 and 20 seeds | 20 | 20 | <= 3e-15 | 30 to 720 ms | 20 to 680 ms |
| 9 Thingi10K models, 8 and 20 seeds | 36 | 36 | <= 3e-10 | 60 to 1100 ms | 60 to 1030 ms |

The flat results are bit for bit those of the code before the change. The times are for `RoughnessSize` 0.2; the
review of #3747 measured 3 to 5 s at 0.1 and 11.5 s on a cube with 30 seeds at 0.05 (462,000 triangles).
