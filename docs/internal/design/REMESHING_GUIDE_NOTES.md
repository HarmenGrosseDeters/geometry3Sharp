# Notes moved out of the remeshing guides

History and measurement background for maintainers. The guides describe the present behaviour.

## Normal flips before #1578

Before the guards of issue #1578, `PreventNormalFlips` held 1 to 11 triangles facing against the input surface and self-intersections in passes 3 to 7 (the same box at a 1 % target and 10 passes: 807 inverted triangles of 103946), from flat triangles that collapses left and from smoothing and projection moves; now it holds none at any pass (`RemesherPreventNormalFlipsTests`), also on a 1 % target.

## Quad status before #1786

(they were `Success`, so a field whose `Compute()

## ARAP trial iterations: former default (#2708)

(the former default; measured before the default became 200 with the energy stop)
