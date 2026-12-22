# LostSurfaceRun

Does `MeshRobustRepair.MarkLostSurface` mark right results on real files? Registered in #3248.

`Program.cs` runs one model per process with two arms: the default repair (`def`) and the solidify grid alone (`grid`).
A judge that does not use the mark measures each result against the file (its header has the definitions).
`lost_surface.py` plans, fetches, runs and sums up; its header has the commands. The models are fetched outside the repository. Rows hold ids and numbers only.

A result is right if its volume agrees with the file at 0.99 and every closed part keeps at least half of its solid inside. A file is judged only where its
winding number decides (98 % of the points for a closed file, 80 % for an open one).

## Canaries

Both must come out as below, else `summary` exits with 1 and the run is invalid.

| Case | Expected |
|---|---|
| `canary-wall` (box and thin plate) | `def`: `PassThrough`, not marked. `grid`: `Solidify`, marked, `parts_lost` 1 (share 0.2515) |
| `canary-soup` (sphere, a fifth of the triangles missing) | `def`: `Solidify`, `vis_lost` above 0.01 (0.0646), not marked: the surface lies inside the result, which bulges over it |
