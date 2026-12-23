# LostSurfaceRun

Does `MeshRobustRepair.MarkLostSurface` mark right results on real files? Registered in #3248.

`Program.cs` runs one model per process with two arms: the default repair (`def`) and the solidify grid alone (`grid`).
A judge that does not use the mark measures each result against the file (its header has the definitions).
The mark counted here is `OuterSurface`; a row also holds all flags (`flags`, `OpenSurface` = 16) and the share of the open sheets (`open`). The registered run was made before that flag existed: its marks are both together.
`lost_surface.py` plans, fetches, runs and sums up; its header has the commands. The models are fetched outside the repository. Rows hold ids and numbers only.

**Nothing is gone** if the default repair succeeds, at most 1 % of the file's visible surface is farther than 0.1 % of the diagonal of its largest part (parts whose boxes meet: the scale
of the mark, so that empty space in the file does not count) from the result and outside its solid, and every closed part keeps at least half of its solid inside, also in a file that has open parts. A mark on such a result is a **false mark**: this is the registered count (the first 60 of the list).
**A clear loss** is more than 2 % of the visible surface, or a part: twice the share of the mark, because the two are measured differently (the mark: all surface, fixed
samples). Results between 1 % and 2 % are listed apart.

Reported beside it: marks on results with the right volume (agreement 0.99, every part kept; only where the file's winding number decides, at 98 % of the points for a
closed file and 80 % for an open one). A right volume can hide surface that is gone, eg an open sheet, so such a mark can be true.

Each closed part is judged by 200 points of its own inside it, however small it is in the file and whatever lies beside it. Not judged, and counted by the summary:

- flat: it fills less than 0.05 % of its own box, or is thinner than the distance within which the repair welds vertices (1e-8 of the diagonal), eg a double-sided sheet or a thin tilted rod;
- thin: a shell whose wall fills less than 5 % of its inside;
- hollow: the solid is around it and its inside is empty in the file, so it is no part. A hollow in a shell of which about half is missing cannot be told from a part and is judged as one;
- unclear: open surface around it takes its solid back: a hollow in a shell with a hole, or a part between two or more open sheets.

A part that touches an open part at a vertex or an edge counts as open. Closed parts that touch are judged as one (`parts_joined` counts them, inner walls included). A part that the result covers, a filled cavity and a removed inner wall are not counted as gone.

**Shares of the whole file remain** where the mark has them too: 1 % and 2 % of the visible surface. A small closed part that is lost is a loss all the same; the summary
says how many losses, and how many marked results, are such parts only. Lost open parts (at least 10 of the 20,000 samples visible) are counted beside it.

Rows that say `timeout`, `not fetched` or `process failed` fill their place in the list: read their number, which the summary prints, before the registered one.
`tools/local_bench.py` does not fetch a missing file again and ends with exit code 0 also when rows are missing; the summary text says so.

## Canaries

All must come out as below, else `summary` exits with 1 and the run is invalid.

| Case | Expected |
|---|---|
| `canary-wall` (box and thin plate) | `def`: `PassThrough`, not marked. `grid`: `Solidify`, marked, `parts_lost` 1 (share 0.2515) |
| `canary-soup` (sphere, a fifth of the triangles missing) | `def`: `Solidify`, `vis_lost` above 0.01 (0.0646), not marked: the surface lies inside the result, which bulges over it (`vis_lost_out` 0.0164: rims of the holes, below 0.02) |
| `canary-tube` (two boxes joined by a tube, one inside out, #3413) | `def`: marked, share 0.507: half of the surface is gone; today with `Apply()` true and no word without the mark |
| `canary-part` (a box with a triangle missing, and a closed cube) | the judge alone, on a planted result without the cube: `parts_lost` 1, `vis_lost_out` below 0.01, a clear loss. More planted results: a cube beside a sheet 30 times its size, removed (lost) and kept (not lost); a cube a tenth of that size, removed (lost); a hollow box beside the sheet, kept (not lost, 1 hollow); a hollow in a box with a triangle missing, kept (not judged); a cube of which 40 % (lost) or 60 % (not lost) is left; a sheet close to one of two cubes far apart, removed (an open part lost) |

## The registered check on your own machine (Windows, Linux or macOS)

Needs git, the .NET 10 SDK, Python 3.8 or newer (standard library only) and 5 GB of free disk. In a checkout of the registered commit, with a folder outside the repository:

```
python benchmarks/LostSurfaceRun/lost_surface.py local C:\g3-lost-surface
```

It builds, runs the canaries (and stops if one is wrong), downloads the 120 files from huggingface.co (60 Thingi10K, 60 web, a fixed list; files that a trial has read are left
out), runs each in its own process and prints the summary and the path of the result file. It chooses the number of files at a time: one for each 4 threads and 3 GB of free
memory, with 4 threads and 2 GB left free (`--jobs` overrides it). The same command goes on after a break.
`--trial` first runs the steps on 4 files that are not in the list (a minute or two). A file over the limit of 600 s runs once more alone.

The result file holds the commit, ids, counts, shares, times and verdicts: no path, user or machine name and no mesh. Delete the folder afterwards: the models have their own
licences and are never committed or passed on. Do not change the code, the limits or the timeout, and do not judge results by eye.

On GitHub: `lost-surface.yml` (manual only).
