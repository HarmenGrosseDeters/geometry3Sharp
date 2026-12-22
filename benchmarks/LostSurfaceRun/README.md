# LostSurfaceRun

Does `MeshRobustRepair.MarkLostSurface` mark right results on real files? Registered in #3248.

`Program.cs` runs one model per process with two arms: the default repair (`def`) and the solidify grid alone (`grid`).
A judge that does not use the mark measures each result against the file (its header has the definitions).
`lost_surface.py` plans, fetches, runs and sums up; its header has the commands. The models are fetched outside the repository. Rows hold ids and numbers only.

**Nothing is gone** if the default repair succeeds, at most 1 % of the file's visible surface is farther than 0.1 % of the diagonal from the result and outside its
solid, and every closed part keeps at least half of its solid inside, also in a file that has open parts. A mark on such a result is a **false mark**: this is the registered count (the first 60 of the list).
**A clear loss** is more than 2 % of the visible surface, or a part: twice the share of the mark, because the two are measured differently (the mark: all surface, fixed
samples). Results between 1 % and 2 % are listed apart.

Reported beside it: marks on results with the right volume (agreement 0.99, every part kept; only where the file's winding number decides, at 98 % of the points for a
closed file and 80 % for an open one). A right volume can hide surface that is gone, eg an open sheet, so such a mark can be true.

Not judged: a closed part with fewer than 10 of the 100,000 random points inside (about 0.01 % of the volume of the file's box; the summary counts them), and one that touches
an open part at a vertex. A part that the result covers, a filled cavity and a removed inner wall are not counted as gone.

## Canaries

All must come out as below, else `summary` exits with 1 and the run is invalid.

| Case | Expected |
|---|---|
| `canary-wall` (box and thin plate) | `def`: `PassThrough`, not marked. `grid`: `Solidify`, marked, `parts_lost` 1 (share 0.2515) |
| `canary-soup` (sphere, a fifth of the triangles missing) | `def`: `Solidify`, `vis_lost` above 0.01 (0.0646), not marked: the surface lies inside the result, which bulges over it (`vis_lost_out` 0.0164: rims of the holes, below 0.02) |
| `canary-tube` (two boxes joined by a tube, one inside out, #3413) | `def`: marked, share 0.507: half of the surface is gone; today with `Apply()` true and no word without the mark |
| `canary-part` (a box with a triangle missing, and a closed cube) | the judge alone, on a planted result without the cube: `parts_lost` 1, `vis_lost_out` below 0.01, a clear loss |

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
