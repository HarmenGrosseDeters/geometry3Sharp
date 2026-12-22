# LostSurfaceRun

Does `MeshRobustRepair.MarkLostSurface` mark right results on real files? Registered in #3248.

`Program.cs` runs one model per process with two arms: the default repair (`def`) and the solidify grid alone (`grid`).
A judge that does not use the mark measures each result against the file (its header has the definitions).
`lost_surface.py` plans, fetches, runs and sums up; its header has the commands. The models are fetched outside the repository. Rows hold ids and numbers only.

A result is right if its volume agrees with the file at 0.99 and every closed part keeps at least half of its solid inside. A file is judged only where its
winding number decides (98 % of the points for a closed file, 80 % for an open one).

A result has lost something if more than 2 % of the file's visible surface is gone (farther than 0.1 % of the diagonal from the result, and outside its solid)
or a closed part is. This needs no agreement of the volumes, so it is counted for every successful result. Twice the share of the mark, because the two are
measured differently (the mark: all surface, fixed samples); results between 1 % and 2 % are listed apart.

## Canaries

All must come out as below, else `summary` exits with 1 and the run is invalid.

| Case | Expected |
|---|---|
| `canary-wall` (box and thin plate) | `def`: `PassThrough`, not marked. `grid`: `Solidify`, marked, `parts_lost` 1 (share 0.2515) |
| `canary-soup` (sphere, a fifth of the triangles missing) | `def`: `Solidify`, `vis_lost` above 0.01 (0.0646), not marked: the surface lies inside the result, which bulges over it (`vis_lost_out` 0.0164: rims of the holes, below 0.02) |
| `canary-tube` (two boxes joined by a tube, one inside out, #3413) | `def`: marked, share 0.507: half of the surface is gone; today with `Apply()` true and no word without the mark |

## The registered check, by hand (Windows, Linux or macOS)

Needs git, the .NET 10 SDK, Python 3.8 or newer (standard library only) and about 5 GB of free disk. `<commit>` is the full SHA of the registration; `<work>`
is a new, empty folder outside the repository. On Windows `python` may be called `py -3`.

1. `git fetch origin <commit>` and `git worktree add --detach <work>/src <commit>`; run the other steps in `<work>/src`. `git rev-parse HEAD` must print `<commit>`.
2. `dotnet build benchmarks/LostSurfaceRun/LostSurfaceRun.csproj -c Release`
3. `python -I benchmarks/LostSurfaceRun/lost_surface.py plan <work>/cases.jsonl --set both --count 60`
   writes the list: 3 canaries, then 120 models (60 Thingi10K, 60 web, alternating). The list is fixed; do not replace or reorder models.
4. `python -I benchmarks/LostSurfaceRun/lost_surface.py fetch <work>/data <work>/cases.jsonl`
   downloads from huggingface.co and waits by itself where the server asks for it. Called again it fetches only what is missing. A model it reports as "not fetched" stays in the list.
5. `python -I benchmarks/LostSurfaceRun/lost_surface.py run <work>/cases.jsonl <work>/data <work>/rows.jsonl --timeout 600`
   runs one model at a time, each in its own process with at most 600 s, and writes one row each. The canaries come first: if step 6 says they are wrong, stop and
   report it. Stopped or restarted, the same command goes on after the last row. Keep the machine on mains power.
6. `python -I benchmarks/LostSurfaceRun/lost_surface.py summary <work>/rows.jsonl`
   must begin with `Canaries: as expected`. Its second line is the registered count of right results marked by mistake, the next ones say on how many marked results nothing is gone, what the mark costs, and how many
   results lost surface or a part and are not marked. The exit code is 1 if a canary is missing or wrong.
7. Upload `rows.jsonl` and the output of step 6, nothing else. A row holds the model id, counts, shares and times, no path, user or machine name and no mesh. Then
   remove `<work>` (`git worktree remove <work>/src`, then the folder): the models have their own licences and are never committed or passed on.

To go faster, split step 5: `plan ... --shard I --shards K` writes part I (0 to K-1) of the list, each with all canaries. Run each part with its own cases and rows
file, at most one part per 4 CPU cores and 4 GB of memory, and give `summary` all rows files. Do not change the code, the limits or the timeout, and do not judge results by eye.
