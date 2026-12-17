# RepairFidelityThingi

`MeshRobustRepair` on the self-intersecting Thingi10K models (`benchmarks/BooleanComparison/thingi-pairs/selfint_models.csv`; 4476 of them have at most 1M
triangles): the repair returns a clean mesh, but is it still the right solid? Nothing of the data is committed; the models are fetched from huggingface at run
time into a directory outside the repository, and the rows hold ids, sizes, verdicts and ratios, never a mesh or a coordinate. Every row is also printed to the job
log as `row| <json>`; `summary` reads rows files and saved job logs.

One process is one model and prints one JSON row. Measures (volumes are shares of the reference solid, distances shares of the input's bounding box diagonal):

| field | meaning |
|---|---|
| `vol_change`, `vol_missing`, `vol_extra`, `vol_iou` | the result against the winding number solid of the input (inside-out parts oriented), `MeshFidelityMetrics`; `vol_change` = extra - missing |
| `outer_vol_*` | the same against the solid of the input's outer faces only (interior walls and double layers dropped, which a repair does on purpose) |
| `hd_res_in` | certified upper bound of the one-sided Hausdorff distance result -> input (`MeshHausdorffDistance`): geometry the repair invented; computed to a tolerance of 1e-6 of the diagonal, far below the smallest reporting bin (1e-4), so an exact repair bins as 0 |
| `outer_max_in_res`, `max_in_res`, `max_res_in`, `chamfer` | sampled (lower bound) largest distances input (outer surface / all faces) -> result, result -> input, and the mean over both |
| `signed_vol_in/out` | divergence theorem volumes (diagnostic: the input's is not a volume where it intersects itself) |
| `verdict` | `clean`, `not clean`, `failed` (`Apply()` false, no measures), `exception`, `load-failed`, `timeout`, `process failed` |

An input whose triangles disagree in orientation along some edges (about 80 on the models 51317 to 51326) has no winding number solid: its volume and winding measures use its consistently oriented copy (`inconsistent_edges_in`, `ref_oriented`), which is also how the repair reads it; on the raw input they report a repair of such a model as a different solid (a sphere with a flipped patch shows it: signed volume 1.3 against 4.16, IoU 0.585 on the raw reference, 1 on the oriented one). `--probe` prints the orientation steps of the repair stage on the input and the closed shells (up to 40) with signed volume before and after orientation, nesting depth, smallest container, volume ratio to it, relative distance to its surface and the winding number of the rest of the model at the shell's sample points (numbers only; how the nesting cases of #2609 were told apart); `--meshfix BIN` (workflow input `meshfix`) runs MeshFix (GPL, owner OK 2026-12-11: a black box, built and run on the runner, its code never read or ported) on every model and measures its result the same way, with a paired comparison in the summary.

The summary counts the nesting cases of #2609 (outward nested shells refused as "nesting ambiguous"; inward shells nested in inward shells silently read as a cavity; closed parts of both signs with a negative part kept; outward nested shells flipped but not refused) from the input's closed parts by sign (`closed_pos_parts_in`, `closed_neg_parts_in`, `open_parts_in`) and the result's inside-out parts, with the model ids.

The thresholds of the summary (volume 0.1 / 1 / 5 %, distance 1e-4 / 1e-3 / 1e-2 of the diagonal) are reporting bins, not pass criteria. The measures that need sampling have a
budget per case (`--budget`, default 60 s); a measure over it is left out of the rates and counted. The MeshFix comparison is optional (workflow input `meshfix`, owner OK 2026-12-11 as a black box); its public README says that by default it keeps only the largest component and treats the others as noise, so on inputs with several parts its volume and distance measures against the whole input are low by design, not a defect of the tool.

```
dotnet build benchmarks/RepairFidelityThingi/RepairFidelityThingi.csproj -c Release
S=benchmarks/RepairFidelityThingi/thingi_fidelity.py
python3 $S plan cases.jsonl --count 50 --shard 0 --shards 4       # --max-tris 1000000 --mode on|off; count 0 = all
python3 $S fetch ~/thingi-data cases.jsonl
python3 $S run cases.jsonl ~/thingi-data rows.jsonl --timeout 300
python3 $S summary rows.jsonl
python3 benchmarks/RepairFidelityThingi/test_thingi_fidelity.py   # planning and summary, no network
```

On GitHub the workflow `repair-fidelity-thingi.yml` (manual only, read-only token, GitHub-hosted, 40 shards by default) runs the shards and writes the summary to the step summary and the log.

`--ftetwild BIN` (workflow input `ftetwild`, owner OK 2026-12-16, #2900) runs fTetWild (MPL-2.0, a black box built from a pinned commit on the runner, its code never read or ported) on every model and measures the boundary surface of its tetrahedral mesh the same way. What the number measures: that surface against the input. fTetWild is an envelope-based tetrahedral mesher (default epsilon about 1e-3 of the diagonal), not a repair tool like MeshFix, so a Hausdorff of that order is by design and the comparison is of a different kind; its time is the process time with file I/O. Only fTetWild itself is pinned (its CMake dependencies are fetched at their upstream versions); the canary (an icosphere, closed surface, volume within 2 % of the input's own) must pass or the run is invalid.
