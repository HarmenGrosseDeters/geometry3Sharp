# OffsetBlackbox

The black-box comparison of `MeshOffset` with external offset tools on Thingi10K (#2623; pre-registration: comment 7816232472). Manual workflow
[`offset-blackbox-compare.yml`](../../.github/workflows/offset-blackbox-compare.yml), GitHub-hosted runners only. The same cases as
[MeshOffsetThingi](../MeshOffsetThingi/README.md) (seeded order, `--skip 300 --count 100` is the held-out sample), each through six tool variants:

| tool | what runs | cell |
|---|---|---|
| `ours`, `ours-refine` | `MeshOffset` (driver `MeshOffsetThingi --dump`), plain, and with `RefineUncertified` + `FallbackToFinerCell` | default (d / 4) |
| `openvdb`, `openvdb-half` | OpenVDB mesh to level set, iso-surface at the signed distance (apt `python3-openvdb`, system Python, `ob_openvdb.py`) | our cell, half of it |
| `igl`, `igl-half` | libigl signed distance on a dense grid + libigl marching cubes (pip, `ob_igl.py`; grids over 20M nodes are "no output") | our cell, half of it |

All tools are installed packages used as black boxes; no source is read, copied or committed (libigl 2.6.3 pip wheel: its core is MPL-2.0, but the wheel also ships GPL-3 submodules (`igl.copyleft.cgal`, tetgen, triangle) that we never import; the canary and the libigl child fail if any is loaded, `ob_common.copyleft_modules`; OpenVDB 10.0.1 apt, MPL-2.0; numpy 2.5.5 BSD). Versions are pinned in the workflow and logged in `versions.txt`.
One checker for every tool (`ob_check.py`, no certificate of a tool is used): closed and oriented edges, intersecting triangle pairs by the library's exact test (`MeshRepairMetrics.SelfIntersections` through `MeshOffsetThingi --selfint`; pairs sharing a vertex included; unit tests for a shared-vertex
hit, a touch and a near miss), the signed distance of the input at 20000 seeded samples of the output surface within 0.125 d of the requested offset, at every sample (output to distance field,
which favours distance-field tools), and a second, explicit measure (offset to output): the points p + d n at 20000 input samples, kept where the input's signed distance is d, within 0.125 d of the
output (`ok2`; flat faces only, the round patches at edges are not sampled; a lost part shows here; `cov_share_above_tol` is the share of offset points beyond the tolerance). Known cause of large `cov_max` on real models (seen on runner smoke runs, ray profiles through the far points): a gap or wall of width just beyond 2 d, whose true offset leaves a slit a few hundredths of d wide that every grid tool seals (or drops); the maximum is dominated by such a slit, so read the share next to it. Each shard first runs the canary (`offset_blackbox.py canary`): the checker's unit tests (`test_ob_check.py`: closed, open, flipped, interpenetrating cubes, deviation of
a sphere and inward sign) and every tool on a procedural cube and sphere; a wrong canary fails the shard. The libigl grid is shifted by a non-multiple of the cell so that no node lies on
a face of an axis-aligned input (marching cubes then returns self-intersecting sheets: the canary showed it). Rows hold ids, sizes, verdicts, deviations, times and peak memory (GNU time),
never a mesh. `summary` gives the share of clean-and-within cases per tool and fraction, the pairing of each tool with `ours-refine`, and the reasons of the cases that are not ok.

```
python3 offset_blackbox.py plan|fetch|canary|run|summary ...      (see the header of offset_blackbox.py)
```
