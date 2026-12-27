# BugHuntG5 — `MeshRobustRepair` Controlled Damage Reliability Study

- **Branch:** `bughunt-g5-damage`
- **Base `origin/master`:** `270c28cf8fcaa8b17e9ce4a576d55779aae7307c`
- **Plan & Pilot Amendment posted on:** GitHub issue `#4098`
- **Status:** 11:15 Berlin checkpoint — **40/40 models (1,840/1,840 cases)** completed (`1,279` right, `157` unclear, `161` wrong_marked, `203` wrong_unmarked [incl. 4 generator-artifact `PassThrough` whole-body deletions -> `199` library unmarked], `7` refused, `33` timeout). Root causes C1–C5 diagnosed to exact `file:line`; procedural red tests staged (3/4 already red on `net10.0`; finalizing C2/C5 + blind doubter + `net48` next).

## 1. Independent Judge Gate (Zero Library Code)
- **Known-good pairs:** `10 / 10` Right (`0` false alarms), plus `40 / 40` clean Thingi10K solids verified clean (`0` false alarms).
- **Planted faults:** `7 / 7` caught (`1.0%` volume error, `1.5%` surface bulge, `0.1%`-volume lost satellite body, filled interior hollow, single-triangle hole, self-intersection with exact `BigInteger` `Orient3d` confirmation, inside-out flip).

## 2. Full 40-Model Reliability Table (1,840 Cases, Seed `20261227`)

| Damage Type | Target | Med Actual | Right | Wrong (Mark) | Wrong (No Mark) | Refused | Timeout | Unclear |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| `patch_hole` | 0.1% | 0.11% | 39 | 0 | 1 | 0 | 0 | 0 |
| `patch_hole` | 1.0% | 1.02% | 35 | 0 | 3 | 0 | 0 | 2 |
| `patch_hole` | 5.0% | 5.03% | 8 | 2 | 9 | 0 | 1 | 20 |
| `patch_hole` | 15.0% | 15.04% | 0 | 8 | 10* | 0 | 1 | 21 |
| `patch_hole` | 35.0% | 35.03% | 0 | 25 | 6* | 5 | 2 | 2 |
| `scattered_holes` | 0.1% | 0.11% | 40 | 0 | 0 | 0 | 0 | 0 |
| `scattered_holes` | 1.0% | 1.03% | 40 | 0 | 0 | 0 | 0 | 0 |
| `scattered_holes` | 5.0% | 5.03% | 37 | 0 | 1 | 0 | 0 | 2 |
| `scattered_holes` | 15.0% | 15.03% | 22 | 3 | 1 | 0 | 0 | 14 |
| `scattered_holes` | 35.0% | 35.04% | 0 | 35 | 1 | 0 | 1 | 3 |
| `flipped_tris` | 0.1% | 0.11% | 40 | 0 | 0 | 0 | 0 | 0 |
| `flipped_tris` | 1.0% | 1.01% | 40 | 0 | 0 | 0 | 0 | 0 |
| `flipped_tris` | 5.0% | 5.03% | 40 | 0 | 0 | 0 | 0 | 0 |
| `flipped_tris` | 15.0% | 15.04% | 40 | 0 | 0 | 0 | 0 | 0 |
| `flipped_tris` | 35.0% | 35.05% | 40 | 0 | 0 | 0 | 0 | 0 |
| `moved_verts` | 0.1% | 0.11% | 38 | 0 | 2 | 0 | 0 | 0 |
| `moved_verts` | 1.0% | 1.01% | 36 | 0 | 4 | 0 | 0 | 0 |
| `moved_verts` | 5.0% | 5.02% | 35 | 0 | 5 | 0 | 0 | 0 |
| `moved_verts` | 15.0% | 15.03% | 25 | 0 | 15 | 0 | 0 | 0 |
| `moved_verts` | 35.0% | 35.05% | 13 | 1 | 26 | 0 | 0 | 0 |
| `overlapping_body` | 1.0% | 1.00% | 40 | 0 | 0 | 0 | 0 | 0 |
| `overlapping_body` | 5.0% | 5.00% | 40 | 0 | 0 | 0 | 0 | 0 |
| `overlapping_body` | 15.0% | 15.00% | 40 | 0 | 0 | 0 | 0 | 0 |
| `overlapping_body` | 35.0% | 35.00% | 40 | 0 | 0 | 0 | 0 | 0 |
| `doubled_tris` | 0.1% | 0.11% | 40 | 0 | 0 | 0 | 0 | 0 |
| `doubled_tris` | 1.0% | 1.04% | 40 | 0 | 0 | 0 | 0 | 0 |
| `doubled_tris` | 5.0% | 5.07% | 40 | 0 | 0 | 0 | 0 | 0 |
| `doubled_tris` | 15.0% | 15.04% | 32 | 2 | 6 | 0 | 0 | 0 |
| `doubled_tris` | 50.0% | 50.02% | 21 | 9 | 5 | 0 | 5 | 0 |
| `cutout_wall` | 1.0% | 1.01% | 38 | 0 | 1 | 0 | 0 | 1 |
| `cutout_wall` | 5.0% | 5.06% | 18 | 3 | 2 | 0 | 0 | 17 |
| `cutout_wall` | 15.0% | 15.04% | 0 | 17 | 8 | 1 | 0 | 14 |
| `cutout_wall` | 35.0% | 35.04% | 0 | 31 | 9 | 0 | 0 | 0 |
| `t_junctions` | 0.1% | 0.11% | 40 | 0 | 0 | 0 | 0 | 0 |
| `t_junctions` | 1.0% | 1.02% | 40 | 0 | 0 | 0 | 0 | 0 |
| `t_junctions` | 5.0% | 5.03% | 39 | 0 | 1 | 0 | 0 | 0 |
| `t_junctions` | 15.0% | 15.05% | 7 | 0 | 30 | 0 | 3 | 0 |
| `t_junctions` | 35.0% | 35.04% | 19 | 0 | 7 | 0 | 14 | 0 |
| `mix_patch_flip` | 5%+5% | 10.08% | 2 | 2 | 4 | 0 | 1 | 31 |
| `mix_patch_flip` | 15%+15% | 30.14% | 0 | 15 | 8 | 1 | 0 | 16 |
| `mix_scat_tjunc` | 5%+5% | 10.11% | 33 | 1 | 2 | 0 | 1 | 3 |
| `mix_scat_tjunc` | 15%+15% | 30.24% | 14 | 3 | 8 | 0 | 4 | 11 |
| `mix_move_double` | 5%+5% | 10.09% | 24 | 0 | 16 | 0 | 0 | 0 |
| `mix_move_double` | 15%+15% | 30.27% | 24 | 4 | 12 | 0 | 0 | 0 |
| `mix_overlap_flip` | 5%+5% | 10.04% | 40 | 0 | 0 | 0 | 0 | 0 |
| `mix_overlap_flip` | 15%+15% | 30.21% | 40 | 0 | 0 | 0 | 0 | 0 |

*\*Includes 4 multi-body `patch_hole` cases (`914675` at 15% & 35%, `70058` at 35%, `1489599` at 35%) where BFS deleted 100% of a smaller closed body, leaving a clean undamaged mesh that `MeshRobustRepair` correctly passed through (`PassThrough`).*

## 3. Merged Unmarked Root Causes (Sorted by Ordinary Models Hit)
1. **C1 (`32/40` models):** Bent multi-edge T-junction loops skipped by `MeshAutoRepair.zip_flat_loops` (`mesh_ops/MeshAutoRepair.cs:895-898`) -> Stage-1 shattering & chord bridging -> `ExactResolve` outputs 2–35 bodies/hollows & up to `13.45%` bridging surface (plus a buried outward shell failing parity `FindInvertedComponents` via `mesh_ops/MeshRobustRepairClean.cs:361`), unmarked (`mesh_ops/MeshRobustRepair.cs:561,1763-1768`).
2. **C2 (`29/40` models):** `ExactResolve` on locally folded `moved_verts` emits spurious disconnected bodies & interior hollows and silently drops thin-wall volume below the 1% `MarkLostSurface` gate (`mesh_ops/MeshRobustRepairExactResolve.cs:105,136,234,379-413`; `mesh_ops/MeshRobustRepair.cs:561,1763-1768`).
3. **C3 (`24/40` models):** `Solidify` fallback on open/cut solids emits bulging false lids (`10–17%` far surface, `7–35%` volume error) and spurious floating grid islands (`1->2..11` bodies) unmarked (`mesh_ops/MeshRobustRepair.cs:561,612,623,1593,1763-1768`; overlaps `#3719`, `#3733`).
4. **C4 (`8/40` models):** `apply_readings` / `apply_two_readings` skips `FullReading` (`Drop`) on mixed opposite-winding `doubled_tris`, accepting Stage-1 chord-bridged / multi-body corruption unmarked while `FullReading=true` yields exact `PassThrough` (`mesh_ops/MeshRobustRepair.cs:1272,1298-1306`; `mesh_ops/MeshRobustRepairRepeats.cs:48,77`).
5. **C5 (`8/40` models):** Unchecked `MinimalHoleFill` on small concave/curved holes (`0.1%–5%`) creates self-intersecting caps that `ExactResolve` slices into spurious bodies & interior hollows unmarked (`mesh_ops/MeshAutoRepair.cs:599,641,661-666`; `mesh_ops/MeshRobustRepairExactResolve.cs:136,234`; `mesh_ops/MeshRobustRepair.cs:561,1763-1768`).
