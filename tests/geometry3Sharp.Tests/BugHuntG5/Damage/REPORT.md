# BugHuntG5 — `MeshRobustRepair` Controlled Damage Reliability Study

- **Branch:** `bughunt-g5-damage`
- **Base `origin/master`:** `270c28cf8fcaa8b17e9ce4a576d55779aae7307c`
- **Plan posted on:** GitHub issue `#4098`
- **Status:** 09:22 Berlin checkpoint — pilot calibration posted on `#4098` (exact `BigInteger` `Orient3d` SI check, split-hole `unclear` rule, jitter-scaled `moved_verts` IoU); **7/40 models (322/1,840 cases)** completed (`243` right, `29` unclear, `21` wrong_marked, `27` wrong_unmarked, `1` refused, `1` timeout). Continuing remaining 33 models in 5-model batches on 2 cores.

## 1. Independent Judge Gate (Zero Library Code)
- **Known-good pairs:** `10 / 10` Right (`0` false alarms), plus `40 / 40` clean Thingi10K solids verified clean (`0` false alarms).
- **Planted faults:** `7 / 7` caught:
  1. `1.0%` uniform volume error (`volErr = 0.01114`)
  2. `1.5%` surface bulge over patch (`undam_lost = 0.0476`, `rep_far = 0.0496`, `vol_err = 0.0104`)
  3. `0.1%`-volume lost satellite body (`bodies = 1 vs 2`, `undam_lost = 0.0098`)
  4. Filled small interior hollow (`hollows = 0 vs 1`, `vol_err = 0.0684`, `iou = 0.9352`)
  5. Single-triangle hole (`open_boundary_edges = 3`)
  6. Self-intersection (`self_intersections`)
  7. Inside-out flip (`inverted_orientation`)

## 2. Selected 40 Clean Thingi10K Solids (Seed `20261227`, `<= 50,000` Tris)
IDs: `229599`, `1411169`, `257593`, `196188`, `472004`, `113420`, `103142`, `472030`, `91610`, `84918`, `70058`, `38643`, `914675`, `103538`, `363825`, `56029`, `188499`, `131730`, `232909`, `80365`, `76907`, `472136`, `55963`, `130015`, `63244`, `636819`, `132431`, `1036464`, `65149`, `47851`, `49378`, `77922`, `1489599`, `100339`, `40915`, `71264`, `1514904`, `996813`, `972829`, `135217`.

Triangle range: `1,020` to `34,012` triangles; includes multi-body solids (`257593`, `70058`, `914675`, `1489599`). Raw STLs stay in temporary storage outside the repository and are deleted after the sweep.
