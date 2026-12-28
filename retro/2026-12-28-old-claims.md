# Extra retro 2026-12-28: missed findings, and five old claims

Read-only. No runs made. README read at master 0ceb275de.

## A. Did the retros raise the Remesher, the Reducer, the performance phase, or ratings with special options?

**No.** None of the retros of 12-14 to 12-28 names the Remesher or Reducer rating, or the performance phase announced on 12-24 18:32. These were missed, not ignored.

Causes on the retro's side: it looks at the last 24 h only, so a rating or a plan was never reopened; it never compared the performance plan with what was done; its ledger posts owned items only once, so old rows dropped out of view. On 12-28 it also marked Remesher and Reducer robust in the release list without saying that the rows rest on the guarded modes.

Nearby findings that nobody acted on:

| Item | Raised | What | Owner | State |
|---|---|---|---|---|
| R1218-4 | 12-18 | label for 20 s defects folded into trackers and closed `not_planned`, so a search of open issues does not show them | coordinator (ops) | open 10 days; the retro proposed dropping it on 12-23 |
| R1218-6 | 12-18 | rates of option combinations; "a user cannot choose among them" (MeshOffset) | MeshOffset thread | open; the thread is resolved |
| R1222-3 | 12-22 | owner-facing results carry commit, sample size and review state | coordinator | open |
| R1228-2 | 12-28 | blocks-beta yes or no for #4386, #4397 | coordinator | open |

Also open, owner coordinator, other topics: R1219-1 (watchdog line), R1222-1, R1224-1, R1224-3.

## B. Five claims of the README "Supported" table

| Claim | Measured | Plain defaults, random real models, today's code? | Verdict |
|---|---|---|---|
| Pipeline then repair: 238 of 240 print pairs, 60 of 60 scans, web 73 of 105 pairs | 12-22, #1786 comment 7947384768, judge 876e538b | A two-step recipe (pipeline alone then: 193 of 240), judge rule amended after the pairs were known (first rule 235 of 238), web from 1 of 160 shards. Before #4129, which changed the default. Newest default figure: 65 of 300 operations on new web pairs right, the rest refused but one disputed (post of 12-26). Not like for like, and the recipe is not measured on today's code | **wrong for web** |
| `MeshRobustRepair`: 4,449 of 4,476 self-intersecting print files clean | 12-16, run 49889522395 at probe commit dcbe70e5 (a speed A/B of a rule, not master; #2430 comment 7789021753) | "Clean" is closed and defect-free, not the right shape. Newer and better: 197 of 200 fresh Thingi10K files right, 146 of 300 web files (#4098 comment 8122300761) | **wrong to quote; replace** |
| `ExactMeshBoolean`: 3,300 of 3,300 operations clean or empty | BooleanComparison, run 44419047959 and reruns; library was not pinned, 4+ November commits | Defaults, random pairs of clean Thingi10K models, checked by volume identities. Code is weeks old | **sound for what it says, old** |
| Reading: 467 print files without lost area; 366 `glb` and 6 `3mf` match a second reader | 12-22, #1786 comment 7934546162 and #3326 | Defaults, triangles only. Attributes were lost silently until #4227/#4228. A newer, larger run exists and is not used (release list: STL 498/499, 3MF 161/163, at a0427a629). PR 4439 (open) makes `ReadMesh` refuse 3MF and glTF | **sound for triangles, out of date** |
| `MeshAlphaWrap`: 800 of 800 wraps enclose the input and are clean | Alpha Wrap 2.0 close run, master dfc93fdb (docs/internal/roadmap/alpha-wrap-and-repair.md) | Defaults of that time, quality pass off. Since then two default changes (centring #2897, leak fix #3274, about 7 % of wraps change). The README's source link (UPSTREAM_CHANGES) does not hold this figure as far as I found | **suspect: not re-run** |

Release list, same kind: "Convex decomposition: Robust" cites no run at all. Its MeshOffset row still shows the state before the owner-thread's "robust" report of 12-27 14:20.

## Cheapest checks
1. Pipeline: the README web pairs once on today's master with plain defaults; until then quote the default figure.
2. Repair: swap in the 12-27 figures (text change only).
3. Alpha wrap: one rerun of the 800 on today's master (existing workflow).
4. Reading: update the row when #4439 merges.

Update 12-28: the alpha wrap row is no longer suspect. A search of 12-28 (run 52269984700, efb0ac4a; 100 random Thingi10K files up to 50,000 triangles, both settings) found no fault on the real files, one distance fault on a made triangle soup (#3494 comment 8147206059). Sound for those files.
