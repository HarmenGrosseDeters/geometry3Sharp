# Dig seam cuts that fall back with crossing pairs: design note

Status: **design note, 2026-12-18, before any code.** Issue #3003 (defect 2), built on PR 3046 (one-sided seam rule). Measurement branch (read-only diagnostic, never merged): `claude/project-thread-j5evzx-seamdiag`.

## 1. Problem

The lignite dig repairs each chunk with `MeshRoundingRepair` where seam vertices are fixed and edges at the seam are locked (`ExactDigWorld.RepairAndCheckCore`, stage 2). Of 144 procedural seam-class cuts (6 seeds x 24), 15 still fall back with "N crossing pairs after the rounding" after PR 3046. A fall-back is itself a defect: the dig leaves the exact path.

## 2. What is measured (pre-registered on #3003, comment 7826439748)

- Lift test: the same chunk input repaired with no fixed vertices and no locked edges ends with 0 crossings and 0 degenerate triangles in 15 of 15 cuts (all loops converged, none at the cap).
- Incidence: in the locked re-run, every remaining pair has a corner of both triangles on the seam (14 of 15 cuts reproduce; one cut uses another stage than the replay). Repair causes of those pairs: `not_attempted` 107 (every edit refused at a fixed corner or locked edge), `b_no_gain` 33, no limit and no drift-room causes.
- Trace of the 140 pairs (21 cuts with a diagnostic line: the 15 fall-backs and 6 cuts that did not fall back for this reason): 97 have all six corners on the seam planes (80 with opposite normals, 17 with equal normals: coplanar overlap), 43 have a triangle with an off-seam corner 0.08 to 0.9 m from the seam plane and nearly perpendicular normals (a seam-plane triangle crossed by an interior triangle). 12 of the 21 cuts hold only pairs of the first kind.

## 3. Consequence for the design

The two kinds need different tools, so one move rule will not fit both:

| kind | what it is (hypothesis) | fix that fits |
|---|---|---|
| K-a: coplanar overlap, all corners on the seam plane | a zero-thickness double wall or duplicated wall facets in the seam plane; the repair counts the overlap as a crossing and cannot move a fixed corner | decide exactly (rational orient) whether the overlap is a zero-volume sheet; remove or merge it so the seam face set (vertices, area) is unchanged |
| K-b: interior triangle crosses a seam-plane triangle | the rounding of an interior vertex put it across the plane of a triangle whose corners are fixed | move the interior vertex only (it is free); if no free move exists, move the seam vertex together with its partner on the neighbour chunk |

Decision before any code: the next trace answers whether K-a pairs are exactly coplanar with exactly equal or exactly nested footprints (then removal is exact and the seam is untouched), or only coplanar after the rounding (then it is a rounding class and #1047 territory).

## 4. Prior art

Constrained repair with fixed boundary: ordinary practice in mesh repair (fix the boundary, edit the interior). Duplicated coplanar facets: removed by "remove duplicated faces" in MeshFix-style cleaners (black box only); exact predicates decide the removal in CGAL-style corefinement (papers, no code read). The library's own `AllowZeroVolumePocketRemoval` handles zero-volume pockets in the same repair.

## 5. Weak points

- One procedural patch; no real survey replay of the dig (#2978) in these numbers.
- The K-a/K-b split counts pairs, the cuts are correlated (6 seeds).
- Unlocking is not acceptable for the dig (the neighbour chunk keeps the old seam), so "resolves when unlocked" shows only that the locks block the repair.
- Output changes: any accepted change here alters what the dig produces on those cuts and goes through the exact review and the owner's rules.

## 6. Next steps

1. Trace the 97 K-a pairs with exact orient signs: exactly coplanar or not, footprint equal, nested, partial.
2. Decide K-a and K-b fixes from that, with a pre-registered kill rule and a known-gain case.
3. Opus cross-check of this note and the trace before any library or demo code.
