# Dig seam cuts that fall back with crossing pairs: design note

Status: **design note, 2026-12-18, before any code.** Issue #3003 (defect 2), built on PR 3046 (one-sided seam rule). Measurement branch (read-only diagnostic, never merged): `claude/project-thread-j5evzx-seamdiag`.

## 1. Problem

The lignite dig repairs each chunk with `MeshRoundingRepair` where seam vertices are fixed and edges at the seam are locked (`ExactDigWorld.RepairAndCheckCore`, stage 2). Of 144 procedural seam-class cuts (6 seeds x 24), 15 still fall back with "N crossing pairs after the rounding" after PR 3046. A fall-back is itself a defect: the dig leaves the exact path.

## 2. What is measured (pre-registered on #3003, comment 7826439748)

- Lift test: the same chunk input repaired with no fixed vertices and no locked edges ends with 0 crossings and 0 degenerate triangles in 15 of 15 cuts (all loops converged, none at the cap).
- Incidence: in the locked re-run, every remaining pair has a corner of both triangles on the seam (14 of 15 cuts reproduce; one cut uses another stage than the replay). Repair causes of those pairs: `not_attempted` 107 (every edit refused at a fixed corner or locked edge), `b_no_gain` 33, no limit and no drift-room causes.
- Trace of the 140 pairs (21 cuts with a diagnostic line: the 15 fall-backs and 6 cuts that did not fall back for this reason): 97 have all six corners on the seam planes (80 with opposite normals, 17 with equal normals: coplanar overlap), 43 have a triangle with an off-seam corner 0.08 to 0.9 m from the seam plane and nearly perpendicular normals (a seam-plane triangle crossed by an interior triangle). 12 of the 21 cuts hold only pairs of the first kind.

## 3. What the data does and does not show (after a blind cross-check)

- The lift test and the `not_attempted` count are weak evidence for "the lock is the cause": the repair fixes every seam vertex and locks every edge at a seam corner, so `not_attempted` is true by construction, and unlocking clears any pair once the seam may move. They show where the repair cannot act, not where the pairs come from.
- Competing explanation for the coplanar pairs (K-a): folds made before the repair. `UnifySeams` moves seam vertices in the plane (up to four times `SeamTwinDistance`) and `SnapNearSeam` / `MergeCoincidentSeamVertices` put off-seam vertices onto seam positions; a few-ulp zigzag can turn a sliver over inside the plane. A turned-over sliver gives opposite-normal coplanar pairs, and equal-normal pairs mean the plane is covered twice. This is a better fit than a separate "zero-thickness sheet" and is not yet tested.
- K-b (interior triangle with an off-seam corner 0.08 to 0.9 m away, nearly perpendicular normals) is far beyond any rounding drift. It may be an edge lying in a seam face that the exact test counts as a touch beyond a shared vertex, not a rounded vertex pushed across a plane. Moving the interior vertex would then not help.
- All seam corners sit at exactly the seam coordinate, so the coplanar pairs are exactly coplanar by construction; an exact orient trace would add nothing.
- A fix that removes a coplanar facet changes the seam face area (`SeamFace` sums absolute areas) and so fails the stage-1 acceptance and `SeamsAgree` unless the neighbour chunk makes the same change: the same two-chunk coupling that rules out unlocking.
- The pair split counts 21 cuts, 6 of which did not fall back for this reason; the split for the 15 fall-backs alone is not yet given.

No fix is chosen yet.

## 4. Prior art

Constrained repair with fixed boundary: ordinary practice in mesh repair (fix the boundary, edit the interior). Duplicated coplanar facets: removed by "remove duplicated faces" in MeshFix-style cleaners (black box only); exact predicates decide the removal in CGAL-style corefinement (papers, no code read). The library's own `AllowZeroVolumePocketRemoval` handles zero-volume pockets in the same repair.

## 5. Weak points

- One procedural patch; no real survey replay of the dig (#2978) in these numbers.
- The K-a/K-b split counts pairs, the cuts are correlated (6 seeds).
- Unlocking is not acceptable for the dig (the neighbour chunk keeps the old seam), so "resolves when unlocked" shows only that the locks block the repair.
- Output changes: any accepted change here alters what the dig produces on those cuts and goes through the exact review and the owner's rules.

## 6. Next steps

Traces before any design: (a) does each pair exist in the exact boolean result, after `UnifySeams`, after `SnapNearSeam`, at the repair's initial intersections; (b) in-plane orientation of each coplanar triangle against the chunk's outward side (turned-over triangles); (c) `UnifySeams` snap counts in fall-back cuts versus clean cuts; (d) for each K-b triangle, whether the exact intersection is a proper crossing or a segment in the plane; (e) the lift test split into fixed vertices only and locks only, with `SeamFace` compared before and after; (f) the K-a / K-b split for the 15 fall-backs alone, with the replayed stage pinned. Then a pre-registered kill rule and a known-gain case, then an Opus cross-check of the chosen design before code.
