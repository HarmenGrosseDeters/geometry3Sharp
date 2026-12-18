# MeshMiteredOffset clipped wedge walls: the hinge crack of #2979 and shared clip points

Status: design note, docs only, no library code in this PR (2026-12-18). It records the cause of the terrain-block crack of [#2979](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/2979), the interim fix (a bounded nudge, own PR) and the by-design alternative with its cost. The decision "build the alternative" is the coordinator's after the cross-check in section 6.

## 1. The defect

On the terrain block `L = 900` (`Outward`, 2 m) `MeshMiteredOffset` refuses with a result vertex at `0.0335 d` from the input. The paper of PR 3057 (`docs/research/MITERED_MEMBRANE_2979.md`, not merged yet) defines the crack: a hair-thin void between a prism wall and a wedge face that should coincide, gap below one ulp, operand angle below `1e-6` rad, present before the rounding repair (the repair widens it) and detected by `M_DEEP` on every refusal below `0.9 d`.

## 2. Cause (measured, #2979 comments 7834407037, 7834600499)

- Before clipping, the wedge's face points equal the prism's cap points bit for bit: on the 74 wedges on the line `x = 0.87890625`, all 148 end points match.
- 13 of the 74 wedges are endpoint-clipped (`emit_edge_wedge`, `poly.Clip`). The clip creates new wall points that are rounded copies on the wall plane; the 4 wedge points of the crack that are not prism points are vertices of clipped wedges.
- The unclipped prism wall (the quad of `append_prism`, canonical diagonal) and the clipped wedge wall are the same plane made of different points. Their realised planes tilt against each other by less than an ulp about the hinge (the input edge). Tilted outwards, the wall leaves a void that reaches the input.
- A second mechanism that the L=900 data does not separate (cross-check, from the code): the prism wall is not planar to the last bit, it is two triangles folded along the canonical diagonal, while `EmitScaled` triangulates the clipped wall polygon as a fan from `face[0]`. A fan triangle that crosses the prism's diagonal is off both prism triangles by the fold even if every split point were exact. Both mechanisms tilt the wall about the hinge. Separated on L=900 (#2979 comment 7835781830): moving two points one ulp behind the prism triangle they lie over closes the crack, and a variant that enforces all four triangle planes moves four points by one ulp each with the same result, so the rounded points are enough there and the fold crossing is not needed. It is not excluded on other geometry.
- A tilt inwards leaves an overlap inside the union and no crack (the minimal case of the paper: `+1` ulp gives 4 deep pairs, `-1` ulp none).

## 3. Interim fix: the nudge

After the clip, each new wall point is moved by ulps along the wall normal, away from the wedge, until exact `Orient3d` puts it on or behind all four triangle planes of the prism wall quad (both diagonals). The move is capped at `4e-9` of the wall length (about 1e7 ulp; the cap is tested with a twisted wall quad, and on L=900 every move is one ulp). A point within `1e-9` of both walls (a small dihedral) has to be behind both and can move farther; none of the 4 points of L=900 is such a point. On `L = 900` 4 points move and the result is a Success with `M_DEEP = 0`; `L = 300` moves none. Collinear wedges share an end cap and get the same clip planes (`same_cap`, `WedgeClipBook.Propagate`, #2051 and #2579), so their split point on the cap is bitwise the same. The nudge therefore records its result in the book by the bits of the clipped point, and a wedge that meets the same point takes that result, so that the shared cap still cancels. A test covers two wedges with the same clip and different prism walls. This repairs the symptom at the clip, it does not remove the cause: the two walls still carry different points.

## 4. By design: one vertex set and one triangulation per wall plane

[MITERED_VERTEX_POOL_DECISION.md](MITERED_VERTEX_POOL_DECISION.md) §3 reached the same reading for mixed vertices: a pool of points alone does not remove the gap, one vertex set and one triangulation per shifted plane do. The clipped wall is a further instance. The rule here: the prism wall is cut into the wedge's wall polygon (the same vertices, reversed) and the rest, so the two cancel bit for bit in the union.

What the rule needs (corrected after the cross-check):
1. The clip result of every wedge before the prisms are emitted. The plan pass of `WedgeClipBook` returns before any clip, and the clip happens in the emit pass, which can retry with its own planes, drop the wedge (`minVol6`) or hand it to the octree. A buildable order is: plan, propagate, clip and cache the polyhedra, emit the prisms (step 1), then emit the cached wedges. Everything the wedge returns later (`WedgeEnds`, profile, bevel plane) is part of the cache.
2. The prism wall as the wedge's clipped wall triangles reversed plus the complement polygon. The same triangles, not only the same points: the fan from `face[0]` does not follow the canonical diagonal, so "canonical diagonals" is not the rule at a convex edge, where only the wedge shares that prism wall.
3. Splits only where closure needs them: the prism's own other wall on the vertical edge and its top face on the outer edge. The other pieces (corner pieces, other wedges, the coplanar prism of the next face on a straight crease) share a point only for bit-exact cancellation, and through the shared caps the next prism along a crease must split at the same point, so the cascade runs along the crease.

A smaller by-design variant (cross-check): compute each cap-edge split point once in the book and move it behind every prism wall incident to that edge. The wall overlaps the prism by construction, consistently across shared caps, with no retriangulation and no reordering. The nudge with the book map of section 3 is the first step of it; what is missing is the join over all incident walls, not only the walls of the first wedge.

## 5. Cascade count

Measured on `L = 900` (probe `claude/mitered-2979-cascade-probe`, run A, the exact union without repair): 48 new points on the clipped wedges of the line; 32 of them lie on no edge of another face, 16 lie on an edge that two other faces carry (counts 0 and 2, no point with more). The count does not separate the faces needed for closure from those needed for cancellation, and does not say which points lie on shared caps. The data of Thingi10K is not measured yet; it needs a runner job (the probe on a driver), planned only after a go. The count says the cascade is small on this terrain; it does not show it is small elsewhere.

## 6. Options and recommendation

| # | Option | Long-term benefit | Cost and risk |
|---|---|---|---|
| 1 | Nudge only (interim, section 3) | None beyond the case; the cause stays | S; changes bits only where a point is on the wrong side |
| 2 | Shared clip points (section 4) | Removes the class by construction, in line with the per-plane face rule | M to L; ordering change, retriangulated walls, neighbour splits, output change of every clipped wedge, `2^k` must stay bit-identical |
| 3 | The nudge with the book map now, the join over all incident walls (section 4, smaller variant) as the follow-up, option 2 only if the corpus shows a gain | Both, in steps | Once a wall point is shared with the prism, a per-wedge move would break the sharing, so the nudge must be off for shared points then |

Recommendation: option 3 (the cross-check preferred the smaller by-design variant over the full retriangulation). Prior art: shared entities by vertex id in arrangement libraries (Zhou et al. 2016; Cherchi et al. 2022), nobody repairs per-primitive copies afterwards (see the pool note, section 5).

## 7. Weakest points

- One terrain function and 13 clipped wedges; the cascade on real models is not counted.
- The cap `4e-9` and the on-wall filter `1e-9` of the wall length are chosen, not derived.
- The retriangulation changes the triangulation of every clipped wall, so the gain over the nudge must be shown on a corpus before it replaces the guard.
