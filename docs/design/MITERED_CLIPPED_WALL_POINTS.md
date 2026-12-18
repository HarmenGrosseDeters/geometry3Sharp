# MeshMiteredOffset clipped wedge walls: the hinge crack of #2979 and shared clip points

Status: design note, docs only, no library code in this PR (2026-12-18). It records the cause of the terrain-block crack of [#2979](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/2979), the interim fix (a bounded nudge, own PR) and the by-design alternative with its cost. The decision "build the alternative" is the coordinator's after the cross-check in section 6.

## 1. The defect

On the terrain block `L = 900` (`Outward`, 2 m) `MeshMiteredOffset` refuses with a result vertex at `0.0335 d` from the input. The paper of PR 3057 (`docs/research/MITERED_MEMBRANE_2979.md`, not merged yet) defines the crack: a hair-thin void between a prism wall and a wedge face that should coincide, gap below one ulp, operand angle below `1e-6` rad, present before the rounding repair (the repair widens it) and detected by `M_DEEP` on every refusal below `0.9 d`.

## 2. Cause (measured, #2979 comments 7834407037, 7834600499)

- Before clipping, the wedge's face points equal the prism's cap points bit for bit: on the 74 wedges on the line `x = 0.87890625`, all 148 end points match.
- 13 of the 74 wedges are endpoint-clipped (`emit_edge_wedge`, `poly.Clip`). The clip creates new wall points that are rounded copies on the wall plane; the 4 wedge points of the crack that are not prism points are vertices of clipped wedges.
- The unclipped prism wall (the quad of `append_prism`, canonical diagonal) and the clipped wedge wall are the same plane made of different points. Their realised planes tilt against each other by less than an ulp about the hinge (the input edge). Tilted outwards, the wall leaves a void that reaches the input.
- A tilt inwards leaves an overlap inside the union and no crack (the minimal case of the paper: `+1` ulp gives 4 deep pairs, `-1` ulp none).

## 3. Interim fix: the nudge

After the clip, each new wall point is moved by ulps along the wall normal, away from the wedge, until exact `Orient3d` puts it on or behind all four triangle planes of the prism wall quad (both diagonals). The move is capped at `4e-9` of the wall length. On `L = 900` 4 points move and the result is a Success with `M_DEEP = 0`; `L = 300` moves none. This repairs the symptom at the clip, it does not remove the cause: the two walls still carry different points.

## 4. By design: one vertex set and one triangulation per wall plane

[MITERED_VERTEX_POOL_DECISION.md](MITERED_VERTEX_POOL_DECISION.md) §3 reached the same reading for mixed vertices: a pool of points alone does not remove the gap, one vertex set and one triangulation per shifted plane do. The clipped wall is a further instance. The rule here: the prism wall is cut into the wedge's wall polygon (the same vertices, reversed) and the rest, so the two cancel bit for bit in the union.

What the rule needs:
1. The clip result of the wedge before the prisms are emitted. Today prisms come first (step 1); the `WedgeClipBook` plan pass would have to run first.
2. The prism wall retriangulated with the wedge's polygon and the complement polygon, on the canonical diagonals (`append_canonical_quad` by ids) so that adjacent prisms still cancel.
3. Every neighbour face of an edge that carries a new point split at that point, or a T-junction opens a hole of one ulp: the prism's other wall at that vertex, the top face, the vertex corner pieces (`emit_vertex_corner_clipped`, C1) and the walls of the other wedges at the vertex.

## 5. Cascade count

Measured on `L = 900` (probe `claude/mitered-2979-cascade-probe`, run A, the exact union without repair): 48 new points on the clipped wedges of the line; 32 of them lie on no edge of another face, 16 lie on an edge that two other faces carry (counts 0 and 2, no point with more). The data of Thingi10K is not measured yet; it needs a runner job (the probe on a driver), planned only after a go. The count says the cascade is small on this terrain; it does not show it is small elsewhere.

## 6. Options and recommendation

| # | Option | Long-term benefit | Cost and risk |
|---|---|---|---|
| 1 | Nudge only (interim, section 3) | None beyond the case; the cause stays | S; changes bits only where a point is on the wrong side |
| 2 | Shared clip points (section 4) | Removes the class by construction, in line with the per-plane face rule | M to L; ordering change, retriangulated walls, neighbour splits, output change of every clipped wedge, `2^k` must stay bit-identical |
| 3 | Option 1 now, option 2 as the follow-up after the count on Thingi10K | Both | The nudge stays as a guard if option 2 lands only for walls |

Recommendation: option 3. Prior art: shared entities by vertex id in arrangement libraries (Zhou et al. 2016; Cherchi et al. 2022), nobody repairs per-primitive copies afterwards (see the pool note, section 5).

## 7. Weakest points

- One terrain function and 13 clipped wedges; the cascade on real models is not counted.
- The cap `4e-9` and the on-wall filter `1e-9` of the wall length are chosen, not derived.
- The retriangulation changes the triangulation of every clipped wall, so the gain over the nudge must be shown on a corpus before it replaces the guard.
