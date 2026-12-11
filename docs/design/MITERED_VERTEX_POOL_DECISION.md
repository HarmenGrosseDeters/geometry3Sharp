# MeshMiteredOffset shared vertex pool: decision note for the owner

Status: decision note, docs only, no library code (2026-12-10). It prepares the owner decision "build the shared vertex pool" of the week plan (goal 4) and of
[MITERED_OFFSET_STRATEGY.md](MITERED_OFFSET_STRATEGY.md) §8 (R2-B'). It adds no new design: the pool design stays in §8. This note answers three
questions: which failures the pool fixes, what the pool costs in output and API terms, and which of the build options to take.

Tracked in [#2363](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/2363). Seed `1017208` is not a pool question: its own fix (one
plane-distinctness predicate, `#2521`) is in review and this note does not touch it.

## 1. Decisions asked

1. Build the pool (options 1 or 2 below), or fix the two seeds another way (options 3 or 4)?
2. If the pool: is a pool vertex evaluated in plain `double` (option 1), or exactly and rounded once (option 2)? Option 2 is exact code.
3. May the first pool PR change the output at mixed vertices (new hashes, within the oracle bounds), as `§8.5` lists?

Recommendation in section 7.

## 2. The problem

The nightly of base seed 1016000 fails on two chains that no other open work touches. Both reproduce on `master` `5b23bc6` with the fuzzer's own seed generator (procedural inputs, no mesh files):

| Seed | Minimal chain (`PipelineFuzzer`, `GenerateExtended(seed)`) | Failure | Time |
|---|---|---|---|
| `1017179` | `patch 3 67 \| Remesh 55988 \| MiteredOffset 281348` (`DoubleSided`) | `RoundingNotClean`: 0 intersecting pairs, 1 degenerate triangle, bound 1.47e-5, smallest rejected edit 1.48e-5 | 4.8 s |
| `1017371` | `sphere 5 87 \| RemeshQuality 844367 \| AlphaWrap 604754 \| MiteredOffset 946663` (`Outward`) | `RoundingNotClean`: 0 intersecting pairs, 1 degenerate triangle, bound 1.85e-5, smallest rejected edit 1.85e-5 | 3.2 s |

Run both with `PipelineFuzzer.Run(PipelineFuzzer.GenerateExtended(seed), new PipelineOptions { InvarianceRate = 0.5 })`, or as the chain strings above with `PipelineChain.Parse`
(`InvarianceRate = 0`). The diagnosis is G4's, in the [comment on #2363](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/2363) of 2026-12-10, and is not repeated here beyond the mechanism.

**Mechanism (both seeds).** `MeshMiteredOffset` builds prisms, wedges and corner polyhedra separately, and each computes its own vertices in `double`. Where they should share a plane (an input face plane at a mixed vertex), the copies differ by `5e-15` to `3e-14`, about 150 ulp.
The exact boolean keeps that gap as membrane slivers of area `1e-19` to `1e-32`. The rounding repair (`MeshRoundingRepair`) must then collapse the slivers, and each collapse adds to the drift carried by the 1-ring (`refCarry`). The slivers use 98.7 % (`1017179`) and 94.3 % (`1017371`) of `MaxLength`. One real tiny triangle (area about `1e-12`) is left, and collapsing it needs 0.57 % and 0.055 % more than the budget. The input gap is the cause, the rounding bound the place where it shows.

Both defects sit at a mixed or saddle input vertex (`1017179`: `v=156`, 3 convex, 1 reflex, 2 flat edges, open patch; `1017371`: `v=302`, 5 convex, 3 reflex). A shared pool removes the gap by construction: one evaluation per vertex, the same bits in every primitive.

## 3. What the pool can and cannot fix

- `#2510` (C1, strictly convex corners, merged) fixed 0 of the 3 seeds: both pool seeds fail identically on its head. Only mixed and saddle vertices are involved.
- In the staging of §8.7, PR 3a (pool and wedge emitter) keeps `emit_vertex_corner_clipped` unchanged. The gap is between `Wedge` and `CornerOuter`, so PR 3a alone cannot close it. The seeds are fixed only when the corner side of mixed vertices also reads the pool (§8.8.9 Step 2: pool and mixed vertices together).
- Measured in two scratch spikes (2026-12-10, nothing committed; hooks just before the exact boolean, run on `master` `5b23bc6`, patches in the project files): sharing vertices is not enough. Welding all near-equal vertices of the combined primitives (tolerance 1e-14 to 1e-9 of the diagonal) leaves both seeds failing: only 14 of 11,620 (`1017179`) and 14 of 17,028 (`1017371`) vertices differ at all, so coincident points are already shared.

- The gap is between faces on one shifted plane that carry different vertices. Snapping every vertex to a power-of-two grid closes both seeds from about 1e-16 of the diagonal up to 1e-9; `1e-17` still fails `1017371`. Random 1 to 64 ulp jitter does not close them: the boolean takes about 100 s and the run is refused (20 s budget), so the effect is not noise luck.

- Neither crude rule is usable as it stands. The grid snap at 1e-16 fails 34 of 503 `MeshMiteredOffset` tests (baseline 503 of 503, 56 s): pinned hashes and counters change, and about a dozen real failures appear (vertex distance below `0.9*d`, `FoldedPolytope_Outward`, small-`d`). A plane-fit projection (cluster near-equal triangle planes, project vertices onto one canonical plane each) closes both seeds at clustering tolerances 1e-9 to 1e-7, but fails 369 tests and runs 8 min; it ignores singleton planes and clipped faces.

- Third spike, as a post-pass, not an emitter change: plane-fit only around the vertices that use the clipped corner, and only for vertices whose triangles all sit in clustered planes, moves of at most 1e-10 of the diagonal. Both seeds close (clustering 1e-9 to 1e-7), but 251 of 503 tests fail (`RoundingNotClean`, distance below `0.9*d`, `Similarity.All` mismatches). A post-pass moves one copy of a vertex and breaks the bit-exact wall cancellation that `CancelExactOppositeTriangles` relies on. The rule has to be applied while emitting, with the twin faces reading the same vertices.

- Fourth spike, read-only diagnosis of the combined primitives before the boolean (kinds, plane offsets per cluster of near-parallel triangles) plus a vertex polish inside `emit_vertex_corner_clipped`: the corner vertices already lie on their shifted face planes to 4e-15 in local units (1e-16 in world units; 5,171 and 27,585 vertex-plane pairs measured, none above 1e-14), so polishing them onto the planes moves nothing and does not close `1017179`. The corner faces are not the source. The gap sits between prism caps, wedge faces and corner faces of one canonical patch: the caps are the input triangle translated by `d` along the patch normal and so parallel to that triangle, while wedge and corner faces use the canonical patch normal through `vPos + d*n`. A patch of near-coplanar triangles (tilt about 1e-14 rad over 0.1 length) gives 1e-15 to 1e-14 between the planes.

- Consequence: the rule is one shifted plane per canonical patch, `n_P . x = c_P`, with `c_P` defined order-independently (the maximum of `n_P . v` over the patch plus `d` on the outward side). Prism top vertices, wedge profile points and the corner plane offsets (`rhs = 1` becomes `1 + (c_P - n_P . vPos - d)/d`) must all derive from it. That touches the call sites of `#2521` (plane distinctness) in the stages 1, 2a, 2b and 3, so it is built after `#2521` merges. Not verified by a prototype yet; this is derived from the code and the measured offsets.

- Reading: the cause is coplanar outer faces with different vertex sets. A vertex pool removes it only where the pool also fixes the triangulation of those faces (one vertex set and triangulation per shifted plane). A pool of points alone does not. Rounding an exactly evaluated vertex to `double` (option 2) does not restore exact coplanarity either.

## 4. Options

| # | Option | Long-term benefit | Cost and risk | Fixes the seeds |
|---|---|---|---|---|
| 1 | Shared pool in `double`, keyed by `(inputVertex, sortedPlaneIds)`; wedges and corners (mixed vertices included) read it; slab faces may stay as they are | Removes the cause of the R2 class (5 issues, 7 bugs in the review), merges the clipped and unclipped wedge builders (path sprawl F), no exact code | M to L (400 to 650 lines), plane-ID canonicalisation, `2^k` bit identity must be kept; the gap can only be shown closed by test | Only as a per-plane face rule, to be shown by the next spike |
| 2 | The same pool, each vertex evaluated in exact arithmetic and rounded once (the `MITERED_SHELL_CELLS.md` §4 rule) | Correct rounding is scale-equivariant, so `2^k` invariance is automatic; symmetric under any plane order; degenerate concurrency resolves to one vertex | L: tier L exact code, `ExactCodeAllowList`, bound review, hand mutants; slower per vertex | No evidence (rounding loses coplanarity) |
| 3 | No pool: open `#2424` (bisector caps) to mixed vertices of closed `Outward` and to open sheets | `#2424` already seals 704 of 716 and 633 of 642 mixed corners on `CubeSphere16_Out` and `N2114` | S to M, but reflex-crease fill changes by `3.4e-7` to `1.1e-6` work units (§8.8.8); the seed vertices are open or saddle, not shown to be covered; leaves R2 elsewhere | Unknown, not measured |
| 4 | Treat the symptom: let the rounding repair not charge area-zero membrane slivers to `refCarry`, or raise `MaxDisplacement` | Short-term argument only: green nightly in days. G4 measured: 5 % more `MaxDisplacement` makes both seeds clean | S, but it loosens a bound (owner-only), hides the sliver source, and the next seed with 2 % less headroom fails again | Yes, as a symptom fix |
| 0 | Leave both seeds red until the pool | None | Nightly red, so a new regression in the same class is not visible; the known-failure list grows | No |

Long-term ranking: 1 and 2 remove the cause, 3 removes it only on the covered corners, 4 and 0 leave it. Short-term ranking (time to a green nightly): 4, then 3, then 1 and 2.

## 5. Prior art (how others solve it)

- Arrangement and Boolean libraries share one vertex per geometric entity and triangulate by vertex id: Zhou et al., *Mesh Arrangements for Solid Geometry*, TOG 2016; Trettner et al., *EMBER*, TOG 2022; Cherchi et al., *Interactive and Robust Mesh Booleans*, TOG 2022. Vertices are implicit points (three planes, or an edge and a plane), evaluated with filtered exact predicates (Attene, *Indirect Predicates*, CAD 2020) and rounded once.
- Offset meshing: Cao et al., *Robust and Feature-Preserving Offset Meshing* (arXiv:2412.15564) builds vertex offset points once and keeps connectivity in exact rationals. Hachenberger, *Exact Minkowski sums of polyhedra* (Algorithmica 2009) and Campen and Kobbelt (CGF 2010) build the boundary from shared entities too. Papers only; no code was read.
- Also relevant, by title only (not read in full): Lévy, *Exact predicates, exact constructions and combinatorics for mesh CSG* (arXiv:2405.12949).
- Nobody in the list stores per-primitive copies and repairs the gap afterwards. That is option 4's weak point.

## 6. Effect on output and API

- API: none. The pool is internal to `MeshMiteredOffset`; no public signature, option or default changes, so `dotnet pack` validation against 1.0.324 stays green.
- Output: the solid is kept (the oracle gates of §8.6 apply). Triangulation and vertex bits change at mixed and saddle vertices. `Cancel2Chain` pins (10 hashes) are re-pinned, `MeshMiteredOffsetOracleTests` `Provenance_BoxOutward` is updated, counters improve (§8.5). Convex `Inward`, `#2424` interiors and C1 corners stay bit-identical. `2^k` frames stay bit-identical (hard gate).
- Only option 1 or 2 with the Σ⁻ reflex pockets of §8.8.9 changes the geometry (`3.4e-7` to `1.1e-6`). A pool with the old fill (hypothesis, see §7) would change bits, not the solid. Output and default changes are owner-only, so the PR states which of the two it is.
- Option 4 changes a bound, which is owner-only as well.

## 7. Recommendation

Option 1, but as a rule about faces, not only points: for each shifted offset plane, the wedge and corner outer faces get one canonical vertex set and one triangulation (shared walls by vertex id, as §8.4 already says for caps and walls), delivered as Step 2 of §8.8.9. A pool of points alone is shown not to close the seeds. Long-term reasons: it removes the cause for the whole R2 class and merges the builders. Option 2 is not preferred: exact evaluation does not give exact coplanarity after rounding. Option 4 is a short-term argument and loosens a bound; option 3 has no evidence that it reaches these vertices.

Next step (an emitter change after `#2521` merges): the per-patch shifted plane of section 3 (`n_P . x = c_P`), used by prism tops, wedge profile points and corner plane offsets. Prototype it first at the prism cap and the wedge profile only, then in the corner, and run both seeds plus the 503 `MeshMiteredOffset` tests after each. If both seeds close with no other change, build option 1 on that rule. If they do not, the diagnosis is incomplete.

The nightly stays red on `1017179` and `1017371` until then (no gate or allow-list change, as decided on 2026-12-10).

## 8. Evidence and gaps

- Measured today: both seeds fail on `master` `5b23bc6` with the times and messages of section 2.
- Taken from the G4 diagnosis, not re-measured: the plane gaps, the sliver counts, the `refCarry` shares and the 5 % budget experiment.
- Not measured: whether a canonical per-plane triangulation closes the seeds (the next spike), and whether `#2424` covers the two seed vertices (option 3).
