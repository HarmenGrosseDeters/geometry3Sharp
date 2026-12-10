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
- Not measured: that sharing the vertices is enough. The G4 diagnosis shows the gap is the cause; it does not show that a pool removes it. Section 7 asks for a spike (a scratch, throwaway evaluation of the failing vertices) before the PR is built.

## 4. Options

| # | Option | Long-term benefit | Cost and risk | Fixes the seeds |
|---|---|---|---|---|
| 1 | Shared pool in `double`, keyed by `(inputVertex, sortedPlaneIds)`; wedges and corners (mixed vertices included) read it; slab faces may stay as they are | Removes the cause of the R2 class (5 issues, 7 bugs in the review), merges the clipped and unclipped wedge builders (path sprawl F), no exact code | M to L (400 to 650 lines), plane-ID canonicalisation, `2^k` bit identity must be kept; the gap can only be shown closed by test | Expected yes, after the spike |
| 2 | The same pool, each vertex evaluated in exact arithmetic and rounded once (the `MITERED_SHELL_CELLS.md` §4 rule) | Correct rounding is scale-equivariant, so `2^k` invariance is automatic; symmetric under any plane order; degenerate concurrency resolves to one vertex | L: tier L exact code, `ExactCodeAllowList`, bound review, hand mutants; slower per vertex | Expected yes (the same reason as 1) |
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

Option 1 (double pool), delivered as the Step 2 of §8.8.9 (pool and mixed vertices together), with option 2 as the escape if the double pool leaves a residual gap. Reasons, long-term first: the pool removes the cause of 5 issues, not two seeds; the exact variant adds a tier L review burden that the first measurement should justify. Option 4 is a short-term argument and loosens a bound. Option 3 has no evidence that it reaches these vertices.

Before the PR (about one day, zero library change, a scratch test): at the two failing vertices, recompute the `Wedge` and `CornerOuter` vertices of the shared faces from one evaluation and run the two seeds. If both go clean, build option 1 with that rule. If only an exactly rounded evaluation closes the gap, take option 2. If neither, the diagnosis is incomplete and the pool does not fix the seeds.

The nightly stays red on `1017179` and `1017371` until then (no gate or allow-list change, as decided on 2026-12-10).

## 8. Evidence and gaps

- Measured today: both seeds fail on `master` `5b23bc6` with the times and messages of section 2.
- Taken from the G4 diagnosis, not re-measured: the plane gaps, the sliver counts, the `refCarry` shares and the 5 % budget experiment.
- Not measured: whether any pool variant closes the seeds (section 3), and whether `#2424` covers the two seed vertices (option 3).
