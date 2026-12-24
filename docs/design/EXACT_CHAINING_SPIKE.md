# Chaining Booleans in exact coordinates: root causes, upper bound, options (spike, #2153 item 9)

Status: design and measurement spike only (2026-12-06). It changes no library code and adds no API. The measurement was a
throwaway scratch test that is not committed (method in [section 3](#3-measurements)). The owner decides go or no-go from it.

This note builds on [EXACT_BOOLEAN_40_DESIGN.md](EXACT_BOOLEAN_40_DESIGN.md) (stage 0: bit bounds, representations, abc-chained
and procedural chains; stage 1: the lazy `ExactMesh`, built) and on
[PLANE_BASED_KERNEL_STUDY_2026-11.md](https://github.com/HarmenGrosseDeters/geometry3Sharp/blob/f30fc4b172493fbbe0a9ee4e6cbbd556a96aa0eb/docs/research/PLANE_BASED_KERNEL_STUDY_2026-11.md) (plane-based kernel: no-go, owner
2026-11-19). It does not repeat their derivations. What is new here: a per-defect root cause for #1805, #2145, #2178 and #2148,
measurements on the 65-step S2 chain in the rotated frame (stage 0 stopped at 8 steps), predicate cost on materialized
vertices, the FromNominal split, and the literature items stage 0 did not cover (Nef polyhedra, the 2025 mesh-kernel paper).

**Decision (owner 2026-12-06):** no-go for options C and D (a materialized exact-mesh form); the topic is parked. Reopen it when
a caller needs exact intermediates without knowing its next operation.

## Summary and recommendation

1. **Root causes.** Only one of the four defects comes from rounding between chained steps, #1805. Its cause is not rounding to
   doubles: it is the coarse re-snap of every intermediate result to `InputGrid` (2^-13). The plain double chain of the same 65
   steps is clean at every step, in both frames. #2145 and #2178 are single offsets. #2145 is a rounding-repair policy (a
   degenerate-area threshold relative to the diagonal, diagnosed 2026-12-06, fix assigned). The #2178 foldbacks are exact
   features of the `sin` / `cos` inputs and the double offset construction. #2148 is the export rounding itself, which an exact chain still needs at the end, and
   with more to resolve ([section 1](#1-root-cause-per-defect)).
2. **Bits stay flat.** On the 65-step S2 chain (rotated frame, B = 62), the exact result's largest numerator is 374-377 bits
   from step 8 to step 65. That is below the TPI(F, F, F) bound of 448 / 384 bits. The mean is 767-806 bits per vertex (X, Y, Z
   and W summed). On materialized canonical rationals, an exact orientation test costs about 5 µs. Exact orient3d on the input
   points costs 1.8 µs, and a plane-based 4×4 determinant of source planes 3.8 µs. So bit growth is no cost risk once the
   vertices are canonicalized (condition C2 of stage 0). Without canonicalization, the degree grows 5-9× per step (derived in
   stage 0).
3. **Upper bound.**
   - **Failures:** an exact chain fixes 1 of the 4 defects (#1805). That one already has a cheaper fix the owner decided on
     (use the unsnapped input when the snap makes contacts).
   - **Regressions:** exact chaining is known to regress in two places. #1804: 6 of 90 rotations unclean; it still reproduces
     on master and is a documented limit (closed as not planned 2026-11-30; workaround `StrictRounding` or a sequential chain).
     Long contact chains: 21 of 108 newly unclean (stage 0).
   - **Time:** rounding is 33.5 % of today's S2 chain in the rotated frame and 14.5 % in the identity frame. The lazy
     `ExactMesh` (one n-ary pass, one rounding) already takes 614 ms against the chain's 2343 ms in the rotated frame. A
     materialized exact form gains time only for a caller that does not know its next operation.
   - **FromNominal:** at most about 2-32 % of the run time, and probably a net loss, because an exact envelope cannot get the
     double-based coplanar cleanup of #2178. That cleanup made the partition 1.9-4.9× faster.
4. **Recommendation: no-go for a materialized public exact-mesh form now** (stage 2 of 4.0, effort L, high risk). It clears the
   10 % bar on time only where the lazy `ExactMesh` already captures the same gain. On failures it fixes nothing that lacks a
   cheaper fix, and it carries two known regressions. **Next candidates instead** (section 5): the #1805 unsnapped fallback
   (owner-decided, being implemented); and, as this spike's own proposal, a study of a repair rule for #1804's false contact
   between two distinct exact points, which would remove the main regression of the lazy chain. Re-open the materialized form when
   a consumer needs exact intermediates without knowing the next operation (interactive modelling, tet meshing of exact
   results).

## 1. Root cause per defect

| defect | what fails | cause | rounding between chained steps? | exact chaining would fix | would not fix |
|---|---|---|---|---|---|
| #1805 `InputGrid` in a rotated frame | grid chain: first non-solid result at step 7, `BooleanFailed` at step 15 (measured here on the full 65-step S2 chain at 2^-13 in `Similarity.Rotated`; the issue's 6 / 11 are for its shrunk repro, another chain and rotation) | every step re-snaps the previous result to an axis grid. In a rotated frame its rounded intersection points are not grid points: 8 of 22 vertices move by up to g/2, and the rib base and the plate top stop being one plane (issue diagnosis 2026-11-29) | **yes**, but rounding to a coarse 2^-13 grid, not to doubles. Rounded to doubles, the same chain is clean at all 65 steps in the identity and rotated frames (measured) | the contacts: an exact chain never re-snaps an intermediate | the grid's purpose (coinciding grid faces) on non-axis parts. The owner's fix, item 2 (use the input unsnapped when its snapped copy has new contacts), is cheaper and already decided |
| #2145 small offsets refused | `MeshMiteredOffset` Outward below d/diag of 1.8e-6 (box) to 3.2e-5 (thin star prism): `RoundingNotClean` | a single operation. Diagnosis on the issue (2026-12-06): the strict rounding of the offset's `ExactMeshBoolean` (step 4) calls triangles below `MeshRoundingRepair.DegenerateArea` = 1e-12·diag² degenerate; the d-wide strips and d×d corner pieces fall under it, and removing them needs moves the d-tied bound refuses. An axis-aligned box fails too, so it is a policy, not a precision limit | **no** (one operation) | nothing: there is no chain | the threshold. The decided fix is an internal degenerate area tied to d (assigned); not a chaining question |
| #2178 1-ulp trig foldbacks | 4-20 microscopic 180° foldback pleats per rotated 32-slice cylinder in the raw offset; the coplanar cleanup swept over them and rolled back (fixed in the PR by locking foldback triangles) | the input cylinder's `sin`/`cos` vertices (±1 ulp, platform-dependent) and the double offset construction. The pleats are in the exact union of the offset polyhedra already, before any rounding of the result | **no** | nothing: the pleats are exact features of the rounded inputs | the pleats. An exact pipeline would keep them, and a coplanar cleanup on exact data could not use the tolerances #2178 relies on |
| #2148 multi-sheet rounding | `ExactMeshPartition` results with `RoundingClean` false (B0: 79 % strict clean on BlindSet200; 89.5 % after the escalation) | rounding one exact partition complex to doubles (coupled sheets, thin cells) | **no**: it is the export rounding itself | nothing | the export: a chain in exact coordinates still ends in this rounding, and it gets every sub-ulp feature of all steps at once (stage 0 section 8, #1804) |

Reading: exact chaining removes rounding *between* steps. Of the four defects only #1805 has such a rounding, and that rounding
is a deliberate coarse snap, not the double rounding a chain does today. #2145 is a degenerate-area policy of the rounding repair inside one
operation, #2178 comes from double constructions inside one operation (trigonometric inputs), and #2148 is the rounding that remains at export. Related evidence from earlier
work points the same way: the lazy chain regresses where the single final rounding meets near-coincident sources (#1804;
stage 0 section 8: 21 of 108 newly unclean on contact chains), because rounding an intermediate result puts near-coincident
copies on the same doubles, and the next exact step then resolves them as coplanar.

## 2. Literature check (papers only)

No code read. Stage 0 ([EXACT_BOOLEAN_40_DESIGN.md section 7](EXACT_BOOLEAN_40_DESIGN.md#7-literature-check)) covered
Sugihara-Iri 1989, Fortune 1997, Bernstein-Fussell 2009, Campen-Kobbelt 2010, Nehring-Wirxel et al. 2021, EMBER 2022,
Attene 2020, Cherchi et al. 2020 / 2022 and Lévy 2025. New here:

- **Nef polyhedra.**
  - Papers: W. Nef / H. Bieri, *Elementary set operations with d-dimensional polyhedra*, 1988 (the concept); M. Granados,
    P. Hachenberger, S. Hert, L. Kettner, K. Mehlhorn, M. Seel, *Boolean operations on 3D selective Nef complexes: data
    structure, algorithms, and implementation*, ESA 2003; P. Hachenberger, L. Kettner, K. Mehlhorn, *Boolean operations on 3D
    selective Nef complexes: data structure, algorithms, optimized implementation and experiments*, CGTA 38, 2007;
    P. Hachenberger, *Boolean operations on 3D selective Nef complexes: data structure, algorithms, optimized implementation,
    experiments and applications*, dissertation, Saarland University 2006.
  - The idea: a closed algebra under Boolean and topological operations (closure, interior, boundary, regularization), with
    vertices as local sphere maps, exact homogeneous rational coordinates and supporting planes. So iterated operations are
    exact by construction: the "materialized, vertex-based exact form" of option C below.
  - The papers handle every degeneracy, at a high constant cost. The 2021 octree-BSP paper and EMBER report the Nef
    implementation as orders of magnitude slower.
  - No bound on bit growth under iterated operations was found in the abstracts and summaries read. Rotations with rational
    approximations are the known source of growth: a rotated input has long rational coordinates.
- **J. Nehring-Wirxel, P. Kern, P. Trettner, L. Kobbelt, *Exact and Efficient Mesh-Kernel Generation*, CGF 44(5), 2025 (SGP 2025),
  doi:10.1111/cgf.70187.** It uses the
  plane-based integer framework of EMBER (inputs quantized once to short integers). The kernel is cut and the LP solved in one
  arithmetic, with 2D and 1D sub-problems kept as points embedded in 3D. It is relevant here only as a confirmation: the
  plane-based line keeps iterated constructions closed by quantizing the input once. No 2025 paper on plane-based Booleans by
  this group was found (searched "Nehring-Wirxel 2025 SGP exact plane-based mesh booleans").

**Vertex-based against plane-based chaining** (bounds from stage 0 section 2, B the input grid bits, about 54-62 here; measured
values from section 3):

| | vertex-based, canonicalized (implicit LPI / TPI over the original doubles; `ExactPoint3` values) | vertex-based, nested (constructions over step-(k−1) results) | plane-based (every face keeps its source plane; vertices TPIs of source planes) |
|---|---|---|---|
| bits per step | constant: ≤ 7B+14 / 6B+12 (closed inputs). Measured flat: 374-377 bits from step 8 to 65, rotated | grows 5-9× in degree per step (about 39 000 bits after three TPI levels from B = 54) | constant: planes 2B+3 / 3B+5 (measured 123 / 181 bits, rotated), vertex predicate 4×4 plane determinant ~9B+19 |
| exact predicate | homogeneous orient of 4 rationals: about 5 µs measured (4.0-5.1 µs, k = 1..65); filters decide most tests (cost table: filter 20 ns) | grows with the degree, unbounded along a chain | about 3.8 µs measured, constant, the same for every step |
| conversion at export | the existing SafeRounding (unchanged); one rounding instead of k | the same | an extra TPI → rational → double step, then the same SafeRounding. Not cheaper: the output must still be doubles |
| memory | 180-250 B per vertex as four `BigInteger`s (stage 0), or 44-57 B with keys into the originals, which must stay alive | grows | about 44 B per vertex + the source planes; all source meshes stay alive |
| what it needs | canonicalization per step (C2), C3 / C4 of stage 0, new nested filters (stage 0 section 3) | nothing new, but unusable for long chains | a second kernel; quantization of the input gives up exactness on the input doubles (no-go 2026-11-19) |

Both canonicalized forms have bounded cost. The question is not bits but the final rounding, which both forms keep.

## 3. Measurements

**Method.** Measured on master 201d0bd9. A throwaway xUnit file (not committed) in `tests/geometry3Sharp.Tests`, run with `dotnet test
tests/geometry3Sharp.Tests -c Release -f net10.0 --filter FullyQualifiedName~<scratch class>` on the 4-core cloud container,
net10.0 Release, single runs (timings are indicative, about ±10 %; the first step includes JIT). Inputs: the S2 chain of
`ScenarioS2BooleanChainTests.Chain()` (plate plus 65 operations, procedural), in the frames `identity` and `rotated` of
`Similarity`.

- **Chained:** `ExactMeshBoolean(R_{k−1}, X_k)` with the defaults; the same step again with `SafeRounding = false`, for the
  exact part's time.
- **Grid:** `SolidBooleanPipeline` with `InputGrid = 2^-13`.
- **Exact chain proxy** (as in stage 0): `ExactMesh` over the original operands of steps 1..k, unrounded with
  `ComputeExactVertices`, then rounded. Bits are taken from the canonical `ExactPoint3` values.
- **Bits:** per canonical `ExactPoint3` (gcd 1, W > 0), the numerator bits are the largest bit length of |X|, |Y|, |Z|; W is
  counted alone; "mean bits per vertex" is the sum of the four bit lengths. "Dyadic" means W is a power of two. B is the grid bits
  of all operands (`ChainExact.GridBits` of `benchmarks/BooleanComparison`).
- **Predicate cost:** 2000 exact 4×4 BigInteger determinants (via `ExactPoint3.Det3` cofactors), per kind of row.
- **FromNominal split:** `MeshMiteredOffset` at d = 1.125 τ with `SafeRounding` on and off (3 repetitions), and
  `ToleranceBandBoolean.PhaseMilliseconds` for suite A of `ToleranceBandBooleanBenchmark` (inputs rebuilt with `ScenarioParts`;
  2 runs, `StrictRounding`). All inputs are deterministic and procedural (no random seeds; the S2 chain's own `Random(7)` is
  fixed). The predicate samples use `Random(k)` and `Random(1)`.

**S2 chain, today's chained Booleans** (all 65 steps):

| frame | B | clean steps | chain total | exact part (no SafeRounding) | rounding share | grid chain 2^-13 |
|---|---|---|---|---|---|---|
| identity | 60 | 65 / 65 | 1769 ms | 1513 ms | 14.5 % | clean, 65 / 65 |
| rotated | 62 | 65 / 65 | 2343 ms | 1558 ms | 33.5 % | first non-solid step 7, 8 non-solid, `BooleanFailed` at step 15 |

**Exact chain proxy, rotated frame** (TPI(F, F, F) bound 448 / 384 bits):

| k | exact triangles | vertices (dyadic) | max numerator bits | max W bits | mean bits per vertex | one pass unrounded | one pass rounded, clean | chained Booleans, cumulative | orient on rational vertices |
|---|---|---|---|---|---|---|---|---|---|
| 1 | 46 | 25 (13) | 218 | 214 | 471 | 1 ms | 4 ms, yes | 13 ms | 4.0 µs |
| 4 | 128 | 66 (31) | 218 | 214 | 499 | 3 ms | 10 ms, yes | 50 ms | 4.2 µs |
| 8 | 738 | 365 (36) | 374 | 368 | 789 | 23 ms | 44 ms, yes | 112 ms | 4.8 µs |
| 16 | 1918 | 939 (64) | 375 | 369 | 806 | 49 ms | 102 ms, yes | 234 ms | 5.0 µs |
| 32 | 4682 | 2285 (213) | 375 | 369 | 788 | 150 ms | 265 ms, yes | 754 ms | 5.1 µs |
| 48 | 5876 | 2880 (363) | 375 | 369 | 767 | 227 ms | 472 ms, yes | 1337 ms | (GC outlier) |
| 65 | 8898 | 4349 (478) | 377 | 372 | 776 | 327 ms | 614 ms, yes | 2343 ms | 5.1 µs |

Identity frame: max numerator 7 bits up to k = 4 (axis boxes on the grid), 103 bits from k = 16, 362 bits at k = 65; mean
11-271 bits per vertex; the one pass at k = 65 takes 190 ms against 1769 ms for the chain. Plane-based predicate on source planes:
2.8 µs (identity), 3.8 µs (rotated); exact orient3d of input points: 1.8-1.9 µs.

- **Rechecks:**
  - The full 65-step lazy chain is clean on current master in both frames (`RoundingClean`, 0 contacts,
    `NotCleanReason` with the self-intersection check ""). The #1804 note "the full 66-input S2 chain is unclean rotated" no
    longer holds for `Similarity.Rotated`.
  - The #1804 four-input repro (rotation 37° about (1, 2, 3)) still gives `RoundingClean` false, 1 contact and degenerate
    triangles. That is its documented state: #1804 was closed as not planned on 2026-11-30, with `StrictRounding` or a
    sequential chain as the workaround (`docs/guides/booleans-and-imprint.md`).
- **Reading:**
  - The bits plateau from step 8 on. That is the step where the first cylinder holes add TPIs of three rotated planes, and
    nothing grows after it. This is consistent with stage 0's constant-degree claim along a 65-step chain (8× longer than
    stage 0 measured).
  - The orientation cost on materialized vertices is 2.7× that on input doubles, and flat.

**FromNominal** (`MeshMiteredOffset` at 1.125 τ; "share" = 1 − time without SafeRounding / time with):

| nominal | Outward: on / off / share | Inward: on / off |
|---|---|---|
| box 10×10×6, τ 0.12 | 23 / 16 ms, 28 % | 2 / 0 ms |
| 24-gon cylinder, τ 0.12 | 315 / 177 ms, 44 % | 4 / 6 ms |
| 32-gon cylinder, τ 0.10 | 319 / 281 ms, 12 % | 2 / 4 ms |
| box 20×20×12, τ 0.05 | 17 / 16 ms, 4 % | 0 / 0 ms |

Suite A end to end: offset 233-316 ms, partition 108-155 ms, total 400-438 ms. Without SafeRounding the offset also skips its
cleanup and returns more triangles (24-gon: 2354 against 1630), so "off" is a lower bound on the time an exact envelope would
cost to produce, not on the time it would cost downstream.

- Bound: the offsets are 58-72 % of the run, and their rounding part 4-44 %, so skipping the envelope's rounding saves at most
  about 2-32 % of FromNominal.
- An exact envelope cannot be cleaned up by #2178's flat-region pass, which works on doubles with tolerances. It would enter
  the partition with about 9× the triangles (the #2178 table: 2192 → 240, partition 4.9× faster).
- So the realistic payoff on FromNominal is negative. The 9/8 padding is not changed by chaining either: both of its rounding
  passes are inside the offset.

**Best case, against the 10 % bar:**
- **Failures:** 1 of the 4 defects (#1805). An owner-decided fix that needs no exact form exists for it. Stage 0: 6 of 266 ABC
  results fixed (2.3 %). Known regressions: #1804 (6 of 90 rotations of one case) and 21 of 108 contact-chain results.
- **Time:** up to 14.5-33.5 % of a chain (the skipped roundings) and up to about 74 % with the one pass (rotated S2: 614 against
  2343 ms). The existing lazy `ExactMesh` already captures both for callers that know their expression. A materialized form
  adds only the case "next operation unknown", for which no caller exists today.

## 4. Existing building blocks and what is missing

| block | on master | role in exact chaining |
|---|---|---|
| `ExactMeshArrangement` point kinds (`Input`, `EdgePlane`, `Segments`, `Planes`, `Rational`), `merge_points` | yes | the vertex-based provenance (stage 0 option a) |
| `ExactPoint3` (canonical rationals), `ResultExactVertices`, `ResultProvenance` | yes | exact values and per-triangle source of a result; enough for measurement, not an operand type |
| `ExactMesh` (`mesh_ops/LazyExactMesh.cs`), n-ary `ExactMeshBoolean` with `WindingPredicate` | yes | the lazy exact chain with one rounding (stage 1) |
| `SkipMeshOutput` (`ExactMeshBoolean`, `ExactMeshPartition`) | yes | skips the assembly and rounding when only counts or status are needed; no exact output |
| `SolidBooleanPipeline` `BatchUnion` | yes | n-ary union in batches; rounds per batch |
| `ExactMeshPartition` (multi-material, with coupled rounding #2148) | yes | the export rounding of a partition; would take lazy sources the same way |
| `PolyhedralMesh3`, `ExactPlaneKey` | **no** (`PolyhedralMesh3` is in the open PR #2139; no `ExactPlaneKey` type was found) | a polyhedral cell complex with exact planes would be the natural carrier of a plane-based exact result |

**Missing for a public materialized exact-mesh form:**
- an operand path into the arrangement from provenance (a source-plane table, a grid set from the original sources);
- canonicalization of step-k vertices over the original keys (C2);
- carrier planes on edges, and the nested diagonal-crossing filter (stage 0 section 3);
- classification on implicit operands;
- a rule for contacts without midpoints (C4).

All of these are exact code with new error bounds (stage 0, stages 2-3: 3-5 weeks plus M, high risk).

**API shapes (options only, all additive and compatible with 1.0.324):**

| option | shape | cost | risk |
|---|---|---|---|
| A. keep the lazy form, document chaining | `ExactMesh` as it is; a guide section "chaining: lazy or round per step", with #1804 and the contact-chain caveat | XS (docs) | none |
| B. lazy with a rounding policy | `ExactMesh.Round(RoundingPolicy)` or `ExactMesh.Materialize()` = `FromDMesh(x.Round())` at chosen nodes (round where a step makes near-coincident slabs) | S | low; the policy choice is heuristic |
| C. materialized vertex-based form | `ExactMesh` gains a stored state: `VertexCount`, `GetVertex(v) → ExactPoint3`, `SourcePlane(t)`; `ExactMeshBoolean(ExactMesh, ExactMesh, op)`; `ExactMeshBoolean.ExactResult` | L (stages 2-3) | high: new exact keys and filters, exact review, the export regressions stay |
| D. plane-based materialized form | faces with source-plane ids, TPI vertices, a second kernel | L+ | no-go 2026-11-19 (quantization gives up exactness on the input doubles) |
| E. lazy operands in `ExactMeshPartition` | a partition source that is an `ExactMesh` expression (composed into its winding vector) | M | medium: arrangement size grows with the expression's sources (the FromNominal case: the raw offset polyhedra instead of a cleaned envelope) |

## 5. Recommendation and stop rule

- **No-go for C and D now.** The stop rule is the 10 % payoff bar on what the existing lazy form does not already give. That
  is about 0 on time (no caller with an unknown next operation). On failures it fixes 1 of 4 defects, and that one has a
  cheaper decided fix, while two known regressions remain.
- **A is worth doing** (docs only), **B only after** a rule for #1804's false contacts exists (the proposal in the table below). Without that rule, a per-node policy has no
  reliable trigger.
- **The next candidates the measurement points to** (AGENT_WORKFLOW section 3, "a stop ends the design, not the search"):

  | candidate | what it fixes | bound | state |
  |---|---|---|---|
  | #1805 owner item 2: an input whose snapped copy has new contacts is used unsnapped | the only defect in this set caused by inter-step rounding | the rotated S2 grid chain: 8 non-solid steps and a failure at step 15 of 65, all from the snap | decided; being implemented (items 2 and 3, 2026-12-06) |
  | a repair rule for a false contact between two distinct exact points (as `SharedPositionsTouch = false`): **this spike's proposal** | the main regression of exact chaining (#1804); 6 of 90 rotations of the case | 6.7 % of that case. A corpus bound is the first step of a study | #1804 is a documented limit with a workaround (closed as not planned 2026-11-30, [comment](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/1804#issuecomment-7289063780)). An earlier comment of 2026-11-29 under "Owner decision" ([link](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/1804#issuecomment-7261072958)) listed such a study; the closure does not carry it, and nothing tracks it. Owner's call |
  | stage 1c, the cull by the expression | the lazy chain's tail (iud k = 2 up to 68×) | stage 0 section 8 | parked |

- **Re-open trigger for C:** a consumer that needs exact intermediates without knowing the next operation (interactive
  modelling, tet meshing of exact Boolean results), measured on its own workload.

## Sources

Papers only, no code read (CGAL, libigl, fTetWild, TetGen, EMBER and LEDA / CORE code not opened). Listed in
[docs/sources/exact-arithmetic-and-booleans.md](../sources/exact-arithmetic-and-booleans.md); stage 0 section 7 lists the others.
