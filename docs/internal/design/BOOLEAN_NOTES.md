# Exact boolean: maintainer notes

Traps, dead ends and a symptom table that the code does not show, for [BOOLEAN_ALGORITHM.md](../../algorithms/BOOLEAN_ALGORITHM.md). The symptom table and the dead ends come from the earlier long version of the paper; names were last checked at commit `0771d22c` (2026-12-24). Speed levers are in [the speed ledger](../research/BOOLEAN_SPEED_LEDGER.md).

## Traps

- The exact files forbid FMA, `float` and unreviewed parallel loops (build errors G3E0001 to G3E0003).
- The exact kernels on fixed limbs exist only on modern .NET; netstandard2.0 and net48 run BigInteger and are much slower (classification about 30 times). Porting was closed by the owner (#929).
- Input points are never removed by the simplification: `SafeRounding` and callers rely on it.
- Implicit point ids are not deterministic, only the geometry is.
- Coplanar triangles are triangulated independently, so their pieces need not be identical; classification must cope.
- A missing intersection would make a classification wrong silently: classification assumes the invariants of the earlier phases.
- A `DMesh3` vertex holds at most 32,766 triangles; beyond that a vertex copy leaves a seam open.

## Dead ends and decisions

- A materialized exact intermediate result for chains of booleans: no-go. The bit length is bounded only under conditions, and on long contact chains exact intermediates made results worse ([EXACT_CHAINING_SPIKE.md](https://github.com/HarmenGrosseDeters/geometry3Sharp/blob/f30fc4b172493fbbe0a9ee4e6cbbd556a96aa0eb/docs/design/EXACT_CHAINING_SPIKE.md)). The lazy `ExactMesh` is the built alternative.
- A linear-time stage for coplanar pairs that cannot cut: not built, the gain was too small (#1630).
- Raising the rounding bound after a failed repair: not done; one case is no basis (#2757).
- Skipping the self-join needs a certified input, which would change the contract: an owner decision.
- `System.Numerics.Tensors` for sums: the sum order depends on the vector width and breaks bit identity.

## Measuring the floor and gap again (section 12 of the paper)

- Phases: runner workflow `boolean-trace`. Manifold ratio: `thingi-pairs`. Floor probe: branch `claude/boolean-floor-probe` (`benchmarks/BooleanComparison/FloorProbe.cs`, tool only, never merged).
- Compare ratios only within one job and with the CPU model logged: 2.6 to 3.2 on Intel, 3.0 to 4.1 on AMD. The 2x target is a median over both (owner 2026-12-21).
- Warm-up matters: runs 1 to 3 of a fresh process take 1.3 to 1.6 times as long as later ones. The floor is on the later-run basis.
- Each floor term is measured single-threaded in the same job and divided by the measured parallel ceiling (about 2x on 4 vCPUs). input: copy into flat arrays, against `input`, `setup`, `merge`. pairs: a float box tree per input and the A-B query, against the pair search. self-join: floor 0. exact tests: against their own count. rounding and output: the unavoidable pass over the result.

## Behaviour that surprises

- Open inputs are always oriented by area, also with `Orientation = Refuse`; `Refuse` refuses only a mesh that flips would close. `ByNesting` also turns a consistently inside-out mesh.
- A touched triangle with `i` points inside and `e` on its sides gives exactly `2i + e + 1` pieces, so `predicted_pieces` and `pieces` must agree.
- Topology is never changed to close a handle (owner, #1465): a degenerate triangle in a thin neck stays.

## What is checked independently

- The pair search is tested only path against path; there is no independent oracle for the set of pairs.
- The cell graph is tested against the per-piece path.
- `BooleanCertificate` is the only check of a whole result from the inputs alone.

More dropped ideas are in [the reflection report](https://github.com/HarmenGrosseDeters/geometry3Sharp/blob/5236e5c4bcfe501f87bfd9454726c41b0561fa7f/docs/internal/research/BOOLEAN_REFLECTION.md). "s3" to "s8" in the speed ledger are section numbers of the long paper as of commit `0771d22c`.

## Effort and triangulation details

- **What the neighbours count (#2478):** The neighbours counted are those the edit does not remove and the star filter does not take; the hub index lists little more than these, so a repair at a vertex of thousands of edges stops later or not at all.
- **The scan charge (#2478 lever B):** A query that the hub index or the batch answers is also charged the vertex-star size of its hub, at 1/1024 pair test per triangle, so that the effort follows the mesh and not the structure that lists the star. The contract and the pinned ledger tests: [ROUNDING_EFFORT_CHARGE.md](ROUNDING_EFFORT_CHARGE.md).
A face of an input mesh that is cut at more than 64 points is re-triangulated with its points inserted in a biased randomized order along a Hilbert curve (BRIO, Amenta, Choi, Rote 2003) instead of the sorted order, which made the work grow quadratically on a wall crossed by thousands of nearly collinear points (a rotated box wall cut by a fan cylinder of 128k triangles: the triangulation phase 5.3 s to 0.85 s, edge flips 4.9 million to 0.13 million). The points, the constraint edges and the topology do not change; flat regions whose points lie on a common circle can have other diagonals, and the triangle order of such a face can differ (#2451). Faces with 64 points or fewer are unchanged.

## Open

- Semantics of open inputs and sheets are read from comments, not proved.
- No proof that simplification removes every removable helper point, or that `ConflictEdges` stays zero for closed inputs.
- Box-tree self-joins are slow on large fan-capped cylinders at some tilts (#2230).

## Symptom to phase

First separate "exact stages wrong" from "rounding at its bound": run once with `SafeRounding = false` and `ComputeExactVertices = true`.
If that result is closed, oriented and has the right volume (`IndependentChecks.ClosedManifold`, `IndependentChecks.Volume`, or the oracle
`Harness/BooleanOracle.cs`), the defect is born in P7.

| Symptom | Phase it points to | First diagnostic |
|---|---|---|
| `InvalidInput`, `OpenInput`, `InconsistentOrientation`, `SelfIntersectingInconsistent`, `SheetRefused` | P0 (`OpenInput`, `SheetRefused` can also come from P5) | `Status`, `Error`, `ReorientedTriangles`, `ExactWinding` |
| `InsideOutInput` | P5 (`ExactMeshBoolean.InsideOut.cs`: the pieces whose decision changes with the absolute values of the negative winding numbers, then the parts of negative volume they belong to) | `Error`; the same run with `RefuseInsideOutInputs = false` and `CountInsideOutCells = true` |
| `BudgetExceeded`, or a huge piece count | P2 or P3 | `Counts["predicted_pieces"]`, `["piece_lower_bound"]`, `["pieces"]`; `PhaseMilliseconds["merge.*"]` |
| Time in `intersections` | P2 | `Counts["candidate_pairs"]`, `["intersecting_pairs"]`, `["coplanar_tests"]`, `["used_linear_coplanar_pairs"]`, `["path_choice_*"]` |
| Time in `merge.points2` or memory growth | P3 | `Counts["merged_points"]`, `["points"]` (many equal implicit points) |
| Time in `classification.stacks_us` | P5 (coplanar stacks) | `Counts["coplanar_tests"]` (counted in P5); look for large coplanar fans (#1630) |
| Time in `classification.open_us` | P5 (open input) | `Counts["antipodal_*"]`, `["l2_*"]`, `["winding_plane_sides"]` |
| `antipodal_unresolved` or `antipodal_fast_winding` above 0 | P5 | the result near open edges is a guess; `OpenInputsWithoutEffect` |
| Whole faces missing, doubled or flipped in the exact result | P5 (stack, delta, representative), or P0 (orientation) | `ReorientedTriangles`; `classify` on the piece: front, delta, chi on both sides; check against `BooleanOracle` |
| Hole or T-junction in the exact result | P3 or P4 (a missing point or pair), else P6 pairing | compare `Counts["predicted_pieces"]` with `["pieces"]`; `ConflictEdges`, `NonManifoldTriangles`, `DroppedTriangles` |
| A zero-thickness fin (two result triangles, same vertices, opposite normals), or vertices on an input plane closer than the bound, **that stay with `SafeRounding = false`** | Not P7. P2 to P6: `Coplanar` lists (P2), triangulation of coplanar triangles (P4), stack and `delta` (P5), pairing (P6); or sub-ulp slabs in the input (#2979) | Dump the pieces on that plane with `(Mesh, Source)`, stacks, `delta`; try `SimplifyFlatRegions = false`; look for input faces within an ulp of a plane |
| Open edges or `ConflictEdges` above 0 on closed inputs | P6, or an upstream defect of P2 to P5 | `ConflictEdges`; run with simplify off (`SimplifyFlatRegions = false`) to separate P6 |
| Extra vertices on flat faces | P6 simplify | `Counts["removed_vertices"]`, `assembly.simplify_us` |
| `Contacts` above 0 and `NotCleanReason` says "self-intersections" | P6 (by design: pinches) or P7 (false contacts) | `Counts["contacts"]` against `["rounding_false_contacts"]` |
| Degenerate triangles or crossings, exact result fine | P7 | `Rounding.RemainingDegenerate`, `RemainingIntersections`, `MaxDrift` against `MaxLength`, `SmallestRejectedDrift`, `EvaluationLimitReached` |
| Result empty although inputs overlap thinly | P7 (component removal) | `Rounding.RemovedComponentInfos`, `RemovedResolvable` |
| Volume off by a tiny amount | P7 | `Rounding.VolumeChange`; a large mismatch points to P5 |
| `RoundingNotClean` (Strict) or time in `rounding` | P7 | `Error` text (counts, location, smallest rejected drift); `Counts["rounding_edits"]` |

Sign conventions to check first when a reimplementation disagrees: `orient3d` positive on the front side; `n_T = (b-a) x (c-a)`;
`orient2` times `sign` positive for counter-clockwise seen from the front; `back = front + delta`; `flip = chi(front)`.

---
