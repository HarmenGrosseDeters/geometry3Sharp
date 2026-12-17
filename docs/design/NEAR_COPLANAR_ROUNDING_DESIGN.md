# Near-coplanar results that the rounding cannot clean: root cause and fix plan

Status: **design note, 2026-12-17, before any code** (owner "ja" 2026-12-16: plane-aware snapping as the next big boolean step, gated on the census, this note and an Opus cross-check; no exact-core code before the cross-check). Framed by [BOOLEAN_ALGORITHM_DOSSIER.md](BOOLEAN_ALGORITHM_DOSSIER.md): the problem lives in the rounding stage, after the exactness boundary. Issues: #1047 (stuck rounding clusters), #2978 (survey reconciliation on real relief), #2979 (nearly flat block, refused offset), #2363 (same signature in MiteredOffset).

## 1. The problem in one paragraph

The arrangement and the classification are exact. The result is then rounded to doubles and edited by `MeshRoundingRepair` (SafeRounding). On inputs that are nearly flat or that meet along a plane (a terrain cut by a horizontal slab, a block under a smooth surface) the exact result contains features far below the rounding step: points 1e-9 apart, triangles of 1e-10 m2. The rounding moves such points by up to 1 ulp and the repair by 1e-8 to 1e-7 m. A few pairs of triangles end up crossing or degenerate, and the repair stops in a local minimum. The operation is then refused or reported not clean. Per the owner, a fall-back is itself a defect: the aim is a clean result, not a better refusal message.

## 2. What is measured today

- **#2978 (6 survey operand pairs, local replay on master, 4 of 6 reproduced):** the whole difference is clean in two cases and fails only after the intersection with the axis-aligned z band; two more fail on the whole pair. The failing pairs sit next to a vertex that the repair moved (6e-12 to 2e-7 m) and a sliver of 2e-10 to 2e-9 m2 with constructed points 1e-9 to 6e-8 m apart. The cut planes are not nearly parallel to the ground (slopes 37 to 47 degrees); my first hypothesis was wrong.
- **#1047 contact measurement:** one stuck component of 42327 closes within 4 ulps (local), another of 4,200 to 4,400 triangles only from 8 ulps; 107554 is local at every tolerance. The cluster-move spike cleared about 1 % (killed in its tested form).
- **#2979:** the block fails from 7,920 triangles with 1 to 3 degenerate triangles, in a local frame too, and without noise; cause not diagnosed.
- **Z-plane observation:** the cap planes of #2978 are axis aligned (z = 99, 39), so an exact point on such a plane rounds onto it exactly. A vertex found 5e-12 off the plane was moved there by the repair, not by the rounding. Plane-aware snapping of the rounding alone would not change those cases; plane-constrained repair moves could.

## 3. Candidate causes (classes of the census)

- **A, plane-snappable:** the flipped predicate needs a vertex to leave a source plane of the other triangle. Fix family: choose the doubles of one plane's points together, or constrain repair moves to the source planes.
- **A', repair-induced plane departure (new, from section 2):** the exact point rounds onto its planes, the repair edit moves it off. Fix family: plane-constrained or exactly checked repair moves. To be added to the census as a sub-split of A before any run.
- **B, two exact points rounded together or crossed:** the exact result has near-coincident points; no per-point rounding fixes it. Fix family: consistent collapse of a point cluster with an exact check (snap-rounding style), or no sliver generation.
- **C, no provenance or mixed; D, input already intersects within its own error:** not solvable by rounding.

## 4. Decision table (fixed before the census)

| Result of the census | Design that follows |
|---|---|
| A + A' at least 60 % | Plane-aware snapping in rounding and repair: design the exact predicate checks first; Opus cross-check; then code |
| A + A' 30 to 60 % | Same, only as an extra step for those clusters; B handled separately |
| A + A' under 30 % | Stop, "cause understood" (class distribution recorded); B-type design becomes the main line: cluster collapse with exact verification |
| C and D at least 40 % | Report the share as the limit of any rounding fix; the remaining lever is upstream (input conditioning in the caller) |

A comprehensive plan is the same in every row: one exact verification of any edit against the exact arrangement (no new crossings, no sign change of an exact predicate), applied to every move that rounding or repair makes. The census only chooses which move family comes first.

## 5. How the census is done without changing library output

`ExactMeshBoolean.ComputeExactVertices` already returns the exact rational point of every vertex before the repair, so provenance needs no library change: a tool-only run tests, with exact rational arithmetic, which input triangle planes each exact point lies on (P1), computes the distance of the rounded and the repaired position to each of them in ulps (P2), and compares the exact and rounded signs of the predicates of each stuck pair (P3). The instrumented run must give the same hashes and counts as the plain run. Cases: at least 30 clusters from at least 6 sources, chosen by rule (pre-registration on #1047, comment 7785711476). Canary: 42327 difference with its known 24,135 initial intersections. Known-cause cases: a tetrahedron corner on a plane rounded off it (A) and two points that round together (B). The class table goes to a blind review before any reading is relayed.

## 6. Prior art

Fortune 1999 and Milenkovic and Sacks 2019 (snap rounding with guarantees); Devillers, Lazard and Lenhart 2020 and Valque and Lazard 2025 (a general 3D complex cannot be rounded to a fixed grid without worst-case subdivision or topological loss; the heuristic with a certified check); Diazzi et al. 2023 (conversion to floating point without flips, "unsolved, though rare in practice"); in this repo [SNAP_ROUNDING_3D.md](SNAP_ROUNDING_3D.md) and [SAFE_ROUNDING.md](SAFE_ROUNDING.md) sections 7 to 9 (most leftovers are local minima of the narrow proposals; the position search and the joint move already exist).

## 7. Weak points

- **The 6 survey pairs and 3 reproduced cases are not a distribution:** open until the census; they point to B or A', not to A. Accepted: the census counts causes, not rates.
- **Provenance after the repair:** `ResultExactVertices` is taken before the repair, so repair-created vertices have no entry. Open: the census must report them as class C and count them.
- **The classification of a cluster is my own definition** (the majority of its flipped predicates); clusters with several kinds are reported as mixed, and the blind review checks the rule. Addressed.
- **Real relief is only the lignite terrain (Hambach DGM).** Thingi10K clusters cover other kinds of input; the census mixes both and reports them separately. Addressed.
- **A verified edit can still fail to exist** (the move set may contain no clean configuration): then the answer is the Devillers/Lazard limit, and the result is reported as such, not hidden by a tolerance. Accepted.

## 8. Next steps

1. Post the amendment (class A') on #1047 before any run.
2. Tool-only instrumentation on a branch, one runner dispatch with an explicit `ref`, canary check.
3. Class table to a blind review; then this note is completed with the chosen design and goes to an Opus cross-check. No exact-core code before that.

## 9. After the first census (2026-12-17): where the lever is

Measured on 5 Thingi models with stuck pairs (run ids on #1047): plane-snappable causes (A and A') are 13 to 18 % of the stuck groups, in every model and with or without the largest one. The other 71 to 76 % are predicates with a non-zero exact sign that ended on the wrong side: Br (the plain rounding already flipped it) and Bp (the repair flipped it) in about equal parts. The three real lignite cases (#2978) are Br, with one A' predicate each. So plane-aware snapping is a small lever on its own (decision table, row 3: stop for A, record the distribution). The comprehensive fix has to start from the exact signs.

**Candidate lever L: the exact configuration as the repair's target.** The arrangement is exact, so for every nearby pair of triangles the exact sign of each corner against the other plane is known (`ResultExactVertices`). Today the repair judges an edit by the intersections it removes or adds. L would judge a joint choice of the doubles of a cluster by the number of flipped exact signs among its near pairs, accepted when it is 0 (the rounded cluster is then combinatorially the exact one, so no crossings) and, if not reachable, by the existing no-crossing test. A move that flips an exact sign of a pair it did not flip before is rejected (this removes the Bp share by construction); the Br share is what the joint search has to repair. Prior art and limit: Valque and Lazard 2025 (a heuristic with a certified check) and Devillers, Lazard and Lenhart 2020 (a configuration with all signs kept need not exist on a fixed grid), so success is measured, not assumed.

**What is not known (fixed before any code):** (1) how many of the stuck groups have a sign-preserving choice among the doubles within k ulps of their rounded positions (k = 1, 2, 4); (2) whether the groups are small enough: the contact data on #1047 showed one component of thousands of triangles; (3) the Br share may need positions that the repair's displacement bound forbids. A first probe is tool-only: for each census group, enumerate the ulp neighbours of its vertices (bounded search with the exact orient test on the near pairs) and count the groups with a sign-preserving, intersection-free choice. Pre-registration is posted on #1047 before it runs.

**Seam cuts of the lignite dig (#3003).** Of 144 procedural seam cuts, 12 fall back with 0 crossings and 0 repair edits (the seam unification, not rounding: outside this note), and about 15 end with crossing pairs after the dig's own constrained repair (seam vertices fixed, edges locked, `SafeRounding = false`). The second kind is outside the Thingi census: its repair has fixed vertices, so a cluster may have no movable vertex. It gets its own pre-registered census (hypothesis: most are constraint-induced, class K, a crossing whose every sign-preserving choice needs a fixed vertex to move).

## 10. A second look from the algorithm document (2026-12-17)

Read against `BOOLEAN_ALGORITHM.md` (PR #3033), sections 0.3, 8 and 9. What changes in the view of #1047 and of lever L:

- **Which phase owns the flipped signs.** P7 has two steps with different owners. The rounding of every exact vertex to the nearest double (done while P6 builds the result) is context-free and is the origin of the Br share: it cannot know that two exact points 1e-19 apart must keep their order. The repair's accepted edits are judged by one potential, D = degenerate triangles + intersecting pairs + false contacts, computed on the doubles only; the exact configuration is not consulted (the contract passes `PointIdF` and `FixedVertexF`, no exact positions). So an edit that cuts D but flips an exact sign is accepted by design: that is the Bp share. The exact specification (0.3) holds for the arrangement and is dropped by P7 without a stated replacement invariant.
- **The invariant that breaks.** Not "the result is the exact one rounded" (P7 states that only for untouched triangles) but a missing one: nothing says that the rounded result has the exact configuration's orient signs for nearby pairs. L is that invariant, as a second potential S = number of flipped exact signs among near pairs: an edit is accepted only if D falls and S does not rise (or S first). This is a verifiable acceptance rule like D's, a smaller change than a joint search: **L-lite**. It needs exact positions near defects inside the repair (the exact points exist at P6; they would be passed in, or rebuilt on demand for the vertices of a defect neighbourhood). L-lite removes the Bp share only where the repair has another edit that cuts D without a flip; it cannot repair the Br share and does not escape a local minimum by itself.
- **Is L in the right phase?** Partly. For Br the better place is the initial rounding (P6/P7 boundary): all exact points are at hand there, so a cluster of exact points within an ulp of each other can get doubles that keep their order (a neighbouring double, one ulp of inflation, far below the bound) before any repair runs. That is a local, order-preserving snap and not the snap rounding with linear programs that SAFE_ROUNDING.md section 8 dropped (option A made none of 38 failures clean); the position search and the joint move are its nearest relatives, so the probe must show where it goes beyond them. L belongs to P7 for Bp and to the rounding step for Br; the probe P-L measures both with one search.
- **#2979 is not an L case.** The unrounded exact union of the #2979 block holds no coincident opposite triangles; 135 pairs round to the same doubles from points 1.7e-21 to 3.8e-17 apart (an ulp is 5.5e-17 there). That is the row of section 9 that ends "the input itself can hold sub-ulp slabs": the exact result is right, the input is the origin (faces that differ by about an ulp), and the lever is upstream (the offset's construction, or a P0 near-coplanar conditioning), not P7. L would only turn a zero-thickness fin into a one-ulp slab.
- **Frequency and selection.** The document records the owner's earlier decision not to build plan A (region move) or plan B (plane-aware snapping at the source) because the frequency was low (1 unclean of 40 Thingi models). My census takes its models from the known-unclean list, so it measures causes, not rates, and says nothing against that decision. The real-use signal is the demo (#2978: 6 of 209 chunk results; #2979), where the rate is not low; a lever has to be shown there.
- **What changes in the plan.** (1) P-L is split: P-L1 counts, per census group, whether a sign-preserving choice exists within k ulps; P-L2 asks the cheaper question first, whether L-lite (S as a second potential in the existing repair) alone clears any group. (2) The decision table of section 4 keeps its rows; row 3 reads: A and A' under 30 % stops plane snapping, and the lever moves to S-based acceptance and order-preserving initial rounding. (3) The seam half (P-K) stays as pre-registered.
- **Weak points of this reading.** I read sections 0.3, 8 and 9 of the document, not the code, and have not checked that the repair never reads exact positions (the contract says so). The claim that Bp edits are accepted by design rests on the document's acceptance rule. An S-based rule may also reject edits the repair needs to leave a local minimum; only the probe shows that.
