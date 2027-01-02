# Approximate Convex Decomposition (`gs.MeshConvexDecomposition`)

**Status:** Implemented (issue [#3084](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/3084), reuses `g3.ConvexHull3` from PR `#3087` / `#3077`).
**Namespace / Files:** `gs.MeshConvexDecomposition` (`mesh_ops/MeshConvexDecomposition*.cs`).

---

## 1. Purpose & Locked Owner Decisions (2026-12-18)

Decomposes a clean, closed, manifold 3D solid into a small set of strictly convex bounding hulls (and matching watertight, clean solid cut parts) for physics and collision detection.

| Decision | Choice | Summary |
|---|---|---|
| Tier-2 committed cutter | **1C → 1B** | Milestone-0 probe of `ExactMeshPartition` failed the `<= 3,000 ms` gate (`Torus_12k = 7,316.8 ms`). Escalated to **Option 1B (`ExactPlaneCut`)**, which passed (`Torus_12k = 1,246.4 ms`, `96/96` clean). |
| Relative concavity scale | **2A** | Convex-hull diameter (`ReferenceScale`), rotation/translation invariant and exact under `2^k` scaling, plus `AbsoluteConcavityThreshold > 0` real-metric mode. |
| Candidate cutting planes | **3A** | Canonical area-weighted PCA (3-regime spectral symmetry + analytic skewness sign) plus top concave-edge supporting and bisector planes. |
| Input preprocessing | **4B** | `Off`. Accepts clean closed manifold solids only (`MeshRobustRepair.NotCleanReason == ""`). Refuses non-clean inputs with `NotCleanInput`; no silent auto-repair. |
| Hull cap & overlap | **5A** | Outward-conservative half-space simplification for `MaxVerticesPerHull` (`P_i ⊆ H_i`) and `PreventHullOverlap = true` by default across sibling overlap resolution, greedy merge, and final caller-frame verification. |
| Shared exact hull | `#3087` | Reuses `g3.ConvexHull3` from `comp_geom/ConvexHull3.cs` without duplicating Quickhull code. |

---

## 2. Two-Tier Architecture

Running exact boolean cuts inside tree search is far too slow (hundreds to thousands of candidates per committed split), while floating-point cutting creates open seams and inverted caps that corrupt subsequent cuts and volumes.

1. **Exact working frame:** Bounds are computed over triangle-referenced vertices only. The mesh is centered at the bounding-box midpoint and scaled by an exact power of two (`ExactPoint3.ScaleB(..., -exp)`) into extent `[1, 2)`. Under `Pow2Small` and `Pow2Large`, `exp` shifts by `k` and working coordinates are bit-identical.
2. **Clean-solid gate & cavity-aware splitting:** Non-clean inputs return `NotCleanInput` naming `NotCleanReason`. Edge-connected shells are separated into independent positive-volume solids, while negative-volume inner cavities stay attached to their smallest enclosing positive-volume shell (via exact ray parity) so hollow shells never detach inside-out pieces.
3. **Convex early exit:** Any piece passing `ConvexHull3.IsClosedMeshConvex` is accepted immediately as a certified leaf with concavity `0`.
4. **Tier-1 fast uncapped probe cutter (inside MCTS & refinement):** Splits triangles along a candidate plane without triangulating the cut cap. Exact hull vertices lie on `T` and the cut boundary, exact volume uses the plane-anchored divergence theorem plus 2D Green's theorem on prior cut openings, and boundary Hausdorff uses exact half-space distances from `C` to `∂CH(C)` and AABB + opening-parity distances from `∂CH(C)` to `∂C`.
5. **Tier-2 exact watertight committed cutter (`K - 1` times):** Cuts only along the winning refined plane (with deterministic offset nudges / runner-up fallback if a plane grazes a face at sub-ULP precision), producing clean, closed, 2-manifold, self-intersection-free `DMesh3` halves. Each cut half is rounded/repaired independently, so output parts are individually clean watertight solids but need not share conformal boundary triangulations across cut seams.
   - **Per-split attempt cap:** One split tries at most 64 exact cuts over all ranked planes and nudges (`Counts["exact_cut_attempts"]` sums them over the run). A plane that misses the piece costs one attempt, a fully failing plane at most eight. When the cap is reached, the split fails and `Compute()` returns `false` with `Status = CutFailed` (`exact cut failed on all candidate planes: exceeded per-split exact-cut attempt cap (64)`), not `BudgetExceeded`: the cap bounds work on one degenerate cut, it is not a decomposition budget.
6. **Certified leaf & merge acceptance:** Before finalizing a leaf or accepting a merge, `MeshHausdorffDistance` with `CertifiedUpper = true` and `StopAboveLowerBound = tauWork` certifies `H_b(P_i, CH(P_i))`.
7. **Post-merge & outward-conservative hull simplification:** Greedy pairwise merge keeps concavity `<= tauWork` and optionally enforces pairwise interior disjointness (`PreventHullOverlap`). `MaxVerticesPerHull >= 4` drops/merges half-space planes outward-conservatively so `P_i ⊆ H_i` always holds.
8. **No silent success:** Hitting `MaxHulls` or `MaxDepth` before all pieces satisfy `tauWork` returns `false` with `Status = BudgetExceeded` while populating the clean, convex best-effort `Pieces`. Caller-frame cleanliness/convexity failures or unresolved interior hull overlaps under `PreventHullOverlap` (including overlap introduced by `MaxVerticesPerHull`) return `false` with `Status = CutFailed` and best-effort `Pieces` still populated.
   - **Final concavity guard:** `Success` also requires a finite `MaxConcavity <= tauWork`. A non-finite or over-threshold leaf concavity returns `BudgetExceeded` (`MaxConcavity = +inf` for a non-finite one). On finite inputs the guard is defense in depth: every accepted leaf and merge is already checked against `tauWork`.

---

## 3. Exact Mathematical Identities

### 3.1 Exact Distance from Interior Points to `∂CH(C)`

Let `C ⊆ CH(C)` be a closed solid inside its convex hull `H = CH(C)` written as an intersection of supporting half-spaces `H = { x ∈ ℝ³ : n_f · x <= d_f }` with unit outward normals `n_f`. For any point `x ∈ H`, every face plane lies at signed distance `s_f(x) = d_f - n_f · x >= 0`.

- **Upper bound:** For every face `f`, let `q_f = x + s_f(x) n_f` be the orthogonal projection onto the plane of `f`. If `q_f` lies on `∂H`, then `d(x, ∂H) <= s_f(x)`.
- **Lower bound:** Every point `y ∈ ∂H` belongs to at least one face `f`, so `n_f · y = d_f`. By Cauchy–Schwarz, `|y - x| >= n_f · (y - x) = d_f - n_f · x = s_f(x) >= min_g s_g(x)`.
- **Tightness:** Let `q*` be a closest point to `x` on `∂H`, lying on some face `f*`. Since `x` is inside `H`, the open ball `B(x, |q* - x|)` lies strictly inside `H`. Therefore `q*` cannot move tangentially along face `f*` toward `x`, so `q* - x` is parallel to `n_{f*}`, giving `|q* - x| = s_{f*}(x) = min_f (d_f - n_f · x)`.

Thus, for every surface sample `x ∈ ∂C ⊆ H`, the one-sided distance `d(x, ∂H)` equals `min_f (d_f - n_f · x)` **exactly** without building a spatial tree on `H`.

### 3.2 Exact Uncapped Multi-Plane Volume Identity

Let `C_0` be a closed solid bounded by triangles `T`, and let `C` be obtained by cutting `C_0` with planes `Π_1, ..., Π_m`, producing retained surface triangles `T_C` and planar cut openings `K_j ⊂ Π_j` (`n_j · x = d_j`, outward normal `n_j`, directed 1D boundary `∂K_j`). By the divergence theorem anchored at any origin `p_0`:

$$6 \operatorname{Vol}(C) = \sum_{t=(a,b,c) \in T_C} \det(a - p_0, b - p_0, c - p_0) + \sum_{j=1}^{m} 2 \big(n_j \cdot (x_j - p_0)\big) \operatorname{Area}_{2D}(\partial K_j)$$

where `x_j ∈ Π_j` and `Area_{2D}(∂K_j) = (1/2) Σ_{(u→v) ∈ ∂K_j} (u × v) · n_j` is the exact signed 2D area computed from the 1D boundary segments alone via Green's theorem (no cap triangulation required). Choosing `p_0 ∈ Π_1` vanishes the newest cut plane's term identically.

---

## 4. Deterministic PCA & Concave-Edge Planes (`3A`)

All computations use pure algebraic IEEE-754 operations (no platform libm `Acos`/`Pow`) in the centered `2^e`-scaled working frame.

1. **Tessellation-invariant covariance:** Triangles are sorted canonically by rounded centroid key before accumulation. Exact surface-area-weighted centroid `μ = (1/A) Σ A_t p̄_t` and covariance `Σ = (1/A) Σ (A_t/12)(aaᵀ + bbᵀ + ccᵀ + (a+b+c)(a+b+c)ᵀ)` with `a, b, c = v_k - μ`.
2. **Eigensolve:** Fixed-order cyclic 3×3 Jacobi stopping at `max_{p≠q} |a_{pq}| <= 1e-15 tr(Σ)` (max 50 sweeps), sorted `λ_0 >= λ_1 >= λ_2 >= 0`.
3. **3-regime spectral symmetry resolution (`δ_eig = 0.02 tr(Σ)`):**
   - *Regime 1 (3 distinct):* keep `(u_0, u_1, u_2)`.
   - *Regime 2 (1 distinct + degenerate 2D plane `Π_⊥`):* keep `u_uniq`. Try area-weighted face-normal clustering projected onto `Π_⊥` (projection length `>= 0.5`, antipodal merge within `1°`, largest cluster `>= 10%` of projected area and `>= 5%` lead over the second non-orthogonal cluster); else `ContMinBox2` on projected hull vertices (aspect `>= 1.02`); else smallest `|e_k · u_uniq|` world axis Gram-Schmidt (lexicographic tie-break `x < y < z`).
   - *Regime 3 (3D isotropic):* try dominant orthogonal face-normal triad (antipodal merge within `1°`, both clusters `>= 10%` total area, within `5°` of orthogonal); else world axes `(e_x, e_y, e_z)`.
4. **Deterministic sign:** Exact analytic area-weighted third central moment `m_3(u_i) = (1/A) Σ (A_t/10)((s_a+s_b+s_c)(s_a²+s_b²+s_c²) + s_a s_b s_c)`. If `|m_3(u_i)| > 1e-3 λ_i^(3/2)`, orient `m_3(u_i) > 0`; else orient the largest-magnitude coordinate component positive (`1e-12` lexicographic tie-break `x, y, z`). Always `u_2 = u_0 × u_1`.
5. **Concave-edge planes:** Interior edges with dihedral `> π + 10°` (reflex sign certified via `ExactPredicates.Orient3d`) propose both incident face planes and the dihedral bisector plane, deduplicated within `(2°, 1e-3 * rootDiameter)`, ranked by summed reflex-edge length, keeping the top 12.

---

## 5. Search Score, Cuts and Limits (issue #3130)

Seven of ten real models that failed or were slow in the first Thingi10K run failed for reasons in the search, not in the exact
code. Each rule below removes one cause; `MeshConvexDecompositionReliabilityTests` has a procedural case for each.

1. **Score.** The score of a state is `2 r(V) + 0.2 c + 0.01 A / D + 0.03 D s`: `V` the sum of hull minus piece volumes and `r(V)` the
   radius of the ball of that volume, `c` the worst concavity (direction 1), `A` the summed hull area, `s` the sum of squared volume
   shares, `D` the hull diameter of the input in the working frame. The worst concavity alone does not change over the few cuts the
   search looks ahead (a ring keeps the depth of its hole), so rounding differences decided and the search peeled off wafers. On a
   plate with a grid of holes `V` does not change either: `A` (short sections) and `s` (halves instead of strips) decide such ties.
2. **Solved states.** A state counts as solved only if every piece is within the limit in both directions, first with the few samples
   of the rollouts, then with all `SamplePointCount` samples. The few samples miss holes, and then every layer cut of a plate counted as
   solved. The limit is `min(tau, 0.95 * measured concavity of the root)`: the certified root value is above `tau`, but its samples can
   be below, and then every cut that changes nothing would count. A state that looks solved from the part to the hull is measured in
   both directions at once, also inside the look-ahead: with walls thinner than `tau` the part is near its hull everywhere and only the
   middle of the hull is far from the part. The look-ahead ended there after one cut, could not see that cutting along the tube helps,
   and cut across it instead (a tube of 8 x 1 x 1 with walls of 0.02: 24 to 53 hulls instead of 3).
3. **Fewer cuts first, then fewer pieces.** Among solved states the number of cuts decides, then the number of pieces, then the margin.
   With the margin first, cutting off a sliver before the same useful cuts won again and again until `MaxDepth`. The pieces count less
   than a cut because those on one side of a cut (the tips of a row of bumps) often merge again. The cuts of a solved plan have no
   useful order: if the first one takes off less than 2 % of the volume, the cut of the plan that helps most on its own is made first.
4. **Halves within their hulls.** The repair of thin triangles after a cut may move a vertex only within the convex hull of its half
   (tolerance `1e-11` of the diagonal). A vertex pushed over the cut plane made the hulls of the two halves overlap, and the overlap
   step then split until a budget ended. Where the half does not get clean under this limit, the repair runs without it, and up to
   three further planes are tried before such a cut is taken.
5. **`MaxHulls` after merging.** The split may reach `2 * MaxHulls`. The state at `MaxHulls` is kept; if the longer run fails or its
   merged result is still too large, the run continues from there without further splits. An input
   that needs more than `MaxHulls` therefore pays for both runs and ends in `BudgetExceeded` with the partial result.

6. **No part of a half is debris.** A cut through the top of a bump leaves that top as a small separate part of one half. The repair
   of the half runs with `RemoveTinyComponents = false`, and a half that lost a vertex of its piece is refused; before, such a part
   could vanish from a `Success`.
7. **Normals of hull faces.** The sampled concavity uses the area vector of the whole face. Its first three corners can be nearly in
   line, and their normal is then arbitrary: a convex box measured a concavity of 7 % of its size and was cut again.
8. **Merging across a gap.** One cut above a plate with raised letters leaves the tip of every letter as a piece. Pieces of the same
   input solid are tried for merging up to a gap of `2 tau` (across a wider one the middle of the hull is farther than `tau` from
   both); concavity and overlap are checked as for touching pieces, so only low parts join (the sides of the gap must be near the
   hull surface as well), and the merged part has several shells. CoACD also merges pieces
   that do not touch. Separate solids of the input still merge only where they touch.

9. **Overlap step.** It may use `2 * MaxHulls` pieces, like the split. A cut that frees less than 2 % of the piece from the other hull is
   not taken: along the facets of a curved hull such cuts shaved off slivers until `MaxDepth`. Among the cuts that leave the same
   number of overlapping pieces, one that keeps the pieces within `tau` comes first, then the one with the least volume still overlapping.
10. **No refusal by an old failure.** A piece that a cut of the overlap step left above `tau` is split further after merging, and a budget
    that ended the overlap step counts only if hulls still overlap after merging. Before, both marks were final, and results
    with few hulls were refused (chains of two to four frames: 20 of 93 random ones, with 3 to 16 of 64 hulls used).
11. **No hairs.** A cut takes a vertex closer to its plane than `1e-10` of the piece's diagonal as lying on it. The planes of the search
    come from faces of the piece and are rounded, so a cut along an earlier face missed its corners by about `1e-11` and left a hair of that
    thickness on one half. Later cuts met the hair and failed until the attempt limit, or split off hulls without volume. The vertices stay
    in place, only the side changes. If such a cut fails (a half can be pinched at the vertex), the cut with the exact sides is made.
12. **A place for one cut that is enough.** The search looks at 30 first cuts, or 18 on a piece above 1,500 triangles, and up to 12 of them
    are planes at concave edges. On a large piece that leaves 6 places for the three frame axes, given in the order of the score. On a flat
    disc with many notches no cut parallel to its faces got one, although one such cut is enough (one of 150 random models: 14 hulls
    instead of 2). Now the best plane of each axis that looks solved in direction 1 is measured in both directions and gets a place if it
    holds. Only this one plane per axis is measured. Without the second measure one of 41 real models was refused at `MaxHulls`; no
    generated shape shows that need, and a set of 240 had 661 hulls without it and 681 with it. The measure uses samples and the final
    check is certified, so a cut can count as enough here and its halves can still be cut again: a few notched shapes get more hulls.
13. **A moved cut may not join parts.** A cut along a face is also tried a rounding step (`1e-6` of the diagonal) to either side, against films. The
    score adds up the parts, so a cut that divided 14 bars on a plate (520644) lost to one moved into the plate, which left them joined by a film.
    A moved cut now needs at least as many parts above `1e-5` of the volume on each side as the cut at the plane. One of 150 random models
    (44950) gets 10 hulls instead of 23, 7 of which were films; one that ran out of budget (500101) is solved.
14. **A film stays on its part, in a second run.** The corners of a slightly bent or tilted face lie further from its plane than the moved cuts of
    rule 13 reach. The cut along the plane then takes off a film or a flat wedge below `1e-5` of the volume, and the rounded hulls of two such
    films can overlap at the end (238618, refused as `CutFailed`). After a run that ends in `CutFailed` and left a film, a second run tries each
    such cut once more just past the film, up to `0.01` of the diagonal, and takes it only if no film is left on either side and no parts are
    joined. If the second run fails too, the result of the first one stays. In every run the rule would cost as much as it gives: of 989
    generated shapes with bent faces 21 got fewer hulls, 12 more, and one was lost. On about 2,745 other such shapes 10 end in `CutFailed`,
    and the second run solves 4 of them.
15. **A second attempt at overlaps.** The overlap step cuts a piece along the facets of the other hull. Around a round pin each facet shaves the link
    once more, and a snake with pin hinges (85152) needed 89 pieces. When the splits need more than `MaxHulls` pieces and the fallback of rule 5
    fails too, the overlap step runs again from the state at the limit. It then also tries planes at the piece's own concave edges and takes
    the cut that separates the hulls and leaves the least hull volume outside the pieces: 43 hulls. Used for every model such cuts gave
    linked chains 46 % more hulls, so they stay a last attempt, and a solved model does not change.
16. **Scale-only frame for unclean centering (issue #4710).** Centering (`p - center`) and uncentering (`+ center`) can round coordinates near the origin and
    introduce self-intersections in a clean input mesh or in a caller-frame output part. When the centered working mesh is already unclean, the scale-only run
    (`center = 0`, exact power-of-two `ScaleB`, zero rounding) runs first, and the centered path runs only if that fails.

    When the centered working mesh stays clean, the centered path runs first and retries without centering only if caller-frame cleanliness or convexity fails.
    If both runs fail, the first result stays; a model that still fails can take two to three times as long as before because of the second run. Solved models
    whose centered mesh is clean and UTM inputs do not change.
17. **Passengers (issue #4710).** In a multi-solid input, a solid is a passenger of another solid (its host) when its volume is at most 1 % of the host's volume
    and every vertex lies inside the host's convex hull or at most `0.25 * tau` outside it. A host whose convex hull contains the solid (margin 0) wins over one it
    sticks out of; ties break by smallest host hull volume, then lower index. Chains resolve to the root non-passenger host if still within `0.25 * tau`, else the
    best directly qualifying non-passenger host. Large solids above 1 % are never joined even when their hulls overlap. A passenger travels with its host as one
    piece (passenger triangles tagged group 1; host triangles and cut caps group 0) instead of getting its own hull.

    Inputs without passengers take the standard path unchanged, bit for bit. When an input has at least one passenger, every exact cut first re-attaches tagged
    passenger pieces on each side to the best host on that side by the same rule (otherwise they become standalone pieces), and then applies the full passenger
    rule to all remaining cut-created components on that side, before side validation, scoring, and film checks. If a cut frees more pieces than the piece limit
    allows (`2 * MaxHulls`, or `MaxHulls` without merging), up to 8 next ranked planes are tried before giving up.

    If the run with grouped passengers ends in `CutFailed` or `BudgetExceeded` (including its overlap fallback), a second run in the same frame decomposes every
    input solid apart (as on inputs without passengers). If both runs fail, the first (grouped) result is kept; a cancelled run never starts the second run.
    Because hosts and passengers share hulls during splitting and overlap resolution, a model with passengers can get more hulls (or fewer hulls) than before, and
    a failing or fallback model can take longer because of the second run.

Cost: the parts and concavities of a probe piece are kept while its search runs, since the tree and the rollouts evaluate the same
planes many times; concave-edge plane deduplication buckets candidates by offset (`ConcavePlaneTable`) while returning the exact same
lowest-index match as a linear scan (bit-identical); the exact hull uses a plane filter ([CONVEX_HULL_3D.md](CONVEX_HULL_3D.md) section 4) and its exact volume is
computed only when read. The edge-pair part of the overlap test looks at the extreme vertices of the previous axis first, and the
search for a common interior point leaves out facets that are needles (sine below `1e-6`); the exact certificate still checks them.
None of these five changes a result.

**Measured** (own machine, one thread per model, three models at a time, default options; every result passes the judge of
`benchmarks/RealDataModulesThingi`). 50 Thingi10K models, 10 of them picked because they failed or were slow, all used while rules 1 to 8 were
written, so they show the effect of those rules and no success rate:

| | Before | After |
|---|---|---|
| Success | 38 of 50 | 50 of 50 |
| Time, all 50; over 20 s | 1,021 s; 17 | 336 s; 2 |
| Hulls on the 38 that succeed in both: sum, median | 638, 14 | 359, 7.5 |
| Models with fewer, equal, more hulls | | 24, 10, 4 (at most 3 more) |
| Largest concavity of a model, mean (limit 0.05) | 0.036 | 0.038 |
| Hull volume beyond the part volume, median | 8.8 % | 10.8 % |

Fewer hulls fit a little less closely, within the same limit. An earlier state (rules 1 to 5) was tested on 10 unseen random models with version and bars
fixed before the draw: 10 of 10 before and after, 224 to 124 hulls (#3130).

153 unseen random models on GitHub runners with rules 1 to 8: 150 succeed (before 111) with no wrong result, but 19 of the 110 that succeed in both had
more hulls (one 54 instead of 11), and one was lost. Rules 9 and 10 and the additions to rules 2 and 3 come from these models. On the 19 the hulls
fell from 364 to 212 in total (246 before all rules).

Two more runs with 150 unseen models each, bars fixed before (#3130). Every result passes the judge, and no model solved before is lost:

| | Rules 1 to 11 | All rules |
|---|---|---|
| Success (before) | 145 of 150 (102) | 150 of 150 (115) |
| Time where both succeed, share of before | 0.66 | 0.69 |
| Over 20 s (before) | 4 (29) | 1 (20) |
| Hulls where both succeed (before) | 928 (1,616) | 1,035 (1,912) |
| Models with more hulls | 5 of 102 | 3 of 115 |


Rules 14 and 15 on 150 further unseen models (#3130): 150 succeed (149 before), the refused one (574283) by rule 15 with 53 hulls. No model solved
before changes. With `MaxHulls` 16 the same models give no change: 43 are refused before and after, and all of them need at least 17 hulls.

Rule 11 comes from generated chains of two to four frames. Of 390 such chains and 100 with other limits, rules 1 to 10 refused 8 that rules 1 to 8
solved, and 15 of the results had a hull below `1e-7` of the volume. With rule 11 none of 662 generated inputs is lost and one result has such a hull;
of 515 further chains all succeed, without such hulls.

**Known limits.** Small parts at UTM coordinates (metres) can be refused as overlapping. The hulls are separate in the centred working frame, but
writing them back rounds each coordinate by up to 5e-10 m, more than the contact tolerance (`1e-8` of the diameter). A plate with a hole is refused at
about half of the rotations with a size of 1 mm, at a third with 3 mm and at one in twenty with 30 mm; an L of 2 mm at one in twenty. Nearly all of
these overlaps are at most half a unit in the last place of the coordinates. Move such parts to the origin first.
The search can take thin strips off the edge first when none of its plans of three cuts solves the piece: the rule against slivers looks at
solved plans only. One of the last 150 models (227616) gets 11 hulls that way, 4 before. Applying the rule to every plan gave that model 5 hulls,
but of 300 random models 5 others got more hulls, 7 fewer, and one was no longer solved (#3130), so the rule stays as it is.
A chain of 42 linked parts (one of 153 random Thingi10K models) needs about 190 hulls and is refused with the default `MaxHulls` of 64.
Chain mail of 32 frames (90980) is refused for the same reason: it succeeds with `MaxHulls` 400 (331 hulls), but not with 256. A tank track of 48 links
(91013) is refused with 256 too. The overlap step looks at one pair at a time, and each cut of a link makes new overlaps with its other neighbours:
512 pieces still have about 80 overlapping pairs. Choosing the cut with the fewest overlaps over all neighbours did not solve it and lost 85152 (#3130).
Two wheels with spokes (178226, 702414) are refused for another reason: the search finds 67 and 104 hulls with a larger limit, where cuts by hand
suggest about 25 to 40 for the first. Cuts through the axis at fixed angles helped or hurt depending on the number of angles (#3130).

---

## 6. Pre-Registered Benchmark & Verdict Protocol

Full hypotheses and kill rules are frozen in issue [#3084](https://github.com/HarmenGrosseDeters/geometry3Sharp/issues/3084). Summary:

- **Strata (local Thingi10K, no meshes committed):** A (`<= 2k` tris, `n=50`), B (`2k–10k` tris, `n=50`), C (`10k–30k` tris, `n=20`, `60 s` cap), plus `n=10` convex controls.
- **Black-box baseline:** CoACD (MIT, pinned commit/tag) with `--preprocess off`, interleaved A/B at matched thread count.
- **Kill rules:** Any canary oracle failure, any non-clean `Success` output, any `2^k` or serial/parallel bit difference, any silent acceptance of non-clean input, any test `> 5 s` (`10 s` with `Slow`), `< 99%` clean watertight parts on `Success` outputs, median hull count `> 1.25x` CoACD at matched certified concavity, or median wall time `> 15 s` on `<= 10k` tris (`> 4x` CoACD).

---

## 7. Milestone-0 Cut-Cost Probe Results (Option 1C vs Option 1B Gate)

Command: `dotnet run --project benchmarks/ConvexDecompositionBenchmark -c Release -- --probe-partition` (1C) and `--probe-cut` (1B), Linux `net10.0` Release.

### Option 1C (`ExactMeshPartition([piece, halfBox])`) — FAIL (`Torus_12k = 7,316.8 ms > 3,000 ms`)

| Fixture | Tris | Cuts | Pieces | TotalCutMs | MedianCutMs | MaxCutMs | Clean | Fail | RelVolErr | HullMs | TotalHullVerts |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| `LBracket` | 28 | 15 | 16 | 363.1 | 9.8 | 216.4 | 16/16 | 0 | 4.81E-013 | 18.5 | 209 |
| `HollowOpenBox` | 32 | 15 | 16 | 354.5 | 8.3 | 162.0 | 16/16 | 0 | 3.97E-012 | 18.9 | 228 |
| `SlottedToaster` | 44 | 15 | 16 | 675.9 | 15.2 | 252.5 | 16/16 | 0 | 3.81E-012 | 31.0 | 260 |
| `Torus_2k` | 1920 | 15 | 16 | 3205.7 | 56.1 | 2391.2 | 16/16 | 0 | 1.95E-011 | 192.1 | 1429 |
| `Torus_12k` | 12000 | 15 | 16 | 7316.8 | 87.8 | 5787.2 | 16/16 | 0 | 1.10E-011 | 238.4 | 5103 |
| `NestedHollowSphere` | 12696 | 15 | 16 | 1295.5 | 61.6 | 251.5 | 16/16 | 0 | 4.81E-014 | 141.8 | 5020 |

Phase breakdown (`--probe-cut-detail`) isolated `policy_r2` as 85-95% of every slow cut (`Torus_12k` cut 0: `partMs=5800.4`, `policy_r2=5247`; `Torus_2k` cut 0: `partMs=2302.5`, `policy_r2=1969`). Escalated to Option 1B per pre-registered gate.

### Option 1B (`MeshConvexDecomposition.ExactPlaneCut`) — PASS (`Torus_12k = 1,246.4 ms <= 3,000 ms`)

| Fixture | Tris | Cuts | Pieces | TotalCutMs | MedianCutMs | MaxCutMs | Clean | Fail | RelVolErr | HullMs | TotalHullVerts |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| `LBracket` | 28 | 15 | 16 | 59.0 | 3.1 | 12.0 | 16/16 | 0 | 1.27E-016 | 14.1 | 193 |
| `HollowOpenBox` | 32 | 15 | 16 | 56.3 | 2.9 | 8.1 | 16/16 | 0 | 8.71E-016 | 13.0 | 206 |
| `SlottedToaster` | 44 | 15 | 16 | 107.9 | 5.5 | 21.3 | 16/16 | 0 | 2.28E-016 | 20.4 | 229 |
| `Torus_2k` | 1920 | 15 | 16 | 629.7 | 25.4 | 261.9 | 16/16 | 0 | 1.49E-015 | 171.3 | 1361 |
| `Torus_12k` | 12000 | 15 | 16 | 1246.4 | 32.7 | 643.1 | 16/16 | 0 | 8.47E-015 | 400.4 | 4957 |
| `NestedHollowSphere` | 12696 | 15 | 16 | 953.4 | 55.7 | 150.7 | 16/16 | 0 | 4.82E-014 | 393.1 | 5019 |

Option 1B delivers 5.1x-6.3x faster cutting on the CAD and torus fixtures, 96/96 clean parts, 0 failures, and machine-epsilon volume conservation (`1.27E-16` to `4.82E-14`).
