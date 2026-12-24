# Robust medial axis pruning on noisy meshes (literature study)

Status: literature only (2026-12-12, research track 3 of [the open-work plan](https://github.com/HarmenGrosseDeters/geometry3Sharp/blob/0771d22c91c80a82c1bb369d8b9a28dbaf85cfb5/docs/plans/open-work-plan-2026-12-12.md)). No code, no runs. Claims marked *hypothesis* are untested; links not marked "checked" were cited from memory of the papers and need a check before they are quoted elsewhere.

## Question

Which pruning rule keeps the branches that carry shape and drops the branches that noise creates, without a hand-tuned threshold? The library has no medial axis operation. The stakes are the same as in [the certified feature size study](CERTIFIED_MEDIAL_AXIS_STUDY.md): the ordinary medial axis has branches arbitrarily close to a crease, so every consumer (thickness, skeleton, defillet, wrap offsets) needs a filtered axis.

## Result in one paragraph

A rule with no parameter at all does not exist: the medial axis is unstable, so some scale must say what counts as noise (the prior art below all has one). What can go is the *hand-tuned* part. The scale can be the input's own noise bound (rounding, tessellation error, scan error), a quantity the caller or the mesh already knows, and the rule can be stated in scale-free terms that make the one remaining number a tolerance, not a shape parameter. The most promising rule from this survey is to judge a branch by the **depth it carries** (carried volume divided by the surface area its contacts reach), a flow-style quantity, not by its length or its angle. It is a hypothesis; the Z3 plan below is how to attack it cheaply before any C#.

## Prior art by field

**Medial axis filters (shape analysis).** The standard family prunes by a local measure on each axis point and has one threshold each:

- λ-medial axis: keep centers whose nearest contacts have a smallest enclosing ball of radius at least λ; stable under Hausdorff perturbation of the input. [Chazal and Lieutier](https://geometrica.saclay.inria.fr/team/Fred.Chazal/papers/cl-lma-05/mlambda.pdf) (checked, already cited in the certified study).
- θ-medial axis / angle filter (Attali and Montanvert): keep centers whose contact vectors span an angle of at least θ. Cheap, but a long thin rib has a small angle everywhere, and a fillet's branch has a large angle.
- Erosion thickness (Yushkevich et al.; extended by Ju et al., [Ju's paper](https://www.cs.wustl.edu/~taoju/research/et.pdf), found in search): a measure of how much of the shape a point's removal erodes, closer to the volume idea below than λ or θ is.
- Scale axis transform (Giesen, Miklos, Pauly, Wormser; [Miklos et al. 2010](https://www.cs.princeton.edu/courses/archive/spring11/cos598A/pdfs/Miklos10.pdf), found in search): multiplicatively grow all balls by s, take the union, then shrink; topology-stable, one scale s, and it removes noise branches proportional to the local radius (scale-free in the sense that thick regions tolerate more noise).
- Q-MAT (Li, Wang et al. 2015, from memory): simplify the medial mesh by quadric error against the input surface; the stopping rule is an error budget, not a branch rule.
- Skeletonisation scale-spaces ([2025 preprint](https://arxiv.org/pdf/2503.03450), found in search, not read): derive pruning from PDE-style flow on the skeleton, with a continuous scale parameter. Worth reading first when this track goes on.

**Persistent homology.** The distance function of a shape has critical points whose persistence is stable under perturbation (Cohen-Steiner, Edelsbrunner and Harer stability theorem; critical points and weak feature size, [Chazal, Cohen-Steiner, Lieutier](https://geometrica.saclay.inria.fr/team/Fred.Chazal/papers/ccsl-stcse-09/ccsl-stcse-09.pdf), checked). Applied to the radius function along the skeleton tree (a merge tree), the persistence of a leaf is how much the radius must fall before the branch joins a larger one. That gives a ranking whose stability is a theorem: a perturbation of size ε moves every persistence by at most ε. The threshold is then "persistence at most ε", with ε the input's noise bound, which is exactly the threshold-from-the-data idea above. Weakness: persistence of the radius function ignores how much shape the branch carries (a long constant-radius rib has zero persistence).

**Neuron tracing and vessel analysis.** The TREES toolbox (Cuntz et al.) and morphology pipelines prune and reconnect traced trees with minimum-cost-of-wiring rules and branch-order statistics (from memory). Vessel scale-space filters (Frangi et al. 1998) respond to a tube at a scale chosen from the Hessian eigenvalues, so a branch is judged at its own radius; a thin spur is a response at a small scale only and is suppressed when its scale-normalized response is below the noise level. Transferable idea: judge a branch at its own scale, with a noise floor from the data.

**Physarum and leaf venation.** In the Tero et al. model ([Science 2010](https://pubmed.ncbi.nlm.nih.gov/20093467/), checked) conductivity of each tube grows with the flux through it and decays otherwise; the network keeps tubes that carry flow and the rest wither. Venation models (Runions et al., Bohn and Magnasco) do the same with sources and sinks. Transferable idea: define a flow on the skeleton from a physically meaningful source distribution (each surface element a source) and prune by flux, with no length or angle in the rule.

**River networks.** Drainage area (total upstream area) and Strahler/Shreve order are the classic scale-free branch rankings, and extraction of a channel network needs a drainage-area threshold chosen from a scaling law (the Horton ratios, Hack's law). Transferable idea: accumulate a quantity from the leaves to the root; the branch's accumulated value, not its length, is its importance. Hack's law suggests the right threshold scales as a power of the local radius, which matches the scale axis transform's multiplicative view.

**Grassfire with curvature flow.** Curve shortening or mean-curvature flow smooths noise before the grassfire, so noise branches never form; this moves the threshold into the flow time and changes the shape (shrinks, rounds creases), which is a poor fit for a CAD-style library with exact creases. Park.

**Robotics Voronoi clearance.** Generalized Voronoi graphs for motion planning prune by clearance (distance to obstacles) and keep every branch that is a usable corridor. The relevant lesson: when the consumer is a path, the threshold is the vehicle's radius, a physical number. Transferable idea: name the consumer's tolerance as the scale.

## Candidate rule: carried depth (hypothesis)

For a skeleton branch b, let A(b) be the area of surface reached by the contacts of its points (its footprint on the input), and V(b) the volume of the union of its medial balls that no other branch claims (its Voronoi share of the solid, the quantity drainage area plays in river networks). Define the carried depth d(b) = V(b) / A(b). It is the mean half-thickness the branch represents, in length units, so it is comparable with the noise bound δ without a second parameter.

- A bump of height at most δ on a wall: its branch carries a sliver of volume over its footprint, so d(b) is at most about δ/2 (checked by hand for a triangular bump only).
- A rib of thickness at least 3δ: its branch carries half-thickness at least 1.5δ, and d(b) is at least 1.5δ by the same hand calculation.

So prune when d(b) ≤ δ separates the two with a factor 3 gap on these two shapes. Where the rule is unlike its relatives: λ prunes by the radius of the contact ball (a fillet's branch carries a large ball but little volume), θ by an angle (blind to size), length by neither. Where it is like them: erosion thickness and Q-MAT's volume error. Risks to test, not claims: (1) V and A need a clean partition of the solid among branches, which is itself ill defined near junctions; (2) a branch that sits on a plate's edge carries small depth and is a genuine feature at the plate scale (the pruning must be applied bottom-up, from the leaves, as for Strahler pruning, so a branch carrying pruned children is judged on the total it carries); (3) δ is still one number, now a measured noise bound.

## Z3 plan: check a rule on local configurations

Goal: find a configuration where the rule contradicts its own specification (bump of height at most δ pruned, rib at least 3δ kept), and turn each counterexample into a procedural test fixture, in the style of `tools/Z3Pilot/` (see that folder's README).

1. Fix a planar family with closed-form bisectors, so the problem stays in quantifier-free nonlinear real arithmetic (QF_NRA, Z3's nlsat): a wall with a triangular bump (height h, base width w, apex offset a), a wall with a rectangular rib (thickness t, length L), and a fillet (radius ρ, angle φ) as the keep case. Branch geometry (bisector segments, contact feet, ball radii) is rational in the parameters for polygons.
2. Encode the rule as formulas over the family: footprint length and carried area from the closed forms, d(b) ≤ δ as a polynomial inequality.
3. Ask for a counterexample with free parameters: `h ≤ δ ∧ ¬prune` (a bump kept) and `t ≥ 3δ ∧ prune` (a rib lost), plus a third query with the scale: all lengths multiplied by 2^k must give the same answer (the 2^k invariance rule of CLAUDE.md; this is also the place to look for frame-dependent ties, the side idea of #2628).
4. A `sat` answer gives exact rational parameters. Emit them as a dyadic fixture generator (a short C# procedural mesh helper) and use them as test cases; an `unsat` answer is a proof for the family only, which the note must say.
5. Limits: closed forms exist only for polygons in 2D and for prismatic extrusions in 3D; true 3D (cone, sphere contacts) needs a numeric SMT step or interval checks, so the Z3 result is a necessary check, not a proof of the 3D rule.

## Recommendation

1. Park a C# implementation. The library has no medial axis consumer that is blocked on it today (the only skeleton-like code is `MeshWallThickness` and two benchmarks).
2. If the track continues, spend the next small step on the Z3 plan above (a Python script, no library change), then read the skeletonisation scale-space preprint, then decide on a spike with a kill rule: carried-depth pruning must beat λ-medial axis at equal noise bound on a procedural noisy-offset corpus (count of spurious branches versus lost true branches), or stop.
3. State the scale as a measured noise bound, never a magic constant, in any later API.

Prior-art line (for the owner): scale axis, λ-medial axis, erosion thickness and Q-MAT are the published routes (each with one scale); persistence and flux/drainage rankings are the cross-discipline routes, with no published use of carried depth as the pruning criterion that I found in this short search, which is a weak negative (a compact search, not an exhaustive one).
