# Cone relaxation: the sources, read (2026-12-15)

Research only; no repository change, no GPL code. Question from the owner: were the physics papers behind the cone-placement hypothesis (H-cones, `docs/research/QUAD_CONES_INTEGER_SEAMS_2026-12.md` sections 5 and 9) read? They were not, before today. This note records what was read now, and what was not.

## Status of every source

"Read in full" = the whole PDF as raw text, appendices included. "Partly (tool)" = no PDF; a summarizing fetch tool answered targeted questions. Its quotes are second-hand: check them against the PDF before use.

| Source | Status | What |
|---|---|---|
| Mermin 1979, Rev. Mod. Phys. 51, 591 | NOT READ | Paywalled. No open copy on a host this session can reach. |
| Vitelli, Lucks, Nelson 2006, "Crystallography on curved surfaces" (PNAS; arXiv cond-mat/0604203v1) | READ IN FULL | arXiv preprint: sections I to VII and appendices A to C. Not the PNAS typeset version. |
| Bowick, Nelson, Travesset, "Curvature-induced defect unbinding in toroidal geometries" | READ IN FULL | That title is PRE 69, 041102 (2004), arXiv cond-mat/0309709, not 2000: sections I to V and the appendix. |
| Bowick, Nelson, Travesset 2000, "Interacting topological defects on frozen topographies" (PRB 62, 8738; cond-mat/9911379) | READ IN FULL | This is the 2000 paper by these authors: sections 1 to 8 and appendices A to C. |
| Tóth, Denniston, Yeomans 2002, PRL 88, 105504 (cond-mat/0201378) | READ IN FULL | All 4 pages. |
| Pismen (defect dynamics) | NOT READ | Not fetched. |
| Vafa, Bowick, Shraiman, Marchetti (Soft Matter 2021, arXiv 2011.01981) | NOT READ | Title and abstract only: active monolayers on flat substrates. Not relevant, so replaced by the two rows below. |
| Vitelli, Turner 2004, "Anomalous coupling between topological defects and curvature" (PRL 93; cond-mat/0406329) | READ IN FULL | All 5 pages. Replaces Vafa et al. |
| Vitelli, Nelson 2006, "Nematic textures in spherical shells" (PRE 74; cond-mat/0604293) | READ IN FULL | Sections I to V and appendices A to C. Replaces Vafa et al. |
| Ben-Chen, Gotsman, Bunin 2008 (CGF 27(2)) | NOT READ | Abstract only. The author and publisher hosts are blocked in this session. |
| "Optimal cone singularities for conformal flattening" 2018 | PARTLY (tool) | The authors are Soliman, **Slepčev, Crane** (TOG 37(4)), not those in the brief. The tool covered sections 3 to 9 (the first 100k of 120k characters). |
| Crane, Desbrun, Schröder 2010, "Trivial connections" | READ IN FULL | Sections 1 to 5 and appendix A. |
| Knöppel, Crane, Pinkall, Schröder 2013 | READ IN FULL | Sections 1 to 8 and appendices A to D. |
| Bommes, Zimmer, Kobbelt 2009, MIQ | PARTLY (tool) | The RWTH host is blocked. The tool answered on sections 2, 4.1 and 4.2, 5.3 and 7. |
| Ray et al., "N-symmetry direction field design" | PARTLY (tool) | This is Ray, Vallet, Li, Lévy, TOG 27(2), **2008**. The 2006 Ray paper is "Periodic global parameterization". The tool answered on sections 1, 4.1, 4.3, 5.1 and 5.2. |
| Liu 2026, arXiv:2611.39518 | READ IN FULL | v3 (13 Dec 2026), plus the Thingi10K paragraph of v1, section 5. |
| Zhu 2026, arXiv:2608.01444 | READ IN FULL | v1: sections 1 to 6 and the references. |

## Per source

**Vitelli, Lucks, Nelson 2006.**
- *Method:* the elastic energy of a 2D **crystal** on a frozen Gaussian bump, F = (1/2Y)∫(Δχ)², with Δ²χ/Y = S − G (eq. 5; S is the defect density, G the Gaussian curvature). A defect feels the geometric potential ζ through V, where ΔV = G (eq. 9). It is a non-local, Gauss-law function of the curvature. Dislocations unbind above a critical aspect ratio, eq. 17.
- *Assumptions:* small aspect ratio α (a perturbative treatment), plane topology, a smooth substrate, a lattice constant much smaller than the bump.
- *What transfers:*
  - The source term is "defect density minus Gaussian curvature".
  - Charges respond to the curvature integrated inside a radius, not to the local value. So curvature concentrated on crease lines is a legitimate source (a line charge).
  - A dipole (dislocation) is pulled toward the zero-curvature circle (section IV).
- *What does not transfer:* the biharmonic (crystal, Young's modulus) interaction belongs to translational order. A cross field is orientational order, which is Laplacian (see BNT 2000). The crystal results fit our **position field** better: our "dislocations" are its disclination dipoles. Glide suppression and vacancies have no counterpart.

**Bowick, Nelson, Travesset 2000 (BNT00).**
- *Method:* E = K₀∫∫(K−s)Δ⁻²(K−s) + K_A∫∫(K−s)Δ⁻¹(K−s) + N·E_core (eq. 11). The K_A term, a single inverse Laplacian, "is the dominant term for hexatic membranes". Charges sum to 6χ (Σqᵢ = 12 on the sphere). The zero-temperature ground state comes from the competition between core energy and screening (section 3.1). With small core energy, defects proliferate into finite grain boundaries ("scars") of about R/a dislocations each (sections 5.1 to 5.3).
- *Assumptions:* a sphere (constant K) for every quantitative result, continuum elasticity, and no particle-level detail.
- *What transfers:*
  - The K_A form is the energy of a p-fold orientational field with defects. That is our case, with p = 4.
  - The core energy is the knob that sets the cone count.
  - The scar result predicts that a fine lattice (R/a large) on a curved surface prefers extra dislocations to pure disclinations. This is consistent with `PositionField` adding 75 to 133 irregular vertices against 8 cones on genus 0. For a crystal that is the low-energy state, not a bug. A quad mesher must impose a high core energy to refuse it.
- *What does not transfer:* the sphere's constant curvature. Its ground states (icosahedra, buttons) have no analogue on CAD parts.

**Bowick, Nelson, Travesset 2004 (BNT04, torus).**
- *Method:* the hexatic energy (eq. 4) with the torus Green's function. Defects interact through Q and with the curvature through L (eq. 30). A ± pair pulled apart onto the outer (K > 0) and inner (K < 0) walls lowers the energy if the curvature gain beats the pair cost plus 2E_c. For p-fold order, eq. 50:

  E = −(2π/p)·K_A·ln((r+1)/(r−1)) + (2π/p²)·K_A·ln(R₂/a₀) + 2E_c.

  The gain is linear in the charge and the cost quadratic. So **lower charges (p = 4 against p = 6) unbind more easily**, and fat tori always carry defects.
- *Rule used in the numerics:* defects closer than the particle spacing a_P either may not approach, or "merge into a single defect with total charge the sum" (section IV.A).
- *What transfers:*
  - The capacitor picture (section II): positive and negative curvature on two nearby lines pull a ± pair apart.
  - The merge-below-core-radius rule.
  - Eq. 50 with p = 4, which gives the unbinding criterion for ±1/4 cones.
- *What does not transfer:* the smooth torus. Its ln((r+1)/(r−1)) gain comes from the global curvature distribution of a torus. For a rim it has to be recomputed: it is a 1D capacitor of width t.

**Vitelli, Turner 2004.** Vector (liquid-crystal) energy with a spin connection (eq. 4); a defect's geometric potential is E = K·q·(1 − q/4π)·V(u), with D_αD^αV = G (eq. 6), and V equals the **conformal factor** ω of the surface. Transfers: the physics potential is the log scale u of flattening (Soliman, Liu eq. 2); for q = ±π/2 the factors are 7/8 (+) and 9/8 (−), so cones go to curvature of their own sign, slightly asymmetrically. Assumes a plane flat at infinity and a core small against the curvature radius (footnotes 19 and 21); the second fails at a rim narrower than an edge.

**Vitelli, Nelson 2006 (shells).** Coulomb-gas form F = (K/2)∫∫ n Γ n, n = s − G, Γ = −Δ⁻¹ (eqs. 32 and 33); pair energy −(πK/2p²)·nᵢnⱼ·ln(1 − cos β) plus Σqᵢ²E_c (eq. A30). Tetratic order (p = 4) has 8 defects on a twisted cube (appendix C), matching our sphere test; energy ∝ q² favours ±1/4 over ±1/2 cones. The shell escape into 3D (section IV) does not transfer: our field lives on the boundary of a solid, not inside a film.

**Tóth, Denniston, Yeomans 2002.** A ±1/2 nematic pair in flat bulk: relaxational dynamics give dD/dt = μ₀/ln(D/R_c) and a meeting point halfway; back-flow speeds up the +1/2 defect by about 100 %. Only the statics transfer (attraction about 1/D, core R_c as cutoff, annihilation as the end of descent). Hydrodynamics and the trajectory do not: a cone search needs the energy only.

**Crane, Desbrun, Schröder 2010.**
- *Method:* min ‖x‖² (cotangent-weighted) subject to Ax = −b. Here b = K − 2πk around dual cells and generators, and k is the prescribed index (in units of 1/N). Solvable iff Σk = χ (appendix A). Singularities are inputs: "placed by hand or determined by an automatic method".
- *Transfers:* for a fixed cone set this is the exact energy of the best field. Its contractible part is the BNT K_A energy (qz − K)ᵀL⁺(qz − K), one Laplacian solve (my derivation, not stated in either paper). So "relax charges in a Coulomb energy with curvature background" **is** "minimize the trivial-connection energy over cone sets".
- *Assumptions:* any mesh (intrinsic). Negative cotangents are clamped.

**Knöppel et al. 2013.**
- *Method:* the smoothest n-vector field as the smallest eigenvector (eq. 15). Singularities emerge from it, and their count is "small (though not necessarily minimal)". The Dirichlet energy of a unit field blows up under refinement near singularities (Fig. 4). The parameter s biases cones toward high or low K.
- *Discrete connection:* **intrinsic**. Vertex angles are rescaled to sum to 2π (eqs. 11 and 12). Face index by eq. 19. The discrete Poincaré-Hopf theorem holds on an "n-smooth" mesh, |κ_t| < π/n per face (appendix B).
- *Transfers:* everything. It is the field the library implements.
- *Caution:* our `CrossField` builds its transport from edges projected onto vertex tangent planes (`mesh_ops/CrossField.cs` 268-287), not from Knöppel's rescaled angles. Its face index sums to χ only if every face's wrapped holonomy (`Wrap(sr)`, line 450) equals that face's true curvature. Finding 3 below.

**Soliman, Slepčev, Crane 2018 (tool).** Minimize ∫u² + λ‖μ‖ subject to Δu = K − μ (L² Hencky, because the Dirichlet energy is infinite at cones and mesh-dependent), solved convexly through a pre-dual with |φ| ≤ λ. Cones are the support of μ, clusters merged at their Fréchet mean, λ ≈ 1/2 per area. Limits: "cannot produce optimal quantized configurations"; a cone at every vertex on convex closed shapes. Transfers: the energy and λ as a core energy. Does not transfer: quantization to ±π/2, exactly our need.

**MIQ 2009 (tool).** E_smooth = Σ(θᵢ + κᵢⱼ + (π/2)pᵢⱼ − θⱼ)² (eq. 1), index I = I₀ + Σp/4, greedy rounding of the period jumps (smallest error first); singularities emerge from p. An optional local search moves a singularity to a neighbour vertex (section 4.2); section 5.3 relocates cones at "heavy computational cost". Transfers: the move "change p along a dual path", which keeps Σ = χ.

**Ray, Vallet, Li, Lévy 2008 (tool).** User-prescribed indices, period jumps by "zipping" (section 4). It neither moves nor cancels singularities, and at borders cannot exclude unwanted ones. Nothing beyond Crane 2010 transfers.

**Liu 2026 (v3).**
- *Method:* the edge discrepancy r(p, α) = −CBᵀu − Dγ + h (eq. 2). Here (BCBᵀ)u = qz − K (the conformal log scale), γ is the angle correction (swirl), and h is the harmonic handle residual. Score (eq. 5): ‖u‖²_M, ‖γ‖²_M, ‖h‖², a smoothing term ‖ω‖², and w_C‖z‖₁. Moves are integer edits of p, which keep Σz = 4χ (eq. 1): single edges, paths (they move a cone, **cancel a dipole**, or absorb a cone at a boundary), and coupled clusters. The scale gradient telescopes along a path, so a path's cost needs only its endpoints. A setup diffusion "cancels local curvature noise and closely spaced opposite-index dipoles" before weights are set.
- *Results:* 214 of 278 valid RSP maps (v3). **The "3 of 50 raw Thingi10K" figure is in v1 (section 5) only.** v3 keeps one raw Thingi example (Fig. 7c: two sliver flips). Our research note should cite v1 for it.
- *Limitations:* a low score does not guarantee a flip-free map; the search finds local minima; the model is conformal only.
- *Transfers:* almost the whole "cone relaxation" machinery, already engineered. Unit cones, the move set, factorization reuse.
- *Does not transfer as is:* the test corpus is clean (QuadWild). The open-boundary handling uses one scale per loop.

**Zhu 2026.**
- *Results:* a signature (cone orders mᵢ, holonomy ρ) is realizable iff a stratum of primitive (4/d)-differentials is non-empty (Theorem 3.6). Exactly five families fail (Theorem 3.10). With any odd mᵢ (any ±1/4 cone), ρ is irrelevant (Corollary 3.5). Then the only failure is the torus with exactly one 3π/2 and one 5π/2 cone. Feature curves: section 6.1.
- *Assumptions:* closed surfaces. Realizability allows **refinement** of the triangulation (Lemma 2.4). Existence at fixed connectivity is open problem 4.
- *Transfers:* the design note's claim (topology does not obstruct the 114) holds, but only up to refinement. That is exactly the gap for one-triangle-wide rims.

## Three findings

1. **Physics cone relaxation is not a new method.** For orientational order with one Frank constant, the physics energy (BNT00 eq. 11, K_A term; BNT04 eq. 4; VN06 eq. 33) is the trivial-connection energy of Crane 2010 for a given cone set. Searching charges against it is what MIQ (local moves), Liu 2026 (paths and clusters) and Soliman 2018 (convex relaxation) already do. The physics adds three things:
   - a core energy E_c, which sets the cone count (Liu's w_C, Soliman's λ);
   - a core radius a₀ with a merge rule (BNT04);
   - an unbinding criterion for when a ± pair pays off (BNT04 eq. 50, VLN06 eq. 17).
2. **Physics predicts dipoles at curved rims.** A straight crease of a developable sheet carries no Gaussian curvature, so it should hold no defects. A curved rim of a plate of thickness t carries total curvature of opposite sign on its convex and concave creases (for a circular rim, +2π and −2π over the two creases; vertex defects ±2π/N). That is the BNT04 capacitor at separation t. By eq. 50 with p = 4, a ±1/4 pair costs (π/8)K_A·ln(t/a₀) + 2E_c. With t ≤ a₀ ≈ h the log term is ≤ 0, so any curvature gain unbinds pairs: dipoles at separation about t, at creases. That matches section 8.1 (86 % dipoles, 64 % at creases), and AlignCreases cannot remove them (8.2). These are not defects that relaxation can move. They are curvature the grid cannot resolve. The physics remedy is to merge pairs below the core radius, so that the conformal factor carries the rim curvature.
3. **Part of "index sum ≠ χ" may be the connection, not the field.** Knöppel's Poincaré-Hopf holds with an intrinsic connection on n-smooth faces. Our extrinsic projected transport can misreport a face's holonomy wherever the vertex tangent plane is ill-defined: the knife-edge rims of walls thinner than an edge. This agrees with the blind cross-check ("artefact plausible but unmeasured"). Untested.

## A concrete "cone relaxation" for our field

- **State.** Integer matchings p on interior dual edges, starting from the `CrossField` matching (the face field of S1 in the design note). Cones z = (K + Bt)/q + Bp, in quarter units. Never edit z directly: for every integer p, Σz = 4χ is an identity (Liu eq. 1, MIQ 4.1). This is what fixes the sum. It requires a starting field whose sum is already χ (finding 3: repair the connection first). Generator holonomies stay as they are; by Zhu Corollary 3.5 they cannot obstruct once a ±1/4 cone exists (up to refinement).
- **Energy.** E(p) = w_A‖u‖²_M + w_H‖h‖² + E_c‖z‖₁, with (BCBᵀ)u = qz − K (one sparse Cholesky, factored once). Use L² Hencky rather than Dirichlet, which is mesh-dependent (Knöppel Fig. 4, Soliman). Leave out the swirl term γ: there is no target field beyond smoothness. Set E_c high (a quad mesher refuses scars, BNT00). Pre-registered: E_c equals the self-cost of one cone, from the diagonal of L⁺ at the median vertex.
- **Forces.** Moving a unit cone along a dual path changes the scale term by its endpoint potentials. The gradient telescopes (Liu section 4.2), so the force on a cone is −q∇u. One back-substitution per accepted move updates u.
- **Annihilation rule.** An opposite pair whose geodesic distance is below r_c = target quad edge h (not mesh edge) merges by +1 or −1 edits of p along the shortest dual path (BNT04 merge; Liu's dipole-cancellation path). Any other pair is removed only if ΔE < 0.
- **Termination.** Accept strictly decreasing moves only. The state space is finite, so the search ends. Cap at 512 moves (Liu B_max). Ties go to the lower vertex id, for determinism.
- **Weakest assumption.** Removing a rim dipole (separation < h) leaves curvature that the conformal scale can absorb without flips across a strip one triangle wide. The physics gives energy, not injectivity (Liu: "a low score does not guarantee a flip-free parameterization"), and Zhu's existence result needs refinement.

**One-day test.** Counters only, no seamless solve; on the frozen 163 failures and 687 closed controls of the section 8.1 census.

(a) Connection check:
- Per face, compute Knöppel's intrinsic κ_t (rescaled angles, Knöppel eq. 11).
- Compare it with `Wrap(sr)` of `CrossField` and count faces that differ by more than π.
- Prediction: models with index sum ≠ χ have at least one such face, and models with sum = χ have none.
- Kill finding 3 if fewer than half of the violating models have such a face.

(b) Capacitor check:
- At crease vertices, bin dipole density by the curvature integrated along the crease over one target edge.
- Prediction: dipoles where that curvature reaches π/2 or more, almost none on straight creases.
- Kill finding 2 if the density at straight creases (|K| below 0.05 rad per edge) is at least 2/3 of the density at curved ones.

(c) Merge step:
- Apply only the merge rule, r_c = h.
- Report the cones that remain against max(4|χ|, 8), and the median ratio on failures against controls.
- No threshold: (c) sizes the problem for stage 1 of the research note.

Fetched from arXiv (the IDs in the table) and cs.cmu.edu/~kmcrane (Crane 2010, Knöppel 2013); the tool rows from math.cmu.edu (Soliman), graphics.rwth-aachen.de (MIQ) and scispace.com (Ray).
