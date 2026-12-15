# Geotechnics and groundwater oracles for the lignite demo

> **NOT CERTIFIED.** The solvers in `demos/LigniteDesktop/MineWater.cs` (`DarcyGroundwater`, `SlopeStability3D`) are demo estimates. This note
> defines how they are checked against references. It does not make them fit for a mining-authority proof (see `SLOPE_STABILITY_NRW.md`).

## 1. Pre-registration (written before the oracle tests were run)

Each oracle has a reference, a tolerance fixed here, and a kill rule: a failed oracle is a defect of the solver (or of the oracle, which then needs a
cause understood and a note here), never a reason to widen the tolerance silently. Tolerances may only change in a later commit that records the cause.

| ID | Case | Reference | Compared quantity | Tolerance |
|---|---|---|---|---|
| O1 | Steady radial flow to a well, confined aquifer, circular outer Dirichlet boundary, inner Dirichlet ring, mesh with log-spaced rings | Thiem: Q = 2 pi T (h_R - h_w) / ln(R / r_w) | well flux Q; head at 5 interior radii | Q within 1.5 %; head within 1 % of the total drawdown |
| O2 | Transient radial flow, constant pumping rate Q at the inner ring, confined aquifer | Theis: s = Q / (4 pi T) W(u) | drawdown at 3 radii, 3 late times | 5 % of s, but not tighter than 0.5 % of the well drawdown scale |
| O3 | Infinite slope, planar base, c and phi, water table parallel to the surface | FS = (c + (gamma z cos^2 b - u) tan phi) / (gamma z sin b cos b), u = gamma_w z_w cos^2 b | Hovland, Bishop, Janbu (f0 = 1 for a planar base) | 1e-4 relative |
| O4 | Undrained (phi = 0) circular slip surface, homogeneous slope, moment equilibrium | FS = c R L / sum(W x_arm), the sum by fine quadrature independent of the solver | Bishop and Hovland 3D columns, plan strip of constant width | 1 % (column discretisation) |
| O5 | Vertical cut in a phi = 0 clay, plane-strain-like box | stability number N = gamma H / c = 3.83 at FS = 1 (Pastor 1978 / Chen limit analysis range 3.77-3.83), so FS = 3.83 c / (gamma H) | `EvaluateFemSsr` StrengthReductionFactor | characterisation only: band 0.6x to 1.6x of the reference; the measured ratio is reported |

Weakest points, named up front:
- O1/O2 test the 3D P1 solver on a mesh the test builds, not on the meshes `SolveDarcyForTerrain` generates from terrain. The terrain mesh quality is not covered.
- O4 checks the moment form on one circle, not the search for the critical surface.
- O5 is a band, because `EvaluateFemSsr` is a secant-modulus scheme with P1 tets (volumetric locking is expected), not a full elasto-plastic SSR.
- No reference here is an independent code. MODFLOW as a black box on runners is prepared in section 3 and needs an owner decision (CI edit).

Amendment (same PR, before any result was judged): O6 (hydrostatic pore pressure) is dropped because the head-to-pressure conversion is a private lambda of
`EvaluateCriticalSlopeForTerrain`, so it cannot be tested without a refactor. C1 (section 3) tolerance is fixed: |dh| <= 3 % of the MODFLOW drawdown at every node with r >= 200 m.

## 2. Results (`MineGeotechOracleTests`, net10.0)

| ID | Result |
|---|---|
| O1 Thiem | pass at the registered tolerance (flux and heads) |
| O2 Theis | pass at 5 % (6 h, 12 h, 24 h; three radii) |
| O3 infinite slope | pass at 1e-4 for Hovland, Bishop and Janbu, dry and with parallel seepage, c = 0 and c > 0 |
| O4 phi = 0 circle | pass within 1 % |
| O5 vertical cut | **FEM SSR = 1.29 (24 x 8 cells) and 1.27 (48 x 16) against a reference of 1.92: 0.66-0.68 x**, inside the 0.6-1.6 band but systematically low (conservative) and independent of the mesh |

Hand mutants (each killed): Bishop ignoring pore pressure (O3), transient storage x 1.3 (O2), plan area instead of base area in the columns (O3, O4).

**Finding on O5, cause understood:** `EvaluateFemSsr` declares failure when 22 % of the tets have yielded or the largest displacement exceeds 1.25 % of the model
height. These are fixed fractions, so the factor does not converge to the limit-state value when the mesh is refined (0.675 to 0.660). It is a conservative index,
about one third below the limit-analysis value for this case, not a strength reduction factor in the usual sense. Not changed here: a different failure
criterion (non-convergence of an elasto-plastic solve) is a model change and an owner/coordinator decision. The UI should call the number an index until then.


## 3. MODFLOW 6 black-box comparison (prepared, not enabled)

`tools/groundwater_oracle/` holds a FloPy script that builds the O1/O2-like confined radial case and a two-layer case with one pumping well in
MODFLOW 6 (USGS, public domain), reads the heads, and compares them with a JSON export from our solver
(`G3_GW_EXPORT_DIR`, written by `GroundwaterOracleExport`). The workflow that downloads MODFLOW (`flopy.utils.get_modflow`) and runs it is a new CI
workflow and is owner-only: the draft is `tools/groundwater_oracle/modflow-oracle.workflow.draft.yml` (outside `.github/workflows`, so it does not run).
Case C1 is steady, confined, square domain with a central well and constant-head rim, MODFLOW cell centres on our mesh nodes; the draft script has not been run (the MODFLOW download is blocked in the cloud session). MODFLOW runs on GitHub runners only, as a black box, and no MODFLOW source is read or ported.
