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
| O6 | Hydrostatic head with a Darcy solve (no flow) | u = gamma_w (h - z) | nodal pore pressure used for the coupling | 1e-6 kPa |

Weakest points, named up front:
- O1/O2 test the 3D P1 solver on a mesh the test builds, not on the meshes `SolveDarcyForTerrain` generates from terrain. The terrain mesh quality is not covered.
- O4 checks the moment form on one circle, not the search for the critical surface.
- O5 is a band, because `EvaluateFemSsr` is a secant-modulus scheme with P1 tets (volumetric locking is expected), not a full elasto-plastic SSR.
- No reference here is an independent code. MODFLOW as a black box on runners is prepared in section 3 and needs an owner decision (CI edit).

## 2. Results

See the test class `MineGeotechOracleTests` and the table in the PR. Measured values are logged by the tests that characterise (O5).

## 3. MODFLOW 6 black-box comparison (prepared, not enabled)

`tools/groundwater_oracle/` holds a FloPy script that builds the O1/O2-like confined radial case and a two-layer case with one pumping well in
MODFLOW 6 (USGS, public domain), reads the heads, and compares them with a JSON export from our solver
(`G3_GW_EXPORT_DIR`, written by `GroundwaterOracleExport`). The workflow that downloads MODFLOW (`flopy.utils.get_modflow`) and runs it is a new CI
workflow and is owner-only: the draft is `tools/groundwater_oracle/modflow-oracle.workflow.draft.yml` (outside `.github/workflows`, so it does not run).
MODFLOW runs on GitHub runners only, as a black box, and no MODFLOW source is read or ported.
