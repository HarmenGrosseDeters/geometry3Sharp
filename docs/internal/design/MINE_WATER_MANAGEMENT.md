# Mine water management for the lignite demo (Suempfung)

Status: stages 1 and 2 implemented 2026-12-12 (`demos/LigniteDesktop/MineWater.cs`, tests `MineWaterTests`). Owner decision 2026-12-12: stage 1 (pit water balance) and stage 2 (analytical well drawdown); a 2D Darcy grid (stage 3) is not built.

## 1. What is modelled

A plan (`MinePlan`, schema version 2) can carry a `water` section: wells, sump pumps, storms and aquifer values. `PlanEvaluator` runs the excavation as before and then evaluates the water on the end state of the terrain, with daily steps over `horizonDays` (default 365). The water never changes the excavation, so a plan with and without `water` has the same terrain fingerprint.

- **Wells (stage 2).** Each well has a position, a rate (m3/h) and a start day. The drawdown at a point is the sum of Theis drawdowns (`s = Q / (4 pi T) W(u)`, `u = r^2 S / (4 T t)`, `T = K b`) in list order, capped by the aquifer thickness. The 1 m line (`permitLineM`, the mining boundary of the RWE permits) is traced by marching squares on a grid and drawn on the terrain with the wells (overlay of the desktop app; the MCP tool `clear_water_overlay` removes it).
- **Pit balance (stage 1).** The pit is the set of 25 m cells that the run excavated or that lie at least `pitMinDepthM` below the plateau reference level (`DgmTileStore.ZRef`; an existing hole in the real terrain). Its geometry is the end state of the run, held constant over the horizon. Daily inflow is rain on the footprint (all rain stays in the pit, no evaporation; optional storms) plus seepage, `Q = 2 pi T h / ln(R / r_p)` (Thiem) with `h` the groundwater head above the pit floor minus the well drawdown at the pit centre, `R = 3000 h sqrt(K)` (Sichardt) and `r_p` the radius of the circle of equal area. So the wells reduce the seepage the sump has to lift (`seepageInM3` against `seepageWithoutWellsM3`). The water stands in the sump (the lowest cell); the level follows from the exact hypsometric curve of the pit cells; the pumps lift up to their summed capacity per day (a flat limit, no pump curve); above the rim the water overflows (counted).
- **Energy.** `E = rho g H V / eta` with `eta` 0.65 (assumed). Sump lift: rim level minus water level plus `sumpLossM`. Well lift: water table depth plus the drawdown at the well (own cone at 0.3 m and the others) plus `wellLossM`.
- **Use of the water.** Pumped water is split by shares: `ecoShare` (0.18, infiltration to wetlands), `processShare` (0.24, power plants and drinking water), the rest to the rivers. The shares are taken from the RWE figures below (96, 126 and 270 of about 520 Mio m3/yr). These three add up to 492, not 520, so the rest to the rivers is 58 % in the code against 52 % in the source.
- **Slope risk.** `slopeRiskIndex` is the residual groundwater head behind the slope at the end over the pit depth below the water table (0..1). A coarse indicator for pore pressure, not a stability calculation.

Deterministic: fixed order of every sum, daily fixed steps, no random numbers or clock, sorted arrays, a fixed bisection. `Math.Log` and `Math.Exp` appear in the well function; the same runtime gives the same bits, other platforms may differ in the last place.

## 2. Values: published and assumed

| Value | Source or status |
|---|---|
| Rhenish district pumping about 520 to 580 Mio m3/yr, 1,150 to 1,500 wells, 1,500 submersible pumps, risers up to 450 m, about 270 Mio m3/yr to rivers, ecological 70 to 96, process 126 | RWE, Wasserwirtschaft, <https://www.rwe.com/unsere-energie/konventionelle-energien-entdecken/braunkohle/braunkohle-gewinnung/wasserwirtschaft> (retrieved 2026-12-12; the page's table and text differ in places) |
| Hambach 292 Mio m3 and Inden 67 Mio m3 in 2021, 12 aquifers, kf about 1e-6 to 4e-3 m/s, recharge about 180 mm/yr, groundwater model: the Reviermodell (Modell 2022), run with the program GWDREI | RWE Power, Modellbericht 2022 (Anlage G), <https://www.uvp-verbund.de/documents-ige-ng/igc_nw/5dd0201e-25be-497e-84b2-ce90e8865929/Anlage_G_Modellbericht_2022.pdf> |
| Mining boundary at a 1 m groundwater drop; wells sunk 5 to 10 years ahead; first aquifer below the coal drained about 10 m below the mining level | RWE Power, FAQ Verlaengerung der wasserrechtlichen Erlaubnis Hambach 2020 to 2030 (same documents folder as above) |
| Theis well function and drawdown | Theis 1935, Trans. AGU 16; exponential integral series and continued fraction: Abramowitz and Stegun 5.1 |
| Thiem steady flow, Sichardt radius of influence | standard hydrogeology (Thiem 1906; Sichardt 1928); overview: GW-Project, Open Pits, <https://books.gw-project.org/hydrogeology-and-mineral-resource-development/chapter/open-pits/> |
| **Assumed, not published:** K 1e-4 m/s, thickness 100 m, storativity 1e-3, water table 10 m below the surface, rain 650 mm/yr, well rate 300 m3/h, pump capacity 800 m3/h, efficiency 0.65, losses 10 m (sump) and 20 m (well), pit minimum depth 40 m | model choices inside the published ranges; change them in the plan |

No GPL code was read; MODFLOW (USGS, public domain) and FEFLOW (commercial) were looked at as prior art only.

## 3. Limits

One confined layer, no boundaries (river, fault, Erftsprung), no aquitard leakage, constant pumping rates, no pump curves, no evaporation or runoff outside the pit, pit geometry fixed over the horizon, seepage in one lumped Thiem term. Real drawdown cones reach many kilometres through layered aquifers (district model: 12 aquifers, 4,000 km2); the cone here is that of one homogeneous layer. A 2D Darcy grid with recharge and a river boundary is the next stage if needed.
