# Slope Stability Requirements for Open-Pit Lignite Mines in North Rhine-Westphalia (NRW)

> **DISCLAIMER — NOT CERTIFIED:** The calculations in `LigniteDesktop` (`SlopeStability3D`, 3D column Limit Equilibrium and 3D FEM Strength Reduction) are **engineering demo estimates only** and are **NOT certified** under NRW mining law or DIN EN 1997-1. Do not use demo outputs for real mine design, permitting, or safety sign-off.

## 1. Regulatory Authority and Guidelines
- **Supervising mining authority**: **Bezirksregierung Arnsberg, Abteilung 6 (Bergbau und Energie in NRW)** under the German Federal Mining Act (*Bundesberggesetz*, § 69 BBergG) and the NRW Brown Coal Mining Ordinance (*Bergverordnung für Braunkohlenbergwerke*, BVOBr).
- **Primary technical directive**: *Richtlinie für Standsicherheitsuntersuchungen* (RfS) issued by Bezirksregierung Arnsberg, governing temporary working slopes (*Betriebsböschungen*), outer boundary slopes (*Randböschungen*), high dumps (*Hochkippen*), and permanent post-mining slopes and pit lakes (*Endböschungen* / *Restseen*).
- **Verification workflow**: Geotechnical proofs submitted in operating plans (*Betriebspläne*) undergo independent expert and authority cross-checking (four- to six-eye review).

## 2. Geotechnical Standards and Methods
- **DIN 4084** (*Baugrund – Geländebruchberechnungen*): standard slope stability methods including method of slices (Bishop, Janbu, Krey), non-circular slip mechanisms, and approved regional methods.
- **DIN 1054 / DIN EN 1997-1 (Eurocode 7, Limit State GEO-3)**: overall stability limit state (loss of overall stability / slope failure) evaluated with partial factors applied directly to characteristic shear strength parameters ($\tan \varphi'_k$, $c'_k$):
  $$\tan \varphi'_d = \frac{\tan \varphi'_k}{\gamma_\varphi}, \qquad c'_d = \frac{c'_k}{\gamma_c}$$

### Partial Safety Factors in Limit State GEO-3 (DIN 1054 / EC 7 National Annex)
| Design Situation | Code | $\gamma_\varphi = \gamma_c$ | Typical Application |
|---|---|---|---|
| Permanent | `BS-P` | `1.25` | Permanent final slopes (*Endböschungen*), long-term pit lake margins |
| Transient | `BS-T` | `1.15` | Active operating faces (*Betriebsböschungen*), staged dumps |
| Accidental | `BS-A` | `1.10` | Extreme groundwater surge, rapid drawdown, seismic loading |

Criterion: design stability utilization $\mu = \gamma_M / F_s \le 1.0$ (where $\gamma_M = \gamma_\varphi = \gamma_c$).

## 3. Groundwater and Hydro-Mechanical Load Cases
- Effective stress governs frictional shear strength: $\sigma' = \sigma - u$, so elevated pore-water pressure $u$ directly reduces available resistance.
- Required load cases in open-pit lignite mines:
  1. **Active dewatering operation**: lowered groundwater table and residual hydraulic gradients from deep filter well galleries (*Sümpfungsbrunnen*).
  2. **Maximum seepage / unpumped head**: high water levels and seepage emergence on open pit faces.
  3. **Post-mining lake rebound (*Grundwasserwiederanstieg*)**: transient rising pore pressures and changing lake water loads along reclaimed slopes.
  4. **Dynamic / seismic loading**: peak ground accelerations for permanent *Endböschungen* and reclaimed dumps where loose saturated sands/dumps may build excess pore pressures.

## 4. Mapping to `LigniteDesktop` (`SlopeStability3D`)
- **3D Limit Equilibrium on columns**: 3D ellipsoidal slip surfaces discretized into vertical columns reporting Hovland 3D, **Simplified Janbu 3D (with the empirical correction factor $f_0$ of Janbu 1973, b1 = 0.69 / 0.31 / 0.15 for c / c-phi / phi soil)**, Simplified Bishop 3D, and GEO-3 utilization $\mu$ under both **pumped Darcy groundwater head** and **unpumped regional head** to demonstrate $\Delta F_s$ due to dewatering.
- **3D FEM Strength Reduction (`SparseCholesky`, Boost-1.0)**: P1 tetrahedral linear-elastic / Mohr-Coulomb secant strength reduction factor (SSR) coupled with Darcy nodal pore pressures and seepage body forces ($-\nabla u$).
