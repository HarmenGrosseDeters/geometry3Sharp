# Lignite long-run trace and anomaly detectors

Status: tool, not a model. It observes the lignite demo's headless Auto Mode and reports odd behaviour; it changes nothing in the simulation. Code: `benchmarks/TerrainDigBenchmark` (`TraceData.cs`, `LigniteTrace.cs`, `AnomalyDetectors.cs`, `SelfTest.cs`).

## 1. What it does

`record --ui --hours H --trace [--trace-min 10]` runs the same headless Auto Mode as the UI (10 km region, frame step 1/60 s x time scale 40, sub-steps of at most 6 s, UI defaults for 3 excavators and 2 spreaders). Every simulated 10 minutes it reads the public state of each machine into `trace-machines.csv` (position, phase or state, the status tag the UI shows, down or blocked, volumes, buffer, shift count, fill room, mound, basin depth, track relief). Each cut goes to `trace-cuts.csv` with a fin count of the ground after it. `anomalies.csv` and `anomaly-report.md` list what the detectors found: detector, severity, machine, simulated hour, position, numbers. `selftest` runs the detectors on synthetic traces.

The recorder reads public properties only (`AutoMineCoordinator`, `SpreaderAgent`, `ConveyorSegment`, `DgmTileStore.SampleHeight`, `MassBalanceReport.Build`) and the `DigLogged` event. A run with `--trace` has the same cut, refusal and fall-back counts as the run without it.

## 2. Pre-registration: thresholds (fixed before a real run was judged)

All values are constants in `Thresholds` (`TraceData.cs`). Detector, rule, threshold:

| detector | fires when |
|---|---|
| no-fill-room | fill room in reach of a spreader bench (the estimator of `AutoMineCoordinator.DumpRoomM3`, own copy) below 300 000 m3 loose (critical below 50 000) |
| no-shift-progress | shift count unchanged for 12 h while at least 30 000 m3 loose were placed |
| dump-mound | ground at the discharge tip 10 m above the median of a 35 m ring round it |
| outside-basin | spreader stand less than 15 m below the highest ground within 400 m (16 directions) |
| shift-stripes | after a shift, ground minus planum along the bench track has sd above 3 m, or 3 or more deep gaps (below -8 m) between filled stretches (above -3 m) |
| buffer-full | buffer at or above 98 % for 3 samples (30 min) |
| belt-interlock-stop | an excavator stopped by the belt interlock for more than 15 % of the last 6 h |
| routing-imbalance | over 24 h a spreader's share of received overburden differs by more than 25 points from the share dug by its assigned excavators |
| cut-rate-collapse | cuts per hour over 6 h below 30 % of the earlier peak (from hour 12) |
| digging-stopped | no cut for 3 h (critical if an excavator was up and not blocked) |
| volume-collapse | exact volume mined per hour over 12 h below 30 % of the earlier peak (from hour 24); added after the 240 h run, because cut counts burst and flagged 11 times while the daily volume only fell from 308 to 187 thousand m3 over 10 days |
| refusal-rate | more than 25 % of the cuts of 6 h refused or fell back (at least 20 cuts); reasons listed |
| unreachable-strips | more than 5 skipped strips per hour |
| face-fins | a cut leaves at least 8 fin cells (2 m lattice, ground more than 4 m above both neighbours 4 m away along x or along y) and the fin density is above 5 times the control rate of the untouched terrain (floor 1e-4) |
| label-vs-state | the status line carries no stop tag while the machine is down; or reads Cutting with nothing dug for 60 min and neither down nor blocked |
| idle-no-reason | an excavator digs nothing for 60 min, neither down nor blocked; a spreader holds material and places nothing for 60 min without a stall booked |
| travel-stall | an excavator stays in Positioning or Advancing for 3 h |
| material-books / -vanishing / -unbooked | the mass balance does not close; more than 5 % of the dumped volume never placed; mined volume neither on a belt nor booked as removed without belt (more than 1 %) |

Change before the first real run: `NoShiftMinPlacedLoose` was 100 000 and became 30 000 (100 000 in 12 h is above a spreader's nameplate, so the detector could never see a working spreader without shifts). The self-test motivated it, no real result.

Change after the first 24 h run (disclosed): the spreader branch of idle-no-reason requires at least 100 m3 held; with any amount above 1 m3 it fired three times on a spreader waiting between two small batches (8 m3). No other threshold was changed after a real result.

The invariants I1-I10 (`MineInvariants`, PR 2796) are not on this branch; the report has a placeholder line.

## 3. Validation

1. `selftest`: a clean synthetic 48 h trace gives no anomaly, and each of 18 injected defects fires its own detector. This shows only that a detector can see a defect of the kind it was written for.
2. Known-bad builds, same recorder copied onto each commit (results in the PR description): PR 2883's head `52534b5` (no dump-room fix) against `67b684c` and `6a9e3e8` (with it).
3. Real data: Hambach DGM1 1 m, 10 km, fetched at run time by the demo's loader (nothing committed).

## 4. Weak points

- The status tag is a mirror of `MainWindow.SimWorker.cs`; if the UI line changes, `LigniteTrace.StatusTag` must follow.
- "Outside basin" is a plateau test (400 m ring), not a membership test of the mined pit; a spreader on a high bench of a shallow pit can pass or fail wrongly.
- Fin cells find thin ridges on a 2 m lattice; whether a flagged ridge is what a person calls an uncut nose is judged by hand on a sample, not by the detector.
- Routing balance assumes each spreader's fair share is what its assigned excavators dig; an intended skew is flagged.
- Thresholds are engineering guesses, not calibrated; a first real run's counts say what the detectors do on this build, not how often a human would agree.
