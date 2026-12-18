# Alpha wrap raw-size budget: correcting the estimate with the real count (design note)

Status: draft, before any code; needs an Opus cross-check (coordinator request 2026-12-17). Issues #2430, #2226. Owner-only: any default of the budget and any output change of a budgeted wrap.

## 1. Problem

`MeshAlphaWrap.MaxEstimatedTriangles` coarsens alpha and offset by `sqrt(EstimatedTriangles / MaxEstimatedTriangles)` when the input-side estimate exceeds the budget. The estimate is computed before the refinement (area of the input, open components twice, rims, offset band). Measured on the 11 AlphaWrap-path models of the Thingi10K repair corpus (run 50044043296, all open inputs): the estimate exceeds the real raw wrap by 1.35 to 6.85 times, a spread of 5.1 times with no obvious driver (input triangle count, part count and open edge count do not order it). Consequences, measured on #2430: a wrap whose real raw size is already below the budget (60k and 85k triangles at a budget of 100k) is still coarsened (1.6 and 2.4 times), and the far-area share (result area farther than 1e-3 of the diagonal from the input) rises from 2 to 8 percent unbudgeted to 54 to 89 percent at a budget of 100k. No single calibration of the estimate fixes this (the spread within one input class is above the 3 times of the pre-registered kill rule).

## 2. Prior art

CGAL's alpha wrap (Portaneri et al. 2022) has no size budget: alpha and offset are the only controls. Adaptive and multi-resolution wraps coarsen by hand-set alpha. In meshing, "pilot" and "refine until count" schemes are standard (a coarse pass measures the size, the scale is extrapolated by the density law); the size law here is the one the library already uses, count proportional to `1 / alpha^2` for the bulk (`EstimateDensity`).

## 3. Options

- **A, bounded refinement with restart.** Stop the refinement at a count (`MaxSteinerPoints` exists and ends with `PointLimitReached`, a result with weaker guarantees), restart at a coarser alpha. Each restart wastes up to a full capped run; for a needed coarsening of 7 with a factor 2 per step it is 3 capped runs, and the stop point does not tell how much work was left.
- **B, pilot at a coarse alpha.** Wrap at `kappa * alpha`, extrapolate `N(alpha) = N_pilot * kappa^2`, choose the alpha of the budget. The law fails where the coarse alpha merges features (the extrapolation is then low, the final run too large), and the pilot is a full wrap.
- **C, calibrate the estimate.** Rejected by the census (section 1).
- **D, correct upward with the real count (proposed).** Run the estimate-coarsened wrap as today (it errs on the coarse side, so it is cheap: at most about the budget). Read the real raw triangle count `N1` of that wrap. If `N1 < f * B` (`f = 0.5`), the wrap was coarsened more than the budget needs: set `alpha2 = alpha1 * sqrt(N1 / B)`, clamped to the requested alpha (so `AlphaCoarsening >= 1`, never finer than requested), and wrap again. Accept the second wrap if its real raw count `N2 <= g * B` (`g = 1.3`); else keep the first wrap (stored, so no third run). The reported `AlphaCoarsening`, `UsedAlpha` and `UsedOffset` are those of the accepted wrap.

## 4. Cross-check (Opus, 2026-12-17) and the revised option D2

An independent Opus review of the first draft (the `f = 0.5` gate, option D) returned CHANGES; its findings changed the design:

1. The `f` gate breaks bit-identity: pass 1 gives `N1 = N_req * B / E`; pass 2 runs only if `N1 < 0.5 B`, i.e. `E > 2 N_req`, so a model with an overshoot under 2 (the census low end is 1.35) and `N_req` just below `B` stays coarsened. **D2:** decide on the prediction at the requested alpha, `N1 * k1^2 <= B` (`k1` the coarsening of pass 1), where pass 2 runs with exactly the requested parameters (alpha, offset, budget off, the coarsening block of `setup()` skipped), and otherwise whenever `alpha2 / alpha1 < 0.9`.
2. The rim and sharp-edge terms go with `1 / alpha` (`MeshAlphaWrap.Setup.cs`, estimate terms), so on rim-heavy open inputs `N1 * k1^2` overestimates `N_req` and the output stays somewhat coarser than needed (alpha2 slightly above the requested alpha). Accepted, stated as a limit; the law is fitted only for the bulk.
3. Bit-identity needs pass 2 to take Alpha, Offset and the budget-off path from the requested values, not `offset1 * alpha2 / alpha1`: a tested property (the controls), not an assumption.
4. State: `compute_once` clears Result, Counts, PhaseMilliseconds, Error, CornerPinchPoints and `setup()` resets AlphaCoarsening, the estimates and UsedAlpha/UsedOffset. Pass 1 is stored whole (those fields, Status, `box_retries`) and `SnapToInput` runs only on the accepted pass. Pass 1 ending Failed, PointLimitReached (a truncated count: no pass 2), or Cancelled ends the wrap; a cancelled pass 2 ends it too.
5. `MeshRobustRepair`'s `wrap_point_cap` (MeshRobustRepair.cs:1396, 1920-1930): pass 2 must not turn a repair that pass 1 would have finished into `WrapWorkCap`. **D2:** pass 2 is capped with `MaxSteinerPoints` of about `g * B`; reaching it (or Failed, Cancelled) means "reject, keep pass 1" (the A cap without A's restarts). The guards of lines 1945-1949 use UsedAlpha, so their outcome follows the accepted pass.
6. Cost: today's run is at `N1`, which can be `B / 6.85`, not at `B`; against today the wrap costs up to `(N1 + N2) / N1`, about 10 times on the high-overshoot models D targets, and the downstream steps (features, simplify at 36 to 45 percent, ReduceToTarget) follow the accepted raw size. The cost is the price of fidelity the one-pass budget throws away; it is stated against today's one-pass time and reported by the benchmark, not hidden by a baseline at the budget. For closed inputs the estimate may undershoot (result over estimate 0.5 to 1.3 in the doc): the first pass can exceed `B`; D2 does not correct downward (that is the old budget's contract: a bound on the estimate).
7. The `1 / alpha^2` law over a factor of up to 2.6 in alpha fails where gaps and slots open (both sides wrapped, about a 2 times jump); `N2 > g B` is plausible on thin or porous models: the cap in (5) stops it early and pass 1 stays.
8. 2^k frames: `N1` and the alphas scale exactly (powers of two); `alpha2` is computed as `alpha_req * r` with `r` from counts only. Required tests for the two-pass path: invariance over `Similarity.All()`, reuse (compute twice on one instance), parallel against serial.

Why D2 and not A or B: A stops a refinement without knowing the work left and restarts several times; B's pilot is a full extra wrap with the same law failure; C is rejected by the census. D2 uses the cheap, over-coarse first pass as the pilot and caps the correction.

## 4b. As built (PR 3015)

Deviations from section 4, found in the implementation and the Opus review: (1) pass 1 is not stored whole; where pass 2 is rejected the first wrap is computed again (it is deterministic), so the callers read the internal state of that wrap, at the price of one more pilot wrap; (2) k2 snaps to 1 where the requested alpha is predicted within the tolerance, `N1 * k1^2 <= g * B`, not `<= B` (the law is approximate: a first test missed by 0.8 percent); (3) the point stop of pass 2 is `1.25 * g * B * (Steiner points per triangle of pass 1)`, a safety stop, and the acceptance on the count decides near it; `Counts["budget_pass2_stopped"]` reports it.

## 4c. Intermediate retry (follow-up, #2430)

Run 50096355704 (11 open models, budgets 100k/200k/400k): 4 of 33 two-pass cells kept the pilot (point stop at a coarsening of 3 to 4, or N2 above 1.3 B). Where pass 2 is stopped or rejected by its count, one retry runs at `k3 = sqrt(k1 * k2)`, accepted by the same rule; else the pilot is kept. `Counts["budget_pass3"]` (1 accepted, 0 not), `budget_pass3_rejected`. A pass that was accepted at k2 is untouched (bit for bit).

## 5. Interactions

- `MaxAlphaCoarsening` applies to pass 1 as today; pass 2 is never coarser than pass 1.
- No second pass when the estimate does not exceed the budget: the unbudgeted path and inputs below the budget by the estimate are unchanged.
- Open: `g` (1.3 is a guess), the threshold 0.9, the raw count that counts (`AlphaWrapTriangles`, before the simplification), memory of the stored first pass (one extra result of about the budget).

## 6. Benchmark and kill rule (pre-registered on #2430)

Real data: the 11 AlphaWrap-path models of the corpus plus canary 93743 (no wrap), a probe branch with D2 behind an internal switch, budgets 100000, 200000 and 400000, with the unbudgeted run and today's one-pass budget in the same run; add closed inputs and a rim-heavy model if the corpus has them (else say so). Hypothesis: (a) every accepted wrap has `N2 <= 1.3 B`; (b) the far-area share (`far_area_share_1e3`) at the same budget is at most today's one-pass value, and lower on at least half of the models; (c) a model whose real raw count at the requested alpha is below the budget gives the unbudgeted output bit for bit (checked on 498460 and 170991, which the sweep showed are coarsened today); (d) time is reported against today's one-pass time and the unbudgeted time, no pass of the rule. Kill: (c) fails on any model, or (a) fails on more than two of 11, or (b) fails on more than five of 11 (then option A or B is reconsidered with the census). A kill counts only with the probe matching master for the budget-off rows, a phase profile, and a known-gain case (101952: far-area share 4.4 percent at 400k today against 2.2 percent unbudgeted). Weak points: 11 open models; one run per cell (runner spread up to 35 percent on time); the first pass can also exceed the budget on closed inputs.
