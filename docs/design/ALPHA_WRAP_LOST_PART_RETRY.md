# Alpha wrap: retry at a coarser alpha after a lost-part refusal (#3019)

Status: built opt-in (`MeshRobustRepair.WrapLostPartRetry`, default false); the default is decided after the real-data A/B below. Algorithm context:
the repair algorithm note (REPAIR_ALGORITHM.md, PR 3037; R6 and R7).

## 1. Problem

Model 170991 (Thingi10K) ends on the alpha wrap path and is refused with `LostFarPart` ("scale disparity: a part of the input is lost") at every wrap budget and at every finer
alpha. The probes of #3019 (runs 50141182908, 50146059493, 50173339276, 50188684299, 50201180335) show:

- the only `lost_part` call is the final check of `apply_checked_whole_once` on the 40100-triangle wrap result;
- the scene is one object: 709 components inside one cluster (the padded boxes of 129 components meet the largest one), so the cluster repair cannot split it;
- exactly one of 36 judged boxes is lost (8 % of the scene diagonal, 13 of 32 input-solid samples covered by the wrap, rule: 50 %): a partial hollow, the known effect of holes
  wider than alpha letting the wrap into a part.

Run 50201778287 then showed that a coarser alpha fixes it on this model: with alpha and offset multiplied by 2 the part is still lost (12224 triangles), by 4, 8 and 16 the
final check passes and `Apply()` is clean (4076, 1378, 554 triangles).

## 2. Option

`WrapLostPartRetry` (default false). When the final lost-part check refuses an alpha wrap result (`UsedAlphaWrap`, `ResultReason = LostFarPart`), the stages run again from the
input with `WrapRelativeAlpha` and `WrapRelativeOffset` divided by 2, and if that is refused too by 4 (the factors are powers of two, so the result is invariant under 2^k scaling;
the small-input alpha and the hole-fill alpha scale with them). The first retry that passes the check is the result; `WrapAlphaEscalation` reports the factor (1 if none).
If no retry passes, the default alpha is run once more (deterministic), so `Mesh`, the reasons and every output are those of the option off, bit for bit.

Guarantees and non-guarantees:

- A run that passes at the default alpha is untouched: the retry code is reached only after a refusal. The option off is untouched.
- The retry result is judged by the same final check as any result, and by every other guard of the stages (`WrapTooCoarse`, `WrapPartNotKept`, `ThinShellWrap`, the clean-mesh check).
- The coarse result is a valid wrap (closed, manifold, enclosing the input) at a larger offset: it is further from the input (offset and alpha x2 or x4). Its fidelity is what the
  A/B measures; it is not claimed here.
- Only alpha wrap results are retried. The refusals on the solidify path (48954, 59196, 59323, 67050, 87343, 229959 in the 2026-12-11 run) are a different mechanism (cell size)
  and are not touched.

Cost: a refusal costs up to three more passes of the stages (the solidify runs again), plus one to restore the default outcome. Only refused inputs pay.

## 3. Tests

`RobustRepairWrapLostPartRetryTests` (procedural scene: a sphere with a hole, a sliver triangle on its rim and a box at 3 units, which arms the final check; the refusal is forced
by `ForceLostPartForTests` on the alpha of the wrap): passes at x2, passes at x4 (alpha and offset exactly 2x and 4x), no retry passes (outcome bit for bit that of the option off),
the option off does not retry, passes at the default (option on is bit identical to off), 2^k scales give the same escalated result, repeated runs give the same result.
Hand mutants (all killed): factors {2, 2}; no restore of the default outcome; offset not scaled; the escalation not recorded; the option ignored.

## 4. Real-data A/B (pre-registered on #3019)

Hypothesis: with the option on, 170991 becomes clean; every other model is bit identical (same row fields except timing); no clean model becomes unclean. Kill rule: any model
that changes other than 170991, or a clean to unclean change. Fidelity rule: for models that change, the result's volume IoU and certified Hausdorff distance result to input, and the
far-area share, are reported next to the refused result's numbers (none, it is refused) and the unbudgeted wrap at the default alpha; a coarse result whose volume IoU against the
input is below the repair's own `MinVolumeIoU` cannot be returned at all (the stage check), so the open question is the Hausdorff distance (offset x4). Models: the 11 AlphaWrap-path
models, 170991, the canary 229958 and the solidify-path refusals as controls (expected identical). Control run: the same head with the option off.
