# Alpha wrap: retry at a coarser alpha after a lost-part refusal (#3019)

Status: built opt-in (`MeshRobustRepair.WrapLostPartRetry`, default false); the default is decided after the real-data A/B below. Algorithm context:
the repair algorithm paper (REPAIR_ALGORITHM.md; the alpha wrap and the final checks).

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

`WrapLostPartRetry` (default false). When the final lost-part check refuses an alpha wrap result (`UsedAlphaWrap`, `ResultReason = LostFarPart`), the stages run again, each retry on a copy of the instance (a fresh copy of the first attempt's input, taken the way the first attempt took it, with its given welded reference),
with `WrapRelativeAlpha` and `WrapRelativeOffset` divided by 2, and if that is refused too by 4 (the factors are powers of two, so the result is invariant under 2^k scaling;
the small-input alpha and the hole-fill alpha scale with them). The first retry that passes the check is the result; `WrapAlphaEscalation` reports the factor (1 if none).
If no retry passes, or the run is cancelled, the copies are dropped and this instance is exactly as the final check left it: `Mesh`, the reasons and every output are those of the option
off (the first version re-ran the default alpha on the same instance and was not identical: state of the refused run leaked into the retries, found by the real-data A/B). The
exceptions are named: `RetryCountedWork` (the work of the retries that did not pass, which `counted_work()` adds so that the cluster budget `MaxClusterCountedWork` pays for them) and,
after a passed retry, the phase timings of the retry under `retry<factor>_` keys.

Guarantees and non-guarantees:

- A run that passes at the default alpha is untouched: the retry code is reached only after a refusal. The option off is untouched.
- The retry result is judged by the same final check as any result, and by every other guard of the stages (`WrapTooCoarse`, `WrapPartNotKept`, `ThinShellWrap`, the clean-mesh check).
- The coarse result is a valid wrap (closed, manifold, enclosing the input) at a larger offset: it is further from the input (offset and alpha x2 or x4). Its fidelity is what the
  A/B measures; it is not claimed here.
- Only alpha wrap results are retried. The refusals on the solidify path (48954, 59196, 59323, 67050, 87343, 229959 in the 2026-12-11 run) are a different mechanism (cell size)
  and are not touched.

Cost: a refusal costs up to two more runs of the wrap stage (fill, wrap, guards, simplify, final check). The stages before it (repair, exact resolve, solidify and their checks) do not depend on alpha and are carried over from the first attempt (#3104: a retry copy holds their outputs and runs `wrap_stage` alone; the internal test switch `RetryRerunStagesForTests` runs them again, the oracle of the tests: same mesh, alpha, offset and reasons; the counted work is lower by the solidify's nodes once per refused retry, which did not run again). Before the carry-over the retries re-ran all stages: 25.0 s on 170991 (run 50755378483), 15.8 s and 14.4 s after (runs 50759841895, 50760488172; all other row fields identical). On 170991 `Apply()` took 20.2 s (run 50221144101) and 34 s (repeat run 50234450155) with the option against 13.9 s without (run 50222937353). Only refused inputs pay.

## 3. Tests

`RobustRepairWrapLostPartRetryTests` (procedural scene: a sphere with a hole, a sliver triangle on its rim and a box at 3 units, which arms the final check; the refusal is forced by `ForceLostPartForTests` on the alpha of the wrap): passes at x2, passes at x4 (alpha and offset exactly 2x and 4x), no retry passes (every public value output and the mesh equal those of the option off, also for an unwelded input of mixed orientation), cancellation during the retries, a retry instance starts without the state of the refused run and with the given reference, the work of failed retries is counted, the option is off by default, passes at the default (option on is bit identical to off).

Further tests: the escalated result under `Similarity.All()` (bit for bit once mapped back for the exact members, the contract for the others), each retry has only the cluster budget that is left after the refused run and the earlier retries (`retryPriorWork` is subtracted in the point cap), serial and parallel wraps agree (`WrapMaxThreads` 1 and 4 against the default), one instance toggled on/off matches fresh instances (including mesh hash), and one instance computed twice gives the same escalated hash.

Hand mutants killed: A (default flipped to `true`: `OptionIsOffByDefault`); D (factors `{2, 4, 8}`: `NoRetryPasses_ExactlyTwoRetriesStart`); F (`again &&` dropped: `RetryWhoseStagesFail_IsNotTaken`); G (`c.UsedAlphaWrap &&` dropped: `RetryEndingOnSolidify_IsNotTaken`); factors `{2, 2}`; offset not scaled; the escalation not recorded; the option ignored; the retry's given reference not re-pointed; refused-run state inherited; the retry's mesh not adopted or a retry that shares the input mesh (an in-place `RepairF` edit shows in the second retry's start hash); an incomplete take-over of the retry's fields (every field is compared with the last retry instance); the cancellation check of the retry loop (a cancel raised inside the x2 retry must stop x4).

Survivor: the `UsedAlphaWrap` gate of the retry call: a refusal of an exact or solidify result comes from `apply_core`'s own `lost_part` check, before the final check, so no procedural scene reaches the gate with a non-wrap result (the test asserts that such a refusal starts no retry).

## 4. Real-data A/B (pre-registered on #3019)

Hypothesis: with the option on, 170991 becomes clean; every other model is bit identical (same row fields except timing); no clean model becomes unclean. Kill rule: any model
that changes other than 170991, or a clean to unclean change. Fidelity rule: for models that change, the result's volume IoU and certified Hausdorff distance result to input, and the
far-area share, are reported next to the refused result's numbers (none, it is refused) and the unbudgeted wrap at the default alpha; an alpha wrap is not judged by `MinVolumeIoU` (accepted wraps of other models have volume IoU 0.05 to 0.95
today), so the open question is the Hausdorff distance (offset x4); the pre-registered bound is 1e-2 of the diagonal. Models: the 11 AlphaWrap-path
models, 170991, the canary 229958 and the solidify-path refusals as controls (expected identical). Control run: the same head with the option off.

## 5. Result (2026-12-18, head 36a5105 plus the instance-copy rework)

A/B on #3019 (19 models, one rounding mode; control 50222937353 option off, treatment 50221144101 on): only 170991 changes, refused to clean at x4 (4076 triangles; x2 still loses the
part). Its volume IoU is 0.365 (extra volume 1.35), far-area share at 1e-3 0.88, certified Hausdorff 0.0142 of the diagonal, which is **above the pre-registered 1e-2**: an owner
question, not covered by "inside the range of accepted wraps" (0.003 to 0.019). The other 18 rows are identical, the canary is unchanged, nothing goes clean to unclean. The A/B ran
with the first retry implementation (re-run on the same instance); the copy-based rework is checked by the procedural tests and a repeat of the A/B before merge.

Owner decision (Harmen, 2026-12-18 08:01 Berlin): accept the opt-in retry although 170991's certified Hausdorff (0.0142 of the diagonal) is above the pre-registered 1e-2; the option stays off by default.
