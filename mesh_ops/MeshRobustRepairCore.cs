// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Globalization;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using g3;

// MeshRobustRepair: the repair stages (resolve, solidify, alpha wrap) and their guards
namespace gs
{
    public partial class MeshRobustRepair
    {
        // does the (welded) input have a closed component that is inward (negative volume) next to at least one other component: a cavity of the input
        // (a body that encloses it, closed or not, is not required), which the repair stage turns outward
        static bool has_inward_closed_part(DMesh3 reference)
        {
            var cc = new MeshConnectedComponents(reference);
            cc.FindConnectedT();
            if (cc.Count < 2)
                return false;
            foreach (var comp in cc.Components) {
                bool closed = true;
                foreach (int t in comp.Indices) {
                    Index3i te = reference.GetTriEdges(t);
                    if (reference.IsBoundaryEdge(te.a) || reference.IsBoundaryEdge(te.b) || reference.IsBoundaryEdge(te.c)) { closed = false; break; }
                }
                if (closed && MeshMeasurements.VolumeArea(reference, comp.Indices, reference.GetVertex).x < 0)
                    return true;
            }
            return false;
        }

        // the limits of apply_core relative to the diagonal of the scene, as for one part (partShare stays 1)
        bool sceneLimits;
        // No exact result with the limits relative to the largest part: all stages again from the same input with the limits relative to the scene, before the
        // approximate stages (a crack that only the longer lengths close would otherwise go to them, or be refused). So a result that is not exact is
        // the one of the scene's limits. On a copy, as the retries of the wrap; true if it succeeded, its outputs are taken over either way
        bool apply_core_with_scene_limits(DMesh3 input)
        {
            MeshRobustRepair c = retry_instance(input, coreInputWasGiven, 1);
            c.sceneLimits = true;
            List<AsGivenCandidate> refused = asGivenCandidates;
            bool ok = c.apply_core();
            take_over_scene_limits(c);
            asGivenCandidates.InsertRange(0, refused);     // (for keep_exact_on_loss, which asks each the same questions: those with the finer limits may lack less)
            return ok;
        }

        void take_over_scene_limits(MeshRobustRepair c)
        {
            // (the phases of the attempt before become "partlimits_" + name; the pre_ steps before the stages stay)
            foreach (string name in new List<string>(PhaseMilliseconds.Keys)) {
                if (name.StartsWith("pre_", StringComparison.Ordinal) || name.StartsWith("attempt1_", StringComparison.Ordinal))
                    continue;
                add_phase("partlimits_" + name, PhaseMilliseconds[name]);
                PhaseMilliseconds.Remove(name);
            }
            adopt_retry(c, "");
            phase_timer.Restart();     // (the time of the copy is in its phases)
        }

        // a separate part of the input is not in res: what the checks at the end of Apply() refuse
        bool misses_a_part(DMesh3 input, DMesh3 res)
        {
            return (lostPartInput != null && lost_part(lostPartInput, res))
                || (NoLostPartCheck == false && MeshRobustRepairLostParts.FirstLost(MeshRobustRepairLostParts.Parts(input), res) != null);
        }

        // A clean result res of the limits of the part. They remove less than those of the scene, but what follows (the resolve, hole fills) can still lose a thin
        // part that the longer collapses would have kept. So where a part of the input lost some of its solid (MeshRobustRepairPartSamples) or is missing, the same
        // stages also run with every length relative to the scene. res stands only where they succeed too and keep no part better; otherwise their outcome is taken
        // (true; ok: what apply_core returns), so what they refuse is not accepted damaged. always: also where nothing was seen to be lost (the second exact run,
        // partShareRaised, which removes small triangles by the limit of the scene). True with ok false if cancelled
        bool scene_limits_decide(DMesh3 input, DMesh3 res, bool always, out bool ok)
        {
            ok = false;
            MeshRobustRepairPartSamples samples = MeshRobustRepairPartSamples.Take(input, CancelF);
            int[] kept = samples?.Kept(res, CancelF);
            if (kept == null)
                return true;
            // (or a part that the checks at the end of Apply() would refuse)
            bool missing = misses_a_part(input, res);
            end_phase("part_solid");
            if (always == false && missing == false && samples.FirstWorse(kept, samples.Count) < 0)
                return false;
            MeshRobustRepair c = retry_instance(input, coreInputWasGiven, 1);
            c.sceneLimits = true;
            bool sceneOk = c.apply_core();
            if (CancelF())
                return true;
            bool stands = missing == false && sceneOk && c.misses_a_part(input, c.Mesh) == false;
            if (stands) {
                int[] keptThere = samples.Kept(c.Mesh, CancelF);
                if (keptThere == null)
                    return true;
                stands = samples.FirstWorse(kept, keptThere) < 0;
            }
            if (stands == false) {
                take_over_scene_limits(c);
                ok = sceneOk;
                return true;
            }
            foreach (var kv in c.PhaseMilliseconds)
                add_phase("scenelimits_" + kv.Key, kv.Value);
            LostPartCallsRun += c.LostPartCallsRun;
            RetryCountedWork += c.counted_work() - ClusterCountedWork;
            phase_timer.Restart();
            return false;
        }

        // the repair stage on mesh, in place, with the lengths of this attempt
        DMesh3 repair_stage(DMesh3 mesh, double partDiagonal, bool keepFills, out MeshAutoRepair repair)
        {
            repair = new MeshAutoRepair(mesh) { KeepHollowSpaces = false, PostRepairCleanup = true, KeepThinVolume = false, CheckSelfIntersections = false, KeepIntersectingFills = keepFills, InvertedCache = applyCache?.Inverted };
            ConfigureRepair?.Invoke(repair);
            if (frameScale != 1) {
                // lengths the caller set are in its units: into the frame (a default value stays the default, which is relative)
                if (repair.ToleranceMode == MeshAutoRepair.ToleranceModes.Absolute || repair.RepairTolerance != MathUtil.ZeroTolerancef)
                    repair.RepairTolerance *= frameScale;
                if (repair.ToleranceMode == MeshAutoRepair.ToleranceModes.Absolute || repair.MinEdgeLengthTol != 0.0001)
                    repair.MinEdgeLengthTol *= frameScale;
                if (!double.IsNaN(repair.CleanupReferenceDiagonal) && !double.IsInfinity(repair.CleanupReferenceDiagonal))
                    repair.CleanupReferenceDiagonal *= frameScale;
            }
            if (farParts) {
                // the tolerances of the repair are fractions of the diagonal of all triangles (capped by the median edge): with parts far
                // apart that is far larger than the parts, whose edges are then collapsed as short. Relative to the largest component
                // (after ConfigureRepair: the final fractions are scaled; an absolute tolerance or ToleranceModes.Absolute stays as set)
                double largest = MeshRepairMetrics.LargestComponentDiagonal(mesh), all = MeshRepairMetrics.TriangleBounds(mesh).DiagonalLength;
                if (double.IsNaN(repair.CleanupReferenceDiagonal))
                    repair.CleanupReferenceDiagonal = largest;
                if (largest > 0 && all > largest) {
                    repair.RelativeRepairTolerance *= largest / all;
                    repair.RelativeMinEdgeLength *= largest / all;
                }
            } else if (partShare < 1) {
                // (not the merge distance: it closes the cracks of a part, and 1e-8 of the scene moves no wall by more than that)
                repair.RelativeMinEdgeLength *= partShare;
                repair.CleanupDisplacementDiagonal = partDiagonal;
            }
            repair.Apply();
            return repair.Mesh;
        }

        // (#2609) the repair stage orients every closed component outward, which turns a cavity of the input (an inward shell inside an outward one) into an
        // outward shell inside another, and the nonzero rule merges those: the orientation evidence is the input's. A result whose components do not
        // follow the input's solid is oriented by it (only for an input with an inward closed component next to another part, whatever encloses
        // it, an open body too; and only if a component is reversed by it)
        DMesh3 oriented_by_input(DMesh3 result, DMesh3 reference, DMesh3 input)
        {
            if (result == null || result.TriangleCount == 0 || reference.TriangleCount == 0
                || has_inward_closed_part((givenFor == Mesh && givenStamp == Mesh.ShapeTimestamp ? givenWelded : null) ?? input) == false)
                return result;
            DMesh3 byInput = oriented_by_reference_cached(result, reference, out int reversedByInput);
            end_phase("repair_orient");
            return reversedByInput > 0 ? byInput : result;
        }

        bool apply_core()
        {
            DMesh3 input = copy_to_read();
            applyCache?.CopyMeshEntries(Mesh, input);
            wrapEntry = null;
            coreInput = input;
            coreInputWasGiven = givenFor == Mesh && givenStamp == Mesh.ShapeTimestamp;
            // the input's solid for the volume checks and the fallbacks: an oriented, welded copy if the input is unwelded or its triangles
            // disagree in orientation (#1548), else the input itself
            // (the welded copy of apply_reported, if Mesh is still the mesh it took it from; a pass-through of parts repairs another mesh)
            DMesh3 reference = (givenFor == Mesh && givenStamp == Mesh.ShapeTimestamp)
                ? (givenWelded != null ? oriented_copy(givenWelded) : input) : oriented_reading(input) ?? input;
            // (final_volume_iou takes the solid of this reference, if it is that of the input as given)
            coreReference = coreInputWasGiven ? reference : null;
            coreReferenceStamp = reference.ShapeTimestamp;
            // (RawInputReference: the checks against this attempt's reference judge against this attempt's own input copy; a pass-through of parts
            // repairs another mesh, the repaired rest, which is judged against its own copy, not the whole input)
            rawReferenceSolid = null;
            rawReferenceMesh = RawInputReference && MinVolumeIoU > 0 ? input : null;
            rawReferenceFor = reference;
            bool disparity = global_scale_share(input) > 0;
            // far parts for the repair stage and the first resolve: few closed components (a cracked or unwelded surface, a soup, has many
            // open pieces that are no separate parts: its tolerances stay relative to the whole)
            farParts = disparity && BypassEarlyLostPartChecks == false && input.IsClosed() && few_parts(input);
            if (MinVolumeIoU > 0 && disparity)
                farPartInput = lostPartInput = input;
            // the share of the scene's diagonal that its largest part has (1: one part): the lengths by which the cleanups may move or remove surface
            // are fractions of the part, not of the empty space between parts
            double wholeDiagonal = MeshRepairMetrics.TriangleBounds(input).DiagonalLength, partDiagonal = MeshRepairMetrics.LargestPartDiagonal(input);
            // (beyond MinPartShare the degenerate area of NotCleanReason, relative to all triangles, covers the triangles of the parts themselves: no repair of
            // them can be clean, and the retry relative to the largest component, ScaleDisparity and the lost part checks decide as before)
            // (sceneLimits: every length relative to the scene, the last attempt)
            partShare = sceneLimits == false && partDiagonal < wholeDiagonal && partDiagonal >= MinPartShare * wholeDiagonal ? partDiagonal / wholeDiagonal : 1;
            if (MinVolumeIoU > 0)
                wrapGuardInput = reference;
            end_phase("pre_core");
            DMesh3 result;
            if (RepairF != null) {
                result = RepairF(Mesh);
            } else {
                result = repair_stage(Mesh, partDiagonal, true, out MeshAutoRepair repair);
                stageFillCount = repair.HoleFillCount;
                stageFillArea = repair.LargestHoleFillArea * frameAreaBack();
            }
            end_phase("repair");
            if (CancelF())
                return false;
            result = oriented_by_input(result, reference, input);
            FallbackReason = not_clean_reason(result, CheckSelfIntersections);
            end_phase("check");
            // The minimal fill of a hole can cut through the surface beside it. The exact step resolves that, but leaves a step or a dent, or refuses and the grid takes over. Where other fills alone make the whole
            // result clean, they are the better answer. A result that the volume check below would refuse does not replace the first one, which the exact step can still resolve. A surface that crosses itself without any fill is
            // left to the exact step
            if (FallbackReason == "self-intersections" && RepairF == null && reference.IsClosed() == false && CancelF() == false && MeshRepairMetrics.HasSelfIntersections(reference) == false) {
                DMesh3 other = oriented_by_input(repair_stage(new DMesh3(input), partDiagonal, false, out MeshAutoRepair repair), reference, input);
                if (CancelF() == false && not_clean_reason(other, CheckSelfIntersections) == "" && volume_check(reference, other, out double _) == "") {
                    result = other;
                    FallbackReason = "";
                    stageFillCount = repair.HoleFillCount;
                    stageFillArea = repair.LargestHoleFillArea * frameAreaBack();
                }
                end_phase("other_fills");
            }
            // (whatever is made from this mesh has its fills)
            repairedMesh = result;
            fillsInResult = true;
            DMesh3 solidifyFrom = result;
            bool uncleanVolumePending = false;
            if (FallbackReason == "") {
                // (NaN: the input has no solid to compare with, accepted)
                string differs = volume_check(reference, result, out RepairVolumeIoU);
                if (differs != "")
                    refused_by_reading(null, result, 0, 0);
                // components far apart: the repair stage's cleanups (relative to all triangles) may have collapsed a part, which the
                // volume check does not see; the input is resolved instead
                if (differs == "" && lostPartInput != null && BypassEarlyLostPartChecks == false) {
                    if (lost_part(reference, result)) {
                        differs = PartsLostFarReason;
                    } else {
                        lostPartCheckedInput = reference;
                        lostPartCheckedMesh = result;
                        lostPartCheckedStamp = result.ShapeTimestamp;
                    }
                }
                if (differs != "") {
                    FallbackReason = differs;
                    solidifyFrom = reference;
                }
                end_phase("volume");
            } else if (result.TriangleCount == 0) {
                // (#3824) the fallbacks would make a body of a loose triangle
                if (besidePassed && MeshRobustRepairPassThrough.AreLooseTriangles(input)) {
                    looseTrianglesDropped = true;
                    stageFillCount = 0;
                    stageFillArea = 0;
                    return false;
                }
                solidifyFrom = reference;
            } else if (ExactResolve == false || input.TriangleCount == 0) {
                // (an empty input: the check sends the fallbacks to it, and Apply() stops below, as before)
                unclean_result_volume(reference, result, ref solidifyFrom);
            } else {
                // with ExactResolve, the volume of an unclean result is checked only if its exact resolve fails: a
                // successful one replaces UsedInput and RepairVolumeIoU, and solidifyFrom is not used. The check, and
                // so its outputs, are the same as if it had run here
                uncleanVolumePending = true;
            }
            UsedInput = solidifyFrom == reference;
            if (FallbackReason == "") {
                if (partShare < 1 && scene_limits_decide(input, result, false, out bool sceneOk))
                    return sceneOk;
                // (a clean result can have lost a part of a thin one too: the cleanups collapse what is small for the whole scene)
                if (ExactResolve && with_thin_parts_kept(reference, result, out UsedInput) is DMesh3 kept) {
                    result = kept;
                    UsedExactResolve = true;
                }
                end_phase("thin_parts");
                Mesh = result;
                ResultReason = "";
                return true;
            }
            if (solidifyFrom.TriangleCount == 0)
                return false;
            if (ExactResolve) {
                // the repair result first, also when it lost volume (UsedInput): its resolve is checked against the
                // input's volume, and resolving keeps the repaired geometry
                DMesh3 exact = null;
                if (result.TriangleCount > 0) {
                    // a clean result whose volume differs resolves to its own solid again: skip to the next try
                    bool cleanButDiffers = FallbackReason == VolumeDiffers || FallbackReason == PartsLost || FallbackReason == PartsLostFarReason;
                    if (cleanButDiffers == false)
                        exact = resolve_exactly(result, reference, false);
                    // its volume may differ (or a part be lost) only because components are oriented differently from
                    // the input (eg a nested part taken for a cavity): then resolve it again, oriented by the input's
                    // solid, if that orientation differs at all
                    if (exact == null && (cleanButDiffers || ExactResolveReason == VolumeDiffers || ExactResolveReason == PartsLost || ExactResolveReason == PartsLostFarReason) && CancelF() == false)
                        exact = resolve_exactly(result, reference, true);
                }
                bool fromResult = exact != null;
                // (the cleanups of the repair stage can narrow a thin gap or plate, by far less than the volume check sees: then rather those of the input, where that can be resolved)
                if (exact != null && with_thin_parts_kept(reference, result, out bool ofReference) is DMesh3 kept) {
                    exact = kept;
                    if (ofReference) {
                        solidifyFrom = reference;
                        fromResult = false;
                    }
                }
                if (exact == null && uncleanVolumePending) {
                    end_phase("exact");
                    unclean_result_volume(reference, result, ref solidifyFrom);
                    UsedInput = solidifyFrom == reference;
                }
                // then the input itself (a clean result whose volume differs, or an unclean one that lost volume)
                if (exact == null && solidifyFrom != result && CancelF() == false) {
                    string reason = ExactResolveReason;
                    exact = resolve_exactly(solidifyFrom, reference, false);
                    if (exact == null && reason != "")
                        ExactResolveReason = reason + "; input: " + ExactResolveReason;
                }
                // components far apart compared to their size: the degenerate area of NotCleanReason (relative to the
                // diagonal of all triangles) also covers real triangles, and the cleanups above collapse them. Once
                // more, with the cleanups relative to the largest component (only where the resolves above failed, so a
                // result they accept is unchanged)
                if (exact == null && CancelF() == false) {
                    DMesh3 from = solidifyFrom != result || result.TriangleCount == 0 ? solidifyFrom : result;
                    if (lostFarRejected)
                        from = reference;
                    MaxScaleErosionShare = global_scale_share(from);
                    if (MaxScaleErosionShare > 0 && from != notClosedFrom) {
                        ScaleRetry = true;
                        string reason = ExactResolveReason;
                        exact = resolve_exactly(from, reference, false, true);
                        if (exact == null)
                            ExactResolveReason = reason + "; relative to the largest component: " + ExactResolveReason;
                        else
                            fromResult = from == result;
                    }
                }
                end_phase("exact");
                if (CancelF())
                    return false;
                if (exact != null) {
                    if (partShare < 1 && scene_limits_decide(input, exact, ReferenceEquals(exact, raisedResult), out bool sceneOk))
                        return sceneOk;
                    if ((ResolveOpenInputs || resolvesLostParts) && MinVolumeIoU > 0) {
                        DMesh3 fuller = resolve_with_more_surface(input, fromResult ? result : solidifyFrom, reference, exact);
                        end_phase("open");
                        if (CancelF())
                            return false;
                        ResolvedOpenInput = fuller != null;
                        exact = fuller ?? exact;
                    }
                    Mesh = exact;
                    UsedExactResolve = true;
                    UsedInput = !fromResult;
                    fillsInResult = fromResult;
                    resultIsInput = !fromResult;
                    ResultReason = "";
                    return true;
                }
                if (partShare < 1)
                    return apply_core_with_scene_limits(input);
                // resolved, and clean but for the degenerate area of NotCleanReason, which components far apart make
                // too large: not repaired (NotCleanReason rejects it), but the resolved mesh is returned, not the
                // solidify's or the wrap's, which cannot keep the parts at that scale
                if (scaleOnly != null) {
                    Mesh = scaleOnly;
                    UsedExactResolve = true;
                    UsedInput = scaleOnlyFromInput;
                    fillsInResult = !scaleOnlyFromInput;
                    resultIsInput = scaleOnlyFromInput;
                    ThinComponentsRemoved = scaleOnlyThin;
                    ThinComponentsArea = scaleOnlyThinArea;
                    ResultReason = ScaleDisparity;
                    TopologyChanged = false;
                    GenusBefore = GenusAfter = double.NaN;
                    return false;
                }
                // the topology outputs describe the returned mesh only (a rejection stays in ExactResolveReason)
                TopologyChanged = false;
                GenusBefore = GenusAfter = double.NaN;
            }
            if (partShare < 1 && CancelF() == false)
                return apply_core_with_scene_limits(input);
            if (accept_as_given(input, reference))
                return true;
            if (CancelF())
                return false;
            if (ResolveOpenInputs && ExactResolve && MinVolumeIoU > 0 && resolve_open_input(input, result, reference))
                return true;
            if (CancelF())
                return false;
            if (TwoAnswers) {
                stoppedBeforeNewSurface = true;
                return false;
            }
            if (stopBeforeSolidify || NewSurfaceFallback == false) {
                stoppedBeforeNewSurface = NewSurfaceFallback == false;
                return false;
            }
            fillsInResult = ReferenceEquals(solidifyFrom, repairedMesh);
            resultIsInput = false;
            bool solidified = false;
            if (SkipSolidifyForTests) {
                Solidify = null;
                SolidifyReason = "solidify skipped (tests)";
                end_phase("solidify");
                if (CancelF())
                    return false;
            } else {
                // a self-intersecting contour is discarded for the alpha wrap: stop the solidify before its
                // post-processing (which rarely removes them), finish it only if the wrap fails
                bool wrapOnSelfIntersections = CheckSelfIntersections && AlphaWrapFallback;
                Solidify = new MeshWindingNumberSolidify(solidifyFrom) {
                    GridResolution = SolidifyResolution, Adaptive = true, CancelF = CancelF, StopIfSelfIntersecting = wrapOnSelfIntersections,
                    NestingCheck = false,       // (the repair judges the nesting itself, ComponentsFlippedByNesting)
                    RetryOnSelfIntersections = false,   // (#2665: the repair judges the contour itself and reads its own unclean reasons; unchanged here)
                    SkipFinalGapCheck = true    // (the repair does not read HiddenGapEdges / HiddenWallEdges)
                };
                solidified = Solidify.Compute() && Solidify.Result != null && Solidify.Result.TriangleCount > 0;
                end_phase("solidify");
                foreach (var kv in Solidify.PhaseMilliseconds) PhaseMilliseconds["solidify." + kv.Key] = kv.Value;
                if (CancelF())
                    return false;
                if (solidified == false)
                    SolidifyReason = "solidify failed";
                else if (Solidify.StoppedOnSelfIntersections)
                    SolidifyReason = "self-intersections";
                else {
                    SolidifyReason = NotCleanReasonCancellable(Solidify.Result, CheckSelfIntersections, CancelF, Cancellation);
                    if (SolidifyReason == "cancelled" || CancelF())
                        return false;
                }
            }
            // (#1882) a part of the input that the grid does not resolve (the grid is sized from the box of all triangles), replaced by a blob or a speck
            string guardSkipped = "no volume checks";
            MeshRobustRepairSolidifyGuard.Input solidifyParts = MinVolumeIoU > 0 ? MeshRobustRepairSolidifyGuard.Parts(solidifyFrom, out guardSkipped) : null;
            PartGuardSkipped = guardSkipped;
            guardParts = solidifyParts;
            bool solidifyCoarse = solidified && solidify_too_coarse(solidifyParts);
            end_phase("solidify.check");
            if (SolidifyReason != "" && AlphaWrapFallback) {
                // (the state the wrap stage needs, kept for the retries of WrapLostPartRetry: they run this stage alone, with the alpha-independent stages above carried over)
                if (WrapLostPartRetry || RefuseWrapMissingVolume)
                    wrapEntry = new WrapEntry() { Input = input, SolidifyFrom = solidifyFrom, Reference = reference, SolidifyParts = solidifyParts, LostPartInput = lostPartInput };
                bool? wrapped = wrap_stage(input, solidifyFrom, reference, solidifyParts);
                if (wrapped.HasValue)
                    return wrapped.Value;
            }
            if (solidified == false || CancelF())
                return false;
            if (Solidify.StoppedOnSelfIntersections) {
                // the wrap failed: the solidify result after all, post-processed as usual
                Solidify.FinishPostProcess();
                foreach (var kv in Solidify.PhaseMilliseconds) PhaseMilliseconds["solidify." + kv.Key] = kv.Value;
                end_phase("solidify.finish");
                if (CancelF() || Solidify.Result == null || Solidify.Result.TriangleCount == 0)
                    return false;
                SolidifyReason = NotCleanReasonCancellable(Solidify.Result, CheckSelfIntersections, CancelF, Cancellation);
                if (SolidifyReason == "cancelled" || CancelF())
                    return false;
                solidifyCoarse = solidify_too_coarse(solidifyParts);
            }
            Mesh = Solidify.Result;
            UsedSolidify = true;
            ResultReason = SolidifyReason;
            // a part replaced by a blob or a speck, or an unclean solidify result (eg self-intersections when the wrap is off, failed, or
            // rejected), is not a clean repair (#2733): return false, keeping the result in Mesh and the reason in ResultReason
            return solidifyCoarse == false && ResultReason == "";
        }

        // what the alpha wrap stage reads from the stages before it (input of apply_core, the solid the fallbacks start from, the reference, the per-part guard's parts)
        // (the meshes are shared by the retries and the first attempt: the wrap stage must treat them as read-only; a test hashes them across the retries)
        sealed class WrapEntry
        {
            public DMesh3 Input, SolidifyFrom, Reference, LostPartInput;
            public MeshRobustRepairSolidifyGuard.Input SolidifyParts;
        }
        WrapEntry wrapEntry;

        // (tests: how often the per-part guard judged a wrap; a carried retry must run it with the first attempt's parts, as a rerun does)
        internal int SolidifyGuardRunsForTests;
        bool solidify_guard_refuses(MeshRobustRepairSolidifyGuard.Input parts)
        {
            ++SolidifyGuardRunsForTests;
            return MeshRobustRepairSolidifyGuard.TooCoarse(parts, AlphaWrap.Result, AlphaWrap.UsedAlpha);
        }

        // the alpha wrap stage of apply_core (fill, wrap, guards, simplify, checks): true or false when it decides the result (Mesh and the reasons set as
        // before), null when the wrap is not taken and the solidify result decides
        bool? wrap_stage(DMesh3 input, DMesh3 solidifyFrom, DMesh3 reference, MeshRobustRepairSolidifyGuard.Input solidifyParts)
        {
            fillsInResult = ReferenceEquals(solidifyFrom, repairedMesh);
            resultIsInput = false;
            double smallAlpha = 0, smallOffset = 0;
            if (SmallInputWrapTriangles > 0 && input.TriangleCount < SmallInputWrapTriangles && solidifyFrom.TriangleCount < SmallInputWrapTriangles && lostPartInput == null)
                small_input_wrap(solidifyFrom, out smallAlpha, out smallOffset);
            if (wrapAlphaScale != 1) { smallAlpha *= wrapAlphaScale; smallOffset *= wrapAlphaScale; }
            double relativeAlpha = WrapRelativeAlpha / wrapAlphaScale, relativeOffset = WrapRelativeOffset / wrapAlphaScale;
            // the short boundary loops of the welded input are holes of a surface meant to be closed: filled, so that the alpha ball does not
            // pass them and wrap both sides of the sheet (#1542, #1575). Not copied if there is none
            DMesh3 wrapFrom = solidifyFrom;
            WrapFilledLoops = WrapFillCandidateLoops = 0;
            if (WrapFillLoopAlphas > 0) {
                double nominalAlpha = smallAlpha > 0 ? smallAlpha : WrapRelativeAlpha > 0 ? MeshRepairMetrics.TriangleBounds(solidifyFrom).DiagonalLength / relativeAlpha : 0;
                DMesh3 filledCopy = RobustRepairWrapHoleFill.Fill(solidifyFrom, nominalAlpha, WrapFillLoopAlphas, CancelF, out WrapFilledLoops, out WrapFillCandidateLoops);
                end_phase("wrap.fill");
                if (CancelF())
                    return false;
                if (filledCopy != null)
                    wrapFrom = filledCopy;
            }
            AlphaWrap = new MeshAlphaWrap(wrapFrom) { RelativeAlpha = relativeAlpha, RelativeOffset = relativeOffset, Alpha = smallAlpha, Offset = smallOffset, CancelF = CancelF,
                MaxEstimatedTriangles = WrapMaxEstimatedTriangles, MaxAlphaCoarsening = WrapMaxAlphaCoarsening, TwoPassBudget = WrapTwoPassBudget, GuardNarrowPassages = WrapGuardNarrowPassages,
                MaxThreads = WrapMaxThreads };
            int pointCap = wrap_point_cap();
            AlphaWrap.MaxSteinerPoints = Math.Min(AlphaWrap.MaxSteinerPoints, MaxWrapSteinerPointsForTests);
            bool capped = pointCap < AlphaWrap.MaxSteinerPoints;
            if (capped)
                AlphaWrap.MaxSteinerPoints = pointCap;
            AlphaWrap.Compute();
            AlphaWrapCoarsening = AlphaWrap.AlphaCoarsening;
            end_phase("wrap");
            if (capped && AlphaWrap.Status == MeshAlphaWrap.WrapStatus.PointLimitReached) {
                // (the wrap needs more points than the bound allows: its result is above the bound, whatever the simplification does)
                wrapWorkStopped = true;
                WrapReason = ResultReason = WrapWorkCap;
                return false;
            }
            // (PointLimitReached: less detail, same guarantees)
            if ((AlphaWrap.Status == MeshAlphaWrap.WrapStatus.Success || AlphaWrap.Status == MeshAlphaWrap.WrapStatus.PointLimitReached)
                && AlphaWrap.Result != null && AlphaWrap.Result.TriangleCount > 0) {
                // components far apart compared to their size: the wrap is one global alpha, and a result with surface far from the input (one
                // blob over the separated parts, which encloses the parts: the lost-part check cannot see it) is not a repair of it. The
                // solidify result is taken instead, and judged as always
                // (#1813: also for an input of 2 or more parts below the disparity of lostPartInput: the wrap's alpha is a share of the diagonal of
                // all triangles, which is far above a part where the parts lie far apart, also if no triangle is below the degenerate area)
                DMesh3 guardInput = lostPartInput ?? wrapGuardInput;
                if (guardInput != null && (lostPartInput != null ? few_parts(guardInput) : far_apart_parts(guardInput))
                    && wrap_too_coarse(guardInput, AlphaWrap.UsedAlpha + AlphaWrap.UsedOffset))
                    WrapReason = WrapTooCoarse;
                // (#1882, #1930) the same per-part guard as for the solidify, with alpha for the cell: a part below about 16 alpha that the wrap
                // replaces by a blob (also for more than MaxFarParts components, where the guard above does not run)
                else if (solidifyParts != null && solidify_guard_refuses(solidifyParts))
                    WrapReason = WrapPartNotKept;
                else {
                AlphaWrapTriangles = AlphaWrap.Result.TriangleCount;
                DMesh3 raw = AlphaWrap.Result;
                if (RefuseWrapMissingVolume) {
                    // (before the simplification, the longest step: a refused wrap does not pay for it)
                    WrapMissingVolumeShare = MeshRobustRepairWrapVolume.MissingShare(input, reference, raw);
                    end_phase("wrap.volume");
                    if (CancelF())
                        return false;
                    if (WrapMissingVolumeShare > MeshRobustRepairWrapVolume.MaxMissingShare) {
                        Mesh = raw;
                        UsedAlphaWrap = true;
                        WrapReason = ResultReason = WrapMissingVolume;
                        return false;
                    }
                }
                if (AlphaWrapSharpFeatures) {
                    var features = new AlphaWrapFeaturePass(new DMesh3(raw, true), wrapFrom, AlphaWrap.UsedAlpha, AlphaWrap.UsedOffset) {
                        CancelF = CancelF, VarifoldCreases = AlphaWrapSharpFeaturesOnSoups, MaxThreads = WrapMaxThreads };
                    ConfigureWrapFeatures?.Invoke(features);
                    bool computed = features.Compute();
                    end_phase("wrap.features");
                    if (!computed || CancelF())
                        return false;
                    if (features.TotalChanges > 0) {
                        raw = new DMesh3(features.Mesh, true);
                        AlphaWrapSharpFeaturesApplied = true;
                    }
                }
                DMesh3 wrapped = raw;
                int target = WrapTargetTriangles > 0 ? WrapTargetTriangles
                    : WrapTargetFactor > 0 ? (int)Math.Min(int.MaxValue, Math.Max(1.0, Math.Ceiling(WrapTargetFactor * input.TriangleCount))) : 0;
                if (SimplifyAlphaWrap) {
                    wrapped = simplify_wrap(raw, AlphaWrap.UsedOffset, wrapFrom) ?? raw;
                    end_phase("wrap.simplify");
                    if (CancelF())
                        return false;
                }
                string targetLimit = "";
                if (target > 0) {
                    AlphaWrapTarget = target;
                    if (wrapped == raw) {
                        if (raw.TriangleCount > target)
                            targetLimit = TargetLimitNotSimplified;
                    }
                    else if (wrapped.TriangleCount > target) {
                        DMesh3 reduced = ReduceToTarget(wrapped, raw, target, (WrapTargetMaxDistance >= 0.5 ? WrapTargetMaxDistance : 0.5) * AlphaWrap.UsedOffset, CheckSelfIntersections, CancelF, wrapFrom);
                        end_phase("wrap.target");
                        if (CancelF())
                            return false;
                        if (reduced == null)
                            targetLimit = TargetLimitNotCertified;
                        else {
                            wrapped = reduced;
                            if (wrapped.TriangleCount > target)
                                targetLimit = TargetLimitDistance;
                        }
                    }
                }
                if (AlphaWrapQualityPass && wrapped != raw) {
                    DMesh3 improved = ImproveWrapQuality(wrapped, raw, 0.5 * AlphaWrap.UsedOffset, CheckSelfIntersections, CancelF,
                        (p) => { DefaultWrapQuality(p); p.KeepClearOf = new DMeshAABBTree3(wrapFrom, true); ConfigureWrapQuality?.Invoke(p); });
                    end_phase("wrap.quality");
                    if (CancelF())
                        return false;
                    if (improved != null) {
                        wrapped = improved;
                        AlphaWrapQualityImproved = true;
                    }
                }
                AlphaWrapSimplified = wrapped != raw;
                if (target > 0) {
                    AlphaWrapTargetReached = wrapped.TriangleCount;
                    AlphaWrapTargetLimit = targetLimit == "" && wrapped.TriangleCount > target ? TargetLimitQualityPass : targetLimit;
                }
                Mesh = wrapped;
                UsedAlphaWrap = true;
                angle_stats(wrapped, out AlphaWrapMinAngleDegrees, out AlphaWrapMaxAngleDegrees, out AlphaWrapShareAbove170);
                AfterAlphaWrapTestHook?.Invoke(wrapped);
                // (#2733) Apply() returns true only when NotCleanReason(Mesh, CheckSelfIntersections) is empty
                string wrapClean = not_clean_reason(wrapped, CheckSelfIntersections);
                if (wrapClean != "") {
                    WrapReason = wrapClean;
                    ResultReason = wrapClean;
                    return false;
                }
                // a wrap of both sides of a surface that is no solid (an open sheet, holes the fill did not close) is a thin shell around it: a
                // clean mesh, but no repair of the input (#1575). Detected, not repaired: the shell stays in Mesh
                if (is_thin_shell(wrapped, AlphaWrap.UsedOffset, wrapFrom, reference)) {
                    ResultReason = ThinShellWrap;
                    return false;
                }
                ResultReason = "";
                return true;
                }
            } else
                WrapReason = AlphaWrap.Status + (AlphaWrap.Error != null && AlphaWrap.Status != MeshAlphaWrap.WrapStatus.Cancelled ? ": " + AlphaWrap.Error : "");
            return null;
        }


        // the cell the per-part guard judges a solidify result with: the coarse cell (with local refinement only the cells around thin walls and gaps
        // have UsedCellSize, the rest RefineFactor times it; as the stage term of measure_lost_area)
        internal static double guard_cell(MeshWindingNumberSolidify solidify)
        {
            return solidify.UsedCellSize * solidify.RefineFactor;
        }

        // the solidify result does not keep a part of its input that its grid does not resolve (MeshRobustRepairSolidifyGuard); SolidifyReason then
        // starts with SolidifyTooCoarse, so the wrap runs (AlphaWrapFallback)
        bool solidify_too_coarse(MeshRobustRepairSolidifyGuard.Input parts)
        {
            if (parts == null || MeshRobustRepairSolidifyGuard.TooCoarse(parts, Solidify.Result, guard_cell(Solidify)) == false)
                return false;
            if (SolidifyReason.StartsWith(SolidifyTooCoarse, StringComparison.Ordinal) == false)
                SolidifyReason = SolidifyReason == "" ? SolidifyTooCoarse : SolidifyTooCoarse + "; " + SolidifyReason;
            return true;
        }

        /// <summary>
        /// WrapReason when the alpha wrap is not taken because it does not keep a part of the input that is small against alpha (#1882, #1930): the
        /// guard of SolidifyTooCoarse with alpha for the cell size (a part whose diagonal spans fewer than 16 alpha: its volume in the wrap differs from
        /// its own by more than 25 %, or the wrap merges it with another part). Then the solidify result is judged as when the wrap fails (Apply() is
        /// true only if the finished solidify is clean and not coarse; otherwise false with ResultReason = SolidifyReason). Only with MinVolumeIoU &gt; 0; for 2 parts or more and up to 4096 components (the WrapTooCoarse guard stops at 64, and runs only above
        /// the ratio 13)
        /// </summary>
        public const string WrapPartNotKept = "wrap rejected: a part of the input that is small against alpha is merged with another part or its volume is not kept";
        /// <summary>
        /// SolidifyReason (and ResultReason, if neither the wrap is taken) when the solidify result does not keep a part of the input that its grid
        /// does not resolve (#1882): the grid is sized from the box of all triangles, so where parts lie far apart a cell can be as large as a small
        /// part, which the solidify replaces by a blob or a speck. Judged per separable part whose diagonal spans fewer than 16 coarse cells (UsedCellSize
        /// times RefineFactor): its volume in the result differs from its own by more than 25 % (plus, for an open part, how far the closure of its
        /// openings can move its volume), or a component of the result has surface at it and at another part (merged). Up to 4096 components. The alpha wrap runs then, as for an unclean solidify
        /// result (its own guard, WrapTooCoarse, may refuse it); if it is not taken, Apply() is false with the solidify result in Mesh. Any unclean
        /// reason of the solidify result follows after "; ". Only with MinVolumeIoU &gt; 0
        /// </summary>
        public const string SolidifyTooCoarse = "solidify rejected: a part of the input is not resolved by the grid (parts far apart compared to their size) and its volume is not kept";

        const string VolumeDiffers = "volume differs from the input", PartsLost = "parts of the input lost";
        /// <summary> WrapReason when the alpha wrap of an input with far parts is too coarse for its largest component and is not taken </summary>
        public const string WrapTooCoarse = "wrap rejected: alpha and offset are not small against the largest component (components far apart compared to their size)";
        // The wrap's alpha and offset are fractions of the diagonal of ALL triangles. With components far apart that is far larger than a component:
        // every part below alpha is replaced by an alpha-sized blob (a sphere of radius 1 next to a part at 4e6 became an octahedron of radius
        // 1400), and the result is "closed and encloses the input" but not a repair, which no check sees (the parts are inside their blobs). In that
        // mode a wrap is taken only if alpha + offset is at most this share of the largest component's diagonal (a single part at the defaults:
        // 0.0037, so a scene is accepted up to a disparity of about 13). The check runs for an input of 2 to MaxFarParts components with
        // MinVolumeIoU > 0 whose parts lie far apart (FarPartsDiagonalRatio, #1813), and in the lost-part mode (a disparity of about 1e5 and up) for up to MaxFarParts, also one
        const double WrapMaxResolutionShare = 0.05;

        internal static bool wrap_too_coarse(DMesh3 input, double alphaPlusOffset)
        {
            double largest = MeshRepairMetrics.LargestComponentDiagonal(input);
            return !(alphaPlusOffset <= WrapMaxResolutionShare * largest);
        }
    }
}
