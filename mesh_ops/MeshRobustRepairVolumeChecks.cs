// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Globalization;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using g3;

// MeshRobustRepair: the volume checks of a result against the input, the input as given and the nonzero rule
namespace gs
{
    public partial class MeshRobustRepair
    {
        // true if a closed part of the input (at least MinComponentDiagonal of the largest connected component) is not in res: judged relative to the
        // largest connected component, not to all triangles (CheckLostComponents does that, and skips a small part next to a far one)
        bool lost_part(DMesh3 input, DMesh3 res)
        {
            LostPartCallsRun++;
            input_solid(input);
            var resultSolid = unoriented_solid(res);
            if (MeshRepairMetrics.LostComponents(inputSolid, resultSolid.Inside, relativeToLargest: true) == 0)
                return false;
            // where triangles of the input disagree in orientation, its winding number cancels inside the solid: the cavity of a body half inside out reads as a solid
            // of its own, which no right result has. A part is lost only if the reading with one orientation per component (#3132) says so too. That reading
            // has no say if it turned a shell because of the nesting alone: a hollow that the result fills would then be no loss
            DMesh3 withoutFlat = WithoutFlatSheets(input);
            if (MeshRepairMetrics.InconsistentlyOrientedEdges(withoutFlat) == 0)
                return true;
            DMesh3 consistent = welded_reading(withoutFlat, null, false, out _);
            if (consistent == null)
                return true;
            WindingContouring.OrientedCopy(consistent, out int turnedByNesting);
            if (turnedByNesting > 0)
                return true;
            // (and only a result whose solid is that of the reading: a fallback on an open input can keep a piece of every part and lose a third of the solid)
            var reading = new MeshRepairMetrics.SolidReference(withoutFlat);
            return MeshRepairMetrics.LostComponents(reading, resultSolid.Inside, relativeToLargest: true) > 0
                || MeshRepairMetrics.VolumeIoUAtLeast(reading, resultSolid, MinVolumeIoU, out double _, useCells: SampleCellsInVolumeCheck, childBudget: SampleCellsChildBudget) == false;
        }

        // "" if the solid of res agrees with the input's (IoU at least MinVolumeIoU, no component lost), otherwise why not
        string volume_check(DMesh3 input, DMesh3 res, out double iou)
        {
            iou = double.NaN;
            VolumeChecksRun++;
            if (MinVolumeIoU <= 0)
                return "";      // (no volume checks at all)
            // (the input's solid once per Apply(), the result's once for both checks)
            return volume_check_against(checked_solid(input), unoriented_solid(res), out iou);
        }
        // the solid the volume checks compare a result with: the library's reading of the input, with RawInputReference the input as given
        MeshRepairMetrics.SolidReference checked_solid(DMesh3 input)
        {
            input_solid(input);
            if (rawReferenceMesh != null && ReferenceEquals(input, rawReferenceFor)) {
                if (rawReferenceSolid == null) {
                    rawReferenceSolid = solid_of(WithoutFlatSheets(rawReferenceMesh));
                }
                inputSolid = rawReferenceSolid;
                inputSolidOf = input;
            }
            return inputSolid;
        }
        // the volume check of ResolveOpenInputs: the nonzero rule for the input's solid, judged only where its winding number decides, and no connected part of it
        // lost or cavity filled
        internal string open_volume_check(DMesh3 input, DMesh3 res, out double iou)
        {
            VolumeChecksRun++;
            MeshRepairMetrics.SolidReference reference = checked_solid(input).Nonzero(), solid = unoriented_solid(res);
            if (MeshRepairMetrics.DecidedVolumeIoUAtLeast(reference, solid, MinVolumeIoU, out iou) == false)
                return VolumeDiffers;
            if (MeshRepairMetrics.CutsIntoTheSolid(reference, solid))
                return VolumeDiffers;
            return (CheckLostComponents && MeshRepairMetrics.LostComponents(reference, solid.Inside) > 0) || MeshRepairMetrics.LosesAPartOrCavity(reference, solid) ? PartsLost : "";
        }
        // the checks of volume_check against one reference
        string volume_check_against(MeshRepairMetrics.SolidReference reference, MeshRepairMetrics.SolidReference resultSolid, out double iou)
        {
            VolumeReferenceTriangles = reference.Mesh.TriangleCount;
            var stats = new MeshRepairMetrics.VolumeCheckStats { SortSamplesByMorton = BenchmarkSortVolumeSamplesByMorton };
            VolumeCheckStats.Add(stats);
            bool agrees = MeshRepairMetrics.VolumeIoUAtLeast(reference, resultSolid, MinVolumeIoU, out iou, stats: stats, useCells: SampleCellsInVolumeCheck, childBudget: SampleCellsChildBudget);
            resultSolid.Checked = new MeshRepairMetrics.VolumeAnswer(reference, MinVolumeIoU, SampleCellsInVolumeCheck, SampleCellsChildBudget, iou);
            if (agrees == false)
                return VolumeDiffers;
            if (CheckLostComponents && MeshRepairMetrics.LostComponents(reference, resultSolid.Inside) > 0)
                return PartsLost;
            return "";
        }
        // AcceptInputAsGiven: a clean result of this apply_core() that only the volume checks against the reading refused, in the order the attempts made
        // them (From: the mesh that was resolved, null for the repair stage's result)
        sealed class AsGivenCandidate
        {
            public DMesh3 From, Result;
            public int Thin;
            public double ThinArea;
            public MeshRoundingRepair Rounding, Separated;
        }
        void refused_by_reading(DMesh3 from, DMesh3 result, int thin, double thinArea)
        {
            if (AcceptInputAsGiven && RawInputReference == false && MinVolumeIoU > 0)
                asGivenCandidates.Add(new AsGivenCandidate { From = from, Result = result, Thin = thin, ThinArea = thinArea,
                    Rounding = from == null ? null : ExactResolveRounding, Separated = from == null ? null : SeparatedRounding });
        }

        // the candidate with its closed components oriented by the input as given; null if none is reversed by it or the result is not clean
        AsGivenCandidate oriented_as_given(AsGivenCandidate c, DMesh3 given)
        {
            if (c.From == null) {
                DMesh3 byGiven = oriented_by_reference_cached(c.Result, given, out int reversed);
                return reversed > 0 && not_clean_reason(byGiven, CheckSelfIntersections) == "" ? new AsGivenCandidate { Result = byGiven } : null;
            }
            // (resolve_exactly compares with the mesh it is given; what it sets is put back, the caller takes the outputs from the candidate)
            var keep = (inputSolid, inputSolidOf, ExactResolveReason, ExactResolveRounding, SeparatedRounding, ThinComponentsRemoved, ThinComponentsArea, RepairVolumeIoU);
            refusedAsGiven = resolves == null || RejectTopologyChange ? null : MeshRobustRepairResolves.Key(given);     // (the topology is compared with From)
            DMesh3 res = resolve_exactly(c.From, given, true);
            refusedAsGiven = null;
            AsGivenCandidate oriented = res == null ? null : new AsGivenCandidate { From = c.From, Result = res, Thin = ThinComponentsRemoved, ThinArea = ThinComponentsArea / frameAreaBack(),
                Rounding = ExactResolveRounding, Separated = SeparatedRounding };
            (inputSolid, inputSolidOf, ExactResolveReason, ExactResolveRounding, SeparatedRounding, ThinComponentsRemoved, ThinComponentsArea, RepairVolumeIoU) = keep;
            return oriented;
        }

        // the refused results in turn, each first as the input as given orients it: the attempts were oriented by the reading, and a cavity wall that only the
        // input as given shows to be one was turned outward and the cavity filled. A part with holes can be turned the wrong way by it, so the result as it is
        // comes next (lazy: resolved again only if none before was accepted; a copy of the list, as oriented_as_given may add to it)
        IEnumerable<AsGivenCandidate> as_given_in_turn(DMesh3 given)
        {
            foreach (AsGivenCandidate c in asGivenCandidates.ToArray()) {
                AsGivenCandidate oriented = oriented_as_given(c, given);
                if (oriented != null)
                    yield return oriented;
                yield return c;
            }
        }

        // the first of the refused results that agrees with the input as given becomes the result (true); input: the input copy of this apply_core()
        bool accept_as_given(DMesh3 input, DMesh3 reference)
        {
            // (without a welded copy the two references are the same)
            if (asGivenCandidates.Count == 0 || ReferenceEquals(input, reference))
                return false;
            DMesh3 flatOut = WithoutFlatSheets(input);
            var asGiven = solid_of(flatOut);
            MeshRepairMetrics.SolidReference reading = input_solid(reference);
            List<MeshRobustRepairLostParts.Part> parts = NoLostPartCheck ? null : MeshRobustRepairLostParts.Parts(input);
            bool accepted = false;
            var judged = new List<DMesh3>();
            foreach (AsGivenCandidate c in as_given_in_turn(flatOut)) {
                if (CancelF())
                    break;
                // (refused above; the topology is compared with From, the only check that asks for more than the result)
                if (RejectTopologyChange == false && resolves != null && judged.Exists(m => same_mesh(m, c.Result))) {
                    ++resolves.RepeatedResults;
                    continue;
                }
                judged.Add(c.Result);
                MeshRepairMetrics.SolidReference solid = unoriented_solid(c.Result);
                double iou;
                if (volume_check_against(asGiven, solid, out iou) != "" || MeshRepairMetrics.LosesInsideOutParts(reading, asGiven, solid, 1 - MinVolumeIoU)
                    || MeshRepairMetrics.LosesAPartOrCavity(reading, solid))
                    continue;
                // (the checks Apply() makes of its result at the end, so that none of them refuses this one where a fallback would have passed)
                if (MeshRobustRepairLostParts.FirstLost(parts, c.Result) != null || (lostPartInput != null && lost_part(lostPartInput, c.Result)))
                    continue;
                if (c.From != null && topology_changed(c.From, c.Result) && RejectTopologyChange)
                    continue;
                Mesh = c.Result;
                RepairVolumeIoU = iou;
                ResultReason = "";
                AcceptedAsGiven = true;
                UsedExactResolve = c.From != null;
                UsedInput = ReferenceEquals(c.From, reference);
                fillsInResult = c.From != null && ReferenceEquals(c.From, repairedMesh);
                resultIsInput = !fillsInResult;
                if (c.From == null) {
                    FallbackReason = "";
                } else {
                    ExactResolveReason = "";
                    ExactResolveRounding = c.Rounding;
                    SeparatedRounding = c.Separated;
                    ThinComponentsRemoved = c.Thin;
                    ThinComponentsArea = c.ThinArea * frameAreaBack();
                }
                accepted = true;
                break;
            }
            if (accepted == false || UsedExactResolve == false) {
                TopologyChanged = false;
                GenusBefore = GenusAfter = double.NaN;
            }
            end_phase("as_given");
            return accepted;
        }
        // KeepExactOnLoss, after apply_core() returned ok: does one of the refused exact results take the place of the fallback's result in Mesh?
        // It may close the holes of the input as widely as the fallback did, and must lack nothing, or at most half as much
        bool keep_exact_on_loss(bool ok)
        {
            if (KeepExactOnLoss == false || ok == false || asGivenCandidates.Count == 0 || (UsedSolidify == false && UsedAlphaWrap == false) || CancelF())
                return ok;
            DMesh3 input = coreInput, fallback = Mesh;
            // (ResultPath is set at the end of Apply(). Both by the tolerance of the fallback, whose surface lies off the input by a cell)
            double stage = stage_term(UsedAlphaWrap ? ResultPaths.AlphaWrap : ResultPaths.Solidify), tol = lost_area_tolerance(input, stage);
            Func<Vector3d, bool> nested = MeshRobustRepairLoss.HasToBeSolid(true, fallback);
            // (a fallback without a part of the input is refused by Apply() at the end, and stays so: what the exact result lacks would pass there)
            if (CancelF() == false && misses_a_part(input, fallback) == false) {
                AsGivenCandidate best = best_refused(input, fallback, nested, far_surface(input, fallback, tol), Math.Max(MeshRobustRepairLoss.MaxShare, far_surface(fallback, input, tol)), tol);
                if (best != null) {
                    filledOpenSpace = MeshRobustRepairLoss.OpenSpace(input, best.Result, fallback, tol, out _) > OpenSpaceMarkShare;
                    put_refused(best);
                    replacedResult = fallback;
                    replacedStage = stage;
                }
            }
            end_phase("keep_exact");
            return CancelF() == false;
        }
        double near_layer(DMesh3 input)
        {
            return LayersCountAsLost ? 0 : MeshRobustRepairLoss.Layer * MeshRepairMetrics.LargestPartDiagonal(input);
        }
        // the refused result that lacks least of the input, at most MaxShare or half as much as the fallback; null if there is none. Farther than tolOff from the other mesh: at most the share mostNew of its surface, and of the
        // input's, inside of the solid too, inner + InnerShare
        AsGivenCandidate best_refused(DMesh3 input, DMesh3 fallback, Func<Vector3d, bool> nested, double inner, double mostNew, double tolOff)
        {
            double tol = lost_area_tolerance(input, 0), layer = near_layer(input), lossOfFallback = double.NaN;
            var close = new List<KeyValuePair<double, AsGivenCandidate>>();
            List<MeshRobustRepairLostParts.Part> parts = null;
            var judged = new List<DMesh3>();
            foreach (AsGivenCandidate c in asGivenCandidates) {
                if (CancelF())
                    return null;
                if (judged.Exists(m => same_mesh(m, c.Result)))
                    continue;
                judged.Add(c.Result);
                // (the fast questions first. The second: the wall of a hollow space with large holes: filled, all of its surface lies in the solid, and the winding number of the input does not decide in it)
                if (far_surface(c.Result, input, tolOff) > mostNew || far_surface(input, c.Result, tolOff) > inner + InnerShare)
                    continue;
                double loss = MeshRobustRepairLoss.Share(input, c.Result, tol, CancelF, true, nested, layer);
                // (the fallback's only where it is needed: its mesh is the largest one)
                if (loss > MeshRobustRepairLoss.MaxShare) {
                    if (double.IsNaN(lossOfFallback))
                        lossOfFallback = MeshRobustRepairLoss.Share(input, fallback, tolOff, CancelF, true, nested, layer);
                    if (loss > 0.5 * lossOfFallback)
                        continue;
                }
                close.Add(new KeyValuePair<double, AsGivenCandidate>(loss, c));
            }
            // (then those that take long, from the best one on, until one passes them all; OrderBy keeps the order of equal ones)
            foreach (AsGivenCandidate c in close.OrderBy(k => k.Key).Select(k => k.Value)) {
                if (CancelF())
                    return null;
                if (MeshRobustRepairLoss.FillsEmpty(input, c.Result, fallback, tolOff) || MeshRobustRepairLoss.EmptiesAPart(input, c.Result, fallback))
                    continue;
                if (c.From != null && RejectTopologyChange && topology_changed(c.From, c.Result))
                    continue;
                // (what Apply() refuses at the end, where the fallback's result may pass)
                parts = parts ?? (NoLostPartCheck ? new List<MeshRobustRepairLostParts.Part>() : MeshRobustRepairLostParts.Parts(input));
                if (MeshRobustRepairLostParts.FirstLost(parts, c.Result) != null || (lostPartInput != null && lost_part(lostPartInput, c.Result))
                    || fills_more_hollows(input, c.Result, fallback) || digs_a_hollow(input, c.Result, fallback))
                    continue;
                return CancelF() ? null : c;
            }
            return null;
        }
        void put_refused(AsGivenCandidate c)
        {
            Mesh = c.Result;
            ResultReason = "";
            ExactKeptOnLoss = true;
            UsedSolidify = UsedAlphaWrap = UsedInput = false;
            fillsInResult = c.From != null && ReferenceEquals(c.From, repairedMesh);
            resultIsInput = !fillsInResult;
            WrapMissingVolumeShare = double.NaN;
            UsedExactResolve = c.From != null;
            if (c.From == null)
                return;
            ExactResolveRounding = c.Rounding;
            SeparatedRounding = c.Separated;
            ThinComponentsRemoved = c.Thin;
            ThinComponentsArea = c.ThinArea * frameAreaBack();
        }
        // the check for hollow spaces at the end of Apply(), with the walls put back as there. Without RefuseFilledHollows the result may fill those that the fallback fills, too
        bool fills_more_hollows(DMesh3 input, DMesh3 result, DMesh3 fallback)
        {
            DMesh3 reading = (coreInputWasGiven ? givenHollows ?? givenWelded : null) ?? input;
            if (MeshRobustRepairHollows.HasInnerShell(reading) == false)
                return false;
            bool cancelled = false;
            Func<DMesh3, DMesh3> withWalls = m => {
                if (NoHollowsPutBack)
                    return m;
                DMesh3 w = with_hollow_walls(reading, input, m, false, out _, out bool c);
                if (c) cancelled = true;
                return w ?? m;
            };
            DMesh3 walled = withWalls(result);
            if (cancelled)
                return true;
            MeshRobustRepairHollows.Counts counts = hollow_counts(reading, input, walled);
            if (counts.Cancelled)
                return true;
            // (not by the number: one filled in exchange for another, smaller one is a loss)
            if (counts.Filled <= counts.Thin)
                return false;
            if (RefuseFilledHollows)
                return true;
            DMesh3 fallbackWalled = withWalls(fallback);
            if (cancelled)
                return true;
            return MeshRobustRepairHollows.FillsAnother(reading, input, walled, fallbackWalled);
        }
        // is a loop of an open part that crosses itself empty in the result and solid in the fallback? (inside of a body, a loop that runs backwards)
        bool digs_a_hollow(DMesh3 input, DMesh3 result, DMesh3 fallback)
        {
            if (MeshRobustRepairHollows.HasInnerShell(result) == false)
                return false;
            MeshRobustRepairHollows.Counts dug = MeshRobustRepairHollows.Count(result, result, fallback);
            return dug.Filled > dug.Thin && MeshRobustRepairPartSigns.EmptiesALoop((coreInputWasGiven ? givenWelded : null) ?? input, result, fallback);
        }
        // the share of the surface of a that lies farther than tol from b, wherever (1: not measured)
        double far_surface(DMesh3 a, DMesh3 b, double tol)
        {
            MeshRobustRepairLostArea.Report rep = tol > 0 ? MeshRobustRepairLostArea.Measure(a, b, tol, true, CancelF, outsideArea: false, farthest: false) : null;
            return rep != null && rep.InputArea > 0 ? rep.LostArea / rep.InputArea : 1;
        }
        // KeepExactOnLoss: the share of the input's surface, inside of the solid too, that a refused result may lack more than the fallback's
        const double InnerShare = 1e-3;

        // ResolveOpenInputs: the exact resolve with the nonzero rule, of the repair stage's result and then of the mesh the fallbacks start from, is the result (true)
        bool resolve_open_input(DMesh3 input, DMesh3 repaired, DMesh3 reference)
        {
            // (only the repair stage's result: the input itself can be resolved only if it is closed, and then the attempts before accepted its resolve by the
            // winding number, unless a check failed that the nonzero rule does not change; resolve_with_more_surface sees to the rest)
            DMesh3 exact = repaired.TriangleCount > 0 ? resolve_nonzero(input, repaired, reference, null) : null;
            end_phase("open");
            if (exact == null)
                return false;
            Mesh = exact;
            UsedExactResolve = ResolvedOpenInput = true;
            UsedInput = false;
            fillsInResult = true;
            resultIsInput = false;
            ResultReason = "";
            return true;
        }
        /// <summary>
        /// ResolveOpenInputs: an accepted exact result that lacks more than this share of the input's surface (on the outside, MeshRobustRepairLostArea) is
        /// compared with the resolve by the nonzero rule, which replaces it where it lacks at most half of that
        /// </summary>
        internal const double OpenLostShare = 1e-3;
        // the resolve by the nonzero rule where the accepted result exact (of from) silently lost surface: the volume check judges by the same reading of the
        // input that dropped it, so it cannot see that. null: exact stays, with its outputs
        DMesh3 resolve_with_more_surface(DMesh3 input, DMesh3 from, DMesh3 reference, DMesh3 exact)
        {
            double tol = lost_area_tolerance(input, 0);
            if (!(tol > 0))
                return null;
            MeshRobustRepairLostArea.Report lost = MeshRobustRepairLostArea.Measure(input, exact, tol, true, CancelF, farthest: false);
            if (lost == null || !(lost.LostOutsideArea > OpenLostShare * lost.InputArea))
                return null;
            return resolve_nonzero(input, from, reference, (res) => {
                MeshRobustRepairLostArea.Report now = MeshRobustRepairLostArea.Measure(input, res, tol, true, CancelF, farthest: false);
                return now != null && now.LostOutsideArea <= 0.5 * lost.LostOutsideArea;
            });
        }
        // the exact resolve of from by the nonzero rule, if it passes its checks, those Apply() makes of its result at the end (as in accept_as_given: where they
        // refuse this one, another may pass) and accept; otherwise null, and the outputs of the attempts before stay
        DMesh3 resolve_nonzero(DMesh3 input, DMesh3 from, DMesh3 reference, Func<DMesh3, bool> accept)
        {
            string reason = ExactResolveReason;
            double iou = RepairVolumeIoU, thinArea = ThinComponentsArea, genusBefore = GenusBefore, genusAfter = GenusAfter;
            int thin = ThinComponentsRemoved;
            bool topology = TopologyChanged;
            MeshRoundingRepair rounding = ExactResolveRounding, separated = SeparatedRounding;
            // (resolve_exactly refuses a result without a far part itself)
            DMesh3 exact = resolve_exactly(from, reference, false, false, true);
            if (exact != null
                && (NoLostPartCheck || MeshRobustRepairLostParts.FirstLost(MeshRobustRepairLostParts.Parts(input), exact) == null)
                && (accept == null || accept(exact)))
                return exact;
            ExactResolveReason = reason;
            RepairVolumeIoU = iou;
            ThinComponentsRemoved = thin;
            ThinComponentsArea = thinArea;
            TopologyChanged = topology;
            GenusBefore = genusBefore;
            GenusAfter = genusAfter;
            ExactResolveRounding = rounding;
            SeparatedRounding = separated;
            return null;
        }
        MeshRepairMetrics.SolidReference inputSolid;
        DMesh3 inputSolidOf;
        // the reference of the last apply_core() that worked on the input as given, and its state; null: it worked on another mesh
        DMesh3 coreReference;
        int coreReferenceStamp;
        // RawInputReference: the input copy of the apply_core() attempt (after CapCurvedSheets) and its solid, and the reference it replaces in the checks
        DMesh3 rawReferenceMesh, rawReferenceFor;
        MeshRepairMetrics.SolidReference rawReferenceSolid;
        /// <summary> triangles of the reference mesh of the last volume check (for tests) </summary>
        internal int VolumeReferenceTriangles;
        // the solid of m, from its oriented copy, with and without the kept data. Not the reading of #3132 (SolidReference without a function: welded, every triangle turned to its neighbours), where
        // triangles of m disagree in orientation: m is that reading already, or it is the input as given (RawInputReference, AcceptInputAsGiven), which is asked because that reading says no
        MeshRepairMetrics.SolidReference solid_of(DMesh3 m) { return new MeshRepairMetrics.SolidReference(m, oriented_copy); }
        // the input's solid of the volume checks, once per Apply(): its flat open components left out (WithoutFlatSheets, #2010)
        MeshRepairMetrics.SolidReference input_solid(DMesh3 input)
        {
            if (inputSolid == null || inputSolidOf != input) {
                inputSolid = solid_of(WithoutFlatSheets(input));
                inputSolidOf = input;
            }
            return inputSolid;
        }
    }
}
