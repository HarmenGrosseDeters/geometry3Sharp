using System;
using System.Collections.Generic;
using g3;

namespace gs
{
    // The last step of a refused Apply() (#1786): a result that is refused only for a few crossing triangles, or only because separate parts of the input are missing in it, is completed: the
    // crossings are resolved exactly, the missing parts are repaired by themselves and put back. What an Apply() without this step accepts does not come here, so it stays bit for bit. The
    // completed mesh goes through every final check of apply_reported_inner() again; if one refuses it, the first refusal stands, with its mesh (but for a loose sheet that is still missing, which
    // refuses the more complete mesh)
    public partial class MeshRobustRepair
    {
        /// <summary>
        /// The result is that of the solidify, whose contour crossed itself, resolved exactly (#1786): it can cross itself in a few places where two sheets of it run closer than a cell. The
        /// rest of its surface stays as it is. Only where nothing else was clean, with ExactResolve and CheckSelfIntersections
        /// </summary>
        public bool SolidifyResolved { get; private set; }

        /// <summary>
        /// Separate parts of the input that were missing in the result (eg small ones that the grid of the solidify does not see) and were put back, each repaired by itself (#1786).
        /// Solids only: a loose sheet or the wall of a hollow space is not put back here, and refuses the result as before
        /// </summary>
        public int LostPartsPutBack { get; private set; }

        /// <summary> the resolve of the solidify result may change its volume by this share at most: the crossings of a contour are far below it </summary>
        internal const double CompletionMaxVolumeChange = 0.01;

        /// <summary> an open part above this share (SolidBooleanPipeline.OpenShare) is a sheet, not a solid with a hole: not put back </summary>
        internal const double CompletionMaxOpenShare = 0.25;

        /// <summary> (tests, benchmarks: an A/B in one build) Apply() without this step. Also set for the repair of a single part </summary>
        internal bool NoCompletion;

        /// <summary> (tests) called with what each part of the step made, before it is checked: "resolved" (the mesh without its crossings), "part" (one part), "whole" (the result with the parts) </summary>
        internal Action<string, DMesh3> CompletionTestHook;

        // what the running completion starts from (its last two: the inputs of the checks that the stages made of their own result), else null
        DMesh3 completing;
        MeshRobustRepairSolidifyGuard.Input guardParts;
        DMesh3 farPartInput;
        // the second reading of the input, with its result, where that was refused
        MeshRobustRepair secondRefused;

        bool apply_or_complete()
        {
            if (RefuseOpenSurfaces == false)
                return apply_or_complete_unrefused();
            if (refuse_surface_input())
                return false;
            // (a wrap of the file as given is thickened surface, not the solid of the file; and the refusal below needs the marks)
            InputWraps wrapInput = WrapInput;
            bool markLostSurface = MarkLostSurface;
            WrapInput = InputWraps.None;
            MarkLostSurface = true;
            DMesh3 given = copy_to_read();
            try {
                bool ok = apply_or_complete_unrefused();
                if (ok == false)
                    return false;
                // (measured after the grid step and the wrap only: the exact step can close a bent sheet into a thin fin, too)
                if (double.IsNaN(ThickenedSurfaceShare) && ResultPath != ResultPaths.PassThrough)
                    mark_thickened_surface(given);
                // (a cancel leaves the marks unmeasured: no success without them)
                if (CancelF())
                    return false;
                // (a single small sheet that is gone is named, not refused)
                if ((lossesOfAll & Losses.OpenSurface) == 0 && (ResultLosses & Losses.ThickenedSurface) == 0 && has_part_without_thickness(Mesh) == false)
                    return lost_too_much(given) == false;
                ResultReason = OpenSurfaceLost;
                return false;
            } finally {
                WrapInput = wrapInput;
                MarkLostSurface = markLostSurface;
            }
        }

        bool apply_or_complete_unrefused()
        {
            try { return apply_or_complete_with_wraps(); } finally { let_go_of_wraps(); }
        }
        bool apply_or_complete_with_wraps()
        {
            guardParts = null;
            farPartInput = null;
            secondRefused = null;
            bool completes = NoCompletion == false && TwoAnswers == false && MinVolumeIoU > 0, ok;
            fileWraps = TwoAnswers ? new List<FileWrap>() : null;
            wrapsMade = TwoAnswers ? new Counter() : null;
            closedByRepair = TwoAnswers ? new List<DMesh3>() : null;
            SecondAnswerEmptied = double.NaN;
            InputWraps wrapInput = WrapInput;
            bool measureFilled = MeasureFilledSpace;
            bool markLostSurface = MarkLostSurface;
            inputWrapFailed = wrapOfFileFailed = false;
            bool wrapsFilled = wrapInput != InputWraps.None && AlphaWrapFallback, wrapsSurfaces = wrapInput == InputWraps.SurfaceFiles || wrapInput == InputWraps.SurfaceFilesAndFailures;
            DMesh3 given = completes || TwoAnswers || RepairLostSurface || MeasureAddedSurface || MeasureFilledSpace || wrapsFilled || wrapInput == InputWraps.SurfaceFilesAndFailures ? copy_to_read() : null;
            if (given == null && markLostSurface)
                given = copy_to_read();
            // (before any repair. A finished wrap is complete, as after the attempts below)
            bool wrapped = wrapsSurfaces && wrap_surface_input();
            if (wrapsSurfaces && wrapped == false && CancelF())
                return false;
            double solidShare = SurfaceInputSolidShare;
            try {
                ok = wrapped || apply_reported() || (completes && completed(given));
                if (ok == false && stoppedBeforeNewSurface)
                    name_new_surface_needed();
            } finally {
                guardParts = null;
                farPartInput = null;
                secondRefused = null;
            }
            // (a result taken over from another instance brings that one's fields, where the option is off)
            WrapInput = wrapInput;
            MarkLostSurface = markLostSurface;
            MeasureFilledSpace = measureFilled;
            SurfaceInputSolidShare = solidShare;
            // (of the result that stands, completed or not. The attempts of RepairLostSurface have resolves of their own; a cancel ends the attempts only: the first result is complete)
            if (ok && wrapped == false && RepairLostSurface) {
                resultTree = null;          // (its attempts need the memory)
                repair_lost_surface(given);
            }
            if (wrapped == false && wrapInput == InputWraps.SurfaceFilesAndFailures && wrap_failed_input(given, ok))
                ok = true;
            if (TwoAnswers && ok == false && CancelF() == false)
                ok = take_second_answer(given);
            double filledShare = double.NaN;
            if (ok && wrapped == false && wrapsFilled)
                wrap_filled_space(given, out filledShare);
            if (ExactKeptOnLoss && (filledOpenSpace || TwoAnswers))
                ResultLosses |= Losses.OpenSpaceFilled;
            // (a wrap of the file as given has the mark already)
            if (ok && markLostSurface && (ResultLosses & Losses.ThickenedSurface) == 0 && (ResultPath == ResultPaths.Solidify || ResultPath == ResultPaths.AlphaWrap) && CancelF() == false)
                mark_thickened_surface(given);
            // (a wrap of the file as given is a solid around its surfaces: its closed spaces are no solid of the file)
            if (ok && markLostSurface && InputWrapReason == "" && ResultPath != ResultPaths.PassThrough && CancelF() == false)
                mark_divided_space(given);
            if (ok && markLostSurface && UsedAlphaWrap && CancelF() == false)
                mark_enclosed_space(given);
            lossesOfAll = ResultLosses;
            if (ok && markLostSurface && NoLostPieces == false && double.IsNaN(LostSurfaceShare) == false && CancelF() == false)
                mark_lost_pieces(given);
            measure_added_and_filled(given, measureFilled, filledShare);
            // (with RefuseOpenSurfaces its reasons come first)
            if (ok && RefuseOpenSurfaces == false && lost_too_much(given))
                // (an answer that is the wrap already would get the same wrap)
                ok = TwoAnswers && InputWrapReason == "" && replaced_by_wrap(given, measureFilled);
            // (not where the result is refused: the reason says more, and the search takes longest where much is lost)
            if (ok && markLostSurface && NoLostPieces == false && UsedAlphaWrap == false && ResultPath != ResultPaths.PassThrough && Mesh.TriangleCount > 0 && CancelF() == false)
                mark_lost_solid(given);
            // (many small losses that are together more than one can overlook. After every step that asks for a loss, and before the parts: a lost solid is named there only if its surface is not)
            Losses named = ResultLosses;
            if (ok && markLostSurface && NoLostPieces == false && (ResultLosses & (Losses.OuterSurface | Losses.OpenSurface)) == 0)
                ResultLosses |= surface_losses(SmallLossMarkShare, Losses.None);
            // (after all that names lost surface. A wrap of the file as given is a solid around its surfaces)
            if (ok && markLostSurface && InputWrapReason == "" && ResultPath != ResultPaths.PassThrough && CancelF() == false)
                mark_changed_parts(given, named);
            if (ok && markLostSurface && InputWrapReason == "" && ResultPath != ResultPaths.PassThrough && CancelF() == false)
                mark_doubtful_spaces(given);
            if (ok && markLostSurface && InputWrapReason == "" && ResultPath != ResultPaths.PassThrough && CancelF() == false)
                mark_filled_walls(given);
            // (a wrap of the file as given is asked for where closed gaps are wanted)
            if (ok && markLostSurface && UsedAlphaWrap && AlphaWrap != null && InputWrapReason == "" && (ResultLosses & Losses.NarrowSpace) == 0 && CancelF() == false)
                mark_covered_surface(given);
            // (last: a mark for the reader, no step asks for it)
            if (ResultPath == ResultPaths.None || Mesh.TriangleCount == 0)
                WallsAcrossBodies = 0;
            if (WallsAcrossBodies > 0 || WallsUnderAHole > 0)
                ResultLosses |= Losses.UnclearHollowSpace;
            NextStep = next_step(given, ok, lossesOfAll);
            resultTree = null;
            check_read_copy();
            return ok;
        }

        void measure_added_and_filled(DMesh3 given, bool measureFilled, double filledShare)
        {
            // (both measures ask the tree of the input)
            DMeshAABBTree3 givenTree = MeasureAddedSurface && measureFilled && double.IsNaN(filledShare) && ResultPath != ResultPaths.None && DisableApplyCacheOnThisThread == false
                && given.TriangleCount > 0 && CancelF() == false ? new DMeshAABBTree3(given, true) : null;
            if (MeasureAddedSurface && ResultPath != ResultPaths.None && CancelF() == false) {
                AddedSurfaceShare = added_surface_share(given, Mesh, AddedSurfaceTolerance * MeshRepairMetrics.TriangleBounds(given).DiagonalLength, givenTree);
                end_phase("added_surface");
            }
            if (measureFilled && ResultPath != ResultPaths.None && CancelF() == false) {
                FilledSpaceShare = double.IsNaN(filledShare) ? filled_space_share(given, Mesh, grid_cell(), givenTree) : filledShare;
            }
        }

        // (TwoAnswers) the result lacks too much surface: the wrap takes its place, and what was measured of the result is measured of the wrap
        bool replaced_by_wrap(DMesh3 given, bool measureFilled)
        {
            if (take_second_answer(given) == false)
                return false;
            GoneSurfaceShare = AddedSurfaceShare = FilledSpaceShare = ThickenedSurfaceShare = DividedSpaceShare = LostPieceLength = FilledPieceLength = double.NaN;
            lossesOfAll = ResultLosses;
            if (MarkLostSurface && NoLostPieces == false && double.IsNaN(LostSurfaceShare) == false && CancelF() == false)
                mark_lost_pieces(given);
            measure_added_and_filled(given, measureFilled, double.NaN);
            return lost_too_much(given) == false;
        }

        // An input whose triangles do not fit together was read in two ways (apply_reported), and both results were refused. A success of the first has to be asked, as there, whether its reading left
        // something out; then the completed second one stands if it is the better one. Whichever stands, a completed result that lacks or adds more than MeshRobustRepairLoss.ClearlyLost of the
        // solid is refused
        bool completed(DMesh3 given)
        {
            MeshRobustRepair second = secondRefused, refused = (MeshRobustRepair)MemberwiseClone();
            // (it shares the resolves of the run that is over: they must not stay with this instance)
            if (second != null)
                second.resolves = null;
            bool ok = completed_reading(new DMesh3(given));
            if (second != null || (ok && (inputTouching || MeshRobustRepairRepeats.HasRepeats(given)))) {
                double loss = ok ? result_loss(given) : double.PositiveInfinity;
                if (loss > MeshRobustRepairLoss.MaxShare && second != null && CancelF() == false) {
                    // (given as it is: the completion only asks its checks of it, which take a file that is inside out as a whole too)
                    if (second.completed_reading(new DMesh3(given)) && MeshRobustRepairLoss.IsBetter(ok, loss, second.result_loss(given, MeshRobustRepairLoss.HasToBeSolid(ok, Mesh)))) {
                        foreach (var kv in PhaseMilliseconds)
                            second.PhaseMilliseconds[kv.Key] = kv.Value + (second.PhaseMilliseconds.TryGetValue(kv.Key, out long own) ? own : 0);
                        second.RetryCountedWork += counted_work();
                        second.FullReading = false;
                        second.ResolvesAsked = ResolvesAsked;
                        second.ResolvesKept = ResolvesKept;
                        second.AsGivenRepeats = AsGivenRepeats;
                        copy_fields(second);
                        UsedFullReading = ok = true;
                    }
                }
            }
            // (a cancelled measure says 0)
            if (ok && (MeshRobustRepairLoss.Solid(given, Mesh) > MeshRobustRepairLoss.ClearlyLost || CancelF())) {
                copy_fields(refused);
                ok = false;
            }
            return ok;
        }

        // completes the refused result in Mesh; given, what it was made from, is used up. false: refused as before
        bool completed_reading(DMesh3 given)
        {
            if ((crossings_only() == false && parts_only() == false) || CancelF())
                return false;
            var refused = (MeshRobustRepair)MemberwiseClone();
            bool ok = false;
            try {
                completing = Mesh;
                Mesh = given;
                ok = apply_one_reading();
            } finally {
                completing = null;
                // (refused for a loose sheet alone, but more complete than before: that one stays)
                if (ok == false && (ResultReason != LostFarOpenPart || (SolidifyResolved == false && LostPartsPutBack == 0) || CancelF()))
                    copy_fields(refused);
                else if (ok) {
                    LostParts = new LostPart[0];
                    LostPartsSearched = false;
                }
                end_phase("completion");
            }
            return ok;
        }

        bool crossings_only()
        {
            return ExactResolve && CheckSelfIntersections && UsedSolidify && UsedAlphaWrap == false && ClusterCount == 0 && ResultReason == "self-intersections";
        }

        // (LostFarPart is also the reason of a check of the solid as a whole, which names no part)
        bool parts_only()
        {
            return (ResultReason == LostFarPart || ResultReason == LostSeparatePart || ResultReason == LostFarOpenPart) && LostParts.Count > 0;
        }

        // in place of the stages: the refused result, without its crossings. false: they cannot be removed
        bool take_refused()
        {
            Mesh = completing;
            if (ResultReason == "self-intersections") {
                DMesh3 res = without_crossings(Mesh);
                // (the guard of the solidify result once more: the resolve can join a small part to its neighbour)
                if (res == null || (guardParts != null && MeshRobustRepairSolidifyGuard.TooCoarse(guardParts, res, guard_cell(Solidify))))
                    return false;
                Mesh = res;
                SolidifyResolved = true;
                SolidifyReason = "";
            }
            ResultReason = "";
            return true;
        }

        // The mesh without its self-intersections, or null where the resolve gives no clean mesh of the same volume. m is not changed; its one defect is that it crosses itself
        DMesh3 without_crossings(DMesh3 m)
        {
            double volume = MeshConvexDecomposition.SignedVolume(m);
            for (int round = 0; round < ExactResolveRounds; ++round) {
                m = resolved(m);
                if (m != null)
                    CompletionTestHook?.Invoke("resolved", m);
                // (written so that NaN is refused)
                if (m == null || !(Math.Abs(MeshConvexDecomposition.SignedVolume(m) - volume) <= CompletionMaxVolumeChange * Math.Abs(volume)))
                    return null;
                string reason = not_clean_reason(m, true);
                if (reason == "")
                    return m;
                if (reason != "self-intersections")
                    return null;
            }
            return null;
        }

        // one exact resolve; its rounding can leave crossings again. null if there are too many of them, if it fails, or for a cancel
        internal DMesh3 resolved(DMesh3 m)
        {
            if (CancelF() || (ExactResolveMaxPairs > 0 && MeshRepairMetrics.SelfIntersectionPairsAtMost(m, ExactResolveMaxPairs).Count > ExactResolveMaxPairs))
                return null;
            var resolve = new ExactMeshBoolean(m, DMesh3.WithoutNormals(), ExactMeshBoolean.Operations.Union) { ReadOneSide = false, RefuseInsideOutInputs = false,
                SafeRounding = SafeRounding, RoundingMaxDisplacement = RoundingMaxDisplacement, RoundingUlpFactor = RoundingUlpFactor,
                RoundingAbsoluteTolerance = RoundingAbsoluteTolerance, StrictRounding = StrictRounding,
                RoundingMaxPairTests = RoundingMaxPairTests, RoundingPairTestsDefectScale = RoundingPairTestsDefectScale,
                RoundingPairTestsMaxGrowth = RoundingPairTestsMaxGrowth, RoundingConflictSearch = false, AllowOpenMeshes = true, Cancellation = Cancellation
            };
            if (resolve.Compute() == false || resolve.Result.TriangleCount == 0)
                return null;
            // (sheets that only touch have vertices at the same place after the resolve: moved apart, as after the exact resolve of the input)
            SeparateTouchingVertices(resolve.Result, SeparateFraction, null, remember_contact);
            return resolve.Result;
        }

        // The result in Mesh with the lost parts of given that are solids, each repaired by itself: Mesh is replaced if there are any and the whole is clean. A part is separate from the others,
        // but not always from the result, which can have grown around it: then it stays lost
        void put_back_lost_parts(List<MeshRobustRepairLostParts.Part> parts, DMesh3 given, MeshRobustRepairLostPartKind partKind)
        {
            DMesh3 whole = null;
            DMeshAABBTree3 tree = null;
            int count = 0;
            AxisAlignedBox3d scene = MeshRepairMetrics.TriangleBounds(given);
            foreach (MeshRobustRepairLostParts.Part part in MeshRobustRepairLostParts.AllLost(parts, Mesh)) {
                List<int> ids = part.Triangles.FindAll(given.IsTriangle);
                MeshRobustRepairLostPartKind.Kind kind = partKind.Of(ids, part.Diagonal);
                if (CancelF() || ids.Count == 0 || kind == MeshRobustRepairLostPartKind.Kind.Hollow)
                    continue;
                DMesh3 piece = new DSubmesh3(given, ids).SubMesh;
                double open = SolidBooleanPipeline.OpenShare(piece);
                // (a sheet, also one stored in two layers, which has no boundary)
                if (open > CompletionMaxOpenShare || (open == 0 && kind == MeshRobustRepairLostPartKind.Kind.Open))
                    continue;
                DMesh3 solid = separate_solid(piece, scene, part.Diagonal);
                if (solid == null)
                    continue;
                tree = tree ?? new DMeshAABBTree3(Mesh, true);
                if (Array.Exists(part.Samples, p => Math.Abs(tree.FastWindingNumber(p)) > 0.5))
                    continue;
                MeshEditor.AppendKeepingNormals(whole = whole ?? new DMesh3(Mesh), solid);
                ++count;
            }
            if (whole != null)
                CompletionTestHook?.Invoke("whole", whole);
            if (whole == null || not_clean_reason(whole, CheckSelfIntersections) != "")
                return;
            Mesh = whole;
            LostPartsPutBack = count;
        }

        // The part as a clean solid that faces outward, without triangles that are degenerate in the whole; null if its repair is refused
        DMesh3 separate_solid(DMesh3 part, AxisAlignedBox3d scene, double diagonal)
        {
            if (not_clean_reason(part, CheckSelfIntersections) != "") {
                var repair = new MeshRobustRepair(part) {
                    NoCompletion = true, MarkLostSurface = false, MinVolumeIoU = MinVolumeIoU, CheckSelfIntersections = CheckSelfIntersections, AlphaWrapFallback = false, NewSurfaceFallback = NewSurfaceFallback, CancelF = CancelF, Cancellation = Cancellation
                };
                if (repair.Apply() == false)
                    return null;
                part = repair.Mesh;
            }
            if (has_degenerate_triangles(part, scene) == false)
                return part;
            foreach (double limit in CompletionCollapse) {
                DMesh3 m = without_small_triangles(part, scene, limit, diagonal);
                if (m != null)
                    CompletionTestHook?.Invoke("part", m);
                if (m != null && MeshRepairMetrics.VolumeIoU(part, m, out _, out _) >= MinVolumeIoU)
                    return m;
            }
            return null;
        }

        /// <summary> how far a corner of a part may move at most where its small triangles are collapsed, in fractions of its diagonal: the first that gives a clean part is taken </summary>
        internal static readonly double[] CompletionCollapse = { 1e-4, 1e-2 };

        // The clean part without the triangles that NotCleanReason calls degenerate in the whole (their area is judged by the diagonal of all parts). A collapse can make a triangle cross its
        // neighbour, and the resolve of that can leave such a triangle: in turn. null if that does not end
        DMesh3 without_small_triangles(DMesh3 part, AxisAlignedBox3d scene, double limit, double diagonal)
        {
            var m = new DMesh3(part);
            for (int round = 0; m != null && round < ExactResolveRounds; ++round) {
                new MeshPostRepairCleanup(m) { ReferenceDiagonal = scene.DiagonalLength, MaxAspectRatio = double.PositiveInfinity }.Apply();
                collapse_slivers(m, limit, 5, scene.DiagonalLength, diagonal);
                m = new DMesh3(m, true);
                string reason = not_clean_reason(m, CheckSelfIntersections);
                if (reason == "" && has_degenerate_triangles(m, scene) == false)
                    return m;
                if (reason != "")
                    m = resolved(m);
            }
            return null;
        }
    }
}
