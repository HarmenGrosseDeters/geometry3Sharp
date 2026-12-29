using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Numerics;
using System.Threading;
using g3;

namespace gs
{
    public partial class SolidBooleanPipeline
    {
        // Non-finite coordinates provably fail in ExactMeshBoolean.prepare_input regardless of SafeRounding/operation:
        // refuse upfront with exact input and vertex witness.
        bool allInputsFinite(Stopwatch total)
        {
            for (int i = 0; i < Inputs.Count; ++i) {
                int badVid = FindFirstNonFiniteVertex(Inputs[i]);
                if (badVid >= 0) {
                    nonFiniteInputIndex = i;
                    nonFiniteVertexId = badVid;
                    return fail(PipelineStatus.InvalidInput, "input " + i + " has a non-finite coordinate at vertex " + badVid, total);
                }
            }
            return true;
        }

        // sheetRoute: open tools of a Difference without a stated role are sheets (autoSheet)
        bool computeOnce(Stopwatch total, bool sheetRoute)
        {
            Result = null;
            ResultProvenance = null;
            Sources = null;
            Error = null;
            Status = PipelineStatus.NotComputed;
            BooleanStatus = ExactMeshBoolean.BooleanStatus.NotComputed;
            SheetReason = ExactMeshBoolean.SheetRefusal.None;
            Report = new SolidBooleanReport();
            Report.Route = route;
            Report.SheetExtensions = sheetExt;
            runStart = route.Count;
            refusedInput = -1;
            autoSheet = null;
            autoRefusal = ExactMeshBoolean.SheetRefusal.None;
            autoRefusalRouted = false;
            roundingRan = false;
            roundingExplained = 0;
            roundingThinParts = 0;
            roundingMeasureMs = 0;
            roundingBound = 0;
            exactQtyMeasured = false;
            exactRoundedVolume = 0;
            exactQtyMeasureMs = 0;
            topoMeasured = false;
            topoMeasureMs = 0;
            exactTopo = default(TopologySnapshot);
            roundedTopo = default(TopologySnapshot);
            preReduceTopo = default(TopologySnapshot);
            reducedTopo = default(TopologySnapshot);
            VerificationSamples = 0;
            VerificationFallbacks = 0;
            batchNormAabbs = null;
            batchRootRoundingRemoved = -1;
            batchRootRoundingExplained = 0;
            batchThinComponentsKept = -1;
            batchExactQtyMs = 0;
            batchTopoMs = 0;
            batchVerificationFailures = null;
            resetRemediationContext();

            if (!validateOptions(total))
                return false;

            if (!allInputsFinite(total))
                return false;

            // 1. the snap to InputGrid (on copies), then the cheap check per input
            var clock = Stopwatch.StartNew();
            int n = Inputs.Count;
            List<DMesh3> given = Inputs;
            if (InputGrid > 0)
                grid = InputGrid;       // (a run before this one in the same Compute may have set it to 0, below)
            if (grid > 0) {
                given = new List<DMesh3>(n);
                for (int i = 0; i < n; ++i) {
                    int moved;
                    given.Add(InputGrid > 0 ? snapInputToGrid(i, out moved) : Snapped(Inputs[i], grid, out moved));
                    Report.InputSnappedVertices += moved;
                }
                if (InputGrid > 0)
                    given = unsnapIfFolded(given);
            }
            Report.InputTriangles = new int[n];
            Report.InputClosed = new bool[n];
            bool anyOpen = false;
            for (int i = 0; i < n; ++i) {
                Report.InputTriangles[i] = Inputs[i].TriangleCount;
                Report.InputClosed[i] = ExactMeshBoolean.IsWindingClosed(given[i]);
                // the sheet route: an open tool of a Difference whose role is not stated (not when ThickenOpenSheet is explicitly requested)
                if (sheetRoute && InputRepair != InputRepairModes.ThickenOpenSheet && Operation == ExactMeshBoolean.Operations.Difference && i > 0 && !Report.InputClosed[i] && (InputRoles == null || i >= InputRoles.Count)) {
                    if (autoSheet == null)
                        autoSheet = new bool[n];
                    autoSheet[i] = true;
                }
                // (a sheet is open by role: not an open input to refuse or repair)
                anyOpen |= !Report.InputClosed[i] && !isSheet(i);
            }
            // (a cancel during the snap and its check, which can be long, wins over the refusals below: ThinInput, DropThinInsideOut's work)
            if (Cancellation.IsCancellationRequested) {
                Report.InputCheckMilliseconds = clock.ElapsedMilliseconds;
                return fail(PipelineStatus.Cancelled, "cancelled", total);
            }
            // the thin inside-out components of the closed inputs (#1555): dropped from copies before the boolean
            if (!AllowInsideOutInputs && Orientation != ExactMeshBoolean.OrientationModes.ByNesting) {
                var solid = new bool[n];
                for (int i = 0; i < n; ++i)
                    solid[i] = Report.InputClosed[i] && !isSheet(i);
                given = DropThinInsideOut(given, solid, Report.DroppedInsideOutComponents);
            }
            // the inputs thinner than MinThickness; active: the indices of the inputs the boolean gets
            var active = new List<int>(n);
            for (int i = 0; i < n; ++i)
                active.Add(i);
            if (MinThickness > 0) {
                var thin = new bool[n];
                for (int i = 0; i < n; ++i) {
                    // (a surface has no volume: it is not thin. Only by a stated role: an open tool that the route would try as a sheet is
                    // measured as before the route, so MinThickness and ThinInputs keep their meaning for it)
                    // (an input without triangles has no thickness to judge: it is the empty solid, not a thin one)
                    if (statedSheet(i) || Inputs[i].TriangleCount == 0)
                        continue;
                    double v, a;
                    MeasureInput(given[i], out v, out a);
                    double t = a > 0 ? 2 * Math.Abs(v) / a : 0;
                    if (t < MinThickness) {
                        thin[i] = true;
                        Report.ThinInputs.Add(new SolidBooleanThinInput { Index = i, Volume = v, Area = a, Thickness = t, Closed = Report.InputClosed[i] });
                    }
                }
                if (Report.ThinInputs.Count > 0 && ThinInputs == ThinInputModes.Refuse)
                    return fail(PipelineStatus.ThinInput, Report.ThinInputs.Count + " input(s) thinner than MinThickness, the first: input " + Report.ThinInputs[0].Index, total);
                if (Report.ThinInputs.Count > 0 && ThinInputs == ThinInputModes.TreatAsEmpty) {
                    active.RemoveAll(i => thin[i]);
                    if (Operation == ExactMeshBoolean.Operations.Intersection || (Operation == ExactMeshBoolean.Operations.Difference && thin[0]) || active.Count == 0) {
                        Report.InputCheckMilliseconds = clock.ElapsedMilliseconds;
                        return emptyResult("an input thinner than MinThickness was treated as empty (ThinInputs), so the " + Operation + " is empty", total);
                    }
                }
            }
            Report.InputCheckMilliseconds = clock.ElapsedMilliseconds;
            if (Cancellation.IsCancellationRequested)
                return fail(PipelineStatus.Cancelled, "cancelled", total);

            // 2. the boolean; an input that fails the check is tried as it is first (with Orientation = AreaMajority the boolean reorients flipped triangles, which the
            // check counts as open), and repaired only if the boolean refuses it
            // (SheetExtension: the extended sheets stand in for the sheets, after the measures above, which are those of the inputs as given; on the grid of InputGrid like the others)
            List<DMesh3> src = given;
            if (extended != null && extended.Count > 0) {
                src = new List<DMesh3>(given);
                foreach (KeyValuePair<int, DMesh3> e in extended) {
                    int moved;
                    src[e.Key] = grid > 0 ? Snapped(e.Value, grid, out moved) : e.Value;
                }
            }
            List<DMesh3> used = src;
            if (active.Count < n) {
                used = new List<DMesh3>(active.Count);
                foreach (int i in active)
                    used.Add(src[i]);
                anyOpen = false;
                foreach (int i in active)
                    anyOpen |= !Report.InputClosed[i] && !isSheet(i);
            }
            // the sheet route of this run: the routed tools that the boolean gets (one left out as thin is not routed)
            if (autoSheet != null) {
                bool any = false;
                foreach (int i in active) {
                    if (autoSheet[i] == false)
                        continue;
                    any = true;
                    step("SheetRole", i, "input " + i + " is not closed and a tool of the Difference, and InputRoles states no role for it",
                        "input " + i + " is handed to the boolean as a sheet (an oriented cutting surface): not repaired, the first input is cut along it");
                }
                if (any == false)
                    autoSheet = null;
            }
            ExactMeshBoolean op;
            DMesh3 mesh;
            bool thinOnly;
            double batchMeanDeg;
            int batchGroupSize;
            batchNormAabbs = null;
            batchRootRoundingRemoved = -1;
            batchRootRoundingExplained = 0;
            batchThinComponentsKept = -1;
            batchExactQtyMs = 0;
            batchTopoMs = 0;
            batchVerificationFailures = null;
            bool batchedRun = false;
            if (BatchUnion != BatchUnionModes.Off && shouldBatchUnion(used, active, anyOpen, out batchMeanDeg, out batchGroupSize)) {
                batchedRun = true;
                if (!runBatchUnion(used, active, batchMeanDeg, batchGroupSize, total, out op, out mesh, out thinOnly))
                    return false;
            } else {
                clock.Restart();
                op = runBoolean(used, active);
                Report.BooleanMilliseconds = clock.ElapsedMilliseconds;
                BooleanStatus = op.Status;
                // (the sheet role refused with an open tool that was made a sheet here: Compute runs again without the route)
                if (autoSheet != null && op.Status == ExactMeshBoolean.BooleanStatus.SheetRefused) {
                    autoRefusal = op.SheetReason;
                    autoRefusalText = op.Error;
                    // (the witness is the refused sheet's index among the inputs the boolean got: active maps it to the pipeline's index)
                    autoRefusalRouted = op.SheetWitnessMesh >= 0 && op.SheetWitnessMesh < active.Count && autoSheet[active[op.SheetWitnessMesh]];
                    refusedInput = op.SheetWitnessMesh >= 0 && op.SheetWitnessMesh < active.Count ? active[op.SheetWitnessMesh] : -1;
                    captureSheetWitness(op);
                    return fail(PipelineStatus.BooleanFailed, op.Status + ": " + op.Error, total);
                }
                if (anyOpen && op.Status == ExactMeshBoolean.BooleanStatus.OpenInput) {
                    if (InputRepair == InputRepairModes.Refuse) {
                        step("Refused", -1, "an input is not closed and InputRepair is Refuse", "no result (Status OpenInput)");
                        var open = new List<string>();
                        // (the boolean's own verdict, by this pipeline's indices: InputClosed also counts an input with flipped
                        // triangles as open, which the boolean accepts with Orientation = AreaMajority)
                        for (int k = 0; k < active.Count; ++k)
                            if (op.ExactWinding != null && k < op.ExactWinding.Length && !op.ExactWinding[k] && !isSheet(active[k]))
                                open.Add(active[k].ToString(System.Globalization.CultureInfo.InvariantCulture));
                        if (open.Count == 0)
                            return fail(PipelineStatus.OpenInput, "an input is not closed (InputRepair is Refuse): " + OpenInputText, total);
                        return fail(PipelineStatus.OpenInput, (open.Count == 1 ? "input " : "inputs ") + string.Join(", ", open) + (open.Count == 1 ? " is" : " are") +
                            " not closed (InputRepair is Refuse). State what the input is: an open cutting surface used as the tool of a Difference gets the role Sheet (InputRoles); " +
                            "a solid with holes can be repaired (InputRepair = AutoRepair or AutoRepairThenRobust; a repair of a cutting surface cuts nothing)", total);
                    }
                    // (the boolean refuses an input that IsWindingClosed accepts: nothing to repair)
                    if (!anyOpen)
                        return fail(PipelineStatus.OpenInput, op.Error, total);
                    used = new List<DMesh3>(used);
                    clock.Restart();
                    for (int k = 0; k < active.Count; ++k) {
                        int i = active[k];
                        // (nor one that is closed once its flipped triangles agree, which InputClosed counts as open: the boolean's own verdict,
                        // as above. Orientation decides about it, no repair does. A sheet stored twice is open, though turning one copy closes it)
#pragma warning disable G3EXP005
                        if (Report.InputClosed[i] || isSheet(i) || (op.ExactWinding != null && op.ExactWinding[k] && MeshMiteredOffset.ClosesByFoldingASheet(given[i]) == false))
#pragma warning restore G3EXP005
                            continue;
                        DMesh3 repaired;
                        SolidBooleanInputRepair r = repair(i, given[i], out repaired);
                        if (r == null && Cancellation.IsCancellationRequested)
                            return fail(PipelineStatus.Cancelled, "cancelled", total);
                        if (r == null) {
                            lastOpenRepairFailedInput = i;
                            step("Refused", i, "input " + i + " is not closed and no allowed repair closed it (InputRepair = " + InputRepair + ")" + refusalSuffix(), "no result (Status OpenInput)");
                            return fail(PipelineStatus.OpenInput, "input " + i + " is not closed and no allowed repair closed it" + refusalSuffix(), total);
                        }
                        Report.RepairedInputs.Add(r);
                        step("InputRepair", i, "input " + i + " is not closed and the boolean refuses it as open (InputRepair = " + InputRepair + ")",
                            "closed by " + r.Method + " on a copy, " + r.TrianglesBefore + " -> " + r.TrianglesAfter + " triangles" + innerShellsText(r)
                            + (hollowsMade > 0 ? "; the thickened surface encloses " + hollowsMade + " hollow space(s): the input may be meant as a solid" : "")
                            + (sheetsTwice > 0 ? "; " + sheetsTwice + " part(s) have a sheet stored twice the same way round" : "")
                            + (r.UnclearHollowSpaces > 0 ? "; " + r.UnclearHollowSpaces + " component(s) filled that may be hollow spaces" : "")
                            + (lastClosedInput == i && lossyCopy != null ? "; " + lossyCopy + ", so the result is compared with the inputs as given" : ""));
                        // (a MeshAutoRepair copy that self-intersects where the input did not: the repair crosses the input, eg the fill of the
                        // boundary of an open sheet; such a copy is not the solid the input was meant to bound, see InputRepairModes.AutoRepair)
                        if (r.Method == "MeshAutoRepair") {
                            int added = repairSelfIntersections(given[i], repaired);
                            Report.RepairMilliseconds = clock.ElapsedMilliseconds;
                            if (added < 0)
                                return fail(PipelineStatus.Cancelled, "cancelled", total);
                            if (added > 0) {
                                lastOpenRepairFailedInput = i;
                                step("Refused", i, "MeshAutoRepair closed input " + i + " into a self-intersecting mesh (" + added + " pairs; the input as given has none)", "no result (Status OpenInput)");
                                return fail(PipelineStatus.OpenInput, "input " + i + " is not closed, and MeshAutoRepair closed it into a self-intersecting mesh (" + added +
                                    " pairs of its triangles meet beyond a common edge or vertex; the input as given has none): the repair (eg its fill of a hole) crosses the input. An open " +
                                    "cutting surface is not a solid; close the input before the boolean so that it bounds the intended solid", total);
                            }
                        }
                        used[k] = repaired;
                        if (Cancellation.IsCancellationRequested)
                            return fail(PipelineStatus.Cancelled, "cancelled", total);
                    }
                    Report.RepairMilliseconds = clock.ElapsedMilliseconds;
                    clock.Restart();
                    op = runBoolean(used, active);
                    BooleanStatus = op.Status;
                    Report.BooleanMilliseconds += clock.ElapsedMilliseconds;
                }
                if (op.Status == ExactMeshBoolean.BooleanStatus.Cancelled)
                    return fail(PipelineStatus.Cancelled, "cancelled", total);
                if (op.Status == ExactMeshBoolean.BooleanStatus.InconsistentOrientation || op.Status == ExactMeshBoolean.BooleanStatus.SelfIntersectingInconsistent)
                    return fail(PipelineStatus.InconsistentOrientation, op.Error, total);
                if (op.Status == ExactMeshBoolean.BooleanStatus.InvalidInput) {
                    return fail(PipelineStatus.InvalidInput, op.Error, total);
                }
                // a strict refusal whose only cause is components thinner than the bound: the rounded result is kept (the rounding
                // left no intersection, degenerate triangle or false contact, checked exactly by the repair)
                thinOnly = op.Status == ExactMeshBoolean.BooleanStatus.RoundingNotClean && OnlyThinComponents(op.Rounding);
                if (op.Rounding != null) {
                    Report.RoundingRemoved = new List<MeshRoundingRepair.RemovedComponentInfo>(op.Rounding.RemovedComponentInfos);
                    roundingRan = true;
                    Report.RoundingVolumeBefore = op.Rounding.VolumeBefore;
                    Report.RoundingVolumeAfter = op.Rounding.VolumeAfter;
                    captureRoundingDiagnostics(op.Rounding);
                }
                if (op.Status != ExactMeshBoolean.BooleanStatus.Success && !thinOnly) {
                    BooleanStatus = op.Status;
                    SheetReason = op.SheetReason;
                    if (op.Status == ExactMeshBoolean.BooleanStatus.SheetRefused && op.SheetWitnessMesh >= 0 && op.SheetWitnessMesh < active.Count)
                        refusedInput = active[op.SheetWitnessMesh];
                    captureSheetWitness(op);
                    return fail(op.Status == ExactMeshBoolean.BooleanStatus.OpenInput ? PipelineStatus.OpenInput : PipelineStatus.BooleanFailed, op.Status + ": " + (op.Status == ExactMeshBoolean.BooleanStatus.OpenInput ? OpenInputText : op.Error), total);
                }
                // (of the inputs as given: a tiny component that only the repaired copy has is a splinter of the repair, web pair 191)
                if (residueRun) {
                    if (LosesASolidOf(refusalGiven ?? used, op.Rounding, out bool dust)) {
                        BooleanStatus = ExactMeshBoolean.BooleanStatus.RoundingNotClean;
                        return fail(PipelineStatus.BooleanFailed, BooleanStatus + ": a removed piece is a whole component of an input", total);
                    }
                    if (dust && RepairOnRefusalRefuseNotConfirmed) {
                        dustRefused = true;
                        BooleanStatus = ExactMeshBoolean.BooleanStatus.RoundingNotClean;
                        return fail(PipelineStatus.BooleanFailed, BooleanStatus + ": a removed piece is a tiny whole component of an input (RepairOnRefusalRefuseNotConfirmed)", total);
                    }
                    Report.RepairVolumeNotConfirmed |= dust;
                }
                Report.InsideOutCells = op.InsideOutCells;
                Report.InsideOutUndecided = op.InsideOutUndecided;
                if (op.InsideOutCellsOfInput != null) {
                    var ioList = new List<int>();
                    for (int k = 0; k < op.InsideOutCellsOfInput.Length && k < active.Count; ++k)
                        if (op.InsideOutCellsOfInput[k] > 0)
                            ioList.Add(active[k]);
                    if (ioList.Count > 0)
                        lastInsideOutInputs = ioList;
                }
                selfPairs = op.SelfIntersectingPairs;
                if (op.WindingOutsideZeroOneOfInput != null)
                    for (int k = 0; k < op.WindingOutsideZeroOneOfInput.Length && k < active.Count; ++k)
                        if (op.WindingOutsideZeroOneOfInput[k])
                            Report.InputsWithWindingOutsideZeroOne.Add(active[k]);
                if (op.InsideOutUndecided > 0 && !AllowInsideOutInputs)
                    return fail(PipelineStatus.InsideOutInput, op.InsideOutUndecided + " component(s) of the closed inputs could not be tested for being inside-out (no ray found); set AllowInsideOutInputs to use them as they are", total);
                if (op.InsideOutCells > 0 && !AllowInsideOutInputs)
                    return fail(PipelineStatus.InsideOutInput, op.InsideOutCells + " component(s) of the closed inputs are inside-out (the winding number in front of them is negative: an empty or reversed solid, not what the surface encloses); " +
                        InsideOutAdvice(op, active, Report.RepairedInputs), total);
                mesh = thinOnly ? op.Rounding.Mesh : op.Result;
                BooleanStatus = op.Status;
                if (lastClosedInput >= 0 && lossyCopyRefused(given, active, mesh)) {
                    if (Cancellation.IsCancellationRequested)
                        return fail(PipelineStatus.Cancelled, "cancelled", total);
                    lastOpenRepairFailedInput = lastClosedInput;
                    string text = "input " + lastClosedInput + " is not closed and " + (lossyCopy != null ? "no allowed repair closed it: " + lossyCopy : "InputRepair closed it on a copy") + ", and the result does not agree with the inputs as given";
                    step("Refused", lastClosedInput, text, "no result (Status OpenInput)");
                    return fail(PipelineStatus.OpenInput, text, total);
                }
                // Verification RoundingVolume / ExactQuantities: the change of the parts that the rounding may move without a relative reading (RoundingVolumeThinChangeOf), of this
                // run's boolean result (a later run, the retry or the fallback, replaces it; its time is counted only if it is the run that is the result)
                roundingExplained = 0;
                roundingThinParts = 0;
                roundingMeasureMs = 0;
                if ((Verification & (VerificationModes.RoundingVolume | VerificationModes.ExactQuantities)) != 0 && roundingRan && op.Rounding != null) {
                    var partsClock = Stopwatch.StartNew();
                    roundingExplained = RoundingVolumeThinChangeOf(op.Rounding, mesh, out roundingThinParts);
                    roundingMeasureMs = partsClock.ElapsedMilliseconds;
                }
            }
            Report.BooleanTriangles = mesh.TriangleCount;
            if ((Verification & VerificationModes.ExactQuantities) != 0) {
                var qtyClock = Stopwatch.StartNew();
                double vMin, vMax, aMin, aMax;
                exactQtyMeasured = ComputeExactQuantities(op, out vMin, out vMax, out aMin, out aMax);
                Report.ExactVolumeMin = vMin;
                Report.ExactVolumeMax = vMax;
                Report.ExactAreaMin = aMin;
                Report.ExactAreaMax = aMax;
                exactRoundedVolume = ComponentShiftedVolume(mesh);
                exactQtyMeasureMs = batchExactQtyMs + qtyClock.ElapsedMilliseconds;
            }
            if ((Verification & VerificationModes.TopologyPreservation) != 0) {
                var topoClock = Stopwatch.StartNew();
                exactTopo = MeasureTopology(op.CertificateAssembled);
                roundedTopo = MeasureTopology(mesh);
                Report.ExactComponents = exactTopo.Components;
                Report.ExactEulerCharacteristic = exactTopo.Euler;
                Report.RoundedComponents = roundedTopo.Components;
                Report.RoundedEulerCharacteristic = roundedTopo.Euler;
                topoMeasured = true;
                topoMeasureMs = batchTopoMs + topoClock.ElapsedMilliseconds;
            }
            // the sheet route followed the orientation of the sheets as given: the share of the first input that the Difference removed goes
            // into the steps, so that a sheet oriented the other way than meant shows (the volumes in doubles: a number for the reader)
            if (autoSheet != null) {
                double before, after, area;
                MeasureInput(used[0], out before, out area);
                MeasureInput(mesh, out after, out area);
                if (Math.Abs(before) > 0) {
                    double share = Math.Max(0, Math.Min(1, 1 - Math.Abs(after) / Math.Abs(before)));
                    string text = "; the Difference removed " + (100 * share).ToString("0.##", System.Globalization.CultureInfo.InvariantCulture) + " % of the first input's volume (the part behind the sheet)";
                    for (int k = runStart; k < route.Count; ++k)
                        if (route[k].Name == "SheetRole")
                            route[k].Change += text;
                }
            }
            Report.ContactsBoolean = thinOnly ? countContacts(mesh, null) : op.Contacts;
            Report.NonManifoldEdgesBoolean = op.NonManifoldEdges;
            Report.InputDegenerateKept = batchedRun ? 0 : op.AcceptedInputDegenerates;
            Report.ThinComponentsKept = batchThinComponentsKept >= 0 ? batchThinComponentsKept : (thinOnly ? op.Rounding.ScaleDisparity : 0);
            if (MinThickness > 0) {
                Report.RemovedThinSolids = RemoveThinSolids(mesh, MinThickness);
                // (the contacts of what is left: the pair pass of PairContactsMode Auto depends on them; BooleanTriangles stays the boolean's count)
                if (Report.RemovedThinSolids.Count > 0)
                    Report.ContactsBoolean = countContacts(mesh, null);
            }
            if ((Verification & VerificationModes.TopologyPreservation) != 0) {
                if (Report.RemovedThinSolids.Count > 0) {
                    var topoClock = Stopwatch.StartNew();
                    preReduceTopo = MeasureTopology(mesh);
                    topoMeasureMs += topoClock.ElapsedMilliseconds;
                } else
                    preReduceTopo = roundedTopo;
            }

            // Verification NoInventedSurface: the boolean's result against the inputs as passed (before the reduction, see Verification)
            if ((Verification & VerificationModes.NoInventedSurface) != 0) {
                clock.Restart();
                bool measured = measureInventedSurface(mesh);
                Report.VerificationMilliseconds += clock.ElapsedMilliseconds;
                if (!measured)
                    return fail(PipelineStatus.Cancelled, "cancelled", total);
            }

            // 3. the reduction (Auto: with a copy of the boolean result if it has contacts, for the second reduction)
            bool pairAlways = PairContactsMode == PairContactsModes.On;
            DMesh3 spare = null;
            if (!pairAlways && PairContactsMode == PairContactsModes.Auto && Report.ContactsBoolean > 0 && !(MaxDeviation > 0 && MaxDeviationTwoSided)
                && !(PreserveTriangleGroups && hasGroupBoundaries(mesh))
                && (TargetTriangleCount > 0 || TargetFraction > 0 || MinEdgeLength > 0 || MaxQuadricError > 0))
                spare = new DMesh3(mesh);      // (not compacted: the same ids as the mesh of the first reduction, so the second reduction is the one of On)
            // (the mesh as the boolean left it: what the edits below changed is judged against it)
            SourceSnapshot beforeEdits = TrackSources ? snapshotEdits(mesh) : null;
            clock.Restart();
            bool editedBeforeReduction = BeforeReduction != null;
            if (BeforeReduction != null)
                BeforeReduction();
            reduce(mesh, pairAlways);
            Report.ReductionMilliseconds = clock.ElapsedMilliseconds;
            if (Cancellation.IsCancellationRequested)
                return fail(PipelineStatus.Cancelled, "cancelled", total);
            DMesh3 result = new DMesh3(mesh, true);
            DMesh3 reducedFrom = mesh;      // (result is its compact copy)
            TriangleProvenance[] opProv = thinOnly ? op.RoundingProvenance : op.ResultProvenance;
            if (TrackFaceProvenance && Report.StopReason == SolidBooleanStopReason.NotReduced && opProv != null) {
                HashSet<int> repairedSet = null;
                if (Report.RepairedInputs.Count > 0 || refusalRepaired != null) {
                    repairedSet = new HashSet<int>();
                    for (int i = 0; refusalRepaired != null && i < refusalRepaired.Length; ++i)
                        if (refusalRepaired[i])
                            repairedSet.Add(i);
                    foreach (SolidBooleanInputRepair r in Report.RepairedInputs)
                        repairedSet.Add(r.Index);
                }
                var prov = new TriangleProvenance[result.MaxTriangleID];
                for (int i = 0; i < prov.Length; ++i)
                    prov[i] = TriangleProvenance.None;
                int newTid = 0;
                foreach (int oldTid in mesh.TriangleIndices()) {
                    if (oldTid < opProv.Length && opProv[oldTid].IsValid) {
                        TriangleProvenance p = opProv[oldTid];
                        int mappedMesh = p.MeshIndex < active.Count ? active[p.MeshIndex] : p.MeshIndex;
                        // (a sheet extension only appends triangles, under ids that the input does not have: they name nothing)
                        if ((repairedSet == null || repairedSet.Contains(mappedMesh) == false) && Inputs[mappedMesh].IsTriangle(p.SourceTriangle))
                            prov[newTid] = new TriangleProvenance { MeshIndex = mappedMesh, SourceTriangle = p.SourceTriangle, Reversed = p.Reversed };
                    }
                    newTid++;
                }
                ResultProvenance = prov;
            } else if (TrackFaceProvenance && Report.StopReason == SolidBooleanStopReason.EmptyResult && result.TriangleCount == 0) {
                ResultProvenance = new TriangleProvenance[0];
            }

            // 4. the final check
            clock.Restart();
            Report.ResultTriangles = result.TriangleCount;
            // (the boolean's rounding has certified this mesh free of intersections beyond shared positions, and nothing has edited it
            // since: the final check may skip its self-intersection search where that certificate decides it, see FinalCheck)
            bool roundingCertified = !batchedRun && !thinOnly && RoundingCertifies(op, mesh) && !editedBeforeReduction && Report.RemovedThinSolids.Count == 0
                && Report.StopReason == SolidBooleanStopReason.NotReduced;      // (NotReduced: no reduction criterion is set, reduce left the mesh as it was)
            FinalCheck(result, Report, roundingCertified: roundingCertified);
            Report.FinalCheckMilliseconds = clock.ElapsedMilliseconds;

            // 5. Auto: a result that keeps contacts and is not clean is reduced a second time with pairing
            if (spare != null && Report.ContactsResult > 0 && !Report.Clean && Report.StopReason != SolidBooleanStopReason.NotReduced) {
                clock.Restart();
                Report.PairPassRan = true;
                Report.PairPassFirstTriangles = result.TriangleCount;
                SolidBooleanReport first = Report.ReductionState();
                if (BeforePairPass != null)
                    BeforePairPass();
                reduce(spare, true);
                if (Cancellation.IsCancellationRequested)
                    return fail(PipelineStatus.Cancelled, "cancelled", total);
                DMesh3 paired = new DMesh3(spare, true);
                var check2 = new SolidBooleanReport();
                FinalCheck(paired, check2, false);      // (contacts and reason decide; the crossings are counted only for a kept result)
                if ((check2.NotCleanReason.Length == 0 || check2.NotCleanReason == Report.NotCleanReason)
                    && (paired.TriangleCount < result.TriangleCount || (paired.TriangleCount == result.TriangleCount && check2.ContactsResult < Report.ContactsResult))) {
                    result = paired;
                    reducedFrom = spare;
                    Report.PairPassKept = true;
                    Report.ResultTriangles = paired.TriangleCount;
                    FinalCheck(paired, check2);
                    Report.SetFinalCheck(check2);
                } else
                    Report.SetReductionState(first);
                Report.PairPassMilliseconds = clock.ElapsedMilliseconds;
            }

            // 6. the self-contacts of the result, separated (the final check is made again if a vertex moved)
            if (SeparateSelfContacts > 0 && result.TriangleCount > 0) {
                clock.Restart();
                SeparateSelfContactsChecked(result, SeparateSelfContacts, Report, Cancellation);
                if (Cancellation.IsCancellationRequested)
                    return fail(PipelineStatus.Cancelled, "cancelled", total);
                Report.FinalCheckMilliseconds += clock.ElapsedMilliseconds;
            }

            if ((Verification & VerificationModes.TopologyPreservation) != 0) {
                var topoClock = Stopwatch.StartNew();
                reducedTopo = MeasureTopology(result);
                Report.ReducedComponents = reducedTopo.Components;
                Report.ReducedEulerCharacteristic = reducedTopo.Euler;
                topoMeasureMs += topoClock.ElapsedMilliseconds;
            }

            if (TrackSources)
                // (a batched union's op is its last merge, whose inputs are results, not Inputs)
                Sources = pipelineSources(batchedRun ? null : thinOnly ? op.RoundingSources : op.Sources, used, active, beforeEdits, reducedFrom, result);

            Result = result;
            Status = PipelineStatus.Success;
            // (the result passed the final check without any defect, and nothing changes it from here: its certificate lets a boolean
            // that takes it as an input skip its self-pairs, #2273; a result with contacts or a crossing has none)
            if (Certifiable(Report, result))
                SelfIntersectionCertificate.Issue(result);
            Report.TotalMilliseconds = total.ElapsedMilliseconds;
            return true;
        }
    }
}
