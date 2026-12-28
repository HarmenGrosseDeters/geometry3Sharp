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
        // the empty result of this run is not the exact result: the pipeline removed what the exact stage had (a component that the rounding repair
        // removed and that is not a residue, a solid that MinThickness removed, an input treated as empty)
        internal static bool RemovedSomething(SolidBooleanReport report, ThinInputModes thinInputs, ExactMeshBoolean.Operations operation)
        {
            foreach (MeshRoundingRepair.RemovedComponentInfo c in report.RoundingRemoved)
                if (c.Reason != MeshRoundingRepair.RemovalReasons.InsideOutResidue)
                    return true;
            if (report.RemovedThinSolids.Count > 0)
                return true;
            // (an input left out as thin removes volume from the result only if the result can shrink without it: a tool of a Difference cannot, so
            // the exact result is a subset of the empty one; any Union operand, the first operand of a Difference and any input of an Intersection can)
            if (thinInputs == ThinInputModes.TreatAsEmpty)
                foreach (SolidBooleanThinInput t in report.ThinInputs)
                    if (operation != ExactMeshBoolean.Operations.Difference || t.Index == 0)
                        return true;
            return false;
        }

        // the run with its steps (sheet route, Grid step, fallback); the result is checked by Compute (Verification)
        bool computeRouteAsRead(Stopwatch total)
        {
            conflictRun = false;
            conflictLeft = crossedLeft = false;
            solidsRoute = false;
            bool result = computeRoute0(total);
            if (turnSearch && Status != PipelineStatus.Cancelled && mayHavePartsToTurn(result))
                result = turnedRun(total, result);
            if (!result)
                result = conflictRetry(total);
            if (!result)
                result = repairRetry(total) || crossedRetry(total);
            else if (RepairOnRefusal && KindOf(Status, Result, Report, ThinInputs, Operation) == SolidBooleanResultKind.SolidNotClean)
                result = repairedRun(total, true) || Status == PipelineStatus.Success;
            // (the helper ran in the run that is not the result too, eg before the fallback)
            Report.SheetExtensionMilliseconds = sheetExtMs;
            return result;
        }

        // the last run of the route (ConflictSearch step): its booleans use ExactMeshBoolean.RoundingConflictSearch
        bool conflictRun;
        // a boolean of this Compute was refused with a crossing or a contact made by the rounding left
        bool conflictLeft;
        // a boolean of this Compute was refused with sheets crossed in an edge where the solid touches itself (#3379)
        bool crossedLeft;
        // the route took the Fallback step: the inputs are used as solids
        bool solidsRoute;

        // The ConflictSearch step (#2978): the route has failed with RoundingNotClean, after every step that AutomaticSteps allows, and the rounding of one of
        // its booleans left a crossing or a contact. The run is done once more on the same route, with the inputs as given (InputGrid) and the conflict search
        // of the rounding on. Only here, and not in the first run: a call that a step of before answers (the Grid step) keeps its result bit for bit.
        // True: that run is the result. False: no such run, or it failed too; then the first failure is the result, except for a cancelled run
        bool conflictRetry(Stopwatch total)
        {
            if (!conflictLeft)
                return false;
            conflictRun = true;
            try {
                return lastRun(total, "ConflictSearch", "the run is done again with the conflict search of the rounding (two vertices moved together within the displacement bound)");
            } finally {
                conflictRun = false;
            }
        }

        // The CrossedContacts step (#3379): nothing above answered, and the rounding of one of the booleans left such an edge. The run is done once more with the
        // rounding's search that moves several points around it (off in the other runs, so that a call that a step of before answers keeps its result, bit for bit).
        // Not after a ConflictSearch step, which has had that search already
        bool crossedRetry(Stopwatch total)
        {
            if (!crossedLeft || conflictLeft || Status == PipelineStatus.Cancelled)
                return false;
            conflictRun = true;
            try {
                return lastRun(total, "CrossedContacts", "the run is done again with the search of the rounding for edges where the solid touches itself with the sheets crossed (several points moved at once within the displacement bound)");
            } finally {
                conflictRun = false;
            }
        }

        // One more run on the same route, with the inputs as given (InputGrid), after the route failed with RoundingNotClean; the caller has set what differs in it.
        // True: that run is the result. False: no such run, or it failed too; then the first failure is the result, except for a cancelled run
        bool lastRun(Stopwatch total, string name, string change)
        {
            if (Status != PipelineStatus.BooleanFailed || BooleanStatus != ExactMeshBoolean.BooleanStatus.RoundingNotClean)
                return false;
            SolidBooleanReport firstReport = Report;
            string firstError = Error;
            RemediationSnapshot firstDiag = captureRemediationContext();
            var s = new SolidBooleanRouteStep { Name = name, Reason = firstError };
            route.Add(s);
            int mine = route.Count;
            bool done = compute(total, !solidsRoute);
            s.Change = change;
            // (the first run had a boolean result with a crossing or contact in it: an empty one lost its solid, as in the Grid step)
            bool destroyed = done && DestroyedByRetry(Inputs[0], Result);
            if ((done && !destroyed) || Status == PipelineStatus.Cancelled) {
                addStageTimes(Report, firstReport);
                return done;
            }
            s.Change += destroyed ? "; its result is empty although the first input is not, so it is rejected and the first failure is the result"
                : "; it failed too (" + Status + ": " + Error + "), so the first failure is the result";
            Result = null;
            ResultProvenance = null;
            route.RemoveRange(mine, route.Count - mine);
            addStageTimes(firstReport, Report);
            firstReport.TotalMilliseconds = total.ElapsedMilliseconds;
            Report = firstReport;
            Status = PipelineStatus.BooleanFailed;
            Error = firstError;
            BooleanStatus = ExactMeshBoolean.BooleanStatus.RoundingNotClean;
            SheetReason = ExactMeshBoolean.SheetRefusal.None;
            restoreRemediationContext(firstDiag);
            return false;
        }

        bool computeRoute0(Stopwatch total)
        {
            route = new List<SolidBooleanRouteStep>();
            grid = InputGrid;
            extended = null;
            sheetExt = new List<SolidBooleanSheetExtension>();
            sheetExtMs = 0;
            pendingProbe = new Dictionary<int, bool>();
            bool gridTried = false;
            noSurfaceInput = -1;
            bool done = compute(total, true);
            if (autoRefusal != ExactMeshBoolean.SheetRefusal.None) {
                ExactMeshBoolean.SheetRefusal refusal = autoRefusal;
                string text = autoRefusalText;
                int refused = refusedInput;
                bool routed = autoRefusalRouted;
                if (routed && (refusal == ExactMeshBoolean.SheetRefusal.NotSurface || refusal == ExactMeshBoolean.SheetRefusal.OrientationInconsistent)) {
                    noSurfaceInput = refused;
                    noSurfaceText = refusal + ": " + text;
                }
                // the Grid step answers a refused sheet before the tool is given up as a sheet (one try: not again after the fallback)
                if (refusal == ExactMeshBoolean.SheetRefusal.RimInsideWorkpiece) {
                    int stepsBefore = route.Count;
                    bool retried = gridRetry(total, true, "the sheet role refused: " + refusal + ": " + text, refusal, autoRefusalRouted);
                    // (one try: a step that was made, also a failed one, is the try; an option that does not answer a sheet leaves it for the failure after the fallback)
                    gridTried = route.Count > stepsBefore || retried;
                    if (retried)
                        return true;
                    if (Status == PipelineStatus.Cancelled)
                        return false;
                }
                // the sheet extension answers the sheet that is still refused, after the grid and before the tool is given up as a sheet
                if (refusal == ExactMeshBoolean.SheetRefusal.RimInsideWorkpiece && ExtensionWanted(refused, routed)) {
                    if (extensionRetry(total, refused, routed))
                        return true;
                    if (Status == PipelineStatus.Cancelled)
                        return false;
                }
                long attempt = Report.BooleanMilliseconds;
                solidsRoute = true;
                step("Fallback", -1, "the sheet role refused: " + refusal + ": " + text,
                    "the inputs are used as solids, an open one goes to InputRepair (" + InputRepair + ")", refusal);
                done = compute(total, false);
                // (the time of the refused sheet attempt is boolean time of this run)
                Report.BooleanMilliseconds += attempt;
                // (refused is no sheet where the first input is open)
                if (Status == PipelineStatus.OpenInput)
                    Error += (routed || refused <= 0 ? " (the open tool was tried as a sheet first, which refused: " : " (a sheet stated in InputRoles was refused first: ") + refusal + ": " + text + ")";
                if (!gridTried && gridFailure())
                    done = gridRetry(total, false, Error, SheetReason);
            } else if (gridFailure()) {
                // (a stated sheet: the run has no sheet that the pipeline routed, so the refusal is the stated sheet's)
                bool rim = BooleanStatus == ExactMeshBoolean.BooleanStatus.SheetRefused && SheetReason == ExactMeshBoolean.SheetRefusal.RimInsideWorkpiece;
                int refused = refusedInput;
                done = gridRetry(total, true, Error, SheetReason);
                if (!done && rim && Status != PipelineStatus.Cancelled && ExtensionWanted(refused, false))
                    done = extensionRetry(total, refused, false);
            }
            return done;
        }

        // ---- the sheet extension (SheetExtension) ----

        // Whether SheetExtension answers a refusal RimInsideWorkpiece of the sheet that is input `input` (routed: the pipeline routed it, the caller did not state it)
        bool ExtensionWanted(int input, bool routed)
        {
            if (SheetExtension == SheetExtensionModes.Off || Operation != ExactMeshBoolean.Operations.Difference || input <= 0 || input >= Inputs.Count)
                return false;
            return !routed || SheetExtension == SheetExtensionModes.AlsoAutoRoutedTools;
        }

        // the refusal RimInsideWorkpiece that the run has now, as the sheet it names (the pipeline's index) and whether the pipeline routed that sheet
        bool RimRefusal(out int input, out bool routed)
        {
            input = refusedInput;
            routed = false;
            if (autoRefusal == ExactMeshBoolean.SheetRefusal.RimInsideWorkpiece) {
                routed = autoRefusalRouted;
                return input >= 0;
            }
            return autoRefusal == ExactMeshBoolean.SheetRefusal.None && Status == PipelineStatus.BooleanFailed
                && BooleanStatus == ExactMeshBoolean.BooleanStatus.SheetRefused && SheetReason == ExactMeshBoolean.SheetRefusal.RimInsideWorkpiece && input >= 0;
        }

        // The SheetExtension step: the run has failed with the refusal RimInsideWorkpiece of the sheet `input`. The rim of that sheet is continued up to the first
        // input's surface (MeshSheetExtension, on the inputs as given) and the run is done again with the extended sheet; if that run names another sheet with the same
        // refusal that was not tried, the same for it (each sheet once). True: the run is the result. False: the helper refused, or the run with the extended sheets
        // failed too; then the first failure is the result again (with the steps of the extension, but not those of its runs), except for a cancelled run
        // (Status Cancelled). The stage times of the runs that are not the result are added to those of the one that is
        bool extensionRetry(Stopwatch total, int input, bool routed)
        {
            SolidBooleanReport firstReport = Report;
            PipelineStatus firstStatus = Status;
            string firstError = Error;
            ExactMeshBoolean.BooleanStatus firstBoolean = BooleanStatus;
            ExactMeshBoolean.SheetRefusal firstSheet = SheetReason;
            RemediationSnapshot firstDiag = captureRemediationContext();
            int mine = route.Count;
            var kept = new List<SolidBooleanRouteStep>();
            var failedRuns = new SolidBooleanReport();
            var tried = new HashSet<int>();
            var used = new SortedDictionary<int, DMesh3>();
            var attempts = new List<SolidBooleanSheetExtension>();
            bool again = true;
            while (again && ExtensionWanted(input, routed) && tried.Add(input)) {
                if (Cancellation.IsCancellationRequested) {
                    fail(PipelineStatus.Cancelled, "cancelled", total);
                    return false;
                }
                SolidBooleanSheetExtension entry = ExtendSheet(input, routed, used);
                attempts.Add(entry);
                kept.Add(route[route.Count - 1]);
                if (!entry.Applied)
                    break;
                extended = used;
                bool done = compute(total, true);
                string meets = null;
                if (done && StripsMeetOthers(used, out meets)) {
                    // (a strip is checked by the helper against the tools as they were then: another short sheet was left out, or not yet extended; the whole is checked here)
                    var s = new SolidBooleanRouteStep { Name = "SheetExtension", Reason = "the extended sheets of the run are checked against each other and the other tools", Change = "refused: " + meets + "; the run goes on without the extension", SheetReason = ExactMeshBoolean.SheetRefusal.RimInsideWorkpiece };
                    route.Add(s);
                    kept.Add(s);
                    addStageTimes(failedRuns, Report);
                    break;
                }
                if (done || Status == PipelineStatus.Cancelled) {
                    // (the retry is the result, also where it was cancelled: the time of the failed runs is time of this run)
                    addStageTimes(Report, failedRuns);
                    addStageTimes(Report, firstReport);
                    if (done)
                        foreach (SolidBooleanSheetExtension e in attempts)
                            e.InResult = e.Applied;
                    Report.SheetExtensionMilliseconds = sheetExtMs;
                    return done;
                }
                addStageTimes(failedRuns, Report);
                again = RimRefusal(out input, out routed);
            }
            // the first failure is the result: the runs with an extended sheet are dropped, their steps too (the steps of the extension stay)
            extended = null;
            Result = null;
            for (int k = route.Count - 1; k >= mine; --k)
                if (!kept.Contains(route[k]))
                    route.RemoveAt(k);
            addStageTimes(firstReport, failedRuns);
            firstReport.TotalMilliseconds = total.ElapsedMilliseconds;
            firstReport.SheetExtensionMilliseconds = sheetExtMs;
            Report = firstReport;
            Status = firstStatus;
            Error = firstError;
            BooleanStatus = firstBoolean;
            SheetReason = firstSheet;
            restoreRemediationContext(firstDiag);
            return false;
        }

        // The new triangles of each extended sheet against every other tool as the run had it (an extended sheet in full, with its strip, or the input), exact, as the helper's
        // MeetsOtherTool does. The helper checked each strip against the tools it was given then; a short sheet that was left out of them, or extended later, is covered here
        // the mesh as the run's boolean got it from the inputs: with InputGrid snapped to it (the snap moves a vertex by up to half a cell, which can make or remove a contact; ids are kept).
        // The check does not see what the run does to the inputs before that (the thin inside-out components that DropThinInsideOut removes from closed inputs), nor the repair of a solid input
        static DMesh3 FedOnce(DMesh3 m, double cell, Dictionary<int, DMesh3> cache, int index)
        {
            DMesh3 c;
            if (cell <= 0)
                return m;
            if (!cache.TryGetValue(index, out c)) {
                int moved;
                cache[index] = c = Snapped(m, cell, out moved);
            }
            return c;
        }

        DMesh3 Fed(Dictionary<int, DMesh3> cache, int index, DMesh3 m)
        {
            return FedOnce(m, grid, cache, index);
        }

        bool StripsMeetOthers(SortedDictionary<int, DMesh3> used, out string text)
        {
            var trees = new Dictionary<int, DMeshAABBTree3>();
            var fed = new Dictionary<int, DMesh3>();
            foreach (KeyValuePair<int, DMesh3> kv in used) {
                DMesh3 ext = Fed(fed, kv.Key, kv.Value);
                DMesh3 original = Inputs[kv.Key];     // (a strip triangle is one that the input does not have at that id: AppendTriangle reuses freed ids, so ids above MaxTriangleID are not the test; a snap keeps the ids)
                for (int j = 1; j < Inputs.Count; ++j) {
                    if (j == kv.Key || Inputs[j].TriangleCount == 0 || (ThinInputs == ThinInputModes.TreatAsEmpty && Report.ThinInputs.Exists(x => x.Index == j)))
                        continue;
                    DMesh3 other;
                    if (!used.TryGetValue(j, out other))
                        other = Inputs[j];
                    other = Fed(fed, j, other);
                    DMeshAABBTree3 tree;
                    if (!trees.TryGetValue(j, out tree))
                        trees[j] = tree = new DMeshAABBTree3(other, true);
                    foreach (int t in ext.TriangleIndices()) {
                        if (original.IsTriangle(t))
                            continue;
                        var a = new Triangle3d();
                        ext.GetTriVertices(t, ref a.V0, ref a.V1, ref a.V2);
                        var box = new AxisAlignedBox3d(a.V0);
                        box.Contain(a.V1); box.Contain(a.V2);
                        bool hit = false;
                        tree.DoTraversal(new DMeshAABBTree3.TreeTraversal {
                            NextBoxDF = (bx, depth) => !hit && bx.Intersects(box),
                            NextTriangleF = tid => {
                                if (hit)
                                    return;
                                var b = new Triangle3d();
                                other.GetTriVertices(tid, ref b.V0, ref b.V1, ref b.V2);
                                if (ExactTriangleIntersection.Intersects(ref a, ref b))
                                    hit = true;
                            }
                        });
                        if (hit) {
                            text = "the strip of input " + kv.Key + " meets input " + j + " (the other tools were not all there when the helper checked it)";
                            return true;
                        }
                    }
                }
            }
            text = null;
            return false;
        }

        // The helper for the sheet `input` against the first input, both as given; the tools of the Difference that the strip must not meet are the other inputs
        // (as the boolean gets them: an extended sheet of an earlier try instead of the input, an open tool without a stated role as a sheet; a tool that was left
        // out as thin is not one). On success the extended sheet is put into used. The entry is in sheetExt and the step "SheetExtension" is the last of the route
        SolidBooleanSheetExtension ExtendSheet(int input, bool routed, SortedDictionary<int, DMesh3> used)
        {
            var inv = System.Globalization.CultureInfo.InvariantCulture;
            var tools = new List<DMesh3>();
            var roles = new List<ExactMeshBoolean.InputRole>();
            for (int i = 1; i < Inputs.Count; ++i) {
                if (i == input || Inputs[i].TriangleCount == 0)
                    continue;
                if (ThinInputs == ThinInputModes.TreatAsEmpty && Report.ThinInputs.Exists(t => t.Index == i))
                    continue;
                DMesh3 tool;
                bool extendedAlready = used.TryGetValue(i, out tool);
                bool open = Report.InputClosed != null && i < Report.InputClosed.Length && !Report.InputClosed[i];
                bool stated = InputRoles != null && i < InputRoles.Count;
                ExactMeshBoolean.InputRole role = stated ? InputRoles[i] : (open ? ExactMeshBoolean.InputRole.Sheet : ExactMeshBoolean.InputRole.Solid);
                // A sheet of the Difference whose own rim is inside the workpiece (so the sheet role refuses it too) is left out of the helper's tools: the helper's last
                // check is the sheet role's cut of the extended sheet with the tools, which would refuse that other sheet's rim and so refuse this extension. It is
                // extended in its turn (the sheet role names one refused sheet at a time), and by then this sheet's extension is one of its tools, so the strips are checked
                // against each other; and the run with all extended sheets is the check of the whole
                if (!extendedAlready && role == ExactMeshBoolean.InputRole.Sheet) {
                    // (the probe is of the input as given: once per input in a Compute)
                    bool pending;
                    if (!pendingProbe.TryGetValue(i, out pending)) {
                        var probe = new MeshSheetExtension { Sheet = Inputs[i], Workpiece = Inputs[0] };
                        var probeClock = Stopwatch.StartNew();
                        bool diagnosed = probe.Diagnose();
                        sheetExtMs += probeClock.ElapsedMilliseconds;
                        pendingProbe[i] = pending = diagnosed && probe.Report.ChosenEdges > 0;
                    }
                    if (pending)
                        continue;
                }
                tools.Add(extendedAlready ? tool : Inputs[i]);
                roles.Add(role);
            }
            var op = new MeshSheetExtension { Sheet = Inputs[input], Workpiece = Inputs[0], OtherTools = tools, OtherRoles = roles, UncutSide = UncutSide };
            var clock = Stopwatch.StartNew();
            op.Compute();
            sheetExtMs += clock.ElapsedMilliseconds;
            SheetExtensionReport hr = op.Report;
            var e = new SolidBooleanSheetExtension {
                Input = input, Stated = !routed, Status = op.Status, Reason = op.Status == MeshSheetExtension.ExtensionStatus.Success ? "" : (op.Error ?? op.Status.ToString()),
                Diagonal = hr.Diagonal, Depth = hr.MaxDepth, DepthRelative = hr.MaxDepthRelative
            };
            string which = "input " + input + (routed ? ", an open tool that the pipeline routed to the sheet role," : ", a sheet stated in InputRoles,");
            string reason = which + " is refused by the sheet role with RimInsideWorkpiece (a free edge of the sheet lies inside the workpiece)";
            string change;
            if (op.Status != MeshSheetExtension.ExtensionStatus.Success)
                change = "the extension is refused: " + op.Status + ": " + e.Reason + "; the run goes on without it";
            else if (!hr.Extended)
                change = "the extension found no rim edge inside the workpiece to continue (the sheet is unchanged); the run goes on without it";
            else {
                e.Applied = true;
                e.AddedTriangles = hr.NewTriangles;
                foreach (SheetExtensionRun r in hr.Runs)
                    if (!double.IsNaN(r.StripAreaInside))
                        e.AddedArea += r.StripAreaInside;
                used[input] = op.Result;
                change = "the rim is continued up to the workpiece's surface by a strip of " + hr.NewTriangles + " triangles (the rim is at most " + e.Depth.ToString("R", inv)
                    + " inside, " + (100 * e.DepthRelative).ToString("0.###", inv) + " % of the sheet's diagonal; the strip adds " + e.AddedArea.ToString("R", inv)
                    + " of area inside the workpiece), and the run is done again with the extended sheet";
            }
            sheetExt.Add(e);
            route.Add(new SolidBooleanRouteStep { Name = "SheetExtension", Input = input, Reason = reason, Change = change, SheetReason = ExactMeshBoolean.SheetRefusal.RimInsideWorkpiece });
            return e;
        }

        // the failures of a run that the Grid step answers: the boolean's RoundingNotClean, and a stated sheet refused with its rim inside the workpiece
        bool gridFailure()
        {
            return Status == PipelineStatus.BooleanFailed && (BooleanStatus == ExactMeshBoolean.BooleanStatus.RoundingNotClean
                || (BooleanStatus == ExactMeshBoolean.BooleanStatus.SheetRefused && SheetReason == ExactMeshBoolean.SheetRefusal.RimInsideWorkpiece));
        }

        // Whether AutomaticSteps answers the failure that the run has now: Grid answers every failure of gridFailure; GridBeforeFallback the refused sheet
        // that the pipeline routed itself (before the fallback); GridAfterRoundingNotClean the boolean's RoundingNotClean and no sheet refusal
        bool GridStepWanted(bool beforeFallback)
        {
            if ((AutomaticSteps & AutomaticStepModes.Grid) != 0)
                return true;
            if (beforeFallback && (AutomaticSteps & AutomaticStepModes.GridBeforeFallback) != 0)
                return true;
            return (AutomaticSteps & AutomaticStepModes.GridAfterRoundingNotClean) != 0 && Status == PipelineStatus.BooleanFailed
                && BooleanStatus == ExactMeshBoolean.BooleanStatus.RoundingNotClean;
        }

        // The Grid step (AutomaticSteps): the failed run once more, on the same route, with the inputs snapped to the cell of the data. True: the retry
        // is the result. False: no retry (the step is off, InputGrid is set, or the data gives no cell: no step; every vertex is on the cell already: a
        // step that says so), or it failed too; then the first failure is the result again, with the attempt as a step, except for a cancelled
        // retry (Status Cancelled). The stage times of the run that is not the result are added to those of the one that is
        bool gridRetry(Stopwatch total, bool sheetRoute, string reason, ExactMeshBoolean.SheetRefusal sheetReason, bool beforeFallback = false)
        {
            if (!GridStepWanted(beforeFallback) || InputGrid != 0)
                return false;
            double cell = DataGrid(Inputs);
            if (cell == 0)
                return false;
            string cellText = "2^" + CellExponent(cell) + " (" + cell.ToString("R", System.Globalization.CultureInfo.InvariantCulture) + ")";
            var s = new SolidBooleanRouteStep { Name = "Grid", Reason = reason, Grid = cell, SheetReason = sheetReason };
            route.Add(s);
            // (inputs that are on the cell already: the retry would be the run that failed)
            if (OffGrid(Inputs, cell) == false) {
                s.Change = "every input vertex is on the cell " + cellText + " already, so the run is not done again and the first failure is the result";
                return false;
            }
            // the snap must not distort an input: the cell must be small against each input's own size (CellShareOfSize)
            string sizeText;
            if (!CellSmallAgainstInputs(cell, cellText, out sizeText)) {
                s.Change = sizeText;
                return false;
            }
            SolidBooleanReport firstReport = Report;
            PipelineStatus firstStatus = Status;
            string firstError = Error;
            ExactMeshBoolean.BooleanStatus firstBoolean = BooleanStatus;
            ExactMeshBoolean.SheetRefusal firstSheet = SheetReason;
            RemediationSnapshot firstDiag = captureRemediationContext();
            int mine = route.Count;
            grid = cell;
            bool done = compute(total, sheetRoute);
            grid = InputGrid;
            s.Change = "the inputs are snapped to the cell " + cellText + ", which moved " + Report.InputSnappedVertices + " vertices" + sizeText + ", and the run is done again";
            // an empty result of a non-empty first input means that the snap destroyed the inputs: the retry is rejected as a failed one
            bool destroyed = done && DestroyedByRetry(Inputs[0], Result);
            // (the retry is the result, also where it was cancelled: the time of the failed first run is time of this run)
            if ((done && !destroyed) || Status == PipelineStatus.Cancelled) {
                addStageTimes(Report, firstReport);
                return done;
            }
            s.Change += destroyed ? "; its result is empty although the first input is not, so it is rejected and the first failure is the result"
                : "; it failed too (" + Status + ": " + Error + "), so the first failure is the result";
            Result = null;
            ResultProvenance = null;
            route.RemoveRange(mine, route.Count - mine);
            addStageTimes(firstReport, Report);
            firstReport.TotalMilliseconds = total.ElapsedMilliseconds;
            Report = firstReport;
            Status = firstStatus;
            Error = firstError;
            BooleanStatus = firstBoolean;
            SheetReason = firstSheet;
            restoreRemediationContext(firstDiag);
            return false;
        }

        // The share of an input's own size that the cell may be at most. The snap moves a point by up to half a cell per coordinate, so it can change
        // an input by up to about one cell in every direction; an input whose size (thickness 2V/A of a closed one, width 2A/L of an open one) is
        // not many cells is distorted by the retry, in a way that the result's check does not see (it checks the result, not the inputs). At the
        // limit a size changes by about 1.6 %. The intended cases are far below it: a block of 10 at 1.2e6 (cell 9.5e-7, size 2.5): 4e-7; a block of
        // 0.1 x 0.1 x 0.05 at 5.7e6 (cell 3.8e-6, size 0.017): 2e-4; a plate of 1e-3 at 5.7e6 to 1.2e7 (cell 3.8e-6 to 7.6e-6): 4e-3 to 8e-3.
        // The share is a judgement, not a derived number (owner's call)
        internal const double CellShareOfSize = 1.0 / 64;

        // The cell against the size of every input with triangles. False: the cell is more than CellShareOfSize of the smallest size (text: which input
        // and why). True: text reports the largest relative change of an input's size by the snap (volume of a closed input, area of an open one).
        // The size is the thickness 2|V|/A for a closed input (what MinThickness measures), and for an input that is not winding-closed the width
        // 2A/L, A the area and L the length of its boundary edges (edges used by one triangle, by position): for a strip of width w and length l it is
        // w, for an open box of edge e (a bucket) 2.5e, for a square sheet of side e e/2, for a sheet with a hole or a slit the width of the
        // part between the rims. An open input without boundary edges gets the thickness; a closed input of volume 0 (a doubled sheet) is not measured
        bool CellSmallAgainstInputs(double cell, string cellText, out string text)
        {
            var inv = System.Globalization.CultureInfo.InvariantCulture;
            double smallest = double.MaxValue, worst = 0;
            int smallestInput = -1, worstInput = -1;
            string smallestKind = "", worstKind = "";
            for (int i = 0; i < Inputs.Count; ++i) {
                DMesh3 m = Inputs[i];
                if (m.TriangleCount == 0)
                    continue;
                bool closed = Report.InputClosed != null && i < Report.InputClosed.Length ? Report.InputClosed[i] : ExactMeshBoolean.IsWindingClosed(m);
                double v, a;
                MeasureInput(m, out v, out a);
                // (a closed input of volume 0, such as a sheet that is given twice with opposite orientations, has no thickness that the snap could distort:
                // it is not measured and does not stop the step; the volume is 0 up to the rounding of the measure, which is below 1e-13 * area * extent)
                if (closed && Math.Abs(v) <= 1e-13 * a * m.GetBounds().MaxDim)
                    continue;
                double boundary = closed ? 0 : BoundaryLength(m);
                bool strip = boundary > 0;
                double size = strip ? 2 * a / boundary : a > 0 ? 2 * Math.Abs(v) / a : 0;
                string kind = strip ? "width 2A/L" : "thickness 2V/A";
                if (size < smallest) {
                    smallest = size; smallestInput = i; smallestKind = kind;
                }
                int moved;
                double v2, a2;
                MeasureInput(Snapped(m, cell, out moved), out v2, out a2);
                double change = strip ? (a > 0 ? (a2 - a) / a : 0) : (v != 0 ? (v2 - v) / v : 0);
                if (worstInput < 0 || Math.Abs(change) > Math.Abs(worst)) {
                    worst = change; worstInput = i; worstKind = strip ? "area" : "volume";
                }
            }
            if (smallestInput >= 0 && cell > CellShareOfSize * smallest) {
                text = "the cell " + cellText + " is more than 1/64 of the size of input " + smallestInput + " (" + smallestKind + " = " + smallest.ToString("R", inv)
                    + "), which the snap would distort, so the run is not done again and the first failure is the result";
                return false;
            }
            text = worstInput < 0 ? "" : ", and changed the " + worstKind + " of input " + worstInput + " by " + worst.ToString("R", inv) + " of it (the largest relative change of an input)";
            return true;
        }

        // the length of the edges that one triangle uses, edges by position (vertices at one position are one)
        internal static double BoundaryLength(DMesh3 m)
        {
            // (one map: the number of triangles that use the edge, and its length; -0.0 is 0.0 in the key, as the two hash alike on every runtime)
            var edges = new Dictionary<(double, double, double, double, double, double), (int count, double length)>();
            foreach (int t in m.TriangleIndices()) {
                Index3i tv = m.GetTriangle(t);
                for (int k = 0; k < 3; ++k) {
                    Vector3d p = m.GetVertex(tv[k]), q = m.GetVertex(tv[(k + 1) % 3]);
                    bool swap = p.x != q.x ? p.x > q.x : p.y != q.y ? p.y > q.y : p.z > q.z;
                    if (swap) { Vector3d u = p; p = q; q = u; }
                    var key = (p.x + 0.0, p.y + 0.0, p.z + 0.0, q.x + 0.0, q.y + 0.0, q.z + 0.0);
                    (int count, double length) e;
                    edges.TryGetValue(key, out e);
                    edges[key] = (e.count + 1, (q - p).Length);
                }
            }
            double sum = 0;
            foreach (var e in edges.Values)
                if (e.count == 1)
                    sum += e.length;
            return sum;
        }

        // the retry has an empty result although the first input has triangles
        internal static bool DestroyedByRetry(DMesh3 first, DMesh3 result)
        {
            return first != null && first.TriangleCount > 0 && (result == null || result.TriangleCount == 0);
        }

        // the stage times of a run that failed at its boolean (the input check, the repair, the boolean), added to those of the run that is the result
        static void addStageTimes(SolidBooleanReport to, SolidBooleanReport from)
        {
            to.InputCheckMilliseconds += from.InputCheckMilliseconds;
            to.RepairMilliseconds += from.RepairMilliseconds;
            to.BooleanMilliseconds += from.BooleanMilliseconds;
        }

        // true if the snap to the cell g would move a vertex of an input (as Snapped counts them)
        internal static bool OffGrid(IEnumerable<DMesh3> inputs, double g)
        {
            foreach (DMesh3 m in inputs)
                foreach (Vector3d p in UsedVertices(m))
                    if (!same(snap(p.x, g), p.x) || !same(snap(p.y, g), p.y) || !same(snap(p.z, g), p.z))
                        return true;
            return false;
        }

        /// <summary>
        /// the number of binades of the Grid step's cell above the rounding unit of the largest absolute input coordinate
        /// (docs/internal/design/PIPELINE_GRID_STEP.md derives it)
        /// </summary>
        internal const int GridBinades = 12;

        // The cell of the Grid step: 2^GridBinades times the rounding unit (ulp) of the largest absolute finite coordinate of all inputs, a
        // power of two, so that inputs scaled by 2^k get the cell scaled by 2^k. 0: no cell (no finite coordinate other than 0, or the cell
        // would not be a normal number)
        internal static double DataGrid(IEnumerable<DMesh3> inputs)
        {
            double max = 0;
            // (the vertices that a triangle uses: one that no triangle uses does not move the cell, however far it is)
            foreach (DMesh3 m in inputs)
                foreach (Vector3d p in UsedVertices(m)) {
                    max = largerFinite(max, p.x);
                    max = largerFinite(max, p.y);
                    max = largerFinite(max, p.z);
                }
            // the exponent field of max is e + 1023 for max in [2^e, 2^(e+1)), and that of its ulp 2^(e-52) is 52 less
            long field = (BitConverter.DoubleToInt64Bits(max) >> 52) - 52 + GridBinades;
            return field < 1 ? 0 : BitConverter.Int64BitsToDouble(field << 52);
        }

        // the positions of the vertices that triangles use (a vertex of several triangles comes once per triangle corner)
        static IEnumerable<Vector3d> UsedVertices(DMesh3 m)
        {
            foreach (int t in m.TriangleIndices()) {
                Index3i tv = m.GetTriangle(t);
                yield return m.GetVertex(tv.a);
                yield return m.GetVertex(tv.b);
                yield return m.GetVertex(tv.c);
            }
        }

        static double largerFinite(double max, double x)
        {
            double a = Math.Abs(x);
            return a > max && !double.IsInfinity(a) ? a : max;
        }

        // the exponent of a normal power of two
        internal static int CellExponent(double cell) { return (int)(BitConverter.DoubleToInt64Bits(cell) >> 52) - 1023; }
    }
}
