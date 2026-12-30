using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Globalization;
using System.Linq;
using g3;

namespace gs
{
    public partial class SolidBooleanPipeline
    {
        /// <summary>
        /// On by default, for inputs that are meant to be solids but may be defective (holes, self-intersections, flipped or duplicated triangles). false: a refusal stays a refusal, no input is repaired or turned
        /// (InputRepair still does what it says; AutomaticSteps = None does not switch this off). With it the run is the
        /// one without the option, and its result is returned bit for bit where it has one that is a clean solid or has only contacts.
        /// Except where a closed inside-out part lies beside the others (Report.TurnedInputs): it is turned after the first run, so the result can be another one, also where the run without the option succeeds. Such a result is marked (Report.RepairVolumeNotConfirmed).
        /// The defaults repair exactly and refuse what the check of the result cannot confirm (RepairOnRefusalNewSurface, RepairOnRefusalRefuseNotConfirmed; owner decision 2026-12-25). Only a run that refuses for a reason that a repair can answer
        /// (OpenInput, InconsistentOrientation, InsideOutInput, or BooleanFailed with RoundingNotClean or with an open first input under a sheet) is done once more
        /// with every solid input repaired by MeshRobustRepair on a copy. If a repair refuses, if no repair changes an input, or if that run fails too, the inputs as given are run
        /// a last time (step Residue, only after RoundingNotClean), and then the first refusal is the result. The step RepairOnRefusal of Report.Route says why it was taken and how it ended, Report.RepairedInputs which stage of the
        /// repair gave each input and what it changed (RepairPath, triangles, volume, area, VolumeIoU); Report.RepairVolumeNotConfirmed marks a result whose repair may have changed the solid. Not answered: a cancelled run, a spent budget, invalid or
        /// thin inputs, a failed Verification, and a sheet that refuses for another reason. A stated sheet is never repaired.
        ///
        /// A run that succeeds with a defect in its result (Report.ResultKind SolidNotClean) is done once more in the same way; the new result is taken only if it has no defect and
        /// Report.RepairVolumeNotConfirmed is not set for it, else the first one stays.
        ///
        /// Why not the repair first: a repair can change a solid that the boolean takes as it is, and on real files that order gave more wrong solids (#1786).
        ///
        /// An open tool of a Difference may be a cutting surface, and its closed copy a solid that the caller did not mean (#1211). OpenShare decides: up to
        /// an open share of 0.25 it is repaired as a solid with holes; above an open share of 0.45 it stays the cutting surface that the pipeline takes it for, next to
        /// the repaired first input; between them it stays that too, but if that run is refused as well, it is closed into a solid and the result is always marked
        /// (SolidBooleanInputRepair.ClosedSurface, Report.RepairVolumeNotConfirmed). Give a cutting surface the role Sheet
        /// </summary>
        public bool RepairOnRefusal = true;

        /// <summary>
        /// RepairOnRefusal: an open tool of a Difference whose OpenShare is above this is taken as a cutting surface and never closed.
        /// The default lies below an open half sphere (0.5), a U-shaped sheet and a flat one (1); six open web models that are meant as solids have 0.27 to 0.42 (#1786). 1 or more: never refused
        /// </summary>
        internal double RepairOnRefusalMaxOpenShare = 0.45;

        /// <summary>
        /// RepairOnRefusal: a result with the repaired copy of an input whose OpenShare is above this is marked (Report.RepairVolumeNotConfirmed): nobody can know the missing part, and
        /// VolumeIoU does not show it. An open tool of a Difference above this (and not above an open share of 0.45) is tried as a cutting surface first. The default lies above a box without one of its six faces (0.2)
        /// </summary>
        internal double RepairOnRefusalMarkOpenShare = 0.25;

        /// <summary>
        /// RepairOnRefusal: Report.RepairVolumeNotConfirmed is set where the result differs from the operation on the inputs as given by more than this share of the solid that the
        /// operation should give (Report.RepairResultError, estimated by sample points), or where it differs and this cannot be excluded. It marks a result and refuses none. With InputRepair
        /// a result that is clearly wrong by more than this is refused with OpenInput (where MeshRobustRepair, which makes a new surface, gave the only closed copy, only if a part is missing too).
        /// The other mark is an OpenShare above 0.25
        /// </summary>
        internal double RepairOnRefusalMaxResultError = 0.01;

        /// <summary>
        /// RepairOnRefusal with a cutting surface among the inputs, where there is no solid to compare the result with: Report.RepairVolumeNotConfirmed is set where a repaired copy shares
        /// less than this of its volume with its input (SolidBooleanInputRepair.VolumeIoU). The default is that of MeshRobustRepair.MinVolumeIoU
        /// </summary>
        internal double RepairOnRefusalMinVolumeIoU = 0.99;

        /// <summary>
        /// RepairOnRefusal: keeps the repaired copies for further runs with the same input meshes, so that a Union, an Intersection and a Difference of the same two inputs repair each of them once
        /// (the repair takes most of the time of such a run). The results are the same as without it. null (default): RepairOnRefusalRemember decides
        /// </summary>
        public SolidBooleanRepairCache RepairOnRefusalCache = null;

        /// <summary>
        /// RepairOnRefusal without a RepairOnRefusalCache: true (default) keeps the repaired copies of the last few inputs of all pipelines for further runs with the same mesh objects. The
        /// results are the same as without it. A mesh that was changed since, also through its raw buffers, is repaired again. A copy is kept no longer than its input: it goes when nobody
        /// else holds that mesh. false: every run repairs its inputs itself, and nothing is kept
        /// </summary>
        public bool RepairOnRefusalRemember = true;

        internal SolidBooleanRepairMemory RepairMemory = SolidBooleanRepairMemory.Shared;      // (tests: one of their own)

        // what earlier runs kept for the mesh, null if nothing; with add the place to keep something for it, null if nothing is to be kept
        SolidBooleanRepairCache keptFor(DMesh3 mesh, bool add)
        {
            if (RepairOnRefusalCache != null)
                return RepairOnRefusalCache;
            // (a repair that a test has changed is not one that another run may use)
            if (!RepairOnRefusal || !RepairOnRefusalRemember || RobustRepairSetupForTests != null)
                return null;
            return add ? RepairMemory.For(mesh) : RepairMemory.Of(mesh);
        }

        /// <summary>
        /// RepairOnRefusal: may the repair make a new surface (MeshRobustRepair.NewSurfaceFallback: Solidify, AlphaWrap) where its exact stages give no clean solid? Default false. A new surface closes
        /// openings by a guess: on 210 pairs of web models it gave 24 of the 27 wrong results and most of the runs above 20 s, but only 12 of the 239 right ones without a mark (#1786).
        /// Without it (the default) such an input is refused, and the first refusal is the result
        /// </summary>
        public bool RepairOnRefusalNewSurface = false;

        /// <summary>
        /// RepairOnRefusal: refuse a result of the repair that would be marked with Report.RepairVolumeNotConfirmed, so that every result with repaired copies is one that the check against the inputs as given
        /// confirms. An input that is open by more than 0.25 is not repaired at all. The first refusal is the result then, Report.RepairResultRefused is set, and the step RepairOnRefusal of the route says what was not confirmed. Default true; false: such a result is returned, marked.
        /// A refused result is in Report.UnconfirmedResult, and Error names it and this option
        /// A result without a repair is not refused, also where it has a mark of its own (DoubledPartsMode, turned parts, LeftOutParts), except one of the step Residue that lost a tiny part of an input
        /// </summary>
        public bool RepairOnRefusalRefuseNotConfirmed = true;

        // how the inputs of the running Compute() were read (computeRoute)
        List<SolidBooleanDoubledInput> readDoubled = new List<SolidBooleanDoubledInput>();
        List<SolidBooleanTurnedInput> readTurned = new List<SolidBooleanTurnedInput>();

        // a run refused a result only because a tiny part of an input was lost (RepairOnRefusalRefuseNotConfirmed)
        bool dustRefused;

        // markRepaired: a shell that the repair took for solid may be a hollow space that was meant
        bool mayFillHollow;

        // does the reading of the inputs mark the result: a side or a part that is a guess
        bool readingNotConfirmed(List<SolidBooleanInputRepair> repairs)
        {
            // (where the input was repaired, the checks of the repaired copy have compared the result with the file, except for a part that may be either)
            return DoubledPartsMode == DoubledPartsModes.ReadOneSide && readDoubled.Exists(d => d.UnclearSides)
                || readTurned.Exists(u => u.PartsBetween > 0 || (u.UnclearParts > 0 && !repairs.Exists(r => r.Index == u.Index)));
        }

        // why a result with repaired copies of these inputs would be marked whatever the repair does (then it need not run), else null. noAnswer: there would be no result at all, also without
        // RepairOnRefusalRefuseNotConfirmed
        string neverConfirmed(List<DMesh3> given, out bool noAnswer)
        {
            noAnswer = false;
            const string end = ": a result with repaired copies cannot be confirmed (RepairOnRefusalRefuseNotConfirmed)";
            if (DoubledPartsMode == DoubledPartsModes.ReadOneSide && readDoubled.Exists(d => d.UnclearSides) || readTurned.Exists(u => u.PartsBetween > 0))
                return "a part of an input can be read in two ways" + end;
            for (int i = 0; i < given.Count; ++i) {
                // (an open tool of a Difference may stay as it is, a cutting surface: repairSolids)
                bool tool = Operation == ExactMeshBoolean.Operations.Difference && i > 0;
                // (one that is no surface either stays refused whatever the repair makes of the first input, unless InputRepair may close it)
                bool noSurface = tool && i == noSurfaceInput && InputRepair == InputRepairModes.Refuse;
                if (statedSheet(i) || (tool && !noSurface))
                    continue;
                double open = OpenShare(given[i]);
                if (open > RepairOnRefusalMarkOpenShare) {
                    // (above RepairOnRefusalMaxOpenShare a tool is never closed)
                    noAnswer = noSurface && open > RepairOnRefusalMaxOpenShare;
                    return "input " + i + " is wide open (OpenShare " + open.ToString("G3", CultureInfo.InvariantCulture) + ")" + (noSurface ? " and no cutting surface either (" + noSurfaceText + ")" : "")
                        + (noAnswer ? ": no repair of the other inputs can give a result" : end);
                }
            }
            return null;
        }

        // why a result with repaired copies is marked
        string notConfirmedText(List<SolidBooleanInputRepair> repairs)
        {
            var why = new List<string>();
            if (Report.RepairLostParts > 0)
                why.Add("it lost " + Report.RepairLostParts + " part(s) of the inputs");
            if (Report.RepairResultError > 0)
                why.Add("about " + (100 * Report.RepairResultError).ToString("G2", CultureInfo.InvariantCulture) + " % of the solid is on the wrong side");
            if (Report.DividedSpaceVolumeShare > RepairOnRefusalMaxResultError)
                why.Add("an input has walls around a space on all sides without saying whether it is solid, and the repair filled a part of it (at least "
                    + (100 * Report.DividedSpaceVolumeShare).ToString("G2", CultureInfo.InvariantCulture) + " % of the solid is wrong)");
            foreach (SolidBooleanInputRepair r in repairs)
                if (r.OpenPartsLost > 0)
                    why.Add("the copy of input " + r.Index + " lacks loose sheets");
            if (readingNotConfirmed(repairs))
                why.Add("a part of an input can be read in two ways");
            if (mayFillHollow)
                why.Add("a shell inside an input with parts that are inside-out was taken for solid and may be a hollow space");
            if (Report.InputsWithFilledHollows.Count > 0)
                why.Add("copies of the solid fill a hollow space of input " + string.Join(", ", Report.InputsWithFilledHollows));
            if (Report.LeftOutVolumeShare > RepairOnRefusalMaxResultError)
                why.Add(Report.LeftOutParts.Count + " part(s) of the inputs are left out that could enclose up to " + (100 * Report.LeftOutVolumeShare).ToString("G2", CultureInfo.InvariantCulture) + " % of the solid");
            else if (InputRepair == InputRepairModes.ThickenOpenSheet && Report.LeftOutParts.Count > 0)
                why.Add("it lacks " + Report.LeftOutParts.Count + " open sheet(s) that ThickenOpenSheet asks to thicken");
            return why.Count > 0 ? string.Join(", ", why) : "it cannot be compared with them well enough";
        }

        // the inputs that the repair of RepairOnRefusal stands in for (while its run is under way), else null
        bool[] refusalRepaired;
        // the inputs as passed while that run is under way (Inputs has the copies then), else null
        List<DMesh3> refusalGiven;

        /// <summary>
        /// How open a mesh is: the area of simple caps over its boundary loops relative to the area of its triangles. The boundary is taken by position
        /// and without the orientation (the edges with an odd number of triangles), so split vertices and flipped triangles do not count; the cap
        /// of a loop is its fan around the mean of its vertices. 0 for a closed mesh and for one without area. Independent of a scaling of the mesh by 2^k
        /// </summary>
        public static double OpenShare(DMesh3 mesh)
        {
            var id = new Dictionary<Vector3d, int>();
            var points = new List<Vector3d>();
            Func<int, int> weld = (v) => {
                Vector3d p = mesh.GetVertex(v);
                p = new Vector3d(p.x + 0.0, p.y + 0.0, p.z + 0.0);      // (-0 is 0)
                int k;
                if (!id.TryGetValue(p, out k)) {
                    id[p] = k = points.Count;
                    points.Add(p);
                }
                return k;
            };
            // the edges in the order in which they are first met: the walk below does not depend on a hash order
            var slot = new Dictionary<Index2i, int>();
            var edges = new List<Index2i>();
            var odd = new List<bool>();
            double area = 0;
            foreach (int t in mesh.TriangleIndices()) {
                Index3i tri = mesh.GetTriangle(t);
                area += MathUtil.Area(mesh.GetVertex(tri.a), mesh.GetVertex(tri.b), mesh.GetVertex(tri.c));
                var w = new Index3i(weld(tri.a), weld(tri.b), weld(tri.c));
                for (int j = 0; j < 3; ++j) {
                    int a = w[j], b = w[(j + 1) % 3];
                    if (a == b)
                        continue;
                    var e = new Index2i(Math.Min(a, b), Math.Max(a, b));
                    int s;
                    if (slot.TryGetValue(e, out s))
                        odd[s] = !odd[s];
                    else {
                        slot[e] = edges.Count;
                        edges.Add(e);
                        odd.Add(true);
                    }
                }
            }
            if (!(area > 0))
                return 0;
            var at = new Dictionary<int, List<int>>();
            for (int s = 0; s < edges.Count; ++s) {
                if (!odd[s])
                    continue;
                foreach (int v in new[] { edges[s].a, edges[s].b }) {
                    List<int> l;
                    if (!at.TryGetValue(v, out l))
                        at[v] = l = new List<int>();
                    l.Add(s);
                }
            }
            // every vertex has an even number of odd edges (each triangle gives two at each of its corners), so a walk ends where it began. A walk that comes back to one
            // of its vertices closes a loop there, so loops that touch at a vertex get their own caps
            double caps = 0;
            var next = new Dictionary<int, int>();
            var path = new List<int>();
            var place = new Dictionary<int, int>();
            for (int s0 = 0; s0 < edges.Count; ++s0) {
                if (!odd[s0])
                    continue;
                path.Clear();
                place.Clear();
                int v = edges[s0].a;
                path.Add(v);
                place[v] = 0;
                while (true) {
                    int s = -1, from;
                    List<int> l = at[v];
                    next.TryGetValue(v, out from);
                    for (; from < l.Count && s < 0; ++from)
                        if (odd[l[from]])
                            s = l[from];
                    next[v] = from;
                    if (s < 0)
                        break;
                    odd[s] = false;
                    v = edges[s].a == v ? edges[s].b : edges[s].a;
                    int start;
                    if (place.TryGetValue(v, out start)) {
                        caps += fanArea(points, path, start);
                        for (int k = path.Count - 1; k > start; --k)
                            place.Remove(path[k]);
                        path.RemoveRange(start + 1, path.Count - start - 1);
                    } else {
                        place[v] = path.Count;
                        path.Add(v);
                    }
                }
            }
            return caps / area;
        }

        // the area of the fan of the loop path[start..] around the mean of its vertices
        static double fanArea(List<Vector3d> points, List<int> path, int start)
        {
            Vector3d c = Vector3d.Zero;
            for (int k = start; k < path.Count; ++k)
                c += points[path[k]];
            c /= path.Count - start;
            double a = 0;
            for (int k = start; k < path.Count; ++k)
                a += MathUtil.Area(c, points[path[k]], points[path[k + 1 < path.Count ? k + 1 : start]]);
            return a;
        }

        // whether the refusal of the route is one that a repair of the inputs can answer
        bool repairCanAnswer()
        {
            switch (Status) {
                case PipelineStatus.OpenInput:
                case PipelineStatus.InconsistentOrientation:
                case PipelineStatus.InsideOutInput:
                    return true;
                case PipelineStatus.BooleanFailed:
                    return BooleanStatus == ExactMeshBoolean.BooleanStatus.RoundingNotClean
                        || (BooleanStatus == ExactMeshBoolean.BooleanStatus.SheetRefused && SheetReason == ExactMeshBoolean.SheetRefusal.WorkpieceNotClosed);
                default:
                    return false;
            }
        }

        // The RepairOnRefusal step: the route has failed, after all its other steps. The inputs that are solids are repaired on copies and the whole route is run with them.
        // True: that run is the result. False: no such run, or it failed too; then the first failure is the result, except for a cancelled run
        bool repairRetry(Stopwatch total)
        {
            if (!RepairOnRefusal || !repairCanAnswer())
                return false;
            if (repairedRun(total, false))
                return true;
            return residueRetry(total);
        }

        // the thickest piece of the exact result that the last run of RepairOnRefusal gives up, relative to the diagonal of the box of the inputs: a tenth of the rounding's own
        // displacement bound (ExactMeshBoolean.RoundingMaxDisplacement, 1e-5). The pieces met on real files are 1e-8 to 1e-7 thick and at most 1e-16 of the volume (#1786)
        internal const double ResidueThickness = 1e-6;
        // the last run of RepairOnRefusal is under way: its boolean accepts what no edit of the rounding can clean (see runBoolean)
        internal bool residueRun;

        // The Residue step (#1786): the last run of RepairOnRefusal, on the inputs of the run before, where that one ended with RoundingNotClean. It accepts two residues of the rounding
        // that no edit can clean, and nothing else: pieces of the exact result thinner than ResidueThickness that the rounding removed (Report.RoundingRemoved) and that are no whole component of an input, and triangles of an
        // input, unchanged, that are degenerate only next to the larger result (Report.InputDegenerateKept)
        bool residueRetry(Stopwatch total)
        {
            // (a crossing or a contact that is left blocks in this step too, unless the conflict search may still remove it)
            if (!conflictLeft && (lastRoundingRemainingIntersections > 0 || lastRoundingRemainingFalseContacts > 0))
                return false;
            residueRun = true;
            conflictRun = conflictLeft;
            try {
                return lastRun(total, "Residue", "the run is done again and accepts pieces thinner than " + ResidueThickness.ToString("G1", CultureInfo.InvariantCulture)
                    + " of the diagonal that the rounding removed, and tiny triangles of an input that are unchanged");
            } finally {
                residueRun = false;
                conflictRun = false;
            }
        }

        // whether the removed pieces that count (RemovedComponentInfo.Resolvable) are a part of an input and not splinters that the boolean made: the box of a part (by position) lies in
        // the box of a piece, or the pieces in the box of a part have together more than MaxLostShare of its volume (a thin part that the tool cut into several pieces). Boxes up to the
        // rounding's displacement bound. A small part of a large scene is no residue
        internal const double MaxLostShare = 0.01;
        // dust: such a part, but so small that the rounding may move all its vertices to one point (each up to MaxLength). No refusal of the whole result for that (real files have such parts, #1786 web pair 112),
        // but the result is marked
        internal static bool LosesASolidOf(List<DMesh3> meshes, MeshRoundingRepair r, out bool dust)
        {
            dust = false;
            if (r == null || r.RemovedResolvable == 0)
                return false;
            foreach (DMesh3 m in meshes)
                foreach (var part in ResultCheck.PartsOf(m)) {
                    if (!isLost(part.box, part.volume, part.triangles, r))
                        continue;
                    if (part.box.DiagonalLength > 2 * r.MaxLength)
                        return true;
                    dust = true;
                }
            return false;
        }

        static bool isLost(AxisAlignedBox3d box, double volume, int triangles, MeshRoundingRepair r)
        {
            AxisAlignedBox3d around = box;
            around.Expand(r.MaxLength);
            double lost = 0;
            foreach (MeshRoundingRepair.RemovedComponentInfo info in r.RemovedComponentInfos) {
                if (!info.Resolvable)
                    continue;
                AxisAlignedBox3d piece = info.Bounds;
                piece.Expand(r.MaxLength);
                if (piece.Contains(box))
                    return true;
                if (around.Contains(info.Bounds))
                    lost += Math.Abs(info.MeasuredBefore ? info.MeasuredVolume : info.Volume);
            }
            // (a loose triangle or two enclose nothing)
            return lost > MaxLostShare * volume && triangles >= 4;
        }

        // the diagonal of the box of the meshes
        static double ExtentOf(List<DMesh3> meshes)
        {
            var box = AxisAlignedBox3d.Empty;
            foreach (DMesh3 m in meshes)
                box.Contain(MeshRepairMetrics.TriangleBounds(m));
            return box.DiagonalLength;
        }

        // what a caller can set to get the answer that RepairOnRefusal did not give (SolidBooleanRouteStep.Note)
        const string checkMark = " with the mark Report.RepairVolumeNotConfirmed: check it then.";
        const string returnsMarked = " SolidBooleanPipeline.RepairOnRefusalRefuseNotConfirmed = false returns it" + checkMark;
        const string triesMarked = " SolidBooleanPipeline.RepairOnRefusalRefuseNotConfirmed = false (enough alone where the openings are flat) together with SolidBooleanPipeline.RepairOnRefusalNewSurface = true,"
            + " which closes openings by a guess, lets the repair try it and returns a result, if there is one," + checkMark;
        const string mayClose = " SolidBooleanPipeline.RepairOnRefusalNewSurface = true lets the repair close the openings by a guess, and with SolidBooleanPipeline.RepairOnRefusalRefuseNotConfirmed = false such a result is returned" + checkMark;

        // the reason why there are no repaired copies, with the settings that may give an answer
        static string withSettings(string refused)
        {
            const string option = " (RepairOnRefusalRefuseNotConfirmed)";
            return refused.Replace(option, "") + "." + (refused.Contains(option) ? triesMarked : refused.Contains(MeshRobustRepair.NewSurfaceNeeded) ? mayClose : "");
        }

        // Error says what RepairOnRefusal did, behind the text of the first refusal (which only names the defect of the input). Not where a later step was cancelled or refused for another reason
        void addRepairNote()
        {
            SolidBooleanRouteStep s = Report.Route.LastOrDefault(r => r.Name == "RepairOnRefusal");
            if (string.IsNullOrEmpty(s?.Note) || s.Reason != Status + ": " + Error)
                return;
            string first = Error.TrimEnd();
            Error = first + (first.EndsWith(".", StringComparison.Ordinal) ? " " : ". ") + s.Note;
        }

        // The run with repaired copies of the inputs, after a run that was refused, or (notClean) after one whose result has a defect (SolidNotClean: a component that the rounding turned
        // inside out, #1786 pair 307). That result stays unless the new one is a clean solid or has only contacts, and the check against the inputs as given does not mark it
        bool repairedRun(Stopwatch total, bool notClean)
        {
            var clock = Stopwatch.StartNew();
            SolidBooleanReport firstReport = Report;
            PipelineStatus firstStatus = Status;
            string firstError = Error;
            ExactMeshBoolean.BooleanStatus firstBoolean = BooleanStatus;
            ExactMeshBoolean.SheetRefusal firstSheet = SheetReason;
            RemediationSnapshot firstDiag = captureRemediationContext();
            List<SolidBooleanRouteStep> firstRoute = route;
            List<SolidBooleanSheetExtension> firstExt = sheetExt;
            long firstExtMs = sheetExtMs;
            DMesh3 firstResult = Result, unconfirmed = null;
            TriangleProvenance[] firstProvenance = ResultProvenance;
            SourceMap firstSources = Sources;
            string kept = notClean ? "the first result stays" : "the first refusal is the result";
            var s = new SolidBooleanRouteStep { Name = "RepairOnRefusal", Reason = notClean ? "the result is not clean: " + firstReport.NotCleanReason : firstStatus + ": " + firstError };
            firstRoute.Add(s);

            List<DMesh3> given = Inputs;
            var repairs = new List<SolidBooleanInputRepair>();
            var surfaces = new List<int>();
            bool noAnswer = false;
            string refused = RepairOnRefusalRefuseNotConfirmed ? neverConfirmed(given, out noAnswer) : null;
            bool hopeless = refused != null;
            List<DMesh3> copies = hopeless ? null : repairSolids(given, repairs, surfaces, out refused);
            if (copies != null && repairs.Count == 0) {
                copies = closeSurfaces(given, copies, repairs, surfaces, out refused);
                hopeless |= RepairOnRefusalRefuseNotConfirmed;
            }
            long repairMs = clock.ElapsedMilliseconds;
            if (Cancellation.IsCancellationRequested) {
                s.Change = "cancelled";
                fail(PipelineStatus.Cancelled, "cancelled", total);
                return false;
            }
            if (copies == null) {
                s.Change = refused + ", so " + kept;
                s.Note = "RepairOnRefusal gave no answer: " + withSettings(refused);
                firstReport.RepairResultRefused = hopeless && !noAnswer;
                firstReport.RepairMilliseconds += repairMs;
                firstReport.TotalMilliseconds = total.ElapsedMilliseconds;
                return false;
            }

            bool destroyed, done = runWithCopies(given, copies, repairs, firstStatus, total, out destroyed);
            string before = "";
            if (!done && surfaces.Count > 0 && (Status == PipelineStatus.OpenInput || Status == PipelineStatus.InconsistentOrientation)) {
                // the open tools are no cutting surfaces for the pipeline either (open, or not oriented consistently): close them too
                before = "the run with repaired copies of the inputs (" + repairsText(repairs) + ") failed (" + Status + ": " + Error + "); ";
                clock.Restart();
                List<DMesh3> closed = closeSurfaces(given, copies, repairs, surfaces, out refused);
                repairMs += clock.ElapsedMilliseconds;
                if (closed != null) {
                    addStageTimes(firstReport, Report);
                    done = runWithCopies(given, closed, repairs, firstStatus, total, out destroyed);
                } else if (Cancellation.IsCancellationRequested)
                    fail(PipelineStatus.Cancelled, "cancelled", total);
                else
                    before += refused + "; ";
                hopeless |= RepairOnRefusalRefuseNotConfirmed;
            }
            string rejected = destroyed ? "its result is empty although the first input is not" : null;
            // (SheetRole of the run that gave the result: a first run that took an open tool for a cutting surface does not count)
            bool marked = done && !destroyed && markRepaired(given, repairs, route.Exists(r => r.Name == "SheetRole"));
            if (notClean && done && !destroyed) {
                SolidBooleanResultKind kind = KindOf(Status, Result, Report, ThinInputs, Operation);
                if (kind != SolidBooleanResultKind.Solid && kind != SolidBooleanResultKind.SolidWithContacts)
                    rejected = "its result is not clean either (" + Report.NotCleanReason + ")";
                else if (marked)
                    rejected = "its result may differ from the operation on the inputs as given";
            }
            if (done && rejected == null) {
                findFilledHollows(given);
                hollowsLooked = true;
            }
            bool notConfirmed = RepairOnRefusalRefuseNotConfirmed && done && rejected == null && (marked || readingNotConfirmed(repairs) || Report.InputsWithFilledHollows.Count > 0);
            if (notConfirmed) {
                unconfirmed = Result;
                rejected = "its result is not confirmed by the inputs as given (" + notConfirmedText(repairs) + "; RepairOnRefusalRefuseNotConfirmed)";
            }
            if ((done && rejected == null) || Status == PipelineStatus.Cancelled) {
                s.Change = before + "the run is done again with repaired copies of the inputs: " + repairsText(repairs);
                firstRoute.AddRange(route);
                route = firstRoute;
                Report.Route = route;
                Report.RepairedInputs.InsertRange(0, repairs);
                Report.InputTriangles = firstReport.InputTriangles;
                Report.InputClosed = firstReport.InputClosed;
                Report.RepairMilliseconds += repairMs;
                addStageTimes(Report, firstReport);
                sheetExt.InsertRange(0, firstExt);
                sheetExtMs += firstExtMs;
                return done;
            }
            s.Note = notConfirmed ? "RepairOnRefusal found a result with repaired copies of the inputs that is not confirmed by the inputs as given (" + notConfirmedText(repairs) + "). It is in Report.UnconfirmedResult." + returnsMarked
                : "The run with repaired copies of the inputs (RepairOnRefusal) gave no answer either: " + (rejected ?? (refused != null ? withSettings(refused) : Status + ": " + Error));
            s.Change = before + "the run was done again with repaired copies of the inputs (" + repairsText(repairs) + "); " + (rejected != null
                ? rejected + ", so it is rejected and " + kept
                : "it failed too (" + Status + ": " + Error + "), so " + kept);
            Result = firstResult;
            ResultProvenance = firstProvenance;
            Sources = firstSources;
            addStageTimes(firstReport, Report);
            firstReport.RepairMilliseconds += repairMs;
            firstReport.TotalMilliseconds = total.ElapsedMilliseconds;
            route = firstRoute;
            sheetExt = firstExt;
            sheetExtMs = firstExtMs;
            Report = firstReport;
            Report.RepairResultRefused = notConfirmed || hopeless;
            Report.UnconfirmedResult = unconfirmed;
            Status = firstStatus;
            Error = firstError;
            BooleanStatus = firstBoolean;
            SheetReason = firstSheet;
            restoreRemediationContext(firstDiag);
            return false;
        }

        internal Action BeforeResultCheckForTests;

        // may one of the shells that the repair of this input took for solid be a hollow space that was meant? The wall of a hollow space runs against the solid, so where it is stored more often than the
        // solid the winding number has the other sign behind it. So a shell is settled as solid where the number of the file as given has one sign at the points in it, and no triangle at its box has the
        // other sign on a side, whatever else in the file is inside-out. (The number falls along a normal: only the front can be the negative side, only the back the positive one.) A file that is inside
        // out as a whole has one sign too: it is turned as a whole, with its hollow spaces (copies of the solid that fill one: FilledHollows)
        // (the limit: a small inside-out box that sticks into the wall of a large hollow space by a tenth of its size has the other sign beside 0.3 to 0.5 of its area, stray triangles in real files up to 0.19)
        const double OtherSideShare = 0.25;
        static bool mayBeHollow(DMesh3 given, List<MeshRobustRepairHollows.ShellPoints> shells, List<MeshRobustRepairHollows.ShellPoints> others)
        {
            var winding = new ResultCheck.WindingNumber(given);
            double step = 1e-5 * MeshRepairMetrics.TriangleBounds(given).DiagonalLength;
            int[] triangles = given.TriangleIndices().ToArray();
            var negative = new bool[triangles.Length];
            var positive = new bool[triangles.Length];
            gParallel.ForEach(Interval1i.Range(triangles.Length), k => {
                Vector3d c = given.GetTriCentroid(triangles[k]), n = step * given.GetTriNormal(triangles[k]);
                negative[k] = winding.At(c + n) < -0.75;
                positive[k] = winding.At(c - n) > 0.75;
            });
            if (!Array.Exists(negative, x => x) || !Array.Exists(positive, x => x))
                return false;
            // the other shells inside of which the result is solid: walls of a hollow space that lie a little apart are not counted as unclear, each is outside of the solid by itself. (Points that the file
            // as given has empty say nothing about them. New lists: the ones given may belong to a kept repair)
            if (others != null)
                shells = shells.Concat(others.Select(shell => new MeshRobustRepairHollows.ShellPoints { Box = shell.Box, Area = shell.Area, Inside = shell.Inside.FindAll(p => Math.Abs(winding.At(p)) > 0.75) })
                    .Where(shell => shell.Inside.Count > 0)).ToList();
            // (all points and not one: a margin on the careful side, no input is known that needs it)
            foreach (MeshRobustRepairHollows.ShellPoints shell in shells) {
                double first = winding.At(shell.Inside[0]);
                if (!shell.Inside.TrueForAll(p => winding.At(p) * Math.Sign(first) > 0.75))
                    return true;
                AxisAlignedBox3d box = shell.Box;
                box.Expand(step + 0.01 * box.DiagonalLength);
                bool[] other = first > 0 ? negative : positive;
                // (the wall of a hollow space has the other sign on its outer side nearly everywhere. One of the other shells is asked for a part of its area: real files have single stray triangles beside bodies)
                double area = 0;
                for (int k = 0; k < triangles.Length; ++k)
                    if (other[k] && box.Intersects(given.GetTriBounds(triangles[k]))) {
                        area += given.GetTriArea(triangles[k]);
                        if (area >= OtherSideShare * shell.Area)
                            return true;
                    }
            }
            return false;
        }

        // sets Report.RepairVolumeNotConfirmed (returned) and RepairResultError of a result with repaired copies
        bool markRepaired(List<DMesh3> given, List<SolidBooleanInputRepair> repairs, bool sheets)
        {
            // (where the winding number has one sign in a shell that the repair takes for solid and the other around it, the shell may be a hollow that was meant, eg
            // one stored more often than the solid around it, and the check below reads the inputs as the repair does, so it cannot see that)
            bool filled = mayFillHollow = repairs.Exists(r => r.UnclearShellsFilled > 0 && mayBeHollow(given[r.Index], r.UnclearShellPoints, r.OtherFilledShellPoints));
            // (a cutting surface has no solid that a point can be in: there the volumes of the repaired copies decide, also where one is NaN)
            for (int i = 0; i < given.Count; ++i)
                sheets |= statedSheet(i);
            BeforeResultCheckForTests?.Invoke();
            // (null where it was cancelled: the result was there first, so it stays, marked)
            ResultCheck check = sheets ? null : ResultCheck.Run(given, Operation, Result, RepairOnRefusalMaxResultError, Cancellation, refine: true);
            Report.RepairResultError = check != null ? check.Error(RepairOnRefusalMaxResultError) : double.NaN;
            Report.RepairLostParts = check != null ? check.LostParts : 0;
            // (no error seen, but too few points in the solid to exclude one: the volumes of the repaired copies decide, as for a surface)
            bool decides = check != null && check.Decides(RepairOnRefusalMaxResultError);
            sheets |= check != null && !decides;
            bool differs = decides ? check.Exceeds(RepairOnRefusalMaxResultError) : !sheets || !repairs.TrueForAll(r => r.VolumeIoU >= RepairOnRefusalMinVolumeIoU);
            foreach (SolidBooleanInputRepair r in repairs)
                reportDifference(given, r.Index, r.Difference, r, repairs);
            // (an input that encloses nothing, VolumeIoU NaN, has no solid that the result could be compared with)
            // (a tool closed although it may be a cutting surface, ClosedSurface, is open by more than that too)
            return Report.RepairVolumeNotConfirmed |= differs || filled || Report.RepairLostParts > 0 || !repairs.TrueForAll(r => r.OpenShare <= RepairOnRefusalMarkOpenShare && !double.IsNaN(r.VolumeIoU) && r.OpenPartsLost == 0);
        }

        // the route with the copies in place of the inputs. destroyed: it gave an empty result that is not taken (as in the other retries: the first run had a boolean
        // result that its rounding left unclean, so an empty one lost its solid. After any other refusal there was none, and an empty Intersection or Difference can be right)
        bool runWithCopies(List<DMesh3> given, List<DMesh3> copies, List<SolidBooleanInputRepair> repairs, PipelineStatus firstStatus, Stopwatch total, out bool destroyed)
        {
            bool done;
            refusalRepaired = new bool[given.Count];
            foreach (SolidBooleanInputRepair r in repairs)
                refusalRepaired[r.Index] = true;
            Inputs = copies;
            refusalGiven = given;
            conflictLeft = false;
            solidsRoute = false;
            try {
                done = computeRoute0(total);
                if (!done)
                    done = conflictRetry(total);
                if (!done)
                    done = residueRetry(total);
            } finally {
                Inputs = given;
                refusalGiven = null;
                refusalRepaired = null;
            }
            destroyed = done && (firstStatus == PipelineStatus.BooleanFailed || firstStatus == PipelineStatus.Success) && DestroyedByRetry(given[0], Result);
            return done;
        }

        // the inputs with every solid repaired on a copy, in repairs what each repair did, in surfaces the open tools of a Difference that may be cutting surfaces (OpenShare
        // between the two limits) and are left as they are; null if a repair is refused or nothing is left to repair (why in refused)
        List<DMesh3> repairSolids(List<DMesh3> given, List<SolidBooleanInputRepair> repairs, List<int> surfaces, out string refused)
        {
            refused = null;
            string kept = "";
            var copies = new List<DMesh3>(given);
            for (int i = 0; i < given.Count; ++i) {
                if (statedSheet(i))
                    continue;
                if (Operation == ExactMeshBoolean.Operations.Difference && i > 0 && !ExactMeshBoolean.IsWindingClosed(given[i])) {
                    double open = OpenShare(given[i]);
                    if (open > RepairOnRefusalMaxOpenShare) {
                        kept += "; input " + i + " is a tool of the Difference and looks like a cutting surface, not like a solid with holes (caps over its boundary would have "
                            + open.ToString("G3", CultureInfo.InvariantCulture) + " of its area, the limit is " + RepairOnRefusalMaxOpenShare.ToString("G3", CultureInfo.InvariantCulture) + "): it is not repaired";
                        continue;
                    }
                    if (open > RepairOnRefusalMarkOpenShare) {
                        surfaces.Add(i);
                        continue;
                    }
                }
                if (!repairInput(given, copies, repairs, i, false, out refused)) {
                    refused += kept;
                    return null;
                }
            }
            if (repairs.Count == 0 && surfaces.Count == 0) {
                refused = "the repair finds nothing to repair in the inputs" + kept;
                return null;
            }
            return copies;
        }

        // the copies with the surfaces closed too; null if a repair is refused or changes none of them
        List<DMesh3> closeSurfaces(List<DMesh3> given, List<DMesh3> copies, List<SolidBooleanInputRepair> repairs, List<int> surfaces, out string refused)
        {
            refused = null;
            if (RepairOnRefusalRefuseNotConfirmed) {
                // (each is open by more than RepairOnRefusalMarkOpenShare, so the result would be marked)
                refused = "input " + surfaces[0] + " is a tool that may be a cutting surface, and a result with it closed cannot be confirmed (RepairOnRefusalRefuseNotConfirmed)";
                return null;
            }
            var closed = new List<DMesh3>(copies);
            int n = repairs.Count;
            foreach (int i in surfaces)
                if (!repairInput(given, closed, repairs, i, true, out refused)) {
                    repairs.RemoveRange(n, repairs.Count - n);
                    return null;
                }
            surfaces.Clear();
            if (repairs.Count == n) {
                refused = "the repair finds nothing to repair in the inputs";
                return null;
            }
            repairs.Sort((x, y) => x.Index.CompareTo(y.Index));
            return closed;
        }

        // input i repaired into copies[i], with an entry in repairs if the repair changed it; false if the repair is refused or cancelled
        bool repairInput(List<DMesh3> given, List<DMesh3> copies, List<SolidBooleanInputRepair> repairs, int i, bool surface, out string refused)
        {
            refused = null;
            var clock = Stopwatch.StartNew();
            SolidBooleanRepairCache.Entry e = keptFor(given[i], false)?.Find(given[i], RepairOnRefusalNewSurface);
            bool reused = e != null;
            if (!reused) {
                e = new SolidBooleanRepairCache.Entry(given[i], RepairOnRefusalNewSurface);
                var robust = new MeshRobustRepair(new DMesh3(given[i])) { MeasureResultVolumeIoU = true, ResolveLostParts = false, MaxLostSurfaceShare = 1, NoLostPieces = true, WrapInput = MeshRobustRepair.InputWraps.None, NewSurfaceFallback = RepairOnRefusalNewSurface, CancelF = () => Cancellation.IsCancellationRequested, Cancellation = Cancellation };
                RobustRepairSetupForTests?.Invoke(robust);
                bool ok = robust.Apply();
                if (Cancellation.IsCancellationRequested)
                    return false;
                bool sheetsLost = !ok && lostOnlySheets(robust, given[i]);
                if ((!ok && !sheetsLost) || robust.Mesh.TriangleCount == 0)
                    e.Refused = robust.ResultReason != "" ? robust.ResultReason : "no triangles left";
                else {
                    robust.CloseContacts();       // (what touched in the solid touches in the copy: the gap of the repair is for meshes that have to be clean)
                    e.Repaired = robust.Mesh;
                    e.RepairedTimestamp = robust.Mesh.Timestamp;
                    e.Path = robust.ResultPath;
                    e.VolumeIoU = robust.ResultVolumeIoU;
                    e.UnclearShellsFilled = robust.UnclearShellsFilled;
                    e.UnclearShellPoints = robust.UnclearShellPoints;
                    e.OtherFilledShellPoints = robust.OtherFilledShellPoints;
                    e.WallsAcrossBodies = robust.WallsAcrossBodies;
                    e.WallsUnderAHole = robust.WallsUnderAHole;
                    e.DoubtfulHollowSpaces = robust.DoubtfulHollowSpaces;
                    e.HollowSpacesPutBack = robust.HollowSpacesPutBack;
                    e.Losses = new SolidBooleanInputRepair.LossesOfRepair(robust);
                    e.Difference = CopyDifference.Find(given[i], robust.Mesh, e.Path == MeshRobustRepair.ResultPaths.Solidify || e.Path == MeshRobustRepair.ResultPaths.AlphaWrap, () => Cancellation.IsCancellationRequested);
                    if (e.Difference == null)
                        return false;       // (cancelled)
                    foreach (MeshRobustRepair.LostPart part in robust.LostParts) {
                        e.OpenPartsLost++;
                        e.OpenPartsLostAreaShare += part.AreaShare;
                    }
                }
                keptFor(given[i], true)?.Add(e);
            }
            if (e.Refused != null) {
                refused = "MeshRobustRepair refused input " + i + " (" + e.Refused + ")";
                return false;
            }
            // (a solid with a repeated triangle is clean once that one is gone: the copy is another mesh then)
            if (e.Path == MeshRobustRepair.ResultPaths.PassThrough && e.Repaired.TriangleCount == given[i].TriangleCount)
                return true;
            var r = new SolidBooleanInputRepair { Index = i, Method = "MeshRobustRepair", RepairPath = e.Path, VolumeIoU = e.VolumeIoU, UnclearShellsFilled = e.UnclearShellsFilled, UnclearShellPoints = e.UnclearShellPoints, OtherFilledShellPoints = e.OtherFilledShellPoints, WallsAcrossBodies = e.WallsAcrossBodies, WallsUnderAHole = e.WallsUnderAHole, DoubtfulHollowSpaces = e.DoubtfulHollowSpaces, HollowSpacesPutBack = e.HollowSpacesPutBack, OpenPartsLost = e.OpenPartsLost, OpenPartsLostAreaShare = e.OpenPartsLostAreaShare, ClosedSurface = surface, OpenShare = OpenShare(given[i]), Reused = reused, TrianglesBefore = given[i].TriangleCount, TrianglesAfter = e.Repaired.TriangleCount };
            r.SetLosses(e.Losses);
            r.Difference = e.Difference;
            r.Copy = e.Repaired;
            MeasureInput(given[i], out r.VolumeBefore, out r.AreaBefore);
            MeasureInput(e.Repaired, out r.VolumeAfter, out r.AreaAfter);
            r.Milliseconds = clock.ElapsedMilliseconds;
            repairs.Add(r);
            copies[i] = e.Repaired;
            return true;
        }

        // The repair is refused only because loose sheets of the input are missing in its clean result: every lost part it names is open, and neither alone nor with what is around them do they
        // bound a solid that the result lacks (a solid with a hole, a box stored as separate walls). A sheet adds nothing to a solid, so the copy can be used (always marked, markRepaired)
        static bool lostOnlySheets(MeshRobustRepair robust, DMesh3 input)
        {
            if (robust.ResultReason != MeshRobustRepair.LostFarOpenPart || !robust.LostPartsSearched || robust.LostParts.Count == 0)
                return false;
            foreach (MeshRobustRepair.LostPart part in robust.LostParts)
                if (!part.Open)
                    return false;
            return !MeshRobustRepairLostSheets.BoundASolid(input, robust.Mesh, robust.LostParts, robust.CancelF);
        }

        static string repairsText(List<SolidBooleanInputRepair> repairs)
        {
            var parts = new List<string>();
            foreach (SolidBooleanInputRepair r in repairs)
                parts.Add("input " + r.Index + " by " + r.RepairPath + ", " + r.TrianglesBefore + " -> " + r.TrianglesAfter + " triangles, volume "
                    + r.VolumeBefore.ToString("G6", CultureInfo.InvariantCulture) + " -> " + r.VolumeAfter.ToString("G6", CultureInfo.InvariantCulture) + ", volume IoU " + r.VolumeIoU.ToString("G4", CultureInfo.InvariantCulture)
                    + (r.ClosedSurface ? ", an open tool that may be a cutting surface, closed into a solid" : "")
                    + (r.OpenPartsLost > 0 ? ", loose open parts left out: " + r.OpenPartsLost : "")
                    + innerShellsText(r));
            return string.Join("; ", parts);
        }

        // what the repair did with shells inside the solid, "" if nothing
        static string innerShellsText(SolidBooleanInputRepair r)
        {
            return (r.HollowSpacesPutBack ? ", hollow spaces put back" : "") + (r.UnclearShellsFilled > 0 ? ", inner shells of the same orientation taken for solid: " + r.UnclearShellsFilled : "")
                + (r.WallsAcrossBodies > 0 ? ", walls in several bodies together, of hollow spaces or of bodies inside out: " + r.WallsAcrossBodies : "")
                + (r.WallsUnderAHole > 0 ? ", walls under a hole, of hollow spaces or of bodies inside out: " + r.WallsUnderAHole : "")
                + (r.DoubtfulHollowSpaces > 0 ? ", hollow spaces that the input does not clearly have: " + r.DoubtfulHollowSpaces : "");
        }
    }
}
