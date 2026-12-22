using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Globalization;
using g3;

namespace gs
{
    public partial class SolidBooleanPipeline
    {
        /// <summary>
        /// Opt-in for inputs that are meant to be solids but may be defective (holes, self-intersections, flipped or duplicated triangles). The run is the
        /// one without the option, and its result is returned bit for bit where it has one. Only a run that refuses for a reason that a repair can answer
        /// (OpenInput, InconsistentOrientation, InsideOutInput, or BooleanFailed with RoundingNotClean or with an open first input under a sheet) is done once more
        /// with every solid input repaired by MeshRobustRepair on a copy. If a repair refuses, if no repair changes an input, or if that run fails too, the first refusal is
        /// the result. The step RepairOnRefusal of Report.Route says why it was taken and how it ended, Report.RepairedInputs which stage of the
        /// repair gave each input and what it changed (RepairPath, triangles, volume, area, VolumeIoU); Report.RepairVolumeNotConfirmed marks a result whose repair may have changed the solid. Not answered: a cancelled run, a spent budget, invalid or
        /// thin inputs, a failed Verification, and a sheet that refuses for another reason. A stated sheet is never repaired.
        ///
        /// Why not the repair first: a repair can change a solid that the boolean takes as it is, and on real files that order gave more wrong solids (#1786).
        ///
        /// An open tool of a Difference may be a cutting surface, and its closed copy a solid that the caller did not mean (#1211). OpenShare decides: up to
        /// RepairOnRefusalMarkOpenShare it is repaired as a solid with holes; above RepairOnRefusalMaxOpenShare it stays the cutting surface that the pipeline takes it for, next to
        /// the repaired first input; between them it stays that too, but if that run is refused as well, it is closed into a solid and the result is always marked
        /// (SolidBooleanInputRepair.ClosedSurface, Report.RepairVolumeNotConfirmed). Give a cutting surface the role Sheet
        /// </summary>
        public bool RepairOnRefusal = false;

        /// <summary>
        /// RepairOnRefusal: an open tool of a Difference whose OpenShare is above this is taken as a cutting surface and never closed.
        /// The default lies below an open half sphere (0.5), a U-shaped sheet and a flat one (1); six open web models that are meant as solids have 0.27 to 0.42 (#1786). 1 or more: never refused
        /// </summary>
        public double RepairOnRefusalMaxOpenShare = 0.45;

        /// <summary>
        /// RepairOnRefusal: a result with the repaired copy of an input whose OpenShare is above this is marked (Report.RepairVolumeNotConfirmed): nobody can know the missing part, and
        /// VolumeIoU does not show it. An open tool of a Difference above this (and not above RepairOnRefusalMaxOpenShare) is tried as a cutting surface first. The default lies above a box without one of its six faces (0.2)
        /// </summary>
        public double RepairOnRefusalMarkOpenShare = 0.25;

        /// <summary>
        /// RepairOnRefusal: Report.RepairVolumeNotConfirmed is set where a repaired copy shares less than this of its volume with its input (SolidBooleanInputRepair.VolumeIoU).
        /// The default is that of MeshRobustRepair.MinVolumeIoU. It marks a result and refuses none. The other mark is RepairOnRefusalMarkOpenShare
        /// </summary>
        public double RepairOnRefusalMinVolumeIoU = 0.99;

        /// <summary>
        /// RepairOnRefusal: keeps the repaired copies for further runs with the same input meshes, so that a Union, an Intersection and a Difference of the same two inputs repair each of them once
        /// (the repair takes most of the time of such a run). The results are the same as without it. null (default): every run repairs its inputs itself
        /// </summary>
        public SolidBooleanRepairCache RepairOnRefusalCache = null;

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
            var s = new SolidBooleanRouteStep { Name = "RepairOnRefusal", Reason = firstStatus + ": " + firstError };
            firstRoute.Add(s);

            List<DMesh3> given = Inputs;
            var repairs = new List<SolidBooleanInputRepair>();
            var surfaces = new List<int>();
            string refused;
            List<DMesh3> copies = repairSolids(given, repairs, surfaces, out refused);
            if (copies != null && repairs.Count == 0)
                copies = closeSurfaces(given, copies, repairs, surfaces, out refused);
            long repairMs = clock.ElapsedMilliseconds;
            if (Cancellation.IsCancellationRequested) {
                s.Change = "cancelled";
                fail(PipelineStatus.Cancelled, "cancelled", total);
                return false;
            }
            if (copies == null) {
                s.Change = refused + ", so the first refusal is the result";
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
            }
            if ((done && !destroyed) || Status == PipelineStatus.Cancelled) {
                s.Change = before + "the run is done again with repaired copies of the inputs: " + repairsText(repairs);
                firstRoute.AddRange(route);
                route = firstRoute;
                Report.Route = route;
                Report.RepairedInputs.InsertRange(0, repairs);
                // (also where it is NaN)
                Report.RepairVolumeNotConfirmed = done && !repairs.TrueForAll(r => !r.ClosedSurface && r.OpenShare <= RepairOnRefusalMarkOpenShare && r.VolumeIoU >= RepairOnRefusalMinVolumeIoU);
                Report.InputTriangles = firstReport.InputTriangles;
                Report.InputClosed = firstReport.InputClosed;
                Report.RepairMilliseconds += repairMs;
                addStageTimes(Report, firstReport);
                sheetExt.InsertRange(0, firstExt);
                sheetExtMs += firstExtMs;
                return done;
            }
            s.Change = before + "the run was done again with repaired copies of the inputs (" + repairsText(repairs) + ")" + (destroyed
                ? "; its result is empty although the first input is not, so it is rejected and the first refusal is the result"
                : "; it failed too (" + Status + ": " + Error + "), so the first refusal is the result");
            Result = null;
            ResultProvenance = null;
            addStageTimes(firstReport, Report);
            firstReport.RepairMilliseconds += repairMs;
            firstReport.TotalMilliseconds = total.ElapsedMilliseconds;
            route = firstRoute;
            sheetExt = firstExt;
            sheetExtMs = firstExtMs;
            Report = firstReport;
            Status = firstStatus;
            Error = firstError;
            BooleanStatus = firstBoolean;
            SheetReason = firstSheet;
            restoreRemediationContext(firstDiag);
            return false;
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
            } finally {
                Inputs = given;
                refusalGiven = null;
                refusalRepaired = null;
            }
            destroyed = done && firstStatus == PipelineStatus.BooleanFailed && DestroyedByRetry(given[0], Result);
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
                            + open.ToString("G3", CultureInfo.InvariantCulture) + " of its area, RepairOnRefusalMaxOpenShare is " + RepairOnRefusalMaxOpenShare.ToString("G3", CultureInfo.InvariantCulture) + "): it is not repaired";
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
            SolidBooleanRepairCache.Entry e = RepairOnRefusalCache?.Find(given[i]);
            bool reused = e != null;
            if (!reused) {
                e = new SolidBooleanRepairCache.Entry(given[i]);
                var robust = new MeshRobustRepair(new DMesh3(given[i])) { MeasureResultVolumeIoU = true, CancelF = () => Cancellation.IsCancellationRequested };
                RobustRepairSetupForTests?.Invoke(robust);
                bool ok = robust.Apply();
                if (Cancellation.IsCancellationRequested)
                    return false;
                if (!ok || robust.Mesh.TriangleCount == 0)
                    e.Refused = robust.ResultReason != "" ? robust.ResultReason : "no triangles left";
                else {
                    e.Repaired = robust.Mesh;
                    e.RepairedTimestamp = robust.Mesh.Timestamp;
                    e.Path = robust.ResultPath;
                    e.VolumeIoU = robust.ResultVolumeIoU;
                }
                RepairOnRefusalCache?.Add(e);
            }
            if (e.Refused != null) {
                refused = "MeshRobustRepair refused input " + i + " (" + e.Refused + ")";
                return false;
            }
            if (e.Path == MeshRobustRepair.ResultPaths.PassThrough)
                return true;
            var r = new SolidBooleanInputRepair { Index = i, Method = "MeshRobustRepair", RepairPath = e.Path, VolumeIoU = e.VolumeIoU, ClosedSurface = surface, OpenShare = OpenShare(given[i]), Reused = reused, TrianglesBefore = given[i].TriangleCount, TrianglesAfter = e.Repaired.TriangleCount };
            MeasureInput(given[i], out r.VolumeBefore, out r.AreaBefore);
            MeasureInput(e.Repaired, out r.VolumeAfter, out r.AreaAfter);
            r.Milliseconds = clock.ElapsedMilliseconds;
            repairs.Add(r);
            copies[i] = e.Repaired;
            return true;
        }

        static string repairsText(List<SolidBooleanInputRepair> repairs)
        {
            var parts = new List<string>();
            foreach (SolidBooleanInputRepair r in repairs)
                parts.Add("input " + r.Index + " by " + r.RepairPath + ", " + r.TrianglesBefore + " -> " + r.TrianglesAfter + " triangles, volume "
                    + r.VolumeBefore.ToString("G6", CultureInfo.InvariantCulture) + " -> " + r.VolumeAfter.ToString("G6", CultureInfo.InvariantCulture) + ", volume IoU " + r.VolumeIoU.ToString("G4", CultureInfo.InvariantCulture)
                    + (r.ClosedSurface ? ", an open tool that may be a cutting surface, closed into a solid" : ""));
            return string.Join("; ", parts);
        }
    }
}
