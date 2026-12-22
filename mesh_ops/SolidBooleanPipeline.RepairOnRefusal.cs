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
        /// An open tool of a Difference that is a surface and not a solid with holes (OpenShare above RepairOnRefusalMaxOpenShare) is not repaired: the closed
        /// copy would be a solid that the caller did not mean (#1211). It stays the cutting surface that the pipeline takes it for, next to the repaired first input
        /// </summary>
        public bool RepairOnRefusal = false;

        /// <summary>
        /// RepairOnRefusal: an open tool of a Difference whose OpenShare is above this is taken as a cutting surface and not repaired.
        /// The default lies between a box without one of its six faces (0.2) and an open half sphere (0.5) or a U-shaped sheet (0.33 and more). In [0, 1]; 1 or more: never refused
        /// </summary>
        public double RepairOnRefusalMaxOpenShare = 0.25;

        /// <summary>
        /// RepairOnRefusal: Report.RepairVolumeNotConfirmed is set where a repaired copy shares less than this of its volume with its input (SolidBooleanInputRepair.VolumeIoU).
        /// The default is that of MeshRobustRepair.MinVolumeIoU. It marks a result and refuses none
        /// </summary>
        public double RepairOnRefusalMinVolumeIoU = 0.99;

        // the inputs that the repair of RepairOnRefusal stands in for (while its run is under way), else null
        bool[] refusalRepaired;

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
            string refused;
            List<DMesh3> copies = repairAll(given, repairs, out refused);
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

            bool done;
            refusalRepaired = new bool[given.Count];
            foreach (SolidBooleanInputRepair r in repairs)
                refusalRepaired[r.Index] = true;
            Inputs = copies;
            conflictLeft = false;
            solidsRoute = false;
            try {
                done = computeRoute0(total);
                if (!done)
                    done = conflictRetry(total);
            } finally {
                Inputs = given;
                refusalRepaired = null;
            }
            // (as in the other retries: the first run had a boolean result that its rounding left unclean, so an empty one lost its solid. After any other refusal
            // there was none, and an empty Intersection or Difference can be right)
            bool destroyed = done && firstStatus == PipelineStatus.BooleanFailed && DestroyedByRetry(given[0], Result);
            if ((done && !destroyed) || Status == PipelineStatus.Cancelled) {
                s.Change = "the run is done again with repaired copies of the inputs: " + repairsText(repairs);
                firstRoute.AddRange(route);
                route = firstRoute;
                Report.Route = route;
                Report.RepairedInputs.InsertRange(0, repairs);
                // (also where it is NaN)
                Report.RepairVolumeNotConfirmed = done && !repairs.TrueForAll(r => r.VolumeIoU >= RepairOnRefusalMinVolumeIoU);
                Report.InputTriangles = firstReport.InputTriangles;
                Report.InputClosed = firstReport.InputClosed;
                Report.RepairMilliseconds += repairMs;
                addStageTimes(Report, firstReport);
                sheetExt.InsertRange(0, firstExt);
                sheetExtMs += firstExtMs;
                return done;
            }
            s.Change = "the run was done again with repaired copies of the inputs (" + repairsText(repairs) + ")" + (destroyed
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

        // the inputs with every solid repaired on a copy, in repairs what each repair did; null if one is refused or none changes anything (why in refused)
        List<DMesh3> repairAll(List<DMesh3> given, List<SolidBooleanInputRepair> repairs, out string refused)
        {
            refused = null;
            string surfaces = "";
            var copies = new List<DMesh3>(given);
            for (int i = 0; i < given.Count; ++i) {
                if (statedSheet(i))
                    continue;
                if (Operation == ExactMeshBoolean.Operations.Difference && i > 0 && !ExactMeshBoolean.IsWindingClosed(given[i])) {
                    double open = OpenShare(given[i]);
                    if (open > RepairOnRefusalMaxOpenShare) {
                        surfaces += "; input " + i + " is a tool of the Difference and looks like a cutting surface, not like a solid with holes (caps over its boundary would have "
                            + open.ToString("G3", CultureInfo.InvariantCulture) + " of its area, RepairOnRefusalMaxOpenShare is " + RepairOnRefusalMaxOpenShare.ToString("G3", CultureInfo.InvariantCulture) + "): it is not repaired";
                        continue;
                    }
                }
                var clock = Stopwatch.StartNew();
                var robust = new MeshRobustRepair(new DMesh3(given[i])) { MeasureResultVolumeIoU = true, CancelF = () => Cancellation.IsCancellationRequested };
                RobustRepairSetupForTests?.Invoke(robust);
                bool ok = robust.Apply();
                if (Cancellation.IsCancellationRequested)
                    return null;
                if (!ok || robust.Mesh.TriangleCount == 0) {
                    refused = "MeshRobustRepair refused input " + i + " (" + (robust.ResultReason != "" ? robust.ResultReason : "no triangles left") + ")" + surfaces;
                    return null;
                }
                if (robust.ResultPath == MeshRobustRepair.ResultPaths.PassThrough)
                    continue;
                var r = new SolidBooleanInputRepair { Index = i, Method = "MeshRobustRepair", RepairPath = robust.ResultPath, VolumeIoU = robust.ResultVolumeIoU, TrianglesBefore = given[i].TriangleCount, TrianglesAfter = robust.Mesh.TriangleCount };
                MeasureInput(given[i], out r.VolumeBefore, out r.AreaBefore);
                MeasureInput(robust.Mesh, out r.VolumeAfter, out r.AreaAfter);
                r.Milliseconds = clock.ElapsedMilliseconds;
                repairs.Add(r);
                copies[i] = robust.Mesh;
            }
            if (repairs.Count == 0) {
                refused = "the repair finds nothing to repair in the inputs" + surfaces;
                return null;
            }
            return copies;
        }

        static string repairsText(List<SolidBooleanInputRepair> repairs)
        {
            var parts = new List<string>();
            foreach (SolidBooleanInputRepair r in repairs)
                parts.Add("input " + r.Index + " by " + r.RepairPath + ", " + r.TrianglesBefore + " -> " + r.TrianglesAfter + " triangles, volume "
                    + r.VolumeBefore.ToString("G6", CultureInfo.InvariantCulture) + " -> " + r.VolumeAfter.ToString("G6", CultureInfo.InvariantCulture) + ", volume IoU " + r.VolumeIoU.ToString("G4", CultureInfo.InvariantCulture));
            return string.Join("; ", parts);
        }
    }
}
