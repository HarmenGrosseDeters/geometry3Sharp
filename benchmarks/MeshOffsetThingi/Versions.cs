using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Threading.Tasks;
using g3;
using gs;

// #4492: four versions of the defaults on one offset, everything else as a caller gets it. A: the defaults before PR 4760 (300,000 cells, no second run); D: MaxMissingRefineCells 1,000,000; K: FallbackToFinerCell; DK: both.
// A version that cannot differ from A by the code (D: nothing is missing; K: certified) is not run and gets A's numbers, unless --all.
// What is missing is measured from the input alone: points of the true offset over the input's faces (moved by the distance along the normal, kept where nothing of the input is nearer),
// and their distance to the result. Only the nearest-point search is the library's.
static class Versions
{
    const int Samples = 60000;
    static readonly string[] Names = { "A", "D", "K", "DK" };

    public static string Run(DMesh3 mesh, double d, Dictionary<string, object> row, bool all, long limit = 0)
    {
        if (!mesh.IsClosed()) { var merge = new MergeCoincidentEdges(mesh); merge.Apply(); }
        new MeshOffset(Block(6), -1).Compute();      // (compiled before the first time is taken)
        var judge = new Judge(mesh, d);
        row["points"] = judge.Points.Count;
        MeshOffset a = null;
        string verdict = "ok";
        foreach (string n in Names) {
            bool raised = n[0] == 'D', finer = n[^1] == 'K';
            bool differs = a == null || (raised && !a.SurfaceComplete) || (finer && !a.BandCertified);
            if (a != null && (!HasResult(a) || (!differs && !all))) { row[n + "_same"] = true; continue; }
            GC.Collect(); GC.WaitForPendingFinalizers(); GC.Collect();
            ResetPeak();
            var o = new MeshOffset(new DMesh3(mesh), d) { MaxMissingRefineCells = 300000, FallbackToFinerCell = false };
            if (limit > 0) o.MaxMissingRefineCells = limit;
            if (raised) o.MaxMissingRefineCells = 1000000;
            if (finer) o.FallbackToFinerCell = true;
            var sw = Stopwatch.StartNew();
            o.Compute();
            row[n + "_ms"] = sw.ElapsedMilliseconds;
            row[n + "_mb"] = PeakMB();
            row[n + "_status"] = o.ResultStatus.ToString();
            if (a == null) a = o;
            if (!HasResult(o)) { if (n == "A") verdict = o.ResultStatus.ToString(); continue; }
            row[n + "_cert"] = o.BandCertified; row[n + "_complete"] = o.SurfaceComplete; row[n + "_unc"] = o.UncertifiedTriangles; row[n + "_tris"] = o.Result.TriangleCount;
            row[n + "_bound"] = o.MissingBound / Math.Abs(d); row[n + "_far"] = o.MissingDistance / Math.Abs(d); row[n + "_reason"] = o.RefineRejectReason; row[n + "_factor"] = o.MissingRefineFactor;
            row[n + "_finer"] = o.FinerCellUsed; row[n + "_finer_tried"] = o.FinerCellTried; row[n + "_free"] = o.SelfIntersectionFree; row[n + "_closed"] = o.Result.IsClosed();
            row[n + "_clean"] = o.Result.TriangleCount > 1000000 ? "skipped" : MeshRobustRepair.NotCleanReason(o.Result, checkSelfIntersections: true) ?? "";
            var (missing, thick, far) = judge.Missing(o.Result);
            row[n + "_missing_pct"] = 100.0 * missing / Math.Max(1, judge.Points.Count);
            row[n + "_missing_thick_pct"] = 100.0 * thick / Math.Max(1, judge.Points.Count);
            row[n + "_missing_far"] = far / Math.Abs(d);
            row[n + "_false_complete"] = o.SurfaceComplete && thick > 0;
        }
        return verdict;
    }

    static bool HasResult(MeshOffset o) { return o.ResultStatus == MeshOffset.Status.Success || o.ResultStatus == MeshOffset.Status.LargePartMissing; }

    sealed class Judge
    {
        public readonly List<Vector3d> Points = new List<Vector3d>(); readonly List<bool> thick = new List<bool>();
        readonly double tol;
        public Judge(DMesh3 m, double d)
        {
            double ad = Math.Abs(d), side = Math.Sign(d);
            tol = 0.125 * ad;      // (half a cell of the default, a quarter of the distance)
            var tree = new DMeshAABBTree3(m, true);
            var tris = m.TriangleIndices().ToArray(); var upTo = new double[tris.Length]; double sum = 0;
            for (int i = 0; i < tris.Length; ++i) upTo[i] = sum += m.GetTriArea(tris[i]);
            var q = new Random(7);
            var at = new Vector3d[Samples]; var normal = new Vector3d[Samples];
            for (int i = 0; i < Samples; ++i) {
                int k = Array.BinarySearch(upTo, q.NextDouble() * sum); if (k < 0) k = Math.Min(~k, tris.Length - 1);
                double u = q.NextDouble(), v = q.NextDouble(); if (u + v > 1) { u = 1 - u; v = 1 - v; }
                Vector3d a = Vector3d.Zero, b = a, c = a; m.GetTriVertices(tris[k], ref a, ref b, ref c);
                at[i] = a + u * (b - a) + v * (c - a); normal[i] = side * m.GetTriNormal(tris[k]);
            }
            var state = new int[Samples];
            tree.FastWindingNumber(Vector3d.Zero);      // (made before the threads ask)
            Parallel.For(0, Samples, i => {
                Vector3d p = at[i] + ad * normal[i];
                if (!(normal[i].LengthSquared > 0.5) || Distance(tree, m, p) < ad * (1 - 1e-9) - 1e-12 * p.Abs.Max) return;
                // (where solids touch, a point outside of one can be inside the other)
                if (Math.Abs(tree.FastWindingNumber(p) - (d > 0 ? 0 : 1)) > 0.5) return;
                state[i] = Distance(tree, m, p + 0.02 * 0.25 * ad * normal[i]) > ad * (1 + 0.5 * 0.02 * 0.25) ? 2 : 1;      // (2: the offset body goes on for more than about 0.02 cells behind it; the library names thinner parts in MissingThinPoints)
            });
            for (int i = 0; i < Samples; ++i) if (state[i] > 0) { Points.Add(at[i] + ad * normal[i]); thick.Add(state[i] == 2); }
        }
        static double Distance(DMeshAABBTree3 tree, DMesh3 m, Vector3d p) { int t = tree.FindNearestTriangle(p); return Math.Sqrt(MeshQueries.TriangleDistance(m, t, p).GetSquared()); }
        public (int missing, int thick, double far) Missing(DMesh3 result)
        {
            if (result.TriangleCount == 0) return (Points.Count, thick.Count(x => x), double.PositiveInfinity);
            var tree = new DMeshAABBTree3(result, true);
            var far = new double[Points.Count];
            Parallel.For(0, far.Length, i => far[i] = Distance(tree, result, Points[i]));
            int n = 0, deep = 0; double max = 0;
            for (int i = 0; i < far.Length; ++i) if (far[i] > tol * (1 + 1e-6)) { ++n; if (thick[i]) ++deep; max = Math.Max(max, far[i]); }
            return (n, deep, max);
        }
    }

    // a cube of edge 12 and, with a thickness, a plate of 16 x 16 beside it, rotated. Inset by 1 the plate has 2 x 14 x 14 of 2 x 14 x 14 + 6 x 10 x 10 area (its narrow sides aside)
    static DMesh3 Block(double half, double plate = 0)
    {
        var m = new DMesh3();
        void add(Vector3d c, Vector3d h) { var g = new TrivialBox3Generator { Box = new Box3d(c, h), NoSharedVertices = false }; g.Generate(); MeshEditor.Append(m, g.MakeDMesh()); }
        add(new Vector3d(0, 0, -15), new Vector3d(half, half, half));
        if (plate > 0) add(Vector3d.Zero, new Vector3d(8, 8, plate / 2));
        MeshTransforms.Rotate(m, Vector3d.Zero, new Quaterniond(new Vector3d(1, 2, 3).Normalized, 37));
        return m;
    }

    public static int Canary()
    {
        bool good = true;
        void check(string name, bool ok, string found) { good &= ok; Console.WriteLine($"versions canary {name}: {(ok ? "ok" : "WRONG")} ({found})"); }
        DMesh3 m = Block(6, 2 + 0.3 * 0.25);
        // (against the offset of the cube alone exactly the plate is missing)
        var judge = new Judge(m, -1);
        var cube = new MeshOffset(Block(6), -1); cube.Compute();
        double lost = 100.0 * judge.Missing(cube.Result).missing / judge.Points.Count, plateShare = 100.0 * 392 / 992;
        check("the judge sees a lost plate", Math.Abs(lost - plateShare) < 1.5, $"{lost:F1} % of the surface, expected {plateShare:F1}");
        var row = new Dictionary<string, object>();
        Run(m, -1, row, true);
        check("the plate is complete with the defaults", Names.All(n => (bool)row[n + "_complete"] && (double)row[n + "_missing_pct"] == 0), $"{row["A_missing_pct"]} %");
        row.Clear();
        Run(m, -1, row, false, limit: 300);
        check("a larger limit cures a loss made by a small one", !(bool)row["A_complete"] && (double)row["A_missing_pct"] > 10 && (bool)row["D_complete"] && (double)row["D_missing_pct"] == 0, $"{row["A_missing_pct"]:F1} % then {row["D_missing_pct"]}");
        return good ? 0 : 1;
    }

    // the peak of the resident memory since the last reset (Linux; elsewhere since the start of the process)
    static void ResetPeak() { try { File.WriteAllText("/proc/self/clear_refs", "5"); } catch (Exception) { } }
    static double PeakMB()
    {
        try { foreach (string l in File.ReadLines("/proc/self/status")) if (l.StartsWith("VmHWM:")) return Math.Round(double.Parse(l.Substring(6).Replace("kB", "").Trim(), CultureInfo.InvariantCulture) / 1024); } catch (IOException) { }
        using (var me = Process.GetCurrentProcess()) return Math.Round(me.PeakWorkingSet64 / 1048576.0);
    }
}
