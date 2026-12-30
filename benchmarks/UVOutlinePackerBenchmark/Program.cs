using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Reflection;
using g3;

class Program
{
    static readonly FieldInfo UseOutlineField = typeof(UVAtlasGenerator).GetField("UseOutlinePacking", BindingFlags.Instance | BindingFlags.NonPublic);
    static readonly FieldInfo UsedOutlineField = typeof(UVAtlasGenerator).GetField("UsedOutlinePacking", BindingFlags.Instance | BindingFlags.NonPublic);

    static double Median(List<double> xs)
    {
        xs.Sort();
        int n = xs.Count;
        return n % 2 == 1 ? xs[n / 2] : 0.5 * (xs[n / 2 - 1] + xs[n / 2]);
    }

    static UVAtlasGenerator RunOnce(DMesh3 mesh, bool useOutline, out double elapsedMs)
    {
        var gen = new UVAtlasGenerator(mesh);
        UseOutlineField.SetValue(gen, useOutline);
        var sw = Stopwatch.StartNew();
        gen.Compute();
        sw.Stop();
        elapsedMs = sw.Elapsed.TotalMilliseconds;
        return gen;
    }

    static void MeasureGap(DMesh3 mesh, Vector2d[] uv, int[] triChart, out double minBorder, out double minGap)
    {
        minBorder = double.PositiveInfinity;
        var edgeCount = new Dictionary<(int, int), (int Count, int Chart)>();
        foreach (int tid in mesh.TriangleIndices()) {
            Index3i t = mesh.GetTriangle(tid);
            int ci = triChart[tid];
            for (int j = 0; j < 3; ++j) {
                Vector2d p = uv[t[j]];
                double b = Math.Min(Math.Min(p.x, 1.0 - p.x), Math.Min(p.y, 1.0 - p.y));
                if (b < minBorder) minBorder = b;
                int u = t[j], v = t[(j + 1) % 3];
                var key = u < v ? (u, v) : (v, u);
                if (edgeCount.TryGetValue(key, out var e)) edgeCount[key] = (e.Count + 1, e.Chart);
                else edgeCount[key] = (1, ci);
            }
        }
        var bEdges = new List<(Vector2d A, Vector2d B, int Chart, double MinX, double MaxX, double MinY, double MaxY)>();
        foreach (var kv in edgeCount) {
            if (kv.Value.Count == 1) {
                Vector2d a = uv[kv.Key.Item1], b = uv[kv.Key.Item2];
                bEdges.Add((a, b, kv.Value.Chart, Math.Min(a.x, b.x), Math.Max(a.x, b.x), Math.Min(a.y, b.y), Math.Max(a.y, b.y)));
            }
        }
        bEdges.Sort((x, y) => x.MinX.CompareTo(y.MinX));
        minGap = double.PositiveInfinity;
        for (int i = 0; i < bEdges.Count; ++i) {
            var ei = bEdges[i];
            for (int j = i + 1; j < bEdges.Count; ++j) {
                var ej = bEdges[j];
                if (ej.MinX - ei.MaxX >= minGap) break;
                if (ei.Chart == ej.Chart) continue;
                double dy = Math.Max(0, Math.Max(ei.MinY - ej.MaxY, ej.MinY - ei.MaxY));
                if (dy >= minGap) continue;
                double dx = Math.Max(0, Math.Max(ei.MinX - ej.MaxX, ej.MinX - ei.MaxX));
                if (dx * dx + dy * dy >= minGap * minGap) continue;
                double d = Math.Sqrt(new DistSegment2Segment2(new Segment2d(ei.A, ei.B), new Segment2d(ej.A, ej.B)).GetSquared());
                if (d < minGap) minGap = d;
            }
        }
    }

    static bool RunCanary()
    {
        // Flat square frame with inner square hole + small square plate that tucks inside the hole.
        var mesh = new DMesh3();
        double outer = 10.0, inset = 1.5;
        double[] c = { 0, inset, outer - inset, outer };
        int[,] vid = new int[4, 4];
        for (int iy = 0; iy < 4; ++iy)
            for (int ix = 0; ix < 4; ++ix)
                vid[ix, iy] = mesh.AppendVertex(new Vector3d(c[ix], c[iy], 0));
        for (int iy = 0; iy < 3; ++iy)
            for (int ix = 0; ix < 3; ++ix) {
                if (ix == 1 && iy == 1) continue;
                mesh.AppendTriangle(vid[ix, iy], vid[ix + 1, iy], vid[ix + 1, iy + 1]);
                mesh.AppendTriangle(vid[ix, iy], vid[ix + 1, iy + 1], vid[ix, iy + 1]);
            }
        int q0 = mesh.AppendVertex(new Vector3d(20, 0, 2));
        int q1 = mesh.AppendVertex(new Vector3d(24, 0, 2));
        int q2 = mesh.AppendVertex(new Vector3d(24, 4, 2));
        int q3 = mesh.AppendVertex(new Vector3d(20, 4, 2));
        mesh.AppendTriangle(q0, q1, q2);
        mesh.AppendTriangle(q0, q2, q3);

        var oldGen = RunOnce(mesh, false, out _);
        var newGen = RunOnce(mesh, true, out _);
        if (!oldGen.Succeeded || !newGen.Succeeded) {
            Console.WriteLine($"CANARY FAIL: status old={oldGen.Status} new={newGen.Status}");
            return false;
        }
        bool used = (bool)UsedOutlineField.GetValue(newGen);
        MeasureGap(newGen.AtlasMesh, newGen.UV, newGen.TriangleChart, out double border, out double gap);
        if (!used || newGen.Coverage <= oldGen.Coverage + 0.05 ||
            newGen.Overlap.OverlappingPairs > 0 || newGen.Overlap.InvertedTriangles > 0 || newGen.CollapsedTriangleCount > 0 ||
            border < 0.005 - 1e-9 || gap < 0.005 - 1e-9) {
            Console.WriteLine(string.Format(CultureInfo.InvariantCulture,
                "CANARY FAIL: used={0} cov_old={1:F4} cov_new={2:F4} ov={3} inv={4} col={5} border={6:F5} gap={7:F5}",
                used, oldGen.Coverage, newGen.Coverage, newGen.Overlap.OverlappingPairs, newGen.Overlap.InvertedTriangles,
                newGen.CollapsedTriangleCount, border, gap));
            return false;
        }
        Console.WriteLine(string.Format(CultureInfo.InvariantCulture,
            "CANARY PASS cov_old={0:F4} cov_new={1:F4} gain={2:+0.0000;-0.0000} border={3:F5} gap={4:F5}",
            oldGen.Coverage, newGen.Coverage, newGen.Coverage - oldGen.Coverage, border, gap));
        return true;
    }

    static int Main(string[] args)
    {
        if (UseOutlineField == null || UsedOutlineField == null) {
            Console.WriteLine("CANARY FAIL: internal outline packing fields not found");
            return 1;
        }
        int rounds = 3;
        string dataDir = null;
        for (int i = 0; i < args.Length; ++i) {
            if (args[i] == "--rounds" && i + 1 < args.Length) rounds = int.Parse(args[++i], CultureInfo.InvariantCulture);
            else dataDir = args[i];
        }
        if (dataDir == null || !Directory.Exists(dataDir)) {
            Console.WriteLine("Usage: UVOutlinePackerBenchmark [--rounds N] <data_dir>");
            return 1;
        }
        if (!RunCanary()) return 1;

        var files = Directory.GetFiles(dataDir)
            .Where(f => {
                string ext = Path.GetExtension(f).ToLowerInvariant();
                return ext == ".stl" || ext == ".obj" || ext == ".ply" || ext == ".off";
            })
            .OrderBy(Path.GetFileName, StringComparer.Ordinal)
            .ToList();

        Console.WriteLine("id\ttris\tcharts_old\tcharts_new\tms_old\tms_new\toh_pct\tcov_old\tcov_new\tgain\tused\tov\tinv\tcol\tfrd_old\tfrd_new\tborder\tgap\tpad_old\tpad_new\tlow_old\tlow_new\tseam_diff\tarea_diff\tconf_diff\tstatus_old\tstatus_new\tok");

        int passed = 0, usedCount = 0;
        int covLoss = 0, defectCount = 0, padFail = 0, invariantFail = 0;
        int frdOldSum = 0, frdNewSum = 0;
        var gains = new List<double>();
        var ohList = new List<double>();
        string slowestOhId = "-", slowestMsId = "-";
        double slowestOh = double.NegativeInfinity, slowestMs = -1;

        foreach (string path in files) {
            string id = Path.GetFileNameWithoutExtension(path);
            if (id.StartsWith("thingi_", StringComparison.Ordinal)) id = id.Substring(7);
            DMesh3 mesh;
            try {
                mesh = StandardMeshReader.ReadMergedMesh(path);
            } catch (Exception ex) {
                Console.WriteLine($"{id}\t0\t0\t0\t0\t0\t0\t0\t0\t0\t0\t0\t0\t0\t0\t0\t0\t0\t0\t0\t0\t0\t0\t0\t0\tREAD_ERR\t{ex.GetType().Name}\tFAIL");
                continue;
            }
            if (mesh == null || mesh.TriangleCount == 0) {
                Console.WriteLine($"{id}\t0\t0\t0\t0\t0\t0\t0\t0\t0\t0\t0\t0\t0\t0\t0\t0\t0\t0\t0\t0\t0\t0\t0\t0\tEMPTY\tEMPTY\tFAIL");
                continue;
            }

            var tOld = new List<double>(rounds);
            var tNew = new List<double>(rounds);
            UVAtlasGenerator gOld = null, gNew = null;
            for (int r = 0; r < rounds; ++r) {
                if ((r & 1) == 0) {
                    gOld = RunOnce(mesh, false, out double m0);
                    gNew = RunOnce(mesh, true, out double m1);
                    tOld.Add(m0);
                    tNew.Add(m1);
                } else {
                    gNew = RunOnce(mesh, true, out double m1);
                    gOld = RunOnce(mesh, false, out double m0);
                    tOld.Add(m0);
                    tNew.Add(m1);
                }
            }

            double msOld = Median(tOld);
            double msNew = Median(tNew);
            double ohPct = msOld > 0 ? 100.0 * (msNew - msOld) / msOld : 0.0;
            bool used = (bool)UsedOutlineField.GetValue(gNew);
            if (used) usedCount++;

            double gain = gNew.Coverage - gOld.Coverage;
            bool hasUVNew = gNew.AtlasMesh != null && gNew.UV != null && gNew.TriangleChart != null;
            bool hasUVOld = gOld.AtlasMesh != null && gOld.UV != null && gOld.TriangleChart != null;
            double border = 0, gap = 0;
            int ov = gNew.Overlap != null ? gNew.Overlap.OverlappingPairs : -1;
            int inv = gNew.Overlap != null ? gNew.Overlap.InvertedTriangles : -1;
            int col = gNew.CollapsedTriangleCount;
            if (hasUVNew) {
                MeasureGap(gNew.AtlasMesh, gNew.UV, gNew.TriangleChart, out border, out gap);
            }
            double reqPad = hasUVOld ? Math.Min(gNew.Padding, gOld.AchievedPadding) - 1e-9 : -1;
            double seamDiff = Math.Abs(gNew.SeamLength - gOld.SeamLength);
            double areaDiff = (gNew.Distortion != null && gOld.Distortion != null)
                ? Math.Abs(gNew.Distortion.MeanAreaDistortion - gOld.Distortion.MeanAreaDistortion) : 0;
            double confDiff = (gNew.Distortion != null && gOld.Distortion != null)
                ? Math.Abs(gNew.Distortion.MeanConformal - gOld.Distortion.MeanConformal) : 0;

            bool caseBadCov = hasUVOld && hasUVNew && gain < -1e-12;
            bool caseBadDef = hasUVNew && (ov > 0 || inv > 0 || col > 0);
            bool caseBadPad = hasUVNew && gNew.ChartCount > 1 && (border < reqPad || gap < reqPad);
            bool caseBadInv = gNew.ChartCount != gOld.ChartCount || seamDiff > 1e-9 || areaDiff > 1e-9 || confDiff > 1e-9 || gNew.Status != gOld.Status;
            bool ok = !caseBadCov && !caseBadDef && !caseBadPad && !caseBadInv;
            if (caseBadCov) covLoss++;
            if (caseBadDef) defectCount++;
            if (caseBadPad) padFail++;
            if (caseBadInv) invariantFail++;
            if (ok) passed++;

            frdOldSum += gOld.FloatRoundingDefects;
            frdNewSum += gNew.FloatRoundingDefects;
            if (hasUVOld && hasUVNew) {
                gains.Add(gain);
                ohList.Add(ohPct);
                if (ohPct > slowestOh) { slowestOh = ohPct; slowestOhId = id; }
                if (msNew > slowestMs) { slowestMs = msNew; slowestMsId = id; }
            }

            Console.WriteLine(string.Format(CultureInfo.InvariantCulture,
                "{0}\t{1}\t{2}\t{3}\t{4:F1}\t{5:F1}\t{6:+0.0;-0.0}\t{7:F4}\t{8:F4}\t{9:+0.0000;-0.0000}\t{10}\t{11}\t{12}\t{13}\t{14}\t{15}\t{16:F5}\t{17:F5}\t{18:F5}\t{19:F5}\t{20}\t{21}\t{22:E1}\t{23:E1}\t{24:E1}\t{25}\t{26}\t{27}",
                id, mesh.TriangleCount, gOld.ChartCount, gNew.ChartCount, msOld, msNew, ohPct,
                gOld.Coverage, gNew.Coverage, gain, used ? 1 : 0, ov, inv, col,
                gOld.FloatRoundingDefects, gNew.FloatRoundingDefects,
                border, gap, gOld.AchievedPadding, gNew.AchievedPadding,
                gOld.PaddingLowered ? 1 : 0, gNew.PaddingLowered ? 1 : 0,
                seamDiff, areaDiff, confDiff, gOld.Status, gNew.Status, ok ? "PASS" : "FAIL"));
        }

        double medGain = gains.Count > 0 ? Median(new List<double>(gains)) : 0;
        double meanGain = gains.Count > 0 ? gains.Average() : 0;
        double minGain = gains.Count > 0 ? gains.Min() : 0;
        double maxGain = gains.Count > 0 ? gains.Max() : 0;
        double medOh = ohList.Count > 0 ? Median(new List<double>(ohList)) : 0;
        double maxOh = ohList.Count > 0 ? ohList.Max() : 0;
        Console.WriteLine(string.Format(CultureInfo.InvariantCulture,
            "STATS: n={0} used_outline={1} med_gain={2:+0.0000;-0.0000} mean_gain={3:+0.0000;-0.0000} min_gain={4:+0.0000;-0.0000} max_gain={5:+0.0000;-0.0000} med_oh={6:+0.0;-0.0}% max_oh={7:+0.0;-0.0}% slowest_oh={8} slowest_ms={9} ({10:F1}ms) cov_loss={11} ov_inv_col={12} pad_fail={13} inv_fail={14} frd_old={15} frd_new={16}",
            files.Count, usedCount, medGain, meanGain, minGain, maxGain, medOh, maxOh, slowestOhId, slowestMsId, slowestMs,
            covLoss, defectCount, padFail, invariantFail, frdOldSum, frdNewSum));
        Console.WriteLine($"REAL-DATA SUMMARY: cases={files.Count} passed={passed}");
        return passed == files.Count ? 0 : 1;
    }
}
