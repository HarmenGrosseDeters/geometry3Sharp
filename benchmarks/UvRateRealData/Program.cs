// Success rate of the UV maps on real meshes (issue 3930, R8 follow-up). Run by .github/workflows/real-data-run.yml:
//   dotnet run -- <data folder>       the canary, then every mesh file of the folder, each arm in its own process
//   dotnet run -- --one <arm> <file>  one arm on one file
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.IO;
using System.Linq;
using g3;

static class Program
{
    const int TimeoutSeconds = 600;
    static string[] Arms = { "atlas", "bff", "cones" };

    static int Main(string[] args)
    {
        if (args.Length == 3 && args[0] == "--one") {
            DMesh3 m = Read(args[2]);
            if (m == null) { Console.WriteLine("RESULT unreadable"); return 0; }
            Console.WriteLine("RESULT " + (args[1] == "bff" ? Bff(m) : args[1] == "cones" ? Cones(m)
                : Atlas(m, args[1] == "atlasold" ? int.MaxValue : (int?)null)));
            return 0;
        }
        if (!Canary())
            return 1;
        bool compare = args.Length == 2 && args[0] == "compare";     // the atlas without and with the distance split of #4205
        if (compare)
            Arms = new[] { "atlasold", "atlasnew" };
        string[] files = Directory.GetFiles(args[^1], "thingi_*").OrderBy(f => f, StringComparer.Ordinal).ToArray();
        var counts = new SortedDictionary<string, int>(StringComparer.Ordinal);
        int passed = 0;
        foreach (string file in files) {
            bool read = true;
            foreach (string arm in Arms) {
                var watch = Stopwatch.StartNew();
                string result = Child(arm, file);
                string verdict = result.Split(' ')[0];
                read &= verdict != "unreadable";
                counts[arm + " " + verdict] = counts.GetValueOrDefault(arm + " " + verdict) + 1;
                Console.WriteLine($"{Path.GetFileNameWithoutExtension(file)} {arm} {watch.Elapsed.TotalSeconds:F1}s {result}");
            }
            if (read) passed++;
        }
        foreach (var kv in counts)
            Console.WriteLine($"TOTAL {kv.Key} {kv.Value}");
        Console.WriteLine($"REAL-DATA SUMMARY: cases={files.Length} passed={passed}");
        return 0;
    }

    static string Child(string arm, string file)
    {
        var start = new ProcessStartInfo("dotnet") { RedirectStandardOutput = true, RedirectStandardError = true, UseShellExecute = false };
        foreach (string a in new[] { typeof(Program).Assembly.Location, "--one", arm, file })
            start.ArgumentList.Add(a);
        using var p = Process.Start(start);
        var output = p.StandardOutput.ReadToEndAsync();
        var error = p.StandardError.ReadToEndAsync();
        if (!p.WaitForExit(TimeoutSeconds * 1000)) {
            p.Kill(true);
            return "timeout";
        }
        string line = output.Result.Split('\n').LastOrDefault(l => l.StartsWith("RESULT ", StringComparison.Ordinal));
        if (line != null)
            return line.Substring(7).TrimEnd();
        string first = error.Result.Split('\n').FirstOrDefault(l => l.Length > 0) ?? "";
        return "crashed exit " + p.ExitCode + " " + first.Replace(file, "<file>");
    }

    static DMesh3 Read(string file)
    {
        DMesh3 m = StandardMeshReader.ReadMesh(file);
        if (m == null || m.TriangleCount == 0)
            return null;
        new gs.MergeCoincidentEdges(m).Apply();
        return new DMesh3(m, true);
    }

    // the triangles of the largest part (connected through edges)
    static DMesh3 LargestPart(DMesh3 m)
    {
        var uf = new UF(m.MaxTriangleID);
        foreach (int e in m.EdgeIndices()) {
            Index2i t = m.GetEdgeT(e);
            if (t.b >= 0) uf.Union(t.a, t.b);
        }
        var part = m.TriangleIndices().GroupBy(uf.Find).OrderByDescending(g => g.Count()).First();
        var sub = new DMesh3();
        var map = new Dictionary<int, int>();
        foreach (int tid in part) {
            Index3i t = m.GetTriangle(tid), n = Index3i.Zero;
            for (int j = 0; j < 3; ++j) {
                if (!map.TryGetValue(t[j], out int v)) map[t[j]] = v = sub.AppendVertex(m.GetVertex(t[j]));
                n[j] = v;
            }
            sub.AppendTriangle(n);
        }
        return sub;
    }

    // --- single charts: flipped, collapsed and missing triangles are faults; overlap is not promised and only listed

    static string Bff(DMesh3 m)
    {
        DMesh3 part = LargestPart(m);
        var cut = new MeshDiscCut(part);
        if (!cut.Compute())
            return "refused cut " + cut.Status;
        return Single(part, cut.CutMesh, new BoundaryFirstFlattening(cut.CutMesh).Compute());
    }

    static string Cones(DMesh3 m)
    {
        DMesh3 part = LargestPart(m);
        var cones = new ConeFlattening(part);
        ParameterizationResult r = cones.Compute();
        return Single(part, cones.CutMesh, r);
    }

    static string Single(DMesh3 part, DMesh3 disc, ParameterizationResult r)
    {
        if (r.UV == null)
            return "refused " + r.Status;
        var lay = Layout.Of(disc, r.UV);
        int collapsed = lay.Degenerate.Count(t => Geo.Shape(disc, t) > 1e-12);
        string detail = $"status {r.Status} triangles {disc.TriangleCount}/{part.TriangleCount} flipped {lay.Inverted.Count} collapsed {collapsed} overlaps {lay.PairCount}";
        if (r.Status == ParameterizationStatus.FlippedTriangles)
            return "marked " + detail;
        if (!r.Succeeded)
            return "refused " + detail;
        return (lay.Inverted.Count > 0 || collapsed > 0 || disc.TriangleCount != part.TriangleCount ? "wrong " : "right ") + detail;
    }

    // --- atlas

    class Map
    {
        public DMesh3 Mesh;
        public Vector2d[] UV;
        public int[] ToInputVertex, ToInputTriangle, Chart;
        public int Charts;
    }

    // splitFloor: the internal UVAtlasGenerator.DistanceSplitFloor (int.MaxValue: every split by normals, as before)
    static string Atlas(DMesh3 m, int? splitFloor = null)
    {
        var g = new UVAtlasGenerator(m);
        const System.Reflection.BindingFlags hidden = System.Reflection.BindingFlags.Instance | System.Reflection.BindingFlags.NonPublic;
        var floor = typeof(UVAtlasGenerator).GetField("DistanceSplitFloor", hidden);
        if (splitFloor.HasValue)
            floor.SetValue(g, splitFloor.Value);
        g.Compute();
        if (g.AtlasMesh == null || g.UV == null || g.Status == UVAtlasStatus.Failed)
            return "refused " + g.Status;
        var map = new Map { Mesh = g.AtlasMesh, UV = g.UV, ToInputVertex = g.AtlasToInputVertex, ToInputTriangle = g.AtlasToInputTriangle, Chart = g.TriangleChart, Charts = g.ChartCount };
        List<string> faults = Judge(m, map, g.PaddingLowered ? 0 : g.Padding, g.Status == UVAtlasStatus.Success,
            g.MaxAreaDistortion, g.MaxConformalDistortion, g.FloatRoundingDefects);
        var skipped = typeof(UVAtlasGenerator).GetField("DistanceSplits", hidden);
        long hash = 17;
        foreach (Vector2d uv in g.UV)
            hash = hash * 31 + BitConverter.DoubleToInt64Bits(uv.x) * 7 + BitConverter.DoubleToInt64Bits(uv.y);
        string detail = $"skipped {(skipped == null ? -1 : skipped.GetValue(g))} hash {hash:x} coverage {g.Coverage:F3} seam {g.SeamLength / Math.Sqrt(Math.Max(1e-300, Enumerable.Range(0, m.MaxTriangleID).Where(m.IsTriangle).Sum(t => m.GetTriArea(t)))):F1} status {g.Status} triangles {m.TriangleCount} charts {g.ChartCount} over {g.ChartsOverLimit} lowered {g.PaddingLowered} float {g.FloatRoundingDefects}";
        if (faults.Count > 0)
            return "wrong " + detail + " faults: " + string.Join("; ", faults);
        return (g.Status == UVAtlasStatus.Success && !g.PaddingLowered && g.FloatRoundingDefects == 0 ? "right " : "marked ") + detail;
    }

    static List<string> Judge(DMesh3 input, Map map, double padding, bool withinLimits, double maxArea, double maxConformal, int reportedFloat)
    {
        var faults = new List<string>();
        DMesh3 a = map.Mesh;
        Vector2d[] uv = map.UV;
        var seen = new HashSet<int>();
        foreach (int t in a.TriangleIndices()) {
            int it = map.ToInputTriangle[t];
            Index3i ai = a.GetTriangle(t), want = input.GetTriangle(it);
            var got = new Index3i(map.ToInputVertex[ai.a], map.ToInputVertex[ai.b], map.ToInputVertex[ai.c]);
            bool same = got.Equals(want) || got.Equals(new Index3i(want.b, want.c, want.a)) || got.Equals(new Index3i(want.c, want.a, want.b));
            if (same && a.GetVertex(ai.a) == input.GetVertex(got.a) && a.GetVertex(ai.b) == input.GetVertex(got.b) && a.GetVertex(ai.c) == input.GetVertex(got.c))
                seen.Add(it);
        }
        if (seen.Count != input.TriangleCount || a.TriangleCount != input.TriangleCount)
            faults.Add($"triangles without UVs {input.TriangleCount - seen.Count}");

        var lay = Layout.Of(a, uv);
        int collapsed = lay.Degenerate.Count(t => Geo.Shape(a, t) > 1e-12);
        if (lay.PairCount > 0 || lay.Inverted.Count > 0 || collapsed > 0)
            faults.Add($"overlaps {lay.PairCount} flipped {lay.Inverted.Count} collapsed {collapsed}");
        var stored = uv.Select(p => (Vector2d)(Vector2f)p).ToArray();
        var fl = Layout.Of(a, stored);
        int fd = fl.PairCount + fl.Inverted.Count + fl.Degenerate.Count(t => Geo.Shape(a, t) > 1e-12);
        if (fd > 0 && reportedFloat == 0)
            faults.Add($"float UVs have {fd} unreported defects");

        var tris = Enumerable.Range(0, map.Charts).Select(_ => new List<int>()).ToArray();
        var box = Enumerable.Range(0, map.Charts).Select(_ => AxisAlignedBox2d.Empty).ToArray();
        foreach (int t in a.TriangleIndices()) {
            int c = map.Chart[t];
            tris[c].Add(t);
            Index3i i = a.GetTriangle(t);
            box[c].Contain(uv[i.a]); box[c].Contain(uv[i.b]); box[c].Contain(uv[i.c]);
        }
        if (box.Any(b => b.Min.x < 0 || b.Min.y < 0 || b.Max.x > 1 || b.Max.y > 1))
            faults.Add("outside the unit square");
        // chart boxes at least the padding apart, and from the border
        double tol = 1e-9 * padding + 1e-12;
        if (padding > 0) {
            if (box.Any(b => Math.Min(Math.Min(b.Min.x, b.Min.y), Math.Min(1 - b.Max.x, 1 - b.Max.y)) < padding - tol))
                faults.Add("chart closer to the border than Padding");
            var order = Enumerable.Range(0, map.Charts).OrderBy(c => box[c].Min.x).ToArray();
            int close = 0;
            for (int i = 0; i < order.Length; ++i)
                for (int j = i + 1; j < order.Length && box[order[j]].Min.x - box[order[i]].Max.x < padding - tol; ++j) {
                    var p = box[order[i]]; var q = box[order[j]];
                    if (Math.Max(q.Min.x - p.Max.x, Math.Max(q.Min.y - p.Max.y, p.Min.y - q.Max.y)) < padding - tol) close++;
                }
            if (close > 0)
                faults.Add($"chart pairs closer than Padding {close}");
        }
        if (withinLimits) {
            int over = 0;
            double worstArea = 0, worstConformal = 0;
            foreach (var chart in tris) {
                var d = Geo.Dist(a, chart, uv);
                if (d.n == 0) continue;
                if (d.area > maxArea * (1 + 1e-4) || d.conf > maxConformal * (1 + 1e-4)) over++;
                worstArea = Math.Max(worstArea, d.area); worstConformal = Math.Max(worstConformal, d.conf);
            }
            if (over > 0)
                faults.Add($"charts over the stretch limits {over}, worst area {worstArea:G4} conformal {worstConformal:G4}");
        }
        return faults;
    }

    // --- canary: a cube must be right, and each planted fault must be found

    static bool Canary()
    {
        DMesh3 cube = new TrivialBox3Generator().Generate().MakeDMesh();
        var g = new UVAtlasGenerator(cube);
        g.Compute();
        Func<Vector2d[], DMesh3, List<string>> judge = (uv, mesh) => Judge(cube,
            new Map { Mesh = mesh, UV = uv, ToInputVertex = g.AtlasToInputVertex, ToInputTriangle = g.AtlasToInputTriangle, Chart = g.TriangleChart, Charts = g.ChartCount },
            g.Padding, true, g.MaxAreaDistortion, g.MaxConformalDistortion, g.FloatRoundingDefects);
        var bad = new List<string>();
        if (!Atlas(cube).StartsWith("right ", StringComparison.Ordinal)) bad.Add("cube not right: " + Atlas(cube));
        Index3i first = g.AtlasMesh.GetTriangle(g.AtlasMesh.TriangleIndices().First());

        var flipped = (Vector2d[])g.UV.Clone();
        (flipped[first.a], flipped[first.b]) = (flipped[first.b], flipped[first.a]);
        if (!judge(flipped, g.AtlasMesh).Any(f => f.Contains("flipped"))) bad.Add("flip not found");

        var stacked = (Vector2d[])g.UV.Clone();
        for (int i = 0; i < stacked.Length; ++i) stacked[i] = new Vector2d(0.25 + 0.5 * stacked[i].x, 0.25 + 0.5 * stacked[i].y);
        var all = (Vector2d[])stacked.Clone();
        foreach (int v in g.AtlasMesh.VertexIndices()) all[v] = new Vector2d(0.3 + 0.3 * (g.AtlasMesh.GetVertex(v).x > 0 ? 1 : 0), 0.3 + 0.3 * (g.AtlasMesh.GetVertex(v).y > 0 ? 1 : 0));
        if (!judge(all, g.AtlasMesh).Any(f => f.Contains("overlaps"))) bad.Add("overlap not found");

        var shorter = new DMesh3(g.AtlasMesh);
        shorter.RemoveTriangle(shorter.TriangleIndices().First(), false, false);
        if (!judge(g.UV, shorter).Any(f => f.Contains("without UVs"))) bad.Add("missing triangle not found");

        var squeezed = g.UV.Select(p => new Vector2d(p.x, 0.1 * p.y + 0.3)).ToArray();
        if (!judge(squeezed, g.AtlasMesh).Any(f => f.Contains("stretch"))) bad.Add("stretch not found");

        // slivers of shape 1e-9 moved rigidly into the plane are not stretched, in any direction (they were "wrong")
        for (int k = 0; k < 90; ++k) {
            double turn = 0.07 * k, co = Math.Cos(turn), si = Math.Sin(turn);
            var flat = new[] { new Vector2d(0, 0), new Vector2d(1, 0), new Vector2d(0.3, 1e-9 * (1 + k % 7)) };
            var thin = new DMesh3();
            var place = new Vector2d[3];
            for (int i = 0; i < 3; ++i) {
                place[i] = new Vector2d(co * flat[i].x - si * flat[i].y, si * flat[i].x + co * flat[i].y);
                thin.AppendVertex(new Vector3d(0.6 * flat[i].x, flat[i].y, 0.8 * flat[i].x));
            }
            thin.AppendTriangle(0, 1, 2);
            var (s1, s2) = Geo.Singular(thin, 0, place);
            if (!(Math.Abs(s1 - 1) < 1e-4 && Math.Abs(s2 - 1) < 1e-4)) {
                bad.Add($"sliver {k} read as stretched {s1:G4} {s2:G4}");
                break;
            }
        }

        Console.WriteLine(bad.Count == 0 ? "CANARY PASS" : "CANARY FAIL " + string.Join("; ", bad));
        return bad.Count == 0;
    }
}
