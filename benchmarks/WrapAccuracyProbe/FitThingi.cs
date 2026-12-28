using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Threading.Tasks;
using g3;
using gs;

/// <summary>
/// MeshAlphaWrap.FitToInput against the plain wrap and SnapToInput on real files (issue #4474, bars registered there): fit &lt;folder&gt;.
/// The judge shares nothing with the option: distances at 40000 area samples each way, volume, clean check with a separate count of crossings, topology.
/// Before the files: a box with a known volume error (canary), and a fitted result with one vertex pulled far out, which the judge must refuse.
/// Prints names, counts and times only.
/// </summary>
static class FitThingi
{
    const int Samples = 40000, MaxTriangles = 600000;
    static readonly (double alpha, double offset)[] Settings = { (40, 600), (300, 3000) };

    sealed class Row
    {
        public string Setting, Faults = "";
        public bool Closed;
        public double[] Volume = new double[3], Mean = new double[3], Max = new double[3], InputMean = new double[3], InputMax = new double[3], Ms = new double[3];
        public int[] Triangles = new int[3];
        public bool KeptPlain, Limit;
    }

    public static int Run(string[] args)
    {
        string dir = args[args.Length - 1];
        Console.WriteLine("processors " + Environment.ProcessorCount);
        if (!Canary()) { Console.WriteLine("CANARY FAIL"); return 1; }
        Console.WriteLine("CANARY PASS");
        Console.WriteLine("row|file|input_tris|closed_clean|setting|tris wrap snap fit|ms wrap snap fit|vol% wrap snap fit|mean% to input|max% to input|mean% from input|max% from input|kept_plain|limit|faults");
        var rows = new List<Row>();
        int cases = 0, passed = 0;
        foreach (string file in Directory.GetFiles(dir, "thingi_*").OrderBy(f => f, StringComparer.Ordinal)) {
            string name = Path.GetFileNameWithoutExtension(file);
            cases++;
            try {
                DMesh3 input = Read(file);
                if (input == null || input.TriangleCount == 0 || input.TriangleCount > MaxTriangles) { Console.WriteLine($"row|{name}|{input?.TriangleCount ?? 0}|not run: size"); continue; }
                bool ok = true;
                foreach (var (alpha, offset) in Settings) {
                    Row r = Judge(input, alpha, offset, null, out string status);
                    if (r == null) { Console.WriteLine($"row|{name}|{input.TriangleCount}||d/{alpha}|not run: {status}"); ok = false; continue; }
                    Print(name, input, r);
                    rows.Add(r);
                    ok &= r.Faults == "";
                }
                // the same model far from the origin, as at map coordinates: there the result is moved back with rounding
                Row far = Judge(Moved(input), Settings[0].alpha, Settings[0].offset, null, out string farStatus);
                if (far == null) { Console.WriteLine($"row|{name}|{input.TriangleCount}||moved|not run: {farStatus}"); ok = false; }
                else {
                    far.Setting = "moved";
                    Print(name, input, far);
                    rows.Add(far);
                    ok &= far.Faults == "";
                }
                if (ok) passed++;
            } catch (Exception e) { Console.WriteLine($"row|{name}|error {e.GetType().Name}"); }
        }
        foreach (var g in rows.GroupBy(r => r.Setting)) Summary(g.Key, g.ToList());
        Console.WriteLine($"REAL-DATA SUMMARY: cases={cases} passed={passed}");
        return 0;
    }

    // as a model of 2 m at UTM coordinates
    static DMesh3 Moved(DMesh3 input)
    {
        var m = new DMesh3(input, true);
        AxisAlignedBox3d box = m.GetBounds();
        MeshTransforms.Translate(m, new Vector3d(632117.25, 5712043.5, 113.75) * (0.5 * box.DiagonalLength) - box.Center);
        return m;
    }

    static bool Canary()
    {
        DMesh3 box = new TrivialBox3Generator() { Box = new Box3d(Vector3d.Zero, new Vector3d(5, 3, 2)) }.Generate().MakeDMesh();
        double d = box.GetBounds().DiagonalLength, area = 8 * (15 + 10 + 6), volume = 8 * 30;
        Judge(box, 40, 600, null, out _);      // JIT
        Row r = Judge(box, 40, 600, null, out _);
        if (r == null) return false;
        Print("canary_box", box, r);
        double known = 100 * d / 600 * area / volume;
        bool right = r.Faults == "" && r.Closed && Math.Abs(r.Volume[0] - known) < 0.1 * known && Math.Abs(r.Volume[2]) < 0.05;
        Row planted = Judge(box, 40, 600, m => { int v = m.VertexIndices().First(); m.SetVertex(v, m.GetVertex(v) * 1.5); }, out _);
        Print("canary_planted", box, planted);
        return right && planted.Faults.Contains("max");
    }

    static Row Judge(DMesh3 input, double alpha, double offset, Action<DMesh3> damage, out string status)
    {
        double d = input.GetBounds().DiagonalLength, off = d / offset;
        var row = new Row { Setting = "d/" + alpha };
        var result = new DMesh3[3];
        int repeats = alpha < 100 ? 3 : 1;
        status = "";
        for (int k = 0; k < 3; ++k) {
            var times = new List<double>();
            for (int i = 0; i < repeats; ++i) {
                var w = new MeshAlphaWrap(input) { Alpha = d / alpha, Offset = off, SnapToInput = k == 1, FitToInput = k == 2 };
                var clock = Stopwatch.StartNew();
                w.Compute();
                times.Add(clock.Elapsed.TotalMilliseconds);
                status = w.Status.ToString();
                if (w.Status != MeshAlphaWrap.WrapStatus.Success) return null;
                result[k] = w.Result;
                if (k == 2) { row.KeptPlain = w.FitReport.KeptPlainWrap; row.Limit = w.FitReport.LimitReached; }
            }
            times.Sort();
            row.Ms[k] = times[times.Count / 2];
        }
        damage?.Invoke(result[2]);
        double v = Volume(input);
        row.Closed = input.IsClosed() && string.IsNullOrEmpty(MeshRobustRepair.NotCleanReason(input)) && v > 0;
        for (int k = 0; k < 3; ++k) {
            row.Triangles[k] = result[k].TriangleCount;
            row.Volume[k] = row.Closed ? 100 * (Volume(result[k]) - v) / v : double.NaN;
            Distances(result[k], input, out row.Mean[k], out row.Max[k]);
            Distances(input, result[k], out row.InputMean[k], out row.InputMax[k]);
        }
        DMesh3 plain = result[0], fitted = result[2];
        if (NotClean(plain) == "" && NotClean(fitted) != "") row.Faults += "not_clean ";
        if (Euler(plain) != Euler(fitted) || Parts(plain) != Parts(fitted)) row.Faults += "topology ";
        // (a hundredth of an offset for the samples, which differ from mesh to mesh)
        if (row.Mean[2] > row.Mean[0] + 0.01 * off || row.InputMean[2] > row.InputMean[0] + 0.01 * off) row.Faults += "mean ";
        if (row.Max[2] > row.Max[0] + 1.01 * off || row.InputMax[2] > row.InputMax[0] + 1.01 * off) row.Faults += "max ";
        for (int k = 0; k < 3; ++k) { row.Mean[k] *= 100 / d; row.Max[k] *= 100 / d; row.InputMean[k] *= 100 / d; row.InputMax[k] *= 100 / d; }
        return row;
    }

    static string NotClean(DMesh3 m)
    {
        string why = MeshRobustRepair.NotCleanReason(m);
        return why != "" ? why : !m.IsClosed() ? "open" : MeshRepairMetrics.SelfIntersectionsAtMost(m, 10) > 0 ? "crossings" : "";
    }

    static int Euler(DMesh3 m) { return m.VertexCount - m.EdgeCount + m.TriangleCount; }
    static int Parts(DMesh3 m) { var c = new MeshConnectedComponents(m); c.FindConnectedT(); return c.Count; }

    static DMesh3 Read(string file)
    {
        var builder = new DMesh3Builder();
        var reader = new StandardMeshReader { MeshBuilder = builder };
        if (reader.Read(file, ReadOptions.Defaults).code != IOCode.Ok || builder.Meshes.Count == 0) return null;
        DMesh3 m = builder.Meshes.OrderByDescending(x => x.TriangleCount).First();
        new MergeCoincidentEdges(m).Apply();
        return new DMesh3(m, true);
    }

    static double Volume(DMesh3 m)
    {
        Vector3d c = m.GetBounds().Center, a = Vector3d.Zero, b = a, d = a;
        double s = 0;
        foreach (int t in m.TriangleIndices()) {
            m.GetTriVertices(t, ref a, ref b, ref d);
            s += (a - c).Dot((b - c).Cross(d - c)) / 6;
        }
        return s;
    }

    // samples of a, equally many per area, at a random place in the triangle; distance to b
    static void Distances(DMesh3 a, DMesh3 b, out double mean, out double max)
    {
        var tree = new DMeshAABBTree3(b, true);
        int[] tris = a.TriangleIndices().ToArray();
        var upTo = new double[tris.Length];
        double total = 0;
        for (int i = 0; i < tris.Length; ++i) { total += a.GetTriArea(tris[i]); upTo[i] = total; }
        var d = new double[Samples];
        Parallel.For(0, Samples, i => {
            int k = Array.BinarySearch(upTo, (i + 0.5) / Samples * total);
            if (k < 0) k = ~k;
            var rnd = new Random(i * 7919 + 1);
            double u = rnd.NextDouble(), v = rnd.NextDouble();
            if (u + v > 1) { u = 1 - u; v = 1 - v; }
            Vector3d p = Vector3d.Zero, q = p, r = p;
            a.GetTriVertices(tris[Math.Min(k, tris.Length - 1)], ref p, ref q, ref r);
            Vector3d x = p + u * (q - p) + v * (r - p);
            d[i] = Math.Sqrt(MeshQueries.TriangleDistance(b, tree.FindNearestTriangle(x), x).DistanceSquared);
        });
        mean = d.Average(); max = d.Max();
        // the vertices too: a single vertex pulled out has little area
        foreach (int v in a.VertexIndices()) {
            Vector3d x = a.GetVertex(v);
            max = Math.Max(max, Math.Sqrt(MeshQueries.TriangleDistance(b, tree.FindNearestTriangle(x), x).DistanceSquared));
        }
    }

    static string Three(double[] v, string format) { return string.Join(" ", v.Select(x => x.ToString(format, CultureInfo.InvariantCulture))); }

    static void Print(string name, DMesh3 input, Row r)
    {
        Console.WriteLine($"row|{name}|{input.TriangleCount}|{(r.Closed ? 1 : 0)}|{r.Setting}|{string.Join(" ", r.Triangles)}|{Three(r.Ms, "F0")}|{Three(r.Volume, "F2")}|{Three(r.Mean, "F4")}|{Three(r.Max, "F3")}|"
            + $"{Three(r.InputMean, "F4")}|{Three(r.InputMax, "F3")}|{(r.KeptPlain ? 1 : 0)}|{(r.Limit ? 1 : 0)}|{(r.Faults == "" ? "none" : r.Faults.Trim())}");
    }

    static double Median(IEnumerable<double> values)
    {
        double[] v = values.OrderBy(x => x).ToArray();
        return v.Length == 0 ? double.NaN : v.Length % 2 == 1 ? v[v.Length / 2] : 0.5 * (v[v.Length / 2 - 1] + v[v.Length / 2]);
    }

    static void Summary(string setting, List<Row> rows)
    {
        var closed = rows.Where(r => r.Closed).ToList();
        string F(double x, string f = "F2") => x.ToString(f, CultureInfo.InvariantCulture);
        Console.WriteLine($"summary|{setting}|files {rows.Count}, with faults {rows.Count(r => r.Faults != "")}, plain wrap kept {rows.Count(r => r.KeptPlain)}, limit reached {rows.Count(r => r.Limit)}");
        for (int k = 0; k < 3; ++k)
            Console.WriteLine($"summary|{setting}|{new[] { "wrap", "snap", "fit " }[k]}|closed {closed.Count}: median |volume error| {F(Median(closed.Select(r => Math.Abs(r.Volume[k]))))} %, within 1 %: {closed.Count(r => Math.Abs(r.Volume[k]) <= 1)}"
                + $"|all: median mean distance {F(Median(rows.Select(r => r.Mean[k])), "F4")} % of the diagonal, from the input {F(Median(rows.Select(r => r.InputMean[k])), "F4")} %");
        Console.WriteLine($"summary|{setting}|fit over snap, mean distance, median {F(Median(rows.Where(r => r.Mean[1] > 1e-6).Select(r => r.Mean[2] / r.Mean[1])))}|fit over wrap: triangles median {F(Median(rows.Select(r => (double)r.Triangles[2] / r.Triangles[0])))}"
            + $", time median {F(Median(rows.Select(r => r.Ms[2] / r.Ms[0])))}, in total {F(rows.Sum(r => r.Ms[2]) / rows.Sum(r => r.Ms[0]))}, largest {F(rows.Max(r => r.Ms[2] / r.Ms[0]))}");
    }
}
