using System;
using System.Diagnostics;
using System.Globalization;
using System.IO;
using System.Linq;
using g3;
using gs;

/// <summary>
/// #3297: MeshTetrahedralization.KeepInputSurface through the public API, one row per mesh in the columns of `tetfile` (status in column 3, the reason of a
/// refusal at the end); `cdt &lt;out&gt;` also writes the tets before the improvement, to compare them with TetCdtReference (G3_FLIP=1e-6 G3_EXPORT).
/// </summary>
static class KeepSurfaceProbe
{
    public static int Run(string[] args)
    {
        var inv = CultureInfo.InvariantCulture;
        string F(double x) => x.ToString("G6", inv);
        DMesh3 input = SurfaceRouteProbe.Weld(StandardMeshReader.ReadMergedMesh(args[1])); string id = args[2];
        if (args.Length > 4) {
            var raw = new MeshTetrahedralization(input) { KeepInputSurface = true, Improve = false }; raw.Compute();
            if (raw.Result != null)
                File.WriteAllLines(args[4], raw.Result.Vertices.Select(v => "v " + v.x.ToString("R", inv) + " " + v.y.ToString("R", inv) + " " + v.z.ToString("R", inv))
                    .Concat(raw.Result.Tets.Select(t => "t " + t.a + " " + t.b + " " + t.c + " " + t.d)));
            Console.Error.WriteLine("cdt," + id + "," + raw.Status + "," + raw.Error);
            return 0;
        }
        double limit = double.Parse(Environment.GetEnvironmentVariable("G3_LIMIT_S") ?? "1e9", inv), diag = input.CachedBounds.DiagonalLength;
        var sw = Stopwatch.StartNew();
        var tm = new MeshTetrahedralization(input) { KeepInputSurface = true, CancelF = () => sw.Elapsed.TotalSeconds > limit };
        tm.Compute();
        double secs = sw.Elapsed.TotalSeconds;
        string counts = string.Join(" ", tm.Counts.Where(c => !c.Key.StartsWith("improve_")).Select(c => c.Key + "=" + c.Value));
        if (tm.Result == null) { Console.WriteLine(string.Join(",", id, "KEEP", 0, tm.Status, input.TriangleCount, 0, 0, 0, 0, F(secs), "", "", "", "", "", counts + " " + tm.Error?.Replace(',', ';'))); return 0; }
        DMesh3 boundary = tm.Result.ToSurfaceMesh();
        double Dist(DMesh3 a, DMesh3 b)
        {
            var d = new MeshDeviation(a, b) { Sign = MeshDeviation.Signs.Unsigned, ComputeCertifiedBound = true, CertifiedTolerance = 1e-4 * diag };
            return d.Compute() ? d.HausdorffUpperBound / diag : double.NaN;
        }
        var q = TetMeshQuality.Measure(tm.Result);
        int below = tm.Result.Tets.Count(t => TetMeshQuality.Measure(tm.Result.Vertices[t.a], tm.Result.Vertices[t.b], tm.Result.Vertices[t.c], tm.Result.Vertices[t.d], out _, out double lo, out _) && lo < 5);
        Console.WriteLine(string.Join(",", id, "KEEP", 0, "Done", input.TriangleCount, boundary.TriangleCount, 0, 0, tm.Result.Tets.Count, F(secs), F(tm.Fidelity.VolumeDrift), F(Dist(boundary, input)), F(Dist(input, boundary)),
            F(q.MinDihedral.Worst), F(q.MinDihedral.Worst1Percent), "below 5: " + below + " " + counts + " valid " + (TetMeshQuality.NotValidReason(tm.Result) ?? "yes")));
        return 0;
    }
}
