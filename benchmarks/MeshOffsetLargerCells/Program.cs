using System;
using System.Diagnostics;
using System.Globalization;
using System.Linq;
using g3;
using gs;

/// <summary>
/// One offset of one model (#3201), default settings: args are the mesh file, Outward or Inward, and the distance as a fraction of the bounding box diagonal ("canary" after them:
/// a node limit of 20 million). The library is the one it is built against: MeshOffset, or with LARGER its option LargerCells. "judge" as the last argument: Judge.cs instead of the
/// time. Prints one JSON line without geometry.
/// </summary>
static class Program
{
    public static ulong Hash(DMesh3 m, double scale)
    {
        ulong h = 14695981039346656037;
        if (m == null) return 0;
        foreach (int v in m.VertexIndices()) { Vector3d p = m.GetVertex(v); for (int i = 0; i < 3; ++i) h = (h ^ (ulong)BitConverter.DoubleToInt64Bits(scale * p[i])) * 1099511628211; }
        foreach (Index3i t in m.Triangles()) h = (h ^ ((ulong)t.a << 40) ^ ((ulong)t.b << 20) ^ (ulong)t.c) * 1099511628211;
        return h;
    }

    public static MeshOffset Make(DMesh3 m, double d, string[] args)
    {
        var o = new MeshOffset(m, d);
#if LARGER
        o.LargerCells = true;
#endif
        if (args.Contains("canary")) o.MaxStoredNodes = 20000000;
        return o;
    }

    static int Main(string[] args)
    {
        CultureInfo.CurrentCulture = CultureInfo.InvariantCulture;
        if (args.Contains("judge")) { JudgeRun.Go(args); return 0; }
        // (the first call of the code is not part of the time)
        Make(new TrivialBox3Generator { NoSharedVertices = false }.Generate().MakeDMesh(), 0.1, args).Compute();
        DMesh3 m = StandardMeshReader.ReadMesh(args[0]);
        MeshOffset o = Make(m, double.Parse(args[2]) * m.CachedBounds.DiagonalLength * (args[1] == "Outward" ? 1 : -1), args);
        var time = Stopwatch.StartNew();
        o.Compute();
        long ms = time.ElapsedMilliseconds;
        // the smallest angle of each triangle: from the double area and the two longest sides
        int below = 0, tris = o.Result?.TriangleCount ?? 0;
        double sine = Math.Sin(Math.PI / 180);
        if (o.Result != null)
            foreach (int t in o.Result.TriangleIndices()) {
                Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero;
                o.Result.GetTriVertices(t, ref a, ref b, ref c);
                double x = (b - a).LengthSquared, y = (c - b).LengthSquared, z = (a - c).LengthSquared, shortest = Math.Min(x, Math.Min(y, z));
                if ((b - a).Cross(c - a).LengthSquared < sine * sine * x * y * z / shortest) ++below;
            }
        string arm = "master", used = "";
#if LARGER
        arm = "new"; used = o.UsedLargerCells ? "yes" : "no";
#endif
        string flag(bool b) => b ? "true" : "false";
        double dev = double.IsInfinity(o.BandDeviation) ? -1 : o.BandDeviation / Math.Abs(o.Distance);
        Console.WriteLine($"{{\"arm\":\"{arm}\",\"used\":\"{used}\",\"status\":\"{o.ResultStatus}\",\"ms\":{ms},\"result_tris\":{tris},\"below1\":{below},\"certified\":{flag(o.BandCertified)},\"complete\":{flag(o.SurfaceComplete)},"
            + $"\"free\":{flag(o.SelfIntersectionFree)},\"closed\":{flag(o.Result != null && o.Result.IsClosed())},\"missing\":{o.MissingPoints},\"thin\":{o.MissingThinPoints},\"uncertified\":{o.UncertifiedTriangles},"
            + $"\"deviation\":{dev:f5},\"reject\":\"{o.RefineRejectReason}\",\"hash\":\"{Hash(o.Result, 1):X}\",\"steps\":{{{string.Join(",", o.PhaseMilliseconds.Select(k => $"\"{k.Key}\":{k.Value}"))}}}}}");
        return 0;
    }
}
