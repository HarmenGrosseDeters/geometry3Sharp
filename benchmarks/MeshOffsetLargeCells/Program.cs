using System;
using System.Diagnostics;
using System.Globalization;
using System.Linq;
using g3;
using gs;

/// <summary>
/// One offset of one model (#3201): args are the mesh file, Outward or Inward, and the distance as a fraction of the bounding box diagonal. A cell of a quarter of the distance, repair of
/// missing surface off. The library is the one it is built against: MeshOffset, or with PROTOTYPE its large-cell version. Prints one JSON line without geometry.
/// </summary>
static class Program
{
    static ulong Hash(DMesh3 m)
    {
        ulong h = 14695981039346656037;
        if (m == null) return 0;
        foreach (int v in m.VertexIndices()) { Vector3d p = m.GetVertex(v); for (int i = 0; i < 3; ++i) h = (h ^ (ulong)BitConverter.DoubleToInt64Bits(p[i])) * 1099511628211; }
        foreach (Index3i t in m.Triangles()) h = (h ^ ((ulong)t.a << 40) ^ ((ulong)t.b << 20) ^ (ulong)t.c) * 1099511628211;
        return h;
    }

    static int Main(string[] args)
    {
        CultureInfo.CurrentCulture = CultureInfo.InvariantCulture;
        // (the first call of the code is not part of the time)
        Offset(new TrivialBox3Generator { NoSharedVertices = false }.Generate().MakeDMesh(), 0.1, null);
        DMesh3 m = StandardMeshReader.ReadMesh(args[0]);
        double d = double.Parse(args[2]) * m.CachedBounds.DiagonalLength * (args[1] == "Outward" ? 1 : -1);
        Offset(m, d, Console.WriteLine);
        return 0;
    }

    static void Offset(DMesh3 m, double d, Action<string> print)
    {
#if PROTOTYPE
        const string Arm = "new";
        var o = new MeshOffsetAdaptivePrototype(m, d) { RelativeCellSize = 0.25, MaxStoredNodes = 20000000 };
#else
        const string Arm = "master";
        var o = new MeshOffset(m, d) { RelativeCellSize = 0.25, RefineMissingSurface = false, MaxStoredNodes = 20000000 };
#endif
        var time = Stopwatch.StartNew();
        o.Compute();
        long ms = time.ElapsedMilliseconds;
        if (print == null) return;
        string flag(bool b) => b ? "true" : "false";
        double dev = double.IsInfinity(o.BandDeviation) ? -1 : o.BandDeviation / Math.Abs(d);
        print($"{{\"arm\":\"{Arm}\",\"status\":\"{o.ResultStatus}\",\"ms\":{ms},\"result_tris\":{o.Result?.TriangleCount ?? 0},\"certified\":{flag(o.BandCertified)},\"complete\":{flag(o.SurfaceComplete)},"
            + $"\"free\":{flag(o.SelfIntersectionFree)},\"closed\":{flag(o.Result != null && o.Result.IsClosed())},\"missing\":{o.MissingPoints},\"thin\":{o.MissingThinPoints},\"uncertified\":{o.UncertifiedTriangles},"
            + $"\"deviation\":{dev:f5},\"hash\":\"{Hash(o.Result):X}\",\"steps\":{{{string.Join(",", o.PhaseMilliseconds.Select(k => $"\"{k.Key}\":{k.Value}"))}}}}}");
    }
}
