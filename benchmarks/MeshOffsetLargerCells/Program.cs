using System;
using System.Diagnostics;
using System.Globalization;
using System.Linq;
using g3;
using gs;

/// <summary>
/// MeshOffset with and without its option LargerCells (#3201) on one model, default settings otherwise. Args: the mesh file, Outward or Inward, the distance as a fraction of the
/// bounding box diagonal, and "plain" or "larger". One process per run, so that the peak memory is that of the run. Prints one JSON line without geometry.
/// </summary>
static class Program
{
    static MeshOffset Make(DMesh3 m, double d, bool larger)
    {
        return new MeshOffset(m, d) { LargerCells = larger };
    }

    static ulong Hash(DMesh3 m)
    {
        ulong h = 14695981039346656037;
        if (m == null)
            return 0;
        foreach (int v in m.VertexIndices()) {
            Vector3d p = m.GetVertex(v);
            for (int i = 0; i < 3; ++i)
                h = (h ^ (ulong)BitConverter.DoubleToInt64Bits(p[i])) * 1099511628211;
        }
        foreach (Index3i t in m.Triangles())
            for (int i = 0; i < 3; ++i)
                h = (h ^ (ulong)t[i]) * 1099511628211;
        return h;
    }

    // triangles with an angle below 1 degree (from the area and the two longest sides)
    static int Thin(DMesh3 m)
    {
        int count = 0;
        double sine = Math.Sin(Math.PI / 180);
        foreach (int t in m.TriangleIndices()) {
            Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero;
            m.GetTriVertices(t, ref a, ref b, ref c);
            double x = (b - a).LengthSquared, y = (c - b).LengthSquared, z = (a - c).LengthSquared, shortest = Math.Min(x, Math.Min(y, z));
            if ((b - a).Cross(c - a).LengthSquared < sine * sine * x * y * z / shortest)
                ++count;
        }
        return count;
    }

    static int Main(string[] args)
    {
        CultureInfo.CurrentCulture = CultureInfo.InvariantCulture;
        if (args.Length != 4 || (args[3] != "plain" && args[3] != "larger")) {
            Console.Error.WriteLine("MeshOffsetLargerCells <mesh> <Outward|Inward> <fraction of the diagonal> <plain|larger>");
            return 2;
        }
        bool larger = args[3] == "larger";
        // (the first call of the code is not part of the time)
        Make(new TrivialBox3Generator { NoSharedVertices = false }.Generate().MakeDMesh(), 0.1, larger).Compute();
        DMesh3 m = StandardMeshReader.ReadMergedMesh(args[0]);
        double d = double.Parse(args[2]) * m.CachedBounds.DiagonalLength * (args[1] == "Outward" ? 1 : -1);
        MeshOffset o = Make(m, d, larger);
        var time = Stopwatch.StartNew();
        o.Compute();
        long ms = time.ElapsedMilliseconds, peak = Process.GetCurrentProcess().PeakWorkingSet64 >> 20;
        string flag(bool b) => b ? "true" : "false";
        string steps = string.Join(",", o.PhaseMilliseconds.Select(k => $"\"{k.Key}\":{k.Value}"));
        Console.WriteLine($"{{\"arm\":\"{args[3]}\",\"used\":{flag(o.UsedLargerCells)},\"status\":\"{o.ResultStatus}\",\"ms\":{ms},\"peak_mb\":{peak},\"tris\":{o.Result?.TriangleCount ?? 0},"
            + $"\"below1\":{(o.Result == null ? 0 : Thin(o.Result))},\"certified\":{flag(o.BandCertified)},\"complete\":{flag(o.SurfaceComplete)},\"thin\":{o.MissingThinPoints},"
            + $"\"hash\":\"{Hash(o.Result):X}\",\"steps\":{{{steps}}}}}");
        return 0;
    }
}
