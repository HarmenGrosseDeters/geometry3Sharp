using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using g3;
using gs;

// The ScenarioS2 chain (tests/geometry3Sharp.Tests/ScenarioS2BooleanChainTests.Chain(), a CAD part: ribs, holes, bosses, random
// boxes and cylinders, near-coincident re-drills, a chamfer) through SolidBooleanPipeline, with and without the certificates of the clean
// results (#2273): order-balanced, the median of the repetitions, the hash of every step's result (equal with and without).
static class S2Chain
{
    static DMesh3 Box(Vector3d lo, Vector3d hi) =>
        new TrivialBox3Generator() { Box = new Box3d(new AxisAlignedBox3d(lo, hi)) }.Generate().MakeDMesh();

    static DMesh3 Cylinder(double cx, double cy, double z0, double z1, double r, int slices)
    {
        var m = new DMesh3();
        int bc = m.AppendVertex(new Vector3d(cx, cy, z0)), tc = m.AppendVertex(new Vector3d(cx, cy, z1));
        var lo = new int[slices]; var hi = new int[slices];
        for (int i = 0; i < slices; ++i) {
            double a = 2 * Math.PI * i / slices;
            lo[i] = m.AppendVertex(new Vector3d(cx + r * Math.Cos(a), cy + r * Math.Sin(a), z0));
            hi[i] = m.AppendVertex(new Vector3d(cx + r * Math.Cos(a), cy + r * Math.Sin(a), z1));
        }
        for (int i = 0; i < slices; ++i) {
            int j = (i + 1) % slices;
            m.AppendTriangle(bc, lo[j], lo[i]); m.AppendTriangle(tc, hi[i], hi[j]);
            m.AppendTriangle(lo[i], lo[j], hi[j]); m.AppendTriangle(lo[i], hi[j], hi[i]);
        }
        return m;
    }

    static DMesh3 Rotated(DMesh3 m, Vector3d c, Vector3d axis, double deg)
    {
        Matrix3d R = Matrix3d.AxisAngleD(axis.Normalized, deg);
        var o = new DMesh3(m);
        foreach (int v in o.VertexIndices())
            o.SetVertex(v, R * (o.GetVertex(v) - c) + c);
        return o;
    }

    static DMesh3 Translated(DMesh3 m, Vector3d t) { var o = new DMesh3(m); MeshTransforms.Translate(o, t); return o; }

    static List<(ExactMeshBoolean.Operations Op, DMesh3 Tool)> Chain()
    {
        var U = ExactMeshBoolean.Operations.Union; var D = ExactMeshBoolean.Operations.Difference;
        var rnd = new Random(7);
        var ops = new List<(ExactMeshBoolean.Operations, DMesh3)>();
        for (int i = 0; i < 4; ++i)
            ops.Add((U, Box(new Vector3d(5 + 25 * i, 2, 8), new Vector3d(9 + 25 * i, 58, 16))));
        ops.Add((U, Box(new Vector3d(2, 28, 8), new Vector3d(98, 32, 14))));
        for (int i = 0; i < 6; ++i)
            for (int j = 0; j < 4; ++j)
                ops.Add((D, Cylinder(15 + 14 * i, 9 + 14 * j, -1, 9, 2.5, 20)));
        for (int i = 0; i < 4; ++i)
            ops.Add((U, Cylinder(7 + 25 * i, 30, 8, 20, 3.5, 20)));
        for (int i = 0; i < 4; ++i)
            ops.Add((D, Cylinder(7 + 25 * i, 30, 4, 21, 1.5, 16)));
        for (int i = 0; i < 10; ++i) {
            var c = new Vector3d(10 + 80 * rnd.NextDouble(), 5 + 50 * rnd.NextDouble(), 8);
            DMesh3 b = Box(c - new Vector3d(3, 1.5, 2), c + new Vector3d(3, 1.5, 3));
            ops.Add((U, Rotated(b, c, new Vector3d(rnd.NextDouble() - 0.5, rnd.NextDouble() - 0.5, 1), 360 * rnd.NextDouble())));
        }
        for (int i = 0; i < 6; ++i) {
            var c = new Vector3d(10 + 80 * rnd.NextDouble(), 5 + 50 * rnd.NextDouble(), 8);
            DMesh3 cyl = Cylinder(c.x, c.y, 4, 12, 1.8, 16);
            ops.Add((D, Rotated(cyl, c, new Vector3d(rnd.NextDouble() - 0.5, rnd.NextDouble() - 0.5, 1), 360 * rnd.NextDouble())));
        }
        ops.Add((D, Cylinder(15, 9, -1, 9, 2.5, 20)));
        ops.Add((D, Cylinder(15, 9, -1, 9, 2.5 + 1e-9, 20)));
        ops.Add((D, Cylinder(29 + 1e-10, 9, -1, 9, 2.5, 20)));
        ops.Add((U, Box(new Vector3d(100, 10, 0), new Vector3d(104, 20, 8))));
        ops.Add((U, Box(new Vector3d(100 - 1e-9, 40, 0), new Vector3d(104, 50, 8))));
        ops.Add((D, Box(new Vector3d(30, 20, 4), new Vector3d(70, 24, 9))));
        ops.Add((D, Box(new Vector3d(45, 40, 0), new Vector3d(55, 50, 8))));
        ops.Add((D, Rotated(Box(new Vector3d(-3, -5, -3), new Vector3d(3, 65, 3)), new Vector3d(0, 30, 0), Vector3d.AxisY, 45)));
        for (int j = 0; j < 4; ++j)
            ops.Add((D, Translated(Rotated(Cylinder(0, 0, -1, 101, 1.2, 12), Vector3d.Zero, Vector3d.AxisY, 90), new Vector3d(0, 8 + 14 * j, 12))));
        return ops;
    }

    static ulong HashOf(DMesh3 m, ulong h)
    {
        Action<ulong> mix = x => { h ^= x; h *= 1099511628211UL; };
        mix((ulong)m.VertexCount); mix((ulong)m.TriangleCount);
        foreach (int v in m.VertexIndices()) { var p = m.GetVertex(v); mix((ulong)v); mix((ulong)BitConverter.DoubleToInt64Bits(p.x)); mix((ulong)BitConverter.DoubleToInt64Bits(p.y)); mix((ulong)BitConverter.DoubleToInt64Bits(p.z)); }
        foreach (int t in m.TriangleIndices()) { var f = m.GetTriangle(t); mix((ulong)t); mix((ulong)(uint)f.a); mix((ulong)(uint)f.b); mix((ulong)(uint)f.c); }
        return h;
    }

    // the chain once: total milliseconds around the pipeline calls, the hash of all results, the self-joins skipped
    static (double ms, ulong hash, long skipped) Once(bool certificates)
    {
        SelfIntersectionCertificate.Enabled = certificates;
        DMesh3 cur = Box(Vector3d.Zero, new Vector3d(100, 60, 8));
        double ms = 0; ulong h = 1469598103934665603UL; long skipped = 0;
        foreach (var (op, tool) in Chain()) {
            var sw = Stopwatch.StartNew();
            var p = new SolidBooleanPipeline(cur, tool, op);
            ExactMeshBoolean last = null;
            p.ConfigureBoolean = o => last = o;
            if (p.Compute() == false) throw new Exception("pipeline failed: " + p.Error);
            ms += sw.Elapsed.TotalMilliseconds;
            long n; if (last != null && last.Counts.TryGetValue("self_join_skipped", out n)) skipped += n;
            cur = p.Result;
            h = HashOf(cur, h);
        }
        return (ms, h, skipped);
    }

    public static void Run(int reps)
    {
        Console.WriteLine();
        Console.WriteLine("| threads | certificates | median ms | change | chain hash | self-joins skipped |");
        Console.WriteLine("|---|---|---:|---:|---|---:|");
        foreach (bool serial in new[] { false, true }) {
            bool old = gParallel.SerialOnThisThread;
            gParallel.SerialOnThisThread = serial;
            try {
                Once(true); Once(false);      // (warm-up)
                var times = new Dictionary<bool, List<double>> { [false] = new List<double>(), [true] = new List<double>() };
                var hashes = new Dictionary<bool, ulong>(); var skipped = new Dictionary<bool, long>();
                for (int r = 0; r < reps; ++r)
                    foreach (bool cert in (r % 2 == 0 ? new[] { false, true } : new[] { true, false })) {
                        var res = Once(cert);
                        times[cert].Add(res.ms); hashes[cert] = res.hash; skipped[cert] = res.skipped;
                    }
                SelfIntersectionCertificate.Enabled = true;
                double Med(List<double> l) { var s = l.OrderBy(x => x).ToList(); return s[s.Count / 2]; }
                double off = Med(times[false]), on = Med(times[true]);
                Console.WriteLine($"| {(serial ? "1" : "4")} | off | {off:F0} |  | {hashes[false]:x16} | {skipped[false]} |");
                Console.WriteLine($"| {(serial ? "1" : "4")} | on | {on:F0} | {(on / off - 1):P0} | {hashes[true]:x16} | {skipped[true]} |");
            } finally { gParallel.SerialOnThisThread = old; SelfIntersectionCertificate.Enabled = true; }
        }
    }
}
