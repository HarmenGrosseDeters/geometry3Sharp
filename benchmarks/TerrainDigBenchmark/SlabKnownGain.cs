// Known-gain case for lever 1a of the exact-boolean speed program (issue 2751): a closed ~20k-triangle slab minus a 12-triangle box, once as given
// and once with the operand marked certified clean (the internal ExactMeshBoolean.CertifiedInputs, set by reflection, as ExactDigWorld.MeasureCertifiedChunks
// does for the terrain chunks). The slab is self-pair dominated, so the certified arm must be faster and must give the same result; a probe that does not
// see this gain cannot be trusted on the terrain replay. Procedural data only (a validation case, not a verdict). Run: `slab [--n 70] [--reps 12]`.
// Measured 2026-12-20 on a 4-core container: 70.7 ms to 44.6 ms (-36.9 %), intersections 35.0 to 10.0 ms (-71 %), result hash equal.
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using g3;

static class SlabKnownGain
{
    static DMesh3 Slab(int n, double h)
    {
        var m = new DMesh3();
        var top = new int[n + 1, n + 1];
        var bot = new int[n + 1, n + 1];
        for (int i = 0; i <= n; i++)
            for (int j = 0; j <= n; j++) {
                top[i, j] = m.AppendVertex(new Vector3d(i, j, h + 0.01 * Math.Sin(i * 0.7) * Math.Cos(j * 0.3)));
                bot[i, j] = m.AppendVertex(new Vector3d(i, j, 0));
            }
        void Q(int a, int b, int c, int d) { m.AppendTriangle(a, b, c); m.AppendTriangle(a, c, d); }
        for (int i = 0; i < n; i++)
            for (int j = 0; j < n; j++) { Q(top[i, j], top[i + 1, j], top[i + 1, j + 1], top[i, j + 1]); Q(bot[i, j], bot[i, j + 1], bot[i + 1, j + 1], bot[i + 1, j]); }
        for (int i = 0; i < n; i++) {
            Q(bot[i, 0], bot[i + 1, 0], top[i + 1, 0], top[i, 0]); Q(bot[i + 1, n], bot[i, n], top[i, n], top[i + 1, n]);
            Q(bot[0, i + 1], bot[0, i], top[0, i], top[0, i + 1]); Q(bot[n, i], bot[n, i + 1], top[n, i + 1], top[n, i]);
        }
        return m;
    }

    static string Fingerprint(DMesh3 r)
    {
        long h = 17;
        foreach (int t in r.TriangleIndices()) {
            var tr = r.GetTriangle(t);
            h = h * 31 + BitConverter.DoubleToInt64Bits(r.GetVertex(tr.a).x + 2 * r.GetVertex(tr.b).y + 3 * r.GetVertex(tr.c).z);
        }
        return r.TriangleCount + ":" + h;
    }

    public static int Run(int n, int reps)
    {
        var a = Slab(n, 5.0);
        var gen = new TrivialBox3Generator { Box = new Box3d(new Vector3d(n * 0.43, n * 0.42, 5.0), new Vector3d(2.3, 2.3, 2.3)) };
        gen.Generate();
        var b = new DMesh3(); gen.MakeMesh(b);
        Console.WriteLine($"slab triangles {a.TriangleCount} closed {a.IsClosed()}, cutter triangles {b.TriangleCount}");
        var field = typeof(ExactMeshBoolean).GetField("CertifiedInputs", System.Reflection.BindingFlags.Instance | System.Reflection.BindingFlags.NonPublic | System.Reflection.BindingFlags.Public);
        if (field == null) { Console.Error.WriteLine("ExactMeshBoolean.CertifiedInputs not found"); return 1; }
        string first = null; bool ok = true;
        long minPairs = long.MaxValue, maxPairs = 0; int minTriangles = int.MaxValue, maxTriangles = 0;
        var wall = new Dictionary<bool, List<double>> { [false] = new(), [true] = new() };
        var inter = new Dictionary<bool, List<double>> { [false] = new(), [true] = new() };
        var skipped = new Dictionary<bool, long> { [false] = 0, [true] = 0 };
        for (int rep = 0; rep <= reps; rep++)
            foreach (bool cert in rep % 2 == 0 ? new[] { false, true } : new[] { true, false }) {
                var sw = Stopwatch.StartNew();
                var op = new ExactMeshBoolean(new DMesh3(a), new DMesh3(b), ExactMeshBoolean.Operations.Difference) { SafeRounding = false };
                if (cert) field.SetValue(op, new[] { true, false });
                bool done = op.Compute();
                double ms = sw.Elapsed.TotalMilliseconds;
                if (!done || op.Result == null) { Console.Error.WriteLine("boolean failed: " + op.Status + " " + op.Error); return 1; }
                string h = Fingerprint(op.Result);
                if (first == null) first = h;
                if (h != first) { Console.WriteLine("RESULT DIFFERS between arms: " + h + " vs " + first); ok = false; }
                // independent expectations (not only arm against arm): the cutter really cuts the slab (it crosses at least its top face: pairs, and more
                // triangles than the slab), so a cutter moved off the slab or a hook that changes nothing cannot pass
                long pairs = op.Counts.TryGetValue("intersecting_pairs", out long ip) ? ip : 0;
                minPairs = Math.Min(minPairs, pairs); maxPairs = Math.Max(maxPairs, pairs);
                minTriangles = Math.Min(minTriangles, op.Result.TriangleCount); maxTriangles = Math.Max(maxTriangles, op.Result.TriangleCount);
                if (rep == 0) continue;   // warm-up
                wall[cert].Add(ms);
                inter[cert].Add(op.PhaseMilliseconds.TryGetValue("intersections", out var x) ? x : 0);
                skipped[cert] += op.Counts.TryGetValue("self_join_skipped", out long s) ? s : 0;
            }
        double Med(List<double> l) { var s = l.OrderBy(v => v).ToList(); return s[s.Count / 2]; }
        Console.WriteLine($"self joins skipped: base {skipped[false]}, cert {skipped[true]}");
        Console.WriteLine($"wall base {Med(wall[false]):F1} ms, cert {Med(wall[true]):F1} ms, change {100 * (Med(wall[true]) / Med(wall[false]) - 1):F1} %");
        Console.WriteLine($"intersections base {Med(inter[false]):F1} ms, cert {Med(inter[true]):F1} ms");
        // the known gain must show: the hook engages only in the cert arm and the result is identical
        bool cuts = minPairs >= 6 && minTriangles > a.TriangleCount;
        // at the default size (n 70) the counts are exact: 44 intersecting pairs and 20208 result triangles in every run (reviewed 2026-12-20)
        if (n == 70) cuts = minPairs == 44 && maxPairs == 44 && minTriangles == 20208 && maxTriangles == 20208;
        bool seen = skipped[false] == 0 && skipped[true] >= reps && cuts && Med(wall[true]) < 0.85 * Med(wall[false]);
        Console.WriteLine($"intersecting pairs per boolean >= {minPairs}, result triangles >= {minTriangles} (slab {a.TriangleCount}): cutter on slab {cuts}");
        Console.WriteLine(ok && seen ? "known-gain case: OK" : "known-gain case: FAILED (the probe does not see the known gain or the results differ)");
        return ok && seen ? 0 : 1;
    }
}
