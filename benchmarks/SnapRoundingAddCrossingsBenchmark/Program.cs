using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Globalization;
using System.Reflection;
using System.Threading;
using g3;

namespace SnapRoundingAddCrossingsBenchmark
{
    static class Program
    {
        static readonly Type SrType = typeof(ConstrainedDelaunayMesh2).Assembly.GetType("g3.SnapRounding2");
        static readonly MethodInfo ApplyMethod = SrType.GetMethod("Apply", BindingFlags.Public | BindingFlags.Static);
        static readonly MethodInfo ApplyOptMethod = SrType.GetMethod("ApplyWithCrossingOptions", BindingFlags.NonPublic | BindingFlags.Static);
        static readonly FieldInfo ResultField = SrType.GetField("Result", BindingFlags.Public | BindingFlags.Instance);
        static readonly FieldInfo RoundsField = SrType.GetField("Rounds", BindingFlags.Public | BindingFlags.Instance);
        static readonly FieldInfo CrossingsField = SrType.GetField("Crossings", BindingFlags.Public | BindingFlags.Instance);
        static readonly FieldInfo MaxDispField = SrType.GetField("MaxDisplacement", BindingFlags.Public | BindingFlags.Instance);
        static readonly FieldInfo BoxField = SrType.GetField("WorkCrossingBoxTests", BindingFlags.NonPublic | BindingFlags.Instance);
        static readonly FieldInfo SharedField = SrType.GetField("WorkCrossingSharedEndpointSkipped", BindingFlags.NonPublic | BindingFlags.Instance);

        static ConstrainedMesh2Input MakeStackedRings12k()
        {
            var inp = new ConstrainedMesh2Input();
            int vertsPerRing = 30;
            for (int ry = 0; ry < 20; ++ry) {
                for (int rx = 0; rx < 20; ++rx) {
                    double cx = rx * 10.0 + 5.0;
                    double cy = ry * 10.0 + 5.0;
                    var ring = new int[vertsPerRing];
                    for (int k = 0; k < vertsPerRing; ++k) {
                        double ang = 2.0 * Math.PI * k / vertsPerRing + 0.013 * (rx + 3 * ry);
                        double rad = 3.5 + 0.4 * Math.Cos(5.0 * ang);
                        ring[k] = inp.Points.Count;
                        inp.Points.Add(new Vector2d(cx + rad * Math.Cos(ang), cy + rad * Math.Sin(ang)));
                    }
                    inp.Rings.Add(new Mesh2Ring(ring, false));
                }
            }
            return inp;
        }

        static ConstrainedMesh2Input MakeCrossingGrid4k()
        {
            var inp = new ConstrainedMesh2Input();
            var rng = new Random(288002);
            int AddPt(double x, double y)
            {
                int id = inp.Points.Count;
                inp.Points.Add(new Vector2d(x, y));
                return id;
            }
            for (int gy = 0; gy < 20; ++gy) {
                for (int gx = 0; gx < 20; ++gx) {
                    double ox = gx * 20.0, oy = gy * 20.0;
                    int prev = AddPt(ox + 1.0, oy + 1.0 + rng.NextDouble());
                    for (int k = 1; k <= 5; ++k) {
                        int cur = AddPt(ox + 1.0 + k * 3.4, oy + 1.0 + (k % 2) * 14.0 + rng.NextDouble());
                        inp.Segments.Add(new Mesh2Segment(prev, cur, 1));
                        prev = cur;
                    }
                    prev = AddPt(ox + 1.0 + rng.NextDouble(), oy + 1.0);
                    for (int k = 1; k <= 5; ++k) {
                        int cur = AddPt(ox + 1.0 + (k % 2) * 14.0 + rng.NextDouble(), oy + 1.0 + k * 3.4);
                        inp.Segments.Add(new Mesh2Segment(prev, cur, 2));
                        prev = cur;
                    }
                }
            }
            return inp;
        }

        static ConstrainedMesh2Input MakeStarAndChords400()
        {
            var inp = new ConstrainedMesh2Input();
            int center = 0;
            inp.Points.Add(new Vector2d(0.0, 0.0));
            for (int k = 0; k < 360; ++k) {
                double ang = 2.0 * Math.PI * k / 360.0 + 0.003;
                double r = 10.0 + (k % 5);
                int tip = inp.Points.Count;
                inp.Points.Add(new Vector2d(r * Math.Cos(ang), r * Math.Sin(ang)));
                inp.Segments.Add(new Mesh2Segment(center, tip, 1));
            }
            for (int k = 0; k < 40; ++k) {
                int a = inp.Points.Count;
                inp.Points.Add(new Vector2d(-15.0, -12.0 + 0.6 * k));
                int b = inp.Points.Count;
                inp.Points.Add(new Vector2d(15.0, -11.7 + 0.6 * k));
                inp.Segments.Add(new Mesh2Segment(a, b, 2));
            }
            return inp;
        }

        static ulong Hash(object sr)
        {
            ulong h = 14695981039346656037UL;
            void Mix(ulong v) { h ^= v; h *= 1099511628211UL; }
            Mix((ulong)(int)RoundsField.GetValue(sr));
            Mix((ulong)(int)CrossingsField.GetValue(sr));
            Mix((ulong)BitConverter.DoubleToInt64Bits((double)MaxDispField.GetValue(sr)));
            var r = (ConstrainedMesh2Input)ResultField.GetValue(sr);
            Mix((ulong)r.Points.Count);
            foreach (var p in r.Points) {
                Mix((ulong)BitConverter.DoubleToInt64Bits(p.x));
                Mix((ulong)BitConverter.DoubleToInt64Bits(p.y));
            }
            Mix((ulong)r.Segments.Count);
            foreach (var s in r.Segments) {
                Mix((ulong)s.A); Mix((ulong)s.B); Mix((ulong)s.Marker); Mix(s.Locked ? 1UL : 0UL);
            }
            Mix((ulong)r.Rings.Count);
            foreach (var ring in r.Rings) {
                Mix((ulong)ring.Vertices.Length);
                Mix(ring.Hole ? 1UL : 0UL);
                foreach (int v in ring.Vertices) Mix((ulong)v);
            }
            return h;
        }

        static double Median(List<double> values)
        {
            values.Sort();
            return values[values.Count / 2];
        }

        static void Main()
        {
            var cases = new (string name, ConstrainedMesh2Input inp, double w)[] {
                ("Proc_StackedRings_12k", MakeStackedRings12k(), 0.0625),
                ("Proc_CrossingGrid_4k", MakeCrossingGrid4k(), 0.125),
                ("Proc_StarAndChords_400", MakeStarAndChords400(), 0.25),
            };

            Console.WriteLine("Case                         | Baseline ms | Fast ms | Delta   | Base KB   | Fast KB   | Alloc  | BoxBase    | BoxFast   | SharedSkip | Hash");
            Console.WriteLine("-----------------------------|------------:|--------:|--------:|----------:|----------:|-------:|-----------:|----------:|-----------:|-----");

            foreach (var (name, inp, w) in cases) {
                // Warmup + verify parity
                object warmFast = ApplyMethod.Invoke(null, new object[] { inp, w, CancellationToken.None, -1 });
                object warmBase = ApplyOptMethod != null
                    ? ApplyOptMethod.Invoke(null, new object[] { inp, w, true, CancellationToken.None, -1 })
                    : warmFast;
                ulong hFast = Hash(warmFast);
                ulong hBase = Hash(warmBase);
                if (hFast != hBase)
                    throw new InvalidOperationException($"Hash mismatch on {name}: fast={hFast:X16} base={hBase:X16}");

                var baseMs = new List<double>();
                var fastMs = new List<double>();
                var baseAlloc = new List<double>();
                var fastAlloc = new List<double>();
                long boxBase = BoxField != null ? (long)BoxField.GetValue(warmBase) : 0;
                long boxFast = BoxField != null ? (long)BoxField.GetValue(warmFast) : 0;
                long sharedSkip = SharedField != null ? (long)SharedField.GetValue(warmFast) : 0;

                const int reps = 7;
                for (int r = 0; r < reps; ++r) {
                    bool fastFirst = (r & 1) == 0;
                    for (int step = 0; step < 2; ++step) {
                        bool runFast = (step == 0) == fastFirst;
                        long a0 = GC.GetAllocatedBytesForCurrentThread();
                        var sw = Stopwatch.StartNew();
                        object sr = runFast || ApplyOptMethod == null
                            ? ApplyMethod.Invoke(null, new object[] { inp, w, CancellationToken.None, -1 })
                            : ApplyOptMethod.Invoke(null, new object[] { inp, w, true, CancellationToken.None, -1 });
                        sw.Stop();
                        long a1 = GC.GetAllocatedBytesForCurrentThread();
                        if (Hash(sr) != hFast) throw new InvalidOperationException($"Non-deterministic hash on {name}");
                        if (runFast) { fastMs.Add(sw.Elapsed.TotalMilliseconds); fastAlloc.Add((a1 - a0) / 1024.0); }
                        else { baseMs.Add(sw.Elapsed.TotalMilliseconds); baseAlloc.Add((a1 - a0) / 1024.0); }
                    }
                }

                double mBase = Median(baseMs), mFast = Median(fastMs);
                double kbBase = Median(baseAlloc), kbFast = Median(fastAlloc);
                double dMs = 100.0 * (mFast - mBase) / mBase;
                double dKb = 100.0 * (kbFast - kbBase) / kbBase;
                Console.WriteLine(string.Format(CultureInfo.InvariantCulture,
                    "{0,-28} | {1,11:F2} | {2,7:F2} | {3,6:+0.0;-0.0;0.0}% | {4,9:F1} | {5,9:F1} | {6,5:+0.0;-0.0;0.0}% | {7,10} | {8,9} | {9,10} | {10:X16} (OK)",
                    name, mBase, mFast, dMs, kbBase, kbFast, dKb, boxBase, boxFast, sharedSkip, hFast));
            }
        }
    }
}
