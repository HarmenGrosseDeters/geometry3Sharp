using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Globalization;
using System.Reflection;
using System.Threading;
using g3;

namespace SnapRoundingRouteEndpointBenchmark
{
    static class Program
    {
        static readonly Type SrType = typeof(ConstrainedDelaunayMesh2).Assembly.GetType("g3.SnapRounding2");
        static readonly MethodInfo ApplyMethod = SrType.GetMethod("Apply", BindingFlags.Public | BindingFlags.Static);
        static readonly MethodInfo ApplyOptMethod = SrType.GetMethod("ApplyWithRouteEndpointOption", BindingFlags.NonPublic | BindingFlags.Static);
        static readonly FieldInfo ResultField = SrType.GetField("Result", BindingFlags.Public | BindingFlags.Instance);
        static readonly FieldInfo RoundsField = SrType.GetField("Rounds", BindingFlags.Public | BindingFlags.Instance);
        static readonly FieldInfo CrossingsField = SrType.GetField("Crossings", BindingFlags.Public | BindingFlags.Instance);
        static readonly FieldInfo MaxDispField = SrType.GetField("MaxDisplacement", BindingFlags.Public | BindingFlags.Instance);
        static readonly FieldInfo FastHitsField = SrType.GetField("WorkRouteEndpointFastHits", BindingFlags.NonPublic | BindingFlags.Instance);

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

        static ConstrainedMesh2Input MakeFineSliceContours20k()
        {
            // Mirrors dense Thingi10K fine-grid planar slices: 200 disjoint closed rings x 100 edges = 20,000 segments,
            // where nearly every segment meets only its two endpoint pixels {ka, kb}.
            var inp = new ConstrainedMesh2Input();
            int vertsPerRing = 100;
            for (int ry = 0; ry < 10; ++ry) {
                for (int rx = 0; rx < 20; ++rx) {
                    double cx = rx * 25.0 + 12.5;
                    double cy = ry * 25.0 + 12.5;
                    var ring = new int[vertsPerRing];
                    for (int k = 0; k < vertsPerRing; ++k) {
                        double ang = 2.0 * Math.PI * k / vertsPerRing + 0.007 * (rx + 5 * ry);
                        double rad = 9.0 + 1.2 * Math.Cos(7.0 * ang) + 0.5 * Math.Sin(3.0 * ang);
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

        static double Median(List<double> xs)
        {
            xs.Sort();
            return xs[xs.Count / 2];
        }

        static void BenchCase(string name, ConstrainedMesh2Input inp, double w, int reps)
        {
            // Warmup both paths
            object wBase = ApplyOptMethod.Invoke(null, new object[] { inp, w, true, CancellationToken.None, -1 });
            object wFast = ApplyMethod.Invoke(null, new object[] { inp, w, CancellationToken.None, -1 });
            ulong hBase = Hash(wBase);
            ulong hFast = Hash(wFast);
            if (hBase != hFast)
                throw new InvalidOperationException($"{name}: hash mismatch {hBase:X16} vs {hFast:X16}");
            long fastHits = (long)FastHitsField.GetValue(wFast);

            var baseMs = new List<double>(reps);
            var fastMs = new List<double>(reps);
            var baseKb = new List<double>(reps);
            var fastKb = new List<double>(reps);
            var sw = new Stopwatch();
            for (int r = 0; r < reps; ++r) {
                bool fastFirst = (r & 1) == 1;
                if (fastFirst) {
                    long b0 = GC.GetAllocatedBytesForCurrentThread();
                    sw.Restart();
                    ApplyMethod.Invoke(null, new object[] { inp, w, CancellationToken.None, -1 });
                    sw.Stop();
                    fastMs.Add(sw.Elapsed.TotalMilliseconds);
                    fastKb.Add((GC.GetAllocatedBytesForCurrentThread() - b0) / 1024.0);

                    b0 = GC.GetAllocatedBytesForCurrentThread();
                    sw.Restart();
                    ApplyOptMethod.Invoke(null, new object[] { inp, w, true, CancellationToken.None, -1 });
                    sw.Stop();
                    baseMs.Add(sw.Elapsed.TotalMilliseconds);
                    baseKb.Add((GC.GetAllocatedBytesForCurrentThread() - b0) / 1024.0);
                } else {
                    long b0 = GC.GetAllocatedBytesForCurrentThread();
                    sw.Restart();
                    ApplyOptMethod.Invoke(null, new object[] { inp, w, true, CancellationToken.None, -1 });
                    sw.Stop();
                    baseMs.Add(sw.Elapsed.TotalMilliseconds);
                    baseKb.Add((GC.GetAllocatedBytesForCurrentThread() - b0) / 1024.0);

                    b0 = GC.GetAllocatedBytesForCurrentThread();
                    sw.Restart();
                    ApplyMethod.Invoke(null, new object[] { inp, w, CancellationToken.None, -1 });
                    sw.Stop();
                    fastMs.Add(sw.Elapsed.TotalMilliseconds);
                    fastKb.Add((GC.GetAllocatedBytesForCurrentThread() - b0) / 1024.0);
                }
            }

            double mb = Median(baseMs), mf = Median(fastMs);
            double kb = Median(baseKb), kf = Median(fastKb);
            double dMs = 100.0 * (mf - mb) / mb;
            double dKb = 100.0 * (kf - kb) / kb;
            Console.WriteLine(string.Format(CultureInfo.InvariantCulture,
                "| `{0}` | `{1:F2}` | `{2:F2}` | **`{3:+0.0;-0.0}%`** | `{4:F1}` | `{5:F1}` | **`{6:+0.0;-0.0}%`** | `{7:N0}` | `{8:X16}` (exact match) |",
                name, mb, mf, dMs, kb, kf, dKb, fastHits, hFast));
        }

        static void Main()
        {
            Console.WriteLine("| Case | Toggle-Off ms | Fast ms | Wall Delta | Toggle-Off KB | Fast KB | Alloc Delta | Route Fast Hits | Output Hash |");
            Console.WriteLine("|---|---:|---:|---:|---:|---:|---:|---:|---|");
            BenchCase("Proc_FineSliceContours_20k", MakeFineSliceContours20k(), 0.005, 7);
            BenchCase("Proc_StackedRings_12k", MakeStackedRings12k(), 0.0625, 7);
            BenchCase("Proc_CrossingGrid_4k", MakeCrossingGrid4k(), 0.125, 7);
        }
    }
}
