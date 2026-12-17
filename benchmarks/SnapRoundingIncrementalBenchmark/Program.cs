// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
// Procedural interleaved before/after benchmark for SnapRounding2 incremental SRR rounds (r >= 2)
// and 1-step pixel-adjacency skip (#2852). Compares full-round SRR (DisableIncrementalForTests = true)
// vs incremental SRR (default) on procedural multi-round networks, checking exact bit-identity.
using System;
using System.Diagnostics;
using System.Reflection;
using System.Threading;
using g3;

namespace SnapRoundingIncrementalBenchmark
{
    static class Program
    {
        static ConstrainedMesh2Input MakeProcMultiRoundGridAndFan(int bgCount, int clusterPairs, int seed)
        {
            var inp = new ConstrainedMesh2Input();
            var rng = new Random(seed);
            for (int k = 0; k < bgCount; ++k) {
                double x0 = 20.0 + (k % 50) * 4.0 + rng.NextDouble() * 0.4;
                double y0 = (k / 50) * 6.0 + rng.NextDouble() * 0.4;
                int a = inp.Points.Count;
                inp.Points.Add(new Vector2d(x0, y0));
                inp.Points.Add(new Vector2d(x0 + 2.5 + rng.NextDouble() * 0.5, y0 + 2.0 + rng.NextDouble() * 0.5));
                inp.Segments.Add(new Mesh2Segment(a, a + 1, 1));
            }
            for (int k = 0; k < clusterPairs; ++k) {
                double t = (k + 0.5) / clusterPairs;
                int a = inp.Points.Count;
                inp.Points.Add(new Vector2d(0.05 + 0.3 * rng.NextDouble(), t * 9.8 + 0.1));
                inp.Points.Add(new Vector2d(9.95 - 0.3 * rng.NextDouble(), (1.0 - t) * 9.8 + 0.1));
                inp.Segments.Add(new Mesh2Segment(a, a + 1, 2));

                int c = inp.Points.Count;
                inp.Points.Add(new Vector2d(t * 9.8 + 0.1, 0.05 + 0.3 * rng.NextDouble()));
                inp.Points.Add(new Vector2d((1.0 - t) * 9.8 + 0.1, 9.95 - 0.3 * rng.NextDouble()));
                inp.Segments.Add(new Mesh2Segment(c, c + 1, 3));
            }
            return inp;
        }

        static ConstrainedMesh2Input MakeDenseStarSoup(int segCount, int seed)
        {
            var inp = new ConstrainedMesh2Input();
            var rng = new Random(seed);
            for (int i = 0; i < segCount; ++i) {
                int a = inp.Points.Count;
                inp.Points.Add(new Vector2d(rng.NextDouble() * 12.0, rng.NextDouble() * 12.0));
                inp.Points.Add(new Vector2d(rng.NextDouble() * 12.0, rng.NextDouble() * 12.0));
                inp.Segments.Add(new Mesh2Segment(a, a + 1, (i % 4) + 1));
            }
            return inp;
        }

        static ulong HashSnap(object sr)
        {
            var t = sr.GetType();
            var res = (ConstrainedMesh2Input)t.GetField("Result").GetValue(sr);
            ulong h = 14695981039346656037UL;
            void Mix(ulong v) { h ^= v; h *= 1099511628211UL; }
            Mix((ulong)(int)t.GetField("Rounds").GetValue(sr));
            Mix((ulong)(int)t.GetField("Crossings").GetValue(sr));
            Mix((ulong)(int)t.GetField("Spread").GetValue(sr));
            Mix((ulong)(int)t.GetField("ForcedSpread").GetValue(sr));
            Mix((ulong)res.Points.Count);
            foreach (var p in res.Points) {
                Mix((ulong)BitConverter.DoubleToInt64Bits(p.x));
                Mix((ulong)BitConverter.DoubleToInt64Bits(p.y));
            }
            Mix((ulong)res.Segments.Count);
            foreach (var s in res.Segments) {
                Mix((ulong)(uint)s.A); Mix((ulong)(uint)s.B);
                Mix((ulong)(uint)s.Marker); Mix(s.Locked ? 1UL : 0UL);
            }
            return h;
        }

        static double Median(double[] values)
        {
            var copy = (double[])values.Clone();
            Array.Sort(copy);
            int m = copy.Length / 2;
            return (copy.Length & 1) == 1 ? copy[m] : 0.5 * (copy[m - 1] + copy[m]);
        }

        static void RunCase(string name, ConstrainedMesh2Input inp, double tol, MethodInfo applyOpt, int warmups = 2, int runs = 7)
        {
            object Call(bool disableInc) => applyOpt.Invoke(null, new object[] { inp, tol, disableInc, CancellationToken.None, -1, 16 });

            ulong hFull = 0, hInc = 0;
            int rounds = 0;
            for (int w = 0; w < warmups; ++w) {
                var sf = Call(true);
                var si = Call(false);
                hFull = HashSnap(sf);
                hInc = HashSnap(si);
                rounds = (int)si.GetType().GetField("Rounds").GetValue(si);
            }
            if (hFull != hInc)
                throw new InvalidOperationException($"{name}: hash mismatch full=0x{hFull:X16} vs inc=0x{hInc:X16}");

            var msFull = new double[runs];
            var msInc = new double[runs];
            long allocFull = 0, allocInc = 0;
            for (int r = 0; r < runs; ++r) {
                bool fullFirst = (r & 1) == 0;
                for (int step = 0; step < 2; ++step) {
                    bool isFull = (step == 0) == fullFirst;
                    long aBefore = GC.GetAllocatedBytesForCurrentThread();
                    var sw = Stopwatch.StartNew();
                    object sr = Call(isFull);
                    sw.Stop();
                    long aDelta = GC.GetAllocatedBytesForCurrentThread() - aBefore;
                    if (HashSnap(sr) != hFull)
                        throw new InvalidOperationException($"{name}: non-deterministic hash");
                    if (isFull) { msFull[r] = sw.Elapsed.TotalMilliseconds; allocFull += aDelta; }
                    else { msInc[r] = sw.Elapsed.TotalMilliseconds; allocInc += aDelta; }
                }
            }

            double medF = Median(msFull), medI = Median(msInc);
            double pctMs = 100.0 * (medI - medF) / medF;
            double mbF = (allocFull / (double)runs) / (1024.0 * 1024.0);
            double mbI = (allocInc / (double)runs) / (1024.0 * 1024.0);
            double pctAlloc = 100.0 * (mbI - mbF) / mbF;
            Console.WriteLine($"| {name,-28} | {rounds,2} | {medF,8:F2} ms | {medI,8:F2} ms | {pctMs,+6:F1}% | {mbF,6:F2} MB | {mbI,6:F2} MB | {pctAlloc,+6:F1}% | bit-identical |");
        }

        static void Main()
        {
            Type srType = typeof(ConstrainedDelaunayMesh2).Assembly.GetType("g3.SnapRounding2");
            MethodInfo applyOpt = srType.GetMethod("ApplyWithOptions", BindingFlags.NonPublic | BindingFlags.Static);

            Console.WriteLine("| Case | R | Full (med) | Inc (med) | Delta Time | Full Alloc | Inc Alloc | Delta Alloc | Parity |");
            Console.WriteLine("|---|---:|---:|---:|---:|---:|---:|---:|---|");

            RunCase("Proc_MultiRound_GridAndFan", MakeProcMultiRoundGridAndFan(1500, 45, 285299), 0.0625, applyOpt);
            RunCase("Proc_MultiRound_LargeBg", MakeProcMultiRoundGridAndFan(3000, 45, 285299), 0.0625, applyOpt);
            RunCase("Proc_DenseStarSoup_180", MakeDenseStarSoup(180, 285277), 0.0625, applyOpt);
        }
    }
}
