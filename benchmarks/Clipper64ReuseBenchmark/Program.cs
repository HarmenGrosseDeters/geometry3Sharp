// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
// Procedural before/after benchmark for [ThreadStatic] Clipper64 reuse in Clipper2Polygons (#2845).
// Compares fresh-instance calls (clearing t_clipper before each call) vs thread-local reuse,
// interleaved on the same thread, reporting median wall time, managed bytes allocated, and bit-identity.
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Reflection;
using g3;
using g3.Clipper2;

namespace Clipper64ReuseBenchmark
{
    static class Program
    {
        static GeneralPolygon2d MakeStar(int n, double rBase, double rAmp, int lobes, double cx, double cy)
        {
            var pts = new Vector2d[n];
            for (int i = 0; i < n; ++i) {
                double t = 2.0 * Math.PI * i / n;
                double r = rBase + rAmp * Math.Sin(lobes * t);
                pts[i] = new Vector2d(cx + r * Math.Cos(t), cy + r * Math.Sin(t));
            }
            return new GeneralPolygon2d(new Polygon2d(pts));
        }

        static GeneralPolygon2d MakeRingWithHole(double outerHalf, double holeHalf, double cx, double cy)
        {
            var gp = new GeneralPolygon2d(new Polygon2d(new[] {
                new Vector2d(cx - outerHalf, cy - outerHalf),
                new Vector2d(cx + outerHalf, cy - outerHalf),
                new Vector2d(cx + outerHalf, cy + outerHalf),
                new Vector2d(cx - outerHalf, cy + outerHalf)
            }));
            gp.AddHole(new Polygon2d(new[] {
                new Vector2d(cx - holeHalf, cy - holeHalf),
                new Vector2d(cx - holeHalf, cy + holeHalf),
                new Vector2d(cx + holeHalf, cy + holeHalf),
                new Vector2d(cx + holeHalf, cy - holeHalf)
            }), false, false);
            return gp;
        }

        static ulong HashResult(Clipper2Result r)
        {
            ulong h = 14695981039346656037UL;
            void Mix(ulong v) { h ^= v; h *= 1099511628211UL; }
            Mix((ulong)r.Status);
            Mix((ulong)r.Polygons.Count);
            foreach (var gp in r.Polygons) {
                Mix((ulong)gp.Outer.VertexCount);
                for (int i = 0; i < gp.Outer.VertexCount; ++i) {
                    Mix((ulong)BitConverter.DoubleToInt64Bits(gp.Outer[i].x));
                    Mix((ulong)BitConverter.DoubleToInt64Bits(gp.Outer[i].y));
                }
                Mix((ulong)gp.Holes.Count);
                foreach (var hole in gp.Holes) {
                    Mix((ulong)hole.VertexCount);
                    for (int i = 0; i < hole.VertexCount; ++i) {
                        Mix((ulong)BitConverter.DoubleToInt64Bits(hole[i].x));
                        Mix((ulong)BitConverter.DoubleToInt64Bits(hole[i].y));
                    }
                }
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

        static void RunCase(string name, Func<Action, ulong> workload, FieldInfo slotField, int warmups = 3, int runs = 11)
        {
            Action clearSlot = () => slotField?.SetValue(null, null);
            Action noop = () => { };

            ulong hFresh = 0, hReuse = 0;
            for (int w = 0; w < warmups; ++w) {
                hFresh = workload(clearSlot);
                hReuse = workload(noop);
            }
            if (hFresh != hReuse)
                throw new InvalidOperationException($"{name}: hash mismatch fresh=0x{hFresh:X16} vs reuse=0x{hReuse:X16}");

            var msFresh = new double[runs];
            var msReuse = new double[runs];
            long allocFresh = 0, allocReuse = 0;
            int g0Fresh = 0, g0Reuse = 0;

            for (int r = 0; r < runs; ++r) {
                bool freshFirst = (r & 1) == 0;
                for (int step = 0; step < 2; ++step) {
                    bool isFresh = (step == 0) == freshFirst;
                    int g0Before = GC.CollectionCount(0);
                    long aBefore = GC.GetAllocatedBytesForCurrentThread();
                    var sw = Stopwatch.StartNew();
                    ulong h = workload(isFresh ? clearSlot : noop);
                    sw.Stop();
                    long aDelta = GC.GetAllocatedBytesForCurrentThread() - aBefore;
                    int g0Delta = GC.CollectionCount(0) - g0Before;
                    if (h != hFresh)
                        throw new InvalidOperationException($"{name}: non-deterministic hash");
                    if (isFresh) {
                        msFresh[r] = sw.Elapsed.TotalMilliseconds;
                        allocFresh += aDelta;
                        g0Fresh += g0Delta;
                    } else {
                        msReuse[r] = sw.Elapsed.TotalMilliseconds;
                        allocReuse += aDelta;
                        g0Reuse += g0Delta;
                    }
                }
            }

            double medF = Median(msFresh);
            double medR = Median(msReuse);
            double pctMs = 100.0 * (medR - medF) / medF;
            double kbF = (allocFresh / (double)runs) / 1024.0;
            double kbR = (allocReuse / (double)runs) / 1024.0;
            double pctAlloc = 100.0 * (kbR - kbF) / kbF;
            Console.WriteLine($"| {name,-26} | {medF,8:F2} ms | {medR,8:F2} ms | {pctMs,+6:F1}% | {kbF,8:F1} KB | {kbR,8:F1} KB | {pctAlloc,+6:F1}% | {g0Fresh}/{g0Reuse} | bit-identical |");
        }

        static void Main()
        {
            FieldInfo slotField = typeof(Clipper2Polygons).GetField("t_clipper", BindingFlags.NonPublic | BindingFlags.Static);
            if (slotField == null)
                Console.WriteLine("Note: t_clipper slot not found (fresh-only baseline).");

            var rng = new Random(284501);
            const int N = 200;
            var subjA = new GeneralPolygon2d[N][];
            var clipB = new GeneralPolygon2d[N][];
            var multi = new GeneralPolygon2d[N][];
            for (int i = 0; i < N; ++i) {
                int k = 16 + (i % 24);
                subjA[i] = new[] { MakeStar(k, 15.0, 3.0, 5, rng.NextDouble() * 4, rng.NextDouble() * 4) };
                clipB[i] = new[] { MakeStar(k, 14.0, 2.5, 4, 4.0 + rng.NextDouble() * 4, rng.NextDouble() * 4) };
                multi[i] = new[] {
                    MakeRingWithHole(12.0, 5.0, 0, 0),
                    MakeRingWithHole(3.0, 1.0, 0, 0),
                    MakeStar(20, 7.0, 1.5, 5, 8.0, 1.5)
                };
            }

            Console.WriteLine("| Case | Fresh (med) | Reuse (med) | Delta Time | Fresh Alloc | Reuse Alloc | Delta Alloc | Gen0 (F/R) | Parity |");
            Console.WriteLine("|---|---:|---:|---:|---:|---:|---:|---:|---|");

            RunCase("Proc_ManySmallCalls_200", pre => {
                ulong h = 0;
                for (int i = 0; i < N; ++i) {
                    pre();
                    h ^= HashResult(Clipper2Polygons.Union(subjA[i], clipB[i]));
                    pre();
                    h ^= HashResult(Clipper2Polygons.Difference(subjA[i], clipB[i]));
                }
                return h;
            }, slotField);

            RunCase("Proc_MultiPolyRegions_200", pre => {
                ulong h = 0;
                for (int i = 0; i < N; ++i) {
                    pre();
                    h ^= HashResult(Clipper2Polygons.Difference(multi[i], clipB[i]));
                }
                return h;
            }, slotField);

            RunCase("Proc_OffsetRound_200", pre => {
                ulong h = 0;
                var opts = new Clipper2Options { JoinType = JoinType.Round };
                for (int i = 0; i < N; ++i) {
                    pre();
                    h ^= HashResult(Clipper2Polygons.Offset(subjA[i], 0.75, opts));
                }
                return h;
            }, slotField);
        }
    }
}
