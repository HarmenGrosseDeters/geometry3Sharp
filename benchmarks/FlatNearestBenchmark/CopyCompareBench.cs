// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
// Worst-case lazy-threshold benchmark (#3369 / PR #4333):
// Measures whole-run time (Build() + exactly Q = FlatNearestThreshold(N) near queries, stopping right
// after the flat box copy triggers) to verify worst-case overhead stays below 5% across all models.
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using g3;

static partial class Program
{
    static int RunWorstCase(string dataDir, int qCount, int rounds)
    {
        var models = LoadSelection(dataDir);
        long sink = 0;

        Console.WriteLine($"# Worst-Case Stop-After-Copy Benchmark (Box-1T, threshold = 256 + N/2, {models.Count} models, rounds={rounds})");
        Console.WriteLine("| model | tris | Q_thresh | Flat MB (B/tri) | Old ms | New ms | Delta | Ctrl (Old2 vs Old1) | Builds | bit-equal |");
        Console.WriteLine("|---|---:|---:|---|---:|---:|---:|---:|---:|---|");
        Console.Out.Flush();

        var deltas = new List<double>();
        var ctrls = new List<double>();

        for (int mi = 0; mi < models.Count; ++mi) {
            var (id, path, _) = models[mi];
            DMesh3 mesh = StandardMeshReader.ReadMergedMesh(path);
            int nTris = mesh.TriangleCount;
            int qStop = DMeshAABBTree3.FlatNearestThreshold(nTris);

            var qGenTree = new DMeshAABBTree3(mesh, true);
            var (qNearBig, _, _) = GenerateQueries(mesh, qGenTree, Math.Max(qCount, 4000), 20261227 + mi * 31);
            var qNear = new Vector3d[qStop];
            var jitterRng = new Random(918273 + mi);
            double jitterScale = mesh.CachedBounds.DiagonalLength * 1e-4;
            for (int i = 0; i < qStop; ++i) {
                Vector3d baseP = qNearBig[i % qNearBig.Length];
                qNear[i] = i < qNearBig.Length
                    ? baseP
                    : baseP + jitterScale * new Vector3d(jitterRng.NextDouble() - 0.5, jitterRng.NextDouble() - 0.5, jitterRng.NextDouble() - 0.5);
            }

            double RunWhole(bool useFlat, out int builds, out long memBytes, out long hash) {
                var sw = Stopwatch.StartNew();
                var tr = new DMeshAABBTree3(mesh, true) { UseFlatNearest = useFlat };
                long h = 0;
                for (int i = 0; i < qStop; ++i) {
                    int tid = tr.FindNearestTriangle(qNear[i], out double dsq);
                    h ^= ((long)tid * 1000003L) ^ BitConverter.DoubleToInt64Bits(dsq);
                }
                sw.Stop();
                builds = tr.FlatNearestBuildCount;
                memBytes = tr.FlatNearestMemoryBytes;
                hash = h;
                return sw.Elapsed.TotalMilliseconds;
            }

            // Warmup + verify single build & 100% bit-identity
            RunWhole(false, out _, out _, out long hRef);
            RunWhole(true, out int bCnt, out long flatMem, out long hNew);
            if (bCnt != 1)
                throw new InvalidOperationException($"Expected 1 flat build on {id}, got {bCnt}");
            if (hRef != hNew)
                throw new InvalidOperationException($"Bit mismatch on {id}");

            double[] tOld1 = new double[rounds], tNew = new double[rounds], tOld2 = new double[rounds];
            for (int r = 0; r < rounds; ++r) {
                if ((r & 1) == 0) {
                    tOld1[r] = RunWhole(false, out _, out _, out long ha); sink ^= ha;
                    tNew[r] = RunWhole(true, out _, out _, out long hb); sink ^= hb;
                    tOld2[r] = RunWhole(false, out _, out _, out long hc); sink ^= hc;
                } else {
                    tNew[r] = RunWhole(true, out _, out _, out long hb); sink ^= hb;
                    tOld2[r] = RunWhole(false, out _, out _, out long hc); sink ^= hc;
                    tOld1[r] = RunWhole(false, out _, out _, out long ha); sink ^= ha;
                }
            }

            double mO = Median(tOld1), mN = Median(tNew), mC = Median(tOld2);
            double pct = 100.0 * (mN - mO) / mO;
            double cpct = 100.0 * (mC - mO) / mO;
            deltas.Add(pct);
            ctrls.Add(cpct);
            Console.WriteLine(string.Format(Inv, "| {0} | {1} | {2} | {3:F2} ({4:F1}) | {5:F1} | {6:F1} | {7:+0.0;-0.0}% | {8:+0.0;-0.0}% | {9} | ok |",
                id, nTris, qStop, flatMem / (1024.0 * 1024.0), (double)flatMem / nTris, mO, mN, pct, cpct, bCnt));
            Console.Out.Flush();
        }

        Console.WriteLine();
        Console.WriteLine(string.Format(Inv, "SUMMARY: median={0:+0.0;-0.0}%, worst(max)={1:+0.0;-0.0}%, ctrl_median={2:+0.0;-0.0}% (sink={3})",
            Median(deltas.ToArray()), deltas.Max(), Median(ctrls.ToArray()), sink));
        return 0;
    }
}
