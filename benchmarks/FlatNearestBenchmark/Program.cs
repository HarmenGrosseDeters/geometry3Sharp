// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
// Profiling and A/B benchmark harness for DMeshAABBTree3.FindNearestTriangle flat-array experiment (#3369).
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Runtime.CompilerServices;
using System.Threading.Tasks;
using g3;
using gs;

static partial class Program
{
    static readonly CultureInfo Inv = CultureInfo.InvariantCulture;

    // 80 MB cache-eviction buffer (> 2x 38.5 MB L3)
    static byte[] CacheFlushBuf;
    static long CacheFlushSink;

    static void FlushCaches()
    {
        if (CacheFlushBuf == null)
            CacheFlushBuf = new byte[80 * 1024 * 1024];
        byte[] buf = CacheFlushBuf;
        long sum = 0;
        for (int i = 0; i < buf.Length; i += 64) {
            byte v = (byte)(buf[i] + 1);
            buf[i] = v;
            sum += v;
        }
        CacheFlushSink ^= sum;
    }

    struct TriCorners
    {
        public Vector3d V0, V1, V2;
        public int TriID;
    }

    sealed class ProfilingAABBTree : DMeshAABBTree3
    {
        double localBoxEps;

        public ProfilingAABBTree(DMesh3 m) : base(m, true)
        {
            localBoxEps = ComputeBoxPadding(
                mesh.TriangleCount == 0 ? Vector3d.Zero : box_centers[root_index],
                mesh.TriangleCount == 0 ? Vector3d.Zero : box_extents[root_index]);
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        double BoxDistSqr(int iBox, Vector3d p)
        {
            Vector3d c = box_centers[iBox];
            Vector3d e = box_extents[iBox];
            AxisAlignedBox3d box = new AxisAlignedBox3d(ref c, e.x + localBoxEps, e.y + localBoxEps, e.z + localBoxEps);
            return box.DistanceSquared(p);
        }

        public struct TraceData
        {
            public int[] TriOffsets;      // length Q + 1
            public int[] TriIDs;
            public double[] TriDsqr;
            public TriCorners[] TriCorners;
            public long BoxDistChecks;
            public long LeafVisits;
            public long TriTests;
            public long NonRegularTris;
        }

        public TraceData RecordTrace(Vector3d[] queries)
        {
            int Q = queries.Length;
            var triOffsets = new int[Q + 1];
            var triIds = new List<int>(Q * 32);
            var triDsqr = new List<double>(Q * 32);
            var triCorners = new List<TriCorners>(Q * 32);
            long boxChecks = 0, leafVisits = 0, triTests = 0, nonReg = 0;

            for (int q = 0; q < Q; ++q) {
                triOffsets[q] = triIds.Count;
                Vector3d p = queries[q];
                int refTid = FindNearestTriangle(p, out double refDsqr);

                double nearest = double.MaxValue;
                int tid = DMesh3.InvalidID;
                WalkRecord(root_index, p, ref nearest, ref tid, triIds, triDsqr, triCorners,
                    ref boxChecks, ref leafVisits, ref triTests, ref nonReg);

                if (tid != refTid || BitConverter.DoubleToInt64Bits(nearest) != BitConverter.DoubleToInt64Bits(refDsqr)) {
                    throw new InvalidOperationException(
                        $"RecordTrace mismatch on query {q}: trace=({tid},{nearest:R}) vs real=({refTid},{refDsqr:R})");
                }
            }
            triOffsets[Q] = triIds.Count;

            return new TraceData {
                TriOffsets = triOffsets,
                TriIDs = triIds.ToArray(),
                TriDsqr = triDsqr.ToArray(),
                TriCorners = triCorners.ToArray(),
                BoxDistChecks = boxChecks,
                LeafVisits = leafVisits,
                TriTests = triTests,
                NonRegularTris = nonReg,
            };
        }

        void WalkRecord(int iBox, Vector3d p, ref double fNearestSqr, ref int tID,
            List<int> triIds, List<double> triDsqr, List<TriCorners> triCorners,
            ref long boxChecks, ref long leafVisits, ref long triTests, ref long nonReg)
        {
            int idx = box_to_index[iBox];
            if (idx < triangles_end) {
                leafVisits++;
                int num_tris = index_list[idx];
                for (int i = 1; i <= num_tris; ++i) {
                    int ti = index_list[idx + i];
                    Vector3d v0 = Vector3d.Zero, v1 = Vector3d.Zero, v2 = Vector3d.Zero;
                    mesh.GetTriVertices(ti, ref v0, ref v1, ref v2);
                    double reg = DistPoint3Triangle3.DistanceSqrRegular(ref v0, ref v1, ref v2, ref p, out _, out _, out _);
                    double dSqr;
                    if (reg != DistPoint3Triangle3.NotRegular) {
                        dSqr = reg;
                    } else {
                        nonReg++;
                        var tri = new Triangle3d(v0, v1, v2);
                        dSqr = DistPoint3Triangle3.DistanceSqrNotRegular(ref p, ref tri, out _, out _);
                    }
                    triIds.Add(ti);
                    triDsqr.Add(dSqr);
                    triCorners.Add(new TriCorners { V0 = v0, V1 = v1, V2 = v2, TriID = ti });
                    triTests++;
                    if (dSqr < fNearestSqr) {
                        fNearestSqr = dSqr;
                        tID = ti;
                    }
                }
            } else {
                int iChild1 = index_list[idx];
                if (iChild1 < 0) {
                    iChild1 = (-iChild1) - 1;
                    boxChecks++;
                    double d1 = BoxDistSqr(iChild1, p);
                    if (d1 <= fNearestSqr)
                        WalkRecord(iChild1, p, ref fNearestSqr, ref tID, triIds, triDsqr, triCorners,
                            ref boxChecks, ref leafVisits, ref triTests, ref nonReg);
                } else {
                    iChild1 = iChild1 - 1;
                    int iChild2 = index_list[idx + 1] - 1;
                    boxChecks += 2;
                    double d1 = BoxDistSqr(iChild1, p);
                    double d2 = BoxDistSqr(iChild2, p);
                    if (d1 < d2) {
                        if (d1 < fNearestSqr) {
                            WalkRecord(iChild1, p, ref fNearestSqr, ref tID, triIds, triDsqr, triCorners,
                                ref boxChecks, ref leafVisits, ref triTests, ref nonReg);
                            if (d2 < fNearestSqr)
                                WalkRecord(iChild2, p, ref fNearestSqr, ref tID, triIds, triDsqr, triCorners,
                                    ref boxChecks, ref leafVisits, ref triTests, ref nonReg);
                        }
                    } else {
                        if (d2 < fNearestSqr) {
                            WalkRecord(iChild2, p, ref fNearestSqr, ref tID, triIds, triDsqr, triCorners,
                                ref boxChecks, ref leafVisits, ref triTests, ref nonReg);
                            if (d1 < fNearestSqr)
                                WalkRecord(iChild1, p, ref fNearestSqr, ref tID, triIds, triDsqr, triCorners,
                                    ref boxChecks, ref leafVisits, ref triTests, ref nonReg);
                        }
                    }
                }
            }
        }

        // Exact recursive find_nearest_tri walk with pre-recorded dSqr (isolates box traversal + box distance).
        public double WalkBoxesOnly(Vector3d[] queries, double[] recordedDsqr, out long sink)
        {
            int cursor = 0;
            long s = 0;
            var sw = Stopwatch.StartNew();
            for (int q = 0; q < queries.Length; ++q) {
                double near = double.MaxValue;
                int tid = DMesh3.InvalidID;
                WalkBoxesOnlyRec(root_index, queries[q], ref near, ref tid, recordedDsqr, ref cursor);
                s += tid;
            }
            sw.Stop();
            if (cursor != recordedDsqr.Length)
                throw new InvalidOperationException($"WalkBoxesOnly cursor {cursor} != {recordedDsqr.Length}");
            sink = s;
            return sw.Elapsed.TotalMilliseconds;
        }

        void WalkBoxesOnlyRec(int iBox, Vector3d p, ref double fNearestSqr, ref int tID, double[] recordedDsqr, ref int cursor)
        {
            int idx = box_to_index[iBox];
            if (idx < triangles_end) {
                int num_tris = index_list[idx];
                for (int i = 1; i <= num_tris; ++i) {
                    int ti = index_list[idx + i];
                    double dSqr = recordedDsqr[cursor++];
                    if (dSqr < fNearestSqr) {
                        fNearestSqr = dSqr;
                        tID = ti;
                    }
                }
            } else {
                int iChild1 = index_list[idx];
                if (iChild1 < 0) {
                    iChild1 = (-iChild1) - 1;
                    double d1 = BoxDistSqr(iChild1, p);
                    if (d1 <= fNearestSqr)
                        WalkBoxesOnlyRec(iChild1, p, ref fNearestSqr, ref tID, recordedDsqr, ref cursor);
                } else {
                    iChild1 = iChild1 - 1;
                    int iChild2 = index_list[idx + 1] - 1;
                    double d1 = BoxDistSqr(iChild1, p);
                    double d2 = BoxDistSqr(iChild2, p);
                    if (d1 < d2) {
                        if (d1 < fNearestSqr) {
                            WalkBoxesOnlyRec(iChild1, p, ref fNearestSqr, ref tID, recordedDsqr, ref cursor);
                            if (d2 < fNearestSqr)
                                WalkBoxesOnlyRec(iChild2, p, ref fNearestSqr, ref tID, recordedDsqr, ref cursor);
                        }
                    } else {
                        if (d2 < fNearestSqr) {
                            WalkBoxesOnlyRec(iChild2, p, ref fNearestSqr, ref tID, recordedDsqr, ref cursor);
                            if (d1 < fNearestSqr)
                                WalkBoxesOnlyRec(iChild1, p, ref fNearestSqr, ref tID, recordedDsqr, ref cursor);
                        }
                    }
                }
            }
        }

        // Exact recursive find_nearest_tri walk with real GetTriVertices + pre-recorded dSqr (isolates boxes + GetTriVertices).
        public double WalkBoxesAndRead(Vector3d[] queries, double[] recordedDsqr, out double sink)
        {
            int cursor = 0;
            double acc = 0;
            var sw = Stopwatch.StartNew();
            for (int q = 0; q < queries.Length; ++q) {
                double near = double.MaxValue;
                int tid = DMesh3.InvalidID;
                WalkBoxesAndReadRec(root_index, queries[q], ref near, ref tid, recordedDsqr, ref cursor, ref acc);
                acc += tid;
            }
            sw.Stop();
            if (cursor != recordedDsqr.Length)
                throw new InvalidOperationException($"WalkBoxesAndRead cursor {cursor} != {recordedDsqr.Length}");
            sink = acc;
            return sw.Elapsed.TotalMilliseconds;
        }

        void WalkBoxesAndReadRec(int iBox, Vector3d p, ref double fNearestSqr, ref int tID,
            double[] recordedDsqr, ref int cursor, ref double acc)
        {
            int idx = box_to_index[iBox];
            if (idx < triangles_end) {
                int num_tris = index_list[idx];
                Vector3d v0 = Vector3d.Zero, v1 = Vector3d.Zero, v2 = Vector3d.Zero;
                for (int i = 1; i <= num_tris; ++i) {
                    int ti = index_list[idx + i];
                    mesh.GetTriVertices(ti, ref v0, ref v1, ref v2);
                    acc += v0.x + v1.y + v2.z;
                    double dSqr = recordedDsqr[cursor++];
                    if (dSqr < fNearestSqr) {
                        fNearestSqr = dSqr;
                        tID = ti;
                    }
                }
            } else {
                int iChild1 = index_list[idx];
                if (iChild1 < 0) {
                    iChild1 = (-iChild1) - 1;
                    double d1 = BoxDistSqr(iChild1, p);
                    if (d1 <= fNearestSqr)
                        WalkBoxesAndReadRec(iChild1, p, ref fNearestSqr, ref tID, recordedDsqr, ref cursor, ref acc);
                } else {
                    iChild1 = iChild1 - 1;
                    int iChild2 = index_list[idx + 1] - 1;
                    double d1 = BoxDistSqr(iChild1, p);
                    double d2 = BoxDistSqr(iChild2, p);
                    if (d1 < d2) {
                        if (d1 < fNearestSqr) {
                            WalkBoxesAndReadRec(iChild1, p, ref fNearestSqr, ref tID, recordedDsqr, ref cursor, ref acc);
                            if (d2 < fNearestSqr)
                                WalkBoxesAndReadRec(iChild2, p, ref fNearestSqr, ref tID, recordedDsqr, ref cursor, ref acc);
                        }
                    } else {
                        if (d2 < fNearestSqr) {
                            WalkBoxesAndReadRec(iChild2, p, ref fNearestSqr, ref tID, recordedDsqr, ref cursor, ref acc);
                            if (d1 < fNearestSqr)
                                WalkBoxesAndReadRec(iChild1, p, ref fNearestSqr, ref tID, recordedDsqr, ref cursor, ref acc);
                        }
                    }
                }
            }
        }

        // Pure distance formula on preloaded flat corners of the exact visited triangles.
        public static double ReplayDistOnly(Vector3d[] queries, int[] triOffsets, TriCorners[] corners, out double sink)
        {
            double acc = 0;
            var sw = Stopwatch.StartNew();
            for (int q = 0; q < queries.Length; ++q) {
                Vector3d p = queries[q];
                double near = double.MaxValue;
                int tid = DMesh3.InvalidID;
                int start = triOffsets[q], end = triOffsets[q + 1];
                for (int k = start; k < end; ++k) {
                    ref TriCorners c = ref corners[k];
                    double dSqr = MeshQueries.TriDistanceSqr(ref c.V0, ref c.V1, ref c.V2, ref p);
                    if (dSqr < near) {
                        near = dSqr;
                        tid = c.TriID;
                    }
                }
                acc += near + tid;
            }
            sw.Stop();
            sink = acc;
            return sw.Elapsed.TotalMilliseconds;
        }

        // Real GetTriVertices + distance formula on the exact visited triangle IDs (without boxes).
        public double ReplayReadAndDist(Vector3d[] queries, int[] triOffsets, int[] triIDs, out double sink)
        {
            double acc = 0;
            var sw = Stopwatch.StartNew();
            for (int q = 0; q < queries.Length; ++q) {
                Vector3d p = queries[q];
                double near = double.MaxValue;
                int tid = DMesh3.InvalidID;
                int start = triOffsets[q], end = triOffsets[q + 1];
                for (int k = start; k < end; ++k) {
                    int ti = triIDs[k];
                    double dSqr = MeshQueries.TriDistanceSqr(mesh, ti, p);
                    if (dSqr < near) {
                        near = dSqr;
                        tid = ti;
                    }
                }
                acc += near + tid;
            }
            sw.Stop();
            sink = acc;
            return sw.Elapsed.TotalMilliseconds;
        }
    }

    static double Median(double[] xs)
    {
        double[] copy = (double[])xs.Clone();
        Array.Sort(copy);
        return copy[copy.Length / 2];
    }

    static (Vector3d[] near, Vector3d[] inside, Vector3d[] far) GenerateQueries(DMesh3 mesh, DMeshAABBTree3 tree, int count, int seed)
    {
        var rng = new Random(seed);
        int[] tris = mesh.TriangleIndices().ToArray();
        AxisAlignedBox3d box = mesh.CachedBounds;
        double diag = box.DiagonalLength;
        Vector3d center = box.Center;

        // Estimate mean edge length from sample of up to 4000 triangles
        double edgeSum = 0; int edgeN = 0;
        int step = Math.Max(1, tris.Length / 4000);
        Vector3d v0 = Vector3d.Zero, v1 = Vector3d.Zero, v2 = Vector3d.Zero;
        for (int i = 0; i < tris.Length; i += step) {
            mesh.GetTriVertices(tris[i], ref v0, ref v1, ref v2);
            edgeSum += v0.Distance(v1) + v1.Distance(v2) + v2.Distance(v0);
            edgeN += 3;
        }
        double meanEdge = edgeN > 0 ? edgeSum / edgeN : diag * 0.01;
        double nearLo = Math.Min(0.1 * meanEdge, 0.001 * diag);
        double nearHi = Math.Min(2.0 * meanEdge, 0.02 * diag);

        Vector3d RandUnit()
        {
            while (true) {
                double x = 2 * rng.NextDouble() - 1;
                double y = 2 * rng.NextDouble() - 1;
                double z = 2 * rng.NextDouble() - 1;
                double l2 = x * x + y * y + z * z;
                if (l2 > 1e-6 && l2 <= 1.0) {
                    double inv = 1.0 / Math.Sqrt(l2);
                    return new Vector3d(x * inv, y * inv, z * inv);
                }
            }
        }

        // 1. Near surface
        var near = new Vector3d[count];
        for (int i = 0; i < count; ++i) {
            int ti = tris[rng.Next(tris.Length)];
            mesh.GetTriVertices(ti, ref v0, ref v1, ref v2);
            double r1 = Math.Sqrt(rng.NextDouble()), r2 = rng.NextDouble();
            Vector3d pt = (1 - r1) * v0 + (r1 * (1 - r2)) * v1 + (r1 * r2) * v2;
            double dist = nearLo + (nearHi - nearLo) * rng.NextDouble();
            near[i] = pt + dist * RandUnit();
        }

        // 2. Inside mesh (uniform box rejection, then inward-normal fallback if thin shell)
        var inside = new Vector3d[count];
        int got = 0;
        int maxReject = count * 40;
        for (int tries = 0; got < count && tries < maxReject; ++tries) {
            Vector3d p = new Vector3d(
                box.Min.x + rng.NextDouble() * (box.Max.x - box.Min.x),
                box.Min.y + rng.NextDouble() * (box.Max.y - box.Min.y),
                box.Min.z + rng.NextDouble() * (box.Max.z - box.Min.z));
            if (tree.IsInside(p))
                inside[got++] = p;
        }
        for (int tries = 0; got < count && tries < count * 50; ++tries) {
            int ti = tris[rng.Next(tris.Length)];
            mesh.GetTriVertices(ti, ref v0, ref v1, ref v2);
            Vector3d n = MathUtil.Normal(ref v0, ref v1, ref v2);
            double r1 = Math.Sqrt(rng.NextDouble()), r2 = rng.NextDouble();
            Vector3d pt = (1 - r1) * v0 + (r1 * (1 - r2)) * v1 + (r1 * r2) * v2;
            double eps = (0.0005 + 0.015 * rng.NextDouble()) * diag;
            Vector3d p = pt - eps * n;
            if (tree.IsInside(p))
                inside[got++] = p;
        }
        while (got < count) {
            // Fallback for extremely degenerate thin models: deep box interior sample
            inside[got++] = new Vector3d(
                box.Min.x + (0.2 + 0.6 * rng.NextDouble()) * (box.Max.x - box.Min.x),
                box.Min.y + (0.2 + 0.6 * rng.NextDouble()) * (box.Max.y - box.Min.y),
                box.Min.z + (0.2 + 0.6 * rng.NextDouble()) * (box.Max.z - box.Min.z));
        }

        // 3. Far away (2x..5x bounding diagonal from center)
        var far = new Vector3d[count];
        for (int i = 0; i < count; ++i) {
            double dist = (2.0 + 3.0 * rng.NextDouble()) * diag;
            far[i] = center + dist * RandUnit();
        }

        return (near, inside, far);
    }

    static List<(string id, string path, int faces)> LoadSelection(string dir)
    {
        string sel = Path.Combine(dir, "selection.csv");
        var list = new List<(string, string, int)>();
        foreach (string line in File.ReadAllLines(sel).Skip(1)) {
            if (string.IsNullOrWhiteSpace(line)) continue;
            string[] parts = line.Split(',');
            if (parts.Length >= 4)
                list.Add((parts[0].Trim(), Path.Combine(dir, "meshes", parts[2].Trim()), int.Parse(parts[3].Trim(), Inv)));
            else
                list.Add((parts[0].Trim(), Path.Combine(dir, "meshes", parts[1].Trim()), 0));
        }
        return list;
    }

    static int RunProfile(string dataDir, int qCount, int rounds)
    {
        var models = LoadSelection(dataDir);
        Console.WriteLine($"# Step 1 Profile: FindNearestTriangle cost breakdown ({models.Count} Thingi10K models, Q={qCount}, rounds={rounds}, 1 thread)");
        Console.WriteLine("| model | tris | dist | boxes/q | tris/q | nonreg% | total us/q | boxes% | read% | boxes+read% | dist_only% | sum_check% | cold total us/q | cold boxes+read% |");
        Console.WriteLine("|---|---:|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|");

        var warmBoxesPlusReadShares = new List<double>();
        var coldBoxesPlusReadShares = new List<double>();
        var warmUpperBounds = new List<double>();
        var warmBoxShares = new List<double>();
        var warmReadShares = new List<double>();
        var warmDistShares = new List<double>();
        double sinkGuard = 0;

        for (int mi = 0; mi < models.Count; ++mi) {
            var (id, path, _) = models[mi];
            DMesh3 mesh = StandardMeshReader.ReadMesh(path);
            if (mesh == null || mesh.TriangleCount == 0)
                throw new Exception($"Failed to load {path}");
            var tree = new ProfilingAABBTree(mesh);
            var (qNear, qInside, qFar) = GenerateQueries(mesh, tree, qCount, 20261227 + mi * 17);

            foreach (var (label, qs) in new[] { ("near", qNear), ("inside", qInside), ("far", qFar) }) {
                var tr = tree.RecordTrace(qs);
                double boxesPerQ = (double)tr.BoxDistChecks / qs.Length;
                double trisPerQ = (double)tr.TriTests / qs.Length;
                double nonRegPct = tr.TriTests > 0 ? 100.0 * tr.NonRegularTris / tr.TriTests : 0;

                // Warm-up (>= 100 calls)
                for (int w = 0; w < 200; ++w)
                    sinkGuard += tree.FindNearestTriangle(qs[w % qs.Length], out _);
                tree.WalkBoxesOnly(qs, tr.TriDsqr, out _);
                tree.WalkBoxesAndRead(qs, tr.TriDsqr, out _);
                ProfilingAABBTree.ReplayDistOnly(qs, tr.TriOffsets, tr.TriCorners, out _);
                tree.ReplayReadAndDist(qs, tr.TriOffsets, tr.TriIDs, out _);

                double[] tTotal = new double[rounds];
                double[] tBoxes = new double[rounds];
                double[] tBoxesRead = new double[rounds];
                double[] tDist = new double[rounds];
                double[] tReadDist = new double[rounds];

                for (int r = 0; r < rounds; ++r) {
                    var sw = Stopwatch.StartNew();
                    double s0 = 0;
                    for (int q = 0; q < qs.Length; ++q) {
                        int tid = tree.FindNearestTriangle(qs[q], out double dsq);
                        s0 += tid + dsq;
                    }
                    sw.Stop();
                    sinkGuard += s0;
                    tTotal[r] = sw.Elapsed.TotalMilliseconds;

                    tBoxes[r] = tree.WalkBoxesOnly(qs, tr.TriDsqr, out long s1);
                    sinkGuard += s1;

                    tBoxesRead[r] = tree.WalkBoxesAndRead(qs, tr.TriDsqr, out double s2);
                    sinkGuard += s2;

                    tDist[r] = ProfilingAABBTree.ReplayDistOnly(qs, tr.TriOffsets, tr.TriCorners, out double s3);
                    sinkGuard += s3;

                    tReadDist[r] = tree.ReplayReadAndDist(qs, tr.TriOffsets, tr.TriIDs, out double s4);
                    sinkGuard += s4;
                }

                double mTotal = Median(tTotal);
                double mBoxes = Median(tBoxes);
                double mBoxesRead = Median(tBoxesRead);
                double mDist = Median(tDist);
                double mReadDist = Median(tReadDist);

                // Cold measurement on first 512 queries with 80 MB cache flush before every timing
                int qColdN = Math.Min(512, qs.Length);
                var qCold = new Vector3d[qColdN];
                Array.Copy(qs, qCold, qColdN);
                var trCold = tree.RecordTrace(qCold);
                double[] tcTotal = new double[rounds];
                double[] tcBoxesRead = new double[rounds];
                for (int r = 0; r < rounds; ++r) {
                    FlushCaches();
                    var sw = Stopwatch.StartNew();
                    double s0 = 0;
                    for (int q = 0; q < qCold.Length; ++q) {
                        int tid = tree.FindNearestTriangle(qCold[q], out double dsq);
                        s0 += tid + dsq;
                    }
                    sw.Stop();
                    sinkGuard += s0;
                    tcTotal[r] = sw.Elapsed.TotalMilliseconds;

                    FlushCaches();
                    tcBoxesRead[r] = tree.WalkBoxesAndRead(qCold, trCold.TriDsqr, out double s2);
                    sinkGuard += s2;
                }
                double mcTotal = Median(tcTotal);
                double mcBoxesRead = Median(tcBoxesRead);

                double readFromWalk = Math.Max(0, mBoxesRead - mBoxes);
                double boxesPct = 100.0 * mBoxes / mTotal;
                double readPct = 100.0 * readFromWalk / mTotal;
                double boxesReadPct = 100.0 * mBoxesRead / mTotal;
                double distPct = 100.0 * mDist / mTotal;
                double sumCheckPct = 100.0 * (mBoxesRead + mDist) / mTotal;
                double upperBoundPct = 100.0 * (mTotal - mDist) / mTotal;
                double coldBoxesReadPct = 100.0 * mcBoxesRead / mcTotal;

                warmBoxShares.Add(boxesPct);
                warmReadShares.Add(readPct);
                warmBoxesPlusReadShares.Add(boxesReadPct);
                warmDistShares.Add(distPct);
                warmUpperBounds.Add(upperBoundPct);
                coldBoxesPlusReadShares.Add(coldBoxesReadPct);

                Console.WriteLine(string.Format(Inv,
                    "| {0} | {1} | {2} | {3:F1} | {4:F1} | {5:F1}% | {6:F2} | {7:F1}% | {8:F1}% | {9:F1}% | {10:F1}% | {11:F1}% | {12:F2} | {13:F1}% |",
                    id, mesh.TriangleCount, label, boxesPerQ, trisPerQ, nonRegPct,
                    mTotal * 1000.0 / qs.Length, boxesPct, readPct, boxesReadPct, distPct, sumCheckPct,
                    mcTotal * 1000.0 / qCold.Length, coldBoxesReadPct));
            }
        }

        Console.WriteLine();
        Console.WriteLine(string.Format(Inv,
            "MEDIAN across 30 model*dist cases (warm): boxes={0:F1}%, read(GetTriVertices)={1:F1}%, boxes+read={2:F1}%, dist_only={3:F1}%, upper_bound(1-dist/total)={4:F1}%; cold boxes+read={5:F1}% (sink={6:G3})",
            Median(warmBoxShares.ToArray()),
            Median(warmReadShares.ToArray()),
            Median(warmBoxesPlusReadShares.ToArray()),
            Median(warmDistShares.ToArray()),
            Median(warmUpperBounds.ToArray()),
            Median(coldBoxesPlusReadShares.ToArray()),
            sinkGuard + CacheFlushSink));
        return 0;
    }

    static double RunQueryBatch(DMeshAABBTree3 tree, Vector3d[] qs, int threads, out long hash)
    {
        var sw = Stopwatch.StartNew();
        long h = 0;
        if (threads <= 1) {
            for (int i = 0; i < qs.Length; ++i) {
                int tid = tree.FindNearestTriangle(qs[i], out double dsq);
                h ^= ((long)tid * 1000003L) ^ BitConverter.DoubleToInt64Bits(dsq);
            }
        } else {
            var partials = new long[threads];
            int n = qs.Length;
            Parallel.For(0, threads, new ParallelOptions { MaxDegreeOfParallelism = threads }, t => {
                int start = (int)((long)n * t / threads);
                int end = (int)((long)n * (t + 1) / threads);
                long lh = 0;
                for (int i = start; i < end; ++i) {
                    int tid = tree.FindNearestTriangle(qs[i], out double dsq);
                    lh ^= ((long)tid * 1000003L) ^ BitConverter.DoubleToInt64Bits(dsq);
                }
                partials[t] = lh;
            });
            for (int t = 0; t < threads; ++t) h ^= partials[t];
        }
        sw.Stop();
        hash = h;
        return sw.Elapsed.TotalMilliseconds;
    }

    static (double medA, double medB, double pctChange) InterleavedAB(
        DMeshAABBTree3 treeA, DMeshAABBTree3 treeB, Vector3d[] qs, int threads, int rounds, bool cold, ref long sink)
    {
        // Warm-up (>= 100 calls per arm)
        int warmN = Math.Min(qs.Length, 200);
        for (int i = 0; i < warmN; ++i) {
            sink ^= treeA.FindNearestTriangle(qs[i], out _);
            sink ^= treeB.FindNearestTriangle(qs[i], out _);
        }
        if (threads > 1) {
            RunQueryBatch(treeA, qs, threads, out long h1);
            RunQueryBatch(treeB, qs, threads, out long h2);
            sink ^= h1 ^ h2;
        }

        double[] tA = new double[rounds];
        double[] tB = new double[rounds];
        for (int r = 0; r < rounds; ++r) {
            if ((r & 1) == 0) {
                if (cold) FlushCaches();
                tA[r] = RunQueryBatch(treeA, qs, threads, out long hA);
                if (cold) FlushCaches();
                tB[r] = RunQueryBatch(treeB, qs, threads, out long hB);
                if (hA != hB) throw new InvalidOperationException("Hash mismatch between A and B!");
                sink ^= hA;
            } else {
                if (cold) FlushCaches();
                tB[r] = RunQueryBatch(treeB, qs, threads, out long hB);
                if (cold) FlushCaches();
                tA[r] = RunQueryBatch(treeA, qs, threads, out long hA);
                if (hA != hB) throw new InvalidOperationException("Hash mismatch between B and A!");
                sink ^= hA;
            }
        }
        double mA = Median(tA);
        double mB = Median(tB);
        double pct = 100.0 * (mB - mA) / mA; // negative = faster
        return (mA, mB, pct);
    }

    static int RunBench(string dataDir, int qCount, int rounds)
    {
        int halfCores = Math.Max(1, Environment.ProcessorCount / 2);
        var models = LoadSelection(dataDir);
        long sink = 0;

        Console.WriteLine($"# Step 3 Benchmark: Old vs Flat FindNearestTriangle ({models.Count} Thingi10K models, Q_warm={qCount}, Q_cold=512, rounds={rounds}, 1T and {halfCores}T)");
        Console.WriteLine();
        Console.WriteLine("## Build Time, Memory, and Payoff (1T warm)");
        Console.WriteLine("| model | tris | tree build ms | flat copy ms | flat/build | flat mem MB | B/tri | alloc MB | near payoff q | inside payoff q | far payoff q |");
        Console.WriteLine("|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|");

        var buildSummaryRows = new List<string>();
        var queryRows = new List<string>();

        var pct1Warm = new List<double>();
        var pct1Cold = new List<double>();
        var pctNWarm = new List<double>();
        var pctNCold = new List<double>();
        var ctrl1Warm = new List<double>();
        var ctrl1Cold = new List<double>();
        var ctrlNWarm = new List<double>();
        var ctrlNCold = new List<double>();
        var allNewPcts = new List<(string key, double pct)>();
        var allCtrlPcts = new List<(string key, double pct)>();
        var flatBuildPcts = new List<double>();
        var bytesPerTriList = new List<double>();
        var nearPayoffs = new List<double>();
        var insidePayoffs = new List<double>();
        var farPayoffs = new List<double>();

        long bitCheckedTotal = 0;

        for (int mi = 0; mi < models.Count; ++mi) {
            var (id, path, _) = models[mi];
            DMesh3 mesh = StandardMeshReader.ReadMesh(path);
            if (mesh == null || mesh.TriangleCount == 0)
                throw new Exception($"Failed to load {path}");

            // Measure tree Build() and EnsureFlatNearestBuilt() across 5 rounds (after 1 warmup)
            {
                var w = new DMeshAABBTree3(mesh, true) { UseFlatNearest = true };
                w.EnsureFlatNearestBuilt();
            }
            double[] tBuild = new double[rounds];
            double[] tFlat = new double[rounds];
            long flatBytes = 0;
            long allocBytes = 0;
            for (int r = 0; r < rounds; ++r) {
                var t = new DMeshAABBTree3(mesh, false) { UseFlatNearest = true };
                var sw = Stopwatch.StartNew();
                t.Build();
                sw.Stop();
                tBuild[r] = sw.Elapsed.TotalMilliseconds;

                long a0 = GC.GetTotalAllocatedBytes(true);
                sw.Restart();
                t.EnsureFlatNearestBuilt();
                sw.Stop();
                long a1 = GC.GetTotalAllocatedBytes(true);
                tFlat[r] = sw.Elapsed.TotalMilliseconds;
                flatBytes = t.FlatNearestMemoryBytes;
                allocBytes = a1 - a0;
            }
            double medBuild = Median(tBuild);
            double medFlat = Median(tFlat);
            double bPerTri = (double)flatBytes / mesh.TriangleCount;
            flatBuildPcts.Add(100.0 * medFlat / medBuild);
            bytesPerTriList.Add(bPerTri);

            var treeOld1 = new DMeshAABBTree3(mesh, true) { UseFlatNearest = false };
            var treeOld2 = new DMeshAABBTree3(mesh, true) { UseFlatNearest = false };
            var treeNew = new DMeshAABBTree3(mesh, true) { UseFlatNearest = true };
            treeNew.EnsureFlatNearestBuilt();

            var (qNear, qInside, qFar) = GenerateQueries(mesh, treeOld1, qCount, 20261227 + mi * 17);

            // Bit-for-bit verification across every single query
            foreach (var qs in new[] { qNear, qInside, qFar }) {
                for (int q = 0; q < qs.Length; ++q) {
                    int t1 = treeOld1.FindNearestTriangle(qs[q], out double d1);
                    int t2 = treeNew.FindNearestTriangle(qs[q], out double d2);
                    if (t1 != t2 || BitConverter.DoubleToInt64Bits(d1) != BitConverter.DoubleToInt64Bits(d2)) {
                        throw new InvalidOperationException(
                            $"BIT MISMATCH model {id} query {q}: old=({t1},{d1:R}) new=({t2},{d2:R})");
                    }
                    bitCheckedTotal++;
                }
            }

            double payoffNear = -1, payoffInside = -1, payoffFar = -1;

            foreach (var (label, qs) in new[] { ("near", qNear), ("inside", qInside), ("far", qFar) }) {
                int qColdN = Math.Min(512, qs.Length);
                var qCold = new Vector3d[qColdN];
                Array.Copy(qs, qCold, qColdN);

                var r1W = InterleavedAB(treeOld1, treeNew, qs, 1, rounds, false, ref sink);
                var c1W = InterleavedAB(treeOld1, treeOld2, qs, 1, rounds, false, ref sink);

                var r1C = InterleavedAB(treeOld1, treeNew, qCold, 1, rounds, true, ref sink);
                var c1C = InterleavedAB(treeOld1, treeOld2, qCold, 1, rounds, true, ref sink);

                var rNW = InterleavedAB(treeOld1, treeNew, qs, halfCores, rounds, false, ref sink);
                var cNW = InterleavedAB(treeOld1, treeOld2, qs, halfCores, rounds, false, ref sink);

                var rNC = InterleavedAB(treeOld1, treeNew, qCold, halfCores, rounds, true, ref sink);
                var cNC = InterleavedAB(treeOld1, treeOld2, qCold, halfCores, rounds, true, ref sink);

                pct1Warm.Add(r1W.pctChange); ctrl1Warm.Add(c1W.pctChange);
                pct1Cold.Add(r1C.pctChange); ctrl1Cold.Add(c1C.pctChange);
                pctNWarm.Add(rNW.pctChange); ctrlNWarm.Add(cNW.pctChange);
                pctNCold.Add(rNC.pctChange); ctrlNCold.Add(cNC.pctChange);

                allNewPcts.Add(($"{id}/{label}/1T-warm", r1W.pctChange));
                allNewPcts.Add(($"{id}/{label}/1T-cold", r1C.pctChange));
                allNewPcts.Add(($"{id}/{label}/{halfCores}T-warm", rNW.pctChange));
                allNewPcts.Add(($"{id}/{label}/{halfCores}T-cold", rNC.pctChange));
                allCtrlPcts.Add(($"{id}/{label}/1T-warm", c1W.pctChange));
                allCtrlPcts.Add(($"{id}/{label}/1T-cold", c1C.pctChange));
                allCtrlPcts.Add(($"{id}/{label}/{halfCores}T-warm", cNW.pctChange));
                allCtrlPcts.Add(($"{id}/{label}/{halfCores}T-cold", cNC.pctChange));

                double old1WUs = r1W.medA * 1000.0 / qs.Length;
                double new1WUs = r1W.medB * 1000.0 / qs.Length;
                double old1CUs = r1C.medA * 1000.0 / qCold.Length;
                double new1CUs = r1C.medB * 1000.0 / qCold.Length;
                double oldNWUs = rNW.medA * 1000.0 / qs.Length;
                double newNWUs = rNW.medB * 1000.0 / qs.Length;
                double oldNCUs = rNC.medA * 1000.0 / qCold.Length;
                double newNCUs = rNC.medB * 1000.0 / qCold.Length;

                double savedUs = old1WUs - new1WUs;
                double payoff = savedUs > 0 ? medFlat * 1000.0 / savedUs : double.PositiveInfinity;
                if (label == "near") { payoffNear = payoff; nearPayoffs.Add(payoff); }
                else if (label == "inside") { payoffInside = payoff; insidePayoffs.Add(payoff); }
                else { payoffFar = payoff; farPayoffs.Add(payoff); }

                queryRows.Add(string.Format(Inv,
                    "| {0} | {1} | {2} | {3:F2} -> {4:F2} ({5:+0.0;-0.0}%) | {6:+0.0;-0.0}% | {7:F2} -> {8:F2} ({9:+0.0;-0.0}%) | {10:+0.0;-0.0}% | {11:F2} -> {12:F2} ({13:+0.0;-0.0}%) | {14:+0.0;-0.0}% | {15:F2} -> {16:F2} ({17:+0.0;-0.0}%) | {18:+0.0;-0.0}% |",
                    id, mesh.TriangleCount, label,
                    old1WUs, new1WUs, r1W.pctChange, c1W.pctChange,
                    old1CUs, new1CUs, r1C.pctChange, c1C.pctChange,
                    oldNWUs, newNWUs, rNW.pctChange, cNW.pctChange,
                    oldNCUs, newNCUs, rNC.pctChange, cNC.pctChange));
            }

            Console.WriteLine(string.Format(Inv,
                "| {0} | {1} | {2:F1} | {3:F1} | {4:F0}% | {5:F2} | {6:F1} | {7:F2} | {8:F0} | {9:F0} | {10:F0} |",
                id, mesh.TriangleCount, medBuild, medFlat, 100.0 * medFlat / medBuild,
                flatBytes / (1024.0 * 1024.0), bPerTri, allocBytes / (1024.0 * 1024.0),
                payoffNear, payoffInside, payoffFar));
        }

        Console.WriteLine();
        Console.WriteLine(string.Format(Inv,
            "Build/Memory medians: flat_copy/tree_build={0:F1}%, flat_mem={1:F1} B/tri, payoff queries median: near={2:F0}, inside={3:F0}, far={4:F0}",
            Median(flatBuildPcts.ToArray()), Median(bytesPerTriList.ToArray()),
            Median(nearPayoffs.ToArray()), Median(insidePayoffs.ToArray()), Median(farPayoffs.ToArray())));
        Console.WriteLine();
        Console.WriteLine($"## Query Times (us/query, negative % = faster; {bitCheckedTotal:N0} queries verified bit-for-bit identical)");
        Console.WriteLine($"| model | tris | dist | 1T warm old->new | 1T warm ctrl | 1T cold old->new | 1T cold ctrl | {halfCores}T warm old->new | {halfCores}T warm ctrl | {halfCores}T cold old->new | {halfCores}T cold ctrl |");
        Console.WriteLine("|---|---:|---|---|---|---|---|---|---|---|---|");
        foreach (string row in queryRows) Console.WriteLine(row);

        var worst = allNewPcts.OrderByDescending(x => x.pct).First();
        var best = allNewPcts.OrderBy(x => x.pct).First();
        Console.WriteLine();
        Console.WriteLine(string.Format(Inv,
            "SUMMARY MEDIANS (OLD->NEW): 1T-warm={0:+0.0;-0.0}%, 1T-cold={1:+0.0;-0.0}%, {2}T-warm={3:+0.0;-0.0}%, {2}T-cold={4:+0.0;-0.0}%",
            Median(pct1Warm.ToArray()), Median(pct1Cold.ToArray()), halfCores,
            Median(pctNWarm.ToArray()), Median(pctNCold.ToArray())));
        Console.WriteLine(string.Format(Inv,
            "CONTROL MEDIANS (OLD->OLD): 1T-warm={0:+0.0;-0.0}%, 1T-cold={1:+0.0;-0.0}%, {2}T-warm={3:+0.0;-0.0}%, {2}T-cold={4:+0.0;-0.0}%",
            Median(ctrl1Warm.ToArray()), Median(ctrl1Cold.ToArray()), halfCores,
            Median(ctrlNWarm.ToArray()), Median(ctrlNCold.ToArray())));
        Console.WriteLine(string.Format(Inv,
            "EXTREMES (OLD->NEW across all 120 cells): best={0} ({1:+0.0;-0.0}%), worst={2} ({3:+0.0;-0.0}%) (sink={4})",
            best.key, best.pct, worst.key, worst.pct, sink));
        return 0;
    }

    static string MeshBitDiff(DMesh3 a, DMesh3 b)
    {
        if (a == null && b == null) return "";
        if (a == null || b == null) return "one null";
        if (a.VertexCount != b.VertexCount || a.TriangleCount != b.TriangleCount)
            return $"counts ({a.VertexCount},{a.TriangleCount}) vs ({b.VertexCount},{b.TriangleCount})";
        if (a.MaxVertexID != b.MaxVertexID || a.MaxTriangleID != b.MaxTriangleID)
            return $"maxIDs ({a.MaxVertexID},{a.MaxTriangleID}) vs ({b.MaxVertexID},{b.MaxTriangleID})";
        for (int v = 0; v < a.MaxVertexID; ++v) {
            if (a.IsVertex(v) != b.IsVertex(v)) return $"v valid {v}";
            if (!a.IsVertex(v)) continue;
            Vector3d pa = a.GetVertex(v), pb = b.GetVertex(v);
            if (BitConverter.DoubleToInt64Bits(pa.x) != BitConverter.DoubleToInt64Bits(pb.x)
                || BitConverter.DoubleToInt64Bits(pa.y) != BitConverter.DoubleToInt64Bits(pb.y)
                || BitConverter.DoubleToInt64Bits(pa.z) != BitConverter.DoubleToInt64Bits(pb.z))
                return $"v pos {v}";
        }
        for (int t = 0; t < a.MaxTriangleID; ++t) {
            if (a.IsTriangle(t) != b.IsTriangle(t)) return $"t valid {t}";
            if (!a.IsTriangle(t)) continue;
            Index3i ta = a.GetTriangle(t), tb = b.GetTriangle(t);
            if (ta.a != tb.a || ta.b != tb.b || ta.c != tb.c) return $"t verts {t}";
        }
        return "";
    }

    static double EstimateMeanEdge(DMesh3 mesh)
    {
        int[] tris = mesh.TriangleIndices().ToArray();
        double sum = 0; int n = 0;
        int step = Math.Max(1, tris.Length / 4000);
        Vector3d v0 = Vector3d.Zero, v1 = Vector3d.Zero, v2 = Vector3d.Zero;
        for (int i = 0; i < tris.Length; i += step) {
            mesh.GetTriVertices(tris[i], ref v0, ref v1, ref v2);
            sum += v0.Distance(v1) + v1.Distance(v2) + v2.Distance(v0);
            n += 3;
        }
        return n > 0 ? sum / n : mesh.CachedBounds.DiagonalLength * 0.01;
    }

    static (double ms, DMesh3 result, MeshOffset.Status status, bool thinBounds) RunOneMeshOffset(DMesh3 input, double d, bool flat, bool parallel)
    {
        bool prev = DMeshAABBTree3.UseFlatNearestDefault;
        DMeshAABBTree3.UseFlatNearestDefault = flat;
        try {
            var op = new MeshOffset(input, d) {
                RelativeCellSize = 0.25,
                UseParallel = parallel,
            };
            var sw = Stopwatch.StartNew();
            op.Compute();
            sw.Stop();
            return (sw.Elapsed.TotalMilliseconds, op.Result, op.ResultStatus, op.UsedThinTriangleBounds);
        } finally {
            DMeshAABBTree3.UseFlatNearestDefault = prev;
        }
    }

    static (double ms, DMesh3 result) RunOneRemeshProjection(DMesh3 input, double targetEdge, int passes, bool flat, Remesher.TargetProjectionMode projMode = Remesher.TargetProjectionMode.AfterRefinement)
    {
        bool prev = DMeshAABBTree3.UseFlatNearestDefault;
        DMeshAABBTree3.UseFlatNearestDefault = flat;
        try {
            DMesh3 copy = new DMesh3(input, false, MeshComponents.None);
            var sw = Stopwatch.StartNew();
            var target = projMode == Remesher.TargetProjectionMode.NoProjection ? null : MeshProjectionTarget.Auto(input, bForceCopy: false);
            var r = new Remesher(copy) {
                EnableFlips = true,
                EnableSplits = true,
                EnableCollapses = true,
                EnableSmoothing = true,
                SmoothSpeedT = 0.5,
                ProjectionMode = projMode,
            };
            if (target != null)
                r.SetProjectionTarget(target);
            r.SetTargetEdgeLength(targetEdge);
            for (int p = 0; p < passes; ++p)
                r.BasicRemeshPass();
            sw.Stop();
            return (sw.Elapsed.TotalMilliseconds, copy);
        } finally {
            DMeshAABBTree3.UseFlatNearestDefault = prev;
        }
    }

    static List<int> ParseIndices(string spec, int count)
    {
        if (spec.Contains(','))
            return spec.Split(',').Select(x => int.Parse(x, Inv)).Where(i => i >= 0 && i < count).ToList();
        int from = int.Parse(spec, Inv);
        return Enumerable.Range(from, Math.Max(0, count - from)).ToList();
    }

    static int RunUsersOffset(string dataDir, int rounds, double relD, bool parallel, List<int> indices)
    {
        var models = LoadSelection(dataDir);
        Console.WriteLine($"# Step 4a Real User: MeshOffset.Compute() whole run (d = +{relD:G3} * diag, RelativeCellSize = 0.25, UseParallel = {parallel}, models [{string.Join(",", indices)}], rounds={rounds})");
        Console.WriteLine("| model | tris | status | thinBnd | out tris | old ms | new ms | delta% | ctrl old-vs-old% | bit-equal |");
        Console.WriteLine("|---|---:|---|---|---:|---:|---:|---:|---:|---|");
        Console.Out.Flush();

        var moPcts = new List<double>();
        var moCtrl = new List<double>();

        foreach (int mi in indices) {
            var (id, path, _) = models[mi];
            DMesh3 mesh = StandardMeshReader.ReadMesh(path);
            double d = relD * mesh.CachedBounds.DiagonalLength;

            // Warm-up (both arms) + bit-identity verification
            var wOld = RunOneMeshOffset(mesh, d, flat: false, parallel: parallel);
            var wNew = RunOneMeshOffset(mesh, d, flat: true, parallel: parallel);
            string diff = (wOld.status != wNew.status)
                ? $"status {wOld.status} vs {wNew.status}"
                : MeshBitDiff(wOld.result, wNew.result);
            if (diff != "")
                throw new InvalidOperationException($"MeshOffset bit mismatch on {id}: {diff}");

            double[] tOld = new double[rounds], tNew = new double[rounds];
            for (int r = 0; r < rounds; ++r) {
                if ((r & 1) == 0) {
                    tOld[r] = RunOneMeshOffset(mesh, d, flat: false, parallel: parallel).ms;
                    tNew[r] = RunOneMeshOffset(mesh, d, flat: true, parallel: parallel).ms;
                } else {
                    tNew[r] = RunOneMeshOffset(mesh, d, flat: true, parallel: parallel).ms;
                    tOld[r] = RunOneMeshOffset(mesh, d, flat: false, parallel: parallel).ms;
                }
            }
            double[] cA = new double[rounds], cB = new double[rounds];
            for (int r = 0; r < rounds; ++r) {
                if ((r & 1) == 0) {
                    cA[r] = RunOneMeshOffset(mesh, d, flat: false, parallel: parallel).ms;
                    cB[r] = RunOneMeshOffset(mesh, d, flat: false, parallel: parallel).ms;
                } else {
                    cB[r] = RunOneMeshOffset(mesh, d, flat: false, parallel: parallel).ms;
                    cA[r] = RunOneMeshOffset(mesh, d, flat: false, parallel: parallel).ms;
                }
            }
            double mOld = Median(tOld), mNew = Median(tNew);
            double pct = 100.0 * (mNew - mOld) / mOld;
            double cpct = 100.0 * (Median(cB) - Median(cA)) / Median(cA);
            moPcts.Add(pct);
            moCtrl.Add(cpct);
            Console.WriteLine(string.Format(Inv,
                "| {0} | {1} | {2} | {3} | {4} | {5:F1} | {6:F1} | {7:+0.0;-0.0}% | {8:+0.0;-0.0}% | ok |",
                id, mesh.TriangleCount, wOld.status, wOld.thinBounds ? "yes" : "no",
                wOld.result?.TriangleCount ?? 0, mOld, mNew, pct, cpct));
            Console.Out.Flush();
        }
        Console.WriteLine(string.Format(Inv,
            "MeshOffset MEDIAN: delta={0:+0.0;-0.0}% (min={1:+0.0;-0.0}%, max={2:+0.0;-0.0}%), control OLD-vs-OLD median={3:+0.0;-0.0}%",
            Median(moPcts.ToArray()), moPcts.Min(), moPcts.Max(), Median(moCtrl.ToArray())));
        return 0;
    }

    static int RunUsersRemesh(string dataDir, int rounds, List<int> indices, Remesher.TargetProjectionMode projMode)
    {
        var models = LoadSelection(dataDir);
        Console.WriteLine($"# Step 4b Real User: Remesher + MeshProjectionTarget whole run (mode={projMode}, models [{string.Join(",", indices)}], rounds={rounds})");
        Console.WriteLine("| model | tris | passes | out tris | old ms | new ms | delta% | ctrl old-vs-old% | bit-equal |");
        Console.WriteLine("|---|---:|---:|---:|---:|---:|---:|---:|---|");
        Console.Out.Flush();

        var rmPcts = new List<double>();
        var rmCtrl = new List<double>();

        foreach (int mi in indices) {
            var (id, path, _) = models[mi];
            DMesh3 mesh = StandardMeshReader.ReadMesh(path);
            double meanEdge = EstimateMeanEdge(mesh);
            int passes = mesh.TriangleCount <= 25000 ? 10 : mesh.TriangleCount <= 100000 ? 5 : 2;

            // Warm-up + bit-identity verification
            var wOld = RunOneRemeshProjection(mesh, meanEdge, passes, flat: false, projMode: projMode);
            var wNew = RunOneRemeshProjection(mesh, meanEdge, passes, flat: true, projMode: projMode);
            string diff = MeshBitDiff(wOld.result, wNew.result);
            if (diff != "")
                throw new InvalidOperationException($"Remesher bit mismatch on {id}: {diff}");

            double[] tOld = new double[rounds], tNew = new double[rounds];
            for (int r = 0; r < rounds; ++r) {
                if ((r & 1) == 0) {
                    tOld[r] = RunOneRemeshProjection(mesh, meanEdge, passes, flat: false, projMode: projMode).ms;
                    tNew[r] = RunOneRemeshProjection(mesh, meanEdge, passes, flat: true, projMode: projMode).ms;
                } else {
                    tNew[r] = RunOneRemeshProjection(mesh, meanEdge, passes, flat: true, projMode: projMode).ms;
                    tOld[r] = RunOneRemeshProjection(mesh, meanEdge, passes, flat: false, projMode: projMode).ms;
                }
            }
            double[] cA = new double[rounds], cB = new double[rounds];
            for (int r = 0; r < rounds; ++r) {
                if ((r & 1) == 0) {
                    cA[r] = RunOneRemeshProjection(mesh, meanEdge, passes, flat: false, projMode: projMode).ms;
                    cB[r] = RunOneRemeshProjection(mesh, meanEdge, passes, flat: false, projMode: projMode).ms;
                } else {
                    cB[r] = RunOneRemeshProjection(mesh, meanEdge, passes, flat: false, projMode: projMode).ms;
                    cA[r] = RunOneRemeshProjection(mesh, meanEdge, passes, flat: false, projMode: projMode).ms;
                }
            }
            double mOld = Median(tOld), mNew = Median(tNew);
            double pct = 100.0 * (mNew - mOld) / mOld;
            double cpct = 100.0 * (Median(cB) - Median(cA)) / Median(cA);
            rmPcts.Add(pct);
            rmCtrl.Add(cpct);
            Console.WriteLine(string.Format(Inv,
                "| {0} | {1} | {2} | {3} | {4:F1} | {5:F1} | {6:+0.0;-0.0}% | {7:+0.0;-0.0}% | ok |",
                id, mesh.TriangleCount, passes, wOld.result.TriangleCount, mOld, mNew, pct, cpct));
            Console.Out.Flush();
        }
        Console.WriteLine(string.Format(Inv,
            "Remesher projection ({4}) MEDIAN: delta={0:+0.0;-0.0}% (min={1:+0.0;-0.0}%, max={2:+0.0;-0.0}%), control OLD-vs-OLD median={3:+0.0;-0.0}%",
            Median(rmPcts.ToArray()), rmPcts.Min(), rmPcts.Max(), Median(rmCtrl.ToArray()), projMode));
        return 0;
    }

    static int RunLazyShort(string dataDir, int rounds)
    {
        int halfCores = Math.Max(1, Environment.ProcessorCount / 2);
        var models = LoadSelection(dataDir);
        int[] shortCounts = { 1, 10, 50, 200 };
        Console.WriteLine($"# Item 1 Benchmark: Lazy Build Threshold on Short Runs & Concurrent Crossover ({models.Count} Thingi10K models, rounds={rounds})");
        Console.WriteLine("## Part A: Very Short Runs (fresh tree per round, query-only time, 0 flat bytes expected)");
        Console.WriteLine("| model | tris | thresh | Q=1 old->new (us) | Q=10 old->new (us) | Q=50 old->new (us) | Q=200 old->new (us) | Q=200 delta | Q=200 ctrl | flat B |");
        Console.WriteLine("|---|---:|---:|---|---|---|---|---:|---:|---:|");
        Console.Out.Flush();

        var q200Deltas = new List<double>();
        var q200Ctrls = new List<double>();
        var crossRows = new List<string>();
        var crossDeltas = new List<double>();
        var crossCtrls = new List<double>();
        long sink = 0;

        for (int mi = 0; mi < models.Count; ++mi) {
            var (id, path, _) = models[mi];
            DMesh3 mesh = StandardMeshReader.ReadMesh(path);
            var refTree = new DMeshAABBTree3(mesh, true);
            int thresh = DMeshAABBTree3.FlatNearestThreshold(mesh.TriangleCount);
            int crossQ = Math.Max(40000, thresh * 5);
            var (qNear, _, _) = GenerateQueries(mesh, refTree, crossQ, 20261227 + mi * 17);

            // Warm-up JIT
            for (int w = 0; w < 200; ++w)
                sink ^= refTree.FindNearestTriangle(qNear[w], out _);

            string[] cellStr = new string[shortCounts.Length];
            double q200Pct = 0, q200Ctrl = 0;
            long maxFlatBytes = 0;

            for (int ci = 0; ci < shortCounts.Length; ++ci) {
                int qN = shortCounts[ci];
                double[] tOld = new double[rounds], tNew = new double[rounds];
                double[] cA = new double[rounds], cB = new double[rounds];
                for (int r = 0; r < rounds; ++r) {
                    long hA, hB;
                    if ((r & 1) == 0) {
                        var a = new DMeshAABBTree3(mesh, true) { UseFlatNearest = false };
                        tOld[r] = RunQueryBatchSubset(a, qNear, qN, out hA);
                        var b = new DMeshAABBTree3(mesh, true) { UseFlatNearest = true };
                        tNew[r] = RunQueryBatchSubset(b, qNear, qN, out hB);
                        if (b.FlatNearestMemoryBytes > maxFlatBytes) maxFlatBytes = b.FlatNearestMemoryBytes;
                    } else {
                        var b = new DMeshAABBTree3(mesh, true) { UseFlatNearest = true };
                        tNew[r] = RunQueryBatchSubset(b, qNear, qN, out hB);
                        if (b.FlatNearestMemoryBytes > maxFlatBytes) maxFlatBytes = b.FlatNearestMemoryBytes;
                        var a = new DMeshAABBTree3(mesh, true) { UseFlatNearest = false };
                        tOld[r] = RunQueryBatchSubset(a, qNear, qN, out hA);
                    }
                    if (hA != hB) throw new InvalidOperationException($"Short-run mismatch on {id} Q={qN}");
                    sink ^= hA;

                    if (qN == 200) {
                        if ((r & 1) == 0) {
                            var ca = new DMeshAABBTree3(mesh, true) { UseFlatNearest = false };
                            cA[r] = RunQueryBatchSubset(ca, qNear, qN, out _);
                            var cb = new DMeshAABBTree3(mesh, true) { UseFlatNearest = false };
                            cB[r] = RunQueryBatchSubset(cb, qNear, qN, out _);
                        } else {
                            var cb = new DMeshAABBTree3(mesh, true) { UseFlatNearest = false };
                            cB[r] = RunQueryBatchSubset(cb, qNear, qN, out _);
                            var ca = new DMeshAABBTree3(mesh, true) { UseFlatNearest = false };
                            cA[r] = RunQueryBatchSubset(ca, qNear, qN, out _);
                        }
                    }
                }
                double mOldUs = Median(tOld) * 1000.0;
                double mNewUs = Median(tNew) * 1000.0;
                cellStr[ci] = string.Format(Inv, "{0:F0}->{1:F0}", mOldUs, mNewUs);
                if (qN == 200) {
                    q200Pct = 100.0 * (mNewUs - mOldUs) / mOldUs;
                    q200Ctrl = 100.0 * (Median(cB) - Median(cA)) / Median(cA);
                    q200Deltas.Add(q200Pct);
                    q200Ctrls.Add(q200Ctrl);
                }
            }

            Console.WriteLine(string.Format(Inv,
                "| {0} | {1} | {2} | {3} | {4} | {5} | {6} | {7:+0.0;-0.0}% | {8:+0.0;-0.0}% | {9} |",
                id, mesh.TriangleCount, thresh, cellStr[0], cellStr[1], cellStr[2], cellStr[3], q200Pct, q200Ctrl, maxFlatBytes));
            Console.Out.Flush();

            // Part B: Natural lazy trigger under multi-threaded load (fresh tree -> crossQ queries on halfCores threads)
            double[] mtOld = new double[rounds], mtNew = new double[rounds];
            double[] mtCA = new double[rounds], mtCB = new double[rounds];
            int maxBuilds = 0;
            for (int r = 0; r < rounds; ++r) {
                long hA, hB;
                if ((r & 1) == 0) {
                    var a = new DMeshAABBTree3(mesh, true) { UseFlatNearest = false };
                    mtOld[r] = RunQueryBatch(a, qNear, halfCores, out hA);
                    var b = new DMeshAABBTree3(mesh, true) { UseFlatNearest = true };
                    mtNew[r] = RunQueryBatch(b, qNear, halfCores, out hB);
                    if (b.FlatNearestBuildCount != 1)
                        throw new InvalidOperationException($"Expected exactly 1 flat build on {id}, got {b.FlatNearestBuildCount}");
                    maxBuilds = Math.Max(maxBuilds, b.FlatNearestBuildCount);
                } else {
                    var b = new DMeshAABBTree3(mesh, true) { UseFlatNearest = true };
                    mtNew[r] = RunQueryBatch(b, qNear, halfCores, out hB);
                    if (b.FlatNearestBuildCount != 1)
                        throw new InvalidOperationException($"Expected exactly 1 flat build on {id}, got {b.FlatNearestBuildCount}");
                    maxBuilds = Math.Max(maxBuilds, b.FlatNearestBuildCount);
                    var a = new DMeshAABBTree3(mesh, true) { UseFlatNearest = false };
                    mtOld[r] = RunQueryBatch(a, qNear, halfCores, out hA);
                }
                if (hA != hB) throw new InvalidOperationException($"MT lazy mismatch on {id}");
                sink ^= hA;

                if ((r & 1) == 0) {
                    var ca = new DMeshAABBTree3(mesh, true) { UseFlatNearest = false };
                    mtCA[r] = RunQueryBatch(ca, qNear, halfCores, out _);
                    var cb = new DMeshAABBTree3(mesh, true) { UseFlatNearest = false };
                    mtCB[r] = RunQueryBatch(cb, qNear, halfCores, out _);
                } else {
                    var cb = new DMeshAABBTree3(mesh, true) { UseFlatNearest = false };
                    mtCB[r] = RunQueryBatch(cb, qNear, halfCores, out _);
                    var ca = new DMeshAABBTree3(mesh, true) { UseFlatNearest = false };
                    mtCA[r] = RunQueryBatch(ca, qNear, halfCores, out _);
                }
            }
            double mOldMt = Median(mtOld), mNewMt = Median(mtNew);
            double pctMt = 100.0 * (mNewMt - mOldMt) / mOldMt;
            double ctrlMt = 100.0 * (Median(mtCB) - Median(mtCA)) / Median(mtCA);
            crossDeltas.Add(pctMt);
            crossCtrls.Add(ctrlMt);
            crossRows.Add(string.Format(Inv,
                "| {0} | {1} | {2} | {3} | {4:F1} -> {5:F1} ms | {6:+0.0;-0.0}% | {7:+0.0;-0.0}% | {8} | ok |",
                id, mesh.TriangleCount, thresh, crossQ, mOldMt, mNewMt, pctMt, ctrlMt, maxBuilds));
        }

        Console.WriteLine(string.Format(Inv,
            "Part A (Q=200 fresh tree) MEDIAN: delta={0:+0.0;-0.0}% (min={1:+0.0;-0.0}%, max={2:+0.0;-0.0}%), control={3:+0.0;-0.0}%",
            Median(q200Deltas.ToArray()), q200Deltas.Min(), q200Deltas.Max(), Median(q200Ctrls.ToArray())));
        Console.WriteLine();
        Console.WriteLine($"## Part B: Multi-threaded Lazy Trigger ({halfCores}T, fresh tree -> Q queries incl. lazy flat build)");
        Console.WriteLine("| model | tris | thresh | Q | old -> new (incl. lazy build) | delta | ctrl | builds | bit-equal |");
        Console.WriteLine("|---|---:|---:|---:|---|---:|---:|---:|---|");
        foreach (string row in crossRows) Console.WriteLine(row);
        Console.WriteLine(string.Format(Inv,
            "Part B ({0}T lazy crossover) MEDIAN: delta={1:+0.0;-0.0}% (min={2:+0.0;-0.0}%, max={3:+0.0;-0.0}%), control={4:+0.0;-0.0}% (sink={5})",
            halfCores, Median(crossDeltas.ToArray()), crossDeltas.Min(), crossDeltas.Max(), Median(crossCtrls.ToArray()), sink));
        return 0;
    }

    static double RunQueryBatchSubset(DMeshAABBTree3 tree, Vector3d[] qs, int count, out long hash)
    {
        var sw = Stopwatch.StartNew();
        long h = 0;
        for (int i = 0; i < count; ++i) {
            int tid = tree.FindNearestTriangle(qs[i], out double dsq);
            h ^= ((long)tid * 1000003L) ^ BitConverter.DoubleToInt64Bits(dsq);
        }
        sw.Stop();
        hash = h;
        return sw.Elapsed.TotalMilliseconds;
    }

    static int Main(string[] args)
    {
        if (args.Length == 0) {
            Console.Error.WriteLine("Usage: FlatNearestBenchmark [real-data [qCount] [rounds] [--no-offset]] <data-dir> | <profile|bench|lazy-short|worst-case|users-offset|users-remesh|users-remesh-inline> <thingi-dir> ...");
            return 2;
        }

        if (args[0] == "child")
            return RunUsersAllChild(args[1], args[2] == "on", args[3]);
        // real-data-run.yml (kind: bench) passes: dotnet run -- <extra args...> <data folder>
        if (args[0] == "users-all")
            return RunUsersAll(args[args.Length - 1], 3);
        bool isLegacySubcommand = args[0] == "profile" || args[0] == "bench" || args[0] == "lazy-short"
            || args[0] == "worst-case" || args[0] == "users-offset"
            || args[0] == "users-remesh" || args[0] == "users-remesh-inline";
        if (!isLegacySubcommand && (args[0] == "real-data" || args[0] == "real-data-bare" || Directory.Exists(args[args.Length - 1]))) {
            string rdDir = args[args.Length - 1];
            int rdQ = 2000;
            int rdRounds = 5;
            bool rdOffset = args[0] != "real-data-bare";
            int startIdx = (args[0] == "real-data" || args[0] == "real-data-bare") ? 1 : 0;
            int posInt = 0;
            for (int i = startIdx; i < args.Length - 1; ++i) {
                string a = args[i];
                if (a == "--no-offset" || a == "no-offset")
                    rdOffset = false;
                else if (a.StartsWith("--queries=", StringComparison.Ordinal))
                    rdQ = int.Parse(a.Substring("--queries=".Length), Inv);
                else if (a.StartsWith("--rounds=", StringComparison.Ordinal))
                    rdRounds = int.Parse(a.Substring("--rounds=".Length), Inv);
                else if (int.TryParse(a, NumberStyles.Integer, Inv, out int val)) {
                    if (posInt == 0) rdQ = val;
                    else if (posInt == 1) rdRounds = val;
                    posInt++;
                }
            }
            return RunRealData(rdDir, rdQ, rdRounds, rdOffset);
        }

        if (args.Length < 2) {
            Console.Error.WriteLine("Usage: FlatNearestBenchmark [real-data [qCount] [rounds] [--no-offset]] <data-dir> | <profile|bench|lazy-short|worst-case|users-offset|users-remesh|users-remesh-inline> <thingi-dir> ...");
            return 2;
        }
        string mode = args[0];
        string dataDir = args[1];
        int qCount = args.Length > 2 ? int.Parse(args[2], Inv) : 4000;
        int rounds = args.Length > 3 ? int.Parse(args[3], Inv) : 5;

        if (mode == "profile")
            return RunProfile(dataDir, qCount, rounds);
        if (mode == "bench")
            return RunBench(dataDir, qCount, rounds);
        if (mode == "lazy-short")
            return RunLazyShort(dataDir, rounds);
        if (mode == "worst-case")
            return RunWorstCase(dataDir, qCount, rounds);
        if (mode == "users-offset") {
            var models = LoadSelection(dataDir);
            double relD = args.Length > 4 ? double.Parse(args[4], Inv) : 0.05;
            bool par = args.Length > 5 && args[5] == "parallel";
            List<int> indices;
            if (args.Length > 6 && args[6].Contains(','))
                indices = ParseIndices(args[6], models.Count);
            else {
                int fromIdx = args.Length > 6 ? int.Parse(args[6], Inv) : 0;
                int toIdx = args.Length > 7 ? int.Parse(args[7], Inv) : models.Count;
                indices = Enumerable.Range(fromIdx, Math.Max(0, Math.Min(models.Count, toIdx) - fromIdx)).ToList();
            }
            return RunUsersOffset(dataDir, rounds, relD, par, indices);
        }
        if (mode == "users-remesh" || mode == "users-remesh-inline") {
            var models = LoadSelection(dataDir);
            var projMode = mode == "users-remesh-inline"
                ? Remesher.TargetProjectionMode.Inline
                : Remesher.TargetProjectionMode.AfterRefinement;
            List<int> indices;
            if (args.Length > 4 && args[4].Contains(','))
                indices = ParseIndices(args[4], models.Count);
            else {
                int fromIdx = args.Length > 4 ? int.Parse(args[4], Inv) : 0;
                int toIdx = args.Length > 5 ? int.Parse(args[5], Inv) : models.Count;
                indices = Enumerable.Range(fromIdx, Math.Max(0, Math.Min(models.Count, toIdx) - fromIdx)).ToList();
            }
            return RunUsersRemesh(dataDir, rounds, indices, projMode);
        }

        Console.Error.WriteLine($"Unknown mode: {mode}");
        return 2;
    }
}
