// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
// Shared benchmark & profiling worker compiled identically against:
//   - Baseline (unmodified core/DVector.cs: List<T[]>)
//   - Prototype 1 (DVector_BlockArray.cs: T[][])
//   - Prototype 2 (DVector_SingleArray.cs: single T[])
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Security.Cryptography;
using System.Text;
using System.Threading;
using g3;
using gs;

public static class WorkerEntry
{
    static readonly CultureInfo Inv = CultureInfo.InvariantCulture;

    public static int Main(string[] args)
    {
        if (args.Length < 1) {
            Console.Error.WriteLine("Usage: Worker <edgecheck|run|profile-child|rss-child> ...");
            return 2;
        }
        string cmd = args[0];
        if (cmd == "edgecheck") {
            Console.WriteLine(RunEdgeCheck());
            return 0;
        }
        if (cmd == "profile-child") {
            // args: profile-child <feature> <meshPath> <minMs> <readyFile> <goFile> <doneFile> <stopFile>
            string feature = args[1];
            string meshPath = args[2];
            double minMs = double.Parse(args[3], Inv);
            string readyFile = args[4];
            string goFile = args[5];
            string doneFile = args[6];
            string stopFile = args[7];
            return RunProfileChild(feature, meshPath, minMs, readyFile, goFile, doneFile, stopFile);
        }
        if (cmd == "rss-child") {
            // args: rss-child <feature> <meshPath>
            string feature = args[1];
            string meshPath = args[2];
            return RunRssChild(feature, meshPath);
        }
        Console.Error.WriteLine($"Unknown cmd: {cmd}");
        return 2;
    }

    // ---- Deterministic input builders (identical across Baseline / Blocks / Single) ----

    static DMesh3 LoadMesh(string path)
    {
        DMesh3 m = StandardMeshReader.ReadMesh(path);
        if (m == null || m.TriangleCount == 0)
            throw new InvalidOperationException($"Failed to load mesh: {path}");
        return m;
    }

    static DMesh3 MakeDamagedCopy(DMesh3 src)
    {
        DMesh3 m = new DMesh3(src);
        int[] tids = m.TriangleIndices().ToArray();
        if (tids.Length < 40)
            return m;
        int start = tids.Length / 2;
        int removed = 0;
        for (int k = 0; k < tids.Length && removed < 8; ++k) {
            int tid = tids[(start + k * 7) % tids.Length];
            if (m.IsTriangle(tid)) {
                m.RemoveTriangle(tid, bPreserveManifold: false);
                removed++;
            }
        }
        int flipped = 0;
        for (int k = 0; k < tids.Length && flipped < 4; ++k) {
            int tid = tids[(start + 131 + k * 19) % tids.Length];
            if (m.IsTriangle(tid)) {
                Index3i t = m.GetTriangle(tid);
                m.RemoveTriangle(tid, bPreserveManifold: false);
                m.AppendTriangle(t.a, t.c, t.b);
                flipped++;
            }
        }
        return m;
    }

    static DMesh3 MakeBooleanCutter(DMesh3 src)
    {
        AxisAlignedBox3d box = src.CachedBounds;
        Vector3d ext = box.Extents * 0.55;
        // Avoid degenerate zero-extent axis on flat models
        double minExt = Math.Max(1e-4, box.DiagonalLength * 0.05);
        ext = new Vector3d(Math.Max(ext.x, minExt), Math.Max(ext.y, minExt), Math.Max(ext.z, minExt));
        Vector3d center = box.Center + new Vector3d(box.Extents.x * 0.18, box.Extents.y * 0.11, -box.Extents.z * 0.09);
        Matrix3d rot = Matrix3d.AxisAngleD(new Vector3d(0.41, 0.77, 0.49).Normalized, 19.5);
        DMesh3 cutter = new GridBox3Generator {
            Box = new Box3d(Vector3d.Zero, ext),
            EdgeVertices = 12,
            NoSharedVertices = false,
        }.Generate().MakeDMesh();
        foreach (int vid in cutter.VertexIndices())
            cutter.SetVertex(vid, center + rot * cutter.GetVertex(vid));
        return cutter;
    }

    static double ComputeMeanEdgeLength(DMesh3 m)
    {
        double sum = 0;
        int count = 0;
        foreach (int eid in m.EdgeIndices()) {
            Index2i ev = m.GetEdgeV(eid);
            sum += m.GetVertex(ev.a).Distance(m.GetVertex(ev.b));
            count++;
        }
        return count > 0 ? sum / count : 1.0;
    }

    // ---- Exact bit-for-bit mesh SHA-256 digest ----

    static void UpdateInt(IncrementalHash h, int v)
    {
        Span<byte> b = stackalloc byte[4];
        BitConverter.TryWriteBytes(b, v);
        h.AppendData(b);
    }

    static void UpdateDouble(IncrementalHash h, double v)
    {
        Span<byte> b = stackalloc byte[8];
        BitConverter.TryWriteBytes(b, BitConverter.DoubleToInt64Bits(v));
        h.AppendData(b);
    }

    static string MeshDigest(DMesh3 m, string prefix)
    {
        using var h = IncrementalHash.CreateHash(HashAlgorithmName.SHA256);
        byte[] pbytes = Encoding.UTF8.GetBytes(prefix);
        h.AppendData(pbytes);
        if (m == null) {
            UpdateInt(h, -1);
            return Convert.ToHexString(h.GetHashAndReset())[..16];
        }
        UpdateInt(h, m.VertexCount);
        UpdateInt(h, m.TriangleCount);
        UpdateInt(h, m.MaxVertexID);
        UpdateInt(h, m.MaxTriangleID);
        foreach (int vid in m.VertexIndices()) {
            UpdateInt(h, vid);
            Vector3d v = m.GetVertex(vid);
            UpdateDouble(h, v.x);
            UpdateDouble(h, v.y);
            UpdateDouble(h, v.z);
        }
        foreach (int tid in m.TriangleIndices()) {
            UpdateInt(h, tid);
            Index3i t = m.GetTriangle(tid);
            UpdateInt(h, t.a);
            UpdateInt(h, t.b);
            UpdateInt(h, t.c);
        }
        return Convert.ToHexString(h.GetHashAndReset())[..16];
    }

    // ---- Prepared workload holder (so pre-loading STL is outside timing) ----

    sealed class PreparedCase
    {
        public string Feature;
        public DMesh3 Source;
        public DMesh3 Damaged;
        public DMesh3 Cutter;
        public double MeanEdge;
        public double OffsetDist;
        public double[] RawVerts;
        public int[] RawTris;
        public int RawVCount;
        public int RawTCount;
    }

    static readonly Dictionary<string, PreparedCase> Cache = new Dictionary<string, PreparedCase>();

    static PreparedCase GetPrepared(string feature, string meshPath)
    {
        string key = feature + "|" + meshPath;
        if (Cache.TryGetValue(key, out PreparedCase pc))
            return pc;

        DMesh3 src = LoadMesh(meshPath);
        pc = new PreparedCase {
            Feature = feature,
            Source = src,
        };
        if (feature == "repair") {
            pc.Damaged = MakeDamagedCopy(src);
        } else if (feature == "boolean") {
            pc.Cutter = MakeBooleanCutter(src);
        } else if (feature == "offset") {
            pc.OffsetDist = 0.05 * src.CachedBounds.DiagonalLength;
        } else if (feature == "remesh") {
            pc.MeanEdge = ComputeMeanEdgeLength(src);
        } else if (feature == "meshbuild") {
            // Extract dense raw vertex/triangle buffers for pure DMesh3 build timing
            var vmap = new Dictionary<int, int>(src.VertexCount);
            pc.RawVerts = new double[src.VertexCount * 3];
            int vi = 0;
            foreach (int vid in src.VertexIndices()) {
                vmap[vid] = vi;
                Vector3d p = src.GetVertex(vid);
                pc.RawVerts[3 * vi] = p.x;
                pc.RawVerts[3 * vi + 1] = p.y;
                pc.RawVerts[3 * vi + 2] = p.z;
                vi++;
            }
            pc.RawVCount = vi;
            pc.RawTris = new int[src.TriangleCount * 3];
            int ti = 0;
            foreach (int tid in src.TriangleIndices()) {
                Index3i t = src.GetTriangle(tid);
                pc.RawTris[3 * ti] = vmap[t.a];
                pc.RawTris[3 * ti + 1] = vmap[t.b];
                pc.RawTris[3 * ti + 2] = vmap[t.c];
                ti++;
            }
            pc.RawTCount = ti;
        }
        Cache[key] = pc;
        return pc;
    }

    static (string digest, string status, long workMetric) ExecuteOnce(PreparedCase pc, bool computeDigest = true)
    {
        switch (pc.Feature) {
            case "repair": {
                DMesh3 work = new DMesh3(pc.Damaged);
                var rr = new MeshRobustRepair(work);
                bool ok = rr.Apply();
                string st = $"{ok}:{rr.ResultReason}";
                return (computeDigest ? MeshDigest(work, st) : "", st, work.TriangleCount);
            }
            case "boolean": {
                DMesh3 a = new DMesh3(pc.Source);
                DMesh3 b = new DMesh3(pc.Cutter);
                var pipe = new SolidBooleanPipeline(a, b, ExactMeshBoolean.Operations.Difference);
                bool ok = pipe.Compute();
                string st = $"{ok}:{pipe.Status}";
                return (computeDigest ? MeshDigest(pipe.Result, st) : "", st, pipe.Result?.TriangleCount ?? 0);
            }
            case "offset": {
                DMesh3 work = new DMesh3(pc.Source);
                var off = new MeshOffset(work, pc.OffsetDist) { UseParallel = true };
                off.Compute();
                string st = off.ResultStatus.ToString();
                return (computeDigest ? MeshDigest(off.Result, st) : "", st, off.Result?.TriangleCount ?? 0);
            }
            case "remesh": {
                DMesh3 work = new DMesh3(pc.Source);
                DMesh3 projCopy = new DMesh3(pc.Source);
                var r = new Remesher(work);
                r.SetTargetEdgeLength(pc.MeanEdge);
                r.SetProjectionTarget(MeshProjectionTarget.Auto(projCopy));
                for (int p = 0; p < 5; ++p)
                    r.BasicRemeshPass();
                string st = $"T={work.TriangleCount}";
                return (computeDigest ? MeshDigest(work, st) : "", st, work.TriangleCount);
            }
            case "reduce": {
                DMesh3 work = new DMesh3(pc.Source);
                int target = Math.Max(100, work.TriangleCount / 2);
                var red = new Reducer(work);
                red.ReduceToTriangleCount(target);
                string st = $"T={work.TriangleCount}";
                return (computeDigest ? MeshDigest(work, st) : "", st, work.TriangleCount);
            }
            case "meshbuild": {
                // 1) Build from scratch via AppendVertex + AppendTriangle
                var built = new DMesh3();
                double[] rv = pc.RawVerts;
                for (int i = 0; i < pc.RawVCount; ++i)
                    built.AppendVertex(new Vector3d(rv[3 * i], rv[3 * i + 1], rv[3 * i + 2]));
                int[] rt = pc.RawTris;
                for (int i = 0; i < pc.RawTCount; ++i)
                    built.AppendTriangle(rt[3 * i], rt[3 * i + 1], rt[3 * i + 2]);
                // 2) Full copy + CompactCopy
                var copy = new DMesh3(built);
                var compact = new DMesh3(copy, bCompact: true);
                string st = $"V={compact.VertexCount},T={compact.TriangleCount}";
                return (computeDigest ? MeshDigest(compact, st) : "", st, compact.TriangleCount);
            }
            default:
                throw new ArgumentException($"Unknown feature: {pc.Feature}");
        }
    }

    // ---- Reflection API for in-process AssemblyLoadContext interleaved timing ----

    public static void ClearCache() => Cache.Clear();

    public static void Prepare(string feature, string meshPath)
    {
        GetPrepared(feature, meshPath);
    }

    // Returns: "elapsedMs|allocBytes|gcPauseMs|g0|g1|g2|digest|status|tris"
    public static string RunTimedOnce(string feature, string meshPath)
    {
        PreparedCase pc = GetPrepared(feature, meshPath);
        long allocBefore = GC.GetTotalAllocatedBytes(true);
        TimeSpan pauseBefore = GC.GetTotalPauseDuration();
        int g0b = GC.CollectionCount(0), g1b = GC.CollectionCount(1), g2b = GC.CollectionCount(2);

        var sw = Stopwatch.StartNew();
        var (digest, status, metric) = ExecuteOnce(pc);
        sw.Stop();

        long allocDelta = GC.GetTotalAllocatedBytes(true) - allocBefore;
        double pauseMs = (GC.GetTotalPauseDuration() - pauseBefore).TotalMilliseconds;
        int g0 = GC.CollectionCount(0) - g0b;
        int g1 = GC.CollectionCount(1) - g1b;
        int g2 = GC.CollectionCount(2) - g2b;
        return string.Format(Inv, "{0:F6}|{1}|{2:F6}|{3}|{4}|{5}|{6}|{7}|{8}",
            sw.Elapsed.TotalMilliseconds, allocDelta, pauseMs, g0, g1, g2, digest, status, metric);
    }

    // Separate fine-grained mesh-build breakdown: AppendBuild ms | Copy ms | CompactCopy ms | digest
    public static string RunMeshBuildBreakdown(string meshPath)
    {
        PreparedCase pc = GetPrepared("meshbuild", meshPath);
        long allocBefore = GC.GetTotalAllocatedBytes(true);
        var sw1 = Stopwatch.StartNew();
        var built = new DMesh3();
        double[] rv = pc.RawVerts;
        for (int i = 0; i < pc.RawVCount; ++i)
            built.AppendVertex(new Vector3d(rv[3 * i], rv[3 * i + 1], rv[3 * i + 2]));
        int[] rt = pc.RawTris;
        for (int i = 0; i < pc.RawTCount; ++i)
            built.AppendTriangle(rt[3 * i], rt[3 * i + 1], rt[3 * i + 2]);
        sw1.Stop();

        var sw2 = Stopwatch.StartNew();
        var copy = new DMesh3(built);
        sw2.Stop();

        var sw3 = Stopwatch.StartNew();
        var compact = new DMesh3(copy, bCompact: true);
        sw3.Stop();

        long allocDelta = GC.GetTotalAllocatedBytes(true) - allocBefore;
        string digest = MeshDigest(compact, $"V={compact.VertexCount},T={compact.TriangleCount}");
        return string.Format(Inv, "{0:F6}|{1:F6}|{2:F6}|{3}|{4}",
            sw1.Elapsed.TotalMilliseconds, sw2.Elapsed.TotalMilliseconds, sw3.Elapsed.TotalMilliseconds, allocDelta, digest);
    }

    // ---- Edge-case & API parity verification (DVector + DMeshAABBTree3 edge cases) ----

    public static string RunEdgeCheck()
    {
        using var h = IncrementalHash.CreateHash(HashAlgorithmName.SHA256);

        // 1. DVector edge cases: resize across 2048 boundary, pop_back across boundary, insertAt, copy, Fill, Apply, FastGetBuffer, gSerialization
        var dv = new DVector<double>();
        for (int i = 0; i < 4097; ++i)
            dv.Add(i * 0.25);
        dv.pop_back(); // back to 4096 (exact multiple of 2048)
        UpdateDouble(h, dv.back);
        dv.pop_back(); // 4095
        UpdateDouble(h, dv.back);
        dv.insertAt(99.5, 5000);
        UpdateInt(h, dv.Length);
        UpdateDouble(h, dv[5000]);
        UpdateDouble(h, dv[4500]); // zero-initialized gap
        dv.resize(100);
        UpdateInt(h, dv.Length);
        for (int i = 0; i < dv.Length; ++i)
            UpdateDouble(h, dv[i]);
        dv.resize(2500);
        UpdateDouble(h, dv[2400]); // zeroed after growth beyond previous block
        for (int i = 100; i < 2048; ++i)
            dv[i] = i * 0.5;
        var dvCopy = new DVector<double>(dv);
        dvCopy.ApplyReplace((v, idx) => v + idx * 0.125);
        foreach (double x in dvCopy)
            UpdateDouble(h, x);
        byte[] rawBytes = dvCopy.GetBytes();
        h.AppendData(rawBytes);

        // gSerialization roundtrip (exercises BlockCount + BlockIterator)
        using (var ms = new MemoryStream()) {
            using (var bw = new BinaryWriter(ms, Encoding.UTF8, leaveOpen: true))
                gSerialization.Store(dvCopy, bw);
            ms.Position = 0;
            var dvRestored = new DVector<double>();
            using (var br = new BinaryReader(ms, Encoding.UTF8, leaveOpen: true))
                gSerialization.Restore(dvRestored, br);
            UpdateInt(h, dvRestored.Length);
            for (int i = 0; i < dvRestored.Length; ++i)
                UpdateDouble(h, dvRestored[i]);
        }

        // RefCountVector.trim across multiple blocks (exercises BlockCount + RawBlock)
        var rcv = new RefCountVector();
        for (int i = 0; i < 5000; ++i)
            rcv.allocate();
        for (int i = 0; i < 5000; i += 7)
            rcv.decrement(i);
        rcv.trim(4500);
        UpdateInt(h, rcv.count);
        UpdateInt(h, rcv.max_index);
        foreach (int idx in rcv)
            UpdateInt(h, idx);

        // 2. DMeshAABBTree3 edge cases: TriangleFilterF, exact ties, degenerate triangles, empty mesh, modified mesh after Build()
        var empty = new DMesh3();
        var emptyTree = new DMeshAABBTree3(empty, true);
        UpdateInt(h, emptyTree.FindNearestTriangle(Vector3d.Zero, out double dEmpty));
        UpdateDouble(h, dEmpty);

        var cube = new DMesh3();
        int v0 = cube.AppendVertex(new Vector3d(-1, -1, -1));
        int v1 = cube.AppendVertex(new Vector3d(1, -1, -1));
        int v2 = cube.AppendVertex(new Vector3d(1, 1, -1));
        int v3 = cube.AppendVertex(new Vector3d(-1, 1, -1));
        int v4 = cube.AppendVertex(new Vector3d(-1, -1, 1));
        int v5 = cube.AppendVertex(new Vector3d(1, -1, 1));
        int v6 = cube.AppendVertex(new Vector3d(1, 1, 1));
        int v7 = cube.AppendVertex(new Vector3d(-1, 1, 1));
        cube.AppendTriangle(v0, v2, v1); cube.AppendTriangle(v0, v3, v2);
        cube.AppendTriangle(v4, v5, v6); cube.AppendTriangle(v4, v6, v7);
        cube.AppendTriangle(v0, v1, v5); cube.AppendTriangle(v0, v5, v4);
        cube.AppendTriangle(v2, v3, v7); cube.AppendTriangle(v2, v7, v6);
        cube.AppendTriangle(v0, v4, v7); cube.AppendTriangle(v0, v7, v3);
        cube.AppendTriangle(v1, v2, v6); cube.AppendTriangle(v1, v6, v5);
        // Collinear + point-degenerate triangles
        int c0 = cube.AppendVertex(new Vector3d(0, 0, 0));
        int c1 = cube.AppendVertex(new Vector3d(0.5, 0, 0));
        int c2 = cube.AppendVertex(new Vector3d(1.0, 0, 0));
        cube.AppendTriangle(c0, c1, c2);
        int p0 = cube.AppendVertex(new Vector3d(0, 2, 0));
        int p1 = cube.AppendVertex(new Vector3d(0, 2, 0));
        int p2 = cube.AppendVertex(new Vector3d(0, 2, 0));
        cube.AppendTriangle(p0, p1, p2);

        var tree = new DMeshAABBTree3(cube, true);
        Vector3d[] probes = {
            Vector3d.Zero, new Vector3d(1, 0, 0), new Vector3d(0, 2, 0),
            new Vector3d(0.5, 0, 0), new Vector3d(2, 2, 2)
        };
        foreach (var p in probes) {
            UpdateInt(h, tree.FindNearestTriangle(p, out double d));
            UpdateDouble(h, d);
        }
        tree.TriangleFilterF = tid => (tid & 1) == 0;
        foreach (var p in probes) {
            UpdateInt(h, tree.FindNearestTriangle(p, out double d));
            UpdateDouble(h, d);
        }
        tree.TriangleFilterF = null;

        // Modified mesh after Build() must throw
        cube.SetVertex(v0, new Vector3d(-2, -2, -2));
        bool threw = false;
        try { tree.FindNearestTriangle(Vector3d.Zero); } catch (Exception) { threw = true; }
        if (!threw)
            throw new InvalidOperationException("Expected exception on modified mesh");
        UpdateInt(h, threw ? 1 : 0);

        return Convert.ToHexString(h.GetHashAndReset())[..16];
    }

    // ---- Child process modes: EventPipe profiling & isolated OS peak RSS (VmHWM) ----

    static long ReadVmHwmKb()
    {
        if (!File.Exists("/proc/self/status"))
            return Process.GetCurrentProcess().PeakWorkingSet64 / 1024;
        foreach (string line in File.ReadLines("/proc/self/status")) {
            if (line.StartsWith("VmHWM:", StringComparison.Ordinal)) {
                string[] parts = line.Split((char[])null, StringSplitOptions.RemoveEmptyEntries);
                if (parts.Length >= 2 && long.TryParse(parts[1], NumberStyles.Integer, Inv, out long kb))
                    return kb;
            }
        }
        return Process.GetCurrentProcess().PeakWorkingSet64 / 1024;
    }

    static int RunProfileChild(string feature, string meshPath, double minMs, string readyFile, string goFile, string doneFile, string stopFile)
    {
        PreparedCase pc = GetPrepared(feature, meshPath);
        // 1 warmup iteration BEFORE signaling profiler to attach so JIT compilation does not pollute CPU samples
        var (warmDigest, warmStatus, _) = ExecuteOnce(pc, computeDigest: true);
        GC.Collect(2, GCCollectionMode.Forced, blocking: true, compacting: true);
        GC.WaitForPendingFinalizers();
        GC.Collect(2, GCCollectionMode.Forced, blocking: true, compacting: true);

        File.WriteAllText(readyFile, Environment.ProcessId.ToString(Inv));
        while (!File.Exists(goFile))
            Thread.Sleep(5);

        long allocBefore = GC.GetTotalAllocatedBytes(true);
        TimeSpan pauseBefore = GC.GetTotalPauseDuration();
        int g0b = GC.CollectionCount(0), g1b = GC.CollectionCount(1), g2b = GC.CollectionCount(2);

        int iters = 0;
        string lastStatus = warmStatus;
        string lastDigest = warmDigest;
        var sw = Stopwatch.StartNew();
        do {
            var (_, status, _) = ExecuteOnce(pc, computeDigest: false);
            lastStatus = status;
            iters++;
        } while (sw.Elapsed.TotalMilliseconds < minMs);
        sw.Stop();

        long allocDelta = GC.GetTotalAllocatedBytes(true) - allocBefore;
        double pauseMs = (GC.GetTotalPauseDuration() - pauseBefore).TotalMilliseconds;
        int g0 = GC.CollectionCount(0) - g0b;
        int g1 = GC.CollectionCount(1) - g1b;
        int g2 = GC.CollectionCount(2) - g2b;
        long vmHwmKb = ReadVmHwmKb();

        Console.WriteLine(string.Format(Inv,
            "PROFILE_RESULT|{0}|{1:F3}|{2}|{3:F3}|{4}|{5}|{6}|{7}|{8}|{9}",
            iters, sw.Elapsed.TotalMilliseconds, allocDelta, pauseMs, g0, g1, g2, vmHwmKb, lastDigest, lastStatus));
        Console.Out.Flush();

        // Signal parent that measured loop ended; keep process alive until EventPipe rundown finishes.
        File.WriteAllText(doneFile, "done");
        var waitSw = Stopwatch.StartNew();
        while (!File.Exists(stopFile) && waitSw.Elapsed.TotalSeconds < 60)
            Thread.Sleep(10);
        return 0;
    }

    static int RunRssChild(string feature, string meshPath)
    {
        PreparedCase pc = GetPrepared(feature, meshPath);
        GC.Collect(2, GCCollectionMode.Forced, blocking: true, compacting: true);
        long allocBefore = GC.GetTotalAllocatedBytes(true);
        TimeSpan pauseBefore = GC.GetTotalPauseDuration();
        int g0b = GC.CollectionCount(0), g1b = GC.CollectionCount(1), g2b = GC.CollectionCount(2);

        var sw = Stopwatch.StartNew();
        var (digest, status, _) = ExecuteOnce(pc);
        sw.Stop();

        long allocDelta = GC.GetTotalAllocatedBytes(true) - allocBefore;
        double pauseMs = (GC.GetTotalPauseDuration() - pauseBefore).TotalMilliseconds;
        int g0 = GC.CollectionCount(0) - g0b;
        int g1 = GC.CollectionCount(1) - g1b;
        int g2 = GC.CollectionCount(2) - g2b;
        long vmHwmKb = ReadVmHwmKb();
        long heapBytes = GC.GetGCMemoryInfo().HeapSizeBytes;

        Console.WriteLine(string.Format(Inv,
            "RSS_RESULT|{0:F3}|{1}|{2:F3}|{3}|{4}|{5}|{6}|{7}|{8}|{9}",
            sw.Elapsed.TotalMilliseconds, allocDelta, pauseMs, g0, g1, g2, vmHwmKb, heapBytes, digest, status));
        return 0;
    }
}
