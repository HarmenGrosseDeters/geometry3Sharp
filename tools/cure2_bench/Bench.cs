using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Reflection;
using System.Security.Cryptography;
using System.Text.Json;
using g3;
using gs;

class Bench
{
    static void ApplyCfg(string cfg)
    {
        int mode;
        switch (cfg) {
            case "cure1": mode = 0; break;
            case "cap128": mode = 1; break;
            case "cap512": mode = 2; break;
            case "lpt_c": mode = 3; break;
            default: throw new ArgumentException("Unknown cfg: " + cfg);
        }
        var arrType = typeof(ExactMeshBoolean).Assembly.GetType("g3.ExactMeshArrangement", true);
        var fm = arrType.GetField("DefaultScheduleMode", BindingFlags.Static | BindingFlags.NonPublic);
        if (cfg == "cure1") {
            if (fm != null) fm.SetValue(null, 0);
            Console.WriteLine($"[ApplyCfg] cfg={cfg} -> cure1 (DefaultScheduleMode=0)");
            return;
        }
        if (fm == null)
            throw new InvalidOperationException("DefaultScheduleMode field not found on g3.ExactMeshArrangement for cfg=" + cfg);
        fm.SetValue(null, mode);
        Console.WriteLine($"[ApplyCfg] cfg={cfg} -> DefaultScheduleMode={mode}");
    }

    static string ReadCpuModel()
    {
        try {
            foreach (string line in File.ReadLines("/proc/cpuinfo")) {
                if (line.StartsWith("model name", StringComparison.Ordinal)) {
                    int col = line.IndexOf(':');
                    if (col >= 0) return line.Substring(col + 1).Trim();
                }
            }
        } catch { }
        return "unknown";
    }

    static string ReadCpuMhz()
    {
        try {
            var vals = new List<double>();
            foreach (string line in File.ReadLines("/proc/cpuinfo")) {
                if (line.StartsWith("cpu MHz", StringComparison.Ordinal)) {
                    int col = line.IndexOf(':');
                    if (col >= 0 && double.TryParse(line.Substring(col + 1).Trim(), NumberStyles.Float, CultureInfo.InvariantCulture, out double mhz))
                        vals.Add(mhz);
                }
            }
            if (vals.Count > 0)
                return $"{vals.Min():F1}/{vals.Average():F1}/{vals.Max():F1}";
        } catch { }
        return "n/a";
    }

    static double ReadVmHwmMb()
    {
        try {
            foreach (string line in File.ReadLines("/proc/self/status")) {
                if (line.StartsWith("VmHWM:", StringComparison.Ordinal)) {
                    var parts = line.Split((char[])null, StringSplitOptions.RemoveEmptyEntries);
                    if (parts.Length >= 2 && double.TryParse(parts[1], NumberStyles.Float, CultureInfo.InvariantCulture, out double kb))
                        return kb / 1024.0;
                }
            }
        } catch { }
        return -1;
    }

    static string MeshHash(DMesh3 m)
    {
        if (m == null) return "";
        using var sha = SHA256.Create();
        var buf = new byte[24];
        foreach (int vid in m.VertexIndices()) {
            Vector3d v = m.GetVertex(vid);
            Buffer.BlockCopy(BitConverter.GetBytes(v.x), 0, buf, 0, 8);
            Buffer.BlockCopy(BitConverter.GetBytes(v.y), 0, buf, 8, 8);
            Buffer.BlockCopy(BitConverter.GetBytes(v.z), 0, buf, 16, 8);
            sha.TransformBlock(buf, 0, 24, null, 0);
        }
        var tbuf = new byte[12];
        foreach (int tid in m.TriangleIndices()) {
            Index3i t = m.GetTriangle(tid);
            Buffer.BlockCopy(BitConverter.GetBytes(t.a), 0, tbuf, 0, 4);
            Buffer.BlockCopy(BitConverter.GetBytes(t.b), 0, tbuf, 4, 4);
            Buffer.BlockCopy(BitConverter.GetBytes(t.c), 0, tbuf, 8, 4);
            sha.TransformBlock(tbuf, 0, 12, null, 0);
        }
        sha.TransformFinalBlock(Array.Empty<byte>(), 0, 0);
        return Convert.ToHexString(sha.Hash).Substring(0, 16);
    }

    static long PhaseVal(Dictionary<string, long> d, string k) =>
        (d != null && d.TryGetValue(k, out long v)) ? v : 0;

    static void SumArrPhases(Dictionary<string, long> d, ref long arrMs, ref long isectMs, ref long crossMs, ref long predMs, ref long triangMs)
    {
        long setup = PhaseVal(d, "setup");
        long isectAll = PhaseVal(d, "intersections");
        long merge = PhaseVal(d, "merge");
        long triang = PhaseVal(d, "triangulation");
        arrMs += setup + isectAll + merge + triang;
        isectMs += PhaseVal(d, "intersections.intersect");
        crossMs += PhaseVal(d, "merge.crossings");
        predMs += PhaseVal(d, "merge.predict");
        triangMs += triang;
    }

    static DMesh3 CenterAndNormalize(DMesh3 src, Vector3d offset)
    {
        var m = new DMesh3(src);
        var b = m.GetBounds();
        double scale = 1.0 / Math.Max(1e-9, b.MaxDim);
        Vector3d c = b.Center;
        foreach (int vid in m.VertexIndices())
            m.SetVertex(vid, (m.GetVertex(vid) - c) * scale + offset);
        return m;
    }

    static void Warmup()
    {
        var a = new TrivialBox3Generator { Box = new Box3d(Vector3d.Zero, new Vector3d(1, 1, 1)) }.Generate().MakeDMesh();
        var b = new TrivialBox3Generator { Box = new Box3d(new Vector3d(0.4, 0.3, 0.2), new Vector3d(1, 1, 1)) }.Generate().MakeDMesh();
        new ExactMeshBoolean(a, b, ExactMeshBoolean.Operations.Union).Compute();
    }

    static int RunBoolBatch(string cfg, int threads, int rep, string commit, string modelsDir, string manifestPath, string onlyIdxCsv, string outJson)
    {
        if (Environment.ProcessorCount != threads)
            throw new InvalidOperationException($"Expected ProcessorCount={threads}, got {Environment.ProcessorCount}");
        ApplyCfg(cfg);
        Warmup();
        HashSet<int> only = null;
        if (!string.IsNullOrWhiteSpace(onlyIdxCsv) && onlyIdxCsv != "all")
            only = new HashSet<int>(onlyIdxCsv.Split(',', StringSplitOptions.RemoveEmptyEntries).Select(int.Parse));

        string cpuModel = ReadCpuModel();
        var proc = Process.GetCurrentProcess();
        var records = new List<object>();
        foreach (string raw in File.ReadAllLines(manifestPath)) {
            if (string.IsNullOrWhiteSpace(raw) || raw.StartsWith("#")) continue;
            var p = raw.Split('\t');
            if (p[0] != "bool") continue;
            int idx = int.Parse(p[1]);
            if (only != null && !only.Contains(idx)) continue;
            string idA = p[2], idB = p[3], opName = p[4];
            var op = Enum.Parse<ExactMeshBoolean.Operations>(opName);
            DMesh3 a = CenterAndNormalize(new DMesh3(StandardMeshReader.ReadMergedMesh(Path.Combine(modelsDir, idA + ".stl")), true), Vector3d.Zero);
            DMesh3 b = CenterAndNormalize(new DMesh3(StandardMeshReader.ReadMergedMesh(Path.Combine(modelsDir, idB + ".stl")), true), new Vector3d(0.25, 0.20, 0.15));

            GC.Collect(); GC.WaitForPendingFinalizers(); GC.Collect();
            long alloc0 = GC.GetTotalAllocatedBytes(true);
            var pause0 = GC.GetTotalPauseDuration();
            int g0_0 = GC.CollectionCount(0), g1_0 = GC.CollectionCount(1), g2_0 = GC.CollectionCount(2);
            string mhz0 = ReadCpuMhz();
            var cpu0 = proc.TotalProcessorTime;
            var sw = Stopwatch.StartNew();
            string status = "", error = "", hash = "", exType = "";
            int outTris = 0; bool ok = false;
            long arrMs = 0, isectMs = 0, crossMs = 0, predMs = 0, triangMs = 0;
            try {
                var eb = new ExactMeshBoolean(a, b, op);
                ok = eb.Compute();
                status = eb.Status.ToString();
                error = eb.Error ?? "";
                SumArrPhases(eb.PhaseMilliseconds, ref arrMs, ref isectMs, ref crossMs, ref predMs, ref triangMs);
                if (eb.Result != null) { outTris = eb.Result.TriangleCount; hash = MeshHash(eb.Result); }
            } catch (Exception ex) {
                status = "Exception:" + ex.GetType().Name;
                exType = ex.GetType().FullName;
                error = ex.Message;
            }
            sw.Stop();
            double wallS = sw.Elapsed.TotalSeconds;
            double cpuS = (proc.TotalProcessorTime - cpu0).TotalSeconds;
            double gcPauseMs = (GC.GetTotalPauseDuration() - pause0).TotalMilliseconds;
            int gc0 = GC.CollectionCount(0) - g0_0, gc1 = GC.CollectionCount(1) - g1_0, gc2 = GC.CollectionCount(2) - g2_0;
            string mhz1 = ReadCpuMhz();
            double allocMb = (GC.GetTotalAllocatedBytes(true) - alloc0) / (1024.0 * 1024.0);
            double gcAfterMb = GC.GetTotalMemory(false) / (1024.0 * 1024.0);
            records.Add(new {
                kind = "bool", cfg, commit, threads, rep, pair = idx, idA, idB, op = opName,
                in_tris = a.TriangleCount + b.TriangleCount, ok, status, error, out_tris = outTris, hash,
                wall_s = wallS, cpu_s = cpuS, arr_ms = arrMs, arr_share = wallS > 0 ? (arrMs / 1000.0) / wallS : 0,
                isect_ms = isectMs, cross_ms = crossMs, predict_ms = predMs, triang_ms = triangMs,
                gc_pause_ms = gcPauseMs, gc0, gc1, gc2, cpu_mhz_before = mhz0, cpu_mhz_after = mhz1,
                alloc_mb = allocMb, gc_after_mb = gcAfterMb, ex_type = exType
            });
        }
        double hwmMb = ReadVmHwmMb();
        var wrapper = new { kind = "bool-batch", cfg, commit, cpu_model = cpuModel, threads, rep, proc_count = Environment.ProcessorCount, batch_peak_hwm_mb = hwmMb, runs = records };
        File.WriteAllText(outJson, JsonSerializer.Serialize(wrapper, new JsonSerializerOptions { WriteIndented = true }));
        double sumWall = records.Sum(r => (double)r.GetType().GetProperty("wall_s").GetValue(r));
        double sumArr = records.Sum(r => (long)r.GetType().GetProperty("arr_ms").GetValue(r)) / 1000.0;
        double sumCpu = records.Sum(r => (double)r.GetType().GetProperty("cpu_s").GetValue(r));
        double sumGc = records.Sum(r => (double)r.GetType().GetProperty("gc_pause_ms").GetValue(r));
        Console.WriteLine($"[{cfg}][{threads}t][r{rep}] bool-batch({records.Count}): wall={sumWall:F2}s arr={sumArr:F2}s ({(sumWall > 0 ? sumArr / sumWall * 100 : 0):F1}%) cpu={sumCpu:F1}s gc={sumGc:F0}ms hwm={hwmMb:F1}MB");
        return 0;
    }

    static int RunSweep(string cfg, int threads, int rep, string commit, string id, string modelsDir, string outJson)
    {
        if (Environment.ProcessorCount != threads)
            throw new InvalidOperationException($"Expected ProcessorCount={threads}, got {Environment.ProcessorCount}");
        ApplyCfg(cfg);
        string cpuModel = ReadCpuModel();
        string path = Path.Combine(modelsDir, id + ".stl");
        DMesh3 mesh = new DMesh3(StandardMeshReader.ReadMergedMesh(path), true);
        double L = 0.5 * mesh.GetBounds().DiagonalLength;
        var poly = new[] { Vector3d.Zero, new Vector3d(L, 0, 0), new Vector3d(L, L, 0), new Vector3d(L, L, L) };

        var trackedBooleans = new List<ExactMeshBoolean>();
        long alloc0 = GC.GetTotalAllocatedBytes(true);
        var pause0 = GC.GetTotalPauseDuration();
        int g0_0 = GC.CollectionCount(0), g1_0 = GC.CollectionCount(1), g2_0 = GC.CollectionCount(2);
        string mhz0 = ReadCpuMhz();
        var proc = Process.GetCurrentProcess();
        var cpu0 = proc.TotalProcessorTime;
        var sw = Stopwatch.StartNew();
        string status = "", error = "", hash = "", exType = "", exMsg = "";
        int outTris = 0; bool ok = false;
        long arrMs = 0, isectMs = 0, crossMs = 0, predMs = 0, triangMs = 0;
        try {
            var sv = new ExactMeshSweptVolume(mesh, poly);
            var hookField = typeof(ExactMeshSweptVolume).GetField("BooleanCreatedHook", BindingFlags.Instance | BindingFlags.NonPublic);
            if (hookField != null)
                hookField.SetValue(sv, (Action<ExactMeshBoolean>)(op => { lock (trackedBooleans) trackedBooleans.Add(op); }));
            ok = sv.Compute();
            status = sv.Status.ToString();
            error = sv.Error ?? "";
            foreach (var eb in trackedBooleans)
                SumArrPhases(eb.PhaseMilliseconds, ref arrMs, ref isectMs, ref crossMs, ref predMs, ref triangMs);
            if (sv.Result != null) { outTris = sv.Result.TriangleCount; hash = MeshHash(sv.Result); }
        } catch (Exception ex) {
            status = "Exception:" + ex.GetType().Name;
            exType = ex.GetType().FullName;
            exMsg = ex.Message;
            error = ex.Message;
        }
        sw.Stop();
        double wallS = sw.Elapsed.TotalSeconds;
        double cpuS = (proc.TotalProcessorTime - cpu0).TotalSeconds;
        double gcPauseMs = (GC.GetTotalPauseDuration() - pause0).TotalMilliseconds;
        int gc0 = GC.CollectionCount(0) - g0_0, gc1 = GC.CollectionCount(1) - g1_0, gc2 = GC.CollectionCount(2) - g2_0;
        string mhz1 = ReadCpuMhz();
        double hwmMb = ReadVmHwmMb();
        double allocMb = (GC.GetTotalAllocatedBytes(true) - alloc0) / (1024.0 * 1024.0);
        double gcAfterMb = GC.GetTotalMemory(false) / (1024.0 * 1024.0);
        var rec = new {
            kind = "sweep", cfg, commit, cpu_model = cpuModel, threads, rep, id, input_tris = mesh.TriangleCount,
            bool_count = trackedBooleans.Count, ok, status, error, out_tris = outTris, hash,
            wall_s = wallS, cpu_s = cpuS, arr_ms = arrMs, arr_share = wallS > 0 ? (arrMs / 1000.0) / wallS : 0,
            isect_ms = isectMs, cross_ms = crossMs, predict_ms = predMs, triang_ms = triangMs,
            gc_pause_ms = gcPauseMs, gc0, gc1, gc2, cpu_mhz_before = mhz0, cpu_mhz_after = mhz1,
            peak_hwm_mb = hwmMb, alloc_mb = allocMb, gc_after_mb = gcAfterMb, ex_type = exType, ex_msg = exMsg
        };
        File.WriteAllText(outJson, JsonSerializer.Serialize(rec, new JsonSerializerOptions { WriteIndented = true }));
        Console.WriteLine($"[{cfg}][{threads}t][r{rep}] sweep {id} (in={mesh.TriangleCount}): {status} out={outTris} wall={wallS:F2}s arr={arrMs}ms ({(wallS > 0 ? (arrMs / 1000.0) / wallS * 100 : 0):F1}%) isect={isectMs} cross={crossMs} pred={predMs} tri={triangMs} cpu={cpuS:F1}s gc={gcPauseMs:F0}ms({gc0}/{gc1}/{gc2}) mhz={mhz0}->{mhz1} hwm={hwmMb:F1}MB hash={hash}");
        return 0;
    }

    static int RunSweepBatch(string cfg, int threads, int rep, string commit, string modelsDir, string manifestPath, string outJson)
    {
        if (Environment.ProcessorCount != threads)
            throw new InvalidOperationException($"Expected ProcessorCount={threads}, got {Environment.ProcessorCount}");
        ApplyCfg(cfg);
        Warmup();
        string cpuModel = ReadCpuModel();
        var records = new List<object>();
        var proc = Process.GetCurrentProcess();
        var hookField = typeof(ExactMeshSweptVolume).GetField("BooleanCreatedHook", BindingFlags.Instance | BindingFlags.NonPublic);
        foreach (string raw in File.ReadAllLines(manifestPath)) {
            if (string.IsNullOrWhiteSpace(raw) || raw.StartsWith("#")) continue;
            var p = raw.Split('\t');
            if (p[0] != "sweep") continue;
            string id = p[1];
            DMesh3 mesh = new DMesh3(StandardMeshReader.ReadMergedMesh(Path.Combine(modelsDir, id + ".stl")), true);
            double L = 0.5 * mesh.GetBounds().DiagonalLength;
            var poly = new[] { Vector3d.Zero, new Vector3d(L, 0, 0), new Vector3d(L, L, 0), new Vector3d(L, L, L) };

            GC.Collect(); GC.WaitForPendingFinalizers(); GC.Collect();
            var trackedBooleans = new List<ExactMeshBoolean>();
            long alloc0 = GC.GetTotalAllocatedBytes(true);
            var pause0 = GC.GetTotalPauseDuration();
            int g0_0 = GC.CollectionCount(0), g1_0 = GC.CollectionCount(1), g2_0 = GC.CollectionCount(2);
            string mhz0 = ReadCpuMhz();
            var cpu0 = proc.TotalProcessorTime;
            var sw = Stopwatch.StartNew();
            string status = "", error = "", hash = "", exType = "";
            int outTris = 0; bool ok = false;
            long arrMs = 0, isectMs = 0, crossMs = 0, predMs = 0, triangMs = 0;
            try {
                var sv = new ExactMeshSweptVolume(mesh, poly);
                if (hookField != null)
                    hookField.SetValue(sv, (Action<ExactMeshBoolean>)(op => { lock (trackedBooleans) trackedBooleans.Add(op); }));
                ok = sv.Compute();
                status = sv.Status.ToString();
                error = sv.Error ?? "";
                foreach (var eb in trackedBooleans)
                    SumArrPhases(eb.PhaseMilliseconds, ref arrMs, ref isectMs, ref crossMs, ref predMs, ref triangMs);
                if (sv.Result != null) { outTris = sv.Result.TriangleCount; hash = MeshHash(sv.Result); }
            } catch (Exception ex) {
                status = "Exception:" + ex.GetType().Name;
                exType = ex.GetType().FullName;
                error = ex.Message;
            }
            sw.Stop();
            double wallS = sw.Elapsed.TotalSeconds;
            double cpuS = (proc.TotalProcessorTime - cpu0).TotalSeconds;
            double gcPauseMs = (GC.GetTotalPauseDuration() - pause0).TotalMilliseconds;
            int gc0 = GC.CollectionCount(0) - g0_0, gc1 = GC.CollectionCount(1) - g1_0, gc2 = GC.CollectionCount(2) - g2_0;
            string mhz1 = ReadCpuMhz();
            double allocMb = (GC.GetTotalAllocatedBytes(true) - alloc0) / (1024.0 * 1024.0);
            double gcAfterMb = GC.GetTotalMemory(false) / (1024.0 * 1024.0);
            records.Add(new {
                kind = "sweep", cfg, commit, cpu_model = cpuModel, threads, rep, id, input_tris = mesh.TriangleCount,
                bool_count = trackedBooleans.Count, ok, status, error, out_tris = outTris, hash,
                wall_s = wallS, cpu_s = cpuS, arr_ms = arrMs, arr_share = wallS > 0 ? (arrMs / 1000.0) / wallS : 0,
                isect_ms = isectMs, cross_ms = crossMs, predict_ms = predMs, triang_ms = triangMs,
                gc_pause_ms = gcPauseMs, gc0, gc1, gc2, cpu_mhz_before = mhz0, cpu_mhz_after = mhz1,
                alloc_mb = allocMb, gc_after_mb = gcAfterMb, ex_type = exType
            });
        }
        double hwmMb = ReadVmHwmMb();
        var wrapper = new { kind = "sweep-batch", cfg, commit, cpu_model = cpuModel, threads, rep, proc_count = Environment.ProcessorCount, batch_peak_hwm_mb = hwmMb, runs = records };
        File.WriteAllText(outJson, JsonSerializer.Serialize(wrapper, new JsonSerializerOptions { WriteIndented = true }));
        double sumWall = records.Sum(r => (double)r.GetType().GetProperty("wall_s").GetValue(r));
        double sumArr = records.Sum(r => (long)r.GetType().GetProperty("arr_ms").GetValue(r)) / 1000.0;
        double sumCpu = records.Sum(r => (double)r.GetType().GetProperty("cpu_s").GetValue(r));
        double sumGc = records.Sum(r => (double)r.GetType().GetProperty("gc_pause_ms").GetValue(r));
        Console.WriteLine($"[{cfg}][{threads}t][r{rep}] sweep-batch({records.Count}): wall={sumWall:F2}s arr={sumArr:F2}s ({(sumWall > 0 ? sumArr / sumWall * 100 : 0):F1}%) cpu={sumCpu:F1}s gc={sumGc:F0}ms hwm={hwmMb:F1}MB");
        return 0;
    }

    static int RunMemCanary(int allocMb, string outJson)
    {
        GC.Collect(); GC.WaitForPendingFinalizers(); GC.Collect();
        byte[][] chunks = allocMb > 0 ? new byte[allocMb][] : Array.Empty<byte[]>();
        long checksum = 0;
        for (int c = 0; c < chunks.Length; ++c) {
            var buf = new byte[1024 * 1024];
            for (int j = 0; j < buf.Length; j += 4096) {
                byte v = (byte)((c + j) * 31 + 1);
                buf[j] = v;
                checksum += v;
            }
            chunks[c] = buf;
        }
        double hwmMb = ReadVmHwmMb();
        double gcMb = GC.GetTotalMemory(false) / (1024.0 * 1024.0);
        GC.KeepAlive(chunks);
        var rec = new { alloc_mb = allocMb, hwm_mb = hwmMb, gc_mb = gcMb, checksum };
        File.WriteAllText(outJson, JsonSerializer.Serialize(rec, new JsonSerializerOptions { WriteIndented = true }));
        Console.WriteLine($"[mem-canary] alloc={allocMb}MB hwm={hwmMb:F1}MB gc={gcMb:F1}MB checksum={checksum}");
        return 0;
    }

    static int RunLocalVerify()
    {
        var a = new Sphere3Generator_NormalizedCube { Radius = 1.0, EdgeVertices = 16 }.Generate().MakeDMesh();
        var b = new Sphere3Generator_NormalizedCube { Radius = 1.0, EdgeVertices = 16 }.Generate().MakeDMesh();
        foreach (int vid in b.VertexIndices())
            b.SetVertex(vid, b.GetVertex(vid) + new Vector3d(0.55, 0.35, 0.25));
        double L = 0.8;
        var poly = new[] { Vector3d.Zero, new Vector3d(L, 0, 0), new Vector3d(L, L, 0), new Vector3d(L, L, L) };

        string refBool = null, refSweep = null;
        foreach (string cfg in new[] { "cure1", "cap128", "cap512", "lpt_c" }) {
            ApplyCfg(cfg);
            var eb = new ExactMeshBoolean(new DMesh3(a), new DMesh3(b), ExactMeshBoolean.Operations.Union);
            if (!eb.Compute() || eb.Result == null) {
                Console.WriteLine($"FAIL local-verify bool cfg={cfg} status={eb.Status} err={eb.Error}");
                return 1;
            }
            string bh = MeshHash(eb.Result);
            var sv = new ExactMeshSweptVolume(new DMesh3(a), poly);
            if (!sv.Compute() || sv.Result == null) {
                Console.WriteLine($"FAIL local-verify sweep cfg={cfg} status={sv.Status} err={sv.Error}");
                return 1;
            }
            string sh = MeshHash(sv.Result);
            if (refBool == null) { refBool = bh; refSweep = sh; }
            if (bh != refBool || sh != refSweep) {
                Console.WriteLine($"MISMATCH local-verify cfg={cfg} bool={bh} (ref={refBool}) sweep={sh} (ref={refSweep})");
                return 1;
            }
            Console.WriteLine($"[local-verify] cfg={cfg} bool_tris={eb.Result.TriangleCount} bool_hash={bh} sweep_tris={sv.Result.TriangleCount} sweep_hash={sh}");
        }
        Console.WriteLine("[local-verify] OK (all 4 variants bit-identical)");
        return 0;
    }

    static int Main(string[] args)
    {
        Console.SetOut(new StreamWriter(Console.OpenStandardOutput()) { AutoFlush = true });
        if (args[0] == "mem-canary") return RunMemCanary(int.Parse(args[1]), args[2]);
        if (args[0] == "local-verify") return RunLocalVerify();
        if (args[0] == "bool-batch") return RunBoolBatch(args[1], int.Parse(args[2]), int.Parse(args[3]), args[4], args[5], args[6], args[7], args[8]);
        if (args[0] == "sweep-batch") return RunSweepBatch(args[1], int.Parse(args[2]), int.Parse(args[3]), args[4], args[5], args[6], args[7]);
        if (args[0] == "sweep") return RunSweep(args[1], int.Parse(args[2]), int.Parse(args[3]), args[4], args[5], args[6], args[7]);
        return 2;
    }
}
