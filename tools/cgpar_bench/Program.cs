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

class Program
{
    static readonly string[] CgFields = new[]
    {
        "CellGraphPatches",
        "CellGraphCells",
        "CellGraphAnchorRays",
        "CellGraphChainReused",
        "CellGraphFastCase1",
        "CellGraphFastCase2",
        "CellGraphRadialFallbacks"
    };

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

    static object ExtractBoolStats(int idx, ExactMeshBoolean eb)
    {
        var usedField = typeof(ExactMeshBoolean).GetField("UsedCellGraph", BindingFlags.Instance | BindingFlags.NonPublic);
        bool usedCg = (bool)usedField.GetValue(eb);
        var cg = CgFields.ToDictionary(fn => fn, fn => Convert.ToInt64(typeof(ExactMeshBoolean).GetField(fn, BindingFlags.Instance | BindingFlags.NonPublic).GetValue(eb)));
        var pm = eb.PhaseMilliseconds.OrderBy(kv => kv.Key).ToDictionary(kv => kv.Key, kv => kv.Value);
        return new { index = idx, used_cell_graph = usedCg, cg, phases = pm };
    }

    static long PhaseVal(Dictionary<string, long> d, string k) =>
        (d != null && d.TryGetValue(k, out long v)) ? v : 0;

    static int RunSweep(string[] args)
    {
        // sweep <variant> <stlPath> <model> <threads> <round> <outJson>
        string variant = args[1];
        string stlPath = args[2];
        string model = args[3];
        int reqThreads = int.Parse(args[4]);
        int round = int.Parse(args[5]);
        string outJson = args[6];

        var mesh = new DMesh3(StandardMeshReader.ReadMergedMesh(stlPath), true);
        double L = 0.5 * mesh.GetBounds().DiagonalLength;
        var poly = new[] { Vector3d.Zero, new Vector3d(L, 0, 0), new Vector3d(L, L, 0), new Vector3d(L, L, L) };

        Warmup();
        GC.Collect(); GC.WaitForPendingFinalizers(); GC.Collect();
        var proc = Process.GetCurrentProcess();
        long alloc0 = GC.GetTotalAllocatedBytes(true);
        var pause0 = GC.GetTotalPauseDuration();
        var cpu0 = proc.TotalProcessorTime;
        var sw = Stopwatch.StartNew();

        var tracked = new List<ExactMeshBoolean>();
        var sv = new ExactMeshSweptVolume(mesh, poly);
        var hookField = typeof(ExactMeshSweptVolume).GetField("BooleanCreatedHook", BindingFlags.Instance | BindingFlags.NonPublic);
        hookField?.SetValue(sv, (Action<ExactMeshBoolean>)(op => { lock (tracked) tracked.Add(op); }));

        bool ok = sv.Compute();
        sw.Stop();

        double wallMs = sw.Elapsed.TotalMilliseconds;
        double cpuMs = (proc.TotalProcessorTime - cpu0).TotalMilliseconds;
        double gcPauseMs = (GC.GetTotalPauseDuration() - pause0).TotalMilliseconds;
        double allocMb = (GC.GetTotalAllocatedBytes(true) - alloc0) / (1024.0 * 1024.0);
        double hwmMb = ReadVmHwmMb();
        string hash = sv.Result != null ? MeshHash(sv.Result) : "";
        int outTris = sv.Result != null ? sv.Result.TriangleCount : 0;

        var bools = new List<object>();
        for (int idx = 0; idx < tracked.Count; ++idx)
            bools.Add(ExtractBoolStats(idx, tracked[idx]));

        var b1 = tracked.Count > 1 ? tracked[1].PhaseMilliseconds : new Dictionary<string, long>();
        var result = new {
            kind = "sweep", variant, model, req_threads = reqThreads, proc_count = Environment.ProcessorCount, round,
            in_tris = mesh.TriangleCount, ok, status = sv.Status.ToString(), out_tris = outTris, hash,
            wall_ms = wallMs, cpu_ms = cpuMs, avg_cores = wallMs > 0 ? cpuMs / wallMs : 0,
            gc_pause_ms = gcPauseMs, alloc_mb = allocMb, peak_hwm_mb = hwmMb,
            cls_ms = PhaseVal(b1, "classification"),
            winding_ms = PhaseVal(b1, "classification.winding_us") / 1000.0,
            decisions_ms = PhaseVal(b1, "classification.decisions_us") / 1000.0,
            booleans = bools
        };
        File.WriteAllText(outJson, JsonSerializer.Serialize(result, new JsonSerializerOptions { WriteIndented = true }));
        Console.WriteLine($"[sweep][{variant}][{model}][{reqThreads}t][r{round}] wall={wallMs:F1}ms cpu={cpuMs:F1}ms cores={cpuMs/Math.Max(1,wallMs):F2} gc={gcPauseMs:F0}ms alloc={allocMb:F0}MB hwm={hwmMb:F1}MB cls={PhaseVal(b1,"classification")}ms w={PhaseVal(b1,"classification.winding_us")/1000.0:F0}ms dec={PhaseVal(b1,"classification.decisions_us")/1000.0:F0}ms hash={hash}");
        return ok ? 0 : 1;
    }

    static int RunBool(string[] args)
    {
        // bool <variant> <stlA> <stlB> <op> <pairName> <threads> <round> <outJson>
        string variant = args[1];
        string stlA = args[2];
        string stlB = args[3];
        string opName = args[4];
        string pairName = args[5];
        int reqThreads = int.Parse(args[6]);
        int round = int.Parse(args[7]);
        string outJson = args[8];

        var op = Enum.Parse<ExactMeshBoolean.Operations>(opName);
        DMesh3 a = CenterAndNormalize(new DMesh3(StandardMeshReader.ReadMergedMesh(stlA), true), Vector3d.Zero);
        DMesh3 b = CenterAndNormalize(new DMesh3(StandardMeshReader.ReadMergedMesh(stlB), true), new Vector3d(0.25, 0.20, 0.15));
        if (!a.IsClosed() || !b.IsClosed()) {
            Console.WriteLine($"ERROR: non-closed input for {pairName}: a.IsClosed={a.IsClosed()} b.IsClosed={b.IsClosed()}");
            return 2;
        }

        Warmup();
        GC.Collect(); GC.WaitForPendingFinalizers(); GC.Collect();
        var proc = Process.GetCurrentProcess();
        long alloc0 = GC.GetTotalAllocatedBytes(true);
        var pause0 = GC.GetTotalPauseDuration();
        var cpu0 = proc.TotalProcessorTime;
        var sw = Stopwatch.StartNew();

        var eb = new ExactMeshBoolean(a, b, op);
        bool ok = eb.Compute();
        sw.Stop();

        double wallMs = sw.Elapsed.TotalMilliseconds;
        double cpuMs = (proc.TotalProcessorTime - cpu0).TotalMilliseconds;
        double gcPauseMs = (GC.GetTotalPauseDuration() - pause0).TotalMilliseconds;
        double allocMb = (GC.GetTotalAllocatedBytes(true) - alloc0) / (1024.0 * 1024.0);
        double hwmMb = ReadVmHwmMb();
        string hash = eb.Result != null ? MeshHash(eb.Result) : "";
        int outTris = eb.Result != null ? eb.Result.TriangleCount : 0;

        var pm = eb.PhaseMilliseconds;
        var result = new {
            kind = "bool", variant, model = pairName, op = opName,
            req_threads = reqThreads, proc_count = Environment.ProcessorCount, round,
            in_tris = a.TriangleCount + b.TriangleCount, ok, status = eb.Status.ToString(),
            error = eb.Error ?? "", out_tris = outTris, hash,
            wall_ms = wallMs, cpu_ms = cpuMs, avg_cores = wallMs > 0 ? cpuMs / wallMs : 0,
            gc_pause_ms = gcPauseMs, alloc_mb = allocMb, peak_hwm_mb = hwmMb,
            cls_ms = PhaseVal(pm, "classification"),
            winding_ms = PhaseVal(pm, "classification.winding_us") / 1000.0,
            decisions_ms = PhaseVal(pm, "classification.decisions_us") / 1000.0,
            booleans = new[] { ExtractBoolStats(0, eb) }
        };
        File.WriteAllText(outJson, JsonSerializer.Serialize(result, new JsonSerializerOptions { WriteIndented = true }));
        Console.WriteLine($"[bool][{variant}][{pairName}][{reqThreads}t][r{round}] wall={wallMs:F1}ms cpu={cpuMs:F1}ms cores={cpuMs/Math.Max(1,wallMs):F2} gc={gcPauseMs:F0}ms alloc={allocMb:F0}MB hwm={hwmMb:F1}MB cls={PhaseVal(pm,"classification")}ms w={PhaseVal(pm,"classification.winding_us")/1000.0:F0}ms dec={PhaseVal(pm,"classification.decisions_us")/1000.0:F0}ms hash={hash}");
        return ok ? 0 : 1;
    }

    static int Main(string[] args)
    {
        if (args.Length < 1) {
            Console.Error.WriteLine("Usage: sweep|bool ...");
            return 1;
        }
        return args[0] switch {
            "sweep" => RunSweep(args),
            "bool" => RunBool(args),
            _ => throw new ArgumentException("Unknown mode: " + args[0])
        };
    }
}
