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

    static int Main(string[] args)
    {
        string variant = args[0];
        string stlPath = args[1];
        string model = args[2];
        int reqThreads = int.Parse(args[3]);
        int round = int.Parse(args[4]);
        string outJson = args[5];

        var mesh = new DMesh3(StandardMeshReader.ReadMergedMesh(stlPath), true);
        double L = 0.5 * mesh.GetBounds().DiagonalLength;
        var poly = new[] { Vector3d.Zero, new Vector3d(L, 0, 0), new Vector3d(L, L, 0), new Vector3d(L, L, L) };

        {
            var a = new TrivialBox3Generator { Box = new Box3d(Vector3d.Zero, new Vector3d(1, 1, 1)) }.Generate().MakeDMesh();
            var b = new TrivialBox3Generator { Box = new Box3d(new Vector3d(0.4, 0.3, 0.2), new Vector3d(1, 1, 1)) }.Generate().MakeDMesh();
            new ExactMeshBoolean(a, b, ExactMeshBoolean.Operations.Union).Compute();
        }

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

        var cgFields = new[] { "CellGraphPatches", "CellGraphCells", "CellGraphAnchorRays", "CellGraphChainReused", "CellGraphFastCase1", "CellGraphFastCase2", "CellGraphRadialFallbacks" };
        var bools = new List<object>();
        for (int idx = 0; idx < tracked.Count; ++idx) {
            var eb = tracked[idx];
            bool usedCg = (bool)typeof(ExactMeshBoolean).GetField("UsedCellGraph", BindingFlags.Instance | BindingFlags.NonPublic).GetValue(eb);
            var cg = cgFields.ToDictionary(fn => fn, fn => Convert.ToInt64(typeof(ExactMeshBoolean).GetField(fn, BindingFlags.Instance | BindingFlags.NonPublic).GetValue(eb)));
            var pm = eb.PhaseMilliseconds.OrderBy(kv => kv.Key).ToDictionary(kv => kv.Key, kv => kv.Value);
            bools.Add(new { index = idx, used_cell_graph = usedCg, cg, phases = pm });
        }

        var result = new {
            variant, model, req_threads = reqThreads, proc_count = Environment.ProcessorCount, round,
            ok, status = sv.Status.ToString(), out_tris = outTris, hash,
            wall_ms = wallMs, cpu_ms = cpuMs, avg_cores = wallMs > 0 ? cpuMs / wallMs : 0,
            gc_pause_ms = gcPauseMs, alloc_mb = allocMb, peak_hwm_mb = hwmMb,
            booleans = bools
        };
        File.WriteAllText(outJson, JsonSerializer.Serialize(result, new JsonSerializerOptions { WriteIndented = true }));
        var b1 = tracked.Count > 1 ? tracked[1].PhaseMilliseconds : new Dictionary<string, long>();
        long Get(string k) => b1.TryGetValue(k, out long v) ? v : 0;
        Console.WriteLine($"[{variant}][{model}][{reqThreads}t][r{round}] wall={wallMs:F0}ms cpu={cpuMs:F0}ms cores={cpuMs/Math.Max(1,wallMs):F2} gc={gcPauseMs:F0}ms alloc={allocMb:F0}MB hwm={hwmMb:F0}MB cls={Get("classification")}ms w={Get("classification.winding_us")/1000.0:F0}ms dec={Get("classification.decisions_us")/1000.0:F0}ms hash={hash}");
        return ok ? 0 : 1;
    }
}
