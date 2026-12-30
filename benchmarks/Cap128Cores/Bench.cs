// One measured call per process (#4570, PR 4722). The thread count comes from DOTNET_PROCESSOR_COUNT.
// Prints one "RESULT;..." line: status;hash;out_triangles;wall_s;cpu_s;peak_mb;threads
// Inputs and hashing are those of G6's tools/cure2_bench, so results can be compared with their runs.
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Globalization;
using System.IO;
using System.Security.Cryptography;
using System.Text;
using g3;
using gs;

class Bench
{
    static int Main(string[] args)
    {
        Console.SetOut(new StreamWriter(Console.OpenStandardOutput()) { AutoFlush = true });
        switch (args[0]) {
            case "canary": return Canary();
            case "sweep": return Sweep(args[1]);
            case "pairs": return Pairs(args[1], args[2]);
            default: return 2;
        }
    }

    // two boxes of side 2 overlapping in one eighth: the union has volume 15 exactly
    static int Canary()
    {
        var a = new TrivialBox3Generator { Box = new Box3d(Vector3d.Zero, new Vector3d(1, 1, 1)) }.Generate().MakeDMesh();
        var b = new TrivialBox3Generator { Box = new Box3d(new Vector3d(1, 1, 1), new Vector3d(1, 1, 1)) }.Generate().MakeDMesh();
        var op = new ExactMeshBoolean(a, b, ExactMeshBoolean.Operations.Union);
        bool ok = op.Compute() && op.Result != null && op.Result.IsClosed();
        double volume = ok ? MeshMeasurements.VolumeArea(op.Result, op.Result.TriangleIndices(), op.Result.GetVertex).x : 0;
        ok = ok && Math.Abs(volume - 15.0) < 1e-9;
        Console.WriteLine("CANARY;" + (ok ? "ok" : "WRONG") + ";" + volume.ToString("R", CultureInfo.InvariantCulture));
        return ok ? 0 : 1;
    }

    static int Sweep(string path)
    {
        var mesh = new DMesh3(StandardMeshReader.ReadMergedMesh(path), true);
        double L = 0.5 * mesh.GetBounds().DiagonalLength;
        var line = new[] { Vector3d.Zero, new Vector3d(L, 0, 0), new Vector3d(L, L, 0), new Vector3d(L, L, L) };
        var proc = Process.GetCurrentProcess();
        TimeSpan cpu0 = proc.TotalProcessorTime;
        var clock = Stopwatch.StartNew();
        string status, hash = "";
        int tris = 0;
        try {
            var sweep = new ExactMeshSweptVolume(mesh, line);
            sweep.Compute();
            status = sweep.Status.ToString();
            if (sweep.Result != null) {
                tris = sweep.Result.TriangleCount;
                clock.Stop();
                hash = Hash(sweep.Result);
            }
        } catch (Exception e) {
            status = "Exception:" + e.GetType().Name;
        }
        clock.Stop();
        Report(proc, cpu0, clock.Elapsed.TotalSeconds, status, hash, tris);
        return 0;
    }

    // all boolean pairs of the list in one process: one time (the calls only) and one hash over all results
    static int Pairs(string list, string models)
    {
        var all = new StringBuilder();
        var proc = Process.GetCurrentProcess();
        TimeSpan cpu0 = proc.TotalProcessorTime;
        var clock = new Stopwatch();
        int tris = 0, failed = 0;
        foreach (string raw in File.ReadAllLines(list)) {
            if (raw.Length == 0 || raw[0] == '#') continue;
            string[] p = raw.Split('\t');
            DMesh3 a = Unit(Path.Combine(models, p[2] + ".stl"), Vector3d.Zero);
            DMesh3 b = Unit(Path.Combine(models, p[3] + ".stl"), new Vector3d(0.25, 0.20, 0.15));
            var op = new ExactMeshBoolean(a, b, (ExactMeshBoolean.Operations)Enum.Parse(typeof(ExactMeshBoolean.Operations), p[4]));
            clock.Start();
            try {
                op.Compute();
                clock.Stop();
                all.Append(op.Status).Append(':').Append(op.Result == null ? "" : Hash(op.Result)).Append(' ');
                tris += op.Result?.TriangleCount ?? 0;
            } catch (Exception e) {
                clock.Stop();
                failed++;
                all.Append(e.GetType().Name).Append(' ');
            }
        }
        string hash = Convert.ToHexString(SHA256.HashData(Encoding.ASCII.GetBytes(all.ToString()))).Substring(0, 16);
        Report(proc, cpu0, clock.Elapsed.TotalSeconds, failed == 0 ? "Done" : "Exceptions:" + failed, hash, tris);
        return 0;
    }

    static DMesh3 Unit(string path, Vector3d offset)
    {
        var m = new DMesh3(new DMesh3(StandardMeshReader.ReadMergedMesh(path), true));
        var box = m.GetBounds();
        double scale = 1.0 / Math.Max(1e-9, box.MaxDim);
        foreach (int vid in m.VertexIndices())
            m.SetVertex(vid, (m.GetVertex(vid) - box.Center) * scale + offset);
        return m;
    }

    static void Report(Process proc, TimeSpan cpu0, double wall, string status, string hash, int tris)
    {
        proc.Refresh();
        double cpu = (proc.TotalProcessorTime - cpu0).TotalSeconds;
        Console.WriteLine(string.Format(CultureInfo.InvariantCulture, "RESULT;{0};{1};{2};{3:F3};{4:F1};{5:F0};{6}",
            status, hash, tris, wall, cpu, proc.PeakWorkingSet64 / 1048576.0, Environment.ProcessorCount));
    }

    static string Hash(DMesh3 m)
    {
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
}
