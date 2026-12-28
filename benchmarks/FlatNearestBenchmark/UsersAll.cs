// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
// users-all: MeshOffset, Remesher with projection and MeshRobustRepair with the flat box layout off and on (#3369, #4351).
// Each timing is its own process, so the peak memory belongs to one arm; off, on and a second off (the control) take turns.
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.IO;
using System.Linq;
using g3;
using gs;

static partial class Program
{
    static readonly string[] UsersAllOps = { "offset", "remesh", "repair" };

    static int RunUsersAll(string dataDir, int rounds)
    {
        if (!RunRealDataCanary(out string canary)) {
            Console.WriteLine($"CANARY FAIL: {canary}");
            return 1;
        }
        Console.WriteLine($"CANARY PASS ({canary})");

        string[] files = Directory.GetFiles(dataDir, "thingi_*").OrderBy(p => Path.GetFileName(p), StringComparer.Ordinal).ToArray();
        Console.WriteLine($"# users-all: {files.Length} files, rounds={rounds}, cores={Environment.ProcessorCount}; off = UseFlatNearest false (today), on = true for every tree");
        Console.WriteLine("| file | tris | op | status | off s | on s | on vs off | control | off peak MB | on peak MB | flat B/tri | same bits |");
        Console.WriteLine("|---|---:|---|---|---:|---:|---:|---:|---:|---:|---:|---|");

        var time = UsersAllOps.ToDictionary(o => o, _ => new List<double>());
        var ctrl = UsersAllOps.ToDictionary(o => o, _ => new List<double>());
        var peak = UsersAllOps.ToDictionary(o => o, _ => new List<double>());
        var warm = UsersAllOps.ToDictionary(o => o, _ => new List<double>());
        var warmCtrl = UsersAllOps.ToDictionary(o => o, _ => new List<double>());
        int passed = 0;

        foreach (string path in files) {
            string name = Path.GetFileName(path);
            bool ok = true;
            foreach (string op in UsersAllOps) {
                var off = new List<ChildResult>(); var on = new List<ChildResult>(); var off2 = new List<ChildResult>();
                for (int r = 0; r < rounds; ++r) {
                    // the order of the three arms rotates from round to round
                    for (int a = 0; a < 3; ++a) {
                        int arm = (a + r) % 3;
                        ChildResult c = RunChild(op, arm == 1, path);
                        (arm == 0 ? off : arm == 1 ? on : off2).Add(c);
                    }
                }
                var all = off.Concat(on).Concat(off2).ToList();
                if (all.Any(c => c == null)) {
                    Console.WriteLine($"| {name} | - | {op} | FAILED_RUN | - | - | - | - | - | - | - | - |");
                    ok = false;
                    continue;
                }
                bool same = all.All(c => c.Hash == off[0].Hash && c.Status == off[0].Status);
                ok &= same;
                double tOff = Median(off.Select(c => c.Seconds).ToArray()), tOn = Median(on.Select(c => c.Seconds).ToArray());
                double tOff2 = Median(off2.Select(c => c.Seconds).ToArray());
                double mOff = Median(off.Select(c => c.PeakMB).ToArray()), mOn = Median(on.Select(c => c.PeakMB).ToArray());
                double d = 100.0 * (tOn - tOff) / tOff, dc = 100.0 * (tOff2 - tOff) / tOff;
                // an input the operation refuses before it starts measures only the start of the process
                double wOff = Median(off.Select(c => c.Warm).ToArray()), wOn = Median(on.Select(c => c.Warm).ToArray());
                double dw = 100.0 * (wOn - wOff) / wOff, dwc = 100.0 * (Median(off2.Select(c => c.Warm).ToArray()) - wOff) / wOff;
                Console.WriteLine(string.Format(Inv, "WARM {0} {1} {2}: off {3:F3} s, on {4:F3} s, {5:+0.0;-0.0}%, control {6:+0.0;-0.0}%", name, op, off[0].Status, wOff, wOn, dw, dwc));
                if (off[0].Status != "InvalidInput" && off[0].Status != "NotClosed") {
                    warm[op].Add(dw); warmCtrl[op].Add(dwc);
                    time[op].Add(d); ctrl[op].Add(dc); peak[op].Add(100.0 * (mOn - mOff) / mOff);
                }
                Console.WriteLine(string.Format(Inv, "| {0} | {1} | {2} | {3} | {4:F3} | {5:F3} | {6:+0.0;-0.0}% | {7:+0.0;-0.0}% | {8:F0} | {9:F0} | {10:F1} | {11} |",
                    name, off[0].Triangles, op, off[0].Status, tOff, tOn, d, dc, mOff, mOn, on[0].FlatBytesPerTriangle, same ? "yes" : "NO"));
                Console.Out.Flush();
            }
            if (ok) passed++;
        }

        foreach (string op in UsersAllOps) {
            if (time[op].Count == 0) continue;
            Console.WriteLine(string.Format(Inv, "MEDIAN {0} over {6} models (refused inputs left out): time {1:+0.0;-0.0}% (worst {2:+0.0;-0.0}%), control {3:+0.0;-0.0}% (worst {4:+0.0;-0.0}%), peak memory {5:+0.0;-0.0}%",
                op, Median(time[op].ToArray()), time[op].Max(), Median(ctrl[op].ToArray()), ctrl[op].Max(), Median(peak[op].ToArray()), time[op].Count));
        }
        foreach (string op in UsersAllOps) {
            if (warm[op].Count == 0) continue;
            Console.WriteLine(string.Format(Inv, "MEDIAN WARM {0} over {5} models: time {1:+0.0;-0.0}% (worst {2:+0.0;-0.0}%), control {3:+0.0;-0.0}% (worst {4:+0.0;-0.0}%)",
                op, Median(warm[op].ToArray()), warm[op].Max(), Median(warmCtrl[op].ToArray()), warmCtrl[op].Max(), warm[op].Count));
        }
        Console.WriteLine($"REAL-DATA SUMMARY: cases={files.Length} passed={passed}");
        return files.Length > 0 && passed == files.Length ? 0 : 1;
    }

    sealed class ChildResult
    {
        public double Seconds, Warm, PeakMB, FlatBytesPerTriangle;
        public int Triangles;
        public string Status, Hash;
    }

    static ChildResult RunChild(string op, bool flat, string path)
    {
        var info = new ProcessStartInfo("dotnet") { RedirectStandardOutput = true, UseShellExecute = false };
        foreach (string a in new[] { typeof(Program).Assembly.Location, "child", op, flat ? "on" : "off", path })
            info.ArgumentList.Add(a);
        using var p = Process.Start(info);
        var read = p.StandardOutput.ReadToEndAsync();
        if (!p.WaitForExit(600_000)) {
            p.Kill();
            return null;
        }
        string line = read.Result.Split('\n').FirstOrDefault(l => l.StartsWith("CHILD|", StringComparison.Ordinal));
        if (p.ExitCode != 0 || line == null)
            return null;
        string[] f = line.Trim().Split('|');
        return new ChildResult {
            Seconds = double.Parse(f[1], Inv), PeakMB = double.Parse(f[2], Inv), FlatBytesPerTriangle = double.Parse(f[3], Inv),
            Triangles = int.Parse(f[4], Inv), Status = f[5], Hash = f[6], Warm = double.Parse(f[7], Inv)
        };
    }

    static int RunUsersAllChild(string op, bool flat, string path)
    {
        DMeshAABBTree3.UseFlatNearestDefault = flat;
        var warm = new Sphere3Generator_NormalizedCube { EdgeVertices = 12 }.Generate().MakeDMesh();
        RunUsersAllOp(op, warm, out _);

        DMesh3 mesh = StandardMeshReader.ReadMesh(path);
        var sw = Stopwatch.StartNew();
        string status = RunUsersAllOp(op, mesh, out DMesh3 result);
        sw.Stop();
        double peakMB = PeakMemoryMB();   // before the measures below, which allocate on their own
        // the same operation again on the same mesh: warm code, without the compile time of a first call
        var warmClock = Stopwatch.StartNew();
        RunUsersAllOp(op, mesh, out DMesh3 again);
        warmClock.Stop();
        if (MeshHash(again) != MeshHash(result))
            status += "_UNREPEATABLE";

        double bytesPerTriangle = 0;
        if (flat) {
            var tree = new DMeshAABBTree3(mesh, true);
            tree.EnsureFlatNearestBuilt();
            bytesPerTriangle = (double)tree.FlatNearestMemoryBytes / mesh.TriangleCount;
        }
        Console.WriteLine(string.Format(Inv, "CHILD|{0:F4}|{1:F1}|{2:F1}|{3}|{4}|{5:X16}|{6:F4}",
            sw.Elapsed.TotalSeconds, peakMB, bytesPerTriangle, mesh.TriangleCount, status, MeshHash(result), warmClock.Elapsed.TotalSeconds));
        return 0;
    }

    static string RunUsersAllOp(string op, DMesh3 mesh, out DMesh3 result)
    {
        if (op == "offset") {
            var o = new MeshOffset(mesh, 0.05 * mesh.CachedBounds.DiagonalLength);
            o.Compute();
            result = o.Result;
            return o.ResultStatus.ToString();
        }
        if (op == "remesh") {
            var copy = new DMesh3(mesh, false, MeshComponents.None);
            var r = new Remesher(copy) { SmoothSpeedT = 0.5 };
            r.SetProjectionTarget(MeshProjectionTarget.Auto(mesh, bForceCopy: false));
            r.SetTargetEdgeLength(EstimateMeanEdge(mesh));
            int passes = mesh.TriangleCount <= 25000 ? 10 : mesh.TriangleCount <= 100000 ? 5 : 2;
            for (int p = 0; p < passes; ++p)
                r.BasicRemeshPass();
            result = copy;
            return "done";
        }
        // repair: the model with a hole of up to 8 triangles and 4 flipped faces, so that the repair has work
        var damaged = new DMesh3(mesh);
        int[] ids = damaged.TriangleIndices().ToArray();
        for (int i = 0; i < 4 && ids.Length > 100; ++i)
            damaged.ReverseTriOrientation(ids[(i + 1) * ids.Length / 7]);
        for (int i = 0; i < 8 && ids.Length > 100; ++i) {
            if (damaged.IsTriangle(ids[ids.Length / 2 + i]))
                damaged.RemoveTriangle(ids[ids.Length / 2 + i], true, false);
        }
        var repair = new MeshRobustRepair(damaged);
        bool ok = repair.Apply();
        result = damaged;
        return ok ? "repaired" : "refused";
    }

    static double PeakMemoryMB()
    {
        if (File.Exists("/proc/self/status")) {
            string line = File.ReadLines("/proc/self/status").FirstOrDefault(l => l.StartsWith("VmHWM:", StringComparison.Ordinal));
            if (line != null)
                return double.Parse(line.Split(' ', StringSplitOptions.RemoveEmptyEntries)[^2].Split('\t')[^1], Inv) / 1024.0;
        }
        return Process.GetCurrentProcess().PeakWorkingSet64 / 1048576.0;
    }

    static ulong MeshHash(DMesh3 m)
    {
        ulong h = 14695981039346656037UL;
        void Add(long v) { h = (h ^ (ulong)v) * 1099511628211UL; }
        if (m == null) return h;
        foreach (int v in m.VertexIndices()) {
            Vector3d p = m.GetVertex(v);
            Add(v); Add(BitConverter.DoubleToInt64Bits(p.x)); Add(BitConverter.DoubleToInt64Bits(p.y)); Add(BitConverter.DoubleToInt64Bits(p.z));
        }
        foreach (int t in m.TriangleIndices()) {
            Index3i i = m.GetTriangle(t);
            Add(t); Add(i.a); Add(i.b); Add(i.c);
        }
        return h;
    }
}
