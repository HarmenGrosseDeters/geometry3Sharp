using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Security.Cryptography;
using System.Text;
using System.Text.Json;
using g3;
using gs;

namespace ParallelReadingsTrial
{
    static class Program
    {
        static int Main(string[] args)
        {
            if (args.Length == 0 || args[0] == "--help")
            {
                Console.WriteLine("Usage:");
                Console.WriteLine("  ParallelReadingsTrial canary");
                Console.WriteLine("  ParallelReadingsTrial repair <meshPath> <serial|parallel> <threads:1|2|4> [--max-tris N] [--timeout-s S]");
                return args.Length == 0 ? 2 : 0;
            }

            if (args[0] == "canary")
                return RunCanary();

            if (args[0] == "repair")
            {
                if (args.Length < 4)
                {
                    Console.Error.WriteLine("repair requires <meshPath> <serial|parallel> <threads>");
                    return 2;
                }
                string path = args[1];
                string mode = args[2];
                if (mode != "serial" && mode != "parallel")
                {
                    Console.Error.WriteLine("mode must be serial or parallel");
                    return 2;
                }
                if (!int.TryParse(args[3], out int threads) || (threads != 1 && threads != 2 && threads != 4))
                {
                    Console.Error.WriteLine("threads must be 1, 2, or 4");
                    return 2;
                }
                int maxTris = 150000;
                double timeoutS = 120.0;
                for (int i = 4; i < args.Length; ++i)
                {
                    if (args[i] == "--max-tris" && i + 1 < args.Length) maxTris = int.Parse(args[++i], CultureInfo.InvariantCulture);
                    else if (args[i] == "--timeout-s" && i + 1 < args.Length) timeoutS = double.Parse(args[++i], CultureInfo.InvariantCulture);
                }
                return RunRepair(path, mode == "parallel", threads, maxTris, timeoutS);
            }

            Console.Error.WriteLine("Unknown command: " + args[0]);
            return 2;
        }

        static int RunCanary()
        {
            DMesh3 MakeBox(Vector3d min, Vector3d max)
            {
                var m = new GridBox3Generator { Box = new Box3d(0.5 * (min + max), 0.5 * (max - min)), EdgeVertices = 2 }.Generate().MakeDMesh();
                new MergeCoincidentEdges(m).Apply();
                return new DMesh3(m, true);
            }
            DMesh3 a = MakeBox(Vector3d.Zero, Vector3d.One);
            DMesh3 b = MakeBox(new Vector3d(0.5, 0, 0), new Vector3d(1.5, 1, 1));
            var op = new ExactMeshBoolean(a, b, ExactMeshBoolean.Operations.Union);
            bool ok = op.Compute();
            if (!ok || op.Status != ExactMeshBoolean.BooleanStatus.Success || op.Result == null)
            {
                Console.Error.WriteLine("CANARY FAIL: boolean failed status=" + op.Status);
                return 1;
            }
            bool closed = op.Result.IsClosed();
            bool valid = op.Result.CheckValidity(false, FailMode.ReturnOnly);
            double vol = MeshMeasurements.VolumeArea(op.Result, op.Result.TriangleIndices(), op.Result.GetVertex).x;
            if (!closed || !valid || double.IsNaN(vol) || Math.Abs(vol - 1.5) > 1e-9)
            {
                Console.Error.WriteLine(string.Format(CultureInfo.InvariantCulture,
                    "CANARY FAIL: vol={0:R} closed={1} valid={2}", vol, closed, valid));
                return 1;
            }
            Console.WriteLine(string.Format(CultureInfo.InvariantCulture,
                "CANARY PASS: union of two unit boxes vol={0:F9} (expected 1.5), closed=True, valid=True", vol));
            return 0;
        }

        static DMesh3 LoadMesh(string path)
        {
            try
            {
                return StandardMeshReader.ReadMergedMesh(path);
            }
            catch
            {
                return null;
            }
        }

        static string HashMesh(DMesh3 m)
        {
            if (m == null) return "NULL";
            using (var sha = SHA256.Create())
            using (var ms = new MemoryStream())
            using (var bw = new BinaryWriter(ms))
            {
                bw.Write(m.VertexCount);
                bw.Write(m.TriangleCount);
                bw.Write(m.EdgeCount);
                bw.Write(m.MaxVertexID);
                bw.Write(m.MaxTriangleID);
                foreach (int v in m.VertexIndices())
                {
                    bw.Write(v);
                    Vector3d p = m.GetVertex(v);
                    bw.Write(BitConverter.DoubleToInt64Bits(p.x));
                    bw.Write(BitConverter.DoubleToInt64Bits(p.y));
                    bw.Write(BitConverter.DoubleToInt64Bits(p.z));
                }
                foreach (int t in m.TriangleIndices())
                {
                    bw.Write(t);
                    Index3i tv = m.GetTriangle(t);
                    bw.Write(tv.a);
                    bw.Write(tv.b);
                    bw.Write(tv.c);
                }
                bw.Flush();
                byte[] digest = sha.ComputeHash(ms.ToArray());
                return Convert.ToHexString(digest).Substring(0, 16);
            }
        }

        static long ReadVmHwmBytes()
        {
            try
            {
                if (File.Exists("/proc/self/status"))
                {
                    foreach (string line in File.ReadLines("/proc/self/status"))
                    {
                        if (line.StartsWith("VmHWM:", StringComparison.Ordinal))
                        {
                            string[] parts = line.Split(new[] { ' ', '\t' }, StringSplitOptions.RemoveEmptyEntries);
                            if (parts.Length >= 2 && long.TryParse(parts[1], NumberStyles.Integer, CultureInfo.InvariantCulture, out long kb))
                                return kb * 1024L;
                        }
                    }
                }
            }
            catch { }
            return Process.GetCurrentProcess().PeakWorkingSet64;
        }

        static readonly System.Reflection.FieldInfo FMaxThreads = typeof(gParallel).GetField("MaxThreadsOnThisThread", System.Reflection.BindingFlags.NonPublic | System.Reflection.BindingFlags.Static);
        static readonly System.Reflection.FieldInfo FParReadings = typeof(MeshRobustRepair).GetField("ParallelReadings", System.Reflection.BindingFlags.NonPublic | System.Reflection.BindingFlags.Instance);
        static readonly System.Reflection.FieldInfo FParMaxTris = typeof(MeshRobustRepair).GetField("ParallelReadingsMaxTriangles", System.Reflection.BindingFlags.NonPublic | System.Reflection.BindingFlags.Instance);

        static T GetProp<T>(object obj, string name)
        {
            var p = obj.GetType().GetProperty(name, System.Reflection.BindingFlags.NonPublic | System.Reflection.BindingFlags.Public | System.Reflection.BindingFlags.Instance);
            return p != null ? (T)p.GetValue(obj) : default(T);
        }

        static int RunRepair(string path, bool parallel, int threads, int maxTris, double timeoutS)
        {
            DMesh3 mesh = LoadMesh(path);
            if (mesh == null || mesh.TriangleCount == 0)
            {
                Console.WriteLine(JsonSerializer.Serialize(new { parse_ok = false, tris = 0 }));
                return 0;
            }
            int inTris = mesh.TriangleCount;
            int inVerts = mesh.VertexCount;
            if (inTris > maxTris)
            {
                Console.WriteLine(JsonSerializer.Serialize(new { parse_ok = true, in_verts = inVerts, in_tris = inTris, skipped_large = true }));
                return 0;
            }
            var repair = new MeshRobustRepair(mesh);
            FParReadings.SetValue(repair, parallel);
            FParMaxTris.SetValue(repair, maxTris);
            var limitSw = Stopwatch.StartNew();
            repair.CancelF = () => limitSw.Elapsed.TotalSeconds > timeoutS;

            int prevMax = (int)FMaxThreads.GetValue(null);
            bool ok = false;
            double ms = 0;
            bool timedOut = false;
            string error = null;
            try
            {
                FMaxThreads.SetValue(null, threads);
                GC.Collect();
                GC.WaitForPendingFinalizers();
                GC.Collect();
                var sw = Stopwatch.StartNew();
                ok = repair.Apply();
                sw.Stop();
                ms = sw.Elapsed.TotalMilliseconds;
                timedOut = limitSw.Elapsed.TotalSeconds > timeoutS;
            }
            catch (Exception ex)
            {
                error = ex.ToString();
            }
            finally
            {
                FMaxThreads.SetValue(null, prevMax);
            }

            long peakBytes = ReadVmHwmBytes();
            var result = new
            {
                parse_ok = true,
                mode = parallel ? "parallel" : "serial",
                threads,
                in_verts = inVerts,
                in_tris = inTris,
                apply_ok = ok,
                timed_out = timedOut,
                error,
                ms = Math.Round(ms, 3),
                peak_mb = Math.Round(peakBytes / (1024.0 * 1024.0), 2),
                full_ran = GetProp<bool>(repair, "FullReadingRan"),
                used_full = repair.UsedFullReading,
                second_skipped = GetProp<bool>(repair, "SecondReadingSkipped"),
                par_launched = GetProp<bool>(repair, "ParallelReadingsLaunched"),
                par_cancelled = GetProp<bool>(repair, "ParallelReadingsCancelledSecond"),
                resolves_asked = GetProp<int>(repair, "ResolvesAsked"),
                resolves_kept = GetProp<int>(repair, "ResolvesKept"),
                roundings_kept = GetProp<int>(repair, "RoundingsKept"),
                result_path = repair.ResultPath.ToString(),
                result_reason = repair.ResultReason ?? "",
                exact_reason = repair.ExactResolveReason ?? "",
                out_verts = repair.Mesh != null ? repair.Mesh.VertexCount : 0,
                out_tris = repair.Mesh != null ? repair.Mesh.TriangleCount : 0,
                mesh_hash = HashMesh(repair.Mesh),
                phases = repair.PhaseMilliseconds
            };
            Console.WriteLine(JsonSerializer.Serialize(result));
            return 0;
        }
    }
}
