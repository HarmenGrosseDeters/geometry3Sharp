// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using System.Text.Json;
using System.Text.Json.Nodes;
using System.Threading;
using g3;
using gs;

namespace OpenScadComparison
{
    public static class Program
    {
        public const long MaxCsgFileBytes = 16L * 1024 * 1024;

        public static int Main(string[] args)
        {
            if (args.Length == 0 || args[0] == "--help" || args[0] == "-h") {
                Console.WriteLine("Usage:");
                Console.WriteLine("  OpenScadComparison --canary");
                Console.WriteLine("  OpenScadComparison --selftest");
                Console.WriteLine("  OpenScadComparison --eval <input.csg> [--leaves <dir>] [--base <dir>] [--fn <n>] [--timeout-ms <ms>] [--output <mesh>] [--compare <ref.stl>] [--json <out.json>]");
                Console.WriteLine("  OpenScadComparison --compare <a.mesh> <b.mesh> [--json <out.json>]");
                return 0;
            }

            if (args[0] == "--linecompare" && args.Length >= 3) return LineJudge.Compare(ReadMesh(args[1]), ReadMesh(args[2]));
            if (args[0] == "--judgetest") return LineJudge.SelfTest();
            if (args[0] == "--canary") return CanaryAndSelfTest.RunCanary();
            if (args[0] == "--selftest") return CanaryAndSelfTest.RunSelfTest();

            if (args[0] == "--compare" && args.Length >= 3) {
                if (!TryGetOpt(args, 3, "--json", out string jsonOut, out string err)) {
                    Console.Error.WriteLine(err);
                    return 2;
                }
                if (!File.Exists(args[1]) || !File.Exists(args[2])) {
                    Console.Error.WriteLine("Comparison mesh file not found.");
                    return 2;
                }
                DMesh3 a = ReadMesh(args[1]);
                DMesh3 b = ReadMesh(args[2]);
                JsonObject report = CompareMeshes(a, b, CancellationToken.None);
                EmitJson(report, jsonOut);
                return 0;
            }

            if (args[0] == "--eval" && args.Length >= 2) {
                string csgPath = args[1];
                string leavesDir = null, baseDir = null, outMesh = null, compareRef = null, jsonOut = null;
                int fn = CsgEvaluator.DefaultSlices;
                int timeoutMs = 120_000;

                for (int i = 2; i < args.Length; ++i) {
                    string flag = args[i];
                    if (i + 1 >= args.Length) {
                        Console.Error.WriteLine($"Missing value for option '{flag}'.");
                        return 2;
                    }
                    string val = args[++i];
                    switch (flag) {
                        case "--leaves": leavesDir = val; break;
                        case "--base": baseDir = val; break;
                        case "--output": outMesh = val; break;
                        case "--compare": compareRef = val; break;
                        case "--json": jsonOut = val; break;
                        case "--fn":
                            if (!int.TryParse(val, out fn) || fn < 3 || fn > CsgEvaluator.MaxFn) {
                                Console.Error.WriteLine($"Invalid '--fn' value '{val}' (must be integer in 3..{CsgEvaluator.MaxFn}).");
                                return 2;
                            }
                            break;
                        case "--timeout-ms":
                            if (!int.TryParse(val, out timeoutMs) || timeoutMs < 0) {
                                Console.Error.WriteLine($"Invalid '--timeout-ms' value '{val}' (must be integer >= 0).");
                                return 2;
                            }
                            break;
                        default:
                            Console.Error.WriteLine($"Unknown option '{flag}'.");
                            return 2;
                    }
                }

                if (!File.Exists(csgPath)) {
                    Console.Error.WriteLine("CSG file not found.");
                    return 2;
                }
                long csgBytes = new FileInfo(csgPath).Length;
                if (csgBytes > MaxCsgFileBytes) {
                    Console.Error.WriteLine($"CSG file exceeds maximum size ({csgBytes} > {MaxCsgFileBytes} bytes).");
                    return 2;
                }
                if (compareRef != null && !File.Exists(compareRef)) {
                    Console.Error.WriteLine("Comparison reference mesh file not found.");
                    return 2;
                }

                string text = File.ReadAllText(csgPath);
                List<CsgNode> roots;
                try {
                    roots = CsgParser.ParseAll(text);
                } catch (FormatException e) {
                    EmitJson(new JsonObject {
                        ["status"] = "parse_error",
                        ["message"] = e.Message,
                    }, jsonOut);
                    return 1;
                }

                using var cts = timeoutMs > 0 ? new CancellationTokenSource(timeoutMs) : new CancellationTokenSource();
                var eval = new CsgEvaluator {
                    LeafDirectory = leavesDir,
                    BaseDirectory = baseDir ?? Path.GetDirectoryName(Path.GetFullPath(csgPath)),
                    DefaultFn = fn,
                    Cancellation = cts.Token,
                };
                EvalResult r = eval.Evaluate(roots);
                if (Environment.GetEnvironmentVariable("G3_PROFILE") == "1") {
                    for (int run = 1; run <= 3; ++run) {
                        if (run > 1) {
                            CsgEvaluator.Profile.Clear();
                            eval = new CsgEvaluator { LeafDirectory = leavesDir, BaseDirectory = eval.BaseDirectory, DefaultFn = fn, Cancellation = cts.Token };
                            r = eval.Evaluate(roots);
                        }
                        Console.Error.WriteLine($"DIAGTIME run={run} total={r.ElapsedMs} booleans={r.BooleanOps} " +
                            string.Join(" ", CsgEvaluator.Profile.Where(kv => kv.Value >= 0.5 && !kv.Key.EndsWith("_us")).Select(kv => $"{kv.Key}={kv.Value:F0}")));
                    }
                }

                var j = new JsonObject {
                    ["status"] = r.Status.ToString().ToLowerInvariant(),
                    ["message"] = r.Message,
                    ["clean"] = r.Status == EvalStatus.Ok ? (JsonNode)r.Clean : null,
                    ["not_clean_reason"] = r.NotCleanReason,
                    ["volume"] = Num(r.Volume),
                    ["area"] = Num(r.Area),
                    ["triangles"] = r.Triangles,
                    ["vertices"] = r.Vertices,
                    ["elapsed_ms"] = r.ElapsedMs,
                    ["leaf_count"] = r.LeafCount,
                    ["missing_leaves"] = r.MissingLeaves,
                    ["disabled_count"] = r.DisabledCount,
                    ["background_count"] = r.BackgroundCount,
                    ["debug_count"] = r.DebugCount,
                    ["root_override_count"] = r.RootOverrideCount,
                    ["boolean_ops"] = r.BooleanOps,
                    ["hull_ops"] = r.HullOps,
                    ["minkowski_ops"] = r.MinkowskiOps,
                    ["extrude_ops"] = r.ExtrudeOps,
                    ["revolve_ops"] = r.RevolveOps,
                    ["unsupported_counts"] = new JsonObject(r.UnsupportedCounts.Select(kv => new KeyValuePair<string, JsonNode>(kv.Key, kv.Value))),
                    ["warnings"] = new JsonArray(r.Warnings.Select(w => (JsonNode)w).ToArray()),
                };

                if (outMesh != null && r.Status == EvalStatus.Ok && r.Mesh != null)
                    StandardMeshWriter.WriteMesh(outMesh, r.Mesh, WriteOptions.Defaults);

                if (compareRef != null && r.Status == EvalStatus.Ok && r.Mesh != null) {
                    try {
                        DMesh3 refMesh = ReadMesh(compareRef);
                        j["comparison"] = CompareMeshes(r.Mesh, refMesh, cts.Token);
                    } catch (OperationCanceledException) {
                        j["status"] = "cancelled";
                        j["message"] = "comparison cancelled";
                        EmitJson(j, jsonOut);
                        return 1;
                    }
                }

                EmitJson(j, jsonOut);
                return r.Status == EvalStatus.Ok ? 0 : 1;
            }

            Console.Error.WriteLine("Invalid arguments. Use --help.");
            return 2;
        }

        static JsonObject CompareMeshes(DMesh3 g3Mesh, DMesh3 refMesh, CancellationToken cancel)
        {
            cancel.ThrowIfCancellationRequested();
            string g3Reason = MeshRobustRepair.NotCleanReason(g3Mesh, true);
            cancel.ThrowIfCancellationRequested();
            string refReason = MeshRobustRepair.NotCleanReason(refMesh, true);
            cancel.ThrowIfCancellationRequested();

            double g3Vol = CenteredVolume(g3Mesh);
            double refVol = CenteredVolume(refMesh);
            double volRelDiff = double.IsFinite(g3Vol) && double.IsFinite(refVol)
                ? (refVol != 0.0 ? Math.Abs(g3Vol - refVol) / Math.Abs(refVol) : (g3Vol == 0.0 ? 0.0 : double.NaN))
                : double.NaN;

            double hLower = double.NaN, hUpper = double.NaN;
            bool hConverged = false;
            if (g3Mesh.TriangleCount > 0 && refMesh.TriangleCount > 0) {
                var h = new MeshHausdorffDistance(g3Mesh, refMesh) {
                    CancelF = () => cancel.IsCancellationRequested,
                };
                if (h.Compute()) {
                    hLower = h.LowerBound;
                    hUpper = h.UpperBound;
                    hConverged = h.Converged;
                }
                cancel.ThrowIfCancellationRequested();
            }

            return new JsonObject {
                ["g3_clean"] = g3Reason == "",
                ["g3_not_clean_reason"] = g3Reason == "" ? null : g3Reason,
                ["ref_clean"] = refReason == "",
                ["ref_not_clean_reason"] = refReason == "" ? null : refReason,
                ["g3_volume"] = Num(g3Vol),
                ["ref_volume"] = Num(refVol),
                ["volume_rel_diff"] = Num(volRelDiff),
                ["hausdorff_lower"] = Num(hLower),
                ["hausdorff_upper"] = Num(hUpper),
                ["hausdorff_converged"] = hConverged,
                ["g3_triangles"] = g3Mesh.TriangleCount,
                ["ref_triangles"] = refMesh.TriangleCount,
            };
        }

        static double CenteredVolume(DMesh3 m)
        {
            if (m == null || m.TriangleCount == 0 || !m.IsClosed())
                return double.NaN;
            Vector3d center = MeshRepairMetrics.TriangleBounds(m).Center;
            return MeshMeasurements.VolumeArea(m, m.TriangleIndices(), vid => m.GetVertex(vid) - center).x;
        }

        static DMesh3 ReadMesh(string path)
        {
            var builder = new DMesh3Builder();
            var reader = new StandardMeshReader { MeshBuilder = builder };
            IOReadResult res = reader.Read(path, ReadOptions.Defaults);
            if (res.code != IOCode.Ok || builder.Meshes.Count == 0)
                throw new InvalidDataException($"failed to read mesh: {res.code} {res.message}");
            if (builder.Meshes.Count == 1)
                return builder.Meshes[0];
            var combined = new DMesh3();
            var ed = new MeshEditor(combined);
            foreach (DMesh3 m in builder.Meshes)
                ed.AppendMesh(m);
            return combined;
        }

        static bool TryGetOpt(string[] args, int startIdx, string flag, out string value, out string error)
        {
            value = null;
            error = null;
            for (int i = startIdx; i < args.Length; ++i) {
                if (args[i] != flag) {
                    error = $"Unknown option '{args[i]}'.";
                    return false;
                }
                if (i + 1 >= args.Length) {
                    error = $"Missing value for option '{flag}'.";
                    return false;
                }
                value = args[++i];
            }
            return true;
        }

        static JsonNode Num(double d) => double.IsFinite(d) ? JsonValue.Create(d) : null;

        static void EmitJson(JsonObject j, string path)
        {
            string text = j.ToJsonString(new JsonSerializerOptions { WriteIndented = true });
            if (path != null)
                File.WriteAllText(path, text + Environment.NewLine);
            Console.WriteLine(text);
        }
    }
}
