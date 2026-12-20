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

            if (args[0] == "--canary") return CanaryAndSelfTest.RunCanary();
            if (args[0] == "--selftest") return CanaryAndSelfTest.RunSelfTest();

            if (args[0] == "--compare" && args.Length >= 3) {
                string jsonOut = GetOpt(args, "--json");
                DMesh3 a = ReadMesh(args[1]);
                DMesh3 b = ReadMesh(args[2]);
                JsonObject report = CompareMeshes(a, b);
                EmitJson(report, jsonOut);
                return 0;
            }

            if (args[0] == "--eval" && args.Length >= 2) {
                string csgPath = args[1];
                string leavesDir = GetOpt(args, "--leaves");
                string baseDir = GetOpt(args, "--base");
                string outMesh = GetOpt(args, "--output");
                string compareRef = GetOpt(args, "--compare");
                string jsonOut = GetOpt(args, "--json");
                int fn = int.TryParse(GetOpt(args, "--fn"), out int f) && f >= 3 ? f : CsgEvaluator.DefaultSlices;
                int timeoutMs = int.TryParse(GetOpt(args, "--timeout-ms"), out int t) && t >= 0 ? t : 120_000;

                if (!File.Exists(csgPath)) {
                    Console.Error.WriteLine("CSG file not found.");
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

                if (compareRef != null && r.Status == EvalStatus.Ok && r.Mesh != null && File.Exists(compareRef)) {
                    DMesh3 refMesh = ReadMesh(compareRef);
                    j["comparison"] = CompareMeshes(r.Mesh, refMesh);
                }

                EmitJson(j, jsonOut);
                return r.Status == EvalStatus.Ok ? 0 : 1;
            }

            Console.Error.WriteLine("Invalid arguments. Use --help.");
            return 2;
        }

        static JsonObject CompareMeshes(DMesh3 g3Mesh, DMesh3 refMesh)
        {
            string g3Reason = MeshRobustRepair.NotCleanReason(g3Mesh, true);
            string refReason = MeshRobustRepair.NotCleanReason(refMesh, true);

            double g3Vol = CenteredVolume(g3Mesh);
            double refVol = CenteredVolume(refMesh);
            double volRelDiff = double.IsFinite(g3Vol) && double.IsFinite(refVol)
                ? Math.Abs(g3Vol - refVol) / Math.Max(Math.Abs(refVol), 1e-12)
                : double.NaN;

            double hLower = double.NaN, hUpper = double.NaN;
            bool hConverged = false;
            if (g3Mesh.TriangleCount > 0 && refMesh.TriangleCount > 0) {
                var h = new MeshHausdorffDistance(g3Mesh, refMesh);
                if (h.Compute()) {
                    hLower = h.LowerBound;
                    hUpper = h.UpperBound;
                    hConverged = h.Converged;
                }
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

        static string GetOpt(string[] args, string flag)
        {
            for (int i = 0; i + 1 < args.Length; ++i) {
                if (args[i] == flag)
                    return args[i + 1];
            }
            return null;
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
