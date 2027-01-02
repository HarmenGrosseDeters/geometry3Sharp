// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Globalization;
using System.IO;
using System.Text.Json;
using g3;
using gs;

namespace QuadJudging
{
    /// <summary> Runs QuadRemesher (default options or with its retries) or reads the output of another quad tool, and prints one JSON row with the verdict of QuadJudge. </summary>
    static class Program
    {
        const string Usage = "usage: quad_judge <default|retries|plain> <input_mesh> <edge_rel>\n       quad_judge external <input_mesh> <edge_rel> <quad_output.obj>\n       quad_judge canary";

        static int Main(string[] args)
        {
            string mode = args.Length > 0 ? args[0] : "";
            if (mode == "canary") return Canary();
            bool external = mode == "external";
            if ((!external && mode != "default" && mode != "retries" && mode != "plain" && mode != "crease") || args.Length != (external ? 4 : 3)
                || !double.TryParse(args[2], NumberStyles.Float, CultureInfo.InvariantCulture, out double rel) || !(rel > 0 && rel < 1)) {
                Console.Error.WriteLine(Usage);
                return 2;
            }
            var row = new Dictionary<string, object> { ["id"] = Path.GetFileNameWithoutExtension(args[1]), ["tool"] = mode, ["clean"] = false };
            try {
                Run(mode, args, rel, row);
            } catch (Exception ex) {
                row["q_status"] = "Exception";
                row["q_error"] = ex.GetType().Name + ": " + ex.Message;
            }
            Console.WriteLine(JsonSerializer.Serialize(row));
            return 0;
        }

        /// <summary> a sphere judged against itself is clean, and every fold put into it is found; exit code 1 otherwise, so that a broken judge stops a run before it starts </summary>
        static int Canary()
        {
            DMesh3 sphere = new Sphere3Generator_NormalizedCube { Radius = 1, EdgeVertices = 16 }.Generate().MakeDMesh();
            var faces = new DPolyMesh();
            foreach (int v in sphere.VertexIndices()) faces.AppendVertex(sphere.GetVertex(v));
            foreach (int t in sphere.TriangleIndices()) { Index3i tv = sphere.GetTriangle(t); faces.AppendFace(new[] { tv.a, tv.b, tv.c }, 0); }
            var j = new QuadJudge();
            j.Compute(sphere, faces, 0.1);
            QuadJudge.InjectedFolds(sphere, faces, 0.1, 20, 1, out int injected, out int found);
            bool ok = j.Clean && injected >= 10 && found == injected;
            Console.WriteLine("judge canary: clean " + j.Clean + ", folds found " + found + " of " + injected + ", " + (ok ? "ok" : "FAILED"));
            return ok ? 0 : 1;
        }

        static void Run(string mode, string[] args, double rel, Dictionary<string, object> row)
        {
            DMesh3 mesh = StandardMeshReader.ReadMergedMesh(args[1]);
            if (mesh == null || mesh.TriangleCount == 0) { row["q_status"] = "ReadFailed"; return; }
            double edge = rel * mesh.GetBounds().DiagonalLength;
            row["in_tris"] = mesh.TriangleCount;
            row["in_euler"] = mesh.VertexCount - mesh.EdgeCount + mesh.TriangleCount;
            if (mode == "plain" || mode == "crease") {
                Measures.Classify(mesh, edge, row);
                row["q_status"] = "NotFinished";   // if the remeshing is killed, the row keeps the class of the model
                Console.WriteLine(JsonSerializer.Serialize(row));
                Console.Out.Flush();
            }

            DPolyMesh result;
            bool success;
            if (mode == "external") {
                IOReadResult read = PolyMeshIO.ReadFile(args[3], ReadOptions.Defaults, out result);
                success = read.code == IOCode.Ok && result != null;
                row["q_status"] = success ? "Success" : "ReadFailed";
            } else {
                QuadRemesher qr = mode == "plain" || mode == "crease"
                    ? new QuadRemesher(mesh) { TargetEdgeLength = edge, PreserveCreases = mode == "crease" }   // all defaults on
                    : new QuadRemesher(mesh) { TargetEdgeLength = edge, ResultCheck = QuadResultCheckMode.Off, RemeshedCopyKeepsWalls = false };   // (the check is this tool's; the arms stay those of run 50935841871)
                if (mode == "retries") qr.RetryFinerScales = qr.RetryAdaptedEdge = qr.RetryAlignCreases = qr.FeaturePreservingRemeshedCopy = true;   // the ladder of run 49402455027
                var sw = Stopwatch.StartNew();
                success = qr.Compute() == QuadRemeshStatus.Success;
                row["t_total_ms"] = sw.ElapsedMilliseconds;
                row["q_status"] = qr.Status.ToString();
                row["q_error"] = qr.Error == null ? "" : qr.Error.Substring(0, Math.Min(160, qr.Error.Length));
                row["q_finer"] = qr.FinerScale; row["q_adapted"] = qr.AdaptedEdgeLength / edge; row["q_rung"] = qr.AlignCreasesRung;
                if (mode == "plain" || mode == "crease") {
                    row["q_self_int"] = qr.SelfIntersections;
                    row["q_volume_ratio"] = double.IsNaN(qr.VolumeRatio) ? (object)"" : qr.VolumeRatio;
                }
                result = qr.Result;
                string keep = Environment.GetEnvironmentVariable("QUAD_JUDGE_KEEP");
                if (keep != null && result != null) {
                    using var w = new StreamWriter(Path.Combine(keep, Path.GetFileNameWithoutExtension(args[1]) + "_" + mode + ".obj"));
                    for (int v = 0; v < result.VertexCount; ++v) { var p = result.GetVertex(v); w.WriteLine(string.Format(CultureInfo.InvariantCulture, "v {0:R} {1:R} {2:R}", p.x, p.y, p.z)); }
                    for (int f = 0; f < result.FaceCount; ++f) w.WriteLine("f " + string.Join(" ", Array.ConvertAll(result.GetFace(f), i => i + 1)));
                }
            }
            if (!success) return;   // a refusal is not judged
            Measures.Result(mesh, result, edge, row);

            // the row without a verdict first: if the judge fails or runs out of time, the result still counts as closed and as not judged
            row["judge_status"] = "NotFinished";
            Console.WriteLine(JsonSerializer.Serialize(row));
            Console.Out.Flush();
            // the judge has its own time limit, the same for every tool, whatever the remeshing took
            using var limit = int.TryParse(Environment.GetEnvironmentVariable("QUAD_JUDGE_TIMEOUT_S"), out int seconds) && seconds > 0
                ? new System.Threading.Timer(_ => Environment.Exit(0), null, seconds * 1000L, System.Threading.Timeout.Infinite) : null;
            try {
                Judge(mesh, result, edge, row);
                row["judge_status"] = "Success";
            } catch (Exception ex) {
                row["judge_status"] = ex.GetType().Name;
                row["clean"] = false;
            }
        }

        static void Judge(DMesh3 mesh, DPolyMesh result, double edge, Dictionary<string, object> row)
        {
            var swJudge = Stopwatch.StartNew();
            var j = new QuadJudge();
            j.Compute(mesh, result, edge);
            row["target_faces"] = Math.Round(j.TargetFaces, 1);
            row["finite"] = j.Finite;
            row["clean"] = j.Clean; row["at_density"] = j.AtDensity;
            if (j.Metrics == null || !j.Finite) return;
            PolyMeshMetrics pm = j.Metrics;
            row["faces"] = pm.Faces; row["verts"] = pm.Vertices; row["quads"] = pm.Quads; row["irregular"] = pm.IrregularVertices;
            row["manifold"] = pm.IsManifold; row["boundary_v"] = pm.BoundaryVertices;
            if (pm.CornerDeviations.Length > 0) row["corner_p95"] = PolyMeshMetrics.Percentile(pm.CornerDeviations, 0.95);
            if (pm.Aspects.Length > 0) row["aspect_p95"] = PolyMeshMetrics.Percentile(pm.Aspects, 0.95);
            row["tri_closed"] = j.TriClosed; row["topo_ok"] = j.TopologyOk; row["orient_ok"] = j.OrientationOk;
            row["folded"] = j.FoldedFaces; row["fold_crossed"] = j.CrossedFaces; row["fold_against"] = j.AgainstInput; row["fold_layers"] = j.LayeredTriangles;
            row["layers_no_turn"] = j.LayeredWithoutTurn; row["against_nearest"] = j.AgainstNearest; row["concave"] = j.ConcaveQuads; row["degenerate"] = j.DegenerateFaces; row["self_int"] = j.SelfIntersections;
            row["fold_layers_tight"] = j.LayeredTight; row["layer_notes"] = j.LayeredNotes;
            row["h"] = Number(j.Hausdorff); row["h_out_in"] = Number(j.HausdorffOutToIn); row["h_in_out"] = Number(j.HausdorffInToOut);
            row["t_judge_ms"] = swJudge.ElapsedMilliseconds;
            if (j.Clean) {
                row["judge_status"] = "Success";   // the verdict stands without the control below
                Console.WriteLine(JsonSerializer.Serialize(row));
                QuadJudge.InjectedFolds(mesh, result, edge, 20, 1, out int injected, out int found);
                row["inj"] = injected; row["inj_found"] = found;
            }
        }

        static object Number(double x) => double.IsFinite(x) ? Math.Round(x, 4) : (object)null;
    }
}
