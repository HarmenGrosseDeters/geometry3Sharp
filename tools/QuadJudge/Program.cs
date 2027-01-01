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
            if ((!external && mode != "default" && mode != "retries" && mode != "plain") || args.Length != (external ? 4 : 3)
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

            DPolyMesh result;
            bool success;
            if (mode == "external") {
                IOReadResult read = PolyMeshIO.ReadFile(args[3], ReadOptions.Defaults, out result);
                success = read.code == IOCode.Ok && result != null;
                row["q_status"] = success ? "Success" : "ReadFailed";
            } else {
                // MEASUREMENT ONLY (re-review of PR 4811, not for master): plain defaults, with and without the new fallbacks, in one process
                var f = typeof(QuadRemesher).GetField("EnabledCleanFallbacks", System.Reflection.BindingFlags.NonPublic | System.Reflection.BindingFlags.Instance);
                string H(DPolyMesh m) { if (m == null) return "null"; using var sha = System.Security.Cryptography.SHA256.Create(); using var ms = new MemoryStream(); using var w = new BinaryWriter(ms);
                    for (int v = 0; v < m.VertexCount; ++v) { var p = m.GetVertex(v); w.Write(p.x); w.Write(p.y); w.Write(p.z); } for (int k = 0; k < m.FaceCount; ++k) foreach (int i in m.GetFace(k)) w.Write(i); w.Flush(); return Convert.ToHexString(sha.ComputeHash(ms.ToArray())).Substring(0, 12); }
                var warm = new TrivialBox3Generator { Box = new Box3d(Vector3d.Zero, new Vector3d(0.6, 0.6, 0.01)) }.Generate().MakeDMesh();
                new QuadRemesher(warm) { TargetEdgeLength = 0.2 }.Compute();
                var off = new QuadRemesher(mesh) { TargetEdgeLength = edge };
                f.SetValue(off, Enum.ToObject(f.FieldType, 0));
                var sw0 = Stopwatch.StartNew(); off.Compute(); row["off_ms"] = sw0.ElapsedMilliseconds;
                bool offOk = off.Status == QuadRemeshStatus.Success && off.NotCleanReason == null;
                if (offOk) { var j0 = new QuadJudge(); j0.Compute(mesh, off.Result, edge); offOk = j0.Clean && j0.AtDensity; }
                row["off_clean"] = offOk; row["off_status"] = off.Status.ToString(); row["off_si"] = off.SelfIntersections; row["off_hash"] = H(off.Result); row["off_reason"] = off.NotCleanReason ?? "";
                var tags = new System.Collections.Generic.List<string>();
                var qr = new QuadRemesher(mesh) { TargetEdgeLength = edge };
                typeof(QuadRemesher).GetField("CleanFallbackResultProbe", System.Reflection.BindingFlags.NonPublic | System.Reflection.BindingFlags.Instance).SetValue(qr, (Action<string, int>)((t, si) => tags.Add(t + ":" + si)));
                var sw = Stopwatch.StartNew();
                success = qr.Compute() == QuadRemeshStatus.Success;
                row["ms"] = sw.ElapsedMilliseconds; row["hash"] = H(qr.Result); row["fb"] = string.Join(" ", tags); row["reason"] = qr.NotCleanReason ?? "";
                row["q_status"] = qr.Status.ToString(); row["q_self_int"] = qr.SelfIntersections;
                result = qr.Result;
            }
            if (!success) return;   // a refusal is not judged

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
