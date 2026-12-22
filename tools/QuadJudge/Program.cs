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
        const string Usage = "usage: quad_judge <default|retries> <input_mesh> <edge_rel>\n       quad_judge external <input_mesh> <edge_rel> <quad_output.obj>\n       quad_judge canary";

        static int Main(string[] args)
        {
            string mode = args.Length > 0 ? args[0] : "";
            if (mode == "canary") return Canary() + CoarsenCanary();
            if (mode == "coarsen-canary") return CoarsenCanary();
            bool external = mode == "external";
            if ((!external && mode != "default" && mode != "retries" && mode != "coarsen") || args.Length != (external ? 4 : 3)
                || !double.TryParse(args[2], NumberStyles.Float, CultureInfo.InvariantCulture, out double rel) || !(rel > 0 && rel < 1)) {
                Console.Error.WriteLine(Usage);
                return 2;
            }
            var row = new Dictionary<string, object> { ["id"] = Path.GetFileNameWithoutExtension(args[1]), ["tool"] = mode, ["clean"] = false };
            try {
                if (mode == "coarsen") Coarsen(StandardMeshReader.ReadMesh(args[1]), rel, row); else Run(mode, args, rel, row);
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

        /// <summary> a clean but too fine quad mesh, coarsened to the requested density and judged </summary>
        static void Coarsen(DMesh3 mesh, double rel, Dictionary<string, object> row)
        {
            double edge = rel * mesh.GetBounds().DiagonalLength;
            row["q_status"] = "NoCleanFineMesh"; row["in_tris"] = mesh.TriangleCount;
            var wt = new MeshWallThickness(mesh) { Method = MeshWallThickness.Methods.InscribedSphere, ComputeVertices = false };
            double adapted = 0;
            if (wt.Compute()) {
                var th = new List<(double T, double A)>(); double total = 0;
                foreach (int t in mesh.TriangleIndices()) { double w = wt.TriangleThickness[t], a = mesh.GetTriArea(t); if (w > 0 && !double.IsInfinity(w)) { th.Add((w, a)); total += a; } }
                th.Sort(); double sum = 0;
                foreach (var x in th) { sum += x.A; if (sum >= 0.05 * total) { adapted = Math.Min(edge, Math.Max(2 * x.T, 0.01 * edge / rel)); break; } }
            }
            DPolyMesh fine = null; var tries = new List<string>(); row["tries"] = tries;
            var sw = Stopwatch.StartNew();
            foreach (string name in new[] { "ladder", "adapted", "half" }) {
                var qr = new QuadRemesher(mesh) { TargetEdgeLength = name == "adapted" ? adapted : name == "half" ? 0.5 * edge : edge };
                if (name == "adapted" && !(adapted > 0 && adapted < 0.97 * edge)) continue;
                if (name == "ladder") qr.RetryFinerScales = qr.RetryAdaptedEdge = qr.RetryAlignCreases = qr.FeaturePreservingRemeshedCopy = true;
                bool ok = qr.Compute() == QuadRemeshStatus.Success;
                var j = new QuadJudge(); if (ok) j.Compute(mesh, qr.Result, edge);
                tries.Add(name + " " + (ok ? qr.Result.FaceCount + " folded " + j.FoldedFaces + " h " + j.Hausdorff.ToString("0.##", CultureInfo.InvariantCulture) + (j.Clean ? " clean" : "") : "refused"));
                if (!ok || !j.Clean) continue;
                fine = qr.Result; row["target_faces"] = Math.Round(j.TargetFaces, 1); row["fine_at_density"] = j.AtDensity; row["fine_faces"] = fine.FaceCount; row["fine_h"] = Number(j.Hausdorff);
                if (!j.AtDensity || name == "half") break;
            }
            row["t_fine_ms"] = sw.ElapsedMilliseconds;
            if (fine == null) return;
            Console.WriteLine(JsonSerializer.Serialize(row));
            sw.Restart();
            QuadCoarsen c = QuadCoarsen.Checked(mesh, fine, edge, (int)Math.Ceiling(1.0 * Convert.ToDouble(row["target_faces"])), 8, out int attempts);
            row["attempts"] = attempts;
            row["t_total_ms"] = sw.ElapsedMilliseconds;
            row["collapses"] = c.Collapses; row["no_topology"] = c.RefusedTopology; row["no_shape"] = c.RefusedShape; row["no_distance"] = c.RefusedDistance; row["rings"] = c.RingsGone; row["no_turn"] = c.RefusedTurn; row["rotations"] = c.Rotations;
            row["q_status"] = "Success";
            Judge(mesh, c.Result(), edge, row);
            row["judge_status"] = "Success";
        }

        /// <summary> known gains: a sphere, a box and a thin plate meshed about four times too fine must come out clean at the requested density </summary>
        static int CoarsenCanary()
        {
            bool all = true; QuadCoarsen.Verbose = true;
            DMesh3 Box(double x, double y, double z, int n) { var g = new GridBox3Generator { Box = new Box3d(Vector3d.Zero, new Vector3d(x, y, z)), EdgeVertices = n, NoSharedVertices = false }; return g.Generate().MakeDMesh(); }
            foreach (var (name, m, rel) in new[] { ("sphere", new Sphere3Generator_NormalizedCube { Radius = 1, EdgeVertices = 24 }.Generate().MakeDMesh(), 0.08), ("box", Box(1, 0.8, 0.6, 12), 0.08), ("plate", Box(1, 1, 0.03, 20), 0.08) }) {
                var row = new Dictionary<string, object> { ["id"] = name };
                double edge = rel * m.GetBounds().DiagonalLength;
                foreach (double fine in new[] { 0.5, 0.45, 0.4, 0.35, 0.3, 0.25 }) {
                    var qr = new QuadRemesher(m) { TargetEdgeLength = fine * edge };
                    if (qr.Compute() != QuadRemeshStatus.Success) continue;
                    var j = new QuadJudge(); j.Compute(m, qr.Result, edge);
                    if (!j.Clean) continue;
                    var sw = Stopwatch.StartNew(); QuadCoarsen c = QuadCoarsen.Checked(m, qr.Result, edge, (int)Math.Ceiling(j.TargetFaces), 8, out int split);
                    var k = new QuadJudge(); k.Compute(m, c.Result(), edge);
                    row["fine"] = fine; row["faces"] = qr.Result.FaceCount + " > (attempts " + split + ") " + c.FaceCount + " of " + Math.Round(j.TargetFaces); row["clean"] = k.Clean; row["at_density"] = k.AtDensity; row["folded"] = k.FoldedFaces + " c" + k.CrossedFaces + " a" + k.AgainstInput + " l" + k.LayeredTriangles + " deg" + k.DegenerateFaces; row["h"] = Number(k.Hausdorff); row["fine_h"] = Number(j.Hausdorff);
                    row["refused"] = c.RefusedTopology + " " + c.RefusedShape + " " + c.RefusedDistance + " " + c.RefusedTurn + " rings " + c.RingsGone; row["ms"] = sw.ElapsedMilliseconds; row["irregular"] = k.Metrics?.IrregularVertices; if (k.Metrics != null) { row["corner"] = Math.Round(PolyMeshMetrics.Percentile(k.Metrics.CornerDeviations, 0.95), 1); row["corner50"] = Math.Round(PolyMeshMetrics.Percentile(k.Metrics.CornerDeviations, 0.5), 1); }
                    break;
                }
                bool good = row.TryGetValue("clean", out object cl) && (bool)cl && (bool)row["at_density"];
                all &= good;
                Console.WriteLine(JsonSerializer.Serialize(row));
            }
            Console.WriteLine("coarsen canary " + (all ? "ok" : "FAILED"));
            return all ? 0 : 1;
        }

        static void Run(string mode, string[] args, double rel, Dictionary<string, object> row)
        {
            DMesh3 mesh = StandardMeshReader.ReadMesh(args[1]);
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
                var qr = new QuadRemesher(mesh) { TargetEdgeLength = edge };
                if (mode == "retries") qr.RetryFinerScales = qr.RetryAdaptedEdge = qr.RetryAlignCreases = qr.FeaturePreservingRemeshedCopy = true;   // the ladder of run 49402455027
                var sw = Stopwatch.StartNew();
                success = qr.Compute() == QuadRemeshStatus.Success;
                row["t_total_ms"] = sw.ElapsedMilliseconds;
                row["q_status"] = qr.Status.ToString();
                row["q_error"] = qr.Error == null ? "" : qr.Error.Substring(0, Math.Min(160, qr.Error.Length));
                row["q_finer"] = qr.FinerScale; row["q_adapted"] = qr.AdaptedEdgeLength / edge; row["q_rung"] = qr.AlignCreasesRung;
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
