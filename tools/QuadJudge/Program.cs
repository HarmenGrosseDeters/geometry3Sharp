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
            if (mode == "canary") return Canary();
            bool external = mode == "external";
            if ((!external && mode != "default" && mode != "retries" && mode != "creases" && mode != "alts") || args.Length != (external ? 4 : 3)
                || !double.TryParse(args[2], NumberStyles.Float, CultureInfo.InvariantCulture, out double rel) || !(rel > 0 && rel < 1)) {
                Console.Error.WriteLine(Usage);
                return 2;
            }
            var row = new Dictionary<string, object> { ["id"] = Path.GetFileNameWithoutExtension(args[1]), ["tool"] = mode, ["clean"] = false };
            try {
                Run(mode, args, rel, row);
                if (mode == "alts" && Equals(row["q_status"], "Success")) Alternatives(args[1], rel, row);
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
                if (mode == "creases") qr.PreserveCreases = true;
                if (mode == "retries") qr.RetryFinerScales = qr.RetryAdaptedEdge = qr.RetryAlignCreases = qr.FeaturePreservingRemeshedCopy = true;   // the ladder of run 49402455027
                var sw = Stopwatch.StartNew();
                success = qr.Compute() == QuadRemeshStatus.Success;
                row["t_total_ms"] = sw.ElapsedMilliseconds;
                row["q_status"] = qr.Status.ToString();
                row["q_error"] = qr.Error == null ? "" : qr.Error.Substring(0, Math.Min(160, qr.Error.Length));
                row["q_finer"] = qr.FinerScale; row["q_adapted"] = qr.AdaptedEdgeLength / edge; row["q_rung"] = qr.AlignCreasesRung;
                result = qr.Result;
            }
            last = result;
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

        /// <summary> why the default result is far off, and what other settings give on the same input (each judged against the edge that was asked for) </summary>
        static void Alternatives(string file, double rel, Dictionary<string, object> row)
        {
            DMesh3 mesh = StandardMeshReader.ReadMesh(file);
            double edge = rel * mesh.GetBounds().DiagonalLength;
            Missing(mesh, last, edge, row);
            Console.WriteLine(JsonSerializer.Serialize(row));
            var wt = new MeshWallThickness(mesh) { Method = MeshWallThickness.Methods.InscribedSphere, ComputeVertices = false };
            double adapted = 0;
            if (wt.Compute()) {
                var th = new List<(double T, double A)>(); double total = 0;
                foreach (int t in mesh.TriangleIndices()) { double w = wt.TriangleThickness[t], a = mesh.GetTriArea(t); if (w > 0 && !double.IsInfinity(w)) { th.Add((w, a)); total += a; } }
                th.Sort(); double sum = 0;
                foreach (var x in th) { sum += x.A; if (sum >= 0.05 * total) { adapted = Math.Min(edge, Math.Max(2 * x.T, 0.01 * edge / rel)); break; } }
            }
            var alts = new Dictionary<string, object>(); row["alts"] = alts;
            void Try(string name, Action<QuadRemesher> set)
            {
                var qr = new QuadRemesher(mesh) { TargetEdgeLength = edge };
                set(qr);
                var sw = Stopwatch.StartNew();
                bool ok = qr.Compute() == QuadRemeshStatus.Success;
                long ms = sw.ElapsedMilliseconds;
                var j = new QuadJudge();
                if (ok) j.Compute(mesh, qr.Result, edge);
                alts[name] = new Dictionary<string, object> { ["ok"] = ok, ["clean"] = j.Clean, ["at_density"] = j.AtDensity, ["faces"] = ok ? qr.Result.FaceCount : 0, ["folded"] = ok ? j.FoldedFaces : -1, ["h"] = Number(j.Hausdorff), ["ms"] = ms };
                Console.WriteLine(JsonSerializer.Serialize(row));
            }
            Try("f85", q => q.TargetEdgeLength *= 0.85);
            Try("f75", q => q.TargetEdgeLength *= 0.75);
            Try("align60", q => { q.AlignCreases = true; q.CreaseAngleDegrees = 60; });
            Try("align45", q => { q.AlignCreases = true; q.CreaseAngleDegrees = 45; });
            Try("creases", q => q.PreserveCreases = true);
            Try("creases75", q => { q.PreserveCreases = true; q.TargetEdgeLength *= 0.75; });
            if (adapted > 0 && adapted < 0.97 * edge) Try("adapted", q => q.TargetEdgeLength = adapted);
        }

        /// <summary> the parts of the input farther than one edge from the result: how large, how thin, how near to a sharp edge, next to the same measures of the whole input </summary>
        static void Missing(DMesh3 mesh, DPolyMesh result, double edge, Dictionary<string, object> row)
        {
            var outTree = new DMeshAABBTree3(result.ToDMesh3(out _), true);
            var wt = new MeshWallThickness(mesh) { Method = MeshWallThickness.Methods.InscribedSphere };
            var sharp = new List<Segment3d>();
            foreach (int e in mesh.EdgeIndices()) {
                Index4i ei = mesh.GetEdge(e);
                if (ei.d >= 0 && mesh.GetTriNormal(ei.c).Dot(mesh.GetTriNormal(ei.d)) < Math.Cos(30 * MathUtil.Deg2Rad)) sharp.Add(new Segment3d(mesh.GetVertex(ei.a), mesh.GetVertex(ei.b)));
            }
            bool NearSharp(Vector3d p) { foreach (Segment3d x in sharp) if (x.DistanceSquared(p) < 0.25 * edge * edge) return true; return false; }
            double all = 0, far = 0, farSharp = 0, sub = 0, subThin = 0, subSharp = 0; int count = 0;
            var farTh = new List<double>();
            foreach (int t in mesh.TriangleIndices()) {
                Vector3d a = mesh.GetTriVertex(t, 0), b = mesh.GetTriVertex(t, 1), c = mesh.GetTriVertex(t, 2), n = mesh.GetTriNormal(t);
                double longest = Math.Max(a.Distance(b), Math.Max(b.Distance(c), c.Distance(a))), area = mesh.GetTriArea(t);
                int k = Math.Min(200, Math.Max(1, (int)Math.Ceiling(longest / (0.25 * edge))));
                double w = area / (k * k) / (edge * edge);
                for (int i = 0; i < k; ++i) for (int j = 0; j < k - i; ++j) for (int up = 0; up < (j < k - i - 1 ? 2 : 1); ++up) {
                    double u = (i + (up == 0 ? 1 : 2) / 3.0) / k, v = (j + (up == 0 ? 1 : 2) / 3.0) / k;
                    Vector3d p = a + u * (b - a) + v * (c - a);
                    all += w;
                    bool isFar = outTree.FindNearestTriangle(p, edge) < 0;
                    if (isFar) { far += w; if (farTh.Count < 4000) farTh.Add(wt.ThicknessAt(p, n) / edge); if (NearSharp(p)) farSharp += w; }
                    if (count++ % 16 == 0) { sub += w; if (wt.ThicknessAt(p, n) < edge) subThin += w; if (NearSharp(p)) subSharp += w; }
                }
            }
            farTh.Sort();
            row["miss_area"] = Number(far); row["miss_share"] = Number(far / all);
            row["miss_thin"] = farTh.Count == 0 ? null : Number(farTh.FindAll(x => x < 1).Count / (double)farTh.Count);
            row["miss_th_med"] = farTh.Count == 0 ? null : Number(farTh[farTh.Count / 2]);
            row["miss_sharp"] = far > 0 ? Number(farSharp / far) : null;
            row["all_thin"] = Number(subThin / sub); row["all_sharp"] = Number(subSharp / sub);
        }

        static DPolyMesh last;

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
