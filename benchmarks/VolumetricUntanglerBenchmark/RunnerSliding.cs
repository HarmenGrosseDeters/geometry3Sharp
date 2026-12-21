// Runner entry points for tracks 1C (surface-constrained boundary sliding) and 1S (Stage 0 R3b baseline),
// plus --sliding-canaries (cube-n4, octree-sphere, octree-L-block, octree-filleted-box).

using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Globalization;
using System.IO;
using System.Linq;
using g3;
using gs;
using HexMeshSpike;

namespace VolumetricUntanglerBenchmark
{
    internal static class RunnerSliding
    {
        public const string CsvHeader =
            "track,dataset,name,hexes,free_vtx,bquads,status,fail_class,init_invalid,final_invalid," +
            "outer_iters,stages,sweeps,elapsed_s,prep_s,min_sj,avg_sj,hausdorff_pct,oracle_ok," +
            "pow2_exact,par_exact,folded_bquads,edge_folded_bquads,cad_flip_bquads,reflex_bquads,collapsed_bquads,note";

        const double SlidingTimeoutSeconds = 45.0;

        static string Esc(string s)
        {
            if (string.IsNullOrEmpty(s)) return "";
            s = s.Replace("\r", " ").Replace("\n", " ");
            return (s.Contains(',') || s.Contains('"')) ? "\"" + s.Replace("\"", "\"\"") + "\"" : s;
        }

        static StreamWriter OpenCsv(string path, bool overwrite)
        {
            string dir = Path.GetDirectoryName(Path.GetFullPath(path));
            if (!string.IsNullOrEmpty(dir)) Directory.CreateDirectory(dir);
            bool writeHeader = overwrite || !File.Exists(path) || new FileInfo(path).Length == 0;
            var w = new StreamWriter(path, append: !overwrite, System.Text.Encoding.UTF8);
            if (writeHeader) w.WriteLine(CsvHeader);
            return w;
        }

        static void WriteRow(
            StreamWriter w, string track, string dataset, string name, int hexes, int freeVtx, int bquads,
            string status, string failClass, int initInv, int finalInv, int outerIters, int stages, int sweeps,
            double elapsedS, double prepS, double minSj, double avgSj, double hdPct, bool oracleOk,
            string pow2Exact, string parExact, int fTot, int fEdge, int fCad, int fRef, int fCol, string note)
        {
            if (w == null) return;
            string minSjStr = double.IsFinite(minSj) ? minSj.ToString("G17", CultureInfo.InvariantCulture) : "";
            string avgSjStr = double.IsFinite(avgSj) ? avgSj.ToString("G17", CultureInfo.InvariantCulture) : "";
            string hdStr = double.IsFinite(hdPct) && hdPct >= 0.0 ? hdPct.ToString("G17", CultureInfo.InvariantCulture) : "";
            w.WriteLine(string.Join(",",
                Esc(track), Esc(dataset), Esc(name), hexes, freeVtx, bquads,
                Esc(status), Esc(failClass), initInv, finalInv, outerIters, stages, sweeps,
                elapsedS.ToString("F4", CultureInfo.InvariantCulture),
                prepS.ToString("F4", CultureInfo.InvariantCulture),
                minSjStr, avgSjStr, hdStr, oracleOk ? "True" : "False",
                Esc(pow2Exact), Esc(parExact), fTot, fEdge, fCad, fRef, fCol, Esc(note)));
            w.Flush();
        }

        static DMesh3 ScaleMeshPow2(DMesh3 src, int exp)
        {
            var dst = new DMesh3();
            var map = new int[src.MaxVertexID];
            Array.Fill(map, DMesh3.InvalidID);
            foreach (int vid in src.VertexIndices()) {
                Vector3d p = src.GetVertex(vid);
                map[vid] = dst.AppendVertex(new Vector3d(Math.ScaleB(p.x, exp), Math.ScaleB(p.y, exp), Math.ScaleB(p.z, exp)));
            }
            foreach (int tid in src.TriangleIndices()) {
                Index3i t = src.GetTriangle(tid);
                dst.AppendTriangle(map[t.a], map[t.b], map[t.c]);
            }
            return dst;
        }

        static Vector3d[] ScaleVertsPow2(IReadOnlyList<Vector3d> src, int exp)
        {
            var dst = new Vector3d[src.Count];
            for (int i = 0; i < src.Count; i++) {
                Vector3d p = src[i];
                dst[i] = new Vector3d(Math.ScaleB(p.x, exp), Math.ScaleB(p.y, exp), Math.ScaleB(p.z, exp));
            }
            return dst;
        }

        static bool ExactBitEqual(IReadOnlyList<Vector3d> a, IReadOnlyList<Vector3d> b, int scaleBackExp)
        {
            if (a == null || b == null || a.Count != b.Count) return false;
            for (int i = 0; i < a.Count; i++) {
                double bx = scaleBackExp == 0 ? b[i].x : Math.ScaleB(b[i].x, scaleBackExp);
                double by = scaleBackExp == 0 ? b[i].y : Math.ScaleB(b[i].y, scaleBackExp);
                double bz = scaleBackExp == 0 ? b[i].z : Math.ScaleB(b[i].z, scaleBackExp);
                if (BitConverter.DoubleToInt64Bits(a[i].x) != BitConverter.DoubleToInt64Bits(bx) ||
                    BitConverter.DoubleToInt64Bits(a[i].y) != BitConverter.DoubleToInt64Bits(by) ||
                    BitConverter.DoubleToInt64Bits(a[i].z) != BitConverter.DoubleToInt64Bits(bz))
                    return false;
            }
            return true;
        }

        static (string pow2, string par) CheckSlidingInvariance(
            IReadOnlyList<Vector3d> rawVerts, List<int[]> hexes, DMesh3 surf, double diag, Vector3d[] baseline)
        {
            var rSmall = SurfaceBoundarySlider.SlideAndUntangle(
                ScaleVertsPow2(rawVerts, -10), hexes, ScaleMeshPow2(surf, -10), Math.ScaleB(diag, -10),
                new SlidingOptions { EnableParallel = true });
            var rLarge = SurfaceBoundarySlider.SlideAndUntangle(
                ScaleVertsPow2(rawVerts, 10), hexes, ScaleMeshPow2(surf, 10), Math.ScaleB(diag, 10),
                new SlidingOptions { EnableParallel = true });
            bool p2 = ExactBitEqual(baseline, rSmall.Vertices, 10) && ExactBitEqual(baseline, rLarge.Vertices, -10);

            var rSer = SurfaceBoundarySlider.SlideAndUntangle(
                rawVerts, hexes, surf, diag, new SlidingOptions { EnableParallel = false });
            bool pr = ExactBitEqual(baseline, rSer.Vertices, 0);
            return (p2 ? "true" : "false", pr ? "true" : "false");
        }

        static string ClassifySliding(SlidingResult r)
        {
            if (r.Cancelled) return "T_Timeout";
            if (!r.OracleOk) return r.FoldedBoundaryQuads > 0 ? "Q_2D_QuadFold" : "C_InvalidHex";
            if (r.FoldedBoundaryQuads > 0) return "Q_2D_QuadFold";
            if (r.MinScaledJacobian < 0.10) return "Q_LowMinSJ";
            if (r.HausdorffPctDiag < 0.0 || r.HausdorffPctDiag > 0.5) return "G_HausdorffOver05";
            return "NONE";
        }

        static void RunSlidingCanaryOne(
            StreamWriter w, string name, DMesh3 surf, IReadOnlyList<Vector3d> rawVerts, List<int[]> hexes,
            double prepS, int baseDepth, int surfaceDepth, int maxDepth, ref bool allPass)
        {
            double diag = surf.CachedBounds.DiagonalLength;
            var topo = RunnerSingleMesh.AnalyzeHexTopology(rawVerts, hexes);
            var sr = SurfaceBoundarySlider.SlideAndUntangle(rawVerts, hexes, surf, diag,
                new SlidingOptions { EnableParallel = true });
            var (p2, pr) = CheckSlidingInvariance(rawVerts, hexes, surf, diag, sr.Vertices);
            string fc = ClassifySliding(sr);
            bool ok = sr.OracleOk && sr.MinScaledJacobian >= 0.10 && sr.FoldedBoundaryQuads == 0 && p2 == "true" && pr == "true";
            allPass &= ok;
            string status = sr.Cancelled ? "Cancelled" : (sr.OracleOk ? "Success" : "InvertedElements");
            WriteRow(w, "sliding-canary", "procedural", name, hexes.Count, topo.FreeVertices.Count, topo.BoundaryQuads.Count,
                status, fc, sr.InitialInvalidElements, sr.FinalInvalidElements, sr.OuterIterationsUsed,
                sr.UntanglerStagesUsed, sr.UntanglerSweepsUsed, sr.ElapsedSeconds, prepS,
                sr.MinScaledJacobian, sr.AvgScaledJacobian, sr.HausdorffPctDiag, sr.OracleOk,
                p2, pr, sr.FoldedBoundaryQuads, sr.EdgeFoldedQuads, sr.CadFlipQuads, sr.ReflexQuads, sr.CollapsedQuads,
                sr.OracleReason ?? "");
            Console.WriteLine($"[sliding-canary] {name}: ok={ok} fc={fc} hexes={hexes.Count} inv={sr.InitialInvalidElements}->{sr.FinalInvalidElements} minSJ={sr.MinScaledJacobian:F5} avgSJ={sr.AvgScaledJacobian:F5} folds={sr.FoldedBoundaryQuads} HD={sr.HausdorffPctDiag:F3}% pow2={p2} ser==par={pr} t={sr.ElapsedSeconds:F3}s");

            // Also run Stage 0 R3b (EnableFitting = true) on the exact same surface for direct comparison.
            var s0sw = Stopwatch.StartNew();
            var s0Opts = new OctreeDualOptions {
                BaseDepth = baseDepth, SurfaceDepth = surfaceDepth, MaxOctreeDepth = maxDepth,
                MaxHexes = 250_000, TimeoutSeconds = 60.0, AllowDepthRetry = true, EnableFitting = true
            };
            var s0Res = OctreeDualMesher.Mesh(surf, s0Opts);
            s0sw.Stop();
            bool s0Valid = s0Res.HexMesh != null && HexMeshQuality.NotValidReason(s0Res.HexMesh.Vertices, s0Res.HexMesh.Hexes) == null;
            double s0MinSj = -1.0, s0AvgSj = -1.0, s0Hd = s0Res.HausdorffRelDiag * 100.0;
            int s0Folds = 0, s0Edge = 0, s0Cad = 0, s0Ref = 0, s0Col = 0;
            int s0Inv = s0Res.HexMesh != null ? HexMeshQuality.Measure(s0Res.HexMesh.Vertices, s0Res.HexMesh.Hexes).Invalid : 0;
            if (s0Res.HexMesh != null) {
                var st = HexMeshQuality.Measure(s0Res.HexMesh.Vertices, s0Res.HexMesh.Hexes);
                s0MinSj = st.MinScaledJacobian;
                s0AvgSj = st.AverageScaledJacobian;
                CountStage0Folds(s0Res.HexMesh.Vertices, s0Res.HexMesh.Hexes, surf, diag, out s0Folds, out s0Edge, out s0Cad, out s0Ref, out s0Col);
            }
            WriteRow(w, "stage0-canary", "procedural", name, s0Res.HexMesh?.NumHexes ?? 0, 0, 0,
                s0Valid ? "Success" : s0Res.Status.ToString(), s0Valid ? (s0Folds > 0 ? "Q_2D_QuadFold" : "NONE") : "Stage0Fail",
                0, s0Inv, s0Res.FitIterations, 0, 0, s0sw.Elapsed.TotalSeconds, 0.0,
                s0MinSj, s0AvgSj, s0Hd, s0Valid, "", "", s0Folds, s0Edge, s0Cad, s0Ref, s0Col, s0Res.Reason ?? "");
            Console.WriteLine($"[stage0-canary]  {name}: valid={s0Valid} hexes={s0Res.HexMesh?.NumHexes ?? 0} minSJ={s0MinSj:F5} avgSJ={s0AvgSj:F5} folds={s0Folds} HD={s0Hd:F3}% t={s0sw.Elapsed.TotalSeconds:F3}s");
        }

        static DMesh3 BuildBoxSurface(double x0, double x1, double y0, double y1, double z0, double z1)
        {
            var g = new TrivialBox3Generator { Box = new Box3d(new AxisAlignedBox3d(new Vector3d(x0, y0, z0), new Vector3d(x1, y1, z1))) };
            g.Generate();
            return g.MakeDMesh();
        }

        static DMesh3 BuildSphereSurface()
        {
            var g = new Sphere3Generator_NormalizedCube { Radius = 1.0, EdgeVertices = 16 };
            g.Generate();
            return g.MakeDMesh();
        }

        static DMesh3 BuildRotatedBoxSurface()
        {
            DMesh3 m = BuildBoxSurface(-1.0, 1.0, -1.0, 1.0, -1.0, 1.0);
            Matrix3d r = Matrix3d.AxisAngleD(Vector3d.AxisY, 45.0) * Matrix3d.AxisAngleD(Vector3d.AxisX, 30.0);
            MeshTransforms.Rotate(m, Vector3d.Zero, new Quaterniond(r));
            return m;
        }

        static DMesh3 BuildLBlockSurface()
        {
            var solid = new DMesh3();
            double[][] pts2 = {
                new[]{0.0, 0.0}, new[]{2.0, 0.0}, new[]{2.0, 1.0},
                new[]{1.0, 1.0}, new[]{1.0, 2.0}, new[]{0.0, 2.0}
            };
            int n = pts2.Length;
            int[] bot = new int[n], top = new int[n];
            for (int i = 0; i < n; i++) {
                bot[i] = solid.AppendVertex(new Vector3d(pts2[i][0], pts2[i][1], 0.0));
                top[i] = solid.AppendVertex(new Vector3d(pts2[i][0], pts2[i][1], 1.0));
            }
            // Bottom (z=0, -Z normal): (0,2,1), (0,3,2), (0,4,3), (0,5,4)
            solid.AppendTriangle(bot[0], bot[2], bot[1]);
            solid.AppendTriangle(bot[0], bot[3], bot[2]);
            solid.AppendTriangle(bot[0], bot[4], bot[3]);
            solid.AppendTriangle(bot[0], bot[5], bot[4]);
            // Top (z=1, +Z normal)
            solid.AppendTriangle(top[0], top[1], top[2]);
            solid.AppendTriangle(top[0], top[2], top[3]);
            solid.AppendTriangle(top[0], top[3], top[4]);
            solid.AppendTriangle(top[0], top[4], top[5]);
            // Sides
            for (int i = 0; i < n; i++) {
                int j = (i + 1) % n;
                solid.AppendTriangle(bot[i], bot[j], top[j]);
                solid.AppendTriangle(bot[i], top[j], top[i]);
            }
            // Slightly tilt so octree-dual triggers pillowing & sharp-edge sliding just like RunnerSingleMesh L-block.
            Matrix3d r = Matrix3d.AxisAngleD(Vector3d.AxisY, 20.0) * Matrix3d.AxisAngleD(Vector3d.AxisX, 15.0);
            MeshTransforms.Rotate(solid, Vector3d.Zero, new Quaterniond(r));
            return solid;
        }

        static void CountStage0Folds(
            IReadOnlyList<Vector3d> verts, List<int[]> hexes, DMesh3 surf, double diag,
            out int totFold, out int totEdge, out int totCad, out int totRef, out int totCol)
        {
            var tree = new DMeshAABBTree3(surf);
            tree.Build();
            var topo = RunnerSingleMesh.AnalyzeHexTopology(verts, hexes);
            var bQuads = topo.BoundaryQuads;
            int nq = bQuads.Count;
            var qNorm = new Vector3d[nq];
            var qCad = new Vector3d[nq];
            var qOk = new bool[nq];
            var qFold = new bool[nq];
            var qEdge = new bool[nq];
            double minArea = 1e-12 * diag * diag;
            totFold = totEdge = totCad = totRef = totCol = 0;

            Vector3d NearNorm(in Vector3d p)
            {
                int tid = tree.FindNearestTriangle(p, out _);
                if (tid == DMesh3.InvalidID) return Vector3d.Zero;
                Vector3d a = default, b = default, c = default;
                surf.GetTriVertices(tid, ref a, ref b, ref c);
                Vector3d n = (b - a).Cross(c - a);
                double l = n.Length;
                return l > 0 ? n / l : Vector3d.Zero;
            }

            var edgeMap = new Dictionary<(int, int), List<int>>(nq * 2);
            for (int qi = 0; qi < nq; qi++) {
                int[] q = bQuads[qi].q;
                for (int k = 0; k < 4; k++) {
                    int a = q[k], b = q[(k + 1) & 3];
                    var key = a < b ? (a, b) : (b, a);
                    if (!edgeMap.TryGetValue(key, out var list)) edgeMap[key] = list = new List<int>(2);
                    list.Add(qi);
                }
                Vector3d p0 = verts[q[0]], p1 = verts[q[1]], p2 = verts[q[2]], p3 = verts[q[3]];
                Vector3d aq = (p2 - p0).Cross(p3 - p1) * 0.5;
                double area = aq.Length;
                qOk[qi] = area > minArea;
                bool col = !qOk[qi];
                qNorm[qi] = qOk[qi] ? aq / area : Vector3d.Zero;
                qCad[qi] = NearNorm(0.25 * (p0 + p1 + p2 + p3));
                bool cf = false;
                if (qCad[qi].LengthSquared > 0) {
                    Vector3d nv = NearNorm(p0) + NearNorm(p1) + NearNorm(p2) + NearNorm(p3);
                    cf = aq.Dot(qCad[qi]) <= 0 && (nv.LengthSquared == 0 || aq.Dot(nv) <= 0);
                }
                bool rf = false;
                if (qOk[qi]) {
                    Vector3d[] pts = { p0, p1, p2, p3 };
                    for (int k = 0; k < 4; k++) {
                        Vector3d ck = (pts[(k + 1) & 3] - pts[k]).Cross(pts[(k + 3) & 3] - pts[k]);
                        if (ck.Dot(qNorm[qi]) <= 0) { rf = true; break; }
                    }
                }
                if (col) totCol++;
                if (cf) totCad++;
                if (rf) totRef++;
                if (col || cf || rf) qFold[qi] = true;
            }
            foreach (var kv in edgeMap) {
                if (kv.Value.Count != 2) continue;
                int a = kv.Value[0], b = kv.Value[1];
                if (!qOk[a] || !qOk[b] || qCad[a].LengthSquared == 0 || qCad[b].LengthSquared == 0) continue;
                if (qCad[a].Dot(qCad[b]) > 0.5 && qNorm[a].Dot(qNorm[b]) < -0.966) {
                    qEdge[a] = qEdge[b] = qFold[a] = qFold[b] = true;
                }
            }
            for (int qi = 0; qi < nq; qi++) {
                if (qEdge[qi]) totEdge++;
                if (qFold[qi]) totFold++;
            }
        }

        public static int RunSlidingCanaries(string outCsv)
        {
            using var w = OpenCsv(outCsv, overwrite: true);
            bool allPass = true;

            // 1. Exact axis-aligned cube n=4 (must pass cleanly with 0 HD, MSJ=1).
            var c1 = BuildBoxSurface(0.0, 1.0, 0.0, 1.0, 0.0, 1.0);
            var c1Opts = new OctreeDualOptions {
                BaseDepth = 2, SurfaceDepth = 2, MaxOctreeDepth = 4, MaxHexes = 250_000, TimeoutSeconds = 60.0, AllowDepthRetry = true, EnableFitting = false
            };
            var sw1 = Stopwatch.StartNew();
            var c1Res = OctreeDualMesher.Mesh(c1, c1Opts);
            sw1.Stop();
            RunSlidingCanaryOne(w, "cube-n4", c1, c1Res.HexMesh.Vertices, c1Res.HexMesh.Hexes, sw1.Elapsed.TotalSeconds, 2, 2, 4, ref allPass);

            // 2-4. Octree-dual sphere, tilted sharp L-block, rotated box.
            var opts = new OctreeDualOptions {
                BaseDepth = 3, SurfaceDepth = 5, MaxOctreeDepth = 9, MaxHexes = 250_000, TimeoutSeconds = 60.0, AllowDepthRetry = true, EnableFitting = false
            };
            var canaries = new (string name, Func<DMesh3> build)[] {
                ("octree-sphere", BuildSphereSurface),
                ("octree-L-block", BuildLBlockSurface),
                ("octree-filleted-box", BuildRotatedBoxSurface)
            };
            foreach (var (cname, build) in canaries) {
                var psw = Stopwatch.StartNew();
                DMesh3 surf = build();
                var oRes = OctreeDualMesher.Mesh(surf, opts);
                psw.Stop();
                if (oRes.HexMesh == null) {
                    Console.WriteLine($"[sliding-canary] {cname}: PREP_FAIL {oRes.Status}: {oRes.Reason}");
                    allPass = false;
                    continue;
                }
                RunSlidingCanaryOne(w, cname, surf, oRes.HexMesh.Vertices, oRes.HexMesh.Hexes, psw.Elapsed.TotalSeconds, 3, 5, 9, ref allPass);
            }
            return allPass ? 0 : 1;
        }

        public static int RunSingleMeshSliding(string meshPath, string id, string tracksArg, string out1c, string out1s)
        {
            var requested = new HashSet<string>(
                (tracksArg ?? "").Split(',', StringSplitOptions.RemoveEmptyEntries).Select(s => s.Trim().ToLowerInvariant()));
            bool want1c = requested.Contains("1c");
            bool want1s = requested.Contains("1s");
            using var w1c = want1c && !string.IsNullOrEmpty(out1c) ? OpenCsv(out1c, overwrite: false) : null;
            using var w1s = want1s && !string.IsNullOrEmpty(out1s) ? OpenCsv(out1s, overwrite: false) : null;

            DMesh3 surf;
            try {
                surf = StandardMeshReader.ReadMesh(meshPath);
            } catch (Exception ex) {
                if (want1c) WriteRow(w1c, "1C-sliding", "thingi", id, 0, 0, 0, "SkippedSource", "SKIP", 0, 0, 0, 0, 0, 0, 0, -1, -1, -1, false, "", "", 0, 0, 0, 0, 0, ex.Message);
                if (want1s) WriteRow(w1s, "1S-stage0", "thingi", id, 0, 0, 0, "SkippedSource", "SKIP", 0, 0, 0, 0, 0, 0, 0, -1, -1, -1, false, "", "", 0, 0, 0, 0, 0, ex.Message);
                return 0;
            }
            string cleanErr = MeshRobustRepair.NotCleanReason(surf, true);
            if (!string.IsNullOrEmpty(cleanErr)) {
                if (want1c) WriteRow(w1c, "1C-sliding", "thingi", id, 0, 0, 0, "SkippedSource", "SKIP", 0, 0, 0, 0, 0, 0, 0, -1, -1, -1, false, "", "", 0, 0, 0, 0, 0, cleanErr);
                if (want1s) WriteRow(w1s, "1S-stage0", "thingi", id, 0, 0, 0, "SkippedSource", "SKIP", 0, 0, 0, 0, 0, 0, 0, -1, -1, -1, false, "", "", 0, 0, 0, 0, 0, cleanErr);
                return 0;
            }
            double diag = surf.CachedBounds.DiagonalLength;

            if (want1c) {
                var psw = Stopwatch.StartNew();
                var noFitOpts = new OctreeDualOptions {
                    BaseDepth = 3, SurfaceDepth = 5, MaxOctreeDepth = 9, MaxHexes = 250_000, TimeoutSeconds = 60.0, AllowDepthRetry = true, EnableFitting = false
                };
                var oRes = OctreeDualMesher.Mesh(surf, noFitOpts);
                psw.Stop();
                if (oRes.HexMesh == null || !(oRes.Status == HexMeshStatus.Success || (oRes.Status == HexMeshStatus.OracleFailed && oRes.Pillowed))) {
                    WriteRow(w1c, "1C-sliding", "thingi", id, 0, 0, 0, "SkippedPrep", "SKIP", 0, 0, 0, 0, 0, 0, psw.Elapsed.TotalSeconds, -1, -1, -1, false, "", "", 0, 0, 0, 0, 0, $"{oRes.Status}: {oRes.Reason}");
                } else {
                    var topo = RunnerSingleMesh.AnalyzeHexTopology(oRes.HexMesh.Vertices, oRes.HexMesh.Hexes);
                    var tsw = Stopwatch.StartNew();
                    var sr = SurfaceBoundarySlider.SlideAndUntangle(
                        oRes.HexMesh.Vertices, oRes.HexMesh.Hexes, surf, diag,
                        new SlidingOptions { EnableParallel = true, CancelF = () => tsw.Elapsed.TotalSeconds >= SlidingTimeoutSeconds });
                    string fc = ClassifySliding(sr);
                    string st = sr.Cancelled ? "Cancelled" : (sr.OracleOk ? "Success" : "InvertedElements");
                    WriteRow(w1c, "1C-sliding", "thingi", id, oRes.HexMesh.NumHexes, topo.FreeVertices.Count, topo.BoundaryQuads.Count,
                        st, fc, sr.InitialInvalidElements, sr.FinalInvalidElements, sr.OuterIterationsUsed, sr.UntanglerStagesUsed, sr.UntanglerSweepsUsed,
                        sr.ElapsedSeconds, psw.Elapsed.TotalSeconds, sr.MinScaledJacobian, sr.AvgScaledJacobian, sr.HausdorffPctDiag, sr.OracleOk,
                        "", "", sr.FoldedBoundaryQuads, sr.EdgeFoldedQuads, sr.CadFlipQuads, sr.ReflexQuads, sr.CollapsedQuads, sr.OracleReason ?? "");
                    Console.WriteLine($"[1C-sliding] {id} h={oRes.HexMesh.NumHexes} st={st} fc={fc} minSJ={sr.MinScaledJacobian:F5} folds={sr.FoldedBoundaryQuads} HD={sr.HausdorffPctDiag:F3}% t={sr.ElapsedSeconds:F2}s");
                }
            }

            if (want1s) {
                var s0sw = Stopwatch.StartNew();
                var s0Opts = new OctreeDualOptions {
                    BaseDepth = 3, SurfaceDepth = 5, MaxOctreeDepth = 9, MaxHexes = 250_000, TimeoutSeconds = 60.0, AllowDepthRetry = true, EnableFitting = true
                };
                var s0Res = OctreeDualMesher.Mesh(surf, s0Opts);
                s0sw.Stop();
                if (s0Res.HexMesh == null) {
                    WriteRow(w1s, "1S-stage0", "thingi", id, 0, 0, 0, s0Res.Status.ToString(), "Stage0Fail", 0, 0, 0, 0, 0, s0sw.Elapsed.TotalSeconds, 0, -1, -1, -1, false, "", "", 0, 0, 0, 0, 0, s0Res.Reason ?? "");
                    Console.WriteLine($"[1S-stage0]  {id} {s0Res.Status} t={s0sw.Elapsed.TotalSeconds:F2}s");
                } else {
                    var topo = RunnerSingleMesh.AnalyzeHexTopology(s0Res.HexMesh.Vertices, s0Res.HexMesh.Hexes);
                    string nvr = HexMeshQuality.NotValidReason(s0Res.HexMesh.Vertices, s0Res.HexMesh.Hexes);
                    var st = HexMeshQuality.Measure(s0Res.HexMesh.Vertices, s0Res.HexMesh.Hexes);
                    double hdPct = s0Res.HausdorffRelDiag * 100.0;
                    CountStage0Folds(s0Res.HexMesh.Vertices, s0Res.HexMesh.Hexes, surf, diag, out int ft, out int fe, out int fc, out int fr, out int fco);
                    bool ok = nvr == null;
                    string fcls = !ok ? "Stage0Invalid" : (ft > 0 ? "Q_2D_QuadFold" : (st.MinScaledJacobian < 0.10 ? "Q_LowMinSJ" : (hdPct > 0.5 ? "G_HausdorffOver05" : "NONE")));
                    WriteRow(w1s, "1S-stage0", "thingi", id, s0Res.HexMesh.NumHexes, topo.FreeVertices.Count, topo.BoundaryQuads.Count,
                        ok ? "Success" : s0Res.Status.ToString(), fcls, 0, st.Invalid, s0Res.FitIterations, 0, 0,
                        s0sw.Elapsed.TotalSeconds, 0, st.MinScaledJacobian, st.AverageScaledJacobian, hdPct, ok,
                        "", "", ft, fe, fc, fr, fco, nvr ?? s0Res.Reason ?? "");
                    Console.WriteLine($"[1S-stage0]  {id} h={s0Res.HexMesh.NumHexes} valid={ok} fc={fcls} minSJ={st.MinScaledJacobian:F5} folds={ft} HD={hdPct:F3}% t={s0sw.Elapsed.TotalSeconds:F2}s");
                }
            }
            return 0;
        }
    }
}
