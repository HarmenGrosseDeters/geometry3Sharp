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
            IReadOnlyList<Vector3d> rawVerts, List<int[]> hexes, DMesh3 surf, double diag, Vector3d[] baseline,
            Func<bool> cancelF = null)
        {
            var rSmall = SurfaceBoundarySlider.SlideAndUntangle(
                ScaleVertsPow2(rawVerts, -10), hexes, ScaleMeshPow2(surf, -10), Math.ScaleB(diag, -10),
                new SlidingOptions { EnableParallel = true, CancelF = cancelF });
            if (rSmall.Cancelled) return ("timeout", "timeout");
            var rLarge = SurfaceBoundarySlider.SlideAndUntangle(
                ScaleVertsPow2(rawVerts, 10), hexes, ScaleMeshPow2(surf, 10), Math.ScaleB(diag, 10),
                new SlidingOptions { EnableParallel = true, CancelF = cancelF });
            if (rLarge.Cancelled) return ("timeout", "timeout");
            bool p2 = ExactBitEqual(baseline, rSmall.Vertices, 10) && ExactBitEqual(baseline, rLarge.Vertices, -10);

            var rSer = SurfaceBoundarySlider.SlideAndUntangle(
                rawVerts, hexes, surf, diag, new SlidingOptions { EnableParallel = false, CancelF = cancelF });
            if (rSer.Cancelled) return (p2 ? "true" : "false", "timeout");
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

        static void PrintProfile(string label, SlidingResult r)
        {
            double tot = Math.Max(r.ElapsedSeconds * 1000.0, 1e-6);
            void P(string name, double ms) =>
                Console.WriteLine($"  [profile] {label} {name,-20} {ms,9:F2} ms ({100.0 * ms / tot,5:F1}%)");
            P("PrepNormTopo", r.PrepNormTopoMs);
            P("Phase0Untangle", r.Phase0UntangleMs);
            P("Phase1aInterior", r.Phase1aInteriorMs);
            P("Phase1bTargetsCache", r.Phase1bTargetsCacheMs);
            P("Phase1cProj", r.Phase1cProjMs);
            P("Phase1dRescue", r.Phase1dRescueMs);
            P("Phase1eGnSlide", r.Phase1eGnSlideMs);
            P("Phase2Polish", r.Phase2PolishMs);
            P("Phase3Tighten", r.Phase3TightenMs);
            P("Hausdorff", r.HausdorffMs);
            P("FinalOracleFolds", r.FinalOracleFoldsMs);
            double accounted = r.PrepNormTopoMs + r.Phase0UntangleMs + r.Phase1aInteriorMs + r.Phase1bTargetsCacheMs +
                               r.Phase1cProjMs + r.Phase1dRescueMs + r.Phase1eGnSlideMs + r.Phase2PolishMs +
                               r.Phase3TightenMs + r.HausdorffMs + r.FinalOracleFoldsMs;
            Console.WriteLine($"  [profile] {label} {"TOTAL",-20} {tot,9:F2} ms (accounted {accounted:F2} ms) untCalls={r.UntanglerCalls} stages={r.UntanglerStagesUsed} sweeps={r.UntanglerSweepsUsed} projCalls={r.ProjectPointCalls}");
        }

        static void RunSlidingCanaryOne(
            StreamWriter w, string name, DMesh3 surf, IReadOnlyList<Vector3d> rawVerts, List<int[]> hexes,
            double prepS, int baseDepth, int surfaceDepth, int maxDepth, bool trace, bool profile, bool verifyReuse, ref bool allPass)
        {
            double diag = surf.CachedBounds.DiagonalLength;
            var topo = RunnerSingleMesh.AnalyzeHexTopology(rawVerts, hexes);
            var sr = SurfaceBoundarySlider.SlideAndUntangle(rawVerts, hexes, surf, diag,
                new SlidingOptions { EnableParallel = true, TracePhases = trace, UseReusableUntangler = true });
            if (profile) PrintProfile(name, sr);
            if (verifyReuse) {
                var srOld = SurfaceBoundarySlider.SlideAndUntangle(rawVerts, hexes, surf, diag,
                    new SlidingOptions { EnableParallel = true, UseReusableUntangler = false });
                bool bitEq = ExactBitEqual(srOld.Vertices, sr.Vertices, 0);
                Console.WriteLine($"  [verify-reuse] {name}: bitIdentical={bitEq} old={srOld.ElapsedSeconds:F3}s new={sr.ElapsedSeconds:F3}s speedup={(srOld.ElapsedSeconds / Math.Max(sr.ElapsedSeconds, 1e-6)):F2}x");
                if (!bitEq) allPass = false;
            }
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

        public static int RunSlidingCanaries(string outCsv, bool trace = false, bool profile = false, string canaryFilter = null, bool verifyReuse = false)
        {
            using var w = OpenCsv(outCsv, overwrite: true);
            bool allPass = true;
            bool Want(string n) => string.IsNullOrEmpty(canaryFilter) || n.Equals(canaryFilter, StringComparison.OrdinalIgnoreCase);

            // 1. Exact axis-aligned cube n=4 (must pass cleanly with ~0.1% HD).
            if (Want("cube-n4")) {
                var c1 = BuildBoxSurface(0.0, 1.0, 0.0, 1.0, 0.0, 1.0);
                var c1Opts = new OctreeDualOptions {
                    BaseDepth = 2, SurfaceDepth = 2, MaxOctreeDepth = 4, MaxHexes = 250_000, TimeoutSeconds = 60.0, AllowDepthRetry = true, EnableFitting = false
                };
                var sw1 = Stopwatch.StartNew();
                var c1Res = OctreeDualMesher.Mesh(c1, c1Opts);
                sw1.Stop();
                RunSlidingCanaryOne(w, "cube-n4", c1, c1Res.HexMesh.Vertices, c1Res.HexMesh.Hexes, sw1.Elapsed.TotalSeconds, 2, 2, 4, trace, profile, verifyReuse, ref allPass);
            }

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
                if (!Want(cname)) continue;
                var psw = Stopwatch.StartNew();
                DMesh3 surf = build();
                var oRes = OctreeDualMesher.Mesh(surf, opts);
                psw.Stop();
                if (oRes.HexMesh == null) {
                    Console.WriteLine($"[sliding-canary] {cname}: PREP_FAIL {oRes.Status}: {oRes.Reason}");
                    allPass = false;
                    continue;
                }
                RunSlidingCanaryOne(w, cname, surf, oRes.HexMesh.Vertices, oRes.HexMesh.Hexes, psw.Elapsed.TotalSeconds, 3, 5, 9, trace, profile, verifyReuse, ref allPass);
            }
            return allPass ? 0 : 1;
        }

        static readonly int[] DefaultHexCaps = { 20_000, 40_000, 60_000 };

        sealed class AdaptiveCapture
        {
            public SpikeHexMesh Mesh;
            public SlidingResult Result;
            public Vector3d[] RawVerts;
            public DMesh3 WorkSurf;
            public double WorkDiag;
        }

        static (string pow2, string par) CombineInvariance(List<AdaptiveCapture> caps)
        {
            if (caps == null || caps.Count == 0) return ("", "");
            var invSw = Stopwatch.StartNew();
            bool anyFalseP2 = false, anyTimeoutP2 = false;
            bool anyFalsePar = false, anyTimeoutPar = false;
            foreach (var c in caps) {
                var (p2, pr) = CheckSlidingInvariance(c.RawVerts, c.Mesh.Hexes, c.WorkSurf, c.WorkDiag, c.Result.Vertices,
                    () => invSw.Elapsed.TotalSeconds >= 75.0);
                if (p2 == "false") anyFalseP2 = true;
                else if (p2 != "true") anyTimeoutP2 = true;
                if (pr == "false") anyFalsePar = true;
                else if (pr != "true") anyTimeoutPar = true;
            }
            string finalP2 = anyFalseP2 ? "false" : (anyTimeoutP2 ? "timeout" : "true");
            string finalPar = anyFalsePar ? "false" : (anyTimeoutPar ? "timeout" : "true");
            return (finalP2, finalPar);
        }

        static bool IsTruePrepSkip(HexMeshStatus status) =>
            status == HexMeshStatus.TopologyMismatch ||
            status == HexMeshStatus.DualizationFailed ||
            status == HexMeshStatus.ManifoldRepairFailed ||
            status == HexMeshStatus.NotCleanInput;

        public static int RunSingleMeshSliding(
            string meshPath, string id, string tracksArg, string out1c, string out1s,
            int surfaceDepth = 5, bool trace = false, bool profile = false, bool verifyReuse = false, bool adaptive = true,
            int[] hexCaps = null)
        {
            var requested = new HashSet<string>(
                (tracksArg ?? "").Split(',', StringSplitOptions.RemoveEmptyEntries).Select(s => s.Trim().ToLowerInvariant()));
            bool want1c = requested.Contains("1c");
            bool want1s = requested.Contains("1s");
            using var w1c = want1c && !string.IsNullOrEmpty(out1c) ? OpenCsv(out1c, overwrite: false) : null;
            using var w1s = want1s && !string.IsNullOrEmpty(out1s) ? OpenCsv(out1s, overwrite: false) : null;
            int maxOctreeDepth = Math.Max(9, surfaceDepth + 2);
            double meshTimeoutS = surfaceDepth >= 7 ? 150.0 : (surfaceDepth == 6 ? 90.0 : SlidingTimeoutSeconds);
            double adaptiveTimeoutS = Math.Max(meshTimeoutS, surfaceDepth >= 7 ? 150.0 : 90.0);
            int[] capsToRun = hexCaps ?? DefaultHexCaps;

            DMesh3 surf;
            try {
                surf = StandardMeshReader.ReadMesh(meshPath);
            } catch (Exception ex) {
                if (want1c) {
                    if (capsToRun.Length > 0) {
                        foreach (int cap in capsToRun)
                            WriteRow(w1c, $"1C-cap{cap / 1000}k", "thingi", id, 0, 0, 0, "SkippedSource", "SKIP", 0, 0, 0, 0, 0, 0, 0, -1, -1, -1, false, "", "", 0, 0, 0, 0, 0, ex.Message);
                    } else {
                        WriteRow(w1c, "1C-sliding", "thingi", id, 0, 0, 0, "SkippedSource", "SKIP", 0, 0, 0, 0, 0, 0, 0, -1, -1, -1, false, "", "", 0, 0, 0, 0, 0, ex.Message);
                    }
                }
                if (want1s) WriteRow(w1s, "1S-stage0", "thingi", id, 0, 0, 0, "SkippedSource", "SKIP", 0, 0, 0, 0, 0, 0, 0, -1, -1, -1, false, "", "", 0, 0, 0, 0, 0, ex.Message);
                return 0;
            }
            string cleanErr = MeshRobustRepair.NotCleanReason(surf, true);
            if (!string.IsNullOrEmpty(cleanErr)) {
                if (want1c) {
                    if (capsToRun.Length > 0) {
                        foreach (int cap in capsToRun)
                            WriteRow(w1c, $"1C-cap{cap / 1000}k", "thingi", id, 0, 0, 0, "SkippedSource", "SKIP", 0, 0, 0, 0, 0, 0, 0, -1, -1, -1, false, "", "", 0, 0, 0, 0, 0, cleanErr);
                    } else {
                        WriteRow(w1c, "1C-sliding", "thingi", id, 0, 0, 0, "SkippedSource", "SKIP", 0, 0, 0, 0, 0, 0, 0, -1, -1, -1, false, "", "", 0, 0, 0, 0, 0, cleanErr);
                    }
                }
                if (want1s) WriteRow(w1s, "1S-stage0", "thingi", id, 0, 0, 0, "SkippedSource", "SKIP", 0, 0, 0, 0, 0, 0, 0, -1, -1, -1, false, "", "", 0, 0, 0, 0, 0, cleanErr);
                return 0;
            }
            double diag = surf.CachedBounds.DiagonalLength;

            (bool valid, int folds, double minSJ, double hdPct, bool timedOut, Vector3d worstPt, Vector3d worstClosest) RunAdaptiveFit(
                SpikeHexMesh hm, DMesh3 workSurf, double workDiag, Func<double> remSec,
                string labelPrefix, List<AdaptiveCapture> captured,
                ref double slideSecondsSum, ref int roundsCount, ref bool reuseMismatch)
            {
                int rIdx = roundsCount++;
                Vector3d[] rawSnap = hm.Vertices.ToArray();
                var sr = SurfaceBoundarySlider.SlideAndUntangle(
                    hm.Vertices, hm.Hexes, workSurf, workDiag,
                    new SlidingOptions {
                        EnableParallel = true,
                        TracePhases = trace,
                        UseReusableUntangler = true,
                        CancelF = () => remSec != null && remSec() <= 0.0
                    });
                slideSecondsSum += sr.ElapsedSeconds;
                if (profile || trace)
                    Console.WriteLine($"  [adaptive-fit] {labelPrefix}.r{rIdx}: h={hm.NumHexes} valid={sr.OracleOk} minSJ={sr.MinScaledJacobian:F5} folds={sr.FoldedBoundaryQuads} HD={sr.HausdorffPctDiag:F3}% t={sr.ElapsedSeconds:F2}s");
                if (profile) PrintProfile($"{labelPrefix}.r{rIdx}(h={hm.NumHexes})", sr);
                if (verifyReuse) {
                    var tswOld = Stopwatch.StartNew();
                    var srOld = SurfaceBoundarySlider.SlideAndUntangle(
                        hm.Vertices, hm.Hexes, workSurf, workDiag,
                        new SlidingOptions {
                            EnableParallel = true,
                            UseReusableUntangler = false,
                            CancelF = () => tswOld.Elapsed.TotalSeconds >= meshTimeoutS
                        });
                    bool bitEq = ExactBitEqual(srOld.Vertices, sr.Vertices, 0);
                    Console.WriteLine($"  [verify-reuse] {labelPrefix}.r{rIdx}: bitIdentical={bitEq} old={srOld.ElapsedSeconds:F3}s new={sr.ElapsedSeconds:F3}s speedup={(srOld.ElapsedSeconds / Math.Max(sr.ElapsedSeconds, 1e-6)):F2}x");
                    if (!bitEq) reuseMismatch = true;
                }
                if (sr.Vertices != null && sr.Vertices.Length == hm.Vertices.Count) {
                    for (int vi = 0; vi < sr.Vertices.Length; vi++)
                        hm.Vertices[vi] = sr.Vertices[vi];
                }
                captured.Add(new AdaptiveCapture {
                    Mesh = hm,
                    Result = sr,
                    RawVerts = rawSnap,
                    WorkSurf = workSurf,
                    WorkDiag = workDiag
                });
                return (sr.OracleOk, sr.FoldedBoundaryQuads, sr.MinScaledJacobian, sr.HausdorffPctDiag, sr.Cancelled, sr.WorstHdPoint, sr.WorstHdClosest);
            }

            if (want1c && capsToRun.Length > 0) {
                var solidComps = OctreeDualMesher.DecomposeIntoSolidComponents(surf);
                bool invDoneForId = false;
                bool prepSkipped = false;
                string prepSkipReason = "";
                double capTimeoutS = 50.0;

                static string FormatPhaseNote(double prepOnlyS, double bvhMs, double sampMs, List<AdaptiveCapture> allRounds)
                {
                    double bvhS = Math.Max(0.0, bvhMs * 0.001);
                    double sampS = Math.Max(0.0, sampMs * 0.001);
                    double octS = Math.Max(0.0, prepOnlyS - bvhS - sampS);
                    double sReb = 0.0, sProj = 0.0, sUnt = 0.0, sEval = 0.0;
                    var roundParts = new List<string>(allRounds.Count);
                    for (int ri = 0; ri < allRounds.Count; ri++) {
                        var r = allRounds[ri].Result;
                        double rb = r.SlideRebuildMs * 0.001;
                        double pj = r.SlideProjectionMs * 0.001;
                        double ut = r.SlideUntangleMs * 0.001;
                        double ev = (r.HausdorffMs + r.FinalOracleFoldsMs) * 0.001;
                        sReb += rb;
                        sProj += pj;
                        sUnt += ut;
                        sEval += ev;
                        roundParts.Add(string.Format(CultureInfo.InvariantCulture, "r{0}={1:F3}/{2:F3}/{3:F3}", ri, rb, pj, ut));
                    }
                    string rStr = roundParts.Count > 0 ? ";" + string.Join(",", roundParts) : "";
                    return string.Format(CultureInfo.InvariantCulture,
                        "ph[oct={0:F3},samp={1:F3},bvh={2:F3};s_reb={3:F3},s_proj={4:F3},s_unt={5:F3},s_eval={6:F3}{7}]",
                        octS, sampS, bvhS, sReb, sProj, sUnt, sEval, rStr);
                }

                foreach (int cap in capsToRun) {
                    string trackName = $"1C-cap{cap / 1000}k";
                    if (prepSkipped) {
                        WriteRow(w1c, trackName, "thingi", id, 0, 0, 0, "SkippedPrep", "SKIP", 0, 0, 0, 0, 0, 0, 0, -1, -1, -1, false, "", "", 0, 0, 0, 0, 0, prepSkipReason);
                        Console.WriteLine($"[{trackName}] {id} SkippedPrep (cached): {prepSkipReason}");
                        continue;
                    }

                    if (solidComps.Count <= 1) {
                        var capSw = Stopwatch.StartNew();
                        double slideS = 0.0, bvhMs = 0.0, sampMs = 0.0;
                        int rounds = 0;
                        bool reuseMismatch = false;
                        int[] depths = surfaceDepth > 4 ? new[] { surfaceDepth, 4 } : new[] { surfaceDepth };
                        OctreeDualResult oRes = null;
                        AdaptiveCapture winCap = null;
                        var allCaps = new List<AdaptiveCapture>();
                        int attemptDepthUsed = surfaceDepth;

                        foreach (int attemptD in depths) {
                            attemptDepthUsed = attemptD;
                            double remBudget = Math.Max(1.0, capTimeoutS - capSw.Elapsed.TotalSeconds);
                            if (capSw.Elapsed.TotalSeconds >= capTimeoutS) {
                                oRes = new OctreeDualResult { Status = HexMeshStatus.Timeout, Reason = "cap timeout before retry" };
                                break;
                            }
                            var captured = new List<AdaptiveCapture>();
                            var opts = new OctreeDualOptions {
                                BaseDepth = 3,
                                SurfaceDepth = attemptD,
                                MaxOctreeDepth = Math.Max(9, attemptD + 2),
                                MaxHexes = 250_000,
                                TimeoutSeconds = remBudget,
                                AllowDepthRetry = true,
                                EnableFitting = false,
                                DebugLog = profile || trace,
                                AdaptiveErrorRefine = adaptive,
                                AdaptiveErrorThreshold = 0.005,
                                AdaptiveMaxRounds = 3,
                                AdaptiveMaxHexes = cap,
                                AdaptiveMaxDepth = 8,
                                HardFinalHexCap = cap,
                                AdaptiveFitter = (hm, ws, wd, rem) =>
                                    RunAdaptiveFit(hm, ws, wd, rem, $"{id}.{trackName}.d{attemptD}", captured, ref slideS, ref rounds, ref reuseMismatch)
                            };
                            oRes = OctreeDualMesher.Mesh(surf, opts);
                            if (reuseMismatch) return 1;
                            bvhMs += oRes.PrepBvhMs;
                            sampMs += oRes.PrepSurfaceSamplingMs;
                            allCaps.AddRange(captured);
                            winCap = null;
                            if (oRes.HexMesh != null) {
                                for (int i = captured.Count - 1; i >= 0; i--) {
                                    if (ReferenceEquals(captured[i].Mesh, oRes.HexMesh)) { winCap = captured[i]; break; }
                                }
                            }
                            if (oRes.Status == HexMeshStatus.HexBudgetExceeded && attemptD > 4) continue;
                            break;
                        }
                        capSw.Stop();
                        double totalS = capSw.Elapsed.TotalSeconds;
                        double prepOnlyS = Math.Max(0.0, totalS - slideS);
                        string phTag = FormatPhaseNote(prepOnlyS, bvhMs, sampMs, allCaps);

                        if (oRes == null || oRes.Status == HexMeshStatus.Timeout) {
                            WriteRow(w1c, trackName, "thingi", id, 0, 0, 0, "Cancelled", "T_Timeout", 0, 0, rounds, 0, 0, totalS, prepOnlyS, -1, -1, -1, false, "", "", 0, 0, 0, 0, 0, $"cap={cap} {oRes?.Reason ?? "timeout"} {phTag}");
                            Console.WriteLine($"[{trackName}] {id} d={attemptDepthUsed} Cancelled total={totalS:F2}s ({oRes?.Reason})");
                        } else if (oRes.Status == HexMeshStatus.HexBudgetExceeded || (oRes.HexMesh != null && oRes.HexMesh.NumHexes > cap)) {
                            string rsn = oRes.HexMesh != null && oRes.HexMesh.NumHexes > cap ? $"final hexes {oRes.HexMesh.NumHexes} > hard cap {cap}" : oRes.Reason;
                            WriteRow(w1c, trackName, "thingi", id, 0, 0, 0, "HexBudgetExceeded", "B_HexCapExceeded", 0, 0, rounds, 0, 0, totalS, totalS, -1, -1, -1, false, "", "", 0, 0, 0, 0, 0, $"cap={cap} {rsn} {phTag}");
                            Console.WriteLine($"[{trackName}] {id} d={attemptDepthUsed} HexBudgetExceeded total={totalS:F2}s ({rsn})");
                        } else if (oRes.HexMesh == null || winCap == null || IsTruePrepSkip(oRes.Status)) {
                            prepSkipped = true;
                            prepSkipReason = $"{oRes.Status}: {oRes.Reason}";
                            WriteRow(w1c, trackName, "thingi", id, 0, 0, 0, "SkippedPrep", "SKIP", 0, 0, 0, 0, 0, totalS, totalS, -1, -1, -1, false, "", "", 0, 0, 0, 0, 0, prepSkipReason);
                            Console.WriteLine($"[{trackName}] {id} d={attemptDepthUsed} SkippedPrep {prepSkipReason} total={totalS:F2}s");
                        } else {
                            var sr = winCap.Result;
                            string p2 = "", pr = "";
                            if (!invDoneForId && sr.OracleOk) {
                                (p2, pr) = CombineInvariance(new List<AdaptiveCapture> { winCap });
                                invDoneForId = true;
                            }
                            var topo = RunnerSingleMesh.AnalyzeHexTopology(oRes.HexMesh.Vertices, oRes.HexMesh.Hexes);
                            string fc = ClassifySliding(sr);
                            string st = sr.Cancelled ? "Cancelled" : (sr.OracleOk ? "Success" : "InvertedElements");
                            string note = (sr.OracleReason ?? $"cap={cap} d0={attemptDepthUsed} maxD={oRes.DepthUsed} adapt_rounds={rounds} slide={slideS:F2}s total={totalS:F2}s") + " " + phTag;
                            WriteRow(w1c, trackName, "thingi", id, oRes.HexMesh.NumHexes, topo.FreeVertices.Count, topo.BoundaryQuads.Count,
                                st, fc, sr.InitialInvalidElements, sr.FinalInvalidElements, sr.OuterIterationsUsed, sr.UntanglerStagesUsed, sr.UntanglerSweepsUsed,
                                totalS, prepOnlyS, sr.MinScaledJacobian, sr.AvgScaledJacobian, sr.HausdorffPctDiag, sr.OracleOk,
                                p2, pr, sr.FoldedBoundaryQuads, sr.EdgeFoldedQuads, sr.CadFlipQuads, sr.ReflexQuads, sr.CollapsedQuads, note);
                            Console.WriteLine($"[{trackName}] {id} d={attemptDepthUsed}->D{oRes.DepthUsed} r={rounds} h={oRes.HexMesh.NumHexes} st={st} fc={fc} minSJ={sr.MinScaledJacobian:F5} folds={sr.FoldedBoundaryQuads} HD={sr.HausdorffPctDiag:F3}% pow2={p2} par={pr} prep={prepOnlyS:F2}s slide={slideS:F2}s total={totalS:F2}s");
                        }
                    } else {
                        var capSw = Stopwatch.StartNew();
                        double slideS = 0.0, bvhMs = 0.0, sampMs = 0.0;
                        int rounds = 0;
                        bool reuseMismatch = false;
                        int[] depths = surfaceDepth > 4 ? new[] { surfaceDepth, 4 } : new[] { surfaceDepth };
                        List<Vector3d> mergedVerts = null;
                        List<int[]> mergedHexes = null;
                        List<AdaptiveCapture> winCaps = null;
                        var allCaps = new List<AdaptiveCapture>();
                        int totalInitInv = 0, totalOuter = 0, totalStages = 0, totalSweeps = 0, maxDepthUsed = surfaceDepth;
                        int attemptDepthUsed = surfaceDepth;
                        HexMeshStatus failStatus = HexMeshStatus.Success;
                        string failNote = "";
                        bool cancelled = false;

                        foreach (int attemptD in depths) {
                            attemptDepthUsed = attemptD;
                            mergedVerts = new List<Vector3d>();
                            mergedHexes = new List<int[]>();
                            winCaps = new List<AdaptiveCapture>();
                            totalInitInv = totalOuter = totalStages = totalSweeps = 0;
                            maxDepthUsed = attemptD;
                            failStatus = HexMeshStatus.Success;
                            failNote = "";
                            cancelled = false;
                            int remainingCap = cap;

                            for (int ci = 0; ci < solidComps.Count; ci++) {
                                double remBudget = capTimeoutS - capSw.Elapsed.TotalSeconds;
                                if (remBudget <= 0.0) {
                                    cancelled = true;
                                    failStatus = HexMeshStatus.Timeout;
                                    failNote = $"timeout on comp {ci + 1}/{solidComps.Count}";
                                    break;
                                }
                                if (remainingCap <= 0) {
                                    failStatus = HexMeshStatus.HexBudgetExceeded;
                                    failNote = $"comp {ci + 1}/{solidComps.Count}: remaining hard cap exhausted";
                                    break;
                                }
                                DMesh3 comp = solidComps[ci];
                                var captured = new List<AdaptiveCapture>();
                                var cOpts = new OctreeDualOptions {
                                    BaseDepth = 3,
                                    SurfaceDepth = attemptD,
                                    MaxOctreeDepth = Math.Max(9, attemptD + 2),
                                    MaxHexes = 250_000,
                                    TimeoutSeconds = remBudget,
                                    AllowDepthRetry = true,
                                    EnableFitting = false,
                                    DebugLog = profile || trace,
                                    AdaptiveErrorRefine = adaptive,
                                    AdaptiveErrorThreshold = 0.005,
                                    AdaptiveMaxRounds = 3,
                                    AdaptiveMaxHexes = remainingCap,
                                    AdaptiveMaxDepth = 8,
                                    HardFinalHexCap = remainingCap,
                                    AdaptiveFitter = (hm, ws, wd, rem) =>
                                        RunAdaptiveFit(hm, ws, wd, rem, $"{id}.{trackName}.c{ci}.d{attemptD}", captured, ref slideS, ref rounds, ref reuseMismatch)
                                };
                                var oRes = OctreeDualMesher.Mesh(comp, cOpts);
                                if (reuseMismatch) return 1;
                                bvhMs += oRes.PrepBvhMs;
                                sampMs += oRes.PrepSurfaceSamplingMs;
                                allCaps.AddRange(captured);
                                maxDepthUsed = Math.Max(maxDepthUsed, oRes.DepthUsed);
                                AdaptiveCapture wc = null;
                                if (oRes.HexMesh != null) {
                                    for (int i = captured.Count - 1; i >= 0; i--) {
                                        if (ReferenceEquals(captured[i].Mesh, oRes.HexMesh)) { wc = captured[i]; break; }
                                    }
                                }
                                if (oRes.Status == HexMeshStatus.Timeout) {
                                    cancelled = true;
                                    failStatus = HexMeshStatus.Timeout;
                                    failNote = $"comp {ci + 1}/{solidComps.Count}: {oRes.Reason}";
                                    break;
                                }
                                if (oRes.Status == HexMeshStatus.HexBudgetExceeded || (oRes.HexMesh != null && oRes.HexMesh.NumHexes > remainingCap)) {
                                    failStatus = HexMeshStatus.HexBudgetExceeded;
                                    failNote = $"comp {ci + 1}/{solidComps.Count}: {oRes.Reason}";
                                    break;
                                }
                                if (oRes.HexMesh == null || wc == null || IsTruePrepSkip(oRes.Status)) {
                                    failStatus = IsTruePrepSkip(oRes.Status) ? oRes.Status : HexMeshStatus.TopologyMismatch;
                                    failNote = $"comp {ci + 1}/{solidComps.Count}: {oRes.Status}: {oRes.Reason}";
                                    break;
                                }
                                remainingCap -= oRes.HexMesh.NumHexes;
                                totalInitInv += wc.Result.InitialInvalidElements;
                                totalOuter += wc.Result.OuterIterationsUsed;
                                totalStages += wc.Result.UntanglerStagesUsed;
                                totalSweeps += wc.Result.UntanglerSweepsUsed;
                                if (wc.Result.Cancelled) {
                                    cancelled = true;
                                    failStatus = HexMeshStatus.Timeout;
                                    failNote = $"comp {ci + 1}/{solidComps.Count}: sliding cancelled";
                                    break;
                                }
                                winCaps.Add(wc);
                                int vOff = mergedVerts.Count;
                                mergedVerts.AddRange(oRes.HexMesh.Vertices);
                                foreach (var h in oRes.HexMesh.Hexes) {
                                    var nh = new int[8];
                                    for (int k = 0; k < 8; k++) nh[k] = h[k] + vOff;
                                    mergedHexes.Add(nh);
                                }
                            }
                            if (failStatus == HexMeshStatus.HexBudgetExceeded && attemptD > 4) continue;
                            break;
                        }

                        if (failStatus == HexMeshStatus.Success && !cancelled && mergedHexes.Count > 0) {
                            var topo = RunnerSingleMesh.AnalyzeHexTopology(mergedVerts, mergedHexes);
                            string nvr = HexMeshQuality.NotValidReason(mergedVerts, mergedHexes);
                            bool oracleOk = nvr == null;
                            HexQualityStatistics hstats = HexMeshQuality.Measure(mergedVerts, mergedHexes);
                            CountStage0Folds(mergedVerts, mergedHexes, surf, diag, out int ft, out int fe, out int fcQ, out int fr, out int fco);
                            double hdPct = -1.0;
                            try {
                                var hexAll = new SpikeHexMesh();
                                hexAll.Vertices.AddRange(mergedVerts);
                                foreach (var h in mergedHexes) hexAll.Hexes.Add((int[])h.Clone());
                                DMesh3 skin = hexAll.ExtractBoundaryDMesh3(out _, out _);
                                var hd = new MeshHausdorffDistance(skin, surf) {
                                    Symmetric = true,
                                    RelativeTolerance = 1e-3,
                                    MaxSubdivisions = 2_000_000,
                                    CancelF = () => capSw.Elapsed.TotalSeconds >= capTimeoutS
                                };
                                if (hd.Compute()) hdPct = diag > 0 ? (100.0 * hd.UpperBound / diag) : 0.0;
                            } catch (Exception ex) {
                                if (string.IsNullOrEmpty(nvr)) nvr = $"hausdorff error: {ex.Message}";
                            }
                            capSw.Stop();
                            double totalS = capSw.Elapsed.TotalSeconds;
                            double prepOnlyS = Math.Max(0.0, totalS - slideS);
                            string phTag = FormatPhaseNote(prepOnlyS, bvhMs, sampMs, allCaps);

                            string p2 = "", pr = "";
                            if (!invDoneForId && oracleOk) {
                                (p2, pr) = CombineInvariance(winCaps);
                                invDoneForId = true;
                            }
                            var combinedRes = new SlidingResult {
                                Cancelled = false,
                                OracleOk = oracleOk,
                                MinScaledJacobian = hstats.MinScaledJacobian,
                                FoldedBoundaryQuads = ft,
                                HausdorffPctDiag = hdPct
                            };
                            string fc = ClassifySliding(combinedRes);
                            string st = oracleOk ? "Success" : "InvertedElements";
                            string note = (nvr ?? $"cap={cap} comps={solidComps.Count} d0={attemptDepthUsed} maxD={maxDepthUsed} adapt_rounds={rounds} slide={slideS:F2}s total={totalS:F2}s") + " " + phTag;
                            WriteRow(w1c, trackName, "thingi", id, mergedHexes.Count, topo.FreeVertices.Count, topo.BoundaryQuads.Count,
                                st, fc, totalInitInv, hstats.Invalid, totalOuter, totalStages, totalSweeps,
                                totalS, prepOnlyS, hstats.MinScaledJacobian, hstats.AverageScaledJacobian, hdPct, oracleOk,
                                p2, pr, ft, fe, fcQ, fr, fco, note);
                            Console.WriteLine($"[{trackName}] {id} d={attemptDepthUsed}->D{maxDepthUsed} comps={solidComps.Count} r={rounds} h={mergedHexes.Count} st={st} fc={fc} minSJ={hstats.MinScaledJacobian:F5} folds={ft} HD={hdPct:F3}% pow2={p2} par={pr} prep={prepOnlyS:F2}s slide={slideS:F2}s total={totalS:F2}s");
                        } else {
                            capSw.Stop();
                            double totalS = capSw.Elapsed.TotalSeconds;
                            double prepOnlyS = Math.Max(0.0, totalS - slideS);
                            string phTag = FormatPhaseNote(prepOnlyS, bvhMs, sampMs, allCaps);
                            if (failStatus == HexMeshStatus.Timeout || cancelled) {
                                WriteRow(w1c, trackName, "thingi", id, 0, 0, 0, "Cancelled", "T_Timeout", totalInitInv, 0, totalOuter, totalStages, totalSweeps, totalS, prepOnlyS, -1, -1, -1, false, "", "", 0, 0, 0, 0, 0, $"cap={cap} {failNote} {phTag}");
                                Console.WriteLine($"[{trackName}] {id} d={attemptDepthUsed} Cancelled total={totalS:F2}s ({failNote})");
                            } else if (failStatus == HexMeshStatus.HexBudgetExceeded) {
                                WriteRow(w1c, trackName, "thingi", id, 0, 0, 0, "HexBudgetExceeded", "B_HexCapExceeded", 0, 0, rounds, 0, 0, totalS, totalS, -1, -1, -1, false, "", "", 0, 0, 0, 0, 0, $"cap={cap} {failNote} {phTag}");
                                Console.WriteLine($"[{trackName}] {id} d={attemptDepthUsed} HexBudgetExceeded total={totalS:F2}s ({failNote})");
                            } else {
                                prepSkipped = true;
                                prepSkipReason = failNote;
                                WriteRow(w1c, trackName, "thingi", id, 0, 0, 0, "SkippedPrep", "SKIP", 0, 0, 0, 0, 0, totalS, totalS, -1, -1, -1, false, "", "", 0, 0, 0, 0, 0, prepSkipReason);
                                Console.WriteLine($"[{trackName}] {id} d={attemptDepthUsed} SkippedPrep {prepSkipReason} total={totalS:F2}s");
                            }
                        }
                    }
                }
            } else if (want1c) {
                var solidComps = OctreeDualMesher.DecomposeIntoSolidComponents(surf);
                if (solidComps.Count <= 1) {
                    if (adaptive) {
                        var captured = new List<AdaptiveCapture>();
                        double slideS = 0.0;
                        int rounds = 0;
                        bool reuseMismatch = false;
                        var psw = Stopwatch.StartNew();
                        var noFitOpts = new OctreeDualOptions {
                            BaseDepth = 3, SurfaceDepth = surfaceDepth, MaxOctreeDepth = maxOctreeDepth,
                            MaxHexes = 250_000, TimeoutSeconds = adaptiveTimeoutS, AllowDepthRetry = true, EnableFitting = false,
                            DebugLog = profile || trace,
                            AdaptiveErrorRefine = true, AdaptiveErrorThreshold = 0.005, AdaptiveMaxRounds = 3,
                            AdaptiveMaxHexes = 60_000, AdaptiveMaxDepth = 8,
                            AdaptiveFitter = (hm, ws, wd, rem) =>
                                RunAdaptiveFit(hm, ws, wd, rem, $"{id}.d{surfaceDepth}", captured, ref slideS, ref rounds, ref reuseMismatch)
                        };
                        var oRes = OctreeDualMesher.Mesh(surf, noFitOpts);
                        psw.Stop();
                        if (reuseMismatch) return 1;
                        AdaptiveCapture winCap = null;
                        if (oRes.HexMesh != null) {
                            for (int i = captured.Count - 1; i >= 0; i--) {
                                if (ReferenceEquals(captured[i].Mesh, oRes.HexMesh)) { winCap = captured[i]; break; }
                            }
                        }
                        if (oRes.HexMesh == null || winCap == null || !(oRes.Status == HexMeshStatus.Success || (oRes.Status == HexMeshStatus.OracleFailed && oRes.Pillowed))) {
                            WriteRow(w1c, "1C-sliding", "thingi", id, 0, 0, 0, "SkippedPrep", "SKIP", 0, 0, 0, 0, 0, psw.Elapsed.TotalSeconds, psw.Elapsed.TotalSeconds, -1, -1, -1, false, "", "", 0, 0, 0, 0, 0, $"{oRes.Status}: {oRes.Reason}");
                            Console.WriteLine($"[1C-sliding] {id} d={surfaceDepth} adapt SkippedPrep {oRes.Status}: {oRes.Reason} total={psw.Elapsed.TotalSeconds:F2}s");
                        } else {
                            var sr = winCap.Result;
                            var (p2, pr) = sr.OracleOk ? CombineInvariance(new List<AdaptiveCapture> { winCap }) : ("", "");
                            var topo = RunnerSingleMesh.AnalyzeHexTopology(oRes.HexMesh.Vertices, oRes.HexMesh.Hexes);
                            double totalS = psw.Elapsed.TotalSeconds;
                            double prepOnlyS = Math.Max(0.0, totalS - slideS);
                            string fc = ClassifySliding(sr);
                            string st = sr.Cancelled ? "Cancelled" : (sr.OracleOk ? "Success" : "InvertedElements");
                            string note = sr.OracleReason ?? $"adapt_rounds={rounds} maxD={oRes.DepthUsed} slide={slideS:F2}s total={totalS:F2}s";
                            WriteRow(w1c, "1C-sliding", "thingi", id, oRes.HexMesh.NumHexes, topo.FreeVertices.Count, topo.BoundaryQuads.Count,
                                st, fc, sr.InitialInvalidElements, sr.FinalInvalidElements, sr.OuterIterationsUsed, sr.UntanglerStagesUsed, sr.UntanglerSweepsUsed,
                                totalS, prepOnlyS, sr.MinScaledJacobian, sr.AvgScaledJacobian, sr.HausdorffPctDiag, sr.OracleOk,
                                p2, pr, sr.FoldedBoundaryQuads, sr.EdgeFoldedQuads, sr.CadFlipQuads, sr.ReflexQuads, sr.CollapsedQuads, note);
                            Console.WriteLine($"[1C-sliding] {id} d={surfaceDepth}->D{oRes.DepthUsed} r={rounds} h={oRes.HexMesh.NumHexes} st={st} fc={fc} minSJ={sr.MinScaledJacobian:F5} avgSJ={sr.AvgScaledJacobian:F5} folds={sr.FoldedBoundaryQuads} HD={sr.HausdorffPctDiag:F3}% pow2={p2} par={pr} prep={prepOnlyS:F2}s slide={slideS:F2}s total={totalS:F2}s");
                        }
                    } else {
                        var psw = Stopwatch.StartNew();
                        var noFitOpts = new OctreeDualOptions {
                            BaseDepth = 3, SurfaceDepth = surfaceDepth, MaxOctreeDepth = maxOctreeDepth, MaxHexes = 250_000, TimeoutSeconds = 60.0, AllowDepthRetry = true, EnableFitting = false
                        };
                        var oRes = OctreeDualMesher.Mesh(surf, noFitOpts);
                        psw.Stop();
                        if (oRes.HexMesh == null || !(oRes.Status == HexMeshStatus.Success || (oRes.Status == HexMeshStatus.OracleFailed && oRes.Pillowed))) {
                            WriteRow(w1c, "1C-sliding", "thingi", id, 0, 0, 0, "SkippedPrep", "SKIP", 0, 0, 0, 0, 0, psw.Elapsed.TotalSeconds, psw.Elapsed.TotalSeconds, -1, -1, -1, false, "", "", 0, 0, 0, 0, 0, $"{oRes.Status}: {oRes.Reason}");
                            Console.WriteLine($"[1C-sliding] {id} d={surfaceDepth} SkippedPrep {oRes.Status}: {oRes.Reason} prep={psw.Elapsed.TotalSeconds:F2}s");
                        } else {
                            var topo = RunnerSingleMesh.AnalyzeHexTopology(oRes.HexMesh.Vertices, oRes.HexMesh.Hexes);
                            var tsw = Stopwatch.StartNew();
                            var sr = SurfaceBoundarySlider.SlideAndUntangle(
                                oRes.HexMesh.Vertices, oRes.HexMesh.Hexes, surf, diag,
                                new SlidingOptions {
                                    EnableParallel = true,
                                    TracePhases = trace,
                                    UseReusableUntangler = true,
                                    CancelF = () => tsw.Elapsed.TotalSeconds >= meshTimeoutS
                                });
                            if (profile) PrintProfile($"{id}.new(d={surfaceDepth})", sr);
                            if (verifyReuse) {
                                var tswOld = Stopwatch.StartNew();
                                var srOld = SurfaceBoundarySlider.SlideAndUntangle(
                                    oRes.HexMesh.Vertices, oRes.HexMesh.Hexes, surf, diag,
                                    new SlidingOptions {
                                        EnableParallel = true,
                                        UseReusableUntangler = false,
                                        CancelF = () => tswOld.Elapsed.TotalSeconds >= meshTimeoutS
                                    });
                                if (profile) PrintProfile($"{id}.old(d={surfaceDepth})", srOld);
                                bool bitEq = ExactBitEqual(srOld.Vertices, sr.Vertices, 0);
                                Console.WriteLine($"  [verify-reuse] {id}(d={surfaceDepth}): bitIdentical={bitEq} old={srOld.ElapsedSeconds:F3}s new={sr.ElapsedSeconds:F3}s speedup={(srOld.ElapsedSeconds / Math.Max(sr.ElapsedSeconds, 1e-6)):F2}x");
                                if (!bitEq) return 1;
                            }
                            double totalS = psw.Elapsed.TotalSeconds + sr.ElapsedSeconds;
                            string fc = ClassifySliding(sr);
                            string st = sr.Cancelled ? "Cancelled" : (sr.OracleOk ? "Success" : "InvertedElements");
                            WriteRow(w1c, "1C-sliding", "thingi", id, oRes.HexMesh.NumHexes, topo.FreeVertices.Count, topo.BoundaryQuads.Count,
                                st, fc, sr.InitialInvalidElements, sr.FinalInvalidElements, sr.OuterIterationsUsed, sr.UntanglerStagesUsed, sr.UntanglerSweepsUsed,
                                totalS, psw.Elapsed.TotalSeconds, sr.MinScaledJacobian, sr.AvgScaledJacobian, sr.HausdorffPctDiag, sr.OracleOk,
                                "", "", sr.FoldedBoundaryQuads, sr.EdgeFoldedQuads, sr.CadFlipQuads, sr.ReflexQuads, sr.CollapsedQuads, sr.OracleReason ?? $"slide={sr.ElapsedSeconds:F2}s");
                            Console.WriteLine($"[1C-sliding] {id} d={surfaceDepth} h={oRes.HexMesh.NumHexes} st={st} fc={fc} minSJ={sr.MinScaledJacobian:F5} avgSJ={sr.AvgScaledJacobian:F5} folds={sr.FoldedBoundaryQuads} HD={sr.HausdorffPctDiag:F3}% prep={psw.Elapsed.TotalSeconds:F2}s slide={sr.ElapsedSeconds:F2}s total={totalS:F2}s");
                        }
                    }
                } else {
                    var mergedVerts = new List<Vector3d>();
                    var mergedHexes = new List<int[]>();
                    int remainingHexes = 250_000;
                    double totalPrepS = 0.0, totalSlideS = 0.0;
                    int totalInitInv = 0, totalOuter = 0, totalStages = 0, totalSweeps = 0;
                    int totalRounds = 0, maxDepthUsed = surfaceDepth;
                    bool cancelled = false, prepFailed = false, reuseMismatch = false;
                    string prepFailNote = "";

                    var totalSw = Stopwatch.StartNew();
                    for (int ci = 0; ci < solidComps.Count; ci++) {
                        DMesh3 comp = solidComps[ci];
                        if (adaptive) {
                            var captured = new List<AdaptiveCapture>();
                            double compSlideS = 0.0;
                            int compRounds = 0;
                            double compBudgetS = Math.Max(15.0, adaptiveTimeoutS - totalSw.Elapsed.TotalSeconds);
                            var psw = Stopwatch.StartNew();
                            var cOpts = new OctreeDualOptions {
                                BaseDepth = 3, SurfaceDepth = surfaceDepth, MaxOctreeDepth = maxOctreeDepth,
                                MaxHexes = Math.Max(1000, remainingHexes), TimeoutSeconds = compBudgetS,
                                AllowDepthRetry = true, EnableFitting = false,
                                DebugLog = profile || trace,
                                AdaptiveErrorRefine = true, AdaptiveErrorThreshold = 0.005, AdaptiveMaxRounds = 3,
                                AdaptiveMaxHexes = Math.Max(1000, Math.Min(60_000, remainingHexes)), AdaptiveMaxDepth = 8,
                                AdaptiveFitter = (hm, ws, wd, rem) =>
                                    RunAdaptiveFit(hm, ws, wd, rem, $"{id}.c{ci}.d{surfaceDepth}", captured, ref compSlideS, ref compRounds, ref reuseMismatch)
                            };
                            var oRes = OctreeDualMesher.Mesh(comp, cOpts);
                            psw.Stop();
                            if (reuseMismatch) return 1;
                            totalSlideS += compSlideS;
                            totalPrepS += Math.Max(0.0, psw.Elapsed.TotalSeconds - compSlideS);
                            totalRounds += compRounds;
                            maxDepthUsed = Math.Max(maxDepthUsed, oRes.DepthUsed);
                            AdaptiveCapture winCap = null;
                            if (oRes.HexMesh != null) {
                                for (int i = captured.Count - 1; i >= 0; i--) {
                                    if (ReferenceEquals(captured[i].Mesh, oRes.HexMesh)) { winCap = captured[i]; break; }
                                }
                            }
                            if (oRes.HexMesh == null || winCap == null || !(oRes.Status == HexMeshStatus.Success || (oRes.Status == HexMeshStatus.OracleFailed && oRes.Pillowed))) {
                                prepFailed = true;
                                prepFailNote = $"comp {ci + 1}/{solidComps.Count}: {oRes.Status}: {oRes.Reason}";
                                break;
                            }
                            var sr = winCap.Result;
                            remainingHexes -= oRes.HexMesh.NumHexes;
                            totalInitInv += sr.InitialInvalidElements;
                            totalOuter += sr.OuterIterationsUsed;
                            totalStages += sr.UntanglerStagesUsed;
                            totalSweeps += sr.UntanglerSweepsUsed;
                            if (sr.Cancelled) { cancelled = true; break; }

                            int vOff = mergedVerts.Count;
                            mergedVerts.AddRange(oRes.HexMesh.Vertices);
                            foreach (var h in oRes.HexMesh.Hexes) {
                                var nh = new int[8];
                                for (int k = 0; k < 8; k++) nh[k] = h[k] + vOff;
                                mergedHexes.Add(nh);
                            }
                        } else {
                            var psw = Stopwatch.StartNew();
                            var cOpts = new OctreeDualOptions {
                                BaseDepth = 3, SurfaceDepth = surfaceDepth, MaxOctreeDepth = maxOctreeDepth,
                                MaxHexes = Math.Max(1000, remainingHexes), TimeoutSeconds = 60.0,
                                AllowDepthRetry = true, EnableFitting = false
                            };
                            var oRes = OctreeDualMesher.Mesh(comp, cOpts);
                            psw.Stop();
                            totalPrepS += psw.Elapsed.TotalSeconds;
                            if (oRes.HexMesh == null || !(oRes.Status == HexMeshStatus.Success || (oRes.Status == HexMeshStatus.OracleFailed && oRes.Pillowed))) {
                                prepFailed = true;
                                prepFailNote = $"comp {ci + 1}/{solidComps.Count}: {oRes.Status}: {oRes.Reason}";
                                break;
                            }
                            remainingHexes -= oRes.HexMesh.NumHexes;
                            double compDiag = comp.CachedBounds.DiagonalLength;
                            var sr = SurfaceBoundarySlider.SlideAndUntangle(
                                oRes.HexMesh.Vertices, oRes.HexMesh.Hexes, comp, compDiag,
                                new SlidingOptions {
                                    EnableParallel = true,
                                    TracePhases = trace,
                                    UseReusableUntangler = true,
                                    CancelF = () => totalSw.Elapsed.TotalSeconds >= meshTimeoutS
                                });
                            if (profile) PrintProfile($"{id}.c{ci}(d={surfaceDepth})", sr);
                            totalSlideS += sr.ElapsedSeconds;
                            totalInitInv += sr.InitialInvalidElements;
                            totalOuter += sr.OuterIterationsUsed;
                            totalStages += sr.UntanglerStagesUsed;
                            totalSweeps += sr.UntanglerSweepsUsed;
                            if (sr.Cancelled) { cancelled = true; break; }

                            int vOff = mergedVerts.Count;
                            mergedVerts.AddRange(sr.Vertices);
                            foreach (var h in oRes.HexMesh.Hexes) {
                                var nh = new int[8];
                                for (int k = 0; k < 8; k++) nh[k] = h[k] + vOff;
                                mergedHexes.Add(nh);
                            }
                        }
                    }

                    if (prepFailed) {
                        WriteRow(w1c, "1C-sliding", "thingi", id, 0, 0, 0, "SkippedPrep", "SKIP", 0, 0, 0, 0, 0, totalPrepS, totalPrepS, -1, -1, -1, false, "", "", 0, 0, 0, 0, 0, prepFailNote);
                        Console.WriteLine($"[1C-sliding] {id} d={surfaceDepth} SkippedPrep {prepFailNote} prep={totalPrepS:F2}s");
                    } else {
                        var topo = RunnerSingleMesh.AnalyzeHexTopology(mergedVerts, mergedHexes);
                        string nvr = HexMeshQuality.NotValidReason(mergedVerts, mergedHexes);
                        bool oracleOk = !cancelled && nvr == null;
                        HexQualityStatistics hstats = HexMeshQuality.Measure(mergedVerts, mergedHexes);
                        CountStage0Folds(mergedVerts, mergedHexes, surf, diag, out int ft, out int fe, out int fcQ, out int fr, out int fco);
                        double hdPct = -1.0;
                        if (!cancelled) {
                            try {
                                var hexAll = new SpikeHexMesh();
                                hexAll.Vertices.AddRange(mergedVerts);
                                foreach (var h in mergedHexes) hexAll.Hexes.Add((int[])h.Clone());
                                DMesh3 skin = hexAll.ExtractBoundaryDMesh3(out _, out _);
                                var hd = new MeshHausdorffDistance(skin, surf) {
                                    Symmetric = true,
                                    RelativeTolerance = 1e-3,
                                    MaxSubdivisions = 2_000_000,
                                    CancelF = () => totalSw.Elapsed.TotalSeconds >= (adaptive ? adaptiveTimeoutS : meshTimeoutS)
                                };
                                if (hd.Compute()) hdPct = diag > 0 ? (100.0 * hd.UpperBound / diag) : 0.0;
                            } catch (Exception ex) {
                                if (string.IsNullOrEmpty(nvr)) nvr = $"hausdorff error: {ex.Message}";
                            }
                        }
                        double totalS = totalSw.Elapsed.TotalSeconds;
                        var combinedRes = new SlidingResult {
                            Cancelled = cancelled,
                            OracleOk = oracleOk,
                            MinScaledJacobian = hstats.MinScaledJacobian,
                            FoldedBoundaryQuads = ft,
                            HausdorffPctDiag = hdPct
                        };
                        string fc = ClassifySliding(combinedRes);
                        string st = cancelled ? "Cancelled" : (oracleOk ? "Success" : "InvertedElements");
                        string note = nvr ?? (adaptive ? $"comps={solidComps.Count} adapt_rounds={totalRounds} maxD={maxDepthUsed} slide={totalSlideS:F2}s total={totalS:F2}s" : $"comps={solidComps.Count} slide={totalSlideS:F2}s");
                        WriteRow(w1c, "1C-sliding", "thingi", id, mergedHexes.Count, topo.FreeVertices.Count, topo.BoundaryQuads.Count,
                            st, fc, totalInitInv, hstats.Invalid, totalOuter, totalStages, totalSweeps,
                            totalS, totalPrepS, hstats.MinScaledJacobian, hstats.AverageScaledJacobian, hdPct, oracleOk,
                            "", "", ft, fe, fcQ, fr, fco, note);
                        Console.WriteLine($"[1C-sliding] {id} d={surfaceDepth}->D{maxDepthUsed} comps={solidComps.Count} r={totalRounds} h={mergedHexes.Count} st={st} fc={fc} minSJ={hstats.MinScaledJacobian:F5} avgSJ={hstats.AverageScaledJacobian:F5} folds={ft}(e={fe},c={fcQ},r={fr},co={fco}) HD={hdPct:F3}% prep={totalPrepS:F2}s slide={totalSlideS:F2}s total={totalS:F2}s");
                    }
                }
            }

            if (want1s) {
                var s0sw = Stopwatch.StartNew();
                var s0Opts = new OctreeDualOptions {
                    BaseDepth = 3, SurfaceDepth = surfaceDepth, MaxOctreeDepth = maxOctreeDepth, MaxHexes = 250_000, TimeoutSeconds = meshTimeoutS, AllowDepthRetry = true, EnableFitting = true
                };
                var s0Res = OctreeDualMesher.Mesh(surf, s0Opts);
                s0sw.Stop();
                if (s0Res.HexMesh == null) {
                    WriteRow(w1s, "1S-stage0", "thingi", id, 0, 0, 0, s0Res.Status.ToString(), "Stage0Fail", 0, 0, 0, 0, 0, s0sw.Elapsed.TotalSeconds, 0, -1, -1, -1, false, "", "", 0, 0, 0, 0, 0, s0Res.Reason ?? "");
                    Console.WriteLine($"[1S-stage0]  {id} d={surfaceDepth} {s0Res.Status} t={s0sw.Elapsed.TotalSeconds:F2}s ({s0Res.Reason})");
                } else {
                    var topo = RunnerSingleMesh.AnalyzeHexTopology(s0Res.HexMesh.Vertices, s0Res.HexMesh.Hexes);
                    var surfTopo = MeshStatsHelper.ComputeSurfaceStats(surf);
                    string fullOracleErr = s0Res.OracleReason ?? HexMeshOracle.NotValidReason(s0Res.HexMesh, surfTopo);
                    string nvr = HexMeshQuality.NotValidReason(s0Res.HexMesh.Vertices, s0Res.HexMesh.Hexes);
                    var st = HexMeshQuality.Measure(s0Res.HexMesh.Vertices, s0Res.HexMesh.Hexes);
                    bool ok = (s0Res.Status == HexMeshStatus.Success) && (nvr == null) && (fullOracleErr == null);
                    double hdPct = (ok && (s0Res.HausdorffDist > 0.0 || !s0Res.Pillowed)) ? (s0Res.HausdorffRelDiag * 100.0) : -1.0;
                    CountStage0Folds(s0Res.HexMesh.Vertices, s0Res.HexMesh.Hexes, surf, diag, out int ft, out int fe, out int fc, out int fr, out int fco);
                    string fcls = s0Res.Status == HexMeshStatus.TopologyMismatch || fullOracleErr != null
                        ? "TopologyMismatch"
                        : (!ok ? "Stage0Invalid" : (ft > 0 ? "Q_2D_QuadFold" : (st.MinScaledJacobian < 0.10 ? "Q_LowMinSJ" : (hdPct > 0.5 ? "G_HausdorffOver05" : "NONE"))));
                    string errNote = fullOracleErr ?? nvr ?? s0Res.Reason ?? "";
                    WriteRow(w1s, "1S-stage0", "thingi", id, s0Res.HexMesh.NumHexes, topo.FreeVertices.Count, topo.BoundaryQuads.Count,
                        ok ? "Success" : s0Res.Status.ToString(), fcls, 0, st.Invalid, s0Res.FitIterations, 0, 0,
                        s0sw.Elapsed.TotalSeconds, 0, st.MinScaledJacobian, st.AverageScaledJacobian, hdPct, ok,
                        "", "", ft, fe, fc, fr, fco, errNote);
                    Console.WriteLine($"[1S-stage0]  {id} d={surfaceDepth} h={s0Res.HexMesh.NumHexes} valid={ok} fc={fcls} iters={s0Res.FitIterations} minSJ={st.MinScaledJacobian:F5} avgSJ={st.AverageScaledJacobian:F5} folds={ft}(e={fe},c={fc},r={fr},co={fco}) HD={hdPct:F3}% t={s0sw.Elapsed.TotalSeconds:F2}s");
                }
            }
            return 0;
        }
    }
}
