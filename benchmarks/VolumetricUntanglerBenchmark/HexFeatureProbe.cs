// Diagnostic probe for #3092 (Amendment 4): where does the final Hausdorff distance of a hex boundary live?
// Benchmark-only, no library change. Sampled symmetric Hausdorff distance between the hex skin and the input,
// split by the distance of the worst samples to a detected crease (30 deg, as the slider's FeatureIndex) and to a
// thin wall / narrow gap, plus forced "ceiling" variants of the skin (all skin vertices projected onto the input,
// then vertices near creases snapped onto the crease), which ignore hex validity on purpose.
using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Linq;
using g3;
using gs;
using HexMeshSpike;

namespace VolumetricUntanglerBenchmark
{
    internal static class HexFeatureProbe
    {
        public static string OutPath = null;
        public const string Header =
            "id,hexes,skin_tris,exact_hd_pct,samp_hd_pct,hd_noC1,hd_noC2,hd_noC3,hd_noThin,hd_noC2_noThin,hd_C2only,worst_dcrease_h,worst_thin," +
            "n_over05,n_over05_C2,n_over05_thin,proj_hd,proj_snap1_hd,proj_snap2_hd,samples,t_s,naive_snap1_inv_hexes,naive_snap1_min_sj,naive_snap1_moved";

        sealed class Samples
        {
            public List<Vector3d> P = new List<Vector3d>();
        }

        static void SampleMesh(DMesh3 m, double s, List<Vector3d> outP)
        {
            foreach (int tid in m.TriangleIndices()) {
                m.GetTriVertices(tid, ref tmpA, ref tmpB, ref tmpC);
                double l = Math.Max((tmpB - tmpA).Length, Math.Max((tmpC - tmpB).Length, (tmpA - tmpC).Length));
                int k = (int)Math.Max(1, Math.Min(64, Math.Ceiling(l / s)));
                for (int i = 0; i <= k; i++)
                    for (int j = 0; j + i <= k; j++) {
                        double u = (double)i / k, v = (double)j / k;
                        outP.Add(tmpA + u * (tmpB - tmpA) + v * (tmpC - tmpA));
                    }
            }
        }
        [ThreadStatic] static Vector3d tmpA, tmpB, tmpC;

        static double EstimateCount(DMesh3 m, double s)
        {
            double n = 0;
            foreach (int tid in m.TriangleIndices()) {
                m.GetTriVertices(tid, ref tmpA, ref tmpB, ref tmpC);
                double l = Math.Max((tmpB - tmpA).Length, Math.Max((tmpC - tmpB).Length, (tmpA - tmpC).Length));
                double k = Math.Max(1, Math.Min(64, Math.Ceiling(l / s)));
                n += (k + 1) * (k + 2) / 2.0;
            }
            return n;
        }

        static Triangle3d TriOf(DMesh3 m, int tid)
        {
            Vector3d a = Vector3d.Zero, b = Vector3d.Zero, c = Vector3d.Zero;
            m.GetTriVertices(tid, ref a, ref b, ref c);
            return new Triangle3d(a, b, c);
        }

        static double MaxEdge(DMesh3 m, int tid)
        {
            m.GetTriVertices(tid, ref tmpA, ref tmpB, ref tmpC);
            return Math.Max((tmpB - tmpA).Length, Math.Max((tmpC - tmpB).Length, (tmpA - tmpC).Length));
        }

        sealed class InputCtx
        {
            public DMesh3 Surf;
            public DMeshAABBTree3 Tree;
            public double Diag;
            public SurfaceBoundarySlider.FeatureIndex Feat;
            public List<Vector3d> P;           // input samples
            public double[] DCrease;            // distance of input sample to nearest crease (absolute), +inf if none within reach
            public double[] Thick;              // lazily: min hit distance along +-normal, capped; NaN = not computed
            public int[] NearTri;               // lazily no; unused for input samples (thickness uses own tri via nearest)
            public double ThickCap;
        }

        static double Thickness(InputCtx c, Vector3d q)
        {
            int tid = c.Tree.FindNearestTriangle(q, out double d2);
            if (tid < 0) return double.MaxValue;
            Vector3d n = c.Surf.GetTriNormal(tid);
            double best = double.MaxValue;
            double eps = 1e-6 * c.Diag;
            for (int sgn = -1; sgn <= 1; sgn += 2) {
                Vector3d dir = n * sgn;
                var ray = new Ray3d(q + dir * eps, dir);
                int ht = c.Tree.FindNearestHitTriangle(ray, c.ThickCap);
                if (ht < 0) continue;
                var intr = new IntrRay3Triangle3(ray, TriOf(c.Surf, ht)).Compute();
                if (intr.Find()) best = Math.Min(best, intr.RayParameter + eps);
            }
            return best;
        }

        sealed class EvalResult
        {
            public double All, NoC1, NoC2, NoC3, NoThin, NoC2NoThin, C2Only, WorstDcrH;
            public bool WorstThin;
            public int Over05, Over05C2, Over05Thin;
            public int Samples;
            public double InToSkin, SkinToIn, WorstInDcrH, WorstSkinDcrH;
        }

        static EvalResult Evaluate(InputCtx c, DMesh3 skin, double s, int sampleCap)
        {
            var res = new EvalResult();
            var skinTree = new DMeshAABBTree3(skin, true);
            double thr05 = 0.005 * c.Diag;
            double worstD = -1;

            void Consume(double d, double h, double dcr, Func<bool> thinF, bool isIn, int idx)
            {
                if (isIn) { if (d > res.InToSkin) { res.InToSkin = d; res.WorstInDcrH = (dcr >= double.MaxValue / 2 || h <= 0) ? 99 : dcr / h; } }
                else if (d > res.SkinToIn) { res.SkinToIn = d; res.WorstSkinDcrH = (dcr >= double.MaxValue / 2 || h <= 0) ? 99 : dcr / h; }
                if (d > res.All) { res.All = d; res.WorstDcrH = (dcr >= double.MaxValue / 2 || h <= 0) ? 99 : dcr / h; }
                bool near1 = dcr <= 1 * h, near2 = dcr <= 2 * h, near3 = dcr <= 3 * h;
                if (!near1 && d > res.NoC1) res.NoC1 = d;
                if (!near2 && d > res.NoC2) res.NoC2 = d;
                if (!near3 && d > res.NoC3) res.NoC3 = d;
                if (near2 && d > res.C2Only) res.C2Only = d;
                if (d > thr05) {
                    res.Over05++;
                    if (near2) res.Over05C2++;
                    bool thin = thinF();
                    if (thin) res.Over05Thin++;
                    if (d > worstD) { worstD = d; res.WorstThin = thin; }
                    if (!thin && d > res.NoThin) res.NoThin = d;
                    if (!thin && !near2 && d > res.NoC2NoThin) res.NoC2NoThin = d;
                } else {
                    // below 0.5 % the thin test is not needed: the value cannot exceed what already decides; track conservatively
                    if (d > res.NoThin) res.NoThin = d;
                    if (!near2 && d > res.NoC2NoThin) res.NoC2NoThin = d;
                }
            }

            // input -> skin
            for (int i = 0; i < c.P.Count; i++) {
                Vector3d p = c.P[i];
                int tid = skinTree.FindNearestTriangle(p, out double d2);
                if (tid < 0) continue;
                double d = Math.Sqrt(d2);
                double h = MaxEdge(skin, tid);
                int ii = i;
                Consume(d, h, c.DCrease[i], () => {
                    if (double.IsNaN(c.Thick[ii])) c.Thick[ii] = Thickness(c, c.P[ii]);
                    return c.Thick[ii] < 3 * h;
                }, true, i);
            }
            // skin -> input
            var sp = new List<Vector3d>();
            var sh = new List<double>();
            foreach (int tid in skin.TriangleIndices()) {
                int before = sp.Count;
                skin.GetTriVertices(tid, ref tmpA, ref tmpB, ref tmpC);
                double h = MaxEdge(skin, tid);
                int k = (int)Math.Max(1, Math.Min(32, Math.Ceiling(h / s)));
                for (int i = 0; i <= k; i++)
                    for (int j = 0; j + i <= k; j++) {
                        double u = (double)i / k, v = (double)j / k;
                        sp.Add(tmpA + u * (tmpB - tmpA) + v * (tmpC - tmpA));
                        sh.Add(h);
                    }
            }
            for (int i = 0; i < sp.Count; i++) {
                Vector3d p = sp[i];
                int tid = c.Tree.FindNearestTriangle(p, out double d2);
                if (tid < 0) continue;
                double d = Math.Sqrt(d2);
                double h = sh[i];
                double dcr = double.MaxValue;
                if (c.Feat.FindNearestCreasePoint(p, 0.1 * c.Diag, out _, out double dd)) dcr = dd;
                Vector3d pp = p;
                Consume(d, h, dcr, () => {
                    int nt = c.Tree.FindNearestTriangle(pp, out _);
                    Vector3d cq = nt >= 0 ? new DistPoint3Triangle3(pp, TriOf(c.Surf, nt)).Compute().TriangleClosest : pp;
                    return Thickness(c, cq) < 3 * h;
                }, false, i);
            }
            res.Samples = c.P.Count + sp.Count;
            return res;
        }

        // naive snap on the hex mesh itself: boundary vertices projected onto the input, then snapped onto a crease within 1 local edge;
        // no guards, so the count of inverted hexes says how much room the slider's guarded moves would have to find
        static string NaiveSnap(InputCtx c, List<Vector3d> verts, List<int[]> hexes)
        {
            var topo = RunnerSingleMesh.AnalyzeHexTopology(verts, hexes);
            var bv = new Dictionary<int, (double sum, int n)>();
            foreach (var bq in topo.BoundaryQuads)
                for (int k = 0; k < 4; k++) {
                    int a = bq.q[k], b = bq.q[(k + 1) & 3];
                    double l = (verts[a] - verts[b]).Length;
                    bv.TryGetValue(a, out var ta); bv[a] = (ta.sum + l, ta.n + 1);
                    bv.TryGetValue(b, out var tb); bv[b] = (tb.sum + l, tb.n + 1);
                }
            var nv = verts.ToArray();
            int moved = 0;
            foreach (var kv in bv) {
                Vector3d p = verts[kv.Key];
                int tid = c.Tree.FindNearestTriangle(p, out _);
                if (tid < 0) continue;
                Vector3d q = new DistPoint3Triangle3(p, TriOf(c.Surf, tid)).Compute().TriangleClosest;
                double h = kv.Value.sum / kv.Value.n;
                if (c.Feat.FindNearestCreasePoint(q, h, out Vector3d cp, out _)) q = cp;
                nv[kv.Key] = q; moved++;
            }
            var st = HexMeshQuality.Measure(nv, hexes);
            return $"{st.Invalid},{st.MinScaledJacobian.ToString("F4", CultureInfo.InvariantCulture)},{moved}";
        }

        // cause census for the variants that get worse: one-sided maxima, exact HD, damaged triangles, snapped vertices, and a
        // guarded snap (crease corners first; a move is refused if an incident triangle flips or loses 80 % of its area)
        static void Diagnose(string id, InputCtx c, DMesh3 skin, double s, int cap, EvalResult rp, EvalResult r1, EvalResult r2)
        {
            var proj = ProjectAndSnap(c, skin, 0);
            var m1 = ProjectAndSnap(c, skin, 1);
            var m2 = ProjectAndSnap(c, skin, 2);
            var g1 = GuardedSnap(c, proj, 1, out int g1Moved, out int g1Refused);
            var g2 = GuardedSnap(c, proj, 2, out int g2Moved, out int g2Refused);
            var rg1 = Evaluate(c, g1, s, cap);
            var rg2 = Evaluate(c, g2, s, cap);
            var path = Path.Combine(Path.GetDirectoryName(Path.GetFullPath(OutPath)) ?? ".", "diag.csv");
            bool hdr = !File.Exists(path);
            using var w = new StreamWriter(path, true);
            if (hdr) w.WriteLine("id,variant,samp_hd,exact_hd,in_to_skin,skin_to_in,worst_in_dcrease_h,worst_skin_dcrease_h,damaged_tris,snapped,refused");
            void Row(string name, DMesh3 m, EvalResult r, int moved, int refused)
            {
                int snapped = moved >= 0 ? moved : Moved(proj, m);
                string F(double x) => (100.0 * x / c.Diag).ToString("F4", CultureInfo.InvariantCulture);
                w.WriteLine(string.Join(",", new[] { id, name, F(r.All), ExactHd(m, c.Surf, c.Diag).ToString("F4", CultureInfo.InvariantCulture),
                    F(r.InToSkin), F(r.SkinToIn), r.WorstInDcrH.ToString("F2", CultureInfo.InvariantCulture), r.WorstSkinDcrH.ToString("F2", CultureInfo.InvariantCulture),
                    Damaged(proj, m).ToString(), snapped.ToString(), refused.ToString() }));
            }
            Row("proj", proj, rp, 0, 0);
            Row("snap1", m1, r1, -1, 0);
            Row("snap2", m2, r2, -1, 0);
            Row("guard1", g1, rg1, g1Moved, g1Refused);
            Row("guard2", g2, rg2, g2Moved, g2Refused);
        }

        static int Moved(DMesh3 a, DMesh3 b)
        {
            int n = 0;
            foreach (int v in a.VertexIndices()) if ((a.GetVertex(v) - b.GetVertex(v)).LengthSquared > 0) n++;
            return n;
        }

        static Vector3d Cross(DMesh3 m, int tid)
        {
            var t = TriOf(m, tid);
            return (t.V1 - t.V0).Cross(t.V2 - t.V0);
        }

        static bool Bad(Vector3d before, Vector3d after) => after.Length < 0.2 * before.Length || before.Dot(after) <= 0;

        static int Damaged(DMesh3 before, DMesh3 after)
        {
            int n = 0;
            foreach (int t in before.TriangleIndices()) if (Bad(Cross(before, t), Cross(after, t))) n++;
            return n;
        }

        static DMesh3 GuardedSnap(InputCtx c, DMesh3 proj, double r, out int moved, out int refused)
        {
            var m = new DMesh3(proj);
            var done = new HashSet<int>();
            int nm = 0, nr = 0;
            var hv = new double[m.MaxVertexID];
            foreach (int v in proj.VertexIndices()) {
                double sum = 0; int n = 0;
                foreach (int nb in proj.VtxVerticesItr(v)) { sum += (proj.GetVertex(nb) - proj.GetVertex(v)).Length; n++; }
                hv[v] = n > 0 ? sum / n : 0;
            }
            bool Try(int v, Vector3d q)
            {
                Vector3d old = m.GetVertex(v);
                m.SetVertex(v, q);
                foreach (int t in m.VtxTrianglesItr(v))
                    if (Bad(Cross(proj, t), Cross(m, t))) { m.SetVertex(v, old); nr++; return false; }
                nm++; done.Add(v);
                return true;
            }
            // corners: the nearest skin vertex of each crease corner takes it
            foreach (var corner in c.Feat.Corners) {
                int best = -1; double bd = double.MaxValue;
                foreach (int v in proj.VertexIndices()) {
                    if (done.Contains(v)) continue;
                    double d = (proj.GetVertex(v) - corner).Length;
                    if (d < bd) { bd = d; best = v; }
                }
                if (best >= 0 && bd <= r * hv[best]) Try(best, corner);
            }
            var cand = new List<(double d, int v, Vector3d q)>();
            foreach (int v in proj.VertexIndices()) {
                if (done.Contains(v)) continue;
                Vector3d p = proj.GetVertex(v);
                if (hv[v] > 0 && c.Feat.FindNearestCreasePoint(p, r * hv[v], out Vector3d cp, out double d)) cand.Add((d, v, cp));
            }
            cand.Sort((x, y) => x.d != y.d ? x.d.CompareTo(y.d) : x.v.CompareTo(y.v));
            foreach (var (_, v, q) in cand) Try(v, q);
            moved = nm; refused = nr;
            return m;
        }

        static DMesh3 ProjectAndSnap(InputCtx c, DMesh3 skin, double r)
        {
            var m = new DMesh3(skin);
            var newPos = new Vector3d[m.MaxVertexID];
            foreach (int vid in m.VertexIndices()) {
                Vector3d p = m.GetVertex(vid);
                int tid = c.Tree.FindNearestTriangle(p, out _);
                Vector3d q = p;
                if (tid >= 0) {
                    q = new DistPoint3Triangle3(p, TriOf(c.Surf, tid)).Compute().TriangleClosest;
                }
                if (r > 0) {
                    double hsum = 0; int cnt = 0;
                    foreach (int nb in m.VtxVerticesItr(vid)) { hsum += (m.GetVertex(nb) - p).Length; cnt++; }
                    double h = cnt > 0 ? hsum / cnt : 0;
                    if (h > 0 && c.Feat.FindNearestCreasePoint(q, r * h, out Vector3d cp, out _)) q = cp;
                }
                newPos[vid] = q;
            }
            foreach (int vid in m.VertexIndices()) m.SetVertex(vid, newPos[vid]);
            return m;
        }

        public static void Run(string id, DMesh3 surf, List<Vector3d> verts, List<int[]> hexes, double diag, double exactHdPct)
        {
            if (OutPath == null || diag <= 0) return;
            var sw = System.Diagnostics.Stopwatch.StartNew();
            try {
                var hm = new SpikeHexMesh();
                hm.Vertices.AddRange(verts);
                foreach (var h in hexes) hm.Hexes.Add((int[])h.Clone());
                DMesh3 skin = hm.ExtractBoundaryDMesh3(out _, out _);
                RunSkin(id, surf, skin, diag, exactHdPct, hexes.Count, sw, c => NaiveSnap(c, verts, hexes));
            } catch (Exception ex) {
                WriteLine($"{id},ERR,{ex.GetType().Name}: {ex.Message.Replace(',', ';').Replace('\n', ' ')}");
                Console.WriteLine($"[hex-probe] {id} ERROR {ex.Message}");
            }
        }

        static void RunSkin(string id, DMesh3 surf, DMesh3 skin, double diag, double exactHdPct, int nHexes, System.Diagnostics.Stopwatch sw, Func<InputCtx, string> extra = null)
        {
            {
                double s = 5e-4 * diag;
                const int cap = 1_500_000;
                while (EstimateCount(surf, s) > cap && s < 0.01 * diag) s *= 1.25;

                var c = new InputCtx { Surf = surf, Diag = diag, Tree = new DMeshAABBTree3(surf, true), ThickCap = 0.25 * diag };
                c.Feat = new SurfaceBoundarySlider.FeatureIndex(surf, 30.0, diag);
                c.P = new List<Vector3d>();
                SampleMesh(surf, s, c.P);
                foreach (var (a, b) in c.Feat.Segments) {
                    int k = (int)Math.Max(1, Math.Ceiling((b - a).Length / (s * 0.5)));
                    for (int i = 0; i <= k; i++) c.P.Add(a + (b - a) * ((double)i / k));
                }
                c.DCrease = new double[c.P.Count];
                c.Thick = new double[c.P.Count];
                for (int i = 0; i < c.P.Count; i++) {
                    c.Thick[i] = double.NaN;
                    c.DCrease[i] = c.Feat.FindNearestCreasePoint(c.P[i], 0.1 * diag, out _, out double dd) ? dd : double.MaxValue;
                }

                var r0 = Evaluate(c, skin, s, cap);
                var rp = Evaluate(c, ProjectAndSnap(c, skin, 0), s, cap);
                var r1 = Evaluate(c, ProjectAndSnap(c, skin, 1), s, cap);
                var r2 = Evaluate(c, ProjectAndSnap(c, skin, 2), s, cap);
                Diagnose(id, c, skin, s, cap, rp, r1, r2);

                string F(double x) => (100.0 * x / diag).ToString("F4", CultureInfo.InvariantCulture);
                string line = string.Join(",", new[] {
                    id, nHexes.ToString(), skin.TriangleCount.ToString(),
                    exactHdPct.ToString("F4", CultureInfo.InvariantCulture), F(r0.All), F(r0.NoC1), F(r0.NoC2), F(r0.NoC3), F(r0.NoThin), F(r0.NoC2NoThin), F(r0.C2Only),
                    r0.WorstDcrH.ToString("F2", CultureInfo.InvariantCulture), r0.WorstThin ? "1" : "0",
                    r0.Over05.ToString(), r0.Over05C2.ToString(), r0.Over05Thin.ToString(),
                    F(rp.All), F(r1.All), F(r2.All), r0.Samples.ToString(), sw.Elapsed.TotalSeconds.ToString("F1", CultureInfo.InvariantCulture),
                    extra != null ? extra(c) : "-,-,-"
                });
                WriteLine(line);
                Console.WriteLine($"[hex-probe] {id} exact={exactHdPct:F3}% samp={F(r0.All)}% noC2={F(r0.NoC2)}% noC2noThin={F(r0.NoC2NoThin)}% proj={F(rp.All)}% snap1={F(r1.All)}% snap2={F(r2.All)}% t={sw.Elapsed.TotalSeconds:F1}s");
            }
        }

        // ---- procedural canaries (known gain) ----
        static DMesh3 BoxGrid(int n, double inset, Func<Vector3d, Vector3d> xf)
        {
            var m = new DMesh3();
            for (int face = 0; face < 6; face++) {
                int axis = face / 2; double side = (face % 2 == 0) ? 0.0 : 1.0;
                int[] vid = new int[(n + 1) * (n + 1)];
                for (int i = 0; i <= n; i++)
                    for (int j = 0; j <= n; j++) {
                        double a = inset + (1 - 2 * inset) * i / n, b = inset + (1 - 2 * inset) * j / n;
                        Vector3d p = axis == 0 ? new Vector3d(side, a, b) : axis == 1 ? new Vector3d(a, side, b) : new Vector3d(a, b, side);
                        vid[i * (n + 1) + j] = m.AppendVertex(xf(p));
                    }
                for (int i = 0; i < n; i++)
                    for (int j = 0; j < n; j++) {
                        int v00 = vid[i * (n + 1) + j], v10 = vid[(i + 1) * (n + 1) + j], v01 = vid[i * (n + 1) + j + 1], v11 = vid[(i + 1) * (n + 1) + j + 1];
                        m.AppendTriangle(v00, v10, v11); m.AppendTriangle(v00, v11, v01);
                    }
            }
            return m;
        }

        public static void RunCanaries()
        {
            if (OutPath == null) return;
            var q = new Quaterniond(new Vector3d(0.3, 0.8, 0.5).Normalized, 37.0);
            Func<Vector3d, Vector3d> rot = p => q * (p - new Vector3d(0.5, 0.5, 0.5));
            // known gain: an oblique roof (two planes, crease along y), skin = face grids with a gap of g on both sides of the crease
            var roof = new DMesh3();
            Func<double, double, Vector3d> rp = (x, y) => rot(new Vector3d(x, y, -0.6 * Math.Abs(x)) + new Vector3d(0.5, 0.5, 0.5));
            int a0 = roof.AppendVertex(rp(-1, 0)), a1 = roof.AppendVertex(rp(0, 0)), a2 = roof.AppendVertex(rp(0, 1)), a3 = roof.AppendVertex(rp(-1, 1));
            int b0 = roof.AppendVertex(rp(1, 0)), b2 = roof.AppendVertex(rp(1, 1));
            roof.AppendTriangle(a0, a1, a2); roof.AppendTriangle(a0, a2, a3); roof.AppendTriangle(a1, b0, b2); roof.AppendTriangle(a1, b2, a2);
            var skinR = new DMesh3();
            double g = 0.05; int nx = 20, ny = 10;
            for (int side = -1; side <= 1; side += 2) {
                int[,] id2 = new int[nx + 1, ny + 1];
                for (int i = 0; i <= nx; i++) for (int j = 0; j <= ny; j++) {
                    double x = side * (g + (1 - g) * i / nx);
                    id2[i, j] = skinR.AppendVertex(rp(x, (double)j / ny));
                }
                for (int i = 0; i < nx; i++) for (int j = 0; j < ny; j++) {
                    skinR.AppendTriangle(id2[i, j], id2[i + 1, j], id2[i + 1, j + 1]); skinR.AppendTriangle(id2[i, j], id2[i + 1, j + 1], id2[i, j + 1]);
                }
            }
            double diagB = roof.GetBounds().DiagonalLength;
            var swB = System.Diagnostics.Stopwatch.StartNew();
            RunSkin("canary-roof-gap", roof, skinR, diagB, ExactHd(skinR, roof, diagB), 0, swB);
            // control: sphere has no creases; snap must equal proj
            var sph = new Sphere3Generator_NormalizedCube { Radius = 0.5, EdgeVertices = 25 }.Generate().MakeDMesh();
            var skinS = new Sphere3Generator_NormalizedCube { Radius = 0.49, EdgeVertices = 13 }.Generate().MakeDMesh();
            var swS = System.Diagnostics.Stopwatch.StartNew();
            RunSkin("canary-sphere", sph, skinS, 1.0, ExactHd(skinS, sph, 1.0), 0, swS);
        }

        static double ExactHd(DMesh3 a, DMesh3 b, double diag)
        {
            var hd = new MeshHausdorffDistance(a, b) { Symmetric = true, RelativeTolerance = 1e-3, MaxSubdivisions = 2_000_000 };
            return hd.Compute() ? 100.0 * hd.UpperBound / diag : -1;
        }

        static void WriteLine(string line)
        {
            string dir = Path.GetDirectoryName(Path.GetFullPath(OutPath));
            if (!string.IsNullOrEmpty(dir)) Directory.CreateDirectory(dir);
            bool hdr = !File.Exists(OutPath) || new FileInfo(OutPath).Length == 0;
            using (var w = new StreamWriter(OutPath, true)) {
                if (hdr) w.WriteLine(Header);
                w.WriteLine(line);
            }
        }
    }
}
