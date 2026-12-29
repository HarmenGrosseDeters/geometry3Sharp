using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Globalization;
using System.Text.Json;
using g3;
using gs;

namespace PcHarness
{
    public static class PointCloudEvalRunner
    {
        static readonly CultureInfo ci = CultureInfo.InvariantCulture;

        public static readonly int[] Densities = { 3000, 10000, 25000 };
        public static readonly (string pattern, bool useScanners)[] PatternArms = {
            ("even", false),
            ("random", false),
            ("scan-line", false),
            ("scan-line", true),
        };
        public static readonly double[] NoiseLevels = { 0.0, 0.25 };

        static DMesh3 MakeSphere(double r)
        {
            var g = new Sphere3Generator_NormalizedCube { Radius = r, EdgeVertices = 16 };
            return g.Generate().MakeDMesh();
        }

        static DMesh3 MakeBox(double sx, double sy, double sz)
        {
            var g = new TrivialBox3Generator { Box = new Box3d(Vector3d.Zero, new Vector3d(sx / 2, sy / 2, sz / 2)) };
            return g.Generate().MakeDMesh();
        }

        static DMesh3 MakeTorus(double R, double r, int nU = 48, int nV = 24)
        {
            var m = new DMesh3();
            for (int i = 0; i < nU; i++) {
                double u = 2 * Math.PI * i / nU;
                double cu = Math.Cos(u), su = Math.Sin(u);
                for (int j = 0; j < nV; j++) {
                    double v = 2 * Math.PI * j / nV;
                    double cv = Math.Cos(v), sv = Math.Sin(v);
                    m.AppendVertex(new Vector3d((R + r * cv) * cu, (R + r * cv) * su, r * sv));
                }
            }
            for (int i = 0; i < nU; i++) {
                int i1 = (i + 1) % nU;
                for (int j = 0; j < nV; j++) {
                    int j1 = (j + 1) % nV;
                    int a = i * nV + j, b = i1 * nV + j, c = i1 * nV + j1, d = i * nV + j1;
                    m.AppendTriangle(a, b, c);
                    m.AppendTriangle(a, c, d);
                }
            }
            return m;
        }

        public static int RunGate()
        {
            int pass = 0, fail = 0;
            void Check(string name, bool ok, string detail)
            {
                if (ok) pass++; else fail++;
                Console.WriteLine(string.Format(ci, "[{0}] {1}: {2}", ok ? "PASS" : "FAIL", name, detail));
            }

            // 1. Known-answer: Sphere, Torus, Thick Box
            var cases = new (string name, DMesh3 mesh, int n)[] {
                ("ka_sphere_even", MakeSphere(10.0), 4000),
                ("ka_torus_even", MakeTorus(10.0, 3.0), 4000),
                ("ka_box_even", MakeBox(20.0, 16.0, 12.0), 4000),
            };
            foreach (var c in cases) {
                var truth = RawMesh.FromDMesh(c.mesh);
                var cloud = Samplers.Sample(truth, c.n, "even", 0.0, 42);
                var pcs = new PointCloudSurface(cloud.Points);
                pcs.Compute();
                var nv = IndependentJudge.JudgeNormals(pcs.NormalsStage.Normals, cloud.TrueNormals, cloud.WallThickness, cloud.NominalSpacing);
                var sv = IndependentJudge.JudgeSurface(pcs.Result, truth, pcs.Spacing, pcs.UsedCubeSize, pcs.NormalsStage.NoiseSigma);
                Check(c.name, pcs.Status == PointCloudSurface.SurfaceStatus.Success && nv.Pass && sv.Pass,
                    string.Format(ci, "status={0} norm={1} conf={2:F3} pts={3} wrong={4:F4} p95Out={5:F2}s p95In={6:F2}s volErr={7:F4} err={8}",
                        pcs.Status, pcs.NormalsStage.Status, pcs.NormalsStage.ConfidentFraction, cloud.Points.Length,
                        nv.WrongSignFrac, sv.P95DistOutToInOverSpacing, sv.P95DistInToOutOverSpacing, sv.VolRelErr, pcs.Error + " " + pcs.NormalsStage.Error));
            }

            // 2. Known-answer: Thin plate (thickness = 1.5 * spacing) without scanner positions
            {
                double area = 2 * 20 * 20;
                double nomSp = Math.Sqrt(area / 3000.0);
                double thick = 1.5 * nomSp;
                var plate = MakeBox(20.0, 20.0, thick);
                var truth = RawMesh.FromDMesh(plate);
                var cloud = Samplers.Sample(truth, 3000, "even", 0.0, 42);
                var pcn = new PointCloudNormals(cloud.Points) { Orient = true };
                pcn.Compute();
                var nv = IndependentJudge.JudgeNormals(pcn.Normals, cloud.TrueNormals, cloud.WallThickness, cloud.NominalSpacing);
                bool ok = (pcn.Status != PointCloudNormals.NormalsStatus.Success) || pcn.SecondSheetSuspected || nv.Pass;
                Check("ka_thin_plate_flagged_or_refused", ok,
                    string.Format(ci, "status={0} secondSheet={1} wrong={2:F4} minWall={3:F2}s",
                        pcn.Status, pcn.SecondSheetSuspected, nv.WrongSignFrac, cloud.MinWallOverSpacing));
            }

            // 3. Known-answer: scan-line with valid scanner positions on sphere
            {
                var sphere = MakeSphere(10.0);
                var truth = RawMesh.FromDMesh(sphere);
                var cloud = Samplers.Sample(truth, 4000, "scan-line", 0.0, 42);
                var pcn = new PointCloudNormals(cloud.Points) { Orient = true, ScannerPositions = cloud.ScannerPositions };
                pcn.Compute();
                var nv = IndependentJudge.JudgeNormals(pcn.Normals, cloud.TrueNormals, cloud.WallThickness, cloud.NominalSpacing);
                Check("ka_sphere_scanline_scanners", pcn.Status == PointCloudNormals.NormalsStatus.Success && nv.Pass,
                    string.Format(ci, "status={0} pts={1} wrong={2:F4} blocked={3}",
                        pcn.Status, cloud.Points.Length, nv.WrongSignFrac, pcn.BlockedCount));
            }

            // 4. Planted wrong results (judge MUST catch every one!)
            var sph = MakeSphere(10.0);
            var sphTruth = RawMesh.FromDMesh(sph);
            var sphCloud = Samplers.Sample(sphTruth, 4000, "even", 0.0, 42);
            var sphPcs = new PointCloudSurface(sphCloud.Points);
            sphPcs.Compute();
            var baseSurf = sphPcs.Result ?? sph;
            double baseSp = sphPcs.Spacing > 0 ? sphPcs.Spacing : sphCloud.NominalSpacing;
            double baseCube = sphPcs.UsedCubeSize > 0 ? sphPcs.UsedCubeSize : baseSp / 2.5;

            var invN = new Vector3d[sphPcs.NormalsStage.Normals.Length];
            for (int i = 0; i < invN.Length; i++) invN[i] = -sphPcs.NormalsStage.Normals[i];
            var j4a = IndependentJudge.JudgeNormals(invN, sphCloud.TrueNormals, sphCloud.WallThickness, sphCloud.NominalSpacing);
            Check("planted_inverted_normals", !j4a.Pass, j4a.Reason);

            var flip10 = (Vector3d[])sphPcs.NormalsStage.Normals.Clone();
            var rng = new Random(99);
            for (int i = 0; i < flip10.Length; i++) if (rng.NextDouble() < 0.10) flip10[i] = -flip10[i];
            var j4b = IndependentJudge.JudgeNormals(flip10, sphCloud.TrueNormals, sphCloud.WallThickness, sphCloud.NominalSpacing);
            Check("planted_10pct_flips", !j4b.Pass, j4b.Reason);

            var shifted = new DMesh3(baseSurf);
            foreach (int vid in shifted.VertexIndices())
                shifted.SetVertex(vid, shifted.GetVertex(vid) + new Vector3d(4.0 * baseSp, 0, 0));
            var j4c = IndependentJudge.JudgeSurface(shifted, sphTruth, baseSp, baseCube, 0);
            Check("planted_shifted_surface", !j4c.Pass, j4c.Reason);

            var holed = new DMesh3(baseSurf);
            int dropT = -1;
            foreach (int tid in holed.TriangleIndices()) { dropT = tid; break; }
            holed.RemoveTriangle(dropT);
            var j4d = IndependentJudge.JudgeSurface(holed, sphTruth, baseSp, baseCube, 0);
            Check("planted_open_hole", !j4d.Pass, j4d.Reason);

            var insideOut = new DMesh3(baseSurf);
            insideOut.ReverseOrientation();
            var j4e = IndependentJudge.JudgeSurface(insideOut, sphTruth, baseSp, baseCube, 0);
            Check("planted_inside_out", !j4e.Pass, j4e.Reason);

            var j4f = IndependentJudge.JudgeSurface(new DMesh3(), sphTruth, baseSp, baseCube, 0);
            Check("planted_empty_surface", !j4f.Pass, j4f.Reason);

            var multiComp = new DMesh3(baseSurf);
            var bubble = MakeBox(1.5, 1.5, 1.5);
            foreach (int vid in bubble.VertexIndices())
                bubble.SetVertex(vid, bubble.GetVertex(vid) + new Vector3d(15.0, 0, 0));
            MeshEditor.Append(multiComp, bubble);
            var j4g = IndependentJudge.JudgeSurface(multiComp, sphTruth, baseSp, baseCube, 0);
            Check("planted_multi_component", !j4g.Pass && j4g.Reason.StartsWith("topo:multi-component"), j4g.Reason);

            var bow = new DMesh3();
            int v0 = bow.AppendVertex(new Vector3d(0, 0, 0));
            int a1 = bow.AppendVertex(new Vector3d(1, 0, 0)), a2 = bow.AppendVertex(new Vector3d(0, 1, 0)), a3 = bow.AppendVertex(new Vector3d(0, 0, 1));
            bow.AppendTriangle(v0, a2, a1); bow.AppendTriangle(v0, a1, a3); bow.AppendTriangle(v0, a3, a2); bow.AppendTriangle(a1, a2, a3);
            int b1 = bow.AppendVertex(new Vector3d(-1, 0, 0)), b2 = bow.AppendVertex(new Vector3d(0, -1, 0)), b3 = bow.AppendVertex(new Vector3d(0, 0, -1));
            bow.AppendTriangle(v0, b1, b2); bow.AppendTriangle(v0, b3, b1); bow.AppendTriangle(v0, b2, b3); bow.AppendTriangle(b1, b3, b2);
            var j4h = IndependentJudge.JudgeSurface(bow, RawMesh.FromDMesh(bow), 0.1, 0.05, 0);
            Check("planted_bowtie_vertex", !j4h.Pass && j4h.Reason == "topo:bowtie-vertex", j4h.Reason);

            var badPos = new Vector3d[sphCloud.Points.Length];
            var pcnBad = new PointCloudNormals(sphCloud.Points) { Orient = true, ScannerPositions = badPos };
            pcnBad.Compute();
            Check("planted_bad_scanner_positions", pcnBad.Status == PointCloudNormals.NormalsStatus.ScannerContradicts,
                "status=" + pcnBad.Status);

            var crossed = MakeBox(10.0, 10.0, 10.0);
            int pushVid = -1;
            double maxX = double.NegativeInfinity;
            foreach (int vid in crossed.VertexIndices()) {
                Vector3d p = crossed.GetVertex(vid);
                if (p.x > maxX) { maxX = p.x; pushVid = vid; }
            }
            Vector3d pv = crossed.GetVertex(pushVid);
            crossed.SetVertex(pushVid, new Vector3d(-15.0, pv.y, pv.z));
            var j4j = IndependentJudge.JudgeSurface(crossed, RawMesh.FromDMesh(MakeBox(10.0, 10.0, 10.0)), 1.0, 0.4, 0);
            Check("planted_self_crossing", !j4j.Pass && (j4j.CrossingPairs > 0 || j4j.CoplanarPairs > 0) && j4j.Reason.StartsWith("self-intersection-"),
                string.Format(ci, "reason={0} cross={1} cop={2}", j4j.Reason, j4j.CrossingPairs, j4j.CoplanarPairs));

            // 16th canary: single closed manifold hollow spherical shell (R_out=10, R_in=8.8) with a small north-pole opening.
            // Every point lies within 1.2 of truth sphere R=10 (< 3*0.55 spacing), so distance-only checks pass,
            // while volume is ~-68% -> MUST fail with hollow-volume-loss.
            var holShell = MakeHollowSphereShell(10.0, 8.8, 0.18, 36, 20);
            var j4k = IndependentJudge.JudgeSurface(holShell, sphTruth, 0.55, 0.22, 0);
            Check("planted_hollow_shell", !j4k.Pass && j4k.Reason.StartsWith("hollow-volume-loss:"),
                string.Format(ci, "reason={0} volErr={1:F3} p95o={2:F2}s p95i={3:F2}s open={4} cross={5}",
                    j4k.Reason, j4k.VolRelErr, j4k.P95DistOutToInOverSpacing, j4k.P95DistInToOutOverSpacing, j4k.OpenEdges, j4k.CrossingPairs));

            Console.WriteLine(string.Format(ci, "GATE SUMMARY: {0}/{1} PASS, {2} FAIL", pass, pass + fail, fail));
            return fail == 0 ? 0 : 1;
        }

        static DMesh3 MakeHollowSphereShell(double rOut, double rIn, double holeTheta, int nPhi, int nTheta)
        {
            // Build closed profile loop in (r, z): outer south->north, inner north->south.
            var prof = new List<(double r, double z)>();
            for (int i = 1; i <= nTheta; i++) {
                double th = Math.PI - (Math.PI - holeTheta) * i / nTheta;
                prof.Add((rOut * Math.Sin(th), rOut * Math.Cos(th)));
            }
            for (int i = nTheta; i >= 1; i--) {
                double th = Math.PI - (Math.PI - holeTheta) * i / nTheta;
                prof.Add((rIn * Math.Sin(th), rIn * Math.Cos(th)));
            }
            int np = prof.Count;
            var m = new DMesh3();
            int vSouthOut = m.AppendVertex(new Vector3d(0, 0, -rOut));
            int vSouthIn = m.AppendVertex(new Vector3d(0, 0, -rIn));
            var ring = new int[np, nPhi];
            for (int p = 0; p < np; p++) {
                for (int j = 0; j < nPhi; j++) {
                    double phi = 2.0 * Math.PI * j / nPhi;
                    ring[p, j] = m.AppendVertex(new Vector3d(prof[p].r * Math.Cos(phi), prof[p].r * Math.Sin(phi), prof[p].z));
                }
            }
            // Connect consecutive profile rings (including wrap from last inner back to first outer? No, south poles cap ends).
            for (int p = 0; p < np - 1; p++) {
                for (int j = 0; j < nPhi; j++) {
                    int j1 = (j + 1) % nPhi;
                    int a = ring[p, j], b = ring[p, j1], c = ring[p + 1, j1], d = ring[p + 1, j];
                    m.AppendTriangle(a, b, c);
                    m.AppendTriangle(a, c, d);
                }
            }
            // Cap outer south pole (prof[0]) and inner south pole (prof[np-1]) with consistent outward orientation.
            for (int j = 0; j < nPhi; j++) {
                int j1 = (j + 1) % nPhi;
                m.AppendTriangle(vSouthOut, ring[0, j1], ring[0, j]);
                m.AppendTriangle(vSouthIn, ring[np - 1, j], ring[np - 1, j1]);
            }
            return m;
        }

        public static Dictionary<string, object> EvalOne(RawMesh truth, string id, int trisIn, int density, string pattern, double noise, bool useScanners, int seed, bool allowWrapBypass = true)
        {
            bool passScanners = (pattern == "scan-line" && useScanners);
            string optionsSet = passScanners
                ? (allowWrapBypass ? "defaults (PointCloudSurface(points) + ScannerPositions)" : "master (AllowWrapBypass=false + ScannerPositions)")
                : "defaults (PointCloudSurface(points))";
            string variant = string.Format(ci, "{0}_{1}_{2}_n{3}{4}", pattern, passScanners ? "sc" : "nosc", density, noise == 0.0 ? "0" : "025", allowWrapBypass ? "" : "_nowrapbypass");

            var sw = Stopwatch.StartNew();
            var cloud = Samplers.Sample(truth, density, pattern, noise, seed);
            var pcs = new PointCloudSurface(cloud.Points) {
                ScannerPositions = passScanners ? cloud.ScannerPositions : null
            };
            if (!allowWrapBypass) {
                typeof(PointCloudSurface)
                    .GetField("AllowWrapBypass", System.Reflection.BindingFlags.Instance | System.Reflection.BindingFlags.NonPublic)
                    .SetValue(pcs, false);
            }
            pcs.Compute();
            sw.Stop();

            double maxWrongFrac = (noise > 0.0 || (pattern == "scan-line" && !passScanners)) ? 0.05 : 0.02;
            var ns = pcs.NormalsStage;
            var nv = ns != null && ns.Normals != null
                ? IndependentJudge.JudgeNormals(ns.Normals, cloud.TrueNormals, cloud.WallThickness, cloud.NominalSpacing, maxWrongFrac)
                : new NormalVerdict { Reason = "no-normals" };

            bool allowMissingPatch = (pattern == "scan-line");
            SurfaceVerdict sv;
            bool strictSurfPass;
            if (pcs.Status == PointCloudSurface.SurfaceStatus.Success) {
                sv = IndependentJudge.JudgeSurface(pcs.Result, truth, pcs.Spacing, pcs.UsedCubeSize, ns?.NoiseSigma ?? 0.0, allowMissingPatch);
                if (!allowMissingPatch || !sv.Pass) {
                    strictSurfPass = sv.Pass;
                } else {
                    double noiseSig = ns?.NoiseSigma ?? 0.0;
                    double sp = pcs.Spacing;
                    double tol = Math.Max(Math.Max(2.0 * pcs.UsedCubeSize, 3.0 * sp), 4.0 * noiseSig + 2.0 * pcs.UsedCubeSize);
                    double p95In = sv.P95DistInToOutOverSpacing * sp;
                    double maxIn = sv.MaxDistInToOutOverSpacing * sp;
                    strictSurfPass = (p95In <= tol) && (maxIn <= Math.Max(4.0 * tol, 8.0 * sp));
                }
            } else {
                sv = new SurfaceVerdict { Reason = pcs.Status.ToString(), OpenEdges = -1 };
                strictSurfPass = false;
            }

            string verdict;
            if (pcs.Status != PointCloudSurface.SurfaceStatus.Success)
                verdict = "refused";
            else if (nv.Pass && sv.Pass)
                verdict = "ok";
            else if (!nv.Pass && !sv.Pass)
                verdict = "silent-wrong-both";
            else if (!nv.Pass)
                verdict = "silent-wrong-normals";
            else
                verdict = "silent-wrong-surface";

            return new Dictionary<string, object> {
                ["id"] = id,
                ["tris"] = trisIn,
                ["variant"] = variant,
                ["density"] = density,
                ["pts"] = cloud.Points.Length,
                ["pattern"] = pattern,
                ["use_scanners"] = passScanners,
                ["noise"] = noise,
                ["options_set"] = optionsSet,
                ["ms"] = sw.ElapsedMilliseconds,
                ["status"] = pcs.Status.ToString(),
                ["norm_status"] = ns != null ? ns.Status.ToString() : "None",
                ["second_sheet"] = ns != null && ns.SecondSheetSuspected,
                ["grid_nodes"] = pcs.GridNodes,
                ["spacing"] = Math.Round(pcs.Spacing, 6),
                ["used_cube"] = Math.Round(pcs.UsedCubeSize, 6),
                ["noise_sigma"] = Math.Round(ns?.NoiseSigma ?? 0.0, 6),
                ["blocked_count"] = ns?.BlockedCount ?? 0,
                ["confident_frac"] = Math.Round(ns?.ConfidentFraction ?? 0.0, 4),
                ["components_removed"] = pcs.ComponentsRemoved,
                ["removed_area_frac"] = Math.Round(pcs.RemovedAreaFraction, 5),
                ["norm_pass"] = nv.Pass,
                ["wrong_frac"] = Math.Round(nv.WrongSignFrac, 5),
                ["thick_wrong_frac"] = Math.Round(nv.ThickWrongSignFrac, 5),
                ["mean_abs_dot"] = Math.Round(nv.MeanAbsDot, 4),
                ["min_wall_s"] = double.IsFinite(nv.MinWallOverSpacing) ? Math.Round(nv.MinWallOverSpacing, 3) : -1,
                ["p05_wall_s"] = double.IsFinite(nv.P05WallOverSpacing) ? Math.Round(nv.P05WallOverSpacing, 3) : -1,
                ["thick_frac"] = Math.Round(cloud.ThickFrac, 4),
                ["surf_pass"] = sv.Pass,
                ["strict_surf_pass"] = strictSurfPass,
                ["surf_reason"] = sv.Reason,
                ["comp_count"] = sv.CompCount,
                ["p50_out_s"] = Math.Round(sv.P50DistOutToInOverSpacing, 3),
                ["p95_out_s"] = Math.Round(sv.P95DistOutToInOverSpacing, 3),
                ["max_out_s"] = Math.Round(sv.MaxDistOutToInOverSpacing, 3),
                ["p50_in_s"] = Math.Round(sv.P50DistInToOutOverSpacing, 3),
                ["p95_in_s"] = Math.Round(sv.P95DistInToOutOverSpacing, 3),
                ["max_in_s"] = Math.Round(sv.MaxDistInToOutOverSpacing, 3),
                ["vol_rel_err"] = Math.Round(sv.VolRelErr, 5),
                ["open_edges"] = sv.OpenEdges,
                ["uncovered_frac"] = Math.Round(pcs.UncoveredFraction, 5),
                ["wrap_area_frac"] = Math.Round(pcs.WrapAreaFraction, 5),
                ["wrap_bypassed"] = pcs.WrapBypassed,
                ["crossing_pairs"] = sv.CrossingPairs,
                ["coplanar_pairs"] = sv.CoplanarPairs,
                ["verdict"] = verdict
            };
        }

        static readonly HashSet<string> FreshIds = new HashSet<string> {
            "37888","39344","40584","40987","41984","42822","45370","48338","49549","51015",
            "55353","55506","56498","60918","63245","63422","67856","67991","69403","69696",
            "70840","71260","71382","73736","73866","76581","77185","78738","78976","81308",
            "84641","85886","91023","91611","94018","94146","95797","104402","104929","106884",
            "108619","110907","111021","111400","113134","118304","118307","118317","126820","130961",
            "132430","135217","178199","186559","206494","208547","225957","238420","239191","240292",
            "255495","263225","267666","289677","314969","375277","375280","387872","449998","462519",
            "472078","472145","479930","498714","593383","593387","619569","622000","650184","682292",
            "702423","702424","777040","821369","827640","842651","849721","894832","996797","1036318",
            "1066898","1120773","1146169","1233195","1341742","1417962","1535139","1628448","1628455","1743321"
        };

        static double Pct(List<double> s, double p)
        {
            if (s.Count == 0) return 0;
            double idx = (s.Count - 1) * p;
            int lo = (int)idx, hi = Math.Min(lo + 1, s.Count - 1);
            return s[lo] + (s[hi] - s[lo]) * (idx - lo);
        }

        static (Dictionary<string, object> fields, long probeMs) ProbeInputPointDistances(DMesh3 res, PointCloudNormals ns, Vector3d[] pts)
        {
            var d = new Dictionary<string, object>();
            if (res == null || res.TriangleCount == 0 || ns == null || ns.Spacing <= 0)
                return (d, 0);
            var sw = Stopwatch.StartNew();
            var tree = new DMeshAABBTree3(res, true);
            double sp = ns.Spacing;
            var seen = new Dictionary<Vector3d, int>();
            var uPts = new List<Vector3d>(pts.Length);
            var uSp = new List<double>(pts.Length);
            for (int i = 0; i < pts.Length; i++) {
                var k = new Vector3d(pts[i].x + 0.0, pts[i].y + 0.0, pts[i].z + 0.0);
                if (!seen.TryAdd(k, i)) continue;
                uPts.Add(pts[i]);
                uSp.Add(Math.Sqrt(ns.PointArea[i]));
            }
            int m = uPts.Count;
            double[] ksG = { 1.0, 1.5, 2.0, 2.5, 3.0, 4.0 };
            double[] ksL = { 1.5, 2.0, 2.5, 3.0, 4.0 };
            int[] farG = new int[ksG.Length];
            int[] farInG = new int[ksG.Length];
            int[] farL = new int[ksL.Length];
            var dOverG = new List<double>(m);
            var dInOverG = new List<double>();
            for (int i = 0; i < m; i++) {
                int tid = tree.FindNearestTriangle(uPts[i], out double sqr);
                double dist = tid == DMesh3.InvalidID ? double.MaxValue : Math.Sqrt(sqr);
                bool ins = tid != DMesh3.InvalidID && tree.IsInside(uPts[i]);
                double dg = dist / sp;
                double dl = uSp[i] > 0 ? dist / uSp[i] : 0;
                dOverG.Add(dg);
                if (ins) dInOverG.Add(dg);
                for (int j = 0; j < ksG.Length; j++) {
                    if (dg > ksG[j]) { farG[j]++; if (ins) farInG[j]++; }
                }
                for (int j = 0; j < ksL.Length; j++) {
                    if (dl > ksL[j]) farL[j]++;
                }
            }
            dOverG.Sort();
            dInOverG.Sort();
            for (int j = 0; j < ksG.Length; j++) {
                string tag = ksG[j].ToString("0.0", ci).Replace(".", "p");
                d["farG_" + tag] = Math.Round((double)farG[j] / m, 5);
                d["farInG_" + tag] = Math.Round((double)farInG[j] / m, 5);
            }
            for (int j = 0; j < ksL.Length; j++) {
                string tag = ksL[j].ToString("0.0", ci).Replace(".", "p");
                d["farL_" + tag] = Math.Round((double)farL[j] / m, 5);
            }
            d["p95_pt_g"] = Math.Round(Pct(dOverG, 0.95), 3);
            d["p99_pt_g"] = Math.Round(Pct(dOverG, 0.99), 3);
            d["max_pt_g"] = Math.Round(dOverG[m - 1], 3);
            d["in_frac"] = Math.Round((double)dInOverG.Count / m, 4);
            d["p95_in_pt_g"] = dInOverG.Count > 0 ? Math.Round(Pct(dInOverG, 0.95), 3) : 0.0;
            sw.Stop();
            return (d, sw.ElapsedMilliseconds);
        }

        static Dictionary<string, object> EvalUncovProbe(RawMesh truth, string id, int trisIn, int density, double noise, int seed, bool allowWrapBypass)
        {
            var cloud = Samplers.Sample(truth, density, "scan-line", noise, seed);
            var sw = Stopwatch.StartNew();
            var pcs = new PointCloudSurface(cloud.Points) { ScannerPositions = cloud.ScannerPositions };
            if (!allowWrapBypass) {
                typeof(PointCloudSurface)
                    .GetField("AllowWrapBypass", System.Reflection.BindingFlags.Instance | System.Reflection.BindingFlags.NonPublic)
                    .SetValue(pcs, false);
            }
            pcs.Compute();
            sw.Stop();

            double maxWrongFrac = noise > 0.0 ? 0.05 : 0.02;
            var ns = pcs.NormalsStage;
            var nv = ns != null && ns.Normals != null
                ? IndependentJudge.JudgeNormals(ns.Normals, cloud.TrueNormals, cloud.WallThickness, cloud.NominalSpacing, maxWrongFrac)
                : new NormalVerdict { Reason = "no-normals" };

            SurfaceVerdict sv = pcs.Status == PointCloudSurface.SurfaceStatus.Success
                ? IndependentJudge.JudgeSurface(pcs.Result, truth, pcs.Spacing, pcs.UsedCubeSize, ns?.NoiseSigma ?? 0.0, allowMissingPatch: true)
                : new SurfaceVerdict { Reason = pcs.Status.ToString(), OpenEdges = -1 };

            double volErrAny = 0;
            int compCountAny = sv.CompCount;
            if (pcs.Result != null && pcs.Result.TriangleCount > 0 && Math.Abs(truth.SignedVolume) > 1e-20) {
                var vp = MeshMeasurements.VolumeArea(pcs.Result, pcs.Result.TriangleIndices(), pcs.Result.GetVertex);
                volErrAny = (vp.x - truth.SignedVolume) / Math.Abs(truth.SignedVolume);
            }
            double farArea37 = 0;
            if (pcs.Result != null && pcs.Result.TriangleCount > 0 && pcs.Spacing > 0) {
                var psU = new DMesh3(true, false, false, false);
                var seen = new HashSet<Vector3d>();
                foreach (var p in cloud.Points) {
                    var k = new Vector3d(p.x + 0.0, p.y + 0.0, p.z + 0.0);
                    if (seen.Add(k)) psU.AppendVertex(p);
                }
                var ptTree = new PointAABBTree3(psU, true);
                double lim = 3.7 * pcs.Spacing, totA = 0;
                foreach (int t in pcs.Result.TriangleIndices()) {
                    double a = pcs.Result.GetTriArea(t);
                    totA += a;
                    Vector3d c = pcs.Result.GetTriCentroid(t);
                    int j = ptTree.FindNearestPoint(c);
                    if (psU.GetVertex(j).Distance(c) > lim) farArea37 += a;
                }
                farArea37 = totA > 0 ? farArea37 / totA : 0;
            }

            string verdict;
            if (pcs.Status != PointCloudSurface.SurfaceStatus.Success) verdict = "refused";
            else if (nv.Pass && sv.Pass) verdict = "ok";
            else if (!nv.Pass && !sv.Pass) verdict = "silent-wrong-both";
            else if (!nv.Pass) verdict = "silent-wrong-normals";
            else verdict = "silent-wrong-surface";
            bool ok2s = verdict == "ok" && Math.Abs(volErrAny) <= 0.25;

            var (probe, probeMs) = ProbeInputPointDistances(pcs.Result, ns, cloud.Points);

            var row = new Dictionary<string, object> {
                ["id"] = id,
                ["tris"] = trisIn,
                ["arm"] = allowWrapBypass ? "pr" : "wrap",
                ["variant"] = string.Format(ci, "scan-line_sc_{0}_n{1}_{2}", density, noise == 0.0 ? "0" : "025", allowWrapBypass ? "pr" : "wrap"),
                ["density"] = density,
                ["pts"] = cloud.Points.Length,
                ["noise"] = noise,
                ["ms"] = sw.ElapsedMilliseconds,
                ["probe_ms"] = probeMs,
                ["status"] = pcs.Status.ToString(),
                ["error"] = pcs.Error,
                ["norm_status"] = ns != null ? ns.Status.ToString() : "None",
                ["wrap_bypassed"] = pcs.WrapBypassed,
                ["wrap_area_frac"] = Math.Round(pcs.WrapAreaFraction, 5),
                ["far_area_3p7"] = Math.Round(farArea37, 5),
                ["uncovered_frac"] = Math.Round(pcs.UncoveredFraction, 5),
                ["spacing"] = Math.Round(pcs.Spacing, 6),
                ["used_cube"] = Math.Round(pcs.UsedCubeSize, 6),
                ["norm_pass"] = nv.Pass,
                ["wrong_frac"] = Math.Round(nv.WrongSignFrac, 5),
                ["surf_pass"] = sv.Pass,
                ["surf_reason"] = sv.Reason,
                ["comp_count"] = compCountAny,
                ["p95_out_s"] = Math.Round(sv.P95DistOutToInOverSpacing, 3),
                ["p95_in_s"] = Math.Round(sv.P95DistInToOutOverSpacing, 3),
                ["vol_rel_err"] = Math.Round(volErrAny, 5),
                ["verdict"] = verdict,
                ["ok_2s"] = ok2s,
            };
            foreach (var kv in probe) row[kv.Key] = kv.Value;
            return row;
        }

        static (double frac, long ms) FastFarFrac2s(DMesh3 res, PointCloudNormals ns, Vector3d[] pts)
        {
            if (res == null || res.TriangleCount == 0 || ns == null || !(ns.Spacing > 0))
                return (1.0, 0);
            var sw = Stopwatch.StartNew();
            var tree = new DMeshAABBTree3(res, true);
            double lim = 2.0 * ns.Spacing;
            var seen = new HashSet<Vector3d>();
            int m = 0, far = 0;
            for (int i = 0; i < pts.Length; i++) {
                var k = new Vector3d(pts[i].x + 0.0, pts[i].y + 0.0, pts[i].z + 0.0);
                if (!seen.Add(k)) continue;
                m++;
                int tid = tree.FindNearestTriangle(pts[i], out double sqr);
                if (tid == DMesh3.InvalidID || Math.Sqrt(sqr) > lim) far++;
            }
            sw.Stop();
            return (m > 0 ? (double)far / m : 0.0, sw.ElapsedMilliseconds);
        }

        static Dictionary<string, object> JudgeAndFormat(
            RawMesh truth, string id, int trisIn, int density, double noise, string arm,
            SampleCloud cloud, PointCloudSurface pcs, long ms, double f2, long extraMs, string choice)
        {
            double maxWrongFrac = noise > 0.0 ? 0.05 : 0.02;
            var ns = pcs?.NormalsStage;
            var nv = ns != null && ns.Normals != null
                ? IndependentJudge.JudgeNormals(ns.Normals, cloud.TrueNormals, cloud.WallThickness, cloud.NominalSpacing, maxWrongFrac)
                : new NormalVerdict { Reason = "no-normals" };
            bool isSuccess = pcs != null && pcs.Status == PointCloudSurface.SurfaceStatus.Success;
            SurfaceVerdict sv = isSuccess
                ? IndependentJudge.JudgeSurface(pcs.Result, truth, pcs.Spacing, pcs.UsedCubeSize, ns?.NoiseSigma ?? 0.0, allowMissingPatch: true)
                : new SurfaceVerdict { Reason = pcs != null ? pcs.Status.ToString() : "RefusedBothFar", OpenEdges = -1 };
            double volErrAny = 0;
            if (pcs != null && pcs.Result != null && pcs.Result.TriangleCount > 0 && Math.Abs(truth.SignedVolume) > 1e-20) {
                var vp = MeshMeasurements.VolumeArea(pcs.Result, pcs.Result.TriangleIndices(), pcs.Result.GetVertex);
                volErrAny = (vp.x - truth.SignedVolume) / Math.Abs(truth.SignedVolume);
            }
            string statusStr = pcs != null ? pcs.Status.ToString() : "DataDropped";
            string verdict;
            if (!isSuccess) verdict = "refused";
            else if (nv.Pass && sv.Pass) verdict = "ok";
            else if (!nv.Pass && !sv.Pass) verdict = "silent-wrong-both";
            else if (!nv.Pass) verdict = "silent-wrong-normals";
            else verdict = "silent-wrong-surface";
            bool ok2s = verdict == "ok" && Math.Abs(volErrAny) <= 0.25;
            return new Dictionary<string, object> {
                ["id"] = id, ["tris"] = trisIn, ["arm"] = arm,
                ["variant"] = string.Format(ci, "scan-line_sc_{0}_n{1}_{2}", density, noise == 0.0 ? "0" : "025", arm),
                ["density"] = density, ["pts"] = cloud.Points.Length, ["noise"] = noise,
                ["ms"] = ms, ["extra_ms"] = extraMs, ["choice"] = choice,
                ["status"] = statusStr,
                ["norm_status"] = ns != null ? ns.Status.ToString() : "None",
                ["wrap_bypassed"] = pcs != null && pcs.WrapBypassed,
                ["wrap_area_frac"] = pcs != null ? Math.Round(pcs.WrapAreaFraction, 5) : 0,
                ["farG_2p0"] = Math.Round(f2, 5),
                ["uncovered_frac"] = pcs != null ? Math.Round(pcs.UncoveredFraction, 5) : 0,
                ["spacing"] = pcs != null ? Math.Round(pcs.Spacing, 6) : 0,
                ["wrong_frac"] = Math.Round(nv.WrongSignFrac, 5),
                ["surf_pass"] = sv.Pass, ["surf_reason"] = sv.Reason,
                ["p95_out_s"] = Math.Round(sv.P95DistOutToInOverSpacing, 3),
                ["p95_in_s"] = Math.Round(sv.P95DistInToOutOverSpacing, 3),
                ["vol_rel_err"] = Math.Round(volErrAny, 5),
                ["verdict"] = verdict, ["ok_2s"] = ok2s
            };
        }

        public static void EmitEvalMatrix(DMesh3 mesh, string id)
        {
            var truth = RawMesh.FromDMesh(mesh);
            int trisIn = mesh.TriangleCount;
            const double FarLimit = 0.05;
            foreach (int density in Densities) {
                foreach (double noise in NoiseLevels) {
                    var cloud = Samplers.Sample(truth, density, "scan-line", noise, 101);

                    var swW = Stopwatch.StartNew();
                    var pcsW = new PointCloudSurface(cloud.Points) { ScannerPositions = cloud.ScannerPositions };
                    typeof(PointCloudSurface).GetField("AllowWrapBypass", System.Reflection.BindingFlags.Instance | System.Reflection.BindingFlags.NonPublic).SetValue(pcsW, false);
                    pcsW.Compute();
                    swW.Stop();
                    long msW = swW.ElapsedMilliseconds;

                    var swP = Stopwatch.StartNew();
                    var pcsP = new PointCloudSurface(cloud.Points) { ScannerPositions = cloud.ScannerPositions };
                    pcsP.Compute();
                    swP.Stop();
                    long msP = swP.ElapsedMilliseconds;

                    double fP = -1, fW = -1;
                    long extraMs = 0;
                    string choice = "keep-pr";
                    PointCloudSurface chosen = pcsP;
                    double fChosen = -1;
                    if (pcsP.WrapBypassed && pcsP.Result != null && pcsP.Result.TriangleCount > 0) {
                        var (fp, pmP) = FastFarFrac2s(pcsP.Result, pcsP.NormalsStage, cloud.Points);
                        fP = fp; fChosen = fp; extraMs += pmP;
                        if (fp > FarLimit) {
                            var (fw, pmW) = FastFarFrac2s(pcsW.Result, pcsW.NormalsStage, cloud.Points);
                            fW = fw; extraMs += msW + pmW;
                            if (fp - fw > FarLimit) {
                                choice = "fallback-wrap"; chosen = pcsW; fChosen = fw;
                            } else if (fw > FarLimit) {
                                choice = "refuse-both-far"; chosen = null; fChosen = fp;
                            } else {
                                choice = "keep-pr-after-check";
                            }
                        }
                    }

                    Console.WriteLine(JsonSerializer.Serialize(JudgeAndFormat(truth, id, trisIn, density, noise, "wrap", cloud, pcsW, msW, fW, 0, "wrap")));
                    Console.WriteLine(JsonSerializer.Serialize(JudgeAndFormat(truth, id, trisIn, density, noise, "pr", cloud, pcsP, msP, fP, 0, "pr")));
                    Console.WriteLine(JsonSerializer.Serialize(JudgeAndFormat(truth, id, trisIn, density, noise, "new", cloud, chosen, msP + extraMs, fChosen, extraMs, choice)));
                    Console.Out.Flush();
                }
            }
        }
    }
}
