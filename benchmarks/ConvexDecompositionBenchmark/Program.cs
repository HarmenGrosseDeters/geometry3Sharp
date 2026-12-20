// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Security.Cryptography;
using System.Threading;
using g3;
using gs;

namespace ConvexDecompositionBenchmark
{
    static class Program
    {
        static bool verboseCut;
        static bool usePartition;

        static int Main(string[] args)
        {
            if (args.Length == 0 || args[0] == "--probe-cut")
                return RunProbeCut();
            if (args[0] == "--probe-partition") {
                usePartition = true;
                return RunProbeCut();
            }
            if (args[0] == "--probe-cut-detail") {
                usePartition = true;
                verboseCut = true;
                return RunProbeCut();
            }
            if (args[0] == "--ab")
                return RunAbBenchmark();
            if (args[0] == "--build-manifest")
                return RunBuildManifest(args);
            if (args[0] == "--thingi")
                return RunThingiBenchmark(args);

            Console.Error.WriteLine("Unknown argument: " + args[0]);
            Console.Error.WriteLine("Usage: ConvexDecompositionBenchmark [--probe-cut|--probe-partition|--probe-cut-detail|--ab|--build-manifest <dir> --out <manifest.csv>|--thingi <dir> [--manifest <csv>] [--coacd-py <py> --coacd-script <script> [--coacd-real-metric]] [--out <csv>] [--seed <int>] [--threads <int>] [--concavity <double>] [--timeout-sec <int>] [--per-stratum <n>] [--limit <n>] [--max-models <n>] [--resume]]");
            return 2;
        }

        static int RunProbeCut()
        {
            string modeLabel = usePartition
                ? "Option 1C: ExactMeshPartition([piece, halfBox])"
                : "Option 1B: MeshConvexDecomposition.ExactPlaneCut";
            Console.WriteLine($"# Milestone-0 Cut-Cost Probe ({modeLabel}, issue #3084)");
            Console.WriteLine("15-cut (16-piece) binary cut tree.");
            Console.WriteLine();
            Console.WriteLine("| Fixture | Tris | Cuts | Pieces | TotalCutMs | MedianCutMs | MaxCutMs | Clean | Fail | RelVolErr | HullMs | TotalHullVerts |");
            Console.WriteLine("|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|");

            var fixtures = new (string Name, DMesh3 Mesh)[] {
                ("LBracket", BuildLBracket()),
                ("HollowOpenBox", BuildHollowOpenBox()),
                ("SlottedToaster", BuildSlottedToaster()),
                ("Torus_2k", BuildTorus(40, 24, 1.0, 0.35)),
                ("Torus_12k", BuildTorus(100, 60, 1.0, 0.35)),
                ("NestedHollowSphere", BuildNestedHollowSphere(24))
            };

            // Warm-up JIT on a small box cut
            {
                var warm = MakeBox(0, 0, 0, 1, 1, 1);
                RunCut(warm, new Vector3d(1, 0, 0), 0.5, out _, out _, out _);
                var wh = new ConvexHull3(warm) { BuildMesh = false };
                wh.Compute();
            }

            bool allClean = true;
            double torus12kMs = double.MaxValue;

            foreach (var fx in fixtures) {
                string inputReason = MeshRobustRepair.NotCleanReason(fx.Mesh, checkSelfIntersections: true);
                if (!string.IsNullOrEmpty(inputReason)) {
                    Console.WriteLine($"| {fx.Name} | {fx.Mesh.TriangleCount} | - | - | - | - | - | INPUT NOT CLEAN: {inputReason} | - | - | - | - |");
                    allClean = false;
                    continue;
                }

                double inputVol = SignedVolume(fx.Mesh);
                var pieces = new List<DMesh3> { new DMesh3(fx.Mesh) };
                var cutTimes = new List<double>();
                int cutsAttempted = 0;
                int cutFails = 0;
                var totalSw = Stopwatch.StartNew();

                int targetPieces = 16;
                while (pieces.Count < targetPieces) {
                    int bestIdx = 0;
                    double bestDiag = -1;
                    for (int i = 0; i < pieces.Count; ++i) {
                        double d = UsedBounds(pieces[i]).DiagonalLength;
                        if (d > bestDiag) {
                            bestDiag = d;
                            bestIdx = i;
                        }
                    }

                    DMesh3 cur = pieces[bestIdx];
                    AxisAlignedBox3d b = UsedBounds(cur);
                    Vector3d ext = b.Diagonal;
                    int axis = ext.x >= ext.y && ext.x >= ext.z ? 0 : (ext.y >= ext.z ? 1 : 2);
                    Vector3d normal = axis == 0 ? Vector3d.AxisX : (axis == 1 ? Vector3d.AxisY : Vector3d.AxisZ);
                    if ((cutsAttempted & 1) == 1) {
                        Vector3d skew = axis == 0 ? new Vector3d(0, 0.13, 0.07)
                                      : axis == 1 ? new Vector3d(0.07, 0, 0.13)
                                      : new Vector3d(0.13, 0.07, 0);
                        normal = (normal + skew).Normalized;
                    }
                    double offset = normal.Dot(b.Center);

                    var sw = Stopwatch.StartNew();
                    bool ok = RunCut(cur, normal, offset, out DMesh3 neg, out DMesh3 pos, out string err);
                    sw.Stop();
                    cutTimes.Add(sw.Elapsed.TotalMilliseconds);
                    cutsAttempted++;

                    if (!ok) {
                        cutFails++;
                        if (verboseCut)
                            Console.WriteLine($"  [cut fail] {fx.Name} cut#{cutsAttempted} tris={cur.TriangleCount} err={err}");
                        bool recovered = false;
                        double[] nudges = { 1e-4, -1e-4, 1e-3, -1e-3 };
                        foreach (double f in nudges) {
                            if (RunCut(cur, normal, offset + f * bestDiag, out neg, out pos, out _)) {
                                recovered = true;
                                break;
                            }
                        }
                        if (!recovered)
                            break;
                    }

                    pieces.RemoveAt(bestIdx);
                    if (neg != null && neg.TriangleCount > 0) pieces.Add(neg);
                    if (pos != null && pos.TriangleCount > 0) pieces.Add(pos);
                }

                totalSw.Stop();

                int cleanCount = 0;
                double sumVol = 0;
                long totalHullVerts = 0;
                var hullSw = Stopwatch.StartNew();
                foreach (DMesh3 p in pieces) {
                    string reason = MeshRobustRepair.NotCleanReason(p, checkSelfIntersections: true);
                    if (string.IsNullOrEmpty(reason))
                        cleanCount++;
                    else
                        allClean = false;
                    sumVol += SignedVolume(p);
                    var ch = new ConvexHull3(p) { BuildMesh = false };
                    if (ch.Compute())
                        totalHullVerts += ch.HullVertices.Length;
                }
                hullSw.Stop();

                cutTimes.Sort();
                double medianMs = cutTimes.Count > 0 ? cutTimes[cutTimes.Count / 2] : 0;
                double maxMs = cutTimes.Count > 0 ? cutTimes[cutTimes.Count - 1] : 0;
                double relVolErr = Math.Abs(sumVol - inputVol) / Math.Max(1e-12, Math.Abs(inputVol));

                if (fx.Name == "Torus_12k")
                    torus12kMs = totalSw.Elapsed.TotalMilliseconds;
                if (cutFails > 0)
                    allClean = false;

                Console.WriteLine(string.Format(CultureInfo.InvariantCulture,
                    "| {0} | {1} | {2} | {3} | {4:F1} | {5:F1} | {6:F1} | {7}/{3} | {8} | {9:E2} | {10:F1} | {11} |",
                    fx.Name, fx.Mesh.TriangleCount, cutsAttempted, pieces.Count,
                    totalSw.Elapsed.TotalMilliseconds, medianMs, maxMs,
                    cleanCount, cutFails, relVolErr,
                    hullSw.Elapsed.TotalMilliseconds, totalHullVerts));
            }

            Console.WriteLine();
            bool gatePass = allClean && torus12kMs <= 3000.0;
            Console.WriteLine(string.Format(CultureInfo.InvariantCulture,
                "Gate ({0}): Torus_12k TotalCutMs = {1:F1} ms (limit <= 3000.0 ms), AllClean = {2} -> {3}",
                usePartition ? "1C" : "1B", torus12kMs, allClean, gatePass ? "PASS" : "FAIL"));
            return 0;
        }

        static bool RunCut(DMesh3 piece, Vector3d normal, double offset, out DMesh3 neg, out DMesh3 pos, out string error)
        {
            if (usePartition) {
                bool ok = CutWithExactPartition(piece, normal, offset, out neg, out pos, out PartitionStatus st);
                error = ok ? null : st.ToString();
                return ok;
            }
            bool res = MeshConvexDecomposition.ExactPlaneCut(piece, normal, offset, out neg, out pos, out bool nonSplit, out error);
            if (!res && nonSplit)
                error = "non-splitting";
            return res;
        }

        static bool CutWithExactPartition(
            DMesh3 piece, Vector3d normal, double offset,
            out DMesh3 neg, out DMesh3 pos, out PartitionStatus status)
        {
            neg = null;
            pos = null;
            AxisAlignedBox3d b = UsedBounds(piece);
            double diag = Math.Max(b.DiagonalLength, 1e-6);
            double pad = 0.25 * diag;

            BuildBasis(normal, out Vector3d u, out Vector3d v);
            // Project all piece vertices onto (u, v, normal)
            double minU = double.PositiveInfinity, maxU = double.NegativeInfinity;
            double minV = double.PositiveInfinity, maxV = double.NegativeInfinity;
            double minN = double.PositiveInfinity, maxN = double.NegativeInfinity;
            foreach (int vid in UsedVertexIds(piece)) {
                Vector3d p = piece.GetVertex(vid);
                double pu = p.Dot(u), pv = p.Dot(v), pn = p.Dot(normal);
                if (pu < minU) minU = pu;
                if (pu > maxU) maxU = pu;
                if (pv < minV) minV = pv;
                if (pv > maxV) maxV = pv;
                if (pn < minN) minN = pn;
                if (pn > maxN) maxN = pn;
            }
            if (!(minN < offset && offset < maxN)) {
                status = PartitionStatus.Success;
                if (maxN <= offset) neg = new DMesh3(piece);
                else pos = new DMesh3(piece);
                return true;
            }

            // Half-box covers n·x >= offset (material 1 = neg/below offset, material 2 = pos/inside halfBox)
            DMesh3 halfBox = MakeOrientedBox(u, v, normal, minU - pad, maxU + pad, minV - pad, maxV + pad, offset, maxN + pad);

            var part = new ExactMeshPartition(new[] { piece, halfBox }) {
                Rule = PartitionMaterialRule.Custom,
                MaterialOf = w => w[0] <= 0 ? 0 : (w[1] > 0 ? 2 : 1),
                SafeRounding = true,
                StrictRounding = true,
                SimplifyFlatRegions = true
            };
            var swPart = Stopwatch.StartNew();
            bool ok = part.Compute();
            swPart.Stop();
            status = part.Status;
            if (!ok || !part.RoundingClean) {
                if (verboseCut)
                    Console.WriteLine($"  [cut fail] tris={piece.TriangleCount} status={status} partMs={swPart.Elapsed.TotalMilliseconds:F1}");
                return false;
            }

            var swExt = Stopwatch.StartNew();
            neg = part.ExtractMaterial(1);
            pos = part.ExtractMaterial(2);
            if (neg != null && neg.TriangleCount == 0) neg = null;
            if (pos != null && pos.TriangleCount == 0) pos = null;
            swExt.Stop();
            var swChk = Stopwatch.StartNew();
            if (neg != null && !string.IsNullOrEmpty(MeshRobustRepair.NotCleanReason(neg, true)))
                return false;
            if (pos != null && !string.IsNullOrEmpty(MeshRobustRepair.NotCleanReason(pos, true)))
                return false;
            swChk.Stop();
            if (verboseCut && swPart.Elapsed.TotalMilliseconds > 150.0) {
                var phases = new List<string>();
                if (part.PhaseMilliseconds != null) {
                    foreach (var kv in part.PhaseMilliseconds)
                        phases.Add($"{kv.Key}={kv.Value}");
                }
                Console.WriteLine($"  [slow cut] inTris={piece.TriangleCount} neg={neg?.TriangleCount ?? 0} pos={pos?.TriangleCount ?? 0} partMs={swPart.Elapsed.TotalMilliseconds:F1} extMs={swExt.Elapsed.TotalMilliseconds:F1} chkMs={swChk.Elapsed.TotalMilliseconds:F1} phases=[{string.Join(", ", phases)}]");
            }
            return neg != null && pos != null;
        }

        static void BuildBasis(Vector3d n, out Vector3d u, out Vector3d v)
        {
            n = n.Normalized;
            Vector3d a = Math.Abs(n.x) <= Math.Abs(n.y) && Math.Abs(n.x) <= Math.Abs(n.z) ? Vector3d.AxisX
                       : Math.Abs(n.y) <= Math.Abs(n.z) ? Vector3d.AxisY : Vector3d.AxisZ;
            u = n.Cross(a).Normalized;
            v = n.Cross(u).Normalized;
        }

        static DMesh3 MakeOrientedBox(
            Vector3d u, Vector3d v, Vector3d n,
            double u0, double u1, double v0, double v1, double n0, double n1)
        {
            var m = new DMesh3();
            Vector3d Pt(double cu, double cv, double cn) => cu * u + cv * v + cn * n;
            int i000 = m.AppendVertex(Pt(u0, v0, n0));
            int i100 = m.AppendVertex(Pt(u1, v0, n0));
            int i110 = m.AppendVertex(Pt(u1, v1, n0));
            int i010 = m.AppendVertex(Pt(u0, v1, n0));
            int i001 = m.AppendVertex(Pt(u0, v0, n1));
            int i101 = m.AppendVertex(Pt(u1, v0, n1));
            int i111 = m.AppendVertex(Pt(u1, v1, n1));
            int i011 = m.AppendVertex(Pt(u0, v1, n1));
            // Outward CCW faces (u × v = n)
            void Quad(int a, int b, int c, int d) {
                m.AppendTriangle(a, b, c);
                m.AppendTriangle(a, c, d);
            }
            Quad(i000, i010, i110, i100); // -n face (cutting plane)
            Quad(i001, i101, i111, i011); // +n face
            Quad(i000, i100, i101, i001); // -v face
            Quad(i110, i010, i011, i111); // +v face
            Quad(i000, i001, i011, i010); // -u face
            Quad(i100, i110, i111, i101); // +u face
            return m;
        }

        static DMesh3 MakeBox(double x0, double y0, double z0, double x1, double y1, double z1)
        {
            return MakeOrientedBox(Vector3d.AxisX, Vector3d.AxisY, Vector3d.AxisZ, x0, x1, y0, y1, z0, z1);
        }

        static DMesh3 ExactUnion(params DMesh3[] meshes)
        {
            var b = new ExactMeshBoolean(meshes, ExactMeshBoolean.Operations.Union) {
                SafeRounding = true,
                StrictRounding = true
            };
            if (!b.Compute() || !b.RoundingClean)
                throw new InvalidOperationException("ExactUnion failed: " + b.Status + " " + b.Error);
            return b.Result;
        }

        static DMesh3 ExactDiff(DMesh3 a, params DMesh3[] tools)
        {
            var list = new List<DMesh3>(1 + tools.Length) { a };
            list.AddRange(tools);
            var b = new ExactMeshBoolean(list, ExactMeshBoolean.Operations.Difference) {
                SafeRounding = true,
                StrictRounding = true
            };
            if (!b.Compute() || !b.RoundingClean)
                throw new InvalidOperationException("ExactDiff failed: " + b.Status + " " + b.Error);
            return b.Result;
        }

        static DMesh3 BuildLBracket()
        {
            return ExactUnion(
                MakeBox(0, 0, 0, 2, 0.5, 1),
                MakeBox(0, 0, 0, 0.5, 2, 1));
        }

        static DMesh3 BuildHollowOpenBox()
        {
            // CoACD Fig. 9: cube with open top and bottom (4 solid walls)
            return ExactDiff(
                MakeBox(0, 0, 0, 2, 2, 2),
                MakeBox(0.3, 0.3, -0.5, 1.7, 1.7, 2.5));
        }

        static DMesh3 BuildSlottedToaster()
        {
            DMesh3 body = MakeBox(0, 0, 0, 2.0, 1.0, 1.2);
            DMesh3 slot1 = MakeBox(0.25, 0.2, 0.2, 1.75, 0.35, 1.5);
            DMesh3 slot2 = MakeBox(0.25, 0.65, 0.2, 1.75, 0.8, 1.5);
            return ExactDiff(body, slot1, slot2);
        }

        static DMesh3 BuildTorus(int majorSegs, int minorSegs, double majorR, double minorR)
        {
            var m = new DMesh3();
            int[,] vids = new int[majorSegs, minorSegs];
            for (int i = 0; i < majorSegs; ++i) {
                double phi = 2.0 * Math.PI * i / majorSegs;
                double cp = Math.Cos(phi), sp = Math.Sin(phi);
                for (int j = 0; j < minorSegs; ++j) {
                    double theta = 2.0 * Math.PI * j / minorSegs;
                    double ct = Math.Cos(theta), st = Math.Sin(theta);
                    double r = majorR + minorR * ct;
                    vids[i, j] = m.AppendVertex(new Vector3d(r * cp, r * sp, minorR * st));
                }
            }
            for (int i = 0; i < majorSegs; ++i) {
                int i1 = (i + 1) % majorSegs;
                for (int j = 0; j < minorSegs; ++j) {
                    int j1 = (j + 1) % minorSegs;
                    int a = vids[i, j], b = vids[i1, j], c = vids[i1, j1], d = vids[i, j1];
                    m.AppendTriangle(a, b, c);
                    m.AppendTriangle(a, c, d);
                }
            }
            return m;
        }

        static DMesh3 BuildNestedHollowSphere(int res)
        {
            var outer = new Sphere3Generator_NormalizedCube { Radius = 1.0, EdgeVertices = res }.Generate().MakeDMesh();
            var inner = new Sphere3Generator_NormalizedCube { Radius = 0.6, EdgeVertices = res }.Generate().MakeDMesh();
            inner.ReverseOrientation();
            var merged = new DMesh3(outer);
            MeshEditor.Append(merged, inner);
            return merged;
        }

        static HashSet<int> UsedVertexIds(DMesh3 m)
        {
            var used = new HashSet<int>();
            foreach (int tid in m.TriangleIndices()) {
                Index3i t = m.GetTriangle(tid);
                used.Add(t.a); used.Add(t.b); used.Add(t.c);
            }
            return used;
        }

        static AxisAlignedBox3d UsedBounds(DMesh3 m)
        {
            AxisAlignedBox3d b = AxisAlignedBox3d.Empty;
            foreach (int vid in UsedVertexIds(m))
                b.Contain(m.GetVertex(vid));
            return b;
        }

        static double SignedVolume(DMesh3 m)
        {
            Vector3d o = UsedBounds(m).Center;
            double v6 = 0;
            foreach (int tid in m.TriangleIndices()) {
                Index3i t = m.GetTriangle(tid);
                Vector3d a = m.GetVertex(t.a) - o;
                Vector3d b = m.GetVertex(t.b) - o;
                Vector3d c = m.GetVertex(t.c) - o;
                v6 += a.Dot(b.Cross(c));
            }
            return v6 / 6.0;
        }

        static DMesh3 RotateCopy(DMesh3 src, double degX, double degY, double degZ)
        {
            var m = new DMesh3(src);
            var q = Quaterniond.AxisAngleD(Vector3d.AxisZ, degZ)
                  * Quaterniond.AxisAngleD(Vector3d.AxisY, degY)
                  * Quaterniond.AxisAngleD(Vector3d.AxisX, degX);
            MeshTransforms.Rotate(m, Vector3d.Zero, q);
            return m;
        }

        static DMesh3 BuildArch()
        {
            DMesh3 block = MakeBox(0, 0, 0, 3.0, 1.0, 2.0);
            DMesh3 cutout = MakeBox(0.8, -0.5, -0.2, 2.2, 1.5, 1.2);
            return ExactDiff(block, cutout);
        }

        struct AbConfig
        {
            public string Label;
            public ConvexSearchStrategy Strategy;
            public ConvexPlaneSearchMode PlaneMode;
            public bool Certify;
            public double Concavity;
        }

        static DMesh3 BuildHollowCube()
        {
            DMesh3 outer = MakeBox(-1, -1, -1, 1, 1, 1);
            DMesh3 inner = MakeBox(-0.6, -0.6, -0.6, 0.6, 0.6, 0.6);
            inner.ReverseOrientation();
            var m = new DMesh3(outer);
            MeshEditor.Append(m, inner);
            return m;
        }

        static int RunAbBenchmark()
        {
            Console.WriteLine("# MeshConvexDecomposition Interleaved Procedural A/B (issue #3084)");
            Console.WriteLine();

            var fixtures = new (string Name, DMesh3 Mesh, double Concavity)[] {
                ("LBracket", BuildLBracket(), 0.05),
                ("HollowOpenBox", BuildHollowOpenBox(), 0.05),
                ("HollowOpenBox_Rot", RotateCopy(BuildHollowOpenBox(), 35.0, 22.0, 15.0), 0.05),
                ("SlottedToaster", BuildSlottedToaster(), 0.05),
                ("Arch", BuildArch(), 0.05),
                ("HollowCube", BuildHollowCube(), 0.05),
                ("Torus_576", BuildTorus(24, 12, 1.0, 0.35), 0.06),
                ("NestedHollowSphere", BuildNestedHollowSphere(6), 0.16)
            };

            // Warm-up JIT
            {
                var w = new MeshConvexDecomposition(BuildLBracket()) { ConcavityThreshold = 0.05, MaxThreads = 1 };
                w.Compute();
            }

            var pairs = new (string Suite, AbConfig A, AbConfig B)[] {
                ("A: Mcts vs Greedy (Auto, certified)",
                    new AbConfig { Label = "Mcts", Strategy = ConvexSearchStrategy.Mcts, PlaneMode = ConvexPlaneSearchMode.Auto, Certify = true },
                    new AbConfig { Label = "Greedy", Strategy = ConvexSearchStrategy.Greedy, PlaneMode = ConvexPlaneSearchMode.Auto, Certify = true }),
                ("B: Auto vs WorldAxes (Mcts, certified)",
                    new AbConfig { Label = "Auto", Strategy = ConvexSearchStrategy.Mcts, PlaneMode = ConvexPlaneSearchMode.Auto, Certify = true },
                    new AbConfig { Label = "WorldAxes", Strategy = ConvexSearchStrategy.Mcts, PlaneMode = ConvexPlaneSearchMode.WorldAxes, Certify = true }),
                ("C: Certified vs Sampled (Mcts, Auto)",
                    new AbConfig { Label = "CertOn", Strategy = ConvexSearchStrategy.Mcts, PlaneMode = ConvexPlaneSearchMode.Auto, Certify = true },
                    new AbConfig { Label = "CertOff", Strategy = ConvexSearchStrategy.Mcts, PlaneMode = ConvexPlaneSearchMode.Auto, Certify = false }),
            };

            foreach (var pair in pairs) {
                Console.WriteLine($"## {pair.Suite}");
                Console.WriteLine("| Fixture | Tris | Tau | Config | Status | Hulls | MaxRelConc | HullVol/InVol | CleanParts | CleanHulls | WallMs |");
                Console.WriteLine("|---|---:|---:|---|---|---:|---:|---:|---|---|---:|");

                for (int fi = 0; fi < fixtures.Length; ++fi) {
                    var fx = fixtures[fi];
                    AbConfig aCfg = pair.A; aCfg.Concavity = fx.Concavity;
                    AbConfig bCfg = pair.B; bCfg.Concavity = fx.Concavity;
                    // Alternate execution order across fixtures to cancel thermal/JIT bias.
                    AbConfig first = (fi & 1) == 0 ? aCfg : bCfg;
                    AbConfig second = (fi & 1) == 0 ? bCfg : aCfg;
                    var r1 = RunOneAb(fx.Mesh, first);
                    var r2 = RunOneAb(fx.Mesh, second);
                    var rA = (fi & 1) == 0 ? r1 : r2;
                    var rB = (fi & 1) == 0 ? r2 : r1;
                    PrintAbRow(fx.Name, fx.Mesh.TriangleCount, fx.Concavity, pair.A.Label, rA);
                    PrintAbRow(fx.Name, fx.Mesh.TriangleCount, fx.Concavity, pair.B.Label, rB);
                }
                Console.WriteLine();
            }
            return 0;
        }

        static (ConvexDecompositionStatus Status, int Hulls, double MaxRelConc, double VolRatio, bool CleanParts, bool CleanHulls, double WallMs)
            RunOneAb(DMesh3 mesh, AbConfig cfg)
        {
            var d = new MeshConvexDecomposition(mesh) {
                ConcavityThreshold = cfg.Concavity,
                SearchStrategy = cfg.Strategy,
                PlaneSearchMode = cfg.PlaneMode,
                CertifyConcavity = cfg.Certify,
                PreventHullOverlap = true,
                EmitParts = true,
                MaxThreads = 1
            };
            var sw = Stopwatch.StartNew();
            d.Compute();
            sw.Stop();
            double maxRel = d.ReferenceScale > 0 ? d.MaxConcavity / d.ReferenceScale : 0.0;
            double volRatio = d.InputVolume > 0 ? d.TotalHullVolume / d.InputVolume : 0.0;
            return (d.Status, d.Pieces.Count, maxRel, volRatio, d.AllPartsClean, d.AllHullsConvexAndClean, sw.Elapsed.TotalMilliseconds);
        }

        static void PrintAbRow(
            string name, int tris, double tau, string label,
            (ConvexDecompositionStatus Status, int Hulls, double MaxRelConc, double VolRatio, bool CleanParts, bool CleanHulls, double WallMs) r)
        {
            Console.WriteLine(string.Format(CultureInfo.InvariantCulture,
                "| {0} | {1} | {2:F2} | {3} | {4} | {5} | {6:F4} | {7:F3} | {8} | {9} | {10:F1} |",
                name, tris, tau, label, r.Status, r.Hulls, r.MaxRelConc, r.VolRatio,
                r.CleanParts ? "yes" : "NO", r.CleanHulls ? "yes" : "NO", r.WallMs));
        }

        // SplitMix64 deterministic shuffle for pre-registered Thingi10K stratification.
        static ulong NextSplitMix64(ref ulong state)
        {
            ulong z = (state += 0x9E3779B97F4A7C15UL);
            z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9UL;
            z = (z ^ (z >> 27)) * 0x94D049BB133111EBUL;
            return z ^ (z >> 31);
        }

        static void Shuffle<T>(List<T> list, ulong seed)
        {
            ulong state = seed;
            for (int i = list.Count - 1; i > 0; --i) {
                int j = (int)(NextSplitMix64(ref state) % (ulong)(i + 1));
                T tmp = list[i];
                list[i] = list[j];
                list[j] = tmp;
            }
        }

        sealed class ManifestEntry
        {
            public string Stratum;
            public string Id;
            public string Filename;
            public int Tris;
            public bool IsConvex;
            public string Sha256;
        }

        sealed class BlackBoxEval
        {
            public int StrictCleanHulls;
            public int ConvexCleanHulls;
            public int WatertightHulls;
            public int SelfIntHulls;
            public int OverlapPairs;
            public int InputVertsOutside;
            public double SharedExtHbRel;
            public double SharedRvRel;
            public double SharedConcRel;
            public double SumHullVol;
            public double VolRatio;
        }

        static string ComputeSha256Hex(string path)
        {
            using var sha = SHA256.Create();
            using var fs = File.OpenRead(path);
            byte[] hash = sha.ComputeHash(fs);
            return BitConverter.ToString(hash).Replace("-", "").ToLowerInvariant();
        }

        static int RunBuildManifest(string[] args)
        {
            if (args.Length < 2) {
                Console.Error.WriteLine("Usage: ConvexDecompositionBenchmark --build-manifest <dir> --out <manifest.csv> [--seed <ulong>]");
                return 2;
            }
            string dir = args[1];
            string outCsv = null;
            ulong seed = 3084;
            for (int i = 2; i < args.Length; ++i) {
                if (args[i] == "--out" && i + 1 < args.Length) outCsv = args[++i];
                else if (args[i] == "--seed" && i + 1 < args.Length) {
                    if (!ulong.TryParse(args[++i], NumberStyles.Integer, CultureInfo.InvariantCulture, out seed)) {
                        Console.Error.WriteLine("Invalid --seed value");
                        return 2;
                    }
                } else {
                    Console.Error.WriteLine("Unknown option: " + args[i]);
                    return 2;
                }
            }
            if (string.IsNullOrEmpty(outCsv)) {
                Console.Error.WriteLine("--out <manifest.csv> is required");
                return 2;
            }
            if (!Directory.Exists(dir)) {
                Console.Error.WriteLine("Directory not found: " + dir);
                return 2;
            }

            var exts = new HashSet<string>(StringComparer.OrdinalIgnoreCase) { ".obj", ".stl", ".off", ".ply" };
            var candidateFiles = Directory.EnumerateFiles(dir, "*", SearchOption.AllDirectories)
                .Where(f => exts.Contains(Path.GetExtension(f)))
                .OrderBy(f => Path.GetFileName(f), StringComparer.Ordinal)
                .ToList();
            Shuffle(candidateFiles, seed);

            var stratA = new List<ManifestEntry>();
            var stratB = new List<ManifestEntry>();
            var stratC = new List<ManifestEntry>();
            var controls = new List<ManifestEntry>();

            int scanned = 0, rejectedDirty = 0, rejectedOther = 0;
            foreach (string path in candidateFiles) {
                if (stratA.Count >= 50 && stratB.Count >= 50 && stratC.Count >= 20 && controls.Count >= 10)
                    break;
                scanned++;
                DMesh3 mesh = ReadFirstMesh(path);
                if (mesh == null || mesh.TriangleCount == 0 || mesh.TriangleCount > 30000) {
                    rejectedOther++;
                    continue;
                }
                string reason = MeshRobustRepair.NotCleanReason(mesh, checkSelfIntersections: true);
                if (!string.IsNullOrEmpty(reason) || SignedVolume(mesh) <= 0.0) {
                    rejectedDirty++;
                    continue;
                }

                bool isConvex = ConvexHull3.IsClosedMeshConvex(mesh);
                string fileName = Path.GetFileName(path);
                string id = fileName.Split('.')[0];
                string stratum = null;
                if (isConvex && controls.Count < 10)
                    stratum = "ConvexControls";
                else if (!isConvex && mesh.TriangleCount <= 2000 && stratA.Count < 50)
                    stratum = "A_<=2k";
                else if (!isConvex && mesh.TriangleCount > 2000 && mesh.TriangleCount <= 10000 && stratB.Count < 50)
                    stratum = "B_2k-10k";
                else if (!isConvex && mesh.TriangleCount > 10000 && mesh.TriangleCount <= 30000 && stratC.Count < 20)
                    stratum = "C_10k-30k";

                if (stratum == null)
                    continue;

                var entry = new ManifestEntry {
                    Stratum = stratum,
                    Id = id,
                    Filename = fileName,
                    Tris = mesh.TriangleCount,
                    IsConvex = isConvex,
                    Sha256 = ComputeSha256Hex(path)
                };
                if (stratum == "ConvexControls") controls.Add(entry);
                else if (stratum == "A_<=2k") stratA.Add(entry);
                else if (stratum == "B_2k-10k") stratB.Add(entry);
                else stratC.Add(entry);
            }

            var lines = new List<string> { "stratum,id,filename,tris,is_convex,sha256" };
            foreach (var list in new[] { stratA, stratB, stratC, controls }) {
                foreach (var e in list) {
                    lines.Add(string.Format(CultureInfo.InvariantCulture,
                        "{0},{1},{2},{3},{4},{5}",
                        e.Stratum, e.Id, e.Filename, e.Tris, e.IsConvex ? "true" : "false", e.Sha256));
                }
            }
            string outDir = Path.GetDirectoryName(Path.GetFullPath(outCsv));
            if (!string.IsNullOrEmpty(outDir))
                Directory.CreateDirectory(outDir);
            File.WriteAllLines(outCsv, lines);

            Console.WriteLine($"Manifest written to {outCsv} (seed={seed}, scanned={scanned}, dirty_or_nonpos={rejectedDirty}, other={rejectedOther})");
            Console.WriteLine($"  A_<=2k: {stratA.Count}/50");
            Console.WriteLine($"  B_2k-10k: {stratB.Count}/50");
            Console.WriteLine($"  C_10k-30k: {stratC.Count}/20");
            Console.WriteLine($"  ConvexControls: {controls.Count}/10");
            return 0;
        }

        static List<ManifestEntry> ReadManifest(string path)
        {
            var list = new List<ManifestEntry>();
            foreach (string raw in File.ReadLines(path)) {
                string line = raw.Trim();
                if (line.Length == 0 || line.StartsWith("#") || line.StartsWith("stratum,"))
                    continue;
                string[] parts = line.Split(',');
                if (parts.Length < 6) continue;
                list.Add(new ManifestEntry {
                    Stratum = parts[0],
                    Id = parts[1],
                    Filename = parts[2],
                    Tris = int.Parse(parts[3], CultureInfo.InvariantCulture),
                    IsConvex = bool.Parse(parts[4]),
                    Sha256 = parts[5]
                });
            }
            return list;
        }

        static int RunThingiBenchmark(string[] args)
        {
            if (args.Length < 2) {
                Console.Error.WriteLine("Usage: ConvexDecompositionBenchmark --thingi <dir> [--manifest <csv>] [--coacd-py <python> --coacd-script <script> [--coacd-real-metric] | --coacd <bin>] [--out <csv>] [--seed <ulong>] [--threads <int>] [--concavity <double>] [--timeout-sec <int>] [--per-stratum <n>] [--limit <n>] [--max-models <n>] [--resume]");
                return 2;
            }
            string dir = args[1];
            string manifestPath = null;
            string coacdBin = null;
            string coacdPy = null;
            string coacdScript = null;
            string outCsv = null;
            ulong seed = 3084;
            int threads = 1;
            double concavity = 0.05;
            int timeoutSec = 60;
            int perStratum = -1;
            int limit = -1;
            int maxModels = -1;
            bool resume = false;
            bool coacdRealMetric = false;

            for (int i = 2; i < args.Length; ++i) {
                if (args[i] == "--manifest" && i + 1 < args.Length) manifestPath = args[++i];
                else if (args[i] == "--coacd" && i + 1 < args.Length) coacdBin = args[++i];
                else if (args[i] == "--coacd-py" && i + 1 < args.Length) coacdPy = args[++i];
                else if (args[i] == "--coacd-script" && i + 1 < args.Length) coacdScript = args[++i];
                else if (args[i] == "--out" && i + 1 < args.Length) outCsv = args[++i];
                else if (args[i] == "--seed" && i + 1 < args.Length) {
                    if (!ulong.TryParse(args[++i], NumberStyles.Integer, CultureInfo.InvariantCulture, out seed)) {
                        Console.Error.WriteLine("Invalid --seed value"); return 2;
                    }
                } else if (args[i] == "--threads" && i + 1 < args.Length) {
                    if (!int.TryParse(args[++i], NumberStyles.Integer, CultureInfo.InvariantCulture, out threads) || threads < 0) {
                        Console.Error.WriteLine("Invalid --threads value (must be >= 0)"); return 2;
                    }
                } else if (args[i] == "--concavity" && i + 1 < args.Length) {
                    if (!double.TryParse(args[++i], NumberStyles.Float, CultureInfo.InvariantCulture, out concavity) || double.IsNaN(concavity) || double.IsInfinity(concavity) || concavity < 0.0) {
                        Console.Error.WriteLine("Invalid --concavity value (must be finite and >= 0)"); return 2;
                    }
                } else if (args[i] == "--timeout-sec" && i + 1 < args.Length) {
                    if (!int.TryParse(args[++i], NumberStyles.Integer, CultureInfo.InvariantCulture, out timeoutSec) || timeoutSec <= 0) {
                        Console.Error.WriteLine("Invalid --timeout-sec value (must be > 0)"); return 2;
                    }
                } else if (args[i] == "--per-stratum" && i + 1 < args.Length) {
                    if (!int.TryParse(args[++i], NumberStyles.Integer, CultureInfo.InvariantCulture, out perStratum) || perStratum <= 0) {
                        Console.Error.WriteLine("Invalid --per-stratum value"); return 2;
                    }
                } else if (args[i] == "--limit" && i + 1 < args.Length) {
                    if (!int.TryParse(args[++i], NumberStyles.Integer, CultureInfo.InvariantCulture, out limit) || limit <= 0) {
                        Console.Error.WriteLine("Invalid --limit value"); return 2;
                    }
                } else if (args[i] == "--max-models" && i + 1 < args.Length) {
                    if (!int.TryParse(args[++i], NumberStyles.Integer, CultureInfo.InvariantCulture, out maxModels) || maxModels <= 0) {
                        Console.Error.WriteLine("Invalid --max-models value"); return 2;
                    }
                } else if (args[i] == "--resume") {
                    resume = true;
                } else if (args[i] == "--coacd-real-metric") {
                    coacdRealMetric = true;
                } else {
                    Console.Error.WriteLine("Unknown option: " + args[i]);
                    return 2;
                }
            }
            if (!Directory.Exists(dir)) {
                Console.Error.WriteLine("Thingi10K directory not found: " + dir);
                return 2;
            }
            bool useCoacdPy = !string.IsNullOrEmpty(coacdPy) && !string.IsNullOrEmpty(coacdScript);
            if (!string.IsNullOrEmpty(coacdPy) != !string.IsNullOrEmpty(coacdScript)) {
                Console.Error.WriteLine("--coacd-py and --coacd-script must be specified together");
                return 2;
            }
            if (coacdRealMetric && !useCoacdPy) {
                Console.Error.WriteLine("--coacd-real-metric requires --coacd-py and --coacd-script");
                return 2;
            }

            List<ManifestEntry> entries;
            if (!string.IsNullOrEmpty(manifestPath)) {
                entries = ReadManifest(manifestPath);
            } else {
                // Fallback: build in-memory stratified list from directory.
                string tmpManifest = Path.Combine(Path.GetTempPath(), $"acd_manifest_{Guid.NewGuid():N}.csv");
                try {
                    if (RunBuildManifest(new[] { "--build-manifest", dir, "--out", tmpManifest, "--seed", seed.ToString(CultureInfo.InvariantCulture) }) != 0)
                        return 2;
                    entries = ReadManifest(tmpManifest);
                } finally {
                    try { if (File.Exists(tmpManifest)) File.Delete(tmpManifest); } catch { }
                }
            }

            if (perStratum > 0) {
                var taken = new Dictionary<string, int>(StringComparer.Ordinal);
                var filtered = new List<ManifestEntry>();
                foreach (var e in entries) {
                    taken.TryGetValue(e.Stratum, out int cnt);
                    if (cnt < perStratum) {
                        filtered.Add(e);
                        taken[e.Stratum] = cnt + 1;
                    }
                }
                entries = filtered;
            }
            if (limit > 0 && entries.Count > limit)
                entries = entries.Take(limit).ToList();

            string meshesDir = Directory.Exists(Path.Combine(dir, "meshes")) ? Path.Combine(dir, "meshes") : dir;

            const string csvHeader =
                "stratum,id,filename,tris,is_convex,ref_scale,in_vol," +
                "g3_status,g3_hulls,g3_all_parts_clean,g3_all_hulls_strict_clean,g3_all_hulls_convex_clean,g3_overlap_pairs,g3_verts_outside," +
                "g3_rel_vol_err,g3_max_rel_conc_cert,g3_shared_ext_hb_rel,g3_shared_rv_rel,g3_shared_conc_rel,g3_vol_ratio," +
                "g3_ms,g3_search_ms,g3_cut_ms,g3_certify_ms,g3_merge_ms," +
                "coacd_status,coacd_hulls,coacd_strict_clean_hulls,coacd_convex_clean_hulls,coacd_watertight_hulls,coacd_selfint_hulls," +
                "coacd_overlap_pairs,coacd_verts_outside,coacd_shared_ext_hb_rel,coacd_shared_rv_rel,coacd_shared_conc_rel,coacd_vol_ratio,coacd_ms";

            var completed = new HashSet<string>(StringComparer.Ordinal);
            StreamWriter writer = null;
            if (!string.IsNullOrEmpty(outCsv)) {
                string outDir = Path.GetDirectoryName(Path.GetFullPath(outCsv));
                if (!string.IsNullOrEmpty(outDir))
                    Directory.CreateDirectory(outDir);
                if (resume && File.Exists(outCsv)) {
                    foreach (string raw in File.ReadLines(outCsv)) {
                        string line = raw.Trim();
                        if (line.Length == 0 || line.StartsWith("stratum,")) continue;
                        string[] cols = line.Split(',');
                        if (cols.Length >= 2)
                            completed.Add(cols[1]);
                    }
                    writer = new StreamWriter(outCsv, append: true);
                } else {
                    writer = new StreamWriter(outCsv, append: false);
                    writer.WriteLine(csvHeader);
                    writer.Flush();
                }
            }

            // Warm-up JIT on a small box so first real model is not skewed.
            {
                var wb = MakeBox(0, 0, 0, 1, 1, 1);
                var wd = new MeshConvexDecomposition(wb) { MaxThreads = threads };
                wd.Compute();
            }

            Console.WriteLine($"# Thingi10K Comparison (n={entries.Count}, skipped_resume={completed.Count}, seed={seed}, threads={threads}, concavity={concavity}, timeout={timeoutSec}s, coacd={(useCoacdPy ? "py:" + Path.GetFileName(coacdScript) : (coacdBin ?? "none"))}, coacd_real_metric={coacdRealMetric})");
            using (writer) {
                int idx = 0;
                int ranThisInvocation = 0;
                foreach (var entry in entries) {
                    if (completed.Contains(entry.Id)) {
                        idx++;
                        continue;
                    }
                    if (maxModels > 0 && ranThisInvocation >= maxModels)
                        break;
                    ranThisInvocation++;
                    string path = Path.Combine(meshesDir, entry.Filename);
                    if (!File.Exists(path)) {
                        Console.Error.WriteLine($"Missing mesh file: {entry.Filename}");
                        idx++;
                        continue;
                    }
                    DMesh3 mesh = ReadFirstMesh(path);
                    if (mesh == null) {
                        Console.Error.WriteLine($"Failed to read mesh: {entry.Filename}");
                        idx++;
                        continue;
                    }

                    // Build shared reference data once per input solid.
                    var rootHull = new ConvexHull3(mesh) { BuildMesh = false };
                    if (!rootHull.Compute()) {
                        Console.Error.WriteLine($"Root ConvexHull3 failed: {entry.Filename}");
                        idx++;
                        continue;
                    }
                    double refScale = ComputeDiameter(rootHull.HullVertices);
                    double inVol = SignedVolume(mesh);
                    var aabb = new DMeshAABBTree3(mesh, autoBuild: true);
                    aabb.FastWindingNumber(Vector3d.Zero); // prebuild winding cache

                    string tmpInObj = Path.Combine(Path.GetTempPath(), $"acd_in_{Guid.NewGuid():N}.obj");
                    WriteObj(tmpInObj, mesh);

                    bool g3First = (idx & 1) == 0;
                    idx++;

                    string g3Status = "Skipped", coacdStatus = "Skipped";
                    int g3Hulls = 0, coacdHulls = 0;
                    bool g3PartsClean = false, g3HullsStrictClean = false, g3HullsConvexClean = false;
                    double g3RelVolErr = 0, g3MaxRelCert = 0, g3Ms = 0;
                    long g3SearchMs = 0, g3CutMs = 0, g3CertMs = 0, g3MergeMs = 0;
                    double coacdMs = 0;
                    BlackBoxEval g3Eval = new BlackBoxEval();
                    BlackBoxEval coacdEval = new BlackBoxEval();

                    void RunG3()
                    {
                        using var cts = new CancellationTokenSource(TimeSpan.FromSeconds(timeoutSec));
                        var d = new MeshConvexDecomposition(mesh) {
                            ConcavityThreshold = concavity,
                            MaxThreads = threads,
                            CertifyConcavity = true,
                            PreventHullOverlap = true,
                            EmitParts = true,
                            Cancellation = cts.Token
                        };
                        var sw = Stopwatch.StartNew();
                        d.Compute();
                        sw.Stop();
                        g3Ms = sw.Elapsed.TotalMilliseconds;
                        g3Status = d.Status.ToString();
                        g3Hulls = d.Pieces.Count;
                        g3PartsClean = d.AllPartsClean;
                        g3HullsConvexClean = d.AllHullsConvexAndClean;
                        g3MaxRelCert = d.ReferenceScale > 0 ? d.MaxConcavity / d.ReferenceScale : 0;
                        g3RelVolErr = inVol > 0 ? Math.Abs(d.TotalPartVolume - inVol) / inVol : 0;
                        d.PhaseMilliseconds.TryGetValue("search", out g3SearchMs);
                        d.PhaseMilliseconds.TryGetValue("cut", out g3CutMs);
                        d.PhaseMilliseconds.TryGetValue("certify", out g3CertMs);
                        d.PhaseMilliseconds.TryGetValue("merge", out g3MergeMs);

                        if (d.Hulls != null && d.Hulls.Count > 0 && d.Hulls.All(h => h != null)) {
                            g3Eval = EvaluateHullsBlackBox(mesh, aabb, refScale, inVol, d.Hulls);
                            g3HullsStrictClean = g3Eval.StrictCleanHulls == d.Hulls.Count;
                        }
                    }

                    void RunCoacd()
                    {
                        if (!useCoacdPy && string.IsNullOrEmpty(coacdBin))
                            return;
                        string tmpOut = Path.Combine(Path.GetTempPath(), $"coacd_out_{Guid.NewGuid():N}.obj");
                        try {
                            ProcessStartInfo psi;
                            if (useCoacdPy) {
                                psi = new ProcessStartInfo(coacdPy) {
                                    UseShellExecute = false,
                                    RedirectStandardOutput = true,
                                    RedirectStandardError = true
                                };
                                psi.ArgumentList.Add(coacdScript);
                                psi.ArgumentList.Add(tmpInObj);
                                psi.ArgumentList.Add(tmpOut);
                                double coacdThresh = coacdRealMetric ? (concavity * refScale) : concavity;
                                if (double.IsNaN(coacdThresh) || double.IsInfinity(coacdThresh)) {
                                    coacdStatus = "InvalidThreshold";
                                    return;
                                }
                                psi.ArgumentList.Add(coacdThresh.ToString("R", CultureInfo.InvariantCulture));
                                psi.ArgumentList.Add(seed.ToString(CultureInfo.InvariantCulture));
                                psi.ArgumentList.Add(Math.Max(1, threads == 0 ? Environment.ProcessorCount : threads).ToString(CultureInfo.InvariantCulture));
                                if (coacdRealMetric)
                                    psi.ArgumentList.Add("1");
                            } else {
                                psi = new ProcessStartInfo(coacdBin) {
                                    UseShellExecute = false,
                                    RedirectStandardOutput = true,
                                    RedirectStandardError = true
                                };
                                psi.ArgumentList.Add("-i");
                                psi.ArgumentList.Add(tmpInObj);
                                psi.ArgumentList.Add("-o");
                                psi.ArgumentList.Add(tmpOut);
                                psi.ArgumentList.Add("-t");
                                psi.ArgumentList.Add(concavity.ToString("R", CultureInfo.InvariantCulture));
                                psi.ArgumentList.Add("--preprocess-mode");
                                psi.ArgumentList.Add("off");
                            }
                            if (threads > 0)
                                psi.Environment["OMP_NUM_THREADS"] = threads.ToString(CultureInfo.InvariantCulture);

                            var sw = Stopwatch.StartNew();
                            using var proc = Process.Start(psi);
                            if (proc == null) {
                                coacdStatus = "StartFailed";
                                return;
                            }
                            var stdoutTask = proc.StandardOutput.ReadToEndAsync();
                            var stderrTask = proc.StandardError.ReadToEndAsync();
                            if (!proc.WaitForExit(timeoutSec * 1000)) {
                                try { proc.Kill(entireProcessTree: true); } catch { }
                                coacdStatus = "Timeout";
                                coacdMs = timeoutSec * 1000.0;
                                return;
                            }
                            sw.Stop();
                            string stdout = stdoutTask.Result;
                            _ = stderrTask.Result;

                            double wallMs = sw.Elapsed.TotalMilliseconds;
                            foreach (string ln in stdout.Split('\n')) {
                                string t = ln.Trim();
                                if (t.StartsWith("COACD_MS=", StringComparison.Ordinal) &&
                                    double.TryParse(t.Substring("COACD_MS=".Length), NumberStyles.Float, CultureInfo.InvariantCulture, out double parsedMs)) {
                                    wallMs = parsedMs;
                                }
                            }
                            coacdMs = wallMs;

                            if (proc.ExitCode != 0 || !File.Exists(tmpOut)) {
                                coacdStatus = $"Exit{proc.ExitCode}";
                                return;
                            }
                            List<DMesh3> hullMeshes = ReadObjGroups(tmpOut);
                            if (hullMeshes.Count == 0) {
                                coacdStatus = "EmptyOutput";
                                return;
                            }
                            coacdStatus = "Success";
                            coacdHulls = hullMeshes.Count;
                            coacdEval = EvaluateHullsBlackBox(mesh, aabb, refScale, inVol, hullMeshes);
                        } finally {
                            try { if (File.Exists(tmpOut)) File.Delete(tmpOut); } catch { }
                        }
                    }

                    try {
                        if (g3First) { RunG3(); RunCoacd(); }
                        else { RunCoacd(); RunG3(); }
                    } finally {
                        try { if (File.Exists(tmpInObj)) File.Delete(tmpInObj); } catch { }
                    }

                    string row = string.Format(CultureInfo.InvariantCulture,
                        "{0},{1},{2},{3},{4},{5:G9},{6:G9}," +
                        "{7},{8},{9},{10},{11},{12},{13}," +
                        "{14:G6},{15:F5},{16:F5},{17:F5},{18:F5},{19:F4}," +
                        "{20:F1},{21},{22},{23},{24}," +
                        "{25},{26},{27},{28},{29},{30}," +
                        "{31},{32},{33:F5},{34:F5},{35:F5},{36:F4},{37:F1}",
                        entry.Stratum, entry.Id, entry.Filename, entry.Tris, entry.IsConvex ? "true" : "false", refScale, inVol,
                        g3Status, g3Hulls, g3PartsClean, g3HullsStrictClean, g3HullsConvexClean, g3Eval.OverlapPairs, g3Eval.InputVertsOutside,
                        g3RelVolErr, g3MaxRelCert, g3Eval.SharedExtHbRel, g3Eval.SharedRvRel, g3Eval.SharedConcRel, g3Eval.VolRatio,
                        g3Ms, g3SearchMs, g3CutMs, g3CertMs, g3MergeMs,
                        coacdStatus, coacdHulls, coacdEval.StrictCleanHulls, coacdEval.ConvexCleanHulls, coacdEval.WatertightHulls, coacdEval.SelfIntHulls,
                        coacdEval.OverlapPairs, coacdEval.InputVertsOutside, coacdEval.SharedExtHbRel, coacdEval.SharedRvRel, coacdEval.SharedConcRel, coacdEval.VolRatio, coacdMs);

                    if (writer != null) {
                        writer.WriteLine(row);
                        writer.Flush();
                    }

                    Console.WriteLine(string.Format(CultureInfo.InvariantCulture,
                        "[{0}/{1}] {2} {3} ({4} tris) | g3: {5} h={6} cleanP={7} convH={8} ov={9} ext={10:F4} cert={11:F4} {12:F0}ms | coacd: {13} h={14} wt={15}/{14} strict={16}/{14} conv={17}/{14} ov={18} out={19} ext={20:F4} {21:F0}ms",
                        idx, entries.Count, entry.Stratum, entry.Id, entry.Tris,
                        g3Status, g3Hulls, g3PartsClean ? "Y" : "N", g3HullsConvexClean ? "Y" : "N", g3Eval.OverlapPairs, g3Eval.SharedConcRel, g3MaxRelCert, g3Ms,
                        coacdStatus, coacdHulls, coacdEval.WatertightHulls, coacdEval.StrictCleanHulls, coacdEval.ConvexCleanHulls, coacdEval.OverlapPairs, coacdEval.InputVertsOutside, coacdEval.SharedConcRel, coacdMs));
                }
            }
            return 0;
        }

        static double ComputeDiameter(Vector3d[] pts)
        {
            double maxSq = 0.0;
            for (int i = 0; i < pts.Length; ++i) {
                for (int j = i + 1; j < pts.Length; ++j) {
                    double d2 = pts[i].DistanceSquared(pts[j]);
                    if (d2 > maxSq) maxSq = d2;
                }
            }
            return Math.Sqrt(maxSq);
        }

        static BlackBoxEval EvaluateHullsBlackBox(
            DMesh3 input,
            DMeshAABBTree3 inputAabb,
            double refScale,
            double inVol,
            IReadOnlyList<DMesh3> hulls)
        {
            var res = new BlackBoxEval();
            int n = hulls.Count;
            if (n == 0 || refScale <= 0.0)
                return res;

            var chList = new ConvexHull3[n];
            var chBoxes = new AxisAlignedBox3d[n];
            double totalArea = 0.0;
            var hullAreas = new double[n];

            for (int i = 0; i < n; ++i) {
                DMesh3 hm = hulls[i];
                if (hm == null || hm.TriangleCount == 0)
                    continue;
                var defects = MeshRobustRepair.FindDefects(hm, checkSelfIntersections: true);
                bool strictClean = defects == MeshRobustRepair.Defects.None;
                bool watertight = (defects & ~(MeshRobustRepair.Defects.DegenerateTriangles | MeshRobustRepair.Defects.SelfIntersections)) == MeshRobustRepair.Defects.None;
                bool hasSelfInt = (defects & MeshRobustRepair.Defects.SelfIntersections) != 0;
                bool nonDegenClean = (defects & ~MeshRobustRepair.Defects.DegenerateTriangles) == MeshRobustRepair.Defects.None;
                bool isConvex = nonDegenClean && ConvexHull3.IsClosedMeshConvex(hm);

                if (strictClean) res.StrictCleanHulls++;
                if (watertight) res.WatertightHulls++;
                if (hasSelfInt) res.SelfIntHulls++;
                if (isConvex) res.ConvexCleanHulls++;

                double v = SignedVolume(hm);
                if (v > 0.0) res.SumHullVol += v;

                double area = 0.0;
                foreach (int tid in hm.TriangleIndices())
                    area += hm.GetTriArea(tid);
                hullAreas[i] = area;
                totalArea += area;

                var ch = new ConvexHull3(hm) { BuildMesh = false };
                if (ch.Compute()) {
                    chList[i] = ch;
                    AxisAlignedBox3d b = AxisAlignedBox3d.Empty;
                    for (int vi = 0; vi < ch.HullVertices.Length; ++vi)
                        b.Contain(ch.HullVertices[vi]);
                    chBoxes[i] = b;
                }
            }

            // Pairwise interior overlap count at 1e-8 * refScale (matching oracle tolerance).
            double contactTol = 1e-8 * refScale;
            for (int i = 0; i < n; ++i) {
                if (chList[i] == null) continue;
                for (int j = i + 1; j < n; ++j) {
                    if (chList[j] == null) continue;
                    if (chBoxes[i].Max.x <= chBoxes[j].Min.x + contactTol || chBoxes[j].Max.x <= chBoxes[i].Min.x + contactTol ||
                        chBoxes[i].Max.y <= chBoxes[j].Min.y + contactTol || chBoxes[j].Max.y <= chBoxes[i].Min.y + contactTol ||
                        chBoxes[i].Max.z <= chBoxes[j].Min.z + contactTol || chBoxes[j].Max.z <= chBoxes[i].Min.z + contactTol)
                        continue;
                    if (MeshConvexDecomposition.HullsOverlapInterior(chList[i], chList[j], contactTol))
                        res.OverlapPairs++;
                }
            }

            // Input vertex containment: count used vertices strictly outside all hulls.
            var seenV = new HashSet<int>();
            foreach (int tid in input.TriangleIndices()) {
                Index3i t = input.GetTriangle(tid);
                for (int c = 0; c < 3; ++c) {
                    int vid = t[c];
                    if (!seenV.Add(vid)) continue;
                    Vector3d p = input.GetVertex(vid);
                    bool insideAny = false;
                    for (int hi = 0; hi < n; ++hi) {
                        if (chList[hi] == null) continue;
                        AxisAlignedBox3d b = chBoxes[hi];
                        if (p.x < b.Min.x - contactTol || p.x > b.Max.x + contactTol ||
                            p.y < b.Min.y - contactTol || p.y > b.Max.y + contactTol ||
                            p.z < b.Min.z - contactTol || p.z > b.Max.z + contactTol)
                            continue;
                        if (chList[hi].PointLocation(p) <= 0) {
                            insideAny = true;
                            break;
                        }
                    }
                    if (!insideAny)
                        res.InputVertsOutside++;
                }
            }

            // Shared exterior Hausdorff lower bound: max distance from hull vertices + 2048 deterministic area-stratified surface samples outside S to ∂S.
            double maxExtDist = 0.0;
            void CheckPoint(Vector3d p)
            {
                if (inputAabb.FastWindingNumber(p) < 0.5) {
                    inputAabb.FindNearestTriangle(p, out double dSq);
                    double d = Math.Sqrt(Math.Max(0.0, dSq));
                    if (d > maxExtDist) maxExtDist = d;
                }
            }

            ulong rngState = 0xC0ACD_3084UL;
            const int totalSamples = 2048;
            for (int i = 0; i < n; ++i) {
                DMesh3 hm = hulls[i];
                if (hm == null || hm.TriangleCount == 0) continue;
                foreach (int vid in hm.VertexIndices())
                    CheckPoint(hm.GetVertex(vid));

                if (totalArea > 0.0 && hullAreas[i] > 0.0) {
                    int kSamples = Math.Max(4, (int)Math.Round(totalSamples * (hullAreas[i] / totalArea)));
                    var tids = hm.TriangleIndices().OrderBy(t => t).ToList();
                    var cdf = new double[tids.Count];
                    double acc = 0.0;
                    for (int ti = 0; ti < tids.Count; ++ti) {
                        acc += hm.GetTriArea(tids[ti]);
                        cdf[ti] = acc;
                    }
                    if (acc > 0.0) {
                        for (int s = 0; s < kSamples; ++s) {
                            double u = ((NextSplitMix64(ref rngState) >> 11) / (double)(1UL << 53)) * acc;
                            int lo = 0, hi = cdf.Length - 1;
                            while (lo < hi) {
                                int mid = (lo + hi) >> 1;
                                if (cdf[mid] < u) lo = mid + 1;
                                else hi = mid;
                            }
                            Index3i tri = hm.GetTriangle(tids[lo]);
                            double r1 = (NextSplitMix64(ref rngState) >> 11) / (double)(1UL << 53);
                            double r2 = (NextSplitMix64(ref rngState) >> 11) / (double)(1UL << 53);
                            double sr1 = Math.Sqrt(r1);
                            Vector3d p = (1.0 - sr1) * hm.GetVertex(tri.a)
                                       + (sr1 * (1.0 - r2)) * hm.GetVertex(tri.b)
                                       + (sr1 * r2) * hm.GetVertex(tri.c);
                            CheckPoint(p);
                        }
                    }
                }
            }

            double dVol = Math.Max(0.0, res.SumHullVol - inVol);
            double rv = MeshConvexDecomposition.DeterministicCbrt(3.0 * dVol / (4.0 * Math.PI));
            res.SharedExtHbRel = maxExtDist / refScale;
            res.SharedRvRel = (0.3 * rv) / refScale;
            res.SharedConcRel = Math.Max(res.SharedExtHbRel, res.SharedRvRel);
            res.VolRatio = inVol > 0.0 ? res.SumHullVol / inVol : 0.0;
            return res;
        }

        static void WriteObj(string path, DMesh3 mesh)
        {
            using var sw = new StreamWriter(path);
            var map = new Dictionary<int, int>(mesh.VertexCount);
            int nextIdx = 1;
            foreach (int tid in mesh.TriangleIndices()) {
                Index3i t = mesh.GetTriangle(tid);
                for (int c = 0; c < 3; ++c) {
                    int vid = t[c];
                    if (!map.ContainsKey(vid)) {
                        map[vid] = nextIdx++;
                        Vector3d v = mesh.GetVertex(vid);
                        sw.WriteLine(string.Format(CultureInfo.InvariantCulture, "v {0:G17} {1:G17} {2:G17}", v.x, v.y, v.z));
                    }
                }
            }
            foreach (int tid in mesh.TriangleIndices()) {
                Index3i t = mesh.GetTriangle(tid);
                sw.WriteLine($"f {map[t.a]} {map[t.b]} {map[t.c]}");
            }
        }

        static List<DMesh3> ReadObjGroups(string path)
        {
            var globalVerts = new List<Vector3d>();
            var groups = new List<DMesh3>();
            DMesh3 cur = null;
            Dictionary<int, int> curMap = null;

            void EnsureGroup()
            {
                if (cur == null) {
                    cur = new DMesh3();
                    curMap = new Dictionary<int, int>();
                    groups.Add(cur);
                }
            }

            foreach (string raw in File.ReadLines(path)) {
                string line = raw.Trim();
                if (line.Length == 0 || line[0] == '#') continue;
                if (line.StartsWith("o ", StringComparison.Ordinal) || line.StartsWith("g ", StringComparison.Ordinal)) {
                    if (cur != null && cur.TriangleCount > 0) {
                        cur = null;
                        curMap = null;
                    }
                } else if (line.StartsWith("v ", StringComparison.Ordinal)) {
                    string[] p = line.Split((char[])null, StringSplitOptions.RemoveEmptyEntries);
                    if (p.Length >= 4) {
                        globalVerts.Add(new Vector3d(
                            double.Parse(p[1], CultureInfo.InvariantCulture),
                            double.Parse(p[2], CultureInfo.InvariantCulture),
                            double.Parse(p[3], CultureInfo.InvariantCulture)));
                    }
                } else if (line.StartsWith("f ", StringComparison.Ordinal)) {
                    EnsureGroup();
                    string[] p = line.Split((char[])null, StringSplitOptions.RemoveEmptyEntries);
                    if (p.Length < 4) continue;
                    var localIds = new int[p.Length - 1];
                    for (int i = 1; i < p.Length; ++i) {
                        string tok = p[i];
                        int slash = tok.IndexOf('/');
                        int gIdx = int.Parse(slash >= 0 ? tok.Substring(0, slash) : tok, CultureInfo.InvariantCulture);
                        if (gIdx < 0) gIdx = globalVerts.Count + gIdx;
                        else gIdx -= 1;
                        if (!curMap.TryGetValue(gIdx, out int lId)) {
                            lId = cur.AppendVertex(globalVerts[gIdx]);
                            curMap[gIdx] = lId;
                        }
                        localIds[i - 1] = lId;
                    }
                    for (int i = 1; i < localIds.Length - 1; ++i)
                        cur.AppendTriangle(localIds[0], localIds[i], localIds[i + 1]);
                }
            }
            return groups.Where(m => m.TriangleCount > 0).ToList();
        }

        static DMesh3 ReadFirstMesh(string path)
        {
            var builder = new DMesh3Builder();
            var reader = new StandardMeshReader { MeshBuilder = builder };
            if (reader.Read(path, ReadOptions.Defaults).code != IOCode.Ok || builder.Meshes.Count == 0)
                return null;
            if (builder.Meshes.Count == 1)
                return builder.Meshes[0];
            var merged = new DMesh3();
            var editor = new MeshEditor(merged);
            foreach (DMesh3 m in builder.Meshes)
                editor.AppendMesh(m);
            return merged;
        }
    }
}
