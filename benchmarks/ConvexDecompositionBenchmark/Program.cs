// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Globalization;
using System.IO;
using System.Linq;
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
            if (args[0] == "--thingi")
                return RunThingiBenchmark(args);

            Console.Error.WriteLine("Unknown argument: " + args[0]);
            Console.Error.WriteLine("Usage: ConvexDecompositionBenchmark [--probe-cut|--probe-partition|--probe-cut-detail|--ab|--thingi <dir> [--coacd <bin>] [--out <csv>] [--seed <int>] [--threads <int>]]");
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

        static int RunThingiBenchmark(string[] args)
        {
            if (args.Length < 2) {
                Console.Error.WriteLine("Usage: ConvexDecompositionBenchmark --thingi <dir> [--coacd <bin>] [--out <csv>] [--seed <int>] [--threads <int>] [--concavity <double>]");
                return 2;
            }
            string dir = args[1];
            string coacdBin = null;
            string outCsv = null;
            ulong seed = 3084;
            int threads = 1;
            double concavity = 0.05;
            for (int i = 2; i < args.Length; ++i) {
                if (args[i] == "--coacd" && i + 1 < args.Length) coacdBin = args[++i];
                else if (args[i] == "--out" && i + 1 < args.Length) outCsv = args[++i];
                else if (args[i] == "--seed" && i + 1 < args.Length) seed = ulong.Parse(args[++i], CultureInfo.InvariantCulture);
                else if (args[i] == "--threads" && i + 1 < args.Length) threads = int.Parse(args[++i], CultureInfo.InvariantCulture);
                else if (args[i] == "--concavity" && i + 1 < args.Length) concavity = double.Parse(args[++i], CultureInfo.InvariantCulture);
                else {
                    Console.Error.WriteLine("Unknown option: " + args[i]);
                    return 2;
                }
            }
            if (!Directory.Exists(dir)) {
                Console.Error.WriteLine("Thingi10K directory not found: " + dir);
                return 2;
            }

            var exts = new HashSet<string>(StringComparer.OrdinalIgnoreCase) { ".obj", ".stl", ".off", ".ply" };
            string[] files = Directory.EnumerateFiles(dir, "*", SearchOption.AllDirectories)
                .Where(f => exts.Contains(Path.GetExtension(f)))
                .OrderBy(f => f, StringComparer.Ordinal)
                .ToArray();

            var stratA = new List<(string Path, int Tris)>();
            var stratB = new List<(string Path, int Tris)>();
            var stratC = new List<(string Path, int Tris)>();
            var controls = new List<(string Path, int Tris)>();

            var candidateFiles = new List<string>(files);
            Shuffle(candidateFiles, seed);

            foreach (string path in candidateFiles) {
                if (stratA.Count >= 50 && stratB.Count >= 50 && stratC.Count >= 20 && controls.Count >= 10)
                    break;
                DMesh3 mesh = ReadFirstMesh(path);
                if (mesh == null || mesh.TriangleCount == 0 || mesh.TriangleCount > 30000)
                    continue;
                if (!string.IsNullOrEmpty(MeshRobustRepair.NotCleanReason(mesh, checkSelfIntersections: true)))
                    continue;

                bool isConvex = ConvexHull3.IsClosedMeshConvex(mesh);
                if (isConvex && controls.Count < 10) {
                    controls.Add((path, mesh.TriangleCount));
                    continue;
                }
                if (mesh.TriangleCount <= 2000 && stratA.Count < 50)
                    stratA.Add((path, mesh.TriangleCount));
                else if (mesh.TriangleCount <= 10000 && stratB.Count < 50)
                    stratB.Add((path, mesh.TriangleCount));
                else if (mesh.TriangleCount <= 30000 && stratC.Count < 20)
                    stratC.Add((path, mesh.TriangleCount));
            }

            var strata = new (string Name, List<(string Path, int Tris)> Items)[] {
                ("A_<=2k", stratA),
                ("B_2k-10k", stratB),
                ("C_10k-30k", stratC),
                ("ConvexControls", controls),
            };

            var csvLines = new List<string> {
                "stratum,file,tris,g3_status,g3_hulls,g3_all_parts_clean,g3_all_hulls_clean,g3_max_rel_conc,g3_vol_ratio,g3_ms,coacd_status,coacd_hulls,coacd_clean_hulls,coacd_ms"
            };

            Console.WriteLine($"# Thingi10K Comparison (seed={seed}, threads={threads}, concavity={concavity}, timeout=60s, coacd={(coacdBin ?? "none")})");
            Console.WriteLine();
            int idx = 0;
            foreach (var st in strata) {
                int g3Ok = 0, g3Clean = 0, coacdOk = 0, coacdAllClean = 0;
                var g3Times = new List<double>();
                var coacdTimes = new List<double>();
                foreach (var item in st.Items) {
                    bool g3First = (idx++ & 1) == 0;
                    DMesh3 mesh = ReadFirstMesh(item.Path);
                    string g3Status = "Skipped", coacdStatus = "Skipped";
                    int g3Hulls = 0, coacdHulls = 0, coacdCleanHulls = 0;
                    bool g3PartsClean = false, g3HullsClean = false;
                    double g3MaxRel = 0, g3VolRatio = 0, g3Ms = 0, coacdMs = 0;

                    void RunG3()
                    {
                        using var cts = new CancellationTokenSource(TimeSpan.FromSeconds(60));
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
                        g3HullsClean = d.AllHullsConvexAndClean;
                        g3MaxRel = d.ReferenceScale > 0 ? d.MaxConcavity / d.ReferenceScale : 0;
                        g3VolRatio = d.InputVolume > 0 ? d.TotalHullVolume / d.InputVolume : 0;
                    }

                    void RunCoacd()
                    {
                        if (string.IsNullOrEmpty(coacdBin))
                            return;
                        string tmpOut = Path.Combine(Path.GetTempPath(), $"coacd_{Guid.NewGuid():N}.obj");
                        try {
                            var psi = new ProcessStartInfo(coacdBin) {
                                UseShellExecute = false,
                                RedirectStandardOutput = true,
                                RedirectStandardError = true
                            };
                            psi.ArgumentList.Add("-i");
                            psi.ArgumentList.Add(item.Path);
                            psi.ArgumentList.Add("-o");
                            psi.ArgumentList.Add(tmpOut);
                            psi.ArgumentList.Add("-t");
                            psi.ArgumentList.Add(concavity.ToString("R", CultureInfo.InvariantCulture));
                            psi.ArgumentList.Add("--preprocess-mode");
                            psi.ArgumentList.Add("off");
                            var sw = Stopwatch.StartNew();
                            using var proc = Process.Start(psi);
                            if (proc == null) {
                                coacdStatus = "StartFailed";
                                return;
                            }
                            if (!proc.WaitForExit(60000)) {
                                try { proc.Kill(entireProcessTree: true); } catch { }
                                coacdStatus = "Timeout";
                                coacdMs = 60000;
                                return;
                            }
                            sw.Stop();
                            coacdMs = sw.Elapsed.TotalMilliseconds;
                            if (proc.ExitCode != 0 || !File.Exists(tmpOut)) {
                                coacdStatus = $"Exit{proc.ExitCode}";
                                return;
                            }
                            var builder = new DMesh3Builder();
                            var reader = new StandardMeshReader { MeshBuilder = builder };
                            if (reader.Read(tmpOut, ReadOptions.Defaults).code != IOCode.Ok) {
                                coacdStatus = "ReadError";
                                return;
                            }
                            coacdStatus = "Success";
                            coacdHulls = builder.Meshes.Count;
                            foreach (DMesh3 hm in builder.Meshes) {
                                if (string.IsNullOrEmpty(MeshRobustRepair.NotCleanReason(hm, checkSelfIntersections: true)))
                                    coacdCleanHulls++;
                            }
                        } finally {
                            try { if (File.Exists(tmpOut)) File.Delete(tmpOut); } catch { }
                        }
                    }

                    if (g3First) { RunG3(); RunCoacd(); }
                    else { RunCoacd(); RunG3(); }

                    if (g3Status == "Success") g3Ok++;
                    if (g3PartsClean && g3HullsClean) g3Clean++;
                    g3Times.Add(g3Ms);
                    if (coacdStatus == "Success") {
                        coacdOk++;
                        if (coacdHulls > 0 && coacdCleanHulls == coacdHulls) coacdAllClean++;
                        coacdTimes.Add(coacdMs);
                    }

                    csvLines.Add(string.Format(CultureInfo.InvariantCulture,
                        "{0},{1},{2},{3},{4},{5},{6},{7:F5},{8:F4},{9:F1},{10},{11},{12},{13:F1}",
                        st.Name, Path.GetFileName(item.Path), item.Tris,
                        g3Status, g3Hulls, g3PartsClean, g3HullsClean, g3MaxRel, g3VolRatio, g3Ms,
                        coacdStatus, coacdHulls, coacdCleanHulls, coacdMs));
                }

                g3Times.Sort();
                coacdTimes.Sort();
                double g3Med = g3Times.Count > 0 ? g3Times[g3Times.Count / 2] : 0;
                double coacdMed = coacdTimes.Count > 0 ? coacdTimes[coacdTimes.Count / 2] : 0;
                Console.WriteLine(string.Format(CultureInfo.InvariantCulture,
                    "| {0} | n={1} | g3_ok={2}/{1} | g3_clean={3}/{1} | g3_med_ms={4:F1} | coacd_ok={5}/{1} | coacd_clean={6}/{1} | coacd_med_ms={7:F1} |",
                    st.Name, st.Items.Count, g3Ok, g3Clean, g3Med, coacdOk, coacdAllClean, coacdMed));
            }

            if (!string.IsNullOrEmpty(outCsv))
                File.WriteAllLines(outCsv, csvLines);
            return 0;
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
