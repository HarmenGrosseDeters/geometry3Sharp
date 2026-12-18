// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Text;
using g3;
using gs;

namespace MedialAxisPruningSpike
{
    internal static class Program
    {
        internal static readonly CultureInfo ci = CultureInfo.InvariantCulture;

        internal static readonly PruningMethod[] AllMethods = {
            PruningMethod.RawVoronoi,
            PruningMethod.LengthPrune0_5x,
            PruningMethod.LengthPrune1x,
            PruningMethod.LengthPrune1_5x,
            PruningMethod.LengthPrune2x,
            PruningMethod.LengthPrune2_5x,
            PruningMethod.LengthPrune3x,
            PruningMethod.LengthPrune3_5x,
            PruningMethod.LengthPrune4x,
            PruningMethod.LengthPrune4_5x,
            PruningMethod.LengthPrune5x,
            PruningMethod.LengthPrune6x,
            PruningMethod.LengthPrune8x,
            PruningMethod.LambdaMA1x,
            PruningMethod.LambdaMA2x,
            PruningMethod.ThetaSMA30,
            PruningMethod.ThetaSMA60,
            PruningMethod.CarriedFlowTet,
            PruningMethod.CarriedFlowExcl0_25x,
            PruningMethod.CarriedFlowExcl,
            PruningMethod.CarriedFlowExcl1x,
            PruningMethod.CarriedFlowExcl1_5x,
            PruningMethod.CarriedFlowExcl2x,
            PruningMethod.CarriedFlowExclLegacyLune,
            PruningMethod.CarriedFlowGuarded,
            PruningMethod.CarriedFlowGuarded1x
        };

        static int Main(string[] args)
        {
            CultureInfo.DefaultThreadCurrentCulture = ci;
            CultureInfo.CurrentCulture = ci;

            if (args.Length == 0 || args.Contains("--help")) {
                Console.WriteLine("Usage: MedialAxisPruningSpike [--self-test] [--mutants] [--canaries] [--canary-csv <path>] [--thingi <dir> --skip 0 --limit 50 --csv <path> [--append] [--summary-md <path>]] [--summarize-csv <csvPath> --summary-md <path>] [--diagnose-r3 <dir> [--out <path>]] [--self-test-sb] [--mutants-sb] [--canaries-sb] [--thingi-sb <dir> ...] [--summarize-csv-sb <csvPath> ...] [--gso-sb <dir> ...] [--summarize-gso-sb <csvPath> ...] [--thingi-r4-ab <dir> ...] [--summarize-thingi-r4-ab <csvPath> ...]");
                return 0;
            }

            string ArgVal(string flag)
            {
                int idx = Array.IndexOf(args, flag);
                return (idx >= 0 && idx + 1 < args.Length) ? args[idx + 1] : null;
            }

            int exitCode = 0;
            if (args.Contains("--self-test"))
                exitCode |= RunSelfTests();
            if (args.Contains("--mutants"))
                exitCode |= RunMutants();
            if (args.Contains("--self-test-sb"))
                exitCode |= ShrinkingBallRunner.RunSelfTests();
            if (args.Contains("--mutants-sb"))
                exitCode |= ShrinkingBallRunner.RunMutants();

            string canaryCsvPath = ArgVal("--canary-csv");
            string thingiDir = ArgVal("--thingi");
            string thingiSbDir = ArgVal("--thingi-sb");
            string gsoSbDir = ArgVal("--gso-sb");
            string thingiR4AbDir = ArgVal("--thingi-r4-ab");
            string summarizeCsvPath = ArgVal("--summarize-csv");
            string summarizeSbCsvPath = ArgVal("--summarize-csv-sb");
            string summarizeGsoSbCsvPath = ArgVal("--summarize-gso-sb");
            string summarizeThingiR4AbCsvPath = ArgVal("--summarize-thingi-r4-ab");
            string diagnoseR3Dir = ArgVal("--diagnose-r3");
            if (diagnoseR3Dir != null) {
                string outPath = ArgVal("--out");
                exitCode |= Round3Diagnosis.Run(diagnoseR3Dir, outPath);
            }
            bool runCanaries = args.Contains("--canaries") || thingiDir != null;
            bool canaryGateValid = true;
            if (runCanaries) {
                canaryGateValid = RunCanaries(canaryCsvPath, useShrinkingBall: false);
                if (!canaryGateValid)
                    exitCode |= 1;
            }
            bool runCanariesSb = args.Contains("--canaries-sb") || thingiSbDir != null || gsoSbDir != null || thingiR4AbDir != null;
            bool canarySbGateValid = true;
            if (runCanariesSb) {
                canarySbGateValid = RunCanaries(canaryCsvPath, useShrinkingBall: true);
                if (!canarySbGateValid)
                    exitCode |= 1;
            }

            string skipArg = ArgVal("--skip");
            int skip = 0;
            if (skipArg != null) {
                if (!int.TryParse(skipArg, NumberStyles.Integer, ci, out skip) || skip < 0) {
                    Console.Error.WriteLine($"Invalid --skip value: {skipArg}");
                    return 1;
                }
            }
            string limitArg = ArgVal("--limit");
            int limit = 50;
            if (limitArg != null) {
                if (!int.TryParse(limitArg, NumberStyles.Integer, ci, out limit) || limit < 0) {
                    Console.Error.WriteLine($"Invalid --limit value: {limitArg}");
                    return 1;
                }
            }
            string csvPath = ArgVal("--csv");
            string summaryMdPath = ArgVal("--summary-md");
            bool append = args.Contains("--append");

            if (thingiDir != null)
                exitCode |= RunThingiEvaluation(thingiDir, skip, limit, csvPath, append, summaryMdPath, canaryGateValid, useShrinkingBall: false);
            if (thingiSbDir != null)
                exitCode |= RunThingiEvaluation(thingiSbDir, skip, limit, csvPath, append, summaryMdPath, canarySbGateValid, useShrinkingBall: true);
            if (gsoSbDir != null)
                exitCode |= ShrinkingBallRunner.RunGsoEvaluation(gsoSbDir, skip, limit, csvPath, append, summaryMdPath, canarySbGateValid);
            if (thingiR4AbDir != null)
                exitCode |= ShrinkingBallRunner.RunThingiR4AbEvaluation(thingiR4AbDir, skip, limit, csvPath, append, summaryMdPath, canarySbGateValid);

            if (summarizeCsvPath != null)
                exitCode |= SummarizeThingiCsv(summarizeCsvPath, summaryMdPath, canaryGateValid, useShrinkingBall: false);
            if (summarizeSbCsvPath != null)
                exitCode |= SummarizeThingiCsv(summarizeSbCsvPath, summaryMdPath, canarySbGateValid, useShrinkingBall: true);
            if (summarizeGsoSbCsvPath != null)
                exitCode |= ShrinkingBallRunner.SummarizeGsoCsv(summarizeGsoSbCsvPath, summaryMdPath, runCanariesSb ? (bool?)canarySbGateValid : null);
            if (summarizeThingiR4AbCsvPath != null)
                exitCode |= ShrinkingBallRunner.SummarizeThingiR4AbCsv(summarizeThingiR4AbCsvPath, summaryMdPath, runCanariesSb ? (bool?)canarySbGateValid : null);
            return exitCode;
        }

        internal static (string Name, double Scale, Matrix3d Rot, Vector3d Trans, bool IsPow2, int Pow2K)[] GetSimilarityAllFrames() => new[] {
            ("identity", 1.0, Matrix3d.Identity, Vector3d.Zero, true, 0),
            ("utm", 1.0, Matrix3d.Identity, new Vector3d(632117.25, 5712043.5, 113.75), false, 0),
            ("scale 2^-10", 1.0 / 1024.0, Matrix3d.Identity, Vector3d.Zero, true, -10),
            ("scale 2^10", 1024.0, Matrix3d.Identity, Vector3d.Zero, true, 10),
            ("scale 1e-3", 1e-3, Matrix3d.Identity, Vector3d.Zero, false, 0),
            ("scale 1e3", 1e3, Matrix3d.Identity, Vector3d.Zero, false, 0),
            ("rotated", 1.0, Matrix3d.AxisAngleD(Vector3d.AxisZ, 31) * Matrix3d.AxisAngleD(Vector3d.AxisX, 17), Vector3d.Zero, false, 0),
            ("rotated, scale 1e-3, utm", 1e-3, Matrix3d.AxisAngleD(Vector3d.AxisY, 23), new Vector3d(632117.25, 5712043.5, 113.75), false, 0)
        };

        static int RunSelfTests()
        {
            Console.WriteLine("=== STEP 3 SELF-TEST (INVARIANCES, DETERMINISM, REUSE, BASE COLLAPSE, TOPOLOGY) ===");
            var canaries = ProceduralCanaries.BuildAll();
            var runner = new MedialPruningRunner();
            int failures = 0;

            void Fail(string msg) { Console.WriteLine($"FAIL: {msg}"); failures++; }

            // 1. Finite outputs, BaseCollapse homotopy invariance, solid Betti verification, runner reuse parity.
            foreach (var c in canaries) {
                var extReused = runner.Extract(c.Mesh);
                var fresh = new MedialPruningRunner();
                var extFresh = fresh.Extract(c.Mesh);
                var raw = runner.EvaluateRule(extReused, PruningMethod.RawVoronoi, c.Delta);
                var flowTet = runner.EvaluateRule(extReused, PruningMethod.CarriedFlowTet, c.Delta);
                var flowExcl = runner.EvaluateRule(extReused, PruningMethod.CarriedFlowExcl, c.Delta);
                var flowFresh = fresh.EvaluateRule(extFresh, PruningMethod.CarriedFlowExcl, c.Delta);

                if (extReused.Nodes.Count == 0) Fail($"{c.Name}: zero interior medial nodes");
                if (flowExcl.NormalizedChecksum != flowFresh.NormalizedChecksum)
                    Fail($"{c.Name}: reused runner differs from fresh instance ({flowExcl.NormalizedChecksum:X} != {flowFresh.NormalizedChecksum:X})");

                if (extReused.InputSolidBetti0 != c.ExpectedBetti0 || extReused.InputSolidBetti1 != c.ExpectedBetti1 || extReused.InputSolidBetti2 != 0)
                    Fail($"{c.Name}: input solid Betti mismatch ({extReused.InputSolidBetti0},{extReused.InputSolidBetti1},{extReused.InputSolidBetti2}) != ({c.ExpectedBetti0},{c.ExpectedBetti1},0)");

                if (raw.Betti0 != extReused.RawPreBetti0 || raw.Betti1 != extReused.RawPreBetti1 || raw.Betti2 != extReused.RawPreBetti2)
                    Fail($"{c.Name}: BaseCollapse changed Betti ({extReused.RawPreBetti0},{extReused.RawPreBetti1},{extReused.RawPreBetti2}) -> ({raw.Betti0},{raw.Betti1},{raw.Betti2})");

                if (flowTet.Betti0 != raw.Betti0 || flowTet.Betti1 != raw.Betti1 || flowTet.Betti2 != raw.Betti2)
                    Fail($"{c.Name}: CarriedFlowTet changed Betti ({raw.Betti0},{raw.Betti1},{raw.Betti2}) -> ({flowTet.Betti0},{flowTet.Betti1},{flowTet.Betti2})");
                if (flowExcl.Betti0 != raw.Betti0 || flowExcl.Betti1 != raw.Betti1 || flowExcl.Betti2 != raw.Betti2)
                    Fail($"{c.Name}: CarriedFlowExcl changed Betti ({raw.Betti0},{raw.Betti1},{raw.Betti2}) -> ({flowExcl.Betti0},{flowExcl.Betti1},{flowExcl.Betti2})");
                if (raw.Betti0 != c.ExpectedBetti0 || raw.Betti1 != c.ExpectedBetti1 || raw.Betti2 != 0)
                    Fail($"{c.Name}: RawVoronoi Betti mismatch ({raw.Betti0},{raw.Betti1},{raw.Betti2}) != ({c.ExpectedBetti0},{c.ExpectedBetti1},0)");

                if (c.IsKnownGainStructural && (raw.Branches != c.ExpectedBranches || flowExcl.Branches != c.ExpectedBranches))
                    Fail($"{c.Name}: clean structural branch mismatch (raw={raw.Branches}, flow={flowExcl.Branches}, expected={c.ExpectedBranches})");

                bool anyPosRadius = false;
                foreach (var nd in flowExcl.SurvivingNodes) {
                    if (double.IsNaN(nd.Center.Length) || double.IsInfinity(nd.Center.Length) || nd.Radius < 0 || double.IsNaN(nd.Radius) || double.IsInfinity(nd.Radius)) {
                        Fail($"{c.Name}: non-finite node {nd.Id}");
                        break;
                    }
                    if (nd.Radius > 0) anyPosRadius = true;
                }
                if (!anyPosRadius) Fail($"{c.Name}: no positive-radius surviving node");

                if (extReused.PartitionedFootprintArea < extReused.TotalSurfaceArea * 0.99 || extReused.PartitionedFootprintArea > extReused.TotalSurfaceArea * 1.001)
                    Fail($"{c.Name}: bad footprint partition {extReused.PartitionedFootprintArea:G6} vs {extReused.TotalSurfaceArea:G6}");

                Console.WriteLine($"  [canary clean] {c.Name,-31} pre=({extReused.RawPreNodes,5}N,{extReused.RawPreFaces,5}F,{extReused.RawPreBranches,3}B) -> base=({raw.Nodes,4}N,{raw.Faces,3}F,{raw.Branches,2}B) -> flow=({flowExcl.Nodes,3}N,{flowExcl.Faces,2}F,{flowExcl.Branches,2}B) Betti=({flowExcl.Betti0},{flowExcl.Betti1},{flowExcl.Betti2})");
            }

            // 1b. SphereLuneVolume stability stress test and exact Hausdorff grid-vs-bruteforce verification.
            {
                double R = 1.0 + 1e-11, r = 1.0, d = 1e-9;
                double stableLune = MedialPruningRunner.SphereLuneVolumeStable(Vector3d.Zero, R, new Vector3d(d, 0, 0), r);
                double legacyLune = MedialPruningRunner.SphereLuneVolumeLegacy(Vector3d.Zero, R, new Vector3d(d, 0, 0), r);
                double eps = d + (R - r);
                double s = R + r - d;
                double analyticLune = Math.PI * eps * eps * (6.0 * d * s + 3.0 * s * s + 2.0 * d * eps) / (12.0 * d);
                double relErr = Math.Abs(stableLune - analyticLune) / analyticLune;
                bool luneOk = relErr < 1e-14 && Math.Abs(legacyLune - stableLune) / stableLune > 0.5;
                if (!luneOk)
                    Fail($"SphereLuneVolume stress failed (stable={stableLune:E6}, legacy={legacyLune:E6}, relErr={relErr:E3})");
                Console.WriteLine($"  [SphereLune stress] R=1+1e-11,r=1,d=1e-9: Stable={stableLune:E6}, Legacy={legacyLune:E6} {(luneOk ? "PASS" : "FAIL")}");

                var rng = new Random(7);
                var ptsA = Enumerable.Range(0, 350).Select(_ => new Vector3d(rng.NextDouble(), rng.NextDouble(), rng.NextDouble())).ToList();
                var ptsB = Enumerable.Range(0, 350).Select(_ => new Vector3d(rng.NextDouble(), rng.NextDouble(), rng.NextDouble())).ToList();
                double diagTest = Math.Sqrt(3.0);
                var gridM = MedialPruningRunner.ComputeMedialDriftMetrics(ptsA, ptsB, diagTest);
                double maxAB = 0, sumAB = 0, maxBA = 0, sumBA = 0;
                foreach (var a in ptsA) {
                    double md = ptsB.Min(b => a.Distance(b));
                    sumAB += md; if (md > maxAB) maxAB = md;
                }
                foreach (var b in ptsB) {
                    double md = ptsA.Min(a => b.Distance(a));
                    sumBA += md; if (md > maxBA) maxBA = md;
                }
                double bfChmf = 0.5 * (sumAB / ptsA.Count + sumBA / ptsB.Count) / diagTest;
                double bfHaus = Math.Max(maxAB, maxBA) / diagTest;
                bool hausOk = Math.Abs(gridM.SymChamferOverDiag - bfChmf) < 1e-12 && Math.Abs(gridM.TwoSidedHausdorffOverDiag - bfHaus) < 1e-12;
                if (!hausOk)
                    Fail($"Hausdorff grid-vs-bruteforce mismatch: grid=({gridM.SymChamferOverDiag:G15},{gridM.TwoSidedHausdorffOverDiag:G15}) vs bf=({bfChmf:G15},{bfHaus:G15})");
                Console.WriteLine($"  [Hausdorff exact]  350x350 grid vs brute-force: deltaChmf={Math.Abs(gridM.SymChamferOverDiag - bfChmf):E2}, deltaHaus={Math.Abs(gridM.TwoSidedHausdorffOverDiag - bfHaus):E2} {(hausOk ? "PASS" : "FAIL")}");
            }

            // 2. 2^k scaling bit-identity across k in {-20, -10, 0, +10, +20}.
            foreach (string targetName in new[] { "canary_clean_tube", "canary_torus_handle", "canary_y_junction_tube", "z3_cex_length_spike_vs_stub" }) {
                ProceduralCanary baseC = canaries.First(x => x.Name == targetName);
                long? baseCheck = null;
                bool ok2k = true;
                foreach (int k in new[] { -20, -10, 0, 10, 20 }) {
                    DMesh3 scaled = ScaleMeshExact2k(baseC.Mesh, k);
                    double scaledDelta = Math.ScaleB(baseC.Delta, k);
                    var r = new MedialPruningRunner();
                    var ext = r.Extract(scaled);
                    var res = r.EvaluateRule(ext, PruningMethod.CarriedFlowExcl, scaledDelta);
                    if (baseCheck == null) baseCheck = res.NormalizedChecksum;
                    else if (res.NormalizedChecksum != baseCheck.Value) {
                        ok2k = false;
                        Fail($"{targetName}: 2^{k} scaling broke bit-identity ({res.NormalizedChecksum:X} != {baseCheck.Value:X})");
                    }
                }
                Console.WriteLine($"  [2^k bit-identity] {targetName,-32} checksum={baseCheck.Value:X16} {(ok2k ? "PASS" : "FAIL")}");
            }

            // 3. Input triangle/vertex permutation & 1% noise determinism.
            foreach (string targetName in new[] { "canary_clean_tube", "canary_torus_handle", "canary_y_junction_tube", "z3_cex_length_spike_vs_stub" }) {
                ProceduralCanary baseC = canaries.First(x => x.Name == targetName);
                DMesh3 permuted = PermuteMesh(baseC.Mesh, seed: 20261214);
                var r1 = new MedialPruningRunner();
                var res1 = r1.EvaluateRule(r1.Extract(baseC.Mesh), PruningMethod.CarriedFlowExcl, baseC.Delta);
                var r2 = new MedialPruningRunner();
                var res2 = r2.EvaluateRule(r2.Extract(permuted), PruningMethod.CarriedFlowExcl, baseC.Delta);
                bool okPerm = res1.NormalizedChecksum == res2.NormalizedChecksum;
                if (!okPerm)
                    Fail($"{targetName}: permutation changed checksum ({res1.NormalizedChecksum:X} != {res2.NormalizedChecksum:X})");
                Console.WriteLine($"  [perm determinism] {targetName,-32} checksum={res1.NormalizedChecksum:X16} {(okPerm ? "PASS" : "FAIL")}");
            }

            {
                ProceduralCanary yc = canaries.First(x => x.Name == "canary_y_junction_tube");
                DMesh3 nA = ProceduralCanaries.AddDeterministicSurfaceNoise(yc.Mesh, yc.Delta, FnvHash(yc.Name));
                DMesh3 nB = ProceduralCanaries.AddDeterministicSurfaceNoise(yc.Mesh, yc.Delta, FnvHash(yc.Name));
                var rA = new MedialPruningRunner().EvaluateRule(new MedialPruningRunner().Extract(nA), PruningMethod.CarriedFlowExcl, yc.Delta);
                var rB = new MedialPruningRunner().EvaluateRule(new MedialPruningRunner().Extract(nB), PruningMethod.CarriedFlowExcl, yc.Delta);
                bool okNoise = rA.NormalizedChecksum == rB.NormalizedChecksum && rA.Branches == rB.Branches;
                if (!okNoise)
                    Fail($"canary_y_junction_tube 1% noisy determinism failed ({rA.NormalizedChecksum:X} != {rB.NormalizedChecksum:X})");
                Console.WriteLine($"  [1% noise determ]  canary_y_junction_tube         checksum={rA.NormalizedChecksum:X16} {(okNoise ? "PASS" : "FAIL")}");
            }

            // 4. Full Similarity.All() (all 8 frames) invariance with branch-count tolerance, Betti, two-sided Hausdorff, and Chamfer.
            var frames = GetSimilarityAllFrames();
            foreach (string targetName in new[] { "canary_clean_tube", "canary_torus_handle", "canary_y_junction_tube", "z3_exact_tie_4x1_stub" }) {
                ProceduralCanary c = canaries.First(x => x.Name == targetName);
                var rRef = new MedialPruningRunner();
                var refRes = rRef.EvaluateRule(rRef.Extract(c.Mesh), PruningMethod.CarriedFlowExcl, c.Delta);
                var refPts = refRes.SurvivingNodes.Select(nd => nd.Center).ToList();
                double diag = c.Mesh.CachedBounds.DiagonalLength;
                bool isTieStub = targetName == "z3_exact_tie_4x1_stub";

                Console.WriteLine($"  [Similarity.All()] {c.Name} (refBranches={refRes.Branches}, expected={c.ExpectedBranches}):");
                foreach (var f in frames) {
                    DMesh3 tm = f.IsPow2 && f.Pow2K != 0
                        ? ScaleMeshExact2k(c.Mesh, f.Pow2K)
                        : TransformMesh(c.Mesh, f.Scale, f.Rot, f.Trans);
                    double sDelta = f.IsPow2 && f.Pow2K != 0 ? Math.ScaleB(c.Delta, f.Pow2K) : f.Scale * c.Delta;
                    var r = new MedialPruningRunner();
                    var res = r.EvaluateRule(r.Extract(tm), PruningMethod.CarriedFlowExcl, sDelta);

                    Matrix3d invRot = f.Rot.Transpose();
                    var backPts = res.SurvivingNodes.Select(nd =>
                        f.IsPow2 && f.Pow2K != 0
                            ? new Vector3d(Math.ScaleB(nd.Center.x, -f.Pow2K), Math.ScaleB(nd.Center.y, -f.Pow2K), Math.ScaleB(nd.Center.z, -f.Pow2K))
                            : invRot * ((nd.Center - f.Trans) / f.Scale)
                    ).ToList();
                    var drift = MedialPruningRunner.ComputeMedialDriftMetrics(refPts, backPts, diag);

                    bool bettiOk = res.Betti0 == c.ExpectedBetti0 && res.Betti1 == c.ExpectedBetti1 && res.Betti2 == 0;
                    bool pow2BitOk = !f.IsPow2 || res.NormalizedChecksum == refRes.NormalizedChecksum;
                    bool countOk = isTieStub || Math.Abs(res.Branches - c.ExpectedBranches) == 0;
                    bool geomOk = isTieStub ? drift.SymChamferOverDiag <= 0.03 : (drift.SymChamferOverDiag <= 0.015 && drift.TwoSidedHausdorffOverDiag <= 0.035);
                    bool ok = bettiOk && pow2BitOk && countOk && geomOk;
                    if (!ok)
                        Fail($"{c.Name} [{f.Name}]: branches={res.Branches} (exp={c.ExpectedBranches}), Betti=({res.Betti0},{res.Betti1},{res.Betti2}), pow2BitOk={pow2BitOk}, Chmf={100 * drift.SymChamferOverDiag:F2}%, 2S-Haus={100 * drift.TwoSidedHausdorffOverDiag:F2}%");
                    Console.WriteLine($"    {f.Name,-25} B={res.Branches,2} L={res.Leaves,2} Betti=({res.Betti0},{res.Betti1},{res.Betti2}) Chmf={100 * drift.SymChamferOverDiag,5:F2}% 2S-Haus={100 * drift.TwoSidedHausdorffOverDiag,5:F2}% {(isTieStub && res.Branches != refRes.Branches ? "TIE-SENSITIVE PASS" : (ok ? "PASS" : "FAIL"))}");
                }
            }

            // 5. Polygonal (>=4-gon) Voronoi face guard regression test (VertexIds[3] must not be ignored).
            {
                bool Run4GonCase(double v3X, double maxGap, double maxCov)
                {
                    var nodes4 = new List<MedialNode> {
                        new MedialNode { Id = 0, Center = new Vector3d(0.00, 0.00, 0.0), Radius = 0.05, TetVolume = 1e-6, FootprintArea = 1.0 },
                        new MedialNode { Id = 1, Center = new Vector3d(0.01, 0.00, 0.0), Radius = 0.05, TetVolume = 1e-6, FootprintArea = 1.0 },
                        new MedialNode { Id = 2, Center = new Vector3d(0.01, 0.01, 0.0), Radius = 0.05, TetVolume = 1e-6, FootprintArea = 1.0 },
                        new MedialNode { Id = 3, Center = new Vector3d(v3X,  0.01, 0.0), Radius = 0.05, TetVolume = 1e-6, FootprintArea = 1.0 }
                    };
                    var edges4 = new List<MedialEdge> {
                        new MedialEdge { A = 0, B = 1, Length = 0.01 },
                        new MedialEdge { A = 1, B = 2, Length = 0.01 },
                        new MedialEdge { A = 2, B = 3, Length = Math.Abs(v3X - 0.01) },
                        new MedialEdge { A = 3, B = 0, Length = Math.Sqrt(v3X * v3X + 0.0001) }
                    };
                    var faces4 = new List<MedialFace> {
                        new MedialFace { Id = 0, EdgeIds = new[] { 0, 1, 2, 3 }, VertexIds = new[] { 0, 1, 2, 3 } }
                    };
                    var vA = new[] { true, true, true, true };
                    var eA = new[] { true, true, true, true };
                    var fA = new[] { true };
                    var vE = new[] { new HashSet<int> { 0, 3 }, new HashSet<int> { 0, 1 }, new HashSet<int> { 1, 2 }, new HashSet<int> { 2, 3 } };
                    var vF = new[] { new HashSet<int> { 0 }, new HashSet<int> { 0 }, new HashSet<int> { 0 }, new HashSet<int> { 0 } };
                    var eF = new[] { new HashSet<int> { 0 }, new HashSet<int> { 0 }, new HashSet<int> { 0 }, new HashSet<int> { 0 } };
                    var sPos = new[] { new Vector3d(v3X, 0.01, 0.04) };
                    var sArea = new[] { 1.0 };
                    MedialPruningRunner.Prune2ComplexByCarriedFlow(
                        nodes4, edges4, faces4, vA, eA, fA, vE, vF, eF,
                        tauDepth: 1.0, useBallClip: false, accumulate: true, disableCycleGuard: false,
                        useLegacyLune: false, maxCovDrop: maxCov, samplePosNorm: sPos, sampleAreasNorm: sArea,
                        deltaNorm: 0.01, maxGapReach: maxGap);
                    return fA[0];
                }
                bool gapBlocks = Run4GonCase(v3X: 0.50, maxGap: 0.05, maxCov: -1.0);
                bool gapAllows = !Run4GonCase(v3X: 0.00, maxGap: 0.05, maxCov: -1.0);
                bool covBlocks = Run4GonCase(v3X: 0.50, maxGap: -1.0, maxCov: 0.05);
                bool covAllows = !Run4GonCase(v3X: 0.50, maxGap: -1.0, maxCov: 1.00);
                bool ok4 = gapBlocks && gapAllows && covBlocks && covAllows;
                if (!ok4)
                    Fail($"4-gon guard failed: gapBlocks={gapBlocks}, gapAllows={gapAllows}, covBlocks={covBlocks}, covAllows={covAllows}");
                Console.WriteLine($"  [4-gon guard]      polygonal Voronoi guards                     {(ok4 ? "PASS" : "FAIL")}");
            }

            Console.WriteLine($"Self-test result: {(failures == 0 ? "ALL PASSED" : $"{failures} FAILED")}\n");
            return failures == 0 ? 0 : 1;
        }

        static int RunMutants()
        {
            Console.WriteLine("=== STEP 3 HAND MUTANT VERIFICATION ===");
            var canaries = ProceduralCanaries.BuildAll();
            int survived = 0;

            // Mutant 1: DeskNoteThresholdDelta (uses delta instead of delta/2) -> killed on z3_cex_desk_note_3d_tube.
            {
                var c = canaries.First(x => x.Name == "z3_cex_desk_note_3d_tube");
                var baseRes = new MedialPruningRunner().EvaluateRule(new MedialPruningRunner().Extract(c.Mesh), PruningMethod.CarriedFlowExcl, c.Delta);
                var mutRunner = new MedialPruningRunner { Mutant = MutantMode.DeskNoteThresholdDelta };
                var mutRes = mutRunner.EvaluateRule(mutRunner.Extract(c.Mesh), PruningMethod.CarriedFlowExcl, c.Delta);
                bool killed = mutRes.Nodes < baseRes.Nodes || mutRes.Faces < baseRes.Faces || mutRes.MaxSurfaceGapOverDiag > baseRes.MaxSurfaceGapOverDiag + 1e-4;
                Console.WriteLine($"  Mutant 1 DeskNoteThresholdDelta  : base=({baseRes.Nodes}N,{baseRes.Faces}F) gap={baseRes.MaxSurfaceGapOverDiag:F4}, mut=({mutRes.Nodes}N,{mutRes.Faces}F) gap={mutRes.MaxSurfaceGapOverDiag:F4} => {(killed ? "KILLED" : "SURVIVED")}");
                if (!killed) survived++;
            }

            // Mutant 2: DisableCycleGuard -> killed by canary_torus_handle (Betti1 collapses below raw Betti1).
            {
                var c = canaries.First(x => x.Name == "canary_torus_handle");
                var baseRes = new MedialPruningRunner().EvaluateRule(new MedialPruningRunner().Extract(c.Mesh), PruningMethod.CarriedFlowExcl, 2.5);
                var mutRunner = new MedialPruningRunner { Mutant = MutantMode.DisableCycleGuard };
                var mutRes = mutRunner.EvaluateRule(mutRunner.Extract(c.Mesh), PruningMethod.CarriedFlowExcl, 2.5);
                bool killed = mutRes.Betti1 < baseRes.Betti1;
                Console.WriteLine($"  Mutant 2 DisableCycleGuard       : baseBetti=({baseRes.Betti0},{baseRes.Betti1},{baseRes.Betti2}) nodes={baseRes.Nodes}, mutBetti=({mutRes.Betti0},{mutRes.Betti1},{mutRes.Betti2}) nodes={mutRes.Nodes} => {(killed ? "KILLED" : "SURVIVED")}");
                if (!killed) survived++;
            }

            // Mutant 3: DisableKirchhoffAccumulation -> killed on z3_cex_desk_note_3d_tube.
            {
                var c = canaries.First(x => x.Name == "z3_cex_desk_note_3d_tube");
                var baseRes = new MedialPruningRunner().EvaluateRule(new MedialPruningRunner().Extract(c.Mesh), PruningMethod.CarriedFlowExcl, c.Delta);
                var mutRunner = new MedialPruningRunner { Mutant = MutantMode.DisableKirchhoffAccumulation };
                var mutRes = mutRunner.EvaluateRule(mutRunner.Extract(c.Mesh), PruningMethod.CarriedFlowExcl, c.Delta);
                bool killed = mutRes.Nodes != baseRes.Nodes || mutRes.Faces != baseRes.Faces || mutRes.NormalizedChecksum != baseRes.NormalizedChecksum;
                Console.WriteLine($"  Mutant 3 DisableKirchhoffAccum   : base=({baseRes.Nodes}N,{baseRes.Faces}F) gap={baseRes.MaxSurfaceGapOverDiag:F4}, mut=({mutRes.Nodes}N,{mutRes.Faces}F) gap={mutRes.MaxSurfaceGapOverDiag:F4} => {(killed ? "KILLED" : "SURVIVED")}");
                if (!killed) survived++;
            }

            // Mutant 4: DisableBallClip -> killed on z3_cex_desk_note_3d_tube.
            {
                var c = canaries.First(x => x.Name == "z3_cex_desk_note_3d_tube");
                var baseRes = new MedialPruningRunner().EvaluateRule(new MedialPruningRunner().Extract(c.Mesh), PruningMethod.CarriedFlowExcl, c.Delta);
                var mutRunner = new MedialPruningRunner { Mutant = MutantMode.DisableBallClip };
                var mutRes = mutRunner.EvaluateRule(mutRunner.Extract(c.Mesh), PruningMethod.CarriedFlowExcl, c.Delta);
                bool killed = mutRes.Nodes != baseRes.Nodes || mutRes.Faces != baseRes.Faces || mutRes.NormalizedChecksum != baseRes.NormalizedChecksum;
                Console.WriteLine($"  Mutant 4 DisableBallClip         : base=({baseRes.Nodes}N,{baseRes.Faces}F), mut=({mutRes.Nodes}N,{mutRes.Faces}F) => {(killed ? "KILLED" : "SURVIVED")}");
                if (!killed) survived++;
            }

            // Mutant 5: DisableCanonicalSort -> killed by permutation invariance check.
            {
                var c = canaries.First(x => x.Name == "canary_y_junction_tube");
                DMesh3 perm = PermuteMesh(c.Mesh, seed: 99);
                var rA = new MedialPruningRunner { Mutant = MutantMode.DisableCanonicalSort };
                var rB = new MedialPruningRunner { Mutant = MutantMode.DisableCanonicalSort };
                var resA = rA.EvaluateRule(rA.Extract(c.Mesh), PruningMethod.CarriedFlowExcl, c.Delta);
                var resB = rB.EvaluateRule(rB.Extract(perm), PruningMethod.CarriedFlowExcl, c.Delta);
                bool killed = resA.NormalizedChecksum != resB.NormalizedChecksum;
                Console.WriteLine($"  Mutant 5 DisableCanonicalSort    : clean={resA.NormalizedChecksum:X16}, perm={resB.NormalizedChecksum:X16} => {(killed ? "KILLED" : "SURVIVED")}");
                if (!killed) survived++;
            }

            // Mutant 6: DisableBaseCollapse -> killed on canary_y_junction_tube (raw dual complex explodes without base reduction).
            {
                var c = canaries.First(x => x.Name == "canary_y_junction_tube");
                var baseExt = new MedialPruningRunner().Extract(c.Mesh);
                var baseRes = new MedialPruningRunner().EvaluateRule(baseExt, PruningMethod.CarriedFlowExcl, c.Delta);
                var mutRunner = new MedialPruningRunner { Mutant = MutantMode.DisableBaseCollapse };
                var mutExt = mutRunner.Extract(c.Mesh);
                var mutRes = mutRunner.EvaluateRule(mutExt, PruningMethod.CarriedFlowExcl, c.Delta);
                bool killed = mutExt.Nodes.Count > baseExt.Nodes.Count && (mutRes.Branches > baseRes.Branches || mutExt.Faces.Count > baseExt.Faces.Count);
                Console.WriteLine($"  Mutant 6 DisableBaseCollapse     : base=({baseExt.Nodes.Count}N,{baseRes.Branches}B), mut=({mutExt.Nodes.Count}N,{mutRes.Branches}B) => {(killed ? "KILLED" : "SURVIVED")}");
                if (!killed) survived++;
            }

            Console.WriteLine($"Mutant summary: {6 - survived}/6 KILLED\n");
            return survived == 0 ? 0 : 1;
        }

        internal static bool RunCanaries(string canaryCsvPath, bool useShrinkingBall = false)
        {
            Console.WriteLine(useShrinkingBall
                ? "=== ROUND 4 SHRINKING-BALL PROCEDURAL CANARY SUITE & KNOWN-GAIN VALIDITY GATE ==="
                : "=== STEP 3 PROCEDURAL CANARY SUITE & KNOWN-GAIN VALIDITY GATE ===");
            var canaries = ProceduralCanaries.BuildAll();
            var runner = new MedialPruningRunner();
            var sbExtractor = useShrinkingBall ? new ShrinkingBallMedialExtractor() : null;

            StreamWriter csv = null;
            int csvRows = 0;
            if (canaryCsvPath != null) {
                Directory.CreateDirectory(Path.GetDirectoryName(Path.GetFullPath(canaryCsvPath)));
                csv = new StreamWriter(canaryCsvPath, append: false, new UTF8Encoding(false)) { AutoFlush = true };
                csv.WriteLine("canary,structural,variant,tris,diag,delta,noise_amp,solid_b0,solid_b1,solid_b2,pre_nodes,pre_faces,pre_sheets,pre_curves,pre_chords,pre_branches,method,nodes,edges,faces,leaves,junctions,sheets,small_sheets,large_sheets,curve_branches,rim_chords,branches,exp_branches,spur_b_gt,betti0,betti1,betti2,betti_ok,cov_frac,max_gap_diag,chamfer_ref_diag,haus_2sided_ref_diag,gt_chamfer_diag,gt_to_skel_haus_diag,skel_to_gt_haus_diag,gt_2sided_haus_diag,rule_ms");
            }

            bool allGateValid = true;
            var gateFailures = new List<string>();
            var keyMethods = new[] {
                PruningMethod.RawVoronoi,
                PruningMethod.LengthPrune1x,
                PruningMethod.LengthPrune2x,
                PruningMethod.LengthPrune3x,
                PruningMethod.LengthPrune5x,
                PruningMethod.LengthPrune8x,
                PruningMethod.LambdaMA1x,
                PruningMethod.ThetaSMA30,
                PruningMethod.CarriedFlowExcl0_25x,
                PruningMethod.CarriedFlowExcl,
                PruningMethod.CarriedFlowExcl1x,
                PruningMethod.CarriedFlowExcl2x,
                PruningMethod.CarriedFlowGuarded,
                PruningMethod.CarriedFlowGuarded1x
            };

            try {
                foreach (var c in canaries) {
                    double diag = c.Mesh.CachedBounds.DiagonalLength;
                    double noiseAmp = 0.01 * diag; // Registered 1% bounding-box noise amplitude
                    DMesh3 noisyMesh = ProceduralCanaries.AddDeterministicSurfaceNoise(c.Mesh, noiseAmp, seed: FnvHash(c.Name));

                    double surfArea = ComputeSurfaceArea(c.Mesh);
                    int targetTris1x = Math.Max(300, Math.Min(c.Mesh.TriangleCount, 4000));
                    double hIso1 = Math.Sqrt(4.0 * surfArea / (Math.Sqrt(3.0) * targetTris1x));
                    double hIso2 = hIso1 / Math.Sqrt(2.0);
                    var projTarget = MeshProjectionTarget.Auto(c.Mesh);
                    bool preserveFeatures = !c.IsKnownGainStructural;
                    DMesh3 iso1Mesh = RemeshOnce(c.Mesh, projTarget, hIso1, passes: 5, preserveFeatures, out bool iso1To);
                    bool iso1Ok = !iso1To && iso1Mesh != null && iso1Mesh.TriangleCount > 0 && iso1Mesh.IsClosed();
                    bool iso2To = false;
                    DMesh3 iso2Mesh = iso1Ok ? RemeshOnce(c.Mesh, projTarget, hIso2, passes: 5, preserveFeatures, out iso2To) : null;
                    bool iso2Ok = iso1Ok && !iso2To && iso2Mesh != null && iso2Mesh.TriangleCount > 0 && iso2Mesh.IsClosed();

                    if ((c.IsKnownGainStructural || (c.IsThinWallCanary && useShrinkingBall)) && !iso2Ok) {
                        allGateValid = false;
                        gateFailures.Add($"{c.Name}: remesh pair invalid (iso1Ok={iso1Ok}, iso2Ok={iso2Ok})");
                    }

                    var variants = new List<(string Name, DMesh3 Mesh)> { ("clean", c.Mesh) };
                    if (iso2Ok) {
                        variants.Add(("iso1x", iso1Mesh));
                        variants.Add(("iso2x", iso2Mesh));
                    }
                    variants.Add(("noisy", noisyMesh));
                    if (useShrinkingBall && c.Name == "canary_y_junction_tube") {
                        DMesh3 waveMesh = ProceduralCanaries.AddCorrelatedScanUndulation(c.Mesh, noiseAmp, seed: FnvHash(c.Name) ^ 0x9E3779B97F4A7C15UL);
                        variants.Add(("scan_wave", waveMesh));
                    }

                    Console.WriteLine($"\n--- Canary: {c.Name} (structural={c.IsKnownGainStructural}, thinWall={c.IsThinWallCanary}, expB={c.ExpectedBranches}, expBetti=({c.ExpectedBetti0},{c.ExpectedBetti1},0), delta={c.Delta:G4}, noise1%={noiseAmp:G4}, tris={c.Mesh.TriangleCount}) ---");
                    Console.WriteLine($"    {c.Description}");

                    var refPts = new Dictionary<PruningMethod, List<Vector3d>>();
                    var iso1Pts = new Dictionary<PruningMethod, List<Vector3d>>();

                    foreach (var (vName, vMesh) in variants) {
                        var ext = sbExtractor != null ? sbExtractor.Extract(vMesh) : runner.Extract(vMesh);
                        var evals = new Dictionary<PruningMethod, PrunedGraphMetrics>();
                        Console.WriteLine($"    [{vName,-9} tris={vMesh.TriangleCount,5} solidB=({ext.InputSolidBetti0},{ext.InputSolidBetti1},{ext.InputSolidBetti2}) pre=({ext.RawPreNodes}N,{ext.RawPreFaces}F,{ext.RawPreBranches}B) -> base=({ext.Nodes.Count}N,{ext.Faces.Count}F) collapse={ext.BaseCollapseMs:F1}ms]");
                        Console.WriteLine("      Method             |    N/  F/ B (S:sm/lg, C-Rc) | Betti   | GT_SpurB | Cov%   | Chmf% /2SHaus% | GT_Loss/Excur%");

                        foreach (var method in AllMethods) {
                            var pm = runner.EvaluateRule(ext, method, c.Delta);
                            evals[method] = pm;
                            var pts = pm.SurvivingNodes.Select(n => n.Center).ToList();

                            MedialPruningRunner.MedialDriftMetrics varDrift = default;
                            if (vName == "clean") refPts[method] = pts;
                            else if (vName == "iso1x") {
                                if (refPts.TryGetValue(method, out var rp))
                                    varDrift = MedialPruningRunner.ComputeMedialDriftMetrics(rp, pts, diag);
                                iso1Pts[method] = pts;
                            } else if (vName == "iso2x") {
                                if (iso1Pts.TryGetValue(method, out var ip))
                                    varDrift = MedialPruningRunner.ComputeMedialDriftMetrics(ip, pts, diag);
                            } else if (vName == "noisy" || vName == "scan_wave") {
                                if (refPts.TryGetValue(method, out var rp))
                                    varDrift = MedialPruningRunner.ComputeMedialDriftMetrics(rp, pts, diag);
                            }

                            MedialPruningRunner.MedialDriftMetrics gtDrift = default;
                            int spurBGt = c.ExpectedBranches > 0 ? Math.Max(0, pm.Branches - c.ExpectedBranches) : -1;
                            if (c.GroundTruthPoints != null)
                                gtDrift = MedialPruningRunner.ComputeMedialDriftMetrics(c.GroundTruthPoints, pts, diag);

                            bool bettiOk = pm.Betti0 == c.ExpectedBetti0 && pm.Betti1 == c.ExpectedBetti1 && pm.Betti2 == 0;

                            if (csv != null) {
                                csv.WriteLine(string.Join(",",
                                    c.Name, (c.IsKnownGainStructural || c.IsThinWallCanary) ? "1" : "0", vName, vMesh.TriangleCount,
                                    diag.ToString("G9", ci), c.Delta.ToString("G9", ci), noiseAmp.ToString("G9", ci),
                                    ext.InputSolidBetti0, ext.InputSolidBetti1, ext.InputSolidBetti2,
                                    ext.RawPreNodes, ext.RawPreFaces, ext.RawPreSheets, ext.RawPreCurveBranches, ext.RawPreRimChords, ext.RawPreBranches,
                                    method.ToString(), pm.Nodes, pm.Edges, pm.Faces, pm.Leaves, pm.Junctions,
                                    pm.SheetCount, pm.SmallSheets, pm.LargeSheets, pm.CurveBranches, pm.RimChords, pm.Branches,
                                    c.ExpectedBranches, spurBGt, pm.Betti0, pm.Betti1, pm.Betti2, bettiOk ? "1" : "0",
                                    pm.CoveredSurfaceFraction.ToString("F5", ci), pm.MaxSurfaceGapOverDiag.ToString("F5", ci),
                                    varDrift.SymChamferOverDiag.ToString("F6", ci), varDrift.TwoSidedHausdorffOverDiag.ToString("F6", ci),
                                    (c.GroundTruthPoints != null ? gtDrift.SymChamferOverDiag : 0.0).ToString("F6", ci),
                                    (c.GroundTruthPoints != null ? gtDrift.HausAToBOverDiag : 0.0).ToString("F6", ci),
                                    (c.GroundTruthPoints != null ? gtDrift.HausBToAOverDiag : 0.0).ToString("F6", ci),
                                    (c.GroundTruthPoints != null ? gtDrift.TwoSidedHausdorffOverDiag : 0.0).ToString("F6", ci),
                                    pm.ElapsedMs.ToString("F2", ci)));
                                csvRows++;
                            }

                            if (keyMethods.Contains(method)) {
                                string gtStr = c.GroundTruthPoints != null
                                    ? $"{100 * gtDrift.HausAToBOverDiag,5:F2}%/{100 * gtDrift.HausBToAOverDiag,5:F2}%"
                                    : "     n/a     ";
                                Console.WriteLine(
                                    $"      {method,-18} | {pm.Nodes,4}/{pm.Faces,3}/{pm.Branches,2} ({pm.SheetCount}:{pm.SmallSheets}/{pm.LargeSheets}, {pm.CurveBranches}-{pm.RimChords}) | ({pm.Betti0},{pm.Betti1},{pm.Betti2}) | {spurBGt,8} | {100 * pm.CoveredSurfaceFraction,5:F1}% | {100 * varDrift.SymChamferOverDiag,5:F2}%/{100 * varDrift.TwoSidedHausdorffOverDiag,5:F2}% | {gtStr}");
                            }
                        }

                        if (c.IsKnownGainStructural) {
                            var rawM = evals[PruningMethod.RawVoronoi];
                            var flowM = evals[PruningMethod.CarriedFlowExcl];
                            var flowG = evals[PruningMethod.CarriedFlowGuarded];
                            bool isPerturbed = vName == "noisy" || vName == "scan_wave";

                            if (rawM.Betti0 != c.ExpectedBetti0 || rawM.Betti1 != c.ExpectedBetti1 || rawM.Betti2 != 0) {
                                allGateValid = false;
                                gateFailures.Add($"{c.Name} [{vName}] RawVoronoi Betti=({rawM.Betti0},{rawM.Betti1},{rawM.Betti2}) != ({c.ExpectedBetti0},{c.ExpectedBetti1},0)");
                            }
                            foreach (var (mName, pmCheck) in new[] { ("CarriedFlowExcl", flowM), ("CarriedFlowGuarded", flowG) }) {
                                if (pmCheck.Betti0 != c.ExpectedBetti0 || pmCheck.Betti1 != c.ExpectedBetti1 || pmCheck.Betti2 != 0) {
                                    allGateValid = false;
                                    gateFailures.Add($"{c.Name} [{vName}] {mName} Betti=({pmCheck.Betti0},{pmCheck.Betti1},{pmCheck.Betti2}) != ({c.ExpectedBetti0},{c.ExpectedBetti1},0)");
                                }
                                if (!isPerturbed && pmCheck.Branches != c.ExpectedBranches) {
                                    allGateValid = false;
                                    gateFailures.Add($"{c.Name} [{vName}] {mName} Branches={pmCheck.Branches} != expected {c.ExpectedBranches}");
                                }
                                if (vName == "noisy" && (pmCheck.Nodes >= rawM.Nodes || pmCheck.Faces >= rawM.Faces)) {
                                    allGateValid = false;
                                    gateFailures.Add($"{c.Name} [{vName}] {mName} did not prune noisy complex ({pmCheck.Nodes}N/{pmCheck.Faces}F vs RawVoronoi {rawM.Nodes}N/{rawM.Faces}F)");
                                }
                                if (vName == "scan_wave" && pmCheck.Nodes > rawM.Nodes) {
                                    allGateValid = false;
                                    gateFailures.Add($"{c.Name} [{vName}] {mName} expanded nodes ({pmCheck.Nodes} > {rawM.Nodes})");
                                }
                                if (c.GroundTruthPoints != null) {
                                    var pts = pmCheck.SurvivingNodes.Select(n => n.Center).ToList();
                                    var gtd = MedialPruningRunner.ComputeMedialDriftMetrics(c.GroundTruthPoints, pts, diag);
                                    if (!isPerturbed && gtd.TwoSidedHausdorffOverDiag > 0.06) {
                                        allGateValid = false;
                                        gateFailures.Add($"{c.Name} [{vName}] {mName} GT two-sided Hausdorff={100 * gtd.TwoSidedHausdorffOverDiag:F2}% > 6.0%");
                                    } else if (isPerturbed && gtd.HausAToBOverDiag > 0.06) {
                                        allGateValid = false;
                                        gateFailures.Add($"{c.Name} [{vName}] {mName} GT feature-loss Hausdorff={100 * gtd.HausAToBOverDiag:F2}% > 6.0%");
                                    }
                                }
                            }
                            if (!isPerturbed && rawM.Branches != c.ExpectedBranches) {
                                allGateValid = false;
                                gateFailures.Add($"{c.Name} [{vName}] RawVoronoi base Branches={rawM.Branches} != expected {c.ExpectedBranches}");
                            }
                        }

                        if (c.IsThinWallCanary && useShrinkingBall && (vName == "clean" || vName == "iso1x" || vName == "iso2x")) {
                            var flowM = evals[PruningMethod.CarriedFlowExcl];
                            var flowG = evals[PruningMethod.CarriedFlowGuarded];
                            if (flowG.Betti0 != c.ExpectedBetti0 || flowG.Betti1 != c.ExpectedBetti1 || flowG.Betti2 != 0) {
                                allGateValid = false;
                                gateFailures.Add($"{c.Name} [{vName}] CarriedFlowGuarded Betti=({flowG.Betti0},{flowG.Betti1},{flowG.Betti2}) != ({c.ExpectedBetti0},{c.ExpectedBetti1},0)");
                            }
                            if (flowG.CoveredSurfaceFraction < 0.95) {
                                allGateValid = false;
                                gateFailures.Add($"{c.Name} [{vName}] CarriedFlowGuarded CovFrac={flowG.CoveredSurfaceFraction:F4} < 0.95");
                            }
                            if (flowG.Branches != c.ExpectedBranches) {
                                allGateValid = false;
                                gateFailures.Add($"{c.Name} [{vName}] CarriedFlowGuarded Branches={flowG.Branches} != {c.ExpectedBranches}");
                            }
                            if (vName == "clean" && !(flowM.CoveredSurfaceFraction < 0.50 || flowM.Branches > 5)) {
                                allGateValid = false;
                                gateFailures.Add($"{c.Name} [{vName}] unguarded CarriedFlowExcl did not exhibit thin-wall collapse known-gain baseline (Cov={flowM.CoveredSurfaceFraction:F4}, B={flowM.Branches})");
                            }
                            if (vName == "clean" && c.GroundTruthPoints != null) {
                                var pts = flowG.SurvivingNodes.Select(n => n.Center).ToList();
                                var gtd = MedialPruningRunner.ComputeMedialDriftMetrics(c.GroundTruthPoints, pts, diag);
                                if (gtd.TwoSidedHausdorffOverDiag > 0.06) {
                                    allGateValid = false;
                                    gateFailures.Add($"{c.Name} [{vName}] CarriedFlowGuarded GT two-sided Hausdorff={100 * gtd.TwoSidedHausdorffOverDiag:F2}% > 6.0%");
                                }
                            }
                        }
                    }
                }

                if (csv != null)
                    Console.WriteLine($"\nWrote {csvRows} canary rows to {canaryCsvPath}");
            } finally {
                csv?.Dispose();
            }

            Console.WriteLine(allGateValid
                ? "\nCANARY GATE: VALID (structural canaries preserve Betti/bounds across clean/iso1x/iso2x/noisy/scan_wave; thin-wall canary across clean/iso1x/iso2x)"
                : $"\nCANARY GATE: INVALID ({gateFailures.Count} failure(s)):\n  - " + string.Join("\n  - ", gateFailures));
            Console.WriteLine();
            return allGateValid;
        }

        internal sealed class SummaryRow
        {
            public PruningMethod Method;
            public int Nodes, Edges, Faces, Leaves, Junctions, SheetCount, SmallSheets, LargeSheets, CurveBranches, RimChords, Branches;
            public int Betti0, Betti1, Betti2;
            public double CovFrac, MaxGapDiag, ChamferDiag, HausAToBDiag, HausBToADiag, TwoSidedHausDiag, RuleMs;
        }

        internal static int RunThingiEvaluation(
            string dir, int skip, int limit, string csvPath, bool append, string summaryMdPath, bool canaryGateValid, bool useShrinkingBall = false)
        {
            if (!Directory.Exists(dir)) {
                Console.Error.WriteLine($"Thingi10K directory not found: {dir}");
                return 1;
            }
            string[] files = Directory.GetFiles(dir, "*.stl", SearchOption.AllDirectories)
                .OrderBy(p => Path.GetFileName(p), StringComparer.Ordinal)
                .Skip(skip)
                .Take(limit)
                .ToArray();

            Console.WriteLine(useShrinkingBall
                ? $"=== ROUND 3 SHRINKING-BALL THINGI10K EVALUATION (canaryGate={(canaryGateValid ? "VALID" : "INVALID")}, skip={skip}, count={files.Length}) ==="
                : $"=== STEP 3 THINGI10K EVALUATION (canaryGate={(canaryGateValid ? "VALID" : "INVALID")}, skip={skip}, count={files.Length}) ===");
            var runner = new MedialPruningRunner { TimeoutSeconds = 20.0 };
            var sbExtractor = useShrinkingBall ? new ShrinkingBallMedialExtractor() : null;

            StreamWriter csvWriter = null;
            int csvRowCount = 0;
            if (csvPath != null) {
                Directory.CreateDirectory(Path.GetDirectoryName(Path.GetFullPath(csvPath)));
                bool writeHeader = !append || !File.Exists(csvPath) || new FileInfo(csvPath).Length == 0;
                csvWriter = new StreamWriter(csvPath, append: append, new UTF8Encoding(false)) { AutoFlush = true };
                if (writeHeader) {
                    csvWriter.WriteLine(
                        "model_id,variant,tris,verts,diag,delta,extract_ms,base_collapse_ms,timed_out,wall_ms,wall_med," +
                        "solid_b0,solid_b1,solid_b2,solid_manifold,pre_nodes,pre_faces,pre_sheets,pre_curves,pre_chords,pre_branches,pre_b0,pre_b1,pre_b2," +
                        "method,nodes,edges,faces,leaves,junctions,sheets,small_sheets,large_sheets,curve_branches,rim_chords,branches," +
                        "betti0,betti1,betti2,cov_frac,max_gap_diag,chamfer_diag,haus_ref_to_var_diag,haus_var_to_ref_diag,twosided_haus_diag,rule_ms");
                }
            }

            try {
                var cleanData = new Dictionary<(string id, PruningMethod m), SummaryRow>();
                var noisyData = new Dictionary<(string id, PruningMethod m), SummaryRow>();
                var iso1Data = new Dictionary<(string id, PruningMethod m), SummaryRow>();
                var iso2Data = new Dictionary<(string id, PruningMethod m), SummaryRow>();
                var preRawClean = new Dictionary<string, (int Nodes, int Faces, int Sheets, int Curves, int Chords, int Branches, int B0, int B1, int B2)>();
                var preRawIso1 = new Dictionary<string, (int Nodes, int Faces, int Sheets, int Curves, int Chords, int Branches)>();
                var preRawIso2 = new Dictionary<string, (int Nodes, int Faces, int Sheets, int Curves, int Chords, int Branches)>();
                var solidBettiMap = new Dictionary<string, (int B0, int B1, int B2, bool Manifold)>();
                var rawVariantBetti = new Dictionary<(string id, string variant), (int B0, int B1, int B2)>();
                var extractCleanTimes = new List<double>();
                var collapseCleanTimes = new List<double>();
                var wallTimes = new List<double>();
                var lambda1TotalTimes = new List<double>();
                var flowExclTotalTimes = new List<double>();
                var lambda1RuleTimes = new List<double>();
                var flowExclRuleTimes = new List<double>();
                var isoTriRatios = new List<double>();
                var triCounts = new List<double>();
                int loadedCount = 0, closedCount = 0, isoPairAttempted = 0, isoPairClosedCount = 0;
                int iso1Failures = 0, iso2Failures = 0, timeoutCount = 0;

                foreach (string file in files) {
                    string id = Path.GetFileNameWithoutExtension(file);
                    DMesh3 cleanMesh = LoadStl(file);
                    if (cleanMesh == null || cleanMesh.TriangleCount == 0) {
                        Console.WriteLine($"  SKIP {id}: load failed");
                        continue;
                    }
                    loadedCount++;
                    if (!cleanMesh.IsClosed()) {
                        Console.WriteLine($"  SKIP {id}: not closed (tris={cleanMesh.TriangleCount})");
                        continue;
                    }
                    closedCount++;
                    triCounts.Add(cleanMesh.TriangleCount);
                    double diag = cleanMesh.CachedBounds.DiagonalLength;
                    if (!(diag > 0)) continue;
                    double delta = 0.01 * diag;

                    // Registered 1% bounding-box noise: amp = 1.0 * delta.
                    DMesh3 noisyMesh = ProceduralCanaries.AddDeterministicSurfaceNoise(cleanMesh, delta, seed: FnvHash(id));

                    double surfArea = ComputeSurfaceArea(cleanMesh);
                    bool iso1Ok = false, isoPairOk = false;
                    DMesh3 iso1Mesh = null, iso2Mesh = null;
                    if (surfArea > 0) {
                        isoPairAttempted++;
                        int targetTris1x = Math.Max(300, Math.Min(cleanMesh.TriangleCount, 4000));
                        double hIso1 = Math.Sqrt(4.0 * surfArea / (Math.Sqrt(3.0) * targetTris1x));
                        double hIso2 = hIso1 / Math.Sqrt(2.0);
                        var projTarget = MeshProjectionTarget.Auto(cleanMesh);
                        iso1Mesh = RemeshOnce(cleanMesh, projTarget, hIso1, passes: 5, preserveFeatures: true, out bool iso1To);
                        iso1Ok = !iso1To && iso1Mesh != null && iso1Mesh.TriangleCount > 0 && iso1Mesh.IsClosed();
                        if (!iso1Ok) iso1Failures++;
                        bool iso2To = false;
                        iso2Mesh = iso1Ok ? RemeshOnce(cleanMesh, projTarget, hIso2, passes: 5, preserveFeatures: true, out iso2To) : null;
                        isoPairOk = iso1Ok && !iso2To && iso2Mesh != null && iso2Mesh.TriangleCount > 0 && iso2Mesh.IsClosed();
                        if (iso1Ok && !isoPairOk) iso2Failures++;
                    }
                    if (isoPairOk) {
                        isoPairClosedCount++;
                        isoTriRatios.Add((double)iso2Mesh.TriangleCount / iso1Mesh.TriangleCount);
                    }

                    var variants = new List<(string Name, DMesh3 Mesh)> {
                        ("clean", cleanMesh),
                        ("noisy", noisyMesh)
                    };
                    if (isoPairOk) {
                        variants.Add(("iso1x", iso1Mesh));
                        variants.Add(("iso2x", iso2Mesh));
                    }

                    var cleanRefPts = new Dictionary<PruningMethod, List<Vector3d>>();
                    var iso1RefPts = new Dictionary<PruningMethod, List<Vector3d>>();

                    Console.Write($"  [{closedCount,2}/{files.Length}] id={id,-8} tris={cleanMesh.TriangleCount,5}");
                    foreach (var (vName, vMesh) in variants) {
                        double wallMs = 0.0, wallMed = double.NaN;
                        if (vName == "clean") {
                            var swW = Stopwatch.StartNew();
                            var mwt = new MeshWallThickness(vMesh) { Method = MeshWallThickness.Methods.InscribedSphere, SeparationAngle = 30.0 };
                            bool mwtOk = mwt.Compute();
                            swW.Stop();
                            wallMs = swW.Elapsed.TotalMilliseconds;
                            wallMed = (mwtOk && mwt.Statistics != null) ? mwt.Statistics.Median : double.NaN;
                            wallTimes.Add(wallMs);
                        }

                        var ext = sbExtractor != null ? sbExtractor.Extract(vMesh) : runner.Extract(vMesh);
                        if (ext.TimedOut) timeoutCount++;
                        if (vName == "clean") {
                            extractCleanTimes.Add(ext.ExtractMs);
                            collapseCleanTimes.Add(ext.BaseCollapseMs);
                            solidBettiMap[id] = (ext.InputSolidBetti0, ext.InputSolidBetti1, ext.InputSolidBetti2, ext.InputSolidManifold);
                            preRawClean[id] = (ext.RawPreNodes, ext.RawPreFaces, ext.RawPreSheets, ext.RawPreCurveBranches, ext.RawPreRimChords, ext.RawPreBranches, ext.RawPreBetti0, ext.RawPreBetti1, ext.RawPreBetti2);
                        } else if (vName == "iso1x") {
                            preRawIso1[id] = (ext.RawPreNodes, ext.RawPreFaces, ext.RawPreSheets, ext.RawPreCurveBranches, ext.RawPreRimChords, ext.RawPreBranches);
                        } else if (vName == "iso2x") {
                            preRawIso2[id] = (ext.RawPreNodes, ext.RawPreFaces, ext.RawPreSheets, ext.RawPreCurveBranches, ext.RawPreRimChords, ext.RawPreBranches);
                        }

                        foreach (var method in AllMethods) {
                            PrunedGraphMetrics pm = ext.TimedOut
                                ? new PrunedGraphMetrics { Method = method, SurvivingNodes = new List<MedialNode>() }
                                : runner.EvaluateRule(ext, method, delta);

                            if (!ext.TimedOut && method == PruningMethod.RawVoronoi)
                                rawVariantBetti[(id, vName)] = (pm.Betti0, pm.Betti1, pm.Betti2);

                            if (!ext.TimedOut && vName == "clean") {
                                if (method == PruningMethod.LambdaMA1x) {
                                    lambda1RuleTimes.Add(pm.ElapsedMs);
                                    lambda1TotalTimes.Add(ext.ExtractMs + pm.ElapsedMs);
                                } else if (method == PruningMethod.CarriedFlowExcl) {
                                    flowExclRuleTimes.Add(pm.ElapsedMs);
                                    flowExclTotalTimes.Add(ext.ExtractMs + pm.ElapsedMs);
                                }
                            }

                            MedialPruningRunner.MedialDriftMetrics drift = default;
                            if (!ext.TimedOut) {
                                var pts = pm.SurvivingNodes.Select(n => n.Center).ToList();
                                if (vName == "clean") {
                                    cleanRefPts[method] = pts;
                                } else if (vName == "noisy") {
                                    if (cleanRefPts.TryGetValue(method, out var refP))
                                        drift = MedialPruningRunner.ComputeMedialDriftMetrics(refP, pts, diag);
                                } else if (vName == "iso1x") {
                                    if (cleanRefPts.TryGetValue(method, out var refP))
                                        drift = MedialPruningRunner.ComputeMedialDriftMetrics(refP, pts, diag);
                                    iso1RefPts[method] = pts;
                                } else if (vName == "iso2x") {
                                    if (iso1RefPts.TryGetValue(method, out var refP))
                                        drift = MedialPruningRunner.ComputeMedialDriftMetrics(refP, pts, diag);
                                }
                            }

                            if (csvWriter != null) {
                                csvWriter.WriteLine(string.Join(",",
                                    id, vName, vMesh.TriangleCount, vMesh.VertexCount,
                                    diag.ToString("G9", ci), delta.ToString("G9", ci),
                                    ext.ExtractMs.ToString("F2", ci), ext.BaseCollapseMs.ToString("F2", ci), ext.TimedOut ? "1" : "0",
                                    wallMs.ToString("F2", ci), wallMed.ToString("G6", ci),
                                    ext.InputSolidBetti0, ext.InputSolidBetti1, ext.InputSolidBetti2, ext.InputSolidManifold ? "1" : "0",
                                    ext.RawPreNodes, ext.RawPreFaces, ext.RawPreSheets, ext.RawPreCurveBranches, ext.RawPreRimChords, ext.RawPreBranches,
                                    ext.RawPreBetti0, ext.RawPreBetti1, ext.RawPreBetti2,
                                    method.ToString(), pm.Nodes, pm.Edges, pm.Faces, pm.Leaves, pm.Junctions,
                                    pm.SheetCount, pm.SmallSheets, pm.LargeSheets, pm.CurveBranches, pm.RimChords, pm.Branches,
                                    pm.Betti0, pm.Betti1, pm.Betti2, pm.CoveredSurfaceFraction.ToString("F5", ci),
                                    pm.MaxSurfaceGapOverDiag.ToString("F5", ci),
                                    drift.SymChamferOverDiag.ToString("F6", ci),
                                    drift.HausAToBOverDiag.ToString("F6", ci),
                                    drift.HausBToAOverDiag.ToString("F6", ci),
                                    drift.TwoSidedHausdorffOverDiag.ToString("F6", ci),
                                    pm.ElapsedMs.ToString("F2", ci)));
                                csvRowCount++;
                            }

                            if (!ext.TimedOut) {
                                var sr = new SummaryRow {
                                    Method = method,
                                    Nodes = pm.Nodes, Edges = pm.Edges, Faces = pm.Faces,
                                    Leaves = pm.Leaves, Junctions = pm.Junctions,
                                    SheetCount = pm.SheetCount, SmallSheets = pm.SmallSheets, LargeSheets = pm.LargeSheets,
                                    CurveBranches = pm.CurveBranches, RimChords = pm.RimChords, Branches = pm.Branches,
                                    Betti0 = pm.Betti0, Betti1 = pm.Betti1, Betti2 = pm.Betti2,
                                    CovFrac = pm.CoveredSurfaceFraction, MaxGapDiag = pm.MaxSurfaceGapOverDiag,
                                    ChamferDiag = drift.SymChamferOverDiag,
                                    HausAToBDiag = drift.HausAToBOverDiag,
                                    HausBToADiag = drift.HausBToAOverDiag,
                                    TwoSidedHausDiag = drift.TwoSidedHausdorffOverDiag,
                                    RuleMs = pm.ElapsedMs
                                };
                                if (vName == "clean") cleanData[(id, method)] = sr;
                                else if (vName == "noisy") noisyData[(id, method)] = sr;
                                else if (vName == "iso1x") iso1Data[(id, method)] = sr;
                                else if (vName == "iso2x") iso2Data[(id, method)] = sr;
                            }
                        }

                        if (vName == "clean") {
                            var f = cleanData.GetValueOrDefault((id, PruningMethod.CarriedFlowExcl));
                            string isoLabel = isoPairOk ? $"{iso1Mesh.TriangleCount}->{iso2Mesh.TriangleCount}" : "skip";
                            Console.Write($" | ext={ext.ExtractMs,5:F0}ms mwt={wallMs,5:F0}ms pre=({ext.RawPreNodes}N,{ext.RawPreBranches}B) -> base=({ext.Nodes.Count}N) flow=({(f?.Nodes ?? -1)}N,{(f?.Branches ?? -1)}B) iso={isoLabel}");
                        }
                    }
                    Console.WriteLine();
                }

                if (csvWriter != null)
                    Console.WriteLine($"\nWrote {csvRowCount} Thingi10K rows to {csvPath}");

                string reportText = BuildThingiReportMarkdown(
                    canaryGateValid, loadedCount, closedCount, triCounts,
                    isoPairAttempted, isoPairClosedCount, iso1Failures, iso2Failures, isoTriRatios, timeoutCount,
                    extractCleanTimes, collapseCleanTimes, wallTimes,
                    lambda1RuleTimes, flowExclRuleTimes, lambda1TotalTimes, flowExclTotalTimes,
                    preRawClean, preRawIso1, preRawIso2, solidBettiMap, rawVariantBetti,
                    cleanData, noisyData, iso1Data, iso2Data, useShrinkingBall);

                Console.WriteLine();
                Console.WriteLine(reportText);

                if (summaryMdPath != null) {
                    Directory.CreateDirectory(Path.GetDirectoryName(Path.GetFullPath(summaryMdPath)));
                    File.WriteAllText(summaryMdPath, reportText, new UTF8Encoding(false));
                    Console.WriteLine($"\nWrote markdown summary to {summaryMdPath}");
                }

                return (timeoutCount > 0 || !canaryGateValid) ? 1 : 0;
            } finally {
                csvWriter?.Dispose();
            }
        }

        internal static int SummarizeThingiCsv(string csvPath, string summaryMdPath, bool canaryGateValid, bool useShrinkingBall = false)
        {
            if (!File.Exists(csvPath)) {
                Console.Error.WriteLine($"CSV file not found: {csvPath}");
                return 1;
            }

            var ci = CultureInfo.InvariantCulture;
            var cleanData = new Dictionary<(string id, PruningMethod m), SummaryRow>();
            var noisyData = new Dictionary<(string id, PruningMethod m), SummaryRow>();
            var iso1Data = new Dictionary<(string id, PruningMethod m), SummaryRow>();
            var iso2Data = new Dictionary<(string id, PruningMethod m), SummaryRow>();
            var preRawClean = new Dictionary<string, (int Nodes, int Faces, int Sheets, int Curves, int Chords, int Branches, int B0, int B1, int B2)>();
            var preRawIso1 = new Dictionary<string, (int Nodes, int Faces, int Sheets, int Curves, int Chords, int Branches)>();
            var preRawIso2 = new Dictionary<string, (int Nodes, int Faces, int Sheets, int Curves, int Chords, int Branches)>();
            var solidBettiMap = new Dictionary<string, (int B0, int B1, int B2, bool Manifold)>();
            var rawVariantBetti = new Dictionary<(string id, string variant), (int B0, int B1, int B2)>();
            var extractCleanTimes = new List<double>();
            var collapseCleanTimes = new List<double>();
            var wallTimes = new List<double>();
            var lambda1RuleTimes = new List<double>();
            var flowExclRuleTimes = new List<double>();
            var lambda1TotalTimes = new List<double>();
            var flowExclTotalTimes = new List<double>();
            var triCounts = new List<double>();
            var cleanIdsOrdered = new List<string>();
            var seenCleanIds = new HashSet<string>(StringComparer.Ordinal);
            var seenVariant = new HashSet<(string id, string variant)>();
            var iso1Tris = new Dictionary<string, int>(StringComparer.Ordinal);
            var iso2Tris = new Dictionary<string, int>(StringComparer.Ordinal);
            int timeoutCount = 0;

            foreach (string rawLine in File.ReadLines(csvPath)) {
                if (string.IsNullOrWhiteSpace(rawLine) || rawLine.StartsWith("model_id,", StringComparison.Ordinal))
                    continue;
                string[] p = rawLine.Split(',');
                if (p.Length < 46)
                    continue;

                string id = p[0];
                string vName = p[1];
                int tris = int.Parse(p[2], ci);
                double extractMs = double.Parse(p[6], ci);
                double collapseMs = double.Parse(p[7], ci);
                bool timedOut = p[8] == "1";
                double wallMs = double.Parse(p[9], ci);
                int solidB0 = int.Parse(p[11], ci);
                int solidB1 = int.Parse(p[12], ci);
                int solidB2 = int.Parse(p[13], ci);
                bool solidManifold = p[14] == "1";
                int preNodes = int.Parse(p[15], ci);
                int preFaces = int.Parse(p[16], ci);
                int preSheets = int.Parse(p[17], ci);
                int preCurves = int.Parse(p[18], ci);
                int preChords = int.Parse(p[19], ci);
                int preBranches = int.Parse(p[20], ci);
                int preB0 = int.Parse(p[21], ci);
                int preB1 = int.Parse(p[22], ci);
                int preB2 = int.Parse(p[23], ci);

                if (!Enum.TryParse<PruningMethod>(p[24], out var method))
                    continue;

                if (seenVariant.Add((id, vName))) {
                    if (timedOut) timeoutCount++;
                    if (vName == "clean") {
                        if (seenCleanIds.Add(id))
                            cleanIdsOrdered.Add(id);
                        triCounts.Add(tris);
                        wallTimes.Add(wallMs);
                        extractCleanTimes.Add(extractMs);
                        collapseCleanTimes.Add(collapseMs);
                        solidBettiMap[id] = (solidB0, solidB1, solidB2, solidManifold);
                        preRawClean[id] = (preNodes, preFaces, preSheets, preCurves, preChords, preBranches, preB0, preB1, preB2);
                    } else if (vName == "iso1x") {
                        iso1Tris[id] = tris;
                        preRawIso1[id] = (preNodes, preFaces, preSheets, preCurves, preChords, preBranches);
                    } else if (vName == "iso2x") {
                        iso2Tris[id] = tris;
                        preRawIso2[id] = (preNodes, preFaces, preSheets, preCurves, preChords, preBranches);
                    }
                }

                if (timedOut)
                    continue;

                var sr = new SummaryRow {
                    Method = method,
                    Nodes = int.Parse(p[25], ci),
                    Edges = int.Parse(p[26], ci),
                    Faces = int.Parse(p[27], ci),
                    Leaves = int.Parse(p[28], ci),
                    Junctions = int.Parse(p[29], ci),
                    SheetCount = int.Parse(p[30], ci),
                    SmallSheets = int.Parse(p[31], ci),
                    LargeSheets = int.Parse(p[32], ci),
                    CurveBranches = int.Parse(p[33], ci),
                    RimChords = int.Parse(p[34], ci),
                    Branches = int.Parse(p[35], ci),
                    Betti0 = int.Parse(p[36], ci),
                    Betti1 = int.Parse(p[37], ci),
                    Betti2 = int.Parse(p[38], ci),
                    CovFrac = double.Parse(p[39], ci),
                    MaxGapDiag = double.Parse(p[40], ci),
                    ChamferDiag = double.Parse(p[41], ci),
                    HausAToBDiag = double.Parse(p[42], ci),
                    HausBToADiag = double.Parse(p[43], ci),
                    TwoSidedHausDiag = double.Parse(p[44], ci),
                    RuleMs = double.Parse(p[45], ci)
                };

                if (method == PruningMethod.RawVoronoi)
                    rawVariantBetti[(id, vName)] = (sr.Betti0, sr.Betti1, sr.Betti2);

                if (vName == "clean") {
                    cleanData[(id, method)] = sr;
                    if (method == PruningMethod.LambdaMA1x) {
                        lambda1RuleTimes.Add(sr.RuleMs);
                        lambda1TotalTimes.Add(extractMs + sr.RuleMs);
                    } else if (method == PruningMethod.CarriedFlowExcl) {
                        flowExclRuleTimes.Add(sr.RuleMs);
                        flowExclTotalTimes.Add(extractMs + sr.RuleMs);
                    }
                } else if (vName == "noisy") {
                    noisyData[(id, method)] = sr;
                } else if (vName == "iso1x") {
                    iso1Data[(id, method)] = sr;
                } else if (vName == "iso2x") {
                    iso2Data[(id, method)] = sr;
                }
            }

            int closedCount = cleanIdsOrdered.Count;
            int loadedCount = closedCount;
            int isoPairAttempted = closedCount;
            int isoPairClosedCount = 0;
            int iso1Failures = 0;
            int iso2Failures = 0;
            var isoTriRatios = new List<double>();
            foreach (string id in cleanIdsOrdered) {
                if (!iso1Tris.TryGetValue(id, out int t1) || t1 <= 0) {
                    iso1Failures++;
                } else if (!iso2Tris.TryGetValue(id, out int t2) || t2 <= 0) {
                    iso2Failures++;
                } else {
                    isoPairClosedCount++;
                    isoTriRatios.Add((double)t2 / t1);
                }
            }

            string reportText = BuildThingiReportMarkdown(
                canaryGateValid, loadedCount, closedCount, triCounts,
                isoPairAttempted, isoPairClosedCount, iso1Failures, iso2Failures, isoTriRatios, timeoutCount,
                extractCleanTimes, collapseCleanTimes, wallTimes,
                lambda1RuleTimes, flowExclRuleTimes, lambda1TotalTimes, flowExclTotalTimes,
                preRawClean, preRawIso1, preRawIso2, solidBettiMap, rawVariantBetti,
                cleanData, noisyData, iso1Data, iso2Data, useShrinkingBall);

            Console.WriteLine();
            Console.WriteLine(reportText);

            if (summaryMdPath != null) {
                Directory.CreateDirectory(Path.GetDirectoryName(Path.GetFullPath(summaryMdPath)));
                File.WriteAllText(summaryMdPath, reportText, new UTF8Encoding(false));
                Console.WriteLine($"\nWrote markdown summary to {summaryMdPath}");
            }

            return (timeoutCount > 0 || !canaryGateValid) ? 1 : 0;
        }

        static string BuildThingiReportMarkdown(
            bool canaryGateValid, int loadedCount, int closedCount, List<double> triCounts,
            int isoPairAttempted, int isoPairClosedCount, int iso1Fail, int iso2Fail, List<double> isoTriRatios, int timeoutCount,
            List<double> extractTimes, List<double> collapseTimes, List<double> wallTimes,
            List<double> lambda1RuleTimes, List<double> flowRuleTimes, List<double> lambda1TotalTimes, List<double> flowTotalTimes,
            Dictionary<string, (int Nodes, int Faces, int Sheets, int Curves, int Chords, int Branches, int B0, int B1, int B2)> preRawClean,
            Dictionary<string, (int Nodes, int Faces, int Sheets, int Curves, int Chords, int Branches)> preRawIso1,
            Dictionary<string, (int Nodes, int Faces, int Sheets, int Curves, int Chords, int Branches)> preRawIso2,
            Dictionary<string, (int B0, int B1, int B2, bool Manifold)> solidBettiMap,
            Dictionary<(string id, string variant), (int B0, int B1, int B2)> rawVariantBetti,
            Dictionary<(string id, PruningMethod m), SummaryRow> cleanData,
            Dictionary<(string id, PruningMethod m), SummaryRow> noisyData,
            Dictionary<(string id, PruningMethod m), SummaryRow> iso1Data,
            Dictionary<(string id, PruningMethod m), SummaryRow> iso2Data,
            bool useShrinkingBall = false)
        {
            var sb = new StringBuilder();
            double medIsoRatio = isoTriRatios.Count > 0 ? Median(isoTriRatios) : 0.0;
            double p90IsoRatio = isoTriRatios.Count > 0 ? Pct(isoTriRatios, 0.9) : 0.0;
            double minTris = triCounts.Count > 0 ? triCounts.Min() : 0;
            double medTris = triCounts.Count > 0 ? Median(triCounts) : 0;
            double maxTris = triCounts.Count > 0 ? triCounts.Max() : 0;

            sb.AppendLine(useShrinkingBall
                ? "# Thingi10K 50-Model Evaluation Summary (Round 3 — Sphere-Shrinking Medial Axis)"
                : "# Thingi10K 50-Model Evaluation Summary");
            sb.AppendLine();
            sb.AppendLine($"- **Canary gate:** `{(canaryGateValid ? "VALID" : "INVALID")}`");
            sb.AppendLine(useShrinkingBall
                ? "- **Verdict:** stopped, cause understood: extraction dominates runtime (~98 %); branch reduction holds on noisy input (0.47 vs LP5x) but not on clean input; coverage collapse on 985343/1505021/1601406 (per [GX counter-review](https://github.com/HarmenGrosseDeters/geometry3Sharp/pull/2786#issuecomment-7742863428); `89518` resolved; re-openable lead: carried-flow pruning on noisy input, conditional on a faster medial extractor)."
                : "- **Verdict:** Stopped; cause partly not understood (RawVoronoi CAD curvelet drift; rb1 != sb1 incl. id 89518).");
            sb.AppendLine($"- **Dataset & selection:** `{closedCount}/{loadedCount}` closed manifold Thingi10K meshes (`{minTris:F0}`–`{maxTris:F0}` tris, median `{medTris:F0}` tris; seed `20261214`), `delta = 0.01 * diag`, registered `1%` boundary noise (`amp = 1.0 * delta`).");
            sb.AppendLine($"- **Remesh pairs & timeouts:** `{isoPairClosedCount}/{isoPairAttempted}` closed `iso1x -> iso2x` pairs (`iso1x` fail={iso1Fail}, `iso2x` fail={iso2Fail}; triangle ratio median `{medIsoRatio:F2}x`, p90 `{p90IsoRatio:F2}x`); timeouts = `{timeoutCount}`.");
            sb.AppendLine();

            void AddTimeLine(string label, List<double> v)
            {
                if (v.Count == 0) return;
                sb.AppendLine($"| `{label}` | `{Median(v):F1}` | `{Pct(v, 0.9):F1}` | `{v.Max():F1}` |");
            }

            sb.AppendLine("## Timing & Runtime Baselines (ms on Clean Variants)");
            sb.AppendLine();
            sb.AppendLine("| Stage / Routine | Median (ms) | p90 (ms) | Max (ms) |");
            sb.AppendLine("|---|---|---|---|");
            AddTimeLine(useShrinkingBall ? "Extract (ShrinkingBall + Consolidation + 3CellCollapse)" : "Extract (Delaunay + Winding + BaseCollapse)", extractTimes);
            AddTimeLine(useShrinkingBall ? "Consolidation + 3CellCollapse (within Extract)" : "BaseCollapse (within Extract)", collapseTimes);
            AddTimeLine("Rule only: LambdaMA1x (skeleton baseline)", lambda1RuleTimes);
            AddTimeLine("Rule only: CarriedFlowExcl (0.5x)", flowRuleTimes);
            AddTimeLine("Total Extract + LambdaMA1x", lambda1TotalTimes);
            AddTimeLine("Total Extract + CarriedFlowExcl", flowTotalTimes);
            AddTimeLine("Existing MeshWallThickness(InscribedSphere)", wallTimes);
            sb.AppendLine();
            if (lambda1TotalTimes.Count > 0 && flowTotalTimes.Count > 0 && wallTimes.Count > 0) {
                var totVsLambda = Enumerable.Range(0, flowTotalTimes.Count).Select(i => flowTotalTimes[i] / Math.Max(1e-6, lambda1TotalTimes[i])).ToList();
                var ruleVsLambda = Enumerable.Range(0, flowRuleTimes.Count).Select(i => flowRuleTimes[i] / Math.Max(1e-6, lambda1RuleTimes[i])).ToList();
                var totVsMwt = Enumerable.Range(0, flowTotalTimes.Count).Select(i => flowTotalTimes[i] / Math.Max(1e-6, wallTimes[i])).ToList();
                sb.AppendLine($"- **Runtime ratios:** Total `(Extract + CarriedFlowExcl) / (Extract + LambdaMA1x)` = `{Median(totVsLambda):F2}x` median (`{Pct(totVsLambda, 0.9):F2}x` p90); rule-only `CarriedFlowExcl / LambdaMA1x` = `{Median(ruleVsLambda):F2}x` median; `(Extract + CarriedFlowExcl) / MeshWallThickness(IS)` = `{Median(totVsMwt):F2}x` median (`{Pct(totVsMwt, 0.9):F2}x` p90).");
                sb.AppendLine();
            }

            string[] cleanIds = preRawClean.Keys.Where(id => cleanData.ContainsKey((id, PruningMethod.RawVoronoi))).ToArray();

            sb.AppendLine("## Pre-Collapse vs. Post-BaseCollapse Census (`Clean` & `Iso2x`)");
            sb.AppendLine();
            if (cleanIds.Length > 0) {
                var rPreIds = cleanIds.Where(id => preRawIso1.ContainsKey(id) && preRawIso2.ContainsKey(id)).ToArray();
                double preB = Median(cleanIds.Select(id => (double)preRawClean[id].Branches));
                double preF = Median(cleanIds.Select(id => (double)preRawClean[id].Faces));
                double preN = Median(cleanIds.Select(id => (double)preRawClean[id].Nodes));
                double postB = Median(cleanIds.Select(id => (double)cleanData[(id, PruningMethod.RawVoronoi)].Branches));
                double postF = Median(cleanIds.Select(id => (double)cleanData[(id, PruningMethod.RawVoronoi)].Faces));
                double postN = Median(cleanIds.Select(id => (double)cleanData[(id, PruningMethod.RawVoronoi)].Nodes));
                double preDrift = rPreIds.Length > 0 ? 100.0 * Median(rPreIds.Select(id => Math.Abs(preRawIso2[id].Branches - preRawIso1[id].Branches) / (double)Math.Max(1, preRawIso1[id].Branches))) : 0;
                double postDrift = rPreIds.Length > 0 ? 100.0 * Median(rPreIds.Select(id => Math.Abs(iso2Data[(id, PruningMethod.RawVoronoi)].Branches - iso1Data[(id, PruningMethod.RawVoronoi)].Branches) / (double)Math.Max(1, iso1Data[(id, PruningMethod.RawVoronoi)].Branches))) : 0;
                sb.AppendLine($"- Clean `RawPre` median (`{preN:F0}`N, `{preF:F0}`F, `{preB:F0}`B) -> post `BaseCollapse` `RawBase` median (`{postN:F0}`N, `{postF:F0}`F, `{postB:F0}`B); `iso2x` branch drift drops `{preDrift:F1}% -> {postDrift:F1}%`.");
                sb.AppendLine();
            }

            sb.AppendLine("## All-Methods Thingi10K Benchmark Table (Unconditional Across All Models, 1% Noise)");
            sb.AppendLine();
            sb.AppendLine("| Method | Clean `N/F/B/L` (med) | Noisy `SpurB` (med/p90) | `SpurB` Pool vs `Len2x` | Noisy `Cov%` / `Gap` | Noisy `Chmf%` / `2SHaus%` | `Iso2x B%` (med/p90) | `Iso2x Chmf%` / `2SHaus%` | `Sheets (S/L)` / `Curve/Chord` | Rule `ms` (med/p90) |");
            sb.AppendLine("|---|---|---|---|---|---|---|---|---|---|");

            long sumLen2SpurB = 0;
            foreach (string id in cleanIds) {
                if (noisyData.ContainsKey((id, PruningMethod.LengthPrune2x)) && cleanData.ContainsKey((id, PruningMethod.LengthPrune2x)))
                    sumLen2SpurB += Math.Max(0, noisyData[(id, PruningMethod.LengthPrune2x)].Branches - cleanData[(id, PruningMethod.LengthPrune2x)].Branches);
            }

            foreach (var method in AllMethods) {
                var cRows = cleanIds.Where(id => cleanData.ContainsKey((id, method))).Select(id => cleanData[(id, method)]).ToList();
                var nIds = cleanIds.Where(id => noisyData.ContainsKey((id, method)) && cleanData.ContainsKey((id, method))).ToList();
                var rIds = cleanIds.Where(id => iso1Data.ContainsKey((id, method)) && iso2Data.ContainsKey((id, method))).ToList();
                if (cRows.Count == 0) continue;

                double medN = Median(cRows.Select(x => (double)x.Nodes));
                double medF = Median(cRows.Select(x => (double)x.Faces));
                double medB = Median(cRows.Select(x => (double)x.Branches));
                double medL = Median(cRows.Select(x => (double)x.Leaves));
                double medSmS = Median(cRows.Select(x => (double)x.SmallSheets));
                double medLgS = Median(cRows.Select(x => (double)x.LargeSheets));
                double medCv = Median(cRows.Select(x => (double)x.CurveBranches));
                double medRc = Median(cRows.Select(x => (double)x.RimChords));

                var nSpurBs = nIds.Select(id => (double)Math.Max(0, noisyData[(id, method)].Branches - cleanData[(id, method)].Branches)).ToList();
                long sumCurSpurB = nIds.Sum(id => (long)Math.Max(0, noisyData[(id, method)].Branches - cleanData[(id, method)].Branches));
                double poolRedB = sumLen2SpurB > 0 ? 100.0 * (1.0 - (double)sumCurSpurB / sumLen2SpurB) : 0.0;

                double nCov = nIds.Count > 0 ? 100.0 * Median(nIds.Select(id => noisyData[(id, method)].CovFrac)) : 0;
                double nGap = nIds.Count > 0 ? Median(nIds.Select(id => noisyData[(id, method)].MaxGapDiag)) : 0;
                double nChmf = nIds.Count > 0 ? 100.0 * Median(nIds.Select(id => noisyData[(id, method)].ChamferDiag)) : 0;
                double nHaus = nIds.Count > 0 ? 100.0 * Median(nIds.Select(id => noisyData[(id, method)].TwoSidedHausDiag)) : 0;

                var rDrifts = rIds.Select(id => 100.0 * Math.Abs(iso2Data[(id, method)].Branches - iso1Data[(id, method)].Branches) / (double)Math.Max(1, iso1Data[(id, method)].Branches)).ToList();
                double rChmf = rIds.Count > 0 ? 100.0 * Median(rIds.Select(id => iso2Data[(id, method)].ChamferDiag)) : 0;
                double rHaus = rIds.Count > 0 ? 100.0 * Median(rIds.Select(id => iso2Data[(id, method)].TwoSidedHausDiag)) : 0;

                sb.AppendLine(
                    $"| `{method}` | `{medN:F0}/{medF:F0}/{medB:F0}/{medL:F0}` | `{Median(nSpurBs):F1}/{Pct(nSpurBs, 0.9):F0}` | `{poolRedB:F1}%` | `{nCov:F2}%` / `{nGap:F4}` | `{nChmf:F2}%` / `{nHaus:F2}%` | `{Median(rDrifts):F1}%/{Pct(rDrifts, 0.9):F1}%` | `{rChmf:F2}%` / `{rHaus:F2}%` | `{medSmS:F0}/{medLgS:F0}` / `{medCv:F0}/{medRc:F0}` | `{Median(cRows.Select(x => x.RuleMs)):F1}/{Pct(cRows.Select(x => x.RuleMs), 0.9):F1}` |");
            }
            sb.AppendLine();

            sb.AppendLine("## Betti Homology Preservation Across Clean, 1%-Noisy, and Remeshed Variants");
            sb.AppendLine();
            sb.AppendLine("| Method | Clean vs Raw `Brk%` | Clean vs Solid `Brk%` | Noisy vs Raw `Brk%` | Noisy vs Solid `Brk%` | Iso1x vs Raw `Brk%` | Iso1x vs Solid `Brk%` | Iso2x vs Raw `Brk%` | Iso2x vs Solid `Brk%` |");
            sb.AppendLine("|---|---|---|---|---|---|---|---|---|");
            string PctStr(int count, int total) => total > 0 ? $"{100.0 * count / total:F1}%" : "n/a";
            foreach (var method in AllMethods) {
                int cRaw = 0, cSol = 0, cTot = 0;
                int nRaw = 0, nSol = 0, nTot = 0;
                int i1Raw = 0, i1Sol = 0, i1Tot = 0;
                int i2Raw = 0, i2Sol = 0, i2Tot = 0;
                foreach (string id in cleanIds) {
                    var sol = solidBettiMap[id];
                    if (cleanData.TryGetValue((id, method), out var cm) && rawVariantBetti.TryGetValue((id, "clean"), out var rb)) {
                        cTot++;
                        if (cm.Betti0 != rb.B0 || cm.Betti1 != rb.B1 || cm.Betti2 != rb.B2) cRaw++;
                        if (cm.Betti0 != sol.B0 || cm.Betti1 != sol.B1 || cm.Betti2 != sol.B2) cSol++;
                    }
                    if (noisyData.TryGetValue((id, method), out var nm) && rawVariantBetti.TryGetValue((id, "noisy"), out var nrb)) {
                        nTot++;
                        if (nm.Betti0 != nrb.B0 || nm.Betti1 != nrb.B1 || nm.Betti2 != nrb.B2) nRaw++;
                        if (nm.Betti0 != sol.B0 || nm.Betti1 != sol.B1 || nm.Betti2 != sol.B2) nSol++;
                    }
                    if (iso1Data.TryGetValue((id, method), out var i1m) && rawVariantBetti.TryGetValue((id, "iso1x"), out var i1rb)) {
                        i1Tot++;
                        if (i1m.Betti0 != i1rb.B0 || i1m.Betti1 != i1rb.B1 || i1m.Betti2 != i1rb.B2) i1Raw++;
                        if (i1m.Betti0 != sol.B0 || i1m.Betti1 != sol.B1 || i1m.Betti2 != sol.B2) i1Sol++;
                    }
                    if (iso2Data.TryGetValue((id, method), out var i2m) && rawVariantBetti.TryGetValue((id, "iso2x"), out var i2rb)) {
                        i2Tot++;
                        if (i2m.Betti0 != i2rb.B0 || i2m.Betti1 != i2rb.B1 || i2m.Betti2 != i2rb.B2) i2Raw++;
                        if (i2m.Betti0 != sol.B0 || i2m.Betti1 != sol.B1 || i2m.Betti2 != sol.B2) i2Sol++;
                    }
                }
                if (cTot == 0) continue;
                sb.AppendLine($"| `{method}` | `{PctStr(cRaw, cTot)}` | `{PctStr(cSol, cTot)}` | `{PctStr(nRaw, nTot)}` | `{PctStr(nSol, nTot)}` | `{PctStr(i1Raw, i1Tot)}` | `{PctStr(i1Sol, i1Tot)}` | `{PctStr(i2Raw, i2Tot)}` | `{PctStr(i2Sol, i2Tot)}` |");
            }
            sb.AppendLine();

            // SphereLuneVolume A/B effect across all evaluated variants.
            int luneTotalVariants = 0, luneAnyDiff = 0, luneBranchDiff = 0, maxNodeDelta = 0, maxBranchDelta = 0;
            double maxGapDelta = 0.0;
            foreach (var (dict, vName) in new[] { (cleanData, "clean"), (noisyData, "noisy"), (iso1Data, "iso1x"), (iso2Data, "iso2x") }) {
                foreach (string id in cleanIds) {
                    if (!dict.TryGetValue((id, PruningMethod.CarriedFlowExcl), out var sRow) ||
                        !dict.TryGetValue((id, PruningMethod.CarriedFlowExclLegacyLune), out var lRow))
                        continue;
                    luneTotalVariants++;
                    int dn = Math.Abs(sRow.Nodes - lRow.Nodes);
                    int db = Math.Abs(sRow.Branches - lRow.Branches);
                    double dg = Math.Abs(sRow.MaxGapDiag - lRow.MaxGapDiag);
                    if (dn > 0 || sRow.Edges != lRow.Edges || sRow.Faces != lRow.Faces || db > 0 || dg > 1e-12)
                        luneAnyDiff++;
                    if (db > 0) luneBranchDiff++;
                    if (dn > maxNodeDelta) maxNodeDelta = dn;
                    if (db > maxBranchDelta) maxBranchDelta = db;
                    if (dg > maxGapDelta) maxGapDelta = dg;
                }
            }
            sb.AppendLine("## `SphereLuneVolume` Cancellation Fix Quantification (`CarriedFlowExcl` vs. `CarriedFlowExclLegacyLune`)");
            sb.AppendLine();
            sb.AppendLine($"- Evaluated pairs across all Thingi10K variants (`clean`, `1% noisy`, `iso1x`, `iso2x`): `{luneTotalVariants}`.");
            sb.AppendLine($"- Pairs with ANY metric difference: `{luneAnyDiff}/{luneTotalVariants}` (`{luneBranchDiff}` with branch-count delta); `max|dNodes| = {maxNodeDelta}`, `max|dBranches| = {maxBranchDelta}`, `max|dGap/Diag| = {maxGapDelta:E3}`.");
            sb.AppendLine();
            if (useShrinkingBall) {
                sb.Append(ShrinkingBallRunner.BuildAdditionalReportSections(
                    cleanIds, cleanData, noisyData, iso1Data, iso2Data, rawVariantBetti, solidBettiMap,
                    extractTimes, wallTimes, lambda1TotalTimes, flowTotalTimes));
            }
            return sb.ToString();
        }

        internal static double Pct(IEnumerable<double> seq, double q)
        {
            var s = seq.OrderBy(x => x).ToList();
            if (s.Count == 0) return 0.0;
            int idx = Math.Min(s.Count - 1, Math.Max(0, (int)Math.Round(q * (s.Count - 1))));
            return s[idx];
        }

        internal static double Median(IEnumerable<double> seq)
        {
            var s = seq.OrderBy(x => x).ToList();
            if (s.Count == 0) return 0.0;
            return s.Count % 2 == 1 ? s[s.Count / 2] : 0.5 * (s[s.Count / 2 - 1] + s[s.Count / 2]);
        }

        internal static DMesh3 LoadStl(string file)
        {
            var builder = new DMesh3Builder();
            IOReadResult rr = StandardMeshReader.ReadFile(file, ReadOptions.Defaults, builder);
            if (rr.code != IOCode.Ok || builder.Meshes.Count == 0)
                return null;
            DMesh3 m = builder.Meshes[0];
            for (int i = 1; i < builder.Meshes.Count; ++i)
                MeshEditor.Append(m, builder.Meshes[i]);
            return m;
        }

        internal static double ComputeSurfaceArea(DMesh3 m)
        {
            double sum = 0.0;
            foreach (int tid in m.TriangleIndices()) {
                double a = m.GetTriArea(tid);
                if (a > 0.0 && double.IsFinite(a))
                    sum += a;
            }
            return sum;
        }

        internal static DMesh3 RemeshOnce(DMesh3 startMesh, IProjectionTarget projectTarget, double targetEdge, int passes, bool preserveFeatures, out bool timedOut)
        {
            var m = new DMesh3(startMesh);
            var r = new Remesher(m);
            r.SmoothSpeedT = 0.5;
            r.SetProjectionTarget(projectTarget);
            if (preserveFeatures)
                MeshConstraintUtil.PreserveBoundaryAndFeatures(r, 30);
            r.ApplySafePreset();
            r.SetTargetEdgeLength(targetEdge);
            var sw = Stopwatch.StartNew();
            timedOut = false;
            for (int pass = 0; pass < passes; ++pass) {
                r.BasicRemeshPass();
                if (sw.Elapsed.TotalSeconds > 20.0) {
                    timedOut = true;
                    break;
                }
            }
            return m;
        }

        internal static DMesh3 ScaleMeshExact2k(DMesh3 input, int k)
        {
            var copy = new DMesh3(input);
            foreach (int vid in copy.VertexIndices()) {
                Vector3d p = copy.GetVertex(vid);
                copy.SetVertex(vid, new Vector3d(Math.ScaleB(p.x, k), Math.ScaleB(p.y, k), Math.ScaleB(p.z, k)));
            }
            return copy;
        }

        internal static DMesh3 TransformMesh(DMesh3 input, double scale, Matrix3d rot, Vector3d trans)
        {
            var copy = new DMesh3(input);
            foreach (int vid in copy.VertexIndices()) {
                Vector3d p = copy.GetVertex(vid);
                copy.SetVertex(vid, scale * (rot * p) + trans);
            }
            return copy;
        }

        internal static DMesh3 PermuteMesh(DMesh3 input, int seed)
        {
            var rng = new Random(seed);
            int[] vids = input.VertexIndices().ToArray();
            for (int i = vids.Length - 1; i > 0; --i) {
                int j = rng.Next(i + 1);
                (vids[i], vids[j]) = (vids[j], vids[i]);
            }
            var oldToNew = new Dictionary<int, int>(vids.Length);
            var outMesh = new DMesh3(MeshComponents.None);
            foreach (int vid in vids)
                oldToNew[vid] = outMesh.AppendVertex(input.GetVertex(vid));

            int[] tids = input.TriangleIndices().ToArray();
            for (int i = tids.Length - 1; i > 0; --i) {
                int j = rng.Next(i + 1);
                (tids[i], tids[j]) = (tids[j], tids[i]);
            }
            foreach (int tid in tids) {
                Index3i tri = input.GetTriangle(tid);
                outMesh.AppendTriangle(oldToNew[tri.a], oldToNew[tri.b], oldToNew[tri.c]);
            }
            return outMesh;
        }

        internal static ulong FnvHash(string s)
        {
            ulong h = 14695981039346656037UL;
            foreach (char c in s) {
                h ^= c;
                h *= 1099511628211UL;
            }
            return h;
        }
    }
}
