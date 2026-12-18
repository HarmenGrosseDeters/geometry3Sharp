// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Globalization;
using System.Linq;
using System.Text;
using g3;

namespace MedialAxisPruningSpike
{
    internal static partial class ShrinkingBallRunner
    {
        public static int RunSelfTests()
        {
            Console.WriteLine("=== ROUND 4 SHRINKING-BALL SELF-TEST (INVARIANCES, PARALLELISM, REUSE, GUARD, TOPOLOGY) ===");
            var canaries = ProceduralCanaries.BuildAll();
            var sbExtractor = new ShrinkingBallMedialExtractor();
            var runner = new MedialPruningRunner();
            int failures = 0;

            void Fail(string msg) { Console.WriteLine($"FAIL: {msg}"); failures++; }

            // 1. Finite outputs, parallel==serial bit-identity, solid/medial Betti, reuse parity, structural & thin-wall checks.
            foreach (var c in canaries) {
                var extReused = sbExtractor.Extract(c.Mesh);
                var freshExt = new ShrinkingBallMedialExtractor().Extract(c.Mesh);
                var serialExt = new ShrinkingBallMedialExtractor { ForceSerial = true }.Extract(c.Mesh);

                var raw = runner.EvaluateRule(extReused, PruningMethod.RawVoronoi, c.Delta);
                var flowTet = runner.EvaluateRule(extReused, PruningMethod.CarriedFlowTet, c.Delta);
                var flowExcl = runner.EvaluateRule(extReused, PruningMethod.CarriedFlowExcl, c.Delta);
                var flowG = runner.EvaluateRule(extReused, PruningMethod.CarriedFlowGuarded, c.Delta);
                var flowGFresh = new MedialPruningRunner().EvaluateRule(freshExt, PruningMethod.CarriedFlowGuarded, c.Delta);
                var flowGSerial = new MedialPruningRunner().EvaluateRule(serialExt, PruningMethod.CarriedFlowGuarded, c.Delta);
                var flowExclFresh = new MedialPruningRunner().EvaluateRule(freshExt, PruningMethod.CarriedFlowExcl, c.Delta);
                var flowExclSerial = new MedialPruningRunner().EvaluateRule(serialExt, PruningMethod.CarriedFlowExcl, c.Delta);

                if (extReused.Nodes.Count == 0) Fail($"{c.Name}: zero consolidated medial nodes");
                if (flowExcl.NormalizedChecksum != flowExclFresh.NormalizedChecksum)
                    Fail($"{c.Name}: CarriedFlowExcl reused differs from fresh ({flowExcl.NormalizedChecksum:X} != {flowExclFresh.NormalizedChecksum:X})");
                if (flowExcl.NormalizedChecksum != flowExclSerial.NormalizedChecksum)
                    Fail($"{c.Name}: CarriedFlowExcl parallel differs from ForceSerial ({flowExcl.NormalizedChecksum:X} != {flowExclSerial.NormalizedChecksum:X})");
                if (flowG.NormalizedChecksum != flowGFresh.NormalizedChecksum)
                    Fail($"{c.Name}: CarriedFlowGuarded reused differs from fresh ({flowG.NormalizedChecksum:X} != {flowGFresh.NormalizedChecksum:X})");
                if (flowG.NormalizedChecksum != flowGSerial.NormalizedChecksum)
                    Fail($"{c.Name}: CarriedFlowGuarded parallel differs from ForceSerial ({flowG.NormalizedChecksum:X} != {flowGSerial.NormalizedChecksum:X})");

                if (extReused.InputSolidBetti0 != c.ExpectedBetti0 || extReused.InputSolidBetti1 != c.ExpectedBetti1 || extReused.InputSolidBetti2 != 0)
                    Fail($"{c.Name}: input solid Betti mismatch ({extReused.InputSolidBetti0},{extReused.InputSolidBetti1},{extReused.InputSolidBetti2}) != ({c.ExpectedBetti0},{c.ExpectedBetti1},0)");

                if (flowTet.Betti0 != raw.Betti0 || flowTet.Betti1 != raw.Betti1 || flowTet.Betti2 != raw.Betti2)
                    Fail($"{c.Name}: CarriedFlowTet changed Betti ({raw.Betti0},{raw.Betti1},{raw.Betti2}) -> ({flowTet.Betti0},{flowTet.Betti1},{flowTet.Betti2})");
                if (flowExcl.Betti0 != raw.Betti0 || flowExcl.Betti1 != raw.Betti1 || flowExcl.Betti2 != raw.Betti2)
                    Fail($"{c.Name}: CarriedFlowExcl changed Betti ({raw.Betti0},{raw.Betti1},{raw.Betti2}) -> ({flowExcl.Betti0},{flowExcl.Betti1},{flowExcl.Betti2})");
                if (flowG.Betti0 != raw.Betti0 || flowG.Betti1 != raw.Betti1 || flowG.Betti2 != raw.Betti2)
                    Fail($"{c.Name}: CarriedFlowGuarded changed Betti ({raw.Betti0},{raw.Betti1},{raw.Betti2}) -> ({flowG.Betti0},{flowG.Betti1},{flowG.Betti2})");
                if (raw.Betti0 != c.ExpectedBetti0 || raw.Betti1 != c.ExpectedBetti1 || raw.Betti2 != 0)
                    Fail($"{c.Name}: Raw SB Betti mismatch ({raw.Betti0},{raw.Betti1},{raw.Betti2}) != ({c.ExpectedBetti0},{c.ExpectedBetti1},0)");

                if (c.IsKnownGainStructural && (raw.Branches != c.ExpectedBranches || flowExcl.Branches != c.ExpectedBranches || flowG.Branches != c.ExpectedBranches))
                    Fail($"{c.Name}: clean structural branch mismatch (raw={raw.Branches}, excl={flowExcl.Branches}, guard={flowG.Branches}, expected={c.ExpectedBranches})");
                if (c.Name == "canary_unit_box_dense" && (flowG.SheetCount < 1 || flowG.Branches != 1))
                    Fail($"{c.Name}: sheet collapsed or split (sheets={flowG.SheetCount}, branches={flowG.Branches})");
                if (c.IsThinWallCanary) {
                    if (flowG.CoveredSurfaceFraction < 0.95 || flowG.Branches != 1 || flowG.Betti0 != 1 || flowG.Betti1 != 0 || flowG.Betti2 != 0)
                        Fail($"{c.Name}: CarriedFlowGuarded failed thin-wall preservation (cov={flowG.CoveredSurfaceFraction:F4}, B={flowG.Branches}, Betti=({flowG.Betti0},{flowG.Betti1},{flowG.Betti2}))");
                    if (!(flowExcl.CoveredSurfaceFraction < 0.50 || flowExcl.Branches > 5))
                        Fail($"{c.Name}: unguarded CarriedFlowExcl did not exhibit thin-wall collapse (cov={flowExcl.CoveredSurfaceFraction:F4}, B={flowExcl.Branches})");
                }

                bool anyPosRadius = false;
                foreach (var nd in flowG.SurvivingNodes) {
                    if (double.IsNaN(nd.Center.Length) || double.IsInfinity(nd.Center.Length) || nd.Radius < 0 || double.IsNaN(nd.Radius) || double.IsInfinity(nd.Radius)) {
                        Fail($"{c.Name}: non-finite node {nd.Id}");
                        break;
                    }
                    if (nd.Radius > 0) anyPosRadius = true;
                }
                if (!anyPosRadius) Fail($"{c.Name}: no positive-radius surviving node");

                if (extReused.PartitionedFootprintArea < extReused.TotalSurfaceArea * 0.99 || extReused.PartitionedFootprintArea > extReused.TotalSurfaceArea * 1.001)
                    Fail($"{c.Name}: bad footprint partition {extReused.PartitionedFootprintArea:G6} vs {extReused.TotalSurfaceArea:G6}");

                Console.WriteLine($"  [SB canary] {c.Name,-31} pre=({extReused.RawPreNodes,4}N,{extReused.RawPreFaces,4}F,{extReused.RawPreBranches,2}B) -> excl=({flowExcl.Nodes,3}N,{flowExcl.Branches,2}B,cov={100 * flowExcl.CoveredSurfaceFraction,5:F1}%) -> guard=({flowG.Nodes,3}N,{flowG.Branches,2}B,cov={100 * flowG.CoveredSurfaceFraction,5:F1}%) Betti=({flowG.Betti0},{flowG.Betti1},{flowG.Betti2})");
            }

            // 2. 2^k scaling bit-identity across k in {-20, -10, 0, +10, +20} for BOTH CarriedFlowExcl and CarriedFlowGuarded.
            string[] invTargets = { "canary_clean_tube", "canary_torus_handle", "canary_y_junction_tube", "canary_thin_walled_shell", "z3_cex_length_spike_vs_stub" };
            foreach (string targetName in invTargets) {
                ProceduralCanary baseC = canaries.First(x => x.Name == targetName);
                long? baseExcl = null, baseGuard = null;
                bool ok2k = true;
                foreach (int k in new[] { -20, -10, 0, 10, 20 }) {
                    DMesh3 scaled = Program.ScaleMeshExact2k(baseC.Mesh, k);
                    double scaledDelta = Math.ScaleB(baseC.Delta, k);
                    var sb = new ShrinkingBallMedialExtractor();
                    var ext = sb.Extract(scaled);
                    var resE = new MedialPruningRunner().EvaluateRule(ext, PruningMethod.CarriedFlowExcl, scaledDelta);
                    var resG = new MedialPruningRunner().EvaluateRule(ext, PruningMethod.CarriedFlowGuarded, scaledDelta);
                    if (baseExcl == null) {
                        baseExcl = resE.NormalizedChecksum;
                        baseGuard = resG.NormalizedChecksum;
                    } else {
                        if (resE.NormalizedChecksum != baseExcl.Value) {
                            ok2k = false;
                            Fail($"{targetName}: CarriedFlowExcl 2^{k} scaling broke bit-identity ({resE.NormalizedChecksum:X} != {baseExcl.Value:X})");
                        }
                        if (resG.NormalizedChecksum != baseGuard.Value) {
                            ok2k = false;
                            Fail($"{targetName}: CarriedFlowGuarded 2^{k} scaling broke bit-identity ({resG.NormalizedChecksum:X} != {baseGuard.Value:X})");
                        }
                    }
                }
                Console.WriteLine($"  [2^k bit-identity] {targetName,-32} guard={baseGuard.Value:X16} excl={baseExcl.Value:X16} {(ok2k ? "PASS" : "FAIL")}");
            }

            // 3. Input permutation, 1% noise & correlated scan_wave determinism.
            foreach (string targetName in invTargets) {
                ProceduralCanary baseC = canaries.First(x => x.Name == targetName);
                DMesh3 permuted = Program.PermuteMesh(baseC.Mesh, seed: 20261215);
                var ext1 = new ShrinkingBallMedialExtractor().Extract(baseC.Mesh);
                var ext2 = new ShrinkingBallMedialExtractor().Extract(permuted);
                var resE1 = new MedialPruningRunner().EvaluateRule(ext1, PruningMethod.CarriedFlowExcl, baseC.Delta);
                var resE2 = new MedialPruningRunner().EvaluateRule(ext2, PruningMethod.CarriedFlowExcl, baseC.Delta);
                var resG1 = new MedialPruningRunner().EvaluateRule(ext1, PruningMethod.CarriedFlowGuarded, baseC.Delta);
                var resG2 = new MedialPruningRunner().EvaluateRule(ext2, PruningMethod.CarriedFlowGuarded, baseC.Delta);
                bool okPerm = resE1.NormalizedChecksum == resE2.NormalizedChecksum && resG1.NormalizedChecksum == resG2.NormalizedChecksum;
                if (!okPerm)
                    Fail($"{targetName}: permutation changed checksum (G:{resG1.NormalizedChecksum:X}!={resG2.NormalizedChecksum:X}, E:{resE1.NormalizedChecksum:X}!={resE2.NormalizedChecksum:X})");
                Console.WriteLine($"  [perm determinism] {targetName,-32} guard={resG1.NormalizedChecksum:X16} {(okPerm ? "PASS" : "FAIL")}");
            }

            {
                ProceduralCanary yc = canaries.First(x => x.Name == "canary_y_junction_tube");
                DMesh3 nA = ProceduralCanaries.AddDeterministicSurfaceNoise(yc.Mesh, yc.Delta, Program.FnvHash(yc.Name));
                DMesh3 nB = ProceduralCanaries.AddDeterministicSurfaceNoise(yc.Mesh, yc.Delta, Program.FnvHash(yc.Name));
                var rA = new MedialPruningRunner().EvaluateRule(new ShrinkingBallMedialExtractor().Extract(nA), PruningMethod.CarriedFlowGuarded, yc.Delta);
                var rB = new MedialPruningRunner().EvaluateRule(new ShrinkingBallMedialExtractor().Extract(nB), PruningMethod.CarriedFlowGuarded, yc.Delta);
                bool okNoise = rA.NormalizedChecksum == rB.NormalizedChecksum && rA.Branches == rB.Branches;
                if (!okNoise)
                    Fail($"canary_y_junction_tube 1% noisy determinism failed ({rA.NormalizedChecksum:X} != {rB.NormalizedChecksum:X})");

                DMesh3 wA = ProceduralCanaries.AddCorrelatedScanUndulation(yc.Mesh, yc.Delta, Program.FnvHash(yc.Name) ^ 0x9E3779B97F4A7C15UL);
                DMesh3 wB = ProceduralCanaries.AddCorrelatedScanUndulation(yc.Mesh, yc.Delta, Program.FnvHash(yc.Name) ^ 0x9E3779B97F4A7C15UL);
                var rwA = new MedialPruningRunner().EvaluateRule(new ShrinkingBallMedialExtractor().Extract(wA), PruningMethod.CarriedFlowGuarded, yc.Delta);
                var rwB = new MedialPruningRunner().EvaluateRule(new ShrinkingBallMedialExtractor().Extract(wB), PruningMethod.CarriedFlowGuarded, yc.Delta);
                bool okWave = rwA.NormalizedChecksum == rwB.NormalizedChecksum && rwA.Branches == rwB.Branches;
                if (!okWave)
                    Fail($"canary_y_junction_tube scan_wave determinism failed ({rwA.NormalizedChecksum:X} != {rwB.NormalizedChecksum:X})");
                Console.WriteLine($"  [noise & wave det] canary_y_junction_tube         noisy={rA.NormalizedChecksum:X16} wave={rwA.NormalizedChecksum:X16} {(okNoise && okWave ? "PASS" : "FAIL")}");
            }

            // 4. Inward-oriented solid parity test (negative signed volume tube matches outward clean tube).
            {
                ProceduralCanary cleanTube = canaries.First(x => x.Name == "canary_clean_tube");
                ProceduralCanary invTube = ProceduralCanaries.BuildInvertedTubeCanary();
                var cleanExt = new ShrinkingBallMedialExtractor().Extract(cleanTube.Mesh);
                var invExt = new ShrinkingBallMedialExtractor().Extract(invTube.Mesh);
                var cleanRes = new MedialPruningRunner().EvaluateRule(cleanExt, PruningMethod.CarriedFlowGuarded, cleanTube.Delta);
                var invRes = new MedialPruningRunner().EvaluateRule(invExt, PruningMethod.CarriedFlowGuarded, invTube.Delta);
                var drift = MedialPruningRunner.ComputeMedialDriftMetrics(
                    cleanRes.SurvivingNodes.Select(nd => nd.Center).ToList(),
                    invRes.SurvivingNodes.Select(nd => nd.Center).ToList(),
                    cleanTube.Mesh.CachedBounds.DiagonalLength);
                bool covMatch = Math.Abs(invRes.CoveredSurfaceFraction - cleanRes.CoveredSurfaceFraction) <= 1e-12;
                bool invOk = invExt.Nodes.Count > 0 && invRes.Betti0 == 1 && invRes.Betti1 == 0 && invRes.Betti2 == 0
                    && invRes.Branches == 1 && covMatch && drift.TwoSidedHausdorffOverDiag <= 1e-6;
                if (!invOk)
                    Fail($"Inward-oriented tube parity failed (N={invExt.Nodes.Count} vs {cleanExt.Nodes.Count}, B={invRes.Branches}, cov={invRes.CoveredSurfaceFraction:F6} vs {cleanRes.CoveredSurfaceFraction:F6}, chkEq={invRes.NormalizedChecksum == cleanRes.NormalizedChecksum}, 2SHaus={100 * drift.TwoSidedHausdorffOverDiag:F4}%)");
                Console.WriteLine($"  [inward orient]    mutant_inverted_tube           N={invExt.Nodes.Count} B={invRes.Branches} Cov={100 * invRes.CoveredSurfaceFraction:F1}% chkEq={invRes.NormalizedChecksum == cleanRes.NormalizedChecksum} 2SHaus={100 * drift.TwoSidedHausdorffOverDiag:F3}% {(invOk ? "PASS" : "FAIL")}");
            }

            // 5. Full Similarity.All() (all 8 frames) invariance on structural + thin-wall canaries (and tie-sensitive note per F4).
            var frames = Program.GetSimilarityAllFrames();
            foreach (string targetName in new[] { "canary_clean_tube", "canary_torus_handle", "canary_y_junction_tube", "canary_thin_walled_shell", "z3_exact_tie_4x1_stub" }) {
                ProceduralCanary c = canaries.First(x => x.Name == targetName);
                var refExt = new ShrinkingBallMedialExtractor().Extract(c.Mesh);
                var refRes = new MedialPruningRunner().EvaluateRule(refExt, PruningMethod.CarriedFlowGuarded, c.Delta);
                var refPts = refRes.SurvivingNodes.Select(nd => nd.Center).ToList();
                double diag = c.Mesh.CachedBounds.DiagonalLength;
                bool isTieStub = targetName == "z3_exact_tie_4x1_stub";

                Console.WriteLine($"  [Similarity.All()] {c.Name} (refBranches={refRes.Branches}, expected={c.ExpectedBranches}):");
                foreach (var f in frames) {
                    DMesh3 tm = f.IsPow2 && f.Pow2K != 0
                        ? Program.ScaleMeshExact2k(c.Mesh, f.Pow2K)
                        : Program.TransformMesh(c.Mesh, f.Scale, f.Rot, f.Trans);
                    double sDelta = f.IsPow2 && f.Pow2K != 0 ? Math.ScaleB(c.Delta, f.Pow2K) : f.Scale * c.Delta;
                    var ext = new ShrinkingBallMedialExtractor().Extract(tm);
                    var res = new MedialPruningRunner().EvaluateRule(ext, PruningMethod.CarriedFlowGuarded, sDelta);

                    Matrix3d invRot = f.Rot.Transpose();
                    var backPts = res.SurvivingNodes.Select(nd =>
                        f.IsPow2 && f.Pow2K != 0
                            ? new Vector3d(Math.ScaleB(nd.Center.x, -f.Pow2K), Math.ScaleB(nd.Center.y, -f.Pow2K), Math.ScaleB(nd.Center.z, -f.Pow2K))
                            : invRot * ((nd.Center - f.Trans) / f.Scale)
                    ).ToList();
                    var drift = MedialPruningRunner.ComputeMedialDriftMetrics(refPts, backPts, diag);

                    bool bettiOk = res.Betti0 == c.ExpectedBetti0 && res.Betti1 == c.ExpectedBetti1 && res.Betti2 == 0;
                    bool pow2BitOk = !f.IsPow2 || res.NormalizedChecksum == refRes.NormalizedChecksum;
                    bool countOk = isTieStub || res.Branches == c.ExpectedBranches;
                    bool covOk = !c.IsThinWallCanary || res.CoveredSurfaceFraction >= 0.95;
                    bool geomOk = isTieStub ? drift.SymChamferOverDiag <= 0.03 : (drift.SymChamferOverDiag <= 0.015 && drift.TwoSidedHausdorffOverDiag <= 0.035);
                    bool ok = bettiOk && pow2BitOk && countOk && covOk && geomOk;
                    if (!ok)
                        Fail($"{c.Name} [{f.Name}]: branches={res.Branches} (exp={c.ExpectedBranches}), cov={res.CoveredSurfaceFraction:F3}, Betti=({res.Betti0},{res.Betti1},{res.Betti2}), pow2BitOk={pow2BitOk}, Chmf={100 * drift.SymChamferOverDiag:F2}%, 2S-Haus={100 * drift.TwoSidedHausdorffOverDiag:F2}%");
                    Console.WriteLine($"    {f.Name,-25} B={res.Branches,2} L={res.Leaves,2} Cov={100 * res.CoveredSurfaceFraction,5:F1}% Betti=({res.Betti0},{res.Betti1},{res.Betti2}) Chmf={100 * drift.SymChamferOverDiag,5:F2}% 2S-Haus={100 * drift.TwoSidedHausdorffOverDiag,5:F2}% {(isTieStub && res.Branches != refRes.Branches ? "TIE-SENSITIVE PASS" : (ok ? "PASS" : "FAIL"))}");
                }
            }

            Console.WriteLine($"Round 4 self-test result: {(failures == 0 ? "ALL PASSED" : $"{failures} FAILED")}\n");
            return failures == 0 ? 0 : 1;
        }

        public static int RunMutants()
        {
            Console.WriteLine("=== ROUND 4 HAND MUTANT VERIFICATION (10/10 MUTANTS) ===");
            var canaries = ProceduralCanaries.BuildAll();
            int survived = 0;

            // Mutant 1: DeskNoteThresholdDelta
            {
                var c = canaries.First(x => x.Name == "z3_cex_desk_note_3d_tube");
                var ext = new ShrinkingBallMedialExtractor().Extract(c.Mesh);
                var baseRes = new MedialPruningRunner().EvaluateRule(ext, PruningMethod.CarriedFlowExcl, c.Delta);
                var mutRes = new MedialPruningRunner { Mutant = MutantMode.DeskNoteThresholdDelta }.EvaluateRule(ext, PruningMethod.CarriedFlowExcl, c.Delta);
                bool killed = mutRes.Nodes < baseRes.Nodes || mutRes.Faces < baseRes.Faces || mutRes.MaxSurfaceGapOverDiag > baseRes.MaxSurfaceGapOverDiag + 1e-4;
                Console.WriteLine($"  Mutant 1  DeskNoteThresholdDelta      : base=({baseRes.Nodes}N,{baseRes.Faces}F) gap={baseRes.MaxSurfaceGapOverDiag:F4}, mut=({mutRes.Nodes}N,{mutRes.Faces}F) gap={mutRes.MaxSurfaceGapOverDiag:F4} => {(killed ? "KILLED" : "SURVIVED")}");
                if (!killed) survived++;
            }

            // Mutant 2: DisableCycleGuard
            {
                var c = canaries.First(x => x.Name == "canary_torus_handle");
                var ext = new ShrinkingBallMedialExtractor().Extract(c.Mesh);
                var baseRes = new MedialPruningRunner().EvaluateRule(ext, PruningMethod.CarriedFlowExcl, 2.5);
                var mutRes = new MedialPruningRunner { Mutant = MutantMode.DisableCycleGuard }.EvaluateRule(ext, PruningMethod.CarriedFlowExcl, 2.5);
                bool killed = mutRes.Betti1 < baseRes.Betti1;
                Console.WriteLine($"  Mutant 2  DisableCycleGuard           : baseBetti=({baseRes.Betti0},{baseRes.Betti1},{baseRes.Betti2}), mutBetti=({mutRes.Betti0},{mutRes.Betti1},{mutRes.Betti2}) => {(killed ? "KILLED" : "SURVIVED")}");
                if (!killed) survived++;
            }

            // Mutant 3: DisableKirchhoffAccumulation
            {
                var c = canaries.First(x => x.Name == "z3_cex_desk_note_3d_tube");
                var ext = new ShrinkingBallMedialExtractor().Extract(c.Mesh);
                var baseRes = new MedialPruningRunner().EvaluateRule(ext, PruningMethod.CarriedFlowExcl, c.Delta);
                var mutRes = new MedialPruningRunner { Mutant = MutantMode.DisableKirchhoffAccumulation }.EvaluateRule(ext, PruningMethod.CarriedFlowExcl, c.Delta);
                bool killed = mutRes.Nodes != baseRes.Nodes || mutRes.Faces != baseRes.Faces || mutRes.NormalizedChecksum != baseRes.NormalizedChecksum;
                Console.WriteLine($"  Mutant 3  DisableKirchhoffAccum       : base=({baseRes.Nodes}N,{baseRes.Faces}F), mut=({mutRes.Nodes}N,{mutRes.Faces}F) => {(killed ? "KILLED" : "SURVIVED")}");
                if (!killed) survived++;
            }

            // Mutant 4: DisableBallClip
            {
                var c = canaries.First(x => x.Name == "z3_cex_desk_note_3d_tube");
                var ext = new ShrinkingBallMedialExtractor().Extract(c.Mesh);
                var baseRes = new MedialPruningRunner().EvaluateRule(ext, PruningMethod.CarriedFlowExcl, c.Delta);
                var mutRes = new MedialPruningRunner { Mutant = MutantMode.DisableBallClip }.EvaluateRule(ext, PruningMethod.CarriedFlowExcl, c.Delta);
                bool killed = mutRes.Nodes != baseRes.Nodes || mutRes.Faces != baseRes.Faces || mutRes.NormalizedChecksum != baseRes.NormalizedChecksum;
                Console.WriteLine($"  Mutant 4  DisableBallClip             : base=({baseRes.Nodes}N,{baseRes.Faces}F), mut=({mutRes.Nodes}N,{mutRes.Faces}F) => {(killed ? "KILLED" : "SURVIVED")}");
                if (!killed) survived++;
            }

            // Mutant 5: DisableCanonicalSort
            {
                var c = canaries.First(x => x.Name == "canary_y_junction_tube");
                DMesh3 perm = Program.PermuteMesh(c.Mesh, seed: 99);
                var sbA = new ShrinkingBallMedialExtractor { Mutant = ShrinkingBallMutantMode.DisableCanonicalSort };
                var sbB = new ShrinkingBallMedialExtractor { Mutant = ShrinkingBallMutantMode.DisableCanonicalSort };
                var rA = new MedialPruningRunner { Mutant = MutantMode.DisableCanonicalSort };
                var rB = new MedialPruningRunner { Mutant = MutantMode.DisableCanonicalSort };
                var resA = rA.EvaluateRule(sbA.Extract(c.Mesh), PruningMethod.CarriedFlowExcl, c.Delta);
                var resB = rB.EvaluateRule(sbB.Extract(perm), PruningMethod.CarriedFlowExcl, c.Delta);
                bool killed = resA.NormalizedChecksum != resB.NormalizedChecksum;
                Console.WriteLine($"  Mutant 5  DisableCanonicalSort        : clean={resA.NormalizedChecksum:X16}, perm={resB.NormalizedChecksum:X16} => {(killed ? "KILLED" : "SURVIVED")}");
                if (!killed) survived++;
            }

            // Mutant 6: DisableBallConsolidation
            {
                var c = canaries.First(x => x.Name == "canary_y_junction_tube");
                var baseExt = new ShrinkingBallMedialExtractor().Extract(c.Mesh);
                var baseRes = new MedialPruningRunner().EvaluateRule(baseExt, PruningMethod.CarriedFlowExcl, c.Delta);
                var mutExt = new ShrinkingBallMedialExtractor { Mutant = ShrinkingBallMutantMode.DisableBallConsolidation }.Extract(c.Mesh);
                var mutRes = new MedialPruningRunner().EvaluateRule(mutExt, PruningMethod.CarriedFlowExcl, c.Delta);
                bool killed = mutExt.Nodes.Count > baseExt.Nodes.Count && (mutRes.Branches > baseRes.Branches || mutExt.Faces.Count > baseExt.Faces.Count);
                if (!killed) {
                    var box = canaries.First(x => x.Name == "canary_unit_box_dense");
                    baseExt = new ShrinkingBallMedialExtractor().Extract(box.Mesh);
                    mutExt = new ShrinkingBallMedialExtractor { Mutant = ShrinkingBallMutantMode.DisableBallConsolidation }.Extract(box.Mesh);
                    killed = mutExt.Nodes.Count > baseExt.Nodes.Count && mutExt.Faces.Count > baseExt.Faces.Count;
                }
                Console.WriteLine($"  Mutant 6  DisableBallConsolidation    : base=({baseExt.Nodes.Count}N,{baseRes.Branches}B), mut=({mutExt.Nodes.Count}N,{mutRes.Branches}B) => {(killed ? "KILLED" : "SURVIVED")}");
                if (!killed) survived++;
            }

            // Mutant 7: DisableSurfaceCrossingGuard -> killed by thin C-bracket air-slit fixture (Betti1 jumps 0 -> 1+).
            {
                var c = ProceduralCanaries.BuildThinUChannelCanary();
                var baseExt = new ShrinkingBallMedialExtractor().Extract(c.Mesh);
                var baseRes = new MedialPruningRunner().EvaluateRule(baseExt, PruningMethod.RawVoronoi, c.Delta);
                var mutExt = new ShrinkingBallMedialExtractor { Mutant = ShrinkingBallMutantMode.DisableSurfaceCrossingGuard }.Extract(c.Mesh);
                var mutRes = new MedialPruningRunner().EvaluateRule(mutExt, PruningMethod.RawVoronoi, c.Delta);
                bool killed = baseRes.Betti1 == 0 && mutRes.Betti1 > baseRes.Betti1;
                Console.WriteLine($"  Mutant 7  DisableSurfaceCrossingGuard : baseBetti=({baseRes.Betti0},{baseRes.Betti1},{baseRes.Betti2}), mutBetti=({mutRes.Betti0},{mutRes.Betti1},{mutRes.Betti2}) => {(killed ? "KILLED" : "SURVIVED")}");
                if (!killed) survived++;
            }

            // Mutant 8: Disable3SimplexCollapse -> killed by Betti2 > 0 voids on dense/noisy solid without 3-cell collapse.
            {
                var box = canaries.First(x => x.Name == "canary_unit_box_dense");
                DMesh3 probeMesh = ProceduralCanaries.AddDeterministicSurfaceNoise(box.Mesh, box.Delta, Program.FnvHash(box.Name));
                var baseExt = new ShrinkingBallMedialExtractor().Extract(probeMesh);
                var baseRes = new MedialPruningRunner().EvaluateRule(baseExt, PruningMethod.RawVoronoi, box.Delta);
                var mutExt = new ShrinkingBallMedialExtractor { Mutant = ShrinkingBallMutantMode.Disable3SimplexCollapse }.Extract(probeMesh);
                var mutRes = new MedialPruningRunner().EvaluateRule(mutExt, PruningMethod.RawVoronoi, box.Delta);
                if (!(baseRes.Betti2 == 0 && mutRes.Betti2 > 0)) {
                    baseExt = new ShrinkingBallMedialExtractor().Extract(box.Mesh);
                    baseRes = new MedialPruningRunner().EvaluateRule(baseExt, PruningMethod.RawVoronoi, box.Delta);
                    mutExt = new ShrinkingBallMedialExtractor { Mutant = ShrinkingBallMutantMode.Disable3SimplexCollapse }.Extract(box.Mesh);
                    mutRes = new MedialPruningRunner().EvaluateRule(mutExt, PruningMethod.RawVoronoi, box.Delta);
                }
                bool killed = baseRes.Betti2 == 0 && mutRes.Betti2 > 0;
                Console.WriteLine($"  Mutant 8  Disable3SimplexCollapse     : baseBetti=({baseRes.Betti0},{baseRes.Betti1},{baseRes.Betti2}) F={baseExt.Faces.Count}, mutBetti=({mutRes.Betti0},{mutRes.Betti1},{mutRes.Betti2}) F={mutExt.Faces.Count} => {(killed ? "KILLED" : "SURVIVED")}");
                if (!killed) survived++;
            }

            // Mutant 9: DisableCoverageFloorGuard -> killed by canary_thin_walled_shell (CovFrac collapses from >=0.95 to <0.50).
            {
                var c = canaries.First(x => x.Name == "canary_thin_walled_shell");
                var ext = new ShrinkingBallMedialExtractor().Extract(c.Mesh);
                var baseRes = new MedialPruningRunner().EvaluateRule(ext, PruningMethod.CarriedFlowGuarded, c.Delta);
                var mutRes = new MedialPruningRunner { Mutant = MutantMode.DisableCoverageFloorGuard }.EvaluateRule(ext, PruningMethod.CarriedFlowGuarded, c.Delta);
                bool killed = baseRes.CoveredSurfaceFraction >= 0.95 && baseRes.Branches == 1
                    && (mutRes.CoveredSurfaceFraction < 0.50 || mutRes.CoveredSurfaceFraction < baseRes.CoveredSurfaceFraction - 0.20 || mutRes.Branches > 5);
                Console.WriteLine($"  Mutant 9  DisableCoverageFloorGuard   : base=(cov={100 * baseRes.CoveredSurfaceFraction:F1}%,B={baseRes.Branches}), mut=(cov={100 * mutRes.CoveredSurfaceFraction:F1}%,B={mutRes.Branches}) => {(killed ? "KILLED" : "SURVIVED")}");
                if (!killed) survived++;
            }

            // Mutant 10: DisableInwardOrientationFix -> killed by mutant_inverted_tube (extract yields 0 nodes without normMesh flip).
            {
                var c = ProceduralCanaries.BuildInvertedTubeCanary();
                var baseExt = new ShrinkingBallMedialExtractor().Extract(c.Mesh);
                var baseRes = new MedialPruningRunner().EvaluateRule(baseExt, PruningMethod.CarriedFlowGuarded, c.Delta);
                var mutExt = new ShrinkingBallMedialExtractor { Mutant = ShrinkingBallMutantMode.DisableInwardOrientationFix }.Extract(c.Mesh);
                bool killed = baseExt.Nodes.Count > 0 && baseRes.CoveredSurfaceFraction >= 0.95 && mutExt.Nodes.Count == 0;
                Console.WriteLine($"  Mutant 10 DisableInwardOrientationFix : base=(N={baseExt.Nodes.Count},cov={100 * baseRes.CoveredSurfaceFraction:F1}%), mut=(N={mutExt.Nodes.Count}) => {(killed ? "KILLED" : "SURVIVED")}");
                if (!killed) survived++;
            }

            Console.WriteLine($"Round 4 mutant summary: {10 - survived}/10 KILLED\n");
            return survived == 0 ? 0 : 1;
        }

        public static string BuildAdditionalReportSections(
            string[] cleanIds,
            Dictionary<(string id, PruningMethod m), Program.SummaryRow> cleanData,
            Dictionary<(string id, PruningMethod m), Program.SummaryRow> noisyData,
            Dictionary<(string id, PruningMethod m), Program.SummaryRow> iso1Data,
            Dictionary<(string id, PruningMethod m), Program.SummaryRow> iso2Data,
            Dictionary<(string id, string variant), (int B0, int B1, int B2)> rawVariantBetti,
            Dictionary<string, (int B0, int B1, int B2, bool Manifold)> solidBettiMap,
            List<double> extractTimes,
            List<double> wallTimes,
            List<double> lambda1TotalTimes,
            List<double> flowTotalTimes)
        {
            var sb = new StringBuilder();
            var ladder = new[] {
                PruningMethod.RawVoronoi,
                PruningMethod.LengthPrune0_5x,
                PruningMethod.LengthPrune1x,
                PruningMethod.LengthPrune2x,
                PruningMethod.LengthPrune3x,
                PruningMethod.LengthPrune5x,
                PruningMethod.LengthPrune8x
            };

            // 1. Per-model matched-coverage LengthPrune interpolation + sign test + 10,000-resample bootstrap (seed 20261215).
            var pairedIds = new List<string>(cleanIds.Length);
            var flowSpur = new List<double>();
            var len2Spur = new List<double>();
            var lenCovMatchedSpur = new List<double>();
            var lenGapMatchedSpur = new List<double>();
            var flowIso2Drift = new List<double>();
            var rawIso2Drift = new List<double>();
            var lenCovMatchedIso2Drift = new List<double>();

            int covBracketed = 0, covClamped = 0;
            int gapBracketed = 0, gapClamped = 0;
            int covWins = 0, covTies = 0, covLosses = 0;
            int gapWins = 0, gapTies = 0, gapLosses = 0;

            static double SpurB(Program.SummaryRow c, Program.SummaryRow n)
                => Math.Max(0, n.Branches - c.Branches);
            static double IsoDriftPct(Program.SummaryRow i1, Program.SummaryRow i2)
                => 100.0 * Math.Abs(i2.Branches - i1.Branches) / (double)Math.Max(1, i1.Branches);

            foreach (string id in cleanIds) {
                if (!cleanData.TryGetValue((id, PruningMethod.CarriedFlowExcl), out var cfClean) ||
                    !noisyData.TryGetValue((id, PruningMethod.CarriedFlowExcl), out var cfNoisy) ||
                    !cleanData.TryGetValue((id, PruningMethod.LengthPrune2x), out var l2Clean) ||
                    !noisyData.TryGetValue((id, PruningMethod.LengthPrune2x), out var l2Noisy))
                    continue;

                var ladderClean = new Program.SummaryRow[ladder.Length];
                var ladderNoisy = new Program.SummaryRow[ladder.Length];
                bool allOk = true;
                for (int k = 0; k < ladder.Length; ++k) {
                    if (!cleanData.TryGetValue((id, ladder[k]), out ladderClean[k]) ||
                        !noisyData.TryGetValue((id, ladder[k]), out ladderNoisy[k])) {
                        allOk = false;
                        break;
                    }
                }
                if (!allOk) continue;

                pairedIds.Add(id);
                double fSpur = SpurB(cfClean, cfNoisy);
                double l2S = SpurB(l2Clean, l2Noisy);
                flowSpur.Add(fSpur);
                len2Spur.Add(l2S);

                Program.SummaryRow cfIso1 = null, cfIso2 = null, rIso1 = null, rIso2 = null;
                bool hasIso = iso1Data.TryGetValue((id, PruningMethod.CarriedFlowExcl), out cfIso1)
                    && iso2Data.TryGetValue((id, PruningMethod.CarriedFlowExcl), out cfIso2)
                    && iso1Data.TryGetValue((id, PruningMethod.RawVoronoi), out rIso1)
                    && iso2Data.TryGetValue((id, PruningMethod.RawVoronoi), out rIso2);

                // Match on CovFrac (higher is better coverage).
                double targetCov = cfNoisy.CovFrac;
                double mCovSpur = 0.0, mCovIso = 0.0;
                bool covFound = false;
                for (int k = 0; k + 1 < ladder.Length; ++k) {
                    double c0 = ladderNoisy[k].CovFrac;
                    double c1 = ladderNoisy[k + 1].CovFrac;
                    if ((c0 >= targetCov && targetCov >= c1) || (c0 <= targetCov && targetCov <= c1)) {
                        double denom = c1 - c0;
                        double t = Math.Abs(denom) > 1e-12 ? (targetCov - c0) / denom : 0.0;
                        double s0 = SpurB(ladderClean[k], ladderNoisy[k]);
                        double s1 = SpurB(ladderClean[k + 1], ladderNoisy[k + 1]);
                        mCovSpur = (1.0 - t) * s0 + t * s1;
                        if (hasIso
                            && iso1Data.TryGetValue((id, ladder[k]), out var li1_0) && iso2Data.TryGetValue((id, ladder[k]), out var li2_0)
                            && iso1Data.TryGetValue((id, ladder[k + 1]), out var li1_1) && iso2Data.TryGetValue((id, ladder[k + 1]), out var li2_1)) {
                            mCovIso = (1.0 - t) * IsoDriftPct(li1_0, li2_0) + t * IsoDriftPct(li1_1, li2_1);
                        }
                        covBracketed++;
                        covFound = true;
                        break;
                    }
                }
                if (!covFound) {
                    covClamped++;
                    int bestK = 0;
                    double bestD = Math.Abs(ladderNoisy[0].CovFrac - targetCov);
                    for (int k = 1; k < ladder.Length; ++k) {
                        double d = Math.Abs(ladderNoisy[k].CovFrac - targetCov);
                        if (d < bestD) { bestD = d; bestK = k; }
                    }
                    mCovSpur = SpurB(ladderClean[bestK], ladderNoisy[bestK]);
                    if (hasIso && iso1Data.TryGetValue((id, ladder[bestK]), out var li1) && iso2Data.TryGetValue((id, ladder[bestK]), out var li2))
                        mCovIso = IsoDriftPct(li1, li2);
                }
                lenCovMatchedSpur.Add(mCovSpur);
                if (fSpur < mCovSpur - 1e-9) covWins++;
                else if (fSpur > mCovSpur + 1e-9) covLosses++;
                else covTies++;

                // Match on MaxGapDiag (lower is better coverage).
                double targetGap = cfNoisy.MaxGapDiag;
                double mGapSpur = 0.0;
                bool gapFound = false;
                for (int k = 0; k + 1 < ladder.Length; ++k) {
                    double g0 = ladderNoisy[k].MaxGapDiag;
                    double g1 = ladderNoisy[k + 1].MaxGapDiag;
                    if ((g0 <= targetGap && targetGap <= g1) || (g0 >= targetGap && targetGap >= g1)) {
                        double denom = g1 - g0;
                        double t = Math.Abs(denom) > 1e-12 ? (targetGap - g0) / denom : 0.0;
                        double s0 = SpurB(ladderClean[k], ladderNoisy[k]);
                        double s1 = SpurB(ladderClean[k + 1], ladderNoisy[k + 1]);
                        mGapSpur = (1.0 - t) * s0 + t * s1;
                        gapBracketed++;
                        gapFound = true;
                        break;
                    }
                }
                if (!gapFound) {
                    gapClamped++;
                    int bestK = 0;
                    double bestD = Math.Abs(ladderNoisy[0].MaxGapDiag - targetGap);
                    for (int k = 1; k < ladder.Length; ++k) {
                        double d = Math.Abs(ladderNoisy[k].MaxGapDiag - targetGap);
                        if (d < bestD) { bestD = d; bestK = k; }
                    }
                    mGapSpur = SpurB(ladderClean[bestK], ladderNoisy[bestK]);
                }
                lenGapMatchedSpur.Add(mGapSpur);
                if (fSpur < mGapSpur - 1e-9) gapWins++;
                else if (fSpur > mGapSpur + 1e-9) gapLosses++;
                else gapTies++;

                if (hasIso) {
                    flowIso2Drift.Add(IsoDriftPct(cfIso1, cfIso2));
                    rawIso2Drift.Add(IsoDriftPct(rIso1, rIso2));
                    lenCovMatchedIso2Drift.Add(mCovIso);
                }
            }

            int n = pairedIds.Count;
            if (n > 0) {
                double sumFlow = flowSpur.Sum();
                double sumL2 = len2Spur.Sum();
                double sumCovLen = lenCovMatchedSpur.Sum();
                double sumGapLen = lenGapMatchedSpur.Sum();
                double redVsL2 = sumL2 > 0 ? 100.0 * (1.0 - sumFlow / sumL2) : 0.0;
                double redVsCov = sumCovLen > 0 ? 100.0 * (1.0 - sumFlow / sumCovLen) : 0.0;
                double redVsGap = sumGapLen > 0 ? 100.0 * (1.0 - sumFlow / sumGapLen) : 0.0;
                var diffCov = Enumerable.Range(0, n).Select(i => flowSpur[i] - lenCovMatchedSpur[i]).ToList();
                double medDiffCov = Program.Median(diffCov);

                var rng = new Random(20261215);
                const int bootCount = 10000;
                var bRedL2 = new double[bootCount];
                var bRedCov = new double[bootCount];
                var bRedGap = new double[bootCount];
                var bMedDiff = new double[bootCount];
                var bFlowIso = flowIso2Drift.Count == n ? new double[bootCount] : null;
                var bRawIso = rawIso2Drift.Count == n ? new double[bootCount] : null;
                var bMwtRatio = wallTimes.Count == n && flowTotalTimes.Count == n ? new double[bootCount] : null;
                var bLamRatio = lambda1TotalTimes.Count == n && flowTotalTimes.Count == n ? new double[bootCount] : null;

                var idxBuf = new int[n];
                var medBuf = new double[n];
                var medBufIsoF = new double[n];
                var medBufIsoR = new double[n];
                var medBufMwt = new double[n];
                var medBufLam = new double[n];

                static double FastMedian(double[] a)
                {
                    Array.Sort(a);
                    int m = a.Length;
                    return m % 2 == 1 ? a[m / 2] : 0.5 * (a[m / 2 - 1] + a[m / 2]);
                }

                for (int b = 0; b < bootCount; ++b) {
                    double sf = 0, sl2 = 0, sc = 0, sg = 0;
                    for (int i = 0; i < n; ++i) {
                        int k = rng.Next(n);
                        idxBuf[i] = k;
                        sf += flowSpur[k];
                        sl2 += len2Spur[k];
                        sc += lenCovMatchedSpur[k];
                        sg += lenGapMatchedSpur[k];
                        medBuf[i] = diffCov[k];
                        if (bFlowIso != null) medBufIsoF[i] = flowIso2Drift[k];
                        if (bRawIso != null) medBufIsoR[i] = rawIso2Drift[k];
                        if (bMwtRatio != null) medBufMwt[i] = flowTotalTimes[k] / Math.Max(1e-6, wallTimes[k]);
                        if (bLamRatio != null) medBufLam[i] = flowTotalTimes[k] / Math.Max(1e-6, lambda1TotalTimes[k]);
                    }
                    bRedL2[b] = sl2 > 0 ? 100.0 * (1.0 - sf / sl2) : 0.0;
                    bRedCov[b] = sc > 0 ? 100.0 * (1.0 - sf / sc) : 0.0;
                    bRedGap[b] = sg > 0 ? 100.0 * (1.0 - sf / sg) : 0.0;
                    bMedDiff[b] = FastMedian(medBuf);
                    if (bFlowIso != null) bFlowIso[b] = FastMedian(medBufIsoF);
                    if (bRawIso != null) bRawIso[b] = FastMedian(medBufIsoR);
                    if (bMwtRatio != null) bMwtRatio[b] = FastMedian(medBufMwt);
                    if (bLamRatio != null) bLamRatio[b] = FastMedian(medBufLam);
                }

                static (double Lo, double Hi) Ci95(double[] a)
                {
                    Array.Sort(a);
                    return (a[(int)Math.Floor(0.025 * (a.Length - 1))], a[(int)Math.Ceiling(0.975 * (a.Length - 1))]);
                }

                static double TwoSidedSignP(int wins, int losses)
                {
                    int tot = wins + losses;
                    if (tot == 0) return 1.0;
                    int kMin = Math.Min(wins, losses);
                    // Log-space stable sum of binomial probabilities C(tot, k) * 0.5^tot.
                    double[] logFact = new double[tot + 1];
                    for (int i = 1; i <= tot; ++i) logFact[i] = logFact[i - 1] + Math.Log(i);
                    double pOne = 0.0;
                    double logHalf = -tot * Math.Log(2.0);
                    for (int k = 0; k <= kMin; ++k) {
                        double lp = logFact[tot] - logFact[k] - logFact[tot - k] + logHalf;
                        pOne += Math.Exp(lp);
                    }
                    return Math.Min(1.0, 2.0 * pOne);
                }

                var ciL2 = Ci95(bRedL2);
                var ciCov = Ci95(bRedCov);
                var ciGap = Ci95(bRedGap);
                var ciDiff = Ci95(bMedDiff);

                sb.AppendLine("## Per-Model Matched-Coverage `LengthPrune` & 10,000-Resample Bootstrap Analysis (`seed 20261215`)");
                sb.AppendLine();
                sb.AppendLine($"- **Paired models:** `{n}` (`CovFrac` strictly bracketed: `{covBracketed}/{n}`, clamped to closest ladder point: `{covClamped}/{n}`; `MaxGap` strictly bracketed: `{gapBracketed}/{n}`, clamped: `{gapClamped}/{n}`).");
                sb.AppendLine($"- **Pooled `SpurB` reduction vs fixed `LengthPrune2x`:** `{redVsL2:F1}%` (95% CI `[{ciL2.Lo:F1}%, {ciL2.Hi:F1}%]`; sums `{sumFlow:F0}` vs `{sumL2:F0}`).");
                sb.AppendLine($"- **Pooled `SpurB` reduction at per-model matched `CovFrac`:** **`{redVsCov:F1}%`** (95% CI **`[{ciCov.Lo:F1}%, {ciCov.Hi:F1}%]`**; sums `{sumFlow:F0}` vs `{sumCovLen:F1}`).");
                sb.AppendLine($"- **Per-model `CovFrac`-matched sign test (`CarriedFlowExcl < LenMatched`):** `{covWins}` wins, `{covTies}` ties, `{covLosses}` losses (`p = {TwoSidedSignP(covWins, covLosses):E3}`), median per-model `(Flow - LenMatched)` = `{medDiffCov:F1}` (95% CI `[{ciDiff.Lo:F1}, {ciDiff.Hi:F1}]`).");
                sb.AppendLine($"- **Pooled `SpurB` reduction at per-model matched `MaxGapDiag`:** **`{redVsGap:F1}%`** (95% CI **`[{ciGap.Lo:F1}%, {ciGap.Hi:F1}%]`**; sums `{sumFlow:F0}` vs `{sumGapLen:F1}`; `{gapWins}` wins / `{gapTies}` ties / `{gapLosses}` losses, `p = {TwoSidedSignP(gapWins, gapLosses):E3}`).");
                if (bRawIso != null && bFlowIso != null) {
                    var ciRawIso = Ci95(bRawIso);
                    var ciFlowIso = Ci95(bFlowIso);
                    sb.AppendLine($"- **Iso2x branch drift 95% CIs:** `RawVoronoi` median `{Program.Median(rawIso2Drift):F1}%` (`[{ciRawIso.Lo:F1}%, {ciRawIso.Hi:F1}%]`); `CarriedFlowExcl` median `{Program.Median(flowIso2Drift):F1}%` (`[{ciFlowIso.Lo:F1}%, {ciFlowIso.Hi:F1}%]`); `LengthPrune (CovFrac-matched)` median `{Program.Median(lenCovMatchedIso2Drift):F1}%`.");
                }
                if (bMwtRatio != null && bLamRatio != null) {
                    var ciMwt = Ci95(bMwtRatio);
                    var ciLam = Ci95(bLamRatio);
                    double medMwt = Program.Median(Enumerable.Range(0, n).Select(k => flowTotalTimes[k] / Math.Max(1e-6, wallTimes[k])));
                    double medLam = Program.Median(Enumerable.Range(0, n).Select(k => flowTotalTimes[k] / Math.Max(1e-6, lambda1TotalTimes[k])));
                    sb.AppendLine($"- **Runtime ratio 95% CIs:** Total `(Extract + CarriedFlowExcl) / MeshWallThickness(IS)` median `{medMwt:F2}x` (`[{ciMwt.Lo:F2}x, {ciMwt.Hi:F2}x]`); Total vs `Extract + LambdaMA1x` median `{medLam:F2}x` (`[{ciLam.Lo:F2}x, {ciLam.Hi:F2}x]`).");
                }
                sb.AppendLine();
            }

            // 2. Round 3 results specifically on the 4 Round-2 diagnosed failure models (118916, 1501547, 985343, 89518).
            var focusIds = new[] { "118916", "1501547", "985343", "89518" };
            if (focusIds.Any(id => cleanData.ContainsKey((id, PruningMethod.RawVoronoi)))) {
                sb.AppendLine("## Diagnosed Round 2 Failure Cases Under Round 3 Sphere-Shrinking Medial Axis");
                sb.AppendLine();
                sb.AppendLine("| Model ID | Solid Betti | `Raw` Clean `N/F/B` | `Raw` Iso1x->Iso2x `B` (`Drift%`) | `Flow` Iso1x->Iso2x `B` (`Drift%`) | `Raw` Betti (clean / iso1x / iso2x) | `Flow` Noisy `SpurB` (`Cov%`) |");
                sb.AppendLine("|---|---|---|---|---|---|---|");
                foreach (string id in focusIds) {
                    if (!cleanData.TryGetValue((id, PruningMethod.RawVoronoi), out var rc)) continue;
                    var sol = solidBettiMap.GetValueOrDefault(id);
                    iso1Data.TryGetValue((id, PruningMethod.RawVoronoi), out var r1);
                    iso2Data.TryGetValue((id, PruningMethod.RawVoronoi), out var r2);
                    cleanData.TryGetValue((id, PruningMethod.CarriedFlowExcl), out var fc);
                    noisyData.TryGetValue((id, PruningMethod.CarriedFlowExcl), out var fn);
                    iso1Data.TryGetValue((id, PruningMethod.CarriedFlowExcl), out var f1);
                    iso2Data.TryGetValue((id, PruningMethod.CarriedFlowExcl), out var f2);

                    double rDrift = r1 != null && r2 != null ? IsoDriftPct(r1, r2) : double.NaN;
                    double fDrift = f1 != null && f2 != null ? IsoDriftPct(f1, f2) : double.NaN;
                    var bc = rawVariantBetti.GetValueOrDefault((id, "clean"));
                    var b1 = rawVariantBetti.GetValueOrDefault((id, "iso1x"));
                    var b2 = rawVariantBetti.GetValueOrDefault((id, "iso2x"));
                    double fSpur = (fc != null && fn != null) ? Math.Max(0, fn.Branches - fc.Branches) : double.NaN;
                    double fCov = fn != null ? 100.0 * fn.CovFrac : double.NaN;

                    sb.AppendLine(string.Format(CultureInfo.InvariantCulture,
                        "| `{0}` | `({1},{2},{3})` | `{4}/{5}/{6}` | `{7}->{8} ({9:F1}%)` | `{10}->{11} ({12:F1}%)` | `({13},{14},{15}) / ({16},{17},{18}) / ({19},{20},{21})` | `{22:F0} ({23:F2}%)` |",
                        id, sol.B0, sol.B1, sol.B2,
                        rc.Nodes, rc.Faces, rc.Branches,
                        r1?.Branches ?? -1, r2?.Branches ?? -1, rDrift,
                        f1?.Branches ?? -1, f2?.Branches ?? -1, fDrift,
                        bc.B0, bc.B1, bc.B2, b1.B0, b1.B1, b1.B2, b2.B0, b2.B1, b2.B2,
                        fSpur, fCov));
                }
                sb.AppendLine();
            }

            return sb.ToString();
        }
    }
}
