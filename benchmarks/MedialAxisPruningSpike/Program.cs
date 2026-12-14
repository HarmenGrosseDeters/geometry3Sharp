// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Globalization;
using System.IO;
using System.Linq;
using g3;
using gs;

namespace MedialAxisPruningSpike
{
    static class Program
    {
        static readonly CultureInfo ci = CultureInfo.InvariantCulture;

        static readonly PruningMethod[] AllMethods = {
            PruningMethod.RawVoronoi,
            PruningMethod.LengthPrune1x,
            PruningMethod.LengthPrune2x,
            PruningMethod.LengthPrune3x,
            PruningMethod.LambdaMA1x,
            PruningMethod.LambdaMA2x,
            PruningMethod.ThetaSMA30,
            PruningMethod.ThetaSMA60,
            PruningMethod.CarriedFlowTet,
            PruningMethod.CarriedFlowExcl
        };

        static int Main(string[] args)
        {
            CultureInfo.DefaultThreadCurrentCulture = ci;
            CultureInfo.CurrentCulture = ci;

            if (args.Length == 0 || args.Contains("--help")) {
                Console.WriteLine("Usage: MedialAxisPruningSpike [--self-test] [--mutants] [--canaries] [--thingi <dir> --skip 0 --limit 50 --csv <path> [--append]]");
                return 0;
            }

            int exitCode = 0;
            if (args.Contains("--self-test"))
                exitCode |= RunSelfTests();
            if (args.Contains("--mutants"))
                exitCode |= RunMutants();
            if (args.Contains("--canaries"))
                RunCanaries();

            int thingiIdx = Array.IndexOf(args, "--thingi");
            if (thingiIdx >= 0 && thingiIdx + 1 < args.Length) {
                string dir = args[thingiIdx + 1];
                int skip = 0;
                int skipIdx = Array.IndexOf(args, "--skip");
                if (skipIdx >= 0 && skipIdx + 1 < args.Length)
                    skip = Math.Max(0, int.Parse(args[skipIdx + 1], ci));
                int limit = 50;
                int limitIdx = Array.IndexOf(args, "--limit");
                if (limitIdx >= 0 && limitIdx + 1 < args.Length)
                    limit = int.Parse(args[limitIdx + 1], ci);
                string csvPath = null;
                int csvIdx = Array.IndexOf(args, "--csv");
                if (csvIdx >= 0 && csvIdx + 1 < args.Length)
                    csvPath = args[csvIdx + 1];
                bool append = args.Contains("--append");
                exitCode |= RunThingiEvaluation(dir, skip, limit, csvPath, append);
            }
            return exitCode;
        }

        static int RunSelfTests()
        {
            Console.WriteLine("=== STEP 3 SELF-TEST (INVARIANCES, DETERMINISM, REUSE, TOPOLOGY) ===");
            var canaries = ProceduralCanaries.BuildAll();
            var runner = new MedialPruningRunner();
            int failures = 0;

            void Fail(string msg) { Console.WriteLine($"FAIL: {msg}"); failures++; }

            // 1. Finite outputs + exact Betti preservation across all canaries (reusing single runner instance).
            var freshRefs = new Dictionary<string, long>();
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
                freshRefs[c.Name] = flowFresh.NormalizedChecksum;

                if (flowTet.Betti0 != raw.Betti0 || flowTet.Betti1 != raw.Betti1 || flowTet.Betti2 != raw.Betti2)
                    Fail($"{c.Name}: CarriedFlowTet changed Betti ({raw.Betti0},{raw.Betti1},{raw.Betti2}) -> ({flowTet.Betti0},{flowTet.Betti1},{flowTet.Betti2})");
                if (flowExcl.Betti0 != raw.Betti0 || flowExcl.Betti1 != raw.Betti1 || flowExcl.Betti2 != raw.Betti2)
                    Fail($"{c.Name}: CarriedFlowExcl changed Betti ({raw.Betti0},{raw.Betti1},{raw.Betti2}) -> ({flowExcl.Betti0},{flowExcl.Betti1},{flowExcl.Betti2})");
                if (raw.Betti0 != c.ExpectedBetti0 || raw.Betti1 != c.ExpectedBetti1 || raw.Betti2 != 0)
                    Fail($"{c.Name}: RawVoronoi Betti mismatch ({raw.Betti0},{raw.Betti1},{raw.Betti2}) != ({c.ExpectedBetti0},{c.ExpectedBetti1},0)");

                bool anyPosRadius = false;
                foreach (var nd in flowExcl.SurvivingNodes) {
                    if (double.IsNaN(nd.Center.Length) || double.IsInfinity(nd.Center.Length) || nd.Radius < 0 || double.IsNaN(nd.Radius) || double.IsInfinity(nd.Radius)) {
                        Fail($"{c.Name}: non-finite node {nd.Id}");
                        break;
                    }
                    if (nd.Radius > 0) anyPosRadius = true;
                }
                if (!anyPosRadius) Fail($"{c.Name}: no positive-radius surviving node");

                // Reuse partition area sanity: [0.99, 1.001] * total
                if (extReused.PartitionedFootprintArea < extReused.TotalSurfaceArea * 0.99 || extReused.PartitionedFootprintArea > extReused.TotalSurfaceArea * 1.001)
                    Fail($"{c.Name}: bad footprint partition {extReused.PartitionedFootprintArea:G6} vs {extReused.TotalSurfaceArea:G6}");
            }

            // 2. 2^k scaling bit-identity across k in {-20, -10, 0, +10, +20} on canary_y_junction_tube, canary_torus_handle, z3_cex_length_spike_vs_stub.
            foreach (string targetName in new[] { "canary_y_junction_tube", "canary_torus_handle", "z3_cex_length_spike_vs_stub" }) {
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

            // 3. Input triangle/vertex permutation determinism.
            foreach (string targetName in new[] { "canary_y_junction_tube", "z3_cex_length_spike_vs_stub", "canary_torus_handle" }) {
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

            // 3b. Deterministic noise checksum parity across independent FnvHash runs.
            {
                ProceduralCanary yc = canaries.First(x => x.Name == "canary_y_junction_tube");
                DMesh3 nA = ProceduralCanaries.AddDeterministicSurfaceNoise(yc.Mesh, 0.5 * yc.Delta, FnvHash(yc.Name));
                DMesh3 nB = ProceduralCanaries.AddDeterministicSurfaceNoise(yc.Mesh, 0.5 * yc.Delta, FnvHash(yc.Name));
                var rA = new MedialPruningRunner().EvaluateRule(new MedialPruningRunner().Extract(nA), PruningMethod.CarriedFlowExcl, yc.Delta);
                var rB = new MedialPruningRunner().EvaluateRule(new MedialPruningRunner().Extract(nB), PruningMethod.CarriedFlowExcl, yc.Delta);
                bool okNoise = rA.NormalizedChecksum == rB.NormalizedChecksum && rA.Branches == rB.Branches;
                if (!okNoise)
                    Fail($"canary_y_junction_tube noisy determinism failed ({rA.NormalizedChecksum:X} != {rB.NormalizedChecksum:X})");
                Console.WriteLine($"  [noise determinism] canary_y_junction_tube         checksum={rA.NormalizedChecksum:X16} {(okNoise ? "PASS" : "FAIL")}");
            }

            // 4. Similarity frame invariance (translation + UTM + 90-deg + irrational 37-deg rotation).
            {
                ProceduralCanary yc = canaries.First(x => x.Name == "canary_y_junction_tube");
                var cleanRes = new MedialPruningRunner().EvaluateRule(new MedialPruningRunner().Extract(yc.Mesh), PruningMethod.CarriedFlowExcl, yc.Delta);
                double diag = yc.Mesh.CachedBounds.DiagonalLength;
                foreach (var (label, rotDeg, axis, trans) in new[] {
                    ("rot90+trans", 90.0, new Vector3d(0, 0, 1), new Vector3d(100, -50, 25)),
                    ("utm+rot90", 90.0, new Vector3d(0, 0, 1), new Vector3d(632000, 5712000, 1200)),
                    ("rot37_irr+trans", 37.0, new Vector3d(1, 2, 3).Normalized, new Vector3d(-40, 80, 12))
                }) {
                    DMesh3 tm = new DMesh3(yc.Mesh);
                    Quaterniond rot = Quaterniond.AxisAngleD(axis, rotDeg);
                    MeshTransforms.Rotate(tm, Vector3d.Zero, rot);
                    MeshTransforms.Translate(tm, trans);
                    var r = new MedialPruningRunner();
                    var res = r.EvaluateRule(r.Extract(tm), PruningMethod.CarriedFlowExcl, yc.Delta);
                    Quaterniond invRot = Quaterniond.AxisAngleD(axis, -rotDeg);
                    var backNodes = res.SurvivingNodes.Select(nd => new MedialNode {
                        Id = nd.Id,
                        Center = invRot * (nd.Center - trans),
                        Radius = nd.Radius
                    }).ToList();
                    double chamfer = ComputeMedialDriftOverDiag(cleanRes.SurvivingNodes, backNodes, diag);
                    bool okSim = res.Betti0 == 1 && res.Betti1 == 0 && res.Betti2 == 0 && chamfer <= 0.02;
                    if (!okSim)
                        Fail($"canary_y_junction_tube {label}: branches {cleanRes.Branches}->{res.Branches}, Betti ({res.Betti0},{res.Betti1},{res.Betti2}), chamfer={chamfer:F4}");
                    Console.WriteLine($"  [similarity {label}] branches={res.Branches} (ref {cleanRes.Branches}), leaves={res.Leaves} (ref {cleanRes.Leaves}), Betti=({res.Betti0},{res.Betti1},{res.Betti2}), chamfer={100 * chamfer:F2}% {(okSim ? "PASS" : "FAIL")}");
                }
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

            // Mutant 4: DisableBallClip (CarriedFlowExcl drops sphere lune cap, behaving like CarriedFlowTet) -> killed on z3_cex_desk_note_3d_tube.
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

            Console.WriteLine($"Mutant summary: {5 - survived}/5 KILLED\n");
            return survived == 0 ? 0 : 1;
        }

        static void RunCanaries()
        {
            Console.WriteLine("=== STEP 3 PROCEDURAL CANARY SUITE ===");
            var canaries = ProceduralCanaries.BuildAll();
            var runner = new MedialPruningRunner();

            foreach (var c in canaries) {
                var cleanExt = runner.Extract(c.Mesh);
                DMesh3 noisyMesh = ProceduralCanaries.AddDeterministicSurfaceNoise(c.Mesh, 0.5 * c.Delta, seed: FnvHash(c.Name));
                var noisyExt = runner.Extract(noisyMesh);

                Console.WriteLine($"\n--- Canary: {c.Name} (delta={c.Delta:G4}, tris={c.Mesh.TriangleCount}, sites={cleanExt.SampleSites}, rawTets={cleanExt.RawInteriorTets}, faces={cleanExt.Faces.Count}) ---");
                Console.WriteLine($"    {c.Description}");
                Console.WriteLine($"    Partitioned footprint / total area = {cleanExt.PartitionedFootprintArea:F4} / {cleanExt.TotalSurfaceArea:F4} ({100.0 * cleanExt.PartitionedFootprintArea / Math.Max(1e-12, cleanExt.TotalSurfaceArea):F1}%)");
                Console.WriteLine("    Method            | Clean(N/F/B (b0,b1,b2) cov%) | Noisy(N/F/B (b0,b1,b2) cov%) | SpurB | ms");
                foreach (var method in AllMethods) {
                    var rc = runner.EvaluateRule(cleanExt, method, c.Delta);
                    var rn = runner.EvaluateRule(noisyExt, method, c.Delta);
                    int spurB = Math.Max(0, rn.Branches - rc.Branches);
                    Console.WriteLine(
                        $"    {method,-17} | {rc.Nodes,4}/{rc.Faces,4}/{rc.Branches,3} ({rc.Betti0},{rc.Betti1},{rc.Betti2}) {100 * rc.CoveredSurfaceFraction,5:F1}% | {rn.Nodes,4}/{rn.Faces,4}/{rn.Branches,3} ({rn.Betti0},{rn.Betti1},{rn.Betti2}) {100 * rn.CoveredSurfaceFraction,5:F1}% | {spurB,5} | {rc.ElapsedMs,5:F1}");
                }
            }
            Console.WriteLine();
        }

        static int RunThingiEvaluation(string dir, int skip, int limit, string csvPath, bool append)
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

            Console.WriteLine($"=== STEP 3 THINGI10K EVALUATION (skip={skip}, count={files.Length}) ===");
            var runner = new MedialPruningRunner { TimeoutSeconds = 20.0 };

            StreamWriter csvWriter = null;
            int csvRowCount = 0;
            if (csvPath != null) {
                Directory.CreateDirectory(Path.GetDirectoryName(Path.GetFullPath(csvPath)));
                bool writeHeader = !append || !File.Exists(csvPath) || new FileInfo(csvPath).Length == 0;
                csvWriter = new StreamWriter(csvPath, append: append, new System.Text.UTF8Encoding(false)) { AutoFlush = true };
                if (writeHeader)
                    csvWriter.WriteLine("model_id,variant,tris,verts,diag,delta,extract_ms,timed_out,wall_ms,wall_med,method,nodes,edges,faces,leaves,junctions,sheets,curve_branches,branches,betti0,betti1,betti2,cov_frac,max_gap_diag,medial_chamfer_diag,rule_ms");
            }

            try {
                var cleanData = new Dictionary<(string id, PruningMethod m), PrunedGraphMetrics>();
                var noisyData = new Dictionary<(string id, PruningMethod m), PrunedGraphMetrics>();
                var iso1Data = new Dictionary<(string id, PruningMethod m), PrunedGraphMetrics>();
                var iso2Data = new Dictionary<(string id, PruningMethod m), PrunedGraphMetrics>();
                var noisyDrift = new Dictionary<(string id, PruningMethod m), double>();
                var iso2Drift = new Dictionary<(string id, PruningMethod m), double>();
                var rawCleanBetti = new Dictionary<string, (int b0, int b1, int b2)>();
                var extractTimes = new List<double>();
                var wallTimes = new List<double>();
                var isoTriRatios = new List<double>();
                int loadedCount = 0, closedCount = 0, isoPairClosedCount = 0, timeoutCount = 0;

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
                    double diag = cleanMesh.CachedBounds.DiagonalLength;
                    if (!(diag > 0)) continue;
                    double delta = 0.01 * diag;

                    ulong seed = FnvHash(id);
                    DMesh3 noisyMesh = ProceduralCanaries.AddDeterministicSurfaceNoise(cleanMesh, 0.5 * delta, seed);

                    double surfArea = ComputeSurfaceArea(cleanMesh);
                    bool iso1Ok = false, isoPairOk = false;
                    DMesh3 iso1Mesh = null, iso2Mesh = null;
                    if (surfArea > 0) {
                        int targetTris1x = Math.Max(300, Math.Min(cleanMesh.TriangleCount, 4000));
                        double hIso1 = Math.Sqrt(4.0 * surfArea / (Math.Sqrt(3.0) * targetTris1x));
                        double hIso2 = hIso1 / Math.Sqrt(2.0);
                        var projTarget = MeshProjectionTarget.Auto(cleanMesh);
                        iso1Mesh = RemeshOnce(cleanMesh, projTarget, hIso1, passes: 5, out bool iso1Timeout);
                        iso1Ok = !iso1Timeout && iso1Mesh != null && iso1Mesh.TriangleCount > 0 && iso1Mesh.IsClosed();
                        bool iso2Timeout = false;
                        iso2Mesh = iso1Ok ? RemeshOnce(cleanMesh, projTarget, hIso2, passes: 5, out iso2Timeout) : null;
                        isoPairOk = iso1Ok && !iso2Timeout && iso2Mesh != null && iso2Mesh.TriangleCount > 0 && iso2Mesh.IsClosed();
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

                    var cleanRefNodes = new Dictionary<PruningMethod, List<MedialNode>>();
                    var iso1RefNodes = new Dictionary<PruningMethod, List<MedialNode>>();

                    Console.Write($"  [{closedCount,2}/{files.Length}] id={id,-8} tris={cleanMesh.TriangleCount,5}");
                    foreach (var (vName, vMesh) in variants) {
                        double wallMs = 0.0;
                        double wallMed = double.NaN;
                        if (vName == "clean") {
                            var swW = Stopwatch.StartNew();
                            var mwt = new MeshWallThickness(vMesh) { Method = MeshWallThickness.Methods.InscribedSphere, SeparationAngle = 30.0 };
                            bool mwtOk = mwt.Compute();
                            swW.Stop();
                            wallMs = swW.Elapsed.TotalMilliseconds;
                            wallMed = (mwtOk && mwt.Statistics != null) ? mwt.Statistics.Median : double.NaN;
                            wallTimes.Add(wallMs);
                        }

                        var ext = runner.Extract(vMesh);
                        if (ext.TimedOut) timeoutCount++;
                        if (vName == "clean") extractTimes.Add(ext.ExtractMs);

                        foreach (var method in AllMethods) {
                            PrunedGraphMetrics pm = ext.TimedOut
                                ? new PrunedGraphMetrics { Method = method, SurvivingNodes = new List<MedialNode>() }
                                : runner.EvaluateRule(ext, method, delta);

                            if (!ext.TimedOut && vName == "clean" && method == PruningMethod.RawVoronoi)
                                rawCleanBetti[id] = (pm.Betti0, pm.Betti1, pm.Betti2);

                            double chamferDiag = 0.0;
                            if (!ext.TimedOut) {
                                if (vName == "clean") {
                                    cleanRefNodes[method] = pm.SurvivingNodes;
                                } else if (vName == "noisy") {
                                    if (cleanRefNodes.TryGetValue(method, out var refNodes))
                                        chamferDiag = ComputeMedialDriftOverDiag(refNodes, pm.SurvivingNodes, diag);
                                } else if (vName == "iso1x") {
                                    if (cleanRefNodes.TryGetValue(method, out var refNodes))
                                        chamferDiag = ComputeMedialDriftOverDiag(refNodes, pm.SurvivingNodes, diag);
                                    iso1RefNodes[method] = pm.SurvivingNodes;
                                } else if (vName == "iso2x") {
                                    if (iso1RefNodes.TryGetValue(method, out var refNodes))
                                        chamferDiag = ComputeMedialDriftOverDiag(refNodes, pm.SurvivingNodes, diag);
                                }
                            }

                            if (csvWriter != null) {
                                csvWriter.WriteLine(string.Join(",",
                                    id, vName, vMesh.TriangleCount, vMesh.VertexCount,
                                    diag.ToString("G9", ci), delta.ToString("G9", ci),
                                    ext.ExtractMs.ToString("F2", ci), ext.TimedOut ? "1" : "0",
                                    wallMs.ToString("F2", ci), wallMed.ToString("G6", ci),
                                    method.ToString(), pm.Nodes, pm.Edges, pm.Faces, pm.Leaves, pm.Junctions, pm.SheetCount, pm.CurveBranches, pm.Branches,
                                    pm.Betti0, pm.Betti1, pm.Betti2, pm.CoveredSurfaceFraction.ToString("F5", ci),
                                    pm.MaxSurfaceGapOverDiag.ToString("F5", ci), chamferDiag.ToString("F6", ci), pm.ElapsedMs.ToString("F2", ci)));
                                csvRowCount++;
                            }

                            if (!ext.TimedOut) {
                                pm.SurvivingNodes = null;
                                pm.SurvivingEdges = null;
                                pm.SurvivingFaces = null;
                                if (vName == "clean") cleanData[(id, method)] = pm;
                                else if (vName == "noisy") {
                                    noisyData[(id, method)] = pm;
                                    noisyDrift[(id, method)] = chamferDiag;
                                } else if (vName == "iso1x") {
                                    iso1Data[(id, method)] = pm;
                                } else if (vName == "iso2x") {
                                    iso2Data[(id, method)] = pm;
                                    iso2Drift[(id, method)] = chamferDiag;
                                }
                            }
                        }
                        if (vName == "clean") {
                            var f = cleanData.GetValueOrDefault((id, PruningMethod.CarriedFlowExcl));
                            string isoLabel = isoPairOk ? $"{iso1Mesh.TriangleCount}->{iso2Mesh.TriangleCount}" : "skip";
                            Console.Write($" | ext={ext.ExtractMs,5:F0}ms mwt={wallMs,5:F0}ms raw={(ext.TimedOut ? -1 : ext.Nodes.Count)} flow={(f != null ? f.Nodes : -1)} B={(f != null ? f.Branches : -1)} iso={isoLabel}");
                        }
                    }
                    Console.WriteLine();
                }

                if (csvWriter != null)
                    Console.WriteLine($"\nWrote {csvRowCount} rows to {csvPath}");

                double medIsoRatio = isoTriRatios.Count > 0 ? Median(isoTriRatios) : 0.0;
                Console.WriteLine($"\n=== THINGI10K AGGREGATE SUMMARY (loaded={loadedCount}, closed={closedCount}, isoPairClosed={isoPairClosedCount}, medIso2x/1x={medIsoRatio:F2}x, timeouts={timeoutCount}) ===");
                PrintTimeStats("Extract (Voronoi 2-complex)", extractTimes);
                PrintTimeStats("Existing MeshWallThickness(IS)", wallTimes);

                string[] cleanIds = rawCleanBetti.Keys.Where(id => cleanData.ContainsKey((id, PruningMethod.RawVoronoi))).ToArray();
                Console.WriteLine("\nMethod            | MedClean(N/F/B) | MedNoisy(B/Chmf%) | SpurB_vs_Len2x | SpurL_vs_Len2x | MedIso2xDrift(B/Chmf%)  | BettiBreak% | MedCov% | MedGap/Diag");
                foreach (var method in AllMethods) {
                    var cRows = cleanIds.Where(id => cleanData.ContainsKey((id, method))).Select(id => cleanData[(id, method)]).ToList();
                    var nPairs = cleanIds.Where(id => noisyData.ContainsKey((id, method)) && noisyData.ContainsKey((id, PruningMethod.LengthPrune2x))).ToList();
                    var rPairs = cleanIds.Where(id => iso1Data.ContainsKey((id, method)) && iso2Data.ContainsKey((id, method))).ToList();
                    if (cRows.Count == 0) continue;

                    double medCleanN = Median(cRows.Select(x => (double)x.Nodes));
                    double medCleanF = Median(cRows.Select(x => (double)x.Faces));
                    double medCleanB = Median(cRows.Select(x => (double)x.Branches));
                    double medNoisyB = nPairs.Count > 0 ? Median(nPairs.Select(id => (double)noisyData[(id, method)].Branches)) : 0;
                    double medNoisyChmf = nPairs.Count > 0 ? 100.0 * Median(nPairs.Select(id => noisyDrift[(id, method)])) : 0;

                    var spurRedBVsLen2 = new List<double>();
                    var spurRedLVsLen2 = new List<double>();
                    foreach (string id in nPairs) {
                        int lenSpurB = Math.Max(0, noisyData[(id, PruningMethod.LengthPrune2x)].Branches - cleanData[(id, PruningMethod.LengthPrune2x)].Branches);
                        int curSpurB = Math.Max(0, noisyData[(id, method)].Branches - cleanData[(id, method)].Branches);
                        if (lenSpurB > 0) spurRedBVsLen2.Add(1.0 - (double)curSpurB / lenSpurB);

                        int lenSpurL = Math.Max(0, noisyData[(id, PruningMethod.LengthPrune2x)].Leaves - cleanData[(id, PruningMethod.LengthPrune2x)].Leaves);
                        int curSpurL = Math.Max(0, noisyData[(id, method)].Leaves - cleanData[(id, method)].Leaves);
                        if (lenSpurL > 0) spurRedLVsLen2.Add(1.0 - (double)curSpurL / lenSpurL);
                    }
                    double medSpurBRed = spurRedBVsLen2.Count > 0 ? 100.0 * Median(spurRedBVsLen2) : 0.0;
                    double medSpurLRed = spurRedLVsLen2.Count > 0 ? 100.0 * Median(spurRedLVsLen2) : 0.0;

                    var remDriftB = rPairs.Select(id => Math.Abs(iso2Data[(id, method)].Branches - iso1Data[(id, method)].Branches) / (double)Math.Max(1, iso1Data[(id, method)].Branches)).ToList();
                    double medDriftB = remDriftB.Count > 0 ? 100.0 * Median(remDriftB) : 0.0;
                    double medDriftChmf = rPairs.Count > 0 ? 100.0 * Median(rPairs.Select(id => iso2Drift[(id, method)])) : 0.0;

                    int bettiBreaks = cleanIds.Count(id => {
                        var pm = cleanData[(id, method)];
                        var rawB = rawCleanBetti[id];
                        return pm.Betti0 != rawB.b0 || pm.Betti1 != rawB.b1 || pm.Betti2 != rawB.b2;
                    });
                    double bettiBreakPct = 100.0 * bettiBreaks / cleanIds.Length;
                    double medCov = 100.0 * Median(cRows.Select(x => x.CoveredSurfaceFraction));
                    double medGap = Median(cRows.Select(x => x.MaxSurfaceGapOverDiag));

                    Console.WriteLine(
                        $"{method,-17} | {medCleanN,5:F0}/{medCleanF,4:F0}/{medCleanB,3:F0} | {medNoisyB,4:F0}/{medNoisyChmf,6:F3}% | {medSpurBRed,13:F1}% | {medSpurLRed,13:F1}% | {medDriftB,7:F1}%/{medDriftChmf,6:F3}%      | {bettiBreakPct,10:F1}% | {medCov,6:F1}% | {medGap,11:F5}");
                }

                return timeoutCount > 0 ? 1 : 0;
            } finally {
                csvWriter?.Dispose();
            }
        }

        static double ComputeMedialDriftOverDiag(List<MedialNode> a, List<MedialNode> b, double diag)
        {
            if (a == null || b == null || a.Count == 0 || b.Count == 0 || !(diag > 0))
                return 1.0;

            double MeanOneWay(List<MedialNode> src, List<MedialNode> dst)
            {
                int step = Math.Max(1, src.Count / 300);
                double h = Math.Max(1e-9, diag / 16.0);
                double invH = 1.0 / h;
                bool useGrid = dst.Count > 256;
                if (useGrid) {
                    for (int j = 0; j < dst.Count; ++j) {
                        Vector3d c = dst[j].Center;
                        if (Math.Max(Math.Abs(c.x), Math.Max(Math.Abs(c.y), Math.Abs(c.z))) * invH > 1e7) {
                            useGrid = false;
                            break;
                        }
                    }
                }
                if (useGrid) {
                    for (int i = 0; i < src.Count; i += step) {
                        Vector3d p = src[i].Center;
                        if (Math.Max(Math.Abs(p.x), Math.Max(Math.Abs(p.y), Math.Abs(p.z))) * invH > 1e7) {
                            useGrid = false;
                            break;
                        }
                    }
                }

                Dictionary<(int, int, int), List<int>> grid = null;
                if (useGrid) {
                    grid = new Dictionary<(int, int, int), List<int>>(Math.Min(dst.Count, 4096));
                    for (int j = 0; j < dst.Count; ++j) {
                        Vector3d c = dst[j].Center;
                        var key = ((int)Math.Floor(c.x * invH), (int)Math.Floor(c.y * invH), (int)Math.Floor(c.z * invH));
                        if (!grid.TryGetValue(key, out var list)) {
                            list = new List<int>(8);
                            grid[key] = list;
                        }
                        list.Add(j);
                    }
                }

                double sum = 0.0;
                int cnt = 0;
                for (int i = 0; i < src.Count; i += step) {
                    Vector3d p = src[i].Center;
                    double minD2 = double.PositiveInfinity;
                    if (grid != null) {
                        int ix = (int)Math.Floor(p.x * invH);
                        int iy = (int)Math.Floor(p.y * invH);
                        int iz = (int)Math.Floor(p.z * invH);
                        for (int r = 0; r <= 4; ++r) {
                            for (int dx = -r; dx <= r; ++dx) {
                                for (int dy = -r; dy <= r; ++dy) {
                                    for (int dz = -r; dz <= r; ++dz) {
                                        if (Math.Max(Math.Abs(dx), Math.Max(Math.Abs(dy), Math.Abs(dz))) != r)
                                            continue;
                                        if (!grid.TryGetValue((ix + dx, iy + dy, iz + dz), out var bucket))
                                            continue;
                                        for (int k = 0; k < bucket.Count; ++k) {
                                            double d2 = p.DistanceSquared(dst[bucket[k]].Center);
                                            if (d2 < minD2) minD2 = d2;
                                        }
                                    }
                                }
                            }
                            double safeBound = r == 0 ? 0.0 : r * h * (1.0 - 1e-12);
                            if (minD2 <= safeBound * safeBound)
                                break;
                        }
                        double maxShellBound = 4.0 * h * (1.0 - 1e-12);
                        if (!(minD2 <= maxShellBound * maxShellBound)) {
                            for (int j = 0; j < dst.Count; ++j) {
                                double d2 = p.DistanceSquared(dst[j].Center);
                                if (d2 < minD2) minD2 = d2;
                            }
                        }
                    } else {
                        for (int j = 0; j < dst.Count; ++j) {
                            double d2 = p.DistanceSquared(dst[j].Center);
                            if (d2 < minD2) minD2 = d2;
                        }
                    }
                    sum += Math.Sqrt(minD2);
                    cnt++;
                }
                return cnt > 0 ? sum / cnt : diag;
            }

            double dAB = MeanOneWay(a, b);
            double dBA = MeanOneWay(b, a);
            return 0.5 * (dAB + dBA) / diag;
        }

        static void PrintTimeStats(string label, List<double> values)
        {
            if (values.Count == 0) return;
            var s = values.OrderBy(x => x).ToList();
            int p90 = Math.Min(s.Count - 1, (int)(0.9 * (s.Count - 1)));
            Console.WriteLine($"  {label,-32}: median {s[s.Count / 2],7:F1} ms | p90 {s[p90],7:F1} ms | max {s[^1],7:F1} ms");
        }

        static double Median(IEnumerable<double> seq)
        {
            var s = seq.OrderBy(x => x).ToList();
            if (s.Count == 0) return 0.0;
            return s.Count % 2 == 1 ? s[s.Count / 2] : 0.5 * (s[s.Count / 2 - 1] + s[s.Count / 2]);
        }

        static DMesh3 LoadStl(string file)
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

        static double ComputeSurfaceArea(DMesh3 m)
        {
            double sum = 0.0;
            foreach (int tid in m.TriangleIndices()) {
                double a = m.GetTriArea(tid);
                if (a > 0.0 && double.IsFinite(a))
                    sum += a;
            }
            return sum;
        }

        static DMesh3 RemeshOnce(DMesh3 startMesh, IProjectionTarget projectTarget, double targetEdge, int passes, out bool timedOut)
        {
            var m = new DMesh3(startMesh);
            var r = new Remesher(m);
            r.SmoothSpeedT = 0.5;
            r.SetProjectionTarget(projectTarget);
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

        static DMesh3 ScaleMeshExact2k(DMesh3 input, int k)
        {
            var copy = new DMesh3(input);
            foreach (int vid in copy.VertexIndices()) {
                Vector3d p = copy.GetVertex(vid);
                copy.SetVertex(vid, new Vector3d(Math.ScaleB(p.x, k), Math.ScaleB(p.y, k), Math.ScaleB(p.z, k)));
            }
            return copy;
        }

        static DMesh3 PermuteMesh(DMesh3 input, int seed)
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

        static ulong FnvHash(string s)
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
