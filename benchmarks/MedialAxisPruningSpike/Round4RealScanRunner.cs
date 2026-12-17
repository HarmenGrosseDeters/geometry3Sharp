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
    internal static partial class ShrinkingBallRunner
    {
        internal sealed class R4Row
        {
            public PruningMethod Method;
            public int Nodes, Edges, Faces, Leaves, Junctions, SheetCount, SmallSheets, LargeSheets, CurveBranches, RimChords, Branches;
            public int Betti0, Betti1, Betti2;
            public double CovFrac, MaxGapDiag, ChamferDiag, HausAToBDiag, HausBToADiag, TwoSidedHausDiag, RuleMsMed5;
        }

        internal sealed class R4VariantMeta
        {
            public string ModelId;
            public string Variant;
            public int Tris, Verts;
            public double Diag, Delta;
            public bool Repaired;
            public int BndPre, BndPost;
            public double RoughRmsDiag, RoughP90Diag, RoughMaxDiag;
            public double ExtractMs, Stage1Ms, Stage2Ms, Stage3Ms, BaseCollapseMs;
            public bool TimedOut;
            public double WallMs, WallMed;
            public int SolidB0, SolidB1, SolidB2;
            public bool SolidManifold;
            public int PreNodes, PreFaces, PreBranches;
        }

        static readonly PruningMethod[] FineLengthLadder = {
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
            PruningMethod.LengthPrune8x
        };

        const string R4CsvHeader =
            "model_id,variant,tris,verts,diag,delta,repaired,bnd_pre,bnd_post,scan_rough_rms_diag,scan_rough_p90_diag,scan_rough_max_diag," +
            "extract_ms,stage1_ms,stage2_ms,stage3_ms,base_collapse_ms,timed_out,wall_ms,wall_med," +
            "solid_b0,solid_b1,solid_b2,solid_manifold,pre_nodes,pre_faces,pre_branches," +
            "method,nodes,edges,faces,leaves,junctions,sheets,small_sheets,large_sheets,curve_branches,rim_chords,branches," +
            "betti0,betti1,betti2,cov_frac,max_gap_diag,chamfer_diag,haus_ref_to_var_diag,haus_var_to_ref_diag,twosided_haus_diag,rule_ms_med5";

        static int CountBoundaryEdges(DMesh3 m)
        {
            int c = 0;
            foreach (int eid in m.EdgeIndices())
                if (m.IsBoundaryEdge(eid)) c++;
            return c;
        }

        internal static DMesh3 LoadScanMesh(string file, out int bndPre, out int bndPost, out bool repaired)
        {
            bndPre = 0;
            bndPost = 0;
            repaired = false;
            var builder = new DMesh3Builder();
            IOReadResult rr = StandardMeshReader.ReadFile(file, ReadOptions.Defaults, builder);
            if (rr.code != IOCode.Ok || builder.Meshes.Count == 0)
                return null;
            DMesh3 m = builder.Meshes[0];
            for (int i = 1; i < builder.Meshes.Count; ++i)
                MeshEditor.Append(m, builder.Meshes[i]);

            bndPre = CountBoundaryEdges(m);
            if (bndPre > 0 || file.EndsWith(".obj", StringComparison.OrdinalIgnoreCase))
                new MergeCoincidentEdges(m).Apply();
            bndPost = CountBoundaryEdges(m);

            if (bndPost > 0 || !m.IsClosed()) {
                repaired = true;
                var repair = new MeshRobustRepair(new DMesh3(m));
                if (!repair.Apply() || repair.Mesh == null || repair.Mesh.TriangleCount == 0 || !repair.Mesh.IsClosed())
                    return null;
                m = repair.Mesh;
            }
            return m.IsCompact ? m : new DMesh3(m, true);
        }

        internal static DMesh3 TaubinSmooth(DMesh3 input, int passes = 5, double lambda = 0.5, double mu = -0.53)
        {
            var m = new DMesh3(input);
            int maxV = m.MaxVertexID;
            var curPos = new Vector3d[maxV];
            var nextPos = new Vector3d[maxV];
            var nbrIds = new List<int>[maxV];
            foreach (int vid in m.VertexIndices()) {
                curPos[vid] = m.GetVertex(vid);
                var list = new List<int>(8);
                foreach (int nb in m.VtxVerticesItr(vid))
                    list.Add(nb);
                list.Sort();
                nbrIds[vid] = list;
            }

            void Step(double weight)
            {
                foreach (int vid in m.VertexIndices()) {
                    var list = nbrIds[vid];
                    if (list == null || list.Count == 0) {
                        nextPos[vid] = curPos[vid];
                        continue;
                    }
                    Vector3d avg = Vector3d.Zero;
                    for (int k = 0; k < list.Count; ++k)
                        avg += curPos[list[k]];
                    avg /= list.Count;
                    nextPos[vid] = curPos[vid] + weight * (avg - curPos[vid]);
                }
                (curPos, nextPos) = (nextPos, curPos);
            }

            for (int p = 0; p < passes; ++p) {
                Step(lambda);
                Step(mu);
            }
            foreach (int vid in m.VertexIndices())
                m.SetVertex(vid, curPos[vid]);
            return m;
        }

        internal static (double RmsDiag, double P90Diag, double MaxDiag) ComputeScanRoughness(DMesh3 raw, DMesh3 smooth, double diag)
        {
            if (!(diag > 0.0)) return (0.0, 0.0, 0.0);
            var dists = new List<double>(raw.VertexCount);
            double sumSq = 0.0;
            foreach (int vid in raw.VertexIndices()) {
                if (!smooth.IsVertex(vid)) continue;
                double d = raw.GetVertex(vid).Distance(smooth.GetVertex(vid)) / diag;
                dists.Add(d);
                sumSq += d * d;
            }
            if (dists.Count == 0) return (0.0, 0.0, 0.0);
            return (Math.Sqrt(sumSq / dists.Count), Program.Pct(dists, 0.9), dists.Max());
        }

        static ulong NextSplitMix(ref ulong state)
        {
            ulong z = (state += 0x9E3779B97F4A7C15UL);
            z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9UL;
            z = (z ^ (z >> 27)) * 0x94D049BB133111EBUL;
            return z ^ (z >> 31);
        }

        static (Dictionary<PruningMethod, PrunedGraphMetrics> Metrics, Dictionary<PruningMethod, double> RuleMsMed) EvaluateAllMethodsWithMedian5(
            MedialPruningRunner runner, MedialExtractionResult ext, double delta, ulong seed, bool repeat5)
        {
            PruningMethod[] methods = Program.AllMethods;
            int mCount = methods.Length;
            var metrics = new Dictionary<PruningMethod, PrunedGraphMetrics>(mCount);
            var medMs = new Dictionary<PruningMethod, double>(mCount);

            if (!repeat5) {
                for (int i = 0; i < mCount; ++i) {
                    PruningMethod m = methods[i];
                    PrunedGraphMetrics pm = ext.TimedOut
                        ? new PrunedGraphMetrics { Method = m, SurvivingNodes = new List<MedialNode>() }
                        : runner.EvaluateRule(ext, m, delta);
                    metrics[m] = pm;
                    medMs[m] = pm.ElapsedMs;
                }
                return (metrics, medMs);
            }

            if (ext.TimedOut) {
                for (int i = 0; i < mCount; ++i) {
                    PruningMethod m = methods[i];
                    metrics[m] = new PrunedGraphMetrics { Method = m, SurvivingNodes = new List<MedialNode>() };
                    medMs[m] = 0.0;
                }
                return (metrics, medMs);
            }

            const int repeats = 5;
            var times = new double[mCount, repeats];
            var perm = new int[mCount];
            for (int rep = 0; rep < repeats; ++rep) {
                for (int i = 0; i < mCount; ++i) perm[i] = i;
                ulong rngState = seed ^ (0x9E3779B97F4A7C15UL * (ulong)(rep + 1));
                for (int i = mCount - 1; i > 0; --i) {
                    int j = (int)(NextSplitMix(ref rngState) % (ulong)(i + 1));
                    (perm[i], perm[j]) = (perm[j], perm[i]);
                }
                for (int k = 0; k < mCount; ++k) {
                    int mIdx = perm[k];
                    PruningMethod m = methods[mIdx];
                    PrunedGraphMetrics pm = runner.EvaluateRule(ext, m, delta);
                    times[mIdx, rep] = pm.ElapsedMs;
                    if (rep == 0) {
                        metrics[m] = pm;
                    } else if (pm.NormalizedChecksum != metrics[m].NormalizedChecksum) {
                        throw new InvalidOperationException($"Non-deterministic repeat {rep} on method {m}");
                    }
                }
            }

            var buf = new double[repeats];
            for (int i = 0; i < mCount; ++i) {
                for (int rep = 0; rep < repeats; ++rep) buf[rep] = times[i, rep];
                Array.Sort(buf);
                medMs[methods[i]] = buf[repeats / 2];
            }
            return (metrics, medMs);
        }

        public static int RunGsoEvaluation(
            string dir, int skip, int limit, string csvPath, bool append, string summaryMdPath, bool canaryGateValid)
        {
            if (!Directory.Exists(dir)) {
                Console.Error.WriteLine($"GSO directory not found: {dir}");
                return 1;
            }
            string[] files = Directory.GetFiles(dir, "*.obj", SearchOption.AllDirectories)
                .OrderBy(p => Path.GetFileName(p), StringComparer.Ordinal)
                .Skip(skip)
                .Take(limit)
                .ToArray();

            Console.WriteLine($"=== ROUND 4 GSO REAL-SCAN EVALUATION (canaryGate={(canaryGateValid ? "VALID" : "INVALID")}, skip={skip}, count={files.Length}) ===");
            return RunR4DatasetEvaluation(
                files: files,
                isGsoScans: true,
                refVariant: "smooth_ref",
                noisyVariant: "raw_scan",
                csvPath: csvPath,
                append: append,
                summaryMdPath: summaryMdPath,
                canaryGateValid: canaryGateValid);
        }

        public static int RunThingiR4AbEvaluation(
            string dir, int skip, int limit, string csvPath, bool append, string summaryMdPath, bool canaryGateValid)
        {
            if (!Directory.Exists(dir)) {
                Console.Error.WriteLine($"Thingi directory not found: {dir}");
                return 1;
            }
            string[] files = Directory.GetFiles(dir, "*.stl", SearchOption.AllDirectories)
                .OrderBy(p => Path.GetFileName(p), StringComparer.Ordinal)
                .Skip(skip)
                .Take(limit)
                .ToArray();

            Console.WriteLine($"=== ROUND 4 THINGI50 A/B EVALUATION (canaryGate={(canaryGateValid ? "VALID" : "INVALID")}, skip={skip}, count={files.Length}) ===");
            return RunR4DatasetEvaluation(
                files: files,
                isGsoScans: false,
                refVariant: "clean",
                noisyVariant: "noisy",
                csvPath: csvPath,
                append: append,
                summaryMdPath: summaryMdPath,
                canaryGateValid: canaryGateValid);
        }

        static int RunR4DatasetEvaluation(
            string[] files,
            bool isGsoScans,
            string refVariant,
            string noisyVariant,
            string csvPath,
            bool append,
            string summaryMdPath,
            bool canaryGateValid)
        {
            var ci = Program.ci;
            var runner = new MedialPruningRunner();
            var sbExtractor = new ShrinkingBallMedialExtractor();

            StreamWriter csvWriter = null;
            int csvRowCount = 0;
            if (csvPath != null) {
                Directory.CreateDirectory(Path.GetDirectoryName(Path.GetFullPath(csvPath)));
                bool writeHeader = !append || !File.Exists(csvPath) || new FileInfo(csvPath).Length == 0;
                csvWriter = new StreamWriter(csvPath, append: append, new UTF8Encoding(false)) { AutoFlush = true };
                if (writeHeader)
                    csvWriter.WriteLine(R4CsvHeader);
            }

            int loadedCount = 0, closedCount = 0, repairedCount = 0, timeoutCount = 0;
            try {
                for (int fi = 0; fi < files.Length; ++fi) {
                    string file = files[fi];
                    string id = Path.GetFileNameWithoutExtension(file);
                    DMesh3 baseMesh;
                    int bndPre, bndPost;
                    bool repaired;
                    if (isGsoScans) {
                        baseMesh = LoadScanMesh(file, out bndPre, out bndPost, out repaired);
                    } else {
                        baseMesh = Program.LoadStl(file);
                        bndPre = baseMesh != null ? CountBoundaryEdges(baseMesh) : 0;
                        bndPost = bndPre;
                        repaired = false;
                        if (baseMesh != null && !baseMesh.IsClosed()) baseMesh = null;
                    }
                    loadedCount++;
                    if (baseMesh == null || baseMesh.TriangleCount == 0 || !baseMesh.IsClosed()) {
                        Console.WriteLine($"  SKIP {id}: not closed/loadable (bndPre={bndPre}, bndPost={bndPost})");
                        continue;
                    }
                    closedCount++;
                    if (repaired) repairedCount++;

                    double diag = baseMesh.CachedBounds.DiagonalLength;
                    if (!(diag > 0.0)) continue;
                    double delta = 0.01 * diag;

                    DMesh3 pertMesh;
                    DMesh3 cleanOrSmoothMesh;
                    double rRms = 0.0, rP90 = 0.0, rMax = 0.0;
                    if (isGsoScans) {
                        cleanOrSmoothMesh = TaubinSmooth(baseMesh, passes: 5, lambda: 0.5, mu: -0.53);
                        (rRms, rP90, rMax) = ComputeScanRoughness(baseMesh, cleanOrSmoothMesh, diag);
                        pertMesh = baseMesh; // raw_scan (unmodified real scan)
                    } else {
                        cleanOrSmoothMesh = baseMesh; // clean Thingi mesh
                        pertMesh = ProceduralCanaries.AddDeterministicSurfaceNoise(baseMesh, delta, seed: Program.FnvHash(id));
                    }

                    double surfArea = Program.ComputeSurfaceArea(baseMesh);
                    int capTris = isGsoScans ? 6000 : 4000;
                    int targetTris1x = Math.Max(300, Math.Min(baseMesh.TriangleCount, capTris));
                    double hIso1 = Math.Sqrt(4.0 * surfArea / (Math.Sqrt(3.0) * targetTris1x));
                    double hIso2 = hIso1 / Math.Sqrt(2.0);
                    var projTarget = MeshProjectionTarget.Auto(baseMesh);
                    DMesh3 iso1Mesh = Program.RemeshOnce(baseMesh, projTarget, hIso1, passes: 5, preserveFeatures: true, out bool iso1To);
                    bool iso1Ok = !iso1To && iso1Mesh != null && iso1Mesh.TriangleCount > 0 && iso1Mesh.IsClosed();
                    bool iso2To = false;
                    DMesh3 iso2Mesh = iso1Ok ? Program.RemeshOnce(baseMesh, projTarget, hIso2, passes: 5, preserveFeatures: true, out iso2To) : null;
                    bool isoPairOk = iso1Ok && !iso2To && iso2Mesh != null && iso2Mesh.TriangleCount > 0 && iso2Mesh.IsClosed();

                    var variants = new List<(string Name, DMesh3 Mesh)>();
                    if (isGsoScans) {
                        // Compute smooth_ref first or raw_scan first? Compute raw_scan first (repeat5=true on raw_scan), keep smooth_ref in order.
                        variants.Add(("raw_scan", pertMesh));
                        variants.Add(("smooth_ref", cleanOrSmoothMesh));
                    } else {
                        variants.Add(("clean", cleanOrSmoothMesh));
                        variants.Add(("noisy", pertMesh));
                    }
                    if (isoPairOk) {
                        variants.Add(("iso1x", iso1Mesh));
                        variants.Add(("iso2x", iso2Mesh));
                    }

                    var firstPts = new Dictionary<PruningMethod, List<Vector3d>>();
                    var iso1Pts = new Dictionary<PruningMethod, List<Vector3d>>();

                    Console.Write($"  [{closedCount,2}/{files.Length}] {id,-42} tris={baseMesh.TriangleCount,5}");
                    foreach (var (vName, vMesh) in variants) {
                        double wallMs = 0.0, wallMed = double.NaN;
                        bool isPrimary = vName == (isGsoScans ? "raw_scan" : "clean");
                        if (isPrimary) {
                            var swW = Stopwatch.StartNew();
                            var mwt = new MeshWallThickness(vMesh) { Method = MeshWallThickness.Methods.InscribedSphere, SeparationAngle = 30.0 };
                            bool mwtOk = mwt.Compute();
                            swW.Stop();
                            wallMs = swW.Elapsed.TotalMilliseconds;
                            wallMed = (mwtOk && mwt.Statistics != null) ? mwt.Statistics.Median : double.NaN;
                        }

                        var ext = sbExtractor.Extract(vMesh);
                        if (ext.TimedOut) timeoutCount++;

                        var (evals, ruleMsMed) = EvaluateAllMethodsWithMedian5(runner, ext, delta, Program.FnvHash(id + "|" + vName), repeat5: isPrimary);

                        foreach (PruningMethod method in Program.AllMethods) {
                            PrunedGraphMetrics pm = evals[method];
                            var pts = pm.SurvivingNodes.Select(n => n.Center).ToList();
                            MedialPruningRunner.MedialDriftMetrics drift = default;

                            if (vName == variants[0].Name) {
                                firstPts[method] = pts;
                            } else if (vName == variants[1].Name) {
                                // Stores A -> B (primaryVar -> refVar) in haus_ref_to_var_diag and B -> A in haus_var_to_ref_diag.
                                if (firstPts.TryGetValue(method, out var rp))
                                    drift = MedialPruningRunner.ComputeMedialDriftMetrics(rp, pts, diag);
                            } else if (vName == "iso1x") {
                                if (firstPts.TryGetValue(method, out var rp))
                                    drift = MedialPruningRunner.ComputeMedialDriftMetrics(rp, pts, diag);
                                iso1Pts[method] = pts;
                            } else if (vName == "iso2x") {
                                if (iso1Pts.TryGetValue(method, out var ip))
                                    drift = MedialPruningRunner.ComputeMedialDriftMetrics(ip, pts, diag);
                            }

                            if (csvWriter != null) {
                                csvWriter.WriteLine(string.Join(",",
                                    id, vName, vMesh.TriangleCount, vMesh.VertexCount,
                                    diag.ToString("G9", ci), delta.ToString("G9", ci),
                                    repaired ? "1" : "0", bndPre, bndPost,
                                    rRms.ToString("G6", ci), rP90.ToString("G6", ci), rMax.ToString("G6", ci),
                                    ext.ExtractMs.ToString("F2", ci), ext.Stage1BallsMs.ToString("F2", ci),
                                    ext.Stage2ConsolidateMs.ToString("F2", ci), ext.Stage3ComplexMs.ToString("F2", ci),
                                    ext.BaseCollapseMs.ToString("F2", ci), ext.TimedOut ? "1" : "0",
                                    wallMs.ToString("F2", ci), wallMed.ToString("G6", ci),
                                    ext.InputSolidBetti0, ext.InputSolidBetti1, ext.InputSolidBetti2, ext.InputSolidManifold ? "1" : "0",
                                    ext.RawPreNodes, ext.RawPreFaces, ext.RawPreBranches,
                                    method.ToString(), pm.Nodes, pm.Edges, pm.Faces, pm.Leaves, pm.Junctions,
                                    pm.SheetCount, pm.SmallSheets, pm.LargeSheets, pm.CurveBranches, pm.RimChords, pm.Branches,
                                    pm.Betti0, pm.Betti1, pm.Betti2, pm.CoveredSurfaceFraction.ToString("F5", ci),
                                    pm.MaxSurfaceGapOverDiag.ToString("F5", ci),
                                    drift.SymChamferOverDiag.ToString("F6", ci),
                                    drift.HausAToBOverDiag.ToString("F6", ci),
                                    drift.HausBToAOverDiag.ToString("F6", ci),
                                    drift.TwoSidedHausdorffOverDiag.ToString("F6", ci),
                                    ruleMsMed[method].ToString("F3", ci)));
                                csvRowCount++;
                            }
                        }

                        if (isPrimary) {
                            var rM = evals[PruningMethod.RawVoronoi];
                            var gM = evals[PruningMethod.CarriedFlowGuarded];
                            Console.Write($" | ext={ext.ExtractMs,6:F0}ms mwt={wallMs,5:F0}ms RawB={rM.Branches,3} CFGB={gM.Branches,3} cov={100 * gM.CoveredSurfaceFraction,5:F1}%");
                            if (isGsoScans) Console.Write($" rRMS={100 * rRms:F3}%");
                        }
                    }
                    Console.WriteLine($" | iso={(isoPairOk ? "ok" : "skip")}");
                }

                if (csvWriter != null)
                    Console.WriteLine($"\nWrote {csvRowCount} rows ({closedCount}/{loadedCount} closed, repaired={repairedCount}) to {csvPath}");
            } finally {
                csvWriter?.Dispose();
            }

            if (csvPath != null) {
                return isGsoScans
                    ? SummarizeGsoCsv(csvPath, summaryMdPath, canaryGateValid)
                    : SummarizeThingiR4AbCsv(csvPath, summaryMdPath, canaryGateValid);
            }
            return (timeoutCount > 0 || !canaryGateValid) ? 1 : 0;
        }

        public static int SummarizeGsoCsv(string csvPath, string summaryMdPath, bool? canaryGateValid)
            => SummarizeR4Csv(csvPath, summaryMdPath, canaryGateValid, isGsoScans: true);

        public static int SummarizeThingiR4AbCsv(string csvPath, string summaryMdPath, bool? canaryGateValid)
            => SummarizeR4Csv(csvPath, summaryMdPath, canaryGateValid, isGsoScans: false);

        static int SummarizeR4Csv(string csvPath, string summaryMdPath, bool? canaryGateValid, bool isGsoScans)
        {
            if (!File.Exists(csvPath)) {
                Console.Error.WriteLine($"CSV file not found: {csvPath}");
                return 1;
            }
            var ci = Program.ci;
            string primaryVar = isGsoScans ? "raw_scan" : "clean";
            string refVar = isGsoScans ? "smooth_ref" : "clean";
            string noisyVar = isGsoScans ? "raw_scan" : "noisy";

            var metaByVar = new Dictionary<(string id, string variant), R4VariantMeta>();
            var dataByVar = new Dictionary<(string id, string variant, PruningMethod m), R4Row>();
            var orderedIds = new List<string>();
            var seenIds = new HashSet<string>(StringComparer.Ordinal);
            int timeoutCount = 0;

            int lineNum = 0;
            foreach (string line in File.ReadLines(csvPath)) {
                lineNum++;
                if (string.IsNullOrWhiteSpace(line) || line.StartsWith("model_id,", StringComparison.Ordinal))
                    continue;
                string[] p = line.Split(',');
                if (p.Length != 49)
                    throw new InvalidDataException($"Malformed CSV row at line {lineNum}: expected 49 columns, found {p.Length}.");

                string id = p[0];
                string vName = p[1];
                if (!Enum.TryParse<PruningMethod>(p[27], out var method))
                    throw new InvalidDataException($"Unknown PruningMethod '{p[27]}' at line {lineNum}.");

                if (seenIds.Add(id)) orderedIds.Add(id);

                if (!metaByVar.ContainsKey((id, vName))) {
                    bool timedOut = p[17] == "1";
                    if (timedOut) timeoutCount++;
                    metaByVar[(id, vName)] = new R4VariantMeta {
                        ModelId = id,
                        Variant = vName,
                        Tris = int.Parse(p[2], ci),
                        Verts = int.Parse(p[3], ci),
                        Diag = double.Parse(p[4], ci),
                        Delta = double.Parse(p[5], ci),
                        Repaired = p[6] == "1",
                        BndPre = int.Parse(p[7], ci),
                        BndPost = int.Parse(p[8], ci),
                        RoughRmsDiag = double.Parse(p[9], ci),
                        RoughP90Diag = double.Parse(p[10], ci),
                        RoughMaxDiag = double.Parse(p[11], ci),
                        ExtractMs = double.Parse(p[12], ci),
                        Stage1Ms = double.Parse(p[13], ci),
                        Stage2Ms = double.Parse(p[14], ci),
                        Stage3Ms = double.Parse(p[15], ci),
                        BaseCollapseMs = double.Parse(p[16], ci),
                        TimedOut = timedOut,
                        WallMs = double.Parse(p[18], ci),
                        WallMed = double.Parse(p[19], ci),
                        SolidB0 = int.Parse(p[20], ci),
                        SolidB1 = int.Parse(p[21], ci),
                        SolidB2 = int.Parse(p[22], ci),
                        SolidManifold = p[23] == "1",
                        PreNodes = int.Parse(p[24], ci),
                        PreFaces = int.Parse(p[25], ci),
                        PreBranches = int.Parse(p[26], ci)
                    };
                }

                if (p[17] == "1") continue;

                dataByVar[(id, vName, method)] = new R4Row {
                    Method = method,
                    Nodes = int.Parse(p[28], ci),
                    Edges = int.Parse(p[29], ci),
                    Faces = int.Parse(p[30], ci),
                    Leaves = int.Parse(p[31], ci),
                    Junctions = int.Parse(p[32], ci),
                    SheetCount = int.Parse(p[33], ci),
                    SmallSheets = int.Parse(p[34], ci),
                    LargeSheets = int.Parse(p[35], ci),
                    CurveBranches = int.Parse(p[36], ci),
                    RimChords = int.Parse(p[37], ci),
                    Branches = int.Parse(p[38], ci),
                    Betti0 = int.Parse(p[39], ci),
                    Betti1 = int.Parse(p[40], ci),
                    Betti2 = int.Parse(p[41], ci),
                    CovFrac = double.Parse(p[42], ci),
                    MaxGapDiag = double.Parse(p[43], ci),
                    ChamferDiag = double.Parse(p[44], ci),
                    HausAToBDiag = double.Parse(p[45], ci),
                    HausBToADiag = double.Parse(p[46], ci),
                    TwoSidedHausDiag = double.Parse(p[47], ci),
                    RuleMsMed5 = double.Parse(p[48], ci)
                };
            }

            string[] ids = orderedIds.Where(id => dataByVar.ContainsKey((id, primaryVar, PruningMethod.RawVoronoi))).ToArray();
            int nTotal = ids.Length;
            if (nTotal == 0) {
                Console.Error.WriteLine("No usable rows found in CSV.");
                return 1;
            }

            var sb = new StringBuilder();
            sb.AppendLine(isGsoScans
                ? $"# GSO Real Physical Scans ({nTotal} Models) — Round 4 Evaluation Summary"
                : $"# Thingi50 Round 4 A/B & Coverage-Guard Regression ({nTotal} Models) Summary");
            sb.AppendLine();
            string canaryLabel = canaryGateValid == true
                ? "VALID"
                : canaryGateValid == false ? "INVALID" : "NOT TESTED (pass --canaries-sb)";
            sb.AppendLine($"- **Canary gate:** `{canaryLabel}`");

            var primMetas = ids.Select(id => metaByVar[(id, primaryVar)]).ToList();
            var isoIds = ids.Where(id => metaByVar.ContainsKey((id, "iso1x")) && metaByVar.ContainsKey((id, "iso2x"))).ToArray();
            var isoRatios = isoIds.Select(id => (double)metaByVar[(id, "iso2x")].Tris / Math.Max(1, metaByVar[(id, "iso1x")].Tris)).ToList();
            int repairedCnt = primMetas.Count(m => m.Repaired);
            int maxBndPre = primMetas.Max(m => m.BndPre);
            int maxBndPost = primMetas.Max(m => m.BndPost);
            sb.AppendLine($"- **Dataset census:** `{nTotal}` closed solids (`{primMetas.Min(m => m.Tris)}`–`{primMetas.Max(m => m.Tris)}` tris, med `{Program.Median(primMetas.Select(m => (double)m.Tris)):F0}`; repaired=`{repairedCnt}`, max boundary pre-weld=`{maxBndPre}`, post-weld=`{maxBndPost}`; `iso1x -> iso2x` pairs=`{isoIds.Length}/{nTotal}`, ratio med `{Program.Median(isoRatios):F2}x`; timeouts=`{timeoutCount}`).");
            if (isGsoScans) {
                sb.AppendLine($"- **Intrinsic real-scan roughness (vs 5-pass Taubin `smooth_ref`):** RMS/diag med `{100 * Program.Median(primMetas.Select(m => m.RoughRmsDiag)):F4}%` (p90 `{100 * Program.Pct(primMetas.Select(m => m.RoughRmsDiag), 0.9):F4}%`), P90/diag med `{100 * Program.Median(primMetas.Select(m => m.RoughP90Diag)):F4}%`, Max/diag med `{100 * Program.Median(primMetas.Select(m => m.RoughMaxDiag)):F4}%`.");
            }
            sb.AppendLine();

            // 1. Timing breakdown & 5x-shuffled rule_ms floor.
            sb.AppendLine($"## Timing Breakdown ({primaryVar}, 5x Shuffled `rule_ms` Medians)");
            sb.AppendLine();
            sb.AppendLine("| Stage / Method | Median (ms) | p90 (ms) | Max (ms) |");
            sb.AppendLine("|---|---|---|---|");
            void AddTimeRow(string lbl, IEnumerable<double> seq)
            {
                var arr = seq.ToList();
                if (arr.Count == 0) return;
                sb.AppendLine($"| `{lbl}` | `{Program.Median(arr):F2}` | `{Program.Pct(arr, 0.9):F2}` | `{arr.Max():F2}` |");
            }
            AddTimeRow("Stage 1: Shrinking Balls + Seeds", primMetas.Select(m => m.Stage1Ms));
            AddTimeRow("Stage 2: Consolidation + Contact MEB", primMetas.Select(m => m.Stage2Ms));
            AddTimeRow("Stage 3: 2-Complex + GF(2) + BaseCollapse", primMetas.Select(m => m.Stage3Ms));
            AddTimeRow("Extract Total (Stages 1+2+3)", primMetas.Select(m => m.ExtractMs));
            AddTimeRow("Rule: LambdaMA1x (med5)", ids.Select(id => dataByVar[(id, primaryVar, PruningMethod.LambdaMA1x)].RuleMsMed5));
            AddTimeRow("Rule: LengthPrune3x (med5)", ids.Select(id => dataByVar[(id, primaryVar, PruningMethod.LengthPrune3x)].RuleMsMed5));
            AddTimeRow("Rule: CarriedFlowExcl (med5)", ids.Select(id => dataByVar[(id, primaryVar, PruningMethod.CarriedFlowExcl)].RuleMsMed5));
            AddTimeRow("Rule: CarriedFlowGuarded (med5)", ids.Select(id => dataByVar[(id, primaryVar, PruningMethod.CarriedFlowGuarded)].RuleMsMed5));
            AddTimeRow("Total Extract + CarriedFlowGuarded", ids.Select(id => metaByVar[(id, primaryVar)].ExtractMs + dataByVar[(id, primaryVar, PruningMethod.CarriedFlowGuarded)].RuleMsMed5));
            AddTimeRow("Existing MeshWallThickness(InscribedSphere)", primMetas.Select(m => m.WallMs));
            sb.AppendLine();

            var mwtRatios = ids.Select(id => (metaByVar[(id, primaryVar)].ExtractMs + dataByVar[(id, primaryVar, PruningMethod.CarriedFlowGuarded)].RuleMsMed5) / Math.Max(1e-6, metaByVar[(id, primaryVar)].WallMs)).ToList();
            sb.AppendLine($"- **End-to-end runtime ratio `(Extract + CarriedFlowGuarded) / MeshWallThickness(IS)`:** **`{Program.Median(mwtRatios):F2}x`** median (`p10 {Program.Pct(mwtRatios, 0.1):F2}x`, `p90 {Program.Pct(mwtRatios, 0.9):F2}x`, `max {mwtRatios.Max():F2}x`); max total time `{ids.Max(id => metaByVar[(id, primaryVar)].ExtractMs + dataByVar[(id, primaryVar, PruningMethod.CarriedFlowGuarded)].RuleMsMed5):F1} ms`.");
            sb.AppendLine();

            sb.AppendLine("| `rule_ms_med5` Ratio (on `" + primaryVar + "`) | Identical Outputs? | Median | gm | p10 – p90 | Max |");
            sb.AppendLine("|---|---|---|---|---|---|");
            void AddRuleRatio(string label, PruningMethod numM, PruningMethod denM, bool checkAA = false)
            {
                var rList = new List<double>();
                int same = 0;
                foreach (string id in ids) {
                    var a = dataByVar[(id, primaryVar, numM)];
                    var b = dataByVar[(id, primaryVar, denM)];
                    if (a.Nodes == b.Nodes && a.Edges == b.Edges && a.Faces == b.Faces && a.Branches == b.Branches) same++;
                    rList.Add(Math.Max(1e-4, a.RuleMsMed5) / Math.Max(1e-4, b.RuleMsMed5));
                }
                double gmVal = Math.Exp(rList.Average(x => Math.Log(x)));
                string idStr = checkAA ? $"{same}/{ids.Length} identical (A/A floor)" : $"{same}/{ids.Length}";
                sb.AppendLine($"| `{label}` | `{idStr}` | `{Program.Median(rList):F2}` | `{gmVal:F2}` | `{Program.Pct(rList, 0.1):F2} – {Program.Pct(rList, 0.9):F2}` | `{rList.Max():F2}` |");
            }
            AddRuleRatio("CarriedFlowExcl / CarriedFlowExclLegacyLune", PruningMethod.CarriedFlowExcl, PruningMethod.CarriedFlowExclLegacyLune, checkAA: true);
            AddRuleRatio("CarriedFlowGuarded / CarriedFlowExcl", PruningMethod.CarriedFlowGuarded, PruningMethod.CarriedFlowExcl);
            AddRuleRatio("CarriedFlowGuarded / LengthPrune3x", PruningMethod.CarriedFlowGuarded, PruningMethod.LengthPrune3x);
            AddRuleRatio("CarriedFlowGuarded / LambdaMA1x", PruningMethod.CarriedFlowGuarded, PruningMethod.LambdaMA1x);
            sb.AppendLine();

            // 2. All-methods summary table.
            sb.AppendLine($"## All-Methods Summary (`{noisyVar}` vs `{refVar}` & `iso1x -> iso2x`)");
            sb.AppendLine();
            sb.AppendLine($"| Method | `{refVar}` `N/F/B` (med) | `{noisyVar}` `B` (med/max) | `SpurB` (med/sum) | `{noisyVar}` `Cov%` / `Gap` | `iso2x B-Drift%` (med/p90) | `iso2x 2SHaus%` (med/max) | `CovDrop > 5%` | `Betti Brk%` vs Raw/Solid | `rule_ms` med5 |");
            sb.AppendLine("|---|---|---|---|---|---|---|---|---|---|");

            foreach (PruningMethod m in Program.AllMethods) {
                var rRows = ids.Where(id => dataByVar.ContainsKey((id, refVar, m))).Select(id => dataByVar[(id, refVar, m)]).ToList();
                var nIds = ids.Where(id => dataByVar.ContainsKey((id, noisyVar, m)) && dataByVar.ContainsKey((id, refVar, m))).ToList();
                if (rRows.Count == 0 || nIds.Count == 0) continue;

                double medN = Program.Median(rRows.Select(x => (double)x.Nodes));
                double medF = Program.Median(rRows.Select(x => (double)x.Faces));
                double medBRef = Program.Median(rRows.Select(x => (double)x.Branches));
                var nBs = nIds.Select(id => (double)dataByVar[(id, noisyVar, m)].Branches).ToList();
                var spurBs = nIds.Select(id => (double)Math.Max(0, dataByVar[(id, noisyVar, m)].Branches - dataByVar[(id, refVar, m)].Branches)).ToList();
                double medCov = 100.0 * Program.Median(nIds.Select(id => dataByVar[(id, noisyVar, m)].CovFrac));
                double medGap = Program.Median(nIds.Select(id => dataByVar[(id, noisyVar, m)].MaxGapDiag));

                var isoPairs = isoIds.Where(id => dataByVar.ContainsKey((id, "iso1x", m)) && dataByVar.ContainsKey((id, "iso2x", m))).ToList();
                var isoDrifts = isoPairs.Select(id => 100.0 * Math.Abs(dataByVar[(id, "iso2x", m)].Branches - dataByVar[(id, "iso1x", m)].Branches) / (double)Math.Max(1, dataByVar[(id, "iso1x", m)].Branches)).ToList();
                var isoHaus = isoPairs.Select(id => 100.0 * dataByVar[(id, "iso2x", m)].TwoSidedHausDiag).ToList();

                int covDropCnt = nIds.Count(id => dataByVar[(id, noisyVar, m)].CovFrac < dataByVar[(id, noisyVar, PruningMethod.RawVoronoi)].CovFrac - 0.05);
                int brkRaw = nIds.Count(id => {
                    var cm = dataByVar[(id, noisyVar, m)];
                    var rm = dataByVar[(id, noisyVar, PruningMethod.RawVoronoi)];
                    return cm.Betti0 != rm.Betti0 || cm.Betti1 != rm.Betti1 || cm.Betti2 != rm.Betti2;
                });
                int brkSol = nIds.Count(id => {
                    var cm = dataByVar[(id, noisyVar, m)];
                    var sm = metaByVar[(id, noisyVar)];
                    return cm.Betti0 != sm.SolidB0 || cm.Betti1 != sm.SolidB1 || cm.Betti2 != sm.SolidB2;
                });
                double ruleMs = Program.Median(ids.Select(id => dataByVar[(id, primaryVar, m)].RuleMsMed5));

                sb.AppendLine(string.Format(ci,
                    "| `{0}` | `{1:F0}/{2:F0}/{3:F0}` | `{4:F0}/{5:F0}` | `{6:F1}/{7:F0}` | `{8:F2}%` / `{9:F4}` | `{10:F1}%/{11:F1}%` | `{12:F2}%/{13:F2}%` | `{14}/{15}` | `{16:F1}%/{17:F1}%` | `{18:F2}` |",
                    m, medN, medF, medBRef,
                    Program.Median(nBs), nBs.Max(),
                    Program.Median(spurBs), spurBs.Sum(),
                    medCov, medGap,
                    isoDrifts.Count > 0 ? Program.Median(isoDrifts) : 0.0, isoDrifts.Count > 0 ? Program.Pct(isoDrifts, 0.9) : 0.0,
                    isoHaus.Count > 0 ? Program.Median(isoHaus) : 0.0, isoHaus.Count > 0 ? isoHaus.Max() : 0.0,
                    covDropCnt, nIds.Count,
                    100.0 * brkRaw / nIds.Count, 100.0 * brkSol / nIds.Count,
                    ruleMs));
            }
            sb.AppendLine();

            // 3. Fine 0.5x-step LengthPrune Oracle & 10,000-resample Bootstrap (All vs Multi-Branch RawB >= 2).
            var multiIds = ids.Where(id => dataByVar[(id, noisyVar, PruningMethod.RawVoronoi)].Branches >= 2).ToArray();
            int bootSeed = isGsoScans ? 20261217 : 20261214;

            void AppendOracleAnalysis(string subsetLabel, string[] subIds, PruningMethod candMethod)
            {
                if (subIds.Length == 0) {
                    sb.AppendLine($"- **{subsetLabel} — `{candMethod}`:** `n = 0` (no models in subset).");
                    return;
                }
                var candBList = new List<double>();
                var covOracleBList = new List<double>();
                var gapOracleBList = new List<double>();
                var candSpurList = new List<double>();
                var covOracleSpurList = new List<double>();
                var gapOracleSpurList = new List<double>();
                var logRatioCovList = new List<double>();
                var logRatioGapList = new List<double>();
                var logRatioFixed3xList = new List<double>();
                int covBracketed = 0, covClamped = 0, gapBracketed = 0, gapClamped = 0;
                int bWinsCov = 0, bTiesCov = 0, bLossesCov = 0;

                foreach (string id in subIds) {
                    var cRaw = dataByVar[(id, noisyVar, candMethod)];
                    var cRef = dataByVar[(id, refVar, candMethod)];
                    double spurC = Math.Max(0, cRaw.Branches - cRef.Branches);

                    var lRaw = FineLengthLadder.Select(m => dataByVar[(id, noisyVar, m)]).ToArray();
                    var lRef = FineLengthLadder.Select(m => dataByVar[(id, refVar, m)]).ToArray();

                    // CovFrac linear interpolation.
                    double mCovB = 0.0, mCovS = 0.0;
                    bool foundCov = false;
                    for (int k = 0; k + 1 < lRaw.Length; ++k) {
                        double c0 = lRaw[k].CovFrac, c1 = lRaw[k + 1].CovFrac;
                        if ((c0 >= cRaw.CovFrac && cRaw.CovFrac >= c1) || (c0 <= cRaw.CovFrac && cRaw.CovFrac <= c1)) {
                            double denom = c1 - c0;
                            double t = Math.Abs(denom) > 1e-12 ? (cRaw.CovFrac - c0) / denom : 0.0;
                            mCovB = (1.0 - t) * lRaw[k].Branches + t * lRaw[k + 1].Branches;
                            double s0 = Math.Max(0, lRaw[k].Branches - lRef[k].Branches);
                            double s1 = Math.Max(0, lRaw[k + 1].Branches - lRef[k + 1].Branches);
                            mCovS = (1.0 - t) * s0 + t * s1;
                            covBracketed++;
                            foundCov = true;
                            break;
                        }
                    }
                    if (!foundCov) {
                        covClamped++;
                        int bestK = 0;
                        double bestD = Math.Abs(lRaw[0].CovFrac - cRaw.CovFrac);
                        for (int k = 1; k < lRaw.Length; ++k) {
                            double d = Math.Abs(lRaw[k].CovFrac - cRaw.CovFrac);
                            if (d < bestD) { bestD = d; bestK = k; }
                        }
                        mCovB = lRaw[bestK].Branches;
                        mCovS = Math.Max(0, lRaw[bestK].Branches - lRef[bestK].Branches);
                    }

                    // MaxGapDiag linear interpolation.
                    double mGapB = 0.0, mGapS = 0.0;
                    bool foundGap = false;
                    for (int k = 0; k + 1 < lRaw.Length; ++k) {
                        double g0 = lRaw[k].MaxGapDiag, g1 = lRaw[k + 1].MaxGapDiag;
                        if ((g0 <= cRaw.MaxGapDiag && cRaw.MaxGapDiag <= g1) || (g0 >= cRaw.MaxGapDiag && cRaw.MaxGapDiag >= g1)) {
                            double denom = g1 - g0;
                            double t = Math.Abs(denom) > 1e-12 ? (cRaw.MaxGapDiag - g0) / denom : 0.0;
                            mGapB = (1.0 - t) * lRaw[k].Branches + t * lRaw[k + 1].Branches;
                            double s0 = Math.Max(0, lRaw[k].Branches - lRef[k].Branches);
                            double s1 = Math.Max(0, lRaw[k + 1].Branches - lRef[k + 1].Branches);
                            mGapS = (1.0 - t) * s0 + t * s1;
                            gapBracketed++;
                            foundGap = true;
                            break;
                        }
                    }
                    if (!foundGap) {
                        gapClamped++;
                        int bestK = 0;
                        double bestD = Math.Abs(lRaw[0].MaxGapDiag - cRaw.MaxGapDiag);
                        for (int k = 1; k < lRaw.Length; ++k) {
                            double d = Math.Abs(lRaw[k].MaxGapDiag - cRaw.MaxGapDiag);
                            if (d < bestD) { bestD = d; bestK = k; }
                        }
                        mGapB = lRaw[bestK].Branches;
                        mGapS = Math.Max(0, lRaw[bestK].Branches - lRef[bestK].Branches);
                    }

                    candBList.Add(cRaw.Branches);
                    covOracleBList.Add(mCovB);
                    gapOracleBList.Add(mGapB);
                    candSpurList.Add(spurC);
                    covOracleSpurList.Add(mCovS);
                    gapOracleSpurList.Add(mGapS);

                    double lrCov = Math.Log((cRaw.Branches + 1.0) / (mCovB + 1.0));
                    logRatioCovList.Add(lrCov);
                    logRatioGapList.Add(Math.Log((cRaw.Branches + 1.0) / (mGapB + 1.0)));
                    double lp3B = dataByVar[(id, noisyVar, PruningMethod.LengthPrune3x)].Branches;
                    logRatioFixed3xList.Add(Math.Log((cRaw.Branches + 1.0) / (lp3B + 1.0)));

                    if (cRaw.Branches < mCovB - 1e-9) bWinsCov++;
                    else if (cRaw.Branches > mCovB + 1e-9) bLossesCov++;
                    else bTiesCov++;
                }

                int mN = subIds.Length;
                const int bootCount = 10000;
                var rng = new Random(bootSeed);
                var bGmCov = new double[bootCount];
                var bGmGap = new double[bootCount];
                var bRedCovSpur = new double[bootCount];
                for (int b = 0; b < bootCount; ++b) {
                    double sLrCov = 0, sLrGap = 0, sSpurC = 0, sSpurO = 0;
                    for (int i = 0; i < mN; ++i) {
                        int k = rng.Next(mN);
                        sLrCov += logRatioCovList[k];
                        sLrGap += logRatioGapList[k];
                        sSpurC += candSpurList[k];
                        sSpurO += covOracleSpurList[k];
                    }
                    bGmCov[b] = Math.Exp(sLrCov / mN);
                    bGmGap[b] = Math.Exp(sLrGap / mN);
                    bRedCovSpur[b] = sSpurO > 0.0 ? 100.0 * (1.0 - sSpurC / sSpurO) : 0.0;
                }
                Array.Sort(bGmCov);
                Array.Sort(bGmGap);
                Array.Sort(bRedCovSpur);
                int iLo = (int)Math.Floor(0.025 * (bootCount - 1));
                int iHi = (int)Math.Ceiling(0.975 * (bootCount - 1));

                double gmCov = Math.Exp(logRatioCovList.Average());
                double gmGap = Math.Exp(logRatioGapList.Average());
                double gmFixed3x = Math.Exp(logRatioFixed3xList.Average());
                double sumC = candSpurList.Sum();
                double sumCovO = covOracleSpurList.Sum();
                double redSpurCov = sumCovO > 0.0 ? 100.0 * (1.0 - sumC / sumCovO) : 0.0;
                double sumGapO = gapOracleSpurList.Sum();
                double redSpurGap = sumGapO > 0.0 ? 100.0 * (1.0 - sumC / sumGapO) : 0.0;

                // Exact two-sided sign test p-value.
                int totSign = bWinsCov + bLossesCov;
                double pSign = 1.0;
                if (totSign > 0) {
                    int kMin = Math.Min(bWinsCov, bLossesCov);
                    double[] logF = new double[totSign + 1];
                    for (int i = 1; i <= totSign; ++i) logF[i] = logF[i - 1] + Math.Log(i);
                    double pOne = 0.0, logH = -totSign * Math.Log(2.0);
                    for (int k = 0; k <= kMin; ++k) pOne += Math.Exp(logF[totSign] - logF[k] - logF[totSign - k] + logH);
                    pSign = Math.Min(1.0, 2.0 * pOne);
                }

                sb.AppendLine($"### {subsetLabel} — `{candMethod}` (`n = {mN}`)");
                sb.AppendLine($"- **Interpolation support:** `CovFrac` bracketed `{covBracketed}/{mN}` (clamped `{covClamped}/{mN}`); `MaxGapDiag` bracketed `{gapBracketed}/{mN}` (clamped `{gapClamped}/{mN}`).");
                sb.AppendLine($"- **`gm((b + 1) / (b_LP_oracle + 1))` at matched `CovFrac`:** **`{gmCov:F3}`** (95% CI **`[{bGmCov[iLo]:F3}, {bGmCov[iHi]:F3}]`**; W/T/L = `{bWinsCov}/{bTiesCov}/{bLossesCov}`, sign-test `p = {pSign:E3}`).");
                sb.AppendLine($"- **`gm((b + 1) / (b_LP_oracle + 1))` at matched `MaxGapDiag`:** **`{gmGap:F3}`** (95% CI `[{bGmGap[iLo]:F3}, {bGmGap[iHi]:F3}]`).");
                sb.AppendLine($"- **Pooled `SpurB` reduction at matched `CovFrac`:** **`{redSpurCov:F1}%`** (95% CI **`[{bRedCovSpur[iLo]:F1}%, {bRedCovSpur[iHi]:F1}%]`**; sums `{sumC:F0}` vs `{sumCovO:F1}`); at matched `MaxGapDiag`: `{redSpurGap:F1}%` (sums `{sumC:F0}` vs `{sumGapO:F1}`).");
                sb.AppendLine($"- **Context vs fixed `LengthPrune3x`:** `gm((b + 1)/(b_LP3x + 1))` = `{gmFixed3x:F3}`.");
                sb.AppendLine();
            }

            sb.AppendLine("## Fine `0.5x` `LengthPrune` Oracle & 10,000-Resample Bootstrap Analysis");
            sb.AppendLine();
            AppendOracleAnalysis($"All Usable Models ({nTotal})", ids, PruningMethod.CarriedFlowGuarded);
            AppendOracleAnalysis($"Multi-Branch Subset (RawB >= 2, {multiIds.Length})", multiIds, PruningMethod.CarriedFlowGuarded);
            AppendOracleAnalysis($"Unguarded A/B — All Usable Models ({nTotal})", ids, PruningMethod.CarriedFlowExcl);
            AppendOracleAnalysis($"Unguarded A/B — Multi-Branch Subset ({multiIds.Length})", multiIds, PruningMethod.CarriedFlowExcl);

            if (!isGsoScans) {
                var focusIds = new[] { "985343", "1505021", "1601406", "128344" };
                if (focusIds.Any(id => dataByVar.ContainsKey((id, "clean", PruningMethod.RawVoronoi)))) {
                    sb.AppendLine("## Round 4 Coverage-Guard & Inward-Orientation Focus Cases (`985343 / 1505021 / 1601406 / 128344`)");
                    sb.AppendLine();
                    sb.AppendLine("| Model ID | `wall_med / delta` | `Raw` Clean `N/F/B` (`Cov%`) | Unguarded `CFE` Clean `N/F/B` (`Cov%`) | Guarded `CFG` Clean `N/F/B` (`Cov%`) | Guarded `CFG` `iso2x` `B` (`2SHaus%`) | `CFG` Clean `Betti` |");
                    sb.AppendLine("|---|---|---|---|---|---|---|");
                    foreach (string id in focusIds) {
                        if (!dataByVar.TryGetValue((id, "clean", PruningMethod.RawVoronoi), out var rC)) continue;
                        var mC = metaByVar[(id, "clean")];
                        var eC = dataByVar[(id, "clean", PruningMethod.CarriedFlowExcl)];
                        var gC = dataByVar[(id, "clean", PruningMethod.CarriedFlowGuarded)];
                        dataByVar.TryGetValue((id, "iso2x", PruningMethod.CarriedFlowGuarded), out var gI2);
                        string isoStr = gI2 != null ? $"`{gI2.Branches}` (`{100 * gI2.TwoSidedHausDiag:F2}%`)" : "n/a";
                        sb.AppendLine(string.Format(ci,
                            "| `{0}` | `{1:F2}` | `{2}/{3}/{4}` (`{5:F1}%`) | `{6}/{7}/{8}` (`{9:F1}%`) | `{10}/{11}/{12}` (`{13:F1}%`) | {14} | `({15},{16},{17})` |",
                            id, mC.WallMed / Math.Max(1e-12, mC.Delta),
                            rC.Nodes, rC.Faces, rC.Branches, 100 * rC.CovFrac,
                            eC.Nodes, eC.Faces, eC.Branches, 100 * eC.CovFrac,
                            gC.Nodes, gC.Faces, gC.Branches, 100 * gC.CovFrac,
                            isoStr, gC.Betti0, gC.Betti1, gC.Betti2));
                    }
                    sb.AppendLine();
                }
            }

            string reportText = sb.ToString();
            Console.WriteLine();
            Console.WriteLine(reportText);

            if (summaryMdPath != null) {
                Directory.CreateDirectory(Path.GetDirectoryName(Path.GetFullPath(summaryMdPath)));
                File.WriteAllText(summaryMdPath, reportText, new UTF8Encoding(false));
                Console.WriteLine($"\nWrote summary to {summaryMdPath}");
            }
            return (timeoutCount > 0 || canaryGateValid == false) ? 1 : 0;
        }
    }
}
