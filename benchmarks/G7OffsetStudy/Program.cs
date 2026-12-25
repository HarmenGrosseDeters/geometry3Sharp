using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Text.Json;
using g3;
using gs;

namespace G7OffsetStudy
{
    static class Program
    {
        static readonly (string id, string group)[] Models = {
            ("230153",  "thin"),
            ("44399",   "thin"),
            ("118679",  "thin"),
            ("44921",   "thin"),
            ("82378",   "thin"),
            ("560534",  "ordinary"),
            ("80370",   "ordinary"),
            ("1146188", "ordinary"),
            ("196209",  "ordinary"),
            ("78733",   "ordinary"),
        };

        static int Main(string[] args)
        {
            CultureInfo.DefaultThreadCurrentCulture = CultureInfo.InvariantCulture;
            if (args.Length > 0 && args[0] == "proto-verify")
                return Step4Runner.RunVerifySuite();
            string defaultMeshDir = Path.Combine(Path.GetTempPath(), "g7_models", "meshes");
            if (args.Length > 0 && args[0] == "proto-bench") {
                string bMeshDir = args.Length > 1 ? args[1] : defaultMeshDir;
                string bFilter = args.Length > 2 ? args[2] : "";
                string bOut = args.Length > 3 ? args[3] : Path.Combine(Path.GetTempPath(), "g7_step4_bench.jsonl");
                bool bAppend = args.Length > 4 && args[4] == "append";
                return Step4Runner.RunRealModelBench(bMeshDir, bFilter, bOut, bAppend);
            }
            if (args.Length > 0 && args[0] == "proto-bench3") {
                string bMeshDir = args.Length > 1 ? args[1] : defaultMeshDir;
                string bFilter = args.Length > 2 ? args[2] : "";
                string bOut = args.Length > 3 ? args[3] : Path.Combine(Path.GetTempPath(), "g7_step4_bench3.jsonl");
                string bMeshOut = args.Length > 4 ? args[4] : Path.Combine(Path.GetTempPath(), "g7_eval_meshes");
                bool bAppend = args.Length > 5 && args[5] == "append";
                return Step4Runner.RunRealModelBench3(bMeshDir, bFilter, bOut, bMeshOut, bAppend);
            }
            if (args.Length > 0 && args[0] == "pretest-analyze") {
                string pMeshDir = args.Length > 1 ? args[1] : defaultMeshDir;
                return Step4Runner.RunPretestAnalysis(pMeshDir);
            }
            string meshDir = args.Length > 0 ? args[0] : defaultMeshDir;
            string filterId = args.Length > 1 ? args[1] : "";
            string outJsonl = args.Length > 2 ? args[2] : Path.Combine(Path.GetTempPath(), "g7_step3_results.jsonl");

            Console.WriteLine("G7 Step 3 Exact Query Counting Study (10 real Thingi10K models: 5 thin, 5 ordinary; 0.5% Outward & Inward)");
            Console.WriteLine($"Mesh dir: {meshDir}");
            Console.WriteLine();

            var summaryRows = new List<Dictionary<string, object>>();
            using var writer = new StreamWriter(outJsonl, append: false);

            bool cplusOnly = false;
            if (filterId.StartsWith("cplus:")) {
                cplusOnly = true;
                filterId = filterId.Substring("cplus:".Length);
            }
            var filterSet = string.IsNullOrEmpty(filterId) ? null : new HashSet<string>(filterId.Split(','));
            foreach (var (id, group) in Models) {
                if (filterSet != null && !filterSet.Contains(id) && !filterSet.Contains(group)) continue;
                string path = Path.Combine(meshDir, id + ".stl");
                if (!File.Exists(path)) {
                    Console.WriteLine($"MISSING: {path}");
                    return 1;
                }
                DMesh3 input = StandardMeshReader.ReadMesh(path);
                double diag = input.CachedBounds.DiagonalLength;

                foreach (bool outward in new[] { true, false }) {
                    string mode = outward ? "Outward" : "Inward";
                    double d = (outward ? 1.0 : -1.0) * 0.005 * diag;
                    Console.WriteLine($"=== {group.ToUpper()} {id} ({input.TriangleCount} tris) {mode} 0.5% ===");
                    var row = RunCase(id, group, input, d, mode, cplusOnly);
                    summaryRows.Add(row);
                    writer.WriteLine(JsonSerializer.Serialize(row));
                    writer.Flush();
                }
            }

            if (!cplusOnly) PrintSummaryTable(summaryRows);
            else PrintCPlusSummaryTable(summaryRows);
            return 0;
        }

        static Dictionary<string, object> RunCase(string id, string group, DMesh3 input, double d, string mode, bool cplusOnly = false)
        {
            // 1. Run Today's unmodified MeshOffset (RefineMissingSurface=false, CheckMissingSurface=true, default RelativeCellSize=0.25)
            //    with exact CountingTree hooks per phase!
            CountingTree inputTree = null;
            CountingTree resMissingTree = null;
            var phaseSnapshots = new Dictionary<string, QuerySnapshot>();
            QuerySnapshot prevSnap = default;

            DMesh3 capMesh = null;
            DMeshAABBTree3 capTree = null;
            DMesh3 capResult = null;
            double capD = 0, capH = 0, capTol = 0, capWayBack = 0;
            Vector3d capOrigin = Vector3d.Zero;
            int capNx = 0, capNy = 0, capNz = 0;

            MeshOffset.BandEvaluationsForTests = 0;
            MeshOffset.NearbyAnswersForTests = 0;
            MeshOffset.StudyBandEvals = 0;
            MeshOffset.StudyTrackBandEvals = true;

            var op = new MeshOffset(input, d) {
                RelativeCellSize = 0.25,
                MaxStoredNodes = 20000000,
                CheckMissingSurface = true,
                RefineMissingSurface = false,
                UseParallel = true,
                StudyTreeFactory = (m, isRes) => {
                    var ct = new CountingTree(m, true);
                    if (!isRes) inputTree = ct;
                    return ct;
                },
                StudyPhaseHook = (name) => {
                    if (inputTree == null) return;
                    var now = inputTree.Snapshot();
                    phaseSnapshots[name] = now - prevSnap;
                    prevSnap = now;
                },
                StudyCaptureHook = (m, t, r, ds, hs, orig, nx, ny, nz, tol, wb) => {
                    capMesh = m; capTree = t; capResult = r != null ? new DMesh3(r, false, MeshComponents.None) : null;
                    capD = ds; capH = hs; capOrigin = orig;
                    capNx = nx; capNy = ny; capNz = nz; capTol = tol; capWayBack = wb;
                }
            };

            MeshOffset.StudyResultTreeFactory = (rm) => {
                resMissingTree = new CountingTree(rm, true);
                return resMissingTree;
            };
            var swBase = Stopwatch.StartNew();
            try {
                op.Compute();
            } finally {
                MeshOffset.StudyResultTreeFactory = null;
                MeshOffset.StudyTrackBandEvals = false;
            }
            swBase.Stop();

            long baseBandEvals = MeshOffset.StudyBandEvals;
            long baseBandNearby = MeshOffset.NearbyAnswersForTests;

            QuerySnapshot GetPhase(string k) => phaseSnapshots.TryGetValue(k, out var s) ? s : default;
            var pGrid = GetPhase("sparse");
            if (pGrid.TotalCalls == 0) {
                var pd = GetPhase("distance"); var ps = GetPhase("signs");
                pGrid = new QuerySnapshot { FindNearest = pd.FindNearest + ps.FindNearest, IsInside = pd.IsInside + ps.IsInside };
            }
            var pEmptyProof = GetPhase("emptycubes");
            var pContour = GetPhase("contour");
            var pBand = GetPhase("band");
            var pMissingIn = GetPhase("missing");
            var pMissingRes = resMissingTree != null ? resMissingTree.Snapshot() : default;

            long baseQ1 = pGrid.FindNearest + pGrid.IsInside + pEmptyProof.FindNearest + pEmptyProof.IsInside;
            long baseQ2 = pContour.FindNearest + pContour.IsInside;
            // Band: exact tree calls = FindNearest + DoTraversal + IsInside (includes Nearby.fill + misses)
            long baseQ3_Tree = pBand.FindNearest + pBand.DoTraversal + pBand.IsInside;
            long baseQ3_Evals = Math.Max(baseBandEvals, baseQ3_Tree);
            long baseQ4 = pMissingIn.FindNearest + pMissingIn.IsInside + pMissingRes.FindNearest + pMissingRes.IsInside;
            long baseRays = pGrid.IsInside + pContour.IsInside + pBand.IsInside + pMissingIn.IsInside + pMissingRes.IsInside;

            long baseTotalEvals = baseQ1 + baseQ2 + baseQ3_Evals + baseQ4;
            long baseTotalTree = baseQ1 + baseQ2 + baseQ3_Tree + baseQ4;

            // Calibrate average BoxTests + TriTests per single FindNearestTriangle on this mesh (2,000 surface-band points)
            double avgPointWork = 1.0;
            if (inputTree != null && capMesh != null) {
                long sampleBoxes = 0, sampleTris = 0;
                int nSamp = 0;
                if (capResult != null && capResult.VertexCount > 0) {
                    int step = Math.Max(1, capResult.VertexCount / 2000);
                    int idx = 0;
                    foreach (int vid in capResult.VertexIndices()) {
                        if ((idx++ % step) != 0) continue;
                        inputTree.FindNearestWithWork(capResult.GetVertex(vid), out _, Math.Abs(capD) + 2 * capH, ref sampleBoxes, ref sampleTris);
                        nSamp++;
                    }
                } else {
                    int step = Math.Max(1, capMesh.VertexCount / 1000);
                    int idx = 0;
                    foreach (int vid in capMesh.VertexIndices()) {
                        if ((idx++ % step) != 0) continue;
                        inputTree.FindNearestWithWork(capMesh.GetVertex(vid), out _, Math.Abs(capD) + 2 * capH, ref sampleBoxes, ref sampleTris);
                        nSamp++;
                    }
                }
                if (nSamp > 0) avgPointWork = (double)(sampleBoxes + sampleTris) / nSamp;
            }

            Console.WriteLine(
                $"  TODAY: status={op.ResultStatus} tris={op.Result?.TriangleCount ?? 0} sparse={op.UsedSparseGrid} " +
                $"cert={op.BandCertified} complete={op.SurfaceComplete} ms={swBase.ElapsedMilliseconds} " +
                $"Q_evals={baseTotalEvals:N0} (Q1={baseQ1:N0} Q2={baseQ2:N0} Q3={baseQ3_Evals:N0}[tree={baseQ3_Tree:N0}] Q4={baseQ4:N0} rays={baseRays}) " +
                $"avgPtWork={avgPointWork:F1}");

            var row = new Dictionary<string, object> {
                ["id"] = id, ["group"] = group, ["mode"] = mode, ["in_tris"] = input.TriangleCount,
                ["status"] = op.ResultStatus.ToString(),
                ["res_tris"] = op.Result?.TriangleCount ?? 0,
                ["base_ms"] = swBase.ElapsedMilliseconds,
                ["base_cert"] = op.BandCertified,
                ["base_complete"] = op.SurfaceComplete,
                ["base_Q1"] = baseQ1, ["base_Q2"] = baseQ2,
                ["base_Q3_evals"] = baseQ3_Evals, ["base_Q3_tree"] = baseQ3_Tree,
                ["base_Q4"] = baseQ4, ["base_rays"] = baseRays,
                ["base_total_evals"] = baseTotalEvals, ["base_total_tree"] = baseTotalTree,
                ["avg_pt_work"] = Math.Round(avgPointWork, 2)
            };

            if (capMesh == null || inputTree == null || op.ResultStatus != MeshOffset.Status.Success) {
                // Empty inset or failed: also check how quickly B and C prune Empty if capMesh exists!
                if (capMesh != null && inputTree != null && op.ResultStatus == MeshOffset.Status.Empty) {
                    inputTree.ResetCounts();
                    double nearE = Math.Max(0.5 * capTol, capTol - capWayBack);
                    var resB = DesignBCounter.Run(capMesh, inputTree, null, capD, capH, capOrigin, capNx, capNy, capNz, capTol, nearE, 0, 0, kMax: 4);
                    inputTree.ResetCounts();
                    var resC = DesignCCounter.Run(capMesh, inputTree, null, capD, capH, capOrigin, capNx, capNy, capNz, capTol, nearE, 0, 0, kStop: 4);
                    Console.WriteLine($"  EMPTY-PRUNE: B Q={resB.Q_Total_Evals:N0} ({(double)resB.Q_Total_Evals / Math.Max(1, baseTotalEvals):F2}x), C Q={resC.Q_Total_Evals:N0} ({(double)resC.Q_Total_Evals / Math.Max(1, baseTotalEvals):F2}x)");
                    row["B_total_evals"] = resB.Q_Total_Evals;
                    row["C_total_evals"] = resC.Q_Total_Evals;
                }
                return row;
            }

            double near = Math.Max(0.5 * capTol, capTol - capWayBack);

            if (cplusOnly) {
                inputTree.ResetCounts();
                var resC4f = DesignCCounter.Run(capMesh, inputTree, capResult, capD, capH, capOrigin, capNx, capNy, capNz, capTol, near, baseQ3_Evals, baseQ3_Tree, kStop: 4);
                double rC4f_ev = (double)resC4f.Q_Total_Evals / Math.Max(1, baseTotalEvals);
                double rC4f_tr = (double)resC4f.Q_Total_Tree / Math.Max(1, baseTotalTree);
                double wC4f_m = resC4f.WalksAttempted > 0 ? (double)(resC4f.WalkBoxTests_Meta + resC4f.WalkTriTests_Meta) / resC4f.WalksAttempted : 0;
                double c4fWorkM = (resC4f.Q_Total_Tree - resC4f.Q1_Test) + resC4f.Q1_Test * (wC4f_m / Math.Max(1.0, avgPointWork));
                Console.WriteLine(
                    $"  DESIGN C(k4): Q_ev={resC4f.Q_Total_Evals:N0} ({rC4f_ev:F3}x) Q_tr={resC4f.Q_Total_Tree:N0} ({rC4f_tr:F3}x) workMeta={c4fWorkM / Math.Max(1, baseTotalTree):F3}x " +
                    $"[Q1={resC4f.Q1_Prune + resC4f.Q1_Test + resC4f.Q1_Nodes:N0} Q2={resC4f.Q2_Hermite:N0} Q3={resC4f.Q3_Band_Evals:N0} Q4={resC4f.Q4_Missing:N0} rays={resC4f.Q_Total_Rays}] " +
                    $"walkW={wC4f_m:F0} audit(emp={resC4f.AuditEmptyViolations},slb={resC4f.AuditSlabViolations}) leaves=[{string.Join(",", resC4f.LeafCountByLevel)}]");

                inputTree.ResetCounts();
                var resC3f = DesignCCounter.Run(capMesh, inputTree, capResult, capD, capH, capOrigin, capNx, capNy, capNz, capTol, near, baseQ3_Evals, baseQ3_Tree, kStop: 3);
                double rC3f_ev = (double)resC3f.Q_Total_Evals / Math.Max(1, baseTotalEvals);
                double rC3f_tr = (double)resC3f.Q_Total_Tree / Math.Max(1, baseTotalTree);
                double wC3f_m = resC3f.WalksAttempted > 0 ? (double)(resC3f.WalkBoxTests_Meta + resC3f.WalkTriTests_Meta) / resC3f.WalksAttempted : 0;
                double c3fWorkM = (resC3f.Q_Total_Tree - resC3f.Q1_Test) + resC3f.Q1_Test * (wC3f_m / Math.Max(1.0, avgPointWork));
                Console.WriteLine(
                    $"  DESIGN C(k3): Q_ev={resC3f.Q_Total_Evals:N0} ({rC3f_ev:F3}x) Q_tr={resC3f.Q_Total_Tree:N0} ({rC3f_tr:F3}x) workMeta={c3fWorkM / Math.Max(1, baseTotalTree):F3}x " +
                    $"[Q1={resC3f.Q1_Prune + resC3f.Q1_Test + resC3f.Q1_Nodes:N0} Q2={resC3f.Q2_Hermite:N0} Q3={resC3f.Q3_Band_Evals:N0} Q4={resC3f.Q4_Missing:N0} rays={resC3f.Q_Total_Rays}] " +
                    $"audit(emp={resC3f.AuditEmptyViolations},slb={resC3f.AuditSlabViolations}) leaves=[{string.Join(",", resC3f.LeafCountByLevel)}]");

                row["C4_Q_ev"] = resC4f.Q_Total_Evals; row["C4_ratio_ev"] = Math.Round(rC4f_ev, 4);
                row["C4_Q_tr"] = resC4f.Q_Total_Tree; row["C4_ratio_tr"] = Math.Round(rC4f_tr, 4);
                row["C4_work_meta"] = Math.Round(c4fWorkM / Math.Max(1, baseTotalTree), 4);
                row["C4_audit_emp"] = resC4f.AuditEmptyViolations; row["C4_audit_slb"] = resC4f.AuditSlabViolations;
                row["C4_Q1"] = resC4f.Q1_Prune + resC4f.Q1_Test + resC4f.Q1_Nodes;
                row["C4_Q2"] = resC4f.Q2_Hermite; row["C4_Q3_ev"] = resC4f.Q3_Band_Evals;
                row["C4_Q3_tr"] = resC4f.Q3_Band_Tree; row["C4_Q4"] = resC4f.Q4_Missing; row["C4_rays"] = resC4f.Q_Total_Rays;

                row["CP4_ratio_ev"] = Math.Round(rC4f_ev, 4); row["CP4_ratio_tr"] = Math.Round(rC4f_tr, 4);
                row["CP4_work_meta"] = Math.Round(c4fWorkM / Math.Max(1, baseTotalTree), 4);
                row["CP4_audit_emp"] = resC4f.AuditEmptyViolations; row["CP4_audit_slb"] = resC4f.AuditSlabViolations;

                row["C3_Q_ev"] = resC3f.Q_Total_Evals; row["C3_ratio_ev"] = Math.Round(rC3f_ev, 4);
                row["C3_Q_tr"] = resC3f.Q_Total_Tree; row["C3_ratio_tr"] = Math.Round(rC3f_tr, 4);
                row["C3_work_meta"] = Math.Round(c3fWorkM / Math.Max(1, baseTotalTree), 4);
                row["CP3_ratio_ev"] = Math.Round(rC3f_ev, 4); row["CP3_ratio_tr"] = Math.Round(rC3f_tr, 4);
                row["CP3_work_meta"] = Math.Round(c3fWorkM / Math.Max(1, baseTotalTree), 4);
                return row;
            }

            // 2. Design A Counter (Hardened)
            inputTree.ResetCounts();
            var resA = DesignACounter.Run(capMesh, inputTree, capResult, capD, capH, capTol, baseQ3_Evals, baseQ4);
            double rA_up = (double)resA.Q_Total_Up / Math.Max(1, baseTotalEvals);
            double rA_unmod = (double)resA.Q_Total_Unmod / Math.Max(1, baseTotalEvals);
            Console.WriteLine(
                $"  DESIGN A: V_A2={resA.V_A2:N0} (A1={resA.V_A1:N0}, DC={resA.V_DC:N0}) sharp45={resA.SharpCreasePct45:F1}% " +
                $"delUs={resA.DelaunayUsPerVtx:F0} tets/v={resA.NewTetsPerVtx:F1} prune={resA.WitnessPruneFrac:P0} " +
                $"Q_up={resA.Q_Total_Up:N0} ({rA_up:F3}x) Q_unmod={resA.Q_Total_Unmod:N0} ({rA_unmod:F3}x) " +
                $"estDel4c={resA.EstDelaunayMs_4Core:F0}ms over32h={resA.TrisOver32h:N0}");

            // 3. Design B Counter (Hardened Single-Sheet + Slab2 diagnostic)
            inputTree.ResetCounts();
            var resB4 = DesignBCounter.Run(capMesh, inputTree, capResult, capD, capH, capOrigin, capNx, capNy, capNz, capTol, near, baseQ3_Evals, baseQ3_Tree, kMax: 4);
            double rB_ev = (double)resB4.Q_Total_Evals / Math.Max(1, baseTotalEvals);
            double rB_tr = (double)resB4.Q_Total_Tree / Math.Max(1, baseTotalTree);
            double walkWorkB_plain = resB4.WalksAttempted > 0 ? (double)(resB4.WalkBoxTests_Plain + resB4.WalkTriTests_Plain) / resB4.WalksAttempted : 0;
            double walkWorkB_meta = resB4.WalksAttempted > 0 ? (double)(resB4.WalkBoxTests_Meta + resB4.WalkTriTests_Meta) / resB4.WalksAttempted : 0;
            double bWorkEqPlain = (resB4.Q_Total_Tree - resB4.Q1_Test) + resB4.Q1_Test * (walkWorkB_plain / Math.Max(1.0, avgPointWork));
            double bWorkEqMeta = (resB4.Q_Total_Tree - resB4.Q1_Test) + resB4.Q1_Test * (walkWorkB_meta / Math.Max(1.0, avgPointWork));
            Console.WriteLine(
                $"  DESIGN B: Q_ev={resB4.Q_Total_Evals:N0} ({rB_ev:F3}x) Q_tr={resB4.Q_Total_Tree:N0} ({rB_tr:F3}x) " +
                $"workPlain={bWorkEqPlain / Math.Max(1, baseTotalTree):F3}x workMeta={bWorkEqMeta / Math.Max(1, baseTotalTree):F3}x " +
                $"[Q1={resB4.Q1_Prune + resB4.Q1_Test + resB4.Q1_Nodes:N0} Q2={resB4.Q2_Hermite:N0} Q3={resB4.Q3_Band_Evals:N0} Q4={resB4.Q4_Missing:N0} rays={resB4.Q_Total_Rays}] " +
                $"walkW={walkWorkB_plain:F0}/{walkWorkB_meta:F0} slab2Diag={resB4.Slab2DiagnosticHits} " +
                $"audit(emp={resB4.AuditEmptyViolations},slb={resB4.AuditSlabViolations}) " +
                $"leaves=[{string.Join(",", resB4.LeafCountByLevel)}]");

            // 4. Design C Counter (Hardened, kStop=4 AND kStop=3)
            inputTree.ResetCounts();
            var resC4 = DesignCCounter.Run(capMesh, inputTree, capResult, capD, capH, capOrigin, capNx, capNy, capNz, capTol, near, baseQ3_Evals, baseQ3_Tree, kStop: 4);
            double rC4_ev = (double)resC4.Q_Total_Evals / Math.Max(1, baseTotalEvals);
            double rC4_tr = (double)resC4.Q_Total_Tree / Math.Max(1, baseTotalTree);
            double walkWorkC_plain = resC4.WalksAttempted > 0 ? (double)(resC4.WalkBoxTests_Plain + resC4.WalkTriTests_Plain) / resC4.WalksAttempted : 0;
            double walkWorkC_meta = resC4.WalksAttempted > 0 ? (double)(resC4.WalkBoxTests_Meta + resC4.WalkTriTests_Meta) / resC4.WalksAttempted : 0;
            double cWorkEqPlain = (resC4.Q_Total_Tree - resC4.Q1_Test) + resC4.Q1_Test * (walkWorkC_plain / Math.Max(1.0, avgPointWork));
            double cWorkEqMeta = (resC4.Q_Total_Tree - resC4.Q1_Test) + resC4.Q1_Test * (walkWorkC_meta / Math.Max(1.0, avgPointWork));
            Console.WriteLine(
                $"  DESIGN C(k4): Q_ev={resC4.Q_Total_Evals:N0} ({rC4_ev:F3}x) Q_tr={resC4.Q_Total_Tree:N0} ({rC4_tr:F3}x) " +
                $"workPlain={cWorkEqPlain / Math.Max(1, baseTotalTree):F3}x workMeta={cWorkEqMeta / Math.Max(1, baseTotalTree):F3}x " +
                $"[Q1={resC4.Q1_Prune + resC4.Q1_Test + resC4.Q1_Nodes:N0} Q2={resC4.Q2_Hermite:N0} Q3={resC4.Q3_Band_Evals:N0} Q4={resC4.Q4_Missing:N0} rays={resC4.Q_Total_Rays}] " +
                $"walkW={walkWorkC_plain:F0}/{walkWorkC_meta:F0} bfs={resC4.BfsTrisVisited:N0} " +
                $"audit(emp={resC4.AuditEmptyViolations},slb={resC4.AuditSlabViolations}) " +
                $"leaves=[{string.Join(",", resC4.LeafCountByLevel)}]");

            inputTree.ResetCounts();
            var resC3 = DesignCCounter.Run(capMesh, inputTree, capResult, capD, capH, capOrigin, capNx, capNy, capNz, capTol, near, baseQ3_Evals, baseQ3_Tree, kStop: 3);
            double rC3_ev = (double)resC3.Q_Total_Evals / Math.Max(1, baseTotalEvals);
            double rC3_tr = (double)resC3.Q_Total_Tree / Math.Max(1, baseTotalTree);
            Console.WriteLine(
                $"  DESIGN C(k3): Q_ev={resC3.Q_Total_Evals:N0} ({rC3_ev:F3}x) Q_tr={resC3.Q_Total_Tree:N0} ({rC3_tr:F3}x) " +
                $"audit(emp={resC3.AuditEmptyViolations},slb={resC3.AuditSlabViolations}) " +
                $"leaves=[{string.Join(",", resC3.LeafCountByLevel)}]");

            row["A_V2"] = resA.V_A2; row["A_Q_up"] = resA.Q_Total_Up; row["A_ratio_up"] = Math.Round(rA_up, 4);
            row["A_Q_unmod"] = resA.Q_Total_Unmod; row["A_ratio_unmod"] = Math.Round(rA_unmod, 4);
            row["A_est_del4c_ms"] = Math.Round(resA.EstDelaunayMs_4Core, 1); row["A_over32h"] = resA.TrisOver32h;

            row["B_Q_ev"] = resB4.Q_Total_Evals; row["B_ratio_ev"] = Math.Round(rB_ev, 4);
            row["B_Q_tr"] = resB4.Q_Total_Tree; row["B_ratio_tr"] = Math.Round(rB_tr, 4);
            row["B_work_plain"] = Math.Round(bWorkEqPlain / Math.Max(1, baseTotalTree), 4);
            row["B_work_meta"] = Math.Round(bWorkEqMeta / Math.Max(1, baseTotalTree), 4);
            row["B_audit_emp"] = resB4.AuditEmptyViolations; row["B_audit_slb"] = resB4.AuditSlabViolations;
            row["B_slab2_diag"] = resB4.Slab2DiagnosticHits;

            row["C4_Q_ev"] = resC4.Q_Total_Evals; row["C4_ratio_ev"] = Math.Round(rC4_ev, 4);
            row["C4_Q_tr"] = resC4.Q_Total_Tree; row["C4_ratio_tr"] = Math.Round(rC4_tr, 4);
            row["C4_work_plain"] = Math.Round(cWorkEqPlain / Math.Max(1, baseTotalTree), 4);
            row["C4_work_meta"] = Math.Round(cWorkEqMeta / Math.Max(1, baseTotalTree), 4);
            row["C4_audit_emp"] = resC4.AuditEmptyViolations; row["C4_audit_slb"] = resC4.AuditSlabViolations;

            row["C3_Q_ev"] = resC3.Q_Total_Evals; row["C3_ratio_ev"] = Math.Round(rC3_ev, 4);
            row["C3_Q_tr"] = resC3.Q_Total_Tree; row["C3_ratio_tr"] = Math.Round(rC3_tr, 4);

            return row;
        }

        static void PrintCPlusSummaryTable(List<Dictionary<string, object>> rows)
        {
            Console.WriteLine();
            Console.WriteLine("================ DESIGN C+ SUMMARY TABLE ================");
            Console.WriteLine("| Group | Model | Mode | Base Q_ev | CP4_ev | CP4_tr | CP4_wM | CP3_ev | CP3_tr | CP3_wM | Audit(emp/slb) |");
            Console.WriteLine("|---|---|---|---:|---:|---:|---:|---:|---:|---:|---|");
            var succ = rows.Where(r => (string)r["status"] == "Success").ToList();
            foreach (var r in succ) {
                Console.WriteLine(
                    $"| {r["group"]} | {r["id"]} | {r["mode"]} | {Convert.ToInt64(r["base_total_evals"]):N0} | " +
                    $"{r["CP4_ratio_ev"]:F3}x | {r["CP4_ratio_tr"]:F3}x | {r["CP4_work_meta"]:F3}x | " +
                    $"{r["CP3_ratio_ev"]:F3}x | {r["CP3_ratio_tr"]:F3}x | {r["CP3_work_meta"]:F3}x | " +
                    $"{r["CP4_audit_emp"]}/{r["CP4_audit_slb"]} |");
            }
        }

        static void PrintSummaryTable(List<Dictionary<string, object>> rows)
        {
            Console.WriteLine();
            Console.WriteLine("================ STEP 3 SUMMARY TABLE (ALL SUCCESS CASES) ================");
            Console.WriteLine("| Group | Model | Mode | Base Q_ev | A_up | B_ev | B_tr | B_wM | C4_ev | C4_tr | C4_wM | C3_ev | Audit(B/C) |");
            Console.WriteLine("|---|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---|");
            var succ = rows.Where(r => (string)r["status"] == "Success").ToList();
            foreach (var r in succ) {
                Console.WriteLine(
                    $"| {r["group"]} | {r["id"]} | {r["mode"]} | {Convert.ToInt64(r["base_total_evals"]):N0} | " +
                    $"{r["A_ratio_up"]:F3}x | {r["B_ratio_ev"]:F3}x | {r["B_ratio_tr"]:F3}x | {r["B_work_meta"]:F3}x | " +
                    $"{r["C4_ratio_ev"]:F3}x | {r["C4_ratio_tr"]:F3}x | {r["C4_work_meta"]:F3}x | {r["C3_ratio_ev"]:F3}x | " +
                    $"{r["B_audit_emp"]}/{r["C4_audit_emp"]} |");
            }
            foreach (string grp in new[] { "thin", "ordinary" }) {
                var sub = succ.Where(r => (string)r["group"] == grp).ToList();
                if (sub.Count == 0) continue;
                double Med(string key) {
                    var xs = sub.Select(r => Convert.ToDouble(r[key])).OrderBy(v => v).ToList();
                    return xs[xs.Count / 2];
                }
                double SumRatio(string qKey, string bKey) {
                    double num = sub.Sum(r => Convert.ToDouble(r[qKey]));
                    double den = sub.Sum(r => Convert.ToDouble(r[bKey]));
                    return den > 0 ? num / den : 0;
                }
                Console.WriteLine(
                    $"SUMMARY [{grp.ToUpper()}, n={sub.Count}]: " +
                    $"A_up med={Med("A_ratio_up"):F3}x (tot={SumRatio("A_Q_up", "base_total_evals"):F3}x) | " +
                    $"B med={Med("B_ratio_ev"):F3}x (tot_ev={SumRatio("B_Q_ev", "base_total_evals"):F3}x, tot_tr={SumRatio("B_Q_tr", "base_total_tree"):F3}x, med_wM={Med("B_work_meta"):F3}x) | " +
                    $"C4 med={Med("C4_ratio_ev"):F3}x (tot_ev={SumRatio("C4_Q_ev", "base_total_evals"):F3}x, tot_tr={SumRatio("C4_Q_tr", "base_total_tree"):F3}x, med_wM={Med("C4_work_meta"):F3}x) | " +
                    $"C3 med={Med("C3_ratio_ev"):F3}x (tot_ev={SumRatio("C3_Q_ev", "base_total_evals"):F3}x)");
            }
        }
    }
}
