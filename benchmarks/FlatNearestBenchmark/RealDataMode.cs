// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
// real-data-run.yml (kind: bench) mode for FlatNearestBenchmark (#3369).
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.IO;
using System.Linq;
using g3;
using gs;

static partial class Program
{
    static bool RunRealDataCanary(out string detail)
    {
        // 1. Exact known answer on [-1, 1]^3 cube and default-off check.
        var cube = new TrivialBox3Generator { Box = new Box3d(Vector3d.Zero, Vector3d.One) }.Generate().MakeDMesh();
        var treeOff = new DMeshAABBTree3(cube, true);
        if (treeOff.UseFlatNearest || treeOff.FlatNearestMemoryBytes != 0) {
            detail = "UseFlatNearest must default to false with 0 bytes allocated";
            return false;
        }
        var treeOn = new DMeshAABBTree3(cube, true) { UseFlatNearest = true };
        treeOn.EnsureFlatNearestBuilt();

        Vector3d pKnown = new Vector3d(2.0, 0.0, 0.0);
        int tidOff = treeOff.FindNearestTriangle(pKnown, out double dOff);
        int tidOn = treeOn.FindNearestTriangle(pKnown, out double dOn);
        if (tidOff < 0 || tidOff != tidOn || BitConverter.DoubleToInt64Bits(dOff) != BitConverter.DoubleToInt64Bits(dOn)
            || Math.Abs(dOn - 1.0) > 1e-12) {
            detail = $"cube known query mismatch: off=({tidOff},{dOff:R}) on=({tidOn},{dOn:R})";
            return false;
        }

        // 2. Deep exponentially spaced tree (> 256 build stack and > 128 query stack), unfiltered and filtered.
        var rng = new Random(20261227);
        var deep = new DMesh3();
        const int nDeep = 350;
        for (int k = 0; k < nDeep; ++k) {
            double s = Math.Pow(2.0, k - 150);
            Vector3d c = new Vector3d(s, 0, 0);
            int va = deep.AppendVertex(c + (2.0 * s) * new Vector3d(rng.NextDouble() - 0.5, rng.NextDouble() - 0.5, rng.NextDouble() - 0.5));
            int vb = deep.AppendVertex(c + (2.0 * s) * new Vector3d(rng.NextDouble() - 0.5, rng.NextDouble() - 0.5, rng.NextDouble() - 0.5));
            int vd = deep.AppendVertex(c + (2.0 * s) * new Vector3d(rng.NextDouble() - 0.5, rng.NextDouble() - 0.5, rng.NextDouble() - 0.5));
            deep.AppendTriangle(va, vb, vd);
        }
        var dOffTree = new DMeshAABBTree3(deep, false) { TopDownLeafMaxTriCount = 1 };
        dOffTree.Build(DMeshAABBTree3.BuildStrategy.TopDownMidpoint);
        var dOnTree = new DMeshAABBTree3(deep, false) { TopDownLeafMaxTriCount = 1, UseFlatNearest = true };
        dOnTree.Build(DMeshAABBTree3.BuildStrategy.TopDownMidpoint);
        dOnTree.EnsureFlatNearestBuilt();

        int checkedQ = 0;
        for (int pass = 0; pass < 2; ++pass) {
            Func<int, bool> flt = pass == 0 ? null : (tid => (tid % 5) == 0);
            dOffTree.TriangleFilterF = flt;
            dOnTree.TriangleFilterF = flt;
            for (int k = 0; k < nDeep; k += 5) {
                double s = Math.Pow(2.0, k - 150);
                Vector3d q = new Vector3d(s * (rng.NextDouble() * 2.0 - 0.5), s * (rng.NextDouble() - 0.5), s * (rng.NextDouble() - 0.5));
                int a = dOffTree.FindNearestTriangle(q, out double da);
                int b = dOnTree.FindNearestTriangle(q, out double db);
                if (a != b || BitConverter.DoubleToInt64Bits(da) != BitConverter.DoubleToInt64Bits(db)) {
                    detail = $"deep tree mismatch pass={pass} k={k}";
                    return false;
                }
                checkedQ++;
            }
        }

        detail = $"cube_d2=1.0 deep_checked={checkedQ} mismatches=0";
        return true;
    }

    static int RunRealData(string dataDir, int qCount, int rounds, bool runOffset)
    {
        if (!RunRealDataCanary(out string canaryDetail)) {
            Console.WriteLine($"CANARY FAIL: {canaryDetail}");
            return 1;
        }
        Console.WriteLine($"CANARY PASS ({canaryDetail})");

        if (!Directory.Exists(dataDir)) {
            Console.WriteLine("REAL-DATA SUMMARY: cases=0 passed=0");
            return 1;
        }

        string[] files = Directory.GetFiles(dataDir, "thingi_*")
            .OrderBy(p => Path.GetFileName(p), StringComparer.Ordinal)
            .ToArray();

        int halfCores = Math.Max(1, Environment.ProcessorCount / 2);
        Console.WriteLine($"# FlatNearestBenchmark real-data ({files.Length} files, Q={qCount}, rounds={rounds}, threads=1/{halfCores}, offset={runOffset})");
        Console.WriteLine("| file | tris | 1T-warm | 1T-ctrl | MT-warm | MT-ctrl | copy/build | B/tri | worst-case | wc-ctrl | offset-status | offset-delta | off-ctrl | status |");
        Console.WriteLine("|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---|---:|---:|---|");

        var pct1W = new List<double>();
        var ctrl1W = new List<double>();
        var pctMW = new List<double>();
        var ctrlMW = new List<double>();
        var copyPcts = new List<double>();
        var bPerTriAll = new List<double>();
        var wcPcts = new List<double>();
        var wcCtrls = new List<double>();
        var offSuccessPcts = new List<double>();
        var offSuccessCtrls = new List<double>();
        var offOtherPcts = new List<double>();

        long sink = 0;
        int passed = 0;

        for (int fi = 0; fi < files.Length; ++fi) {
            string path = files[fi];
            string name = Path.GetFileName(path);
            try {
                DMesh3 mesh = StandardMeshReader.ReadMergedMesh(path);
                if (mesh == null || mesh.TriangleCount == 0) {
                    Console.WriteLine($"| {name} | 0 | - | - | - | - | - | - | - | - | - | - | - | FAIL_READ |");
                    continue;
                }

                // Build + flat-copy timing & memory (3 rounds after 1 warmup)
                int buildRounds = Math.Min(rounds, 3);
                {
                    var warm = new DMeshAABBTree3(mesh, true) { UseFlatNearest = true };
                    warm.EnsureFlatNearestBuilt();
                }
                double[] tBuild = new double[buildRounds];
                double[] tCopy = new double[buildRounds];
                long flatBytes = 0;
                for (int r = 0; r < buildRounds; ++r) {
                    var t = new DMeshAABBTree3(mesh, false) { UseFlatNearest = true };
                    var sw = Stopwatch.StartNew();
                    t.Build();
                    sw.Stop();
                    tBuild[r] = sw.Elapsed.TotalMilliseconds;

                    sw.Restart();
                    t.EnsureFlatNearestBuilt();
                    sw.Stop();
                    tCopy[r] = sw.Elapsed.TotalMilliseconds;
                    flatBytes = t.FlatNearestMemoryBytes;
                }
                double medBuild = Median(tBuild);
                double medCopy = Median(tCopy);
                double copyPct = medBuild > 0 ? 100.0 * medCopy / medBuild : 0.0;
                double bPerTri = (double)flatBytes / mesh.TriangleCount;

                var treeOld1 = new DMeshAABBTree3(mesh, true) { UseFlatNearest = false };
                var treeOld2 = new DMeshAABBTree3(mesh, true) { UseFlatNearest = false };
                var treeNew = new DMeshAABBTree3(mesh, true) { UseFlatNearest = true };
                treeNew.EnsureFlatNearestBuilt();

                var (qNear, qInside, qFar) = GenerateQueries(mesh, treeOld1, qCount, 20261227 + fi * 17);

                // Bit-for-bit verification across every query (near, inside, far)
                int mismatches = 0;
                foreach (var qs in new[] { qNear, qInside, qFar }) {
                    for (int q = 0; q < qs.Length; ++q) {
                        int t1 = treeOld1.FindNearestTriangle(qs[q], out double d1);
                        int t2 = treeNew.FindNearestTriangle(qs[q], out double d2);
                        if (t1 != t2 || BitConverter.DoubleToInt64Bits(d1) != BitConverter.DoubleToInt64Bits(d2))
                            mismatches++;
                    }
                }
                if (mismatches > 0) {
                    Console.WriteLine($"| {name} | {mesh.TriangleCount} | - | - | - | - | - | - | - | - | - | - | - | FAIL_MISMATCH({mismatches}) |");
                    continue;
                }

                // Bare FindNearestTriangle (near, inside, far -> case median of 3 distributions)
                double[] case1W = new double[3], caseC1W = new double[3];
                double[] caseMW = new double[3], caseCMW = new double[3];
                Vector3d[][] dists = { qNear, qInside, qFar };
                for (int d = 0; d < 3; ++d) {
                    var r1 = InterleavedAB(treeOld1, treeNew, dists[d], 1, rounds, false, ref sink);
                    var c1 = InterleavedAB(treeOld1, treeOld2, dists[d], 1, rounds, false, ref sink);
                    var rm = InterleavedAB(treeOld1, treeNew, dists[d], halfCores, rounds, false, ref sink);
                    var cm = InterleavedAB(treeOld1, treeOld2, dists[d], halfCores, rounds, false, ref sink);
                    case1W[d] = r1.pctChange; caseC1W[d] = c1.pctChange;
                    caseMW[d] = rm.pctChange; caseCMW[d] = cm.pctChange;
                    pct1W.Add(r1.pctChange); ctrl1W.Add(c1.pctChange);
                    pctMW.Add(rm.pctChange); ctrlMW.Add(cm.pctChange);
                }
                double medCase1W = Median(case1W), medCaseC1W = Median(caseC1W);
                double medCaseMW = Median(caseMW), medCaseCMW = Median(caseCMW);

                // Worst-case stop-after-copy: Build() + exactly (threshold) near queries
                int thresh = DMeshAABBTree3.FlatNearestThreshold(mesh.TriangleCount);
                Vector3d[] qWc = qNear;
                if (qWc.Length < thresh) {
                    var expanded = new Vector3d[thresh];
                    for (int i = 0; i < thresh; ++i)
                        expanded[i] = qNear[i % qNear.Length];
                    qWc = expanded;
                }
                int wcRounds = Math.Min(rounds, 3);
                double[] wcOld = new double[wcRounds], wcNew = new double[wcRounds];
                double[] wcCA = new double[wcRounds], wcCB = new double[wcRounds];
                for (int r = 0; r < wcRounds; ++r) {
                    long hA, hB;
                    if ((r & 1) == 0) {
                        wcOld[r] = RunFreshBuildAndQueries(mesh, qWc, thresh, false, out hA);
                        wcNew[r] = RunFreshBuildAndQueries(mesh, qWc, thresh, true, out hB);
                    } else {
                        wcNew[r] = RunFreshBuildAndQueries(mesh, qWc, thresh, true, out hB);
                        wcOld[r] = RunFreshBuildAndQueries(mesh, qWc, thresh, false, out hA);
                    }
                    if (hA != hB) mismatches++;
                    sink ^= hA;
                    if ((r & 1) == 0) {
                        wcCA[r] = RunFreshBuildAndQueries(mesh, qWc, thresh, false, out _);
                        wcCB[r] = RunFreshBuildAndQueries(mesh, qWc, thresh, false, out _);
                    } else {
                        wcCB[r] = RunFreshBuildAndQueries(mesh, qWc, thresh, false, out _);
                        wcCA[r] = RunFreshBuildAndQueries(mesh, qWc, thresh, false, out _);
                    }
                }
                if (mismatches > 0) {
                    Console.WriteLine($"| {name} | {mesh.TriangleCount} | - | - | - | - | - | - | - | - | - | - | - | FAIL_WC_MISMATCH |");
                    continue;
                }
                double wcDelta = 100.0 * (Median(wcNew) - Median(wcOld)) / Median(wcOld);
                double wcCtrl = 100.0 * (Median(wcCB) - Median(wcCA)) / Median(wcCA);

                copyPcts.Add(copyPct);
                bPerTriAll.Add(bPerTri);
                wcPcts.Add(wcDelta);
                wcCtrls.Add(wcCtrl);

                string offStatusStr = "skip";
                string offDeltaStr = "-";
                string offCtrlStr = "-";

                if (runOffset) {
                    double diag = mesh.CachedBounds.DiagonalLength;
                    double offD = 0.05 * diag;
                    int offRounds = Math.Min(rounds, 3);
                    double[] oOld = new double[offRounds], oNew = new double[offRounds];
                    double[] oCA = new double[offRounds], oCB = new double[offRounds];

                    // Warm-up both arms and verify bit-identical MeshOffset output
                    var wOld = RunOneMeshOffset(mesh, offD, flat: false, parallel: true);
                    var wNew = RunOneMeshOffset(mesh, offD, flat: true, parallel: true);
                    string diff = (wOld.status != wNew.status)
                        ? $"status {wOld.status} vs {wNew.status}"
                        : MeshBitDiff(wOld.result, wNew.result);
                    if (diff != "") {
                        Console.WriteLine($"| {name} | {mesh.TriangleCount} | - | - | - | - | - | - | - | - | {wOld.status}/{wNew.status} | - | - | FAIL_OFFSET_MISMATCH |");
                        continue;
                    }

                    for (int r = 0; r < offRounds; ++r) {
                        if ((r & 1) == 0) {
                            oOld[r] = RunOneMeshOffset(mesh, offD, flat: false, parallel: true).ms;
                            oNew[r] = RunOneMeshOffset(mesh, offD, flat: true, parallel: true).ms;
                        } else {
                            oNew[r] = RunOneMeshOffset(mesh, offD, flat: true, parallel: true).ms;
                            oOld[r] = RunOneMeshOffset(mesh, offD, flat: false, parallel: true).ms;
                        }
                        if ((r & 1) == 0) {
                            oCA[r] = RunOneMeshOffset(mesh, offD, flat: false, parallel: true).ms;
                            oCB[r] = RunOneMeshOffset(mesh, offD, flat: false, parallel: true).ms;
                        } else {
                            oCB[r] = RunOneMeshOffset(mesh, offD, flat: false, parallel: true).ms;
                            oCA[r] = RunOneMeshOffset(mesh, offD, flat: false, parallel: true).ms;
                        }
                    }
                    double oDelta = 100.0 * (Median(oNew) - Median(oOld)) / Median(oOld);
                    double oCtrl = 100.0 * (Median(oCB) - Median(oCA)) / Median(oCA);
                    offStatusStr = wOld.status.ToString();
                    offDeltaStr = string.Format(Inv, "{0:+0.0;-0.0}%", oDelta);
                    offCtrlStr = string.Format(Inv, "{0:+0.0;-0.0}%", oCtrl);
                    if (wOld.status == MeshOffset.Status.Success) {
                        offSuccessPcts.Add(oDelta);
                        offSuccessCtrls.Add(oCtrl);
                    } else {
                        offOtherPcts.Add(oDelta);
                    }
                }

                passed++;
                Console.WriteLine(string.Format(Inv,
                    "| {0} | {1} | {2:+0.0;-0.0}% | {3:+0.0;-0.0}% | {4:+0.0;-0.0}% | {5:+0.0;-0.0}% | {6:F1}% | {7:F1} | {8:+0.0;-0.0}% | {9:+0.0;-0.0}% | {10} | {11} | {12} | PASS |",
                    name, mesh.TriangleCount, medCase1W, medCaseC1W, medCaseMW, medCaseCMW,
                    copyPct, bPerTri, wcDelta, wcCtrl, offStatusStr, offDeltaStr, offCtrlStr));
                Console.Out.Flush();
            } catch (Exception ex) {
                Console.WriteLine($"| {name} | - | - | - | - | - | - | - | - | - | - | - | - | FAIL_EX({ex.GetType().Name}) |");
            }
        }

        Console.WriteLine();
        if (pct1W.Count > 0) {
            Console.WriteLine(string.Format(Inv,
                "MEDIANS: 1T-warm={0:+0.0;-0.0}% (ctrl={1:+0.0;-0.0}%), {2}T-warm={3:+0.0;-0.0}% (ctrl={4:+0.0;-0.0}%), copy/build={5:F1}%, B/tri={6:F1}, worst-case={7:+0.0;-0.0}% (max={8:+0.0;-0.0}%, ctrl={9:+0.0;-0.0}%) (sink={10})",
                Median(pct1W.ToArray()), Median(ctrl1W.ToArray()), halfCores,
                Median(pctMW.ToArray()), Median(ctrlMW.ToArray()),
                Median(copyPcts.ToArray()), Median(bPerTriAll.ToArray()),
                Median(wcPcts.ToArray()), wcPcts.Max(), Median(wcCtrls.ToArray()), sink));
        }
        if (offSuccessPcts.Count > 0) {
            Console.WriteLine(string.Format(Inv,
                "OFFSET MEDIANS: Success({0})={1:+0.0;-0.0}% (ctrl={2:+0.0;-0.0}%), Other({3})={4}",
                offSuccessPcts.Count, Median(offSuccessPcts.ToArray()), Median(offSuccessCtrls.ToArray()),
                offOtherPcts.Count,
                offOtherPcts.Count > 0 ? string.Format(Inv, "{0:+0.0;-0.0}%", Median(offOtherPcts.ToArray())) : "n/a"));
        }
        Console.WriteLine($"REAL-DATA SUMMARY: cases={files.Length} passed={passed}");
        return (files.Length > 0 && passed == files.Length) ? 0 : 1;
    }

    static double RunFreshBuildAndQueries(DMesh3 mesh, Vector3d[] qs, int qCount, bool useFlat, out long hash)
    {
        var sw = Stopwatch.StartNew();
        var tree = new DMeshAABBTree3(mesh, false) { UseFlatNearest = useFlat };
        tree.Build();
        long h = 0;
        for (int i = 0; i < qCount; ++i) {
            int tid = tree.FindNearestTriangle(qs[i], out double dsq);
            h ^= ((long)tid * 1000003L) ^ BitConverter.DoubleToInt64Bits(dsq);
        }
        sw.Stop();
        hash = h;
        return sw.Elapsed.TotalMilliseconds;
    }
}
