using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.IO;
using System.Linq;
using g3;
using gs;
using Xunit;
using Xunit.Abstractions;
using static geometry3Sharp.Tests.BugHuntG6.WaveA.WaveAIndependentChecker;
using static geometry3Sharp.Tests.BugHuntG6.WaveA.WaveASolidFactory;

namespace geometry3Sharp.Tests.BugHuntG6.WaveA
{
    /// <summary>
    /// Step 3 campaign runner for Wave A:
    /// 1) 300 generated damaged solids (5 families x 10 damage patterns x 6 random instances, seed=20261226)
    ///    through MeshRobustRepair (default) and MeshAutoRepair (default).
    /// 2) 40 random defective Thingi10K models (seed=20261228) loaded from an external temporary directory
    ///    supplied via environment variable (no local paths or mesh files in repository).
    /// </summary>
    [Trait("Category", "BugHuntG6_WaveA_Campaign")]
    public class WaveACampaignTests
    {
        readonly ITestOutputHelper _out;
        public WaveACampaignTests(ITestOutputHelper output) { _out = output; }

        [Fact]
        public void WaveA_Run300SyntheticSolidsCampaign()
        {
            const int totalSolids = 300;
            const int baseSeed = 20261226;
            const int perCaseTimeoutMs = 15000;

            int robRun = 0, robRight = 0, robMarked = 0, robRefused = 0, robTimedOut = 0, robSilentWrong = 0;
            var robRefuseReasons = new Dictionary<string, int>();
            var robMarkReasons = new Dictionary<string, int>();
            var robWrongCats = new Dictionary<string, int>();
            var robSamples = new List<string>();

            int autoRun = 0, autoRight = 0, autoRefused = 0, autoTimedOut = 0, autoDocHollow = 0, autoSilentWrong = 0;
            var autoWrongCats = new Dictionary<string, int>();
            var autoSamples = new List<string>();

            for (int i = 0; i < totalSolids; ++i)
            {
                var (solid, damaged, dmgDesc) = GenerateDamagedCase(i, baseSeed);

                // --- 1. MeshRobustRepair (default settings) ---
                robRun++;
                {
                    var sw = Stopwatch.StartNew();
                    bool timedOut = false;
                    var r = new MeshRobustRepair(new DMesh3(damaged));
                    r.CancelF = () => { if (sw.ElapsedMilliseconds > perCaseTimeoutMs) { timedOut = true; return true; } return false; };
                    bool ok = false;
                    string exMsg = null;
                    try { ok = r.Apply(); }
                    catch (Exception ex) { exMsg = $"{ex.GetType().Name}:{ex.Message}"; }

                    if (timedOut)
                    {
                        robTimedOut++;
                    }
                    else if (exMsg != null)
                    {
                        robRefused++;
                        Inc(robRefuseReasons, "THREW:" + exMsg.Split('\n')[0]);
                    }
                    else if (!ok)
                    {
                        robRefused++;
                        string reason = string.IsNullOrEmpty(r.ResultReason) ? "(empty reason)" : r.ResultReason;
                        Inc(robRefuseReasons, reason);
                    }
                    else
                    {
                        bool isRemesh = r.ResultPath == MeshRobustRepair.ResultPaths.Solidify ||
                                        r.ResultPath == MeshRobustRepair.ResultPaths.AlphaWrap;
                        double vTol = isRemesh ? 0.03 : 0.01;
                        double minIoU = isRemesh ? 0.94 : 0.96;
                        double p95Tol = isRemesh ? 0.025 : 0.015;
                        double peakTol = isRemesh ? 0.07 : 0.05;
                        double lostTol = isRemesh ? 0.05 : 0.02;

                        var chk = CheckAgainstSolid(r.Mesh, solid,
                            requireCleanTopology: true,
                            relVolTol: vTol, minIoU: minIoU,
                            maxSurfP95Frac: p95Tol, maxSurfPeakFrac: peakTol,
                            maxLostSurfaceShare: lostTol,
                            checkPartAndHollowCounts: true,
                            seed: baseSeed + i);

                        string marks = DescribeRobustMarks(r);
                        if (chk.Passed)
                        {
                            if (!string.IsNullOrEmpty(marks)) { robMarked++; Inc(robMarkReasons, $"PASS|{r.ResultPath}|{marks}"); }
                            else robRight++;
                        }
                        else if (!string.IsNullOrEmpty(marks))
                        {
                            robMarked++;
                            Inc(robMarkReasons, $"WRONG_MARKED|{r.ResultPath}|{marks}");
                        }
                        else
                        {
                            robSilentWrong++;
                            string cat = $"{solid.Family}|{dmgDesc}|{r.ResultPath}";
                            Inc(robWrongCats, cat);
                            if (robSamples.Count < 45)
                                robSamples.Add($"  [Rob case={i} {solid.Name} dmg={dmgDesc} path={r.ResultPath} t={sw.ElapsedMilliseconds}ms] {chk.FailureReason}");
                        }
                    }
                }

                // --- 2. MeshAutoRepair (default settings) ---
                autoRun++;
                {
                    var sw = Stopwatch.StartNew();
                    bool timedOut = false;
                    var pc = new ProgressCancel(() => { if (sw.ElapsedMilliseconds > perCaseTimeoutMs) { timedOut = true; return true; } return false; });
                    var ar = new MeshAutoRepair(new DMesh3(damaged)) { Progress = pc };
                    bool ok = false;
                    string exMsg = null;
                    try { ok = ar.Apply(); }
                    catch (Exception ex) { exMsg = $"{ex.GetType().Name}:{ex.Message}"; }

                    if (timedOut)
                    {
                        autoTimedOut++;
                    }
                    else if (exMsg != null)
                    {
                        autoRefused++;
                    }
                    else if (!ok)
                    {
                        autoRefused++;
                    }
                    else
                    {
                        // MeshAutoRepair is documented to orient every component outward (turning hollows into solids)
                        // and may leave residual non-clean topology; judge only wrong shapes (lost parts, lost volume, wrong surface).
                        bool isHollow = solid.ExpectedHollows > 0;
                        var chk = CheckAgainstSolid(ar.Mesh, solid,
                            requireCleanTopology: false,
                            relVolTol: 0.05, minIoU: 0.92,
                            maxSurfP95Frac: 0.04, maxSurfPeakFrac: 0.12,
                            maxLostSurfaceShare: 0.08,
                            checkPartAndHollowCounts: false,
                            seed: baseSeed + i + 50000);

                        // Also detect lost parts via MustBeInsideFailed or OuterShells < ExpectedParts when closed
                        bool lostParts = chk.Topo.BoundaryEdges == 0 && chk.OuterShells < solid.ExpectedParts && solid.ExpectedParts > 1;
                        bool shapeWrong = !chk.Passed || lostParts;
                        if (!shapeWrong)
                        {
                            autoRight++;
                        }
                        else if (isHollow)
                        {
                            // Track hollow bodies separately (MeshAutoRepair documents flipping cavities outward)
                            // Check if it ALSO lost outer surface or outer volume (beyond cavity flip)
                            if (chk.OracleToOutLostShare > 0.10 || chk.MustInsideFailed > 0 || chk.Topo.SignedVolume <= 0)
                            {
                                autoSilentWrong++;
                                string cat = $"{solid.Family}_Severe|{dmgDesc}";
                                Inc(autoWrongCats, cat);
                                if (autoSamples.Count < 45)
                                    autoSamples.Add($"  [Auto case={i} {solid.Name} dmg={dmgDesc} bdry={chk.Topo.BoundaryEdges}] {chk.FailureReason}");
                            }
                            else
                            {
                                autoDocHollow++;
                            }
                        }
                        else
                        {
                            autoSilentWrong++;
                            string cat = $"{solid.Family}|{dmgDesc}";
                            Inc(autoWrongCats, cat);
                            string lp = lostParts ? $" (outerParts={chk.OuterShells}<{solid.ExpectedParts})" : "";
                            if (autoSamples.Count < 45)
                                autoSamples.Add($"  [Auto case={i} {solid.Name} dmg={dmgDesc} bdry={chk.Topo.BoundaryEdges}] {chk.FailureReason}{lp}");
                        }
                    }
                }
            }

            _out.WriteLine($"=== Wave A Synthetic 300-Solids Campaign (seed={baseSeed}) ===");
            _out.WriteLine($"MeshRobustRepair: run={robRun} right={robRight} marked={robMarked} refused={robRefused} timedOut={robTimedOut} silentlyWrong={robSilentWrong}");
            if (robRefuseReasons.Count > 0)
            {
                _out.WriteLine("  Robust refused by reason:");
                foreach (var kv in robRefuseReasons.OrderByDescending(x => x.Value)) _out.WriteLine($"    {kv.Value,4}x  {kv.Key}");
            }
            if (robMarkReasons.Count > 0)
            {
                _out.WriteLine("  Robust marked summary:");
                foreach (var kv in robMarkReasons.OrderByDescending(x => x.Value)) _out.WriteLine($"    {kv.Value,4}x  {kv.Key}");
            }
            if (robWrongCats.Count > 0)
            {
                _out.WriteLine("  Robust SILENTLY WRONG by (family|damage|path):");
                foreach (var kv in robWrongCats.OrderByDescending(x => x.Value)) _out.WriteLine($"    {kv.Value,4}x  {kv.Key}");
                _out.WriteLine("  Robust samples:");
                foreach (var s in robSamples) _out.WriteLine(s);
            }

            _out.WriteLine($"MeshAutoRepair:   run={autoRun} right={autoRight} docHollowOutward={autoDocHollow} refused={autoRefused} timedOut={autoTimedOut} wrongShape={autoSilentWrong}");
            if (autoWrongCats.Count > 0)
            {
                _out.WriteLine("  AutoRepair WRONG SHAPE by (family|damage):");
                foreach (var kv in autoWrongCats.OrderByDescending(x => x.Value)) _out.WriteLine($"    {kv.Value,4}x  {kv.Key}");
                _out.WriteLine("  AutoRepair samples:");
                foreach (var s in autoSamples) _out.WriteLine(s);
            }

            Assert.Equal(totalSolids, robRun);
            Assert.Equal(totalSolids, autoRun);
        }

        [Fact]
        public void WaveA_Thingi10K_40Defective_Campaign()
        {
            string dir = Environment.GetEnvironmentVariable("G6_THINGI10K_DIR");
            if (string.IsNullOrWhiteSpace(dir) || !Directory.Exists(dir))
            {
                _out.WriteLine("G6_THINGI10K_DIR not set; skipping external Thingi10K batch (no mesh files in repo).");
                return;
            }
            string manifest = Path.Combine(dir, "manifest.csv");
            Assert.True(File.Exists(manifest), "manifest.csv missing in external Thingi10K temp dir");
            var lines = File.ReadAllLines(manifest).Skip(1).Where(l => !string.IsNullOrWhiteSpace(l)).ToList();

            const int perModelTimeoutMs = 25000;
            int robRun = 0, robRight = 0, robMarked = 0, robRefused = 0, robTimedOut = 0, robSilentWrong = 0;
            var robRefuseReasons = new Dictionary<string, int>();
            var robFindings = new List<string>();

            int autoRun = 0, autoRight = 0, autoRefused = 0, autoTimedOut = 0, autoWrong = 0;
            var autoFindings = new List<string>();

            var robDetails = new List<string>();
            var autoDetails = new List<string>();

            foreach (var line in lines)
            {
                string[] cols = line.Split(',');
                string id = cols[0].Trim();
                string fname = cols[1].Trim();
                string fullPath = Path.Combine(dir, "meshes", fname);
                if (!File.Exists(fullPath)) continue;

                DMesh3 input;
                try
                {
                    input = StandardMeshReader.ReadMesh(fullPath);
                }
                catch (Exception ex)
                {
                    _out.WriteLine($"  [Thingi {id}] READ_FAIL: {ex.GetType().Name}: {ex.Message}");
                    continue;
                }
                if (input == null || input.TriangleCount == 0) continue;

                // --- 1. MeshRobustRepair (default) ---
                robRun++;
                {
                    var sw = Stopwatch.StartNew();
                    bool timedOut = false;
                    var r = new MeshRobustRepair(new DMesh3(input));
                    r.CancelF = () => { if (sw.ElapsedMilliseconds > perModelTimeoutMs) { timedOut = true; return true; } return false; };
                    bool ok = false;
                    string exMsg = null;
                    try { ok = r.Apply(); }
                    catch (Exception ex) { exMsg = $"{ex.GetType().Name}:{ex.Message}"; }

                    if (timedOut) { robTimedOut++; robDetails.Add($"  [Rob Thingi {id}] TIMEOUT (>25s)"); }
                    else if (exMsg != null) { robRefused++; Inc(robRefuseReasons, "THREW:" + exMsg.Split('\n')[0]); }
                    else if (!ok) { robRefused++; Inc(robRefuseReasons, string.IsNullOrEmpty(r.ResultReason) ? "(empty)" : r.ResultReason); }
                    else
                    {
                        var v = JudgeThingi10K(input, r.Mesh, requireCleanTopology: true, seed: 20261228);
                        string marks = DescribeRobustMarks(r);
                        if (v.LostVisibleShare > 0.01 || v.AddedSurfaceShare > 0.01 || v.MedianOutToInFrac > 0.003 || !string.IsNullOrEmpty(marks) || v.Flagged)
                            robDetails.Add($"  [Rob {id} T={input.TriangleCount}->{r.Mesh.TriangleCount} path={r.ResultPath} marks=({marks}) flag={v.Category}] lostV={v.LostVisibleShare:P1}(p95={v.LostVisibleP95Frac:P2}) add={v.AddedSurfaceShare:P1}(p95={v.AddedP95Frac:P2},max={v.AddedMaxFrac:P2}) med={v.MedianOutToInFrac:P2} grow={v.BBoxGrowthFrac:P2} vol={v.InVolume:G4}->{v.OutVolume:G4}");

                        if (!v.Flagged)
                        {
                            if (!string.IsNullOrEmpty(marks)) robMarked++;
                            else robRight++;
                        }
                        else if (!string.IsNullOrEmpty(marks))
                        {
                            robMarked++;
                        }
                        else
                        {
                            robSilentWrong++;
                            robFindings.Add($"  [Rob Thingi {id} tris={input.TriangleCount}->{r.Mesh.TriangleCount} path={r.ResultPath} t={sw.ElapsedMilliseconds}ms] {v.Category}: {v.Detail}");
                        }
                    }
                }

                // --- 2. MeshAutoRepair (default) ---
                autoRun++;
                {
                    var sw = Stopwatch.StartNew();
                    bool timedOut = false;
                    var pc = new ProgressCancel(() => { if (sw.ElapsedMilliseconds > perModelTimeoutMs) { timedOut = true; return true; } return false; });
                    var ar = new MeshAutoRepair(new DMesh3(input)) { Progress = pc };
                    bool ok = false;
                    string exMsg = null;
                    try { ok = ar.Apply(); }
                    catch (Exception ex) { exMsg = $"{ex.GetType().Name}:{ex.Message}"; }

                    if (timedOut) { autoTimedOut++; }
                    else if (exMsg != null || !ok) { autoRefused++; }
                    else
                    {
                        var v = JudgeThingi10K(input, ar.Mesh, requireCleanTopology: false, seed: 20261228);
                        bool volDrop = v.InVolume > 0 && Math.Abs(v.OutVolume - v.InVolume) / v.InVolume > 0.10;
                        bool severe = v.Category == "EmptyOrNonFinite" ||
                                      v.OutTopo.SignedVolume <= 0 ||
                                      v.LostVisibleShare > 0.05 ||
                                      v.AddedSurfaceShare > 0.08 ||
                                      (v.Category == "ThickenedSurface" && v.MedianOutToInFrac > 0.01) ||
                                      volDrop;
                        if (severe || v.LostVisibleShare > 0.01 || v.AddedSurfaceShare > 0.02 || v.OutTopo.BoundaryEdges > 0)
                            autoDetails.Add($"  [Auto {id} T={input.TriangleCount}->{ar.Mesh.TriangleCount} bdry={v.OutTopo.BoundaryEdges} sev={severe}] lostV={v.LostVisibleShare:P1} add={v.AddedSurfaceShare:P1}(max={v.AddedMaxFrac:P2}) med={v.MedianOutToInFrac:P2} vol={v.InVolume:G4}->{v.OutVolume:G4}");
                        if (!severe) autoRight++;
                        else
                        {
                            autoWrong++;
                            autoFindings.Add($"  [Auto Thingi {id} tris={input.TriangleCount}->{ar.Mesh.TriangleCount} bdry={v.OutTopo.BoundaryEdges} t={sw.ElapsedMilliseconds}ms] {v.Category}: {v.Detail} vol={v.InVolume:G4}->{v.OutVolume:G4}");
                        }
                    }
                }
            }

            _out.WriteLine($"=== Wave A Thingi10K 40 Defective Campaign (seed=20261228) ===");
            _out.WriteLine($"MeshRobustRepair: run={robRun} right={robRight} marked={robMarked} refused={robRefused} timedOut={robTimedOut} silentlyWrong={robSilentWrong}");
            foreach (var kv in robRefuseReasons.OrderByDescending(x => x.Value)) _out.WriteLine($"  Rob refused {kv.Value}x: {kv.Key}");
            foreach (var d in robDetails) _out.WriteLine(d);
            foreach (var f in robFindings) _out.WriteLine("  FINDING " + f);
            _out.WriteLine($"MeshAutoRepair:   run={autoRun} right={autoRight} refused={autoRefused} timedOut={autoTimedOut} severeWrongShape={autoWrong}");
            foreach (var d in autoDetails) _out.WriteLine(d);
            foreach (var f in autoFindings) _out.WriteLine("  FINDING " + f);
        }

        static void Inc(Dictionary<string, int> d, string k)
        {
            d.TryGetValue(k, out int c);
            d[k] = c + 1;
        }
    }
}
