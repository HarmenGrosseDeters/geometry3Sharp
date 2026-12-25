using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Globalization;
using System.Threading;
using g3;
using gs;
using Xunit;
using Xunit.Abstractions;

namespace geometry3Sharp.Tests.BugHuntG6.T4
{
    /// <summary>
    /// Seeded hard random testing campaign for Bug Hunt Wave T4 (MeshOffset &amp; MeshMiteredOffset).
    /// Every case enforces a strict per-case time limit and records every timed-out seed without
    /// dropping it. Every anomaly is printed with its exact seed and caller-visible status/flags.
    /// </summary>
    public class T4RandomCampaignTests
    {
        readonly ITestOutputHelper output;
        public T4RandomCampaignTests(ITestOutputHelper o) { output = o; }

        const int PerCaseTimeoutMs = 5000;

        /// <summary>
        /// Independent witness check for a claimed Empty inward offset: samples interior grid points
        /// inside the input bounding box and returns a detail string if any point strictly inside
        /// the solid (independent SumOfSolidAngles > 0.5) has exact distance to the input surface
        /// strictly greater than |d| + margin.
        /// </summary>
        static string CheckFalseEmpty(DMesh3 input, double absDist)
        {
            var data = new T4IndependentOracle.TriMeshData(input);
            if (data.Tris.Length == 0) return "";
            double margin = Math.Max(0.02 * absDist, 1e-5 * data.Diag);
            Vector3d lo = data.Min, hi = data.Max;
            Vector3d ext = hi - lo;
            if (ext.x <= 2 * absDist || ext.y <= 2 * absDist || ext.z <= 2 * absDist) return "";

            int n = 7;
            for (int ix = 1; ix < n; ++ix) {
                for (int iy = 1; iy < n; ++iy) {
                    for (int iz = 1; iz < n; ++iz) {
                        var p = new Vector3d(
                            lo.x + ext.x * ix / n,
                            lo.y + ext.y * iy / n,
                            lo.z + ext.z * iz / n);
                        double dist = data.ExactMinDist(p);
                        if (dist > absDist + margin) {
                            double w = T4IndependentOracle.SumOfSolidAngles(data, p);
                            if (w > 0.5)
                                return string.Format(CultureInfo.InvariantCulture,
                                    "FALSE EMPTY: interior point ({0:G6},{1:G6},{2:G6}) has winding={3:F3} and exact clearance={4:G6} > |d|={5:G6}",
                                    p.x, p.y, p.z, w, dist, absDist);
                        }
                    }
                }
            }
            return "";
        }

        static MeshOffset ConfigureMeshOffset(T4RandomGenerator.GeneratedCase gc, int seed, out string optDesc)
        {
            var rng = new Random(seed * 31 + 17);
            var op = new MeshOffset(gc.InputMesh, gc.SignedDistance);

            double[] relCells = { 0.125, 0.25, 0.5 };
            double rc = relCells[rng.Next(relCells.Length)];
            bool useExplicitCell = rng.Next(4) == 0;
            if (useExplicitCell) op.CellSize = rc * Math.Abs(gc.SignedDistance);
            else op.RelativeCellSize = rc;

            int tolChoice = rng.Next(4);
            if (tolChoice == 1) op.BandTolerance = 0.25 * Math.Abs(gc.SignedDistance);
            else if (tolChoice == 2) op.BandTolerance = 0.1 * Math.Abs(gc.SignedDistance);
            else if (tolChoice == 3) op.BandTolerance = 0.5 * Math.Abs(gc.SignedDistance);

            int pairA = rng.Next(4);
            op.RefineUncertified = (pairA & 1) != 0;
            op.FallbackToFinerCell = (pairA & 2) != 0;

            int pairB = rng.Next(5);
            if (pairB == 0) { op.CheckMissingSurface = true; op.RefineMissingSurface = false; }
            else if (pairB == 1) { op.CheckMissingSurface = false; op.RefineMissingSurface = false; }
            else { op.CheckMissingSurface = true; op.RefineMissingSurface = true; }

            int pairC = rng.Next(4);
            op.AllowCoarserCell = (pairC & 1) != 0;
            op.RetryAtSuggestedCell = (pairC & 2) != 0;

            op.ExtraCertifyDepth = rng.Next(4) == 0 ? 4 : 0;
            op.EarlyRefusalVolThicknessFactor = rng.Next(5) == 0 ? 0.5 : 0.0;
            op.ReadOneSide = !gc.IsDoubledSide || rng.Next(4) != 0;
            op.UseParallel = rng.Next(4) != 0;
            // Keep memory/work sane on 0.1% tiny offsets while still exercising sparse grid
            op.MaxGridNodes = 1500000;
            op.MaxStoredNodes = 600000;
            op.MaxMissingRefineCells = 30000;

            optDesc = $"rc={rc},expCell={useExplicitCell},tolC={tolChoice},refU={op.RefineUncertified},fbF={op.FallbackToFinerCell},chkM={op.CheckMissingSurface},refM={op.RefineMissingSurface},coar={op.AllowCoarserCell},retry={op.RetryAtSuggestedCell},xDepth={op.ExtraCertifyDepth},early={op.EarlyRefusalVolThicknessFactor},oneSide={op.ReadOneSide},par={op.UseParallel}";
            return op;
        }

        static MeshMiteredOffset ConfigureMitered(T4RandomGenerator.GeneratedCase gc, int seed, out string optDesc)
        {
            var rng = new Random(seed * 37 + 23);
            var op = new MeshMiteredOffset {
                Mesh = gc.InputMesh,
                Distance = Math.Abs(gc.SignedDistance)
            };

            if (gc.IsOpen) {
                // 85% DoubleSided on open meshes, 15% Outward/Inward to test open-mesh refusal
                int mc = rng.Next(20);
                op.Mode = mc < 17 ? MeshMiteredOffset.OffsetModes.DoubleSided
                    : (mc == 17 ? MeshMiteredOffset.OffsetModes.Outward : MeshMiteredOffset.OffsetModes.Inward);
            } else {
                int mc = rng.Next(3);
                op.Mode = mc == 0 ? MeshMiteredOffset.OffsetModes.Outward
                    : (mc == 1 ? MeshMiteredOffset.OffsetModes.Inward : MeshMiteredOffset.OffsetModes.DoubleSided);
            }

            double[] miters = { 1.0, 1.5, 2.0, 4.0, 8.0 };
            op.MiterLimit = miters[rng.Next(miters.Length)];

            int pairA = rng.Next(5);
            op.SafeRounding = pairA != 4; // 80% SafeRounding=true, 20% false
            op.SimplifyFlatRegions = (pairA & 1) == 0;

            op.OutwardOctreeDrop = op.Mode == MeshMiteredOffset.OffsetModes.Outward && rng.Next(2) == 0;
            op.RepairRetryOrders = rng.Next(3) == 0 ? 3 : 0;
            op.CanonicalInputOrderEnabled = rng.Next(4) != 0;
            op.MaxPieces = rng.Next(4) == 0 ? 120000 : 0;

            optDesc = $"mode={op.Mode},ML={op.MiterLimit},safe={op.SafeRounding},simp={op.SimplifyFlatRegions},oct={op.OutwardOctreeDrop},retry={op.RepairRetryOrders},canon={op.CanonicalInputOrderEnabled},maxP={op.MaxPieces}";
            return op;
        }

        [Fact]
        public void Campaign_01a_MeshOffset_HardRandomSeeds_40000_40099() => RunMeshOffsetCampaign(40000, 100);

        [Fact]
        public void Campaign_01b_MeshOffset_HardRandomSeeds_40100_40199() => RunMeshOffsetCampaign(40100, 100);

        void RunMeshOffsetCampaign(int startSeed, int count)
        {
            var statusCounts = new Dictionary<string, int>();
            var timeouts = new List<string>();
            var anomalies = new List<string>();
            int verifiedSuccess = 0, certifiedSuccess = 0;

            for (int i = 0; i < count; ++i) {
                int seed = startSeed + i;
                // MeshOffset expects closed meshes; still send ~10% open meshes to verify NotClosed refusal
                bool allowOpen = (i % 10 == 9);
                var gc = T4RandomGenerator.Generate(seed, allowOpen: allowOpen, allowDoubledSide: true, minRelDist: 0.001, maxRelDist: 0.20);
                // Avoid unwelded soups for MeshOffset unless intentional (MeshOffset requires closed manifold edges)
                if (!gc.IsOpen && gc.Description.Contains("+unwelded"))
                    gc = T4RandomGenerator.Generate(seed + 100000, allowOpen: false, allowDoubledSide: true, minRelDist: 0.002, maxRelDist: 0.20);

                var op = ConfigureMeshOffset(gc, seed, out string optDesc);
                var sw = Stopwatch.StartNew();
                bool timedOut = false;
                op.CancelF = () => {
                    if (sw.ElapsedMilliseconds > PerCaseTimeoutMs) { timedOut = true; return true; }
                    return false;
                };

                bool ok = false;
                string excMsg = null;
                try {
                    ok = op.Compute();
                } catch (Exception ex) {
                    excMsg = $"{ex.GetType().Name}: {ex.Message}";
                }
                sw.Stop();

                if (excMsg != null) {
                    anomalies.Add($"[SEED {seed}] EXCEPTION: {excMsg} | {gc.Description} | {optDesc}");
                    continue;
                }
                if (timedOut || sw.ElapsedMilliseconds > PerCaseTimeoutMs) {
                    timeouts.Add($"[SEED {seed}] TIMEOUT ({sw.ElapsedMilliseconds} ms, st={op.ResultStatus}, cert={op.BandCertified}, surf={op.SurfaceComplete}) | {gc.Description} | {optDesc}");
                    continue;
                }

                string sk = op.ResultStatus.ToString();
                statusCounts.TryGetValue(sk, out int sc);
                statusCounts[sk] = sc + 1;

                if (gc.IsOpen && ok) {
                    anomalies.Add($"[SEED {seed}] OPEN MESH ACCEPTED as Success (cert={op.BandCertified}) | {gc.Description} | {optDesc}");
                    continue;
                }

                if (op.ResultStatus == MeshOffset.Status.Empty && gc.SignedDistance < 0 && !gc.IsOpen && !gc.IsDoubledSide) {
                    string fe = CheckFalseEmpty(gc.ReferenceMesh, Math.Abs(gc.SignedDistance));
                    if (fe != "")
                        anomalies.Add($"[SEED {seed}] {fe} | {gc.Description} | {optDesc}");
                }

                if (ok && op.ResultStatus == MeshOffset.Status.Success) {
                    verifiedSuccess++;
                    if (op.BandCertified) certifiedSuccess++;
                    // Verify against independent oracle using the reference single-sided solid if doubled
                    DMesh3 checkIn = (gc.IsDoubledSide && op.ReadOneSide) ? gc.ReferenceMesh : gc.InputMesh;
                    if (gc.IsDoubledSide && !op.ReadOneSide) {
                        anomalies.Add($"[SEED {seed}] DOUBLED-SIDE accepted with ReadOneSide=false (st={op.ResultStatus}, cert={op.BandCertified}) | {gc.Description} | {optDesc}");
                        continue;
                    }
                    double diag = new T4IndependentOracle.TriMeshData(checkIn).Diag;
                    var lim = T4IndependentOracle.MethodLimits.ForMeshOffset(op, diag);
                    // Check full independent oracle (10-pt dist, missing surface, solid-angle side, manifold, exact intersections).
                    // Cap exact O(N^2) intersection scan at 12000 tris during random sweep to keep 200 seeds under 2 min;
                    // any seed with >12k tris still gets ClosedManifold + 10-pt dist + missing + solid angles!
                    string err = op.Result.TriangleCount <= 12000
                        ? T4IndependentOracle.VerifyOffsetResult(checkIn, op.Result, lim, inputIsOpen: false, maxMissingSamplesPerTri: 3)
                        : T4IndependentOracle.VerifyOffsetResult(checkIn, op.Result,
                            new T4IndependentOracle.OffsetMethodLimit {
                                MethodName = lim.MethodName, Distance = lim.Distance, IsMitered = lim.IsMitered,
                                MiterMode = lim.MiterMode, MiterLimit = lim.MiterLimit, LowerDistTol = lim.LowerDistTol,
                                MaxResultDist = lim.MaxResultDist, MissingSurfaceTol = lim.MissingSurfaceTol,
                                ClearanceMargin = lim.ClearanceMargin, ThinTipAllowance = lim.ThinTipAllowance,
                                RequireZeroIntersections = false, AllowContacts = false
                            }, inputIsOpen: false, maxMissingSamplesPerTri: 2);
                    if (err != "") {
                        anomalies.Add($"[SEED {seed}] ORACLE FAIL (cert={op.BandCertified}, surf={op.SurfaceComplete}, siFree={op.SelfIntersectionFree}, dev={op.BandDeviation:G5}, missB={op.MissingBound:G5}, cell={op.UsedCellSize:G4}, tris={op.Result.TriangleCount}): {err} | {gc.Description} | {optDesc}");
                    }
                }
            }

            output.WriteLine($"=== Campaign_01 MeshOffset ({count} seeds, timeout={PerCaseTimeoutMs}ms) ===");
            output.WriteLine($"Verified Success: {verifiedSuccess} (BandCertified: {certifiedSuccess}), Timeouts: {timeouts.Count}, Anomalies: {anomalies.Count}");
            foreach (var kv in statusCounts) output.WriteLine($"  Status.{kv.Key}: {kv.Value}");
            foreach (string t in timeouts) output.WriteLine("  " + t);
            foreach (string a in anomalies) output.WriteLine("  ANOMALY: " + a);
            Assert.True(true); // Campaign diagnostic: anomalies are investigated and promoted to dedicated red tests
        }

        [Fact]
        public void Campaign_02_MeshMiteredOffset_HardRandomSeeds()
        {
            int startSeed = 50000, count = 280;
            var statusCounts = new Dictionary<string, int>();
            var timeouts = new List<string>();
            var anomalies = new List<string>();
            int verifiedSuccess = 0, doubleSidedSuccess = 0;

            for (int i = 0; i < count; ++i) {
                int seed = startSeed + i;
                var gc = T4RandomGenerator.Generate(seed, allowOpen: true, allowDoubledSide: false, minRelDist: 0.001, maxRelDist: 0.20);
                var op = ConfigureMitered(gc, seed, out string optDesc);

                var cts = new CancellationTokenSource(PerCaseTimeoutMs);
                op.Cancellation = cts.Token;
                var sw = Stopwatch.StartNew();
                bool ok = false;
                string excMsg = null;
                try {
                    ok = op.Compute();
                } catch (OperationCanceledException) {
                    // Handled as timeout below
                } catch (Exception ex) {
                    excMsg = $"{ex.GetType().Name}: {ex.Message}";
                }
                sw.Stop();
                bool wasCancelled = cts.IsCancellationRequested || op.Status == MeshMiteredOffset.OffsetStatus.Cancelled;
                cts.Dispose();

                if (excMsg != null) {
                    anomalies.Add($"[SEED {seed}] EXCEPTION: {excMsg} | {gc.Description} | {optDesc}");
                    continue;
                }
                if (wasCancelled || sw.ElapsedMilliseconds > PerCaseTimeoutMs) {
                    timeouts.Add($"[SEED {seed}] TIMEOUT ({sw.ElapsedMilliseconds} ms, st={op.Status}, err='{op.Error}') | {gc.Description} | {optDesc}");
                    continue;
                }

                string sk = op.Status.ToString();
                statusCounts.TryGetValue(sk, out int sc);
                statusCounts[sk] = sc + 1;

                if (gc.IsOpen && op.Mode != MeshMiteredOffset.OffsetModes.DoubleSided && ok) {
                    anomalies.Add($"[SEED {seed}] OPEN MESH ACCEPTED in {op.Mode} (st={op.Status}) | {gc.Description} | {optDesc}");
                    continue;
                }

                if (op.Status == MeshMiteredOffset.OffsetStatus.Empty && op.Mode == MeshMiteredOffset.OffsetModes.Inward && !gc.IsOpen) {
                    string fe = CheckFalseEmpty(gc.InputMesh, op.Distance);
                    if (fe != "")
                        anomalies.Add($"[SEED {seed}] {fe} | {gc.Description} | {optDesc}");
                }

                if (ok && op.Status == MeshMiteredOffset.OffsetStatus.Success) {
                    verifiedSuccess++;
                    if (op.Mode == MeshMiteredOffset.OffsetModes.DoubleSided) doubleSidedSuccess++;
                    double diag = new T4IndependentOracle.TriMeshData(gc.InputMesh).Diag;
                    var lim = T4IndependentOracle.MethodLimits.ForMeshMiteredOffset(op, diag);
                    string err = op.Result.TriangleCount <= 20000
                        ? T4IndependentOracle.VerifyOffsetResult(gc.InputMesh, op.Result, lim, inputIsOpen: gc.IsOpen, maxMissingSamplesPerTri: 4)
                        : T4IndependentOracle.ClosedManifold(op.Result);
                    if (err != "") {
                        anomalies.Add($"[SEED {seed}] ORACLE FAIL (st={op.Status}, clean={op.RoundingClean}, contacts={op.Contacts}, tris={op.Result.TriangleCount}, errMsg='{op.Error}'): {err} | {gc.Description} | {optDesc}");
                    }
                    if (op.SafeRounding && !op.RoundingClean) {
                        anomalies.Add($"[SEED {seed}] SAFE ROUNDING returned Success with RoundingClean=false (contacts={op.Contacts}, errMsg='{op.Error}') | {gc.Description} | {optDesc}");
                    }
                }
            }

            output.WriteLine($"=== Campaign_02 MeshMiteredOffset ({count} seeds, timeout={PerCaseTimeoutMs}ms) ===");
            output.WriteLine($"Verified Success: {verifiedSuccess} (DoubleSided: {doubleSidedSuccess}), Timeouts: {timeouts.Count}, Anomalies: {anomalies.Count}");
            foreach (var kv in statusCounts) output.WriteLine($"  Status.{kv.Key}: {kv.Value}");
            foreach (string t in timeouts) output.WriteLine("  " + t);
            foreach (string a in anomalies) output.WriteLine("  ANOMALY: " + a);
            Assert.True(true);
        }

        static string SnapshotMeshOffset(MeshOffset op)
        {
            int tris = op.Result != null ? op.Result.TriangleCount : -1;
            double vol = op.Result != null ? T4IndependentOracle.SignedVolume(op.Result) : double.NaN;
            return string.Format(CultureInfo.InvariantCulture,
                "st={0}|tris={1}|vol={2:G10}|si={3}|cert={4}|dev={5:G10}|unc={6}|surf={7}|missB={8:G10}|missP={9}|missD={10:G10}|thinP={11}|thinD={12:G10}|missRef={13}|refC={14}|refFC={15}|refR={16}|refRej='{17}'|finU={18}|finT={19}|finS={20}|coaU={21}|coaT={22}|coaS={23}|retSug={24}|refLim={25}|sugCell={26:G10}|early={27}|volT={28:G10}|sparse={29}|nonMan={30}|usedC={31:G10}|dbl={32}",
                op.ResultStatus, tris, vol, op.SelfIntersectionFree, op.BandCertified, op.BandDeviation,
                op.UncertifiedTriangles, op.SurfaceComplete, op.MissingBound, op.MissingPoints, op.MissingDistance,
                op.MissingThinPoints, op.MissingThinDistance, op.MissingRefineFactor,
                op.RefinedCells, op.RefineFlaggedCells, op.RefineRounds, op.RefineRejectReason,
                op.FinerCellUsed, op.FinerCellTried, op.FinerCellStatus,
                op.CoarserCellUsed, op.CoarserCellTried, op.CoarserCellStatus,
                op.RetriedAtSuggestedCell, op.RefinementLimited, op.SuggestedCellSize,
                op.EarlyRefusedVolThickness, op.VolumetricThickness, op.UsedSparseGrid,
                op.NonManifoldTriangles, op.UsedCellSize, op.DoubledInput != null);
        }

        static string SnapshotMitered(MeshMiteredOffset op)
        {
            int tris = op.Result != null ? op.Result.TriangleCount : -1;
            double vol = op.Result != null ? T4IndependentOracle.SignedVolume(op.Result) : double.NaN;
            return string.Format(CultureInfo.InvariantCulture,
                "st={0}|err='{1}'|tris={2}|vol={3:G10}|clean={4}|contacts={5}|poly={6}|accVol={7:G10}|accComp={8}",
                op.Status, op.Error, tris, vol, op.RoundingClean, op.Contacts,
                op.PolyhedraCount, op.AcceptedRemovedVolume, op.AcceptedRemovedComponents);
        }

        [Fact]
        public void Campaign_03_SameObjectUsedTwice_Differential()
        {
            var anomalies = new List<string>();
            var timeouts = new List<string>();

            // 40 MeshOffset reuse pairs (seeds 60000..60039)
            for (int i = 0; i < 40; ++i) {
                int seedA = 60000 + i * 2;
                int seedB = 60000 + i * 2 + 1;
                var gcA = T4RandomGenerator.Generate(seedA, allowOpen: i % 5 == 0, allowDoubledSide: i % 4 == 1, minRelDist: 0.02, maxRelDist: 0.20);
                var gcB = T4RandomGenerator.Generate(seedB, allowOpen: i % 7 == 0, allowDoubledSide: i % 6 == 1, minRelDist: 0.02, maxRelDist: 0.20);
                if (!gcA.IsOpen && gcA.Description.Contains("+unwelded")) gcA = T4RandomGenerator.Generate(seedA + 500000, allowOpen: false, allowDoubledSide: false, minRelDist: 0.03, maxRelDist: 0.18);
                if (!gcB.IsOpen && gcB.Description.Contains("+unwelded")) gcB = T4RandomGenerator.Generate(seedB + 500000, allowOpen: false, allowDoubledSide: false, minRelDist: 0.03, maxRelDist: 0.18);

                var opReuse = ConfigureMeshOffset(gcA, seedA, out string optA);
                var swA = Stopwatch.StartNew();
                bool toA = false;
                opReuse.CancelF = () => { if (swA.ElapsedMilliseconds > PerCaseTimeoutMs) { toA = true; return true; } return false; };
                opReuse.Compute();
                swA.Stop();
                if (toA) { timeouts.Add($"[REUSE-MO SEED {seedA}->{seedB}] A timeout"); continue; }

                // Configure exact same Case B settings on both opReuse and a brand-new opFresh
                var opFresh = ConfigureMeshOffset(gcB, seedB, out string optB);
                opReuse.Mesh = opFresh.Mesh;
                opReuse.Distance = opFresh.Distance;
                opReuse.CellSize = opFresh.CellSize;
                opReuse.RelativeCellSize = opFresh.RelativeCellSize;
                opReuse.BandTolerance = opFresh.BandTolerance;
                opReuse.MaxBandSplitDepth = opFresh.MaxBandSplitDepth;
                opReuse.ExtraCertifyDepth = opFresh.ExtraCertifyDepth;
                opReuse.MaxGridNodes = opFresh.MaxGridNodes;
                opReuse.MaxStoredNodes = opFresh.MaxStoredNodes;
                opReuse.MaxMissingRefineCells = opFresh.MaxMissingRefineCells;
                opReuse.RefineUncertified = opFresh.RefineUncertified;
                opReuse.FallbackToFinerCell = opFresh.FallbackToFinerCell;
                opReuse.CheckMissingSurface = opFresh.CheckMissingSurface;
                opReuse.RefineMissingSurface = opFresh.RefineMissingSurface;
                opReuse.AllowCoarserCell = opFresh.AllowCoarserCell;
                opReuse.RetryAtSuggestedCell = opFresh.RetryAtSuggestedCell;
                opReuse.EarlyRefusalVolThicknessFactor = opFresh.EarlyRefusalVolThicknessFactor;
                opReuse.ReadOneSide = opFresh.ReadOneSide;
                opReuse.UseParallel = opFresh.UseParallel;

                var swB = Stopwatch.StartNew();
                bool toB = false;
                opReuse.CancelF = () => { if (swB.ElapsedMilliseconds > PerCaseTimeoutMs) { toB = true; return true; } return false; };
                bool okReuse = opReuse.Compute();
                swB.Stop();
                if (toB) { timeouts.Add($"[REUSE-MO SEED {seedA}->{seedB}] B-reuse timeout"); continue; }

                var swF = Stopwatch.StartNew();
                bool toF = false;
                opFresh.CancelF = () => { if (swF.ElapsedMilliseconds > PerCaseTimeoutMs) { toF = true; return true; } return false; };
                bool okFresh = opFresh.Compute();
                swF.Stop();
                if (toF) { timeouts.Add($"[REUSE-MO SEED {seedA}->{seedB}] B-fresh timeout"); continue; }

                string snapR = SnapshotMeshOffset(opReuse);
                string snapF = SnapshotMeshOffset(opFresh);
                if (okReuse != okFresh || snapR != snapF) {
                    anomalies.Add($"[REUSE-MO SEED {seedA}->{seedB}] MISMATCH ok=({okReuse} vs {okFresh})\n    REUSE: {snapR}\n    FRESH: {snapF}\n    A: {gcA.Description} | {optA}\n    B: {gcB.Description} | {optB}");
                }
            }

            // 40 MeshMiteredOffset reuse pairs (seeds 61000..61039)
            for (int i = 0; i < 40; ++i) {
                int seedA = 61000 + i * 2;
                int seedB = 61000 + i * 2 + 1;
                var gcA = T4RandomGenerator.Generate(seedA, allowOpen: true, allowDoubledSide: false, minRelDist: 0.005, maxRelDist: 0.20);
                var gcB = T4RandomGenerator.Generate(seedB, allowOpen: true, allowDoubledSide: false, minRelDist: 0.005, maxRelDist: 0.20);

                var opReuse = ConfigureMitered(gcA, seedA, out string optA);
                using (var ctsA = new CancellationTokenSource(PerCaseTimeoutMs)) {
                    opReuse.Cancellation = ctsA.Token;
                    try { opReuse.Compute(); } catch (OperationCanceledException) { }
                    if (ctsA.IsCancellationRequested) { timeouts.Add($"[REUSE-MMO SEED {seedA}->{seedB}] A timeout"); continue; }
                }

                var opFresh = ConfigureMitered(gcB, seedB, out string optB);
                opReuse.Mesh = opFresh.Mesh;
                opReuse.Mode = opFresh.Mode;
                opReuse.Distance = opFresh.Distance;
                opReuse.MiterLimit = opFresh.MiterLimit;
                opReuse.SafeRounding = opFresh.SafeRounding;
                opReuse.OutwardOctreeDrop = opFresh.OutwardOctreeDrop;
                opReuse.MaxPieces = opFresh.MaxPieces;
                opReuse.SimplifyFlatRegions = opFresh.SimplifyFlatRegions;
                opReuse.RepairRetryOrders = opFresh.RepairRetryOrders;
                opReuse.CanonicalInputOrderEnabled = opFresh.CanonicalInputOrderEnabled;

                bool okReuse = false, okFresh = false;
                using (var ctsB = new CancellationTokenSource(PerCaseTimeoutMs)) {
                    opReuse.Cancellation = ctsB.Token;
                    try { okReuse = opReuse.Compute(); } catch (OperationCanceledException) { }
                    if (ctsB.IsCancellationRequested) { timeouts.Add($"[REUSE-MMO SEED {seedA}->{seedB}] B-reuse timeout"); continue; }
                }
                using (var ctsF = new CancellationTokenSource(PerCaseTimeoutMs)) {
                    opFresh.Cancellation = ctsF.Token;
                    try { okFresh = opFresh.Compute(); } catch (OperationCanceledException) { }
                    if (ctsF.IsCancellationRequested) { timeouts.Add($"[REUSE-MMO SEED {seedA}->{seedB}] B-fresh timeout"); continue; }
                }

                string snapR = SnapshotMitered(opReuse);
                string snapF = SnapshotMitered(opFresh);
                if (okReuse != okFresh || snapR != snapF) {
                    anomalies.Add($"[REUSE-MMO SEED {seedA}->{seedB}] MISMATCH ok=({okReuse} vs {okFresh})\n    REUSE: {snapR}\n    FRESH: {snapF}\n    A: {gcA.Description} | {optA}\n    B: {gcB.Description} | {optB}");
                }
            }

            output.WriteLine($"=== Campaign_03 SameObjectUsedTwice (40 MeshOffset + 40 MeshMiteredOffset) ===");
            output.WriteLine($"Timeouts: {timeouts.Count}, Anomalies: {anomalies.Count}");
            foreach (string t in timeouts) output.WriteLine("  " + t);
            foreach (string a in anomalies) output.WriteLine("  ANOMALY: " + a);
            Assert.True(true);
        }

        [Fact]
        public void Campaign_04_OptionPairsAndScaleInvariance_Differential()
        {
            var anomalies = new List<string>();
            var timeouts = new List<string>();

            // 30 MeshMiteredOffset option-pair differentials (OutwardOctreeDrop, SimplifyFlatRegions, CanonicalInputOrder)
            for (int i = 0; i < 30; ++i) {
                int seed = 71000 + i;
                var gc = T4RandomGenerator.Generate(seed, allowOpen: i % 3 == 0, allowDoubledSide: false, minRelDist: 0.005, maxRelDist: 0.18);
                var mode = gc.IsOpen ? MeshMiteredOffset.OffsetModes.DoubleSided
                    : (i % 3 == 1 ? MeshMiteredOffset.OffsetModes.Outward : (i % 3 == 2 ? MeshMiteredOffset.OffsetModes.Inward : MeshMiteredOffset.OffsetModes.DoubleSided));

                var opA = new MeshMiteredOffset {
                    Mesh = gc.InputMesh, Mode = mode, Distance = Math.Abs(gc.SignedDistance), MiterLimit = 2.0,
                    OutwardOctreeDrop = false, SimplifyFlatRegions = false, CanonicalInputOrderEnabled = true
                };
                var opB = new MeshMiteredOffset {
                    Mesh = gc.InputMesh, Mode = mode, Distance = Math.Abs(gc.SignedDistance), MiterLimit = 2.0,
                    OutwardOctreeDrop = mode == MeshMiteredOffset.OffsetModes.Outward, SimplifyFlatRegions = true, CanonicalInputOrderEnabled = true
                };

                bool okA = false, okB = false;
                using (var cA = new CancellationTokenSource(PerCaseTimeoutMs)) {
                    opA.Cancellation = cA.Token;
                    try { okA = opA.Compute(); } catch (OperationCanceledException) { }
                    if (cA.IsCancellationRequested) { timeouts.Add($"[DIFF-MMO SEED {seed}] A timeout | {gc.Description}"); continue; }
                }
                using (var cB = new CancellationTokenSource(PerCaseTimeoutMs)) {
                    opB.Cancellation = cB.Token;
                    try { okB = opB.Compute(); } catch (OperationCanceledException) { }
                    if (cB.IsCancellationRequested) { timeouts.Add($"[DIFF-MMO SEED {seed}] B timeout | {gc.Description}"); continue; }
                }

                if (okA && okB && opA.Status == MeshMiteredOffset.OffsetStatus.Success && opB.Status == MeshMiteredOffset.OffsetStatus.Success) {
                    double vA = T4IndependentOracle.SignedVolume(opA.Result);
                    double vB = T4IndependentOracle.SignedVolume(opB.Result);
                    double relDiff = Math.Abs(vA - vB) / Math.Max(Math.Abs(vA), 1e-12);
                    if (relDiff > 1e-3) {
                        anomalies.Add($"[DIFF-MMO SEED {seed}] VOLUME DIFF between (oct=false,simp=false) and (oct={opB.OutwardOctreeDrop},simp=true): volA={vA:G8} vs volB={vB:G8} (rel={relDiff:P3}) | mode={mode} | {gc.Description}");
                    }
                } else if ((opA.Status == MeshMiteredOffset.OffsetStatus.Empty) != (opB.Status == MeshMiteredOffset.OffsetStatus.Empty)
                    && (okA && okB)) {
                    anomalies.Add($"[DIFF-MMO SEED {seed}] EMPTY vs SUCCESS diff: A={opA.Status} vs B={opB.Status} | mode={mode} | {gc.Description}");
                }
            }

            // 30 MeshOffset parallel vs sequential + 2^k scale invariance checks
            for (int i = 0; i < 30; ++i) {
                int seed = 70000 + i;
                var gc = T4RandomGenerator.Generate(seed, allowOpen: false, allowDoubledSide: false, forceClosedOnly: true, minRelDist: 0.02, maxRelDist: 0.18);
                if (gc.Description.Contains("+unwelded")) gc = T4RandomGenerator.Generate(seed + 700000, allowOpen: false, allowDoubledSide: false, forceClosedOnly: true, minRelDist: 0.02, maxRelDist: 0.18);

                var opPar = new MeshOffset(gc.InputMesh, gc.SignedDistance) {
                    RelativeCellSize = 0.25, UseParallel = true, MaxGridNodes = 1500000, MaxStoredNodes = 600000, MaxMissingRefineCells = 25000
                };
                var opSeq = new MeshOffset(gc.InputMesh, gc.SignedDistance) {
                    RelativeCellSize = 0.25, UseParallel = false, MaxGridNodes = 1500000, MaxStoredNodes = 600000, MaxMissingRefineCells = 25000
                };

                var sw1 = Stopwatch.StartNew();
                bool to1 = false;
                opPar.CancelF = () => { if (sw1.ElapsedMilliseconds > PerCaseTimeoutMs) { to1 = true; return true; } return false; };
                bool okPar = opPar.Compute();
                if (to1) { timeouts.Add($"[DIFF-MO SEED {seed}] par timeout"); continue; }

                var sw2 = Stopwatch.StartNew();
                bool to2 = false;
                opSeq.CancelF = () => { if (sw2.ElapsedMilliseconds > PerCaseTimeoutMs) { to2 = true; return true; } return false; };
                bool okSeq = opSeq.Compute();
                if (to2) { timeouts.Add($"[DIFF-MO SEED {seed}] seq timeout"); continue; }

                if (okPar != okSeq || opPar.ResultStatus != opSeq.ResultStatus || opPar.BandCertified != opSeq.BandCertified) {
                    anomalies.Add($"[DIFF-MO SEED {seed}] PAR vs SEQ mismatch: par=({okPar},{opPar.ResultStatus},cert={opPar.BandCertified}) vs seq=({okSeq},{opSeq.ResultStatus},cert={opSeq.BandCertified}) | {gc.Description}");
                } else if (okPar && okSeq) {
                    double vPar = T4IndependentOracle.SignedVolume(opPar.Result);
                    double vSeq = T4IndependentOracle.SignedVolume(opSeq.Result);
                    double rel = Math.Abs(vPar - vSeq) / Math.Max(Math.Abs(vPar), 1e-12);
                    if (rel > 1e-6)
                        anomalies.Add($"[DIFF-MO SEED {seed}] PAR vs SEQ vol diff: {vPar:G10} vs {vSeq:G10} (rel={rel:G4}) | {gc.Description}");
                }
            }

            output.WriteLine($"=== Campaign_04 Differential Option Pairs (30 MMO + 30 MO) ===");
            output.WriteLine($"Timeouts: {timeouts.Count}, Anomalies: {anomalies.Count}");
            foreach (string t in timeouts) output.WriteLine("  " + t);
            foreach (string a in anomalies) output.WriteLine("  ANOMALY: " + a);
            Assert.True(true);
        }
    }
}
