using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Globalization;
using System.Linq;
using System.Threading;
using g3;
using gs;
using Xunit;
using Xunit.Abstractions;

namespace geometry3Sharp.Tests.BugHuntG6.T2
{
    /// <summary>
    /// Wave T2 seeded random campaign (issue #3930 comment 8068949601 Step 3).
    /// Runs ~1,100 deterministic seeded cases across ALL 8 Wave T2 algorithms and 90+ option
    /// combinations using T2IndependentOracle (exact BigInteger point-in-solid membership,
    /// volume additivity, 10-pt/tri surface provenance and two-sided distance, exact BigInteger
    /// self-intersection scan with no 4,000-triangle skip).
    /// Every anomaly logs its exact seed, option set, caller-visible status/marks/reason, and oracle error.
    /// </summary>
    public class T2RandomCampaignTests
    {
        readonly ITestOutputHelper output;
        public T2RandomCampaignTests(ITestOutputHelper output) { this.output = output; }

        static void LogSummary(ITestOutputHelper output, string group, int calls, int optionCombos, int ok, int refused, int marked, List<string> anomalies, TimeSpan elapsed)
        {
            output.WriteLine($"=== {group}: calls={calls}, optionCombos={optionCombos}, ok={ok}, refused={refused}, marked={marked}, ANOMALIES={anomalies.Count}, elapsed={elapsed.TotalSeconds:F1}s ===");
            foreach (string a in anomalies.Take(50))
                output.WriteLine("  " + a);
            if (anomalies.Count > 50)
                output.WriteLine($"  ... ({anomalies.Count - 50} more anomalies truncated)");
        }

        static Func<int[], bool> PredicateFor(ExactMeshBoolean.Operations op)
        {
            switch (op) {
                case ExactMeshBoolean.Operations.Union:
                    return w => { for (int i = 0; i < w.Length; ++i) if (w[i] > 0) return true; return false; };
                case ExactMeshBoolean.Operations.Intersection:
                    return w => { for (int i = 0; i < w.Length; ++i) if (w[i] <= 0) return false; return true; };
                case ExactMeshBoolean.Operations.Difference:
                    return w => { if (w[0] <= 0) return false; for (int i = 1; i < w.Length; ++i) if (w[i] > 0) return false; return true; };
                default: // Xor (odd parity)
                    return w => { int c = 0; for (int i = 0; i < w.Length; ++i) if (w[i] > 0) c++; return (c & 1) == 1; };
            }
        }

        [Fact]
        [Trait("Category", "Slow")]
        public void T2_Campaign_01_SolidBooleanPipeline_Clean_240Cases()
        {
            var sw = Stopwatch.StartNew();
            var anomalies = new List<string>();
            var optTags = new HashSet<string>();
            int calls = 0, succeeded = 0, refused = 0, marked = 0;

            ExactMeshBoolean.Operations[] ops = {
                ExactMeshBoolean.Operations.Union,
                ExactMeshBoolean.Operations.Intersection,
                ExactMeshBoolean.Operations.Difference
            };

            for (int seed = 1000; seed < 1240; ++seed) {
                calls++;
                var sc = T2RandomGenerator.BuildCleanSolidScene(seed, 2, 4);
                var op = ops[seed % 3];
                double diag = sc.Solids.Max(m => T2IndependentOracle.Bounds(m).diag);

                var cts = new CancellationTokenSource(TimeSpan.FromSeconds(15));
                var pipe = new SolidBooleanPipeline(sc.Solids, op) { Cancellation = cts.Token };
                int optIdx = (seed / 3) % 16;
                string optTag;
                bool hasReduction = false;
                double extraTol = 0.0;

                switch (optIdx) {
                    case 0: optTag = "default"; break;
                    case 1: pipe.Verification = SolidBooleanPipeline.VerificationModes.Standard; optTag = "Verif=Standard"; break;
                    case 2: pipe.Verification = SolidBooleanPipeline.VerificationModes.Standard | SolidBooleanPipeline.VerificationModes.InputIntentGuard; optTag = "Verif=Std+Intent"; break;
                    case 3:
                        if (op == ExactMeshBoolean.Operations.Union && sc.Solids.Count >= 3) {
                            pipe.BatchUnion = SolidBooleanPipeline.BatchUnionModes.ForceBatched;
                            pipe.Verification = SolidBooleanPipeline.VerificationModes.Standard;
                            optTag = "BatchForce+VerifStd";
                        } else {
                            pipe.PreserveTriangleGroups = true;
                            pipe.TrackFaceProvenance = true;
                            optTag = "Groups+Provenance";
                        }
                        break;
                    case 4: pipe.PreserveTriangleGroups = true; optTag = "PreserveGroups"; break;
                    case 5: pipe.TrackFaceProvenance = true; optTag = "TrackProvenance"; break;
                    case 6:
                        pipe.TargetFraction = 0.6;
                        pipe.MaxDeviation = 0.005 * diag;
                        pipe.MaxDeviationTwoSided = true;
                        hasReduction = true; extraTol = 0.005 * diag;
                        optTag = "Red0.6+MaxDev2S";
                        break;
                    case 7:
                        pipe.TargetFraction = 0.5;
                        pipe.MaxDeviation = 0.005 * diag;
                        pipe.PairContactsMode = SolidBooleanPipeline.PairContactsModes.Auto;
                        hasReduction = true; extraTol = 0.005 * diag;
                        optTag = "Red0.5+PairAuto";
                        break;
                    case 8:
                        pipe.SeparateSelfContacts = 0.002 * diag;
                        extraTol = 0.004 * diag;
                        optTag = "SepSelfContacts";
                        break;
                    case 9:
                        pipe.MinThickness = 0.002 * diag;
                        pipe.ThinInputs = SolidBooleanPipeline.ThinInputModes.Keep;
                        optTag = "MinThick+Keep";
                        break;
                    case 10:
                        pipe.MinThickness = 0.002 * diag;
                        pipe.ThinInputs = SolidBooleanPipeline.ThinInputModes.TreatAsEmpty;
                        optTag = "MinThick+TreatEmpty";
                        break;
                    case 11:
                        pipe.MinThickness = 0.002 * diag;
                        pipe.ThinInputs = SolidBooleanPipeline.ThinInputModes.Refuse;
                        optTag = "MinThick+Refuse";
                        break;
                    case 12:
                        pipe.AutomaticSteps = SolidBooleanPipeline.AutomaticStepModes.None;
                        optTag = "AutoSteps=None";
                        break;
                    case 13:
                        pipe.AutomaticSteps = SolidBooleanPipeline.AutomaticStepModes.Grid;
                        optTag = "AutoSteps=Grid";
                        break;
                    case 14:
                        pipe.Orientation = ExactMeshBoolean.OrientationModes.ByNesting;
                        pipe.Verification = SolidBooleanPipeline.VerificationModes.Standard;
                        optTag = "ByNesting+VerifStd";
                        break;
                    default:
                        pipe.TargetFraction = 0.7;
                        pipe.MaxDeviation = 0.005 * diag;
                        pipe.PreserveTriangleGroups = true;
                        hasReduction = true; extraTol = 0.005 * diag;
                        optTag = "Red0.7+Groups";
                        break;
                }
                optTags.Add($"{op}+{optTag}");

                bool ok;
                try { ok = pipe.Compute(); }
                catch (Exception ex) {
                    anomalies.Add($"[EXC] seed={seed} op={op} opt={optTag} desc={sc.Description} -> {ex.GetType().Name}: {ex.Message}");
                    cts.Dispose();
                    continue;
                }
                cts.Dispose();

                if (!ok) {
                    refused++;
                    // Flag unexpected VerificationFailed on clean solid inputs without thin/snapped artifacts!
                    if (pipe.Status == SolidBooleanPipeline.PipelineStatus.VerificationFailed && !sc.HasThinWall && !sc.HasSharedEdges && !hasReduction)
                        anomalies.Add($"[VERIF-FAIL-CLEAN] seed={seed} op={op} opt={optTag} status={pipe.Status} kind={pipe.Report.ResultKind} err='{pipe.Error}' desc={sc.Description}");
                    continue;
                }
                succeeded++;

                var rep = pipe.Report;
                // Skip exact checks when documented removal/snapping/thin-as-empty intentionally altered the solid
                bool intentionallyAltered =
                    (rep.RemovedThinSolids != null && rep.RemovedThinSolids.Count > 0) ||
                    (rep.ThinInputs != null && rep.ThinInputs.Count > 0 && pipe.ThinInputs == SolidBooleanPipeline.ThinInputModes.TreatAsEmpty) ||
                    rep.InputSnappedVertices > 0 ||
                    (rep.RoundingRemoved != null && rep.RoundingRemoved.Count > 0);
                if (intentionallyAltered) { marked++; continue; }

                bool hasContactsMark = rep.ResultKind == SolidBooleanResultKind.SolidWithContacts || rep.OnlyContacts;
                if (hasContactsMark) marked++;

                // Empty result check
                if (pipe.Result == null || pipe.Result.TriangleCount == 0) {
                    if (rep.ResultKind != SolidBooleanResultKind.EmptyExact && rep.ResultKind != SolidBooleanResultKind.EmptyAfterRounding)
                        anomalies.Add($"[EMPTY-KIND] seed={seed} op={op} opt={optTag} Result empty but kind={rep.ResultKind} desc={sc.Description}");
                    if (rep.ResultKind == SolidBooleanResultKind.EmptyExact) {
                        var lim0 = T2IndependentOracle.MethodLimits.SolidBooleanPipeline(diag, 1e-5, extraTol);
                        string mem0 = T2IndependentOracle.VerifyBooleanMembershipExact(sc.Solids, pipe.Result, PredicateFor(op), 50, seed + 10000, lim0.WindingMargin);
                        if (mem0 != "")
                            anomalies.Add($"[SILENT-EMPTY] seed={seed} op={op} opt={optTag} kind={rep.ResultKind} clean={rep.Clean} mem='{mem0}' desc={sc.Description}");
                    }
                    continue;
                }

                // 1. ClosedManifold must ALWAYS hold on a SolidBooleanPipeline Success!
                string cm = T2IndependentOracle.ClosedManifold(pipe.Result);
                if (cm != "") {
                    anomalies.Add($"[MANIFOLD] seed={seed} op={op} opt={optTag} kind={rep.ResultKind} clean={rep.Clean} notClean='{rep.NotCleanReason}' cm='{cm}' desc={sc.Description}");
                    continue;
                }

                // 2. If Report.Clean == true (no contacts mark!), exact SI MUST be 0!
                if (rep.Clean) {
                    var si = T2IndependentOracle.CheckExactIntersections(pipe.Result);
                    if (si.ZeroAreaTriangles > 0 || si.TotalIntersections > 0) {
                        anomalies.Add($"[CLEAN-HAS-SI] seed={seed} op={op} opt={optTag} kind={rep.ResultKind} clean=True zero={si.ZeroAreaTriangles} cross={si.CrossingPairs} cop={si.CoplanarOverlapPairs} edge={si.SharedEdgeOverlapPairs} ({si.FirstDetail}) desc={sc.Description}");
                        continue;
                    }
                }

                // 3. Every result point lies on input surfaces (within rounding + reduction + contact separation tol)
                var lim = T2IndependentOracle.MethodLimits.SolidBooleanPipeline(diag, 1e-5, extraTol);
                var scRep = T2IndependentOracle.EveryPointOnSurfacesOrPlane(pipe.Result, sc.Solids);
                if (scRep.MaxDist > lim.AddedDistLimit) {
                    anomalies.Add(string.Format(CultureInfo.InvariantCulture,
                        "[OFF-SURFACE] seed={0} op={1} opt={2} kind={3} clean={4} maxDist={5:G4} > {6:G4} desc={7}",
                        seed, op, optTag, rep.ResultKind, rep.Clean, scRep.MaxDist, lim.AddedDistLimit, sc.Description));
                    continue;
                }

                // 4. Exact BigInteger point-in-solid membership check!
                string mem = T2IndependentOracle.VerifyBooleanMembershipExact(sc.Solids, pipe.Result, PredicateFor(op), 50, seed + 20000, lim.WindingMargin);
                if (mem != "") {
                    anomalies.Add($"[EXACT-MEM] seed={seed} op={op} opt={optTag} kind={rep.ResultKind} clean={rep.Clean} notClean='{rep.NotCleanReason}' mem='{mem}' desc={sc.Description}");
                    continue;
                }

                // 5. Provenance check if TrackFaceProvenance && !hasReduction
                if (pipe.TrackFaceProvenance && !hasReduction) {
                    if (pipe.ResultProvenance == null || pipe.ResultProvenance.Length < pipe.Result.MaxTriangleID)
                        anomalies.Add($"[PROV-NULL] seed={seed} op={op} opt={optTag} ResultProvenance missing");
                }

                // 6. Additivity check on every 10th binary case (vol(A|B) = vol(A) + vol(B) - vol(A&B))
                if (seed % 10 == 0 && sc.Solids.Count == 2 && op == ExactMeshBoolean.Operations.Union && !hasReduction && extraTol == 0) {
                    var pInt = new SolidBooleanPipeline(sc.Solids, ExactMeshBoolean.Operations.Intersection);
                    if (pInt.Compute()) {
                        double vA = T2IndependentOracle.SignedVolume(sc.Solids[0]);
                        double vB = T2IndependentOracle.SignedVolume(sc.Solids[1]);
                        double vU = T2IndependentOracle.SignedVolume(pipe.Result);
                        double vI = pInt.Result != null && pInt.Result.TriangleCount > 0 ? T2IndependentOracle.SignedVolume(pInt.Result) : 0.0;
                        double err = Math.Abs(vU - (vA + vB - vI));
                        if (err > lim.TotalVolumeRelTol * Math.Max(Math.Abs(vA) + Math.Abs(vB), 1e-12))
                            anomalies.Add($"[ADDITIVITY] seed={seed} vU={vU:G8} vs vA({vA:G8})+vB({vB:G8})-vI({vI:G8}) err={err:G4} desc={sc.Description}");
                    }
                }
            }

            sw.Stop();
            LogSummary(output, "SolidBooleanPipeline(Clean)", calls, optTags.Count, succeeded, refused, marked, anomalies, sw.Elapsed);
        }

        [Fact]
        [Trait("Category", "Slow")]
        public void T2_Campaign_02_SolidBooleanPipeline_DamagedAndSheets_180Cases()
        {
            var sw = Stopwatch.StartNew();
            var anomalies = new List<string>();
            var optTags = new HashSet<string>();
            int calls = 0, succeeded = 0, refused = 0, marked = 0;

            for (int seed = 2000; seed < 2180; ++seed) {
                calls++;
                var ds = T2RandomGenerator.BuildDamagedPipelineScene(seed);
                var op = ds.HasCuttingSheet ? ExactMeshBoolean.Operations.Difference
                    : (seed % 3 == 0 ? ExactMeshBoolean.Operations.Union : (seed % 3 == 1 ? ExactMeshBoolean.Operations.Difference : ExactMeshBoolean.Operations.Intersection));
                var cts = new CancellationTokenSource(TimeSpan.FromSeconds(15));
                var pipe = new SolidBooleanPipeline(ds.Inputs, op) { Cancellation = cts.Token };
                int optIdx = seed % 12;
                string optTag;

                switch (optIdx) {
                    case 0: pipe.InputRepair = SolidBooleanPipeline.InputRepairModes.AutoRepair; optTag = "AutoRepair"; break;
                    case 1: pipe.InputRepair = SolidBooleanPipeline.InputRepairModes.AutoRepairThenRobust; optTag = "AutoThenRobust"; break;
                    case 2: pipe.InputRepair = SolidBooleanPipeline.InputRepairModes.AutoRepair; pipe.Verification = SolidBooleanPipeline.VerificationModes.Standard; optTag = "AutoRepair+VerifStd"; break;
                    case 3: pipe.RepairOnRefusal = true; optTag = "RepairOnRefusal"; break;
                    case 4: pipe.SheetExtension = SolidBooleanPipeline.SheetExtensionModes.StatedSheets;
                        if (ds.HasCuttingSheet) pipe.InputRoles = new List<ExactMeshBoolean.InputRole> { ExactMeshBoolean.InputRole.Solid, ExactMeshBoolean.InputRole.Sheet };
                        optTag = "SheetExt=Stated"; break;
                    case 5: pipe.SheetExtension = SolidBooleanPipeline.SheetExtensionModes.AlsoAutoRoutedTools; optTag = "SheetExt=AutoRouted"; break;
                    case 6: pipe.Orientation = ExactMeshBoolean.OrientationModes.ByNesting; optTag = "ByNesting"; break;
                    case 7: pipe.Orientation = ExactMeshBoolean.OrientationModes.AreaMajority; pipe.AllowInsideOutInputs = true; optTag = "AreaMaj+AllowIO"; break;
                    case 8: pipe.InputRepair = SolidBooleanPipeline.InputRepairModes.ThickenOpenSheet; optTag = "ThickenOpenSheet"; break;
                    case 9: pipe.DoubledPartsMode = SolidBooleanPipeline.DoubledPartsModes.ReadOneSide; optTag = "Doubled=ReadOneSide"; break;
                    case 10: pipe.DoubledPartsMode = SolidBooleanPipeline.DoubledPartsModes.Report; optTag = "Doubled=Report"; break;
                    default: pipe.InputRepair = SolidBooleanPipeline.InputRepairModes.AutoRepairThenRobust; pipe.Verification = SolidBooleanPipeline.VerificationModes.Standard; pipe.RepairOnRefusal = true; optTag = "AutoThenRobust+Verif+Refusal"; break;
                }
                optTags.Add(optTag);

                bool ok;
                try { ok = pipe.Compute(); }
                catch (Exception ex) {
                    anomalies.Add($"[EXC] seed={seed} op={op} opt={optTag} desc={ds.Description} -> {ex.GetType().Name}: {ex.Message}");
                    cts.Dispose();
                    continue;
                }
                cts.Dispose();

                if (!ok) { refused++; continue; }
                succeeded++;

                var rep = pipe.Report;
                if (pipe.Result == null || pipe.Result.TriangleCount == 0) continue;

                // 1. ClosedManifold MUST hold on any accepted non-empty SolidBooleanPipeline result
                string cm = T2IndependentOracle.ClosedManifold(pipe.Result);
                if (cm != "") {
                    anomalies.Add($"[MANIFOLD] seed={seed} op={op} opt={optTag} kind={rep.ResultKind} clean={rep.Clean} notClean='{rep.NotCleanReason}' cm='{cm}' desc={ds.Description}");
                    continue;
                }
                // 2. If Clean == true, exact SI must be 0
                if (rep.Clean) {
                    var si = T2IndependentOracle.CheckExactIntersections(pipe.Result);
                    if (si.ZeroAreaTriangles > 0 || si.TotalIntersections > 0) {
                        anomalies.Add($"[CLEAN-HAS-SI] seed={seed} op={op} opt={optTag} kind={rep.ResultKind} clean=True zero={si.ZeroAreaTriangles} cross={si.CrossingPairs} cop={si.CoplanarOverlapPairs} edge={si.SharedEdgeOverlapPairs} ({si.FirstDetail}) desc={ds.Description}");
                        continue;
                    }
                }
                // 3. Check exact membership against clean ground truth on unambiguous solid cases!
                if (!ds.HasCuttingSheet && !ds.HasInvertedInput
                    && !(ds.HasOpenSolidInput && pipe.InputRepair == SolidBooleanPipeline.InputRepairModes.ThickenOpenSheet)
                    && !(ds.HasDoubledSidesInput && pipe.DoubledPartsMode == SolidBooleanPipeline.DoubledPartsModes.Report)
                    && !rep.RepairVolumeNotConfirmed) {
                    double diag = ds.CleanSolids.Max(m => T2IndependentOracle.Bounds(m).diag);
                    double tol = (rep.RepairedInputs != null && rep.RepairedInputs.Count > 0) ? 0.02 * diag : 1e-4 * diag;
                    string mem = T2IndependentOracle.VerifyBooleanMembershipExact(ds.CleanSolids, pipe.Result, PredicateFor(op), 50, seed + 25000, tol);
                    if (mem != "") {
                        anomalies.Add($"[EXACT-MEM] seed={seed} op={op} opt={optTag} kind={rep.ResultKind} clean={rep.Clean} repaired={rep.RepairedInputs?.Count ?? 0} doubled={rep.DoubledInputs?.Count ?? 0} droppedIO={rep.DroppedInsideOutComponents?.Count ?? 0} mem='{mem}' desc={ds.Description}");
                        continue;
                    }
                }
                // 4. For cutting sheet Difference (when not ThickenOpenSheet), check cut half membership!
                if (ds.HasCuttingSheet && pipe.InputRepair != SolidBooleanPipeline.InputRepairModes.ThickenOpenSheet && (!ds.HasShortSheet || (rep.SheetExtensions != null && rep.SheetExtensions.Any(e => e.InResult)))) {
                    // Sheet role removes side behind sheet ((p - o).n < 0) and keeps side in front ((p - o).n > 0)!
                    double diag = T2IndependentOracle.Bounds(ds.CleanSolids[0]).diag;
                    double expectedVol = 0.5 * T2IndependentOracle.SignedVolume(ds.CleanSolids[0]);
                    double actualVol = T2IndependentOracle.SignedVolume(pipe.Result);
                    if (Math.Abs(actualVol - expectedVol) > 0.01 * expectedVol) {
                        marked++;
                        anomalies.Add($"[SHEET-VOL] seed={seed} opt={optTag} kind={rep.ResultKind} clean={rep.Clean} route=[{string.Join("->", rep.Route.Select(r => r.Name))}] vol={actualVol:F4} vs {expectedVol:F4} desc={ds.Description}");
                    }
                }
            }

            sw.Stop();
            LogSummary(output, "SolidBooleanPipeline(Damaged+Sheets)", calls, optTags.Count, succeeded, refused, marked, anomalies, sw.Elapsed);
        }

        [Fact]
        [Trait("Category", "Slow")]
        public void T2_Campaign_03_ExactMeshPartition_160Cases()
        {
            var sw = Stopwatch.StartNew();
            var anomalies = new List<string>();
            var optTags = new HashSet<string>();
            int calls = 0, succeeded = 0, refused = 0, marked = 0;

            for (int seed = 3000; seed < 3160; ++seed) {
                calls++;
                var sc = T2RandomGenerator.BuildCleanSolidScene(seed, 2, 4);
                double diag = sc.Solids.Max(m => T2IndependentOracle.Bounds(m).diag);
                var cts = new CancellationTokenSource(TimeSpan.FromSeconds(15));
                var part = new ExactMeshPartition(sc.Solids) { Cancellation = cts.Token };
                int optIdx = seed % 12;
                string optTag;
                Func<int[], int> ruleF;

                switch (optIdx) {
                    case 0: part.Rule = PartitionMaterialRule.LowestIndexWins; part.StrictRounding = true; optTag = "Lowest+Strict"; break;
                    case 1: part.Rule = PartitionMaterialRule.HighestIndexWins; part.StrictRounding = true; optTag = "Highest+Strict"; break;
                    case 2: part.Rule = PartitionMaterialRule.ExactOccupancyMask; part.StrictRounding = true; optTag = "Mask+Strict"; break;
                    case 3: part.Rule = PartitionMaterialRule.LowestIndexWins; part.SimplifyFlatRegions = false; optTag = "Lowest+NoSimp"; break;
                    case 4: part.Rule = PartitionMaterialRule.HighestIndexWins; part.AbsorbThinCells = false; optTag = "Highest+NoAbsorb"; break;
                    case 5: part.Rule = PartitionMaterialRule.LowestIndexWins; part.TrackFaceProvenance = true; optTag = "Lowest+Prov"; break;
                    case 6: part.Rule = PartitionMaterialRule.Custom; part.MaterialOf = w => { int c = 0; for (int i = 0; i < w.Length; ++i) if (w[i] > 0) c++; return c; }; optTag = "Custom(count)"; break;
                    case 7: part.Rule = PartitionMaterialRule.Custom; part.MaterialOf = w => { int c = 0; for (int i = 0; i < w.Length; ++i) if (w[i] > 0) c++; return (c & 1) == 1 ? 1 : 0; }; optTag = "Custom(xor)"; break;
                    case 8: part.Rule = PartitionMaterialRule.LowestIndexWins; part.Orientation = ExactMeshBoolean.OrientationModes.ByNesting; optTag = "Lowest+ByNest"; break;
                    case 9: part.Rule = PartitionMaterialRule.ExactOccupancyMask; part.SimplifyFlatRegions = false; part.TrackFaceProvenance = true; optTag = "Mask+NoSimp+Prov"; break;
                    case 10: part.Rule = PartitionMaterialRule.LowestIndexWins; part.SafeRounding = false; optTag = "Lowest+NoSafeRnd"; break;
                    default: part.Rule = PartitionMaterialRule.HighestIndexWins; part.StrictRounding = false; part.TrackFaceProvenance = true; optTag = "Highest+NonStrict+Prov"; break;
                }
                optTags.Add(optTag);

                if (part.Rule == PartitionMaterialRule.LowestIndexWins)
                    ruleF = w => { for (int i = 0; i < w.Length; ++i) if (w[i] > 0) return i + 1; return 0; };
                else if (part.Rule == PartitionMaterialRule.HighestIndexWins)
                    ruleF = w => { for (int i = w.Length - 1; i >= 0; --i) if (w[i] > 0) return i + 1; return 0; };
                else if (part.Rule == PartitionMaterialRule.Custom)
                    ruleF = part.MaterialOf;
                else
                    ruleF = null; // ExactOccupancyMask checked via disjointness + sum of vols!

                bool ok;
                try { ok = part.Compute(); }
                catch (Exception ex) {
                    anomalies.Add($"[EXC] seed={seed} opt={optTag} desc={sc.Description} -> {ex.GetType().Name}: {ex.Message}");
                    cts.Dispose();
                    continue;
                }
                cts.Dispose();

                if (!ok) { refused++; continue; }
                succeeded++;
                if (!part.RoundingClean) marked++;

                var lim = T2IndependentOracle.MethodLimits.ExactBoolean("ExactMeshPartition", diag);
                double sumMatVol = 0.0;
                bool failedThis = false;

                foreach (int mid in part.MaterialIds) {
                    DMesh3 mm = part.ExtractMaterial(mid);
                    if (mm == null || mm.TriangleCount == 0) {
                        anomalies.Add($"[EMPTY-MAT] seed={seed} opt={optTag} mid={mid} in MaterialIds but ExtractMaterial empty");
                        failedThis = true; break;
                    }
                    string cm = T2IndependentOracle.ClosedManifold(mm);
                    if (cm != "") {
                        anomalies.Add($"[MANIFOLD] seed={seed} opt={optTag} mid={mid} rndClean={part.RoundingClean} cm='{cm}' desc={sc.Description}");
                        failedThis = true; break;
                    }
                    double vm = T2IndependentOracle.SignedVolume(mm);
                    sumMatVol += vm;

                    // Check certified unrounded ExactMaterialVolumes enclosure (within rounding volume tol!)
                    if (part.ExactMaterialVolumes != null && part.ExactMaterialVolumes.TryGetValue(mid, out var iv)) {
                        double pad = Math.Max(1e-5 * Math.Abs(iv.Hi), 1e-4 * diag * diag * diag * 1e-4) + 1e-6;
                        if (vm < iv.Lo - pad - 1e-3 * Math.Max(iv.Hi, 1.0) || vm > iv.Hi + pad + 1e-3 * Math.Max(iv.Hi, 1.0)) {
                            anomalies.Add($"[EXACT-VOL-IV] seed={seed} opt={optTag} mid={mid} vol={vm:G8} outside [{iv.Lo:G8},{iv.Hi:G8}] rndClean={part.RoundingClean} desc={sc.Description}");
                            failedThis = true; break;
                        }
                    }

                    // Surface provenance: every point of extracted material lies on input surfaces
                    var scM = T2IndependentOracle.EveryPointOnSurfacesOrPlane(mm, sc.Solids);
                    if (scM.MaxDist > lim.AddedDistLimit) {
                        anomalies.Add($"[OFF-SURF] seed={seed} opt={optTag} mid={mid} maxDist={scM.MaxDist:G4} > {lim.AddedDistLimit:G4} desc={sc.Description}");
                        failedThis = true; break;
                    }

                    // Exact-fraction membership for Lowest/Highest/Custom
                    if (ruleF != null) {
                        string mem = T2IndependentOracle.VerifyBooleanMembershipExact(sc.Solids, mm, w => ruleF(w) == mid, 40, seed + mid * 1000, lim.WindingMargin);
                        if (mem != "") {
                            anomalies.Add($"[EXACT-MEM] seed={seed} opt={optTag} mid={mid} rndClean={part.RoundingClean} mem='{mem}' desc={sc.Description}");
                            failedThis = true; break;
                        }
                    }
                }
                if (failedThis) continue;

                // Check sum of material volumes == Exact union volume (when rule assigns >0 iff in union)
                if (part.Rule != PartitionMaterialRule.Custom) {
                    var pU = new SolidBooleanPipeline(sc.Solids, ExactMeshBoolean.Operations.Union);
                    if (pU.Compute() && pU.Result != null) {
                        double vU = T2IndependentOracle.SignedVolume(pU.Result);
                        if (Math.Abs(sumMatVol - vU) > 1e-3 * Math.Max(vU, 1.0))
                            anomalies.Add($"[SUM-VOL] seed={seed} opt={optTag} sumMatVol={sumMatVol:G8} != unionVol={vU:G8} rndClean={part.RoundingClean} desc={sc.Description}");
                    }
                }
            }

            sw.Stop();
            LogSummary(output, "ExactMeshPartition", calls, optTags.Count, succeeded, refused, marked, anomalies, sw.Elapsed);
        }

        [Fact]
        [Trait("Category", "Slow")]
        public void T2_Campaign_04_ToleranceBandBoolean_140Cases()
        {
            var sw = Stopwatch.StartNew();
            var anomalies = new List<string>();
            var optTags = new HashSet<string>();
            int calls = 0, succeeded = 0, refused = 0, marked = 0;

            for (int seed = 4000; seed < 4140; ++seed) {
                calls++;
                var rng = new Random(seed);
                var sc = T2RandomGenerator.BuildCleanSolidScene(seed, 2, 3);
                // Keep 2 boxes/solids for fast crisp envelope tests
                int modeIdx = seed % 14;
                var solids = new List<ToleranceSolid>();
                var inners = new List<DMesh3>();
                var outers = new List<DMesh3>();
                bool hasExplicitExact = false;
                ToleranceBooleanExpr expr;
                Func<bool[], bool> concreteF;
                var evalMode = (seed % 2 == 0) ? ToleranceEvaluationMode.Supervaluation : ToleranceEvaluationMode.Kleene3;
                string optTag;

                if (modeIdx < 8) {
                    // Explicit exact box envelopes (so we know exact S^- and S^+ with 0 offset approximation!)
                    hasExplicitExact = true;
                    Matrix3d rot = sc.IsRotated ? Matrix3d.AxisAngleD(new Vector3d(1, 2, 3).Normalized, 15.0 + (seed % 120)) : Matrix3d.Identity;
                    Vector3d shift = sc.IsUtm ? new Vector3d(500000, 500000, 100) : Vector3d.Zero;
                    double tau = 0.08;
                    DMesh3 aIn = T2RandomGenerator.Transform(T2RandomGenerator.MakeBox(new Vector3d(tau, tau, tau), new Vector3d(2 - tau, 2 - tau, 2 - tau)), rot, 1.0, shift);
                    DMesh3 aOut = T2RandomGenerator.Transform(T2RandomGenerator.MakeBox(new Vector3d(-tau, -tau, -tau), new Vector3d(2 + tau, 2 + tau, 2 + tau)), rot, 1.0, shift);
                    double bx = 0.8 + 0.6 * rng.NextDouble();
                    DMesh3 bIn = T2RandomGenerator.Transform(T2RandomGenerator.MakeBox(new Vector3d(bx + tau, tau, tau), new Vector3d(bx + 2 - tau, 2 - tau, 2 - tau)), rot, 1.0, shift);
                    DMesh3 bOut = T2RandomGenerator.Transform(T2RandomGenerator.MakeBox(new Vector3d(bx - tau, -tau, -tau), new Vector3d(bx + 2 + tau, 2 + tau, 2 + tau)), rot, 1.0, shift);

                    if (modeIdx == 0) {
                        solids.Add(new ToleranceSolid(aIn, aOut)); solids.Add(new ToleranceSolid(bIn, bOut));
                        inners.Add(aIn); inners.Add(bIn); outers.Add(aOut); outers.Add(bOut);
                        expr = ToleranceBooleanExpr.Union(ToleranceBooleanExpr.Input(0), ToleranceBooleanExpr.Input(1));
                        concreteF = b => b[0] || b[1]; optTag = $"Exp:Union+{evalMode}";
                    } else if (modeIdx == 1) {
                        solids.Add(new ToleranceSolid(aIn, aOut)); solids.Add(new ToleranceSolid(bIn, bOut));
                        inners.Add(aIn); inners.Add(bIn); outers.Add(aOut); outers.Add(bOut);
                        expr = ToleranceBooleanExpr.Intersection(ToleranceBooleanExpr.Input(0), ToleranceBooleanExpr.Input(1));
                        concreteF = b => b[0] && b[1]; optTag = $"Exp:Inter+{evalMode}";
                    } else if (modeIdx == 2) {
                        solids.Add(new ToleranceSolid(aIn, aOut)); solids.Add(new ToleranceSolid(bIn, bOut));
                        inners.Add(aIn); inners.Add(bIn); outers.Add(aOut); outers.Add(bOut);
                        expr = ToleranceBooleanExpr.Difference(ToleranceBooleanExpr.Input(0), ToleranceBooleanExpr.Input(1));
                        concreteF = b => b[0] && !b[1]; optTag = $"Exp:Diff+{evalMode}";
                    } else if (modeIdx == 3) {
                        solids.Add(new ToleranceSolid(aIn, aOut)); solids.Add(new ToleranceSolid(bIn, bOut));
                        inners.Add(aIn); inners.Add(bIn); outers.Add(aOut); outers.Add(bOut);
                        expr = ToleranceBooleanExpr.SymmetricDifference(ToleranceBooleanExpr.Input(0), ToleranceBooleanExpr.Input(1));
                        concreteF = b => b[0] ^ b[1]; optTag = $"Exp:Xor+{evalMode}";
                    } else if (modeIdx == 4) {
                        // Empty inner core S^- = null!
                        solids.Add(new ToleranceSolid(null, aOut)); solids.Add(ToleranceSolid.ExactDatum(bOut));
                        inners.Add(null); inners.Add(bOut); outers.Add(aOut); outers.Add(bOut);
                        expr = ToleranceBooleanExpr.Union(ToleranceBooleanExpr.Input(0), ToleranceBooleanExpr.Input(1));
                        concreteF = b => b[0] || b[1]; optTag = $"NullInner:Union+{evalMode}";
                    } else if (modeIdx == 5) {
                        // Non-monotone tautology identity: (A \ B) | (A & B) == A under Supervaluation!
                        solids.Add(new ToleranceSolid(aIn, aOut)); solids.Add(new ToleranceSolid(bIn, bOut));
                        inners.Add(aIn); inners.Add(bIn); outers.Add(aOut); outers.Add(bOut);
                        expr = ToleranceBooleanExpr.Union(
                            ToleranceBooleanExpr.Difference(ToleranceBooleanExpr.Input(0), ToleranceBooleanExpr.Input(1)),
                            ToleranceBooleanExpr.Intersection(ToleranceBooleanExpr.Input(0), ToleranceBooleanExpr.Input(1)));
                        concreteF = b => b[0]; evalMode = ToleranceEvaluationMode.Supervaluation; optTag = "Superval:IdentityA";
                    } else if (modeIdx == 6) {
                        // A XOR A == empty under Supervaluation!
                        solids.Add(new ToleranceSolid(aIn, aOut));
                        inners.Add(aIn); outers.Add(aOut);
                        expr = ToleranceBooleanExpr.SymmetricDifference(ToleranceBooleanExpr.Input(0), ToleranceBooleanExpr.Input(0));
                        concreteF = b => false; evalMode = ToleranceEvaluationMode.Supervaluation; optTag = "Superval:AXorA";
                    } else {
                        // Custom predicate (A & !B)
                        solids.Add(new ToleranceSolid(aIn, aOut)); solids.Add(new ToleranceSolid(bIn, bOut));
                        inners.Add(aIn); inners.Add(bIn); outers.Add(aOut); outers.Add(bOut);
                        expr = ToleranceBooleanExpr.Custom(b => b[0] && !b[1]);
                        concreteF = b => b[0] && !b[1]; optTag = $"Custom:AminusB+{evalMode}";
                    }
                } else {
                    // NominalMiteredOffset + ExactDatum on random scenes!
                    double diag0 = T2IndependentOracle.Bounds(sc.Solids[0]).diag;
                    double tau = 0.015 * diag0;
                    solids.Add(ToleranceSolid.FromNominal(sc.Solids[0], tau));
                    solids.Add(modeIdx % 2 == 0 ? ToleranceSolid.ExactDatum(sc.Solids[1]) : ToleranceSolid.FromNominal(sc.Solids[1], tau));
                    if (modeIdx == 8 || modeIdx == 9) {
                        expr = ToleranceBooleanExpr.Union(ToleranceBooleanExpr.Input(0), ToleranceBooleanExpr.Input(1));
                        concreteF = b => b[0] || b[1]; optTag = $"Nom:Union+{evalMode}";
                    } else if (modeIdx == 10 || modeIdx == 11) {
                        expr = ToleranceBooleanExpr.Difference(ToleranceBooleanExpr.Input(0), ToleranceBooleanExpr.Input(1));
                        concreteF = b => b[0] && !b[1]; optTag = $"Nom:Diff+{evalMode}";
                    } else {
                        expr = ToleranceBooleanExpr.Intersection(ToleranceBooleanExpr.Input(0), ToleranceBooleanExpr.Input(1));
                        concreteF = b => b[0] && b[1]; optTag = $"Nom:Inter+{evalMode}";
                    }
                }
                optTags.Add(optTag);

                var cts = new CancellationTokenSource(TimeSpan.FromSeconds(15));
                var tb = new ToleranceBandBoolean(solids, expr) {
                    EvaluationMode = evalMode,
                    StrictRounding = (seed % 3 == 0),
                    Cancellation = cts.Token
                };

                bool ok;
                try { ok = tb.Compute(); }
                catch (Exception ex) {
                    anomalies.Add($"[EXC] seed={seed} opt={optTag} desc={sc.Description} -> {ex.GetType().Name}: {ex.Message}");
                    cts.Dispose();
                    continue;
                }
                cts.Dispose();

                if (!ok) { refused++; continue; }
                succeeded++;
                if (!tb.RoundingClean) marked++;

                // 1. CertainMesh and PossibleMesh must be ClosedManifold (when non-empty)
                if (tb.CertainMesh != null && tb.CertainMesh.TriangleCount > 0) {
                    string cmC = T2IndependentOracle.ClosedManifold(tb.CertainMesh);
                    if (cmC != "") { anomalies.Add($"[MANIFOLD-CERT] seed={seed} opt={optTag} rndClean={tb.RoundingClean} cm='{cmC}'"); continue; }
                }
                if (tb.PossibleMesh != null && tb.PossibleMesh.TriangleCount > 0) {
                    string cmP = T2IndependentOracle.ClosedManifold(tb.PossibleMesh);
                    if (cmP != "") { anomalies.Add($"[MANIFOLD-POSS] seed={seed} opt={optTag} rndClean={tb.RoundingClean} cm='{cmP}'"); continue; }
                }

                // 2. Volume identity: vol(Certain) <= vol(Possible), and ExactCertainVolume + ExactUncertainVolume == vol(Possible)!
                double vC = tb.CertainMesh != null && tb.CertainMesh.TriangleCount > 0 ? T2IndependentOracle.SignedVolume(tb.CertainMesh) : 0.0;
                double vP = tb.PossibleMesh != null && tb.PossibleMesh.TriangleCount > 0 ? T2IndependentOracle.SignedVolume(tb.PossibleMesh) : 0.0;
                double vU = tb.UncertainBandMesh != null && tb.UncertainBandMesh.TriangleCount > 0 ? T2IndependentOracle.SignedVolume(tb.UncertainBandMesh) : 0.0;
                if (vC > vP + 1e-4 * Math.Max(vP, 1.0)) {
                    anomalies.Add($"[VOL-ORDER] seed={seed} opt={optTag} vCertain={vC:G8} > vPossible={vP:G8}");
                    continue;
                }
                if (Math.Abs((vC + vU) - vP) > 1e-3 * Math.Max(vP, 1.0)) {
                    anomalies.Add($"[VOL-SUM] seed={seed} opt={optTag} vC({vC:G8})+vU({vU:G8}) != vP({vP:G8})");
                    continue;
                }

                // 3. Supervaluation A XOR A MUST be empty!
                if (modeIdx == 6 && (vC > 0 || vP > 0)) {
                    anomalies.Add($"[AXORA-NONEMPTY] seed={seed} opt={optTag} vC={vC:G6} vP={vP:G6}");
                    continue;
                }

                // 4. Soundness check on nominal realization: Certain <= f(nominal) <= Possible at exact rational points!
                if (!hasExplicitExact) {
                    var ex0 = new T2IndependentOracle.ExactSolid(sc.Solids[0]);
                    var ex1 = new T2IndependentOracle.ExactSolid(sc.Solids[1]);
                    var exC = tb.CertainMesh != null && tb.CertainMesh.TriangleCount > 0 ? new T2IndependentOracle.ExactSolid(tb.CertainMesh) : null;
                    var exP = tb.PossibleMesh != null && tb.PossibleMesh.TriangleCount > 0 ? new T2IndependentOracle.ExactSolid(tb.PossibleMesh) : null;
                    var (lo, hi, diag) = T2IndependentOracle.Bounds(sc.Solids[0]);
                    var prng = new Random(seed + 44444);
                    int unsound = 0;
                    for (int k = 0; k < 40; ++k) {
                        Vector3d p = new Vector3d(lo.x + prng.NextDouble() * (hi.x - lo.x), lo.y + prng.NextDouble() * (hi.y - lo.y), lo.z + prng.NextDouble() * (hi.z - lo.z));
                        if (T2IndependentOracle.BruteForceDistance(sc.Solids[0], p) < 1e-3 * diag || T2IndependentOracle.BruteForceDistance(sc.Solids[1], p) < 1e-3 * diag) continue;
                        if (tb.CertainMesh != null && tb.CertainMesh.TriangleCount > 0 && T2IndependentOracle.BruteForceDistance(tb.CertainMesh, p) < 1e-3 * diag) continue;
                        if (tb.PossibleMesh != null && tb.PossibleMesh.TriangleCount > 0 && T2IndependentOracle.BruteForceDistance(tb.PossibleMesh, p) < 1e-3 * diag) continue;
                        bool inNom = concreteF(new[] { ex0.ExactWinding(p, out _) > 0, ex1.ExactWinding(p, out _) > 0 });
                        bool inC = exC != null && exC.ExactWinding(p, out _) > 0;
                        bool inP = exP != null && exP.ExactWinding(p, out _) > 0;
                        if ((inC && !inNom) || (inNom && !inP)) unsound++;
                    }
                    if (unsound > 0)
                        anomalies.Add($"[UNSOUND-NOM] seed={seed} opt={optTag} {unsound} points violated Certain<=Nominal<=Possible desc={sc.Description}");
                } else if (modeIdx <= 3 || modeIdx == 5) {
                    // Explicit envelopes exact check: every point's exact 3-valued truth matches Certain & Possible!
                    var allMeshes = new List<DMesh3>();
                    foreach (var m in inners) if (m != null) allMeshes.Add(m);
                    foreach (var m in outers) if (m != null) allMeshes.Add(m);
                    // w[0]=aIn, w[1]=bIn, w[2]=aOut, w[3]=bOut
                    Func<int[], ToleranceTruthValue> evalAt = w => {
                        ToleranceTruthValue ta = w[0] > 0 ? ToleranceTruthValue.True : (w[2] > 0 ? ToleranceTruthValue.Uncertain : ToleranceTruthValue.False);
                        ToleranceTruthValue tbv = w[1] > 0 ? ToleranceTruthValue.True : (w[3] > 0 ? ToleranceTruthValue.Uncertain : ToleranceTruthValue.False);
                        if (evalMode == ToleranceEvaluationMode.Kleene3)
                            return expr.EvalKleene(new[] { ta, tbv });
                        // Supervaluation over {ta, tbv}
                        bool seenT = false, seenF = false;
                        foreach (bool ba in ta == ToleranceTruthValue.True ? new[] { true } : (ta == ToleranceTruthValue.False ? new[] { false } : new[] { false, true }))
                            foreach (bool bb in tbv == ToleranceTruthValue.True ? new[] { true } : (tbv == ToleranceTruthValue.False ? new[] { false } : new[] { false, true })) {
                                if (concreteF(new[] { ba, bb })) seenT = true; else seenF = true;
                            }
                        return (seenT && !seenF) ? ToleranceTruthValue.True : (!seenT && seenF ? ToleranceTruthValue.False : ToleranceTruthValue.Uncertain);
                    };
                    string memC = T2IndependentOracle.VerifyBooleanMembershipExact(allMeshes, tb.CertainMesh, w => evalAt(w) == ToleranceTruthValue.True, 40, seed + 45000, 1e-3);
                    string memP = T2IndependentOracle.VerifyBooleanMembershipExact(allMeshes, tb.PossibleMesh, w => evalAt(w) != ToleranceTruthValue.False, 40, seed + 46000, 1e-3);
                    if (memC != "" || memP != "")
                        anomalies.Add($"[EXACT-TOL] seed={seed} opt={optTag} cert='{memC}' poss='{memP}'");
                }
            }

            sw.Stop();
            LogSummary(output, "ToleranceBandBoolean", calls, optTags.Count, succeeded, refused, marked, anomalies, sw.Elapsed);
        }

        [Fact]
        [Trait("Category", "Slow")]
        public void T2_Campaign_05_ExactMeshImprint_120Cases()
        {
            var sw = Stopwatch.StartNew();
            var anomalies = new List<string>();
            var optTags = new HashSet<string>();
            int calls = 0, succeeded = 0, refused = 0, marked = 0;

            for (int seed = 5000; seed < 5120; ++seed) {
                calls++;
                var sc = T2RandomGenerator.BuildCleanSolidScene(seed, 2, 4);
                DMesh3 target = sc.Solids[0];
                var cutters = sc.Solids.Skip(1).ToList();
                double diag = T2IndependentOracle.Bounds(target).diag;

                var cts = new CancellationTokenSource(TimeSpan.FromSeconds(15));
                var imp = new ExactMeshImprint { Target = target, Cutters = cutters, Cancellation = cts.Token };
                int optIdx = seed % 10;
                string optTag;
                switch (optIdx) {
                    case 0: optTag = "default"; break;
                    case 1: imp.LabelCurves = true; optTag = "LabelCurves"; break;
                    case 2: imp.StrictRounding = true; optTag = "StrictRounding"; break;
                    case 3: imp.AllowCurveContraction = false; optTag = "NoCurveContract"; break;
                    case 4: imp.ComputeExactVertices = true; optTag = "ExactVerts"; break;
                    case 5: imp.CheckTargetSelfIntersections = true; imp.LabelCurves = true; optTag = "CheckTgtSI+Label"; break;
                    case 6: imp.SafeRounding = false; optTag = "NoSafeRounding"; break;
                    case 7: imp.StrictRounding = true; imp.LabelCurves = true; imp.ComputeExactVertices = true; optTag = "Strict+Label+ExactV"; break;
                    case 8: imp.AllowCurveContraction = false; imp.StrictRounding = true; optTag = "NoContract+Strict"; break;
                    default: imp.RoundingMaxDisplacement = 1e-6; imp.StrictRounding = true; optTag = "Disp1e-6+Strict"; break;
                }
                optTags.Add(optTag);

                bool ok;
                try { ok = imp.Compute(); }
                catch (Exception ex) {
                    anomalies.Add($"[EXC] seed={seed} opt={optTag} desc={sc.Description} -> {ex.GetType().Name}: {ex.Message}");
                    cts.Dispose();
                    continue;
                }
                cts.Dispose();

                if (!ok) { refused++; continue; }
                succeeded++;
                if (!imp.RoundingClean && imp.SafeRounding) marked++;

                var lim = T2IndependentOracle.MethodLimits.ExactSurfaceOrCut("ExactMeshImprint", diag, imp.SafeRounding ? imp.RoundingMaxDisplacement : 1e-5);
                string err = T2IndependentOracle.VerifyImprint(target, cutters, imp.Result, imp.SourceTriangle, imp.CurveEdges, lim.AddedDistLimit);
                if (err != "") {
                    anomalies.Add($"[IMPRINT] seed={seed} opt={optTag} rndClean={imp.RoundingClean} hasCracks={imp.HasCracks} err='{err}' desc={sc.Description}");
                    continue;
                }

                // Check CurveId coverage if LabelCurves
                if (imp.LabelCurves && imp.CurveEdges.Count > 0) {
                    int missing = imp.CurveEdges.Count(ek => !imp.CurveId.ContainsKey(ek));
                    if (missing > 0)
                        anomalies.Add($"[CURVEID] seed={seed} opt={optTag} {missing}/{imp.CurveEdges.Count} CurveEdges missing from CurveId");
                }
                // Check ResultExactVertices if ComputeExactVertices
                if (imp.ComputeExactVertices) {
                    if (imp.ResultExactVertices == null || imp.ResultExactVertices.Length < imp.Result.MaxVertexID)
                        anomalies.Add($"[EXACTV-LEN] seed={seed} opt={optTag} ResultExactVertices too short");
                    else {
                        int zeroW = imp.Result.VertexIndices().Count(v => imp.ResultExactVertices[v].W.IsZero);
                        if (zeroW > 0)
                            anomalies.Add($"[EXACTV-ZERO] seed={seed} opt={optTag} {zeroW} live vertices have W==0");
                    }
                }
                // Check exact SI when SafeRounding && RoundingClean
                if (imp.SafeRounding && imp.RoundingClean) {
                    var si = T2IndependentOracle.CheckExactIntersections(imp.Result);
                    if (si.ZeroAreaTriangles > 0 || si.TotalIntersections > 0)
                        anomalies.Add($"[CLEAN-SI] seed={seed} opt={optTag} rndClean=True zero={si.ZeroAreaTriangles} cross={si.CrossingPairs} cop={si.CoplanarOverlapPairs} edge={si.SharedEdgeOverlapPairs} ({si.FirstDetail}) desc={sc.Description}");
                }
            }

            sw.Stop();
            LogSummary(output, "ExactMeshImprint", calls, optTags.Count, succeeded, refused, marked, anomalies, sw.Elapsed);
        }

        [Fact]
        [Trait("Category", "Slow")]
        public void T2_Campaign_06_SolidPlaneCut_And_MeshPlaneCut_200Cases()
        {
            var sw = Stopwatch.StartNew();
            var anomalies = new List<string>();
            var optTags = new HashSet<string>();
            int calls = 0, succeeded = 0, refused = 0, marked = 0;

            // 120 SolidPlaneCut cases (seeds 6000..6119)
            for (int seed = 6000; seed < 6120; ++seed) {
                calls++;
                var ps = T2RandomGenerator.BuildPlaneCutScene(seed);
                int optIdx = seed % 6;
                string optTag;
                var cut = new SolidPlaneCut(ps.Solid, ps.PlaneOrigin, ps.PlaneNormal);
                switch (optIdx) {
                    case 0: optTag = "SolidCut:default"; break;
                    case 1: cut.ComputeRemoved = false; optTag = "SolidCut:KeptOnly"; break;
                    case 2: cut.ReadOneSide = false; optTag = "SolidCut:NoReadOneSide"; break;
                    case 3:
                        // Add triangle groups to verify CutGroupID and group preservation
                        ps.Solid.EnableTriangleGroups(1);
                        optTag = "SolidCut:TriGroups";
                        break;
                    case 4:
                        // Also test CutEach parallel determinism against single Compute!
                        optTag = "SolidCut:CutEach";
                        break;
                    default: optTag = "SolidCut:default2"; break;
                }
                optTags.Add(optTag);

                bool ok;
                try { ok = cut.Compute(); }
                catch (Exception ex) {
                    anomalies.Add($"[EXC] seed={seed} opt={optTag} desc={ps.Description} -> {ex.GetType().Name}: {ex.Message}");
                    continue;
                }
                if (!ok) { refused++; continue; }
                succeeded++;

                if (cut.KeptKind == SolidPlaneCut.HalfKind.SolidWithContacts || cut.RemovedKind == SolidPlaneCut.HalfKind.SolidWithContacts)
                    marked++;

                // Check Kept and Removed manifoldness + exact SI (when HalfKind == Solid!)
                foreach (var pair in new[] { ("Kept", cut.Kept, cut.KeptKind), ("Removed", cut.Removed, cut.RemovedKind) }) {
                    if (pair.Item1 == "Removed" && !cut.ComputeRemoved) continue;
                    if (pair.Item3 == SolidPlaneCut.HalfKind.Empty) {
                        if (pair.Item2 != null && pair.Item2.TriangleCount > 0)
                            anomalies.Add($"[EMPTY-NONZERO] seed={seed} opt={optTag} {pair.Item1}Kind=Empty but tris={pair.Item2.TriangleCount}");
                        continue;
                    }
                    string cm = T2IndependentOracle.ClosedManifold(pair.Item2);
                    if (cm != "") {
                        anomalies.Add($"[MANIFOLD] seed={seed} opt={optTag} {pair.Item1} kind={pair.Item3} isExact={cut.IsExact} cm='{cm}' desc={ps.Description}");
                        continue;
                    }
                    if (pair.Item3 == SolidPlaneCut.HalfKind.Solid) {
                        var si = T2IndependentOracle.CheckExactIntersections(pair.Item2);
                        if (si.ZeroAreaTriangles > 0 || si.TotalIntersections > 0)
                            anomalies.Add($"[SOLID-HAS-SI] seed={seed} opt={optTag} {pair.Item1} kind=Solid isExact={cut.IsExact} zero={si.ZeroAreaTriangles} cross={si.CrossingPairs} cop={si.CoplanarOverlapPairs} edge={si.SharedEdgeOverlapPairs} ({si.FirstDetail}) desc={ps.Description}");
                    }
                }

                // Exact halves additivity & exact-fraction membership (skip doubledSides where input signed vol is 0)
                if (cut.ComputeRemoved && !ps.HasDoubledSides) {
                    double diag = T2IndependentOracle.Bounds(ps.Solid).diag;
                    var lim = T2IndependentOracle.MethodLimits.SolidPlaneCut(diag, cut.IsExact);
                    string err = T2IndependentOracle.VerifyPlaneCutHalves(ps.Solid, cut.Kept, cut.Removed, ps.PlaneOrigin, ps.PlaneNormal, lim, seed + 60000);
                    if (err != "")
                        anomalies.Add($"[CUT-VERIFY] seed={seed} opt={optTag} isExact={cut.IsExact} kKind={cut.KeptKind} rKind={cut.RemovedKind} err='{err}' desc={ps.Description}");
                }

                // CutEach determinism check on optIdx == 4
                if (optIdx == 4) {
                    var origins = new[] { ps.PlaneOrigin, ps.PlaneOrigin + 0.1 * ps.PlaneNormal.Normalized, ps.PlaneOrigin, ps.PlaneOrigin };
                    var normals = new[] { ps.PlaneNormal, ps.PlaneNormal, -ps.PlaneNormal, ps.PlaneNormal };
                    var batch = SolidPlaneCut.CutEach(ps.Solid, origins, normals, true);
                    if (batch[0].Status != cut.Status ||
                        (batch[0].Kept?.TriangleCount ?? -1) != (cut.Kept?.TriangleCount ?? -1) ||
                        (batch[0].Removed?.TriangleCount ?? -1) != (cut.Removed?.TriangleCount ?? -1))
                        anomalies.Add($"[CUTEACH-DIFF] seed={seed} CutEach[0] differs from single Compute()");
                }
            }

            // 80 MeshPlaneCut cases (seeds 6500..6579)
            for (int seed = 6500; seed < 6580; ++seed) {
                calls++;
                var ps = T2RandomGenerator.BuildPlaneCutScene(seed);
                if (ps.HasDoubledSides) continue;
                int optIdx = seed % 5;
                string optTag;
                DMesh3 mK = new DMesh3(ps.Solid);
                DMesh3 mR = new DMesh3(ps.Solid);
                Vector3d nUnit = ps.PlaneNormal.Normalized;
                var cK = new MeshPlaneCut(mK, ps.PlaneOrigin, nUnit);
                var cR = new MeshPlaneCut(mR, ps.PlaneOrigin, -nUnit);
                switch (optIdx) {
                    case 0: optTag = "MeshPlaneCut:default"; break;
                    case 1: cK.CollapseDegenerateEdgesOnCut = false; cR.CollapseDegenerateEdgesOnCut = false; optTag = "MeshPlaneCut:NoCollapse"; break;
                    case 2: cK.RelativeDegenerateEdgeTol = 1e-5; cR.RelativeDegenerateEdgeTol = 1e-5; optTag = "MeshPlaneCut:RelTol1e-5"; break;
                    case 3: cK.DegenerateEdgeTol = 0; cR.DegenerateEdgeTol = 0; optTag = "MeshPlaneCut:AbsTol0"; break;
                    default: optTag = "MeshPlaneCut:FillHoles"; break;
                }
                optTags.Add(optTag);

                bool okK, okR;
                try {
                    okK = cK.Cut() && !cK.CutLoopsFailed && cK.FillHoles();
                    okR = cR.Cut() && !cR.CutLoopsFailed && cR.FillHoles();
                } catch (Exception ex) {
                    anomalies.Add($"[EXC] seed={seed} opt={optTag} desc={ps.Description} -> {ex.GetType().Name}: {ex.Message}");
                    continue;
                }
                if (!okK || !okR || cK.CapNotClean || cR.CapNotClean || cK.CutDefects != MeshRobustRepair.Defects.None || cR.CutDefects != MeshRobustRepair.Defects.None) {
                    if (okK && okR) marked++; else refused++;
                    continue;
                }
                succeeded++;

                // Unmarked MeshPlaneCut + FillHoles (CutDefects == None, CapNotClean == false, FillHoles == true):
                double diag = T2IndependentOracle.Bounds(ps.Solid).diag;
                double maxAbs = T2IndependentOracle.MaxAbsCoord(ps.Solid);
                var lim = T2IndependentOracle.MethodLimits.MeshPlaneCut(diag, double.IsNaN(cK.EffectiveDegenerateEdgeTol) ? 0 : cK.EffectiveDegenerateEdgeTol, maxAbs);
                if (mK.TriangleCount > 0) {
                    string cmK = T2IndependentOracle.ClosedManifold(mK);
                    if (cmK != "") { anomalies.Add($"[MPC-MANIFOLD-K] seed={seed} opt={optTag} CutDefects=None cm='{cmK}' desc={ps.Description}"); continue; }
                }
                if (mR.TriangleCount > 0) {
                    string cmR = T2IndependentOracle.ClosedManifold(mR);
                    if (cmR != "") { anomalies.Add($"[MPC-MANIFOLD-R] seed={seed} opt={optTag} CutDefects=None cm='{cmR}' desc={ps.Description}"); continue; }
                }
                string err = T2IndependentOracle.VerifyPlaneCutHalves(ps.Solid, mK, mR, ps.PlaneOrigin, nUnit, lim, seed + 65000);
                if (err != "")
                    anomalies.Add($"[MPC-VERIFY] seed={seed} opt={optTag} CutDefects=None err='{err}' desc={ps.Description}");
            }

            sw.Stop();
            LogSummary(output, "SolidPlaneCut+MeshPlaneCut", calls, optTags.Count, succeeded, refused, marked, anomalies, sw.Elapsed);
        }

        [Fact]
        [Trait("Category", "Slow")]
        public void T2_Campaign_07a_ExactPlanarSimplify_60Cases()
        {
            var sw = Stopwatch.StartNew();
            var anomalies = new List<string>();
            var optTags = new HashSet<string>();
            int calls = 0, succeeded = 0, refused = 0, marked = 0;

            for (int seed = 7500; seed < 7560; ++seed) {
                calls++;
                // Exact integer orthogonal permutations (exact 0/1/-1 entries, zero cos(pi/2)=6e-17 ripple!)
                Matrix3d rot = Matrix3d.Identity;
                int perm = seed % 6;
                if (perm == 1) rot = new Matrix3d(0, -1, 0, 1, 0, 0, 0, 0, 1);
                else if (perm == 2) rot = new Matrix3d(-1, 0, 0, 0, -1, 0, 0, 0, 1);
                else if (perm == 3) rot = new Matrix3d(0, 1, 0, -1, 0, 0, 0, 0, 1);
                else if (perm == 4) rot = new Matrix3d(1, 0, 0, 0, 0, -1, 0, 1, 0);
                else if (perm == 5) rot = new Matrix3d(0, 0, 1, 0, 1, 0, -1, 0, 0);
                var shift = seed % 2 == 0 ? new Vector3d(500000, 500000, 120) : Vector3d.Zero;
                int sub0 = 3 + (seed % 3);
                int sub1 = 2 + ((seed / 3) % 3);
                double dx = 0.5 + 0.25 * (seed % 5);
                double dy = 0.25 * ((seed / 5) % 4);
                var solids = new List<DMesh3> {
                    T2RandomGenerator.Transform(T2RandomGenerator.MakeBox(new Vector3d(0, 0, 0), new Vector3d(3, 3, 2), sub0), rot, 1.0, shift),
                    T2RandomGenerator.Transform(T2RandomGenerator.MakeBox(new Vector3d(dx, 0, 0), new Vector3d(dx + 3, 3, 2), sub1), rot, 1.0, shift),
                    T2RandomGenerator.Transform(T2RandomGenerator.MakeBox(new Vector3d(0.5, dy, 0), new Vector3d(3.5, dy + 3, 2), sub1), rot, 1.0, shift)
                };
                string optTag = "PlanarSimplify:true_vs_false";
                optTags.Add(optTag);

                var cts1 = new CancellationTokenSource(TimeSpan.FromSeconds(15));
                var cts2 = new CancellationTokenSource(TimeSpan.FromSeconds(15));
                var pSimp = new ExactMeshPartition(solids) { Rule = PartitionMaterialRule.ExactOccupancyMask, SimplifyFlatRegions = true, StrictRounding = true, Cancellation = cts1.Token };
                var pRaw = new ExactMeshPartition(solids) { Rule = PartitionMaterialRule.ExactOccupancyMask, SimplifyFlatRegions = false, StrictRounding = true, Cancellation = cts2.Token };
                bool okS = pSimp.Compute();
                bool okR = pRaw.Compute();
                cts1.Dispose(); cts2.Dispose();
                if (!okS || !okR) { refused++; continue; }
                succeeded++;

                if (pSimp.MaterialIds.Count() != pRaw.MaterialIds.Count()) {
                    anomalies.Add($"[SIMP-MATCOUNT] seed={seed} simpMats={pSimp.MaterialIds.Count()} != rawMats={pRaw.MaterialIds.Count()}");
                    continue;
                }
                double diag = T2IndependentOracle.Bounds(solids[0]).diag;
                var lim = T2IndependentOracle.MethodLimits.ExactSurfaceOrCut("ExactPlanarSimplify", diag, 1e-5);
                foreach (int mid in pSimp.MaterialIds) {
                    DMesh3 mS = pSimp.ExtractMaterial(mid);
                    DMesh3 mR = pRaw.ExtractMaterial(mid);
                    string cm = T2IndependentOracle.ClosedManifold(mS);
                    if (cm != "") { anomalies.Add($"[SIMP-MANIFOLD] seed={seed} mid={mid} cm='{cm}'"); break; }
                    var sd = T2IndependentOracle.SurfaceDistanceBothWays(mR, mS);
                    if (sd.LostMax > lim.LostDistLimit || sd.AddedMax > lim.AddedDistLimit) {
                        anomalies.Add($"[SIMP-DRIFT] seed={seed} mid={mid} lost={sd.LostMax:G4} added={sd.AddedMax:G4} > {lim.LostDistLimit:G4}");
                        break;
                    }
                    double vS = T2IndependentOracle.SignedVolume(mS), vR = T2IndependentOracle.SignedVolume(mR);
                    if (Math.Abs(vS - vR) > 1e-5 * Math.Max(Math.Abs(vR), 1.0)) {
                        anomalies.Add($"[SIMP-VOL] seed={seed} mid={mid} vSimp={vS:G10} != vRaw={vR:G10}");
                        break;
                    }
                }
            }

            sw.Stop();
            LogSummary(output, "ExactPlanarSimplify", calls, optTags.Count, succeeded, refused, marked, anomalies, sw.Elapsed);
        }

        [Fact]
        [Trait("Category", "Slow")]
        public void T2_Campaign_07b_MeshMeshCut_60Cases()
        {
            var sw = Stopwatch.StartNew();
            var anomalies = new List<string>();
            var optTags = new HashSet<string>();
            int calls = 0, succeeded = 0, refused = 0, marked = 0;

            for (int seed = 7000; seed < 7060; ++seed) {
                calls++;
                var sc = T2RandomGenerator.BuildCleanSolidScene(seed, 2, 2);
                DMesh3 target = new DMesh3(sc.Solids[0]);
                DMesh3 origTarget = new DMesh3(target);
                DMesh3 cutter = sc.Solids[1];
                double diag = T2IndependentOracle.Bounds(target).diag;
                string optTag = "MeshMeshCut:RefuseContact";
                optTags.Add(optTag);

                var csw = Stopwatch.StartNew();
#pragma warning disable 618
                var cut = new MeshMeshCut {
                    Target = target,
                    CutMesh = cutter,
                    RefuseContact = true,
                    VertexSnapTol = 1e-5 * diag
                };
                try {
                    cut.Compute();
                } catch (Exception ex) {
                    anomalies.Add($"[MMC-EXC] seed={seed} desc={sc.Description} -> {ex.GetType().Name}: {ex.Message}");
                    continue;
                }
                if (csw.Elapsed.TotalSeconds > 3.0)
                    anomalies.Add($"[MMC-SLOW] seed={seed} sec={csw.Elapsed.TotalSeconds:F1} status={cut.Status} desc={sc.Description}");

                if (cut.Status == MeshMeshCut.CutStatus.ContactDetected) {
                    refused++;
                    if (target.TriangleCount != origTarget.TriangleCount || target.VertexCount != origTarget.VertexCount)
                        anomalies.Add($"[MMC-MUTATED-ON-REFUSE] seed={seed} Status=ContactDetected but Target changed!");
                    continue;
                }
                if (cut.FailedSegmentInsertions > 0) { marked++; continue; }
                succeeded++;

                var sd = T2IndependentOracle.SurfaceDistanceBothWays(origTarget, target);
                double lim = Math.Max(1e-7 * diag, 4.0 * cut.VertexSnapTol);
                if (sd.LostMax > lim || sd.AddedMax > lim)
                    anomalies.Add($"[MMC-DRIFT] seed={seed} lost={sd.LostMax:G4} added={sd.AddedMax:G4} > {lim:G4} desc={sc.Description}");

                try { cut.RemoveContained(); }
                catch (Exception ex) {
                    anomalies.Add($"[MMC-REM-EXC] seed={seed} desc={sc.Description} -> {ex.GetType().Name}: {ex.Message}");
                }
#pragma warning restore 618
            }

            sw.Stop();
            LogSummary(output, "MeshMeshCut", calls, optTags.Count, succeeded, refused, marked, anomalies, sw.Elapsed);
        }
    }
}
