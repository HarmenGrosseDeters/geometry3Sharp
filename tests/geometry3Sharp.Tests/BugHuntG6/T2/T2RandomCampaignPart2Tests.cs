using System;
using System.Collections.Generic;
using System.Globalization;
using System.Linq;
using g3;
using gs;
using Xunit;
using Xunit.Abstractions;

namespace geometry3Sharp.Tests.BugHuntG6.T2
{
    /// <summary>
    /// Second wave of deterministic seeded random tests for Bug Hunt Wave T2 (Campaigns 08-09),
    /// targeting option pairs and interactions not covered in Campaigns 01-07:
    /// - SolidBooleanPipeline: BatchUnion (ForceBatched), DoubledPartsMode (ReadOneSide/Report/Refuse),
    ///   SheetExtension (StatedSheets/AlsoAutoRoutedTools, 1 and 2 short sheets, rotated, + InputGrid),
    ///   SeparateSelfContacts + PairContactsMode + TargetFraction + Verification,
    ///   RepairOnRefusal + Verification, PreserveTriangleGroups + GroupOffsets + TrackFaceProvenance.
    /// - ExactMeshPartition: AbsorbThinCells=false, EnableCoupledEscalation=false, MaxRoundingCandidatesPerVertex,
    ///   TrackFaceProvenance, SimplifyFlatRegions=false, Orientation=ByNesting/AreaMajority, Custom sparse IDs,
    ///   self-contacting material pinches (SafeRounding true/false, StrictRounding true/false).
    /// - ToleranceBandBoolean: null Inner, EnvelopeViolation with VerifyEnvelopeContainment=false/true,
    ///   MaxSupervaluationUncertainInputs=0 vs 10, Custom predicates, non-convex FromNominal, tautologies/contradictions.
    /// - ExactMeshImprint: open target + open cutter, coplanar overlap, multi-cutter, LabelCurves + ComputeExactVertices,
    ///   AllowCurveContraction=false, SafeRounding=false, StrictRounding=true, unwelded seam target.
    /// - SolidPlaneCut &amp; MeshPlaneCut: CutEach parity, ReadOneSide on doubled solids, ComputeRemoved=false,
    ///   CutGroupID, MeshPlaneCut hollow/L-shape/CutFaceSet/CollapseDegenerateEdgesOnCut=false/non-unit normals.
    /// </summary>
    public class T2RandomCampaignPart2Tests
    {
        readonly ITestOutputHelper output;

        public T2RandomCampaignPart2Tests(ITestOutputHelper output)
        {
            this.output = output;
        }

        static double SceneDiag(IEnumerable<DMesh3> meshes)
        {
            Vector3d lo = new Vector3d(double.PositiveInfinity, double.PositiveInfinity, double.PositiveInfinity);
            Vector3d hi = new Vector3d(double.NegativeInfinity, double.NegativeInfinity, double.NegativeInfinity);
            bool any = false;
            foreach (var m in meshes) {
                if (m == null) continue;
                foreach (int v in m.VertexIndices()) {
                    Vector3d p = m.GetVertex(v);
                    lo = new Vector3d(Math.Min(lo.x, p.x), Math.Min(lo.y, p.y), Math.Min(lo.z, p.z));
                    hi = new Vector3d(Math.Max(hi.x, p.x), Math.Max(hi.y, p.y), Math.Max(hi.z, p.z));
                    any = true;
                }
            }
            return any ? Math.Max((hi - lo).Length, 1e-12) : 1.0;
        }

        static void AssignGroups(DMesh3 m, int baseGroup)
        {
            m.EnableTriangleGroups(baseGroup);
            int idx = 0;
            foreach (int t in m.TriangleIndices()) {
                m.SetTriangleGroup(t, baseGroup + (idx % 3));
                idx++;
            }
        }

        static string CheckSolidResultBasic(DMesh3 res, double diag, bool allowContacts, bool expectClosed = true)
        {
            if (res == null || res.TriangleCount == 0) return "";
            if (expectClosed) {
                string cm = T2IndependentOracle.ClosedManifold(res);
                if (cm != "") return $"closed/manifold failed: {cm}";
            }
            var ix = T2IndependentOracle.CheckExactIntersections(res);
            if (!allowContacts && ix.TotalIntersections > 0)
                return $"intersections={ix.TotalIntersections} ({ix.FirstDetail})";
            if (allowContacts && (ix.CrossingPairs > 0 || ix.CoplanarOverlapPairs > 0))
                return $"proper crossings={ix.CrossingPairs}, coplanar={ix.CoplanarOverlapPairs} ({ix.FirstDetail})";
            return "";
        }

        [Fact]
        public void T2_Campaign_08_SolidBooleanPipeline_AdvancedOptions_100Cases()
        {
            var anomalies = new List<string>();
            int okCount = 0, refusedCount = 0, markedCount = 0;
            var combos = new HashSet<string>();

            // Part A (25 cases): BatchUnion = ForceBatched (3-6 solids) x Verification, MinThickness, PreserveTriangleGroups, TargetFraction, TrackFaceProvenance
            for (int seed = 8000; seed < 8025; ++seed) {
                var rng = new Random(seed);
                int n = 3 + rng.Next(4); // 3..6 solids
                var solids = new List<DMesh3>();
                for (int i = 0; i < n; ++i) {
                    Vector3d lo = new Vector3d(rng.NextDouble() * 2.0, rng.NextDouble() * 2.0, rng.NextDouble() * 2.0);
                    Vector3d sz = new Vector3d(0.8 + rng.NextDouble() * 1.4, 0.8 + rng.NextDouble() * 1.4, 0.8 + rng.NextDouble() * 1.4);
                    DMesh3 b = (i % 3 == 2) ? T2RandomGenerator.MakeSphere(lo + 0.5 * sz, 0.65, 4)
                                            : T2RandomGenerator.MakeBox(lo, lo + sz, 2);
                    if (seed % 5 == 0) AssignGroups(b, 10 * (i + 1));
                    solids.Add(b);
                }
                bool useGroups = (seed % 5 == 0);
                bool useProv = (seed % 7 == 0);
                bool useVerif = (seed % 2 == 0);
                bool useRed = (seed % 3 == 0);
                double minThick = (seed % 4 == 0) ? 0.01 : 0.0;
                double grid = (seed % 6 == 0) ? 1.0 / 256.0 : 0.0;
                string tag = $"Batch(grp={useGroups},prov={useProv},ver={useVerif},red={useRed},mt={minThick > 0},g={grid > 0})";
                combos.Add(tag);

                var pipe = new SolidBooleanPipeline(solids, ExactMeshBoolean.Operations.Union) {
                    BatchUnion = SolidBooleanPipeline.BatchUnionModes.ForceBatched,
                    PreserveTriangleGroups = useGroups,
                    TrackFaceProvenance = useProv,
                    Verification = useVerif
                        ? (SolidBooleanPipeline.VerificationModes.Standard | SolidBooleanPipeline.VerificationModes.InputIntentGuard)
                        : SolidBooleanPipeline.VerificationModes.None,
                    TargetFraction = useRed ? 0.65 : 0.0,
                    MinThickness = minThick,
                    InputGrid = grid
                };
                if (useGroups) {
                    pipe.GroupOffsets = new int[n];
                    for (int i = 0; i < n; ++i) pipe.GroupOffsets[i] = 100 * (i + 1);
                }
                bool ok = pipe.Compute();
                if (!ok) {
                    refusedCount++;
                    continue;
                }
                okCount++;
                bool marked = !pipe.Report.Clean || pipe.Report.RepairVolumeNotConfirmed;
                if (marked) markedCount++;
                if (pipe.Result == null) {
                    anomalies.Add($"seed={seed} {tag}: ok=true but Result==null");
                    continue;
                }
                double diag = SceneDiag(solids);
                string basic = CheckSolidResultBasic(pipe.Result, diag, pipe.Report.OnlyContacts || !pipe.Report.Clean);
                if (basic != "" && pipe.Report.Clean)
                    anomalies.Add($"seed={seed} {tag}: Clean=true but {basic}");

                double margin = Math.Max(1e-3 * diag, grid > 0 ? 4.0 * grid : 0.0) + (useRed ? 0.05 * diag : 0.0);
                if (!useRed) {
                    string mem = T2IndependentOracle.VerifyBooleanMembershipExact(
                        solids, pipe.Result, w => w.Any(x => x > 0), 50, seed + 17, margin);
                    if (mem != "")
                        anomalies.Add($"seed={seed} {tag}: {mem}");
                }
                if (useGroups && !pipe.Result.HasTriangleGroups)
                    anomalies.Add($"seed={seed} {tag}: PreserveTriangleGroups=true but Result.HasTriangleGroups==false");
                if (useProv && !useRed && pipe.ResultProvenance == null && pipe.Result.TriangleCount > 0)
                    anomalies.Add($"seed={seed} {tag}: TrackFaceProvenance=true (no red) but ResultProvenance==null");
                if (useProv && !useRed && pipe.ResultProvenance != null) {
                    foreach (int t in pipe.Result.TriangleIndices()) {
                        var pr = pipe.ResultProvenance[t];
                        if (pr.MeshIndex < 0 || pr.MeshIndex >= n || !solids[pr.MeshIndex].IsTriangle(pr.SourceTriangle)) {
                            anomalies.Add($"seed={seed} {tag}: invalid provenance at tri {t}: mesh={pr.MeshIndex} src={pr.SourceTriangle}");
                            break;
                        }
                    }
                }
            }

            // Part B (20 cases): DoubledPartsMode (ReadOneSide / Report / Refuse) + RepairOnRefusal + Verification
            for (int seed = 8025; seed < 8045; ++seed) {
                var rng = new Random(seed);
                DMesh3 cleanA = T2RandomGenerator.MakeBox(new Vector3d(0, 0, 0), new Vector3d(2, 2, 2), 2);
                DMesh3 cleanB = T2RandomGenerator.MakeBox(new Vector3d(1, 0.5, 0.25), new Vector3d(3, 2.5, 1.75), 2);
                if (seed % 3 == 0) {
                    var rot = Matrix3d.AxisAngleD(new Vector3d(1, 2, 3).Normalized, 25 + (seed % 7) * 15);
                    cleanA = T2RandomGenerator.Transform(cleanA, rot, 1.0, new Vector3d(500, -300, 50));
                    cleanB = T2RandomGenerator.Transform(cleanB, rot, 1.0, new Vector3d(500, -300, 50));
                }
                DMesh3 inpA = (seed % 2 == 0) ? T2RandomGenerator.MakeDoubledSides(cleanA) : new DMesh3(cleanA);
                DMesh3 inpB = (seed % 2 == 1 || seed % 4 == 0) ? T2RandomGenerator.MakeDoubledSides(cleanB) : new DMesh3(cleanB);

                var mode = (seed % 3 == 0) ? SolidBooleanPipeline.DoubledPartsModes.ReadOneSide
                         : (seed % 3 == 1) ? SolidBooleanPipeline.DoubledPartsModes.Report
                                           : SolidBooleanPipeline.DoubledPartsModes.Refuse;
                var op = (ExactMeshBoolean.Operations)(seed % 3);
                bool ror = (seed % 4 == 0);
                bool ver = (seed % 5 == 0);
                string tag = $"Doubled({op},{mode},ror={ror},ver={ver})";
                combos.Add(tag);

                var pipe = new SolidBooleanPipeline(new[] { inpA, inpB }, op) {
                    DoubledPartsMode = mode,
                    RepairOnRefusal = ror,
                    Verification = ver ? SolidBooleanPipeline.VerificationModes.Standard : SolidBooleanPipeline.VerificationModes.None
                };
                bool ok = pipe.Compute();
                if (mode == SolidBooleanPipeline.DoubledPartsModes.Refuse && !ror) {
                    if (ok)
                        anomalies.Add($"seed={seed} {tag}: expected Refuse on doubled input but got Success");
                    else
                        refusedCount++;
                    continue;
                }
                if (!ok) {
                    refusedCount++;
                    continue;
                }
                okCount++;
                if (!pipe.Report.Clean || pipe.Report.RepairVolumeNotConfirmed) markedCount++;

                if (mode == SolidBooleanPipeline.DoubledPartsModes.ReadOneSide && pipe.Report.Clean) {
                    double diag = SceneDiag(new[] { cleanA, cleanB });
                    Func<int[], bool> pred = op == ExactMeshBoolean.Operations.Union
                        ? (Func<int[], bool>)(w => w[0] > 0 || w[1] > 0)
                        : op == ExactMeshBoolean.Operations.Intersection
                            ? (Func<int[], bool>)(w => w[0] > 0 && w[1] > 0)
                            : (Func<int[], bool>)(w => w[0] > 0 && w[1] <= 0);
                    string mem = T2IndependentOracle.VerifyBooleanMembershipExact(
                        new[] { cleanA, cleanB }, pipe.Result, pred, 45, seed + 33, 1e-3 * diag);
                    if (mem != "")
                        anomalies.Add($"seed={seed} {tag}: {mem}");
                }
            }

            // Part C (25 cases): SheetExtension (StatedSheets, AlsoAutoRoutedTools, 1 and 2 short sheets, rotated, + InputGrid + Verification)
            for (int seed = 8045; seed < 8070; ++seed) {
                var rng = new Random(seed);
                DMesh3 work = T2RandomGenerator.MakeBox(new Vector3d(0, 0, 0), new Vector3d(4, 4, 4), 2);
                double inset = 0.04 + 0.08 * rng.NextDouble(); // 1%-3% of box size (well within 5% sheet diag limit!)
                double zCut = 1.2 + 1.6 * rng.NextDouble();
                DMesh3 sheet1 = T2RandomGenerator.MakeRectSheet(
                    new Vector3d(2.0, 2.0, zCut), Vector3d.AxisX, Vector3d.AxisY, 2.0 - inset, 2.0 - inset, 3);
                // Make normal point +Z (so below zCut is behind sheet -> removed, or above stays)
                var inputs = new List<DMesh3> { work, sheet1 };
                bool twoSheets = (seed % 5 == 0);
                if (twoSheets) {
                    double xCut = 1.3 + 1.4 * rng.NextDouble();
                    DMesh3 sheet2 = T2RandomGenerator.MakeRectSheet(
                        new Vector3d(xCut, 2.0, 2.0), Vector3d.AxisY, Vector3d.AxisZ, 2.0 - inset, 2.0 - inset, 3);
                    inputs.Add(sheet2);
                }
                if (seed % 3 == 0) {
                    var rot = Matrix3d.AxisAngleD(new Vector3d(0.4, 0.7, 0.5).Normalized, 15 + (seed % 8) * 19);
                    Vector3d shift = (seed % 6 == 0) ? new Vector3d(500000, 500000, 50) : new Vector3d(10, -20, 5);
                    for (int i = 0; i < inputs.Count; ++i)
                        inputs[i] = T2RandomGenerator.Transform(inputs[i], rot, 1.0, shift);
                }

                bool stated = (seed % 2 == 0);
                bool useVerif = (seed % 4 == 0);
                bool useGrid = (seed % 7 == 0);
                var extMode = stated
                    ? SolidBooleanPipeline.SheetExtensionModes.StatedSheets
                    : SolidBooleanPipeline.SheetExtensionModes.AlsoAutoRoutedTools;
                string tag = $"SheetExt(stated={stated},two={twoSheets},ver={useVerif},grid={useGrid})";
                combos.Add(tag);

                var pipe = new SolidBooleanPipeline(inputs, ExactMeshBoolean.Operations.Difference) {
                    SheetExtension = extMode,
                    Verification = useVerif ? SolidBooleanPipeline.VerificationModes.Standard : SolidBooleanPipeline.VerificationModes.None,
                    InputGrid = useGrid ? 1.0 / 512.0 : 0.0
                };
                if (stated) {
                    pipe.InputRoles = new List<ExactMeshBoolean.InputRole> { ExactMeshBoolean.InputRole.Solid, ExactMeshBoolean.InputRole.Sheet };
                    if (twoSheets) pipe.InputRoles.Add(ExactMeshBoolean.InputRole.Sheet);
                }
                bool ok = pipe.Compute();
                if (!ok) {
                    refusedCount++;
                    continue;
                }
                okCount++;
                if (!pipe.Report.Clean) markedCount++;
                double diag = SceneDiag(inputs);
                if (pipe.Result != null && pipe.Result.TriangleCount > 0 && pipe.Report.Clean) {
                    string basic = CheckSolidResultBasic(pipe.Result, diag, pipe.Report.OnlyContacts);
                    if (basic != "")
                        anomalies.Add($"seed={seed} {tag}: Clean=true but {basic}");
                    double vWork = T2IndependentOracle.SignedVolume(inputs[0]);
                    double vRes = T2IndependentOracle.SignedVolume(pipe.Result);
                    if (vRes <= 0 || vRes >= vWork * 1.001)
                        anomalies.Add($"seed={seed} {tag}: impossible cut volume vRes={vRes:G6} vs vWork={vWork:G6}");
                }
            }

            // Part D (15 cases): SeparateSelfContacts + PairContactsMode + TargetFraction + Verification
            for (int seed = 8070; seed < 8085; ++seed) {
                // Two diagonal boxes sharing edge (2,2,z) -> self-contacting union or difference
                DMesh3 a = T2RandomGenerator.MakeBox(new Vector3d(0, 0, 0), new Vector3d(2, 2, 2), 2);
                DMesh3 b = T2RandomGenerator.MakeBox(new Vector3d(2, 2, 0), new Vector3d(4, 4, 2), 2);
                DMesh3 c = T2RandomGenerator.MakeBox(new Vector3d(0, 0, -1), new Vector3d(4, 4, 0), 2); // joins them into ONE solid with self-contact along (2,2,0..2)!
                var inputs = new List<DMesh3> { a, b, c };
                if (seed % 3 == 0) {
                    var rot = Matrix3d.AxisAngleD(new Vector3d(1, 3, 2).Normalized, 37 + (seed % 5) * 20);
                    for (int i = 0; i < inputs.Count; ++i)
                        inputs[i] = T2RandomGenerator.Transform(inputs[i], rot, 1.0, new Vector3d(100, -50, 25));
                }
                double sep = (seed % 2 == 0) ? 1e-3 : 5e-3;
                var pairMode = (SolidBooleanPipeline.PairContactsModes)(seed % 3);
                double tf = (seed % 2 == 1) ? 0.7 : 0.0;
                bool ver = (seed % 4 == 0);
                string tag = $"SepSelf(sep={sep},pair={pairMode},tf={tf},ver={ver})";
                combos.Add(tag);

                var pipe = new SolidBooleanPipeline(inputs, ExactMeshBoolean.Operations.Union) {
                    SeparateSelfContacts = sep,
                    PairContactsMode = pairMode,
                    TargetFraction = tf,
                    Verification = ver ? SolidBooleanPipeline.VerificationModes.Standard : SolidBooleanPipeline.VerificationModes.None
                };
                bool ok = pipe.Compute();
                if (!ok) {
                    refusedCount++;
                    continue;
                }
                okCount++;
                if (!pipe.Report.Clean) markedCount++;
                double diag = SceneDiag(inputs);
                if (pipe.Result != null && pipe.Result.TriangleCount > 0 && pipe.Report.Clean) {
                    string basic = CheckSolidResultBasic(pipe.Result, diag, false);
                    if (basic != "")
                        anomalies.Add($"seed={seed} {tag}: Clean=true (SelfContactsLeft={pipe.Report.SelfContactsLeft}) but {basic}");
                }
            }

            // Part E (15 cases): RepairOnRefusal = true on open / inconsistent / inverted-part inputs + Verification
            for (int seed = 8085; seed < 8100; ++seed) {
                DMesh3 cleanA = T2RandomGenerator.MakeBox(new Vector3d(0, 0, 0), new Vector3d(3, 3, 3), 3);
                DMesh3 cleanB = T2RandomGenerator.MakeBox(new Vector3d(1.5, 1.0, 0.5), new Vector3d(4.5, 3.5, 2.5), 2);
                DMesh3 badA = new DMesh3(cleanA);
                int kind = seed % 3;
                if (kind == 0) {
                    // Remove 1 triangle (pinhole)
                    badA.RemoveTriangle(badA.TriangleIndices().First(), false, false);
                } else if (kind == 1) {
                    // Flip 2 triangles (inconsistent orientation)
                    int cnt = 0;
                    foreach (int t in badA.TriangleIndices().ToList()) {
                        badA.ReverseTriOrientation(t);
                        if (++cnt >= 2) break;
                    }
                } else {
                    // Add an inverted satellite box beside cleanA
                    DMesh3 sat = T2RandomGenerator.MakeBox(new Vector3d(-2.5, 0, 0), new Vector3d(-1.0, 1.5, 1.5), 2);
                    sat.ReverseOrientation();
                    MeshEditor.Append(badA, sat);
                }
                bool ver = (seed % 2 == 0);
                var op = (ExactMeshBoolean.Operations)(seed % 3);
                string tag = $"RoR(kind={kind},{op},ver={ver})";
                combos.Add(tag);

                var pipe = new SolidBooleanPipeline(new[] { badA, cleanB }, op) {
                    RepairOnRefusal = true,
                    Verification = ver ? SolidBooleanPipeline.VerificationModes.Standard : SolidBooleanPipeline.VerificationModes.None
                };
                bool ok = pipe.Compute();
                if (!ok) {
                    refusedCount++;
                    continue;
                }
                okCount++;
                if (!pipe.Report.Clean || pipe.Report.RepairVolumeNotConfirmed) markedCount++;
                double diag = SceneDiag(new[] { cleanA, cleanB });
                if (pipe.Result != null && pipe.Result.TriangleCount > 0 && pipe.Report.Clean && !pipe.Report.RepairVolumeNotConfirmed) {
                    string basic = CheckSolidResultBasic(pipe.Result, diag, false);
                    if (basic != "")
                        anomalies.Add($"seed={seed} {tag}: Clean=true & Confirmed but {basic}");
                }
            }

            output.WriteLine($"[T2_Campaign_08] total=100, combos={combos.Count}, ok={okCount}, refused={refusedCount}, marked={markedCount}, ANOMALIES={anomalies.Count}");
            foreach (string a in anomalies) output.WriteLine("  ANOMALY: " + a);
            Assert.Empty(anomalies);
        }

        [Fact]
        public void T2_Campaign_09_Partition_Tolerance_Imprint_Cuts_120Cases()
        {
            var anomalies = new List<string>();
            int okCount = 0, refusedCount = 0, markedCount = 0;
            var combos = new HashSet<string>();

            // Part A (30 cases): ExactMeshPartition uncovered options (AbsorbThinCells=false, Escalation=false, WorkCap=4, Provenance, Simplify=false, ByNesting, Custom sparse IDs, pinch cases)
            for (int seed = 9000; seed < 9030; ++seed) {
                var sc = T2RandomGenerator.BuildCleanSolidScene(seed, 2, 4);
                bool absorb = (seed % 2 == 0);
                bool escal = (seed % 3 != 0);
                int cap = (seed % 5 == 0) ? 4 : 0;
                bool prov = (seed % 4 == 0);
                bool simp = (seed % 6 != 0);
                bool strict = (seed % 3 == 1);
                bool safe = (seed % 10 != 9);
                var rule = (seed % 5 == 4) ? PartitionMaterialRule.Custom
                         : (PartitionMaterialRule)(seed % 3);
                var orient = (seed % 7 == 0) ? ExactMeshBoolean.OrientationModes.ByNesting
                           : (seed % 7 == 1) ? ExactMeshBoolean.OrientationModes.AreaMajority
                                             : ExactMeshBoolean.OrientationModes.Refuse;
                string tag = $"Part(r={rule},abs={absorb},esc={escal},cap={cap},prov={prov},simp={simp},strict={strict},safe={safe},ori={orient})";
                combos.Add(tag);

                var part = new ExactMeshPartition(sc.Solids) {
                    Rule = rule,
                    AbsorbThinCells = absorb,
                    EnableCoupledEscalation = escal,
                    MaxRoundingCandidatesPerVertex = cap,
                    TrackFaceProvenance = prov,
                    SimplifyFlatRegions = simp,
                    StrictRounding = strict,
                    SafeRounding = safe,
                    Orientation = orient
                };
                if (rule == PartitionMaterialRule.Custom) {
                    part.MaterialOf = w => {
                        int sum = 0;
                        for (int i = 0; i < w.Length; ++i) if (w[i] > 0) sum++;
                        if (sum == 0) return 0;
                        return sum == 1 ? 10 : 25;
                    };
                }
                bool ok = part.Compute();
                if (!ok) {
                    refusedCount++;
                    continue;
                }
                okCount++;
                if (!part.RoundingClean) {
                    markedCount++;
                    continue; // marked as not clean; only assert clean results here (non-clean tracked separately)
                }
                double diag = SceneDiag(sc.Solids);
                double sumMatVol = 0.0;
                foreach (int mid in part.MaterialIds) {
                    DMesh3 mat = part.ExtractMaterial(mid);
                    string cm = T2IndependentOracle.ClosedManifold(mat);
                    if (cm != "")
                        anomalies.Add($"seed={seed} {tag}: RoundingClean=true but ExtractMaterial({mid}) {cm}");
                    double v = T2IndependentOracle.SignedVolume(mat);
                    sumMatVol += v;
                    if (part.ExactMaterialVolumes.TryGetValue(mid, out MaterialVolumeInterval iv)) {
                        double tol = Math.Max(1e-4 * Math.Max(iv.Hi, 1e-6), 1e-6 * diag * diag * diag * 1e-3);
                        if (v < iv.Lo - tol || v > iv.Hi + tol)
                            anomalies.Add($"seed={seed} {tag}: mat {mid} vol={v:G7} outside [{iv.Lo:G7},{iv.Hi:G7}]");
                    }
                    var ix = T2IndependentOracle.CheckExactIntersections(mat);
                    if (ix.CrossingPairs > 0 || ix.CoplanarOverlapPairs > 0)
                        anomalies.Add($"seed={seed} {tag}: mat {mid} RoundingClean=true has crossings={ix.CrossingPairs}, copl={ix.CoplanarOverlapPairs}");
                }
                if (prov && part.Complex != null && part.Complex.TriangleCount > 0) {
                    if (part.ResultProvenance == null || part.ResultProvenance.Length < part.Complex.MaxTriangleID)
                        anomalies.Add($"seed={seed} {tag}: TrackFaceProvenance=true but ResultProvenance missing");
                }
                // Total material volume must equal union volume (for Lowest/Highest/ExactOccupancy/Custom where every w>0 maps to >0)
                if (sumMatVol <= 0 && part.MaterialIds.Length > 0)
                    anomalies.Add($"seed={seed} {tag}: sumMatVol={sumMatVol:G6} <= 0");
            }

            // Part B (30 cases): ToleranceBandBoolean uncovered options (null Inner, EnvelopeViolation, Superval cap=0, Custom, non-convex FromNominal, Xor(A,A))
            for (int seed = 9030; seed < 9060; ++seed) {
                var rng = new Random(seed);
                int sub = seed % 6;
                var solids = new List<ToleranceSolid>();
                ToleranceBooleanExpr expr;
                bool verifyEnv = true;
                int maxSup = 10;
                var evalMode = ToleranceEvaluationMode.Supervaluation;
                bool strict = (seed % 4 == 0);
                string tag;

                if (sub == 0) {
                    // Null Inner envelope (completely uncertain solid!) union / diff with solid B
                    DMesh3 outerA = T2RandomGenerator.MakeBox(new Vector3d(0, 0, 0), new Vector3d(2, 2, 2), 2);
                    DMesh3 inB = T2RandomGenerator.MakeBox(new Vector3d(1.2, 0.2, 0.2), new Vector3d(2.8, 1.8, 1.8), 2);
                    DMesh3 outB = T2RandomGenerator.MakeBox(new Vector3d(1.0, 0.0, 0.0), new Vector3d(3.0, 2.0, 2.0), 2);
                    solids.Add(new ToleranceSolid(null, outerA));
                    solids.Add(new ToleranceSolid(inB, outB));
                    expr = (seed % 12 == 0) ? ToleranceBooleanExpr.Union(ToleranceBooleanExpr.Input(0), ToleranceBooleanExpr.Input(1))
                                            : ToleranceBooleanExpr.Difference(ToleranceBooleanExpr.Input(1), ToleranceBooleanExpr.Input(0));
                    tag = "Tol(nullInner)";
                } else if (sub == 1) {
                    // EnvelopeViolation (Inner extends outside Outer) with VerifyEnvelopeContainment = false vs true
                    DMesh3 inner = T2RandomGenerator.MakeBox(new Vector3d(0, 0, 0), new Vector3d(2.2, 2, 2), 2);
                    DMesh3 outer = T2RandomGenerator.MakeBox(new Vector3d(0.2, 0, 0), new Vector3d(2.0, 2, 2), 2);
                    solids.Add(new ToleranceSolid(inner, outer));
                    solids.Add(ToleranceSolid.ExactDatum(T2RandomGenerator.MakeBox(new Vector3d(1, 0.5, 0.5), new Vector3d(3, 1.5, 1.5), 2)));
                    expr = ToleranceBooleanExpr.Union(ToleranceBooleanExpr.Input(0), ToleranceBooleanExpr.Input(1));
                    verifyEnv = (seed % 12 == 1);
                    tag = $"Tol(envViol,verify={verifyEnv})";
                } else if (sub == 2) {
                    // Self-cancellation Xor(A, A) = empty, with Supervaluation vs Kleene3 / MaxSupervaluationUncertainInputs=0
                    DMesh3 inA = T2RandomGenerator.MakeBox(new Vector3d(0.1, 0.1, 0.1), new Vector3d(1.9, 1.9, 1.9), 2);
                    DMesh3 outA = T2RandomGenerator.MakeBox(new Vector3d(0, 0, 0), new Vector3d(2, 2, 2), 2);
                    solids.Add(new ToleranceSolid(inA, outA));
                    expr = ToleranceBooleanExpr.SymmetricDifference(ToleranceBooleanExpr.Input(0), ToleranceBooleanExpr.Input(0));
                    maxSup = (seed % 12 == 2) ? 10 : 0;
                    tag = $"Tol(XorAA,maxSup={maxSup})";
                } else if (sub == 3) {
                    // Non-monotone identity: (A \ B) U (A & B) == A!
                    DMesh3 inA = T2RandomGenerator.MakeBox(new Vector3d(0.1, 0.1, 0.1), new Vector3d(1.9, 1.9, 1.9), 2);
                    DMesh3 outA = T2RandomGenerator.MakeBox(new Vector3d(0, 0, 0), new Vector3d(2, 2, 2), 2);
                    DMesh3 inB = T2RandomGenerator.MakeBox(new Vector3d(1.1, 0.1, 0.1), new Vector3d(2.9, 1.9, 1.9), 2);
                    DMesh3 outB = T2RandomGenerator.MakeBox(new Vector3d(1.0, 0, 0), new Vector3d(3.0, 2, 2), 2);
                    solids.Add(new ToleranceSolid(inA, outA));
                    solids.Add(new ToleranceSolid(inB, outB));
                    var a = ToleranceBooleanExpr.Input(0);
                    var b = ToleranceBooleanExpr.Input(1);
                    expr = ToleranceBooleanExpr.Union(ToleranceBooleanExpr.Difference(a, b), ToleranceBooleanExpr.Intersection(a, b));
                    tag = "Tol(IdentityA)";
                } else if (sub == 4) {
                    // Custom predicate (majority of 3 solids)
                    for (int i = 0; i < 3; ++i) {
                        double ox = 0.6 * i;
                        solids.Add(new ToleranceSolid(
                            T2RandomGenerator.MakeBox(new Vector3d(ox + 0.1, 0.1, 0.1), new Vector3d(ox + 1.9, 1.9, 1.9), 2),
                            T2RandomGenerator.MakeBox(new Vector3d(ox, 0, 0), new Vector3d(ox + 2.0, 2.0, 2.0), 2)));
                    }
                    expr = ToleranceBooleanExpr.Custom(s => ((s[0] ? 1 : 0) + (s[1] ? 1 : 0) + (s[2] ? 1 : 0)) >= 2);
                    tag = "Tol(CustomMaj3)";
                } else {
                    // FromNominal on non-convex L-prism!
                    DMesh3 lprism = T2RandomGenerator.MakeLPrism(3.0, 3.0, 1.2, 1.2, 2.0);
                    DMesh3 box = T2RandomGenerator.MakeBox(new Vector3d(1.0, 0.5, 0.2), new Vector3d(3.5, 2.5, 1.8), 2);
                    solids.Add(ToleranceSolid.FromNominal(lprism, 0.05));
                    solids.Add(ToleranceSolid.FromNominal(box, 0.05));
                    expr = (seed % 12 == 5)
                        ? ToleranceBooleanExpr.Difference(ToleranceBooleanExpr.Input(0), ToleranceBooleanExpr.Input(1))
                        : ToleranceBooleanExpr.Union(ToleranceBooleanExpr.Input(0), ToleranceBooleanExpr.Input(1));
                    tag = "Tol(FromNominalLPrism)";
                }
                combos.Add(tag);

                var tb = new ToleranceBandBoolean(solids, expr) {
                    EvaluationMode = evalMode,
                    VerifyEnvelopeContainment = verifyEnv,
                    MaxSupervaluationUncertainInputs = maxSup,
                    StrictRounding = strict
                };
                bool ok = tb.Compute();
                if (sub == 1 && verifyEnv) {
                    if (ok || tb.Status != ToleranceBandStatus.EnvelopeViolation)
                        anomalies.Add($"seed={seed} {tag}: expected EnvelopeViolation, got ok={ok} Status={tb.Status}");
                    else
                        refusedCount++;
                    continue;
                }
                if (!ok) {
                    refusedCount++;
                    continue;
                }
                okCount++;
                if (!tb.RoundingClean) { markedCount++; continue; }

                // Check containment invariant: CertainVolume + UncertainVolume == PossibleVolume, Certain <= Possible
                if (tb.CertainVolume.Lo > tb.PossibleVolume.Hi + 1e-9)
                    anomalies.Add($"seed={seed} {tag}: CertainVolume.Lo ({tb.CertainVolume.Lo}) > PossibleVolume.Hi ({tb.PossibleVolume.Hi})");
                double vCert = tb.CertainMesh != null && tb.CertainMesh.TriangleCount > 0 ? T2IndependentOracle.SignedVolume(tb.CertainMesh) : 0.0;
                double vPoss = tb.PossibleMesh != null && tb.PossibleMesh.TriangleCount > 0 ? T2IndependentOracle.SignedVolume(tb.PossibleMesh) : 0.0;
                double vUnc = tb.UncertainBandMesh != null && tb.UncertainBandMesh.TriangleCount > 0 ? T2IndependentOracle.SignedVolume(tb.UncertainBandMesh) : 0.0;
                if (Math.Abs((vCert + vUnc) - vPoss) > 1e-4 * Math.Max(vPoss, 1.0))
                    anomalies.Add($"seed={seed} {tag}: vCert({vCert:G7})+vUnc({vUnc:G7}) != vPoss({vPoss:G7})");

                // Specific exact checks:
                if (sub == 2 && maxSup == 10 && vPoss > 1e-9)
                    anomalies.Add($"seed={seed} {tag}: Supervaluation Xor(A,A) should be empty, got vPoss={vPoss:G6}");
                if (sub == 3) {
                    // (A \ B) U (A & B) == A -> Certain must equal inA (vol=1.8^3=5.832), Possible must equal outA (vol=8.0)
                    if (Math.Abs(vCert - 5.832) > 1e-3 || Math.Abs(vPoss - 8.0) > 1e-3)
                        anomalies.Add($"seed={seed} {tag}: Identity (A\\B)U(A&B)==A failed: vCert={vCert:G6}(want 5.832), vPoss={vPoss:G6}(want 8.0)");
                }
                foreach (var pair in new[] { Tuple.Create("Certain", tb.CertainMesh), Tuple.Create("Uncertain", tb.UncertainBandMesh), Tuple.Create("Possible", tb.PossibleMesh) }) {
                    if (pair.Item2 != null && pair.Item2.TriangleCount > 0) {
                        string cm = T2IndependentOracle.ClosedManifold(pair.Item2);
                        if (cm != "")
                            anomalies.Add($"seed={seed} {tag}: RoundingClean=true but {pair.Item1}Mesh {cm}");
                    }
                }
            }

            // Part C (30 cases): ExactMeshImprint uncovered options (open target + open cutter, coplanar, multi-cutter, LabelCurves, ComputeExactVertices, AllowCurveContraction=false, SafeRounding=false, unwelded target)
            for (int seed = 9060; seed < 9090; ++seed) {
                var rng = new Random(seed);
                bool openTarget = (seed % 3 == 0);
                bool unweldedTarget = (seed % 5 == 0) && !openTarget;
                DMesh3 target = openTarget
                    ? T2RandomGenerator.MakeRectSheet(new Vector3d(0, 0, 0), Vector3d.AxisX, Vector3d.AxisY, 2.0, 2.0, 3)
                    : T2RandomGenerator.MakeBox(new Vector3d(0, 0, 0), new Vector3d(2, 2, 2), 2);
                if (unweldedTarget) target = T2RandomGenerator.UnweldAll(target);

                int nCutters = 1 + (seed % 3);
                var cutters = new List<DMesh3>();
                for (int i = 0; i < nCutters; ++i) {
                    if (i == 0 && seed % 4 == 0) {
                        // Coplanar overlapping cutter on z=0
                        cutters.Add(T2RandomGenerator.MakeRectSheet(new Vector3d(0.5, 0.5, 0), Vector3d.AxisX, Vector3d.AxisY, 1.0, 1.0, 2));
                    } else if (i == 0 && openTarget) {
                        cutters.Add(T2RandomGenerator.MakeRectSheet(new Vector3d(0.2 * i, 0, 0), Vector3d.AxisX, Vector3d.AxisZ, 1.5, 1.5, 2));
                    } else {
                        Vector3d c = new Vector3d(0.5 + rng.NextDouble(), 0.5 + rng.NextDouble(), 0.5 + rng.NextDouble());
                        cutters.Add(T2RandomGenerator.MakeBox(c - new Vector3d(0.8, 0.8, 0.8), c + new Vector3d(0.8, 0.8, 0.8), 2));
                    }
                }
                if (seed % 6 == 0) {
                    var rot = Matrix3d.AxisAngleD(new Vector3d(1, 2, 3).Normalized, 23 + seed % 50);
                    target = T2RandomGenerator.Transform(target, rot, 1.0, new Vector3d(500000, -1000, 10));
                    for (int i = 0; i < cutters.Count; ++i)
                        cutters[i] = T2RandomGenerator.Transform(cutters[i], rot, 1.0, new Vector3d(500000, -1000, 10));
                }

                bool label = (seed % 2 == 0);
                bool exactVerts = (seed % 3 == 1);
                bool allowContract = (seed % 4 != 0);
                bool safe = (seed % 7 != 0);
                bool strict = (seed % 5 == 1) && safe;
                string tag = $"Imp(open={openTarget},unw={unweldedTarget},nc={nCutters},lbl={label},exV={exactVerts},con={allowContract},safe={safe},str={strict})";
                combos.Add(tag);

                var imp = new ExactMeshImprint {
                    Target = target,
                    Cutters = cutters,
                    LabelCurves = label,
                    ComputeExactVertices = exactVerts,
                    AllowCurveContraction = allowContract,
                    SafeRounding = safe,
                    StrictRounding = strict,
                    CheckTargetSelfIntersections = (seed % 5 == 2)
                };
                bool ok = imp.Compute();
                if (!ok) {
                    refusedCount++;
                    continue;
                }
                okCount++;
                if (safe && !imp.RoundingClean) { markedCount++; continue; }
                double diag = SceneDiag(cutters.Concat(new[] { target }));
                double lim = Math.Max(1e-7 * diag, 2e-5 * diag);
                string iv = T2IndependentOracle.VerifyImprint(target, cutters, imp.Result, imp.SourceTriangle, imp.CurveEdges, lim);
                if (iv != "")
                    anomalies.Add($"seed={seed} {tag}: {iv}");
                if (label && imp.CurveEdges.Count > 0 && imp.CurveId.Count != imp.CurveEdges.Count)
                    anomalies.Add($"seed={seed} {tag}: LabelCurves=true but CurveId.Count={imp.CurveId.Count} != CurveEdges.Count={imp.CurveEdges.Count}");
                if (exactVerts && (imp.ResultExactVertices == null || imp.ResultExactVertices.Length < imp.Result.MaxVertexID))
                    anomalies.Add($"seed={seed} {tag}: ComputeExactVertices=true but array null/short");
            }

            // Part D (30 cases): SolidPlaneCut.CutEach parity, ReadOneSide on doubled solids, ComputeRemoved=false, CutGroupID, MeshPlaneCut edge cases
            for (int seed = 9090; seed < 9120; ++seed) {
                var rng = new Random(seed);
                int sub = seed % 3;
                if (sub == 0) {
                    // SolidPlaneCut.CutEach parity with single SolidPlaneCut + triangle groups (CutGroupID)
                    DMesh3 solid = (seed % 6 == 0)
                        ? T2RandomGenerator.MakeHollowBox(new Vector3d(0, 0, 0), new Vector3d(4, 4, 4), 0.7, 2)
                        : T2RandomGenerator.MakeLPrism(3, 3, 1.2, 1.2, 2.5);
                    AssignGroups(solid, 5);
                    int nPlanes = 2 + (seed % 5); // 2..6 planes (exercises both serial & parallel CutEach!)
                    var origins = new List<Vector3d>();
                    var normals = new List<Vector3d>();
                    for (int p = 0; p < nPlanes; ++p) {
                        origins.Add(new Vector3d(0.5 + 2.0 * rng.NextDouble(), 0.5 + 2.0 * rng.NextDouble(), 0.5 + 1.5 * rng.NextDouble()));
                        Vector3d n = new Vector3d(rng.NextDouble() - 0.5, rng.NextDouble() - 0.5, rng.NextDouble() - 0.5);
                        if (n.Length < 0.05) n = Vector3d.AxisZ;
                        normals.Add(n * (p % 2 == 0 ? 1.0 : 500.0)); // non-unit normals too!
                    }
                    bool compRem = (seed % 2 == 0);
                    string tag = $"CutEach(n={nPlanes},rem={compRem})";
                    combos.Add(tag);

                    var batch = SolidPlaneCut.CutEach(solid, origins, normals, compRem);
                    for (int p = 0; p < nPlanes; ++p) {
                        var single = new SolidPlaneCut(solid, origins[p], normals[p]) { ComputeRemoved = compRem };
                        single.Compute();
                        if (batch[p].Status != single.Status || batch[p].KeptKind != single.KeptKind || batch[p].RemovedKind != single.RemovedKind) {
                            anomalies.Add($"seed={seed} {tag} plane {p}: CutEach status/kind ({batch[p].Status},{batch[p].KeptKind},{batch[p].RemovedKind}) != single ({single.Status},{single.KeptKind},{single.RemovedKind})");
                            break;
                        }
                        if (single.Status == SolidPlaneCut.CutStatus.Success) {
                            okCount++;
                            if (batch[p].Kept.TriangleCount != single.Kept.TriangleCount)
                                anomalies.Add($"seed={seed} {tag} plane {p}: CutEach Kept tris {batch[p].Kept.TriangleCount} != single {single.Kept.TriangleCount}");
                            if (single.CutGroupID < 0)
                                anomalies.Add($"seed={seed} {tag} plane {p}: input has triangle groups but CutGroupID={single.CutGroupID}");
                            if (compRem) {
                                double diag = SceneDiag(new[] { solid });
                                var lim = T2IndependentOracle.MethodLimits.ExactBoolean("SolidPlaneCut", diag, 1e-4);
                                string err = T2IndependentOracle.VerifyPlaneCutHalves(solid, single.Kept, single.Removed, origins[p], normals[p], lim, seed + 100 + p);
                                if (err != "")
                                    anomalies.Add($"seed={seed} {tag} plane {p}: {err}");
                            }
                        } else {
                            refusedCount++;
                        }
                    }
                } else if (sub == 1) {
                    // SolidPlaneCut with doubled-side solid: ReadOneSide=true vs false
                    DMesh3 clean = T2RandomGenerator.MakeBox(new Vector3d(0, 0, 0), new Vector3d(3, 3, 3), 2);
                    DMesh3 doubled = T2RandomGenerator.MakeDoubledSides(clean);
                    Vector3d o = new Vector3d(1.5, 1.5, 1.5);
                    Vector3d n = new Vector3d(rng.NextDouble() - 0.5, rng.NextDouble() - 0.5, 0.7).Normalized;
                    bool readOne = (seed % 2 == 0);
                    string tag = $"SPC_Doubled(readOne={readOne})";
                    combos.Add(tag);

                    var cut = new SolidPlaneCut(doubled, o, n) { ReadOneSide = readOne };
                    bool ok = cut.Compute();
                    if (readOne) {
                        if (!ok) {
                            refusedCount++;
                        } else {
                            okCount++;
                            double diag = SceneDiag(new[] { clean });
                            var lim = T2IndependentOracle.MethodLimits.ExactBoolean("SolidPlaneCut", diag, 1e-4);
                            string err = T2IndependentOracle.VerifyPlaneCutHalves(clean, cut.Kept, cut.Removed, o, n, lim, seed + 55);
                            if (err != "")
                                anomalies.Add($"seed={seed} {tag}: {err}");
                        }
                    } else {
                        if (ok) okCount++; else refusedCount++;
                    }
                } else {
                    // MeshPlaneCut on hollow / L-prism / non-unit normal / CutFaceSet / CollapseDegenerateEdgesOnCut=false
                    DMesh3 solid = (seed % 2 == 0)
                        ? T2RandomGenerator.MakeHollowBox(new Vector3d(0, 0, 0), new Vector3d(4, 4, 4), 0.7, 2)
                        : T2RandomGenerator.MakeLPrism(3, 3, 1.2, 1.2, 2.5);
                    DMesh3 copy = new DMesh3(solid);
                    Vector3d o = new Vector3d(1.4, 1.4, 1.3);
                    Vector3d n = new Vector3d(0.3, -0.4, 0.85).Normalized * ((seed % 4 == 0) ? 1000.0 : (seed % 4 == 1 ? 0.001 : 1.0));
                    bool collapse = (seed % 5 != 0);
                    string tag = $"MPC(hollow={seed % 2 == 0},nLen={n.Length:G2},col={collapse})";
                    combos.Add(tag);

                    var mpc = new MeshPlaneCut(copy, o, n) { CollapseDegenerateEdgesOnCut = collapse };
                    mpc.Cut();
                    bool filled = mpc.FillHoles();
                    if (filled && !mpc.CapNotClean && mpc.CutDefects == MeshRobustRepair.Defects.None) {
                        okCount++;
                        string cm = T2IndependentOracle.ClosedManifold(copy);
                        if (cm != "")
                            anomalies.Add($"seed={seed} {tag}: FillHoles=true, CapNotClean=false, CutDefects=None, but {cm}");
                        // Also check exact kept half matches input intersected with side < 0!
                        double diag = SceneDiag(new[] { solid });
                        var exIn = new T2IndependentOracle.ExactSolid(solid);
                        var exOut = new T2IndependentOracle.ExactSolid(copy);
                        int wrong = 0, checkedPts = 0;
                        Vector3d nUnit = n.Normalized;
                        for (int k = 0; k < 40; ++k) {
                            Vector3d p = new Vector3d(4 * rng.NextDouble(), 4 * rng.NextDouble(), 4 * rng.NextDouble());
                            if (Math.Abs((p - o).Dot(nUnit)) < 1e-2) continue;
                            int wIn = exIn.ExactWinding(p, out bool onIn);
                            if (onIn) continue;
                            int side = T2IndependentOracle.ExactPlaneSide(o, n, p);
                            if (side == 0) continue;
                            int wOut = exOut.ExactWinding(p, out bool onOut);
                            if (onOut) continue;
                            checkedPts++;
                            int want = (wIn > 0 && side < 0) ? 1 : 0;
                            if (wOut != want) wrong++;
                        }
                        if (checkedPts > 0 && wrong > 0)
                            anomalies.Add($"seed={seed} {tag}: MeshPlaneCut clean result has {wrong}/{checkedPts} exact winding mismatches!");
                    } else {
                        markedCount++;
                    }
                }
            }

            output.WriteLine($"[T2_Campaign_09] total=120, combos={combos.Count}, ok={okCount}, refused={refusedCount}, marked={markedCount}, ANOMALIES={anomalies.Count}");
            foreach (string a in anomalies) output.WriteLine("  ANOMALY: " + a);
            Assert.Empty(anomalies);
        }

        [Fact]
        public void T2_Campaign_10_DeepStress_120Cases()
        {
            var anomalies = new List<string>();
            int okCount = 0, refusedCount = 0, markedCount = 0;
            var combos = new HashSet<string>();

            // Part A (12 cases): SolidBooleanPipeline BatchUnion = Auto at N = 24..28 dense overlapping solids vs single-pass Off
            for (int seed = 10000; seed < 10012; ++seed) {
                var rng = new Random(seed);
                int n = 24 + (seed % 5); // 24..28 -> triggers Auto predictor!
                var solids = new List<DMesh3>(n);
                for (int i = 0; i < n; ++i) {
                    // Dense cluster so meanDegree >= 11!
                    Vector3d c = new Vector3d(rng.NextDouble() * 1.4, rng.NextDouble() * 1.4, rng.NextDouble() * 1.4);
                    Vector3d half = new Vector3d(0.7 + 0.4 * rng.NextDouble(), 0.7 + 0.4 * rng.NextDouble(), 0.7 + 0.4 * rng.NextDouble());
                    DMesh3 b = T2RandomGenerator.MakeBox(c - half, c + half, 2);
                    if (seed % 3 == 0) AssignGroups(b, 10 + i);
                    solids.Add(b);
                }
                bool useGroups = (seed % 3 == 0);
                bool useVerif = (seed % 2 == 0);
                double minT = (seed % 4 == 0) ? 0.01 : 0.0;
                string tag = $"BatchAuto(n={n},grp={useGroups},ver={useVerif},mt={minT > 0})";
                combos.Add(tag);

                var pipeAuto = new SolidBooleanPipeline(solids, ExactMeshBoolean.Operations.Union) {
                    BatchUnion = SolidBooleanPipeline.BatchUnionModes.Auto,
                    PreserveTriangleGroups = useGroups,
                    Verification = useVerif ? SolidBooleanPipeline.VerificationModes.Standard : SolidBooleanPipeline.VerificationModes.None,
                    MinThickness = minT
                };
                bool okAuto = pipeAuto.Compute();
                if (!okAuto) { refusedCount++; continue; }
                okCount++;
                if (!pipeAuto.Report.Clean) markedCount++;

                // Compare against single-pass Off on first 4 seeds for volume + exact membership!
                double diag = SceneDiag(solids);
                if (pipeAuto.Report.Clean) {
                    string basic = CheckSolidResultBasic(pipeAuto.Result, diag, pipeAuto.Report.OnlyContacts);
                    if (basic != "")
                        anomalies.Add($"seed={seed} {tag}: Clean=true but {basic}");
                    string mem = T2IndependentOracle.VerifyBooleanMembershipExact(
                        solids, pipeAuto.Result, w => w.Any(x => x > 0), 50, seed + 5, 2e-3 * diag);
                    if (mem != "")
                        anomalies.Add($"seed={seed} {tag}: {mem}");
                }
                if (seed < 10004) {
                    var pipeOff = new SolidBooleanPipeline(solids, ExactMeshBoolean.Operations.Union) {
                        BatchUnion = SolidBooleanPipeline.BatchUnionModes.Off,
                        PreserveTriangleGroups = useGroups,
                        MinThickness = minT
                    };
                    if (pipeOff.Compute() && pipeOff.Result != null) {
                        double vA = T2IndependentOracle.SignedVolume(pipeAuto.Result);
                        double vO = T2IndependentOracle.SignedVolume(pipeOff.Result);
                        if (Math.Abs(vA - vO) > 1e-4 * Math.Max(Math.Abs(vO), 1.0))
                            anomalies.Add($"seed={seed} {tag}: BatchAuto vol={vA:G8} != SinglePass vol={vO:G8}");
                    }
                }
            }

            // Part B (28 cases): ExactPlanarSimplify on multiply-connected flat faces (box minus through-holes/notches, subdivided coplanar faces, serial vs parallel, groups & provenance)
            for (int seed = 10012; seed < 10040; ++seed) {
                var rng = new Random(seed);
                int sub = 4 + (seed % 3); // 4..6 -> 108..300 tris per box -> triggers ParallelFrom=16 & ParallelPlanesFrom=64!
                DMesh3 host = T2RandomGenerator.MakeBox(new Vector3d(0, 0, 0), new Vector3d(4, 4, 2), sub);
                DMesh3 hole1 = T2RandomGenerator.MakeBox(new Vector3d(0.7, 0.7, 0), new Vector3d(1.7, 1.7, 2), sub); // flush z=0 and z=2!
                DMesh3 hole2 = T2RandomGenerator.MakeBox(new Vector3d(2.3, 2.0, 0), new Vector3d(3.3, 3.2, 2), sub); // 2nd through-hole!
                DMesh3 notch = T2RandomGenerator.MakeBox(new Vector3d(1.5, -0.5, 0), new Vector3d(2.5, 1.0, 2), sub); // edge notch coplanar z=0,2!
                if (seed % 2 == 0) {
                    AssignGroups(host, 10); AssignGroups(hole1, 20); AssignGroups(hole2, 30); AssignGroups(notch, 40);
                }
                var meshes = (seed % 3 == 0) ? new[] { host, hole1, hole2, notch }
                           : (seed % 3 == 1) ? new[] { host, hole1, hole2 }
                                             : new[] { host, hole1, notch };
                bool useGroups = (seed % 2 == 0);
                bool useProv = (seed % 4 == 1);
                var op = (seed % 5 == 0) ? ExactMeshBoolean.Operations.Union : ExactMeshBoolean.Operations.Difference;
                string tag = $"PlanarSimp({op},n={meshes.Length},sub={sub},grp={useGroups},prov={useProv})";
                combos.Add(tag);

                // Run ExactMeshBoolean (runs ExactPlanarSimplify in parallel) vs ExactMeshPartition (SimplifyFlatRegions = false),
                // verify identical volume, surface distance, closed manifold, zero crossings, and exact membership!
                var bPar = new ExactMeshBoolean(meshes, op) {
                    PreserveTriangleGroups = useGroups,
                    TrackFaceProvenance = useProv,
                    StrictRounding = true
                };
                bool okPar = bPar.Compute();
                var pNoSimp = new ExactMeshPartition(meshes) {
                    Rule = PartitionMaterialRule.Custom,
                    MaterialOf = op == ExactMeshBoolean.Operations.Union
                        ? (Func<int[], int>)(w => w.Any(x => x > 0) ? 1 : 0)
                        : (Func<int[], int>)(w => (w[0] > 0 && w.Skip(1).All(x => x <= 0)) ? 1 : 0),
                    SimplifyFlatRegions = false,
                    StrictRounding = true
                };
                bool okSer = pNoSimp.Compute();

                if (!okPar) { refusedCount++; continue; }
                okCount++;
                double diag = SceneDiag(meshes);
                string cm = T2IndependentOracle.ClosedManifold(bPar.Result);
                if (cm != "")
                    anomalies.Add($"seed={seed} {tag}: Result not closed manifold: {cm}");
                var ix = T2IndependentOracle.CheckExactIntersections(bPar.Result);
                if (ix.CrossingPairs > 0 || ix.CoplanarOverlapPairs > 0)
                    anomalies.Add($"seed={seed} {tag}: Result crossings={ix.CrossingPairs}, copl={ix.CoplanarOverlapPairs}");
                if (okSer) {
                    DMesh3 unsimp = pNoSimp.ExtractMaterial(1);
                    double vP = T2IndependentOracle.SignedVolume(bPar.Result);
                    double vS = T2IndependentOracle.SignedVolume(unsimp);
                    if (Math.Abs(vP - vS) > 1e-6 * Math.Max(Math.Abs(vS), 1.0))
                        anomalies.Add($"seed={seed} {tag}: simplified vol={vP:G10} != unsimplified vol={vS:G10}");
                    var sd = T2IndependentOracle.SurfaceDistanceBothWays(unsimp, bPar.Result);
                    if (sd.TwoSidedMax > 1e-5 * diag)
                        anomalies.Add($"seed={seed} {tag}: simplified vs unsimplified surface drift={sd.TwoSidedMax:G4}");
                }
                // Exact membership check
                Func<int[], bool> pred = op == ExactMeshBoolean.Operations.Union
                    ? (Func<int[], bool>)(w => w.Any(x => x > 0))
                    : (Func<int[], bool>)(w => w[0] > 0 && w.Skip(1).All(x => x <= 0));
                string mem = T2IndependentOracle.VerifyBooleanMembershipExact(meshes, bPar.Result, pred, 45, seed + 9, 1e-3 * diag);
                if (mem != "")
                    anomalies.Add($"seed={seed} {tag}: {mem}");
            }

            // Part C (25 cases): ExactMeshPartition with N=4..6 solids, concentric/touching cavities, SimplifyFlatRegions true vs false, 2^k scaling
            for (int seed = 10040; seed < 10065; ++seed) {
                var rng = new Random(seed);
                var solids = new List<DMesh3>();
                if (seed % 3 == 0) {
                    // 3 concentric nested boxes + intersecting piercing box!
                    solids.Add(T2RandomGenerator.MakeBox(new Vector3d(0, 0, 0), new Vector3d(4, 4, 4), 2));
                    solids.Add(T2RandomGenerator.MakeBox(new Vector3d(0.5, 0.5, 0.5), new Vector3d(3.5, 3.5, 3.5), 2));
                    solids.Add(T2RandomGenerator.MakeBox(new Vector3d(1.2, 1.2, 1.2), new Vector3d(2.8, 2.8, 2.8), 2));
                    solids.Add(T2RandomGenerator.MakeBox(new Vector3d(2.0, -0.5, 1.0), new Vector3d(4.5, 4.5, 3.0), 2));
                } else if (seed % 3 == 1) {
                    // Hollow box with cavity touching outer wall at an edge or vertex + 2nd box
                    DMesh3 hollow = T2RandomGenerator.MakeHollowBox(new Vector3d(0, 0, 0), new Vector3d(4, 4, 4), 0.8, 2);
                    solids.Add(hollow);
                    solids.Add(T2RandomGenerator.MakeBox(new Vector3d(0.8, 0.8, 0.8), new Vector3d(3.2, 3.2, 3.2), 2)); // exactly fills cavity!
                    solids.Add(T2RandomGenerator.MakeBox(new Vector3d(2.0, 0.0, 0.0), new Vector3d(5.0, 2.5, 2.5), 2));
                } else {
                    // 5-6 overlapping random boxes
                    int n = 5 + (seed % 2);
                    for (int i = 0; i < n; ++i) {
                        Vector3d lo = new Vector3d(rng.NextDouble() * 2.0, rng.NextDouble() * 2.0, rng.NextDouble() * 2.0);
                        solids.Add(T2RandomGenerator.MakeBox(lo, lo + new Vector3d(1.5, 1.5, 1.5), 2));
                    }
                }
                var rule = (PartitionMaterialRule)(seed % 3);
                string tag = $"PartDeep(sub={seed % 3},n={solids.Count},r={rule})";
                combos.Add(tag);

                var pSimp = new ExactMeshPartition(solids) { Rule = rule, SimplifyFlatRegions = true, StrictRounding = true };
                var pNoSimp = new ExactMeshPartition(solids) { Rule = rule, SimplifyFlatRegions = false, StrictRounding = true };
                bool ok1 = pSimp.Compute();
                bool ok2 = pNoSimp.Compute();
                if (!ok1) { refusedCount++; continue; }
                okCount++;

                double diag = SceneDiag(solids);
                double sum1 = 0, sum2 = 0;
                foreach (int mid in pSimp.MaterialIds) {
                    DMesh3 m = pSimp.ExtractMaterial(mid);
                    string cm = T2IndependentOracle.ClosedManifold(m);
                    if (cm != "")
                        anomalies.Add($"seed={seed} {tag}: Simplify=true mat {mid} {cm}");
                    sum1 += T2IndependentOracle.SignedVolume(m);
                }
                if (ok2) {
                    if (pSimp.MaterialIds.Length != pNoSimp.MaterialIds.Length)
                        anomalies.Add($"seed={seed} {tag}: Simplify=true matCount={pSimp.MaterialIds.Length} != false matCount={pNoSimp.MaterialIds.Length}");
                    foreach (int mid in pNoSimp.MaterialIds) {
                        DMesh3 m2 = pNoSimp.ExtractMaterial(mid);
                        sum2 += T2IndependentOracle.SignedVolume(m2);
                        if (pSimp.ExactMaterialVolumes.TryGetValue(mid, out var iv1) && pNoSimp.ExactMaterialVolumes.TryGetValue(mid, out var iv2)) {
                            if (iv1.Hi < iv2.Lo - 1e-9 || iv2.Hi < iv1.Lo - 1e-9)
                                anomalies.Add($"seed={seed} {tag}: mat {mid} ExactMaterialVolumes disjoint between Simplify true [{iv1.Lo},{iv1.Hi}] and false [{iv2.Lo},{iv2.Hi}]");
                        }
                    }
                    if (Math.Abs(sum1 - sum2) > 1e-4 * Math.Max(Math.Abs(sum2), 1.0))
                        anomalies.Add($"seed={seed} {tag}: Simplify=true sumVol={sum1:G8} != false sumVol={sum2:G8}");
                }
            }

            // Part D (25 cases): ToleranceBandBoolean Complement, N-ary Union/Intersection, Supervaluation vs Kleene3 containment, MaxSupervaluationEvaluations fallback
            for (int seed = 10065; seed < 10090; ++seed) {
                var rng = new Random(seed);
                var solids = new List<ToleranceSolid>();
                int n = 3 + (seed % 2);
                for (int i = 0; i < n; ++i) {
                    double ox = 0.55 * i;
                    double oy = (i % 2) * 0.4;
                    solids.Add(new ToleranceSolid(
                        T2RandomGenerator.MakeBox(new Vector3d(ox + 0.1, oy + 0.1, 0.1), new Vector3d(ox + 1.9, oy + 1.9, 1.9), 2),
                        T2RandomGenerator.MakeBox(new Vector3d(ox, oy, 0.0), new Vector3d(ox + 2.0, oy + 2.0, 2.0), 2)));
                }
                ToleranceBooleanExpr expr;
                int pat = seed % 5;
                if (pat == 0) {
                    // Complement inside bounded Intersection: A & !(B & C) == A \ (B & C)
                    expr = ToleranceBooleanExpr.Intersection(
                        ToleranceBooleanExpr.Input(0),
                        ToleranceBooleanExpr.Complement(ToleranceBooleanExpr.Intersection(ToleranceBooleanExpr.Input(1), ToleranceBooleanExpr.Input(2))));
                } else if (pat == 1) {
                    // N-ary Union(params) minus N-ary Intersection(params)
                    expr = ToleranceBooleanExpr.Difference(
                        ToleranceBooleanExpr.Union(ToleranceBooleanExpr.Input(0), ToleranceBooleanExpr.Input(1), ToleranceBooleanExpr.Input(2)),
                        ToleranceBooleanExpr.Intersection(ToleranceBooleanExpr.Input(0), ToleranceBooleanExpr.Input(1), ToleranceBooleanExpr.Input(2)));
                } else if (pat == 2) {
                    // De Morgan equivalence: A \ (B U C) vs (A \ B) & (A \ C)
                    expr = ToleranceBooleanExpr.Difference(
                        ToleranceBooleanExpr.Input(0),
                        ToleranceBooleanExpr.Union(ToleranceBooleanExpr.Input(1), ToleranceBooleanExpr.Input(2)));
                } else if (pat == 3) {
                    // Low MaxSupervaluationEvaluations cap forcing partial Kleene fallback
                    expr = ToleranceBooleanExpr.SymmetricDifference(
                        ToleranceBooleanExpr.Union(ToleranceBooleanExpr.Input(0), ToleranceBooleanExpr.Input(1)),
                        ToleranceBooleanExpr.Intersection(ToleranceBooleanExpr.Input(0), ToleranceBooleanExpr.Input(2)));
                } else {
                    // Mixed ExactDatum + FromNominal + Explicit
                    solids[0] = ToleranceSolid.ExactDatum(T2RandomGenerator.MakeBox(new Vector3d(0, 0, 0), new Vector3d(2, 2, 2), 2));
                    solids[1] = ToleranceSolid.FromNominal(T2RandomGenerator.MakeBox(new Vector3d(1, 0.5, 0.2), new Vector3d(3, 2.5, 1.8), 2), 0.05);
                    expr = ToleranceBooleanExpr.Difference(
                        ToleranceBooleanExpr.Union(ToleranceBooleanExpr.Input(0), ToleranceBooleanExpr.Input(2)),
                        ToleranceBooleanExpr.Input(1));
                }
                string tag = $"TolDeep(pat={pat},n={n})";
                combos.Add(tag);

                var tbSup = new ToleranceBandBoolean(solids, expr) {
                    EvaluationMode = ToleranceEvaluationMode.Supervaluation,
                    MaxSupervaluationEvaluations = (pat == 3) ? 2 : 1000000,
                    StrictRounding = true
                };
                var tbKl = new ToleranceBandBoolean(solids, expr) {
                    EvaluationMode = ToleranceEvaluationMode.Kleene3,
                    StrictRounding = true
                };
                bool okS = tbSup.Compute();
                bool okK = tbKl.Compute();
                if (!okS || !okK) { refusedCount++; continue; }
                okCount++;

                // Soundness law: Kleene3 is always a conservative superset of Supervaluation:
                // Certain(Kleene) <= Certain(Superval) <= Possible(Superval) <= Possible(Kleene)!
                if (tbKl.CertainVolume.Lo > tbSup.CertainVolume.Hi + 1e-7)
                    anomalies.Add($"seed={seed} {tag}: Kleene Certain ({tbKl.CertainVolume.Lo:G7}) > Superval Certain ({tbSup.CertainVolume.Hi:G7})");
                if (tbSup.PossibleVolume.Lo > tbKl.PossibleVolume.Hi + 1e-7)
                    anomalies.Add($"seed={seed} {tag}: Superval Possible ({tbSup.PossibleVolume.Lo:G7}) > Kleene Possible ({tbKl.PossibleVolume.Hi:G7})");

                // For De Morgan (pat == 2), check exact equivalence with (A \ B) & (A \ C)!
                if (pat == 2) {
                    var alt = ToleranceBooleanExpr.Intersection(
                        ToleranceBooleanExpr.Difference(ToleranceBooleanExpr.Input(0), ToleranceBooleanExpr.Input(1)),
                        ToleranceBooleanExpr.Difference(ToleranceBooleanExpr.Input(0), ToleranceBooleanExpr.Input(2)));
                    var tbAlt = new ToleranceBandBoolean(solids, alt) { EvaluationMode = ToleranceEvaluationMode.Supervaluation, StrictRounding = true };
                    if (tbAlt.Compute()) {
                        if (tbAlt.CertainVolume.Hi < tbSup.CertainVolume.Lo - 1e-8 || tbSup.CertainVolume.Hi < tbAlt.CertainVolume.Lo - 1e-8)
                            anomalies.Add($"seed={seed} {tag}: DeMorgan Certain mismatch [{tbSup.CertainVolume.Lo},{tbSup.CertainVolume.Hi}] vs [{tbAlt.CertainVolume.Lo},{tbAlt.CertainVolume.Hi}]");
                        if (tbAlt.PossibleVolume.Hi < tbSup.PossibleVolume.Lo - 1e-8 || tbSup.PossibleVolume.Hi < tbAlt.PossibleVolume.Lo - 1e-8)
                            anomalies.Add($"seed={seed} {tag}: DeMorgan Possible mismatch [{tbSup.PossibleVolume.Lo},{tbSup.PossibleVolume.Hi}] vs [{tbAlt.PossibleVolume.Lo},{tbAlt.PossibleVolume.Hi}]");
                    }
                }
            }

            // Part E (30 cases): SolidBooleanPipeline Diagnose() vs Compute() parity + RepairOnRefusalCache reuse across 3 ops
            for (int seed = 10090; seed < 10120; ++seed) {
                var rng = new Random(seed);
                if (seed < 10110) {
                    // Diagnose() vs Compute() parity across diverse valid/invalid/open/inverted/thin/doubled/snapped scenes
                    DMesh3 a = T2RandomGenerator.MakeBox(new Vector3d(0, 0, 0), new Vector3d(2, 2, 2), 2);
                    DMesh3 b = T2RandomGenerator.MakeBox(new Vector3d(1, 0.5, 0.5), new Vector3d(3, 2.5, 2.5), 2);
                    int kind = seed % 6;
                    if (kind == 1) b.ReverseOrientation(); // inside out
                    else if (kind == 2) b.RemoveTriangle(0, false, false); // open tool
                    else if (kind == 3) b.ReverseTriOrientation(0); // inconsistent orientation
                    else if (kind == 4) b = T2RandomGenerator.MakeBox(new Vector3d(1, 0, 0), new Vector3d(1 + 1e-4, 2, 2), 2); // thin solid
                    else if (kind == 5) b = T2RandomGenerator.MakeDoubledSides(b); // doubled sides

                    var op = (ExactMeshBoolean.Operations)(seed % 3);
                    var pipe1 = new SolidBooleanPipeline(new[] { a, b }, op) {
                        MinThickness = (kind == 4) ? 0.01 : 0.0,
                        ThinInputs = (seed % 2 == 0) ? SolidBooleanPipeline.ThinInputModes.Refuse : SolidBooleanPipeline.ThinInputModes.TreatAsEmpty,
                        DoubledPartsMode = (seed % 3 == 0) ? SolidBooleanPipeline.DoubledPartsModes.Refuse : SolidBooleanPipeline.DoubledPartsModes.ReadOneSide
                    };
                    var pipe2 = new SolidBooleanPipeline(new[] { new DMesh3(a), new DMesh3(b) }, op) {
                        MinThickness = pipe1.MinThickness,
                        ThinInputs = pipe1.ThinInputs,
                        DoubledPartsMode = pipe1.DoubledPartsMode
                    };
                    string tag = $"DiagParity(kind={kind},{op},thin={pipe1.ThinInputs},dbl={pipe1.DoubledPartsMode})";
                    combos.Add(tag);

                    bool okD = pipe1.Diagnose();
                    bool okC = pipe2.Compute();
                    // Note: per doc, Diagnose() is optimistic for an unstated open Difference tool (kind==2, op==Difference)
                    bool expectedOptimistic = (kind == 2 && op == ExactMeshBoolean.Operations.Difference);
                    if (!expectedOptimistic && okD != okC) {
                        anomalies.Add($"seed={seed} {tag}: Diagnose()={okD} ({pipe1.Status}: {pipe1.Error}) != Compute()={okC} ({pipe2.Status}: {pipe2.Error})");
                    } else {
                        if (okC) okCount++; else refusedCount++;
                    }
                } else {
                    // RepairOnRefusalCache reuse across Union, Intersection, Difference on defective inputs!
                    DMesh3 cleanA = T2RandomGenerator.MakeBox(new Vector3d(0, 0, 0), new Vector3d(3, 3, 3), 3);
                    DMesh3 cleanB = T2RandomGenerator.MakeBox(new Vector3d(1, 1, 1), new Vector3d(4, 4, 4), 3);
                    DMesh3 badA = new DMesh3(cleanA);
                    badA.RemoveTriangle(0, false, false);
                    DMesh3 badB = new DMesh3(cleanB);
                    badB.ReverseTriOrientation(0);

                    var cache = new SolidBooleanRepairCache();
                    string tag = "RoRCache3Ops";
                    combos.Add(tag);
                    foreach (var op in new[] { ExactMeshBoolean.Operations.Union, ExactMeshBoolean.Operations.Intersection, ExactMeshBoolean.Operations.Difference }) {
                        var pCached = new SolidBooleanPipeline(new[] { badA, badB }, op) { RepairOnRefusal = true, RepairOnRefusalCache = cache };
                        var pFresh = new SolidBooleanPipeline(new[] { new DMesh3(badA), new DMesh3(badB) }, op) { RepairOnRefusal = true };
                        bool ok1 = pCached.Compute();
                        bool ok2 = pFresh.Compute();
                        if (ok1 != ok2 || pCached.Status != pFresh.Status) {
                            anomalies.Add($"seed={seed} {tag} {op}: cached ({ok1},{pCached.Status}) != fresh ({ok2},{pFresh.Status})");
                        } else if (ok1) {
                            okCount++;
                            double v1 = T2IndependentOracle.SignedVolume(pCached.Result);
                            double v2 = T2IndependentOracle.SignedVolume(pFresh.Result);
                            if (Math.Abs(v1 - v2) > 1e-8)
                                anomalies.Add($"seed={seed} {tag} {op}: cached vol={v1:G9} != fresh vol={v2:G9}");
                        } else {
                            refusedCount++;
                        }
                    }
                }
            }

            output.WriteLine($"[T2_Campaign_10] total=120, combos={combos.Count}, ok={okCount}, refused={refusedCount}, marked={markedCount}, ANOMALIES={anomalies.Count}");
            foreach (string a in anomalies) output.WriteLine("  ANOMALY: " + a);
            Assert.Empty(anomalies);
        }
    }
}
