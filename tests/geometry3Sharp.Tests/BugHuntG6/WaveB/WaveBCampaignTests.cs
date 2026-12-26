using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using System.Threading;
using g3;
using gs;
using Xunit;
using Xunit.Abstractions;
using static geometry3Sharp.Tests.BugHuntG6.WaveB.WaveBIndependentChecker;

namespace geometry3Sharp.Tests.BugHuntG6.WaveB
{
    /// <summary>
    /// Step 3 campaign for Wave B across all 10 algorithm families:
    /// - 20 random cancel moments per cancellable family (pre-cancel, poll-count cancel, timer cancel)
    /// - Every public limit set low enough to be reached
    /// - Instance reuse (2nd run on same object vs fresh object) after cancel, limit hit, failure, and success.
    /// </summary>
    [Trait("Category", "BugHuntG6_WaveB_Campaign")]
    public class WaveBCampaignTests
    {
        readonly ITestOutputHelper _out;
        public WaveBCampaignTests(ITestOutputHelper output) { _out = output; }

        sealed class Stats
        {
            public int Run, Right, Marked, Refused, TimedOut, SilentlyWrong;
            public readonly Dictionary<string, int> RefusedByReason = new Dictionary<string, int>();
            public readonly Dictionary<string, int> WrongByCategory = new Dictionary<string, int>();
            public readonly List<string> Samples = new List<string>();

            public void RecordOk() { Run++; Right++; }
            public void RecordRefused(string reason) { Run++; Refused++; Inc(RefusedByReason, reason); }
            public void RecordMarked(string reason) { Run++; Marked++; }
            public void RecordTimedOut() { Run++; TimedOut++; }
            public void RecordWrong(string cat, string detail)
            {
                Run++; SilentlyWrong++;
                Inc(WrongByCategory, cat);
                if (Samples.Count < 80) Samples.Add($"  [{cat}] {detail}");
            }
            static void Inc(Dictionary<string, int> d, string k) { d.TryGetValue(k, out int c); d[k] = c + 1; }
        }

        [Fact]
        public void WaveB_RunFullLimitsCancelReuseCampaign()
        {
            var st = new Stats();
            var rng = new Random(20261226);

            // Base everyday procedural meshes
            var boxA = MakeBox(0, 0, 0, 2, 2, 2, 4);        // 192 tris
            var boxB = MakeBox(1, 0.5, 0.5, 3, 2.5, 2.5, 4); // 192 tris
            var denseBox = MakeBox(0, 0, 0, 2, 2, 2, 8);     // 768 tris
            var lShape = MakeLShape(1.0, 3);                 // 396 tris
            var holeBox = MakeBoxWithHole(2.0, 4);           // 190 tris

            // =========================================================================
            // PART 1: 20 RANDOM CANCEL MOMENTS ACROSS ALL CANCELLABLE FAMILIES
            // =========================================================================
            for (int trial = 0; trial < 20; ++trial)
            {
                int pollCutoff = trial == 0 ? 0 : rng.Next(1, 250);
                int timerMs = trial == 0 ? 0 : rng.Next(0, 40);

                // 1. Booleans: ExactMeshBoolean
                RunTimerCancel(st, $"Bool_Exact_t{trial}", timerMs, (tok, cancelSw) =>
                {
                    var a = new DMesh3(boxA); var b = new DMesh3(boxB);
                    var sA = Capture(a); var sB = Capture(b);
                    var op = new ExactMeshBoolean(a, b, ExactMeshBoolean.Operations.Union) { Cancellation = tok };
                    bool ok = op.Compute();
                    double lag = cancelSw();
                    string e = JoinErr(
                        lag >= 0 ? CheckCancelOutcome(ok, true, lag, $"{op.Status}:{op.Error}") : "",
                        CompareExactInputUnchanged(sA, a, "A"),
                        CompareExactInputUnchanged(sB, b, "B"));
                    // Reuse after cancel
                    op.Cancellation = CancellationToken.None;
                    bool ok2 = op.Compute();
                    var fr = new ExactMeshBoolean(a, b, ExactMeshBoolean.Operations.Union);
                    bool okF = fr.Compute();
                    string er = CompareReuseVsFresh(
                        new RunSignature { Ok = ok2, Status = op.Status.ToString(), Reason = op.Error ?? "", OutputSnap = Capture(op.Result) },
                        new RunSignature { Ok = okF, Status = fr.Status.ToString(), Reason = fr.Error ?? "", OutputSnap = Capture(fr.Result) });
                    return (ok && lag < 0, $"{op.Status}", JoinErr(e, er));
                });

                // 2. Booleans: SolidBooleanPipeline
                RunTimerCancel(st, $"Bool_Pipe_t{trial}", timerMs, (tok, cancelSw) =>
                {
                    var a = new DMesh3(boxA); var b = new DMesh3(boxB);
                    var sA = Capture(a); var sB = Capture(b);
                    var pipe = new SolidBooleanPipeline(a, b, ExactMeshBoolean.Operations.Difference) { Cancellation = tok };
                    bool ok = pipe.Compute();
                    double lag = cancelSw();
                    string e = JoinErr(
                        lag >= 0 ? CheckCancelOutcome(ok, true, lag, $"{pipe.Status}:{pipe.Error}") : "",
                        CompareExactInputUnchanged(sA, a, "A"),
                        CompareExactInputUnchanged(sB, b, "B"));
                    return (ok && lag < 0, $"{pipe.Status}", e);
                });

                // 3. Repair: MeshRobustRepair (poll-based CancelF)
                {
                    int polls = 0; bool fired = false; Stopwatch afterCancel = null;
                    var m = new DMesh3(holeBox);
                    var snap = Capture(m);
                    var r = new MeshRobustRepair(m);
                    r.CancelF = () =>
                    {
                        if (polls++ >= pollCutoff)
                        {
                            if (!fired) { fired = true; afterCancel = Stopwatch.StartNew(); }
                            return true;
                        }
                        return false;
                    };
                    bool ok = r.Apply();
                    double lag = afterCancel?.Elapsed.TotalSeconds ?? -1;
                    string errs = "";
                    if (fired)
                    {
                        errs = JoinErr(
                            CheckCancelOutcome(ok, true, lag, r.ResultReason ?? ""),
                            pollCutoff == 0 ? CompareExactInputUnchanged(snap, m, "pre-cancelled input") : "");
                    }
                    RecordResult(st, "Repair_Robust_Cancel", ok && !fired, fired ? (r.ResultReason ?? "(empty)") : "OK", errs, $"t={trial} cutoff={pollCutoff} polls={polls} ok={ok} path={r.ResultPath} reason='{r.ResultReason}'");
                }

                // 4. Repair: MeshAutoRepair (poll-based Progress)
                {
                    int polls = 0; bool fired = false; Stopwatch afterCancel = null;
                    var m = new DMesh3(holeBox);
                    var snap = Capture(m);
                    var ar = new MeshAutoRepair(m);
                    ar.Progress = new ProgressCancel(() =>
                    {
                        if (polls++ >= pollCutoff)
                        {
                            if (!fired) { fired = true; afterCancel = Stopwatch.StartNew(); }
                            return true;
                        }
                        return false;
                    });
                    bool ok = ar.Apply();
                    double lag = afterCancel?.Elapsed.TotalSeconds ?? -1;
                    string errs = "";
                    if (fired)
                    {
                        errs = JoinErr(
                            CheckCancelOutcome(ok, true, lag, ok ? "returned true" : "false", requireNonEmptyReason: false),
                            pollCutoff == 0 ? CompareExactInputUnchanged(snap, m, "pre-cancelled input") : "");
                    }
                    RecordResult(st, "Repair_Auto_Cancel", ok && !fired, fired ? "cancelled" : "OK", errs, $"t={trial} cutoff={pollCutoff} polls={polls} ok={ok}");
                }

                // 5. Offset: MeshOffset (poll-based CancelF)
                {
                    int polls = 0; bool fired = false; Stopwatch afterCancel = null;
                    var m = new DMesh3(boxA);
                    var snap = Capture(m);
                    var off = new MeshOffset(m, 0.15) { CellSize = 0.07 };
                    off.CancelF = () =>
                    {
                        if (polls++ >= pollCutoff)
                        {
                            if (!fired) { fired = true; afterCancel = Stopwatch.StartNew(); }
                            return true;
                        }
                        return false;
                    };
                    bool ok = off.Compute();
                    double lag = afterCancel?.Elapsed.TotalSeconds ?? -1;
                    string errs = JoinErr(
                        fired ? CheckCancelOutcome(ok, true, lag, $"{off.ResultStatus}:{off.RefineRejectReason}") : "",
                        CompareExactInputUnchanged(snap, m, "input"));
                    RecordResult(st, "Offset_Sdf_Cancel", ok && !fired, $"{off.ResultStatus}", errs, $"t={trial} cutoff={pollCutoff} polls={polls} ok={ok} st={off.ResultStatus} refRej='{off.RefineRejectReason}'");
                }

                // 6. Offset: MeshMiteredOffset (timer cancel)
                RunTimerCancel(st, $"Offset_Mitered_t{trial}", timerMs, (tok, cancelSw) =>
                {
                    var m = new DMesh3(lShape);
                    var snap = Capture(m);
                    var mo = new MeshMiteredOffset { Mesh = m, Distance = 0.08, Cancellation = tok };
                    bool ok = mo.Compute();
                    double lag = cancelSw();
                    string e = JoinErr(
                        lag >= 0 ? CheckCancelOutcome(ok, true, lag, $"{mo.Status}:{mo.Error}") : "",
                        CompareExactInputUnchanged(snap, m, "input"));
                    return (ok && lag < 0, $"{mo.Status}", e);
                });

                // 7. Remesher: Remesher + RemesherPro (poll-based Progress)
                {
                    int polls = 0; bool fired = false; Stopwatch afterCancel = null;
                    var m = new DMesh3(denseBox);
                    var snap = Capture(m);
                    var rem = new Remesher(m) { PreventSelfIntersections = true, RejectInvertingPasses = true };
                    rem.SetTargetEdgeLength(0.2);
                    rem.Progress = new ProgressCancel(() =>
                    {
                        if (polls++ >= pollCutoff)
                        {
                            if (!fired) { fired = true; afterCancel = Stopwatch.StartNew(); }
                            return true;
                        }
                        return false;
                    });
                    rem.BasicRemeshPass();
                    double lag = afterCancel?.Elapsed.TotalSeconds ?? -1;
                    string errs = JoinErr(
                        fired && lag > MaxAllowedCancelLagSeconds ? $"cancel lag {lag:F2}s" : "",
                        CheckMeshIntactAfterCancel(snap, m, allowInPlacePartial: true));
                    RecordResult(st, "Remesher_Cancel", !fired, fired ? "cancelled" : "OK", errs, $"t={trial} cutoff={pollCutoff} polls={polls} T={m.TriangleCount}");
                }

                // 8. Reducer: Reducer + PartitionedReducer (poll-based Cancel)
                {
                    int polls = 0; bool fired = false; Stopwatch afterCancel = null;
                    var m = new DMesh3(denseBox);
                    var snap = Capture(m);
                    var red = new Reducer(m);
                    red.Progress = new ProgressCancel(() =>
                    {
                        if (polls++ >= pollCutoff)
                        {
                            if (!fired) { fired = true; afterCancel = Stopwatch.StartNew(); }
                            return true;
                        }
                        return false;
                    });
                    red.ReduceToTriangleCount(24);
                    double lag = afterCancel?.Elapsed.TotalSeconds ?? -1;
                    string errs = JoinErr(
                        fired && lag > MaxAllowedCancelLagSeconds ? $"cancel lag {lag:F2}s" : "",
                        CheckMeshIntactAfterCancel(snap, m, allowInPlacePartial: true));
                    RecordResult(st, "Reducer_Cancel", !fired, fired ? "cancelled" : "OK", errs, $"t={trial} cutoff={pollCutoff} polls={polls} T={m.TriangleCount}");
                }

                // 9. Tets: MeshTetrahedralization (poll-based CancelF)
                {
                    int polls = 0; bool fired = false; Stopwatch afterCancel = null;
                    var m = new DMesh3(boxA);
                    var snap = Capture(m);
                    var tet = new MeshTetrahedralization(m) { RelativeAlpha = 8, RelativeOffset = 80, Improve = false };
                    tet.CancelF = () =>
                    {
                        if (polls++ >= pollCutoff)
                        {
                            if (!fired) { fired = true; afterCancel = Stopwatch.StartNew(); }
                            return true;
                        }
                        return false;
                    };
                    bool ok = tet.Compute();
                    double lag = afterCancel?.Elapsed.TotalSeconds ?? -1;
                    string errs = JoinErr(
                        fired ? CheckCancelOutcome(ok, true, lag, tet.Error ?? "") : "",
                        CompareExactInputUnchanged(snap, m, "input"));
                    RecordResult(st, "Tets_Cancel", ok && !fired, $"{tet.Status}", errs, $"t={trial} cutoff={pollCutoff} polls={polls} ok={ok} st={tet.Status} err='{tet.Error}'");
                }

                // 10. Geodesics: PolyhedralGeodesicDistance (poll-based CancelRequested)
                {
                    int polls = 0; bool fired = false; Stopwatch afterCancel = null;
                    var m = new DMesh3(denseBox);
                    var snap = Capture(m);
                    var geo = new PolyhedralGeodesicDistance(m) { SecondAttempt = false };
                    geo.CancelRequested = () =>
                    {
                        if (polls++ >= (trial == 0 ? 0 : rng.Next(1, 10)))
                        {
                            if (!fired) { fired = true; afterCancel = Stopwatch.StartNew(); }
                            return true;
                        }
                        return false;
                    };
                    var gst = geo.Compute(new[] { 0 });
                    double lag = afterCancel?.Elapsed.TotalSeconds ?? -1;
                    // On trial == 0, CancelRequested was ALWAYS true from the very first call!
                    bool shouldHaveCancelled = fired || trial == 0;
                    string errs = JoinErr(
                        shouldHaveCancelled ? CheckCancelOutcome(gst == PolyhedralGeodesicStatus.Ok, true, Math.Max(0, lag), gst.ToString()) : "",
                        CompareExactInputUnchanged(snap, m, "input"));
                    RecordResult(st, "Geodesic_Poly_Cancel", gst == PolyhedralGeodesicStatus.Ok && !shouldHaveCancelled, $"{gst}", errs, $"t={trial} polls={polls} fired={fired} st={gst}");
                }

                // 11. Convex Decomposition: MeshConvexDecomposition (poll-based CancelF)
                {
                    int polls = 0; bool fired = false; Stopwatch afterCancel = null;
                    var m = new DMesh3(lShape);
                    var snap = Capture(m);
                    var cd = new MeshConvexDecomposition(m) { MctsIterations = 10, CandidatePlanesPerAxis = 8 };
                    cd.CancelF = () =>
                    {
                        if (polls++ >= pollCutoff)
                        {
                            if (!fired) { fired = true; afterCancel = Stopwatch.StartNew(); }
                            return true;
                        }
                        return false;
                    };
                    bool ok = cd.Compute();
                    double lag = afterCancel?.Elapsed.TotalSeconds ?? -1;
                    string errs = JoinErr(
                        fired ? CheckCancelOutcome(ok, true, lag, $"{cd.Status}:{cd.Error}") : "",
                        CompareExactInputUnchanged(snap, m, "input"));
                    RecordResult(st, "ConvexDecomp_Cancel", ok && !fired, $"{cd.Status}", errs, $"t={trial} cutoff={pollCutoff} polls={polls} ok={ok} st={cd.Status} err='{cd.Error}'");
                }

                // 12. Alpha Wrap: MeshAlphaWrap (poll-based CancelF)
                {
                    int polls = 0; bool fired = false; Stopwatch afterCancel = null;
                    var m = new DMesh3(boxA);
                    var snap = Capture(m);
                    var aw = new MeshAlphaWrap(m) { RelativeAlpha = 10, RelativeOffset = 100 };
                    aw.CancelF = () =>
                    {
                        if (polls++ >= pollCutoff)
                        {
                            if (!fired) { fired = true; afterCancel = Stopwatch.StartNew(); }
                            return true;
                        }
                        return false;
                    };
                    bool ok = aw.Compute();
                    double lag = afterCancel?.Elapsed.TotalSeconds ?? -1;
                    string errs = JoinErr(
                        fired ? CheckCancelOutcome(ok, true, lag, aw.Error ?? "") : "",
                        CompareExactInputUnchanged(snap, m, "input"));
                    RecordResult(st, "AlphaWrap_Cancel", ok && !fired, $"{aw.Status}", errs, $"t={trial} cutoff={pollCutoff} polls={polls} ok={ok} st={aw.Status} err='{aw.Error}'");
                }
            }

            // =========================================================================
            // PART 2: EVERY PUBLIC LIMIT SET LOW + INSTANCE REUSE CHECKS (ALL 10 FAMILIES)
            // =========================================================================

            void SafeProbe(string name, Action body)
            {
                try { body(); }
                catch (Exception ex) { st.RecordWrong(name, $"unexpected exception: {ex.GetType().Name}: {ex.Message}"); }
            }

            // 1. Booleans limits & reuse
            SafeProbe("Limit_ExactBool_MaxPieces", () =>
            {
                var op = new ExactMeshBoolean(boxA, boxB, ExactMeshBoolean.Operations.Union) { MaxPieces = 2 };
                bool ok = op.Compute();
                RecordResult(st, "Limit_ExactBool_MaxPieces", false, $"{op.Status}", CheckLimitOutcome(ok, op.Result == null, op.Error ?? ""), $"ok={ok} st={op.Status} err='{op.Error}'");
            });
            SafeProbe("Limit_Imprint_MaxPieces", () =>
            {
                var imp = new ExactMeshImprint { Target = boxA, Cutter = boxB, MaxPieces = 2 };
                bool okI = imp.Compute();
                RecordResult(st, "Limit_Imprint_MaxPieces", false, $"{imp.Status}", CheckLimitOutcome(okI, imp.Result == null, imp.Error ?? ""), $"ok={okI} st={imp.Status} err='{imp.Error}'");
            });
            SafeProbe("Limit_Pipeline_TargetTri", () =>
            {
                var pipe = new SolidBooleanPipeline(boxA, boxB, ExactMeshBoolean.Operations.Union) { MaxRoundingVolumeChange = 1e-12, TargetTriangleCount = 4 };
                bool okP = pipe.Compute();
                RecordResult(st, "Limit_Pipeline_TargetTri", okP, $"{pipe.Status}", !okP && string.IsNullOrEmpty(pipe.Error) ? "missing error" : "", $"ok={okP} st={pipe.Status} stop={pipe.Report?.StopReason}");
            });

            // 2. Repair limits
            SafeProbe("Limit_Solidify_MaxGridNodes", () =>
            {
                var m = new DMesh3(boxA);
                var s = new MeshWindingNumberSolidify(m) { GridResolution = 100000 };
                bool okS = s.Compute();
                RecordResult(st, "Limit_Solidify_MaxGridNodes", false, string.IsNullOrEmpty(s.ResultReason) ? "(empty)" : s.ResultReason,
                    CheckLimitOutcome(okS, s.Result == null, s.ResultReason ?? ""), $"ok={okS} reason='{s.ResultReason}'");
            });
            SafeProbe("Limit_RobustRepair_ExactResolveMaxPairs", () =>
            {
                // Self-intersecting pair of overlapping boxes -> forces exact resolve stage
                var overlap = new DMesh3(boxA);
                new MeshEditor(overlap).AppendMesh(boxB);
                var r = new MeshRobustRepair(overlap) { ExactResolveMaxPairs = 1, ExactResolveMaxPieces = 2, AlphaWrapFallback = false };
                bool okR = r.Apply();
                RecordResult(st, "Limit_RobustRepair_ExactResolveMax", okR, string.IsNullOrEmpty(r.ResultReason) ? "(empty)" : r.ResultReason,
                    !okR && string.IsNullOrWhiteSpace(r.ResultReason) ? "missing ResultReason" : "", $"ok={okR} reason='{r.ResultReason}' fallback='{r.FallbackReason}'");
            });
            SafeProbe("Limit_RobustRepair_WrapMaxEstimatedTriangles", () =>
            {
                var overlap = new DMesh3(boxA);
                new MeshEditor(overlap).AppendMesh(boxB);
                var r = new MeshRobustRepair(overlap) { ExactResolve = false, AlphaWrapFallback = true, WrapMaxEstimatedTriangles = 10 };
                bool okR = r.Apply();
                RecordResult(st, "Limit_RobustRepair_WrapMaxEst", okR, string.IsNullOrEmpty(r.ResultReason) ? "(empty)" : r.ResultReason,
                    !okR && string.IsNullOrWhiteSpace(r.ResultReason) ? "missing ResultReason" : "", $"ok={okR} reason='{r.ResultReason}'");
            });
            SafeProbe("Limit_RobustRepair_RoundingMaxPairTests", () =>
            {
                var overlap = new DMesh3(boxA);
                new MeshEditor(overlap).AppendMesh(boxB);
                var r = new MeshRobustRepair(overlap) { RoundingMaxPairTests = 1, AlphaWrapFallback = false };
                bool okR = r.Apply();
                RecordResult(st, "Limit_RobustRepair_RoundingMaxPairs", okR, string.IsNullOrEmpty(r.ResultReason) ? "(empty)" : r.ResultReason,
                    !okR && string.IsNullOrWhiteSpace(r.ResultReason) ? "missing ResultReason" : "", $"ok={okR} reason='{r.ResultReason}'");
            });

            // 3. Offset limits
            SafeProbe("Limit_MeshOffset_MaxStoredNodes", () =>
            {
                var off1 = new MeshOffset(boxA, 0.2) { CellSize = 0.05, MaxGridNodes = 10, MaxStoredNodes = 10 };
                bool ok1 = off1.Compute();
                RecordResult(st, "Limit_MeshOffset_MaxStoredNodes", false, $"{off1.ResultStatus}", CheckLimitOutcome(ok1, off1.Result == null, off1.ResultStatus.ToString()), $"ok={ok1} st={off1.ResultStatus}");
            });
            SafeProbe("Limit_MeshOffset_MaxCellRefinements", () =>
            {
                // Thin slab inset where refinement is needed, with MaxCellRefinements = 0 and RetryAtSuggestedCell = false
                var thin = MakeBox(0, 0, 0, 4, 4, 0.3, 2);
                var off = new MeshOffset(thin, -0.14) { CellSize = 0.07, MaxCellRefinements = 0, RetryAtSuggestedCell = false };
                bool ok = off.Compute();
                RecordResult(st, "Limit_MeshOffset_MaxCellRefinements", ok, $"{off.ResultStatus}",
                    !ok && off.ResultStatus == MeshOffset.Status.Success ? "status mismatch" : "", $"ok={ok} st={off.ResultStatus}");
            });
            SafeProbe("Limit_MeshOffset_MaxBandSplitDepth", () =>
            {
                var off = new MeshOffset(boxA, 0.2) { CellSize = 0.1, MaxBandSplitDepth = 0 };
                bool ok = off.Compute();
                RecordResult(st, "Limit_MeshOffset_MaxBandSplitDepth", ok, $"{off.ResultStatus}", "", $"ok={ok} st={off.ResultStatus} cert={off.BandCertified} unc={off.UncertifiedTriangles}");
            });
            SafeProbe("Limit_MeshOffset_MaxMissingCells", () =>
            {
                var off2 = new MeshOffset(boxA, 0.2) { CellSize = 0.1, MaxMissingRefineCells = 1 };
                bool ok2 = off2.Compute();
                RecordResult(st, "Limit_MeshOffset_MaxMissingCells", ok2, $"{off2.ResultStatus}", "", $"ok={ok2} st={off2.ResultStatus} complete={off2.SurfaceComplete} rej='{off2.RefineRejectReason}'");
            });
            SafeProbe("Limit_MiteredOffset_MaxPieces", () =>
            {
                var mo = new MeshMiteredOffset { Mesh = lShape, Distance = 0.1, MaxPieces = 2 };
                bool okM = mo.Compute();
                RecordResult(st, "Limit_MiteredOffset_MaxPieces", false, $"{mo.Status}", CheckLimitOutcome(okM, mo.Result == null, mo.Error ?? ""), $"ok={okM} st={mo.Status} err='{mo.Error}'");
            });

            // 4. Remesher limits & reuse
            SafeProbe("Limit_GuardedRemesh_LowBudget", () =>
            {
                var m = new DMesh3(denseBox);
                var stG = GuardedRemesh.Run(m,
                    x => { var r = new Remesher(x) { Progress = new ProgressCancel(() => true) }; r.SetTargetEdgeLength(0.2); return r; },
                    r => { r.BasicRemeshPass(); r.BasicRemeshPass(); },
                    maxRerunTriangles: 4, maxRerunWork: 1, out long work);
                var after = Capture(m);
                RecordResult(st, "Limit_GuardedRemesh_LowBudget", true, $"{stG}",
                    after.AllFinite ? "" : "non-finite", $"st={stG} work={work} T={after.TriangleCount}");
            });
            SafeProbe("Reuse_RemesherPro_AfterCancel", () =>
            {
                var mpA = new DMesh3(denseBox);
                int cPolls = 0;
                var rpA = new RemesherPro(mpA); rpA.SetTargetEdgeLength(0.15);
                rpA.Progress = new ProgressCancel(() => ++cPolls >= 5);
                rpA.RemeshIteration();
                var mpB = new DMesh3(mpA); // exact copy of post-cancel mesh
                rpA.Progress = null;
                rpA.RemeshIteration(); // reused instance
                var rpB = new RemesherPro(mpB); rpB.SetTargetEdgeLength(0.15);
                rpB.RemeshIteration(); // fresh instance on exact same mesh!
                string eRp = CompareReuseVsFresh(
                    new RunSignature { Ok = true, OutputSnap = Capture(mpA) },
                    new RunSignature { Ok = true, OutputSnap = Capture(mpB) });
                RecordResult(st, "Reuse_RemesherPro_AfterCancel", eRp == "", "reuse", eRp, $"reusedT={mpA.TriangleCount} freshT={mpB.TriangleCount}");
            });

            // 5. Reducer limits & reuse
            SafeProbe("Cancel_PartitionedReducer_NoCancelSignal", () =>
            {
                int prPolls = 0; bool prFired = false;
                var pr = new PartitionedReducer { MinTriangles = 100, CancelF = () => { if (++prPolls >= 1) { prFired = true; return true; } return false; } };
                var prOut = pr.Reduce(denseBox, 1.0);
                RecordResult(st, "Cancel_PartitionedReducer_NoCancelSignal", !prFired, prFired ? "no-status-api" : "OK",
                    prFired && prOut != null ? $"cancelled Reduce returned DMesh3(T={prOut.TriangleCount}) with no Status/Cancelled property" : "",
                    $"fired={prFired} inT={denseBox.TriangleCount} outT={prOut?.TriangleCount}");
            });
            SafeProbe("Reuse_Reducer_AfterFastCollapsePass", () =>
            {
                var rm1 = new DMesh3(denseBox);
                var red = new Reducer(rm1);
                red.FastCollapsePass(0.001, 1);
                var redFresh = new Reducer(new DMesh3(rm1));
                red.ReduceToTriangleCount(40);
                redFresh.ReduceToTriangleCount(40);
                string eRed = CompareReuseVsFresh(
                    new RunSignature { Ok = true, OutputSnap = Capture(rm1) },
                    new RunSignature { Ok = true, OutputSnap = Capture(redFresh.Mesh) });
                RecordResult(st, "Reuse_Reducer_AfterFastCollapsePass", eRed == "", "reuse", eRed, $"reusedT={rm1.TriangleCount} freshT={redFresh.Mesh.TriangleCount}");
            });

            // 6. Hole filling limits & reuse
            SafeProbe("Reuse_SmoothedHoleFill_StaleOutputs", () =>
            {
                var hb1 = MakeBoxWithHole(2.0, 3);
                var shf = new SmoothedHoleFill(hb1); // FillLoop = null (auto-picks loop)
                bool ok1 = shf.Apply();
                int prevCount = shf.FillTriangles?.Length ?? 0;
                // Now hb1 is CLOSED; calling Apply() again on same object hits `loops.Count == 0 -> return false`!
                bool ok2 = shf.Apply();
                var shfFresh = new SmoothedHoleFill(hb1);
                bool okF = shfFresh.Apply();
                string eShf = CompareReuseVsFresh(
                    new RunSignature { Ok = ok2, ExtraHash = (ulong)(shf.FillTriangles?.Length ?? -1) },
                    new RunSignature { Ok = okF, ExtraHash = (ulong)(shfFresh.FillTriangles?.Length ?? -1) });
                RecordResult(st, "Reuse_SmoothedHoleFill_StaleOutputs", eShf == "", "reuse", eShf,
                    $"ok1={ok1} prevFill={prevCount} ok2={ok2} reusedFill={shf.FillTriangles?.Length} freshFill={shfFresh.FillTriangles?.Length}");
            });
            SafeProbe("Reuse_MinimalHoleFill_StaleOutputs", () =>
            {
                var hb2 = MakeBoxWithHole(2.0, 3);
                var loops2 = new MeshBoundaryLoops(hb2);
                var mhf = new MinimalHoleFill(hb2, loops2[0]);
                bool mOk1 = mhf.Apply();
                // Loop is now filled -> 2nd Apply() fails early at simplefill.Fill()!
                bool mOk2 = mhf.Apply();
                var mhfFresh = new MinimalHoleFill(hb2, loops2[0]);
                bool mOkF = mhfFresh.Apply();
                string eMhf = CompareReuseVsFresh(
                    new RunSignature { Ok = mOk2, ExtraHash = (ulong)(mhf.FillTriangles?.Length ?? -1) },
                    new RunSignature { Ok = mOkF, ExtraHash = (ulong)(mhfFresh.FillTriangles?.Length ?? -1) });
                RecordResult(st, "Reuse_MinimalHoleFill_StaleOutputs", eMhf == "", "reuse", eMhf,
                    $"ok1={mOk1} ok2={mOk2} reusedFill={mhf.FillTriangles?.Length} freshFill={mhfFresh.FillTriangles?.Length}");
            });
            SafeProbe("Limit_SmoothedHoleFill_ZeroPasses", () =>
            {
                var hb3 = MakeBoxWithHole(2.0, 3);
                var shf = new SmoothedHoleFill(hb3) { InitialRemeshPasses = 0, SmoothSolveIterations = 0 };
                bool ok = shf.Apply();
                var after = Capture(hb3);
                RecordResult(st, "Limit_SmoothedHoleFill_ZeroPasses", ok, ok ? "OK" : "false",
                    ok && (after.BoundaryEdges > 0 || !after.AllFinite) ? $"returned true but bdry={after.BoundaryEdges} finite={after.AllFinite}" : "",
                    $"ok={ok} bdry={after.BoundaryEdges}");
            });

            // 7. Tets limits & pre-cancel VolumetricMeshUntangler
            SafeProbe("Limit_Tets_MaxSteinerPoints", () =>
            {
                var tet = new MeshTetrahedralization(boxA) { RelativeAlpha = 10, RelativeOffset = 100, MaxSteinerPoints = 1, Improve = false };
                bool okT = tet.Compute();
                RecordResult(st, "Limit_Tets_MaxSteinerPoints", okT, $"{tet.Status}",
                    !okT ? CheckLimitOutcome(false, true, tet.Error ?? "") : "", $"ok={okT} st={tet.Status} err='{tet.Error}'");
            });
            SafeProbe("Limit_Tets_ImprovePassesZero", () =>
            {
                var tet = new MeshTetrahedralization(boxA) { RelativeAlpha = 10, RelativeOffset = 100, Improve = true, ImprovePasses = 0, RescuePasses = 0, MaxImproveVisitsPerVertex = 0.01 };
                bool okT = tet.Compute();
                RecordResult(st, "Limit_Tets_ImprovePassesZero", okT, $"{tet.Status}",
                    !okT ? CheckLimitOutcome(false, true, tet.Error ?? "") : "", $"ok={okT} st={tet.Status} err='{tet.Error}'");
            });
            SafeProbe("Limit_Tets_TargetTetCount", () =>
            {
                var tet = new MeshTetrahedralization(boxA) { RelativeAlpha = 10, RelativeOffset = 100, Improve = false, TargetTetCount = 4 };
                bool okT = tet.Compute();
                RecordResult(st, "Limit_Tets_TargetTetCount", okT, $"{tet.Status}",
                    !okT ? CheckLimitOutcome(false, true, tet.Error ?? "") : "", $"ok={okT} st={tet.Status} tets={tet.Result?.Tets.Count} err='{tet.Error}'");
            });
            SafeProbe("Cancel_VolumetricUntangler_PreCancelled", () =>
            {
                var tetGood = new MeshTetrahedralization(MakeBox(0, 0, 0, 2, 2, 2, 1)) { RelativeAlpha = 5, RelativeOffset = 50, Improve = false };
                if (tetGood.Compute() && tetGood.Result != null)
                {
                    var unt = new VolumetricMeshUntangler(tetGood.Result) { PolishSweeps = 0, CancelF = () => true };
                    var uRes = unt.Compute();
                    string eUnt = CheckCancelOutcome(uRes.Status == VolumetricUntangleStatus.Success, true, 0, $"{uRes.Status}:{uRes.Error}");
                    RecordResult(st, "Cancel_VolumetricUntangler_PreCancelled", eUnt == "", $"{uRes.Status}", eUnt, $"st={uRes.Status} err='{uRes.Error}'");
                }
            });
            SafeProbe("Limit_VolumetricUntangler_LowStages", () =>
            {
                var tetGood = new MeshTetrahedralization(MakeBox(0, 0, 0, 2, 2, 2, 1)) { RelativeAlpha = 5, RelativeOffset = 50, Improve = false };
                if (tetGood.Compute() && tetGood.Result != null)
                {
                    var unt = new VolumetricMeshUntangler(tetGood.Result) { MaxStages = 1, SweepsPerStage = 1, PolishSweeps = 1 };
                    var uRes = unt.Compute();
                    RecordResult(st, "Limit_VolumetricUntangler_LowStages", uRes.Status == VolumetricUntangleStatus.Success, $"{uRes.Status}", "", $"st={uRes.Status} err='{uRes.Error}'");
                }
            });

            // 8. Geodesics limits & reuse
            SafeProbe("Reuse_MeshGeodesicDistance_SameTimestampMesh", () =>
            {
                var g1 = MakeBox(0, 0, 0, 1, 1, 1, 2);
                var g2 = MakeBox(0, 0, 0, 10, 10, 10, 2); // 10x larger, identical ShapeTimestamp!
                var gd = new MeshGeodesicDistance(g1);
                Assert.True(gd.Compute(new[] { 0 }));
                gd.Mesh = g2;
                Assert.True(gd.Compute(new[] { 0 }));
                var gdFresh = new MeshGeodesicDistance(g2);
                Assert.True(gdFresh.Compute(new[] { 0 }));
                string eGd = CompareReuseVsFresh(
                    new RunSignature { Ok = true, ScalarMetric = gd.Distance.Max() },
                    new RunSignature { Ok = true, ScalarMetric = gdFresh.Distance.Max() });
                RecordResult(st, "Reuse_MeshGeodesicDistance_SameTimestampMesh", eGd == "", "reuse", eGd,
                    $"reusedMax={gd.Distance.Max():F4} freshMax={gdFresh.Distance.Max():F4} ts1={g1.ShapeTimestamp} ts2={g2.ShapeTimestamp}");
            });
            SafeProbe("Cancel_PolyhedralGeodesic_PreCancelled", () =>
            {
                var pg = new PolyhedralGeodesicDistance(boxA) { MaxDistance = 0.0, CancelRequested = () => true };
                var pst = pg.Compute(new[] { 0 });
                string ePg = CheckCancelOutcome(pst == PolyhedralGeodesicStatus.Ok, true, 0, pst.ToString());
                RecordResult(st, "Cancel_PolyhedralGeodesic_PreCancelled", ePg == "", $"{pst}", ePg, $"st={pst}");
            });
            SafeProbe("Limit_PolyhedralGeodesic_MaxWindows", () =>
            {
                var pg = new PolyhedralGeodesicDistance(denseBox) { MaxWindows = 5 };
                var pst = pg.Compute(new[] { 0 });
                string err = CheckLimitOutcome(pst == PolyhedralGeodesicStatus.Ok, true, pst.ToString());
                RecordResult(st, "Limit_PolyhedralGeodesic_MaxWindows", false, $"{pst}", err, $"st={pst} windows={pg.Windows}");
            });

            // 9. Convex decomposition limits
            SafeProbe("Limit_ConvexDecomp_MaxHulls", () =>
            {
                var cd = new MeshConvexDecomposition(lShape) { MaxHulls = 1, ConcavityThreshold = 0.001 };
                bool okC = cd.Compute();
                RecordResult(st, "Limit_ConvexDecomp_MaxHulls", false, $"{cd.Status}", CheckLimitOutcome(okC, true, cd.Error ?? ""), $"ok={okC} st={cd.Status} err='{cd.Error}'");
            });
            SafeProbe("Limit_ConvexDecomp_MaxDepth", () =>
            {
                var cd = new MeshConvexDecomposition(lShape) { MaxDepth = 0, ConcavityThreshold = 0.001 };
                bool okC = cd.Compute();
                RecordResult(st, "Limit_ConvexDecomp_MaxDepth", false, $"{cd.Status}", CheckLimitOutcome(okC, true, cd.Error ?? ""), $"ok={okC} st={cd.Status} hulls={cd.Hulls?.Count} maxConc={cd.MaxConcavity:G5} err='{cd.Error}'");
            });
            SafeProbe("Limit_ConvexDecomp_MaxVerticesPerHull", () =>
            {
                var cd = new MeshConvexDecomposition(lShape) { MaxVerticesPerHull = 4, MctsIterations = 5 };
                bool okC = cd.Compute();
                int maxV = cd.Hulls != null && cd.Hulls.Count > 0 ? cd.Hulls.Max(h => h.VertexCount) : 0;
                RecordResult(st, "Limit_ConvexDecomp_MaxVerticesPerHull", okC, $"{cd.Status}",
                    okC && maxV > 4 ? $"MaxVerticesPerHull=4 exceeded: hull has {maxV} vertices with Status={cd.Status}" : "",
                    $"ok={okC} st={cd.Status} maxV={maxV} err='{cd.Error}'");
            });
            SafeProbe("Limit_ConvexDecomp_LowMcts", () =>
            {
                var cd = new MeshConvexDecomposition(lShape) { MctsIterations = 1, MctsMaxDepth = 1, RefinementIterations = 1, SamplePointCount = 16 };
                bool okC = cd.Compute();
                RecordResult(st, "Limit_ConvexDecomp_LowMcts", okC, $"{cd.Status}",
                    !okC && string.IsNullOrWhiteSpace(cd.Error) ? "missing Error" : "", $"ok={okC} st={cd.Status} hulls={cd.Hulls?.Count} err='{cd.Error}'");
            });

            // 10. AlphaWrap & PassageWrap limits & reuse
            SafeProbe("Limit_AlphaWrap_MaxSteinerPoints", () =>
            {
                var aw = new MeshAlphaWrap(boxA) { RelativeAlpha = 10, RelativeOffset = 100, MaxSteinerPoints = 2 };
                bool okA = aw.Compute();
                RecordResult(st, "Limit_AlphaWrap_MaxSteinerPoints", false, $"{aw.Status}",
                    CheckLimitOutcome(okA, true, aw.Error ?? ""), $"ok={okA} st={aw.Status} err='{aw.Error}'");
            });
            SafeProbe("Reuse_AlphaWrap_StaleUsedAlphaOnEmpty", () =>
            {
                var aw2 = new MeshAlphaWrap(boxA) { RelativeAlpha = 10, RelativeOffset = 100 };
                Assert.True(aw2.Compute());
                aw2.Mesh = new DMesh3();
                bool okE = aw2.Compute();
                var awFresh = new MeshAlphaWrap(new DMesh3()) { RelativeAlpha = 10, RelativeOffset = 100 };
                bool okEF = awFresh.Compute();
                string eAw = CompareReuseVsFresh(
                    new RunSignature { Ok = okE, Status = aw2.Status.ToString(), ScalarMetric = aw2.UsedAlpha },
                    new RunSignature { Ok = okEF, Status = awFresh.Status.ToString(), ScalarMetric = awFresh.UsedAlpha });
                RecordResult(st, "Reuse_AlphaWrap_StaleUsedAlphaOnEmpty", eAw == "", "reuse", eAw,
                    $"reusedUsedAlpha={aw2.UsedAlpha} freshUsedAlpha={awFresh.UsedAlpha}");
            });
            SafeProbe("Limit_PassageWrap_MaxTriangles", () =>
            {
                var pw = new PassageWrap(lShape) { MaxTriangles = 10 };
                pw.Pins.Add(new PassagePin(new[] { new Vector3d(1.5, 1.5, -0.5), new Vector3d(1.5, 1.5, 1.5) }, 0.2));
                bool okP = pw.Compute();
                RecordResult(st, "Limit_PassageWrap_MaxTriangles", false, $"{pw.Status}",
                    CheckLimitOutcome(okP, pw.Result == null, pw.Error ?? ""), $"ok={okP} st={pw.Status} err='{pw.Error}'");
            });

            // Summary output
            _out.WriteLine($"=== Wave B Full Limits/Cancel/Reuse Campaign (seed=20261226) ===");
            _out.WriteLine($"run={st.Run} right={st.Right} marked={st.Marked} refused={st.Refused} timedOut={st.TimedOut} silentlyWrong={st.SilentlyWrong}");
            if (st.RefusedByReason.Count > 0)
            {
                _out.WriteLine("Refused by reason:");
                foreach (var kv in st.RefusedByReason.OrderByDescending(x => x.Value))
                    _out.WriteLine($"  {kv.Value,4}x  {kv.Key}");
            }
            if (st.WrongByCategory.Count > 0)
            {
                _out.WriteLine("Silently wrong by category:");
                foreach (var kv in st.WrongByCategory.OrderByDescending(x => x.Value))
                    _out.WriteLine($"  {kv.Value,4}x  {kv.Key}");
                _out.WriteLine("Samples:");
                foreach (var s in st.Samples) _out.WriteLine(s);
            }

            Assert.True(st.Run >= 250);
        }

        static void RunTimerCancel(Stats st, string tag, int delayMs, Func<CancellationToken, Func<double>, (bool CompletedBeforeCancel, string Status, string Err)> body)
        {
            using var cts = new CancellationTokenSource();
            Stopwatch cancelSw = null;
            int done = 0;
            Timer timer = null;
            if (delayMs == 0)
            {
                cts.Cancel();
                cancelSw = Stopwatch.StartNew();
            }
            else
            {
                timer = new Timer(_ =>
                {
                    if (Volatile.Read(ref done) == 0)
                    {
                        cancelSw = Stopwatch.StartNew();
                        try { cts.Cancel(); } catch { }
                    }
                }, null, delayMs, Timeout.Infinite);
            }
            try
            {
                Func<double> readLag = () =>
                {
                    Interlocked.Exchange(ref done, 1);
                    var sw = cancelSw;
                    if (sw == null) return -1.0;
                    // For non-zero delay timers, only flag "reported complete despite cancel" if cancel fired with >= 10ms remaining
                    // (avoiding a benign 0-1ms race right as Compute() returns after its final poll).
                    return sw.Elapsed.TotalSeconds;
                };
                var (completedClean, status, err) = body(cts.Token, readLag);
                RecordResult(st, tag.Split('_')[0] + "_" + tag.Split('_')[1] + "_Cancel", completedClean, status, err, $"{tag} delay={delayMs}ms st={status}");
            }
            finally
            {
                Interlocked.Exchange(ref done, 1);
                timer?.Dispose();
            }
        }

        static void RecordResult(Stats st, string cat, bool completedClean, string status, string err, string detail)
        {
            if (!string.IsNullOrEmpty(err))
                st.RecordWrong(cat, $"{detail} -> {err}");
            else if (completedClean)
                st.RecordOk();
            else
                st.RecordRefused($"{cat}:{status}");
        }

        static string JoinErr(params string[] errs) => string.Join("; ", errs.Where(e => !string.IsNullOrEmpty(e)));
    }
}
