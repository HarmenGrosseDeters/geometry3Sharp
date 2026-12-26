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
                    var off = new MeshOffset(m, 0.15) { CellSize = 0.08 };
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

            // Booleans limits
            {
                var op = new ExactMeshBoolean(boxA, boxB, ExactMeshBoolean.Operations.Union) { MaxPieces = 2 };
                bool ok = op.Compute();
                RecordResult(st, "Limit_ExactBool_MaxPieces", false, $"{op.Status}", CheckLimitOutcome(ok, op.Result == null, op.Error ?? ""), $"ok={ok} st={op.Status} err='{op.Error}'");

                var imp = new ExactMeshImprint { Target = boxA, Cutter = boxB, MaxPieces = 2 };
                bool okI = imp.Compute();
                RecordResult(st, "Limit_Imprint_MaxPieces", false, $"{imp.Status}", CheckLimitOutcome(okI, imp.Result == null, imp.Error ?? ""), $"ok={okI} st={imp.Status} err='{imp.Error}'");

                var pipe = new SolidBooleanPipeline(boxA, boxB, ExactMeshBoolean.Operations.Union) { MaxRoundingVolumeChange = 1e-12, TargetTriangleCount = 4 };
                bool okP = pipe.Compute();
                RecordResult(st, "Limit_Pipeline_TargetTri", okP, $"{pipe.Status}", !okP && string.IsNullOrEmpty(pipe.Error) ? "missing error" : "", $"ok={okP} st={pipe.Status} stop={pipe.Report?.StopReason}");
            }

            // Repair limits
            {
                var m = new DMesh3(boxA);
                var s = new MeshWindingNumberSolidify(m) { GridResolution = 100000 }; // exceeds DualContouring.MaxGridNodes
                bool okS = s.Compute();
                RecordResult(st, "Limit_Solidify_MaxGridNodes", false, string.IsNullOrEmpty(s.ResultReason) ? "(empty)" : s.ResultReason,
                    CheckLimitOutcome(okS, s.Result == null, s.ResultReason ?? ""), $"ok={okS} reason='{s.ResultReason}'");
            }

            // Offset limits
            {
                var off1 = new MeshOffset(boxA, 0.2) { CellSize = 0.05, MaxGridNodes = 10, MaxStoredNodes = 10 };
                bool ok1 = off1.Compute();
                RecordResult(st, "Limit_MeshOffset_MaxStoredNodes", false, $"{off1.ResultStatus}", CheckLimitOutcome(ok1, off1.Result == null, off1.ResultStatus.ToString()), $"ok={ok1} st={off1.ResultStatus}");

                var off2 = new MeshOffset(boxA, 0.2) { CellSize = 0.1, MaxMissingRefineCells = 1 };
                bool ok2 = off2.Compute();
                RecordResult(st, "Limit_MeshOffset_MaxMissingCells", ok2, $"{off2.ResultStatus}", "", $"ok={ok2} st={off2.ResultStatus} complete={off2.SurfaceComplete} rej='{off2.RefineRejectReason}'");

                var mo = new MeshMiteredOffset { Mesh = lShape, Distance = 0.1, MaxPieces = 2 };
                bool okM = mo.Compute();
                RecordResult(st, "Limit_MiteredOffset_MaxPieces", false, $"{mo.Status}", CheckLimitOutcome(okM, mo.Result == null, mo.Error ?? ""), $"ok={okM} st={mo.Status} err='{mo.Error}'");
            }

            // Remesher limits & GuardedRemesh cancel-overwrite probe
            {
                var m = new DMesh3(denseBox);
                var snap = Capture(m);
                var stG = GuardedRemesh.Run(m,
                    x => { var r = new Remesher(x) { Progress = new ProgressCancel(() => true) }; r.SetTargetEdgeLength(0.2); return r; },
                    r => { r.BasicRemeshPass(); r.BasicRemeshPass(); },
                    maxRerunTriangles: 4, maxRerunWork: 1, out long work);
                var after = Capture(m);
                RecordResult(st, "Limit_GuardedRemesh_LowBudget", true, $"{stG}",
                    after.AllFinite ? "" : "non-finite", $"st={stG} work={work} T={after.TriangleCount}");

                // RemesherPro reuse after cancel
                var mp1 = new DMesh3(denseBox);
                int rpPolls = 0;
                var rp = new RemesherPro(mp1);
                rp.SetTargetEdgeLength(0.15);
                rp.Progress = new ProgressCancel(() => ++rpPolls >= 5);
                rp.RemeshIteration(); // cancelled mid-pass -> modified_edges truncated
                rp.Progress = null;
                rp.RemeshIteration(); // second run on same object
                var freshInput = new DMesh3(mp1);
                var rpFresh = new RemesherPro(freshInput);
                rpFresh.SetTargetEdgeLength(0.15);
                // Re-compare: after cancel, mp1 vs fresh starting from same pre-second-run state!
                // Wait: capture state right after cancel before second run:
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
            }

            // Reducer limits & reuse
            {
                // PartitionedReducer cancel returns partial mesh with no status/flag
                int prPolls = 0; bool prFired = false;
                var pr = new PartitionedReducer { MinTriangles = 100, CancelF = () => { if (++prPolls >= 1) { prFired = true; return true; } return false; } };
                var prOut = pr.Reduce(denseBox, 1.0);
                // Note: PartitionedReducer has no Status or Cancelled property at all!
                RecordResult(st, "Cancel_PartitionedReducer_NoCancelSignal", !prFired, prFired ? "no-status-api" : "OK",
                    prFired && prOut != null ? $"cancelled Reduce returned DMesh3(T={prOut.TriangleCount}) with no Status/Cancelled property" : "",
                    $"fired={prFired} inT={denseBox.TriangleCount} outT={prOut?.TriangleCount}");

                // Reducer reuse after FastCollapsePass mutates MinEdgeLength
                var rm1 = new DMesh3(denseBox);
                var red = new Reducer(rm1);
                red.FastCollapsePass(0.001, 1);
                var rm2 = new DMesh3(denseBox);
                // Calling DoReduce on same object keeps MinEdgeLength=0.001!
                var redFresh = new Reducer(new DMesh3(rm1));
                red.ReduceToTriangleCount(40);
                redFresh.ReduceToTriangleCount(40);
                string eRed = CompareReuseVsFresh(
                    new RunSignature { Ok = true, OutputSnap = Capture(rm1) },
                    new RunSignature { Ok = true, OutputSnap = Capture(redFresh.Mesh) });
                RecordResult(st, "Reuse_Reducer_AfterFastCollapsePass", eRed == "", "reuse", eRed, $"reusedT={rm1.TriangleCount} freshT={redFresh.Mesh.TriangleCount}");
            }

            // Hole filling limits & reuse
            {
                // SmoothedHoleFill reuse after early failure retains stale FillTriangles/FillVertices
                var hb1 = MakeBoxWithHole(2.0, 3);
                var loops1 = new MeshBoundaryLoops(hb1);
                var shf = new SmoothedHoleFill(hb1, loops1[0]);
                bool ok1 = shf.Apply();
                int prevCount = shf.FillTriangles?.Length ?? 0;
                // Second run with invalid/empty loop -> returns false early without clearing FillTriangles!
                shf.FillLoop = new EdgeLoop(hb1);
                bool ok2 = shf.Apply();
                var shfFresh = new SmoothedHoleFill(hb1, new EdgeLoop(hb1));
                bool okF = shfFresh.Apply();
                string eShf = CompareReuseVsFresh(
                    new RunSignature { Ok = ok2, ExtraHash = (ulong)(shf.FillTriangles?.Length ?? 0) },
                    new RunSignature { Ok = okF, ExtraHash = (ulong)(shfFresh.FillTriangles?.Length ?? 0) });
                RecordResult(st, "Reuse_SmoothedHoleFill_StaleOutputs", eShf == "", "reuse", eShf, $"ok1={ok1} prevFill={prevCount} ok2={ok2} reusedFill={shf.FillTriangles?.Length} freshFill={shfFresh.FillTriangles?.Length}");

                // MinimalHoleFill reuse after early fail retains stale FillTriangles
                var hb2 = MakeBoxWithHole(2.0, 3);
                var loops2 = new MeshBoundaryLoops(hb2);
                var mhf = new MinimalHoleFill(hb2, loops2[0]);
                bool mOk1 = mhf.Apply();
                mhf.FillLoop = new EdgeLoop(hb2);
                bool mOk2 = mhf.Apply();
                var mhfFresh = new MinimalHoleFill(hb2, new EdgeLoop(hb2));
                bool mOkF = mhfFresh.Apply();
                string eMhf = CompareReuseVsFresh(
                    new RunSignature { Ok = mOk2, ExtraHash = (ulong)(mhf.FillTriangles?.Length ?? 0) },
                    new RunSignature { Ok = mOkF, ExtraHash = (ulong)(mhfFresh.FillTriangles?.Length ?? 0) });
                RecordResult(st, "Reuse_MinimalHoleFill_StaleOutputs", eMhf == "", "reuse", eMhf, $"ok1={mOk1} ok2={mOk2} reusedFill={mhf.FillTriangles?.Length} freshFill={mhfFresh.FillTriangles?.Length}");
            }

            // Tets limits & pre-cancel VolumetricMeshUntangler
            {
                var tet = new MeshTetrahedralization(boxA) { RelativeAlpha = 10, RelativeOffset = 100, MaxSteinerPoints = 1, Improve = false };
                bool okT = tet.Compute();
                RecordResult(st, "Limit_Tets_MaxSteinerPoints", okT, $"{tet.Status}",
                    !okT ? CheckLimitOutcome(false, true, tet.Error ?? "") : "", $"ok={okT} st={tet.Status} err='{tet.Error}'");

                // VolumetricMeshUntangler pre-cancelled with already-valid tet mesh and PolishSweeps=0 -> returns Success!
                var tetGood = new MeshTetrahedralization(MakeBox(0, 0, 0, 2, 2, 2, 1)) { RelativeAlpha = 5, RelativeOffset = 50, Improve = false };
                if (tetGood.Compute() && tetGood.Result != null)
                {
                    var unt = new VolumetricMeshUntangler(tetGood.Result) { PolishSweeps = 0, CancelF = () => true };
                    var uRes = unt.Compute();
                    string eUnt = CheckCancelOutcome(uRes.Status == VolumetricUntangleStatus.Success, true, 0, $"{uRes.Status}:{uRes.Error}");
                    RecordResult(st, "Cancel_VolumetricUntangler_PreCancelled", eUnt == "", $"{uRes.Status}", eUnt, $"st={uRes.Status} err='{uRes.Error}'");
                }
            }

            // Geodesics limits & reuse
            {
                // MeshGeodesicDistance swapping Mesh to another mesh with identical ShapeTimestamp!
                var g1 = MakeBox(0, 0, 0, 1, 1, 1, 2);
                var g2 = MakeBox(0, 0, 0, 10, 10, 10, 2); // 10x larger, exact same ShapeTimestamp!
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

                // PolyhedralGeodesicDistance MaxDistance=0 with CancelRequested = () => true!
                var pg = new PolyhedralGeodesicDistance(boxA) { MaxDistance = 0.0, CancelRequested = () => true };
                var pst = pg.Compute(new[] { 0 });
                string ePg = CheckCancelOutcome(pst == PolyhedralGeodesicStatus.Ok, true, 0, pst.ToString());
                RecordResult(st, "Cancel_PolyhedralGeodesic_PreCancelled", ePg == "", $"{pst}", ePg, $"st={pst}");
            }

            // Convex decomposition limits
            {
                var cd = new MeshConvexDecomposition(lShape) { MaxHulls = 1, ConcavityThreshold = 0.001 };
                bool okC = cd.Compute();
                RecordResult(st, "Limit_ConvexDecomp_MaxHulls", false, $"{cd.Status}", CheckLimitOutcome(okC, true, cd.Error ?? ""), $"ok={okC} st={cd.Status} err='{cd.Error}'");
            }

            // AlphaWrap limits & reuse
            {
                var aw = new MeshAlphaWrap(boxA) { RelativeAlpha = 10, RelativeOffset = 100, MaxSteinerPoints = 2 };
                bool okA = aw.Compute();
                RecordResult(st, "Limit_AlphaWrap_MaxSteinerPoints", false, $"{aw.Status}",
                    CheckLimitOutcome(okA, true, aw.Error ?? ""), $"ok={okA} st={aw.Status} err='{aw.Error}'");

                // Reuse after valid run -> run 2 with empty mesh leaves stale UsedAlpha/UsedOffset!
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
            }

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

            Assert.True(st.Run >= 200);
        }

        static void RunTimerCancel(Stats st, string tag, int delayMs, Func<CancellationToken, Func<double>, (bool CompletedBeforeCancel, string Status, string Err)> body)
        {
            using var cts = new CancellationTokenSource();
            Stopwatch cancelSw = null;
            Timer timer = null;
            if (delayMs == 0)
            {
                cts.Cancel();
                cancelSw = Stopwatch.StartNew();
            }
            else
            {
                timer = new Timer(_ => { cancelSw = Stopwatch.StartNew(); try { cts.Cancel(); } catch { } }, null, delayMs, Timeout.Infinite);
            }
            try
            {
                var (completedClean, status, err) = body(cts.Token, () => cancelSw?.Elapsed.TotalSeconds ?? -1.0);
                RecordResult(st, tag.Split('_')[0] + "_" + tag.Split('_')[1] + "_Cancel", completedClean, status, err, $"{tag} delay={delayMs}ms st={status}");
            }
            finally
            {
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
