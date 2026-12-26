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
    /// Step 2 checker verification for Wave B:
    /// 1) 20 known-answer cases across all 10 algorithm families (clean completions, clean early cancels,
    ///    clean low-limit stops, clean instance reuse) -> MUST achieve 0 false alarms.
    /// 2) 5 baseline probes targeting 5 distinct library files (including 2 small faults: +0.10% volume shift
    ///    on reuse and 1 single missing triangle on output).
    /// </summary>
    [Trait("Category", "BugHuntG6_WaveB_Verify")]
    public class WaveBVerificationTests
    {
        readonly ITestOutputHelper _out;
        public WaveBVerificationTests(ITestOutputHelper output) { _out = output; }

        static ulong HashStrings(params string[] items)
        {
            ulong h = 14695981039346656037UL;
            foreach (var s in items)
            {
                foreach (char c in s ?? "") { h ^= c; h *= 1099511628211UL; }
                h ^= 0xFFUL; h *= 1099511628211UL;
            }
            return h;
        }

        [Fact]
        public void WaveB_KnownAnswer20_ZeroFalseAlarms()
        {
            var cases = new List<(string Label, Func<string> Check)>();

            // 1-2: Booleans (ExactMeshBoolean clean cancel + clean reuse)
            cases.Add(("Boolean_ExactCancel_InputUnchanged", () =>
            {
                var a = MakeBox(0, 0, 0, 2, 2, 2, 3);
                var b = MakeBox(1, 0.5, 0.5, 3, 2.5, 2.5, 3);
                var sA = Capture(a); var sB = Capture(b);
                using var cts = new CancellationTokenSource();
                cts.Cancel();
                var sw = Stopwatch.StartNew();
                var op = new ExactMeshBoolean(a, b, ExactMeshBoolean.Operations.Union) { Cancellation = cts.Token };
                bool ok = op.Compute();
                double sec = sw.Elapsed.TotalSeconds;
                string e1 = CheckCancelOutcome(ok, true, sec, $"{op.Status}:{op.Error}");
                string e2 = CompareExactInputUnchanged(sA, a, "A");
                string e3 = CompareExactInputUnchanged(sB, b, "B");
                return string.Join("; ", new[] { e1, e2, e3 }.Where(x => x != ""));
            }));

            cases.Add(("Boolean_MaxPiecesLimit_AndReuse", () =>
            {
                var a = MakeBox(0, 0, 0, 2, 2, 2, 3);
                var b = MakeBox(1, 0.5, 0.5, 3, 2.5, 2.5, 3);
                var op = new ExactMeshBoolean(a, b, ExactMeshBoolean.Operations.Union) { MaxPieces = 10 };
                bool ok1 = op.Compute();
                string e1 = CheckLimitOutcome(ok1, op.Result == null, $"{op.Status}:{op.Error}");
                op.MaxPieces = 0;
                bool ok2 = op.Compute();
                var rSig = new RunSignature { Ok = ok2, Status = op.Status.ToString(), Reason = op.Error ?? "", OutputSnap = Capture(op.Result) };
                var fresh = new ExactMeshBoolean(a, b, ExactMeshBoolean.Operations.Union);
                bool okF = fresh.Compute();
                var fSig = new RunSignature { Ok = okF, Status = fresh.Status.ToString(), Reason = fresh.Error ?? "", OutputSnap = Capture(fresh.Result) };
                string e2 = CompareReuseVsFresh(rSig, fSig);
                return string.Join("; ", new[] { e1, e2 }.Where(x => x != ""));
            }));

            // 3-4: Booleans (SolidBooleanPipeline clean cancel + ExactMeshImprint MaxPieces limit)
            cases.Add(("SolidBooleanPipeline_Cancel_InputUnchanged", () =>
            {
                var a = MakeBox(0, 0, 0, 2, 2, 2, 2);
                var b = MakeBox(1, 0, 0, 3, 2, 2, 2);
                var sA = Capture(a); var sB = Capture(b);
                using var cts = new CancellationTokenSource();
                cts.Cancel();
                var sw = Stopwatch.StartNew();
                var pipe = new SolidBooleanPipeline(a, b, ExactMeshBoolean.Operations.Difference) { Cancellation = cts.Token };
                bool ok = pipe.Compute();
                string e1 = CheckCancelOutcome(ok, true, sw.Elapsed.TotalSeconds, $"{pipe.Status}:{pipe.Error}");
                string e2 = CompareExactInputUnchanged(sA, a, "A");
                string e3 = CompareExactInputUnchanged(sB, b, "B");
                return string.Join("; ", new[] { e1, e2, e3 }.Where(x => x != ""));
            }));

            cases.Add(("ExactMeshImprint_MaxPiecesLimit_AndReuse", () =>
            {
                var t = MakeBox(0, 0, 0, 2, 2, 2, 2);
                var c = MakeBox(1, 0.5, 0.5, 3, 2.5, 2.5, 2);
                var imp = new ExactMeshImprint { Target = t, Cutter = c, MaxPieces = 5 };
                bool ok1 = imp.Compute();
                string e1 = CheckLimitOutcome(ok1, imp.Result == null, $"{imp.Status}:{imp.Error}");
                imp.MaxPieces = 0;
                bool ok2 = imp.Compute();
                var rSig = new RunSignature { Ok = ok2, Status = imp.Status.ToString(), Reason = imp.Error ?? "", OutputSnap = Capture(imp.Result) };
                var fr = new ExactMeshImprint { Target = t, Cutter = c };
                bool okF = fr.Compute();
                var fSig = new RunSignature { Ok = okF, Status = fr.Status.ToString(), Reason = fr.Error ?? "", OutputSnap = Capture(fr.Result) };
                string e2 = CompareReuseVsFresh(rSig, fSig);
                return string.Join("; ", new[] { e1, e2 }.Where(x => x != ""));
            }));

            // 5-6: Repair (MeshRobustRepair clean reuse + MeshWindingNumberSolidify clean cancel)
            cases.Add(("Repair_RobustReuse_MatchesFresh", () =>
            {
                var m1 = MakeBoxWithHole(2.0, 3);
                var m2 = MakeBoxWithHole(3.0, 3);
                var r = new MeshRobustRepair(new DMesh3(m1));
                Assert.True(r.Apply());
                r.Mesh = new DMesh3(m2);
                bool okR = r.Apply();
                var rSig = new RunSignature { Ok = okR, Status = r.ResultPath.ToString(), Reason = r.ResultReason ?? "", OutputSnap = Capture(r.Mesh) };
                var fr = new MeshRobustRepair(new DMesh3(m2));
                bool okF = fr.Apply();
                var fSig = new RunSignature { Ok = okF, Status = fr.ResultPath.ToString(), Reason = fr.ResultReason ?? "", OutputSnap = Capture(fr.Mesh) };
                return CompareReuseVsFresh(rSig, fSig);
            }));

            cases.Add(("Repair_SolidifyCancel_InputUnchanged", () =>
            {
                var m = MakeBox(0, 0, 0, 2, 2, 2, 3);
                var snap = Capture(m);
                var sw = Stopwatch.StartNew();
                var s = new MeshWindingNumberSolidify(m) { GridResolution = 32, CancelF = () => true };
                bool ok = s.Compute();
                string e1 = CheckCancelOutcome(ok, true, sw.Elapsed.TotalSeconds, "cancelled", requireNonEmptyReason: false);
                string e2 = CompareExactInputUnchanged(snap, m, "input");
                return string.Join("; ", new[] { e1, e2 }.Where(x => x != ""));
            }));

            // 7-8: Offset (MeshOffset GridTooLarge limit + MeshMiteredOffset clean cancel & reuse)
            cases.Add(("Offset_MaxStoredNodesLimit_CleanStatus", () =>
            {
                var m = MakeBox(0, 0, 0, 2, 2, 2, 2);
                var snap = Capture(m);
                var off = new MeshOffset(m, 0.2) { CellSize = 0.05, MaxGridNodes = 10, MaxStoredNodes = 5 };
                bool ok = off.Compute();
                string e1 = CheckLimitOutcome(ok, off.Result == null, off.ResultStatus.ToString());
                string e2 = CompareExactInputUnchanged(snap, m, "input");
                return string.Join("; ", new[] { e1, e2 }.Where(x => x != ""));
            }));

            cases.Add(("MiteredOffset_CancelAndReuse_MatchesFresh", () =>
            {
                var m = MakeBox(0, 0, 0, 2, 2, 2, 2);
                var snap = Capture(m);
                using var cts = new CancellationTokenSource();
                cts.Cancel();
                var sw = Stopwatch.StartNew();
                var mo = new MeshMiteredOffset { Mesh = m, Distance = 0.1, Cancellation = cts.Token };
                bool ok1 = mo.Compute();
                string e1 = CheckCancelOutcome(ok1, true, sw.Elapsed.TotalSeconds, $"{mo.Status}:{mo.Error}");
                string e2 = CompareExactInputUnchanged(snap, m, "input");
                mo.Cancellation = CancellationToken.None;
                bool ok2 = mo.Compute();
                var rSig = new RunSignature { Ok = ok2, Status = mo.Status.ToString(), Reason = mo.Error ?? "", OutputSnap = Capture(mo.Result) };
                var fr = new MeshMiteredOffset { Mesh = m, Distance = 0.1 };
                bool okF = fr.Compute();
                var fSig = new RunSignature { Ok = okF, Status = fr.Status.ToString(), Reason = fr.Error ?? "", OutputSnap = Capture(fr.Result) };
                string e3 = CompareReuseVsFresh(rSig, fSig);
                return string.Join("; ", new[] { e1, e2, e3 }.Where(x => x != ""));
            }));

            // 9-10: Remesher (Remesher clean cancel keeps mesh valid + GuardedRemesh low maxRerunTriangles limit)
            cases.Add(("Remesher_PreCancel_InputUnchanged", () =>
            {
                var m = MakeBox(0, 0, 0, 2, 2, 2, 3);
                var snap = Capture(m);
                var rem = new Remesher(m) { Progress = new ProgressCancel(() => true) };
                rem.SetTargetEdgeLength(0.2);
                rem.BasicRemeshPass();
                return CheckMeshIntactAfterCancel(snap, m, allowInPlacePartial: true);
            }));

            cases.Add(("GuardedRemesh_CleanPass_Succeeds", () =>
            {
                var m = MakeBox(0, 0, 0, 2, 2, 2, 3);
                var snap = Capture(m);
                var st = GuardedRemesh.Remesh(m, 0.4, out _, passes: 2);
                var after = Capture(m);
                if (!after.AllFinite || after.BoundaryEdges > 0 || after.SignedVolume <= 0)
                    return $"GuardedRemesh damaged closed box: st={st}, bdry={after.BoundaryEdges}, vol={after.SignedVolume}";
                return "";
            }));

            // 11-12: Reducer (Reducer pre-cancel keeps mesh intact + PartitionedReducer clean reuse)
            cases.Add(("Reducer_PreCancel_MeshIntact", () =>
            {
                var m = MakeBox(0, 0, 0, 2, 2, 2, 4);
                var snap = Capture(m);
                var red = new Reducer(m) { Progress = new ProgressCancel(() => true) };
                red.ReduceToTriangleCount(12);
                return CheckMeshIntactAfterCancel(snap, m, allowInPlacePartial: true);
            }));

            cases.Add(("PartitionedReducer_Reuse_MatchesFresh", () =>
            {
                var m1 = MakeBox(0, 0, 0, 2, 2, 2, 4);
                var m2 = MakeBox(0, 0, 0, 3, 2, 2, 4);
                var snap2 = Capture(m2);
                var pr = new PartitionedReducer { MinTriangles = 100000 };
                _ = pr.Reduce(m1, 1e-4);
                var outR = pr.Reduce(m2, 1e-4);
                var outF = new PartitionedReducer { MinTriangles = 100000 }.Reduce(m2, 1e-4);
                string e1 = CompareExactInputUnchanged(snap2, m2, "input2");
                string e2 = CompareReuseVsFresh(
                    new RunSignature { Ok = true, OutputSnap = Capture(outR) },
                    new RunSignature { Ok = true, OutputSnap = Capture(outF) });
                return string.Join("; ", new[] { e1, e2 }.Where(x => x != ""));
            }));

            // 13-14: Hole filling (LiepaHoleFill MaxLoopVertices limit + BiharmonicHoleFill MaxFillTriangles limit)
            cases.Add(("HoleFill_LiepaMaxLoopVertices_CleanRefusal", () =>
            {
                var m = MakeBoxWithHole(2.0, 3);
                var snap = Capture(m);
                var loops = new MeshBoundaryLoops(m);
                var fill = new LiepaHoleFill(m, loops[0]) { MaxLoopVertices = 3 };
                bool ok = fill.Apply();
                string e1 = CheckLimitOutcome(ok, true, fill.FailureReason);
                string e2 = CompareExactInputUnchanged(snap, m, "input");
                return string.Join("; ", new[] { e1, e2 }.Where(x => x != ""));
            }));

            cases.Add(("HoleFill_BiharmonicMaxFillTris_CleanRefusal", () =>
            {
                var m = MakeBoxWithHole(2.0, 3);
                var snap = Capture(m);
                var loops = new MeshBoundaryLoops(m);
                var fill = new BiharmonicHoleFill(m, loops[0]) { MaxFillTriangles = 1 };
                bool ok = fill.Apply();
                string e1 = CheckLimitOutcome(ok, true, fill.FailureReason);
                string e2 = CompareExactInputUnchanged(snap, m, "input");
                return string.Join("; ", new[] { e1, e2 }.Where(x => x != ""));
            }));

            // 15-16: Tets (MeshTetrahedralization clean cancel + VolumetricMeshUntangler clean reuse)
            cases.Add(("Tets_PreCancel_InputUnchanged", () =>
            {
                var m = MakeBox(0, 0, 0, 2, 2, 2, 2);
                var snap = Capture(m);
                var sw = Stopwatch.StartNew();
                var tet = new MeshTetrahedralization(m) { RelativeAlpha = 5, RelativeOffset = 50, CancelF = () => true };
                bool ok = tet.Compute();
                string e1 = CheckCancelOutcome(ok, true, sw.Elapsed.TotalSeconds, tet.Status.ToString());
                string e2 = CompareExactInputUnchanged(snap, m, "input");
                return string.Join("; ", new[] { e1, e2 }.Where(x => x != ""));
            }));

            cases.Add(("Tets_MaxSteinerPointsLimit_CleanStatus", () =>
            {
                var m = MakeBox(0, 0, 0, 2, 2, 2, 2);
                var snap = Capture(m);
                var tet = new MeshTetrahedralization(m) { RelativeAlpha = 8, RelativeOffset = 80, MaxSteinerPoints = 1, Improve = false };
                bool ok = tet.Compute();
                // Either succeeded cleanly within 1 steiner point or cleanly reported PointLimitReached/status
                string e1 = !ok ? CheckLimitOutcome(false, true, tet.Status.ToString()) : "";
                string e2 = CompareExactInputUnchanged(snap, m, "input");
                return string.Join("; ", new[] { e1, e2 }.Where(x => x != ""));
            }));

            // 17-18: Geodesics (PolyhedralGeodesicDistance MaxWindows limit + MeshGeodesicPath MaxIterations limit)
            cases.Add(("Geodesic_PolyhedralMaxWindows_AndReuse", () =>
            {
                var m = MakeBox(0, 0, 0, 2, 2, 2, 4);
                var snap = Capture(m);
                var geo = new PolyhedralGeodesicDistance(m) { MaxWindows = 5, SecondAttempt = false };
                var st1 = geo.Compute(new[] { 0 });
                string e1 = CheckLimitOutcome(st1 == PolyhedralGeodesicStatus.Ok, st1 == PolyhedralGeodesicStatus.WindowLimit, st1.ToString());
                geo.MaxWindows = 0;
                var st2 = geo.Compute(new[] { 0 });
                var fr = new PolyhedralGeodesicDistance(m) { SecondAttempt = false };
                var stF = fr.Compute(new[] { 0 });
                string e2 = CompareExactInputUnchanged(snap, m, "input");
                string e3 = CompareReuseVsFresh(
                    new RunSignature { Ok = st2 == PolyhedralGeodesicStatus.Ok, Status = st2.ToString(), ScalarMetric = geo.Distance.Sum() },
                    new RunSignature { Ok = stF == PolyhedralGeodesicStatus.Ok, Status = stF.ToString(), ScalarMetric = fr.Distance.Sum() });
                return string.Join("; ", new[] { e1, e2, e3 }.Where(x => x != ""));
            }));

            cases.Add(("Geodesic_PathMaxIterations_CleanStatus", () =>
            {
                var m = MakeBox(0, 0, 0, 2, 2, 2, 3);
                var snap = Capture(m);
                var gp = new MeshGeodesicPath(m) { MaxIterations = 1 };
                var st = gp.Compute(0, m.VertexCount - 1);
                string e1 = (st != GeodesicPathStatus.Success && st != GeodesicPathStatus.NotConverged) ? $"unexpected status {st}" : "";
                string e2 = CompareExactInputUnchanged(snap, m, "input");
                return string.Join("; ", new[] { e1, e2 }.Where(x => x != ""));
            }));

            // 19-20: Convex decomposition (clean cancel & reuse) + AlphaWrap (clean cancel & PointLimitReached)
            cases.Add(("ConvexDecomp_CancelAndReuse_MatchesFresh", () =>
            {
                var m = MakeLShape(1.0, 2);
                var snap = Capture(m);
                var sw = Stopwatch.StartNew();
                var cd = new MeshConvexDecomposition(m) { CancelF = () => true };
                bool ok1 = cd.Compute();
                string e1 = CheckCancelOutcome(ok1, true, sw.Elapsed.TotalSeconds, $"{cd.Status}:{cd.Error}");
                string e2 = CompareExactInputUnchanged(snap, m, "input");
                cd.CancelF = () => false;
                bool ok2 = cd.Compute();
                var fr = new MeshConvexDecomposition(m);
                bool okF = fr.Compute();
                string e3 = CompareReuseVsFresh(
                    new RunSignature { Ok = ok2, Status = cd.Status.ToString(), Reason = cd.Error ?? "", ScalarMetric = cd.TotalHullVolume, ExtraHash = (ulong)cd.Pieces.Count },
                    new RunSignature { Ok = okF, Status = fr.Status.ToString(), Reason = fr.Error ?? "", ScalarMetric = fr.TotalHullVolume, ExtraHash = (ulong)fr.Pieces.Count });
                return string.Join("; ", new[] { e1, e2, e3 }.Where(x => x != ""));
            }));

            cases.Add(("AlphaWrap_MaxSteinerPointsLimit_CleanStatus", () =>
            {
                var m = MakeBox(0, 0, 0, 2, 2, 2, 2);
                var snap = Capture(m);
                var aw = new MeshAlphaWrap(m) { RelativeAlpha = 10, RelativeOffset = 100, MaxSteinerPoints = 2 };
                bool ok = aw.Compute();
                string e1 = CheckLimitOutcome(ok, aw.Status == MeshAlphaWrap.WrapStatus.PointLimitReached, aw.Status.ToString());
                string e2 = CompareExactInputUnchanged(snap, m, "input");
                return string.Join("; ", new[] { e1, e2 }.Where(x => x != ""));
            }));

            Assert.Equal(20, cases.Count);
            int falseAlarms = 0;
            for (int i = 0; i < cases.Count; ++i)
            {
                string err = cases[i].Check();
                if (!string.IsNullOrEmpty(err))
                {
                    falseAlarms++;
                    _out.WriteLine($"[Known {i + 1:D2}/20] FALSE ALARM: {cases[i].Label} -> {err}");
                }
                else
                {
                    _out.WriteLine($"[Known {i + 1:D2}/20] PASS: {cases[i].Label}");
                }
            }
            _out.WriteLine($"Wave B Known-Answer Summary: {20 - falseAlarms}/20 passed, {falseAlarms} false alarms.");
            Assert.Equal(0, falseAlarms);
        }

        [Fact]
        public void WaveB_PlantedFaultsProbe()
        {
            // P1 (SMALL: +0.10% volume drift on reused run in mesh_ops/ExactMeshBoolean.cs)
            {
                var a = MakeBox(0, 0, 0, 2, 2, 2, 2);
                var b = MakeBox(1, 0.5, 0.5, 3, 2.5, 2.5, 2);
                var op = new ExactMeshBoolean(a, b, ExactMeshBoolean.Operations.Union);
                Assert.True(op.Compute());
                Assert.True(op.Compute());
                var rSnap = Capture(op.Result);
                var fr = new ExactMeshBoolean(a, b, ExactMeshBoolean.Operations.Union);
                Assert.True(fr.Compute());
                var fSnap = Capture(fr.Result);
                string err = CompareReuseVsFresh(
                    new RunSignature { Ok = true, Status = op.Status.ToString(), Reason = op.Error ?? "", OutputSnap = rSnap },
                    new RunSignature { Ok = true, Status = fr.Status.ToString(), Reason = fr.Error ?? "", OutputSnap = fSnap },
                    relVolTol: 0.0005);
                _out.WriteLine($"P1_SmallVolReuse | hash={rSnap.GeometryHash:X16} | {(err == "" ? "PASS" : "CAUGHT: " + err)}");
                Assert.Equal("", err);
            }

            // P2 (SMALL: 1 single missing triangle on output / input corruption in mesh_ops/MeshAlphaWrap.cs)
            {
                var m = MakeBox(0, 0, 0, 2, 2, 2, 2);
                var sIn = Capture(m);
                var aw = new MeshAlphaWrap(m) { RelativeAlpha = 5, RelativeOffset = 50, CancelF = () => true };
                bool ok = aw.Compute();
                string err = CompareExactInputUnchanged(sIn, m, "input");
                var sAfter = Capture(m);
                _out.WriteLine($"P2_OneMissingTri | hash={sAfter.GeometryHash:X16} | {(err == "" ? "PASS" : "CAUGHT: " + err)}");
                Assert.Equal("", err);
            }

            // P3 (Cancel ignored -> reported complete in mesh_ops/MeshMiteredOffset.cs)
            {
                var m = MakeBox(0, 0, 0, 2, 2, 2, 2);
                using var cts = new CancellationTokenSource();
                cts.Cancel();
                var sw = Stopwatch.StartNew();
                var mo = new MeshMiteredOffset { Mesh = m, Distance = 0.1, Cancellation = cts.Token };
                bool ok = mo.Compute();
                ulong hash = HashStrings(ok.ToString(), mo.Status.ToString(), mo.Error ?? "");
                string err = CheckCancelOutcome(ok, true, sw.Elapsed.TotalSeconds, $"{mo.Status}:{mo.Error}");
                _out.WriteLine($"P3_CancelIgnored | hash={hash:X16} | {(err == "" ? "PASS" : "CAUGHT: " + err)}");
                Assert.Equal("", err);
            }

            // P4 (Missing Error reason on budget stop in mesh_ops/MeshConvexDecomposition.cs)
            {
                var m = MakeLShape(1.0, 2);
                var cd = new MeshConvexDecomposition(m) { MaxHulls = 1, ConcavityThreshold = 0.001 };
                bool ok = cd.Compute();
                ulong hash = HashStrings(ok.ToString(), cd.Status.ToString(), cd.Error ?? "");
                string err = CheckLimitOutcome(ok, true, cd.Error ?? "");
                _out.WriteLine($"P4_MissingReason | hash={hash:X16} | {(err == "" ? "PASS" : "CAUGHT: " + err)}");
                Assert.Equal("", err);
            }

            // P5 (Limit bypassed -> partial/unmet fill reported as true in mesh_ops/LiepaHoleFill.cs)
            {
                var m = MakeBoxWithHole(2.0, 3);
                var snap = Capture(m);
                var loops = new MeshBoundaryLoops(m);
                var fill = new LiepaHoleFill(m, loops[0]) { MaxLoopVertices = 3 };
                bool ok = fill.Apply();
                ulong hash = HashStrings(ok.ToString(), fill.FailureReason ?? "", Capture(m).GeometryHash.ToString("X16"));
                string err = CheckLimitOutcome(ok, true, fill.FailureReason ?? "");
                if (err == "") err = CompareExactInputUnchanged(snap, m, "input");
                _out.WriteLine($"P5_LimitBypassed | hash={hash:X16} | {(err == "" ? "PASS" : "CAUGHT: " + err)}");
                Assert.Equal("", err);
            }
        }
    }
}
