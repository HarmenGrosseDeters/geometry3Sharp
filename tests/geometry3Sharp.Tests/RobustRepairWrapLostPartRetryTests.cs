using System;
using System.Linq;
using g3;
using gs;
using Xunit;
using Xunit.Abstractions;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// WrapLostPartRetry (#3019): when the final lost-part check refuses an alpha wrap, the stages run again with alpha and offset x2, then x4. The scene: a unit
    /// sphere with a hole (one open part, the solidify made to fail so that the alpha wrap runs) and a sliver triangle on its rim, below the degenerate area of
    /// the whole scene (the scale disparity that arms the final check). The check is forced through ForceLostPartForTests, the refused wrap is the one whose alpha is below a threshold.
    /// </summary>
    public class RobustRepairWrapLostPartRetryTests : IClassFixture<RobustRepairWrapLostPartRetryTests.Shared>
    {
        /// <summary> the runs that several tests share, made once outside of the tests' own time </summary>
        public sealed class Shared
        {
            public Shared() { var a = DefaultAlpha(); var r = escalatedReference.Value; var f = offRefusedReference.Value; }
        }
        readonly ITestOutputHelper o;
        public RobustRepairWrapLostPartRetryTests(ITestOutputHelper output, Shared shared) { o = output; }

        internal static DMesh3 Scene(double scale = 1, bool unwelded = false, bool reverseBox = false)
        {
            DMesh3 sphere = new Sphere3Generator_NormalizedCube() { Radius = 1, EdgeVertices = 6 }.Generate().MakeDMesh();
            sphere.RemoveTriangle(5, true, false);
            // a sliver triangle on a boundary edge of the hole (below the degenerate area of the scene, 1e-12 D^2) and a second part, a box of half size 0.5
            // at 6 units (the default wrap alpha grows with the scene's diagonal, so the far box halves the wrap time of every test here, #1928): two components with a triangle below the area threshold, which arms the final lost-part check (global_scale_share)
            int e = sphere.BoundaryEdgeIndices().First();
            Index2i ev = sphere.GetEdgeV(e);
            Vector3d a = sphere.GetVertex(ev.a), b = sphere.GetVertex(ev.b);
            Vector3d dir = (b - a).Normalized;
            Vector3d perp = Math.Abs(dir.x) < 0.5 ? dir.Cross(Vector3d.AxisX) : dir.Cross(Vector3d.AxisY);
            int vm = sphere.AppendVertex((a + b) * 0.5 + perp.Normalized * 1e-12);
            Assert.True(sphere.AppendTriangle(ev.b, ev.a, vm) >= 0);
            var g = new TrivialBox3Generator { Box = new Box3d(new Vector3d(6, 0, 0), new Vector3d(0.5, 0.5, 0.5)), NoSharedVertices = unwelded };
            g.Generate();
            DMesh3 box = g.MakeDMesh();
            if (reverseBox)
                box.ReverseOrientation();
            new MeshEditor(sphere).AppendMesh(box);
            if (scale != 1)
                foreach (int v in sphere.VertexIndices()) sphere.SetVertex(v, sphere.GetVertex(v) * scale);
            return sphere;
        }

        internal static MeshRobustRepair Rr(DMesh3 m, bool retry, Func<double, bool> force = null) => new MeshRobustRepair(m) { WrapInput = MeshRobustRepair.InputWraps.None,
            RepairF = x => new DMesh3(x), ExactResolve = false, SolidifyResolution = 1, NoClusterRepair = true, WrapLostPartRetry = retry, ForceLostPartForTests = force };

        static readonly Lazy<(double alpha, double offset)> defaultWrap = new Lazy<(double, double)>(() => {
            var rr = Rr(Scene(), false);
            Assert.True(rr.Apply());
            Assert.True(rr.UsedAlphaWrap);
            return (rr.AlphaWrap.UsedAlpha, rr.AlphaWrap.UsedOffset);
        });
        static double DefaultAlpha() => defaultWrap.Value.alpha;
        static (double alpha, double offset) DefaultWrap() => defaultWrap.Value;

        [Fact]
        public void RefusedAtDefault_PassesAtTwice_ResultIsTheWrapAtTwiceAlpha()
        {
            double a0 = DefaultAlpha();
            var rr = Rr(Scene(), true, alpha => alpha < 1.5 * a0);
            ulong firstHash = 0;
            rr.AfterApplyCoreTestHook = m => firstHash = MeshFingerprint.Short64(m);
            Assert.True(rr.Apply());
            Assert.Equal("", rr.ResultReason);
            Assert.True(rr.UsedAlphaWrap);
            Assert.Equal(2, rr.WrapAlphaEscalation);
            Assert.Equal(2 * a0, rr.AlphaWrap.UsedAlpha);
            Assert.Equal(2 * DefaultWrap().offset, rr.AlphaWrap.UsedOffset);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(rr.Mesh, rr.CheckSelfIntersections));
            Assert.NotEqual(firstHash, MeshFingerprint.Short64(rr.Mesh));      // (the retry's mesh, not the refused one)
        }

        [Fact]
        public void RefusedAtDefaultAndTwice_PassesAtFourTimes()
        {
            double a0 = DefaultAlpha();
            var rr = Rr(Scene(), true, alpha => alpha < 3 * a0);
            Assert.True(rr.Apply());
            Assert.Equal(4, rr.WrapAlphaEscalation);
            Assert.Equal(4 * a0, rr.AlphaWrap.UsedAlpha);
            Assert.Equal(4 * DefaultWrap().offset, rr.AlphaWrap.UsedOffset);
        }

        [Fact]
        public void OptionOff_RefusalStaysARefusal_NoRetry()
        {
            double a0 = DefaultAlpha();
            var rr = Rr(Scene(), false, alpha => alpha < 1.5 * a0);
            Assert.False(rr.Apply());
            Assert.Equal(MeshRobustRepair.LostFarPart, rr.ResultReason);
            Assert.Equal(1, rr.WrapAlphaEscalation);
            Assert.Equal(a0, rr.AlphaWrap.UsedAlpha);
        }

        [Fact]
        public void PassesAtDefault_OptionOnIsBitIdenticalToOff()
        {
            var off = Rr(Scene(), false);
            var on = Rr(Scene(), true);
            Assert.True(off.Apply());
            Assert.True(on.Apply());
            Assert.Equal(1, on.WrapAlphaEscalation);
            Assert.Equal(MeshFingerprint.Short64(off.Mesh), MeshFingerprint.Short64(on.Mesh));
            Assert.Equal(off.AlphaWrap.UsedAlpha, on.AlphaWrap.UsedAlpha);
        }

        static readonly Lazy<MeshRobustRepair> escalatedReference = new Lazy<MeshRobustRepair>(() => {
            double a0 = DefaultAlpha();
            var r = Rr(Scene(), true, alpha => alpha < 1.5 * a0);
            Assert.True(r.Apply());
            return r;
        });

        static readonly Lazy<MeshRobustRepair> offRefusedReference = new Lazy<MeshRobustRepair>(() => {
            double a0 = DefaultAlpha();
            var r = Rr(Scene(), false, alpha => alpha < 1.5 * a0);
            Assert.False(r.Apply());
            return r;
        });

        [Theory]
        [MemberData(nameof(SimilarityNames))]
        public void EscalatedResult_IsInvariantUnderTheSimilarities(string name)
        {
            Similarity s = Similarity.ByName(name);
            double a0 = DefaultAlpha();
            DMesh3 scene = Scene();
            MeshTransforms.PerVertexTransform(scene, s.Apply);
            var rr = Rr(scene, true, alpha => alpha < 1.5 * a0 * s.Scale);
            bool ok = rr.Apply();
            if (s.IsExact) {
                // (powers of two: the same retry, the same mesh bit for bit once mapped back)
                var reference = escalatedReference.Value;
                Assert.True(ok);
                Assert.Equal(reference.WrapAlphaEscalation, rr.WrapAlphaEscalation);
                Assert.Equal(reference.Mesh.TriangleCount, rr.Mesh.TriangleCount);
                Assert.Equal(reference.AlphaWrap.UsedAlpha * s.Scale, rr.AlphaWrap.UsedAlpha);
                var back = new DMesh3(rr.Mesh);
                foreach (int v in back.VertexIndices()) back.SetVertex(v, back.GetVertex(v) / s.Scale);
                Assert.Equal(MeshFingerprint.Short64(reference.Mesh), MeshFingerprint.Short64(back));
            } else {
                // (a translation or rotation moves the 1e-12 sliver that arms the check, and the forced alpha threshold is not exact: the result is judged by its contract)
                Assert.Contains(rr.WrapAlphaEscalation, new[] { 1, 2, 4 });
                if (ok)
                    Assert.Equal("", MeshRobustRepair.NotCleanReason(rr.Mesh, rr.CheckSelfIntersections));
            }
        }

        public static System.Collections.Generic.IEnumerable<object[]> SimilarityNames() => Similarity.Names();

        // every public value member of the instance that is not a timing or a retry-only member
        static string Fields(MeshRobustRepair rr)
        {
            var sb = new System.Text.StringBuilder();
            foreach (var pi in typeof(MeshRobustRepair).GetProperties(System.Reflection.BindingFlags.Instance | System.Reflection.BindingFlags.Public | System.Reflection.BindingFlags.NonPublic).OrderBy(x => x.Name)) {
                if (pi.GetIndexParameters().Length > 0 || pi.GetMethod == null) continue;
                Type t = pi.PropertyType;
                if (!(t.IsPrimitive || t.IsEnum || t == typeof(string))) continue;
                if (pi.Name.Contains("Milli") || pi.Name == "RetryCountedWork") continue;
                sb.Append(pi.Name).Append('=').Append(pi.GetValue(rr)).Append(';');
            }
            return sb.ToString();
        }

        [Fact]
        public void FailedRetries_LeaveEveryOutputAsWithoutTheOption_AlsoOnAnUnweldedInconsistentInput_()
        {
            // (the reference of a retry is the given welded and oriented one: an unwelded box of the other orientation)
            foreach (bool unwelded in new[] { true }) {
                string off = null;
                foreach (bool retry in new[] { false, true }) {
                    var rr = Rr(Scene(1, unwelded, unwelded), retry, a => true);
                    Assert.False(rr.Apply());
                    Assert.Equal(MeshRobustRepair.LostFarPart, rr.ResultReason);
                    Assert.Equal(1, rr.WrapAlphaEscalation);
                    string f = Fields(rr) + MeshFingerprint.Short64(rr.Mesh);
                    if (!retry) off = f; else Assert.Equal(off, f);
                }
            }
        }

        [Fact]
        public void CancelDuringTheRetries_LeavesTheRefusedOutcome()
        {
            double a0 = DefaultAlpha();
            ulong off = 0;
            foreach (bool retry in new[] { false, true }) {
                bool cancelled = false;
                var rr = Rr(Scene(), retry, a => { if (a < 1.5 * a0) { cancelled = true; return true; } return false; });
                rr.CancelF = () => cancelled;
                Assert.False(rr.Apply());
                Assert.Equal(MeshRobustRepair.LostFarPart, rr.ResultReason);
                Assert.True(rr.UsedAlphaWrap);
                Assert.Equal(1, rr.WrapAlphaEscalation);
                ulong h = MeshFingerprint.Short64(rr.Mesh);
                if (!retry) off = h; else Assert.Equal(off, h);
            }
        }

        [Fact]
        public void OneInstance_ToggledAndReused_GivesTheResultOfFreshInstances()
        {
            double a0 = DefaultAlpha();
            var freshOn = escalatedReference.Value;
            var freshOff = offRefusedReference.Value;
            var rr = Rr(Scene(), true, a => a < 1.5 * a0);
            Assert.True(rr.Apply());
            Assert.Equal(2, rr.WrapAlphaEscalation);
            Assert.Equal("", rr.ResultReason);
            Assert.Equal(freshOn.AlphaWrap.UsedAlpha, rr.AlphaWrap.UsedAlpha);
            Assert.Equal(MeshFingerprint.Short64(freshOn.Mesh), MeshFingerprint.Short64(rr.Mesh));
            rr.WrapLostPartRetry = false;
            rr.Mesh = Scene();
            bool offOk = rr.Apply();
            o.WriteLine($"off: ok={offOk} reason={rr.ResultReason} wrap={rr.UsedAlphaWrap} alpha={rr.AlphaWrap?.UsedAlpha} a0={a0} esc={rr.WrapAlphaEscalation}");
            Assert.False(offOk);
            Assert.Equal(1, rr.WrapAlphaEscalation);
            Assert.Equal(MeshRobustRepair.LostFarPart, rr.ResultReason);
            Assert.Equal(freshOff.AlphaWrap.UsedAlpha, rr.AlphaWrap.UsedAlpha);
            Assert.Equal(MeshFingerprint.Short64(freshOff.Mesh), MeshFingerprint.Short64(rr.Mesh));
        }

        [Fact]
        public void NonWrapRefusal_NoRetry()
        {
            // a refusal whose result is not the alpha wrap's (forced only for the wrap): nothing to retry
            var rr = Rr(Scene(), true);
            Assert.True(rr.Apply());
            Assert.Equal(1, rr.WrapAlphaEscalation);
        }

        [Fact]
        public void RetryInstance_StartsAsTheFirstAttemptDid_NoStateOfTheRefusedRun()
        {
            // (state a refused run leaves, as the exact resolve's rejection of a far part does: the retry must not inherit it; and the retry takes its
            // input the way the first attempt took it, so that its reference is the given welded one)
            double a0 = DefaultAlpha();
            MeshRobustRepair rr = null;
            rr = Rr(Scene(1, true, true), true, a => { rr.lostFarRejected = true; return a < 1.5 * a0; });
            rr.RetryRerunStagesForTests = true;       // (the carried retry inherits the first attempt's stage outputs on purpose: lostFarRejected is set by the stages, which it does not run again)
            int hooks = 0;
            rr.RetryInstanceTestHook = c => {
                ++hooks;
                Assert.False(c.lostFarRejected);
                Assert.True(rr.coreInputWasGiven);
                Assert.True(ReferenceEquals(c.givenFor, c.Mesh));
                Assert.False(ReferenceEquals(c.Mesh, rr.Mesh));
            };
            Assert.True(rr.Apply());
            Assert.Equal(1, hooks);
            Assert.Equal(2, rr.WrapAlphaEscalation);
        }

        // every field of the instance that a passed retry takes over (all but the ones that belong to the run as a whole)
        static readonly string[] OwnFields = { "farPartInput", "guardParts", "secondRefused", "PhaseMilliseconds", "phase_timer", "applyCache", "resolves", "readings", "givenFor", "givenStamp", "givenWelded", "LostPartCallsRun", "RetryCountedWork",
            "wrapAlphaScale", "retryPriorWork", "ResultPath", "LostPartCheckSkipped", "coreInput", "lostPartInput", "lostPartCheckedInput", "lostPartCheckedMesh", "lostPartCheckedStamp", "wrapGuardInput", "wrapEntry",
            "ApplyCacheOrientedCopyHits",         // (counted by the cache of the whole run)
            "CancelF" };                          // (a setting: Apply() of the outer instance watches it through a delegate of its own, which the retry gets)
        // what Apply() lets go at its end, so that an instance that is kept holds no copy of the input: the retry ran without Apply(), so it still has them
        static readonly string[] ReleasedFields = { "readCopy", "readCopyOf", "inputSolid", "inputSolidOf", "coreReference", "repairedMesh" };
        static string Differences(MeshRobustRepair a, MeshRobustRepair b)
        {
            var sb = new System.Text.StringBuilder();
            foreach (var f in typeof(MeshRobustRepair).GetFields(System.Reflection.BindingFlags.Instance | System.Reflection.BindingFlags.NonPublic | System.Reflection.BindingFlags.Public)) {
                if (Array.IndexOf(OwnFields, f.Name) >= 0 || f.Name.Contains("BackingField") && Array.IndexOf(OwnFields, f.Name.Substring(1, f.Name.IndexOf('>') - 1)) >= 0)
                    continue;
                if (Array.IndexOf(ReleasedFields, f.Name) >= 0) {
                    if (f.GetValue(a) != null)
                        sb.Append(f.Name).Append("(kept) ");
                    continue;
                }
                if (!Equals(f.GetValue(a), f.GetValue(b)))
                    sb.Append(f.Name).Append(' ');
            }
            return sb.ToString();
        }

        [Fact]
        public void PassedRetry_TheInstanceHoldsEveryOutputOfTheRetryRun_AndRetriesStartFromTheFirstInput()
        {
            // (default pipeline of the exact path is not used here: RepairF edits Mesh in place, as a repair does, so a retry that shares the input mesh would start
            // from the edited one; the hook sees each retry's input before it runs)
            double a0 = DefaultAlpha();
            MeshRobustRepair rr = null;
            rr = Rr(Scene(), true, a => a < 3 * a0);
            rr.RepairF = x => { x.SetVertex(0, x.GetVertex(0) + new Vector3d(1e-6, 0, 0)); return x; };
            rr.MarkLostSurface = false;       // (measured once, on the final result, after the take-over: no output of the retry run)
            var started = new System.Collections.Generic.List<ulong>();
            var kids = new System.Collections.Generic.List<MeshRobustRepair>();
            rr.RetryInstanceTestHook = c => { started.Add(MeshFingerprint.Short64(c.Mesh)); kids.Add(c); Assert.False(ReferenceEquals(c.Mesh, rr.coreInput)); };
            Assert.True(rr.Apply());
            Assert.Equal(4, rr.WrapAlphaEscalation);
            Assert.Equal(2, started.Count);
            Assert.Equal(started[0], started[1]);                       // (M11: a shared input would show the edit of the x2 retry)
            string diff = Differences(rr, kids[1]);
            Assert.True(diff == "", diff);                 // (M13: an incomplete take-over)
            Assert.True(rr.RetryCountedWork > 0);                       // (the refused x2 retry is counted, the kept x4 retry is the result)
        }

        [Fact]
        public void CancelInsideTheRetry_LeavesTheRefusedOutcome_AndNoFurtherRetryStarts()
        {
            double a0 = DefaultAlpha();
            ulong off = 0;
            foreach (bool retry in new[] { false, true }) {
                bool cancelled = false;
                int started = 0;
                var rr = Rr(Scene(), retry, a => a < 1.5 * a0);
                rr.CancelF = () => cancelled;
                rr.RetryInstanceTestHook = c => { ++started; cancelled = true; };
                Assert.False(rr.Apply());
                Assert.Equal(retry ? 1 : 0, started);                   // (M10: the loop checks the cancel before the x4 retry)
                Assert.Equal(MeshRobustRepair.LostFarPart, rr.ResultReason);
                Assert.True(rr.UsedAlphaWrap);
                ulong h = MeshFingerprint.Short64(rr.Mesh);
                if (!retry) off = h; else Assert.Equal(off, h);
            }
        }

        // a closed scene that the exact resolve accepts: sphere, box at 6 units and a tiny closed tetrahedron (a triangle below the degenerate area arms the check)
        static DMesh3 ClosedScene()
        {
            DMesh3 m = new Sphere3Generator_NormalizedCube() { Radius = 1, EdgeVertices = 6 }.Generate().MakeDMesh();
            var g = new TrivialBox3Generator { Box = new Box3d(new Vector3d(6, 0, 0), new Vector3d(0.5, 0.5, 0.5)) };
            g.Generate();
            new MeshEditor(m).AppendMesh(g.MakeDMesh());
            var t = new DMesh3();
            double e = 1e-7;
            int a = t.AppendVertex(new Vector3d(0, 3, 0)), b = t.AppendVertex(new Vector3d(e, 3, 0)), c = t.AppendVertex(new Vector3d(0, 3 + e, 0)), d = t.AppendVertex(new Vector3d(0, 3, e));
            t.AppendTriangle(a, c, b); t.AppendTriangle(a, b, d); t.AppendTriangle(a, d, c); t.AppendTriangle(b, c, d);
            new MeshEditor(m).AppendMesh(t);
            return m;
        }

        [Fact]
        public void RefusalOfAResultThatIsNotAWrap_IsNeverRetried_DefaultPipeline()
        {
            string off = null;
            foreach (bool retry in new[] { false, true }) {
                var rr = new MeshRobustRepair(ClosedScene()) { WrapInput = MeshRobustRepair.InputWraps.None, SolidifyResolution = 1, NoClusterRepair = true, WrapLostPartRetry = retry, ForceLostPartForTests = a => true };
                int started = 0;
                rr.RetryInstanceTestHook = c => ++started;
                Assert.False(rr.Apply());
                Assert.Equal(MeshRobustRepair.LostFarPart, rr.ResultReason);
                Assert.False(rr.UsedAlphaWrap);
                Assert.True(rr.UsedExactResolve);
                Assert.Equal(0, started);                               // (a refusal of an exact result comes from apply_core's own check, never reaching the retry)
                Assert.Equal(0, rr.RetryCountedWork);
                string f = Fields(rr) + MeshFingerprint.Short64(rr.Mesh);
                if (!retry) off = f; else Assert.Equal(off, f);
            }
        }

        [Fact]
        public void EachRetryGetsOnlyTheBudgetThatIsLeft_AfterTheEarlierAttemptsWork()
        {
            double a0 = DefaultAlpha();
            const long budget = 20000000;
            var rr = Rr(Scene(), true, a => a < 3 * a0);
            rr.WrapWorkBudgetForTests = budget;
            var caps = new System.Collections.Generic.List<int>();
            var spent = new System.Collections.Generic.List<long>();
            var kids = new System.Collections.Generic.List<MeshRobustRepair>();
            rr.RetryInstanceTestHook = c => {
                kids.Add(c);
                spent.Add(rr.counted_work() - rr.ClusterCountedWork);                  // (the refused run and the earlier retries)
                caps.Add(c.wrap_point_cap());
            };
            rr.Apply();
            Assert.Equal(2, caps.Count);
            for (int i = 0; i < caps.Count; ++i) {
                Assert.True(spent[i] > 0);
                Assert.Equal((int)((budget - spent[i]) / 18), caps[i]);                 // (not budget / 18: the work already spent is subtracted; the carried solidify is counted once)
            }
            Assert.True(spent[1] > spent[0]);                                           // (the refused x2 retry is charged to the x4 retry)
        }

        [Theory]
        [InlineData(1)]
        [InlineData(4)]
        public void ParallelAndSerialWrap_GiveTheSameEscalatedResult(int threads)
        {
            double a0 = DefaultAlpha();
            var reference = escalatedReference.Value;
            var rr = Rr(Scene(), true, a => a < 1.5 * a0);
            rr.WrapMaxThreads = threads;
            Assert.True(rr.Apply());
            Assert.True(rr.UsedAlphaWrap);
            Assert.Equal(2, rr.WrapAlphaEscalation);
            Assert.Equal(reference.AlphaWrap.UsedAlpha, rr.AlphaWrap.UsedAlpha);
            Assert.Equal(MeshFingerprint.Short64(reference.Mesh), MeshFingerprint.Short64(rr.Mesh));
        }

        [Fact]
        public void OneInstance_ComputedTwice_GivesTheSameEscalatedResult()
        {
            double a0 = DefaultAlpha();
            var reference = escalatedReference.Value;
            var rr = Rr(Scene(), true, a => a < 1.5 * a0);
            Assert.True(rr.Apply());
            ulong firstHash = MeshFingerprint.Short64(rr.Mesh);
            double firstAlpha = rr.AlphaWrap.UsedAlpha;
            Assert.Equal(2, rr.WrapAlphaEscalation);
            Assert.Equal(MeshFingerprint.Short64(reference.Mesh), firstHash);
            rr.Mesh = Scene();
            Assert.True(rr.Apply());
            Assert.True(rr.UsedAlphaWrap);
            Assert.Equal(2, rr.WrapAlphaEscalation);
            Assert.Equal("", rr.ResultReason);
            Assert.Equal(firstAlpha, rr.AlphaWrap.UsedAlpha);
            Assert.Equal(firstHash, MeshFingerprint.Short64(rr.Mesh));
        }

        [Fact]
        public void OptionIsOffByDefault()
        {
            // (mutant A: WrapLostPartRetry default flipped to true)
            Assert.False(new MeshRobustRepair(new DMesh3()).WrapLostPartRetry);
        }

        [Fact]
        public void NoRetryPasses_ExactlyTwoRetriesStart()
        {
            // (mutant D: retry factor list extended beyond {2, 4})
            var rr = Rr(Scene(), true, a => true);
            int started = 0;
            rr.RetryInstanceTestHook = c => ++started;
            Assert.False(rr.Apply());
            Assert.Equal(MeshRobustRepair.LostFarPart, rr.ResultReason);
            Assert.Equal(1, rr.WrapAlphaEscalation);
            Assert.Equal(2, started);
        }

        [Fact]
        public void RetryWhoseStagesFail_IsNotTaken()
        {
            // (mutant F: dropping "again &&" from the retry pass check)
            double a0 = DefaultAlpha();
            var rr = Rr(Scene(), true, a => a < 1.5 * a0);
            var kids = new System.Collections.Generic.List<MeshRobustRepair>();
            rr.RetryInstanceTestHook = c => {
                kids.Add(c);
                if (kids.Count == 1)
                    c.AfterAlphaWrapTestHook = w => w.RemoveTriangle(w.TriangleIndices().First(), false, false);
            };
            Assert.True(rr.Apply());
            Assert.True(rr.UsedAlphaWrap);
            Assert.Equal(4, rr.WrapAlphaEscalation);
            Assert.Equal(2, kids.Count);
            Assert.True(kids[0].UsedAlphaWrap);
            Assert.NotEqual("", kids[0].ResultReason);
            Assert.Equal(4 * a0, rr.AlphaWrap.UsedAlpha);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(rr.Mesh, rr.CheckSelfIntersections));
        }

        [Fact]
        public void RetryEndingOnSolidify_IsNotTaken()
        {
            // (mutant G: dropping "c.UsedAlphaWrap &&" from the retry pass check; a > 0 so ForceLostPartForTests does not also refuse the solidify result, which passes 0)
            double a0 = DefaultAlpha();
            var rr = Rr(Scene(), true, a => a > 0 && a < 1.5 * a0);
            rr.RetryRerunStagesForTests = true;       // (a carried retry runs no solidify: this is the pass check of the rerun path)
            var kids = new System.Collections.Generic.List<MeshRobustRepair>();
            rr.RetryInstanceTestHook = c => {
                kids.Add(c);
                if (kids.Count == 1)
                    c.SolidifyResolution = 32;
            };
            Assert.True(rr.Apply());
            Assert.True(rr.UsedAlphaWrap);
            Assert.Equal(4, rr.WrapAlphaEscalation);
            Assert.Equal(2, kids.Count);
            Assert.True(kids[0].UsedSolidify);
            Assert.False(kids[0].UsedAlphaWrap);
            Assert.Equal("", kids[0].ResultReason);
            Assert.Equal(4 * a0, rr.AlphaWrap.UsedAlpha);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(rr.Mesh, rr.CheckSelfIntersections));
        }

        // the retries carry the alpha-independent stages over (#3104): the result of a carried retry is that of a retry that runs every stage again
        [Theory]
        [InlineData(1.5, false)]
        [InlineData(3.0, false)]
        [InlineData(1.5, true)]
        public void CarriedRetry_GivesTheResultOfARetryThatRunsEveryStageAgain(double refuseBelowTimes, bool unweldedInconsistent)
        {
            double a0 = DefaultAlpha();
            var carried = Rr(Scene(1, unweldedInconsistent, unweldedInconsistent), true, a => a < refuseBelowTimes * a0);
            var rerun = Rr(Scene(1, unweldedInconsistent, unweldedInconsistent), true, a => a < refuseBelowTimes * a0);
            rerun.RetryRerunStagesForTests = true;
            Assert.True(carried.Apply());
            Assert.True(rerun.Apply());
            Assert.True(carried.WrapAlphaEscalation >= 2);
            Assert.Equal(rerun.WrapAlphaEscalation, carried.WrapAlphaEscalation);
            Assert.Equal(MeshFingerprint.Short64(rerun.Mesh), MeshFingerprint.Short64(carried.Mesh));
            Assert.Equal(rerun.AlphaWrap.UsedAlpha, carried.AlphaWrap.UsedAlpha);
            Assert.Equal(rerun.AlphaWrap.UsedOffset, carried.AlphaWrap.UsedOffset);
            Assert.Equal(rerun.ResultReason, carried.ResultReason);
            Assert.Equal(rerun.ResultPath, carried.ResultPath);
            Assert.Equal(rerun.UsedInput, carried.UsedInput);
            Assert.Equal(rerun.SolidifyReason, carried.SolidifyReason);
            Assert.Equal(rerun.ExactResolveReason, carried.ExactResolveReason);
            Assert.Equal(rerun.FallbackReason, carried.FallbackReason);
            Assert.Equal(rerun.AlphaWrapTriangles, carried.AlphaWrapTriangles);
            Assert.Equal(rerun.AlphaWrapSimplified, carried.AlphaWrapSimplified);
            Assert.Equal(rerun.WrapFilledLoops, carried.WrapFilledLoops);
            // (the counted work is that of the work done: the carried retries do not count the solidify again, so it is less by its nodes per retry that ran)
            long nodes = carried.Solidify.WindingNodes;
            Assert.True(nodes > 0);
            int retriesRun = carried.WrapAlphaEscalation == 2 ? 1 : 2;
            Assert.Equal((retriesRun - 1) * nodes, rerun.counted_work() - carried.counted_work());
        }

        [Fact]
        public void CarriedRetry_DoesNotRunTheStagesBeforeTheWrapAgain()
        {
            // (RepairF is the repair stage: for the first attempt, and again for each retry that reruns the stages. The first attempt runs it twice: the scene has two
            // parts and no exact result, so the stages run with the limits of the part and then with those of the scene, #3248. The retries stay with the latter)
            double a0 = DefaultAlpha();
            int carriedCalls = 0, rerunCalls = 0;
            var carried = Rr(Scene(), true, a => a < 3 * a0);
            carried.RepairF = x => { ++carriedCalls; return new DMesh3(x); };
            var rerun = Rr(Scene(), true, a => a < 3 * a0);
            rerun.RepairF = x => { ++rerunCalls; return new DMesh3(x); };
            rerun.RetryRerunStagesForTests = true;
            Assert.True(carried.Apply());
            Assert.True(rerun.Apply());
            Assert.Equal(4, carried.WrapAlphaEscalation);
            Assert.Equal(2, carriedCalls);
            Assert.Equal(4, rerunCalls);
            Assert.True(carried.PhaseMilliseconds.ContainsKey("retry4_wrap"));
            Assert.False(carried.PhaseMilliseconds.Keys.Any(k => k.StartsWith("retry4_solidify") || k == "retry4_repair"));
            Assert.True(rerun.PhaseMilliseconds.Keys.Any(k => k.StartsWith("retry4_solidify")));
        }

        [Fact]
        public void CarriedRetries_LeaveTheSharedStageMeshesUntouched()
        {
            double a0 = DefaultAlpha();
            var rr = Rr(Scene(), true, a => a < 3 * a0);
            var seen = new System.Collections.Generic.List<ulong[]>();
            var field = typeof(MeshRobustRepair).GetField("wrapEntry", System.Reflection.BindingFlags.Instance | System.Reflection.BindingFlags.NonPublic);
            rr.RetryInstanceTestHook = c => {
                object e = field.GetValue(rr);
                var t = e.GetType();
                seen.Add(new[] { "Input", "SolidifyFrom", "Reference" }.Select(n => MeshFingerprint.Short64((DMesh3)t.GetField(n).GetValue(e))).ToArray());
            };
            Assert.True(rr.Apply());
            Assert.Equal(4, rr.WrapAlphaEscalation);
            Assert.Equal(2, seen.Count);
            Assert.Equal(seen[0], seen[1]);       // (the refused x2 retry did not change what the x4 retry starts from)
            Assert.Null(field.GetValue(rr));      // (released after the run)
        }

        [Fact]
        public void CarriedRetry_StartsWithFreshWrapOutputs_EvenWhereTheFirstAttemptLeftOthers()
        {
            // (every output of the wrap stage that the first attempt may have set is a sentinel when the retry starts, so a reset dropped from carried_instance shows)
            double a0 = DefaultAlpha();
            MeshRobustRepair rr = null;
            bool armed = true;
            rr = Rr(Scene(), true, a => {
                if (armed) {
                    rr.AlphaWrapQualityImproved = true; rr.AlphaWrapSharpFeaturesApplied = true; rr.AlphaWrapSimplified = true; rr.AlphaWrapTarget = 7; rr.AlphaWrapTargetReached = 7;
                    rr.AlphaWrapTargetLimit = "sentinel"; rr.WrapFilledLoops = 5; rr.WrapFillCandidateLoops = 5; rr.AlphaWrapTriangles = 9; rr.AlphaWrapCoarsening = 3;
                    rr.WrapReason = "sentinel"; rr.AlphaWrapMinAngleDegrees = 1; rr.AlphaWrapMaxAngleDegrees = 2; rr.AlphaWrapShareAbove170 = 3;
                    armed = false;
                }
                return a < 1.5 * a0;
            });
            var rerun = Rr(Scene(), true, a => a < 1.5 * a0);
            rerun.RetryRerunStagesForTests = true;
            int hooks = 0;
            rr.RetryInstanceTestHook = c => {
                ++hooks;
                Assert.False(c.AlphaWrapQualityImproved);
                Assert.False(c.AlphaWrapSharpFeaturesApplied);
                Assert.False(c.AlphaWrapSimplified);
                Assert.Equal(0, c.AlphaWrapTarget);
                Assert.Equal(0, c.AlphaWrapTargetReached);
                Assert.Equal("", c.AlphaWrapTargetLimit);
                Assert.Equal(0, c.WrapFilledLoops);
                Assert.Equal(0, c.WrapFillCandidateLoops);
                Assert.Equal(0, c.AlphaWrapTriangles);
                Assert.Equal(1.0, c.AlphaWrapCoarsening);
                Assert.Equal("", c.WrapReason);
                Assert.True(double.IsNaN(c.AlphaWrapMinAngleDegrees) && double.IsNaN(c.AlphaWrapMaxAngleDegrees) && double.IsNaN(c.AlphaWrapShareAbove170));
            };
            Assert.True(rr.Apply());
            Assert.True(rerun.Apply());
            Assert.Equal(1, hooks);
            Assert.Equal(rerun.AlphaWrapQualityImproved, rr.AlphaWrapQualityImproved);
            Assert.Equal(rerun.AlphaWrapSimplified, rr.AlphaWrapSimplified);
            Assert.Equal(rerun.AlphaWrapTriangles, rr.AlphaWrapTriangles);
            Assert.Equal(rerun.WrapFilledLoops, rr.WrapFilledLoops);
        }

        [Fact]
        public void CarriedRetry_RunsThePerPartGuardWithTheFirstAttemptsParts()
        {
            // (a carried call that passes no parts skips the guard: one run fewer than a rerun)
            double a0 = DefaultAlpha();
            var carried = Rr(Scene(), true, a => a < 3 * a0);
            var rerun = Rr(Scene(), true, a => a < 3 * a0);
            rerun.RetryRerunStagesForTests = true;
            Assert.True(carried.Apply());
            Assert.True(rerun.Apply());
            Assert.True(rerun.SolidifyGuardRunsForTests >= 2);      // (the scene arms the guard: the first attempt and the passed retry)
            Assert.Equal(rerun.SolidifyGuardRunsForTests, carried.SolidifyGuardRunsForTests);
        }

        [Fact]
        public void CarriedRetry_CancelledAfterItsWrap_IsNotTakenAndNoFurtherRetryStarts()
        {
            // (the x2 wrap would pass the final check; the cancel arrives after the wrap stage decided, and only the pass check reads it)
            double a0 = DefaultAlpha();
            bool cancelled = false;
            int started = 0;
            var rr = Rr(Scene(), true, a => a < 1.5 * a0);
            rr.CancelF = () => cancelled;
            rr.RetryInstanceTestHook = c => { ++started; c.AfterAlphaWrapTestHook = w => cancelled = true; };
            Assert.False(rr.Apply());
            Assert.Equal(1, started);
            Assert.Equal(MeshRobustRepair.LostFarPart, rr.ResultReason);
            Assert.Equal(1, rr.WrapAlphaEscalation);
        }
    }
}
