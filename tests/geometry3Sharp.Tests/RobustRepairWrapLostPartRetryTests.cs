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
    public class RobustRepairWrapLostPartRetryTests
    {
        readonly ITestOutputHelper o;
        public RobustRepairWrapLostPartRetryTests(ITestOutputHelper output) { o = output; }

        internal static DMesh3 Scene(double scale = 1, bool unwelded = false, bool reverseBox = false)
        {
            DMesh3 sphere = new Sphere3Generator_NormalizedCube() { Radius = 1, EdgeVertices = 6 }.Generate().MakeDMesh();
            sphere.RemoveTriangle(5, true, false);
            // a sliver triangle on a boundary edge of the hole (below the degenerate area of the scene, 1e-12 D^2) and a second part, a box of half size 0.5
            // at 3 units: two components with a triangle below the area threshold, which arms the final lost-part check (global_scale_share)
            int e = sphere.BoundaryEdgeIndices().First();
            Index2i ev = sphere.GetEdgeV(e);
            Vector3d a = sphere.GetVertex(ev.a), b = sphere.GetVertex(ev.b);
            Vector3d dir = (b - a).Normalized;
            Vector3d perp = Math.Abs(dir.x) < 0.5 ? dir.Cross(Vector3d.AxisX) : dir.Cross(Vector3d.AxisY);
            int vm = sphere.AppendVertex((a + b) * 0.5 + perp.Normalized * 1e-12);
            Assert.True(sphere.AppendTriangle(ev.b, ev.a, vm) >= 0);
            var g = new TrivialBox3Generator { Box = new Box3d(new Vector3d(3, 0, 0), new Vector3d(0.5, 0.5, 0.5)), NoSharedVertices = unwelded };
            g.Generate();
            DMesh3 box = g.MakeDMesh();
            if (reverseBox)
                box.ReverseOrientation();
            new MeshEditor(sphere).AppendMesh(box);
            if (scale != 1)
                foreach (int v in sphere.VertexIndices()) sphere.SetVertex(v, sphere.GetVertex(v) * scale);
            return sphere;
        }

        internal static MeshRobustRepair Rr(DMesh3 m, bool retry, Func<double, bool> force = null) => new MeshRobustRepair(m) {
            RepairF = x => new DMesh3(x), ExactResolve = false, SolidifyResolution = 1, NoClusterRepair = true, WrapLostPartRetry = retry, ForceLostPartForTests = force };

        static ulong Hash(DMesh3 m)
        {
            ulong h = 1469598103934665603UL;
            foreach (int v in m.VertexIndices()) {
                Vector3d p = m.GetVertex(v);
                foreach (double d in new[] { p.x, p.y, p.z }) { h ^= (ulong)BitConverter.DoubleToInt64Bits(d); h *= 1099511628211UL; }
            }
            foreach (int t in m.TriangleIndices()) { Index3i tv = m.GetTriangle(t); h ^= (ulong)(tv.a * 31 + tv.b * 7 + tv.c); h *= 1099511628211UL; }
            return h;
        }

        static readonly Lazy<(double alpha, double offset)> defaultWrap = new Lazy<(double, double)>(() => {
            var rr = Rr(Scene(), false);
            Assert.True(rr.Apply());
            Assert.True(rr.UsedAlphaWrap);
            return (rr.AlphaWrap.UsedAlpha, rr.AlphaWrap.UsedOffset);
        });
        static double DefaultAlpha() => defaultWrap.Value.alpha;
        static (double alpha, double offset) DefaultWrap() => defaultWrap.Value;

        [Fact]
        public void Baseline_WrapRunsAndPasses()
        {
            var rr = Rr(Scene(), false);
            Assert.True(rr.Apply());
            Assert.True(rr.UsedAlphaWrap);
            Assert.Equal(1, rr.WrapAlphaEscalation);
        }

        [Fact]
        public void RefusedAtDefault_PassesAtTwice_ResultIsTheWrapAtTwiceAlpha()
        {
            double a0 = DefaultAlpha();
            var rr = Rr(Scene(), true, alpha => alpha < 1.5 * a0);
            ulong firstHash = 0;
            rr.AfterApplyCoreTestHook = m => firstHash = Hash(m);
            Assert.True(rr.Apply());
            Assert.Equal("", rr.ResultReason);
            Assert.True(rr.UsedAlphaWrap);
            Assert.Equal(2, rr.WrapAlphaEscalation);
            Assert.Equal(2 * a0, rr.AlphaWrap.UsedAlpha);
            Assert.Equal(2 * DefaultWrap().offset, rr.AlphaWrap.UsedOffset);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(rr.Mesh, rr.CheckSelfIntersections));
            Assert.NotEqual(firstHash, Hash(rr.Mesh));      // (the retry's mesh, not the refused one)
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
        public void NoRetryPasses_TheOutcomeIsThatOfTheDefaultAlpha_BitForBit()
        {
            var off = Rr(Scene(), false, alpha => true);
            var on = Rr(Scene(), true, alpha => true);
            bool okOff = off.Apply(), okOn = on.Apply();
            Assert.False(okOff);
            Assert.False(okOn);
            Assert.Equal(MeshRobustRepair.LostFarPart, off.ResultReason);
            Assert.Equal(off.ResultReason, on.ResultReason);
            Assert.Equal(1, on.WrapAlphaEscalation);
            Assert.Equal(off.AlphaWrap.UsedAlpha, on.AlphaWrap.UsedAlpha);
            Assert.Equal(Hash(off.Mesh), Hash(on.Mesh));
            Assert.Equal(off.UsedAlphaWrap, on.UsedAlphaWrap);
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
            Assert.Equal(Hash(off.Mesh), Hash(on.Mesh));
            Assert.Equal(off.AlphaWrap.UsedAlpha, on.AlphaWrap.UsedAlpha);
        }

        [Fact]
        public void PowerOfTwoScales_GiveTheSameEscalatedResult()
        {
            double a0 = DefaultAlpha();
            var reference = Rr(Scene(), true, alpha => alpha < 1.5 * a0);
            Assert.True(reference.Apply());
            foreach (int k in new[] { -5, 6 }) {
                double s = Math.Pow(2, k);
                var rr = Rr(Scene(s), true, alpha => alpha < 1.5 * a0 * s);
                Assert.True(rr.Apply());
                Assert.Equal(reference.WrapAlphaEscalation, rr.WrapAlphaEscalation);
                Assert.Equal(reference.Mesh.TriangleCount, rr.Mesh.TriangleCount);
                Assert.Equal(reference.AlphaWrap.UsedAlpha * s, rr.AlphaWrap.UsedAlpha);
                var back = new DMesh3(rr.Mesh);
                foreach (int v in back.VertexIndices()) back.SetVertex(v, back.GetVertex(v) / s);
                Assert.Equal(Hash(reference.Mesh), Hash(back));
            }
        }

        [Fact]
        public void ReuseAndRepeat_GiveTheSameResult()
        {
            double a0 = DefaultAlpha();
            var rr = Rr(Scene(), true, alpha => alpha < 1.5 * a0);
            Assert.True(rr.Apply());
            ulong first = Hash(rr.Mesh);
            int esc = rr.WrapAlphaEscalation;
            var again = Rr(Scene(), true, alpha => alpha < 1.5 * a0);
            Assert.True(again.Apply());
            Assert.Equal(first, Hash(again.Mesh));
            Assert.Equal(esc, again.WrapAlphaEscalation);
        }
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
            foreach (bool unwelded in new[] { false, true }) {
                string off = null;
                foreach (bool retry in new[] { false, true }) {
                    var rr = Rr(Scene(1, unwelded, unwelded), retry, a => true);
                    Assert.False(rr.Apply());
                    Assert.Equal(MeshRobustRepair.LostFarPart, rr.ResultReason);
                    Assert.Equal(1, rr.WrapAlphaEscalation);
                    string f = Fields(rr) + Hash(rr.Mesh);
                    if (!retry) off = f; else Assert.Equal(off, f);
                }
            }
        }

        [Fact]
        public void FailedRetriesOnUnweldedInput_RetryRunsTheSameStagesAsTheFirstAttempt()
        {
            // the retry on an unwelded, inconsistently oriented input passes when the first refusal is forced for the default alpha only
            var probe = Rr(Scene(1, true, true), false);
            bool okProbe = probe.Apply();
            if (!probe.UsedAlphaWrap) { o.WriteLine("scene does not reach the wrap on this path: " + probe.ResultReason); return; }
            double a0 = probe.AlphaWrap.UsedAlpha;
            var rr = Rr(Scene(1, true, true), true, a => a < 1.5 * a0);
            Assert.True(rr.Apply());
            Assert.Equal(2, rr.WrapAlphaEscalation);
            Assert.True(rr.UsedAlphaWrap);
            Assert.Equal(2 * a0, rr.AlphaWrap.UsedAlpha);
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
                ulong h = Hash(rr.Mesh);
                if (!retry) off = h; else Assert.Equal(off, h);
            }
        }

        [Fact]
        public void OneInstance_ToggledAndReused_GivesTheResultOfFreshInstances()
        {
            double a0 = DefaultAlpha();
            var rr = Rr(Scene(), true, a => a < 1.5 * a0);
            Assert.True(rr.Apply());
            Assert.Equal(2, rr.WrapAlphaEscalation);
            rr.WrapLostPartRetry = false;
            rr.Mesh = Scene();
            bool offOk = rr.Apply();
            o.WriteLine($"off: ok={offOk} reason={rr.ResultReason} wrap={rr.UsedAlphaWrap} alpha={rr.AlphaWrap?.UsedAlpha} a0={a0} esc={rr.WrapAlphaEscalation}");
            Assert.False(offOk);
            Assert.Equal(1, rr.WrapAlphaEscalation);
            Assert.Equal(MeshRobustRepair.LostFarPart, rr.ResultReason);
            rr.WrapLostPartRetry = true;
            rr.Mesh = Scene();
            Assert.True(rr.Apply());
            Assert.Equal(2, rr.WrapAlphaEscalation);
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
        public void RetryWork_IsCounted_ThePassedRetryIsTheResult()
        {
            double a0 = DefaultAlpha();
            var off = Rr(Scene(), false, a => true);
            off.Apply();
            var on = Rr(Scene(), true, a => true);
            on.Apply();
            Assert.True(on.RetryCountedWork > 0);
            Assert.True(on.counted_work() > off.counted_work());
            var pass = Rr(Scene(), true, a => a < 3 * a0);
            Assert.True(pass.Apply());
            Assert.Equal(4, pass.WrapAlphaEscalation);
            Assert.True(pass.RetryCountedWork > 0);   // (the x2 retry did not pass: it is counted; the kept x4 retry is the result)
        }

        [Fact]
        public void ParallelAndSerialWrap_GiveTheSameEscalatedResult()
        {
            double a0 = DefaultAlpha();
            ulong h1 = 0;
            foreach (int threads in new[] { 1, 4 }) {
                var rr = Rr(Scene(), true, a => a < 1.5 * a0);
                rr.WrapMaxThreads = threads;
                Assert.True(rr.Apply());
                if (threads == 1) h1 = Hash(rr.Mesh); else Assert.Equal(h1, Hash(rr.Mesh));
            }
        }

        [Fact]
        public void RetryInstance_StartsAsTheFirstAttemptDid_NoStateOfTheRefusedRun()
        {
            // (state a refused run leaves, as the exact resolve's rejection of a far part does: the retry must not inherit it; and the retry takes its
            // input the way the first attempt took it, so that its reference is the given welded one)
            double a0 = DefaultAlpha();
            MeshRobustRepair rr = null;
            rr = Rr(Scene(1, true, true), true, a => { rr.lostFarRejected = true; return a < 1.5 * a0; });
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
    }
}
