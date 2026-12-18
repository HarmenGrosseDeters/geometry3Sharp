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

        internal static DMesh3 Scene(double scale = 1)
        {
            DMesh3 sphere = new Sphere3Generator_NormalizedCube() { Radius = 1, EdgeVertices = 12 }.Generate().MakeDMesh();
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
            var g = new TrivialBox3Generator { Box = new Box3d(new Vector3d(3, 0, 0), new Vector3d(0.5, 0.5, 0.5)), NoSharedVertices = false };
            g.Generate();
            new MeshEditor(sphere).AppendMesh(g.MakeDMesh());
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

        static double DefaultAlpha(double scale = 1) => DefaultWrap(scale).alpha;
        static (double alpha, double offset) DefaultWrap(double scale = 1)
        {
            var rr = Rr(Scene(scale), false);
            Assert.True(rr.Apply());
            Assert.True(rr.UsedAlphaWrap);
            return (rr.AlphaWrap.UsedAlpha, rr.AlphaWrap.UsedOffset);
        }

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
            Assert.True(rr.Apply());
            Assert.Equal("", rr.ResultReason);
            Assert.True(rr.UsedAlphaWrap);
            Assert.Equal(2, rr.WrapAlphaEscalation);
            Assert.Equal(2 * a0, rr.AlphaWrap.UsedAlpha);
            Assert.Equal(2 * DefaultWrap().offset, rr.AlphaWrap.UsedOffset);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(rr.Mesh, rr.CheckSelfIntersections));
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
            foreach (int k in new[] { -6, -3, 4, 9 }) {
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
    }
}
