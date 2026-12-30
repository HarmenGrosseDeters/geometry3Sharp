using System;
using Xunit;
using g3;
using gs;

namespace geometry3Sharp.Tests
{
    // CoveredSurfaceShare: what an alpha wrap closed over, eg the grooves of a model (a web file of beta check batch 1 came back smooth on 1 % of its surface, without a mark)
    public class MeshRobustRepairCoveredSurfaceTests
    {
        const double Width = 40, Height = 20;

        // a block of 40 x 20 x 20 with a groove across the top, width wide and depth deep, as loose triangles
        static DMesh3 Grooved(double width, double depth)
        {
            var solid = new ExactMeshBoolean(Box(Vector3d.Zero, new Vector3d(Width, Height, Height)), Box(new Vector3d(17, -1, Height - depth), new Vector3d(17 + width, Height + 1, Height + 1)), ExactMeshBoolean.Operations.Difference);
            Assert.True(solid.Compute(), solid.Error);
            // (each triangle in four: a file of less than 64 is wrapped with a larger alpha)
            var fine = new DMesh3();
            foreach (int t in solid.Result.TriangleIndices()) {
                Vector3d a = solid.Result.GetTriVertex(t, 0), b = solid.Result.GetTriVertex(t, 1), c = solid.Result.GetTriVertex(t, 2), ab = 0.5 * (a + b), bc = 0.5 * (b + c), ca = 0.5 * (c + a);
                foreach (var (x, y, z) in new[] { (a, ab, ca), (ab, b, bc), (ca, bc, c), (ab, bc, ca) })
                    fine.AppendTriangle(fine.AppendVertex(x), fine.AppendVertex(y), fine.AppendVertex(z));
            }
            return fine;
        }
        static DMesh3 Box(Vector3d min, Vector3d max) => new DMesh3(new TrivialBox3Generator { Box = new Box3d(0.5 * (min + max), 0.5 * (max - min)), NoSharedVertices = false }.Generate().MakeDMesh(), false, MeshComponents.None);

        // the steps before the wrap give nothing: what is left is the wrap, with an alpha of a 40th of the diagonal (1.2)
        static MeshRobustRepair Wrapped(DMesh3 m, Action<MeshRobustRepair> set = null)
        {
            MeshRobustRepair r = New(m, set);
            Assert.True(r.Apply(), r.ResultReason);
            Assert.Equal(MeshRobustRepair.ResultPaths.AlphaWrap, r.ResultPath);
            return r;
        }
        static MeshRobustRepair New(DMesh3 m, Action<MeshRobustRepair> set)
        {
            var r = new MeshRobustRepair(new DMesh3(m)) { RepairF = x => new DMesh3(), ExactResolve = false, SkipSolidifyForTests = true, WrapRelativeAlpha = 40, WrapRelativeOffset = 400 };
            set?.Invoke(r);
            return r;
        }
        static bool Filled(MeshRobustRepair r) => (r.ResultLosses & MeshRobustRepair.Losses.NarrowSpace) != 0;

        // by hand: the walls and the floor of the groove, without the strip within reach of the top and of the two ends
        static double GrooveShare(DMesh3 m, double width, double depth, double reach) => (2 * (depth - reach) + width) * (Height - 2 * reach) / MeshMeasurements.AreaT(m, m.TriangleIndices());

        [Theory]
        [InlineData(0.5, 8, true)]
        [InlineData(0.5, 3, true)]
        [InlineData(6, 8, false)]         // (the wrap goes down to the floor and rounds the two edges there)
        [InlineData(0.5, 0.6, false)]       // (no deeper than such a rounding)
        [InlineData(0.05, 1.1, false)]     // (a little deeper: some of it counts, less than a thousandth)
        public void AGrooveThatTheWrapClosesOver_HasAMark(double width, double depth, bool marked)
        {
            DMesh3 m = Grooved(width, depth);
            MeshRobustRepair r = Wrapped(m);
            Assert.Equal(marked, Filled(r));
            double reach = r.AlphaWrap.UsedAlpha - r.AlphaWrap.UsedOffset;     // (the wrap lies an offset above the top)
            Assert.InRange(r.CoveredSurfaceShare, marked ? 0.8 * GrooveShare(m, width, depth, reach) : 0, marked ? 1.2 * GrooveShare(m, width, depth, reach) : MeshRobustRepair.SmallLossMarkShare);
        }

        // (what is left between the wrap and the floor is as large as the inaccuracy of the wrap)
        [Fact]
        public void ALittleMoreThanAThousandth_HasAMark()
        {
            MeshRobustRepair r = Wrapped(Grooved(0.05, 1.4));
            Assert.InRange(r.CoveredSurfaceShare, 0.0015, 0.0045);
            Assert.True(Filled(r));
        }

        [Fact]
        public void EveryFrame_ASecondRun_AndOneThread_GiveTheSameShare()
        {
            DMesh3 m = Grooved(0.5, 8);
            MeshRobustRepair r = Wrapped(m, x => x.WrapMaxThreads = 4);
            double share = r.CoveredSurfaceShare;
            Assert.Equal(share, Wrapped(m, x => x.WrapMaxThreads = 1).CoveredSurfaceShare);
            r.Mesh = new DMesh3(m);
            Assert.True(r.Apply());
            Assert.Equal(share, r.CoveredSurfaceShare);
            foreach (Similarity s in Similarity.All()) {
                MeshRobustRepair moved = Wrapped(Invariance.Transformed(m, s));
                Assert.True(Filled(moved));
                if (s.IsExact) Assert.Equal(share, moved.CoveredSurfaceShare);
                else Assert.InRange(moved.CoveredSurfaceShare, 0.9 * share, 1.1 * share);
            }
        }

        [Fact]
        public void WithoutTheMark_OrWithoutAWrap_NothingIsMeasured()
        {
            DMesh3 m = Grooved(0.5, 8);
            MeshRobustRepair r = Wrapped(m);
            r.Mesh = new DMesh3(m);
            r.MarkLostSurface = false;
            Assert.True(r.Apply());
            Assert.True(double.IsNaN(r.CoveredSurfaceShare) && Filled(r) == false);
            // (a wrap that the caller asked for closes gaps on purpose)
            MeshRobustRepair asked = New(m, x => { x.AlphaWrapFallback = false; x.WrapInput = MeshRobustRepair.InputWraps.SurfaceFilesAndFailures; });
            Assert.True(asked.Apply());
            Assert.NotEqual("", asked.InputWrapReason);
            Assert.True(double.IsNaN(asked.CoveredSurfaceShare) && Filled(asked) == false);
            var plain = new MeshRobustRepair(new DMesh3(m));
            Assert.True(plain.Apply());
            Assert.True(double.IsNaN(plain.CoveredSurfaceShare) && Filled(plain) == false);
        }

        // the mark changes nothing else, and a cancel during the measure ends only that
        [Fact]
        public void TheResultIsTheSame_WithoutTheMark_AndAfterALateCancel()
        {
            DMesh3 m = Grooved(0.5, 8);
            MeshRobustRepair marked = Wrapped(m);
            Assert.Equal("", Invariance.Difference(marked.Mesh, Wrapped(m, r => r.MarkLostSurface = false).Mesh));
            MeshRobustRepair stopped = Wrapped(m, r => { r.WrapMaxThreads = 1; r.CancelF = () => Environment.StackTrace.Contains("AlphaWrapLostSurface"); });
            Assert.True(double.IsNaN(stopped.CoveredSurfaceShare) && Filled(stopped) == false);
            Assert.Equal("", Invariance.Difference(marked.Mesh, stopped.Mesh));
        }
    }
}
