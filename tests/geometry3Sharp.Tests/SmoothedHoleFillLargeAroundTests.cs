using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    // #4081: a fine fill with KeepSurroundings = false beside triangles that are far larger than the asked length. The remeshing never settled beside their long
    // edges (up to 1.7 million triangles where 250,000 are enough), and the fill was then thrown away
    public class SmoothedHoleFillLargeAroundTests
    {
        // a sphere of n x rings large triangles without its uppermost 'open' rings. inner: a box of its own just below the hole
        static DMesh3 Sphere(int n = 12, int rings = 8, int open = 2, bool inner = false)
        {
            var m = new DMesh3();
            for (int r = open; r < rings; ++r)
                for (int i = 0; i < n; ++i) {
                    double t = Math.PI * r / rings, a = 2 * Math.PI * (i + 0.5 * (r & 1)) / n;
                    m.AppendVertex(new Vector3d(Math.Sin(t) * Math.Cos(a), Math.Sin(t) * Math.Sin(a), Math.Cos(t)));
                }
            int bottom = m.AppendVertex(new Vector3d(0, 0, -1));
            int Id(int r, int i) => (r - open) * n + i % n;
            for (int r = open; r + 1 < rings; ++r)
                for (int i = 0; i < n; ++i) {
                    int a = Id(r, i), b = Id(r, i + 1), c = Id(r + 1, i), d = Id(r + 1, i + 1);
                    if ((r & 1) == 0) { m.AppendTriangle(a, c, b); m.AppendTriangle(b, c, d); } else { m.AppendTriangle(a, c, d); m.AppendTriangle(a, d, b); }
                }
            for (int i = 0; i < n; ++i) m.AppendTriangle(Id(rings - 1, i), bottom, Id(rings - 1, i + 1));
            if (inner) {
                var g = new GridBox3Generator { Box = new Box3d(new Vector3d(0.1, 0.05, 0.5), new Vector3d(0.3, 0.3, 0.08)), EdgeVertices = 2, NoSharedVertices = false };
                g.Generate();
                new MeshEditor(m).AppendMesh(g.MakeDMesh());
            }
            return m;
        }

        // limit: from how many needed triangles on the fill counts as large
        static SmoothedHoleFill Fill(DMesh3 m, double length, double limit = 1000, bool keep = false)
            => new SmoothedHoleFill(m, Assert.Single(new MeshBoundaryLoops(m))) { TargetEdgeLength = length, KeepSurroundings = keep, LargeAroundTriangles = limit };

        static double Quality(DMesh3 m, int t)
        {
            Vector3d a = m.GetTriVertex(t, 0), b = m.GetTriVertex(t, 1), c = m.GetTriVertex(t, 2);
            return MeshRefinerBase.TriangleQuality(ref a, ref b, ref c);
        }

        static void AssertSameBits(DMesh3 a, DMesh3 b)
        {
            Assert.Equal(a.TriangleIndices().Select(t => (t, a.GetTriangle(t))), b.TriangleIndices().Select(t => (t, b.GetTriangle(t))));
            Assert.Equal(a.VertexIndices().Select(v => (v, a.GetVertex(v))), b.VertexIndices().Select(v => (v, b.GetVertex(v))));
        }

        [Theory]
        [InlineData(16, 8, 2, 0.035)]       // (with the limit as it is)
        [InlineData(14, 7, 2, 0.035)]
        public void AFineFillBesideLargeTriangles_IsMadeWithTheSurroundings(int n, int rings, int open, double length)
        {
            DMesh3 m = Sphere(n, rings, open);
            double around = m.TriangleIndices().Sum(m.GetTriArea);
            var f = new SmoothedHoleFill(m, new MeshBoundaryLoops(m)[0]) { TargetEdgeLength = length, KeepSurroundings = false };
            Assert.True(f.Apply());
            Assert.Equal("", MeshRobustRepair.NotCleanReason(m));
            Assert.True(f.SurroundingsRemeshed);            // (before: thrown away, and a fill that stays inside the hole taken instead)
            Assert.False(f.ConstrainedFallbackUsed || f.VolumeGuardRetried);
            Assert.InRange(f.SurroundingsTrialSize, 1, 2000);
            Assert.InRange(f.FillEdgeLength / length, 0.8, 1.1);
            Assert.All(f.FillTriangles, t => Assert.True(Quality(m, t) > 1e-3));
            Assert.InRange(f.FillTriangles.Sum(m.GetTriArea), 1, 4 * Math.PI);
            Assert.All(f.FillTriangles, t => Assert.InRange(m.GetTriCentroid(t).Length, 0.4, 1.3));
            Assert.InRange(m.TriangleIndices().Sum(m.GetTriArea), around, 4.4 * Math.PI);
        }

        [Theory]
        [InlineData(0.05, 1e300, false)]    // needs fewer triangles than the limit
        [InlineData(0.1, 100, false)]       // no edge of the surroundings is 8 times as long
        [InlineData(0.05, 1000, true)]      // the surroundings stay
        public void OtherFills_AreMadeAsBefore(double length, double limit, bool keep)
        {
            DMesh3 m = Sphere(), old = Sphere();
            SmoothedHoleFill f = Fill(m, length, limit, keep), fo = Fill(old, length, double.PositiveInfinity, keep);
            Assert.True(f.Apply() && fo.Apply());
            Assert.Equal(0, f.SurroundingsTrialSize);
            AssertSameBits(old, m);
        }

        // settings that leave out a step which the trial or the fine fill needs. (Without the fallback nothing would follow where the trial declines a fill)
        [Theory]
        [InlineData("fallback")]
        [InlineData("remesh before")]
        [InlineData("remesh after")]
        [InlineData("smooth")]
        [InlineData("no passes")]
        public void WithoutAStepItNeeds_ItIsMadeAsBefore(string without)
        {
            DMesh3 m = Sphere(12, 4), old = Sphere(12, 4);
            SmoothedHoleFill f = Fill(m, 0.06), fo = Fill(old, 0.06, double.PositiveInfinity);
            foreach (SmoothedHoleFill x in new[] { f, fo }) {
                if (without == "fallback") x.FallBackToConstrained = false;
                if (without == "remesh before") x.RemeshBeforeSmooth = false;
                if (without == "remesh after") x.RemeshAfterSmooth = false;
                if (without == "smooth") x.EnableLaplacianSmooth = false;
                if (without == "no passes") x.InitialRemeshPasses = 0;
            }
            Assert.True(fo.Apply() && f.Apply());
            Assert.Equal(0, f.SurroundingsTrialSize);
            Assert.True(m.IsClosed());
            AssertSameBits(old, m);
        }

        // the last way of the default setting, where no fill inside the hole is sound
        [Fact]
        public void WhereTheFillInsideTheHoleIsDeclined_TheDefaultSettingIsAsBefore()
        {
            DMesh3 m = Sphere(12, 6, 1), old = Sphere(12, 6, 1);
            SmoothedHoleFill f = Fill(m, 0.06, keep: true), fo = Fill(old, 0.06, double.PositiveInfinity, keep: true);
            f.DeclineConstrainedForTests = fo.DeclineConstrainedForTests = true;
            f.VolumeGuard = fo.VolumeGuard = 0;
            Assert.True(fo.Apply() && f.Apply());
            Assert.True(fo.SurroundingsRemeshed);
            AssertSameBits(old, m);
        }

        [Fact]
        public void TheTrial_HasALimit()
        {
            DMesh3 a = Sphere(), b = Sphere();
            SmoothedHoleFill f = Fill(a, 0.05), small = Fill(b, 0.05);
            small.BesideLargeTrial = 100;
            Assert.True(f.Apply() && small.Apply());
            Assert.InRange(small.SurroundingsTrialSize, 1, 0.75 * f.SurroundingsTrialSize);
        }

        [Fact]
        public void WithOwnRemesherSettings_ItIsMadeAsBefore()
        {
            DMesh3 m = Sphere(), old = Sphere();
            SmoothedHoleFill f = Fill(m, 0.05), fo = Fill(old, 0.05, double.PositiveInfinity);
            f.ConfigureRemesherF = fo.ConfigureRemesherF = (r, first) => { };
            Assert.Equal(fo.Apply(), f.Apply());
            Assert.Equal(0, f.SurroundingsTrialSize);
            AssertSameBits(old, m);
        }

        [Fact]
        public void WhereTheCoarseTrialRunsIntoTheMesh_TheFineOneIsNotMade()
        {
            DMesh3 m = Sphere(inner: true), old = Sphere(inner: true);
            SmoothedHoleFill f = Fill(m, 0.05), fo = Fill(old, 0.05, double.PositiveInfinity);
            Assert.True(f.Apply() && fo.Apply());
            Assert.InRange(f.SurroundingsTrialSize, 1, 2000);
            Assert.True(f.ConstrainedFallbackUsed && !f.SurroundingsRemeshed);
            Assert.True(f.MostTriangles < 0.5 * fo.MostTriangles, $"{f.MostTriangles} {fo.MostTriangles}");
            Assert.Equal("", MeshRobustRepair.NotCleanReason(m));
            // the same fill as before
            Assert.Equal(fo.FillTriangles.Length, f.FillTriangles.Length);
        }

        // the smoothing pulled the triangles to needles (here: any that are not nearly regular count as such; only far longer edges give real needles)
        [Theory]
        [InlineData(0.999, 0, 0.25)]        // the coarse trial has them too
        [InlineData(0.8, 0.25, 0.6)]        // only the fine fill has them: it is not remeshed again
        public void WhereTheSmoothingSquashesTheTriangles_TheFillStaysInsideTheHole(double quality, double least, double most)
        {
            DMesh3 m = Sphere(), inside = Sphere();
            SmoothedHoleFill f = Fill(m, 0.05), fi = Fill(inside, 0.05, double.PositiveInfinity);
            f.SquashedQuality = quality;
            Assert.True(f.Apply() && fi.Apply());
            Assert.True(f.ConstrainedFallbackUsed && !f.SurroundingsRemeshed);
            Assert.InRange(f.MostTriangles / (double)fi.MostTriangles, least, most);
            Assert.Equal(fi.FillTriangles.Length, f.FillTriangles.Length);
        }

        // the remeshing settles, so more passes are not made
        [Fact]
        public void MorePasses_ChangeNothing()
        {
            DMesh3 a = Sphere(12, 6), b = Sphere(12, 6);
            SmoothedHoleFill f = Fill(a, 0.06), more = Fill(b, 0.06);
            f.InitialRemeshPasses = 5;
            more.InitialRemeshPasses = 20;
            Assert.True(f.Apply() && more.Apply() && f.SurroundingsRemeshed);
            AssertSameBits(a, b);
        }

        [Fact]
        public void TheSameInstance_Twice()
        {
            DMesh3 m = Sphere(), copy = new DMesh3(m);
            SmoothedHoleFill f = Fill(m, 0.05);
            Assert.True(f.Apply());
            var first = new DMesh3(m);
            m.Copy(copy);
            Assert.True(f.Apply());
            AssertSameBits(first, m);
            Assert.True(f.SurroundingsRemeshed);
        }

        public static IEnumerable<object[]> Frames() => Similarity.Names();

        [Theory]
        [MemberData(nameof(Frames))]
        public void EveryFrame(string name)
        {
            Similarity s = Similarity.ByName(name);
            DMesh3 a = Sphere(12, 6), b = Invariance.Transformed(a, s);
            SmoothedHoleFill fa = Fill(a, 0.06), fb = Fill(b, 0.06 * s.Scale);
            Assert.True(fa.Apply() && fb.Apply());
            Assert.True(fa.SurroundingsRemeshed && fb.SurroundingsRemeshed);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(b));
            if (s.IsExact) {
                Assert.Equal(a.TriangleIndices().Select(t => a.GetTriangle(t)), b.TriangleIndices().Select(t => b.GetTriangle(t)));
                foreach (int v in a.VertexIndices()) Assert.Equal(s.Apply(a.GetVertex(v)), b.GetVertex(v));
            }
        }
    }
}
