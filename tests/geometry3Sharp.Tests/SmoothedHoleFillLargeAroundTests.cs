using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    // #4081: a fine fill with KeepSurroundings = false beside triangles that are far larger than the asked length. The surroundings were remeshed first, for up to
    // minutes (1.7 million triangles where 250,000 are enough), and that fill was then nearly always thrown away for the one inside the hole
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

        static void AssertSameBits(DMesh3 a, DMesh3 b)
        {
            Assert.Equal(a.TriangleIndices().Select(t => (t, a.GetTriangle(t))), b.TriangleIndices().Select(t => (t, b.GetTriangle(t))));
            Assert.Equal(a.VertexIndices().Select(v => (v, a.GetVertex(v))), b.VertexIndices().Select(v => (v, b.GetVertex(v))));
        }

        // the same triangles in the same places, whatever their ids: the hole was filled for a moment before, so free ids are used in another order
        static void AssertSameSurface(DMesh3 a, DMesh3 b)
        {
            Assert.True(a.IsClosed() && b.IsClosed());
            Assert.Equal(Places(a), Places(b));
        }

        static List<string> Places(DMesh3 m) => m.TriangleIndices().Select(t => {
            string[] p = Enumerable.Range(0, 3).Select(j => m.GetTriVertex(t, j)).Select(v => $"{BitConverter.DoubleToInt64Bits(v.x)} {BitConverter.DoubleToInt64Bits(v.y)} {BitConverter.DoubleToInt64Bits(v.z)}").ToArray();
            int first = Enumerable.Range(0, 3).OrderBy(j => p[j], StringComparer.Ordinal).First();
            return $"{p[first]} | {p[(first + 1) % 3]} | {p[(first + 2) % 3]}";
        }).OrderBy(x => x, StringComparer.Ordinal).ToList();

        [Theory]
        [InlineData(16, 8, 2, 0.035)]       // (with the limit as it is)
        [InlineData(14, 7, 2, 0.035)]
        public void AFineFillBesideLargeTriangles_IsTheOneOfTheDefaultSetting(int n, int rings, int open, double length)
        {
            DMesh3 m = Sphere(n, rings, open), inside = new DMesh3(m);
            var f = new SmoothedHoleFill(m, new MeshBoundaryLoops(m)[0]) { TargetEdgeLength = length, KeepSurroundings = false };
            var fi = new SmoothedHoleFill(inside, new MeshBoundaryLoops(inside)[0]) { TargetEdgeLength = length };
            Assert.True(f.Apply() && fi.Apply());
            Assert.Equal("", MeshRobustRepair.NotCleanReason(m));
            Assert.True(f.ConstrainedFallbackUsed && !f.SurroundingsRemeshed && !f.VolumeGuardRetried);
            Assert.False(fi.ConstrainedFallbackUsed);
            AssertSameSurface(inside, m);
            // no remeshing of the surroundings was made and thrown away (before: 3 to 6 times as many triangles)
            Assert.Equal(fi.MostTriangles, f.MostTriangles);
            Assert.Equal(fi.AttemptCount, f.AttemptCount);
            Assert.InRange(f.FillEdgeLength / length, 0.8, 1.1);
        }

        static void AssertMadeAsBefore(SmoothedHoleFill f, SmoothedHoleFill old)
        {
            Assert.Equal(old.Apply(), f.Apply());
            Assert.Equal((old.MostTriangles, old.AttemptCount, old.RemeshWork), (f.MostTriangles, f.AttemptCount, f.RemeshWork));
            Assert.Equal((old.SurroundingsRemeshed, old.ConstrainedFallbackUsed), (f.SurroundingsRemeshed, f.ConstrainedFallbackUsed));
            AssertSameBits(old.Mesh, f.Mesh);
        }

        [Theory]
        [InlineData(0.05, 1e300, false)]    // needs fewer triangles than the limit
        [InlineData(0.1, 100, false)]       // no edge of the surroundings is 8 times as long
        [InlineData(0.05, 1000, true)]      // the default setting
        public void OtherFills_AreMadeAsBefore(double length, double limit, bool keep)
            => AssertMadeAsBefore(Fill(Sphere(), length, limit, keep), Fill(Sphere(), length, double.PositiveInfinity, keep));

        // settings that leave out a step, or change it. (Without the fallback the caller wants no fill inside the hole)
        [Theory]
        [InlineData("fallback")]
        [InlineData("remesh before")]
        [InlineData("remesh after")]
        [InlineData("smooth")]
        [InlineData("no passes")]
        [InlineData("own remesher settings")]
        [InlineData("offset")]
        public void WithOtherSteps_ItIsMadeAsBefore(string with)
        {
            SmoothedHoleFill f = Fill(Sphere(12, 4), 0.06), fo = Fill(Sphere(12, 4), 0.06, double.PositiveInfinity);
            foreach (SmoothedHoleFill x in new[] { f, fo }) {
                if (with == "fallback") x.FallBackToConstrained = false;
                if (with == "remesh before") x.RemeshBeforeSmooth = false;
                if (with == "remesh after") x.RemeshAfterSmooth = false;
                if (with == "smooth") x.EnableLaplacianSmooth = false;
                if (with == "no passes") x.InitialRemeshPasses = 0;
                if (with == "own remesher settings") x.ConfigureRemesherF = (r, first) => { };
                if (with == "offset") { x.OffsetDistance = 0.1; x.OffsetDirection = Vector3d.AxisZ; }
            }
            AssertMadeAsBefore(f, fo);
        }

        // no fill inside the hole is possible: the surroundings are remeshed, as the default setting does then
        [Fact]
        public void WhereNoFillInsideTheHoleIsPossible_TheSurroundingsAreRemeshed()
        {
            SmoothedHoleFill f = Fill(Sphere(12, 6, 1), 0.06), keep = Fill(Sphere(12, 6, 1), 0.06, keep: true);
            f.DeclineConstrainedForTests = keep.DeclineConstrainedForTests = true;
            Assert.True(f.Apply() && keep.Apply());
            Assert.True(f.SurroundingsRemeshed && !f.ConstrainedFallbackUsed);
            Assert.True(f.Mesh.IsClosed());
            AssertSameSurface(keep.Mesh, f.Mesh);
        }

        // and where that is not possible either, because it runs into the box
        [Fact]
        public void WhereNoFillIsPossible_TheMeshIsAsBefore()
        {
            SmoothedHoleFill f = Fill(Sphere(inner: true), 0.05);
            f.DeclineConstrainedForTests = true;
            Assert.False(f.Apply());
            Assert.True(f.FillTriangles.Length == 0 && !f.ConstrainedFallbackUsed && !f.SurroundingsRemeshed);
            DMesh3 was = Sphere(inner: true);
            Assert.Equal(was.TriangleIndices().Select(t => was.GetTriangle(t)), f.Mesh.TriangleIndices().Select(t => f.Mesh.GetTriangle(t)));
            Assert.Equal(was.VertexIndices().Select(v => was.GetVertex(v)), f.Mesh.VertexIndices().Select(v => f.Mesh.GetVertex(v)));
        }

        [Fact]
        public void TheSameInstance_Again()
        {
            DMesh3 m = Sphere(24, 6, 1), start = new DMesh3(m);
            SmoothedHoleFill f = Fill(m, 0.05), other = Fill(new DMesh3(m), 0.05, double.PositiveInfinity);
            Assert.True(f.Apply());
            var first = new DMesh3(m);
            m.Copy(start);
            Assert.True(f.Apply());
            AssertSameBits(first, m);
            Assert.True(f.ConstrainedFallbackUsed);
            // one after it that is not large is made with the surroundings again
            m.Copy(start);
            f.LargeAroundTriangles = double.PositiveInfinity;
            Assert.True(other.Apply() && other.SurroundingsRemeshed);
            AssertMadeAsBefore(f, Fill(new DMesh3(start), 0.05, double.PositiveInfinity));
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
            Assert.True(fa.ConstrainedFallbackUsed && fb.ConstrainedFallbackUsed);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(b));
            if (s.IsExact) {
                Assert.Equal(a.TriangleIndices().Select(t => a.GetTriangle(t)), b.TriangleIndices().Select(t => b.GetTriangle(t)));
                foreach (int v in a.VertexIndices()) Assert.Equal(s.Apply(a.GetVertex(v)), b.GetVertex(v));
            }
        }
    }
}
