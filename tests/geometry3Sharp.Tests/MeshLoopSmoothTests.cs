using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    public class MeshLoopSmoothTests
    {
        static (DMesh3 mesh, EdgeLoop loop) ZigZagCylinder(int slices = 12, double scale = 1.0)
        {
            DMesh3 m = new OpenCylinderGenerator() { BaseRadius = (float)scale, TopRadius = (float)scale, Height = (float)scale, Slices = slices }.Generate().MakeDMesh();
            var loops = new MeshBoundaryLoops(m).Loops;
            EdgeLoop top = loops.OrderByDescending(l => l.Vertices.Average(v => m.GetVertex(v).y)).First();
            // Zig-zag the top loop vertically so smoothing produces a clear geometric change.
            for (int i = 0; i < top.Vertices.Length; ++i) {
                Vector3d p = m.GetVertex(top.Vertices[i]);
                p.y += ((i % 2 == 0) ? 0.2 : -0.2) * scale;
                m.SetVertex(top.Vertices[i], p);
            }
            return (m, top);
        }

        [Fact]
        public void EmptyLoopAndReuseWithLongerLoop_DoNotCrash()
        {
            var (mSmall, lSmall) = ZigZagCylinder(6);
            var emptyLoop = new EdgeLoop(mSmall, Array.Empty<int>(), Array.Empty<int>(), false);
            var smoother = new MeshLoopSmooth(mSmall, emptyLoop) { Alpha = 0.5, Rounds = 5 };
            Assert.NotEqual(ValidationStatus.Ok, smoother.Validate());
            Assert.True(smoother.Smooth());

            // Reuse the same MeshLoopSmooth instance with a longer loop (previously IndexOutOfRangeException).
            var (mBig, lBig) = ZigZagCylinder(16);
            smoother.Mesh = mBig;
            smoother.Loop = lBig;
            Assert.Equal(ValidationStatus.Ok, smoother.Validate());
            Assert.True(smoother.Smooth());
            Assert.True(mBig.CheckValidity(eFailMode: FailMode.ReturnOnly));
            Assert.All(lBig.Vertices, v => Assert.True(mBig.GetVertex(v).IsFinite));
        }

        [Fact]
        public void NonFiniteAlpha_ReturnsFalse_AndNegativeRounds_ClampsToZeroLikeUpstream()
        {
            var (m, loop) = ZigZagCylinder(8);
            Vector3d[] before = loop.Vertices.Select(v => m.GetVertex(v)).ToArray();

            var sNaN = new MeshLoopSmooth(m, loop) { Alpha = double.NaN, Rounds = 5 };
            Assert.False(sNaN.Smooth());
            for (int i = 0; i < loop.Vertices.Length; ++i)
                Assert.Equal(before[i], m.GetVertex(loop.Vertices[i]));

            var sNeg = new MeshLoopSmooth(m, loop) { Alpha = 0.5, Rounds = -1 };
            Assert.True(sNeg.Smooth());
            for (int i = 0; i < loop.Vertices.Length; ++i)
                Assert.Equal(before[i], m.GetVertex(loop.Vertices[i]));
        }

        [Fact]
        public void NonFiniteVertex_DoesNotSpreadNaNToFiniteNeighbors()
        {
            var (m, loop) = ZigZagCylinder(10);
            int badVid = loop.Vertices[0];
            m.SetVertex(badVid, new Vector3d(double.NaN, 0, 0));

            var smoother = new MeshLoopSmooth(m, loop) { Alpha = 0.5, Rounds = 10 };
            Assert.True(smoother.Smooth());

            Assert.True(double.IsNaN(m.GetVertex(badVid).x));
            for (int i = 1; i < loop.Vertices.Length; ++i)
                Assert.True(m.GetVertex(loop.Vertices[i]).IsFinite, $"NaN spread to loop vertex index {i}");
        }

        [Fact]
        public void ExtremeHugeCoordinates_DoNotOverflowToInfinity()
        {
            // Scale + shift so prev + next > double.MaxValue (~1.797e308) on master, triggering overflow without the fallback.
            var (m, loop) = ZigZagCylinder(8, 1.0);
            Vector3d hugeOffset = new Vector3d(1.1e308, 1.1e308, 1.1e308);
            foreach (int vid in m.VertexIndices())
                m.SetVertex(vid, hugeOffset + m.GetVertex(vid) * 1.0e307);

            double spreadBefore = loop.Vertices.Max(v => m.GetVertex(v).y) - loop.Vertices.Min(v => m.GetVertex(v).y);
            Assert.True(spreadBefore > 1e306);

            var smoother = new MeshLoopSmooth(m, loop) { Alpha = 0.5, Rounds = 5 };
            Assert.True(smoother.Smooth());
            Assert.All(loop.Vertices, v => Assert.True(m.GetVertex(v).IsFinite, $"overflowed vertex {v}: {m.GetVertex(v)}"));

            double spreadAfter = loop.Vertices.Max(v => m.GetVertex(v).y) - loop.Vertices.Min(v => m.GetVertex(v).y);
            Assert.True(spreadAfter < spreadBefore * 0.5, $"expected smoothing to shrink zig-zag spread: {spreadBefore} -> {spreadAfter}");
        }

        [Fact]
        public void NormalScale_MatchesUpstreamFormulaBitForBit()
        {
            var (m, loop) = ZigZagCylinder(17);
            int nv = loop.Vertices.Length;
            double a = 0.25;
            Vector3d[] expected = new Vector3d[nv];
            for (int i = 0; i < nv; ++i) {
                Vector3d prev = m.GetVertex(loop.Vertices[i]);
                Vector3d cur = m.GetVertex(loop.Vertices[(i + 1) % nv]);
                Vector3d next = m.GetVertex(loop.Vertices[(i + 2) % nv]);
                Vector3d centroid = (prev + next) * 0.5;
                expected[i] = (1 - a) * cur + a * centroid;
            }

            Assert.True(new MeshLoopSmooth(m, loop) { Alpha = a, Rounds = 1 }.Smooth());
            for (int i = 0; i < nv; ++i)
                Assert.Equal(expected[i], m.GetVertex(loop.Vertices[(i + 1) % nv]));
        }

        [Theory]
        [MemberData(nameof(Similarity.Names), MemberType = typeof(Similarity))]
        public void AllSimilarities_PreserveSmoothedLoopPositions(string name)
        {
            Similarity s = Similarity.ByName(name);
            var (orig, origLoop) = ZigZagCylinder(12);
            DMesh3 transformed = Invariance.Transformed(orig, s);
            EdgeLoop tLoop = EdgeLoop.FromVertices(transformed, origLoop.Vertices);

            Assert.True(new MeshLoopSmooth(orig, origLoop) { Alpha = 0.4, Rounds = 8 }.Smooth());
            Assert.True(new MeshLoopSmooth(transformed, tLoop) { Alpha = 0.4, Rounds = 8 }.Smooth());

            double tol = Math.Max(1e-12, 64 * s.Resolution(2.0));
            foreach (int vid in origLoop.Vertices) {
                Vector3d expected = s.Apply(orig.GetVertex(vid));
                Vector3d actual = transformed.GetVertex(vid);
                if (s.IsExact)
                    Assert.Equal(expected, actual);
                else
                    Assert.True(s.Inverse(actual).Distance(orig.GetVertex(vid)) <= tol,
                        $"{name} vid {vid} err={s.Inverse(actual).Distance(orig.GetVertex(vid))} tol={tol}");
            }
        }

        [Fact]
        public void RepeatedRuns_AreBitIdentical()
        {
            var (baseMesh, baseLoop) = ZigZagCylinder(64);
            Vector3d[] reference = null;

            for (int run = 0; run < 8; ++run) {
                DMesh3 m = new DMesh3(baseMesh);
                EdgeLoop loop = EdgeLoop.FromVertices(m, baseLoop.Vertices);
                Assert.True(new MeshLoopSmooth(m, loop) { Alpha = 0.4, Rounds = 12 }.Smooth());
                Vector3d[] cur = loop.Vertices.Select(v => m.GetVertex(v)).ToArray();
                if (reference == null)
                    reference = cur;
                else
                    Assert.Equal(reference, cur);
            }
        }

        [Fact]
        public void InvalidVertexInLoop_ThrowsArgumentOutOfRangeException()
        {
            var (m, _) = ZigZagCylinder(6);
            var badTiny = new EdgeLoop(m, new[] { 999999 }, Array.Empty<int>(), false);
            var smoother = new MeshLoopSmooth(m, badTiny);
            Assert.NotEqual(ValidationStatus.Ok, smoother.Validate());
            Assert.Throws<ArgumentOutOfRangeException>(() => smoother.Smooth());
        }
    }
}
