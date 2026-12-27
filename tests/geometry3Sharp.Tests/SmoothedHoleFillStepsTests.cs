using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    // #4081: a large fill starts from needles across the hole. Split to the asked length at once they stay needles: 1.5 million triangles where 150,000 are
    // enough, and more than 15 minutes for one hole. So it is remeshed with longer edges first
    public class SmoothedHoleFillStepsTests
    {
        const double Never = 1e300;

        // a cup, closed at the bottom and open at the top, with N points on its rim; 'steep': how far its wall falls in each of the three rings. With a lid (a box of its
        // own above the hole) the smooth fill of a steep one runs into it, and the bare triangulation is taken
        static DMesh3 Cup(int N, double steep, bool lid = false)
        {
            var m = new DMesh3();
            for (int k = 0; k < 4; ++k)
                for (int i = 0; i < N; ++i) {
                    double t = 2 * Math.PI * i / N, r = 1 + 0.02 * k;
                    m.AppendVertex(new Vector3d(r * Math.Cos(t), 0.8 * r * Math.Sin(t), -steep * k));
                }
            for (int k = 0; k < 3; ++k)
                for (int i = 0; i < N; ++i) {
                    int j = (i + 1) % N;
                    m.AppendTriangle(k * N + i, (k + 1) * N + i, (k + 1) * N + j);
                    m.AppendTriangle(k * N + i, (k + 1) * N + j, k * N + j);
                }
            int bottom = m.AppendVertex(new Vector3d(0, 0, -3 * steep - 0.1));
            for (int i = 0; i < N; ++i)
                m.AppendTriangle(bottom, 3 * N + (i + 1) % N, 3 * N + i);
            if (lid) {
                var g = new GridBox3Generator { Box = new Box3d(new Vector3d(0.2, 0.1, 1.5), new Vector3d(3, 3, 0.1)), EdgeVertices = 3, NoSharedVertices = false };
                g.Generate();
                new MeshEditor(m).AppendMesh(g.MakeDMesh());
            }
            return m;
        }

        static SmoothedHoleFill Fill(DMesh3 m, double factor, double needles)
        {
            EdgeLoop l = Assert.Single(new MeshBoundaryLoops(m));
            double rim = l.Edges.Average(e => m.GetEdgePoint(e, 0).Distance(m.GetEdgePoint(e, 1)));
            return new SmoothedHoleFill(m, l) { TargetEdgeLength = factor * rim, NeedleTriangles = needles };
        }

        static void AssertGood(DMesh3 m, SmoothedHoleFill f)
        {
            Assert.Equal("", MeshRobustRepair.NotCleanReason(m));
            Assert.InRange(f.FillEdgeLength, 0.8 * f.TargetEdgeLength, 1.2 * f.TargetEdgeLength);
        }

        static void AssertSameBits(DMesh3 a, DMesh3 b, double scale = 1)
        {
            Assert.Equal(a.TriangleIndices().Select(t => (t, a.GetTriangle(t))), b.TriangleIndices().Select(t => (t, b.GetTriangle(t))));
            Assert.Equal(a.VertexIndices().Select(v => (v, scale * a.GetVertex(v))), b.VertexIndices().Select(v => (v, b.GetVertex(v))));
        }

        // the first remeshing, before the smoothing
        [Fact]
        public void ALargeSmoothFill_TakesLessThanHalfOfTheWork()
        {
            DMesh3 m = Cup(240, 0.02), at_once = Cup(240, 0.02);
            SmoothedHoleFill f = Fill(m, 1, 5000), g = Fill(at_once, 1, Never);
            Assert.True(f.Apply());
            Assert.True(g.Apply());
            Assert.Equal(1, f.AttemptCount);
            AssertGood(m, f);
            AssertGood(at_once, g);
            Assert.InRange(f.FillTriangles.Length, 0.9 * g.FillTriangles.Length, 1.1 * g.FillTriangles.Length);
            Assert.Equal(g.FillTriangles.Sum(t => at_once.GetTriArea(t)), f.FillTriangles.Sum(t => m.GetTriArea(t)), 0.05);
            Assert.True(f.RemeshWork < 0.5 * g.RemeshWork, $"{f.RemeshWork} against {g.RemeshWork}");
        }

        // the refinement of the bare triangulation, where no smooth fill is sound
        [Fact]
        public void TheBareTriangulation_IsRefinedWithLessWork_InItsPlane()
        {
            DMesh3 m = Cup(96, 2, true), at_once = Cup(96, 2, true);
            SmoothedHoleFill f = Fill(m, 0.4, 5000), g = Fill(at_once, 0.4, Never);
            Assert.True(f.Apply());
            Assert.True(g.Apply());
            AssertGood(m, f);
            Assert.All(f.FillVertices, v => Assert.Equal(0, m.GetVertex(v).z, 1e-9));
            Assert.InRange(f.FillTriangles.Length, 0.9 * g.FillTriangles.Length, 1.1 * g.FillTriangles.Length);
            Assert.True(f.RemeshWork < 0.6 * g.RemeshWork, $"{f.RemeshWork} against {g.RemeshWork}");
        }

        // below 10,000 triangles there is nothing to save, and the fill is the one it was
        [Theory]
        [InlineData(0.02, false, 1)] [InlineData(0.02, false, 0.5)] [InlineData(2, true, 0.5)]
        public void ASmallerFill_StaysAsItWas(double steep, bool lid, double factor)
        {
            DMesh3 m = Cup(64, steep, lid), at_once = Cup(64, steep, lid);
            var f = new SmoothedHoleFill(m, Assert.Single(new MeshBoundaryLoops(m))) { TargetEdgeLength = Fill(m, factor, Never).TargetEdgeLength };
            SmoothedHoleFill g = Fill(at_once, factor, Never);
            Assert.True(f.Apply());
            Assert.True(g.Apply());
            Assert.InRange(f.FillTriangles.Length, 500, 9000);
            AssertSameBits(at_once, m);
        }

        // a smooth coarse fill has no needles: it is refined at once, however large the fill gets
        [Fact]
        public void ASmoothCoarseFill_IsRefinedAtOnce()
        {
            DMesh3 m = Cup(64, 0.02), at_once = Cup(64, 0.02);
            SmoothedHoleFill f = Fill(m, 0.5, 2000), g = Fill(at_once, 0.5, Never);
            Assert.True(f.Apply());
            Assert.True(g.Apply());
            Assert.True(f.FillTriangles.Length > 2500, $"{f.FillTriangles.Length}");
            AssertSameBits(at_once, m);
        }

        public static IEnumerable<object[]> Frames() => Similarity.Names().SelectMany(n => new[] { new object[] { n[0], 1.0, 0.02, false }, new object[] { n[0], 0.5, 2.0, true } });

        [Theory]
        [MemberData(nameof(Frames))]
        public void InEveryFrame(string name, double factor, double steep, bool lid)
        {
            Similarity s = Similarity.ByName(name);
            DMesh3 plain = Cup(64, steep, lid), m = Invariance.Transformed(plain, s);
            SmoothedHoleFill f = Fill(plain, factor, 500), g = Fill(m, factor, 500);
            Assert.True(f.Apply());
            Assert.True(g.Apply());
            AssertGood(m, g);
            Assert.InRange(g.FillTriangles.Length, 0.9 * f.FillTriangles.Length, 1.1 * f.FillTriangles.Length);
            Assert.InRange(g.RemeshWork, 0.9 * f.RemeshWork, 1.1 * f.RemeshWork);
        }

        [Theory]
        [InlineData(0.02, false, 1)] [InlineData(2, true, 0.5)]
        public void ScaledByAPowerOfTwo_ItIsTheSameFill(double steep, bool lid, double factor)
        {
            DMesh3 plain = Cup(64, steep, lid), big = Cup(64, steep, lid);
            MeshTransforms.Scale(big, 1024);
            Assert.True(Fill(plain, factor, 500).Apply());
            Assert.True(Fill(big, factor, 500).Apply());
            AssertSameBits(plain, big, 1024);
        }

        [Theory]
        [InlineData(0.02, false, 1)] [InlineData(2, true, 0.5)]
        public void TheSameInstance_Twice(double steep, bool lid, double factor)
        {
            DMesh3 a = Cup(64, steep, lid), b = Cup(64, steep, lid);
            SmoothedHoleFill f = Fill(a, factor, 500);
            Assert.True(f.Apply());
            long work = f.RemeshWork;
            f.Mesh = b;
            f.FillLoop = Assert.Single(new MeshBoundaryLoops(b));
            Assert.True(f.Apply());
            Assert.Equal(work, f.RemeshWork);
            AssertSameBits(a, b);
        }

        // too few passes for the steps: all of them at the asked length
        [Fact]
        public void WithFewPasses_NoneIsSpentOnLongerEdges()
        {
            DMesh3 m = Cup(64, 0.02), at_once = Cup(64, 0.02);
            SmoothedHoleFill f = Fill(m, 1, 500), g = Fill(at_once, 1, Never);
            f.InitialRemeshPasses = g.InitialRemeshPasses = 19;
            Assert.True(f.Apply());
            Assert.True(g.Apply());
            AssertSameBits(at_once, m);
        }

        // a caller who sets up the remeshing keeps the length they asked for
        [Fact]
        public void WithAnOwnRemesher_TheirLengthStays()
        {
            DMesh3 m = Cup(64, 0.02), at_once = Cup(64, 0.02);
            SmoothedHoleFill f = Fill(m, 1, 500), g = Fill(at_once, 1, Never);
            f.ConfigureRemesherF = (r, first) => r.SetTargetEdgeLength(0.7 * f.TargetEdgeLength);
            g.ConfigureRemesherF = (r, first) => r.SetTargetEdgeLength(0.7 * g.TargetEdgeLength);
            Assert.True(f.Apply());
            Assert.True(g.Apply());
            AssertSameBits(at_once, m);
        }
    }
}
