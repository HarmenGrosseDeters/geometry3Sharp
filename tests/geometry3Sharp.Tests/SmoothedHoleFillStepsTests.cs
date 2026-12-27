using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    // #4081: where no smooth fill is sound, the bare triangulation is refined: needles across the hole. Split to the asked length at once they stay needles, 1.5 million
    // triangles where 150,000 are enough, and more than 15 minutes for one hole. So a large one is refined with longer edges first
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
        [InlineData(0.02, false, 1)] [InlineData(0.02, false, 0.5)] [InlineData(2, true, 0.35)]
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

        // edges twice too long are no needles: such a fill is refined at once, however large it gets (a smooth one with edges more than 8 times too long takes the steps)
        [Fact]
        public void ACoarseFill_IsRefinedAtOnceToHalfItsLength()
        {
            DMesh3 m = Cup(64, 0.02), at_once = Cup(64, 0.02);
            SmoothedHoleFill f = Fill(m, 0.5, 2000), g = Fill(at_once, 0.5, Never);
            Assert.True(f.Apply());
            Assert.True(g.Apply());
            Assert.True(f.FillTriangles.Length > 2500, $"{f.FillTriangles.Length}");
            AssertSameBits(at_once, m);
        }

        // with the longer edges too, the edges grow from the short ones of the rim: with 8 times the length right beside the rim many triangles stay flat there
        [Fact]
        public void TheSteps_LeaveFewFlatTrianglesAtTheRim()
        {
            DMesh3 m = Cup(24, 2, true);
            SmoothedHoleFill f = Fill(m, 0.1, 2000);
            Assert.True(f.Apply());
            AssertGood(m, f);
            int flat = f.FillTriangles.Count(t => {
                Vector3d a = m.GetTriVertex(t, 0), b = m.GetTriVertex(t, 1), c = m.GetTriVertex(t, 2);
                return 2 * Math.Sqrt(3) * (b - a).Cross(c - a).Length < 0.2 * (a.DistanceSquared(b) + b.DistanceSquared(c) + c.DistanceSquared(a));
            });
            Assert.True(flat < 0.01 * f.FillTriangles.Length, $"{flat} of {f.FillTriangles.Length}");
        }

        // the rim is a wave, so the bare triangulation has creases: long edges must not cut them off
        [Fact]
        public void TheSteps_StayOnTheCoarseFill()
        {
            DMesh3 m = Cup(10, 2, true);
            for (int i = 0; i < 10; ++i) {
                Vector3d v = m.GetVertex(i);
                m.SetVertex(i, new Vector3d(v.x, v.y, 0.15 * Math.Sin(4 * Math.PI * i / 10 + 0.5)));
            }
            var at_once = new DMesh3(m);
            SmoothedHoleFill f = Fill(m, 0.06, 1000), g = Fill(at_once, 0.06, Never);
            Assert.True(f.Apply());
            Assert.True(g.Apply());
            Assert.NotEqual(f.RemeshWork, g.RemeshWork);
            var tree = new DMeshAABBTree3(at_once, true);
            double far = f.FillVertices.Max(v => MeshQueries.NearestPointDistance(at_once, tree, m.GetVertex(v)));
            Assert.True(far < 0.015, $"{far}");
        }

        public static IEnumerable<object[]> Frames() => Similarity.Names();

        [Theory]
        [MemberData(nameof(Frames))]
        public void InEveryFrame(string name)
        {
            Similarity s = Similarity.ByName(name);
            DMesh3 plain = Cup(64, 2, true), m = Invariance.Transformed(plain, s);
            SmoothedHoleFill f = Fill(plain, 0.5, 500), g = Fill(m, 0.5, 500);
            Assert.True(f.Apply());
            Assert.True(g.Apply());
            AssertGood(m, g);
            Assert.InRange(g.FillTriangles.Length, 0.9 * f.FillTriangles.Length, 1.1 * f.FillTriangles.Length);
            Assert.InRange(g.RemeshWork, 0.9 * f.RemeshWork, 1.1 * f.RemeshWork);
        }

        [Fact]
        public void ScaledByAPowerOfTwo_ItIsTheSameFill()
        {
            DMesh3 plain = Cup(64, 2, true), big = Cup(64, 2, true);
            MeshTransforms.Scale(big, 1024);
            Assert.True(Fill(plain, 0.5, 500).Apply());
            Assert.True(Fill(big, 0.5, 500).Apply());
            AssertSameBits(plain, big, 1024);
        }

        [Fact]
        public void TheSameInstance_Twice()
        {
            DMesh3 a = Cup(64, 2, true), b = Cup(64, 2, true);
            SmoothedHoleFill f = Fill(a, 0.5, 500);
            Assert.True(f.Apply());
            long work = f.RemeshWork;
            f.Mesh = b;
            f.FillLoop = Assert.Single(new MeshBoundaryLoops(b));
            Assert.True(f.Apply());
            Assert.Equal(work, f.RemeshWork);
            AssertSameBits(a, b);
        }

        // where the refinement in steps gives no sound fill, the ways without steps follow (a rim with random notches)
        [Fact]
        public void WhereTheStepsFail_TheOtherWaysFollow()
        {
            const int N = 111;
            DMesh3 m = Cup(N, 2, true);
            var random = new Random(19);
            var along = new double[N];
            for (int i = 1; i < N; ++i) along[i] = along[i - 1] + 8 + 7 * Math.Cos(2 * Math.PI * (i - 1) / N);
            double all = along[N - 1] + 8 + 7 * Math.Cos(2 * Math.PI * (N - 1) / N);
            for (int i = 0; i < N; ++i) {
                double t = 2 * Math.PI * along[i] / all, r = 1 + 0.2 * Math.Cos(3 * t) + 0.049 * (random.NextDouble() - 0.5), z = 0.049 * (random.NextDouble() - 0.5);
                for (int k = 0; k < 4; ++k)
                    m.SetVertex(k * N + i, new Vector3d((r + 0.02 * k) * Math.Cos(t), (r + 0.02 * k) * Math.Sin(t), k == 0 ? z : -2 * k));
            }
            SmoothedHoleFill f = Fill(m, 0.32, 500);
            Assert.True(f.Apply());
            AssertGood(m, f);
        }

    }
}
