using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    // #4376: around the edge of a thin wedge the remeshed region can vanish, while the edge beside the hole is pulled through the other side. FillTriangles was empty
    // then, so nothing was checked, and a mesh that crosses itself came back as a success
    public class SmoothedHoleFillMovedCrossingTests
    {
        // a wedge with its sharp edge along x, n x k cells on each side with random diagonals, and a hole across that edge around 'at'
        static DMesh3 Wedge(double degrees, int n, int k, double at, double hole, int seed)
        {
            var random = new Random(seed);
            double h = Math.Tan(degrees * Math.PI / 360);
            var m = new DMesh3();
            var id = new int[2, n + 1, k + 1];
            for (int side = 0; side < 2; ++side)
                for (int i = 0; i <= n; ++i)
                    for (int j = 0; j <= k; ++j)
                        id[side, i, j] = side == 1 && j == 0 ? id[0, i, 0] : m.AppendVertex(new Vector3d(2.0 * i / n, (double)j / k, (side == 0 ? h : -h) * j / k));
            void Triangle(int a, int b, int c, bool turned)
            {
                if (a != b && b != c && c != a) m.AppendTriangle(a, turned ? c : b, turned ? b : c);
            }
            void Quad(int a, int b, int c, int d, bool turned, bool other = false)
            {
                if (other) { Triangle(b, c, d, turned); Triangle(b, d, a, turned); }
                else { Triangle(a, b, c, turned); Triangle(a, c, d, turned); }
            }
            for (int side = 0; side < 2; ++side)
                for (int i = 0; i < n; ++i)
                    for (int j = 0; j < k; ++j) Quad(id[side, i, j], id[side, i + 1, j], id[side, i + 1, j + 1], id[side, i, j + 1], side == 1, random.Next(2) == 0);
            for (int i = 0; i < n; ++i) Quad(id[0, i, k], id[0, i + 1, k], id[1, i + 1, k], id[1, i, k], false);
            for (int j = 0; j < k; ++j) {
                Quad(id[0, 0, j], id[0, 0, j + 1], id[1, 0, j + 1], id[1, 0, j], false);
                Quad(id[0, n, j], id[0, n, j + 1], id[1, n, j + 1], id[1, n, j], true);
            }
            foreach (int t in m.TriangleIndices().ToArray())
                if (m.GetTriCentroid(t).Distance(new Vector3d(at, 0, 0)) < hole) m.RemoveTriangle(t, true, false);
            return new DMesh3(m, true);
        }

        static SmoothedHoleFill Fill(DMesh3 m, double length, bool keep) =>
            new SmoothedHoleFill(m, Assert.Single(new MeshBoundaryLoops(m))) { TargetEdgeLength = length, KeepSurroundings = keep };

        static void AssertFilledOrAsBefore(DMesh3 before, DMesh3 m, bool filled)
        {
            if (filled) Assert.Equal("", MeshRobustRepair.NotCleanReason(m, true));
            else {
                Assert.Equal(before.Vertices(), m.Vertices());
                Assert.Equal(before.TriangleIndices().Select(before.GetTriangle), m.TriangleIndices().Select(m.GetTriangle));
            }
        }

        // the first two with the default options
        [Theory]
        [InlineData(0.7, 8, 9, 1, 0.39, 70, true)] [InlineData(0.7, 7, 6, 0.75, 0.23, 1586, true)]
        [InlineData(1, 6, 6, 1.22, 0.41, 1749, false)] [InlineData(0.8, 7, 6, 1.18, 0.23, 2503, false)]
        public void AFillThatPullsTheMeshThroughItself_IsNotTaken(double degrees, int n, int k, double at, double hole, int seed, bool keep)
        {
            DMesh3 m = Wedge(degrees, n, k, at, hole, seed), before = new DMesh3(m);
            Assert.False(MeshRepairMetrics.HasSelfIntersections(m));
            SmoothedHoleFill f = Fill(m, 3.0 / n, keep);
            bool filled = f.Apply();
            AssertFilledOrAsBefore(before, m, filled);
            Assert.Equal(!filled, f.FillCrossedMesh);
            Assert.False(f.RestoreIncomplete);
        }

        [Fact]
        public void TheReason_IsThatOfTheLastRun()
        {
            DMesh3 m = Wedge(0.7, 8, 9, 1, 0.39, 70), other = Wedge(0.9, 10, 9, 1.28, 0.38, 30);
            SmoothedHoleFill f = Fill(m, 3.0 / 8, true);
            Assert.False(f.Apply());
            Assert.True(f.FillCrossedMesh);
            f.Mesh = other; f.FillLoop = Assert.Single(new MeshBoundaryLoops(other)); f.TargetEdgeLength = 0.3;
            Assert.True(f.Apply());
            Assert.False(f.FillCrossedMesh);
        }

        public static IEnumerable<object[]> Frames() => Similarity.Names();

        [Theory]
        [MemberData(nameof(Frames))]
        public void InEveryFrame(string name)
        {
            Similarity s = Similarity.ByName(name);
            DMesh3 m = Invariance.Transformed(Wedge(0.7, 7, 6, 0.75, 0.23, 1586), s), before = new DMesh3(m);
            AssertFilledOrAsBefore(before, m, Fill(m, s.Scale * 3 / 7, true).Apply());
        }

        // here the region vanishes as well, but nothing crosses: the fill is right and stays
        [Theory]
        [MemberData(nameof(Frames))]
        public void AFillThatOnlyMovesTheMesh_IsKept(string name)
        {
            Similarity s = Similarity.ByName(name);
            DMesh3 m = Invariance.Transformed(Wedge(0.9, 10, 9, 1.28, 0.38, 30), s);
            SmoothedHoleFill f = Fill(m, s.Scale * 3 / 10, true);
            Assert.True(f.Apply());
            Assert.Empty(f.FillTriangles);
            Assert.Equal("", MeshRobustRepair.NotCleanReason(m, true));
        }

        // a body that stands through the wedge from the start. Beside the hole that crossing is no fault of the fill, so the fill is kept as before. At (0.1, 0.1) only
        // triangles that the fill takes away meet the body, and at (0.1, 0.9) none that it touches: there the crossing that the fill makes is a new one
        [Theory]
        [InlineData(1, 0.55, true)]
        [InlineData(0.1, 0.1, true)]
        [InlineData(0.1, 0.9, false)]
        public void WhereTheMeshCrossedBefore_TheFillIsKept(double x, double y, bool kept)
        {
            DMesh3 m = Wedge(0.7, 8, 9, 1, 0.39, 70);
            var g = new TrivialBox3Generator { Box = new Box3d(new Vector3d(x, y, 0), new Vector3d(0.01, 0.01, 0.1)), NoSharedVertices = false };
            g.Generate();
            new MeshEditor(m).AppendMesh(g.MakeDMesh());
            Assert.True(MeshRepairMetrics.HasSelfIntersections(m));
            DMesh3 before = new DMesh3(m);
            SmoothedHoleFill f = Fill(m, 3.0 / 8, true);
            Assert.Equal(kept, f.Apply());
            Assert.Equal(!kept, f.FillCrossedMesh);
            if (kept) Assert.True(m.IsClosed());
            else AssertFilledOrAsBefore(before, m, false);
            Assert.True(m.CheckValidity(!kept, FailMode.ReturnOnly));
        }
    }
}
