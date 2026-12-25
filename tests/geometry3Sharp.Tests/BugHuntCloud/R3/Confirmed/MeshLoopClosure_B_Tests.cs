using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace g3.Tests.BugHuntCloud
{
    public class MeshLoopClosure_B_Tests
    {
        static DMesh3 Sheet(int n)
        {
            var m = new DMesh3();
            for (int z = 0; z <= n; ++z)
                for (int x = 0; x <= n; ++x)
                    m.AppendVertex(new Vector3d(x, 0, z));
            for (int z = 0; z < n; ++z)
                for (int x = 0; x < n; ++x) {
                    int p = z * (n + 1) + x;
                    m.AppendTriangle(p, p + n + 1, p + 1);
                    m.AppendTriangle(p + 1, p + n + 1, p + n + 2);
                }
            return m;
        }

        static void AppendTube(DMesh3 m, IList<Vector3d> bottom, double top, int rows)
        {
            int n = bottom.Count, first = m.MaxVertexID;
            for (int y = 0; y <= rows; ++y)
                foreach (Vector3d b in bottom)
                    m.AppendVertex(new Vector3d(b.x, b.y + (top - b.y) * y / rows, b.z));
            for (int y = 0; y < rows; ++y)
                for (int i = 0; i < n; ++i) {
                    int a = first + y * n + i, b = first + y * n + (i + 1) % n;
                    m.AppendTriangle(a, a + n, b);
                    m.AppendTriangle(b, a + n, b + n);
                }
        }

        static Vector3d[] Circle(int n)
        {
            return Enumerable.Range(0, n).Select(i => new Vector3d(Math.Cos(2 * Math.PI * i / n), 0, Math.Sin(2 * Math.PI * i / n))).ToArray();
        }

        static MeshLoopClosure Closure(DMesh3 m, int loopVertex, double planeY)
        {
            EdgeLoop loop = new MeshBoundaryLoops(m).Loops.Single(l => l.Vertices.Contains(loopVertex));
            return new MeshLoopClosure(m, loop) { FlatClosePlane = new Frame3f(new Vector3f(0, (float)planeY, 0), Vector3f.AxisY, 1) };
        }

        [Theory]
        [InlineData(12, 4)]
        [InlineData(20, 1)]
        public void Close_FlatSheet_TrueMeansTheCapIsInThePlane(int n, double depth)
        {
            DMesh3 m = Sheet(n);
            Assert.True(Closure(m, 0, -depth).Close());
            double gap = m.VertexIndices().Min(v => Math.Abs(m.GetVertex(v).y + depth));
            double cap = m.TriangleIndices().Where(t => m.GetTriangle(t).array.All(v => Math.Abs(m.GetVertex(v).y + depth) < 1e-5))
                .Sum(t => m.GetTriArea(t));
            double volume = MeshMeasurements.VolumeArea(m, m.TriangleIndices(), m.GetVertex).x;
            Assert.True(gap < 1e-5 && cap > 0.5 * n * n,
                "nearest vertex to the plane " + gap + ", cap area " + cap + " of " + n * n + ", volume " + volume + " of " + n * n * depth);
        }

        [Fact]
        public void Close_LeavesTheGroupsOfTheInputAndOfTheCap()
        {
            var problems = new List<string>();
            for (int k = 0; k < 2; ++k) {
                var m = new DMesh3(true, false, false, true);
                AppendTube(m, Circle(4), 3, 6);
                foreach (int tid in m.TriangleIndices())
                    m.SetTriangleGroup(tid, 0);
                if (k == 1) {
                    for (int tid = 24; tid < 48; ++tid)
                        m.SetTriangleGroup(tid, 1);
                }
                MeshLoopClosure close = Closure(m, 0, -1);
                if (k == 0)
                    close.FillGroup = m.MaxGroupID;
                else
                    close.ExtrudeGroup = 1;
                Assert.True(close.Close());
                int inGroup1 = m.TriangleIndices().Count(t => m.GetTriangleGroup(t) == 1);
                if (k == 0 && inGroup1 != 2)
                    problems.Add("FillGroup 1: " + inGroup1 + " of 2 cap triangles have it");
                if (k == 1 && Enumerable.Range(24, 24).Any(t => m.GetTriangleGroup(t) != 1))
                    problems.Add("ExtrudeGroup 1: input triangles of group 1 lost it, left " + inGroup1);
            }
            Assert.Equal("", string.Join("; ", problems));
        }

        [Fact]
        public void Close_SquareTubeCutAtASlant_IsClosed()
        {
            var bottom = new[] { new Vector3d(0, 3, 0), new Vector3d(1, 4, 0), new Vector3d(1, 4, 1), new Vector3d(0, 3, 1) };
            var m = new DMesh3();
            AppendTube(m, bottom, 6, 6);
            Assert.True(Closure(m, 0, 0).Close());
            Assert.Single(new MeshBoundaryLoops(m).Loops);
        }

        [Fact]
        public void Close_AutomaticEdgeLength_WithGapsInTheIds_IsTheMeanEdgeLength()
        {
            DMesh3 m = Sheet(105);
            int sheetTriangles = m.MaxTriangleID, first = m.MaxVertexID;
            AppendTube(m, Circle(32), 3, 12);
            for (int tid = 0; tid < sheetTriangles; ++tid)
                m.RemoveTriangle(tid);
            double mean = m.EdgeIndices().Average(e => m.GetEdgePoint(e, 0).Distance(m.GetEdgePoint(e, 1)));
            Assert.True(Closure(m, first, -200).Close());
            double longest = m.EdgeIndices().Max(e => m.GetEdgePoint(e, 0).Distance(m.GetEdgePoint(e, 1)));
            Assert.True(longest < 4 * mean, "longest edge " + longest + ", mean edge of the input " + mean);
        }
    }
}
