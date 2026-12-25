using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace g3.Tests.BugHuntCloud
{
    public class MeshLoopClosure_A_Tests
    {
        static List<Vector2d> Circle(int n)
        {
            var result = new List<Vector2d>();
            for (int i = 0; i < n; ++i)
                result.Add(new Vector2d(Math.Cos(2 * Math.PI * i / n), Math.Sin(2 * Math.PI * i / n)));
            return result;
        }

        static readonly List<Vector2d> Square = new List<Vector2d> {
            new Vector2d(0, 0), new Vector2d(2, 0), new Vector2d(2, 2), new Vector2d(0, 2)
        };

        static DMesh3 Tube(List<Vector2d> section, int rows, double step, double slope)
        {
            int n = section.Count;
            var m = new DMesh3();
            m.EnableTriangleGroups(0);
            for (int y = 0; y <= rows; ++y)
                for (int i = 0; i < n; ++i)
                    m.AppendVertex(new Vector3d(section[i].x, y * step + slope * section[i].x, section[i].y));
            for (int y = 0; y < rows; ++y)
                for (int i = 0; i < n; ++i) {
                    int a = y * n + i, b = y * n + (i + 1) % n, c = a + n, d = b + n;
                    m.AppendTriangle(a, c, b, 0);
                    m.AppendTriangle(b, c, d, 0);
                }
            return m;
        }

        static MeshLoopClosure BottomClosure(DMesh3 m, double planeY)
        {
            EdgeLoop loop = new MeshBoundaryLoops(m).Loops.Single(l => l.Vertices.Contains(0));
            return new MeshLoopClosure(m, loop) { FlatClosePlane = new Frame3f(new Vector3f(0, (float)planeY, 0)) };
        }

        static List<int> InGroup(DMesh3 m, int group)
        {
            return m.TriangleIndices().Where(t => m.GetTriangleGroup(t) == group).ToList();
        }

        [Fact]
        public void Close_KeepsTheGroupsOfTheCapAndOfOldTriangles()
        {
            var wrong = new List<string>();

            DMesh3 m = Tube(Square, 6, 0.5, 0);
            MeshLoopClosure close = BottomClosure(m, -1);
            close.FillGroup = 1;
            Assert.True(close.Close());
            if (InGroup(m, 1).Count != 2)
                wrong.Add("cap triangles in FillGroup 1: " + InGroup(m, 1).Count + ", expected 2");

            m = Tube(Square, 6, 0.5, 0);
            for (int t = 24; t < 48; ++t)
                m.SetTriangleGroup(t, 3);
            close = BottomClosure(m, -1);
            close.ExtrudeGroup = 3;
            close.FillGroup = 9;
            Assert.True(close.Close());
            int kept = InGroup(m, 3).Count(t => t >= 24 && t < 48);
            if (kept != 24)
                wrong.Add("old triangles still in group 3: " + kept + ", expected 24");

            Assert.True(wrong.Count == 0, string.Join("; ", wrong));
        }

        [Fact]
        public void Close_SlantedSquareTube_IsClosed()
        {
            DMesh3 m = Tube(Square, 8, 0.5, 0.5);
            Assert.True(BottomClosure(m, -1).Close());
            Assert.Equal(1, new MeshBoundaryLoops(m).Count);
        }

        [Fact]
        public void Close_ShortWall_CapLiesInThePlane()
        {
            const double depth = 0.1;
            DMesh3 m = Tube(Circle(96), 14, 2 * Math.PI / 96, 0);
            MeshLoopClosure close = BottomClosure(m, -depth);
            close.FillGroup = 7;
            Assert.True(close.Close());
            double off = 0;
            foreach (int t in InGroup(m, 7)) {
                Index3i tv = m.GetTriangle(t);
                for (int j = 0; j < 3; ++j)
                    off = Math.Max(off, Math.Abs(m.GetVertex(tv[j]).y + depth));
            }
            Assert.True(off < 0.01 * depth, "cap vertex off the plane by " + off + ", depth " + depth);
        }

        [Fact]
        public void Close_ExtrudedLoopKeepsItsSize()
        {
            const int n = 48;
            DMesh3 m = Tube(Circle(n), 14, 2 * Math.PI / n, 0);
            MeshLoopClosure close = BottomClosure(m, -2);
            close.FillGroup = 7;
            Assert.True(close.Close());
            double area = 0;
            foreach (int t in InGroup(m, 7))
                area += m.GetTriArea(t);
            double exact = 0.5 * n * Math.Sin(2 * Math.PI / n);
            Assert.True(area > 0.9 * exact, "cap area " + area + ", loop area " + exact);
        }

        [Fact]
        public void CleanupBoundary_ResultEdgesAreTheWholeLoop()
        {
            const int n = 48;
            DMesh3 m = Tube(Circle(n), 20, 2 * Math.PI / n, 0);
            double min, max, avg;
            MeshQueries.EdgeLengthStats(m, out min, out max, out avg);
            EdgeLoop loop = new MeshBoundaryLoops(m).Loops.Single(l => l.Vertices.Contains(0));
            List<int> edges;
            MeshLoopClosure.cleanup_boundary(m, loop, avg, out edges, 3);
            EdgeLoop after = new MeshBoundaryLoops(m).Loops.OrderBy(l => m.GetVertex(l.Vertices[0]).y).First();
            Assert.Equal(after.Edges.OrderBy(e => e), edges.OrderBy(e => e));
        }
    }
}
