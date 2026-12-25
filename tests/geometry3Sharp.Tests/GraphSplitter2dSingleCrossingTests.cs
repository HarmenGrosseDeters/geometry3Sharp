// Distributed under the Boost Software License, Version 1.0. http://www.boost.org/LICENSE_1_0.txt
using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary> GraphSplitter2d.InsertLine splits every edge that the line crosses, also one without a partner on the line (#3930, wave R9) </summary>
    public class GraphSplitter2dSingleCrossingTests
    {
        static readonly Line2d XAxis = new Line2d(new Vector2d(-2, 0), new Vector2d(1, 0));

        static DGraph2 Graph(Vector2d[] points, params int[] edges)
        {
            var g = new DGraph2();
            foreach (Vector2d p in points) g.AppendVertex(p);
            for (int k = 0; k < edges.Length; k += 2) g.AppendEdge(edges[k], edges[k + 1], 5);
            return g;
        }

        [Theory]
        [InlineData(false, 0)]
        [InlineData(true, 0)]
        [InlineData(true, -40)]
        [InlineData(true, 40)]
        public void ASingleCrossing_SplitsTheEdge(bool relative, int exponent)
        {
            double s = Math.Pow(2, exponent);
            DGraph2 g = Graph(new[] { new Vector2d(0, -1) * s, new Vector2d(0, 3) * s, new Vector2d(5, 3) * s }, 0, 1, 1, 2);
            var splitter = new GraphSplitter2d(g) { RelativeOnVertexTol = relative };
            for (int run = 0; run < 2; ++run) {         // (a second time the line goes through a vertex: nothing to do)
                splitter.InsertLine(XAxis);
                Assert.Equal(4, g.VertexCount);
                Assert.Equal(3, g.EdgeCount);
                Assert.Equal(Vector2d.Zero, g.GetVertex(3));
                Assert.Equal(2, g.GetVtxEdgeCount(3));
                Assert.All(g.EdgeIndices(), e => Assert.Equal(5, g.GetEdgeGroup(e)));       // no new segment, the parts keep the group
            }
        }

        [Fact]
        public void EdgesThatCrossTheLineAtTheSamePlace_AreAllSplit()
        {
            // an X with its middle on the line, alone and behind a third edge
            var points = new[] { new Vector2d(1, -1), new Vector2d(3, 1), new Vector2d(1, 1), new Vector2d(3, -1), new Vector2d(0, -1), new Vector2d(0, 1) };
            DGraph2 alone = Graph(points, 0, 1, 2, 3), behind = Graph(points, 0, 1, 2, 3, 4, 5);
            new GraphSplitter2d(alone).InsertLine(XAxis, 9);
            new GraphSplitter2d(behind).InsertLine(XAxis, 9);
            Assert.Equal(4, alone.EdgeCount);
            Assert.Equal(2, alone.Vertices().Count(p => p == new Vector2d(2, 0)));
            Assert.Equal(7, behind.EdgeCount);
            Assert.Equal(2, behind.Vertices().Count(p => p == new Vector2d(2, 0)));
            Assert.Equal(1, behind.EdgeIndices().Count(e => behind.GetEdgeGroup(e) == 9));
        }

        [Fact]
        public void AfterTheSplit_NoEdgeCrossesTheLine()
        {
            var random = new Random(8);
            int odd = 0;
            for (int run = 0; run < 400; ++run) {
                int n = random.Next(2, 9);
                var g = new DGraph2();
                for (int i = 0; i < n; ++i) g.AppendVertex(new Vector2d(random.Next(-4, 5), random.Next(-4, 5)));
                for (int i = 0; i + 1 < n; ++i) if (g.GetVertex(i) != g.GetVertex(i + 1)) g.AppendEdge(i, i + 1, 5);
                var line = new Line2d(new Vector2d(random.Next(-2, 3), random.Next(-2, 3)), new Vector2d(random.Next(1, 4), random.Next(-3, 4)).Normalized);
                int before = g.VertexCount, crossing = g.EdgeIndices().Count(e => Crosses(g, e, line));
                odd += crossing & 1;
                bool segments = run % 2 == 0;
                new GraphSplitter2d(g) { InsideTestF = p => segments }.InsertLine(line, 9);
                Assert.Equal(before + crossing, g.VertexCount);
                Assert.DoesNotContain(g.EdgeIndices(), e => Crosses(g, e, line));
                if (!segments) Assert.DoesNotContain(g.EdgeIndices(), e => g.GetEdgeGroup(e) == 9);
            }
            Assert.True(odd > 100);
        }

        static bool Crosses(DGraph2 g, int eid, Line2d line)
        {
            Index2i e = g.GetEdgeV(eid);
            return line.WhichSide(g.GetVertex(e.a), 1e-6) * line.WhichSide(g.GetVertex(e.b), 1e-6) < 0;
        }
    }
}
