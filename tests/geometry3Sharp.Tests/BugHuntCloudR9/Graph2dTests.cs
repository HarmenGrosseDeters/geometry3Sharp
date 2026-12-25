using System;
using System.Collections.Generic;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntCloudR9.Graph2d
{
    public class Graph2dTests
    {
        static DGraph2 Build(Vector2d[] pts, bool closed)
        {
            var g = new DGraph2();
            foreach (Vector2d p in pts)
                g.AppendVertex(p);
            for (int i = 0; i + 1 < pts.Length; ++i)
                g.AppendEdge(i, i + 1, 0);
            if (closed)
                g.AppendEdge(0, pts.Length - 1, 0);
            return g;
        }

        // InsertLine: "split all graph edges that intersect line". The x axis crosses the open path once, at (0,0) inside its first edge.
        [Fact]
        public void InsertLine_SingleCrossing_SplitsTheEdge()
        {
            DGraph2 g = Build(new[] { new Vector2d(0, -1), new Vector2d(0, 3), new Vector2d(5, 3) }, false);
            new GraphSplitter2d(g).InsertLine(new Line2d(new Vector2d(-2, 0), new Vector2d(1, 0)));

            Assert.Equal(4, g.VertexCount);
            Assert.Equal(3, g.EdgeCount);
            double nearest = double.MaxValue;
            foreach (Vector2d p in g.Vertices())
                nearest = Math.Min(nearest, p.Distance(new Vector2d(0, 0)));
            Assert.True(nearest < 1e-9, "no vertex at the crossing (0,0): " + nearest);
        }

        // GraphSplitter2d.cs:186: "a vertex within rounding of the line must not make Find() miss". The line x - y = 1.5 goes through the
        // triangle corner (5.1, 3.6) (up to rounding) and through the edge between (3.2, 0.9) and (1, 4).
        [Fact]
        public void InsertLine_ZeroTolerance_VertexWithinRoundingOfTheLine_DoesNotThrow()
        {
            Vector2d corner = new Vector2d(5.1, 3.6);
            DGraph2 g = Build(new[] { corner, new Vector2d(3.2, 0.9), new Vector2d(1, 4) }, true);
            var line = new Line2d(new Vector2d(1.9, 0.4), new Vector2d(-2, -2).Normalized);
            Exception thrown = Record.Exception(() => new GraphSplitter2d(g) { OnVertexTol = 0 }.InsertLine(line, 7));
            Assert.Null(thrown);

            // the far end: (3.2,0.9) + s (-2.2,3.1) on x - y = 1.5, ie 2.3 - 5.3 s = 1.5, s = 8/53
            double s = 8.0 / 53.0;
            Vector2d far = new Vector2d(3.2 - 2.2 * s, 0.9 + 3.1 * s);
            int chords = 0;
            foreach (int eid in g.EdgeIndices()) {
                if (g.GetEdgeGroup(eid) != 7)
                    continue;
                chords++;
                Index2i ev = g.GetEdgeV(eid);
                Vector2d a = g.GetVertex(ev.a), b = g.GetVertex(ev.b);
                double err = Math.Min(Math.Max(a.Distance(corner), b.Distance(far)), Math.Max(b.Distance(corner), a.Distance(far)));
                Assert.True(err < 1e-9, "chord ends " + a + " / " + b);
            }
            Assert.Equal(1, chords);
        }

        // "Find cells that are inside the container polygon": the unbounded cell around a unit square is not inside a 3 x 4 rectangle.
        // (GraphCells2dContainedCellsTests pins the present answer, so this is a question to the owner.)
        [Fact]
        [Trait("Kind", "OpenContract")]
        public void ContainedCells_LargerContainer_DoesNotReturnTheUnboundedCell()
        {
            DGraph2 g = Build(new[] { new Vector2d(0, 0), new Vector2d(1, 0), new Vector2d(1, 1), new Vector2d(0, 1) }, true);
            var cells = new GraphCells2d(g);
            cells.FindCells();
            var container = new GeneralPolygon2d(new Polygon2d(new[] {
                new Vector2d(-1, -1), new Vector2d(2, -1), new Vector2d(2, 3), new Vector2d(-1, 3) }));
            List<Polygon2d> inside = cells.ContainedCells(container);
            Assert.Single(inside);
            Assert.True(inside[0].IsClockwise);
        }
    }
}
