using System;
using System.Collections.Generic;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntCloudR9.OpenContract.Graph2d
{
    [Trait("BugHunt", "OpenContract")]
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

        // "Find cells that are inside the container polygon": the unbounded cell around a unit square is not inside a 3 x 4 rectangle.
        // (GraphCells2dContainedCellsTests pins the present answer, so this is a question to the owner.)
        [Fact]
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
