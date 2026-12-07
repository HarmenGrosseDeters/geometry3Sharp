using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Regression, scale-invariance, UTM, and mutant-killing tests for R46 (GraphCells2d.ContainedCells absolute Epsilonf offset).
    /// </summary>
    public class GraphCells2dContainedCellsTests
    {
        static DGraph2 TwoCellGridGraph(Func<Vector2d, Vector2d> map)
        {
            // Two side-by-side unit squares [0,1]x[0,1] and [1,2]x[0,1].
            var g = new DGraph2();
            Vector2d[] pts = {
                new Vector2d(0, 0), new Vector2d(1, 0), new Vector2d(2, 0),
                new Vector2d(0, 1), new Vector2d(1, 1), new Vector2d(2, 1)
            };
            foreach (Vector2d p in pts)
                g.AppendVertex(map(p));
            g.AppendEdge(0, 1); g.AppendEdge(1, 2);
            g.AppendEdge(3, 4); g.AppendEdge(4, 5);
            g.AppendEdge(0, 3); g.AppendEdge(1, 4); g.AppendEdge(2, 5);
            return g;
        }

        static GeneralPolygon2d MakeContainer(Func<Vector2d, Vector2d> map, Vector2d min, Vector2d max)
        {
            var poly = new Polygon2d(new[] {
                map(new Vector2d(min.x, min.y)),
                map(new Vector2d(max.x, min.y)),
                map(new Vector2d(max.x, max.y)),
                map(new Vector2d(min.x, max.y))
            });
            if (poly.IsClockwise)
                poly.Reverse();
            return new GeneralPolygon2d(poly);
        }

        [Theory]
        [InlineData(-24)]
        [InlineData(-60)]
        [InlineData(-100)]
        [InlineData(20)]
        [InlineData(60)]
        public void ContainedCells_PowerOfTwoScales_BitIdenticalCellSelectionAndVertices(int exp)
        {
            double s = Math.Pow(2, exp);

            DGraph2 refGraph = TwoCellGridGraph(p => p);
            var refCells = new GraphCells2d(refGraph);
            refCells.FindCells();
            GeneralPolygon2d refBothAndOuter = MakeContainer(p => p, new Vector2d(-0.5, -0.5), new Vector2d(2.5, 1.5));
            List<Polygon2d> refSelectedAll = refCells.ContainedCells(refBothAndOuter);
            Assert.Equal(3, refSelectedAll.Count); // 2 inner CW cells + 1 outer CCW cell

            DGraph2 scaledGraph = TwoCellGridGraph(p => s * p);
            var scaledCells = new GraphCells2d(scaledGraph);
            scaledCells.FindCells();
            GeneralPolygon2d scaledBothAndOuter = MakeContainer(p => s * p, new Vector2d(-0.5, -0.5), new Vector2d(2.5, 1.5));
            List<Polygon2d> scaledSelectedAll = scaledCells.ContainedCells(scaledBothAndOuter);

            Assert.Equal(refSelectedAll.Count, scaledSelectedAll.Count);
            for (int i = 0; i < refSelectedAll.Count; ++i) {
                Assert.Equal(refSelectedAll[i].VertexCount, scaledSelectedAll[i].VertexCount);
                for (int k = 0; k < refSelectedAll[i].VertexCount; ++k)
                    Assert.Equal(s * refSelectedAll[i][k], scaledSelectedAll[i][k]);
            }

            // Container equal to the left square [0, 1]^2 contains strictly the left CW cell.
            GeneralPolygon2d refExactLeft = MakeContainer(p => p, new Vector2d(0, 0), new Vector2d(1, 1));
            GeneralPolygon2d scaledExactLeft = MakeContainer(p => s * p, new Vector2d(0, 0), new Vector2d(1, 1));
            List<Polygon2d> refLeft = refCells.ContainedCells(refExactLeft);
            List<Polygon2d> scaledLeft = scaledCells.ContainedCells(scaledExactLeft);
            Assert.Single(refLeft);
            Assert.Single(scaledLeft);
            for (int k = 0; k < refLeft[0].VertexCount; ++k)
                Assert.Equal(s * refLeft[0][k], scaledLeft[0][k]);
        }

        [Fact]
        public void ContainedCells_TinyCellAtUtm_EscalatesStepPastUlpRoundingWithoutOvershoot()
        {
            // Kills removing the while (pt == mid && step < 0.25) escalation loop (at UTM, Epsilonf * 1e-3 < 0.5 ULP).
            Vector2d utm = new Vector2d(500000.0, 5700000.0);
            double s = 1e-3;
            Func<Vector2d, Vector2d> map = p => utm + s * p;

            DGraph2 g = TwoCellGridGraph(map);
            var cells = new GraphCells2d(g);
            cells.FindCells();

            Assert.Single(cells.ContainedCells(MakeContainer(map, new Vector2d(0, 0), new Vector2d(1, 1))));
            Assert.Equal(3, cells.ContainedCells(MakeContainer(map, new Vector2d(-0.5, -0.5), new Vector2d(2.5, 1.5))).Count);

            // Kills step *= 16.0 overshooting 0.25 to 2.0: a 4-ULP square at (5.7e6, 5.7e6) has 0.125 * 4 ULP = 0.5 ULP
            // (rounds to mid), so step *= 16.0 jumped to 2.0 (outside the square) whereas step *= 2.0 lands at 0.25 (inside).
            Vector2d utmEq = new Vector2d(5700000.0, 5700000.0);
            double fourUlp = 4.0 * Math.Pow(2, -30);
            Func<Vector2d, Vector2d> mapUlp = p => utmEq + fourUlp * p;
            var gSq = new DGraph2();
            foreach (Vector2d p in new[] { new Vector2d(0, 0), new Vector2d(1, 0), new Vector2d(1, 1), new Vector2d(0, 1) })
                gSq.AppendVertex(mapUlp(p));
            gSq.AppendEdge(0, 1); gSq.AppendEdge(1, 2); gSq.AppendEdge(2, 3); gSq.AppendEdge(3, 0);
            var sqCells = new GraphCells2d(gSq);
            sqCells.FindCells();
            Assert.Single(sqCells.ContainedCells(MakeContainer(mapUlp, new Vector2d(0, 0), new Vector2d(1, 1))));
            Assert.Equal(2, sqCells.ContainedCells(MakeContainer(mapUlp, new Vector2d(-0.5, -0.5), new Vector2d(1.5, 1.5))).Count);
        }

        [Theory]
        [MemberData(nameof(Similarity.Names2D), MemberType = typeof(Similarity))]
        public void ContainedCells_AllSimilarities2D_SameCountAndBitExactOnPowerOfTwo(string name)
        {
            Similarity s = Similarity.ByName(name);
            DGraph2 refGraph = TwoCellGridGraph(p => p);
            var refCells = new GraphCells2d(refGraph);
            refCells.FindCells();
            List<Polygon2d> refEnclosing = refCells.ContainedCells(MakeContainer(p => p, new Vector2d(-0.5, -0.5), new Vector2d(2.5, 1.5)));
            List<Polygon2d> refLeft = refCells.ContainedCells(MakeContainer(p => p, new Vector2d(0, 0), new Vector2d(1, 1)));

            DGraph2 movedGraph = TwoCellGridGraph(s.Apply2d);
            var movedCells = new GraphCells2d(movedGraph);
            movedCells.FindCells();
            List<Polygon2d> movedEnclosing = movedCells.ContainedCells(MakeContainer(s.Apply2d, new Vector2d(-0.5, -0.5), new Vector2d(2.5, 1.5)));
            List<Polygon2d> movedLeft = movedCells.ContainedCells(MakeContainer(s.Apply2d, new Vector2d(0, 0), new Vector2d(1, 1)));

            Assert.Equal(refEnclosing.Count, movedEnclosing.Count);
            Assert.Equal(refLeft.Count, movedLeft.Count);
            if (s.IsExact) {
                Assert.Equal(refLeft[0].VertexCount, movedLeft[0].VertexCount);
                for (int k = 0; k < refLeft[0].VertexCount; ++k)
                    Assert.Equal(s.Apply2d(refLeft[0][k]), movedLeft[0][k]);
            }
        }

        [Fact]
        public void ContainedCells_ZeroLengthEdgeAtStartOfCell_SkipsDegenerateEdgeAndSelectsCell()
        {
            // Square [0,1]^2 with a duplicated vertex at (0,0) forming a zero-length edge (0 -> 1) at k = 0.
            // Container [-0.1, 0.1]^2 encloses ONLY the corner (0,0), NOT any of the 4 real edge midpoints.
            // Without skipping pt == mid on the zero-length edge, for the outer CCW cell (bIsCW == false),
            // Polygon2d.Contains((0,0)) == false == bIsCW succeeds at k = 0 and container.Contains((0,0))
            // falsely selects the outer cell!
            var g = new DGraph2();
            g.AppendVertex(new Vector2d(0, 0)); // 0
            g.AppendVertex(new Vector2d(0, 0)); // 1 (coincident with 0 -> zero-length edge)
            g.AppendVertex(new Vector2d(1, 0)); // 2
            g.AppendVertex(new Vector2d(1, 1)); // 3
            g.AppendVertex(new Vector2d(0, 1)); // 4
            g.AppendEdge(0, 1);
            g.AppendEdge(1, 2);
            g.AppendEdge(2, 3);
            g.AppendEdge(3, 4);
            g.AppendEdge(4, 0);

            var cells = new GraphCells2d(g);
            cells.FindCells();
            Assert.Equal(2, cells.CellLoops.Count);

            // Place the zero-length edge (0,1) at index 0 of both loops so it is always probed first
            // regardless of hash order.
            for (int i = 0; i < cells.CellLoops.Count; ++i) {
                int[] loop = cells.CellLoops[i];
                // Rotate so the zero-length edge (0->1 or 1->0) is at (loop[0], loop[1]).
                int rot = -1;
                for (int k = 0; k < loop.Length; ++k) {
                    int a = loop[k], b = loop[(k + 1) % loop.Length];
                    if ((a == 0 && b == 1) || (a == 1 && b == 0)) { rot = k; break; }
                }
                Assert.True(rot >= 0);
                cells.CellLoops[i] = loop.Skip(rot).Concat(loop.Take(rot)).ToArray();
            }

            // Corner-only container [-0.1, 0.1]^2 does not contain any real edge's interior/exterior probe point.
            GeneralPolygon2d cornerOnly = MakeContainer(p => p, new Vector2d(-0.1, -0.1), new Vector2d(0.1, 0.1));
            Assert.Empty(cells.ContainedCells(cornerOnly));

            // Unit container [0, 1]^2 contains strictly the inner CW cell.
            GeneralPolygon2d exactUnit = MakeContainer(p => p, new Vector2d(0, 0), new Vector2d(1, 1));
            List<Polygon2d> inside = cells.ContainedCells(exactUnit);
            Assert.Single(inside);
            Assert.True(inside[0].IsClockwise);
        }
    }
}
