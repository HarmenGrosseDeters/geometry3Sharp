using System;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    /// <summary>
    /// Regression, invariance, and mutant-killing tests for R56 (DGraph2Util.DisconnectJunctions on overlapping / NaN-angle edges).
    /// </summary>
    public class DGraph2DisconnectJunctionsTests
    {
        static DGraph2 OverlappingJunction(Func<Vector2d, Vector2d> map)
        {
            var g = new DGraph2();
            foreach (Vector2d p in new[] { new Vector2d(0, 0), new Vector2d(1, 0), new Vector2d(2, 0), new Vector2d(3, 0) })
                g.AppendVertex(map(p));
            g.AppendEdge(0, 1);
            g.AppendEdge(0, 2);
            g.AppendEdge(0, 3);
            return g;
        }

        [Fact]
        public void OverlappingEdgesAtJunction_KeepsOnePairConnectedAndPreservesVertex()
        {
            DGraph2 g = OverlappingJunction(p => p);
            int n = DGraph2Util.DisconnectJunctions(g);

            Assert.Equal(1, n);
            Assert.True(g.IsVertex(0));
            Assert.Equal(2, g.GetVtxEdgeCount(0));
            Assert.Equal(3, g.EdgeCount); // the third edge is cut off at the junction, not deleted
            Assert.True(g.CheckValidity(DGraph.FailMode.ReturnOnly));
            foreach (int v in g.VertexIndices())
                Assert.True(g.GetVertex(v).IsFinite);
        }

        [Fact]
        public void NaNAngleEdgesAtJunction_KeepsFiniteAnglePairOrFallbackPair()
        {
            // (+Inf, 0).Normalized yields (NaN, 0), so Vector2d.AngleD returns NaN for every pair.
            // Kills reverting best_aligned to Index2i.Max.
            var gAllNaN = new DGraph2();
            gAllNaN.AppendVertex(new Vector2d(1, 2));
            for (int i = 1; i < 4; ++i)
                gAllNaN.AppendVertex(new Vector2d(double.PositiveInfinity, 0));
            gAllNaN.AppendEdge(0, 1);
            gAllNaN.AppendEdge(0, 2);
            gAllNaN.AppendEdge(0, 3);
            DGraph2Util.DisconnectJunctions(gAllNaN);
            Assert.True(gAllNaN.IsVertex(0));
            Assert.Equal(2, gAllNaN.GetVtxEdgeCount(0));

            // Neighbor 1 yields NaN angle with 2 and 3, while 2 and 3 overlap (angle 0 > -1):
            // kills reverting max_angle = -1 to 0 (which would keep the NaN pair (1,2) instead of (2,3)).
            var gMixed = new DGraph2();
            gMixed.AppendVertex(new Vector2d(0, 0));                        // 0
            gMixed.AppendVertex(new Vector2d(double.PositiveInfinity, 0));  // 1 (NaN angle)
            gMixed.AppendVertex(new Vector2d(2, 0));                        // 2
            gMixed.AppendVertex(new Vector2d(3, 0));                        // 3
            gMixed.AppendEdge(0, 1);
            gMixed.AppendEdge(0, 2);
            gMixed.AppendEdge(0, 3);
            DGraph2Util.DisconnectJunctions(gMixed);
            Assert.True(gMixed.IsVertex(0));
            Assert.Equal(2, gMixed.GetVtxEdgeCount(0));
            Assert.Contains(2, gMixed.VtxVerticesItr(0));
            Assert.Contains(3, gMixed.VtxVerticesItr(0));
        }

        [Fact]
        public void OrdinaryTJunction_KeepsStraightAlignedPair()
        {
            var g = new DGraph2();
            g.AppendVertex(new Vector2d(0, 0));  // 0
            g.AppendVertex(new Vector2d(-1, 0)); // 1
            g.AppendVertex(new Vector2d(1, 0));  // 2
            g.AppendVertex(new Vector2d(0, 1));  // 3
            g.AppendEdge(0, 1);
            g.AppendEdge(0, 2);
            g.AppendEdge(0, 3);

            Assert.Equal(1, DGraph2Util.DisconnectJunctions(g));
            Assert.Equal(2, g.GetVtxEdgeCount(0));
            int[] kept = g.VtxVerticesItr(0).OrderBy(x => x).ToArray();
            Assert.Equal(new[] { 1, 2 }, kept);
        }

        [Theory]
        [MemberData(nameof(Similarity.Names2D), MemberType = typeof(Similarity))]
        public void AllSimilarities2D_OverlappingJunction_PreservesDegree2AndBitExactOnPowerOfTwo(string name)
        {
            Similarity s = Similarity.ByName(name);
            DGraph2 refG = OverlappingJunction(p => p);
            DGraph2Util.DisconnectJunctions(refG);

            DGraph2 moved = OverlappingJunction(s.Apply2d);
            DGraph2Util.DisconnectJunctions(moved);

            Assert.True(moved.IsVertex(0));
            Assert.Equal(2, moved.GetVtxEdgeCount(0));
            Assert.Equal(refG.EdgeCount, moved.EdgeCount);
            Assert.Equal(refG.VertexCount, moved.VertexCount);
            Assert.True(moved.CheckValidity(DGraph.FailMode.ReturnOnly));
            foreach (int v in moved.VertexIndices())
                Assert.True(moved.GetVertex(v).IsFinite);

            if (s.IsExact) {
                foreach (int v in refG.VertexIndices())
                    Assert.Equal(s.Apply2d(refG.GetVertex(v)), moved.GetVertex(v));
            }
        }
    }
}
