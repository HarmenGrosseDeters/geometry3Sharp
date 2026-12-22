using System;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests
{
    // #3288: MergeEdgesInfo names every pair of edges that a merge joined
    public class DMesh3MergeEdgesInfoTests
    {
        [Theory]
        [InlineData(false)] [InlineData(true)]
        public void BothPairsOfOneEnd_AreReported(bool atFirstEnd)
        {
            DMesh3 m = DMesh3MergeEdgesDuplicateTests.SharedNeighbours(1, atFirstEnd);
            int bx = m.FindEdge(1, 6), by = m.FindEdge(1, 7), dx = m.FindEdge(3, 6), dy = m.FindEdge(3, 7);
            Assert.Equal(MeshResult.Ok, m.MergeEdges(m.FindEdge(0, 1), m.FindEdge(2, 3), out DMesh3.MergeEdgesInfo info));
            DMesh3MergeEdgesDuplicateTests.NoDuplicateEdge(m);

            // the info has both pairs, at the end where they are
            int end = (info.vKept[1] == 1) ? 1 : 0;
            Assert.Equal(atFirstEnd ? 0 : 1, end);
            Assert.Equal(DMesh3.InvalidID, info.eRemovedExtra[1 - end]);
            Assert.Equal(DMesh3.InvalidID, info.eKeptExtra[1 - end]);
            Index2i more = Assert.Single(info.MoreExtraPairs);
            var pairs = new[] { new Index2i(info.eRemovedExtra[end], info.eKeptExtra[end]), more };
            foreach (Index2i pair in pairs) {
                Assert.False(m.IsEdge(pair.a));
                Assert.True(m.IsEdge(pair.b));
            }
            Assert.Equal(new[] { bx, by, dx, dy }.OrderBy(e => e), pairs.SelectMany(p => new[] { p.a, p.b }).OrderBy(e => e));
        }

        [Fact]
        public void OneSharedNeighbour_HasNoMorePairs()
        {
            DMesh3 m = DMesh3MergeEdgesDuplicateTests.SharedNeighbours(1, false, false);
            Assert.Equal(MeshResult.Ok, m.MergeEdges(m.FindEdge(0, 1), m.FindEdge(2, 3), out DMesh3.MergeEdgesInfo info));
            DMesh3MergeEdgesDuplicateTests.NoDuplicateEdge(m);
            Assert.Null(info.MoreExtraPairs);
            Assert.Equal(1, new[] { info.eRemovedExtra[0], info.eRemovedExtra[1] }.Count(e => e != DMesh3.InvalidID));
        }

        // one pair at each end: both have a place in the old fields
        [Fact]
        public void OnePairAtEachEnd_HasNoMorePairs()
        {
            var m = new DMesh3();
            foreach (var p in new[] { new Vector3d(0, 0, 0), new Vector3d(1, 0, 0), new Vector3d(0, 0, .1), new Vector3d(1, 0, .1), new Vector3d(.5, 1, 0) })
                m.AppendVertex(p);
            m.AppendTriangle(0, 1, 4); m.AppendTriangle(3, 2, 4);
            Assert.Equal(MeshResult.Ok, m.MergeEdges(m.FindEdge(0, 1), m.FindEdge(2, 3), out DMesh3.MergeEdgesInfo info));
            DMesh3MergeEdgesDuplicateTests.NoDuplicateEdge(m);
            Assert.Null(info.MoreExtraPairs);
            for (int end = 0; end < 2; ++end) {
                Assert.False(m.IsEdge(info.eRemovedExtra[end]));
                Assert.Equal(m.FindEdge(info.vKept[end], 4), info.eKeptExtra[end]);
            }
        }
    }
}
