using System.Collections.Generic;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntG4.OpenContract
{
    public class TriangleHashGridOpenContractTests
    {
        static bool IsTrulyFinite(AxisAlignedBox3d b)
        {
            return !double.IsNaN(b.Min.x) && !double.IsInfinity(b.Min.x)
                && !double.IsNaN(b.Min.y) && !double.IsInfinity(b.Min.y)
                && !double.IsNaN(b.Min.z) && !double.IsInfinity(b.Min.z)
                && !double.IsNaN(b.Max.x) && !double.IsInfinity(b.Max.x)
                && !double.IsNaN(b.Max.y) && !double.IsInfinity(b.Max.y)
                && !double.IsNaN(b.Max.z) && !double.IsInfinity(b.Max.z);
        }

        static List<int> QueryList(TriangleHashGrid grid, AxisAlignedBox3d box)
        {
            var hits = new List<int>();
            grid.Query(box, hits.Add);
            return hits;
        }

        // S07: AxisAlignedBox3d.Empty inserted overflows is_finite() and is silently reported for every query box
        [Fact]
        public void S07_Query_InsertedEmptyBox_NotReportedForNormalQuery()
        {
            var grid = new TriangleHashGrid(Vector3d.Zero, 1.0);
            grid.Insert(0, AxisAlignedBox3d.Empty);

            var query = new AxisAlignedBox3d(0.0, 0.0, 0.0, 1.0, 1.0, 1.0);
            Assert.Empty(QueryList(grid, query));

            var buf = new TriangleHashGrid.QueryBuffer();
            grid.QueryReadOnly(query, buf);
            Assert.Empty(buf.Results);
            Assert.False(grid.QueryMatches(0, ref query));
        }

        // S08: Inverted (empty) query box (Min > Max) silently matches containing normal box via overlap()
        [Fact]
        public void S08_Query_InvertedEmptyQueryBox_ReturnsNoMatches()
        {
            var grid = new TriangleHashGrid(Vector3d.Zero, 1.0);
            grid.Insert(0, new AxisAlignedBox3d(0.0, 0.0, 0.0, 10.0, 10.0, 10.0));

            // Inverted box: Min = (5,5,5) > Max = (2,2,2) represents the empty set
            var invertedQuery = new AxisAlignedBox3d(5.0, 5.0, 5.0, 2.0, 2.0, 2.0);
            Assert.Empty(QueryList(grid, invertedQuery));

            var buf = new TriangleHashGrid.QueryBuffer();
            grid.QueryReadOnly(invertedQuery, buf);
            Assert.Empty(buf.Results);
            Assert.False(grid.QueryMatches(0, ref invertedQuery));
        }

        // S09: Inverted (empty) inserted box (Min > Max) silently matches containing query box via overlap()
        [Fact]
        public void S09_Query_InvertedEmptyInsertedBox_ReturnsNoMatches()
        {
            var grid = new TriangleHashGrid(Vector3d.Zero, 1.0);
            grid.Insert(0, new AxisAlignedBox3d(5.0, 5.0, 5.0, 2.0, 2.0, 2.0));

            var query = new AxisAlignedBox3d(0.0, 0.0, 0.0, 10.0, 10.0, 10.0);
            Assert.Empty(QueryList(grid, query));

            var buf = new TriangleHashGrid.QueryBuffer();
            grid.QueryReadOnly(query, buf);
            Assert.Empty(buf.Results);
            Assert.False(grid.QueryMatches(0, ref query));
        }

        // S10: AxisAlignedBox3d.Infinite queried with AxisAlignedBox3d.Empty silently reports match
        [Fact]
        public void S10_Query_InfiniteBoxQueriedWithEmptyBox_ReturnsNoMatches()
        {
            var grid = new TriangleHashGrid(Vector3d.Zero, 1.0);
            Assert.True(IsTrulyFinite(AxisAlignedBox3d.Infinite));
            grid.Insert(0, AxisAlignedBox3d.Infinite);

            AxisAlignedBox3d empty = AxisAlignedBox3d.Empty;
            Assert.Empty(QueryList(grid, empty));
            Assert.False(grid.QueryMatches(0, ref empty));
        }
    }
}
