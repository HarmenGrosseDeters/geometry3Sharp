using System.Collections.Generic;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntG4.Confirmed
{
    public class TriangleHashGridConfirmedTests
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

        // S01: Large positive finite box overflows is_finite() sum in spatial/TriangleHashGrid.cs -> Query falsely reports disjoint box
        [Fact]
        public void S01_Query_LargePositiveFiniteBox_NotReportedForDisjointQuery()
        {
            var grid = new TriangleHashGrid(Vector3d.Zero, 1.0);
            var farFinite = new AxisAlignedBox3d(5e307, 5e307, 5e307, 5e307, 5e307, 5e307);
            Assert.True(IsTrulyFinite(farFinite));
            grid.Insert(0, farFinite);

            var nearQuery = new AxisAlignedBox3d(0.0, 0.0, 0.0, 1.0, 1.0, 1.0);
            List<int> hits = QueryList(grid, nearQuery);

            Assert.Empty(hits);
        }

        // S02: Large positive finite box overflows is_finite() sum -> QueryReadOnly falsely reports disjoint box
        [Fact]
        public void S02_QueryReadOnly_LargePositiveFiniteBox_NotReportedForDisjointQuery()
        {
            var grid = new TriangleHashGrid(Vector3d.Zero, 1.0);
            var farFinite = new AxisAlignedBox3d(5e307, 5e307, 5e307, 5e307, 5e307, 5e307);
            grid.Insert(0, farFinite);

            var buf = new TriangleHashGrid.QueryBuffer();
            grid.QueryReadOnly(new AxisAlignedBox3d(0.0, 0.0, 0.0, 1.0, 1.0, 1.0), buf);

            Assert.Empty(buf.Results);
        }

        // S03: Large positive finite box overflows is_finite() sum -> QueryMatches falsely returns true
        [Fact]
        public void S03_QueryMatches_LargePositiveFiniteBox_ReturnsFalseForDisjointQuery()
        {
            var grid = new TriangleHashGrid(Vector3d.Zero, 1.0);
            var farFinite = new AxisAlignedBox3d(5e307, 5e307, 5e307, 5e307, 5e307, 5e307);
            grid.Insert(0, farFinite);

            var nearQuery = new AxisAlignedBox3d(0.0, 0.0, 0.0, 1.0, 1.0, 1.0);
            Assert.False(grid.QueryMatches(0, ref nearQuery));
        }

        // S04: Origin-invariance violated for large finite box (level 0 vs unplaced)
        [Fact]
        public void S04_OriginInvariance_LargeFiniteBox_SameResultRegardlessOfOrigin()
        {
            var box = new AxisAlignedBox3d(5e307, 5e307, 5e307, 5e307, 5e307, 5e307);
            var query = new AxisAlignedBox3d(0.0, 0.0, 0.0, 1.0, 1.0, 1.0);

            var gridAtBox = new TriangleHashGrid(new Vector3d(5e307, 5e307, 5e307), 1.0);
            gridAtBox.Insert(0, box);
            var gridAtOrigin = new TriangleHashGrid(Vector3d.Zero, 1.0);
            gridAtOrigin.Insert(0, box);

            List<int> hitsAtBox = QueryList(gridAtBox, query);
            List<int> hitsAtOrigin = QueryList(gridAtOrigin, query);

            Assert.Empty(hitsAtBox);
            Assert.Equal(hitsAtBox.Count, hitsAtOrigin.Count);
            Assert.Equal(gridAtBox.QueryMatches(0, ref query), gridAtOrigin.QueryMatches(0, ref query));
        }

        // S05: Symmetric origin-centered large finite box overflows intermediate sum in is_finite()
        [Fact]
        public void S05_Query_CenteredLargeFiniteFlatBox_NotReportedForDisjointZQuery()
        {
            var grid = new TriangleHashGrid(Vector3d.Zero, 1.0);
            // Mathematical sum of all 6 coordinates is 0, but Min.x + Min.y overflows to -Infinity
            var flatHuge = new AxisAlignedBox3d(-1e308, -1e308, 0.0, 1e308, 1e308, 0.0);
            Assert.True(IsTrulyFinite(flatHuge));
            grid.Insert(0, flatHuge);

            // Disjoint in Z: z in [10, 11] vs z == 0
            var disjointZ = new AxisAlignedBox3d(0.0, 0.0, 10.0, 1.0, 1.0, 11.0);
            List<int> hits = QueryList(grid, disjointZ);

            Assert.Empty(hits);
        }

        // S06: Single-axis large finite box overflows Min.x + Max.x in is_finite()
        [Fact]
        public void S06_Query_SingleAxisLargeFiniteBox_NotReportedForDisjointQuery()
        {
            var grid = new TriangleHashGrid(Vector3d.Zero, 1.0);
            var singleAxisHuge = new AxisAlignedBox3d(1e308, 0.0, 0.0, 1e308, 1.0, 1.0);
            Assert.True(IsTrulyFinite(singleAxisHuge));
            grid.Insert(0, singleAxisHuge);

            var query = new AxisAlignedBox3d(0.0, 0.0, 0.0, 1.0, 1.0, 1.0);
            Assert.Empty(QueryList(grid, query));
        }
    }
}
