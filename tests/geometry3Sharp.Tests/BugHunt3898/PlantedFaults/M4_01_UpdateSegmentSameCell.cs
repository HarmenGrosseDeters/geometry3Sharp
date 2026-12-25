using System;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHunt3898
{
    public class M4_01_UpdateSegmentSameCell
    {
        // UpdateSegment(value, old_center, new_center, new_extent) moves / resizes a segment. The class comment says that the extent of
        // the longest segment is kept and queries are widened by it. Geometry: the segment (-9.5,0.5)-(10.5,0.5) has distance 0.1 from
        // the query point (10, 0.6), which is inside the radius 0.5, so it must be found, also if its center did not change.
        [Fact]
        public void SegmentThatGrowsInItsCell_IsFoundAtItsNewEnd()
        {
            var seg = new Segment2d(new Vector2d(0.4, 0.5), new Vector2d(0.6, 0.5));
            var grid = new SegmentHashGrid2d<int>(1.0, -1);
            grid.InsertSegment(7, seg.Center, seg.Extent);
            var longer = new Segment2d(new Vector2d(-9.5, 0.5), new Vector2d(10.5, 0.5));
            grid.UpdateSegment(7, seg.Center, longer.Center, longer.Extent);

            var q = new Vector2d(10, 0.6);
            var found = grid.FindNearestInRadius(q, 0.5, _ => Math.Sqrt(longer.DistanceSquared(q)));
            Assert.Equal(7, found.Key);
            Assert.Equal(0.1, found.Value, 12);
        }
    }
}
