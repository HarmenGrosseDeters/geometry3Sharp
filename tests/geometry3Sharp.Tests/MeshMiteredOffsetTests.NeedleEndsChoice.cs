using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using gs;
using Xunit;

namespace geometry3Sharp.Tests
{
    // #4201: the collapse of short edges goes on until none is left (MeshMiteredOffset.collapse_short_edges), and which end of an edge it keeps (keep_ends_that_leave_an_area)
    public class MeshMiteredOffsetNeedleEndChoiceTests
    {
        // 0 - 1 - 2 - 3 are a row of close points: the first pass moves 1 to 0 and 3 to 2, and 0 - 2 is just as short then
        [Fact]
        public void Collapse_GoesOnUntilNoShortEdgeIsLeft()
        {
            var verts = new[] { new Vector3d(0, 0, 0), new Vector3d(0.3, 0, 0), new Vector3d(0.6, 0, 0), new Vector3d(0.9, 0, 0), new Vector3d(9, 0, 0), new Vector3d(4, 5, 0) };
            var tris = new List<Index3i> { new Index3i(0, 1, 5), new Index3i(1, 2, 5), new Index3i(2, 3, 5), new Index3i(3, 4, 5) };
            Assert.Equal(new[] { new Index3i(0, 4, 5) }, MeshMiteredOffset.collapse_short_edges(verts, tris, 1.0, out Dictionary<int, int> target));
            Assert.Equal(new[] { (1, 0), (2, 0), (3, 0) }, target.Select(kv => (kv.Key, kv.Value)).OrderBy(p => p.Item1));
        }

        // 4 moves to 1 and 3 to 0 in the first pass, then 1 would move to 0: that takes 4 along, by up to 1.8 in all
        [Theory]
        [InlineData(0.95, true)]
        [InlineData(1.8, false)]
        public void Collapse_MovesNoVertexFartherThanTheLimit(double x4, bool complete)
        {
            var verts = new[] {
                new Vector3d(0, 0, 0), new Vector3d(0.9, 0, 0), new Vector3d(0, 0, 9), new Vector3d(0.5, 0, 0), new Vector3d(x4, 0, 0), new Vector3d(4, 5, 0), new Vector3d(9, 0, 0)
            };
            var tris = new List<Index3i> { new Index3i(0, 3, 5), new Index3i(3, 1, 5), new Index3i(1, 4, 5), new Index3i(4, 6, 5) };
            List<Index3i> collapsed = MeshMiteredOffset.collapse_short_edges(verts, tris, 1.0, out Dictionary<int, int> target);
            Assert.Equal(complete ? new[] { new Index3i(0, 6, 5) } : new[] { new Index3i(0, 1, 5), new Index3i(1, 6, 5) }, collapsed);
            Assert.Equal(complete ? 0 : 1, target[4]);
            Assert.Equal(complete, target.ContainsKey(1));
        }

        // the second pass would lose the last triangle: the first one stands
        [Fact]
        public void Collapse_StopsWhereSurfaceWouldBeLost()
        {
            var verts = new[] { new Vector3d(0, 0, 0), new Vector3d(0.4, 0, 0), new Vector3d(0.8, 0, 0), new Vector3d(4, 5, 0) };
            var tris = new List<Index3i> { new Index3i(0, 1, 3), new Index3i(1, 2, 3) };
            Assert.Equal(new[] { new Index3i(0, 2, 3) }, MeshMiteredOffset.collapse_short_edges(verts, tris, 1.0, out Dictionary<int, int> target));
            Assert.Equal(new[] { 1 }, target.Keys);
        }

        static bool HasArea(Vector3d a, Vector3d b, Vector3d c)
        {
            return MeshMiteredOffset.offset_face_normal(a, b, c, 0.1, true, true, out _);
        }

        // 0 and 1 are the ends of a short edge; (0, 2, 3) is flat because 2 lies on the line from 0 to 3, (1, 2, 3) is not
        static readonly Vector3d[] ShortEdgeVerts = {
            new Vector3d(0, 0, 0), new Vector3d(0, 1e-8, 0), new Vector3d(1, 0, 0), new Vector3d(2, 0, 0), new Vector3d(1, 3, 0), new Vector3d(1, -3, 0)
        };

        [Fact]
        public void KeepEnds_OnlyWhereATriangleIsFlat()
        {
            var moved = new Dictionary<int, int> { { 1, 0 } };
            // the triangle at the group keeps its area: the same list comes back
            var fine = new List<Index3i> { new Index3i(0, 3, 4) };
            Assert.Same(fine, MeshMiteredOffset.keep_ends_that_leave_an_area(ShortEdgeVerts, fine, moved, 1e-7, HasArea));
            // a flat triangle away from the group is none of its business
            var away = new List<Index3i> { new Index3i(0, 3, 4), new Index3i(2, 3, 2) };
            Assert.Same(away, MeshMiteredOffset.keep_ends_that_leave_an_area(ShortEdgeVerts, away, moved, 1e-7, HasArea));
            // flat at the group: every triangle there gets the other end
            var flat = new List<Index3i> { new Index3i(0, 3, 4), new Index3i(0, 2, 3), new Index3i(3, 5, 0), new Index3i(2, 4, 3) };
            Assert.Equal(new[] { new Index3i(1, 3, 4), new Index3i(1, 2, 3), new Index3i(3, 5, 1), new Index3i(2, 4, 3) },
                MeshMiteredOffset.keep_ends_that_leave_an_area(ShortEdgeVerts, flat, moved, 1e-7, HasArea));
        }

        [Fact]
        public void KeepEnds_TakesTheFirstEndThatHelps_AndNoneBeyondTheLimit()
        {
            // the group 0, 1, 2, 3 at the origin: 1 lies on the line too, 2 and 3 do not, and 3 is farther than 1e-7 from 1
            var verts = new[] {
                new Vector3d(0, 0, 0), new Vector3d(-6e-8, 0, 0), new Vector3d(0, 2e-8, 0), new Vector3d(6e-8, 3e-8, 0),
                new Vector3d(1, 0, 0), new Vector3d(2, 0, 0)
            };
            var tris = new List<Index3i> { new Index3i(0, 4, 5) };
            List<Index3i> keep(params int[] members) => MeshMiteredOffset.keep_ends_that_leave_an_area(verts, tris, members.ToDictionary(v => v, v => 0), 1e-7, HasArea);
            Assert.Equal(new[] { new Index3i(2, 4, 5) }, keep(3, 2, 1));
            Assert.Equal(new[] { new Index3i(2, 4, 5) }, keep(3, 2));
            Assert.Equal(new[] { new Index3i(3, 4, 5) }, keep(3));
            // (no end helps: 1 is on the line, and 3 would move 1 too far)
            Assert.Same(tris, keep(1));
            Assert.Same(tris, keep(1, 3));
        }

        // two groups at one flat triangle: the second is judged with the end that the first one took
        [Fact]
        public void KeepEnds_TwoGroupsAtOneTriangle()
        {
            var verts = new[] {
                new Vector3d(0, 0, 0), new Vector3d(0, 1e-8, 0), new Vector3d(2, 0, 0), new Vector3d(2, 1e-8, 0), new Vector3d(1, 0, 0)
            };
            var tris = new List<Index3i> { new Index3i(0, 4, 2) };
            Assert.Equal(new[] { new Index3i(1, 4, 2) },
                MeshMiteredOffset.keep_ends_that_leave_an_area(verts, tris, new Dictionary<int, int> { { 3, 2 }, { 1, 0 } }, 1e-7, HasArea));
        }
    }
}
