using System;
using System.Collections.Generic;
using System.Linq;
using g3;
using Xunit;

namespace geometry3Sharp.Tests.BugHuntCloudR10
{
    public class PolygonAndGraphTests
    {
        static Vector2d V(double x, double y) { return new Vector2d(x, y); }

        static PolyLine2d Path(params double[] xy)
        {
            var p = new PolyLine2d();
            for (int i = 0; i + 1 < xy.Length; i += 2)
                p.AppendVertex(V(xy[i], xy[i + 1]));
            return p;
        }

        static DGraph2 Graph(double[] xy, int[] edges)
        {
            var g = new DGraph2();
            for (int i = 0; i < xy.Length; i += 2)
                g.AppendVertex(V(xy[i], xy[i + 1]));
            for (int i = 0; i < edges.Length; i += 2)
                Assert.True(g.AppendEdge(edges[i], edges[i + 1]) >= 0);
            return g;
        }

        static bool HasEdge(List<Vector2d> r, Vector2d a, Vector2d b, bool loop)
        {
            for (int i = 0; i < (loop ? r.Count : r.Count - 1); ++i) {
                if (r[i] == a && r[(i + 1) % r.Count] == b)
                    return true;
            }
            return false;
        }

        static string Text(IEnumerable<Vector2d> r) { return string.Join(" ", r.Select(p => "(" + p.x + "," + p.y + ")")); }

        static List<Vector2d> Loop(params Vector2d[] pts)
        {
            var s = new PolySimplification2(new Polygon2d(pts));
            s.Simplify();
            return s.Result;
        }

        // PreserveStraightSegLen: "After collapsing straight lines, any segment longer than this distance is explicitly preserved" (default 2).
        // Both segments of length sqrt(10) = 3.16 stay. (6,0) is 0.085 from the line (3,1)-(6.3,-0.2), so it is not on a straight line (0.01).
        [Fact]
        public void PolySimplification2_TwoLongSegmentsAtTheStart_BothStay()
        {
            var pts = new[] { V(0, 0), V(3, 1), V(6, 0), V(6.3, -0.2) };
            var s = new PolySimplification2(new PolyLine2d(pts));
            s.Simplify();
            Assert.True(HasEdge(s.Result, pts[1], pts[2], false), Text(s.Result));
        }

        // The same promise for the first segment of a polygon, (0,0)-(10,0), of length 10. The last corner (-1.5,0.03) makes (0,0) lie
        // 0.026 off the line to (10,0), more than 0.01.
        [Fact]
        public void PolySimplification2_LongFirstSegmentOfALoop_Stays()
        {
            List<Vector2d> r = Loop(V(0, 0), V(10, 0), V(10, 8), V(-1.5, 8), V(-1.5, 0.03));
            Assert.True(HasEdge(r, V(0, 0), V(10, 0), true), Text(r));
        }

        // The same promise for a thin polygon: the segment (0,0)-(3,0) has length 3.
        [Fact]
        public void PolySimplification2_LongSegmentOfAThinLoop_Stays()
        {
            List<Vector2d> r = Loop(V(0, 0), V(3, 0), V(2.75, 0.1), V(2, 0.15), V(1, 0.15), V(0.25, 0.1));
            Assert.True(HasEdge(r, V(0, 0), V(3, 0), true), Text(r));
        }

        // A polygon stays a polygon: "a loop they collapse keeps three vertices". The triangle has the area 2.5 * 0.15 / 2 = 0.1875.
        [Fact]
        public void PolySimplification2_Triangle_StaysATriangle()
        {
            var solid = new GeneralPolygon2d(new Polygon2d(new[] { V(0, 0), V(1.25, -0.15), V(2.5, 0) }));
            PolySimplification2.Simplify(solid, 0.2);
            Assert.True(solid.Outer.VertexCount >= 3, "vertices: " + solid.Outer.VertexCount);
        }

        // Simplify() computes Result from the polygon given to the constructor. A second call gives the same points, also when the first result
        // was handed on and moved.
        [Fact]
        public void PolySimplification2_SecondSimplify_GivesTheSamePoints()
        {
            var pts = new[] { V(0, 0), V(1, 0), V(0.5, 0.005) };
            var s = new PolySimplification2(new Polygon2d(pts));
            s.Simplify();
            var taken = new Polygon2d();
            taken.SetVertices(s.Result, true);
            taken.Translate(V(100, 0));
            s.Simplify();
            Assert.Equal(Text(pts), Text(s.Result));
        }

        // ChainOpenPaths: "merge members of c.Paths that have unique endpoint pairings". A triangle in 3 paths and a square in 2 paths:
        // each path end meets exactly one other, so there are 2 loops and no path is left.
        [Fact]
        public void ChainOpenPaths_TwoRings_LeaveNoPath()
        {
            var c = new DGraph2Util.Curves() { Loops = new List<Polygon2d>(), Paths = new List<PolyLine2d> {
                Path(0, 0, 1, 0), Path(1, 0, 0, 1), Path(0, 1, 0, 0), Path(10, 0, 11, 0, 11, 1), Path(11, 1, 10, 1, 10, 0) } };
            DGraph2Util.ChainOpenPaths(c);
            Assert.Equal(2, c.Loops.Count);
            Assert.Empty(c.Paths);
        }

        // ChainOpenPaths: "Does *not* extract closed loops that contain junction vertices, unless the 'other' end of those junctions is dangling."
        // Three routes join (0,0) and (4,0), so both are junctions of three paths and no end dangles.
        [Fact]
        public void ChainOpenPaths_LoopThroughJunctions_IsNotExtracted()
        {
            var c = new DGraph2Util.Curves() { Loops = new List<Polygon2d>(), Paths = new List<PolyLine2d> {
                Path(0, 0, 1, 0), Path(1, 0, 2, 0), Path(2, 0, 3, 0), Path(3, 0, 4, 0), Path(0, 0, 2, 1, 4, 0), Path(4, 0, 2, -1, 0, 0) } };
            DGraph2Util.ChainOpenPaths(c);
            Assert.Empty(c.Loops);
        }

        // Merging curves loses nothing: a closed square (length 4), a bar of length 5 and a second closed square (length 4) are 13 long.
        [Fact]
        public void ChainOpenPaths_ClosedPathsAndABar_KeepTheirLength()
        {
            var c = new DGraph2Util.Curves() { Loops = new List<Polygon2d>(), Paths = new List<PolyLine2d> {
                Path(0, 0, 1, 0, 1, 1, 0, 1, 0, 0), Path(0, 0, -5, 0), Path(-5, 0, -6, 0, -6, -1, -5, -1, -5, 0) } };
            DGraph2Util.ChainOpenPaths(c);
            Assert.Equal(13.0, c.Loops.Sum(l => l.Perimeter) + c.Paths.Sum(p => p.ArcLength), 9);
        }

        // "If vid has two or more neighbours, returns uniform laplacian, otherwise returns vid position". Neighbours (4,0), (0,3), (2,3) of
        // (0,1): their centroid is (2,2), minus the vertex (2,1).
        [Fact]
        public void VertexLaplacian_ThreeNeighbours()
        {
            DGraph2 g = Graph(new double[] { 0, 1, 4, 0, 0, 3, 2, 3 }, new[] { 0, 1, 0, 2, 0, 3 });
            bool valid;
            Vector2d lap = DGraph2Util.VertexLaplacian(g, 0, out valid);
            Assert.True(valid);
            Assert.True(lap.Distance(V(2, 1)) < 1e-12, lap.ToString());
        }

        // The ray from the origin along +x meets the graph first at (1,0), the near end of the edge (1,0)-(2,0).
        [Fact]
        public void FindRayIntersection_EdgeAlongTheRay()
        {
            DGraph2 g = Graph(new double[] { 1, 0, 2, 0, 2, 1 }, new[] { 0, 1, 1, 2 });
            int eid; double t;
            Assert.True(DGraph2Util.FindRayIntersection(Vector2d.Zero, Vector2d.AxisX, out eid, out t, g));
            Assert.Equal(1.0, t, 9);
        }

        // A ray that starts inside a closed triangle meets it. Along +x it leaves at the corner (6,0): t = 3.
        [Fact]
        public void FindRayIntersection_ThroughACorner()
        {
            DGraph2 g = Graph(new double[] { 1, 2, 6, 0, 1, -2 }, new[] { 0, 1, 1, 2, 2, 0 });
            int eid; double t;
            Assert.True(DGraph2Util.FindRayIntersection(V(3, 0), Vector2d.AxisX, out eid, out t, g));
            Assert.Equal(3.0, t, 9);
        }

        // FixedEdgeFilterF: "if this returns true, edge cannot be modified". The fixed edge runs from (0,0) to (1,0) before and after.
        [Fact]
        public void DGraph2Resampler_CollapseToMinEdgeLength_FixedEdgeStays()
        {
            DGraph2 g = Graph(new double[] { 0, 0, 1, 0, 1.1, 0, 3, 0 }, new[] { 0, 1, 1, 2, 2, 3 });
            int e = g.FindEdge(0, 1);
            new DGraph2Resampler(g) { FixedEdgeFilterF = (eid) => eid == e }.CollapseToMinEdgeLength(0.5);
            Assert.True(g.IsEdge(e));
            Assert.Equal(1.0, g.GetEdgeSegment(e).Length, 12);
        }

        // The same promise: the fixed edge runs from (1.1,0) to (3,0), length 1.9, before and after.
        [Fact]
        public void DGraph2Resampler_CollapseDegenerateEdges_FixedEdgeStays()
        {
            DGraph2 g = Graph(new double[] { 0, 0, 1, 0, 1.1, 0, 3, 0 }, new[] { 0, 1, 1, 2, 2, 3 });
            int e = g.FindEdge(2, 3);
            new DGraph2Resampler(g) { FixedEdgeFilterF = (eid) => eid == e }.CollapseDegenerateEdges(0.5);
            Assert.True(g.IsEdge(e));
            Assert.Equal(1.9, g.GetEdgeSegment(e).Length, 12);
        }

        // "Remove vertices that are colinear w/ their two neighbours, within angle tolerance" (5 degrees). A line of 1741 points, a segment of
        // 100 and then a zigzag of height 0.07 in steps of 1. No vertex that turns by less than 4.9 degrees may be left.
        [Fact]
        public void DGraph2Resampler_CollapseFlatVertices_LeavesNoFlatVertex()
        {
            const int N = 1741;
            var g = new DGraph2();
            g.AppendVertex(V(0, 0));
            for (int k = 0; k < N - 1; ++k)
                g.AppendVertex(V(100 + k, (k % 2 == 1) ? 0.07 : 0.0));
            for (int k = 0; k + 1 < N; ++k)
                g.AppendEdge(k, k + 1);
            new DGraph2Resampler(g).CollapseFlatVertices();
            int flat = 0;
            foreach (int vid in g.VertexIndices()) {
                int[] nbrs = g.VtxVerticesItr(vid).ToArray();
                if (nbrs.Length != 2)
                    continue;
                Vector2d v = g.GetVertex(vid), a = v - g.GetVertex(nbrs[0]), b = g.GetVertex(nbrs[1]) - v;
                if (Math.Abs(Math.Atan2(a.x * b.y - a.y * b.x, a.x * b.x + a.y * b.y)) * 180.0 / Math.PI < 4.9)
                    flat++;
            }
            Assert.Equal(0, flat);
        }

        // LaplacianSmoothConstrained: "if bAllowShrink == false, vertices are kept outside input polygon". Chevron with the tip (0,4) and the
        // notch (0,1): on x = 0 the inside is 1 < y < 4.
        [Fact]
        public void LaplacianSmoothConstrained_NoShrink_VerticesStayOutside()
        {
            var input = new Polygon2d(new[] { V(0, 4), V(-4, 0), V(0, 1), V(4, 0) });
            var p = new Polygon2d(input);
            CurveUtils2.LaplacianSmoothConstrained(p, 0.5, 1, 100, false, true);
            Assert.False(input.Contains(p[0]) && input.DistanceSquared(p[0]) > 1e-9, p[0] + " is inside the input polygon");
        }

        // "if bAllowGrow == false, vertices are kept inside input polygon". Vertex 0 = (0,0) lies under an arm of the polygon: on x = 0 the gap
        // 0 < y < 10/3 is outside, the arm is 10/3 < y < 6.
        [Fact]
        public void LaplacianSmoothConstrained_NoGrow_VerticesStayInside()
        {
            var input = new Polygon2d(new[] { V(0, 0), V(-4, 4), V(2, 3), V(2, 6), V(-8, 6), V(-8, -2), V(8, -2), V(4, 4) });
            var p = new Polygon2d(input);
            CurveUtils2.LaplacianSmoothConstrained(p, 0.5, 1, 100, true, false);
            Assert.True(input.Contains(p[0]) || input.DistanceSquared(p[0]) <= 1e-9, p[0] + " is outside the input polygon");
        }

        // FilterDegenerate: "Remove polygons and polygon-holes smaller than minArea". The hole has the area 1 = minArea.
        [Fact]
        public void FilterDegenerate_HoleOfExactlyMinArea_Stays()
        {
            var solid = new GeneralPolygon2d(new Polygon2d(new[] { V(0, 0), V(10, 0), V(10, 10), V(0, 10) }));
            solid.AddHole(new Polygon2d(new[] { V(4, 4), V(4, 5), V(5, 5), V(5, 4) }));
            Assert.Single(CurveUtils2.FilterDegenerate(new List<GeneralPolygon2d> { solid }, 1.0)[0].Holes);
        }
    }
}
